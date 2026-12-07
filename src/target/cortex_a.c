// SPDX-License-Identifier: GPL-2.0-or-later

/***************************************************************************
 *   Copyright (C) 2005 by Dominic Rath                                    *
 *   Dominic.Rath@gmx.de                                                   *
 *                                                                         *
 *   Copyright (C) 2006 by Magnus Lundin                                   *
 *   lundin@mlu.mine.nu                                                    *
 *                                                                         *
 *   Copyright (C) 2008 by Spencer Oliver                                  *
 *   spen@spen-soft.co.uk                                                  *
 *                                                                         *
 *   Copyright (C) 2009 by Dirk Behme                                      *
 *   dirk.behme@gmail.com - copy from cortex_m3                            *
 *                                                                         *
 *   Copyright (C) 2010 Øyvind Harboe                                      *
 *   oyvind.harboe@zylin.com                                               *
 *                                                                         *
 *   Copyright (C) ST-Ericsson SA 2011                                     *
 *   michel.jaouen@stericsson.com : smp minimum support                    *
 *                                                                         *
 *   Copyright (C) Broadcom 2012                                           *
 *   ehunter@broadcom.com : Cortex-R4 support                              *
 *                                                                         *
 *   Copyright (C) 2013 Kamal Dasu                                         *
 *   kdasu.kdev@gmail.com                                                  *
 *                                                                         *
 *   Copyright (C) 2016 Chengyu Zheng                                      *
 *   chengyu.zheng@polimi.it : watchpoint support                          *
 *                                                                         *
 *   Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES                    *
 *   Remi Machet - rmachet@nvidia.com                                      *
 *                                                                         *
 *   Cortex-A8(tm) TRM, ARM DDI 0344H                                      *
 *   Cortex-A9(tm) TRM, ARM DDI 0407F                                      *
 *   Cortex-A4(tm) TRM, ARM DDI 0363E                                      *
 *   Cortex-A15(tm)TRM, ARM DDI 0438C                                      *
 *                                                                         *
 ***************************************************************************/

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include "breakpoints.h"
#include "cortex_a.h"
#include "register.h"
#include "armv7a_mmu.h"
#include "target_request.h"
#include "target_type.h"
#include "arm_coresight.h"
#include "arm_opcodes.h"
#include "arm_semihosting.h"
#include "jtag/interface.h"
#include "transport/transport.h"
#include "smp.h"
#include <helper/bits.h>
#include <helper/time_support.h>
#include <helper/types.h>
#include <rtt/rtt.h>

struct cortex_a_private_config {
	struct mem_ap_private_config *mem_ap_pc;
};

static int cortex_a_poll(struct target *target);
static int cortex_a_bpwp_enable(struct arm_dpm *dpm, unsigned index_t,
	uint32_t addr, uint32_t control);
static int cortex_a_bpwp_disable(struct arm_dpm *dpm, unsigned index_t);
static int cortex_a_debug_entry(struct target *target);
static int cortex_a_restore_context(struct target *target, bool bpwp);
static int cortex_a_set_breakpoint(struct target *target,
	struct breakpoint *breakpoint, uint8_t matchmode);
static int cortex_a_set_context_breakpoint(struct target *target,
	struct breakpoint *breakpoint, uint8_t matchmode);
static int cortex_a_set_hybrid_breakpoint(struct target *target,
	struct breakpoint *breakpoint);
static int cortex_a_unset_breakpoint(struct target *target,
	struct breakpoint *breakpoint);
static int cortex_a_wait_dscr_bits(struct target *target, uint32_t mask,
	uint32_t value, uint32_t *dscr);
static int cortex_a_mmu(struct target *target, int *enabled);
static int cortex_a_mmu_modify(struct target *target, int enable);
static int cortex_a_virt2phys(struct target *target,
	target_addr_t virt, target_addr_t *phys);
static int cortex_a_read_cpu_memory(struct target *target,
	uint32_t address, uint32_t size, uint32_t count, uint8_t *buffer);

static unsigned int ilog2(unsigned int x)
{
	unsigned int y = 0;
	x /= 2;
	while (x) {
		++y;
		x /= 2;
		}
	return y;
}

/*  restore cp15_control_reg at resume */
static int cortex_a_restore_cp15_control_reg(struct target *target)
{
	int retval = ERROR_OK;
	struct cortex_a_common *cortex_a = target_to_cortex_a(target);
	struct armv7a_common *armv7a = target_to_armv7a(target);

	if (cortex_a->cp15_control_reg != cortex_a->cp15_control_reg_curr) {
		retval = armv7a->arm.mcr(target, 15,
				0, 0,	/* op1, op2 */
				1, 0,	/* CRn, CRm */
				cortex_a->cp15_control_reg);
		if (retval == ERROR_OK)
			cortex_a->cp15_control_reg_curr =
				cortex_a->cp15_control_reg;
	}
	return retval;
}

/*
 * Set up ARM core for memory access.
 * If !phys_access, switch to SVC mode and make sure MMU is on
 * If phys_access, switch off mmu
 */
static int cortex_a_prep_memaccess(struct target *target, int phys_access)
{
	struct armv7a_common *armv7a = target_to_armv7a(target);
	struct cortex_a_common *cortex_a = target_to_cortex_a(target);
	int mmu_enabled = 0;

	if (phys_access == 0) {
		arm_dpm_modeswitch(&armv7a->dpm, ARM_MODE_SVC);
		cortex_a_mmu(target, &mmu_enabled);
		if (mmu_enabled)
			cortex_a_mmu_modify(target, 1);
		if (cortex_a->dacrfixup_mode == CORTEX_A_DACRFIXUP_ON) {
			/* overwrite DACR to all-manager */
			armv7a->arm.mcr(target, 15,
					0, 0, 3, 0,
					0xFFFFFFFF);
		}
	} else {
		cortex_a_mmu(target, &mmu_enabled);
		if (mmu_enabled)
			cortex_a_mmu_modify(target, 0);
	}
	return ERROR_OK;
}

/*
 * Restore ARM core after memory access.
 * If !phys_access, switch to previous mode
 * If phys_access, restore MMU setting
 */
static int cortex_a_post_memaccess(struct target *target, int phys_access)
{
	struct armv7a_common *armv7a = target_to_armv7a(target);
	struct cortex_a_common *cortex_a = target_to_cortex_a(target);

	if (phys_access == 0) {
		if (cortex_a->dacrfixup_mode == CORTEX_A_DACRFIXUP_ON) {
			/* restore */
			armv7a->arm.mcr(target, 15,
					0, 0, 3, 0,
					cortex_a->cp15_dacr_reg);
		}
		arm_dpm_modeswitch(&armv7a->dpm, ARM_MODE_ANY);
	} else {
		int mmu_enabled = 0;
		cortex_a_mmu(target, &mmu_enabled);
		if (mmu_enabled)
			cortex_a_mmu_modify(target, 1);
	}
	return ERROR_OK;
}


/*  modify cp15_control_reg in order to enable or disable mmu for :
 *  - virt2phys address conversion
 *  - read or write memory in phys or virt address */
static int cortex_a_mmu_modify(struct target *target, int enable)
{
	struct cortex_a_common *cortex_a = target_to_cortex_a(target);
	struct armv7a_common *armv7a = target_to_armv7a(target);
	int retval = ERROR_OK;
	int need_write = 0;

	if (enable) {
		/*  if mmu enabled at target stop and mmu not enable */
		if (!(cortex_a->cp15_control_reg & 0x1U)) {
			LOG_ERROR("trying to enable mmu on target stopped with mmu disable");
			return ERROR_FAIL;
		}
		if ((cortex_a->cp15_control_reg_curr & 0x1U) == 0) {
			cortex_a->cp15_control_reg_curr |= 0x1U;
			need_write = 1;
		}
	} else {
		if ((cortex_a->cp15_control_reg_curr & 0x1U) == 0x1U) {
			cortex_a->cp15_control_reg_curr &= ~0x1U;
			need_write = 1;
		}
	}

	if (need_write) {
		LOG_DEBUG("%s, writing cp15 ctrl: %" PRIx32,
			enable ? "enable mmu" : "disable mmu",
			cortex_a->cp15_control_reg_curr);

		retval = armv7a->arm.mcr(target, 15,
				0, 0,	/* op1, op2 */
				1, 0,	/* CRn, CRm */
				cortex_a->cp15_control_reg_curr);
	}
	return retval;
}

/*
 * Cortex-A Basic debug access, very low level assumes state is saved
 */
static int cortex_a_configure_debug_access(struct target *target)
{
	struct cortex_a_common *cortex_a = target_to_cortex_a(target);
	struct armv7a_common *armv7a = target_to_armv7a(target);
	uint32_t dscr;
	int retval;

	cortex_a->debug_access_restore_pending = true;

	/* lock memory-mapped access to debug registers to prevent
	 * software interference */
	retval = mem_ap_write_u32(armv7a->arm.debug_ap,
			armv7a->debug_base + CPUDBG_LOCKACCESS, 0);
	if (retval != ERROR_OK)
		return retval;

	/* Disable cacheline fills and force cache write-through in debug state */
	retval = mem_ap_write_u32(armv7a->arm.debug_ap,
			armv7a->debug_base + CPUDBG_DSCCR, 0);
	if (retval != ERROR_OK)
		return retval;

	/* Disable TLB lookup and refill/eviction in debug state */
	retval = mem_ap_write_u32(armv7a->arm.debug_ap,
			armv7a->debug_base + CPUDBG_DSMCR, 0);
	if (retval != ERROR_OK)
		return retval;

	retval = mem_ap_flush(armv7a->arm.debug_ap);
	if (retval != ERROR_OK)
		return retval;

	/* Enabling of instruction execution in debug mode is done in debug_entry code */

	/* Resync breakpoint registers */

	/* Enable halt for breakpoint, watchpoint and vector catch */
	retval = mem_ap_read_atomic_u32(armv7a->arm.debug_ap,
			armv7a->debug_base + CPUDBG_DSCR, &dscr);
	if (retval != ERROR_OK)
		return retval;
	retval = mem_ap_write_atomic_u32(armv7a->arm.debug_ap,
			armv7a->debug_base + CPUDBG_DSCR, dscr | DSCR_HALT_DBG_MODE);
	if (retval != ERROR_OK)
		return retval;

	/*
	 * Reset and re-examination must not silently lose configured resources.
	 * A used pair with zero control is reserved after a failed clear; it is
	 * disabled here and returned to the available count once that write
	 * succeeds.
	 */
	for (int i = 0; i < cortex_a->brp_num; i++) {
		struct cortex_a_brp *brp = &cortex_a->brp_list[i];
		if (!brp->used)
			continue;
		if (brp->control == 0) {
			retval = cortex_a_bpwp_disable(&armv7a->dpm, brp->brpn);
			if (retval != ERROR_OK)
				return retval;
			brp->used = false;
			cortex_a->brp_num_available++;
			continue;
		}
		retval = cortex_a_bpwp_enable(&armv7a->dpm, brp->brpn,
				brp->value, brp->control);
		if (retval != ERROR_OK)
			return retval;
	}
	for (int i = 0; i < cortex_a->wrp_num; i++) {
		struct cortex_a_wrp *wrp = &cortex_a->wrp_list[i];
		if (!wrp->used)
			continue;
		if (wrp->control == 0) {
			retval = cortex_a_bpwp_disable(&armv7a->dpm, 16 + wrp->wrpn);
			if (retval != ERROR_OK)
				return retval;
			wrp->used = false;
			cortex_a->wrp_num_available++;
			continue;
		}
		retval = cortex_a_bpwp_enable(&armv7a->dpm, 16 + wrp->wrpn,
				wrp->value, wrp->control);
		if (retval != ERROR_OK)
			return retval;
	}

	if (target->semihosting && target->semihosting->is_active) {
		retval = armv7a->arm.setup_semihosting(target, 1);
		if (retval != ERROR_OK)
			return retval;
	}

	cortex_a->debug_access_restore_pending = false;
	return ERROR_OK;
}

static int cortex_a_init_debug_access(struct target *target)
{
	int retval = cortex_a_configure_debug_access(target);
	if (retval != ERROR_OK)
		return retval;

	return cortex_a_poll(target);
}

static int cortex_a_wait_instrcmpl(struct target *target, uint32_t *dscr, bool force)
{
	/* Waits until InstrCmpl_l becomes 1, indicating instruction is done.
	 * Writes final value of DSCR into *dscr. Pass force to force always
	 * reading DSCR at least once. */
	struct armv7a_common *armv7a = target_to_armv7a(target);
	int retval;

	if (force) {
		retval = mem_ap_read_atomic_u32(armv7a->arm.debug_ap,
				armv7a->debug_base + CPUDBG_DSCR, dscr);
		if (retval != ERROR_OK) {
			LOG_ERROR("Could not read DSCR register");
			return retval;
		}
	}

	retval = cortex_a_wait_dscr_bits(target, DSCR_INSTR_COMP, DSCR_INSTR_COMP, dscr);
	if (retval != ERROR_OK)
		LOG_ERROR("Error waiting for InstrCompl=1");
	return retval;
}

/* To reduce needless round-trips, pass in a pointer to the current
 * DSCR value.  Initialize it to zero if you just need to know the
 * value on return from this function; or DSCR_INSTR_COMP if you
 * happen to know that no instruction is pending.
 */
static int cortex_a_exec_opcode(struct target *target,
	uint32_t opcode, uint32_t *dscr_p)
{
	uint32_t dscr;
	int retval;
	struct armv7a_common *armv7a = target_to_armv7a(target);

	dscr = dscr_p ? *dscr_p : 0;

	LOG_DEBUG("exec opcode 0x%08" PRIx32, opcode);

	/* Wait for InstrCompl bit to be set */
	retval = cortex_a_wait_instrcmpl(target, dscr_p, false);
	if (retval != ERROR_OK)
		return retval;

	retval = mem_ap_write_u32(armv7a->arm.debug_ap,
			armv7a->debug_base + CPUDBG_ITR, opcode);
	if (retval != ERROR_OK)
		return retval;

	/* Wait for InstrCompl bit to be set */
	retval = cortex_a_wait_instrcmpl(target, &dscr, true);
	if (retval != ERROR_OK) {
		LOG_ERROR("Error waiting for cortex_a_exec_opcode");
		return retval;
	}

	if (dscr_p)
		*dscr_p = dscr;

	return retval;
}

/* Write to memory mapped registers directly with no cache or mmu handling */
static int cortex_a_dap_write_memap_register_u32(struct target *target,
	uint32_t address,
	uint32_t value)
{
	int retval;
	struct armv7a_common *armv7a = target_to_armv7a(target);

	retval = mem_ap_write_atomic_u32(armv7a->arm.debug_ap, address, value);

	return retval;
}

/*
 * Cortex-A implementation of Debug Programmer's Model
 *
 * NOTE the invariant:  these routines return with DSCR_INSTR_COMP set,
 * so there's no need to poll for it before executing an instruction.
 *
 * NOTE that in several of these cases the "stall" mode might be useful.
 * It'd let us queue a few operations together... prepare/finish might
 * be the places to enable/disable that mode.
 */

static inline struct cortex_a_common *dpm_to_a(struct arm_dpm *dpm)
{
	return container_of(dpm, struct cortex_a_common, armv7a_common.dpm);
}

static int cortex_a_write_dcc(struct cortex_a_common *a, uint32_t data)
{
	LOG_DEBUG("write DCC 0x%08" PRIx32, data);
	return mem_ap_write_u32(a->armv7a_common.arm.debug_ap,
			a->armv7a_common.debug_base + CPUDBG_DTRRX, data);
}

static int cortex_a_read_dcc(struct cortex_a_common *a, uint32_t *data,
	uint32_t *dscr_p)
{
	uint32_t dscr = DSCR_INSTR_COMP;
	int retval;

	if (dscr_p)
		dscr = *dscr_p;

	/* Wait for DTRRXfull */
	retval = cortex_a_wait_dscr_bits(a->armv7a_common.arm.target,
			DSCR_DTR_TX_FULL, DSCR_DTR_TX_FULL, &dscr);
	if (retval != ERROR_OK) {
		LOG_ERROR("Error waiting for read dcc");
		return retval;
	}

	retval = mem_ap_read_atomic_u32(a->armv7a_common.arm.debug_ap,
			a->armv7a_common.debug_base + CPUDBG_DTRTX, data);
	if (retval != ERROR_OK)
		return retval;
	/* LOG_DEBUG("read DCC 0x%08" PRIx32, *data); */

	if (dscr_p)
		*dscr_p = dscr;

	return retval;
}

static int cortex_a_dpm_prepare(struct arm_dpm *dpm)
{
	struct cortex_a_common *a = dpm_to_a(dpm);
	uint32_t dscr;
	int retval;

	/* set up invariant:  INSTR_COMP is set after ever DPM operation */
	retval = cortex_a_wait_instrcmpl(dpm->arm->target, &dscr, true);
	if (retval != ERROR_OK) {
		LOG_ERROR("Error waiting for dpm prepare");
		return retval;
	}

	/* this "should never happen" ... */
	if (dscr & DSCR_DTR_RX_FULL) {
		LOG_ERROR("DSCR_DTR_RX_FULL, dscr 0x%08" PRIx32, dscr);
		/* Clear DCCRX */
		retval = cortex_a_exec_opcode(
				a->armv7a_common.arm.target,
				ARMV4_5_MRC(14, 0, 0, 0, 5, 0),
				&dscr);
		if (retval != ERROR_OK)
			return retval;
	}

	return retval;
}

static int cortex_a_dpm_finish(struct arm_dpm *dpm)
{
	/* REVISIT what could be done here? */
	return ERROR_OK;
}

static int cortex_a_instr_write_data_dcc(struct arm_dpm *dpm,
	uint32_t opcode, uint32_t data)
{
	struct cortex_a_common *a = dpm_to_a(dpm);
	int retval;
	uint32_t dscr = DSCR_INSTR_COMP;

	retval = cortex_a_write_dcc(a, data);
	if (retval != ERROR_OK)
		return retval;

	return cortex_a_exec_opcode(
			a->armv7a_common.arm.target,
			opcode,
			&dscr);
}

static int cortex_a_instr_write_data_rt_dcc(struct arm_dpm *dpm,
	uint8_t rt, uint32_t data)
{
	struct cortex_a_common *a = dpm_to_a(dpm);
	uint32_t dscr = DSCR_INSTR_COMP;
	int retval;

	if (rt > 15)
		return ERROR_TARGET_INVALID;

	retval = cortex_a_write_dcc(a, data);
	if (retval != ERROR_OK)
		return retval;

	/* DCCRX to Rt, "MCR p14, 0, R0, c0, c5, 0", 0xEE000E15 */
	return cortex_a_exec_opcode(
			a->armv7a_common.arm.target,
			ARMV4_5_MRC(14, 0, rt, 0, 5, 0),
			&dscr);
}

static int cortex_a_instr_write_data_r0(struct arm_dpm *dpm,
	uint32_t opcode, uint32_t data)
{
	struct cortex_a_common *a = dpm_to_a(dpm);
	uint32_t dscr = DSCR_INSTR_COMP;
	int retval;

	retval = cortex_a_instr_write_data_rt_dcc(dpm, 0, data);
	if (retval != ERROR_OK)
		return retval;

	/* then the opcode, taking data from R0 */
	retval = cortex_a_exec_opcode(
			a->armv7a_common.arm.target,
			opcode,
			&dscr);

	return retval;
}

static int cortex_a_instr_cpsr_sync(struct arm_dpm *dpm)
{
	struct target *target = dpm->arm->target;
	uint32_t dscr = DSCR_INSTR_COMP;

	/* "Prefetch flush" after modifying execution status in CPSR */
	return cortex_a_exec_opcode(target,
			ARMV4_5_MCR(15, 0, 0, 7, 5, 4),
			&dscr);
}

static int cortex_a_instr_read_data_dcc(struct arm_dpm *dpm,
	uint32_t opcode, uint32_t *data)
{
	struct cortex_a_common *a = dpm_to_a(dpm);
	int retval;
	uint32_t dscr = DSCR_INSTR_COMP;

	/* the opcode, writing data to DCC */
	retval = cortex_a_exec_opcode(
			a->armv7a_common.arm.target,
			opcode,
			&dscr);
	if (retval != ERROR_OK)
		return retval;

	return cortex_a_read_dcc(a, data, &dscr);
}

static int cortex_a_instr_read_data_rt_dcc(struct arm_dpm *dpm,
	uint8_t rt, uint32_t *data)
{
	struct cortex_a_common *a = dpm_to_a(dpm);
	uint32_t dscr = DSCR_INSTR_COMP;
	int retval;

	if (rt > 15)
		return ERROR_TARGET_INVALID;

	retval = cortex_a_exec_opcode(
			a->armv7a_common.arm.target,
			ARMV4_5_MCR(14, 0, rt, 0, 5, 0),
			&dscr);
	if (retval != ERROR_OK)
		return retval;

	return cortex_a_read_dcc(a, data, &dscr);
}

static int cortex_a_instr_read_data_r0(struct arm_dpm *dpm,
	uint32_t opcode, uint32_t *data)
{
	struct cortex_a_common *a = dpm_to_a(dpm);
	uint32_t dscr = DSCR_INSTR_COMP;
	int retval;

	/* the opcode, writing data to R0 */
	retval = cortex_a_exec_opcode(
			a->armv7a_common.arm.target,
			opcode,
			&dscr);
	if (retval != ERROR_OK)
		return retval;

	/* write R0 to DCC */
	return cortex_a_instr_read_data_rt_dcc(dpm, 0, data);
}

static int cortex_a_bpwp_enable(struct arm_dpm *dpm, unsigned index_t,
	uint32_t addr, uint32_t control)
{
	struct cortex_a_common *a = dpm_to_a(dpm);
	uint32_t vr = a->armv7a_common.debug_base;
	uint32_t cr = a->armv7a_common.debug_base;
	int retval;

	switch (index_t) {
		case 0 ... 15:	/* breakpoints */
			vr += CPUDBG_BVR_BASE;
			cr += CPUDBG_BCR_BASE;
			break;
		case 16 ... 31:	/* watchpoints */
			vr += CPUDBG_WVR_BASE;
			cr += CPUDBG_WCR_BASE;
			index_t -= 16;
			break;
		default:
			return ERROR_FAIL;
	}
	vr += 4 * index_t;
	cr += 4 * index_t;

	LOG_DEBUG("A: bpwp enable, vr %08x cr %08x",
		(unsigned) vr, (unsigned) cr);

	retval = cortex_a_dap_write_memap_register_u32(dpm->arm->target,
			vr, addr);
	if (retval != ERROR_OK)
		return retval;
	retval = cortex_a_dap_write_memap_register_u32(dpm->arm->target,
			cr, control);
	return retval;
}

static int cortex_a_bpwp_disable(struct arm_dpm *dpm, unsigned index_t)
{
	struct cortex_a_common *a = dpm_to_a(dpm);
	uint32_t cr;

	switch (index_t) {
		case 0 ... 15:
			cr = a->armv7a_common.debug_base + CPUDBG_BCR_BASE;
			break;
		case 16 ... 31:
			cr = a->armv7a_common.debug_base + CPUDBG_WCR_BASE;
			index_t -= 16;
			break;
		default:
			return ERROR_FAIL;
	}
	cr += 4 * index_t;

	LOG_DEBUG("A: bpwp disable, cr %08x", (unsigned) cr);

	/* clear control register */
	return cortex_a_dap_write_memap_register_u32(dpm->arm->target, cr, 0);
}

static int cortex_a_dpm_setup(struct cortex_a_common *a, uint32_t didr)
{
	struct arm_dpm *dpm = &a->armv7a_common.dpm;
	int retval;

	dpm->arm = &a->armv7a_common.arm;
	dpm->didr = didr;

	dpm->prepare = cortex_a_dpm_prepare;
	dpm->finish = cortex_a_dpm_finish;

	dpm->instr_write_data_dcc = cortex_a_instr_write_data_dcc;
	dpm->instr_write_data_r0 = cortex_a_instr_write_data_r0;
	dpm->instr_cpsr_sync = cortex_a_instr_cpsr_sync;

	dpm->instr_read_data_dcc = cortex_a_instr_read_data_dcc;
	dpm->instr_read_data_r0 = cortex_a_instr_read_data_r0;

	dpm->bpwp_enable = cortex_a_bpwp_enable;
	dpm->bpwp_disable = cortex_a_bpwp_disable;

	retval = arm_dpm_setup(dpm);
	if (retval == ERROR_OK)
		retval = arm_dpm_initialize(dpm);

	return retval;
}
static struct target *get_cortex_a(struct target *target, int32_t coreid)
{
	struct target_list *head;

	foreach_smp_target(head, target->smp_targets) {
		struct target *curr = head->target;
		if ((curr->coreid == coreid) && (curr->state == TARGET_HALTED))
			return curr;
	}
	return target;
}
static int cortex_a_halt(struct target *target);

static int cortex_a_halt_smp(struct target *target)
{
	int retval = 0;
	struct target_list *head;

	foreach_smp_target(head, target->smp_targets) {
		struct target *curr = head->target;
		if ((curr != target) && (curr->state != TARGET_HALTED)
			&& target_was_examined(curr))
			retval += cortex_a_halt(curr);
	}
	return retval;
}

static int update_halt_gdb(struct target *target)
{
	struct target *gdb_target = NULL;
	struct target_list *head;
	struct target *curr;
	int retval = 0;

	if (target->gdb_service && target->gdb_service->core[0] == -1) {
		target->gdb_service->target = target;
		target->gdb_service->core[0] = target->coreid;
		retval += cortex_a_halt_smp(target);
	}

	if (target->gdb_service)
		gdb_target = target->gdb_service->target;

	foreach_smp_target(head, target->smp_targets) {
		curr = head->target;
		/* skip calling context */
		if (curr == target)
			continue;
		if (!target_was_examined(curr))
			continue;
		/* skip targets that were already halted */
		if (curr->state == TARGET_HALTED)
			continue;
		/* Skip gdb_target; it alerts GDB so has to be polled as last one */
		if (curr == gdb_target)
			continue;

		/* avoid recursion in cortex_a_poll() */
		curr->smp = 0;
		cortex_a_poll(curr);
		curr->smp = 1;
	}

	/* after all targets were updated, poll the gdb serving target */
	if (gdb_target && gdb_target != target)
		cortex_a_poll(gdb_target);
	return retval;
}

/*
 * Cortex-A Run control
 */

static int cortex_a_poll(struct target *target)
{
	int retval = ERROR_OK;
	uint32_t dscr;
	struct cortex_a_common *cortex_a = target_to_cortex_a(target);
	struct armv7a_common *armv7a = &cortex_a->armv7a_common;
	enum target_state prev_target_state = target->state;
	/*  toggle to another core is done by gdb as follow */
	/*  maint packet J core_id */
	/*  continue */
	/*  the next polling trigger an halt event sent to gdb */
	if ((target->state == TARGET_HALTED) && (target->smp) &&
		(target->gdb_service) &&
		(!target->gdb_service->target)) {
		target->gdb_service->target =
			get_cortex_a(target, target->gdb_service->core[1]);
		target_call_event_callbacks(target, TARGET_EVENT_HALTED);
		return retval;
	}
	if (target->semihosting && target->semihosting->is_active) {
		uint32_t prsr;
		retval = mem_ap_read_atomic_u32(armv7a->arm.debug_ap,
				armv7a->debug_base + CPUDBG_PRSR, &prsr);
		if (retval != ERROR_OK)
			return retval;

		if (prsr & PRSR_RESET_STATUS) {
			if (armv7a->arm.core_cache)
				register_cache_invalidate(armv7a->arm.core_cache);
			armv7a->armv7a_mmu.cached = 0;
			target->state = TARGET_RESET;
			return ERROR_OK;
		}
		if (!(prsr & PRSR_POWERUP_STATUS)) {
			/* Match examination: a powered-down core has no known state. */
			if (armv7a->arm.core_cache)
				register_cache_invalidate(armv7a->arm.core_cache);
			armv7a->armv7a_mmu.cached = 0;
			target->state = TARGET_UNKNOWN;
			return ERROR_TARGET_INIT_FAILED;
		}

		retval = mem_ap_read_atomic_u32(armv7a->arm.debug_ap,
				armv7a->debug_base + CPUDBG_DSCR, &dscr);
		if (retval != ERROR_OK)
			return retval;
		uint32_t vcr;
		retval = mem_ap_read_atomic_u32(armv7a->arm.debug_ap,
				armv7a->debug_base + CPUDBG_VCR, &vcr);
		if (retval != ERROR_OK)
			return retval;

		uint32_t mask = armv7a_semihosting_vcr_mask(target);
		bool reset_seen = (prsr & PRSR_STICKY_RESET_STATUS) ||
				prev_target_state == TARGET_RESET;
		bool controls_lost = (vcr & mask) != mask || !(dscr & DSCR_HALT_DBG_MODE);
		if (reset_seen || controls_lost || cortex_a->debug_access_restore_pending) {
			LOG_DEBUG("%s: restoring debug access (reset=%d, controls lost=%d)",
					target_name(target), reset_seen, controls_lost);
			/* A cleared VCR alone does not invalidate a saved halted context. */
			if (reset_seen || prev_target_state != TARGET_HALTED ||
					DSCR_RUN_MODE(dscr) != (DSCR_CORE_HALTED | DSCR_CORE_RESTARTED)) {
				if (armv7a->arm.core_cache)
					register_cache_invalidate(armv7a->arm.core_cache);
				armv7a->armv7a_mmu.cached = 0;
			}
			if (reset_seen) {
				target->state = TARGET_RESET;
				prev_target_state = TARGET_RESET;
			}
			retval = cortex_a_configure_debug_access(target);
			if (retval != ERROR_OK)
				return retval;
			/* Restoring a breakpoint may have halted a previously running core. */
			retval = mem_ap_read_atomic_u32(armv7a->arm.debug_ap,
					armv7a->debug_base + CPUDBG_DSCR, &dscr);
			if (retval != ERROR_OK)
				return retval;
		}
	} else {
		retval = mem_ap_read_atomic_u32(armv7a->arm.debug_ap,
				armv7a->debug_base + CPUDBG_DSCR, &dscr);
		if (retval != ERROR_OK)
			return retval;
	}
	cortex_a->cpudbg_dscr = dscr;

	if (DSCR_RUN_MODE(dscr) == (DSCR_CORE_HALTED | DSCR_CORE_RESTARTED)) {
		if (prev_target_state != TARGET_HALTED) {
			/* We have a halting debug event */
			LOG_DEBUG("Target halted");
			target->state = TARGET_HALTED;

			retval = cortex_a_debug_entry(target);
			if (retval != ERROR_OK)
				return retval;

			if (target->smp) {
				retval = update_halt_gdb(target);
				if (retval != ERROR_OK)
					return retval;
			}

			if (prev_target_state == TARGET_DEBUG_RUNNING) {
				target_call_event_callbacks(target, TARGET_EVENT_DEBUG_HALTED);
			} else { /* prev_target_state is RUNNING, UNKNOWN or RESET */
				if (arm_semihosting(target, &retval) != 0)
					return retval;

				target_call_event_callbacks(target,
					TARGET_EVENT_HALTED);
			}
		}
	} else
		target->state = TARGET_RUNNING;

	return retval;
}

static int cortex_a_halt(struct target *target)
{
	int retval;
	uint32_t dscr;
	struct armv7a_common *armv7a = target_to_armv7a(target);

	/*
	 * Tell the core to be halted by writing DRCR with 0x1
	 * and then wait for the core to be halted.
	 */
	retval = mem_ap_write_atomic_u32(armv7a->arm.debug_ap,
			armv7a->debug_base + CPUDBG_DRCR, DRCR_HALT);
	if (retval != ERROR_OK)
		return retval;

	dscr = 0; /* force read of dscr */
	retval = cortex_a_wait_dscr_bits(target, DSCR_CORE_HALTED,
			DSCR_CORE_HALTED, &dscr);
	if (retval != ERROR_OK) {
		LOG_ERROR("Error waiting for halt");
		return retval;
	}

	target->debug_reason = DBG_REASON_DBGRQ;

	return ERROR_OK;
}

static int cortex_a_internal_restore(struct target *target, int current,
	target_addr_t *address, int handle_breakpoints, int debug_execution)
{
	struct armv7a_common *armv7a = target_to_armv7a(target);
	struct arm *arm = &armv7a->arm;
	int retval;
	uint32_t resume_pc;

	if (!debug_execution)
		target_free_all_working_areas(target);

#if 0
	if (debug_execution) {
		/* Disable interrupts */
		/* We disable interrupts in the PRIMASK register instead of
		 * masking with C_MASKINTS,
		 * This is probably the same issue as Cortex-M3 Errata 377493:
		 * C_MASKINTS in parallel with disabled interrupts can cause
		 * local faults to not be taken. */
		buf_set_u32(armv7m->core_cache->reg_list[ARMV7M_PRIMASK].value, 0, 32, 1);
		armv7m->core_cache->reg_list[ARMV7M_PRIMASK].dirty = true;
		armv7m->core_cache->reg_list[ARMV7M_PRIMASK].valid = true;

		/* Make sure we are in Thumb mode */
		buf_set_u32(armv7m->core_cache->reg_list[ARMV7M_XPSR].value, 0, 32,
			buf_get_u32(armv7m->core_cache->reg_list[ARMV7M_XPSR].value, 0,
			32) | (1 << 24));
		armv7m->core_cache->reg_list[ARMV7M_XPSR].dirty = true;
		armv7m->core_cache->reg_list[ARMV7M_XPSR].valid = true;
	}
#endif

	/* current = 1: continue on current pc, otherwise continue at <address> */
	resume_pc = buf_get_u32(arm->pc->value, 0, 32);
	if (!current)
		resume_pc = *address;
	else
		*address = resume_pc;

	/* Make sure that the Armv7 gdb thumb fixups does not
	 * kill the return address
	 */
	switch (arm->core_state) {
		case ARM_STATE_ARM:
			resume_pc &= 0xFFFFFFFC;
			break;
		case ARM_STATE_THUMB:
		case ARM_STATE_THUMB_EE:
			/* When the return address is loaded into PC
			 * bit 0 must be 1 to stay in Thumb state
			 */
			resume_pc |= 0x1;
			break;
		case ARM_STATE_JAZELLE:
			LOG_ERROR("How do I resume into Jazelle state??");
			return ERROR_FAIL;
		case ARM_STATE_AARCH64:
			LOG_ERROR("Shouldn't be in AARCH64 state");
			return ERROR_FAIL;
	}
	LOG_DEBUG("resume pc = 0x%08" PRIx32, resume_pc);
	buf_set_u32(arm->pc->value, 0, 32, resume_pc);
	arm->pc->dirty = true;
	arm->pc->valid = true;

	/* restore dpm_mode at system halt */
	retval = arm_dpm_modeswitch(&armv7a->dpm, ARM_MODE_ANY);
	if (retval != ERROR_OK)
		return retval;
	/* Restore CP15 before the register context, since the restore uses
	 * r0. */
	retval = cortex_a_restore_cp15_control_reg(target);
	if (retval != ERROR_OK)
		return retval;
	retval = cortex_a_restore_context(target, handle_breakpoints);

#if 0
	/* the front-end may request us not to handle breakpoints */
	if (handle_breakpoints) {
		/* Single step past breakpoint at current address */
		breakpoint = breakpoint_find(target, resume_pc);
		if (breakpoint) {
			LOG_DEBUG("unset breakpoint at 0x%8.8x", breakpoint->address);
			cortex_m3_unset_breakpoint(target, breakpoint);
			cortex_m3_single_step_core(target);
			cortex_m3_set_breakpoint(target, breakpoint);
		}
	}

#endif
	return retval;
}

static int cortex_a_internal_restart(struct target *target)
{
	struct armv7a_common *armv7a = target_to_armv7a(target);
	struct arm *arm = &armv7a->arm;
	int retval;
	uint32_t dscr;
	/*
	 * * Restart core and wait for it to be started.  Clear ITRen and sticky
	 * * exception flags: see ARMv7 ARM, C5.9.
	 *
	 * REVISIT: for single stepping, we probably want to
	 * disable IRQs by default, with optional override...
	 */

	retval = mem_ap_read_atomic_u32(armv7a->arm.debug_ap,
			armv7a->debug_base + CPUDBG_DSCR, &dscr);
	if (retval != ERROR_OK)
		return retval;

	if ((dscr & DSCR_INSTR_COMP) == 0)
		LOG_ERROR("DSCR InstrCompl must be set before leaving debug!");

	retval = mem_ap_write_atomic_u32(armv7a->arm.debug_ap,
			armv7a->debug_base + CPUDBG_DSCR, dscr & ~DSCR_ITR_EN);
	if (retval != ERROR_OK)
		return retval;

	retval = mem_ap_write_atomic_u32(armv7a->arm.debug_ap,
			armv7a->debug_base + CPUDBG_DRCR, DRCR_RESTART |
			DRCR_CLEAR_EXCEPTIONS);
	if (retval == ERROR_OK) {
		dscr = 0; /* force read of dscr */
		retval = cortex_a_wait_dscr_bits(target, DSCR_CORE_RESTARTED,
				DSCR_CORE_RESTARTED, &dscr);
	}
	/* A failed restart transaction can still have reached the core. */
	target->state = retval == ERROR_OK ? TARGET_RUNNING : TARGET_UNKNOWN;
	target->debug_reason = retval == ERROR_OK ? DBG_REASON_NOTHALTED :
		DBG_REASON_UNDEFINED;
	register_cache_invalidate(arm->core_cache);
	if (retval != ERROR_OK)
		LOG_TARGET_ERROR(target, "could not confirm core restart");
	return retval;
}

static bool cortex_a_smp_halted_peer(struct target *target, struct target *peer)
{
	return target != peer && peer->state == TARGET_HALTED &&
		target_was_examined(peer);
}

static int cortex_a_resume_allowed(struct target *target)
{
	if (target_to_cortex_a(target)->debug_write_uncertain) {
		LOG_TARGET_ERROR(target, "debug write restoration is "
			"unconfirmed; refusing resume");
		return ERROR_FAIL;
	}
	return ERROR_OK;
}

static int cortex_a_resume(struct target *target, int current,
	target_addr_t address, int handle_breakpoints, int debug_execution)
{
	int retval = cortex_a_resume_allowed(target);
	if (retval != ERROR_OK)
		return retval;
	/* dummy resume for smp toggle in order to reduce gdb impact  */
	if (target->smp && target->gdb_service && target->gdb_service->core[1]
		!= -1) {
		/*   simulate a start and halt of target */
		target->gdb_service->target = NULL;
		target->gdb_service->core[0] = target->gdb_service->core[1];
		/*  fake resume at next poll we play the  target core[1], see poll*/
		target_call_event_callbacks(target, TARGET_EVENT_RESUMED);
		return 0;
	}
	struct target_list *head;
	if (target->smp) {
		foreach_smp_target(head, target->smp_targets) {
			if (!cortex_a_smp_halted_peer(target, head->target))
				continue;
			retval = cortex_a_resume_allowed(head->target);
			if (retval != ERROR_OK)
				return retval;
		}
	}
	retval = cortex_a_internal_restore(target, current, &address,
		handle_breakpoints, debug_execution);
	if (retval != ERROR_OK)
		return retval;
	if (target->smp) {
		/* Restore every halted peer before any member of the group
		 * restarts. */
		foreach_smp_target(head, target->smp_targets) {
			target_addr_t peer_pc;
			if (!cortex_a_smp_halted_peer(target, head->target))
				continue;
			retval = cortex_a_internal_restore(head->target, 1,
				&peer_pc, handle_breakpoints, 0);
			if (retval != ERROR_OK)
				return retval;
		}
		if (target->gdb_service)
			target->gdb_service->core[0] = -1;
		foreach_smp_target(head, target->smp_targets) {
			if (!cortex_a_smp_halted_peer(target, head->target))
				continue;
			retval = cortex_a_internal_restart(head->target);
			if (retval != ERROR_OK)
				return retval;
		}
	}
	retval = cortex_a_internal_restart(target);
	if (retval != ERROR_OK)
		return retval;

	if (!debug_execution) {
		target->state = TARGET_RUNNING;
		target_call_event_callbacks(target, TARGET_EVENT_RESUMED);
		LOG_DEBUG("target resumed at " TARGET_ADDR_FMT, address);
	} else {
		target->state = TARGET_DEBUG_RUNNING;
		target_call_event_callbacks(target, TARGET_EVENT_DEBUG_RESUMED);
		LOG_DEBUG("target debug resumed at " TARGET_ADDR_FMT, address);
	}

	return ERROR_OK;
}

static int cortex_a_debug_entry(struct target *target)
{
	uint32_t dscr;
	int retval = ERROR_OK;
	struct cortex_a_common *cortex_a = target_to_cortex_a(target);
	struct armv7a_common *armv7a = target_to_armv7a(target);
	struct arm *arm = &armv7a->arm;

	LOG_DEBUG("dscr = 0x%08" PRIx32, cortex_a->cpudbg_dscr);

	/* REVISIT surely we should not re-read DSCR !! */
	retval = mem_ap_read_atomic_u32(armv7a->arm.debug_ap,
			armv7a->debug_base + CPUDBG_DSCR, &dscr);
	if (retval != ERROR_OK)
		return retval;

	/* REVISIT see A TRM 12.11.4 steps 2..3 -- make sure that any
	 * imprecise data aborts get discarded by issuing a Data
	 * Synchronization Barrier:  ARMV4_5_MCR(15, 0, 0, 7, 10, 4).
	 */

	/* Enable the ITR execution once we are in debug mode */
	dscr |= DSCR_ITR_EN;
	retval = mem_ap_write_atomic_u32(armv7a->arm.debug_ap,
			armv7a->debug_base + CPUDBG_DSCR, dscr);
	if (retval != ERROR_OK)
		return retval;

	/* Examine debug reason */
	arm_dpm_report_dscr(&armv7a->dpm, cortex_a->cpudbg_dscr);

	/* save address of instruction that triggered the watchpoint? */
	if (target->debug_reason == DBG_REASON_WATCHPOINT) {
		uint32_t wfar;

		retval = mem_ap_read_atomic_u32(armv7a->arm.debug_ap,
				armv7a->debug_base + CPUDBG_WFAR,
				&wfar);
		if (retval != ERROR_OK)
			return retval;
		arm_dpm_report_wfar(&armv7a->dpm, wfar);
	}

	/* First load register accessible through core debug port */
	retval = arm_dpm_read_current_registers(&armv7a->dpm);
	if (retval != ERROR_OK)
		return retval;

	if (arm->spsr) {
		/* read SPSR */
		retval = arm_dpm_read_reg(&armv7a->dpm, arm->spsr, 17);
		if (retval != ERROR_OK)
			return retval;
	}

#if 0
/* TODO, Move this */
	uint32_t cp15_control_register, cp15_cacr, cp15_nacr;
	cortex_a_read_cp(target, &cp15_control_register, 15, 0, 1, 0, 0);
	LOG_DEBUG("cp15_control_register = 0x%08x", cp15_control_register);

	cortex_a_read_cp(target, &cp15_cacr, 15, 0, 1, 0, 2);
	LOG_DEBUG("cp15 Coprocessor Access Control Register = 0x%08x", cp15_cacr);

	cortex_a_read_cp(target, &cp15_nacr, 15, 0, 1, 1, 2);
	LOG_DEBUG("cp15 Nonsecure Access Control Register = 0x%08x", cp15_nacr);
#endif

	/* Are we in an exception handler */
/*	armv4_5->exception_number = 0; */
	if (armv7a->post_debug_entry) {
		retval = armv7a->post_debug_entry(target);
		if (retval != ERROR_OK)
			return retval;
	}

	return retval;
}

/* CPACR's CP10 and CP11 access fields, which together cover the FPU. */
#define CPACR_CP10_CP11		(0xfU << 20)

/* FPEXC.EN: the FPU is enabled. */
#define FPEXC_EN		(1U << 30)

/*
 * Issues one instruction that leaves its result in r0 and reports whether the
 * core refused it as undefined. An undefined instruction in debug state does
 * nothing but set the sticky Undefined flag in DBGDSCR, so the transfer that
 * follows it would otherwise hand back whatever r0 last held. The sticky flags
 * are cleared first, so that one left behind by an earlier instruction is not
 * taken for this one's, and again afterwards.
 */
static int cortex_a_read_r0_checked(struct target *target, uint32_t opcode,
		uint32_t *value, bool *undefined)
{
	struct armv7a_common *armv7a = target_to_armv7a(target);
	uint32_t dscr;
	int retval;

	retval = mem_ap_write_atomic_u32(armv7a->arm.debug_ap,
			armv7a->debug_base + CPUDBG_DRCR, DRCR_CLEAR_EXCEPTIONS);
	if (retval == ERROR_OK)
		retval = armv7a->arm.dpm->instr_read_data_r0(armv7a->arm.dpm,
				opcode, value);
	if (retval == ERROR_OK)
		retval = mem_ap_read_atomic_u32(armv7a->arm.debug_ap,
				armv7a->debug_base + CPUDBG_DSCR, &dscr);
	if (retval != ERROR_OK)
		return retval;

	*undefined = (dscr & DSCR_STICKY_UNDEFINED) != 0;
	if (*undefined)
		retval = mem_ap_write_atomic_u32(armv7a->arm.debug_ap,
				armv7a->debug_base + CPUDBG_DRCR, DRCR_CLEAR_EXCEPTIONS);

	return retval;
}

/*
 * Tells a core without an FPU from one whose FPU software has not enabled,
 * once VMRS has been refused. The CP10 and CP11 fields of CPACR read as zero
 * whatever is written to them when there is no FPU, so a write and a read
 * back answer the question. CPACR is put back before the target can run.
 */
static int cortex_a_vfp_present(struct target *target, bool *present)
{
	struct arm *arm = &target_to_armv7a(target)->arm;
	uint32_t cpacr, probe = 0;
	int retval, restore;

	/* MRC/MCR p15, 0, <Rt>, c1, c0, 2: CPACR */
	retval = arm->mrc(target, 15, 0, 2, 1, 0, &cpacr);
	if (retval != ERROR_OK)
		return retval;

	if (cpacr & CPACR_CP10_CP11) {
		*present = true;
		return ERROR_OK;
	}

	retval = arm->mcr(target, 15, 0, 2, 1, 0, cpacr | CPACR_CP10_CP11);
	if (retval == ERROR_OK)
		retval = arm->mrc(target, 15, 0, 2, 1, 0, &probe);
	restore = arm->mcr(target, 15, 0, 2, 1, 0, cpacr);
	if (retval == ERROR_OK)
		retval = restore;
	if (retval != ERROR_OK)
		return retval;

	*present = (probe & CPACR_CP10_CP11) != 0;

	return ERROR_OK;
}

/*
 * Decides at every debug entry whether the floating point registers can be
 * read at this halt. Whether the core has an FPU, and how many D registers, is
 * checked once against MVFR0. That can only be read by executing VMRS, which
 * needs the core halted, so it happens here rather than at examine time, where
 * the register cache was built. Whether the FPU can be used is checked at
 * every debug entry instead: a reset disables it and so can software, and
 * MVFR0 stays readable while FPEXC.EN is clear, so only FPEXC tells. The
 * floating point registers stay in the cache, and in the list GDB is given,
 * whatever this finds: GDB keeps the register set it was told about when it
 * connected. While the FPU cannot be used they read as zero instead. Never
 * fails the caller: halting has to work whatever this finds.
 */
static void cortex_a_check_vfp(struct target *target)
{
	struct cortex_a_common *cortex_a = target_to_cortex_a(target);
	struct arm *arm = &cortex_a->armv7a_common.arm;
	unsigned int declared = arm->arm_vfp_d16 ? 16 : 32;
	unsigned int dregs;
	uint32_t mvfr0, fpexc;
	bool undefined, present, usable;

	if (arm->arm_vfp_version == ARM_VFP_DISABLED)
		return;

	if (!cortex_a->vfp_checked) {
		if (cortex_a_read_r0_checked(target, ARMV4_5_VMRS_MVFR0(0),
				&mvfr0, &undefined) != ERROR_OK)
			return;

		if (undefined) {
			if (cortex_a_vfp_present(target, &present) != ERROR_OK)
				return;

			/* Present but not enabled yet: ask MVFR0 again next time. */
			if (present) {
				arm->arm_vfp_inaccessible = true;
				goto report;
			}

			dregs = 0;
		} else {
			/* MVFR0[3:0]: 0 none, 1 sixteen D registers, 2 thirty-two */
			switch (mvfr0 & 0xf) {
			case 1:
				dregs = 16;
				break;
			case 2:
				dregs = 32;
				break;
			default:
				dregs = 0;
				break;
			}
			LOG_TARGET_DEBUG(target, "MVFR0 %8.8" PRIx32 ", %u double-precision registers",
				mvfr0, dregs);
		}

		cortex_a->vfp_checked = true;
		cortex_a->vfp_absent = (dregs == 0);

		if (dregs == 0) {
			LOG_TARGET_INFO(target, "no floating point unit, its registers read as zero");
		} else if (dregs > declared) {
			LOG_TARGET_INFO(target, "core has %u double-precision registers, only d0..d%u are shown",
				dregs, declared - 1);
		} else if (dregs < declared) {
			LOG_TARGET_WARNING(target, "core has %u double-precision registers, d%u..d%u will not read",
				dregs, dregs, declared - 1);
		}
	}

	if (cortex_a->vfp_absent) {
		arm->arm_vfp_inaccessible = true;
		return;
	}

	/*
	 * FPEXC can be read with EN clear, so a refusal here means CPACR denies
	 * CP10 and CP11 at the moment. A transport error keeps the previous
	 * verdict.
	 */
	if (cortex_a_read_r0_checked(target, ARMV4_5_VMRS_FPEXC(0),
			&fpexc, &undefined) != ERROR_OK)
		return;

	usable = !undefined && (fpexc & FPEXC_EN);
	if (usable == !arm->arm_vfp_inaccessible)
		return;

	arm->arm_vfp_inaccessible = !usable;
	LOG_TARGET_DEBUG(target, "floating point unit %s, FPEXC %8.8" PRIx32 "%s",
		usable ? "usable" : "not usable", fpexc, undefined ? " (refused)" : "");
	if (usable)
		return;

report:
	if (!cortex_a->vfp_off_reported)
		LOG_TARGET_INFO(target, "floating point unit not enabled, "
			"its registers read as zero until it is");
	cortex_a->vfp_off_reported = true;
}

static int cortex_a_post_debug_entry(struct target *target)
{
	struct cortex_a_common *cortex_a = target_to_cortex_a(target);
	struct armv7a_common *armv7a = &cortex_a->armv7a_common;
	int retval;

	cortex_a_check_vfp(target);

	/* MRC p15,0,<Rt>,c1,c0,0 ; Read CP15 System Control Register */
	retval = armv7a->arm.mrc(target, 15,
			0, 0,	/* op1, op2 */
			1, 0,	/* CRn, CRm */
			&cortex_a->cp15_control_reg);
	if (retval != ERROR_OK)
		return retval;
	LOG_DEBUG("cp15_control_reg: %8.8" PRIx32, cortex_a->cp15_control_reg);
	cortex_a->cp15_control_reg_curr = cortex_a->cp15_control_reg;

	if (!armv7a->is_armv7r)
		armv7a_read_ttbcr(target);

	if (armv7a->armv7a_mmu.armv7a_cache.info == -1)
		armv7a_identify_cache(target);

	if (armv7a->is_armv7r) {
		armv7a->armv7a_mmu.mmu_enabled = 0;
	} else {
		armv7a->armv7a_mmu.mmu_enabled =
			(cortex_a->cp15_control_reg & 0x1U) ? 1 : 0;
	}
	armv7a->armv7a_mmu.armv7a_cache.d_u_cache_enabled =
		(cortex_a->cp15_control_reg & 0x4U) ? 1 : 0;
	armv7a->armv7a_mmu.armv7a_cache.i_cache_enabled =
		(cortex_a->cp15_control_reg & 0x1000U) ? 1 : 0;
	cortex_a->curr_mode = armv7a->arm.core_mode;

	/* switch to SVC mode to read DACR */
	arm_dpm_modeswitch(&armv7a->dpm, ARM_MODE_SVC);
	armv7a->arm.mrc(target, 15,
			0, 0, 3, 0,
			&cortex_a->cp15_dacr_reg);

	LOG_DEBUG("cp15_dacr_reg: %8.8" PRIx32,
			cortex_a->cp15_dacr_reg);

	arm_dpm_modeswitch(&armv7a->dpm, ARM_MODE_ANY);
	return ERROR_OK;
}

static int cortex_a_set_dscr_bits(struct target *target,
		unsigned long bit_mask, unsigned long value)
{
	struct armv7a_common *armv7a = target_to_armv7a(target);
	uint32_t dscr;

	/* Read DSCR */
	int retval = mem_ap_read_atomic_u32(armv7a->arm.debug_ap,
			armv7a->debug_base + CPUDBG_DSCR, &dscr);
	if (retval != ERROR_OK)
		return retval;

	/* clear bitfield */
	dscr &= ~bit_mask;
	/* put new value */
	dscr |= value & bit_mask;

	/* write new DSCR */
	retval = mem_ap_write_atomic_u32(armv7a->arm.debug_ap,
			armv7a->debug_base + CPUDBG_DSCR, dscr);
	return retval;
}

static int cortex_a_step(struct target *target, int current, target_addr_t address,
	int handle_breakpoints)
{
	struct cortex_a_common *cortex_a = target_to_cortex_a(target);
	struct armv7a_common *armv7a = target_to_armv7a(target);
	struct arm *arm = &armv7a->arm;
	struct breakpoint *breakpoint = NULL;
	struct breakpoint stepbreakpoint;
	struct reg *r;
	int retval;

	if (target->state != TARGET_HALTED) {
		LOG_WARNING("target not halted");
		return ERROR_TARGET_NOT_HALTED;
	}

	/* current = 1: continue on current pc, otherwise continue at <address> */
	r = arm->pc;
	if (!current)
		buf_set_u32(r->value, 0, 32, address);
	else
		address = buf_get_u32(r->value, 0, 32);

	/* The front-end may request us not to handle breakpoints.
	 * But since Cortex-A uses breakpoint for single step,
	 * we MUST handle breakpoints.
	 */
	handle_breakpoints = 1;
	if (handle_breakpoints) {
		breakpoint = breakpoint_find(target, address);
		if (breakpoint)
			cortex_a_unset_breakpoint(target, breakpoint);
	}

	/* Setup single step breakpoint */
	stepbreakpoint.address = address;
	stepbreakpoint.asid = 0;
	stepbreakpoint.length = (arm->core_state == ARM_STATE_THUMB)
		? 2 : 4;
	stepbreakpoint.type = BKPT_HARD;
	stepbreakpoint.is_set = false;

	/* Disable interrupts during single step if requested */
	if (cortex_a->isrmasking_mode == CORTEX_A_ISRMASK_ON) {
		retval = cortex_a_set_dscr_bits(target, DSCR_INT_DIS, DSCR_INT_DIS);
		if (retval != ERROR_OK)
			return retval;
	}

	/* Break on IVA mismatch */
	cortex_a_set_breakpoint(target, &stepbreakpoint, 0x04);

	target->debug_reason = DBG_REASON_SINGLESTEP;

	retval = cortex_a_resume(target, 1, address, 0, 0);
	if (retval != ERROR_OK)
		goto out;

	int64_t then = timeval_ms();
	while (target->state != TARGET_HALTED) {
		retval = cortex_a_poll(target);
		if (retval != ERROR_OK)
			goto out;
		if (target->state == TARGET_HALTED)
			break;
		if (timeval_ms() > then + 1000) {
			LOG_ERROR("timeout waiting for target halt");
			retval = ERROR_FAIL;
			goto out;
		}
	}

out:
	/*
	 * The step breakpoint occupies one of the comparators the front end
	 * hands out, so it has to be given back however this returns. A step
	 * that does not arrive, which is what a target sitting in a tight loop
	 * or waiting on something external looks like, would otherwise retire
	 * a comparator for the life of the process, and the breakpoint the
	 * caller unset to make room is still unset.
	 */
	cortex_a_unset_breakpoint(target, &stepbreakpoint);

	if (retval != ERROR_OK) {
		/*
		 * A step that did not arrive leaves the core running, and a
		 * software breakpoint cannot be written back into a running
		 * core's memory. Say so, since the front end still lists it.
		 */
		if (breakpoint && cortex_a_set_breakpoint(target, breakpoint, 0) != ERROR_OK)
			LOG_TARGET_WARNING(target, "breakpoint at " TARGET_ADDR_FMT
				" could not be re-armed after the failed step and is not active",
				breakpoint->address);

		return retval;
	}

	/* Re-enable interrupts if they were disabled */
	if (cortex_a->isrmasking_mode == CORTEX_A_ISRMASK_ON) {
		retval = cortex_a_set_dscr_bits(target, DSCR_INT_DIS, 0);
		if (retval != ERROR_OK)
			return retval;
	}


	target->debug_reason = DBG_REASON_BREAKPOINT;

	if (breakpoint)
		cortex_a_set_breakpoint(target, breakpoint, 0);

	if (target->state != TARGET_HALTED)
		LOG_DEBUG("target stepped");

	return ERROR_OK;
}

static int cortex_a_restore_context(struct target *target, bool bpwp)
{
	struct armv7a_common *armv7a = target_to_armv7a(target);

	LOG_DEBUG(" ");

	if (armv7a->pre_restore_context)
		armv7a->pre_restore_context(target);

	return arm_dpm_write_dirty_registers(&armv7a->dpm, bpwp);
}

/*
 * Cortex-A Breakpoint and watchpoint functions
 */

/* Setup hardware Breakpoint Register Pair */
/*
 * Gives back a comparator whose programming failed part of the way, so the
 * pair can be handed out again. BCR is cleared first so that a pair written
 * as far as its value register cannot match. If that write fails too, the
 * pair may still be armed, so it stays reserved rather than be handed to a
 * breakpoint that would share it. Its recorded control is zeroed, so
 * debug-access restoration disables it instead of re-arming it, and it is
 * taken out of the available count until that restoration hands it back.
 * Callers are failed set paths, which have not yet claimed the pair.
 */
static void cortex_a_release_brp(struct target *target, int brp_i)
{
	struct cortex_a_common *cortex_a = target_to_cortex_a(target);
	struct armv7a_common *armv7a = &cortex_a->armv7a_common;
	struct cortex_a_brp *brp = &cortex_a->brp_list[brp_i];

	brp->value = 0;
	brp->control = 0;
	if (cortex_a_dap_write_memap_register_u32(target, armv7a->debug_base
			+ CPUDBG_BCR_BASE + 4 * brp->brpn, 0) != ERROR_OK) {
		LOG_TARGET_WARNING(target, "breakpoint register pair %d could not be "
			"cleared and stays reserved", brp_i);
		cortex_a->brp_num_available--;
		return;
	}

	brp->used = false;
}

/* The watchpoint counterpart of cortex_a_release_brp(). */
static void cortex_a_release_wrp(struct target *target, int wrp_i)
{
	struct cortex_a_common *cortex_a = target_to_cortex_a(target);
	struct armv7a_common *armv7a = &cortex_a->armv7a_common;
	struct cortex_a_wrp *wrp = &cortex_a->wrp_list[wrp_i];

	wrp->value = 0;
	wrp->control = 0;
	if (cortex_a_dap_write_memap_register_u32(target, armv7a->debug_base
			+ CPUDBG_WCR_BASE + 4 * wrp->wrpn, 0) != ERROR_OK) {
		LOG_TARGET_WARNING(target, "watchpoint register pair %d could not be "
			"cleared and stays reserved", wrp_i);
		cortex_a->wrp_num_available--;
		return;
	}

	wrp->used = false;
}

static int cortex_a_sync_breakpoint(struct target *target, target_addr_t addr,
		uint32_t len)
{
	struct armv7a_common *armv7a = target_to_armv7a(target);
	struct armv7a_cache_common *cache = &armv7a->armv7a_mmu.armv7a_cache;
	int dc = ERROR_OK;
	int ic = ERROR_OK;
	if (cache->d_u_cache_enabled)
		dc = armv7a_l1_d_cache_inval_virt(target, addr, len);
	if (cache->i_cache_enabled)
		ic = armv7a_l1_i_cache_inval_virt(target, addr, len);
	return dc == ERROR_OK ? ic : dc;
}

static int cortex_a_store_breakpoint(struct target *target,
	const struct breakpoint *bp,
	const uint8_t *bytes)
{
	struct cortex_a_common *cortex_a = target_to_cortex_a(target);
	struct armv7a_common *armv7a = target_to_armv7a(target);
	target_addr_t addr = bp->address & ~((target_addr_t)1);
	int rc = ERROR_OK;
	if (armv7a->is_armv7r ||
		!armv7a->armv7a_mmu.armv7a_cache.auto_cache_enabled)
		rc = armv7a_cache_flush_virt(target, addr, bp->length);
	if (armv7a->is_armv7r && rc != ERROR_OK)
		return rc;
	cortex_a->breakpoint_store = armv7a->is_armv7r;
	rc = target_write_memory(target, addr, bp->length, 1, bytes);
	cortex_a->breakpoint_store = false;
	if (rc != ERROR_OK)
		return rc;
	int sync = cortex_a_sync_breakpoint(target, addr, bp->length);
	return armv7a->is_armv7r ? sync : ERROR_OK;
}

static int cortex_a_verify_breakpoint(struct target *target,
	const struct breakpoint *bp,
	const uint8_t *bytes)
{
	uint8_t back[4];
	int rc = target_read_memory(target, bp->address & ~((target_addr_t)1),
		bp->length, 1, back);
	if (rc != ERROR_OK)
		return rc;
	return memcmp(back, bytes, bp->length) ? ERROR_FAIL : ERROR_OK;
}

static int cortex_a_set_breakpoint(struct target *target,
	struct breakpoint *breakpoint, uint8_t matchmode)
{
	int retval;
	int brp_i = 0;
	uint32_t control;
	uint8_t byte_addr_select = 0x0F;
	struct cortex_a_common *cortex_a = target_to_cortex_a(target);
	struct armv7a_common *armv7a = &cortex_a->armv7a_common;
	struct cortex_a_brp *brp_list = cortex_a->brp_list;

	if (breakpoint->is_set) {
		LOG_WARNING("breakpoint already set");
		return ERROR_OK;
	}

	if (breakpoint->type == BKPT_HARD) {
		while ((brp_i < cortex_a->brp_num) && brp_list[brp_i].used)
			brp_i++;
		if (brp_i >= cortex_a->brp_num) {
			LOG_ERROR("ERROR Can not find free Breakpoint Register Pair");
			return ERROR_TARGET_RESOURCE_NOT_AVAILABLE;
		}
		breakpoint_hw_set(breakpoint, brp_i);
		if (breakpoint->length == 2)
			byte_addr_select = (3 << (breakpoint->address & 0x02));
		control = ((matchmode & 0x7) << 20)
			| (byte_addr_select << 5)
			| (3 << 1) | 1;
		brp_list[brp_i].used = true;
		brp_list[brp_i].value = (breakpoint->address & 0xFFFFFFFC);
		brp_list[brp_i].control = control;
		retval = cortex_a_dap_write_memap_register_u32(target, armv7a->debug_base
				+ CPUDBG_BVR_BASE + 4 * brp_list[brp_i].brpn,
				brp_list[brp_i].value);
		if (retval == ERROR_OK)
			retval = cortex_a_dap_write_memap_register_u32(target, armv7a->debug_base
					+ CPUDBG_BCR_BASE + 4 * brp_list[brp_i].brpn,
					brp_list[brp_i].control);
		if (retval != ERROR_OK) {
			cortex_a_release_brp(target, brp_i);
			breakpoint->is_set = false;
			return retval;
		}
		LOG_DEBUG("brp %i control 0x%0" PRIx32 " value 0x%0" PRIx32, brp_i,
			brp_list[brp_i].control,
			brp_list[brp_i].value);
	} else if (breakpoint->type == BKPT_SOFT) {
		uint8_t code[4];
		/* length == 2: Thumb breakpoint */
		if (breakpoint->length == 2)
			buf_set_u32(code, 0, 32, ARMV5_T_BKPT(0x11));
		else
		/* Thumb-2 uses a Thumb BKPT. On R5 only patch its first
		 * halfword, so a retry is a single aligned store even at an odd
		 * halfword. */
		if (breakpoint->length == 3) {
			buf_set_u32(code, 0, 32, ARMV5_T_BKPT(0x11));
			breakpoint->length = armv7a->is_armv7r ? 2 : 4;
		} else
			/* length == 4, normal ARM breakpoint */
			buf_set_u32(code, 0, 32, ARMV5_BKPT(0x11));

		if (armv7a->is_armv7r && (cortex_a->debug_write_uncertain ||
				breakpoint->address > UINT32_MAX -
					breakpoint->length))
			return ERROR_TARGET_INVALID;
		retval = target_read_memory(target,
				breakpoint->address & 0xFFFFFFFE,
				breakpoint->length, 1,
				breakpoint->orig_instr);
		if (retval != ERROR_OK)
			return retval;

		retval = cortex_a_store_breakpoint(target, breakpoint, code);
		if (armv7a->is_armv7r) {
			if (retval == ERROR_OK)
				retval = cortex_a_verify_breakpoint(target,
					breakpoint, code);
			if (retval != ERROR_OK) {
				if (cortex_a->debug_write_uncertain)
					return ERROR_FAIL;
				int restore = cortex_a_verify_breakpoint(target,
					breakpoint, breakpoint->orig_instr);
				if (restore != ERROR_OK)
					restore = cortex_a_store_breakpoint(
					    target, breakpoint,
					    breakpoint->orig_instr);
				if (restore == ERROR_OK)
					restore = cortex_a_sync_breakpoint(
					    target, breakpoint->address,
					    breakpoint->length);
				if (restore == ERROR_OK)
					restore = cortex_a_verify_breakpoint(
					    target, breakpoint,
					    breakpoint->orig_instr);
				if (restore == ERROR_OK)
					return
					    ERROR_TARGET_RESOURCE_NOT_AVAILABLE;
				cortex_a->debug_write_uncertain = true;
				LOG_TARGET_ERROR(target, "could not confirm "
					"breakpoint rollback at "
					TARGET_ADDR_FMT,
					breakpoint->address);
				return ERROR_FAIL;
			}
		}
		if (retval != ERROR_OK)
			return retval;

		breakpoint->is_set = true;
	}

	return ERROR_OK;
}

static int cortex_a_set_context_breakpoint(struct target *target,
	struct breakpoint *breakpoint, uint8_t matchmode)
{
	int retval = ERROR_FAIL;
	int brp_i = 0;
	uint32_t control;
	uint8_t byte_addr_select = 0x0F;
	struct cortex_a_common *cortex_a = target_to_cortex_a(target);
	struct armv7a_common *armv7a = &cortex_a->armv7a_common;
	struct cortex_a_brp *brp_list = cortex_a->brp_list;

	if (breakpoint->is_set) {
		LOG_WARNING("breakpoint already set");
		return retval;
	}
	/*check available context BRPs*/
	while ((brp_i < cortex_a->brp_num) && (brp_list[brp_i].used ||
		(brp_list[brp_i].type != BRP_CONTEXT)))
		brp_i++;

	if (brp_i >= cortex_a->brp_num) {
		LOG_ERROR("ERROR Can not find free Breakpoint Register Pair");
		return ERROR_FAIL;
	}

	breakpoint_hw_set(breakpoint, brp_i);
	control = ((matchmode & 0x7) << 20)
		| (byte_addr_select << 5)
		| (3 << 1) | 1;
	brp_list[brp_i].used = true;
	brp_list[brp_i].value = (breakpoint->asid);
	brp_list[brp_i].control = control;
	retval = cortex_a_dap_write_memap_register_u32(target, armv7a->debug_base
			+ CPUDBG_BVR_BASE + 4 * brp_list[brp_i].brpn,
			brp_list[brp_i].value);
	if (retval == ERROR_OK)
		retval = cortex_a_dap_write_memap_register_u32(target, armv7a->debug_base
				+ CPUDBG_BCR_BASE + 4 * brp_list[brp_i].brpn,
				brp_list[brp_i].control);
	if (retval != ERROR_OK) {
		cortex_a_release_brp(target, brp_i);
		breakpoint->is_set = false;
		return retval;
	}
	LOG_DEBUG("brp %i control 0x%0" PRIx32 " value 0x%0" PRIx32, brp_i,
		brp_list[brp_i].control,
		brp_list[brp_i].value);
	return ERROR_OK;

}

static int cortex_a_set_hybrid_breakpoint(struct target *target, struct breakpoint *breakpoint)
{
	int retval = ERROR_FAIL;
	int brp_1 = 0;	/* holds the contextID pair */
	int brp_2 = 0;	/* holds the IVA pair */
	uint32_t control_ctx, control_iva;
	uint8_t ctx_byte_addr_select = 0x0F;
	uint8_t iva_byte_addr_select = 0x0F;
	uint8_t ctx_machmode = 0x03;
	uint8_t iva_machmode = 0x01;
	struct cortex_a_common *cortex_a = target_to_cortex_a(target);
	struct armv7a_common *armv7a = &cortex_a->armv7a_common;
	struct cortex_a_brp *brp_list = cortex_a->brp_list;

	if (breakpoint->is_set) {
		LOG_WARNING("breakpoint already set");
		return retval;
	}
	/*check available context BRPs*/
	while ((brp_1 < cortex_a->brp_num) && (brp_list[brp_1].used ||
		(brp_list[brp_1].type != BRP_CONTEXT)))
		brp_1++;

	LOG_DEBUG("brp(CTX) found num: %d", brp_1);
	if (brp_1 >= cortex_a->brp_num) {
		LOG_ERROR("ERROR Can not find free Breakpoint Register Pair");
		return ERROR_FAIL;
	}

	while ((brp_2 < cortex_a->brp_num) && (brp_list[brp_2].used ||
		(brp_list[brp_2].type != BRP_NORMAL)))
		brp_2++;

	LOG_DEBUG("brp(IVA) found num: %d", brp_2);
	if (brp_2 >= cortex_a->brp_num) {
		LOG_ERROR("ERROR Can not find free Breakpoint Register Pair");
		return ERROR_FAIL;
	}

	breakpoint_hw_set(breakpoint, brp_1);
	breakpoint->linked_brp = brp_2;
	control_ctx = ((ctx_machmode & 0x7) << 20)
		| (brp_2 << 16)
		| (0 << 14)
		| (ctx_byte_addr_select << 5)
		| (3 << 1) | 1;
	brp_list[brp_1].used = true;
	brp_list[brp_1].value = (breakpoint->asid);
	brp_list[brp_1].control = control_ctx;
	retval = cortex_a_dap_write_memap_register_u32(target, armv7a->debug_base
			+ CPUDBG_BVR_BASE + 4 * brp_list[brp_1].brpn,
			brp_list[brp_1].value);
	if (retval == ERROR_OK)
		retval = cortex_a_dap_write_memap_register_u32(target, armv7a->debug_base
				+ CPUDBG_BCR_BASE + 4 * brp_list[brp_1].brpn,
				brp_list[brp_1].control);
	if (retval != ERROR_OK) {
		cortex_a_release_brp(target, brp_1);
		breakpoint->is_set = false;
		return retval;
	}

	control_iva = ((iva_machmode & 0x7) << 20)
		| (brp_1 << 16)
		| (iva_byte_addr_select << 5)
		| (3 << 1) | 1;
	brp_list[brp_2].used = true;
	brp_list[brp_2].value = (breakpoint->address & 0xFFFFFFFC);
	brp_list[brp_2].control = control_iva;
	retval = cortex_a_dap_write_memap_register_u32(target, armv7a->debug_base
			+ CPUDBG_BVR_BASE + 4 * brp_list[brp_2].brpn,
			brp_list[brp_2].value);
	if (retval == ERROR_OK)
		retval = cortex_a_dap_write_memap_register_u32(target, armv7a->debug_base
				+ CPUDBG_BCR_BASE + 4 * brp_list[brp_2].brpn,
				brp_list[brp_2].control);
	if (retval != ERROR_OK) {
		cortex_a_release_brp(target, brp_2);
		cortex_a_release_brp(target, brp_1);
		breakpoint->is_set = false;
		return retval;
	}

	return ERROR_OK;
}

/* A hybrid breakpoint links an address comparator to a context comparator. */
static int cortex_a_brps_needed(const struct breakpoint *breakpoint)
{
	return (breakpoint->address != 0 && breakpoint->asid != 0) ? 2 : 1;
}

static int cortex_a_disable_breakpoint_brps(struct target *target,
	const struct breakpoint *breakpoint)
{
	struct cortex_a_common *cortex_a = target_to_cortex_a(target);
	struct armv7a_common *armv7a = &cortex_a->armv7a_common;
	int count = cortex_a_brps_needed(breakpoint);
	unsigned int slot[2] = { breakpoint->number };
	if (count == 2)
		slot[1] = breakpoint->linked_brp;
	for (int i = 0; i < count; i++) {
		if (slot[i] >= (unsigned int)cortex_a->brp_num ||
			!cortex_a->brp_list[slot[i]].used) {
			LOG_TARGET_ERROR(target, "breakpoint does not own "
				"comparator %u", slot[i]);
			return ERROR_FAIL;
		}
	}

	/* Keep both halves of a linked pair reserved even if one disable
	 * succeeds. BVR need not be cleared: an inactive comparator cannot
	 * match, and setup writes a new value before enabling it again. */
	for (int i = 0; i < count; i++) {
		struct cortex_a_brp *brp = &cortex_a->brp_list[slot[i]];
		int rc = cortex_a_dap_write_memap_register_u32(target,
				armv7a->debug_base + CPUDBG_BCR_BASE + 4 *
					brp->brpn, 0);
		if (rc != ERROR_OK)
			return rc;
	}
	for (int i = 0; i < count; i++) {
		struct cortex_a_brp *brp = &cortex_a->brp_list[slot[i]];
		brp->used = false;
		brp->value = 0;
		brp->control = 0;
	}
	return ERROR_OK;
}

static int cortex_a_unset_breakpoint(struct target *target, struct breakpoint *breakpoint)
{
	struct cortex_a_common *cortex_a = target_to_cortex_a(target);
	struct armv7a_common *armv7a = &cortex_a->armv7a_common;

	if (!breakpoint->is_set) {
		LOG_WARNING("breakpoint not set");
		return ERROR_OK;
	}

	int retval;
	if (breakpoint->type == BKPT_HARD) {
		retval = cortex_a_disable_breakpoint_brps(target, breakpoint);
		if (retval == ERROR_OK)
			breakpoint->linked_brp = 0;
	} else {
		retval = cortex_a_store_breakpoint(target, breakpoint,
			breakpoint->orig_instr);
		if (armv7a->is_armv7r) {
			if (retval == ERROR_OK)
				retval = cortex_a_verify_breakpoint(target,
					breakpoint, breakpoint->orig_instr);
			if (retval != ERROR_OK) {
				cortex_a->debug_write_uncertain = true;
				LOG_TARGET_ERROR(target, "could not confirm "
					"instruction restore at "
					TARGET_ADDR_FMT,
					breakpoint->address);
			}
		}
	}
	if (retval == ERROR_OK)
		breakpoint->is_set = false;
	return retval;
}

static int cortex_a_add_breakpoint(struct target *target,
	struct breakpoint *breakpoint)
{
	struct cortex_a_common *cortex_a = target_to_cortex_a(target);
	int retval;

	if ((breakpoint->type == BKPT_HARD) && (cortex_a->brp_num_available < 1)) {
		LOG_INFO("no hardware breakpoint available");
		return ERROR_TARGET_RESOURCE_NOT_AVAILABLE;
	}

	const uint32_t length = breakpoint->length;

	/*
	 * While a hardware breakpoint can stand in, a software one that
	 * cannot be written is not an error, so keep its faults quiet.
	 */
	const bool can_fall_back = target_to_armv7a(target)->is_armv7r &&
		breakpoint->type == BKPT_SOFT && cortex_a->brp_num_available >
			1;

	cortex_a->quiet_data_abort = can_fall_back;
	retval = cortex_a_set_breakpoint(target, breakpoint, 0x00);	/* Exact match */
	cortex_a->quiet_data_abort = false;

	/*
	 * Memory that cannot be written still takes a hardware breakpoint,
	 * as long as one comparator stays free for single-stepping, which
	 * continuing from any breakpoint needs. The breakpoint is a hardware
	 * one from here on, so removing it frees the comparator.
	 */
	if (retval == ERROR_TARGET_RESOURCE_NOT_AVAILABLE && can_fall_back) {
		/* A software breakpoint request reaches only the first SMP
		 * target. A comparator on that target cannot stop its peers. */
		if (target->smp && !list_is_singular(target->smp_targets)) {
			LOG_TARGET_ERROR(target, "cannot fall back to a "
				"hardware breakpoint in an SMP group; use "
				"hbreak");
			return retval;
		}
		LOG_TARGET_INFO(target, "memory at " TARGET_ADDR_FMT
			" cannot be written, using a hardware breakpoint",
			breakpoint->address);
		breakpoint->type = BKPT_HARD;
		/* A Thumb-2 instruction is matched by its first halfword. */
		breakpoint->length = (length == 3) ? 2 : length;
		retval = cortex_a_set_breakpoint(target, breakpoint, 0x00);
		if (retval != ERROR_OK) {
			breakpoint->type = BKPT_SOFT;
			breakpoint->length = length;
		}
	}

	if ((retval == ERROR_OK) && (breakpoint->type == BKPT_HARD))
		cortex_a->brp_num_available--;

	return retval;
}

static int cortex_a_add_context_breakpoint(struct target *target,
	struct breakpoint *breakpoint)
{
	struct cortex_a_common *cortex_a = target_to_cortex_a(target);
	int retval;

	if ((breakpoint->type == BKPT_HARD) && (cortex_a->brp_num_available < 1)) {
		LOG_INFO("no hardware breakpoint available");
		return ERROR_TARGET_RESOURCE_NOT_AVAILABLE;
	}

	retval = cortex_a_set_context_breakpoint(target, breakpoint, 0x02);	/* asid match */
	if ((retval == ERROR_OK) && (breakpoint->type == BKPT_HARD))
		cortex_a->brp_num_available--;

	return retval;
}

static int cortex_a_add_hybrid_breakpoint(struct target *target,
	struct breakpoint *breakpoint)
{
	struct cortex_a_common *cortex_a = target_to_cortex_a(target);
	int retval;

	if ((breakpoint->type == BKPT_HARD) &&
		(cortex_a->brp_num_available < cortex_a_brps_needed(breakpoint))) {
		LOG_INFO("no hardware breakpoint available");
		return ERROR_TARGET_RESOURCE_NOT_AVAILABLE;
	}

	retval = cortex_a_set_hybrid_breakpoint(target, breakpoint);
	if ((retval == ERROR_OK) && (breakpoint->type == BKPT_HARD))
		cortex_a->brp_num_available -= cortex_a_brps_needed(breakpoint);

	return retval;
}


static int cortex_a_remove_breakpoint(struct target *target, struct breakpoint *breakpoint)
{
	struct cortex_a_common *cortex_a = target_to_cortex_a(target);

#if 0
/* It is perfectly possible to remove breakpoints while the target is running */
	if (target->state != TARGET_HALTED) {
		LOG_WARNING("target not halted");
		return ERROR_TARGET_NOT_HALTED;
	}
#endif

	if (breakpoint->is_set) {
		int rc = cortex_a_unset_breakpoint(target, breakpoint);
		if (rc != ERROR_OK)
			return rc;
		if (breakpoint->type == BKPT_HARD)
			cortex_a->brp_num_available += cortex_a_brps_needed(breakpoint);
	}


	return ERROR_OK;
}

/**
 * Sets a watchpoint for an Cortex-A target in one of the watchpoint units.  It is
 * considered a bug to call this function when there are no available watchpoint
 * units.
 *
 * @param target Pointer to an Cortex-A target to set a watchpoint on
 * @param watchpoint Pointer to the watchpoint to be set
 * @return Error status if watchpoint set fails or the result of executing the
 * JTAG queue
 */
static int cortex_a_set_watchpoint(struct target *target, struct watchpoint *watchpoint)
{
	int retval = ERROR_OK;
	int wrp_i = 0;
	uint32_t control;
	uint32_t address;
	uint8_t address_mask;
	uint8_t byte_address_select;
	uint8_t load_store_access_control = 0x3;
	struct cortex_a_common *cortex_a = target_to_cortex_a(target);
	struct armv7a_common *armv7a = &cortex_a->armv7a_common;
	struct cortex_a_wrp *wrp_list = cortex_a->wrp_list;

	if (watchpoint->is_set) {
		LOG_WARNING("watchpoint already set");
		return retval;
	}

	/* check available context WRPs */
	while ((wrp_i < cortex_a->wrp_num) && wrp_list[wrp_i].used)
		wrp_i++;

	if (wrp_i >= cortex_a->wrp_num) {
		LOG_ERROR("ERROR Can not find free Watchpoint Register Pair");
		return ERROR_FAIL;
	}

	if (watchpoint->length == 0 || watchpoint->length > 0x80000000U ||
			(watchpoint->length & (watchpoint->length - 1))) {
		LOG_WARNING("watchpoint length must be a power of 2");
		return ERROR_FAIL;
	}

	if (watchpoint->address & (watchpoint->length - 1)) {
		LOG_WARNING("watchpoint address must be aligned at length");
		return ERROR_FAIL;
	}

	/* FIXME: ARM DDI 0406C: address_mask is optional. What to do if it's missing?  */
	/* handle wp length 1 and 2 through byte select */
	switch (watchpoint->length) {
	case 1:
		byte_address_select = BIT(watchpoint->address & 0x3);
		address = watchpoint->address & ~0x3;
		address_mask = 0;
		break;

	case 2:
		byte_address_select = 0x03 << (watchpoint->address & 0x2);
		address = watchpoint->address & ~0x3;
		address_mask = 0;
		break;

	case 4:
		byte_address_select = 0x0f;
		address = watchpoint->address;
		address_mask = 0;
		break;

	default:
		byte_address_select = 0xff;
		address = watchpoint->address;
		address_mask = ilog2(watchpoint->length);
		break;
	}

	watchpoint_set(watchpoint, wrp_i);
	control = (address_mask << 24) |
		(byte_address_select << 5) |
		(load_store_access_control << 3) |
		(0x3 << 1) | 1;
	wrp_list[wrp_i].used = true;
	wrp_list[wrp_i].value = address;
	wrp_list[wrp_i].control = control;

	retval = cortex_a_dap_write_memap_register_u32(target, armv7a->debug_base
			+ CPUDBG_WVR_BASE + 4 * wrp_list[wrp_i].wrpn,
			wrp_list[wrp_i].value);
	if (retval == ERROR_OK)
		retval = cortex_a_dap_write_memap_register_u32(target, armv7a->debug_base
				+ CPUDBG_WCR_BASE + 4 * wrp_list[wrp_i].wrpn,
				wrp_list[wrp_i].control);
	if (retval != ERROR_OK) {
		cortex_a_release_wrp(target, wrp_i);
		watchpoint->is_set = false;
		return retval;
	}

	LOG_DEBUG("wp %i control 0x%0" PRIx32 " value 0x%0" PRIx32, wrp_i,
			wrp_list[wrp_i].control,
			wrp_list[wrp_i].value);

	return ERROR_OK;
}

/**
 * Unset an existing watchpoint and clear the used watchpoint unit.
 *
 * @param target Pointer to the target to have the watchpoint removed
 * @param watchpoint Pointer to the watchpoint to be removed
 * @return Error status while trying to unset the watchpoint or the result of
 *         executing the JTAG queue
 */
static int cortex_a_unset_watchpoint(struct target *target, struct watchpoint *watchpoint)
{
	int retval;
	struct cortex_a_common *cortex_a = target_to_cortex_a(target);
	struct armv7a_common *armv7a = &cortex_a->armv7a_common;
	struct cortex_a_wrp *wrp_list = cortex_a->wrp_list;

	if (!watchpoint->is_set) {
		LOG_WARNING("watchpoint not set");
		return ERROR_OK;
	}

	int wrp_i = watchpoint->number;
	if (wrp_i >= cortex_a->wrp_num) {
		LOG_DEBUG("Invalid WRP number in watchpoint");
		return ERROR_OK;
	}
	LOG_DEBUG("wrp %i control 0x%0" PRIx32 " value 0x%0" PRIx32, wrp_i,
			wrp_list[wrp_i].control, wrp_list[wrp_i].value);
	wrp_list[wrp_i].used = false;
	wrp_list[wrp_i].value = 0;
	wrp_list[wrp_i].control = 0;
	retval = cortex_a_dap_write_memap_register_u32(target, armv7a->debug_base
			+ CPUDBG_WCR_BASE + 4 * wrp_list[wrp_i].wrpn,
			wrp_list[wrp_i].control);
	if (retval != ERROR_OK)
		return retval;
	retval = cortex_a_dap_write_memap_register_u32(target, armv7a->debug_base
			+ CPUDBG_WVR_BASE + 4 * wrp_list[wrp_i].wrpn,
			wrp_list[wrp_i].value);
	if (retval != ERROR_OK)
		return retval;
	watchpoint->is_set = false;

	return ERROR_OK;
}

/**
 * Add a watchpoint to an Cortex-A target.  If there are no watchpoint units
 * available, an error response is returned.
 *
 * @param target Pointer to the Cortex-A target to add a watchpoint to
 * @param watchpoint Pointer to the watchpoint to be added
 * @return Error status while trying to add the watchpoint
 */
static int cortex_a_add_watchpoint(struct target *target, struct watchpoint *watchpoint)
{
	struct cortex_a_common *cortex_a = target_to_cortex_a(target);

	if (cortex_a->wrp_num_available < 1) {
		LOG_INFO("no hardware watchpoint available");
		return ERROR_TARGET_RESOURCE_NOT_AVAILABLE;
	}

	int retval = cortex_a_set_watchpoint(target, watchpoint);
	if (retval != ERROR_OK)
		return retval;

	cortex_a->wrp_num_available--;
	return ERROR_OK;
}

/**
 * Remove a watchpoint from an Cortex-A target.  The watchpoint will be unset and
 * the used watchpoint unit will be reopened.
 *
 * @param target Pointer to the target to remove a watchpoint from
 * @param watchpoint Pointer to the watchpoint to be removed
 * @return Result of trying to unset the watchpoint
 */
static int cortex_a_remove_watchpoint(struct target *target, struct watchpoint *watchpoint)
{
	struct cortex_a_common *cortex_a = target_to_cortex_a(target);

	if (watchpoint->is_set) {
		cortex_a->wrp_num_available++;
		cortex_a_unset_watchpoint(target, watchpoint);
	}
	return ERROR_OK;
}


/*
 * Cortex-A Reset functions
 */

static int cortex_a_assert_reset(struct target *target)
{
	struct armv7a_common *armv7a = target_to_armv7a(target);

	LOG_DEBUG(" ");

	/* FIXME when halt is requested, make it work somehow... */

	/* This function can be called in "target not examined" state */

	/* Issue some kind of warm reset. */
	if (target_has_event_action(target, TARGET_EVENT_RESET_ASSERT))
		target_handle_event(target, TARGET_EVENT_RESET_ASSERT);
	else if (jtag_get_reset_config() & RESET_HAS_SRST) {
		/* REVISIT handle "pulls" cases, if there's
		 * hardware that needs them to work.
		 */

		/*
		 * FIXME: fix reset when transport is not JTAG. This is a temporary
		 * work-around for release v0.10 that is not intended to stay!
		 */
		if (!transport_is_jtag() ||
				(target->reset_halt && (jtag_get_reset_config() & RESET_SRST_NO_GATING)))
			adapter_assert_reset();

	} else {
		LOG_ERROR("%s: how to reset?", target_name(target));
		return ERROR_FAIL;
	}

	/* registers are now invalid */
	if (target_was_examined(target))
		register_cache_invalidate(armv7a->arm.core_cache);

	target->state = TARGET_RESET;

	return ERROR_OK;
}

static int cortex_a_deassert_reset(struct target *target)
{
	struct armv7a_common *armv7a = target_to_armv7a(target);
	int retval;

	LOG_DEBUG(" ");

	/* be certain SRST is off */
	adapter_deassert_reset();

	if (target_was_examined(target)) {
		retval = cortex_a_poll(target);
		if (retval != ERROR_OK)
			return retval;
	}

	if (target->reset_halt) {
		if (target->state != TARGET_HALTED) {
			LOG_WARNING("%s: ran after reset and before halt ...",
				target_name(target));
			if (target_was_examined(target)) {
				retval = mem_ap_write_atomic_u32(armv7a->arm.debug_ap,
						armv7a->debug_base + CPUDBG_DRCR, DRCR_HALT);
				if (retval != ERROR_OK)
					return retval;
			} else
				target->state = TARGET_UNKNOWN;
		}
	}

	return ERROR_OK;
}

static int cortex_a_set_dcc_mode(struct target *target, uint32_t mode, uint32_t *dscr)
{
	/* Changes the mode of the DCC between non-blocking, stall, and fast mode.
	 * New desired mode must be in mode. Current value of DSCR must be in
	 * *dscr, which is updated with new value.
	 *
	 * This function elides actually sending the mode-change over the debug
	 * interface if the mode is already set as desired.
	 */
	uint32_t new_dscr = (*dscr & ~DSCR_EXT_DCC_MASK) | mode;
	if (new_dscr != *dscr) {
		struct armv7a_common *armv7a = target_to_armv7a(target);
		int retval = mem_ap_write_atomic_u32(armv7a->arm.debug_ap,
				armv7a->debug_base + CPUDBG_DSCR, new_dscr);
		if (retval == ERROR_OK)
			*dscr = new_dscr;
		return retval;
	} else {
		return ERROR_OK;
	}
}

static int cortex_a_wait_dscr_bits(struct target *target, uint32_t mask,
	uint32_t value, uint32_t *dscr)
{
	/* Waits until the specified bit(s) of DSCR take on a specified value. */
	struct armv7a_common *armv7a = target_to_armv7a(target);
	int64_t then;
	int retval;

	if ((*dscr & mask) == value)
		return ERROR_OK;

	then = timeval_ms();
	while (1) {
		retval = mem_ap_read_atomic_u32(armv7a->arm.debug_ap,
				armv7a->debug_base + CPUDBG_DSCR, dscr);
		if (retval != ERROR_OK) {
			LOG_ERROR("Could not read DSCR register");
			return retval;
		}
		if ((*dscr & mask) == value)
			break;
		if (timeval_ms() > then + 1000) {
			LOG_ERROR("timeout waiting for DSCR bit change");
			return ERROR_FAIL;
		}
	}
	return ERROR_OK;
}

static int cortex_a_read_copro(struct target *target, uint32_t opcode,
	uint32_t *data, uint32_t *dscr)
{
	int retval;
	struct armv7a_common *armv7a = target_to_armv7a(target);

	/* Move from coprocessor to R0. */
	retval = cortex_a_exec_opcode(target, opcode, dscr);
	if (retval != ERROR_OK)
		return retval;

	/* Move from R0 to DTRTX. */
	retval = cortex_a_exec_opcode(target, ARMV4_5_MCR(14, 0, 0, 0, 5, 0), dscr);
	if (retval != ERROR_OK)
		return retval;

	/* Wait until DTRTX is full (according to ARMv7-A/-R architecture
	 * manual section C8.4.3, checking InstrCmpl_l is not sufficient; one
	 * must also check TXfull_l). Most of the time this will be free
	 * because TXfull_l will be set immediately and cached in dscr. */
	retval = cortex_a_wait_dscr_bits(target, DSCR_DTRTX_FULL_LATCHED,
			DSCR_DTRTX_FULL_LATCHED, dscr);
	if (retval != ERROR_OK)
		return retval;

	/* Read the value transferred to DTRTX. */
	retval = mem_ap_read_atomic_u32(armv7a->arm.debug_ap,
			armv7a->debug_base + CPUDBG_DTRTX, data);
	if (retval != ERROR_OK)
		return retval;

	return ERROR_OK;
}

static int cortex_a_read_dfar_dfsr(struct target *target, uint32_t *dfar,
	uint32_t *dfsr, uint32_t *dscr)
{
	int retval;

	if (dfar) {
		retval = cortex_a_read_copro(target, ARMV4_5_MRC(15, 0, 0, 6, 0, 0), dfar, dscr);
		if (retval != ERROR_OK)
			return retval;
	}

	if (dfsr) {
		retval = cortex_a_read_copro(target, ARMV4_5_MRC(15, 0, 0, 5, 0, 0), dfsr, dscr);
		if (retval != ERROR_OK)
			return retval;
	}

	return ERROR_OK;
}

static int cortex_a_write_copro(struct target *target, uint32_t opcode,
	uint32_t data, uint32_t *dscr)
{
	int retval;
	struct armv7a_common *armv7a = target_to_armv7a(target);

	/* Write the value into DTRRX. */
	retval = mem_ap_write_atomic_u32(armv7a->arm.debug_ap,
			armv7a->debug_base + CPUDBG_DTRRX, data);
	if (retval != ERROR_OK)
		return retval;

	/* Move from DTRRX to R0. */
	retval = cortex_a_exec_opcode(target, ARMV4_5_MRC(14, 0, 0, 0, 5, 0), dscr);
	if (retval != ERROR_OK)
		return retval;

	/* Move from R0 to coprocessor. */
	retval = cortex_a_exec_opcode(target, opcode, dscr);
	if (retval != ERROR_OK)
		return retval;

	/* Wait until DTRRX is empty (according to ARMv7-A/-R architecture manual
	 * section C8.4.3, checking InstrCmpl_l is not sufficient; one must also
	 * check RXfull_l). Most of the time this will be free because RXfull_l
	 * will be cleared immediately and cached in dscr. */
	retval = cortex_a_wait_dscr_bits(target, DSCR_DTRRX_FULL_LATCHED, 0, dscr);
	if (retval != ERROR_OK)
		return retval;

	return ERROR_OK;
}

static int cortex_a_write_dfar_dfsr(struct target *target, uint32_t dfar,
	uint32_t dfsr, uint32_t *dscr)
{
	int retval;

	retval = cortex_a_write_copro(target, ARMV4_5_MCR(15, 0, 0, 6, 0, 0), dfar, dscr);
	if (retval != ERROR_OK)
		return retval;

	retval = cortex_a_write_copro(target, ARMV4_5_MCR(15, 0, 0, 5, 0, 0), dfsr, dscr);
	if (retval != ERROR_OK)
		return retval;

	return ERROR_OK;
}

static int cortex_a_dfsr_to_error_code(uint32_t dfsr)
{
	uint32_t status, upper4;

	if (dfsr & (1 << 9)) {
		/* LPAE format. */
		status = dfsr & 0x3f;
		upper4 = status >> 2;
		if (upper4 == 1 || upper4 == 2 || upper4 == 3 || upper4 == 15)
			return ERROR_TARGET_TRANSLATION_FAULT;
		else if (status == 33)
			return ERROR_TARGET_UNALIGNED_ACCESS;
		else
			return ERROR_TARGET_DATA_ABORT;
	} else {
		/* Normal format. */
		status = ((dfsr >> 6) & 0x10) | (dfsr & 0xf);
		if (status == 1)
			return ERROR_TARGET_UNALIGNED_ACCESS;
		else if (status == 5 || status == 7 || status == 3 || status == 6 ||
				status == 9 || status == 11 || status == 13 || status == 15)
			return ERROR_TARGET_TRANSLATION_FAULT;
		else
			return ERROR_TARGET_DATA_ABORT;
	}
}

static int cortex_a_write_cpu_memory_slow(struct target *target,
	uint32_t size, uint32_t count, const uint8_t *buffer, uint32_t *dscr)
{
	/* Writes count objects of size size from *buffer. Old value of DSCR must
	 * be in *dscr; updated to new value. This is slow because it works for
	 * non-word-sized objects. Avoid unaligned accesses as they do not work
	 * on memory address space without "Normal" attribute. If size == 4 and
	 * the address is aligned, cortex_a_write_cpu_memory_fast should be
	 * preferred.
	 * Preconditions:
	 * - Address is in R0.
	 * - R0 is marked dirty.
	 */
	struct armv7a_common *armv7a = target_to_armv7a(target);
	struct arm *arm = &armv7a->arm;
	int retval;

	/* Mark register R1 as dirty, to use for transferring data. */
	arm_reg_current(arm, 1)->dirty = true;

	/* Switch to non-blocking mode if not already in that mode. */
	retval = cortex_a_set_dcc_mode(target, DSCR_EXT_DCC_NON_BLOCKING, dscr);
	if (retval != ERROR_OK)
		return retval;

	/* Go through the objects. */
	while (count) {
		/* Write the value to store into DTRRX. */
		uint32_t data, opcode;
		if (size == 1)
			data = *buffer;
		else if (size == 2)
			data = target_buffer_get_u16(target, buffer);
		else
			data = target_buffer_get_u32(target, buffer);
		retval = mem_ap_write_atomic_u32(armv7a->arm.debug_ap,
				armv7a->debug_base + CPUDBG_DTRRX, data);
		if (retval != ERROR_OK)
			return retval;

		/* Transfer the value from DTRRX to R1. */
		retval = cortex_a_exec_opcode(target, ARMV4_5_MRC(14, 0, 1, 0, 5, 0), dscr);
		if (retval != ERROR_OK)
			return retval;

		/* Write the value transferred to R1 into memory. */
		if (size == 1)
			opcode = ARMV4_5_STRB_IP(1, 0);
		else if (size == 2)
			opcode = ARMV4_5_STRH_IP(1, 0);
		else
			opcode = ARMV4_5_STRW_IP(1, 0);
		retval = cortex_a_exec_opcode(target, opcode, dscr);
		if (retval != ERROR_OK)
			return retval;

		/* Check for faults and return early. */
		if (*dscr & (DSCR_STICKY_ABORT_PRECISE | DSCR_STICKY_ABORT_IMPRECISE))
			return ERROR_OK; /* A data fault is not considered a system failure. */

		/* Wait until DTRRX is empty (according to ARMv7-A/-R architecture
		 * manual section C8.4.3, checking InstrCmpl_l is not sufficient; one
		 * must also check RXfull_l). Most of the time this will be free
		 * because RXfull_l will be cleared immediately and cached in dscr. */
		retval = cortex_a_wait_dscr_bits(target, DSCR_DTRRX_FULL_LATCHED, 0, dscr);
		if (retval != ERROR_OK)
			return retval;

		/* Advance. */
		buffer += size;
		--count;
	}

	return ERROR_OK;
}

static int cortex_a_write_cpu_memory_fast(struct target *target,
	uint32_t count, const uint8_t *buffer, uint32_t *dscr)
{
	/* Writes count objects of size 4 from *buffer. Old value of DSCR must be
	 * in *dscr; updated to new value. This is fast but only works for
	 * word-sized objects at aligned addresses.
	 * Preconditions:
	 * - Address is in R0 and must be a multiple of 4.
	 * - R0 is marked dirty.
	 */
	struct armv7a_common *armv7a = target_to_armv7a(target);
	int retval;

	/* Switch to fast mode if not already in that mode. */
	retval = cortex_a_set_dcc_mode(target, DSCR_EXT_DCC_FAST_MODE, dscr);
	if (retval != ERROR_OK)
		return retval;

	/* Latch STC instruction. */
	retval = mem_ap_write_atomic_u32(armv7a->arm.debug_ap,
			armv7a->debug_base + CPUDBG_ITR, ARMV4_5_STC(0, 1, 0, 1, 14, 5, 0, 4));
	if (retval != ERROR_OK)
		return retval;

	/* Transfer all the data and issue all the instructions. */
	return mem_ap_write_buf_noincr(armv7a->arm.debug_ap, buffer,
			4, count, armv7a->debug_base + CPUDBG_DTRRX);
}

static int cortex_a_write_cpu_memory(struct target *target,
	uint32_t address, uint32_t size,
	uint32_t count, const uint8_t *buffer, bool *permission_fault)
{
	if (permission_fault)
		*permission_fault = false;
	/* Write memory through the CPU. */
	int retval, final_retval;
	struct armv7a_common *armv7a = target_to_armv7a(target);
	struct arm *arm = &armv7a->arm;
	uint32_t dscr, orig_dfar, orig_dfsr, fault_dscr, fault_dfar, fault_dfsr;

	LOG_DEBUG("Writing CPU memory address 0x%" PRIx32 " size %"  PRIu32 " count %"  PRIu32,
			  address, size, count);
	if (target->state != TARGET_HALTED) {
		LOG_WARNING("target not halted");
		return ERROR_TARGET_NOT_HALTED;
	}

	if (!count)
		return ERROR_OK;

	/* Clear any abort. */
	retval = mem_ap_write_atomic_u32(armv7a->arm.debug_ap,
			armv7a->debug_base + CPUDBG_DRCR, DRCR_CLEAR_EXCEPTIONS);
	if (retval != ERROR_OK)
		return retval;

	/* Read DSCR. */
	retval = mem_ap_read_atomic_u32(armv7a->arm.debug_ap,
			armv7a->debug_base + CPUDBG_DSCR, &dscr);
	if (retval != ERROR_OK)
		return retval;

	/* Switch to non-blocking mode if not already in that mode. */
	retval = cortex_a_set_dcc_mode(target, DSCR_EXT_DCC_NON_BLOCKING, &dscr);
	if (retval != ERROR_OK)
		return retval;

	/* Mark R0 as dirty. */
	arm_reg_current(arm, 0)->dirty = true;

	/* Read DFAR and DFSR, as they will be modified in the event of a fault. */
	retval = cortex_a_read_dfar_dfsr(target, &orig_dfar, &orig_dfsr, &dscr);
	if (retval != ERROR_OK)
		return retval;

	/* Get the memory address into R0. */
	retval = mem_ap_write_atomic_u32(armv7a->arm.debug_ap,
			armv7a->debug_base + CPUDBG_DTRRX, address);
	if (retval != ERROR_OK)
		return retval;
	retval = cortex_a_exec_opcode(target, ARMV4_5_MRC(14, 0, 0, 0, 5, 0), &dscr);
	if (retval != ERROR_OK)
		return retval;

	if (size == 4 && (address % 4) == 0) {
		/* We are doing a word-aligned transfer, so use fast mode. */
		retval = cortex_a_write_cpu_memory_fast(target, count, buffer, &dscr);
	} else {
		/* Use slow path. Adjust size for aligned accesses */
		switch (address % 4) {
			case 1:
			case 3:
				count *= size;
				size = 1;
				break;
			case 2:
				if (size == 4) {
					count *= 2;
					size = 2;
				}
			case 0:
			default:
				break;
		}
		retval = cortex_a_write_cpu_memory_slow(target, size, count, buffer, &dscr);
	}

	final_retval = retval;

	/* Switch to non-blocking mode if not already in that mode. */
	retval = cortex_a_set_dcc_mode(target, DSCR_EXT_DCC_NON_BLOCKING, &dscr);
	if (final_retval == ERROR_OK)
		final_retval = retval;

	/* Wait for last issued instruction to complete. */
	retval = cortex_a_wait_instrcmpl(target, &dscr, true);
	if (final_retval == ERROR_OK)
		final_retval = retval;

	/* Wait until DTRRX is empty (according to ARMv7-A/-R architecture manual
	 * section C8.4.3, checking InstrCmpl_l is not sufficient; one must also
	 * check RXfull_l). Most of the time this will be free because RXfull_l
	 * will be cleared immediately and cached in dscr. However, don't do this
	 * if there is fault, because then the instruction might not have completed
	 * successfully. */
	if (!(dscr & DSCR_STICKY_ABORT_PRECISE)) {
		retval = cortex_a_wait_dscr_bits(target, DSCR_DTRRX_FULL_LATCHED, 0, &dscr);
		if (retval != ERROR_OK)
			return retval;
	}

	/* If there were any sticky abort flags, clear them. */
	if (dscr & (DSCR_STICKY_ABORT_PRECISE | DSCR_STICKY_ABORT_IMPRECISE)) {
		fault_dscr = dscr;
		mem_ap_write_atomic_u32(armv7a->arm.debug_ap,
				armv7a->debug_base + CPUDBG_DRCR, DRCR_CLEAR_EXCEPTIONS);
		dscr &= ~(DSCR_STICKY_ABORT_PRECISE | DSCR_STICKY_ABORT_IMPRECISE);
	} else {
		fault_dscr = 0;
	}

	/* Handle synchronous data faults. */
	if (fault_dscr & DSCR_STICKY_ABORT_PRECISE) {
		if (final_retval == ERROR_OK) {
			/* Final return value will reflect cause of fault. */
			retval = cortex_a_read_dfar_dfsr(target, &fault_dfar, &fault_dfsr, &dscr);
			if (retval == ERROR_OK) {
				if (target_to_cortex_a(target)->quiet_data_abort
					)
					LOG_DEBUG("data abort at 0x%08" PRIx32
					    ", dfsr = 0x%08" PRIx32, fault_dfar,
					    fault_dfsr);
				else
					LOG_ERROR("data abort at 0x%08" PRIx32
					    ", dfsr = 0x%08" PRIx32, fault_dfar,
					    fault_dfsr);
				final_retval = cortex_a_dfsr_to_error_code(fault_dfsr);
				if (permission_fault && !(fault_dscr &
					DSCR_STICKY_ABORT_IMPRECISE))
					*permission_fault = fault_dfar ==
					    address && (fault_dfsr & 0x40fU) ==
					    0x0dU;
			} else
				final_retval = retval;
		}
		/* Fault destroyed DFAR/DFSR; restore them. */
		retval = cortex_a_write_dfar_dfsr(target, orig_dfar, orig_dfsr, &dscr);
		if (retval != ERROR_OK) {
			if (permission_fault)
				*permission_fault = false;
			LOG_ERROR("error restoring dfar/dfsr - dscr = 0x%08" PRIx32, dscr);
			if (target_to_cortex_a(target)->breakpoint_store) {
				target_to_cortex_a(
					target)->debug_write_uncertain = true;
				final_retval = retval;
			}
		}
	}

	/* Handle asynchronous data faults. */
	if (fault_dscr & DSCR_STICKY_ABORT_IMPRECISE) {
		if (final_retval == ERROR_OK)
			/* No other error has been recorded so far, so keep this one. */
			final_retval = ERROR_TARGET_DATA_ABORT;
	}

	/* If the DCC is nonempty, clear it. */
	if (dscr & DSCR_DTRTX_FULL_LATCHED) {
		uint32_t dummy;
		retval = mem_ap_read_atomic_u32(armv7a->arm.debug_ap,
				armv7a->debug_base + CPUDBG_DTRTX, &dummy);
		if (final_retval == ERROR_OK)
			final_retval = retval;
	}
	if (dscr & DSCR_DTRRX_FULL_LATCHED) {
		retval = cortex_a_exec_opcode(target, ARMV4_5_MRC(14, 0, 1, 0, 5, 0), &dscr);
		if (final_retval == ERROR_OK)
			final_retval = retval;
	}

	/* Done. */
	return final_retval;
}

static int cortex_a_read_cpu_memory_slow(struct target *target,
	uint32_t size, uint32_t count, uint8_t *buffer, uint32_t *dscr)
{
	/* Reads count objects of size size into *buffer. Old value of DSCR must be
	 * in *dscr; updated to new value. This is slow because it works for
	 * non-word-sized objects. Avoid unaligned accesses as they do not work
	 * on memory address space without "Normal" attribute. If size == 4 and
	 * the address is aligned, cortex_a_read_cpu_memory_fast should be
	 * preferred.
	 * Preconditions:
	 * - Address is in R0.
	 * - R0 is marked dirty.
	 */
	struct armv7a_common *armv7a = target_to_armv7a(target);
	struct arm *arm = &armv7a->arm;
	int retval;

	/* Mark register R1 as dirty, to use for transferring data. */
	arm_reg_current(arm, 1)->dirty = true;

	/* Switch to non-blocking mode if not already in that mode. */
	retval = cortex_a_set_dcc_mode(target, DSCR_EXT_DCC_NON_BLOCKING, dscr);
	if (retval != ERROR_OK)
		return retval;

	/* Go through the objects. */
	while (count) {
		/* Issue a load of the appropriate size to R1. */
		uint32_t opcode, data;
		if (size == 1)
			opcode = ARMV4_5_LDRB_IP(1, 0);
		else if (size == 2)
			opcode = ARMV4_5_LDRH_IP(1, 0);
		else
			opcode = ARMV4_5_LDRW_IP(1, 0);
		retval = cortex_a_exec_opcode(target, opcode, dscr);
		if (retval != ERROR_OK)
			return retval;

		/* Issue a write of R1 to DTRTX. */
		retval = cortex_a_exec_opcode(target, ARMV4_5_MCR(14, 0, 1, 0, 5, 0), dscr);
		if (retval != ERROR_OK)
			return retval;

		/* Check for faults and return early. */
		if (*dscr & (DSCR_STICKY_ABORT_PRECISE | DSCR_STICKY_ABORT_IMPRECISE))
			return ERROR_OK; /* A data fault is not considered a system failure. */

		/* Wait until DTRTX is full (according to ARMv7-A/-R architecture
		 * manual section C8.4.3, checking InstrCmpl_l is not sufficient; one
		 * must also check TXfull_l). Most of the time this will be free
		 * because TXfull_l will be set immediately and cached in dscr. */
		retval = cortex_a_wait_dscr_bits(target, DSCR_DTRTX_FULL_LATCHED,
				DSCR_DTRTX_FULL_LATCHED, dscr);
		if (retval != ERROR_OK)
			return retval;

		/* Read the value transferred to DTRTX into the buffer. */
		retval = mem_ap_read_atomic_u32(armv7a->arm.debug_ap,
				armv7a->debug_base + CPUDBG_DTRTX, &data);
		if (retval != ERROR_OK)
			return retval;
		if (size == 1)
			*buffer = (uint8_t) data;
		else if (size == 2)
			target_buffer_set_u16(target, buffer, (uint16_t) data);
		else
			target_buffer_set_u32(target, buffer, data);

		/* Advance. */
		buffer += size;
		--count;
	}

	return ERROR_OK;
}

static int cortex_a_read_cpu_memory_fast(struct target *target,
	uint32_t count, uint8_t *buffer, uint32_t *dscr)
{
	/* Reads count objects of size 4 into *buffer. Old value of DSCR must be in
	 * *dscr; updated to new value. This is fast but only works for word-sized
	 * objects at aligned addresses.
	 * Preconditions:
	 * - Address is in R0 and must be a multiple of 4.
	 * - R0 is marked dirty.
	 */
	struct armv7a_common *armv7a = target_to_armv7a(target);
	uint32_t u32;
	int retval;

	/* Switch to non-blocking mode if not already in that mode. */
	retval = cortex_a_set_dcc_mode(target, DSCR_EXT_DCC_NON_BLOCKING, dscr);
	if (retval != ERROR_OK)
		return retval;

	/* Issue the LDC instruction via a write to ITR. */
	retval = cortex_a_exec_opcode(target, ARMV4_5_LDC(0, 1, 0, 1, 14, 5, 0, 4), dscr);
	if (retval != ERROR_OK)
		return retval;

	count--;

	if (count > 0) {
		/* Switch to fast mode if not already in that mode. */
		retval = cortex_a_set_dcc_mode(target, DSCR_EXT_DCC_FAST_MODE, dscr);
		if (retval != ERROR_OK)
			return retval;

		/* Latch LDC instruction. */
		retval = mem_ap_write_atomic_u32(armv7a->arm.debug_ap,
				armv7a->debug_base + CPUDBG_ITR, ARMV4_5_LDC(0, 1, 0, 1, 14, 5, 0, 4));
		if (retval != ERROR_OK)
			return retval;

		/* Read the value transferred to DTRTX into the buffer. Due to fast
		 * mode rules, this blocks until the instruction finishes executing and
		 * then reissues the read instruction to read the next word from
		 * memory. The last read of DTRTX in this call reads the second-to-last
		 * word from memory and issues the read instruction for the last word.
		 */
		retval = mem_ap_read_buf_noincr(armv7a->arm.debug_ap, buffer,
				4, count, armv7a->debug_base + CPUDBG_DTRTX);
		if (retval != ERROR_OK)
			return retval;

		/* Advance. */
		buffer += count * 4;
	}

	/* Wait for last issued instruction to complete. */
	retval = cortex_a_wait_instrcmpl(target, dscr, false);
	if (retval != ERROR_OK)
		return retval;

	/* Switch to non-blocking mode if not already in that mode. */
	retval = cortex_a_set_dcc_mode(target, DSCR_EXT_DCC_NON_BLOCKING, dscr);
	if (retval != ERROR_OK)
		return retval;

	/* Check for faults and return early. */
	if (*dscr & (DSCR_STICKY_ABORT_PRECISE | DSCR_STICKY_ABORT_IMPRECISE))
		return ERROR_OK; /* A data fault is not considered a system failure. */

	/* Wait until DTRTX is full (according to ARMv7-A/-R architecture manual
	 * section C8.4.3, checking InstrCmpl_l is not sufficient; one must also
	 * check TXfull_l). Most of the time this will be free because TXfull_l
	 * will be set immediately and cached in dscr. */
	retval = cortex_a_wait_dscr_bits(target, DSCR_DTRTX_FULL_LATCHED,
			DSCR_DTRTX_FULL_LATCHED, dscr);
	if (retval != ERROR_OK)
		return retval;

	/* Read the value transferred to DTRTX into the buffer. This is the last
	 * word. */
	retval = mem_ap_read_atomic_u32(armv7a->arm.debug_ap,
			armv7a->debug_base + CPUDBG_DTRTX, &u32);
	if (retval != ERROR_OK)
		return retval;
	target_buffer_set_u32(target, buffer, u32);

	return ERROR_OK;
}

static int cortex_a_read_cpu_memory(struct target *target,
	uint32_t address, uint32_t size,
	uint32_t count, uint8_t *buffer)
{
	/* Read memory through the CPU. */
	int retval, final_retval;
	struct armv7a_common *armv7a = target_to_armv7a(target);
	struct arm *arm = &armv7a->arm;
	uint32_t dscr, orig_dfar, orig_dfsr, fault_dscr, fault_dfar, fault_dfsr;

	LOG_DEBUG("Reading CPU memory address 0x%" PRIx32 " size %"  PRIu32 " count %"  PRIu32,
			  address, size, count);
	if (target->state != TARGET_HALTED) {
		LOG_WARNING("target not halted");
		return ERROR_TARGET_NOT_HALTED;
	}

	if (!count)
		return ERROR_OK;

	/* Clear any abort. */
	retval = mem_ap_write_atomic_u32(armv7a->arm.debug_ap,
			armv7a->debug_base + CPUDBG_DRCR, DRCR_CLEAR_EXCEPTIONS);
	if (retval != ERROR_OK)
		return retval;

	/* Read DSCR */
	retval = mem_ap_read_atomic_u32(armv7a->arm.debug_ap,
			armv7a->debug_base + CPUDBG_DSCR, &dscr);
	if (retval != ERROR_OK)
		return retval;

	/* Switch to non-blocking mode if not already in that mode. */
	retval = cortex_a_set_dcc_mode(target, DSCR_EXT_DCC_NON_BLOCKING, &dscr);
	if (retval != ERROR_OK)
		return retval;

	/* Mark R0 as dirty. */
	arm_reg_current(arm, 0)->dirty = true;

	/* Read DFAR and DFSR, as they will be modified in the event of a fault. */
	retval = cortex_a_read_dfar_dfsr(target, &orig_dfar, &orig_dfsr, &dscr);
	if (retval != ERROR_OK)
		return retval;

	/* Get the memory address into R0. */
	retval = mem_ap_write_atomic_u32(armv7a->arm.debug_ap,
			armv7a->debug_base + CPUDBG_DTRRX, address);
	if (retval != ERROR_OK)
		return retval;
	retval = cortex_a_exec_opcode(target, ARMV4_5_MRC(14, 0, 0, 0, 5, 0), &dscr);
	if (retval != ERROR_OK)
		return retval;

	if (size == 4 && (address % 4) == 0) {
		/* We are doing a word-aligned transfer, so use fast mode. */
		retval = cortex_a_read_cpu_memory_fast(target, count, buffer, &dscr);
	} else {
		/* Use slow path. Adjust size for aligned accesses */
		switch (address % 4) {
			case 1:
			case 3:
				count *= size;
				size = 1;
				break;
			case 2:
				if (size == 4) {
					count *= 2;
					size = 2;
				}
				break;
			case 0:
			default:
				break;
		}
		retval = cortex_a_read_cpu_memory_slow(target, size, count, buffer, &dscr);
	}

	final_retval = retval;

	/* Switch to non-blocking mode if not already in that mode. */
	retval = cortex_a_set_dcc_mode(target, DSCR_EXT_DCC_NON_BLOCKING, &dscr);
	if (final_retval == ERROR_OK)
		final_retval = retval;

	/* Wait for last issued instruction to complete. */
	retval = cortex_a_wait_instrcmpl(target, &dscr, true);
	if (final_retval == ERROR_OK)
		final_retval = retval;

	/* If there were any sticky abort flags, clear them. */
	if (dscr & (DSCR_STICKY_ABORT_PRECISE | DSCR_STICKY_ABORT_IMPRECISE)) {
		fault_dscr = dscr;
		mem_ap_write_atomic_u32(armv7a->arm.debug_ap,
				armv7a->debug_base + CPUDBG_DRCR, DRCR_CLEAR_EXCEPTIONS);
		dscr &= ~(DSCR_STICKY_ABORT_PRECISE | DSCR_STICKY_ABORT_IMPRECISE);
	} else {
		fault_dscr = 0;
	}

	/* Handle synchronous data faults. */
	if (fault_dscr & DSCR_STICKY_ABORT_PRECISE) {
		if (final_retval == ERROR_OK) {
			/* Final return value will reflect cause of fault. */
			retval = cortex_a_read_dfar_dfsr(target, &fault_dfar, &fault_dfsr, &dscr);
			if (retval == ERROR_OK) {
				LOG_ERROR("data abort at 0x%08" PRIx32 ", dfsr = 0x%08" PRIx32, fault_dfar, fault_dfsr);
				final_retval = cortex_a_dfsr_to_error_code(fault_dfsr);
			} else
				final_retval = retval;
		}
		/* Fault destroyed DFAR/DFSR; restore them. */
		retval = cortex_a_write_dfar_dfsr(target, orig_dfar, orig_dfsr, &dscr);
		if (retval != ERROR_OK)
			LOG_ERROR("error restoring dfar/dfsr - dscr = 0x%08" PRIx32, dscr);
	}

	/* Handle asynchronous data faults. */
	if (fault_dscr & DSCR_STICKY_ABORT_IMPRECISE) {
		if (final_retval == ERROR_OK)
			/* No other error has been recorded so far, so keep this one. */
			final_retval = ERROR_TARGET_DATA_ABORT;
	}

	/* If the DCC is nonempty, clear it. */
	if (dscr & DSCR_DTRTX_FULL_LATCHED) {
		uint32_t dummy;
		retval = mem_ap_read_atomic_u32(armv7a->arm.debug_ap,
				armv7a->debug_base + CPUDBG_DTRTX, &dummy);
		if (final_retval == ERROR_OK)
			final_retval = retval;
	}
	if (dscr & DSCR_DTRRX_FULL_LATCHED) {
		retval = cortex_a_exec_opcode(target, ARMV4_5_MRC(14, 0, 1, 0, 5, 0), &dscr);
		if (final_retval == ERROR_OK)
			final_retval = retval;
	}

	/* Done. */
	return final_retval;
}


/*
 * Cortex-A Memory access
 *
 * This is same Cortex-M3 but we must also use the correct
 * ap number for every access.
 */

static int cortex_a_read_phys_memory(struct target *target,
	target_addr_t address, uint32_t size,
	uint32_t count, uint8_t *buffer)
{
	int retval;

	if (!count || !buffer)
		return ERROR_COMMAND_SYNTAX_ERROR;

	LOG_DEBUG("Reading memory at real address " TARGET_ADDR_FMT "; size %" PRIu32 "; count %" PRIu32,
		address, size, count);

	/* read memory through the CPU */
	cortex_a_prep_memaccess(target, 1);
	retval = cortex_a_read_cpu_memory(target, address, size, count, buffer);
	cortex_a_post_memaccess(target, 1);

	return retval;
}

static int cortex_a_read_memory(struct target *target, target_addr_t address,
	uint32_t size, uint32_t count, uint8_t *buffer)
{
	int retval;

	/* cortex_a handles unaligned memory access */
	LOG_DEBUG("Reading memory at address " TARGET_ADDR_FMT "; size %" PRIu32 "; count %" PRIu32,
		address, size, count);

	cortex_a_prep_memaccess(target, 0);
	retval = cortex_a_read_cpu_memory(target, address, size, count, buffer);
	cortex_a_post_memaccess(target, 0);

	return retval;
}

/*
 * Write memory through a Cortex-R core with its MPU switched off. The MPU
 * also sets the memory attributes, which switching it off changes, so clean
 * and invalidate the data cache lines around the write, whichever way it went,
 * and invalidate the instruction cache lines in case it was code.
 */
static int cortex_r_write_memory_mpu_off(struct target *target,
	target_addr_t address, uint32_t size, uint32_t count,
	const uint8_t *buffer)
{
	struct cortex_a_common *cortex_a = target_to_cortex_a(target);
	struct armv7a_common *armv7a = target_to_armv7a(target);
	const uint32_t sctlr = cortex_a->cp15_control_reg_curr;
	const uint32_t length = size * count;
	uint32_t dscr = DSCR_INSTR_COMP;
	int retval, restore;

	LOG_TARGET_DEBUG(target, "retrying the write at " TARGET_ADDR_FMT
		" with the MPU off", address);

	retval = armv7a_cache_flush_virt(target, address, length);
	if (retval != ERROR_OK)
		return retval;
	retval = armv7a->arm.mcr(target, 15, 0, 0, 1, 0, sctlr & ~0x1U);
	if (retval == ERROR_OK) {
		cortex_a->cp15_control_reg_curr = sctlr & ~0x1U;
		retval = cortex_a_exec_opcode(target, ARMV4_5_MCR(15, 0, 0, 7,
			5, 4), &dscr);
	}
	if (retval == ERROR_OK) {
		retval = cortex_a_write_cpu_memory(target, address, size, count,
			buffer, NULL);
		/* Finish maintenance before a failed SCTLR restore can leave
		 * the memory attributes unknown. Cortex-R uses the same
		 * addresses with the MPU on or off, and the cache enables have
		 * not changed. */
		if (!cortex_a->debug_write_uncertain) {
			int flush = armv7a_cache_flush_virt(target, address,
				length);
			int ic = armv7a->armv7a_mmu.armv7a_cache.i_cache_enabled
				?
				armv7a_l1_i_cache_inval_virt(target, address,
					length) : ERROR_OK;
			if (retval == ERROR_OK)
				retval = flush != ERROR_OK ? flush : ic;
		}
	}

	restore = armv7a->arm.mcr(target, 15, 0, 0, 1, 0, sctlr);
	if (restore == ERROR_OK)
		restore = cortex_a_exec_opcode(target, ARMV4_5_MCR(15, 0, 0, 7,
			5, 4), &dscr);
	if (restore != ERROR_OK) {
		cortex_a->debug_write_uncertain = true;
		LOG_TARGET_ERROR(target, "could not confirm MPU restoration");
		return restore;
	}
	cortex_a->cp15_control_reg_curr = sctlr;
	return retval;
}

/* Retry only a single breakpoint store with a confirmed MPU permission
 * fault. */
static int cortex_a_write_cpu_memory_any(struct target *target,
	target_addr_t address, uint32_t size, uint32_t count,
	const uint8_t *buffer)
{
	struct cortex_a_common *cortex_a = target_to_cortex_a(target);
	struct armv7a_common *armv7a = target_to_armv7a(target);
	bool retry = armv7a->is_armv7r && cortex_a->breakpoint_store &&
		(cortex_a->cp15_control_reg_curr & 0x1U) && count == 1 &&
		(size == 2 || size == 4) && !(address & (size - 1));
	if (cortex_a->debug_write_uncertain)
		return ERROR_FAIL;
	bool permission_fault;
	int rc = cortex_a_write_cpu_memory(target, address, size, count, buffer,
					retry ? &permission_fault : NULL);
	if (rc != ERROR_OK && retry && permission_fault &&
		!cortex_a->debug_write_uncertain)
		rc = cortex_r_write_memory_mpu_off(target, address, size, count,
			buffer);
	return rc;
}

static int cortex_a_write_phys_memory(struct target *target,
	target_addr_t address, uint32_t size,
	uint32_t count, const uint8_t *buffer)
{
	int retval;

	if (!count || !buffer)
		return ERROR_COMMAND_SYNTAX_ERROR;

	LOG_DEBUG("Writing memory to real address " TARGET_ADDR_FMT "; size %" PRIu32 "; count %" PRIu32,
		address, size, count);

	/* write memory through the CPU */
	cortex_a_prep_memaccess(target, 1);
	retval = cortex_a_write_cpu_memory_any(target, address, size, count,
		buffer);
	cortex_a_post_memaccess(target, 1);

	return retval;
}

static int cortex_a_write_memory(struct target *target, target_addr_t address,
	uint32_t size, uint32_t count, const uint8_t *buffer)
{
	int retval;

	/* cortex_a handles unaligned memory access */
	LOG_DEBUG("Writing memory at address " TARGET_ADDR_FMT "; size %" PRIu32 "; count %" PRIu32,
		address, size, count);

	/* The breakpoint wrapper already checked its cache maintenance. */
	if (!target_to_cortex_a(target)->breakpoint_store)
		armv7a_cache_auto_flush_on_write(target, address, size * count);

	cortex_a_prep_memaccess(target, 0);
	retval = cortex_a_write_cpu_memory_any(target, address, size, count,
		buffer);
	cortex_a_post_memaccess(target, 0);
	return retval;
}

static int cortex_a_read_buffer(struct target *target, target_addr_t address,
				uint32_t count, uint8_t *buffer)
{
	uint32_t size;

	/* Align up to maximum 4 bytes. The loop condition makes sure the next pass
	 * will have something to do with the size we leave to it. */
	for (size = 1; size < 4 && count >= size * 2 + (address & size); size *= 2) {
		if (address & size) {
			int retval = target_read_memory(target, address, size, 1, buffer);
			if (retval != ERROR_OK)
				return retval;
			address += size;
			count -= size;
			buffer += size;
		}
	}

	/* Read the data with as large access size as possible. */
	for (; size > 0; size /= 2) {
		uint32_t aligned = count - count % size;
		if (aligned > 0) {
			int retval = target_read_memory(target, address, size, aligned / size, buffer);
			if (retval != ERROR_OK)
				return retval;
			address += aligned;
			count -= aligned;
			buffer += aligned;
		}
	}

	return ERROR_OK;
}

static int cortex_a_write_buffer(struct target *target, target_addr_t address,
				 uint32_t count, const uint8_t *buffer)
{
	uint32_t size;

	/* Align up to maximum 4 bytes. The loop condition makes sure the next pass
	 * will have something to do with the size we leave to it. */
	for (size = 1; size < 4 && count >= size * 2 + (address & size); size *= 2) {
		if (address & size) {
			int retval = target_write_memory(target, address, size, 1, buffer);
			if (retval != ERROR_OK)
				return retval;
			address += size;
			count -= size;
			buffer += size;
		}
	}

	/* Write the data with as large access size as possible. */
	for (; size > 0; size /= 2) {
		uint32_t aligned = count - count % size;
		if (aligned > 0) {
			int retval = target_write_memory(target, address, size, aligned / size, buffer);
			if (retval != ERROR_OK)
				return retval;
			address += aligned;
			count -= aligned;
			buffer += aligned;
		}
	}

	return ERROR_OK;
}

/**
 * Fetch size 32-bit words of DCC data for the "debugmsg" ASCII/hex modes.
 * Mirrors arm7_9_target_request_data(): the single-word "charmsg" mode never
 * calls this, but target_request_debugmsgs_command() requires target_type's
 * target_request_data to be non-NULL before it will enable *any* mode
 * (handle_target_request_debugmsgs_command() in target_request.c), so this
 * has to exist for charmsg to become reachable at all.
 */
static int cortex_a_target_request_data(struct target *target, uint32_t size,
	uint8_t *buffer)
{
	struct armv7a_common *armv7a = target_to_armv7a(target);
	uint32_t i;

	for (i = 0; i < size; i++) {
		uint32_t data;
		uint32_t dscr;
		int retval;
		int64_t then;

		retval = mem_ap_read_atomic_u32(armv7a->arm.debug_ap,
				armv7a->debug_base + CPUDBG_DSCR, &dscr);
		if (retval != ERROR_OK)
			return retval;

		then = timeval_ms();
		while (!(dscr & DSCR_DTR_TX_FULL)) {
			retval = mem_ap_read_atomic_u32(armv7a->arm.debug_ap,
					armv7a->debug_base + CPUDBG_DSCR, &dscr);
			if (retval != ERROR_OK)
				return retval;
			if (timeval_ms() > then + 1000) {
				LOG_ERROR("Timeout waiting for dtr tx full");
				return ERROR_FAIL;
			}
		}

		retval = mem_ap_read_atomic_u32(armv7a->arm.debug_ap,
				armv7a->debug_base + CPUDBG_DTRTX, &data);
		if (retval != ERROR_OK)
			return retval;

		h_u32_to_le(buffer + (i * 4), data);
	}

	return ERROR_OK;
}

/* Words drained from one target per timer tick: bounds the batch so a
 * continuously writing target cannot monopolise the polling callback. */
#define DBGMSG_DRAIN_BUDGET	4096U

static int cortex_a_handle_target_request(void *priv)
{
	struct target *target = priv;
	struct armv7a_common *armv7a = target_to_armv7a(target);
	int retval;

	if (!target_was_examined(target))
		return ERROR_OK;
	if (!target->dbg_msg_enabled)
		return ERROR_OK;
	/* The console owns DBGDTRTX while it runs; see dcc_rtt_start(). */
	if (target_to_cortex_a(target)->dcc_rtt_active && rtt_started())
		return ERROR_OK;

	if (target->state == TARGET_RUNNING) {
		uint32_t request;
		uint32_t dscr;
		retval = mem_ap_read_atomic_u32(armv7a->arm.debug_ap,
				armv7a->debug_base + CPUDBG_DSCR, &dscr);

		/*
		 * Drain what the target has queued. A target that waits for the
		 * host before each write keeps the channel full for as long as it
		 * has output, so a still-full channel says nothing about whether
		 * that target is stuck, and failing here would put the error text
		 * into the stream being carried. Bound the batch instead, so one
		 * chatty target cannot monopolise this callback, and let the next
		 * tick resume where this one stopped.
		 */
		unsigned int budget = DBGMSG_DRAIN_BUDGET;

		while ((dscr & DSCR_DTR_TX_FULL) && (retval == ERROR_OK)
				&& (budget > 0)) {
			budget--;
			retval = mem_ap_read_atomic_u32(armv7a->arm.debug_ap,
					armv7a->debug_base + CPUDBG_DTRTX, &request);
			if (retval == ERROR_OK) {
				target_request(target, request);
				retval = mem_ap_read_atomic_u32(armv7a->arm.debug_ap,
						armv7a->debug_base + CPUDBG_DSCR, &dscr);
			}
		}
	}

	return ERROR_OK;
}

/*
 * Cortex-A target information and configuration
 */

static int cortex_a_examine_first(struct target *target)
{
	struct cortex_a_common *cortex_a = target_to_cortex_a(target);
	struct armv7a_common *armv7a = &cortex_a->armv7a_common;
	struct cortex_a_private_config *pc = target->private_config;

	int i;
	int retval = ERROR_OK;
	uint32_t didr, cpuid, dbg_osreg, dbg_idpfr1;
	int bit31_error_valid = 0;

	if (!pc) {
		LOG_ERROR("Configuration is not initialized!");
		return ERROR_FAIL;
	}

	if (!armv7a->arm.debug_ap) {
		LOG_ERROR("Could not find the MEM-AP this target is attached to");
		return ERROR_FAIL;
	}

	if (mem_ap_get_type(armv7a->arm.debug_ap) == MEM_AP_TYPE_ADIV5) {
		struct adiv5_ap *ap = (struct adiv5_ap *)mem_ap_get_type_obj(armv7a->arm.debug_ap);
		/* Only change the value if it was not overwritten already during
		 * the configuration step.
		 */
		if (ap->memaccess_tck == ADIV5_MEMACCESS_TCK_DEFAULT)
			ap->memaccess_tck = 80;
		if (!is_adiv6(ap->dap))
			/* The bit 31 error only make sense if we are talking to an ADIv5 or
			   earlier DAP. */
			bit31_error_valid = 1;
	}

	if (!target->dbgbase_set) {
		/* Not yet supported on MEM-APs which don't have a DAP */
		if (mem_ap_get_type(armv7a->arm.debug_ap) != MEM_AP_TYPE_ADIV5) {
			LOG_ERROR("%s's dbgbase is not set", target->cmd_name);
			return ERROR_FAIL;
		}
		struct adiv5_ap *ap = (struct adiv5_ap *)mem_ap_get_type_obj(armv7a->arm.debug_ap);
		LOG_DEBUG("%s's dbgbase is not set, trying to detect using the ROM table",
			  target->cmd_name);
		/* Lookup Processor DAP */
		retval = dap_lookup_cs_component(ap, ARM_CS_C9_DEVTYPE_CORE_DEBUG,
				&armv7a->debug_base, target->coreid);
		if (retval != ERROR_OK) {
			LOG_ERROR("Can't detect %s's dbgbase from the ROM table; you need to specify it explicitly.",
				  target->cmd_name);
			return retval;
		}
		LOG_DEBUG("Detected core %" PRId32 " dbgbase: " TARGET_ADDR_FMT,
			  target->coreid, armv7a->debug_base);
	} else
		armv7a->debug_base = target->dbgbase;

	if (bit31_error_valid && ((armv7a->debug_base & (1UL<<31)) == 0))
		LOG_WARNING("Debug base address for target %s has bit 31 set to 0. Access to debug registers will likely fail!\n"
			    "Please fix the target configuration.", target_name(target));

	retval = mem_ap_read_atomic_u32(armv7a->arm.debug_ap,
			armv7a->debug_base + CPUDBG_DIDR, &didr);
	if (retval != ERROR_OK) {
		LOG_DEBUG("Examine %s failed", "DIDR");
		return retval;
	}

	retval = mem_ap_read_atomic_u32(armv7a->arm.debug_ap,
			armv7a->debug_base + CPUDBG_CPUID, &cpuid);
	if (retval != ERROR_OK) {
		LOG_DEBUG("Examine %s failed", "CPUID");
		return retval;
	}

	LOG_DEBUG("didr = 0x%08" PRIx32, didr);
	LOG_DEBUG("cpuid = 0x%08" PRIx32, cpuid);

	cortex_a->didr = didr;
	cortex_a->cpuid = cpuid;

	retval = mem_ap_read_atomic_u32(armv7a->arm.debug_ap,
				    armv7a->debug_base + CPUDBG_PRSR, &dbg_osreg);
	if (retval != ERROR_OK)
		return retval;
	LOG_DEBUG("target->coreid %" PRId32 " DBGPRSR  0x%" PRIx32, target->coreid, dbg_osreg);

	if ((dbg_osreg & PRSR_POWERUP_STATUS) == 0) {
		LOG_ERROR("target->coreid %" PRId32 " powered down!", target->coreid);
		target->state = TARGET_UNKNOWN; /* TARGET_NO_POWER? */
		return ERROR_TARGET_INIT_FAILED;
	}

	if (dbg_osreg & (PRSR_RESET_STATUS | PRSR_STICKY_RESET_STATUS)) {
		LOG_DEBUG("target->coreid %" PRId32 " was reset!", target->coreid);
		if (armv7a->arm.core_cache)
			register_cache_invalidate(armv7a->arm.core_cache);
		armv7a->armv7a_mmu.cached = 0;
		target->state = TARGET_RESET;
		if (dbg_osreg & PRSR_RESET_STATUS)
			return ERROR_WAIT;
	}

	/* Read DBGOSLSR and check if OSLK is implemented */
	retval = mem_ap_read_atomic_u32(armv7a->arm.debug_ap,
				armv7a->debug_base + CPUDBG_OSLSR, &dbg_osreg);
	if (retval != ERROR_OK)
		return retval;
	LOG_DEBUG("target->coreid %" PRId32 " DBGOSLSR 0x%" PRIx32, target->coreid, dbg_osreg);

	/* check if OS Lock is implemented */
	if ((dbg_osreg & OSLSR_OSLM) == OSLSR_OSLM0 || (dbg_osreg & OSLSR_OSLM) == OSLSR_OSLM1) {
		/* check if OS Lock is set */
		if (dbg_osreg & OSLSR_OSLK) {
			LOG_DEBUG("target->coreid %" PRId32 " OSLock set! Trying to unlock", target->coreid);

			retval = mem_ap_write_atomic_u32(armv7a->arm.debug_ap,
							armv7a->debug_base + CPUDBG_OSLAR,
							0);
			if (retval == ERROR_OK)
				retval = mem_ap_read_atomic_u32(armv7a->arm.debug_ap,
							armv7a->debug_base + CPUDBG_OSLSR, &dbg_osreg);

			/* if we fail to access the register or cannot reset the OSLK bit, bail out */
			if (retval != ERROR_OK || (dbg_osreg & OSLSR_OSLK) != 0) {
				LOG_ERROR("target->coreid %" PRId32 " OSLock sticky, core not powered?",
						target->coreid);
				target->state = TARGET_UNKNOWN; /* TARGET_NO_POWER? */
				return ERROR_TARGET_INIT_FAILED;
			}
		}
	}

	retval = mem_ap_read_atomic_u32(armv7a->arm.debug_ap,
				 armv7a->debug_base + CPUDBG_ID_PFR1, &dbg_idpfr1);
	if (retval != ERROR_OK)
		return retval;

	if (dbg_idpfr1 & 0x000000f0) {
		LOG_DEBUG("target->coreid %" PRId32 " has security extensions",
				target->coreid);
		armv7a->arm.core_type = ARM_CORE_TYPE_SEC_EXT;
	}
	if (dbg_idpfr1 & 0x0000f000) {
		LOG_DEBUG("target->coreid %" PRId32 " has virtualization extensions",
				target->coreid);
		/*
		 * overwrite and simplify the checks.
		 * virtualization extensions require implementation of security extension
		 */
		armv7a->arm.core_type = ARM_CORE_TYPE_VIRT_EXT;
	}

	/* Re-examination clears examined, but existing GDB cache identities survive. */
	if (!armv7a->arm.core_cache) {
		retval = cortex_a_dpm_setup(cortex_a, didr);
		if (retval != ERROR_OK)
			return retval;
	}

	/* Keep configured pairs across reset or reconnect to the same core. */
	int brp_num = ((didr >> 24) & 0x0F) + 1;
	int brp_num_context = ((didr >> 20) & 0x0F) + 1;
	if (cortex_a->brp_list && (cortex_a->brp_num != brp_num ||
			cortex_a->brp_num_context != brp_num_context)) {
		LOG_ERROR("%s: breakpoint geometry changed during examination", target_name(target));
		return ERROR_TARGET_INIT_FAILED;
	}
	cortex_a->brp_num = brp_num;
	cortex_a->brp_num_context = brp_num_context;
	if (!cortex_a->brp_list) {
		cortex_a->brp_list = calloc(brp_num, sizeof(struct cortex_a_brp));
		if (!cortex_a->brp_list)
			return ERROR_FAIL;
		cortex_a->brp_num_available = brp_num;
		for (i = 0; i < brp_num; i++) {
			cortex_a->brp_list[i].type = i < brp_num - brp_num_context ?
					BRP_NORMAL : BRP_CONTEXT;
			cortex_a->brp_list[i].brpn = i;
		}
	}

	LOG_DEBUG("Configured %i hw breakpoints", cortex_a->brp_num);

	int wrp_num = ((didr >> 28) & 0x0F) + 1;
	if (cortex_a->wrp_list && cortex_a->wrp_num != wrp_num) {
		LOG_ERROR("%s: watchpoint geometry changed during examination", target_name(target));
		return ERROR_TARGET_INIT_FAILED;
	}
	cortex_a->wrp_num = wrp_num;
	if (!cortex_a->wrp_list) {
		cortex_a->wrp_list = calloc(wrp_num, sizeof(struct cortex_a_wrp));
		if (!cortex_a->wrp_list)
			return ERROR_FAIL;
		cortex_a->wrp_num_available = wrp_num;
		for (i = 0; i < wrp_num; i++)
			cortex_a->wrp_list[i].wrpn = i;
	}

	LOG_DEBUG("Configured %i hw watchpoints", cortex_a->wrp_num);

	target_set_examined(target);
	return ERROR_OK;
}

static int cortex_a_examine(struct target *target)
{
	int retval = ERROR_OK;

	/* Reestablish communication after target reset */
	retval = cortex_a_examine_first(target);

	/* Configure core debug access */
	if (retval == ERROR_OK)
		retval = cortex_a_init_debug_access(target);

	return retval;
}

/*
 *	Cortex-A target creation and initialization
 */

static int cortex_a_init_target(struct command_context *cmd_ctx,
	struct target *target)
{
	/* examine_first() does a bunch of this */
	arm_semihosting_init(target);
	return ERROR_OK;
}

static int cortex_a_init_arch_info(struct target *target,
	struct cortex_a_common *cortex_a, struct mem_ap *mem_ap)
{
	struct armv7a_common *armv7a = &cortex_a->armv7a_common;

	/* Setup struct cortex_a_common */
	cortex_a->common_magic = CORTEX_A_COMMON_MAGIC;
	armv7a->arm.debug_ap = mem_ap;

	/* register arch-specific functions */
	armv7a->examine_debug_reason = NULL;

	armv7a->post_debug_entry = cortex_a_post_debug_entry;

	armv7a->pre_restore_context = NULL;

	armv7a->armv7a_mmu.read_physical_memory = cortex_a_read_phys_memory;


/*	arm7_9->handle_target_request = cortex_a_handle_target_request; */

	/* REVISIT v7a setup should be in a v7a-specific routine */
	armv7a_init_arch_info(target, armv7a);
	target_register_timer_callback(cortex_a_handle_target_request, 1,
		TARGET_TIMER_TYPE_PERIODIC, target);

	return ERROR_OK;
}

static int cortex_a_jim_configure(struct target *target, struct jim_getopt_info *goi)
{
	struct cortex_a_private_config *pc;

	pc = (struct cortex_a_private_config *)target->private_config;
	if (!pc) {
			pc = calloc(1, sizeof(struct cortex_a_private_config));
			target->private_config = pc;
	}

	return mem_ap_find_configure(goi, &pc->mem_ap_pc);
}

static int cortex_a_target_create(struct target *target, Jim_Interp *interp)
{
	struct cortex_a_common *cortex_a;
	struct cortex_a_private_config *pc;
	struct mem_ap *mem_ap;

	if (!target->private_config)
		return ERROR_FAIL;

	pc = (struct cortex_a_private_config *)target->private_config;
	mem_ap = mem_ap_find(target, &pc->mem_ap_pc, MEM_AP_BUS_TYPE_UNKNOWN);
	if (mem_ap == NULL) {
		LOG_ERROR("MEM-AP not configured");
		return ERROR_FAIL;
	}

	cortex_a = calloc(1, sizeof(struct cortex_a_common));
	if (!cortex_a) {
		LOG_ERROR("Out of memory");
		return ERROR_FAIL;
	}
	cortex_a->common_magic = CORTEX_A_COMMON_MAGIC;
	cortex_a->armv7a_common.is_armv7r = false;
	cortex_a->armv7a_common.arm.arm_vfp_version = ARM_VFP_V3;

	return cortex_a_init_arch_info(target, cortex_a, mem_ap);
}

static int cortex_r4_target_create(struct target *target, Jim_Interp *interp)
{
	struct cortex_a_common *cortex_a;
	struct cortex_a_private_config *pc;
	struct mem_ap *mem_ap;

	pc = (struct cortex_a_private_config *)target->private_config;
	mem_ap = mem_ap_find(target, &pc->mem_ap_pc, MEM_AP_BUS_TYPE_UNKNOWN);
	if (mem_ap == NULL) {
		LOG_ERROR("MEM-AP not configured");
		return ERROR_FAIL;
	}

	cortex_a = calloc(1, sizeof(struct cortex_a_common));
	if (!cortex_a) {
		LOG_ERROR("Out of memory");
		return ERROR_FAIL;
	}
	cortex_a->common_magic = CORTEX_A_COMMON_MAGIC;
	cortex_a->armv7a_common.is_armv7r = true;
	/* The Cortex-R profile implements VFPv3-D16 where it has an FPU at all,
	 * so d16..d31 are never present. cortex_a_check_vfp() makes the
	 * registers read as zero if this core turns out to have no FPU.
	 */
	cortex_a->armv7a_common.arm.arm_vfp_version = ARM_VFP_V3;
	cortex_a->armv7a_common.arm.arm_vfp_d16 = true;

	return cortex_a_init_arch_info(target, cortex_a, mem_ap);
}

static void cortex_a_deinit_target(struct target *target)
{
	struct cortex_a_common *cortex_a = target_to_cortex_a(target);
	struct armv7a_common *armv7a = &cortex_a->armv7a_common;
	struct arm_dpm *dpm = &armv7a->dpm;
	uint32_t dscr;
	int retval;

	if (target_was_examined(target)) {
		/* Disable halt for breakpoint, watchpoint and vector catch */
		retval = mem_ap_read_atomic_u32(armv7a->arm.debug_ap,
				armv7a->debug_base + CPUDBG_DSCR, &dscr);
		if (retval == ERROR_OK)
			mem_ap_write_atomic_u32(armv7a->arm.debug_ap,
					armv7a->debug_base + CPUDBG_DSCR,
					dscr & ~DSCR_HALT_DBG_MODE);
	}

	if (armv7a->arm.debug_ap) {
		mem_ap_flush (armv7a->arm.debug_ap);
		mem_ap_release (armv7a->arm.debug_ap);
	}
	
	free(cortex_a->wrp_list);
	free(cortex_a->brp_list);
	arm_free_reg_cache(dpm->arm);
	free(dpm->dbp);
	free(dpm->dwp);
	free(target->private_config);
	free(cortex_a);
}

static int cortex_a_mmu(struct target *target, int *enabled)
{
	struct armv7a_common *armv7a = target_to_armv7a(target);

	if (target->state != TARGET_HALTED) {
		LOG_ERROR("%s: target not halted", __func__);
		return ERROR_TARGET_INVALID;
	}

	if (armv7a->is_armv7r)
		*enabled = 0;
	else
		*enabled = target_to_cortex_a(target)->armv7a_common.armv7a_mmu.mmu_enabled;

	return ERROR_OK;
}

static int cortex_a_virt2phys(struct target *target,
	target_addr_t virt, target_addr_t *phys)
{
	int retval;
	int mmu_enabled = 0;

	/*
	 * If the MMU was not enabled at debug entry, there is no
	 * way of knowing if there was ever a valid configuration
	 * for it and thus it's not safe to enable it. In this case,
	 * just return the virtual address as physical.
	 */
	cortex_a_mmu(target, &mmu_enabled);
	if (!mmu_enabled) {
		*phys = virt;
		return ERROR_OK;
	}

	/* mmu must be enable in order to get a correct translation */
	retval = cortex_a_mmu_modify(target, 1);
	if (retval != ERROR_OK)
		return retval;
	return armv7a_mmu_translate_va_pa(target, (uint32_t)virt,
						    phys, 1);
}

COMMAND_HANDLER(cortex_a_handle_cache_info_command)
{
	struct target *target = get_current_target(CMD_CTX);
	struct armv7a_common *armv7a = target_to_armv7a(target);

	return armv7a_handle_cache_info_command(CMD,
			&armv7a->armv7a_mmu.armv7a_cache);
}


COMMAND_HANDLER(cortex_a_handle_dbginit_command)
{
	struct target *target = get_current_target(CMD_CTX);
	if (!target_was_examined(target)) {
		LOG_ERROR("target not examined yet");
		return ERROR_FAIL;
	}

	return cortex_a_init_debug_access(target);
}

COMMAND_HANDLER(handle_cortex_a_mask_interrupts_command)
{
	struct target *target = get_current_target(CMD_CTX);
	struct cortex_a_common *cortex_a = target_to_cortex_a(target);

	static const struct jim_nvp nvp_maskisr_modes[] = {
		{ .name = "off", .value = CORTEX_A_ISRMASK_OFF },
		{ .name = "on", .value = CORTEX_A_ISRMASK_ON },
		{ .name = NULL, .value = -1 },
	};
	const struct jim_nvp *n;

	if (CMD_ARGC > 0) {
		n = jim_nvp_name2value_simple(nvp_maskisr_modes, CMD_ARGV[0]);
		if (!n->name) {
			LOG_ERROR("Unknown parameter: %s - should be off or on", CMD_ARGV[0]);
			return ERROR_COMMAND_SYNTAX_ERROR;
		}

		cortex_a->isrmasking_mode = n->value;
	}

	n = jim_nvp_value2name_simple(nvp_maskisr_modes, cortex_a->isrmasking_mode);
	command_print(CMD, "cortex_a interrupt mask %s", n->name);

	return ERROR_OK;
}

COMMAND_HANDLER(handle_cortex_a_dacrfixup_command)
{
	struct target *target = get_current_target(CMD_CTX);
	struct cortex_a_common *cortex_a = target_to_cortex_a(target);

	static const struct jim_nvp nvp_dacrfixup_modes[] = {
		{ .name = "off", .value = CORTEX_A_DACRFIXUP_OFF },
		{ .name = "on", .value = CORTEX_A_DACRFIXUP_ON },
		{ .name = NULL, .value = -1 },
	};
	const struct jim_nvp *n;

	if (CMD_ARGC > 0) {
		n = jim_nvp_name2value_simple(nvp_dacrfixup_modes, CMD_ARGV[0]);
		if (!n->name)
			return ERROR_COMMAND_SYNTAX_ERROR;
		cortex_a->dacrfixup_mode = n->value;

	}

	n = jim_nvp_value2name_simple(nvp_dacrfixup_modes, cortex_a->dacrfixup_mode);
	command_print(CMD, "cortex_a domain access control fixup %s", n->name);

	return ERROR_OK;
}

static const struct command_registration cortex_a_exec_command_handlers[] = {
	{
		.name = "cache_info",
		.handler = cortex_a_handle_cache_info_command,
		.mode = COMMAND_EXEC,
		.help = "display information about target caches",
		.usage = "",
	},
	{
		.name = "dbginit",
		.handler = cortex_a_handle_dbginit_command,
		.mode = COMMAND_EXEC,
		.help = "Initialize core debug",
		.usage = "",
	},
	{
		.name = "maskisr",
		.handler = handle_cortex_a_mask_interrupts_command,
		.mode = COMMAND_ANY,
		.help = "mask cortex_a interrupts",
		.usage = "['on'|'off']",
	},
	{
		.name = "dacrfixup",
		.handler = handle_cortex_a_dacrfixup_command,
		.mode = COMMAND_ANY,
		.help = "set domain access control (DACR) to all-manager "
			"on memory access",
		.usage = "['on'|'off']",
	},
	{
		.chain = armv7a_mmu_command_handlers,
	},
	{
		.chain = smp_command_handlers,
	},

	COMMAND_REGISTRATION_DONE
};
/*
 * Bytes taken from the channel in one visit. The channel holds a single word,
 * so a long run only happens when the target refills as fast as this drains,
 * and the bound is what stops a target that always has more to say from
 * holding the polling callback indefinitely.
 */
#define DCC_RTT_READ_BATCH		256U

/* How long to wait for the target to take a byte before giving up on it. */
#define DCC_RTT_WRITE_TIMEOUT_MS	100

/* One channel each way is all the two registers can represent. */
#define DCC_RTT_NUM_CHANNELS		1U

/* Reported as the channel's buffer size: the channel is one word wide. */
#define DCC_RTT_CHANNEL_SIZE		4U

static int dcc_rtt_find_ctrl_block(struct target *target,
		target_addr_t *address, size_t size, const char *id,
		bool *found, void *user_data)
{
	struct armv7a_common *armv7a = target_to_armv7a(target);

	if (!is_armv7a(armv7a)) {
		LOG_ERROR("dcc_rtt: target %s is not an ARMv7-A/R core",
			target_name(target));
		return ERROR_TARGET_INVALID;
	}

	/*
	 * Nothing to search for. The channel is part of the debug unit, so it
	 * is there whenever the debug unit is, and saying so immediately keeps
	 * the generic layer from scanning target memory for a block that will
	 * never appear.
	 */
	*found = true;
	*address = armv7a->debug_base;

	return ERROR_OK;
}

static int dcc_rtt_read_ctrl_block(struct target *target,
		target_addr_t address, struct rtt_control *ctrl,
		void *user_data)
{
	memset(ctrl, 0, sizeof(*ctrl));

	ctrl->address = address;
	strncpy(ctrl->id, "DCC", sizeof(ctrl->id) - 1);
	ctrl->num_up_channels = DCC_RTT_NUM_CHANNELS;
	ctrl->num_down_channels = DCC_RTT_NUM_CHANNELS;

	return ERROR_OK;
}

static int dcc_rtt_read_channel_info(struct target *target,
		const struct rtt_control *ctrl, unsigned int channel,
		enum rtt_channel_type type, struct rtt_channel_info *info,
		void *user_data)
{
	const char *name;

	if (channel >= DCC_RTT_NUM_CHANNELS) {
		info->size = 0;
		return ERROR_OK;
	}

	name = (type == RTT_CHANNEL_TYPE_UP) ? "dcc.up" : "dcc.down";

	if (info->name && info->name_length) {
		strncpy(info->name, name, info->name_length - 1);
		info->name[info->name_length - 1] = '\0';
	}

	info->size = DCC_RTT_CHANNEL_SIZE;
	info->flags = 0;

	return ERROR_OK;
}

/*
 * Target requests read DBGDTRTX too, and neither reader can tell the other's
 * words from its own, so only one of them may run on a target at a time.
 */
static int dcc_rtt_start(struct target *target, const struct rtt_control *ctrl,
		void *user_data)
{
	if (target->dbg_msg_enabled) {
		LOG_ERROR("dcc_rtt: debug messages are enabled on %s and read the "
			"same register, run 'target_request debugmsgs disable' first",
			target_name(target));
		return ERROR_FAIL;
	}

	target_to_cortex_a(target)->dcc_rtt_active = true;

	return ERROR_OK;
}

static int dcc_rtt_stop(struct target *target, void *user_data)
{
	target_to_cortex_a(target)->dcc_rtt_active = false;

	return ERROR_OK;
}

/*
 * Takes what the target has written and hands it to whoever is listening.
 * Only the low byte of each word is carried, which is the shape the target
 * side writes a console in: one character per transfer.
 */
/*
 * Hands one byte to every sink as it arrives. Collecting the whole visit
 * before passing it on would cost nothing in throughput and a great deal in
 * appearance: a byte takes several debug port transactions, so a full batch is
 * seconds on a slow probe, and the console would show nothing at all for that
 * time and then everything at once.
 */
static void dcc_rtt_deliver(struct rtt_sink_list **sinks, uint8_t byte)
{
	for (struct rtt_sink_list *sink = sinks[0]; sink; sink = sink->next)
		sink->read(0, &byte, 1, sink->user_data);
}

static int dcc_rtt_read(struct target *target, const struct rtt_control *ctrl,
		struct rtt_sink_list **sinks, size_t num_channels,
		void *user_data)
{
	struct armv7a_common *armv7a = target_to_armv7a(target);
	size_t length = 0;
	uint32_t dscr;
	int retval;

	if (!num_channels || !sinks[0])
		return ERROR_OK;

	/*
	 * A target that is resetting, powered down or not yet examined cannot
	 * answer. Reporting that as an error would end the console rather than
	 * interrupt it, because rtt.c unregisters its polling callback for good
	 * the first time a read fails. Deliver whatever arrived and leave the
	 * rest to the next poll, so a target reset costs the bytes in flight
	 * instead of the connection.
	 */
	if (!target_was_examined(target))
		return ERROR_OK;

	retval = mem_ap_read_atomic_u32(armv7a->arm.debug_ap,
			armv7a->debug_base + CPUDBG_DSCR, &dscr);
	if (retval != ERROR_OK)
		goto out;

	while ((dscr & DSCR_DTR_TX_FULL) && (length < DCC_RTT_READ_BATCH)) {
		uint32_t data;

		retval = mem_ap_read_atomic_u32(armv7a->arm.debug_ap,
				armv7a->debug_base + CPUDBG_DTRTX, &data);
		if (retval != ERROR_OK)
			goto out;

		length++;
		dcc_rtt_deliver(sinks, (uint8_t)(data & 0xffU));

		retval = mem_ap_read_atomic_u32(armv7a->arm.debug_ap,
				armv7a->debug_base + CPUDBG_DSCR, &dscr);
		if (retval != ERROR_OK)
			goto out;
	}

out:
	if (retval != ERROR_OK)
		LOG_DEBUG("dcc rtt: debug port unreadable, waiting for the next poll");

	return ERROR_OK;
}

/*
 * Hands bytes to the target one word at a time, waiting for it to take each
 * one. Writing while the previous byte is still there would overwrite it,
 * which RXfull reports.
 *
 * Only a running target is written to. A debugger passes its own operands
 * through this same register when it reads or writes registers and memory,
 * and clears whatever it finds there first, so a byte written to a halted
 * core would be consumed by that rather than by the target's console. A byte
 * the target has not taken when it halts goes the same way.
 */
static int dcc_rtt_write(struct target *target, struct rtt_control *ctrl,
		unsigned int channel, const uint8_t *buffer, size_t *length,
		void *user_data)
{
	struct armv7a_common *armv7a = target_to_armv7a(target);
	size_t written = 0;
	int retval = ERROR_OK;

	if (!target_was_examined(target) || target->state != TARGET_RUNNING) {
		LOG_WARNING("dcc_rtt: %s is not running, dropping %zu byte(s)",
			target_name(target), *length);
		*length = 0;
		return ERROR_OK;
	}

	if (channel >= DCC_RTT_NUM_CHANNELS) {
		*length = 0;
		return ERROR_OK;
	}

	while (written < *length) {
		uint32_t dscr;
		int64_t deadline;
		bool ready = false;

		deadline = timeval_ms() + DCC_RTT_WRITE_TIMEOUT_MS;

		do {
			retval = mem_ap_read_atomic_u32(armv7a->arm.debug_ap,
					armv7a->debug_base + CPUDBG_DSCR, &dscr);
			if (retval != ERROR_OK)
				break;

			if (!(dscr & DSCR_DTR_RX_FULL)) {
				ready = true;
				break;
			}
		} while (timeval_ms() < deadline);

		if (retval != ERROR_OK)
			break;

		if (!ready) {
			LOG_WARNING("dcc_rtt: target has not taken input for %d ms, dropping %zu byte(s)",
				DCC_RTT_WRITE_TIMEOUT_MS, *length - written);
			break;
		}

		retval = mem_ap_write_atomic_u32(armv7a->arm.debug_ap,
				armv7a->debug_base + CPUDBG_DTRRX,
				(uint32_t)buffer[written]);
		if (retval != ERROR_OK)
			break;

		written++;
	}

	*length = written;

	return retval;
}

COMMAND_HANDLER(handle_dcc_rtt_setup_command)
{
	struct target *target = get_current_target(CMD_CTX);
	struct rtt_source source;
	int retval;

	if (CMD_ARGC != 0)
		return ERROR_COMMAND_SYNTAX_ERROR;

	/*
	 * Swapping the source under a running session would leave the generic
	 * layer polling with the old source's channels, and 'rtt start' would
	 * not rebuild them because the session already counts as started.
	 */
	if (rtt_started()) {
		command_print(CMD, "RTT is running, stop it with 'rtt stop' first");
		return ERROR_FAIL;
	}

	source.find_cb = &dcc_rtt_find_ctrl_block;
	source.read_cb = &dcc_rtt_read_ctrl_block;
	source.read_channel_info = &dcc_rtt_read_channel_info;
	source.start = &dcc_rtt_start;
	source.stop = &dcc_rtt_stop;
	source.read = &dcc_rtt_read;
	source.write = &dcc_rtt_write;

	retval = rtt_register_source(source, target);
	if (retval != ERROR_OK)
		return retval;

	/*
	 * The address and size describe where to search for a control block,
	 * which this source does not do. The ID is still required to be a
	 * non-empty string.
	 */
	return rtt_setup(0, 0, "DCC");
}

static const struct command_registration cortex_a_dcc_rtt_exec_handlers[] = {
	{
		.name = "setup",
		.handler = handle_dcc_rtt_setup_command,
		.mode = COMMAND_EXEC,
		.help = "Use the CoreSight DCC as the RTT source for this "
			"target, so that 'rtt start' and 'rtt server start' "
			"carry the DCC instead of a control block in memory.",
		.usage = "",
	},
	COMMAND_REGISTRATION_DONE
};

static const struct command_registration cortex_a_dcc_rtt_command_handlers[] = {
	{
		.name = "dcc_rtt",
		.mode = COMMAND_ANY,
		.help = "DCC-backed RTT source command group",
		.usage = "",
		.chain = cortex_a_dcc_rtt_exec_handlers,
	},
	COMMAND_REGISTRATION_DONE
};

static const struct command_registration cortex_a_command_handlers[] = {
	{
		.chain = arm_command_handlers,
	},
	{
		.chain = armv7a_command_handlers,
	},
	{
		.chain = cortex_a_dcc_rtt_command_handlers,
	},
	{
		.chain = rtt_target_command_handlers,
	},
	{
		.name = "cortex_a",
		.mode = COMMAND_ANY,
		.help = "Cortex-A command group",
		.usage = "",
		.chain = cortex_a_exec_command_handlers,
	},
	COMMAND_REGISTRATION_DONE
};

struct target_type cortexa_target = {
	.name = "cortex_a",

	.poll = cortex_a_poll,
	.arch_state = armv7a_arch_state,

	.halt = cortex_a_halt,
	.resume = cortex_a_resume,
	.step = cortex_a_step,

	.assert_reset = cortex_a_assert_reset,
	.deassert_reset = cortex_a_deassert_reset,

	/* REVISIT allow exporting VFP3 registers ... */
	.get_gdb_arch = arm_get_gdb_arch,
	.get_gdb_reg_list = arm_get_gdb_reg_list,
	.get_gdb_reg = arm_get_gdb_reg,
	.prepare_gdb_reg_write = arm_prepare_gdb_reg_write,

	.read_memory = cortex_a_read_memory,
	.write_memory = cortex_a_write_memory,

	.read_buffer = cortex_a_read_buffer,
	.write_buffer = cortex_a_write_buffer,

	.target_request_data = cortex_a_target_request_data,

	.checksum_memory = arm_checksum_memory,
	.blank_check_memory = arm_blank_check_memory,

	.run_algorithm = armv4_5_run_algorithm,

	.add_breakpoint = cortex_a_add_breakpoint,
	.add_context_breakpoint = cortex_a_add_context_breakpoint,
	.add_hybrid_breakpoint = cortex_a_add_hybrid_breakpoint,
	.remove_breakpoint = cortex_a_remove_breakpoint,
	.add_watchpoint = cortex_a_add_watchpoint,
	.remove_watchpoint = cortex_a_remove_watchpoint,

	.commands = cortex_a_command_handlers,
	.target_create = cortex_a_target_create,
	.target_jim_configure = cortex_a_jim_configure,
	.init_target = cortex_a_init_target,
	.examine = cortex_a_examine,
	.deinit_target = cortex_a_deinit_target,

	.read_phys_memory = cortex_a_read_phys_memory,
	.write_phys_memory = cortex_a_write_phys_memory,
	.mmu = cortex_a_mmu,
	.virt2phys = cortex_a_virt2phys,
};

static const struct command_registration cortex_r4_exec_command_handlers[] = {
	{
		.name = "dbginit",
		.handler = cortex_a_handle_dbginit_command,
		.mode = COMMAND_EXEC,
		.help = "Initialize core debug",
		.usage = "",
	},
	{
		.name = "maskisr",
		.handler = handle_cortex_a_mask_interrupts_command,
		.mode = COMMAND_EXEC,
		.help = "mask cortex_r4 interrupts",
		.usage = "['on'|'off']",
	},
	{
		.chain = smp_command_handlers,
	},
	COMMAND_REGISTRATION_DONE
};
static const struct command_registration cortex_r4_command_handlers[] = {
	{
		.chain = arm_command_handlers,
	},
	{
		.chain = cortex_a_dcc_rtt_command_handlers,
	},
	{
		.chain = rtt_target_command_handlers,
	},
	{
		.name = "cortex_r4",
		.mode = COMMAND_ANY,
		.help = "Cortex-R4 command group",
		.usage = "",
		.chain = cortex_r4_exec_command_handlers,
	},
	COMMAND_REGISTRATION_DONE
};

struct target_type cortexr4_target = {
	.name = "cortex_r4",

	.poll = cortex_a_poll,
	.arch_state = armv7a_arch_state,

	.halt = cortex_a_halt,
	.resume = cortex_a_resume,
	.step = cortex_a_step,

	.assert_reset = cortex_a_assert_reset,
	.deassert_reset = cortex_a_deassert_reset,

	/* REVISIT allow exporting VFP3 registers ... */
	.get_gdb_arch = arm_get_gdb_arch,
	.get_gdb_reg_list = arm_get_gdb_reg_list,
	.get_gdb_reg = arm_get_gdb_reg,
	.prepare_gdb_reg_write = arm_prepare_gdb_reg_write,

	.read_memory = cortex_a_read_phys_memory,
	.write_memory = cortex_a_write_phys_memory,

	.target_request_data = cortex_a_target_request_data,

	.checksum_memory = arm_checksum_memory,
	.blank_check_memory = arm_blank_check_memory,

	.run_algorithm = armv4_5_run_algorithm,

	.add_breakpoint = cortex_a_add_breakpoint,
	.add_context_breakpoint = cortex_a_add_context_breakpoint,
	.add_hybrid_breakpoint = cortex_a_add_hybrid_breakpoint,
	.remove_breakpoint = cortex_a_remove_breakpoint,
	.add_watchpoint = cortex_a_add_watchpoint,
	.remove_watchpoint = cortex_a_remove_watchpoint,

	.commands = cortex_r4_command_handlers,
	.target_create = cortex_r4_target_create,
	.target_jim_configure = cortex_a_jim_configure,
	.init_target = cortex_a_init_target,
	.examine = cortex_a_examine,
	.deinit_target = cortex_a_deinit_target,
};
