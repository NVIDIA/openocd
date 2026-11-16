// SPDX-License-Identifier: GPL-2.0-or-later
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

/* Compile the real cache, hwthread and GDB packet paths with a memory-only
 * ARM backend. Linking the configured OpenOCD library supplies other helpers;
 * no adapter or target runtime is initialized. */
#include "../armv4_5.c"
#include "../../rtos/hwthread.c"
#include "../../server/gdb_server.c"

#include <sys/socket.h>
#include <unistd.h>

extern struct target_type cortexa_target;
extern struct target_type cortexr4_target;

static unsigned int mock_reads;
static unsigned int mock_writes;

static int mock_read_core_reg(struct target *target, struct reg *reg,
		int reg_num, enum arm_mode mode)
{
	(void)target;
	(void)reg_num;
	(void)mode;
	mock_reads++;
	buf_set_u32(reg->value, 0, 32, 0x6abcdef0);
	if (reg->size == 64)
		buf_set_u32(reg->value + 4, 0, 32, 0x12345678);
	return ERROR_OK;
}

static int mock_write_core_reg(struct target *target, struct reg *reg,
		int reg_num, enum arm_mode mode, uint8_t *value)
{
	(void)target;
	(void)reg;
	(void)reg_num;
	(void)mode;
	(void)value;
	mock_writes++;
	return ERROR_OK;
}

static void receive_packet(int fd, char *payload, size_t capacity)
{
	char byte;
	assert(read(fd, &byte, 1) == 1 && byte == '$');
	size_t count = 0;
	while (true) {
		assert(read(fd, &byte, 1) == 1);
		if (byte == '#')
			break;
		if (byte == '*') {
			assert(count > 0 && read(fd, &byte, 1) == 1);
			unsigned int repetitions = (unsigned char)byte - 29;
			assert(count + repetitions < capacity);
			memset(payload + count, payload[count - 1], repetitions);
			count += repetitions;
		} else {
			assert(count + 1 < capacity);
			payload[count++] = byte;
		}
	}
	payload[count] = '\0';
	assert(read(fd, &byte, 1) == 1);
	assert(read(fd, &byte, 1) == 1);
}

static void write_packet_reg(struct connection *connection, int peer,
		uint32_t number, uint32_t value)
{
	uint8_t buffer[4];
	char encoded[9];
	buf_set_u32(buffer, 0, 32, value);
	hexify(encoded, buffer, 4, sizeof(encoded));
	char command[64];
	snprintf(command, sizeof(command), "P%x=%s", number, encoded);
	assert(gdb_set_register_packet(connection, command, strlen(command)) == ERROR_OK);
	char reply[64];
	receive_packet(peer, reply, sizeof(reply));
	assert(strcmp(reply, "OK") == 0);
}

static void read_packet_reg(struct connection *connection, int peer,
		uint32_t number, uint32_t value)
{
	char command[32];
	snprintf(command, sizeof(command), "p%x", number);
	assert(gdb_get_register_packet(connection, command, strlen(command)) == ERROR_OK);
	char reply[64];
	receive_packet(peer, reply, sizeof(reply));
	uint8_t buffer[4];
	char expected[9];
	buf_set_u32(buffer, 0, 32, value);
	hexify(expected, buffer, 4, sizeof(expected));
	assert(strcmp(reply, expected) == 0);
}

static void packet_reg64(struct connection *connection, int peer,
		uint32_t number, uint64_t value)
{
	uint8_t buffer[8];
	buf_set_u32(buffer, 0, 32, value);
	buf_set_u32(buffer, 32, 32, value >> 32);
	char encoded[17];
	hexify(encoded, buffer, sizeof(buffer), sizeof(encoded));
	char packet[64];
	snprintf(packet, sizeof(packet), "P%x=%s", number, encoded);
	assert(gdb_set_register_packet(connection, packet, strlen(packet)) == ERROR_OK);
	char reply[64];
	receive_packet(peer, reply, sizeof(reply));
	assert(strcmp(reply, "OK") == 0);
	snprintf(packet, sizeof(packet), "p%x", number);
	assert(gdb_get_register_packet(connection, packet, strlen(packet)) == ERROR_OK);
	receive_packet(peer, reply, sizeof(reply));
	assert(strcmp(reply, encoded) == 0);
}

static size_t build_bulk_packet(struct target *target, enum arm_mode mode,
		uint32_t r0_value, uint32_t sp_value, uint32_t lr_value,
		char *packet, size_t capacity)
{
	struct reg **registers;
	int count;
	assert(target_get_gdb_reg_list(target, &registers, &count, REG_CLASS_GENERAL) == ERROR_OK);
	packet[0] = 'G';
	size_t position = 1;
	for (int i = 0; i < count; i++) {
		struct reg *reg = registers[i];
		if (!reg || !reg->exist || reg->hidden)
			continue;
		uint8_t value[16];
		assert(DIV_ROUND_UP(reg->size, 8) <= sizeof(value));
		memcpy(value, reg->value, DIV_ROUND_UP(reg->size, 8));
		if (i == 0 || (i >= 8 && i <= 12))
			buf_set_u32(value, 0, 32, r0_value + i * 0x1000);
		if (i == 13)
			buf_set_u32(value, 0, 32, sp_value);
		if (i == 14)
			buf_set_u32(value, 0, 32, lr_value);
		if (reg == target_to_arm(target)->cpsr)
			buf_set_u32(value, 0, 32, mode);
		size_t characters = DIV_ROUND_UP(reg->size, 8) * 2;
		assert(position + characters + 1 < capacity);
		hexify(packet + position, value, DIV_ROUND_UP(reg->size, 8), capacity - position);
		position += characters;
	}
	packet[position] = '\0';
	free(registers);
	return position;
}

static void write_bulk_packet(struct target *target, struct connection *connection,
		int peer, enum arm_mode mode, uint32_t sp_value, uint32_t lr_value)
{
	struct arm *arm = target_to_arm(target);
	struct reg *old_sp = arm_reg_current(arm, 13);
	uint32_t old_value = buf_get_u32(old_sp->value, 0, 32);
	struct reg *old_fiq_regs[5];
	uint32_t old_fiq_values[5];
	for (unsigned int i = 0; i < ARRAY_SIZE(old_fiq_regs); i++) {
		old_fiq_regs[i] = arm_reg_current(arm, 8 + i);
		old_fiq_values[i] = buf_get_u32(old_fiq_regs[i]->value, 0, 32);
	}
	uint32_t r0_value = 0x54234560 + mode;
	char packet[2048];
	size_t position = build_bulk_packet(target, mode, r0_value,
			sp_value, lr_value, packet, sizeof(packet));
	/* The wire input is the oracle, not the cache after the setter runs. */
	char expected[2048];
	memcpy(expected, packet + 1, position);
	assert(gdb_set_registers_packet(connection, packet, position) == ERROR_OK);
	char reply[64];
	receive_packet(peer, reply, sizeof(reply));
	assert(strcmp(reply, "OK") == 0);
	assert(arm->core_mode == mode);
	if (old_sp != arm_reg_current(arm, 13))
		assert(buf_get_u32(old_sp->value, 0, 32) == old_value);
	assert(buf_get_u32(arm_reg_current(arm, 13)->value, 0, 32) == sp_value);
	assert(buf_get_u32(arm_reg_current(arm, 14)->value, 0, 32) == lr_value);
	assert(buf_get_u32(arm_reg_current(arm, 0)->value, 0, 32) == r0_value);
	for (unsigned int i = 0; i < ARRAY_SIZE(old_fiq_regs); i++) {
		struct reg *current = arm_reg_current(arm, 8 + i);
		assert(buf_get_u32(current->value, 0, 32) == r0_value + (8 + i) * 0x1000);
		if (current != old_fiq_regs[i])
			assert(buf_get_u32(old_fiq_regs[i]->value, 0, 32) == old_fiq_values[i]);
	}
	assert(gdb_get_registers_packet(connection, "g", 1) == ERROR_OK);
	char bulk_reply[2048];
	receive_packet(peer, bulk_reply, sizeof(bulk_reply));
	assert(strcmp(bulk_reply, expected) == 0);
}

static void check_fiq_bank_retention(struct arm *arm,
		struct connection *connection, int peer)
{
	uint32_t user_values[5];
	uint32_t fiq_values[5];
	unsigned int reads_before = mock_reads;
	write_packet_reg(connection, peer, 25, ARM_MODE_USR);
	for (unsigned int i = 0; i < ARRAY_SIZE(user_values); i++) {
		user_values[i] = 0x61800000 + i * 0x1000;
		fiq_values[i] = 0x62800000 + i * 0x1000;
		write_packet_reg(connection, peer, 8 + i, user_values[i]);
	}
	write_packet_reg(connection, peer, 25, ARM_MODE_FIQ);
	for (unsigned int i = 0; i < ARRAY_SIZE(fiq_values); i++)
		write_packet_reg(connection, peer, 8 + i, fiq_values[i]);
	/* USR/SYS share storage; neither shares R8-R12 with FIQ. */
	const enum arm_mode check_modes[] = {ARM_MODE_SYS, ARM_MODE_USR, ARM_MODE_FIQ};
	for (unsigned int mode = 0; mode < ARRAY_SIZE(check_modes); mode++) {
		write_packet_reg(connection, peer, 25, check_modes[mode]);
		for (unsigned int i = 0; i < ARRAY_SIZE(user_values); i++) {
			uint32_t expected = check_modes[mode] == ARM_MODE_FIQ ? fiq_values[i] : user_values[i];
			read_packet_reg(connection, peer, 8 + i, expected);
			struct reg *reg = arm_reg_current(arm, 8 + i);
			assert(buf_get_u32(reg->value, 0, 32) == expected);
			assert(reg->valid && reg->dirty);
		}
	}
	assert(mock_reads == reads_before);
}

static const struct rtos_type test_rtos_type = {
	.name = "test_hwthread",
	.get_thread_reg_list = hwthread_get_thread_reg_list,
	.get_thread_reg = hwthread_get_thread_reg,
	.set_reg = hwthread_set_reg,
};

int main(void)
{
	alarm(30);
	/* Cortex-A/R4 initialize ARM differently from arm_init_arch_info().
	 * Check the real driver tables, not only the synthetic cache target. */
	assert(cortexa_target.get_gdb_reg_list == arm_get_gdb_reg_list);
	assert(cortexr4_target.get_gdb_reg_list == arm_get_gdb_reg_list);
	assert(cortexa_target.get_gdb_reg == arm_get_gdb_reg);
	assert(cortexr4_target.get_gdb_reg == arm_get_gdb_reg);
	assert(cortexa_target.prepare_gdb_reg_write == arm_prepare_gdb_reg_write);
	assert(cortexr4_target.prepare_gdb_reg_write == arm_prepare_gdb_reg_write);
	printf("PASS real Cortex-A/R4 register callback registrations\n");
	struct target_type type = {
		.name = "test_arm",
		.get_gdb_reg_list = arm_get_gdb_reg_list,
	};
	struct target target = {
		.type = &type,
		.state = TARGET_HALTED,
		.endianness = TARGET_LITTLE_ENDIAN,
		.coreid = 0,
	};
	struct arm arm = {
		.arm_vfp_version = ARM_VFP_V3,
		.arm_vfp_d16 = true,
		.read_core_reg = mock_read_core_reg,
		.write_core_reg = mock_write_core_reg,
	};
	assert(arm_init_arch_info(&target, &arm) == ERROR_OK);
	target.reg_cache = arm_build_reg_cache(&target, &arm);
	assert(target.reg_cache);
	target_set_examined(&target);
	for (unsigned int i = 0; i < target.reg_cache->num_regs; i++) {
		struct reg *reg = &target.reg_cache->reg_list[i];
		if (!reg->exist)
			continue;
		buf_set_u32(reg->value, 0, 32, 0x71234560 + reg->number);
		reg->valid = true;
		reg->dirty = false;
	}
	struct reg **xml;
	int xml_count;
	assert(arm_get_gdb_reg_list(&target, &xml, &xml_count, REG_CLASS_ALL) == ERROR_OK);
	assert(strcmp(xml[13]->name, "sp") == 0 && xml[13]->number == 13);
	assert(strcmp(xml[26]->name, "sp_usr") == 0 && xml[26]->number == 26);
	free(xml);

	int sockets[2];
	assert(socketpair(AF_UNIX, SOCK_STREAM, 0, sockets) == 0);
	struct gdb_service gdb_service = {.target = &target};
	struct service service = {.type = CONNECTION_TCP, .priv = &gdb_service};
	struct gdb_connection gdb_connection = {.noack_mode = 2};
	struct connection connection = {
		.fd = sockets[0],
		.fd_out = sockets[0],
		.service = &service,
		.priv = &gdb_connection,
	};
	struct rtos rtos = {
		.target = &target,
		.type = &test_rtos_type,
		.current_thread = 1,
		.current_threadid = 1,
	};
	LIST_HEAD(group);
	struct target_list member = {.target = &target};
	INIT_LIST_HEAD(&member.lh);
	list_add_tail(&member.lh, &group);
	target.smp_targets = &group;

	const enum arm_mode modes[] = {
		ARM_MODE_USR, ARM_MODE_SYS, ARM_MODE_FIQ, ARM_MODE_IRQ,
		ARM_MODE_SVC, ARM_MODE_ABT, ARM_MODE_UND,
	};
	for (unsigned int use_rtos = 0; use_rtos < 2; use_rtos++) {
		target.rtos = use_rtos ? &rtos : NULL;
		target.smp = use_rtos;
		for (unsigned int i = 0; i < ARRAY_SIZE(modes); i++) {
			write_packet_reg(&connection, sockets[1], 25, modes[i]);
			assert(arm.core_mode == modes[i]);
			struct reg *sp = arm_reg_current(&arm, 13);
			struct reg *lr = arm_reg_current(&arm, 14);
			unsigned int reads_before = mock_reads;
			write_packet_reg(&connection, sockets[1], 13, 0x5023cf70 + i * 4);
			write_packet_reg(&connection, sockets[1], 14, 0x500c55b7 + i * 4);
			assert(buf_get_u32(sp->value, 0, 32) == 0x5023cf70 + i * 4);
			assert(buf_get_u32(lr->value, 0, 32) == 0x500c55b7 + i * 4);
			assert(sp->valid && sp->dirty && lr->valid && lr->dirty);
			read_packet_reg(&connection, sockets[1], 13, 0x5023cf70 + i * 4);
			read_packet_reg(&connection, sockets[1], sp->number, 0x5023cf70 + i * 4);
			read_packet_reg(&connection, sockets[1], 14, 0x500c55b7 + i * 4);
			assert(mock_reads == reads_before && sp->dirty && lr->dirty);
			write_packet_reg(&connection, sockets[1], 8, 0x51234567 + i);
			assert(buf_get_u32(arm_reg_current(&arm, 8)->value, 0, 32) == 0x51234567 + i);
			read_packet_reg(&connection, sockets[1], 8, 0x51234567 + i);
			assert(mock_reads == reads_before);
			printf("PASS single-register mode=%s RTOS=%u\n", arm_mode_name(modes[i]), use_rtos);
		}
		check_fiq_bank_retention(&arm, &connection, sockets[1]);
		printf("PASS FIQ R8-R12 bank retention RTOS=%u\n", use_rtos);
	}
	for (unsigned int i = 0; i < ARRAY_SIZE(modes); i++) {
		write_bulk_packet(&target, &connection, sockets[1], modes[i],
				0x53234570 + i * 4, 0x510c55b7 + i * 4);
		printf("PASS bulk packet mode=%s\n", arm_mode_name(modes[i]));
	}
	/* Explicit bank writes remain visible through the current generic alias. */
	write_packet_reg(&connection, sockets[1], 25, ARM_MODE_USR);
	write_packet_reg(&connection, sockets[1], 26, 0x52345678);
	read_packet_reg(&connection, sockets[1], 13, 0x52345678);
	struct reg *sp = arm_reg_current(&arm, 13);
	sp->valid = false;
	sp->dirty = false;
	unsigned int reads_before = mock_reads;
	read_packet_reg(&connection, sockets[1], 13, 0x6abcdef0);
	assert(mock_reads == reads_before + 1 && sp->valid && !sp->dirty);
	printf("PASS invalid cache entry reads backend exactly once\n");

	struct reg *missing = (struct reg *)1;
	assert(target_get_gdb_reg(&target, UINT32_MAX, &missing) != ERROR_OK && !missing);
	assert(target_get_gdb_reg(&target, 16, &missing) != ERROR_OK && !missing);
	reads_before = mock_reads;
	uint32_t old_sp = buf_get_u32(sp->value, 0, 32);
	assert(gdb_set_register_packet(&connection, "Pd=00", 5) == ERROR_SERVER_REMOTE_CLOSED);
	assert(mock_reads == reads_before && buf_get_u32(sp->value, 0, 32) == old_sp);
	printf("PASS invalid register and truncated P packet are rejected\n");

	uint32_t old_cpsr = buf_get_u32(arm.cpsr->value, 0, 32);
	uint32_t old_r0 = buf_get_u32(arm_reg_current(&arm, 0)->value, 0, 32);
	assert(gdb_set_registers_packet(&connection, "G00", 3) == ERROR_SERVER_REMOTE_CLOSED);
	assert(buf_get_u32(arm.cpsr->value, 0, 32) == old_cpsr);
	assert(buf_get_u32(arm_reg_current(&arm, 0)->value, 0, 32) == old_r0);
	assert(buf_get_u32(sp->value, 0, 32) == old_sp);
	char invalid_bulk[2048];
	size_t length = build_bulk_packet(&target, ARM_MODE_THREAD, 0x57777770,
			0x59999990, 0x58888888, invalid_bulk, sizeof(invalid_bulk));
	gdb_report_register_access_error = true;
	assert(gdb_set_registers_packet(&connection, invalid_bulk, length) == ERROR_OK);
	char error_reply[64];
	receive_packet(sockets[1], error_reply, sizeof(error_reply));
	assert(error_reply[0] == 'E');
	assert(buf_get_u32(arm.cpsr->value, 0, 32) == old_cpsr);
	assert(buf_get_u32(arm_reg_current(&arm, 0)->value, 0, 32) == old_r0);
	assert(buf_get_u32(sp->value, 0, 32) == old_sp);
	assert(mock_reads == reads_before);
	printf("PASS malformed G packets and invalid CPSR do not mutate register state\n");
	reads_before = mock_reads;
	packet_reg64(&connection, sockets[1], 48, UINT64_C(0x123456785abcdeff));
	packet_reg64(&connection, sockets[1], 63, UINT64_C(0x876543214abcdef0));
	write_packet_reg(&connection, sockets[1], 64, 0x01234567);
	read_packet_reg(&connection, sockets[1], 64, 0x01234567);
	assert(mock_reads == reads_before);
	printf("PASS D16 floating-point registers retain numbers and full-width values\n");

	sp->hidden = true;
	assert(target_get_gdb_reg(&target, 13, &missing) != ERROR_OK && !missing);
	sp->hidden = false;
	type.get_gdb_reg = NULL;
	assert(target_get_gdb_reg(&target, 13, &missing) == ERROR_OK);
	assert(strcmp(missing->name, "sp") == 0 && missing->number == 13);
	printf("PASS hidden-register rejection and default target lookup\n");
	assert(mock_writes == 0);
	close(sockets[0]);
	close(sockets[1]);
	arm_free_reg_cache(&arm);
	printf("All ARM GDB cache regressions passed; no hardware writes\n");
	return 0;
}
