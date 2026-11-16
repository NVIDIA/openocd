/* SPDX-License-Identifier: GPL-2.0-or-later */

/*
 * Copyright (c) 2010 by David Brownell
 * Copyright (C) 2011 Tomasz Boleslaw CEDRO (http://www.tomek.cedro.info)
 * Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES
 */

#ifndef OPENOCD_TRANSPORT_TRANSPORT_H
#define OPENOCD_TRANSPORT_TRANSPORT_H

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include "helper/command.h"

/**
 * Wrapper for transport lifecycle operations.
 *
 * OpenOCD talks to targets through some kind of debugging
 * or programming adapter, using some protocol that probably
 * has target-specific aspects.
 *
 * A "transport" reflects electrical protocol to the target,
 * e..g jtag, swd, spi, uart, ... NOT the messaging protocols
 * layered over it (e.g. JTAG has eICE, CoreSight, Nexus, OnCE,
 * and more).
 *
 * In addition to the lifecycle operations packaged by this
 * structure, a transport also involves  an interface supported
 * by debug adapters and used by components such as debug targets.
 * For non-debug transports,  there may be interfaces used to
 * write to flash chips.
 */
enum transport_event {
	TRANSPORT_EVENT_INITIALIZED,
	TRANSPORT_EVENT_INIT_FAILED,
	TRANSPORT_EVENT_CONNECTED,
	TRANSPORT_EVENT_DISCONNECTED,
	TRANSPORT_EVENT_RECONNECTED,
};

struct transport_event_action;

struct transport {
	/**
	 * Each transport has a unique name, used to select it
	 * from among the alternatives.  Examples might include
	 * "jtag", * "swd", "AVR_ISP" and more.
	 */
	const char *name;

	/**
	 * When a transport is selected, this method registers
	 * its commands and activates the transport (e.g. resets
	 * the link).
	 *
	 * After those commands are registered, they will often
	 * be used for further configuration of the debug link.
	 */
	int (*select)(struct command_context *ctx);

	/**
	 * server startup uses this method to validate transport
	 * configuration.  (For example, with JTAG this interrogates
	 * the scan chain against the list of expected TAPs.)
	 */
	int (*init)(struct command_context *ctx);

	/**
	 * Called when OpenOCD shuts down or transport is no longer
	 * needed, all resources should be freed.
	 */
	int (*terminate)(void);

	/**
	 * Optional. If defined, allows transport to override target
	 * name prior to initialisation.
	 *
	 * @returns ERROR_OK on success, or an error code on failure.
	 */
	int (*override_target)(const char **targetname);

	/** Tcl event actions configured for this transport. */
	struct transport_event_action *event_action;
	/** Current connection state. */
	bool connected;

	/**
	 * Transports are stored in a singly linked list.
	 */
	struct transport *next;
};

int transport_register(struct transport *new_transport);

struct transport *get_current_transport(void);

int transport_register_commands(struct command_context *ctx);

COMMAND_HELPER(transport_list_parse, char ***vector);

int allow_transports(struct command_context *ctx, const char * const *vector);
int transport_cleanup_all(void);

/** Dispatch an event to this transport's Tcl actions and C callbacks. */
const char *transport_event_name(enum transport_event event);
int transport_call_event_callbacks(struct transport *transport, enum transport_event event);
void transport_set_connected(struct transport *transport, bool connected);
int transport_register_event_callback(int (*callback)(struct transport *transport,
			enum transport_event event, void *priv), void *priv);
int transport_unregister_event_callback(int (*callback)(struct transport *transport,
			enum transport_event event, void *priv), void *priv);

bool transport_is_jtag(void);
bool transport_is_swd(void);
bool transport_is_dapdirect_jtag(void);
bool transport_is_dapdirect_swd(void);
bool transport_is_swim(void);

static inline bool transport_get_connected(struct transport *transport) {
	if (transport == NULL)
		return false;
	else
		return transport->connected;
}

#if BUILD_HLADAPTER
bool transport_is_hla(void);
#else
static inline bool transport_is_hla(void)
{
	return false;
}
#endif

#endif /* OPENOCD_TRANSPORT_TRANSPORT_H */
