// SPDX-License-Identifier: GPL-2.0-or-later

/*
 * Copyright (c) 2010 by David Brownell
 * Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES
 */

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

/** @file
 * Infrastructure for specifying and managing the transport protocol
 * used in a given debug or programming session.
 *
 * Examples of "debug-capable" transports are JTAG or SWD.
 * Additionally, JTAG supports boundary scan testing.
 *
 * Examples of "programming-capable" transports include SPI or UART;
 * those are used (often mediated by a ROM bootloader) for ISP style
 * programming, to perform an initial load of code into flash, or
 * sometimes into SRAM.  Target code could use "variant" options to
 * decide how to use such protocols.  For example, Cortex-M3 cores
 * from TI/Luminary and from NXP use different protocols for for
 * UART or SPI based firmware loading.
 *
 * As a rule, there are protocols layered on top of the transport.
 * For example, different chip families use JTAG in different ways
 * for debugging.  Also, each family that supports programming over
 * a UART link for initial firmware loading tends to define its own
 * messaging and error handling.
 */

#include <helper/log.h>
#include <helper/jim-nvp.h>
#include <helper/replacements.h>
#include <transport/transport.h>

extern struct command_context *global_cmd_ctx;

/*-----------------------------------------------------------------------*/

/*
 * Infrastructure internals
 */

/** List of transports known to OpenOCD. */
static struct transport *transport_list;

/**
 * NULL-terminated Vector of names of transports which the
 * currently selected debug adapter supports.  This is declared
 * by the time that adapter is fully set up.
 */
static const char * const *allowed_transports;

/** * The transport being used for the current OpenOCD session.  */
static struct transport *session;

struct transport_event_action {
	enum transport_event event;
	Jim_Interp *interp;
	Jim_Obj *body;
	struct transport_event_action *next;
};

struct transport_event_callback {
	int (*callback)(struct transport *transport, enum transport_event event, void *priv);
	void *priv;
	bool removed;
	struct transport_event_callback *next;
};

static struct transport_event_callback *transport_event_callbacks;
/* Nested dispatches may still hold pointers to removed list entries. */
static unsigned int transport_event_dispatch_depth;

static void transport_free_removed_event_callbacks(void)
{
	if (transport_event_dispatch_depth)
		return;

	struct transport_event_callback **entry = &transport_event_callbacks;
	while (*entry) {
		if ((*entry)->removed) {
			struct transport_event_callback *removed = *entry;
			*entry = removed->next;
			free(removed);
		} else {
			entry = &(*entry)->next;
		}
	}
}

static const struct jim_nvp nvp_transport_event[] = {
	{ .value = TRANSPORT_EVENT_INITIALIZED, .name = "initialized" },
	{ .value = TRANSPORT_EVENT_INIT_FAILED, .name = "init-failed" },
	{ .value = TRANSPORT_EVENT_CONNECTED, .name = "connected" },
	{ .value = TRANSPORT_EVENT_DISCONNECTED, .name = "disconnected" },
	{ .value = TRANSPORT_EVENT_RECONNECTED, .name = "reconnected" },
	{ .name = NULL, .value = -1 },
};

const char *transport_event_name(enum transport_event event)
{
	const struct jim_nvp *n = jim_nvp_value2name_simple(nvp_transport_event, event);
	return n->name ? n->name : "invalid-event";
}

static struct transport_event_action *transport_find_event_action(
		struct transport *transport, enum transport_event event)
{
	for (struct transport_event_action *action = transport->event_action;
			action; action = action->next) {
		if (action->event == event)
			return action;
	}
	return NULL;
}

int transport_call_event_callbacks(struct transport *transport, enum transport_event event)
{
	if (!transport || !jim_nvp_value2name_simple(nvp_transport_event, event)->name)
		return ERROR_COMMAND_SYNTAX_ERROR;

	LOG_DEBUG("transport event %s for %s", transport_event_name(event), transport->name);
	struct transport_event_action *action = transport_find_event_action(transport, event);
	if (action) {
		int retval = Jim_EvalObj(action->interp, action->body);
		if (retval == ERROR_COMMAND_CLOSE_CONNECTION)
			return ERROR_OK;
		if (retval == JIM_RETURN)
			retval = action->interp->returnCode;
		if (retval != JIM_OK) {
			Jim_MakeErrorMessage(action->interp);
			LOG_USER("Error executing event %s on transport %s:\n%s",
				transport_event_name(event), transport->name,
				Jim_GetString(Jim_GetResult(action->interp), NULL));
			Jim_Eval(action->interp, "error \"\" \"\"");
		}
	}

	transport_event_dispatch_depth++;
	for (struct transport_event_callback *callback = transport_event_callbacks;
			callback; callback = callback->next) {
		if (!callback->removed)
			callback->callback(transport, event, callback->priv);
	}
	transport_event_dispatch_depth--;
	transport_free_removed_event_callbacks();
	return ERROR_OK;
}

void transport_set_connected(struct transport *transport, bool connected)
{
	if (!transport || transport->connected == connected)
		return;

	transport->connected = connected;
	if (connected) {
		transport_call_event_callbacks(transport, TRANSPORT_EVENT_CONNECTED);
	} else {
		transport_call_event_callbacks(transport, TRANSPORT_EVENT_DISCONNECTED);
	}
}

int transport_register_event_callback(int (*callback)(struct transport *transport,
		enum transport_event event, void *priv), void *priv)
{
	if (!callback)
		return ERROR_COMMAND_SYNTAX_ERROR;

	struct transport_event_callback **tail = &transport_event_callbacks;
	while (*tail)
		tail = &(*tail)->next;
	*tail = calloc(1, sizeof(**tail));
	if (!*tail)
		return ERROR_FAIL;
	(*tail)->callback = callback;
	(*tail)->priv = priv;
	return ERROR_OK;
}

int transport_unregister_event_callback(int (*callback)(struct transport *transport,
		enum transport_event event, void *priv), void *priv)
{
	if (!callback)
		return ERROR_COMMAND_SYNTAX_ERROR;

	struct transport_event_callback **entry = &transport_event_callbacks;
	while (*entry) {
		if (!(*entry)->removed && (*entry)->callback == callback && (*entry)->priv == priv) {
			(*entry)->removed = true;
			transport_free_removed_event_callbacks();
			return ERROR_OK;
		}
		entry = &(*entry)->next;
	}
	return ERROR_OK;
}

static int transport_select(struct command_context *ctx, const char *name)
{
	/* name may only identify a known transport;
	 * caller guarantees session's transport isn't yet set.*/
	for (struct transport *t = transport_list; t; t = t->next) {
		if (strcmp(t->name, name) == 0) {
			int retval = t->select(ctx);
			/* select() registers commands specific to this
			 * transport, and may also reset the link, e.g.
			 * forcing it to JTAG or SWD mode.
			 */
			if (retval == ERROR_OK)
				session = t;
			else
				LOG_ERROR("Error selecting '%s' as transport", t->name);
			return retval;
		}
	}

	LOG_ERROR("No transport named '%s' is available.", name);
	return ERROR_FAIL;
}

/**
 * Called by debug adapter drivers, or affiliated Tcl config scripts,
 * to declare the set of transports supported by an adapter.  When
 * there is only one member of that set, it is automatically selected.
 */
int allow_transports(struct command_context *ctx, const char * const *vector)
{
	/* NOTE:  caller is required to provide only a list
	 * of *valid* transport names
	 *
	 * REVISIT should we validate that?  and insist there's
	 * at least one non-NULL element in that list?
	 *
	 * ... allow removals, e.g. external strapping prevents use
	 * of one transport; C code should be definitive about what
	 * can be used when all goes well.
	 */
	if (allowed_transports || session) {
		LOG_ERROR("Can't modify the set of allowed transports.");
		return ERROR_FAIL;
	}

	allowed_transports = vector;

	/* autoselect if there's no choice ... */
	if (!vector[1]) {
		LOG_INFO("only one transport option; autoselect '%s'", vector[0]);
		return transport_select(ctx, vector[0]);
	}

	return ERROR_OK;
}

/**
 * Registers a transport.  There are general purpose transports
 * (such as JTAG), as well as relatively proprietary ones which are
 * specific to a given chip (or chip family).
 *
 * Code implementing a transport needs to register it before it can
 * be selected and then activated.  This is a dynamic process, so
 * that chips (and families) can define transports as needed (without
 * needing error-prone static tables).
 *
 * @param new_transport the transport being registered.  On a
 * successful return, this memory is owned by the transport framework.
 *
 * @returns ERROR_OK on success, else a fault code.
 */
int transport_register(struct transport *new_transport)
{
	struct transport *t;

	for (t = transport_list; t; t = t->next) {
		if (strcmp(t->name, new_transport->name) == 0) {
			LOG_ERROR("transport name already used");
			return ERROR_FAIL;
		}
	}

	if (!new_transport->select || !new_transport->init)
		LOG_ERROR("invalid transport %s", new_transport->name);

	/* splice this into the list */
	new_transport->next = transport_list;
	transport_list = new_transport;
	LOG_DEBUG("register '%s'", new_transport->name);

	return ERROR_OK;
}

/**
 * Returns the transport currently being used by this debug or
 * programming session.
 *
 * @returns handle to the read-only transport entity.
 */
struct transport *get_current_transport(void)
{
	/* REVISIT -- constify */
	return session;
}

/**
 * Call all transports terminate functions and cleanup all allocated
 * data.
 */
int transport_cleanup_all(void)
{
	struct transport *t;
	int retv = ERROR_OK;

	for (t = transport_list; t; t = t->next) {
		if (t->terminate != NULL) {
			int r = t->terminate();
			if (r != ERROR_OK)
				retv = r;
		}
		struct transport_event_action *action = t->event_action;
		while (action) {
			struct transport_event_action *next = action->next;
			Jim_DecrRefCount(action->interp, action->body);
			free(action);
			action = next;
		}
		t->event_action = NULL;
	}
	for (struct transport_event_callback *callback = transport_event_callbacks;
			callback; callback = callback->next)
		callback->removed = true;
	transport_free_removed_event_callbacks();
	return retv;
}

/*-----------------------------------------------------------------------*/

/*
 * Infrastructure for Tcl interface to transports.
 */

/**
 * Makes and stores a copy of a set of transports passed as
 * parameters to a command.
 *
 * @param vector where the resulting copy is stored, as an argv-style
 *	NULL-terminated vector.
 */
COMMAND_HELPER(transport_list_parse, char ***vector)
{
	char **argv;
	unsigned n = CMD_ARGC;
	unsigned j = 0;

	*vector = NULL;

	if (n < 1)
		return ERROR_COMMAND_SYNTAX_ERROR;

	/* our return vector must be NULL terminated */
	argv = calloc(n + 1, sizeof(char *));
	if (!argv)
		return ERROR_FAIL;

	for (unsigned i = 0; i < n; i++) {
		struct transport *t;

		for (t = transport_list; t; t = t->next) {
			if (strcmp(t->name, CMD_ARGV[i]) != 0)
				continue;
			argv[j++] = strdup(CMD_ARGV[i]);
			break;
		}
		if (!t) {
			LOG_ERROR("no such transport '%s'", CMD_ARGV[i]);
			goto fail;
		}
	}

	*vector = argv;
	return ERROR_OK;

fail:
	for (unsigned i = 0; i < n; i++)
		free(argv[i]);
	free(argv);
	return ERROR_FAIL;
}

COMMAND_HANDLER(handle_transport_init)
{
	LOG_DEBUG("%s", __func__);
	if (!session) {
		LOG_ERROR("session transport was not selected. Use 'transport select <transport>'");

		if (allowed_transports) {
			/* no session transport configured, print transports then fail */
			LOG_ERROR("Transports available:");
			const char * const *vector = allowed_transports;
			while (*vector) {
				LOG_ERROR("%s", *vector);
				vector++;
			}
		}
		return ERROR_FAIL;
	}

	int retval = session->init(CMD_CTX);
	transport_call_event_callbacks(session,
		retval == ERROR_OK ? TRANSPORT_EVENT_INITIALIZED : TRANSPORT_EVENT_INIT_FAILED);
	return retval;
}

COMMAND_HANDLER(handle_transport_list)
{
	if (CMD_ARGC != 0)
		return ERROR_COMMAND_SYNTAX_ERROR;

	command_print(CMD, "The following transports are available:");

	for (struct transport *t = transport_list; t; t = t->next)
		command_print(CMD, "\t%s", t->name);

	return ERROR_OK;
}

/**
 * Implements the Tcl "transport select" command, choosing the
 * transport to be used in this debug session from among the
 * set supported by the debug adapter being used.  Return value
 * is scriptable (allowing "if swd then..." etc).
 */
static int jim_transport_select(Jim_Interp *interp, int argc, Jim_Obj * const *argv)
{
	int res;
	switch (argc) {
		case 1:	/* autoselect if necessary, then return/display current config */
			if (!session) {
				if (!allowed_transports) {
					LOG_ERROR("Debug adapter does not support any transports? Check config file order.");
					return JIM_ERR;
				}
				LOG_INFO("auto-selecting first available session transport \"%s\". "
					 "To override use 'transport select <transport>'.", allowed_transports[0]);
				res = transport_select(global_cmd_ctx, allowed_transports[0]);
				if (res != JIM_OK)
					return res;
			}
			Jim_SetResultString(interp, session->name, -1);
			return JIM_OK;
		case 2:	/* assign */
			if (session) {
				if (!strcmp(session->name, argv[1]->bytes)) {
					LOG_WARNING("Transport \"%s\" was already selected", session->name);
					Jim_SetResultString(interp, session->name, -1);
					return JIM_OK;
				} else {
					LOG_ERROR("Can't change session's transport after the initial selection was made");
					return JIM_ERR;
				}
			}

			/* Is this transport supported by our debug adapter?
			 * Example, "JTAG-only" means SWD is not supported.
			 *
			 * NOTE:  requires adapter to have been set up, with
			 * transports declared via C.
			 */
			if (!allowed_transports) {
				LOG_ERROR("Debug adapter doesn't support any transports?");
				return JIM_ERR;
			}

			for (unsigned i = 0; allowed_transports[i]; i++) {

				if (strcmp(allowed_transports[i], argv[1]->bytes) == 0) {
					if (transport_select(global_cmd_ctx, argv[1]->bytes) == ERROR_OK) {
						Jim_SetResultString(interp, session->name, -1);
						return JIM_OK;
					}
					return JIM_ERR;
				}
			}

			LOG_ERROR("Debug adapter doesn't support '%s' transport", argv[1]->bytes);
			return JIM_ERR;
		default:
			Jim_WrongNumArgs(interp, 1, argv, "[too many parameters]");
			return JIM_ERR;
	}
}

static int transport_parse_event(Jim_Interp *interp, Jim_Obj *obj,
		enum transport_event *event)
{
	const char *name = Jim_GetString(obj, NULL);
	const struct jim_nvp *n = jim_nvp_name2value_simple(nvp_transport_event, name);
	if (!n->name) {
		Jim_SetResultFormatted(interp, "unknown transport event: %s", name);
		return JIM_ERR;
	}
	*event = n->value;
	return JIM_OK;
}

static int jim_transport_event_configure(Jim_Interp *interp, int argc,
		Jim_Obj *const *argv)
{
	if (argc != 4 || strcmp(Jim_GetString(argv[1], NULL), "-event")) {
		Jim_WrongNumArgs(interp, 1, argv, "-event name body");
		return JIM_ERR;
	}
	if (!session) {
		Jim_SetResultString(interp, "select a transport first", -1);
		return JIM_ERR;
	}
	enum transport_event event;
	if (transport_parse_event(interp, argv[2], &event) != JIM_OK)
		return JIM_ERR;

	struct transport_event_action *action = transport_find_event_action(session, event);
	if (!action) {
		action = calloc(1, sizeof(*action));
		if (!action)
			return JIM_ERR;
		action->event = event;
		action->next = session->event_action;
		session->event_action = action;
	} else {
		Jim_DecrRefCount(action->interp, action->body);
	}
	action->interp = interp;
	action->body = Jim_DuplicateObj(interp, argv[3]);
	Jim_IncrRefCount(action->body);
	Jim_SetEmptyResult(interp);
	return JIM_OK;
}

static int jim_transport_event_cget(Jim_Interp *interp, int argc,
		Jim_Obj *const *argv)
{
	if (argc != 3 || strcmp(Jim_GetString(argv[1], NULL), "-event")) {
		Jim_WrongNumArgs(interp, 1, argv, "-event name");
		return JIM_ERR;
	}
	if (!session) {
		Jim_SetResultString(interp, "select a transport first", -1);
		return JIM_ERR;
	}
	enum transport_event event;
	if (transport_parse_event(interp, argv[2], &event) != JIM_OK)
		return JIM_ERR;
	struct transport_event_action *action = transport_find_event_action(session, event);
	if (action)
		Jim_SetResult(interp, Jim_DuplicateObj(interp, action->body));
	else
		Jim_SetEmptyResult(interp);
	return JIM_OK;
}

static int jim_transport_invoke_event(Jim_Interp *interp, int argc,
		Jim_Obj *const *argv)
{
	if (argc != 2) {
		Jim_WrongNumArgs(interp, 1, argv, "event-name");
		return JIM_ERR;
	}
	if (!session) {
		Jim_SetResultString(interp, "select a transport first", -1);
		return JIM_ERR;
	}
	enum transport_event event;
	if (transport_parse_event(interp, argv[1], &event) != JIM_OK)
		return JIM_ERR;
	return transport_call_event_callbacks(session, event) == ERROR_OK
		? JIM_OK : JIM_ERR;
}

COMMAND_HANDLER(handle_transport_event_list)
{
	if (CMD_ARGC != 0)
		return ERROR_COMMAND_SYNTAX_ERROR;
	if (!session) {
		LOG_ERROR("select a transport first");
		return ERROR_FAIL;
	}
	command_print(CMD, "Event actions for transport %s", session->name);
	command_print(CMD, "%-25s | Body", "Event");
	command_print(CMD, "------------------------- | ----------------------------------------");
	for (struct transport_event_action *action = session->event_action;
			action; action = action->next)
		command_print(CMD, "%-25s | %s", transport_event_name(action->event),
			Jim_GetString(action->body, NULL));
	command_print(CMD, "***END***");
	return ERROR_OK;
}

static const struct command_registration transport_commands[] = {
	{
		.name = "configure",
		.jim_handler = jim_transport_event_configure,
		.mode = COMMAND_ANY,
		.help = "Configure a Tcl action for a transport event",
		.usage = "-event name body",
	},
	{
		.name = "cget",
		.jim_handler = jim_transport_event_cget,
		.mode = COMMAND_ANY,
		.help = "Get the Tcl action for a transport event",
		.usage = "-event name",
	},
	{
		.name = "event-list",
		.handler = handle_transport_event_list,
		.mode = COMMAND_ANY,
		.help = "List event actions for the selected transport",
		.usage = "",
	},
	{
		.name = "invoke-event",
		.jim_handler = jim_transport_invoke_event,
		.mode = COMMAND_ANY,
		.help = "Invoke an event on the selected transport",
		.usage = "event-name",
	},
	{
		.name = "init",
		.handler = handle_transport_init,
		/* this would be COMMAND_CONFIG ... except that
		 * it needs to trigger event handlers that may
		 * require COMMAND_EXEC ...
		 */
		.mode = COMMAND_ANY,
		.help = "Initialize this session's transport",
		.usage = ""
	},
	{
		.name = "list",
		.handler = handle_transport_list,
		.mode = COMMAND_ANY,
		.help = "list all built-in transports",
		.usage = ""
	},
	{
		.name = "select",
		.jim_handler = jim_transport_select,
		.mode = COMMAND_ANY,
		.help = "Select this session's transport",
		.usage = "[transport_name]",
	},
	COMMAND_REGISTRATION_DONE
};

static const struct command_registration transport_group[] = {
	{
		.name = "transport",
		.mode = COMMAND_ANY,
		.help = "Transport command group",
		.chain = transport_commands,
		.usage = ""
	},
	COMMAND_REGISTRATION_DONE
};

int transport_register_commands(struct command_context *ctx)
{
	return register_commands(ctx, NULL, transport_group);
}
