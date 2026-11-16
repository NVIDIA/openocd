// SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: GPL-2.0-or-later

/**
 * ----------------------------------------------------------------------------
 * @file cswp.c
 * @brief CoreSight Wire Protocol (CSWP) client integration for OpenOCD
 *
 * This module provides integration between OpenOCD and CSWP (CoreSight Wire
 * Protocol) allowing mem-ap operations to be redirected through a CSWP server.
 * ----------------------------------------------------------------------------
 */

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include <errno.h>
#include <limits.h>

#include <stdatomic.h>
#include <unistd.h>

#include <helper/log.h>
#include <helper/command.h>
#include <helper/list.h>
#include <helper/time_support.h>
#include <helper/types.h>
#include <helper/binarybuffer.h>
#include <server/server.h>
#include <target/target.h>
#include <transport/transport.h>
#include "cswp.h"
#include <cswp_types.h>

/**
 * ----------------------------------------------------------------------------
 * CSWP specific constants
 *
 * These defines can change in the future based on the debugger, host or server
 * implementation.
 * ----------------------------------------------------------------------------
 */
/* CSWP client constants */
#define MAX_NUM_DEVICES			 10U
#define MAX_DEV_NAME_LEN		 50U
#define MAX_DEV_TYPE_LEN		 30U
#define MAX_DEV_INFO_LEN		 50U
#define MAX_SERVER_NAME_LEN	50U
#define CLIENT_PROTOCOL_V		0x100U
#define CLIENT_ID_STR				"CSWP_OPENOCD"

/* CSWP access size constants */
#define CSWP_ACCESS_SIZE_DEF 0
#define CSWP_ACCESS_SIZE_8	 1
#define CSWP_ACCESS_SIZE_16	2
#define CSWP_ACCESS_SIZE_32	3
#define CSWP_ACCESS_SIZE_64	4

/* CSWP device capabilities */
#define CSWP_CAP_REG			 0x00000001 /* Device supports register read/write. */
#define CSWP_CAP_MEM			 0x00000002 /* Device supports memory read/write. */
#define CSWP_CAP_MEM_POLL	0x00000200 /* Device supports memory polling. */

/* Memory read/write request constants */
#define MEM_MAX_RW_SZ					16352 /* Max size of a single read/write request
																				i.e (CSWP_REQ_RSP_BUFFER_SIZE - 32)
																				bytes. */
#define DEV0_MEM_MAX_BIN_SZ		 4096 /* Max dump/fill size in bytes enforced by
																				CSWP to avoid RAS errors. */
#define DEV1_MEM_MAX_BIN_SZ	 262144 /* Max dump/fill size in bytes enforced by
																				CSWP from usability perspective. */
#define MEM_MAX_BIN_SZ				262144 /* Max array size for read/write request
																				data. */
#define MAX_NUM_SUBREQ						 4 /* worse case req is (8*n byte)+ 4 byte
																				+ 2 byte + 1 byte = 4 */
#define CSWP_RECONNECT_RETRIES_MAX	10	/* How many times should we attempt to
																						reconnect after a disconnect */
#define CSWP_RECONNECT_RETRIES_DLY	5		/* How long between retries */

/* Extra error codes */
#define ERROR_CHECK_LAST_CSWPERR	100


/* Structure for subreqs in a large memory read/write request */
typedef struct {
	uint64_t					 saddr;		 // starting address for subreq
	unsigned					 acc_sz;		// access size encoding of subreq
	uint64_t					 size;			// size of subreq
	uint64_t					 buf_idx;	 // rw_values starting index for subreq
} subreq_info;

/* Structure for memory read/write request */
typedef struct {
	uint32_t					devID;
	uint64_t					start_addr;
	uint64_t					total_bytes;
	uint8_t						rw_values[MEM_MAX_BIN_SZ]; // Used to read or write bytes
	uint64_t					num_subreqs;
	subreq_info				subreqs[MAX_NUM_SUBREQ];
	uint64_t					flags;
} mem_req_info;

/**
 * CSWP device description
 */
typedef struct {
	const char *name;
	const char *type;
	const char *info;
	uint32_t capabilities;
	uint32_t capabilities_data;
} cswp_device_t;

static char *cswp_library_path = NULL;
static char *cstrace_library_path = NULL;

#define CSTRACE_PATH_MAX 1024

/*
 * Trace forwarding buffer.
 *
 * The trace client delivers captured buffers on its own capture thread, but
 * only the OpenOCD main loop may touch a struct connection.  The two are
 * bridged by this ring: the capture thread is the sole producer and the main
 * loop the sole consumer, so the indices need no lock.  They are free-running
 * counters masked into the buffer, which requires a power-of-two capacity.
 *
 * A consumer that stops reading fills the ring, which stalls the capture
 * thread and applies backpressure all the way back to the ETR.  That is the
 * intended behaviour; CSTRACE_STREAM_STALL_MS only exists so a consumer that
 * died without resetting its connection surfaces as an error rather than
 * wedging the capture forever.
 */
#define CSTRACE_STREAM_CAPACITY		(8U * 1024U * 1024U)
#define CSTRACE_STREAM_DRAIN_MS		10U
#define CSTRACE_STREAM_STALL_MS		10000U
#define CSTRACE_STREAM_POLL_US		1000U
#define CSTRACE_STREAM_WRITE_MAX	65536
/* Bound one drain so a slow consumer cannot starve the rest of the main loop. */
#define CSTRACE_STREAM_DRAIN_MAX	(4U * 1024U * 1024U)
#define CSTRACE_STREAM_DRAIN_BUDGET_MS	100U
/* How long a stop waits for the trace buffer to report that it has emptied. */
#define CSTRACE_FLUSH_TIMEOUT_MS	10000U
#define CSTRACE_FLUSH_POLL_US		1000U

typedef struct {
	char *port;			/* Listen port; NULL when not serving */
	uint8_t *buffer;
	atomic_size_t head;		/* Advanced by the capture thread */
	atomic_size_t tail;		/* Advanced by the main loop */
	atomic_bool consumer_ready;	/* Capture thread's view of `consumer` */
	struct connection *consumer;	/* Main loop only */
	bool draining;			/* Drain timer callback is registered */
	uint64_t forwarded;
} cstrace_stream_t;

/**
 * Streaming trace client.  start()/stop() cover the whole session: start
 * implicitly connects/attaches, stop flushes/halts/detaches.
 *
 * The client can write a capture to a local file or hand the buffers back
 * here; it has no network destination of its own, so OpenOCD stays the only
 * component deciding whether trace leaves the machine.
 */
typedef struct {
	void *lib_handle;
	void *client;
	struct {
		void *(*create)(const char *, const char *);
		void (*destroy)(void *);
		int (*connect)(void *);
		int (*disconnect)(void *);
		int (*set_output)(void *, const char *);
		int (*set_sink)(void *, int (*)(const void *, size_t, void *), void *);
		int (*start)(void *, int);
		int (*stop)(void *, int);
		int (*flush)(void *, int);
		int (*flush_complete)(void *, int, int *);
		int (*get_status)(void *, int *, int *, int *, uint64_t *, char *, size_t);
		const char *(*get_last_error)(void *);
	} api;
	/* Owned by the OpenOCD service once listening; NULL when not serving. */
	cstrace_stream_t *stream;
} cstrace_client_t;

/**
 * ------------------------------------------------------------------------
 * CSWP connection structure
 *
 * Contains all the state and function pointers needed to communicate
 * with a CSWP server through the dynamically loaded client library.
 * ------------------------------------------------------------------------
 */
typedef struct cswp_conn {

	void *lib_handle;	 /* Handle to the dynamically loaded CSWP library */
	struct {
		char* type;		 /* Connection type */
		char* cfg_str;	/* Connection configuration string */
	} conn_params;

	void *client;			 /* Client context */
	bool	enabled;			/* Flag indicating if CSWP is enabled and ready for use */
	bool  reconnect;		/* Flag indicating we need to reconnect after an error */
	bool  connected;		/* Flag indicating that we connected successfully
												 (connected event sent) */
	int last_err;				/* SOME functions store the last CSWP error code in here
											   only valid if you got ERROR_CHECK_LAST_CSWPERR return
											   code. */

	/* Function pointers to CSWP client API functions */
	struct {
		void* (*create_client)(char*, char*);
		void* (*delete_client)(void*);
		int	 (*init)(void*, const char*, uint64_t, uint64_t*, char*, size_t,
									unsigned*);
		int	 (*term)(void*);
		int	 (*device_open)(void*, unsigned, char*, size_t);
		int	 (*device_close)(void*, unsigned);
		int	 (*get_devices)(void*, unsigned*, char**, size_t, size_t, char**,
												size_t, size_t);
		int	 (*get_device_capabilities)(void*, uint64_t, unsigned*, unsigned*);
		int	 (*device_reg_read)(void*, unsigned, size_t, const uint64_t*, uint32_t*,
														size_t);
		int	 (*device_reg_write)(void*,	unsigned, size_t, const uint64_t*,
															const uint32_t*, size_t);
		int	 (*device_mem_read)(void*, unsigned, uint64_t, size_t, unsigned,
															unsigned, uint8_t*, size_t*);
		int	 (*device_mem_write)(void*, unsigned, uint64_t, size_t, unsigned,
															unsigned, const uint8_t*);
		int	 (*batch_begin)(void*, int);
		int	 (*batch_end)(void*, unsigned*);
		const char *(*decode_error)(void*, int);
	} api;
	size_t num_devices;
	cswp_device_t *devices;

	/*
	 * Streaming trace shares this connection's transport configuration and
	 * lifetime.  It is a separate client library today, but it targets the
	 * same probe, so it belongs to the connection rather than sitting
	 * alongside it as independent global state.
	 */
	cstrace_client_t cstrace;
} cswp_conn_t;

/**
 * List of all cswp connections
 */
typedef struct {
		struct list_head list;
		char* name;
		cswp_conn_t* conn;
} cswp_conn_entry_t;

static LIST_HEAD(cswp_connections);

/*
 * Forward declarations
 */
static int cswp_disable(cswp_conn_t* conn);
static int cswp_enable(cswp_conn_t* conn);
static struct transport cswp_transport;

/*
 * Streaming trace targets the same probe as the synchronous debug client, so
 * it attaches to the USB connection rather than being configured separately.
 */
static cswp_conn_t *
cstrace_find_transport(void)
{
	cswp_conn_entry_t *entry;
	list_for_each_entry(entry, &cswp_connections, list) {
		cswp_conn_t *conn = entry->conn;
		if (conn && conn->conn_params.type && conn->conn_params.cfg_str &&
				strcmp(conn->conn_params.type, "usb") == 0)
			return conn;
	}
	return NULL;
}

static const char *
cstrace_last_error(cswp_conn_t *conn)
{
	if (conn && conn->cstrace.client && conn->cstrace.api.get_last_error) {
		const char *error =
			conn->cstrace.api.get_last_error(conn->cstrace.client);
		if (error && error[0])
			return error;
	}
	return "streaming trace operation failed";
}

static void
cstrace_close_client(cswp_conn_t *conn)
{
	if (!conn)
		return;
	if (conn->cstrace.client) {
		if (conn->cstrace.api.disconnect)
			conn->cstrace.api.disconnect(conn->cstrace.client);
		if (conn->cstrace.api.destroy)
			conn->cstrace.api.destroy(conn->cstrace.client);
		conn->cstrace.client = NULL;
	}
	if (conn->cstrace.lib_handle) {
		dlclose(conn->cstrace.lib_handle);
		conn->cstrace.lib_handle = NULL;
	}
	memset(&conn->cstrace.api, 0, sizeof(conn->cstrace.api));
}

static int
cstrace_load_client(cswp_conn_t *conn)
{
	if (conn->cstrace.client)
		return ERROR_OK;
	if (!cstrace_library_path) {
		LOG_ERROR("Set the streaming trace library with 'cswp cstrace_lib <path>' first.");
		return ERROR_FAIL;
	}

	conn->cstrace.lib_handle = dlopen(cstrace_library_path, RTLD_LAZY);
	if (!conn->cstrace.lib_handle) {
		LOG_ERROR("Failed to load streaming trace library '%s': %s",
			  cstrace_library_path, dlerror());
		return ERROR_FAIL;
	}

	dlerror();
	void *lib = conn->cstrace.lib_handle;
	conn->cstrace.api.create = dlsym(lib, "cstrace_create_c");
	conn->cstrace.api.destroy = dlsym(lib, "cstrace_delete_c");
	conn->cstrace.api.connect = dlsym(lib, "cstrace_connect_c");
	conn->cstrace.api.disconnect = dlsym(lib, "cstrace_disconnect_c");
	conn->cstrace.api.set_output = dlsym(lib, "cstrace_set_output_c");
	conn->cstrace.api.set_sink = dlsym(lib, "cstrace_set_sink_c");
	conn->cstrace.api.start = dlsym(lib, "cstrace_start_c");
	conn->cstrace.api.stop = dlsym(lib, "cstrace_stop_c");
	conn->cstrace.api.flush = dlsym(lib, "cstrace_flush_c");
	conn->cstrace.api.flush_complete = dlsym(lib, "cstrace_flush_complete_c");
	conn->cstrace.api.get_status = dlsym(lib, "cstrace_get_status_c");
	conn->cstrace.api.get_last_error = dlsym(lib, "cstrace_get_last_error_c");

	if (!conn->cstrace.api.create || !conn->cstrace.api.destroy ||
			!conn->cstrace.api.connect || !conn->cstrace.api.disconnect ||
			!conn->cstrace.api.set_output || !conn->cstrace.api.set_sink ||
			!conn->cstrace.api.start || !conn->cstrace.api.stop ||
			!conn->cstrace.api.flush || !conn->cstrace.api.flush_complete ||
			!conn->cstrace.api.get_status ||
			!conn->cstrace.api.get_last_error) {
		LOG_ERROR("Streaming trace library is missing required C wrapper symbols.");
		cstrace_close_client(conn);
		return ERROR_FAIL;
	}

	conn->cstrace.client = conn->cstrace.api.create(
		conn->conn_params.type, conn->conn_params.cfg_str);
	if (!conn->cstrace.client) {
		LOG_ERROR("Failed to create streaming trace client.");
		cstrace_close_client(conn);
		return ERROR_FAIL;
	}
	if (conn->cstrace.api.connect(conn->cstrace.client) != 0) {
		LOG_ERROR("Failed to connect streaming trace client: %s",
			  cstrace_last_error(conn));
		cstrace_close_client(conn);
		return ERROR_FAIL;
	}

	LOG_INFO("Streaming trace client connected.");
	return ERROR_OK;
}

static int
cstrace_parse_sink(const char *text, int *sink)
{
	char *end;
	errno = 0;
	long value = strtol(text, &end, 0);
	if (errno || !text[0] || *end || value < 0 || value > INT_MAX)
		return ERROR_COMMAND_ARGUMENT_INVALID;
	*sink = (int)value;
	return ERROR_OK;
}

static int
cstrace_command_error(struct command_invocation *cmd, cswp_conn_t *conn,
		      const char *message)
{
	command_print(cmd, "error: %s: %s", message, cstrace_last_error(conn));
	/*
	 * Keep the monitor transport successful so GDB receives the detailed
	 * textual error.  gdbscripts/openocd.py converts the "error:" response to
	 * gdb.GdbError.
	 */
	return ERROR_OK;
}

/**
 * -------------------------------------------------------------------------
 * Streaming trace server
 *
 * Forwards a capture to a TCP consumer that connects to OpenOCD.  Having
 * OpenOCD own the listening socket keeps the trace client free of network
 * code, and means the consumer always dials in, which works unchanged when
 * OpenOCD sits behind NAT.
 * -------------------------------------------------------------------------
 */

/* Runs on the trace client's capture thread. */
static int
cstrace_stream_write(const void *data, size_t length, void *user_data)
{
	cstrace_stream_t *stream = user_data;
	const uint8_t *cursor = data;
	unsigned stalled_us = 0;

	while (length != 0) {
		if (!atomic_load(&stream->consumer_ready))
			return -1;

		const size_t head = atomic_load_explicit(&stream->head,
							 memory_order_relaxed);
		const size_t tail = atomic_load_explicit(&stream->tail,
							 memory_order_acquire);
		const size_t space = CSTRACE_STREAM_CAPACITY - (head - tail);

		if (space == 0) {
			if (stalled_us >= CSTRACE_STREAM_STALL_MS * 1000U)
				return -1;
			usleep(CSTRACE_STREAM_POLL_US);
			stalled_us += CSTRACE_STREAM_POLL_US;
			continue;
		}
		stalled_us = 0;

		const size_t offset = head & (CSTRACE_STREAM_CAPACITY - 1);
		const size_t contiguous = CSTRACE_STREAM_CAPACITY - offset;
		size_t chunk = length < space ? length : space;
		if (chunk > contiguous)
			chunk = contiguous;

		memcpy(stream->buffer + offset, cursor, chunk);
		atomic_store_explicit(&stream->head, head + chunk,
				      memory_order_release);
		cursor += chunk;
		length -= chunk;
	}
	return 0;
}

/*
 * Runs on the OpenOCD main loop, the only thread allowed to write a connection.
 *
 * The consumer socket is non-blocking, so a consumer that stops reading shows
 * up as EAGAIN rather than parking this thread inside write().  Nothing is lost
 * by returning early: the ring keeps the data and the next tick resumes where
 * this one stopped, and once the ring fills the producer stalls, which is the
 * backpressure the design wants.
 */
static int
cstrace_stream_drain(void *priv)
{
	cstrace_stream_t *stream = priv;
	size_t drained = 0;
	const int64_t deadline = timeval_ms() + CSTRACE_STREAM_DRAIN_BUDGET_MS;

	/*
	 * consumer_ready also clears when a write fails, which keeps this from
	 * retrying and re-reporting a dead consumer on every tick until OpenOCD
	 * notices the socket and closes the connection.
	 */
	while (stream->consumer && atomic_load(&stream->consumer_ready) &&
	       drained < CSTRACE_STREAM_DRAIN_MAX) {
		const size_t tail = atomic_load_explicit(&stream->tail,
							 memory_order_relaxed);
		const size_t head = atomic_load_explicit(&stream->head,
							 memory_order_acquire);
		const size_t level = head - tail;
		if (level == 0)
			break;

		const size_t offset = tail & (CSTRACE_STREAM_CAPACITY - 1);
		const size_t contiguous = CSTRACE_STREAM_CAPACITY - offset;
		size_t chunk = level < contiguous ? level : contiguous;
		if (chunk > CSTRACE_STREAM_WRITE_MAX)
			chunk = CSTRACE_STREAM_WRITE_MAX;

		errno = 0;
		const int written = connection_write(stream->consumer,
						     stream->buffer + offset,
						     (int)chunk);
		if (written <= 0) {
			if (written < 0 &&
			    (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR))
				break;
			LOG_ERROR("cstrace: trace consumer is no longer readable");
			atomic_store(&stream->consumer_ready, false);
			break;
		}

		atomic_store_explicit(&stream->tail, tail + (size_t)written,
				      memory_order_release);
		stream->forwarded += (uint64_t)written;
		drained += (size_t)written;

		/*
		 * Bound the tick by time as well as by bytes: the byte budget
		 * alone says nothing about how long the socket took to accept
		 * them, and everything else the main loop drives is waiting.
		 */
		if (timeval_ms() >= deadline)
			break;
	}
	return ERROR_OK;
}

static int
cstrace_stream_new_connection(struct connection *connection)
{
	cstrace_stream_t *stream = connection->service->priv;

	/*
	 * Discard anything a previous consumer left behind.  Safe to do here
	 * because no producer is running: the capture thread stops as soon as
	 * consumer_ready clears, which happened when that consumer went away.
	 */
	atomic_store(&stream->tail, atomic_load(&stream->head));
	stream->consumer = connection;
	atomic_store(&stream->consumer_ready, true);

	/*
	 * accept() does not inherit the listening socket's non-blocking flag,
	 * and cstrace_stream_drain() relies on it to stay off the main loop.
	 */
	if (connection->service->type == CONNECTION_TCP)
		socket_nonblock(connection->fd);

	if (!stream->draining) {
		if (target_register_timer_callback(cstrace_stream_drain,
						   CSTRACE_STREAM_DRAIN_MS,
						   TARGET_TIMER_TYPE_PERIODIC,
						   stream) != ERROR_OK) {
			stream->consumer = NULL;
			atomic_store(&stream->consumer_ready, false);
			return ERROR_FAIL;
		}
		stream->draining = true;
	}

	LOG_INFO("cstrace: trace consumer connected on port %s", stream->port);
	return ERROR_OK;
}

static int
cstrace_stream_connection_closed(struct connection *connection)
{
	cstrace_stream_t *stream = connection->service->priv;

	atomic_store(&stream->consumer_ready, false);
	stream->consumer = NULL;
	if (stream->draining) {
		target_unregister_timer_callback(cstrace_stream_drain, stream);
		stream->draining = false;
	}

	LOG_INFO("cstrace: trace consumer disconnected after %" PRIu64 " bytes",
		 stream->forwarded);
	return ERROR_OK;
}

/*
 * The consumer only reads.  Anything arriving here is either a protocol error
 * or the peer closing, and both end the connection.
 */
static int
cstrace_stream_input(struct connection *connection)
{
	uint8_t discard[256];
	const int bytes_read = connection_read(connection, discard, sizeof(discard));

	if (bytes_read > 0)
		LOG_WARNING("cstrace: ignoring %d bytes sent by the trace consumer",
			    bytes_read);
	return ERROR_SERVER_REMOTE_CLOSED;
}

static const struct service_driver cstrace_stream_service_driver = {
	.name = "cstrace",
	.new_connection_during_keep_alive_handler = NULL,
	.new_connection_handler = cstrace_stream_new_connection,
	.input_handler = cstrace_stream_input,
	.connection_closed_handler = cstrace_stream_connection_closed,
	.keep_client_alive_handler = NULL,
};

/*
 * The stream is heap allocated and handed to add_service() as its private
 * data, because remove_service() frees a service's private data for us.
 */
static int
cstrace_stream_start(cswp_conn_t *conn, const char *port)
{
	if (conn->cstrace.stream) {
		LOG_ERROR("Trace server is already listening on port %s.",
			  conn->cstrace.stream->port);
		return ERROR_FAIL;
	}

	cstrace_stream_t *stream = calloc(1, sizeof(*stream));
	if (!stream) {
		LOG_ERROR("Failed to allocate the trace server state.");
		return ERROR_FAIL;
	}
	stream->buffer = malloc(CSTRACE_STREAM_CAPACITY);
	stream->port = strdup(port);
	if (!stream->buffer || !stream->port) {
		LOG_ERROR("Failed to allocate the trace forwarding buffer.");
		free(stream->port);
		free(stream->buffer);
		free(stream);
		return ERROR_FAIL;
	}

	/*
	 * A single consumer at a time: the ring has one reader, and splitting a
	 * trace stream across consumers would produce two unusable halves.
	 */
	if (add_service(&cstrace_stream_service_driver, port, 1, stream) != ERROR_OK) {
		LOG_ERROR("Failed to listen for trace consumers on port %s.", port);
		free(stream->port);
		free(stream->buffer);
		free(stream);
		return ERROR_FAIL;
	}

	conn->cstrace.stream = stream;
	return ERROR_OK;
}

/*
 * Push out everything the ring holds, for the points where the capture has
 * ended and the consumer is entitled to the whole of it before the command
 * returns or the ring is freed.  A single drain is not enough now that the
 * consumer socket is non-blocking: a would-block leaves data behind that only
 * a later pass can send.  Bounded, so a consumer that has stopped reading
 * cannot hold up teardown.
 */
static void
cstrace_stream_drain_all(cstrace_stream_t *stream)
{
	const int64_t deadline = timeval_ms() + CSTRACE_STREAM_STALL_MS;

	if (!stream)
		return;

	while (stream->consumer && atomic_load(&stream->consumer_ready)) {
		cstrace_stream_drain(stream);

		const size_t pending = atomic_load(&stream->head) -
				       atomic_load(&stream->tail);
		if (pending == 0)
			return;
		if (timeval_ms() >= deadline) {
			LOG_WARNING("cstrace: trace consumer left %zu bytes of the capture unread",
				    pending);
			return;
		}
		keep_alive();
		usleep(CSTRACE_STREAM_POLL_US);
	}
}

/*
 * Empty the trace buffer before halting a capture.
 *
 * The flush has to be driven from here rather than left to the client's stop():
 * the bytes it produces arrive on the capture thread, which can only make room
 * for them as this loop forwards what the ring already holds.  A client-side
 * wait would block this thread, the ring would fill, and the flush would stall
 * the very capture it is waiting on until it timed out, losing the tail of the
 * trace.  Draining and polling together keeps the data moving, and keep_alive()
 * stops a long flush from looking like a hung main loop to GDB.
 */
static void
cstrace_flush_capture(cswp_conn_t *conn, int sink)
{
	int running_sink;
	int attached;
	int running;
	uint64_t bytes;
	char output_path[CSTRACE_PATH_MAX];

	/* Nothing to empty, and asking anyway would only log a spurious failure. */
	if (conn->cstrace.api.get_status(conn->cstrace.client, &running_sink,
					 &attached, &running, &bytes, output_path,
					 sizeof(output_path)) != 0 ||
	    !running || running_sink != sink)
		return;

	if (conn->cstrace.api.flush(conn->cstrace.client, sink) != 0) {
		LOG_WARNING("cstrace: cannot flush sink %d: %s", sink,
			    cstrace_last_error(conn));
		return;
	}

	const int64_t deadline = timeval_ms() + CSTRACE_FLUSH_TIMEOUT_MS;
	for (;;) {
		int complete = 0;
		const int retval = conn->cstrace.api.flush_complete(
			conn->cstrace.client, sink, &complete);

		if (conn->cstrace.stream)
			cstrace_stream_drain(conn->cstrace.stream);

		if (retval != 0) {
			LOG_WARNING("cstrace: flush of sink %d failed: %s", sink,
				    cstrace_last_error(conn));
			return;
		}
		if (complete)
			return;
		if (timeval_ms() >= deadline) {
			LOG_WARNING("cstrace: sink %d did not empty within %u ms; the tail of the capture may be missing",
				    sink, CSTRACE_FLUSH_TIMEOUT_MS);
			return;
		}
		keep_alive();
		usleep(CSTRACE_FLUSH_POLL_US);
	}
}

/*
 * A running -stream capture holds `stream` as its sink callback argument, so
 * it has to be halted before the stream can be freed.  Doing it here rather
 * than in the caller covers every route to a stop: the "server off" command,
 * closing the connection, and clearing a server left behind by a session that
 * did not tear down.  api.stop() joins the capture thread before it returns,
 * on the failing path too, so once it has been called no callback can still be
 * in flight and the stream is safe to free.
 */
static void
cstrace_stream_stop_capture(cswp_conn_t *conn)
{
	int sink;
	int attached;
	int running;
	uint64_t bytes;
	char output_path[CSTRACE_PATH_MAX];

	if (!conn->cstrace.client || !conn->cstrace.api.get_status ||
	    !conn->cstrace.api.stop)
		return;
	if (conn->cstrace.api.get_status(conn->cstrace.client, &sink, &attached,
					 &running, &bytes, output_path,
					 sizeof(output_path)) != 0)
		return;
	if (!running)
		return;

	LOG_INFO("cstrace: stopping the capture on sink %d to close the trace server",
		 sink);
	cstrace_flush_capture(conn, sink);
	if (conn->cstrace.api.stop(conn->cstrace.client, sink) != 0) {
		LOG_ERROR("cstrace: cannot stop sink %d: %s", sink,
			  cstrace_last_error(conn));
		return;
	}
	/* Hand the consumer the tail of the capture while the ring still exists. */
	cstrace_stream_drain_all(conn->cstrace.stream);
}

static void
cstrace_stream_stop(cswp_conn_t *conn)
{
	cstrace_stream_t *stream = conn->cstrace.stream;

	if (!stream)
		return;

	cstrace_stream_stop_capture(conn);

	/*
	 * The client holds `stream` as the argument it passes back to
	 * cstrace_stream_write().  Take that away before freeing it, or a later
	 * capture started without an explicit destination would inherit the sink
	 * and hand buffers to freed memory.
	 */
	if (conn->cstrace.client && conn->cstrace.api.set_sink &&
	    conn->cstrace.api.set_sink(conn->cstrace.client, NULL, NULL) != 0)
		LOG_ERROR("cstrace: cannot detach the trace forwarder from the client: %s",
			  cstrace_last_error(conn));

	atomic_store(&stream->consumer_ready, false);
	if (stream->draining) {
		target_unregister_timer_callback(cstrace_stream_drain, stream);
		stream->draining = false;
	}

	/*
	 * remove_service() disconnects any consumer and then frees `stream`, so
	 * hold on to what still needs freeing and drop our reference first.
	 */
	char *port = stream->port;
	uint8_t *buffer = stream->buffer;

	conn->cstrace.stream = NULL;
	remove_service("cstrace", port);
	free(port);
	free(buffer);
}


/**
 * -------------------------------------------------------------------------
 * cswp_set_conn_last_error
 *
 * Stash the last CSWP error and return ERROR_CHECK_LAST_CSWPERR
 * -------------------------------------------------------------------------
 */
static int
cswp_set_conn_last_error(cswp_conn_t* conn, int cswp_err) {
	conn->last_err = cswp_err;
	return ERROR_CHECK_LAST_CSWPERR;
}

/**
 * -------------------------------------------------------------------------
 * cswp_get_conn_last_error
 *
 * Call if you got ERROR_CHECK_LAST_CSWPERR to get a meaningful message
 * -------------------------------------------------------------------------
 */
static const char *
cswp_get_conn_last_error(cswp_conn_t* conn) {
	return conn->api.decode_error(conn->client, conn->last_err);
}

/**
 * -------------------------------------------------------------------------
 * cswp_is_enabled
 *
 * Check if a CSWP connection was enabled. This does not mean the connection
 * is still working, see cswp_check_connection() instead.
 * -------------------------------------------------------------------------
 */
static inline bool
cswp_is_enabled (cswp_conn_t* conn) {
	return ((conn) ? conn->enabled : false);
}

/**
 * -------------------------------------------------------------------------
 * cswp_check_connection
 *
 * Check if CSWP connection is enabled and active, if one was enabled and it
 * is not working then try to re-establish it.
 * -------------------------------------------------------------------------
 */
static inline bool
cswp_check_connection (cswp_conn_t* conn) {
	int retval, retry;

	if (!conn)
		return false;
	if (!conn->enabled)
		return false;
	if (!conn->reconnect)
		return true;
	/* If here we need to tear down the connection and restart */
	LOG_WARNING("CSWP connection lost, restoring.");
	cswp_disable(conn);
	/* Now that we cleared the error we must also clear reconnect */
	conn->reconnect = false;
	retry = 1;
	while (1) {
		retval = cswp_enable(conn);
		/* Bail out if successful or too many retries */
		if ((retval == ERROR_OK) || (retry > CSWP_RECONNECT_RETRIES_MAX))
			break;
		/* A reset or power cycle can take a long time... */
		LOG_INFO("Trying reconnect in %ds (retry %d/%d)...",
							CSWP_RECONNECT_RETRIES_DLY, retry++, CSWP_RECONNECT_RETRIES_MAX);
		sleep(CSWP_RECONNECT_RETRIES_DLY);
	}
	if (retval != ERROR_OK) {
		LOG_ERROR("CSWP connection lost and could not be restored.");
		/* Request a clean shutdown */
		raise(SIGTERM);
		return false;
	}
	LOG_DEBUG("CSWP connection restored successfully.");
	transport_call_event_callbacks(&cswp_transport, TRANSPORT_EVENT_RECONNECTED);
	return true;
}

/**
 * -------------------------------------------------------------------------
 * cswp_load_client_lib
 *
 * Loads the CSWP client library and sets up CSWP API pointers.
 * -------------------------------------------------------------------------
 */
static int
cswp_load_client_lib(cswp_conn_t* conn, const char *library_path) {

	if (!conn) {
		LOG_ERROR("CSWP connection structure has not been allocated.");
		return ERROR_FAIL;
	}
	if (cswp_is_enabled(conn)) {
		LOG_ERROR("CSWP already enabled, disable it first before loading a new"
							" library.");
		return ERROR_FAIL;
	}

	conn->lib_handle = dlopen(library_path, RTLD_LAZY);
	if (!conn->lib_handle) {
		LOG_ERROR("Failed to load CSWP library '%s': %s", library_path, dlerror());
		return ERROR_FAIL;
	}

	dlerror(); /* Clear any existing error */

	/* Load function symbols */
	conn->api.create_client 	= dlsym(conn->lib_handle, "cswp_create_c");
	conn->api.delete_client 	= dlsym(conn->lib_handle, "cswp_delete_c");
	conn->api.init						= dlsym(conn->lib_handle, "cswp_init_c");
	conn->api.term						= dlsym(conn->lib_handle, "cswp_term_c");
	conn->api.device_open	 		= dlsym(conn->lib_handle, "cswp_device_open_c");
	conn->api.device_close		= dlsym(conn->lib_handle, "cswp_device_close_c");
	conn->api.get_devices	 		= dlsym(conn->lib_handle, "cswp_get_devices_c");
	conn->api.get_device_capabilities = dlsym(conn->lib_handle,
																							"cswp_get_device_capabilities_c");
	conn->api.device_reg_read = dlsym(conn->lib_handle,"cswp_device_reg_read_c");
	conn->api.device_reg_write= dlsym(conn->lib_handle, "cswp_device_reg_write_c");
	conn->api.device_mem_read = dlsym(conn->lib_handle, "cswp_device_mem_read_c");
	conn->api.device_mem_write= dlsym(conn->lib_handle, "cswp_device_mem_write_c");
	conn->api.batch_begin		 = dlsym(conn->lib_handle, "cswp_batch_begin_c");
	conn->api.batch_end			 = dlsym(conn->lib_handle, "cswp_batch_end_c");
	conn->api.decode_error	 = dlsym(conn->lib_handle, "cswp_decode_error_c");

	/* Verify all symbols were loaded */
	if ((!conn->api.create_client)	 || (!conn->api.delete_client)					 ||
			(!conn->api.init)						|| (!conn->api.term)										||
			(!conn->api.device_open)		 || (!conn->api.device_close)						||
			(!conn->api.get_devices)		 || (!conn->api.get_device_capabilities) ||
			(!conn->api.device_reg_read) || (!conn->api.device_reg_write)				||
			(!conn->api.device_mem_read) || (!conn->api.device_mem_write)				||
			(!conn->api.batch_begin)		 || (!conn->api.batch_end)  						||
			(!conn->api.decode_error)) {
		LOG_ERROR("Failed to find required CSWP symbols from library");
		dlclose(conn->lib_handle);
		conn->lib_handle = NULL;
		return ERROR_FAIL;
	}

	LOG_INFO("CSWP library loaded successfully");
	return ERROR_OK;
}

/**
 * -------------------------------------------------------------------------
 * get_dev_info
 *
 * Get the device information for all available devices.
 * -------------------------------------------------------------------------
 */
static size_t
cswp_get_dev_info(cswp_conn_t* conn, char** deviceList, size_t deviceListSize,
									size_t deviceListEntrySize, char** deviceTypes,
									size_t deviceTypeSize, size_t deviceTypeEntrySize) {
	if (!cswp_check_connection(conn)) {
		LOG_ERROR("CSWP connection is not ready.");
		return ERROR_FAIL;
	}

	uint32_t deviceCount;

	int retval = conn->api.get_devices(conn->client, &deviceCount,
																		 deviceList, deviceListSize,
																		 deviceListEntrySize, deviceTypes,
																		 deviceTypeSize, deviceTypeEntrySize);

	if (retval != CSWP_SUCCESS) {
		LOG_ERROR("Failed to get device information: %s",
								conn->api.decode_error(conn->client, retval));
		return ERROR_FAIL;
	}

	return (size_t)deviceCount;
}

/**
 * -------------------------------------------------------------------------
 * get_dev_cap
 *
 * Get the device capabilities for all available devices.
 * -------------------------------------------------------------------------
 */
static int
cswp_get_dev_cap(cswp_conn_t* conn, uint32_t* capabilities,
									uint32_t* capabilityData, uint32_t num_devices) {
	if (!cswp_check_connection(conn)) {
		LOG_ERROR("CSWP connection is not ready.");
		return ERROR_FAIL;
	}

	uint32_t ops_completed = 0;
	int retval						 = CSWP_SUCCESS;

	/* Start batch for cswp_get_device_capabilities */
	retval = conn->api.batch_begin(conn->client, 1 /*abort on error*/);
	if (retval != CSWP_SUCCESS) {
		LOG_ERROR("CSWP client batch creation request failed: %s",
							conn->api.decode_error(conn->client, retval));
		return ERROR_FAIL;
	}
	/* Create batch for cswp_get_device_capabilities */
	for (uint32_t i = 0; (i < num_devices); i++) {
		retval = conn->api.get_device_capabilities(conn->client, i,
																								&capabilities[i],
																								&capabilityData[i]);
		if (retval != CSWP_SUCCESS) {
			LOG_ERROR("CSWP client get_device_capabilities failed: %s",
								conn->api.decode_error(conn->client, retval));
			return ERROR_FAIL;
		}
	}
	/* Submit batch for cswp_get_device_capabilities */
	retval = conn->api.batch_end(conn->client, &ops_completed);
	if (retval != CSWP_SUCCESS) {
		LOG_ERROR("CSWP client end of batch submission to get device"
							" capabilities failed: %s",
							conn->api.decode_error(conn->client, retval));
		return ERROR_FAIL;
	}

	if (ops_completed != num_devices) {
		LOG_ERROR("Not all device capabilities were retrieved.");
		return ERROR_FAIL;
	}

	return ERROR_OK;
}

/**
 * -------------------------------------------------------------------------
 * cswp_enable
 *
 * Start the CSWP server, connect to it, and open all available devices.
 * -------------------------------------------------------------------------
 */
static int
cswp_enable(cswp_conn_t* conn) {
	if (!conn) {
		LOG_ERROR("CSWP connection is NULL.");
		return ERROR_FAIL;
	}
	if (cswp_is_enabled(conn)) {
		LOG_ERROR("CSWP connection already enabled, cannot start again.");
		return ERROR_FAIL;
	}

	if (!conn->client) {
		LOG_ERROR("CSWP client context not created");
		return ERROR_FAIL;
	}

	/* Connect to CSWP server and start the server */
	int retval = 0;
	const char	clientID[20]					= CLIENT_ID_STR;
	uint64_t		ProtocolVersion				= CLIENT_PROTOCOL_V;
	size_t			serverIDSize					= MAX_SERVER_NAME_LEN;
	uint64_t		serverProtocolVersion	= 0;
	char				serverID[MAX_SERVER_NAME_LEN];
	uint32_t		serverVersion					= 0;

	LOG_DEBUG("Connect to CSWP server...");
	retval = conn->api.init(conn->client, clientID, ProtocolVersion,
														&serverProtocolVersion, serverID, serverIDSize,
														&serverVersion);
	if (retval == CSWP_FAILED) {
		// If the interface was not cleanly shut down it might still be open
		// attemp to close it.
		LOG_WARNING("Failed to connect to CSWP server (%s), attempting to close any"
								" previous session and try again...",
								conn->api.decode_error(conn->client, retval));
		conn->api.term(conn->client);
		retval = conn->api.init(conn->client, clientID, ProtocolVersion,
														&serverProtocolVersion, serverID, serverIDSize,
														&serverVersion);
	}
	if (retval != CSWP_SUCCESS) {
		LOG_ERROR("Failed to connect and start CSWP server:");
		// Try to guess what the problem might be based on error codes
		switch ((cswp_result_t)retval) {
			case CSWP_TIMEOUT:
				LOG_ERROR("The server did not respond, verify that it is unlocked.");
				break;
			case CSWP_TXFAILED:
				LOG_ERROR("The server did not respond, check that it is enabled and running.");
				break;
			default:
				LOG_ERROR("%s (%d).",	conn->api.decode_error(conn->client, retval),
									retval);
			}
			return ERROR_FAIL;
	}
	LOG_INFO("CSWP server has started. Server Protocol Version is [0x%" PRIx64
						"], Server ID is [%s] and Server Version is [0x%x]",
						serverProtocolVersion, serverID, serverVersion);
	conn->enabled = true; /* Set CSWP debug interface to enabled */

	/* Get device information */
	LOG_DEBUG("Enumerate CSWP server devices...");
	char deviceList_2D[MAX_NUM_DEVICES][MAX_DEV_NAME_LEN];
	char deviceTypes_2D[MAX_NUM_DEVICES][MAX_DEV_TYPE_LEN];
	char * deviceList[MAX_NUM_DEVICES] = {0};
	char * deviceTypes[MAX_NUM_DEVICES] = {0};
	for (unsigned i = 0; i < MAX_NUM_DEVICES; ++i) {
		deviceList[i]	= deviceList_2D[i];
		deviceTypes[i] = deviceTypes_2D[i];
	}
	size_t deviceListSize				= MAX_NUM_DEVICES;
	size_t deviceListEntrySize	= MAX_DEV_NAME_LEN;
	size_t deviceTypeSize				= MAX_NUM_DEVICES;
	size_t deviceTypeEntrySize	= MAX_DEV_TYPE_LEN;
	retval = cswp_get_dev_info(conn, deviceList, deviceListSize,
															deviceListEntrySize, deviceTypes,	deviceTypeSize,
															deviceTypeEntrySize);
	if (retval < ERROR_OK) {
		LOG_ERROR("Failed to get device information.");
		cswp_disable(conn);
		return retval;
	}
	conn->num_devices = (size_t)retval;

	/* Get device capabilities */
	LOG_DEBUG("Get CSWP server devices capabilities...");
	uint32_t capabilities[conn->num_devices];
	uint32_t capabilityData[conn->num_devices];
	retval = cswp_get_dev_cap(conn, capabilities, capabilityData,
														conn->num_devices);
	if (retval != ERROR_OK) {
		LOG_ERROR("Failed to get device capabilities.");
		cswp_disable(conn);
		return retval;
	}

	/* Open all available devices with batch command */
	LOG_DEBUG("Open all CSWP devices...");
	char deviceInfoList_2D[conn->num_devices][MAX_DEV_INFO_LEN];
	char *deviceInfoList[conn->num_devices];
	for (unsigned i = 0; i < conn->num_devices; ++i)
		deviceInfoList[i] = deviceInfoList_2D[i];
	size_t	 deviceInfoSize = MAX_DEV_INFO_LEN;
	uint32_t ops_completed	= 0;

	/* Start batch for cswp_device_open */
	retval = conn->api.batch_begin(conn->client, 1 /*abort on error*/);
	if (retval != CSWP_SUCCESS) {
		LOG_ERROR("CSWP client batch creation request failed: %s",
							conn->api.decode_error(conn->client, retval));
		cswp_disable(conn);
		return ERROR_FAIL;
	}
	/* Create batch for cswp_device_open */
	for (uint32_t i = 0; (i < conn->num_devices); i++) {
		retval = conn->api.device_open(conn->client, i, deviceInfoList[i],
																		deviceInfoSize);
		if (retval != CSWP_SUCCESS) {
			LOG_ERROR("CSWP client device_open failed: %s",
								conn->api.decode_error(conn->client, retval));
			cswp_disable(conn);
			return ERROR_FAIL;
		}
	}
	/* Submit batch for cswp_device_open */
	retval = conn->api.batch_end(conn->client, &ops_completed);
	if (retval != CSWP_SUCCESS) {
		LOG_ERROR("CSWP client end of batch submission to open devices failed: %s",
							conn->api.decode_error(conn->client, retval));
		cswp_disable(conn);
		return ERROR_FAIL;
	}
	if (ops_completed != conn->num_devices) {
		LOG_ERROR("Not all devices were opened.");
		cswp_disable(conn);
		return ERROR_FAIL;
	}

	LOG_INFO("All available devices are opened.");

	/* Fill in the devices data */
	conn->devices = (cswp_device_t *)malloc(conn->num_devices
																					* sizeof(cswp_device_t));
	for(size_t i = 0; i < conn->num_devices; i++) {
		conn->devices[i].name = (const char *) strndup(deviceList[i],
																										MAX_DEV_NAME_LEN);
		conn->devices[i].type = (const char *) strndup(deviceTypes[i],
																										MAX_DEV_TYPE_LEN);
		conn->devices[i].info = (const char *) strndup(deviceInfoList[i],
																										MAX_DEV_INFO_LEN);
		conn->devices[i].capabilities = capabilities[i];
		conn->devices[i].capabilities_data = capabilityData[i];
	}

	LOG_INFO("CSWP debug interface is enabled.");
	conn->connected = true;
	transport_call_event_callbacks(&cswp_transport, TRANSPORT_EVENT_CONNECTED);

	return ERROR_OK;
}

/**
 * -------------------------------------------------------------------------
 * cswp_disable
 *
 * Close all the devices and stop the CSWP server.
 * -------------------------------------------------------------------------
 */
static int
cswp_disable(cswp_conn_t* conn) {
	int retval = ERROR_OK;
	int err;

	if (!conn) {
		LOG_DEBUG("Error: CSWP connection is NULL.");
		return ERROR_FAIL;
	}

	/* If CSWP is enabled we close each device, otherwise we just send
	 * the terminate command.
	 */
	if (cswp_is_enabled(conn) && (conn->devices != NULL)) {
		uint32_t ops_completed = 0;

		/* Start batch for cswp_device_close */
		err = conn->api.batch_begin(conn->client, 1 /*abort on error*/);
		if (err != CSWP_SUCCESS) {
			LOG_DEBUG("Error: CSWP client batch creation request failed: %s",
										conn->api.decode_error(conn->client, err));
			retval = cswp_set_conn_last_error(conn, err);
		}
		if (retval == ERROR_OK) {
			/* Create batch for cswp_device_close */
			for (uint32_t i = 0; (i < conn->num_devices); i++) {
				err = conn->api.device_close(conn->client, i);
				if (err != CSWP_SUCCESS) {
					LOG_DEBUG("Error: CSWP client device_close failed: %s",
										conn->api.decode_error(conn->client, err));
					retval = cswp_set_conn_last_error(conn, err);
					break;
				}
			}
		}
		if (retval == ERROR_OK) {
			/* Submit batch for cswp_device_close */
			err = conn->api.batch_end(conn->client, &ops_completed);
			if (err != CSWP_SUCCESS) {
				LOG_DEBUG("CSWP client end of batch submission to close devices failed:"
									" %s", conn->api.decode_error(conn->client, err));
				retval = cswp_set_conn_last_error(conn, err);
			} else if (ops_completed != conn->num_devices) {
				LOG_DEBUG("Not all devices were closed.");
				retval = ERROR_FAIL;
			} else {
				LOG_DEBUG("All available devices are closed.");
			}
		}
		/* Now release devices metadata */
		while (conn->num_devices--) {
			free((void *)conn->devices[conn->num_devices].name);
			free((void *)conn->devices[conn->num_devices].type);
			free((void *)conn->devices[conn->num_devices].info);
		}
		free(conn->devices);
		conn->devices = NULL;
	}

	/* Stop CSWP server */
	if (conn->api.term != NULL) {
		err = conn->api.term(conn->client);
		if (err != CSWP_SUCCESS) {
			LOG_DEBUG("Request to terminate CSWP session failed: %s",
								conn->api.decode_error(conn->client, err));
			retval = cswp_set_conn_last_error(conn, err);
		}
	}

	LOG_INFO("Connection to the CSWP server attached to %s has been terminated"
						" %s.", cswp_conn_name(conn),
						retval == ERROR_OK ? "successfully" : "with errors");
	conn->enabled = false;
	/* Tell the world CSWP disconnected, but only if sent connected first */
	if (conn->connected) {
		conn->connected = false;
		transport_call_event_callbacks(&cswp_transport, TRANSPORT_EVENT_DISCONNECTED);
	}

	return retval;
}

/**
 * -------------------------------------------------------------------------
 * cswp_validate_dev0_mem_req
 *
 * Validate a memory request for device 0.
 * -------------------------------------------------------------------------
 */
static int
cswp_validate_dev0_mem_req(uint64_t address, uint64_t bytes_asked) {

	if (address % 4 != 0) {
		LOG_ERROR("CSWP memory access address is not aligned to 4 bytes at 0x%"
							PRIx64, address);
		return ERROR_FAIL;
	}

	if (bytes_asked > DEV0_MEM_MAX_BIN_SZ) {
		LOG_ERROR("CSWP memory access for device 0 cannot be greater than %u"
							" bytes.", (unsigned)DEV0_MEM_MAX_BIN_SZ);
		return ERROR_FAIL;
	}

	if ((bytes_asked < 4) || (bytes_asked % 4 != 0)) {
		LOG_ERROR("CSWP memory access for device 0 cannot be less than 4 bytes or"
							" not a multiple of 4");
		return ERROR_FAIL;
	}

	return ERROR_OK;
}

/**
 * -------------------------------------------------------------------------
 * cswp_validate_dev1_mem_req
 *
 * Validate a memory request for device 1.
 * -------------------------------------------------------------------------
 */
static int
cswp_validate_dev1_mem_req(uint64_t address, uint64_t bytes_asked) {

	if ((((bytes_asked == 2) && (address % 2 != 0)) ||
		(((bytes_asked == 3) || (bytes_asked == 4)) && (address % 4 != 0)) ||
		((bytes_asked > 4) && (address % 8 != 0)))) {
		LOG_ERROR("CSWP memory address is not aligned as expected.");
		return ERROR_FAIL;
	}

	if (bytes_asked > DEV1_MEM_MAX_BIN_SZ) {
		LOG_ERROR("CSWP memory access for device 1 cannot be greater than %u"
							" bytes.", (unsigned)DEV1_MEM_MAX_BIN_SZ);
		return ERROR_FAIL;
	}

	return ERROR_OK;
}

/**
 * -------------------------------------------------------------------------
 * cswp_create_mem_subreqs
 *
 * Create subreqs for a memory request to ensure CSWP read/write requests
 * are aligned to the access size. All the subreqs for a given request are
 * submitted as a batch request. Maximum number of subreqs is 4 considering
 * worst case alignment of request start address and its size.
 * -------------------------------------------------------------------------
 */
static uint64_t
cswp_create_mem_subreqs(mem_req_info* req_info, uint64_t rw_values_idx,
												uint64_t total_bytes) {

	uint64_t saddr		 = req_info->start_addr;
	uint64_t buf_idx	 = rw_values_idx;
	uint64_t num_bytes = total_bytes;
	uint64_t i				 = 0;

	while (num_bytes > 0) {
		req_info->subreqs[i].saddr		= saddr;
		req_info->subreqs[i].buf_idx	= buf_idx;
		if (num_bytes >= 8) {
			req_info->subreqs[i].size		= (req_info->devID == 0) ?
																			((num_bytes/4) * 4)
																			: ((num_bytes/8) * 8);
			req_info->subreqs[i].acc_sz	= (req_info->devID == 0) ?
																			CSWP_ACCESS_SIZE_32
																			: CSWP_ACCESS_SIZE_64;
		} else if (num_bytes >= 4) {
			req_info->subreqs[i].size		= ((num_bytes/4) * 4);
			req_info->subreqs[i].acc_sz	= CSWP_ACCESS_SIZE_32;
		} else if (num_bytes >= 2) {
			req_info->subreqs[i].size		= ((num_bytes/2) * 2);
			req_info->subreqs[i].acc_sz	= CSWP_ACCESS_SIZE_16;
		} else {
			req_info->subreqs[i].size		= 1;
			req_info->subreqs[i].acc_sz	= CSWP_ACCESS_SIZE_8;
		}
		/* Updates for next subreq */
		saddr = saddr + req_info->subreqs[i].size;
		buf_idx = buf_idx + req_info->subreqs[i].size;
		num_bytes = num_bytes - req_info->subreqs[i].size;
		i++;
	}
	return i;
}

/**
 * -------------------------------------------------------------------------
 * cswp_send_mem_req
 *
 * Submit a memory read/write request to CSWP. Uses local rw_values buffer
 * to store the read/write values.
 * -------------------------------------------------------------------------
 */
static int
cswp_send_mem_req(cswp_conn_t* conn, mem_req_info* req_info, bool is_read) {

	uint64_t address;
	unsigned accessSize;
	uint64_t size;
	uint64_t buf_idx;
	uint8_t *buf;
	uint32_t flags = req_info->flags;
	int retval = ERROR_OK;

	if (req_info->num_subreqs > 1) {
		retval = conn->api.batch_begin(conn->client, 1 /*abort on error*/);
		if (retval != CSWP_SUCCESS) {
			return cswp_set_conn_last_error(conn, retval);
		}
	}

	for (uint32_t i = 0; (i < req_info->num_subreqs); i++) {
		address			= req_info->subreqs[i].saddr;
		accessSize	= req_info->subreqs[i].acc_sz;
		size				= req_info->subreqs[i].size;
		buf_idx			= req_info->subreqs[i].buf_idx;
		buf					= &req_info->rw_values[buf_idx];
		if (is_read) {
			size_t bytes_read = 0;
			retval = conn->api.device_mem_read(conn->client,
																					(uint32_t)(req_info->devID),
																					address, size, accessSize, flags,
																					buf, &bytes_read);
			if (retval != CSWP_SUCCESS) {
				if (retval == CSWP_COMMS)
					conn->reconnect = true;
				return cswp_set_conn_last_error(conn, retval);
			} else if (bytes_read != size) {
				LOG_DEBUG("CSWP server returned %zuB, expected %" PRIu64 "B",
									bytes_read, size);
				return ERROR_FAIL;
			}
		} else {
			retval = conn->api.device_mem_write(conn->client,
																					(uint32_t)(req_info->devID),
																					address, size, accessSize, flags,
																					buf);
			if (retval != CSWP_SUCCESS) {
				return cswp_set_conn_last_error(conn, retval);;
			}
		}
	}

	if (req_info->num_subreqs > 1) {
		uint32_t ops_completed = 0;
		retval = conn->api.batch_end(conn->client, &ops_completed);
		if (retval != CSWP_SUCCESS) {
			return cswp_set_conn_last_error(conn, retval);;
		} else if (ops_completed != req_info->num_subreqs) {
			LOG_DEBUG("CSWP client batch submission for %s failed, submitted %" PRIu64
								" requests, only %d acknowledged", is_read? "read": "write",
								req_info->num_subreqs, ops_completed);
			return ERROR_FAIL;
		}
	}

	return ERROR_OK;
}

/**
 * -------------------------------------------------------------------------
 * cswp_process_mem_req
 *
 * Validates the memory request, creates subreqs if needed, and submits the
 * read/write request to CSWP.
 * -------------------------------------------------------------------------
 */
static int
cswp_process_mem_req(cswp_conn_t* conn, mem_req_info* req_info, uint8_t *buf,
											bool is_read) {

	int retval = ERROR_OK;

	retval = (req_info->devID == 0) ?
						cswp_validate_dev0_mem_req(req_info->start_addr,
																												req_info->total_bytes)
						:	cswp_validate_dev1_mem_req(req_info->start_addr,
																												req_info->total_bytes);

	if (retval != ERROR_OK) {
		return retval;
	}

	/* Due to limited size of CSWP RSP buffer, one CSWP_MEM_READ/WRITE (batch or
	 * non-batch) can only read/write MEM_MAX_RW_SZ bytes at a time. Any larger
	 * request needs to be chopped into < MEM_MAX_RW_SZ size chunks.
	 */
	uint64_t count_down_bytes = req_info->total_bytes;
	uint64_t num_chunk_bytes	= 0;
	uint64_t rw_values_idx		= 0; /* Index into rw_values buffer */

	while (count_down_bytes > 0) {

		if (count_down_bytes >= MEM_MAX_RW_SZ) {
			num_chunk_bytes	= MEM_MAX_RW_SZ;
		} else {
			num_chunk_bytes	= count_down_bytes;
		}

		/* Each req chunk can further be split into upto 4 subreqs to ensure REQ
		 * size is always a multiple of access_size. Request with more than 1
		 * subreq will be submitted as a batch request.
		 */
		req_info->num_subreqs = cswp_create_mem_subreqs(req_info, rw_values_idx,
																										num_chunk_bytes);
		retval = cswp_send_mem_req(conn, req_info, is_read);

		if (retval != ERROR_OK) { return retval; }

		req_info->start_addr = req_info->start_addr	+ num_chunk_bytes;
		rw_values_idx				= rw_values_idx				 + num_chunk_bytes;
		count_down_bytes		 = count_down_bytes			- num_chunk_bytes;
	}
	/* Copy the read bytes to the output buffer if this is a read request */
	if (is_read) {
		memcpy(buf, req_info->rw_values, req_info->total_bytes);
	}

	return ERROR_OK;
}

/**
 * -------------------------------------------------------------------------
 * cswp_process_reg_req
 *
 * Validates the register read/write request and submits the request
 * to CSWP.
 * -------------------------------------------------------------------------
 */
static int
cswp_process_reg_req(cswp_conn_t* conn, uint64_t devID, uint64_t address,
											uint64_t bytes_asked, uint8_t *buf, bool is_read) {

	if (bytes_asked != 4 && bytes_asked != 8) {
		LOG_ERROR("CSWP reg read/write size of device 2 can only be 4 or 8 bytes.");
		return ERROR_FAIL;
	}

	/* All registers are accesses as multiple of 32b, hence array of size 2 */
	uint64_t registerID[2];	/* Register address for reg read/write requests */
	uint32_t registerValues[2]; /* Stored read values for reg read requests and
																	write values for reg write requests */

	registerID[0]	= address;
	registerID[1]	= address + 4; /* Discarded if 32b read/write */
	size_t	 num_32b_reg_acc = (bytes_asked == 4) ? 1 : 2;
	int	retval;

	if (is_read) {
		retval = conn->api.device_reg_read(conn->client, (uint32_t)devID,
																				num_32b_reg_acc, registerID,
																				registerValues, num_32b_reg_acc);
		if (retval != CSWP_SUCCESS) {
			return cswp_set_conn_last_error(conn, retval);
		}
		/* Split the two 32b values into byte array */
		h_u32_to_le(&buf[0], registerValues[0]);			/* First 4 bytes (low part) */
		if (num_32b_reg_acc == 2) {
			h_u32_to_le(&buf[4], registerValues[1]);	/* Next 4 bytes (high part) */
		}
	} else {
		/* Merge the bytes in 32b values */
		registerValues[0] = le_to_h_u32(&buf[0]);		 /* First 4 bytes (low part) */
		if (num_32b_reg_acc == 2) {
			registerValues[1] = le_to_h_u32(&buf[4]); /* Next 4 bytes (high part) */
		}
		retval = conn->api.device_reg_write(conn->client, (uint32_t)devID,
																				num_32b_reg_acc, registerID,
																				registerValues, num_32b_reg_acc);
		if (retval != CSWP_SUCCESS) {
			return cswp_set_conn_last_error(conn, retval);
		}
	}

	return ERROR_OK;
}

/**
 * -------------------------------------------------------------------------
 * cswp_mem_ap_read
 * -------------------------------------------------------------------------
 */
int
cswp_mem_ap_read(cswp_conn_t* conn, uint64_t devID, uint64_t address,
									uint32_t acc_bytes, uint32_t num_accesses, uint8_t* buf,
									bool incr) {
	if (!cswp_check_connection(conn)) {
		LOG_ERROR("CSWP connection is not ready.");
		return ERROR_FAIL;
	}
	if (devID >= conn->num_devices) {
		LOG_ERROR("CSWP device ID is out of range.");
		return ERROR_FAIL;
	}
	if (!buf) {
		LOG_ERROR("CSWP read buffer pointer is NULL.");
		return ERROR_FAIL;
	}

	int	retval = ERROR_OK;
	uint64_t bytes_asked = (acc_bytes * num_accesses);

	if ((conn->devices[devID].capabilities & CSWP_CAP_MEM) != 0) {
		/* Prepare the memory request info */
		mem_req_info req_info;
		req_info.devID				= (uint32_t)devID;
		req_info.start_addr		= address;
		req_info.total_bytes	= bytes_asked;
		req_info.num_subreqs	= 0;
		req_info.flags				= incr ? 0 : CSWP_MEM_NO_ADDR_INC;
		retval = cswp_process_mem_req(conn, &req_info, buf, true /* is_read*/);
		LOG_DEBUG_IO("Read %" PRIu64 "B from dev%" PRId64 " address 0x%" PRIx64
									" incr %d using MEM, result: %d.", bytes_asked, devID,
									address, incr, retval);
	} else if ((conn->devices[devID].capabilities & CSWP_CAP_REG) != 0) {
		if (incr) {
			retval = cswp_process_reg_req(conn, devID, address, bytes_asked, buf,
																		true /* is_read*/);
		} else {
			uint32_t remains = num_accesses;
			while (remains > 0) {
				retval = cswp_process_reg_req(conn, devID, address, acc_bytes, buf,
																			true /* is_read*/);
				if (retval != ERROR_OK)
					break;
				buf += acc_bytes;
				remains--;
			}
		}
		LOG_DEBUG_IO("Read %" PRIu64 "B from dev%" PRId64 " address 0x%" PRIx64
									" incr %d using REG, result: %d.", bytes_asked, devID,
									address, incr, retval);
	} else {
		LOG_ERROR("Device %s does not support memory and register accesses.",
							conn->devices[devID].name);
		return ERROR_FAIL;
	}

	if (retval != ERROR_OK) {
		if (retval == ERROR_CHECK_LAST_CSWPERR)
			LOG_DEBUG_IO("CSWP read failed at 0x%" PRIx64 ": %s", address,
								cswp_get_conn_last_error(conn));
		else
			LOG_DEBUG_IO("CSWP read failed at 0x%" PRIx64 ": %d", address, retval);
		return ERROR_FAIL;
	}

	if (acc_bytes == 4) {
		for(uint64_t i=0; i < bytes_asked; i+=acc_bytes) {
			uint32_t v = buf[i] | (buf[i+1]<<8) | (buf[i+2]<<16) | (buf[i+3]<<24);
			LOG_DEBUG_IO("\tData read: 0x%08x", v);
		}
	}

	return ERROR_OK;
}

/**
 * -------------------------------------------------------------------------
 * cswp_mem_ap_write
 * -------------------------------------------------------------------------
 */
int
cswp_mem_ap_write(cswp_conn_t* conn, uint64_t devID, uint64_t address,
									uint32_t acc_bytes, uint32_t num_accesses,
									const uint8_t* buf, bool incr) {
	if (!cswp_check_connection(conn)) {
		LOG_ERROR("CSWP connection is not ready.");
		return ERROR_FAIL;
	}
	if (devID >= conn->num_devices) {
		LOG_ERROR("CSWP device ID is out of range.");
		return ERROR_FAIL;
	}

	int retval = ERROR_OK;
	uint64_t bytes_asked = (acc_bytes * num_accesses);

	if ((conn->devices[devID].capabilities & CSWP_CAP_MEM) != 0) {
		/* Prepare the memory request info */
		mem_req_info req_info;
		req_info.devID				= (uint32_t)devID;
		req_info.start_addr		= address;
		req_info.total_bytes	= bytes_asked;
		req_info.num_subreqs	= 0;
		req_info.flags				= incr ? 0 : CSWP_MEM_NO_ADDR_INC;
		if (bytes_asked > sizeof(req_info.rw_values)) {
			LOG_ERROR("CSWP write request is too large.");
			return ERROR_FAIL;
		}
		/* Copy the write data to the input buffer */
		for (size_t i = 0; i < bytes_asked; i++)
			req_info.rw_values[i] = buf[i];
		retval = cswp_process_mem_req(conn, &req_info, (uint8_t *)buf,
																	false /* is_read*/);
		LOG_DEBUG_IO("Wrote %" PRIu64 "B to dev%" PRId64 " address 0x%" PRIx64
									" incr %d using MEM, result: %d.", bytes_asked, devID,
									address, incr, retval);
	} else if ((conn->devices[devID].capabilities & CSWP_CAP_REG) != 0) {
		if (incr) {
			retval = cswp_process_reg_req(conn, devID, address, bytes_asked,
																		(uint8_t *)buf, false /* is_read*/);
		} else {
			uint32_t remains = num_accesses;
			while (remains > 0) {
				retval = cswp_process_reg_req(conn, devID, address, acc_bytes,
																			(uint8_t *)buf,	false /* is_read*/);
				if (retval != ERROR_OK)
					break;
				buf += acc_bytes;
				remains--;
			}
		}
		LOG_DEBUG_IO("Wrote %" PRIu64 "B to dev%" PRId64 " address 0x%" PRIx64
									" incr %d using REG, result %d.", bytes_asked, devID, address,
									incr, retval);
	} else {
		LOG_ERROR("Device %s does not support memory and register accesses.",
							conn->devices[devID].name);
		return ERROR_FAIL;
	}

	if (retval != ERROR_OK) {
		if (retval == ERROR_CHECK_LAST_CSWPERR)
			LOG_DEBUG_IO("CSWP write failed at 0x%" PRIx64 ": %s", address,
								cswp_get_conn_last_error(conn));
		else
			LOG_DEBUG_IO("CSWP write failed at 0x%" PRIx64 ": %d", address, retval);
		return ERROR_FAIL;
	}

	if (acc_bytes == 4) {
		for(uint64_t i=0; i < bytes_asked; i+=acc_bytes) {
			uint32_t v = buf[i] | (buf[i+1]<<8) | (buf[i+2]<<16) | (buf[i+3]<<24);
			LOG_DEBUG_IO("\tData written: 0x%08x", v);
		}
	}

	return ERROR_OK;
}

/**
 * -------------------------------------------------------------------------
 * cswp_find_connection
 *
 * Find a CSWP connection by name.
 * -------------------------------------------------------------------------
 */
cswp_conn_t*
cswp_find_connection(const char* name) {
	cswp_conn_entry_t* entry;
	list_for_each_entry(entry, &cswp_connections, list) {
		if (strcmp(entry->name, name) == 0) {
			return entry->conn;
		}
	}
	return NULL;
}

/**
 * -------------------------------------------------------------------------
 * cswp_create_connection
 *
 * Create a new CSWP connection.
 * -------------------------------------------------------------------------
 */
static cswp_conn_t*
cswp_create_connection(const char* name) {
	/* Check if connection already exists */
	if (cswp_find_connection(name)) {
		LOG_ERROR("CSWP connection '%s' already exists.", name);
		return NULL;
	}

	/* Create new connection */
	cswp_conn_t* conn = calloc(1, sizeof(cswp_conn_t));
	if (!conn) {
		LOG_ERROR("Failed to allocate CSWP connection.");
		return NULL;
	}

	/* Add to registry */
	cswp_conn_entry_t* entry = calloc(1, sizeof(cswp_conn_entry_t));
	if (!entry) {
		LOG_ERROR("Failed to allocate CSWP connection entry.");
		free(conn);
		return NULL;
	}

	entry->name = strdup(name);
	if (!entry->name) {
		LOG_ERROR("Failed to allocate CSWP connection name.");
		free(entry);
		free(conn);
		return NULL;
	}

	entry->conn = conn;
	list_add_tail(&entry->list, &cswp_connections);

	LOG_INFO("Created CSWP connection '%s'.", name);
	return conn;
}

/**
 * -------------------------------------------------------------------------
 * cswp_close_connection
 *
 * Clean up given CSWP connection and stop the CSWP server.
 * -------------------------------------------------------------------------
 */
static int
cswp_close_connection(cswp_conn_t* conn) {
	if (!conn) {
		LOG_ERROR("Cannot close CSWP connection. CSWP connection is NULL");
		return ERROR_FAIL;
	}

	/*
	 * Stop the stream first, while the client is still loaded: that halts a
	 * capture still running on it and pushes the tail to the consumer before
	 * the ring goes away.
	 */
	cstrace_stream_stop(conn);
	cstrace_close_client(conn);

	if (cswp_is_enabled(conn)) {
		LOG_DEBUG("Disable active CSWP connection...");
		int retval = cswp_disable(conn);
		if (retval != ERROR_OK) {
			if (retval == ERROR_CHECK_LAST_CSWPERR) {
				LOG_WARNING("Unable to stop CSWP connection cleanly: %s.",
										cswp_get_conn_last_error(conn));
			} else {
				LOG_WARNING("Unable to stop CSWP connection cleanly, error %d.", retval);
			}
		}
	}

	if (conn->api.delete_client != NULL) {
		LOG_DEBUG("Cleaning CSWP client context...");
		conn->api.delete_client(conn->client); /* Delete CSWP client context */
	}
	conn->client	= NULL; /* Set CSWP client context to NULL */
	conn->enabled = false; /* Set CSWP debug interface to disabled */

	/* Free allocated strings */
	if (conn->conn_params.cfg_str) {
		free(conn->conn_params.cfg_str);
	}

	/* Close the library handle */
	if (conn->lib_handle) {
		LOG_DEBUG("Closing CSWP library handle...");
		dlclose(conn->lib_handle);
		conn->lib_handle = NULL;
	}

	LOG_DEBUG("CSWP connection %p closed.", conn);
	free(conn);
	return ERROR_OK;
}

/**
 * -------------------------------------------------------------------------
 * cswp_cleanup_all
 *
 * Clean up all CSWP connections.
 * -------------------------------------------------------------------------
 */
static int
cswp_cleanup_all(void) {
	cswp_conn_entry_t *entry, *tmp;
	int retval = ERROR_OK;
	LOG_DEBUG("Shutting down CSWP...");
	list_for_each_entry_safe(entry, tmp, &cswp_connections, list) {
		if (entry->conn) {
			LOG_INFO("Closing CSWP connection %s...", entry->name);
			retval = cswp_close_connection(entry->conn);
			if (retval != ERROR_OK) {
				LOG_ERROR("Error [%d] in closing CSWP connection '%s'.", retval,
									entry->name);
				return retval;
			}
		}
		free(entry->name);
		list_del(&entry->list);
		free(entry);
	}
	if (cswp_library_path != NULL)
		free(cswp_library_path);
	if (cstrace_library_path != NULL)
		free(cstrace_library_path);
	LOG_DEBUG("Shutting down CSWP: done.");
	return ERROR_OK;
}

/**
 * -------------------------------------------------------------------------
 * handle_cswp_client_lib_command
 *
 * Select the CSWP client library to use. It does not load it and must be
 * called before CSWP new which will load it.
 * -------------------------------------------------------------------------
 */
COMMAND_HANDLER(handle_cswp_client_lib_command) {
	if (CMD_ARGC > 1) {
		LOG_ERROR("Invalid argument to the cswp client_lib command, expect a"
								" single path");
		return ERROR_COMMAND_SYNTAX_ERROR;
	} else if (CMD_ARGC == 0) {
		if (cswp_library_path == NULL)
			command_print(CMD, "No client library set.");
		else
			command_print(CMD, "%s", cswp_library_path);
		return ERROR_OK;
	}
	if (cswp_library_path != NULL)
		free (cswp_library_path);
	cswp_library_path = strdup (CMD_ARGV[0]);
	return ERROR_OK;
}

/**
 * -------------------------------------------------------------------------
 * handle_cswp_new_command
 *
 * Enable CSWP for given connection. This loads the CSWP client library,
 * starts the CSWP server, and gets device information and capabilities.
 * -------------------------------------------------------------------------
 */
COMMAND_HANDLER(handle_cswp_new_command) {
	int retval;

	if (CMD_ARGC < 3) {
		LOG_ERROR("Usage: cswp new <conn_name> {-usb <vid:pid:sid:iid> | -tcp <host:port>}");
		return ERROR_COMMAND_SYNTAX_ERROR;
	}
	if (cswp_library_path == NULL) {
		LOG_ERROR("The path to the client library must be set first with 'cswp client_lib <path>'");
		return ERROR_COMMAND_SYNTAX_ERROR;
	}

	const char *name = CMD_ARGV[0];
	cswp_conn_t* conn = cswp_create_connection(name);
	if (!conn) {
		LOG_ERROR("Failed to create CSWP connection.");
		return ERROR_FAIL;
	}

	/* Parse remaining arguments */
	for (int i = 1; i < (int)CMD_ARGC; i++) {
		if (strcmp(CMD_ARGV[i], "-usb") == 0) {
			if (i + 1 >= (int)CMD_ARGC) {
				command_print(CMD, "Missing connection string after -usb.");
				return ERROR_COMMAND_SYNTAX_ERROR;
			}
			conn->conn_params.type = "usb";
			conn->conn_params.cfg_str = strdup(CMD_ARGV[i + 1]);
			if (!conn->conn_params.cfg_str) {
				command_print(CMD, "Failed to allocate memory for USB connection"
														" string");
				return ERROR_FAIL;
			}
			i++; /* Skip next argument */
		} else if (strcmp(CMD_ARGV[i], "-tcp") == 0) {
			if (i + 1 >= (int)CMD_ARGC) {
				command_print(CMD, "Missing connection string after -tcp.");
				return ERROR_COMMAND_SYNTAX_ERROR;
			}
			conn->conn_params.type = "tcp";
			conn->conn_params.cfg_str = strdup(CMD_ARGV[i + 1]);
			if (!conn->conn_params.cfg_str) {
				command_print(CMD, "Failed to allocate memory for TCP connection"
														" string.");
				return ERROR_FAIL;
			}
			i++; /* Skip next argument */
		}
	}

	/* Require explicit connection type */
	if ((!conn->conn_params.type) ||
			((strcmp(conn->conn_params.type, "tcp") != 0)
					&& (strcmp(conn->conn_params.type, "usb") != 0))) {
		command_print(CMD, "Missing connection type: specify either -usb"
												" <vid:pid:sid:iid> or -tcp <host:port>.");
		return ERROR_COMMAND_SYNTAX_ERROR;
	}

	/* Load CSWP client library */
	retval = cswp_load_client_lib(conn, cswp_library_path);
	if (retval != ERROR_OK) {
		command_print(CMD, "Failed to load CSWP client library.");
		return retval;
	}

	/* Create CSWP client context */
	conn->client = conn->api.create_client(conn->conn_params.type,
																					conn->conn_params.cfg_str);
	if (!conn->client) {
		LOG_ERROR("Failed to create CSWP client context");
		return ERROR_FAIL;
	}

	return ERROR_OK;
}

/**
 * -------------------------------------------------------------------------
 * handle_cswp_disable_command
 *
 * Disable CSWP for given connection.
 * -------------------------------------------------------------------------
 */
COMMAND_HANDLER(handle_cswp_disable_command) {

	if (CMD_ARGC != 1) {
		command_print(CMD, "usage: cswp disable <conn_name>");
		return ERROR_COMMAND_SYNTAX_ERROR;
	}

	const char *name = CMD_ARGV[0];
	cswp_conn_t* conn = cswp_find_connection(name);
	if (!conn) {
		command_print(CMD, "CSWP connection not found.");
		return ERROR_FAIL;
	}

	int retval = cswp_disable(conn);
	if (retval != ERROR_OK) {
		command_print(CMD, "Failed to disable CSWP.");
		return retval;
	}
	command_print(CMD, "CSWP Status: DISABLED");
	return ERROR_OK;
}

/**
 * -------------------------------------------------------------------------
 * handle_cswp_status_command
 *
 * Show the status of CSWP.
 * -------------------------------------------------------------------------
 */
COMMAND_HANDLER(handle_cswp_status_command) {

	if (CMD_ARGC != 1) {
		command_print(CMD, "usage: cswp status <conn_name>");
		return ERROR_COMMAND_SYNTAX_ERROR;
	}

	const char *name = CMD_ARGV[0];
	cswp_conn_t* conn = cswp_find_connection(name);
	if (!conn) {
		command_print(CMD, "CSWP connection not found.");
		return ERROR_FAIL;
	}

	if (cswp_is_enabled(conn)) {
		command_print(CMD, "CSWP Status: ENABLED");
		if (conn->reconnect)
			command_print(CMD, "	CONNECTION MUST BE RE-ESTABLISHED (COMM ERROR)");
		command_print(CMD, "	Connection: %s %s",
									conn->conn_params.type ? conn->conn_params.type : "unknown",
									conn->conn_params.cfg_str ? conn->conn_params.cfg_str
																							: "unknown");
		command_print(CMD, "	Library: %s",
									conn->lib_handle ? "loaded" : "unloaded");
		command_print(CMD, "	Client: %s",
									conn->client ? "initialized" : "not initialized");
	} else {
		command_print(CMD, "CSWP Status: DISABLED");
	}

	return ERROR_OK;
}

COMMAND_HANDLER(handle_cswp_cstrace_lib_command)
{
	if (CMD_ARGC > 1) {
		command_print(CMD, "error: usage: cswp cstrace_lib [<path>]");
		return ERROR_OK;
	}
	if (CMD_ARGC == 0) {
		command_print(CMD, "%s", cstrace_library_path ?
			      cstrace_library_path : "No streaming trace library set.");
		return ERROR_OK;
	}
	cswp_conn_t *conn = cstrace_find_transport();
	if (conn && conn->cstrace.client) {
		command_print(CMD, "error: stop streaming trace before changing its library");
		return ERROR_OK;
	}

	free(cstrace_library_path);
	cstrace_library_path = strdup(CMD_ARGV[0]);
	if (!cstrace_library_path)
		return ERROR_FAIL;
	command_print(CMD, "cstrace library: %s", cstrace_library_path);
	return ERROR_OK;
}

/*
 * Resolve the connection that owns streaming trace and make sure its client is
 * loaded.  Prints the reason and returns NULL when that is not possible.
 */
static cswp_conn_t *
cstrace_command_conn(struct command_invocation *cmd)
{
	cswp_conn_t *conn = cstrace_find_transport();

	if (!conn) {
		command_print(cmd,
			      "error: create a USB CSWP connection before using streaming trace");
		return NULL;
	}
	if (cstrace_load_client(conn) != ERROR_OK) {
		command_print(cmd, "error: cannot initialize streaming trace");
		return NULL;
	}
	return conn;
}

COMMAND_HANDLER(handle_cswp_cstrace_server_command)
{
	if (CMD_ARGC != 1) {
		command_print(CMD, "error: usage: cswp cstrace server <port>|off");
		return ERROR_OK;
	}

	cswp_conn_t *conn = cstrace_find_transport();
	if (!conn) {
		command_print(CMD,
			      "error: create a USB CSWP connection before using streaming trace");
		return ERROR_OK;
	}

	if (strcmp(CMD_ARGV[0], "off") == 0) {
		cstrace_stream_stop(conn);
		command_print(CMD, "cstrace server stopped");
		return ERROR_OK;
	}

	if (cstrace_stream_start(conn, CMD_ARGV[0]) != ERROR_OK) {
		command_print(CMD, "error: cannot start the trace server");
		return ERROR_OK;
	}
	command_print(CMD, "cstrace server listening on port %s",
		      conn->cstrace.stream->port);
	return ERROR_OK;
}

COMMAND_HANDLER(handle_cswp_cstrace_start_command)
{
	int sink;
	const bool stream_requested = CMD_ARGC == 2 &&
				      strcmp(CMD_ARGV[1], "-stream") == 0;

	if ((CMD_ARGC != 1 && CMD_ARGC != 2) ||
			cstrace_parse_sink(CMD_ARGV[0], &sink) != ERROR_OK) {
		command_print(CMD,
			      "error: usage: cswp cstrace start <sink_id> [-stream|<output_file>]");
		return ERROR_OK;
	}

	cswp_conn_t *conn = cstrace_command_conn(CMD);
	if (!conn)
		return ERROR_OK;
	cstrace_stream_t *stream = conn->cstrace.stream;

	if (stream_requested) {
		if (!stream) {
			command_print(CMD,
				      "error: start the trace server with 'cswp cstrace server <port>' first");
			return ERROR_OK;
		}
		if (!stream->consumer) {
			command_print(CMD,
				      "error: no trace consumer is connected on port %s",
				      stream->port);
			return ERROR_OK;
		}
		if (conn->cstrace.api.set_sink(conn->cstrace.client,
					       cstrace_stream_write, stream) != 0)
			return cstrace_command_error(CMD, conn, "cannot set trace output");
	} else if (CMD_ARGC == 2 &&
			conn->cstrace.api.set_output(conn->cstrace.client, CMD_ARGV[1]) != 0) {
		return cstrace_command_error(CMD, conn, "cannot set trace output");
	}

	if (conn->cstrace.api.start(conn->cstrace.client, sink) != 0)
		return cstrace_command_error(CMD, conn, "cannot start trace sink");
	command_print(CMD, "cstrace sink %d started", sink);
	return ERROR_OK;
}

COMMAND_HANDLER(handle_cswp_cstrace_stop_command)
{
	int sink;
	if (CMD_ARGC != 1 || cstrace_parse_sink(CMD_ARGV[0], &sink) != ERROR_OK) {
		command_print(CMD, "error: usage: cswp cstrace stop <sink_id>");
		return ERROR_OK;
	}

	cswp_conn_t *conn = cstrace_command_conn(CMD);
	if (!conn)
		return ERROR_OK;

	cstrace_flush_capture(conn, sink);
	if (conn->cstrace.api.stop(conn->cstrace.client, sink) != 0)
		return cstrace_command_error(CMD, conn, "cannot stop trace sink");

	/*
	 * The capture thread has finished, so whatever it left in the ring is
	 * the tail of the capture.  Push it out now rather than waiting for the
	 * next drain tick, so the consumer has everything by the time this
	 * command returns.
	 */
	cstrace_stream_drain_all(conn->cstrace.stream);

	command_print(CMD, "cstrace sink %d stopped (%s)", sink,
		      "capture output closed");
	return ERROR_OK;
}

COMMAND_HANDLER(handle_cswp_cstrace_status_command)
{
	int requested_sink;
	if (CMD_ARGC != 1 ||
			cstrace_parse_sink(CMD_ARGV[0], &requested_sink) != ERROR_OK) {
		command_print(CMD, "error: usage: cswp cstrace status <sink_id>");
		return ERROR_OK;
	}

	cswp_conn_t *conn = cstrace_command_conn(CMD);
	if (!conn)
		return ERROR_OK;

	int sink;
	int attached;
	int running;
	uint64_t bytes;
	char output_path[CSTRACE_PATH_MAX];
	if (conn->cstrace.api.get_status(conn->cstrace.client, &sink, &attached,
					 &running, &bytes, output_path,
					 sizeof(output_path)) != 0)
		return cstrace_command_error(CMD, conn,
					     "cannot read streaming trace status");

	command_print(CMD,
		      "cstrace sink %d: %s, %s, bytes=%" PRIu64 ", output=%s",
		      requested_sink,
		      attached && sink == requested_sink ? "attached" : "detached",
		      running && sink == requested_sink ? "running" : "stopped",
		      bytes, output_path);

	const cstrace_stream_t *stream = conn->cstrace.stream;
	command_print(CMD, "cstrace server: %s, consumer=%s, forwarded=%" PRIu64,
		      stream ? stream->port : "off",
		      stream && stream->consumer ? "connected" : "none",
		      stream ? stream->forwarded : 0);
	return ERROR_OK;
}

static const struct command_registration cswp_cstrace_subcommands[] = {
	{
		.name = "server",
		.handler = handle_cswp_cstrace_server_command,
		.mode = COMMAND_ANY,
		.help = "Listen for a trace consumer on <port>, or 'off' to stop "
			"listening. A capture started with -stream is forwarded to "
			"the connected consumer",
		.usage = "<port>|off",
	},
	{
		.name = "start",
		.handler = handle_cswp_cstrace_start_command,
		.mode = COMMAND_ANY,
		.help = "Start streaming trace capture (connects and attaches the sink). "
			"The destination is a local file, or -stream to forward the "
			"capture to the consumer connected to the trace server",
		.usage = "<sink_id> [-stream|<output_file>]",
	},
	{
		.name = "stop",
		.handler = handle_cswp_cstrace_stop_command,
		.mode = COMMAND_ANY,
		.help = "Flush, stop, and detach a streaming trace sink",
		.usage = "<sink_id>",
	},
	{
		.name = "status",
		.handler = handle_cswp_cstrace_status_command,
		.mode = COMMAND_ANY,
		.help = "Show streaming trace capture status",
		.usage = "<sink_id>",
	},
	COMMAND_REGISTRATION_DONE
};

static const struct command_registration cswp_subcommands[] = {
	{
		.name = "new",
		.handler = handle_cswp_new_command,
		.mode = COMMAND_CONFIG,
		.help = "Enable CSWP with specified library and connection type",
		.usage = "<conn_name> {-tcp <host:port> |"
							" -usb <vid:pid:sid:iid>}",
	},
	{
		.name		= "disable",
		.handler = handle_cswp_disable_command,
		.mode		= COMMAND_ANY,
		.help		= "Disable CSWP",
		.usage	 = "<conn_name>",
	},
	{
		.name		= "status",
		.handler = handle_cswp_status_command,
		.mode		= COMMAND_ANY,
		.help		= "Show CSWP status",
		.usage	 = "<conn_name>",
	},
	{
		.name		= "client_lib",
		.handler = handle_cswp_client_lib_command,
		.mode		= COMMAND_CONFIG,
		.help		= "Display or set the path to the CSWP client library",
		.usage	 = "[ <path> ]",
	},
	{
		.name = "cstrace_lib",
		.handler = handle_cswp_cstrace_lib_command,
		.mode = COMMAND_ANY,
		.help = "Display or set the path to libcstrace_client",
		.usage = "[<path>]",
	},
	{
		.name = "cstrace",
		.mode = COMMAND_ANY,
		.help = "CoreSight streaming trace commands",
		.usage = "",
		.chain = cswp_cstrace_subcommands,
	},
	COMMAND_REGISTRATION_DONE
};

static const struct command_registration cswp_commands[] = {
	{
		.name = "cswp",
		.mode = COMMAND_ANY,
		.help = "CoreSight Wire Protocol commands",
		.usage = "",
		.chain = cswp_subcommands,
	},
	COMMAND_REGISTRATION_DONE
};

/**
 * -------------------------------------------------------------------------
 * cswp_conn_name
 *
 * Return the CSWP connection name
 * -------------------------------------------------------------------------
 */
const char *cswp_conn_name(struct cswp_conn* conn) {
	cswp_conn_entry_t* entry;
	list_for_each_entry(entry, &cswp_connections, list) {
		if (entry->conn == conn) {
			return (const char *)entry->name;
		}
	}
	return "not found";
}

/**
 * -------------------------------------------------------------------------
 * transport code for CSWP, this code isn't really used but OpenOCD expects
 * a transport
 * -------------------------------------------------------------------------
 */
static int cswp_select(struct command_context *ctx)
{
	return register_commands(ctx, NULL, cswp_commands);
}

static int cswp_init(struct command_context *cmd_ctx)
{
	cswp_conn_entry_t *entry;

	list_for_each_entry(entry, &cswp_connections, list) {
		int retval = ERROR_OK;
		cswp_conn_t *conn = entry->conn;

		/* Enable CSWP and open all devices */
		retval = cswp_enable(conn);
		if (retval != ERROR_OK) {
			LOG_ERROR("Failed to enable CSWP connection %s.", entry->name);
			return retval;
		}
		LOG_INFO("CSWP connection %s using %s %s successfully enabled",
									entry->name,
									conn->conn_params.type ? conn->conn_params.type : "unknown",
									conn->conn_params.cfg_str ? conn->conn_params.cfg_str
																							: "unknown");

		/* Print device information and capabilities */
		LOG_DEBUG("\tDevice information and capabilities:");
		for (size_t i = 0; i < conn->num_devices; ++i) {
			LOG_DEBUG("\tDevice: %zu", i);
			LOG_DEBUG("\t\tType: %s, Name: %s, Info: %s", conn->devices[i].type,
										conn->devices[i].name, conn->devices[i].info);
			LOG_DEBUG("\t\tCapabilities:");
			if ((conn->devices[i].capabilities & CSWP_CAP_REG) == CSWP_CAP_REG)
				LOG_DEBUG("\t\t\tCSWP_CAP_REG (MaxNumRegs: %u)",
											conn->devices[i].capabilities_data);
			if ((conn->devices[i].capabilities & CSWP_CAP_MEM) == CSWP_CAP_MEM)
				LOG_DEBUG("\t\t\tCSWP_CAP_MEM");
			if ((conn->devices[i].capabilities & CSWP_CAP_MEM_POLL) == CSWP_CAP_MEM_POLL)
				LOG_DEBUG("\t\t\tCSWP_CAP_MEM_POLL");
		}
	}
	return ERROR_OK;
}

static struct transport cswp_transport = {
	.name = "cswp",
	.select = cswp_select,
	.init = cswp_init,
	.terminate = cswp_cleanup_all,
};

static void cswp_constructor(void) __attribute__((constructor));
static void cswp_constructor(void)
{
	transport_register(&cswp_transport);
}

/**
 * -------------------------------------------------------------------------
 * transport_is_cswp
 *
 * Return true if CSWP is the active transport
 * -------------------------------------------------------------------------
 */
bool transport_is_cswp(void)
{
	return get_current_transport() == &cswp_transport;
}
