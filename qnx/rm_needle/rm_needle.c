/*
 * rm_needle - the /dev/needle resource manager.
 *
 * Writing to /dev/needle moves the pin. rm_needle turns each command into a
 * line for the rig and sends it over a TCP connection out to the bridge on the
 * Mac (10.0.2.2:5602 by default). Commands, one per line:
 *
 *   SPEED <n>   advance at n percent of the servo's top speed, 0..100 (0 = halt)
 *   STOP        halt, and latch: SPEED is refused until RESUME
 *   RESUME      clear the latch (the pin stays halted until the next SPEED)
 *   HB          "I am alive" with no change
 *   HOME        raise the needle to its start position (only while stopped;
 *               the latch stays on)
 *
 * The safety mechanisms live here; the decisions do not. The guard decides
 * when to stop. rm_needle makes sure that:
 *
 *   - only one process at a time may open /dev/needle for writing (EBUSY);
 *     that process is the guard. The security policy keeps the AI from
 *     opening it at all.
 *   - STOP latches until RESUME.
 *   - when the writer closes /dev/needle, or dies, the pin is stopped and latched.
 *   - heartbeats go to the rig every 20 ms only while the writer has sent a
 *     command in the last 100 ms. If the writer hangs, the heartbeats stop and
 *     the rig's own cut-out halts the servo 150 ms after the last line.
 *   - each heartbeat restates the command (STOP while latched, SPEED <n> while
 *     running), and every line carries a check the rig verifies, so a line the
 *     serial link garbles is dropped by the rig and put right 20 ms later.
 *
 * Reading /dev/needle gives one line of status text; devctl(DCMD_NEEDLE_STATUS)
 * gives the same as a struct.
 *
 * Usage: rm_needle [-h host] [-p port] [-n name] [-P priority] [-v]
 */
#include <errno.h>
#include <inttypes.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

struct needle_ocb;
#define IOFUNC_OCB_T struct needle_ocb
#include <sys/iofunc.h>
#include <sys/dispatch.h>
#include <sys/neutrino.h>
#include <sys/trace.h>

#include "puncture_dev.h"
#include "link.h"

struct needle_ocb {
    iofunc_ocb_t hdr;
};

static struct {
    pthread_mutex_t lock;
    int      fd;              /* socket to the bridge, -1 when down */
    uint32_t seq;             /* command counter sent to the rig */
    int      latched;
    int      speed;
    int      has_writer;
    uint64_t last_write_ns;
    uint64_t commands_sent;
    int      heartbeating;
    uint32_t reconnects;
} g = { .lock = PTHREAD_MUTEX_INITIALIZER, .fd = -1, .latched = 1 };

static const char *opt_host = PUNCTURE_BRIDGE_HOST;
static int opt_port = PUNCTURE_NEEDLE_PORT;
static const char *opt_name = "/dev/needle";
static int opt_prio = 40;
static int opt_verbose = 0;

/* Send one command line to the rig. Call with g.lock held. Returns 0 or -1. */
static int send_locked(const char *cmd, int arg)
{
    if (g.fd == -1) {
        return -1;
    }
    char line[64];
    int n = snprintf(line, sizeof(line), "N %" PRIu32 " %s %d", g.seq, cmd, arg);
    n += snprintf(line + n, sizeof(line) - (size_t)n, " *%04X\n", puncture_fletcher16(line, (size_t)n));
    if (send(g.fd, line, (size_t)n, 0) != n) {
        fprintf(stderr, "rm_needle: send failed (%s); link down\n", strerror(errno));
        shutdown(g.fd, SHUT_RDWR);   /* the link thread sees this, closes and reconnects */
        return -1;
    }
    g.seq++;
    g.commands_sent++;
    if (opt_verbose && strcmp(cmd, "HB") != 0) {
        fprintf(stderr, "rm_needle: -> %s %d\n", cmd, arg);
    }
    return 0;
}

/* ---------- link thread: keeps the connection to the bridge ---------- */

static void *link_thread(void *arg)
{
    (void)arg;
    int rc = link_set_fifo(opt_prio);
    if (rc != 0) {
        fprintf(stderr, "rm_needle: priority %d not set: %s\n", opt_prio, strerror(rc));
    }
    for (;;) {
        int fd = link_connect(opt_host, opt_port);
        if (fd == -1) {
            if (opt_verbose) {
                fprintf(stderr, "rm_needle: connect %s:%d: %s\n", opt_host, opt_port, strerror(errno));
            }
            usleep(500 * 1000);
            continue;
        }
        pthread_mutex_lock(&g.lock);
        g.fd = fd;
        g.reconnects++;
        if (g.latched) {
            send_locked("STOP", 0);   /* tell a freshly connected rig where we stand */
        }
        pthread_mutex_unlock(&g.lock);
        fprintf(stderr, "rm_needle: linked to %s:%d\n", opt_host, opt_port);

        /* The rig sends nothing on this connection; recv returns when it closes. */
        char sink[256];
        while (recv(fd, sink, sizeof(sink), 0) > 0) {
        }

        pthread_mutex_lock(&g.lock);
        g.fd = -1;
        g.heartbeating = 0;
        pthread_mutex_unlock(&g.lock);
        close(fd);
        fprintf(stderr, "rm_needle: link to %s:%d lost\n", opt_host, opt_port);
        usleep(200 * 1000);
    }
    return NULL;
}

/* ---------- heartbeat thread: every PUNCTURE_HEARTBEAT_MS, only while the writer is alive ---------- */

static void *heartbeat_thread(void *arg)
{
    (void)arg;
    int rc = link_set_fifo(opt_prio);
    if (rc != 0) {
        fprintf(stderr, "rm_needle: heartbeat priority %d not set: %s\n", opt_prio, strerror(rc));
    }
    struct timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);
    for (;;) {
        next.tv_nsec += PUNCTURE_HEARTBEAT_MS * 1000000L;
        while (next.tv_nsec >= 1000000000L) {
            next.tv_nsec -= 1000000000L;
            next.tv_sec++;
        }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);

        uint64_t now = link_now_ns();
        pthread_mutex_lock(&g.lock);
        int alive = g.has_writer &&
                    (now - g.last_write_ns) < (uint64_t)PUNCTURE_WRITER_SILENT_MS * 1000000ULL;
        if (alive && g.fd != -1) {
            /* The heartbeat restates the command, so a line lost on the way is put right
             * here. Never RESUME: a rig that halted itself waits for QNX to decide. */
            int rc = g.latched ? send_locked("STOP", 0) : send_locked("SPEED", g.speed);
            g.heartbeating = (rc == 0);
        } else {
            if (g.heartbeating) {
                fprintf(stderr, "rm_needle: writer silent or link down; heartbeats stopped\n");
                trace_logf(PUNCTURE_TRACE_NEEDLE, "rm_needle: writer silent or link down; heartbeats stopped");
            }
            g.heartbeating = 0;
        }
        pthread_mutex_unlock(&g.lock);
    }
    return NULL;
}

/* ---------- resource manager handlers ---------- */

static IOFUNC_OCB_T *needle_ocb_calloc(resmgr_context_t *ctp, IOFUNC_ATTR_T *attr)
{
    (void)ctp;
    (void)attr;
    return calloc(1, sizeof(struct needle_ocb));
}

static void needle_ocb_free(IOFUNC_OCB_T *ocb)
{
    if (ocb->hdr.ioflag & _IO_FLAG_WR) {
        /* The writer has closed /dev/needle, or died: stop and latch. */
        pthread_mutex_lock(&g.lock);
        g.has_writer = 0;
        g.latched = 1;
        g.speed = 0;
        send_locked("STOP", 0);
        pthread_mutex_unlock(&g.lock);
        fprintf(stderr, "rm_needle: writer closed; pin stopped and latched\n");
        trace_logf(PUNCTURE_TRACE_NEEDLE, "rm_needle: writer closed; pin stopped and latched");
    }
    free(ocb);
}

static int needle_open(resmgr_context_t *ctp, io_open_t *msg, RESMGR_HANDLE_T *handle, void *extra)
{
    int wants_write = (msg->connect.ioflag & _IO_FLAG_WR) != 0;
    if (wants_write) {
        pthread_mutex_lock(&g.lock);
        if (g.has_writer) {
            pthread_mutex_unlock(&g.lock);
            return EBUSY;
        }
        g.has_writer = 1;
        g.last_write_ns = link_now_ns();
        pthread_mutex_unlock(&g.lock);
    }
    int status = iofunc_open_default(ctp, msg, handle, extra);
    if (status != EOK && wants_write) {
        pthread_mutex_lock(&g.lock);
        g.has_writer = 0;
        pthread_mutex_unlock(&g.lock);
    }
    return status;
}

/* Apply one command line. Call with g.lock held. Returns EOK or an errno value. */
static int apply_locked(char *line)
{
    char word[16];
    int arg = 0;
    int fields = sscanf(line, "%15s %d", word, &arg);
    if (fields < 1) {
        return EOK;   /* blank line */
    }
    if (strcasecmp(word, "SPEED") == 0 && fields == 2) {
        if (arg < 0 || arg > 100) {
            return EINVAL;
        }
        if (g.latched) {
            return EPERM;
        }
        if (g.fd == -1) {
            return ENOTCONN;
        }
        g.last_write_ns = link_now_ns();
        if (arg != g.speed) {
            if (send_locked("SPEED", arg) != 0) {
                return ENOTCONN;
            }
            g.speed = arg;
        }
        return EOK;
    }
    if (strcasecmp(word, "STOP") == 0) {
        g.last_write_ns = link_now_ns();
        g.latched = 1;
        g.speed = 0;
        send_locked("STOP", 0);   /* latched even if the link is down */
        return EOK;
    }
    if (strcasecmp(word, "RESUME") == 0) {
        g.last_write_ns = link_now_ns();
        g.latched = 0;
        send_locked("RESUME", 0);
        return EOK;
    }
    if (strcasecmp(word, "HOME") == 0) {
        g.last_write_ns = link_now_ns();
        if (!g.latched) {
            return EPERM;   /* stop first: HOME only moves a stopped needle */
        }
        if (send_locked("HOME", 0) != 0) {
            return ENOTCONN;
        }
        return EOK;
    }
    if (strcasecmp(word, "HB") == 0) {
        g.last_write_ns = link_now_ns();
        return EOK;
    }
    return EINVAL;
}

static int needle_write(resmgr_context_t *ctp, io_write_t *msg, RESMGR_OCB_T *ocb)
{
    int status = iofunc_write_verify(ctp, msg, &ocb->hdr, NULL);
    if (status != EOK) {
        return status;
    }
    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE) {
        return ENOSYS;
    }
    size_t nbytes = (size_t)_IO_WRITE_GET_NBYTES(msg);
    char buf[256];
    if (nbytes >= sizeof(buf)) {
        return E2BIG;
    }
    if (resmgr_msgget(ctp, buf, nbytes, sizeof(msg->i)) != (ssize_t)nbytes) {
        return EIO;
    }
    buf[nbytes] = '\0';

    int result = EOK;
    pthread_mutex_lock(&g.lock);
    char *save = NULL;
    for (char *line = strtok_r(buf, "\n", &save); line != NULL; line = strtok_r(NULL, "\n", &save)) {
        int rc = apply_locked(line);
        if (rc != EOK && result == EOK) {
            result = rc;
        }
    }
    pthread_mutex_unlock(&g.lock);
    if (result != EOK) {
        return result;
    }
    _IO_SET_WRITE_NBYTES(ctp, nbytes);
    ocb->hdr.attr->flags |= IOFUNC_ATTR_MTIME | IOFUNC_ATTR_CTIME;
    return _RESMGR_NPARTS(0);
}

static void fill_status(needle_status_t *st)
{
    uint64_t now = link_now_ns();
    memset(st, 0, sizeof(*st));
    pthread_mutex_lock(&g.lock);
    st->connected = (g.fd != -1);
    st->latched = (uint32_t)g.latched;
    st->speed = g.speed;
    st->has_writer = (uint32_t)g.has_writer;
    st->commands_sent = g.commands_sent;
    st->writer_age_ns = g.has_writer ? now - g.last_write_ns : 0;
    st->heartbeating = (uint32_t)g.heartbeating;
    st->reconnects = g.reconnects;
    pthread_mutex_unlock(&g.lock);
}

static int needle_read(resmgr_context_t *ctp, io_read_t *msg, RESMGR_OCB_T *ocb)
{
    int status = iofunc_read_verify(ctp, msg, &ocb->hdr, NULL);
    if (status != EOK) {
        return status;
    }
    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE) {
        return ENOSYS;
    }
    static char out[256];
    size_t len = 0;
    if (ocb->hdr.offset == 0) {
        needle_status_t st;
        fill_status(&st);
        int n = snprintf(out, sizeof(out),
                         "connected=%" PRIu32 " latched=%" PRIu32 " speed=%" PRId32 " writer=%" PRIu32
                         " heartbeating=%" PRIu32 " sent=%" PRIu64 " writer_age_ms=%" PRIu64 "\n",
                         st.connected, st.latched, st.speed, st.has_writer, st.heartbeating,
                         st.commands_sent, st.writer_age_ns / 1000000u);
        len = (n > 0) ? (size_t)n : 0;
        size_t want = (size_t)_IO_READ_GET_NBYTES(msg);
        if (len > want) {
            len = want;
        }
        ocb->hdr.offset += len;
    }
    _IO_SET_READ_NBYTES(ctp, len);
    if (len > 0) {
        SETIOV(ctp->iov, out, len);
        return _RESMGR_NPARTS(1);
    }
    return _RESMGR_NPARTS(0);
}

static int needle_devctl(resmgr_context_t *ctp, io_devctl_t *msg, RESMGR_OCB_T *ocb)
{
    int status = iofunc_devctl_default(ctp, msg, &ocb->hdr);
    if (status != _RESMGR_DEFAULT) {
        return status;
    }
    if (msg->i.dcmd != DCMD_NEEDLE_STATUS) {
        return ENOSYS;
    }
    needle_status_t st;
    fill_status(&st);
    memcpy(_DEVCTL_DATA(msg->i), &st, sizeof(st));
    memset(&msg->o, 0, sizeof(msg->o));
    msg->o.ret_val = EOK;
    msg->o.nbytes = sizeof(st);
    return _RESMGR_PTR(ctp, &msg->o, sizeof(msg->o) + sizeof(st));
}

/* ---------- main ---------- */

static void usage(void)
{
    fprintf(stderr, "usage: rm_needle [-h host] [-p port] [-n name] [-P priority] [-v]\n");
}

int main(int argc, char *argv[])
{
    int c;
    while ((c = getopt(argc, argv, "h:p:n:P:v")) != -1) {
        switch (c) {
        case 'h': opt_host = optarg; break;
        case 'p': opt_port = atoi(optarg); break;
        case 'n': opt_name = optarg; break;
        case 'P': opt_prio = atoi(optarg); break;
        case 'v': opt_verbose = 1; break;
        default: usage(); return EXIT_FAILURE;
        }
    }
    signal(SIGPIPE, SIG_IGN);   /* a closed link must not kill the process */

    dispatch_t *dpp = dispatch_create();
    if (dpp == NULL) {
        perror("rm_needle: dispatch_create");
        return EXIT_FAILURE;
    }

    static resmgr_connect_funcs_t connect_funcs;
    static resmgr_io_funcs_t io_funcs;
    static iofunc_attr_t attr;
    static iofunc_funcs_t ocb_funcs = { _IOFUNC_NFUNCS, needle_ocb_calloc, needle_ocb_free, NULL, NULL, NULL };
    static iofunc_mount_t mount = { .funcs = &ocb_funcs };

    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &connect_funcs, _RESMGR_IO_NFUNCS, &io_funcs);
    connect_funcs.open = needle_open;
    io_funcs.read = needle_read;
    io_funcs.write = needle_write;
    io_funcs.devctl = needle_devctl;
    iofunc_attr_init(&attr, S_IFCHR | 0660, NULL, NULL);
    attr.mount = &mount;

    resmgr_attr_t rattr;
    memset(&rattr, 0, sizeof(rattr));
    rattr.nparts_max = 1;
    rattr.msg_max_size = 2048;

    if (resmgr_attach(dpp, &rattr, opt_name, _FTYPE_ANY, 0, &connect_funcs, &io_funcs, &attr) == -1) {
        perror("rm_needle: resmgr_attach");
        return EXIT_FAILURE;
    }

    pthread_t link_tid, hb_tid;
    int rc = pthread_create(&link_tid, NULL, link_thread, NULL);
    if (rc == 0) {
        rc = pthread_create(&hb_tid, NULL, heartbeat_thread, NULL);
    }
    if (rc != 0) {
        fprintf(stderr, "rm_needle: pthread_create: %s\n", strerror(rc));
        return EXIT_FAILURE;
    }

    fprintf(stderr, "rm_needle: serving %s, bridge %s:%d (latched until RESUME)\n", opt_name, opt_host, opt_port);
    dispatch_context_t *ctp = dispatch_context_alloc(dpp);
    for (;;) {
        ctp = dispatch_block(ctp);
        if (ctp == NULL) {
            perror("rm_needle: dispatch_block");
            return EXIT_FAILURE;
        }
        dispatch_handler(ctp);
    }
}
