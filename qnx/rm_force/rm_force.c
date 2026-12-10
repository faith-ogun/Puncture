/*
 * rm_force - the /dev/force resource manager.
 *
 * A resource manager is an ordinary QNX process that registers a name in the
 * path space (here /dev/force) and answers the open, read, write and devctl
 * messages that clients send when they use that name like a file.
 *
 * rm_force keeps the newest force samples from the rig. A link thread opens a
 * TCP connection out to the bridge on the Mac (10.0.2.2:5601 by default),
 * parses one sample per line and stores it in a ring buffer with the QNX
 * monotonic time it arrived. Clients then:
 *
 *   devctl(fd, DCMD_FORCE_LATEST, ...)  newest sample and its age (the guard)
 *   devctl(fd, DCMD_FORCE_SINCE, ...)   every sample from a given index on (the guard)
 *   devctl(fd, DCMD_FORCE_STATUS, ...)  link counters
 *   read(fd, ...)                       text lines "seq rig_ms force piezo age_us",
 *                                       from about one second back, then each new
 *                                       sample once; 0 (end of file) when caught up,
 *                                       so `cat /dev/force` prints and returns.
 *
 * rm_force makes no decisions about the needle. It reports what the rig sent,
 * and how old it is, so that the guard can treat stale data as a fault.
 *
 * Usage: rm_force [-h host] [-p port] [-n name] [-P priority] [-v]
 */
#include <errno.h>
#include <inttypes.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <sys/socket.h>
#include <unistd.h>

struct force_ocb;
#define IOFUNC_OCB_T struct force_ocb
#include <sys/iofunc.h>
#include <sys/dispatch.h>
#include <sys/neutrino.h>

#include "puncture_dev.h"
#include "link.h"

/* A per-open control block: the standard one plus this client's read cursor. */
struct force_ocb {
    iofunc_ocb_t hdr;
    uint64_t     cursor;   /* index of the next sample this client will read */
};

#define RING_SIZE      8192u          /* about 8 s of samples at 1 kHz */
#define HISTORY_ON_OPEN 1000u         /* a new reader starts about 1 s back */

static struct {
    pthread_mutex_t   lock;
    puncture_sample_t ring[RING_SIZE];
    uint64_t          total;          /* samples stored so far */
    uint64_t          bad_lines;
    uint64_t          seq_gaps;
    uint32_t          last_seq;
    int               connected;
    uint32_t          reconnects;
} g = { .lock = PTHREAD_MUTEX_INITIALIZER };

static const char *opt_host = PUNCTURE_BRIDGE_HOST;
static int opt_port = PUNCTURE_FORCE_PORT;
static const char *opt_name = "/dev/force";
static int opt_prio = 40;
static int opt_verbose = 0;

/* ---------- link thread: bridge -> ring buffer ---------- */

static void store_line(const char *line, uint64_t rx_ns)
{
    unsigned long seq, rig_ms;
    long force, piezo, state = -1;
    if (line[0] == '#' || line[0] == '\0') {
        return;
    }
    char text[128];
    size_t len = strlen(line);
    if (len < sizeof(text)) {
        memcpy(text, line, len + 1);
    }
    if (len >= sizeof(text) || puncture_line_check(text) != 0) {   /* garbled on the way: never use it */
        pthread_mutex_lock(&g.lock);
        g.bad_lines++;
        pthread_mutex_unlock(&g.lock);
        return;
    }
    line = text;
    int fields = sscanf(line, "F %lu %lu %ld %ld %ld", &seq, &rig_ms, &force, &piezo, &state);
    if (fields != 4 && fields != 5) {
        pthread_mutex_lock(&g.lock);
        g.bad_lines++;
        pthread_mutex_unlock(&g.lock);
        return;
    }
    puncture_sample_t s = {
        .seq = (uint32_t)seq, .rig_ms = (uint32_t)rig_ms,
        .force_raw = (int32_t)force, .piezo_raw = (int32_t)piezo,
        .rig_state = (fields == 5) ? (int32_t)state : -1, .rx_ns = rx_ns,
    };
    pthread_mutex_lock(&g.lock);
    if (g.total > 0) {
        uint32_t expected = g.last_seq + 1u;
        uint32_t jump = s.seq - expected;
        if (jump != 0 && jump < 0x80000000u) {
            g.seq_gaps += jump;   /* samples lost on the way */
        }                         /* a jump backwards is the rig restarting (seq from 0): not a gap */
    }
    g.ring[g.total % RING_SIZE] = s;
    g.total++;
    g.last_seq = s.seq;
    pthread_mutex_unlock(&g.lock);
}

static void *link_thread(void *arg)
{
    (void)arg;
    int rc = link_set_fifo(opt_prio);
    if (rc != 0) {
        fprintf(stderr, "rm_force: priority %d not set: %s\n", opt_prio, strerror(rc));
    }
    char buf[4096];
    size_t used = 0;
    for (;;) {
        int fd = link_connect(opt_host, opt_port);
        if (fd == -1) {
            if (opt_verbose) {
                fprintf(stderr, "rm_force: connect %s:%d: %s\n", opt_host, opt_port, strerror(errno));
            }
            usleep(500 * 1000);
            continue;
        }
        pthread_mutex_lock(&g.lock);
        g.connected = 1;
        g.reconnects++;
        pthread_mutex_unlock(&g.lock);
        fprintf(stderr, "rm_force: linked to %s:%d\n", opt_host, opt_port);

        used = 0;
        for (;;) {
            ssize_t n = recv(fd, buf + used, sizeof(buf) - 1 - used, 0);
            if (n <= 0) {
                break;
            }
            uint64_t now = link_now_ns();
            used += (size_t)n;
            buf[used] = '\0';
            char *start = buf;
            char *nl;
            while ((nl = strchr(start, '\n')) != NULL) {
                *nl = '\0';
                if (nl > start && nl[-1] == '\r') {
                    nl[-1] = '\0';
                }
                store_line(start, now);
                start = nl + 1;
            }
            used = (size_t)(buf + used - start);
            memmove(buf, start, used);
            if (used == sizeof(buf) - 1) {
                used = 0;   /* a line longer than the buffer: drop it */
                pthread_mutex_lock(&g.lock);
                g.bad_lines++;
                pthread_mutex_unlock(&g.lock);
            }
        }
        close(fd);
        pthread_mutex_lock(&g.lock);
        g.connected = 0;
        pthread_mutex_unlock(&g.lock);
        fprintf(stderr, "rm_force: link to %s:%d lost\n", opt_host, opt_port);
        usleep(200 * 1000);
    }
    return NULL;
}

/* ---------- resource manager handlers ---------- */

static IOFUNC_OCB_T *force_ocb_calloc(resmgr_context_t *ctp, IOFUNC_ATTR_T *attr)
{
    (void)ctp;
    (void)attr;
    struct force_ocb *ocb = calloc(1, sizeof(*ocb));
    if (ocb != NULL) {
        pthread_mutex_lock(&g.lock);
        ocb->cursor = (g.total > HISTORY_ON_OPEN) ? g.total - HISTORY_ON_OPEN : 0;
        pthread_mutex_unlock(&g.lock);
    }
    return ocb;
}

static void force_ocb_free(IOFUNC_OCB_T *ocb)
{
    free(ocb);
}

static int force_read(resmgr_context_t *ctp, io_read_t *msg, RESMGR_OCB_T *ocb)
{
    int status = iofunc_read_verify(ctp, msg, &ocb->hdr, NULL);
    if (status != EOK) {
        return status;
    }
    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE) {
        return ENOSYS;
    }

    size_t want = (size_t)_IO_READ_GET_NBYTES(msg);
    static char out[16384];
    if (want > sizeof(out)) {
        want = sizeof(out);
    }
    size_t len = 0;
    uint64_t now = link_now_ns();

    pthread_mutex_lock(&g.lock);
    if (g.total > RING_SIZE && ocb->cursor < g.total - RING_SIZE) {
        ocb->cursor = g.total - RING_SIZE;   /* the reader fell behind; skip the lost part */
    }
    while (ocb->cursor < g.total) {
        const puncture_sample_t *s = &g.ring[ocb->cursor % RING_SIZE];
        char line[96];
        int n = snprintf(line, sizeof(line), "%" PRIu32 " %" PRIu32 " %" PRId32 " %" PRId32 " %" PRIu64 "\n",
                         s->seq, s->rig_ms, s->force_raw, s->piezo_raw, (now - s->rx_ns) / 1000u);
        if (n <= 0 || len + (size_t)n > want) {
            break;
        }
        memcpy(out + len, line, (size_t)n);
        len += (size_t)n;
        ocb->cursor++;
    }
    pthread_mutex_unlock(&g.lock);

    _IO_SET_READ_NBYTES(ctp, len);
    if (len > 0) {
        ocb->hdr.attr->flags |= IOFUNC_ATTR_ATIME;
        SETIOV(ctp->iov, out, len);
        return _RESMGR_NPARTS(1);
    }
    return _RESMGR_NPARTS(0);
}

static int force_devctl(resmgr_context_t *ctp, io_devctl_t *msg, RESMGR_OCB_T *ocb)
{
    int status = iofunc_devctl_default(ctp, msg, &ocb->hdr);
    if (status != _RESMGR_DEFAULT) {
        return status;
    }
    void *data = _DEVCTL_DATA(msg->i);
    size_t nbytes = 0;

    switch (msg->i.dcmd) {
    case DCMD_FORCE_LATEST: {
        force_latest_t out;
        memset(&out, 0, sizeof(out));
        uint64_t now = link_now_ns();
        pthread_mutex_lock(&g.lock);
        if (g.total > 0) {
            out.sample = g.ring[(g.total - 1) % RING_SIZE];
            out.age_ns = now - out.sample.rx_ns;
            out.valid = 1;
        }
        out.total = g.total;
        out.connected = (uint32_t)g.connected;
        pthread_mutex_unlock(&g.lock);
        memcpy(data, &out, sizeof(out));
        nbytes = sizeof(out);
        break;
    }
    case DCMD_FORCE_SINCE: {
        /* The request and the reply share one buffer: read 'from', then fill in the rest. */
        if (msg->i.nbytes < sizeof(force_since_t) ||
            (size_t)ctp->info.msglen < sizeof(msg->i) + sizeof(force_since_t)) {
            return EINVAL;
        }
        force_since_t *io = data;
        uint64_t from = io->from;
        pthread_mutex_lock(&g.lock);
        uint64_t oldest = (g.total > RING_SIZE) ? g.total - RING_SIZE : 0;
        if (from < oldest) {
            from = oldest;
        }
        if (from > g.total) {
            from = g.total;
        }
        uint64_t n = g.total - from;
        if (n > FORCE_SINCE_MAX) {
            n = FORCE_SINCE_MAX;
        }
        for (uint64_t i = 0; i < n; i++) {
            io->samples[i] = g.ring[(from + i) % RING_SIZE];
        }
        io->first = from;
        io->total = g.total;
        io->count = (uint32_t)n;
        io->connected = (uint32_t)g.connected;
        pthread_mutex_unlock(&g.lock);
        nbytes = sizeof(*io);
        break;
    }
    case DCMD_FORCE_STATUS: {
        force_status_t out;
        memset(&out, 0, sizeof(out));
        pthread_mutex_lock(&g.lock);
        out.total = g.total;
        out.bad_lines = g.bad_lines;
        out.seq_gaps = g.seq_gaps;
        out.connected = (uint32_t)g.connected;
        out.reconnects = g.reconnects;
        pthread_mutex_unlock(&g.lock);
        memcpy(data, &out, sizeof(out));
        nbytes = sizeof(out);
        break;
    }
    default:
        return ENOSYS;
    }

    memset(&msg->o, 0, sizeof(msg->o));
    msg->o.ret_val = EOK;
    msg->o.nbytes = (uint32_t)nbytes;
    return _RESMGR_PTR(ctp, &msg->o, sizeof(msg->o) + nbytes);
}

/* ---------- main ---------- */

static void usage(void)
{
    fprintf(stderr, "usage: rm_force [-h host] [-p port] [-n name] [-P priority] [-v]\n");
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

    dispatch_t *dpp = dispatch_create();
    if (dpp == NULL) {
        perror("rm_force: dispatch_create");
        return EXIT_FAILURE;
    }

    static resmgr_connect_funcs_t connect_funcs;
    static resmgr_io_funcs_t io_funcs;
    static iofunc_attr_t attr;
    static iofunc_funcs_t ocb_funcs = { _IOFUNC_NFUNCS, force_ocb_calloc, force_ocb_free, NULL, NULL, NULL };
    static iofunc_mount_t mount = { .funcs = &ocb_funcs };

    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &connect_funcs, _RESMGR_IO_NFUNCS, &io_funcs);
    io_funcs.read = force_read;
    io_funcs.devctl = force_devctl;
    iofunc_attr_init(&attr, S_IFCHR | 0444, NULL, NULL);
    attr.mount = &mount;

    resmgr_attr_t rattr;
    memset(&rattr, 0, sizeof(rattr));
    rattr.nparts_max = 1;
    rattr.msg_max_size = 4096;   /* holds a whole DCMD_FORCE_SINCE request */
    _Static_assert(sizeof(io_devctl_t) + sizeof(force_since_t) <= 4096, "DCMD_FORCE_SINCE fits the receive buffer");

    if (resmgr_attach(dpp, &rattr, opt_name, _FTYPE_ANY, 0, &connect_funcs, &io_funcs, &attr) == -1) {
        perror("rm_force: resmgr_attach");
        return EXIT_FAILURE;
    }

    pthread_t tid;
    int rc = pthread_create(&tid, NULL, link_thread, NULL);
    if (rc != 0) {
        fprintf(stderr, "rm_force: pthread_create: %s\n", strerror(rc));
        return EXIT_FAILURE;
    }

    fprintf(stderr, "rm_force: serving %s, bridge %s:%d\n", opt_name, opt_host, opt_port);
    dispatch_context_t *ctp = dispatch_context_alloc(dpp);
    for (;;) {
        ctp = dispatch_block(ctp);
        if (ctp == NULL) {
            perror("rm_force: dispatch_block");
            return EXIT_FAILURE;
        }
        dispatch_handler(ctp);
    }
}
