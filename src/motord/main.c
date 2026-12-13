/*
 * Copyright (c) 2026 Chirag Aggarwal
 * SPDX-License-Identifier: Apache-2.0
 *
 * motord - the drive motor as a QNX resource manager.
 *
 *   /dev/vigil/motor0
 *     devctl(DCMD_VIGIL_MOTOR_SET)  apply a speed / brake command
 *     devctl(DCMD_VIGIL_MOTOR_GET)  read back the state
 *     read()                        human-readable status (`cat` it)
 *
 * Defence in depth: motord has its own watchdog. If commands stop arriving
 * for --watchdog-ms (vigild died, or anything between), it brakes on its own.
 *
 * QNX features used: resource manager framework (iofunc/dispatch),
 * devctl(), client-driven priority inheritance through MsgSend, priority-
 * inheriting mutexes, a SCHED_FIFO watchdog thread.
 */
#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/iofunc.h>   /* before dispatch.h: makes RESMGR_OCB_T an iofunc_ocb_t */
#include <sys/dispatch.h>
#include <sys/neutrino.h>
#include <secpol/secpol.h>
#include "vigil/qnx_util.h"
#include "backend.h"

static const motor_backend_t *g_be = &motor_backend_sim;
static pthread_mutex_t g_lock = PTHREAD_MUTEX_INITIALIZER;
static vigil_motor_state_t g_st;
static uint64_t g_watchdog_ns = 50ull * 1000000ull;
static volatile sig_atomic_t g_quit;

static resmgr_connect_funcs_t g_connect_funcs;
static resmgr_io_funcs_t g_io_funcs;
static iofunc_attr_t g_attr;

static void apply_locked(float speed, int brake, uint64_t now)
{
    if (!(speed >= 0.0f)) speed = 0.0f;       /* also catches NaN */
    if (speed > 1.0f) speed = 1.0f;
    if (g_be->apply(speed, brake, now) != 0) {
        /* Hardware refused: fall back to the safest thing we can still do. */
        g_be->apply(0.0f, 1, now);
        brake = 1;
        speed = 0.0f;
    }
    if (brake && !g_st.braking) g_st.estops++;
    g_st.commanded = speed;
    g_st.braking = (uint32_t)(brake != 0);
    g_st.t_ack_ns = vigil_now_ns();
}

static int io_devctl(resmgr_context_t *ctp, io_devctl_t *msg, RESMGR_OCB_T *ocb)
{
    int status = iofunc_devctl_default(ctp, msg, ocb);
    if (status != (int)_RESMGR_DEFAULT) {
        return status;
    }
    void *data = _DEVCTL_DATA(msg->i);
    size_t nbytes = 0;

    switch (msg->i.dcmd) {
    case DCMD_VIGIL_MOTOR_SET: {
        if ((size_t)msg->i.nbytes < sizeof(vigil_motor_cmd_t)) return EINVAL;
        vigil_motor_cmd_t cmd;
        memcpy(&cmd, data, sizeof cmd);
        uint64_t now = vigil_now_ns();
        pthread_mutex_lock(&g_lock);
        g_st.commands++;
        g_st.t_last_cmd_ns = now;
        apply_locked(cmd.speed, (int)cmd.brake, now);
        pthread_mutex_unlock(&g_lock);
        break;
    }
    case DCMD_VIGIL_MOTOR_GET: {
        if ((size_t)msg->i.nbytes < sizeof(vigil_motor_state_t)) return EINVAL;
        pthread_mutex_lock(&g_lock);
        g_st.applied = g_be->applied(vigil_now_ns());
        memcpy(data, &g_st, sizeof g_st);
        pthread_mutex_unlock(&g_lock);
        nbytes = sizeof g_st;
        break;
    }
    default:
        return ENOSYS;
    }
    memset(&msg->o, 0, sizeof msg->o);
    msg->o.ret_val = EOK;
    msg->o.nbytes = (uint32_t)nbytes;
    return _RESMGR_PTR(ctp, &msg->o, sizeof msg->o + nbytes);
}

static int io_read(resmgr_context_t *ctp, io_read_t *msg, RESMGR_OCB_T *ocb)
{
    int status = iofunc_read_verify(ctp, msg, ocb, NULL);
    if (status != EOK) return status;
    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE) return ENOSYS;

    char buf[512];
    pthread_mutex_lock(&g_lock);
    uint64_t now = vigil_now_ns();
    g_st.applied = g_be->applied(now);
    int len = snprintf(buf, sizeof buf,
        "backend        %s\n"
        "commanded      %.3f\n"
        "applied        %.3f\n"
        "braking        %u\n"
        "commands       %u\n"
        "estops         %u\n"
        "watchdog_trips %u\n"
        "last_cmd_age   %.1f ms\n",
        g_st.backend, g_st.commanded, g_st.applied, g_st.braking, g_st.commands,
        g_st.estops, g_st.watchdog_trips,
        g_st.t_last_cmd_ns ? (double)(now - g_st.t_last_cmd_ns) / 1e6 : -1.0);
    pthread_mutex_unlock(&g_lock);
    if (len < 0) len = 0;
    if (len > (int)sizeof buf - 1) len = (int)sizeof buf - 1;

    off_t off = ocb->offset;
    size_t n = (off < len) ? (size_t)(len - off) : 0;
    if (n > (size_t)msg->i.nbytes) n = (size_t)msg->i.nbytes;
    ocb->offset += (off_t)n;
    _IO_SET_READ_NBYTES(ctp, n);
    MsgReply(ctp->rcvid, (long)n, buf + off, n);
    return _RESMGR_NOREPLY;
}

/* Independent of vigild: if commands stop, stop the motor. */
static void *watchdog_thread(void *arg)
{
    int prio = *(int *)arg;
    vigil_set_my_priority(SCHED_FIFO, prio);
    struct timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);
    while (!g_quit) {
        next.tv_nsec += 10 * 1000000;              /* 100 Hz */
        if (next.tv_nsec >= 1000000000) { next.tv_nsec -= 1000000000; next.tv_sec++; }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);

        uint64_t now = vigil_now_ns();
        pthread_mutex_lock(&g_lock);
        if (g_st.t_last_cmd_ns && now - g_st.t_last_cmd_ns > g_watchdog_ns &&
            !(g_st.braking && g_st.commanded == 0.0f)) {
            apply_locked(0.0f, 1, now);
            g_st.watchdog_trips++;
            vigil_log("watchdog: no command for %.0f ms -> brake",
                      (double)(now - g_st.t_last_cmd_ns) / 1e6);
        }
        pthread_mutex_unlock(&g_lock);
    }
    return NULL;
}

static void on_signal(int sig) { (void)sig; g_quit = 1; }

static void usage(const char *argv0)
{
    fprintf(stderr,
        "usage: %s [-b sim|rpi] [-w watchdog_ms] [-P watchdog_prio] [-v]\n"
        "  -b  backend: sim (default) or rpi (DRV8833 via rpi_gpio)\n"
        "  -w  stop the motor if no command arrives for this long (50)\n"
        "  -P  priority of the watchdog thread (62)\n", argv0);
}

int main(int argc, char **argv)
{
    int verbose = 0, wd_prio = 62, opt;
    while ((opt = getopt(argc, argv, "b:w:P:vh")) != -1) {
        switch (opt) {
        case 'b':
            if (strcmp(optarg, "sim") == 0) {
                g_be = &motor_backend_sim;
            } else if (strcmp(optarg, "rpi") == 0) {
#ifdef VIGIL_HAVE_RPI_GPIO
                g_be = &motor_backend_rpi;
#else
                fprintf(stderr, "motord: built without rpi_gpio (make HW_SAMPLES_REPO=...)\n");
                return 1;
#endif
            } else { usage(argv[0]); return 1; }
            break;
        case 'w': g_watchdog_ns = strtoull(optarg, NULL, 0) * 1000000ull; break;
        case 'P': wd_prio = atoi(optarg); break;
        case 'v': verbose = 1; break;
        default: usage(argv[0]); return opt == 'h' ? 0 : 1;
        }
    }
    vigil_log_init("motord", verbose);

    if (g_be->init() != 0) {
        vigil_log("backend %s failed to initialise", g_be->name);
        return 1;
    }
    snprintf(g_st.backend, sizeof g_st.backend, "%s", g_be->name);
    g_st.braking = 1;

    /* Priority-inheriting mutex: a low-priority reader (cat, dashboard)
     * holding it can never delay an emergency stop for long. */
    pthread_mutexattr_t ma;
    pthread_mutexattr_init(&ma);
    pthread_mutexattr_setprotocol(&ma, PTHREAD_PRIO_INHERIT);
    pthread_mutex_init(&g_lock, &ma);

    dispatch_t *dpp = dispatch_create();
    if (!dpp) { vigil_log("dispatch_create: %s", strerror(errno)); return 1; }

    resmgr_attr_t rattr;
    memset(&rattr, 0, sizeof rattr);
    rattr.nparts_max = 1;
    rattr.msg_max_size = 2048;
    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &g_connect_funcs, _RESMGR_IO_NFUNCS, &g_io_funcs);
    g_io_funcs.devctl = io_devctl;
    g_io_funcs.read = io_read;
    iofunc_attr_init(&g_attr, S_IFCHR | 0666, NULL, NULL);

    /* With a security policy, its mount_point rules set this node's owner and mode;
     * without one, this is exactly resmgr_attach(). */
    if (secpol_resmgr_attach(NULL, dpp, &rattr, VIGIL_MOTOR_PATH, _FTYPE_ANY, 0,
                             &g_connect_funcs, &g_io_funcs, &g_attr, NULL) == -1) {
        vigil_log("secpol_resmgr_attach(%s): %s (run as root)", VIGIL_MOTOR_PATH, strerror(errno));
        return 1;
    }

    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    pthread_t wd;
    pthread_create(&wd, NULL, watchdog_thread, &wd_prio);

    vigil_log("%s ready, backend=%s watchdog=%llums", VIGIL_MOTOR_PATH, g_be->name,
              (unsigned long long)(g_watchdog_ns / 1000000ull));

    dispatch_context_t *ctp = dispatch_context_alloc(dpp);
    while (!g_quit) {
        dispatch_context_t *c = dispatch_block(ctp);
        if (c == NULL) {
            if (errno == EINTR) continue;
            vigil_log("dispatch_block: %s", strerror(errno));
            break;
        }
        ctp = c;
        dispatch_handler(ctp);
    }

    pthread_mutex_lock(&g_lock);
    g_be->apply(0.0f, 1, vigil_now_ns());
    g_be->shutdown();
    pthread_mutex_unlock(&g_lock);
    vigil_log("stopped, motor braked");
    return 0;
}
