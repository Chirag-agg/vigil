/*
 * Copyright (c) 2026 Chirag Aggarwal
 * SPDX-License-Identifier: Apache-2.0
 *
 * sonard - the forward distance sensor as a QNX resource manager.
 *
 *   /dev/vigil/sonar0
 *     devctl(DCMD_VIGIL_SONAR_GET)    latest reading + timestamp
 *     devctl(DCMD_VIGIL_SONAR_SPAWN)  simulator: make an obstacle appear
 *     read()                          human-readable status
 *
 * Backends
 *   sim  the world model of src/core/world.c, closed-loop with motord
 *   rpi  an HC-SR04 on GPIO13 (trigger) / GPIO25 (echo) through rpi_gpio.
 *        Echo edges arrive as *pulses* on a private channel and are
 *        time-stamped by a SCHED_FIFO thread: at 343 m/s, every 1 ms of
 *        scheduling latency is 17 cm of distance error, so the sensor
 *        thread itself needs a real-time OS.
 *
 * Both vigild (the safety checker, 1 kHz) and perceptiond (the AI, 20 Hz)
 * read this device independently - the checker does not trust the AI's
 * idea of where the obstacle is.
 */
#include <errno.h>
#include <fcntl.h>
#include <math.h>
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
#include "vigil/world.h"
#ifdef VIGIL_HAVE_RPI_GPIO
#include "rpi_gpio.h"
#endif

static pthread_mutex_t g_lock = PTHREAD_MUTEX_INITIALIZER;
static vigil_sonar_reading_t g_rd;
static vigil_world_t g_world;
static int g_sim = 1;
static int g_prio = 55;
static volatile sig_atomic_t g_quit;

static resmgr_connect_funcs_t g_connect_funcs;
static resmgr_io_funcs_t g_io_funcs;
static iofunc_attr_t g_attr;

static void publish(float d, int valid, uint64_t t)
{
    pthread_mutex_lock(&g_lock);
    if (valid) {
        g_rd.distance_m = d;
        g_rd.t_sample_ns = t;
        g_rd.valid = 1;
    }
    g_rd.seq++;
    if (g_sim) {
        g_rd.collisions = g_world.collisions;
        g_rd.truth_closing_mps = (float)g_world.v_obs;
    }
    pthread_mutex_unlock(&g_lock);
}

/* ------------------------------------------------------------------ sim -- */
static void *sim_thread(void *arg)
{
    (void)arg;
    vigil_set_my_priority(SCHED_FIFO, g_prio);
    int motor_fd = -1;
    struct timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);
    uint64_t last = vigil_now_ns();

    while (!g_quit) {
        next.tv_nsec += 50 * 1000000;                       /* 20 Hz */
        if (next.tv_nsec >= 1000000000) { next.tv_nsec -= 1000000000; next.tv_sec++; }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);

        double robot_mps = 0.0;
        if (motor_fd == -1) motor_fd = open(VIGIL_MOTOR_PATH, O_RDONLY);
        if (motor_fd != -1) {
            vigil_motor_state_t ms;
            if (devctl(motor_fd, DCMD_VIGIL_MOTOR_GET, &ms, sizeof ms, NULL) == EOK) {
                robot_mps = ms.applied * 0.6;
            } else {
                close(motor_fd);
                motor_fd = -1;
            }
        }

        uint64_t now = vigil_now_ns();
        double dt = (double)(now - last) * 1e-9;
        last = now;
        double m = 0.0;
        int ok;
        pthread_mutex_lock(&g_lock);
        world_step(&g_world, dt, robot_mps);
        ok = world_measure(&g_world, &m);
        pthread_mutex_unlock(&g_lock);
        publish((float)m, ok, now);
    }
    return NULL;
}

/* -------------------------------------------------------- rpi HC-SR04 -- */
#ifdef VIGIL_HAVE_RPI_GPIO
#define TRIG_PIN 13
#define ECHO_PIN 25
#define EV_ECHO  0

static void *hcsr04_thread(void *arg)
{
    (void)arg;
    vigil_set_my_priority(SCHED_FIFO, g_prio);
    int chid = ChannelCreate(_NTO_CHF_PRIVATE);
    int coid = ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0);
    if (chid == -1 || coid == -1 ||
        rpi_gpio_setup(TRIG_PIN, GPIO_OUT) ||
        rpi_gpio_setup_pull(ECHO_PIN, GPIO_IN, GPIO_PUD_OFF) ||
        rpi_gpio_add_event_detect(ECHO_PIN, coid, GPIO_RISING | GPIO_FALLING, EV_ECHO)) {
        vigil_log("hc-sr04: GPIO setup failed");
        g_quit = 1;
        return NULL;
    }
    rpi_gpio_output(TRIG_PIN, GPIO_LOW);
    struct timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);

    while (!g_quit) {
        next.tv_nsec += 60 * 1000000;           /* HC-SR04: >= 60 ms cycle */
        if (next.tv_nsec >= 1000000000) { next.tv_nsec -= 1000000000; next.tv_sec++; }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);

        /* 10 us trigger pulse */
        rpi_gpio_output(TRIG_PIN, GPIO_HIGH);
        struct timespec ten_us = { 0, 10000 };
        nanosleep(&ten_us, NULL);
        rpi_gpio_output(TRIG_PIN, GPIO_LOW);

        uint64_t t_rise = 0, t_fall = 0;
        for (int edges = 0; edges < 2; edges++) {
            struct _pulse p;
            uint64_t timeout = 30ull * 1000000ull;  /* > 4 m round trip */
            TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_RECEIVE, NULL, &timeout, NULL);
            if (MsgReceivePulse(chid, &p, sizeof p, NULL) == -1) break;  /* timeout */
            uint64_t t = vigil_now_ns();
            if (p.code != _PULSE_CODE_MINAVAIL || p.value.sival_int != EV_ECHO) {
                edges--;
                continue;
            }
            if (edges == 0) t_rise = t; else t_fall = t;
        }
        uint64_t now = vigil_now_ns();
        if (t_rise && t_fall > t_rise) {
            double us = (double)(t_fall - t_rise) / 1000.0;
            double d = us * 0.0343 / 2.0 / 100.0;          /* metres */
            publish((float)(d > WORLD_MAX_RANGE_M ? WORLD_MAX_RANGE_M : d), 1, now);
        } else if (t_rise == 0) {
            publish((float)WORLD_MAX_RANGE_M, 1, now);     /* no echo: clear */
        } else {
            publish(0.0f, 0, now);                         /* partial: invalid */
        }
    }
    rpi_gpio_cleanup();
    return NULL;
}
#endif

/* -------------------------------------------------------- resmgr I/O -- */
static int io_devctl(resmgr_context_t *ctp, io_devctl_t *msg, RESMGR_OCB_T *ocb)
{
    int status = iofunc_devctl_default(ctp, msg, ocb);
    if (status != (int)_RESMGR_DEFAULT) return status;
    void *data = _DEVCTL_DATA(msg->i);
    size_t nbytes = 0;

    switch (msg->i.dcmd) {
    case DCMD_VIGIL_SONAR_GET:
        if ((size_t)msg->i.nbytes < sizeof(vigil_sonar_reading_t)) return EINVAL;
        pthread_mutex_lock(&g_lock);
        memcpy(data, &g_rd, sizeof g_rd);
        pthread_mutex_unlock(&g_lock);
        nbytes = sizeof g_rd;
        break;
    case DCMD_VIGIL_SONAR_SPAWN: {
        if (!g_sim) return ENOTSUP;
        if ((size_t)msg->i.nbytes < sizeof(vigil_sonar_spawn_t)) return EINVAL;
        vigil_sonar_spawn_t sp;
        memcpy(&sp, data, sizeof sp);
        if (!(sp.distance_m > 0.05f && sp.distance_m < 10.0f) || !isfinite(sp.speed_mps))
            return EINVAL;
        pthread_mutex_lock(&g_lock);
        world_spawn(&g_world, sp.distance_m, sp.speed_mps);
        pthread_mutex_unlock(&g_lock);
        vigil_log("spawned obstacle at %.2f m moving %.2f m/s toward robot",
                  sp.distance_m, sp.speed_mps);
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

    char buf[384];
    pthread_mutex_lock(&g_lock);
    uint64_t now = vigil_now_ns();
    int len = snprintf(buf, sizeof buf,
        "backend     %s\n"
        "distance    %.3f m\n"
        "valid       %u\n"
        "age         %.1f ms\n"
        "readings    %u\n"
        "collisions  %u%s\n",
        g_rd.backend, g_rd.distance_m, g_rd.valid,
        g_rd.t_sample_ns ? (double)(now - g_rd.t_sample_ns) / 1e6 : -1.0,
        g_rd.seq, g_rd.collisions, g_sim ? " (simulator)" : "");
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

static void on_signal(int sig) { (void)sig; g_quit = 1; }

int main(int argc, char **argv)
{
    int verbose = 0, opt;
    unsigned long long seed = 2026;
    while ((opt = getopt(argc, argv, "b:P:s:vh")) != -1) {
        switch (opt) {
        case 'b':
            if (strcmp(optarg, "sim") == 0) g_sim = 1;
            else if (strcmp(optarg, "rpi") == 0) {
#ifdef VIGIL_HAVE_RPI_GPIO
                g_sim = 0;
#else
                fprintf(stderr, "sonard: built without rpi_gpio (make HW_SAMPLES_REPO=...)\n");
                return 1;
#endif
            } else goto usage;
            break;
        case 'P': g_prio = atoi(optarg); break;
        case 's': seed = strtoull(optarg, NULL, 0); break;
        case 'v': verbose = 1; break;
        default:
        usage:
            fprintf(stderr, "usage: %s [-b sim|rpi] [-P sensor_prio] [-s seed] [-v]\n", argv[0]);
            return opt == 'h' ? 0 : 1;
        }
    }
    vigil_log_init("sonard", verbose);
    world_init(&g_world, seed);
    snprintf(g_rd.backend, sizeof g_rd.backend, "%s", g_sim ? "sim" : "rpi-hcsr04");
    g_rd.sim = (uint32_t)g_sim;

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
    if (secpol_resmgr_attach(NULL, dpp, &rattr, VIGIL_SONAR_PATH, _FTYPE_ANY, 0,
                             &g_connect_funcs, &g_io_funcs, &g_attr, NULL) == -1) {
        vigil_log("secpol_resmgr_attach(%s): %s (run as root)", VIGIL_SONAR_PATH, strerror(errno));
        return 1;
    }
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    pthread_t th;
#ifdef VIGIL_HAVE_RPI_GPIO
    pthread_create(&th, NULL, g_sim ? sim_thread : hcsr04_thread, NULL);
#else
    pthread_create(&th, NULL, sim_thread, NULL);
#endif
    vigil_log("%s ready, backend=%s", VIGIL_SONAR_PATH, g_rd.backend);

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
    return 0;
}
