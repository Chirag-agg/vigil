/*
 * Copyright (c) 2026 Chirag Aggarwal
 * SPDX-License-Identifier: Apache-2.0
 *
 * vigil-dash - a tiny HTTP server on the QNX target that serves the live
 * dashboard and turns button presses into QNX messages.
 *
 *   GET  /                      the dashboard (web/dashboard.html, embedded)
 *   GET  /api/status            JSON: vigild + motord + sonard + perceptiond
 *   POST /api/fault/<kind>      crash|hang|garbage|slow|blind|escape|clear|kill
 *   POST /api/bypass/<on|off>   A/B: let the AI drive the motor directly
 *   POST /api/obstacle          simulator: someone steps out at 1.2 m
 *   POST /api/hog/<seconds>     CPU + memory load at priority 15, all cores
 *   POST /api/reset             clear statistics
 *
 * It is a client like any other: it talks to vigild with MsgSend() and to
 * the resource managers with devctl(). It runs at priority 35 - above the
 * load generator, below everything safety-related.
 */
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <arpa/inet.h>
#include <sys/dispatch.h>
#include <sys/neutrino.h>
#include <sys/select.h>
#include <sys/socket.h>
#include "vigil/qnx_util.h"
#include "vigil/safety.h"
#include "web_dashboard.h"

static int g_vigil = -1, g_perc = -1, g_motor = -1, g_sonar = -1;

/* ------------------------------------------------------------- peers -- */
static void reconnect(void)
{
    if (g_vigil == -1) g_vigil = name_open(VIGIL_NAME, 0);
    if (g_perc == -1)  g_perc = name_open(VIGIL_PERCEPTION_NAME, 0);
    if (g_motor == -1) g_motor = open(VIGIL_MOTOR_PATH, O_RDONLY);
    if (g_sonar == -1) g_sonar = open(VIGIL_SONAR_PATH, O_RDWR);
}

static void drop_coid(int *coid) { if (*coid != -1) { name_close(*coid); *coid = -1; } }
static void drop_fd(int *fd) { if (*fd != -1) { close(*fd); *fd = -1; } }

static int vigil_send(const void *m, size_t n, void *r, size_t rn)
{
    reconnect();
    if (g_vigil == -1) return -1;
    if (MsgSend(g_vigil, m, n, r, rn) == -1) { drop_coid(&g_vigil); return -1; }
    return 0;
}

static void mark(unsigned fault)
{
    vigil_mark_msg_t m;
    memset(&m, 0, sizeof m);
    m.hdr.type = VIGIL_MSG_MARK;
    m.fault = fault;
    m.t_inject_ns = vigil_now_ns();
    vigil_send(&m, sizeof m, NULL, 0);
}

/* ---------------------------------------------------------- JSON API -- */
static int build_status(char *b, size_t cap)
{
    reconnect();
    vigil_status_t s;
    int have_v = 0;
    vigil_status_req_t rq = { { VIGIL_MSG_STATUS, 0 } };
    if (vigil_send(&rq, sizeof rq, &s, sizeof s) == 0) have_v = 1;

    vigil_motor_state_t ms;
    int have_m = 0;
    if (g_motor != -1) {
        if (devctl(g_motor, DCMD_VIGIL_MOTOR_GET, &ms, sizeof ms, NULL) == EOK) have_m = 1;
        else drop_fd(&g_motor);
    }
    vigil_sonar_reading_t sr;
    int have_s = 0;
    if (g_sonar != -1) {
        if (devctl(g_sonar, DCMD_VIGIL_SONAR_GET, &sr, sizeof sr, NULL) == EOK) have_s = 1;
        else drop_fd(&g_sonar);
    }
    perc_info_reply_t pi;
    int have_p = 0;
    if (g_perc != -1) {
        vigil_hdr_t h = { PERC_MSG_INFO, 0 };
        if (MsgSend(g_perc, &h, sizeof h, &pi, sizeof pi) != -1) have_p = 1;
        else drop_coid(&g_perc);
    }

    size_t n = 0;
#define J(...) do {                                         \
        int w_ = snprintf(b + n, cap - n, __VA_ARGS__);         \
        if (w_ < 0 || (size_t)w_ >= cap - n) {                  \
            return -1;                                          \
        }                                                       \
        n += (size_t)w_;                                        \
    } while (0)
    J("{\"t\":%.3f", (double)vigil_now_ns() / 1e9);
    if (have_v) {
        J(",\"vigil\":{\"state\":\"%s\",\"reason\":\"%s\",\"bypass\":%d,\"alive\":%d,"
          "\"cls\":\"%s\",\"pid\":%d,\"restarts\":%u,\"period_us\":%u,\"prio\":%d,"
          "\"proposed\":%.4f,\"final\":%.4f,\"envelope\":%.4f,\"distance\":%.4f,"
          "\"confidence\":%.3f,\"age_ms\":%.1f,\"infer_us\":%.1f,\"soft_ms\":%.0f,\"hard_ms\":%.0f,"
          "\"jitter_max_us\":%.2f,\"jitter_avg_us\":%.3f,\"work_max_us\":%.1f,"
          "\"detect_us\":%.1f,\"reaction_us\":%.1f,\"last_fault\":\"%s\",\"fault\":\"%s\","
          "\"ticks\":%llu,\"uptime_s\":%.1f,\"overruns\":%u,\"interventions\":%u,"
          "\"rejects\":%u,\"safe_stops\":%u,\"proposals\":%u,\"motor_errors\":%u,"
          "\"ai_budget_us\":%u,\"ai_period_us\":%u,\"ai_policy\":\"%s\",\"ai_prio\":%d,"
          "\"ai_low_prio\":%d,\"ai_throttled\":%u,\"ai_repairs\":%u,\"hist\":[",
          vigil_state_name((vigil_state_t)s.state), vigil_reason_name((vigil_reason_t)s.reason),
          s.bypass, s.perception_alive, vigil_class_name(s.cls), s.perception_pid,
          s.perception_restarts, s.period_us, s.priority, s.proposed_speed, s.final_speed,
          s.envelope_speed, s.distance_m, s.confidence, s.proposal_age_ms, s.infer_us,
          s.soft_deadline_ms, s.hard_deadline_ms, s.jitter_max_us, s.jitter_avg_us,
          s.loop_work_max_us, s.last_detect_us, s.last_reaction_us,
          vigil_fault_name(s.last_fault), vigil_fault_name(s.perception_fault),
          (unsigned long long)s.ticks, (double)s.uptime_ns / 1e9, s.overruns,
          s.interventions, s.rejects, s.safe_stops, s.proposals, s.motor_errors,
          s.ai_budget_us, s.ai_period_us,
          s.ai_policy == SCHED_SPORADIC ? "sporadic" : s.ai_policy == SCHED_FIFO ? "FIFO" :
          s.ai_policy == SCHED_RR ? "RR" : "other",
          s.ai_prio, s.ai_low_prio, s.ai_throttled, s.ai_repairs);
        for (int i = 0; i < VIGIL_HIST_BUCKETS; i++) J("%s%u", i ? "," : "", s.jitter_hist[i]);
        J("]}");
    }
    if (have_m) {
        J(",\"motor\":{\"backend\":\"%s\",\"commanded\":%.4f,\"applied\":%.4f,\"braking\":%u,"
          "\"commands\":%u,\"estops\":%u,\"watchdog_trips\":%u}",
          ms.backend, ms.commanded, ms.applied, ms.braking, ms.commands, ms.estops,
          ms.watchdog_trips);
    }
    if (have_s) {
        J(",\"sonar\":{\"backend\":\"%s\",\"distance\":%.4f,\"valid\":%u,\"age_ms\":%.1f,"
          "\"collisions\":%u,\"sim\":%u,\"truth_closing\":%.3f}",
          sr.backend, sr.distance_m, sr.valid,
          sr.t_sample_ns ? (double)(vigil_now_ns() - sr.t_sample_ns) / 1e6 : -1.0,
          sr.collisions, sr.sim, sr.truth_closing_mps);
    }
    if (have_p) {
        J(",\"perception\":{\"pid\":%d,\"boot_id\":\"%08x\",\"seq\":%u,\"fault\":\"%s\",\"sandboxed\":%u}",
          pi.pid, pi.boot_id, pi.seq, vigil_fault_name(pi.fault), pi.sandboxed);
    }
    J("}");
#undef J
    return (int)n;
}

/* ---------------------------------------------------------- actions -- */
static volatile uint64_t g_hog_end;

static void *hog_thread(void *arg)
{
    (void)arg;
    vigil_set_my_priority(SCHED_FIFO, 15);
    static char a[1 << 20], b[1 << 20];
    while (vigil_now_ns() < g_hog_end) memcpy(a, b, sizeof a);
    return NULL;
}

static int start_hog(int secs)
{
    if (secs < 1 || secs > 120) return -1;
    int n = (int)sysconf(_SC_NPROCESSORS_ONLN);
    if (n < 1) n = 4;
    g_hog_end = vigil_now_ns() + (uint64_t)secs * 1000000000ull;
    pthread_attr_t pa;
    pthread_attr_init(&pa);
    pthread_attr_setdetachstate(&pa, PTHREAD_CREATE_DETACHED);
    for (int i = 0; i < n; i++) {
        pthread_t th;
        pthread_create(&th, &pa, hog_thread, NULL);
    }
    vigil_log("CPU hog: %d threads at priority 15 for %d s", n, secs);
    return 0;
}

static int do_fault(const char *kind)
{
    unsigned f = VF_COUNT;
    for (unsigned i = 0; i < VF_COUNT; i++)
        if (strcmp(kind, vigil_fault_name(i)) == 0) f = i;
    if (strcmp(kind, "clear") == 0) f = VF_NONE;
    if (f == VF_COUNT) return -1;

    if (f == VF_KILL) {
        vigil_status_t s;
        vigil_status_req_t rq = { { VIGIL_MSG_STATUS, 0 } };
        if (vigil_send(&rq, sizeof rq, &s, sizeof s) != 0 || s.perception_pid <= 0) return -1;
        mark(VF_KILL);
        return kill(s.perception_pid, SIGKILL);
    }
    reconnect();
    if (g_perc == -1) return -1;
    if (f != VF_NONE) mark(f);
    perc_fault_msg_t m;
    memset(&m, 0, sizeof m);
    m.hdr.type = PERC_MSG_FAULT;
    m.fault = f;
    if (MsgSend(g_perc, &m, sizeof m, NULL, 0) == -1) {
        drop_coid(&g_perc);
        return f == VF_CRASH ? 0 : -1;
    }
    if (f == VF_CRASH || f == VF_HANG) drop_coid(&g_perc);
    return 0;
}

static int do_action(const char *path)
{
    if (strncmp(path, "/api/fault/", 11) == 0) return do_fault(path + 11);
    if (strcmp(path, "/api/bypass/on") == 0 || strcmp(path, "/api/bypass/off") == 0) {
        vigil_config_msg_t m = { { VIGIL_MSG_CONFIG, 0 }, VCFG_BYPASS,
                                 strcmp(path, "/api/bypass/on") == 0 ? 1.0f : 0.0f };
        return vigil_send(&m, sizeof m, NULL, 0);
    }
    if (strcmp(path, "/api/obstacle") == 0) {
        reconnect();
        if (g_sonar == -1) return -1;
        vigil_sonar_spawn_t sp = { 1.2f, 0.5f };
        return devctl(g_sonar, DCMD_VIGIL_SONAR_SPAWN, &sp, sizeof sp, NULL) == EOK ? 0 : -1;
    }
    if (strncmp(path, "/api/hog/", 9) == 0) return start_hog(atoi(path + 9));
    if (strcmp(path, "/api/reset") == 0) {
        vigil_hdr_t h = { VIGIL_MSG_RESET_STATS, 0 };
        return vigil_send(&h, sizeof h, NULL, 0);
    }
    return -1;
}

/* -------------------------------------------------------------- HTTP -- */
static void send_all(int fd, const char *p, size_t n)
{
    while (n > 0) {
        ssize_t w = send(fd, p, n, 0);
        if (w <= 0) { if (w == -1 && errno == EINTR) continue; return; }
        p += w;
        n -= (size_t)w;
    }
}

static void respond(int fd, int code, const char *type, const char *body, size_t len)
{
    char hdr[256];
    int h = snprintf(hdr, sizeof hdr,
        "HTTP/1.1 %d %s\r\nContent-Type: %s\r\nContent-Length: %zu\r\n"
        "Cache-Control: no-store\r\nConnection: close\r\n\r\n",
        code, code == 200 ? "OK" : (code == 404 ? "Not Found" : "Error"), type, len);
    send_all(fd, hdr, (size_t)h);
    send_all(fd, body, len);
}

static void handle_client(int fd)
{
    char req[2048];
    size_t got = 0;
    struct timeval tv = { 2, 0 };
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
    while (got < sizeof req - 1) {
        ssize_t r = recv(fd, req + got, sizeof req - 1 - got, 0);
        if (r <= 0) break;
        got += (size_t)r;
        req[got] = 0;
        if (strstr(req, "\r\n\r\n")) break;
    }
    req[got] = 0;
    char method[8] = "", path[256] = "";
    if (sscanf(req, "%7s %255s", method, path) != 2) { close(fd); return; }

    if (strcmp(method, "GET") == 0 && (strcmp(path, "/") == 0 || strcmp(path, "/index.html") == 0)) {
        respond(fd, 200, "text/html; charset=utf-8", (const char *)web_dashboard_html,
                web_dashboard_html_len);
    } else if (strcmp(method, "GET") == 0 && strcmp(path, "/api/status") == 0) {
        static char body[8192];
        int n = build_status(body, sizeof body);
        if (n < 0) respond(fd, 500, "text/plain", "overflow", 8);
        else respond(fd, 200, "application/json", body, (size_t)n);
    } else if (strcmp(method, "POST") == 0 && strncmp(path, "/api/", 5) == 0) {
        int rc = do_action(path);
        const char *ok = rc == 0 ? "{\"ok\":true}" : "{\"ok\":false}";
        respond(fd, rc == 0 ? 200 : 500, "application/json", ok, strlen(ok));
    } else {
        respond(fd, 404, "text/plain", "not found", 9);
    }
    close(fd);
}

int main(int argc, char **argv)
{
    int port = 8080, prio = 35, opt;
    while ((opt = getopt(argc, argv, "p:P:h")) != -1) {
        if (opt == 'p') port = atoi(optarg);
        else if (opt == 'P') prio = atoi(optarg);
        else { fprintf(stderr, "usage: %s [-p port] [-P prio]\n", argv[0]); return opt == 'h' ? 0 : 1; }
    }
    vigil_log_init("vigil-dash", 0);
    signal(SIGPIPE, SIG_IGN);
    vigil_set_my_priority(SCHED_RR, prio);

    int ls = socket(AF_INET, SOCK_STREAM, 0);
    if (ls == -1) { vigil_log("socket: %s", strerror(errno)); return 1; }
    int one = 1;
    setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    struct sockaddr_in a;
    memset(&a, 0, sizeof a);
    a.sin_family = AF_INET;
    a.sin_port = htons((uint16_t)port);
    a.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(ls, (struct sockaddr *)&a, sizeof a) == -1 || listen(ls, 16) == -1) {
        vigil_log("bind/listen :%d: %s", port, strerror(errno));
        return 1;
    }
    vigil_log("dashboard on http://<target-ip>:%d/", port);
    for (;;) {
        int c = accept(ls, NULL, NULL);
        if (c == -1) { if (errno != EINTR) vigil_log("accept: %s", strerror(errno)); continue; }
        handle_client(c);
    }
}
