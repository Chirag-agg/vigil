/*
 * Copyright (c) 2026 Chirag Aggarwal
 * SPDX-License-Identifier: Apache-2.0
 *
 * vigil/proto.h - wire formats shared by every Vigil process.
 *
 * Everything here is plain C (no QNX headers) so that the same structs can
 * be unit-tested on a development host. The QNX-specific transport for these
 * structs is native message passing (MsgSend/MsgReceive/MsgReply) and
 * resource-manager devctl() calls - see vigil/qnx_devctl.h.
 */
#ifndef VIGIL_PROTO_H
#define VIGIL_PROTO_H

#include <stdint.h>

/* ---- Names registered with name_attach() (appear under /dev/name/local) -- */
#define VIGIL_NAME              "vigil"             /* the safety supervisor */
#define VIGIL_PERCEPTION_NAME   "vigil-perception"  /* the AI process        */

/* ---- Resource manager paths --------------------------------------------- */
#define VIGIL_MOTOR_PATH        "/dev/vigil/motor0"
#define VIGIL_SONAR_PATH        "/dev/vigil/sonar0"

/*
 * Private message types. QNX reserves 0x0000.._IO_MAX for the I/O protocol
 * (_IO_MAX is 0x1ff); private messages must use values above that.
 */
#define VIGIL_MSG_BASE          0x7600u

enum vigil_msg_type {
    VIGIL_MSG_PROPOSAL = VIGIL_MSG_BASE + 1, /* perceptiond -> vigild      */
    VIGIL_MSG_STATUS,                        /* any         -> vigild      */
    VIGIL_MSG_MARK,                          /* tools       -> vigild      */
    VIGIL_MSG_CONFIG,                        /* tools       -> vigild      */
    VIGIL_MSG_RESET_STATS,                   /* tools       -> vigild      */
    PERC_MSG_FAULT,                          /* tools       -> perceptiond */
    PERC_MSG_INFO                            /* tools       -> perceptiond */
};

/* Every private message starts with this 4-byte header (same layout as the
 * first two fields of struct _io_msg / io header, so the resmgr/dispatch
 * layers and our own MsgReceive loops can both look at hdr.type). */
typedef struct {
    uint16_t type;
    uint16_t subtype;
} vigil_hdr_t;

/* ---- Perception classes (output of the neural network) ------------------ */
enum vigil_class {
    VIGIL_CLS_CLEAR    = 0,   /* nothing relevant ahead                     */
    VIGIL_CLS_OBSTACLE = 1,   /* something ahead, not moving toward us      */
    VIGIL_CLS_CLOSING  = 2,   /* something moving toward us (e.g. a person) */
    VIGIL_CLS_COUNT
};

/* ---- Supervisor states -------------------------------------------------- */
typedef enum {
    VS_BOOT = 0,
    VS_NOMINAL,
    VS_DEGRADED,
    VS_SAFE_STOP,
    VS_RECOVERING,
    VS_COUNT
} vigil_state_t;

/* Why the supervisor is in its current state / did its last intervention. */
typedef enum {
    VR_NONE = 0,
    VR_STARTUP,
    VR_PERCEPTION_DEAD,   /* kernel told us the AI process vanished        */
    VR_DEADLINE_SOFT,     /* AI output is late                             */
    VR_DEADLINE_HARD,     /* AI output is very late (hung / starved)       */
    VR_INVALID_OUTPUT,    /* AI produced NaN / out-of-range / replayed seq */
    VR_SENSOR_STALE,      /* the independent distance sensor went quiet    */
    VR_ENVELOPE,          /* AI asked for more speed than physics allows   */
    VR_RECOVERED,
    VR_BYPASS,            /* guardian disabled by the operator (demo A/B)  */
    VR_COUNT
} vigil_reason_t;

/* ---- perceptiond -> vigild: a speed proposal ----------------------------- */
typedef struct {
    vigil_hdr_t hdr;          /* type = VIGIL_MSG_PROPOSAL                  */
    uint32_t    seq;          /* strictly increasing per perceptiond life  */
    uint32_t    boot_id;      /* random per perceptiond start               */
    uint64_t    t_sensor_ns;  /* CLOCK_MONOTONIC time of newest input       */
    uint64_t    t_sent_ns;    /* CLOCK_MONOTONIC time this was sent         */
    float       speed;        /* proposed speed, fraction of vmax [0..1]   */
    float       confidence;   /* max softmax probability [0..1]            */
    float       dist_m;       /* distance the AI based its decision on     */
    float       infer_us;     /* inference wall time                        */
    float       probs[VIGIL_CLS_COUNT];
    uint8_t     cls;          /* enum vigil_class                           */
    uint8_t     fault;        /* currently injected fault (enum vigil_fault)*/
    uint8_t     pad[2];
} vigil_proposal_t;

typedef struct {
    uint8_t  state;           /* vigil_state_t                              */
    uint8_t  reason;          /* vigil_reason_t                             */
    uint8_t  accepted;        /* 1 if the proposal passed validation        */
    uint8_t  pad;
    float    final_speed;     /* what actually goes to the motor            */
    float    applied_speed;   /* motor feedback (used as an NN input)       */
} vigil_proposal_reply_t;

/* ---- Fault injection ----------------------------------------------------- */
enum vigil_fault {
    VF_NONE = 0,
    VF_CRASH,     /* perceptiond segfaults                                   */
    VF_HANG,      /* perceptiond spins forever in its loop (100% CPU)        */
    VF_GARBAGE,   /* perceptiond emits NaN / out-of-range / full-speed junk  */
    VF_SLOW,      /* each inference takes ~4x its deadline                   */
    VF_BLIND,     /* AI ignores the obstacle and asks for full speed         */
    VF_KILL,      /* (tool side) SIGKILL the AI process                      */
    VF_ESCAPE,    /* AI switches itself to SCHED_FIFO to escape its CPU
                     budget, then spins                                       */
    VF_COUNT
};

typedef struct {
    vigil_hdr_t hdr;          /* type = PERC_MSG_FAULT                       */
    uint32_t    fault;        /* enum vigil_fault                            */
    uint32_t    pad;
} perc_fault_msg_t;

typedef struct {
    int32_t  pid;
    uint32_t boot_id;
    uint32_t seq;
    uint32_t fault;
    uint32_t sandboxed;       /* number of abilities successfully locked     */
    uint32_t pad;
} perc_info_reply_t;

/* ---- tools -> vigild: timestamp a fault injection for reaction timing --- */
typedef struct {
    vigil_hdr_t hdr;          /* type = VIGIL_MSG_MARK                       */
    uint32_t    fault;        /* enum vigil_fault being injected             */
    uint32_t    pad;
    uint64_t    t_inject_ns;  /* CLOCK_MONOTONIC (system-wide on QNX)        */
} vigil_mark_msg_t;

/* ---- tools -> vigild: runtime configuration ------------------------------ */
enum vigil_config_key {
    VCFG_BYPASS = 1,          /* value: 0/1                                  */
    VCFG_SOFT_DEADLINE_MS,
    VCFG_HARD_DEADLINE_MS
};

typedef struct {
    vigil_hdr_t hdr;          /* type = VIGIL_MSG_CONFIG                     */
    uint32_t    key;
    float       value;
} vigil_config_msg_t;

/* ---- vigild status snapshot ---------------------------------------------- */
#define VIGIL_HIST_BUCKETS 12
/* Upper bounds (microseconds) of each control-loop jitter bucket; the last
 * bucket is open-ended. Kept in sync with vigil_hist_bounds_us in histo.c. */
#define VIGIL_HIST_BOUNDS_US { 1, 2, 5, 10, 20, 50, 100, 200, 500, 1000, 5000, 0 }

typedef struct {
    vigil_hdr_t hdr;          /* type = VIGIL_MSG_STATUS (request)           */
} vigil_status_req_t;

typedef struct {
    uint8_t  state;
    uint8_t  reason;
    uint8_t  bypass;
    uint8_t  perception_alive;
    uint8_t  cls;
    uint8_t  last_fault;      /* enum vigil_fault of the last MARK           */
    uint8_t  perception_fault;
    uint8_t  pad;

    int32_t  perception_pid;
    uint32_t perception_restarts;
    uint32_t period_us;
    int32_t  priority;

    float    proposed_speed;
    float    final_speed;
    float    envelope_speed;
    float    distance_m;
    float    confidence;
    float    proposal_age_ms;
    float    infer_us;
    float    soft_deadline_ms;
    float    hard_deadline_ms;

    float    jitter_max_us;
    float    jitter_avg_us;
    float    last_detect_us;  /* fault injected -> supervisor noticed        */
    float    last_reaction_us;/* fault injected -> motor acknowledged stop   */
    float    loop_work_max_us;/* worst time spent inside one tick            */

    uint64_t ticks;
    uint64_t uptime_ns;
    uint32_t overruns;        /* ticks that started > 1 period late          */
    uint32_t interventions;   /* ticks where guardian lowered the AI command */
    uint32_t rejects;         /* proposals rejected as invalid               */
    uint32_t safe_stops;      /* entries into SAFE_STOP                      */
    uint32_t proposals;       /* proposals received                          */
    uint32_t motor_errors;    /* failed devctl() to the motor                */

    /* The AI's CPU budget (SCHED_SPORADIC, imposed by vigild) */
    uint32_t ai_budget_us;    /* execution budget per replenishment period   */
    uint32_t ai_period_us;    /* replenishment period (0 = no budget)        */
    int32_t  ai_policy;       /* the AI thread's policy as last observed     */
    int32_t  ai_prio;         /* its current priority (drops when throttled) */
    int32_t  ai_low_prio;     /* priority it drops to once the budget is spent */
    uint32_t ai_throttled;    /* 10 Hz samples that found it throttled       */
    uint32_t ai_repairs;      /* times the AI changed its own scheduling and
                                 vigild re-imposed the budget                */
    uint32_t pad2;

    uint32_t jitter_hist[VIGIL_HIST_BUCKETS];
} vigil_status_t;

/* ---- Motor resource manager payloads (devctl) ---------------------------- */
typedef struct {
    float    speed;           /* [0..1] fraction of vmax                    */
    uint32_t brake;           /* 1 = emergency stop (overrides speed)       */
    uint32_t seq;
    uint32_t pad;
} vigil_motor_cmd_t;

typedef struct {
    float    commanded;       /* last speed command received                */
    float    applied;         /* speed actually applied (after ramp/brake)  */
    uint64_t t_last_cmd_ns;
    uint64_t t_ack_ns;        /* when the last command was applied          */
    uint32_t commands;
    uint32_t watchdog_trips;  /* stopped because commands stopped arriving  */
    uint32_t estops;
    uint32_t braking;
    char     backend[16];
} vigil_motor_state_t;

/* ---- Sonar resource manager payloads (devctl) ---------------------------- */
typedef struct {
    float    distance_m;      /* last valid reading                          */
    uint32_t valid;           /* 0 if no valid reading yet / sensor timeout  */
    uint64_t t_sample_ns;     /* CLOCK_MONOTONIC of the reading              */
    uint32_t seq;
    uint32_t collisions;      /* simulator only: times the robot hit it     */
    float    truth_closing_mps; /* simulator only: ground truth, for UI     */
    uint32_t sim;             /* 1 if simulated                              */
    char     backend[16];
} vigil_sonar_reading_t;

typedef struct {
    float    distance_m;      /* where the new obstacle appears              */
    float    speed_mps;       /* + = moving toward the robot                 */
} vigil_sonar_spawn_t;

#endif /* VIGIL_PROTO_H */
