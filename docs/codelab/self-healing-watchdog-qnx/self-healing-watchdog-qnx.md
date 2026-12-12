id: self-healing-watchdog-qnx
title: Build a Self-Healing Watchdog with QNX Message Passing
summary: Use named channels, timer pulses and kernel disconnect pulses to detect a crashed process instantly and restart it, the core pattern behind fault-tolerant QNX systems.
categories: Getting Started, Robotics
tags: intermediate
platforms: Raspberry Pi 5, QEMU
published: 2026-12-10
featured: false
status: draft
authors: <Your Name>
feedback_link: https://github.com/qnx/codelabs/issues

# Build a Self-Healing Watchdog with QNX Message Passing

## Overview
Duration: 3:00

On a microkernel, every driver and service is an ordinary process. One of those processes failing is therefore a normal event the rest of the system must handle, not a catastrophe. In this codelab you'll build the smallest useful version of that idea: a **supervisor** that watches a **worker** process, notices the instant it dies, and starts a new one.

You will not poll and you will not wait for a heartbeat timeout to detect the crash. The QNX kernel tells the supervisor directly.

### What you'll learn

* Publishing a channel by name with `name_attach()` and connecting with `name_open()`
* Synchronous messages with `MsgSend()` / `MsgReceive()` / `MsgReply()`
* Turning a timer into a **pulse** on your own channel
* Using `_NTO_CHF_DISCONNECT` so the kernel sends `_PULSE_CODE_DISCONNECT` when a client dies
* Restarting the worker with `posix_spawn()`

### What you'll need

* A QNX Everywhere license and QNX SDP 8.0
* A QNX 8.0 target: Raspberry Pi 5 with the quick-start image, or QEMU
* About 30 minutes

The full source is in `src/` next to this file.

## The design
Duration: 3:00

```
 worker ── MsgSend(heartbeat) every 20 ms ──►  supervisor
                                                ▲   ▲
               10 ms timer pulse ───────────────┘   │
   kernel: _PULSE_CODE_DISCONNECT (worker died) ────┘
```

The supervisor has **one thread and one channel**. Everything that can wake it arrives on that channel: heartbeat messages, its own timer ticks, and kernel notifications. That keeps the logic single-threaded and easy to reason about. There are no locks and no races.

Two different failure modes need two different detectors:

| Failure | Detected by |
|---|---|
| Worker **dies** (crash, `kill -9`, exits) | kernel disconnect pulse, immediately |
| Worker is **alive but stuck** | heartbeat deadline, checked on each timer pulse |

## Create a named channel
Duration: 5:00

```c
int chid = ChannelCreate(_NTO_CHF_DISCONNECT);
dispatch_t *dpp = dispatch_create_channel(chid, 0);
name_attach_t *att = name_attach(dpp, "codelab-supervisor", 0);
```

* `_NTO_CHF_DISCONNECT` asks the kernel to send us a pulse when *all* connections from a client process are gone.
* `name_attach()` normally creates its own channel. Handing it a dispatch handle built with `dispatch_create_channel()` makes it publish **our** channel, with **our** flags.
* The name appears as `/dev/name/local/codelab-supervisor`.

The worker connects by name. `name_open()` sends an `_IO_CONNECT` message, so the supervisor must reply to it:

```c
int coid = name_open("codelab-supervisor", 0);
```

## Exchange heartbeats
Duration: 5:00

Private message types must sit above `_IO_MAX` so they never collide with the I/O protocol:

```c
#define MSG_HEARTBEAT 0x7701
typedef struct { uint16_t type, subtype; uint32_t seq; } heartbeat_t;
```

Worker side:

```c
heartbeat_t hb = { MSG_HEARTBEAT, 0, seq };
MsgSend(coid, &hb, sizeof hb, NULL, 0);   /* blocks until the supervisor replies */
```

Supervisor side, in its receive loop:

```c
rcvid_t rcvid = MsgReceive(chid, &msg, sizeof msg, &info);
...
if (msg.type == _IO_CONNECT) { MsgReply(rcvid, EOK, NULL, 0); continue; }
if (msg.type == MSG_HEARTBEAT) {
    worker_scoid = info.scoid;            /* remember who the worker is */
    last_beat = now_ns();
    MsgReply(rcvid, EOK, NULL, 0);
}
```

`info.scoid` is the *server connection ID* of the sending process. We'll need it to recognise the worker's disconnect among those of other clients.

## Add a timer pulse
Duration: 4:00

Instead of a second thread or a signal handler, ask the kernel to deliver timer expirations as pulses on the same channel:

```c
int self = ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0);
struct sigevent ev;
SIGEV_PULSE_INIT(&ev, self, SIGEV_PULSE_PRIO_INHERIT, PULSE_TICK, 0);
timer_t tid;
struct itimerspec its = { { 0, 10000000 }, { 0, 10000000 } };   /* 10 ms */
timer_create(CLOCK_MONOTONIC, &ev, &tid);
timer_settime(tid, 0, &its, NULL);
```

`MsgReceive()` returns `0` for a pulse. On each tick, check the deadline:

```c
if (rcvid == 0 && msg.pulse.code == PULSE_TICK &&
    now_ns() - last_beat > DEADLINE_NS) {
    printf("worker missed its deadline\n");
}
```

## Detect the crash instantly
Duration: 5:00

This is the part QNX makes easy. When the worker process dies for any reason, even `kill -9`, the kernel closes its connections. Because our channel has `_NTO_CHF_DISCONNECT`, we receive a pulse:

```c
if (rcvid == 0 && msg.pulse.code == _PULSE_CODE_DISCONNECT) {
    if (msg.pulse.scoid == worker_scoid) {
        printf("kernel says worker is gone - restarting\n");
        waitpid(pid, NULL, 0);
        pid = start_worker(worker, crash_after);
    }
    ConnectDetach(msg.pulse.scoid);       /* always release the scoid */
}
```

Positive
: Always `ConnectDetach()` the scoid from a disconnect pulse, even for clients you don't care about. Until you do, the kernel keeps that server connection around.

## Restart the worker
Duration: 3:00

```c
static pid_t start_worker(const char *path, const char *crash_after)
{
    char *const argv[] = { (char *)path, (char *)crash_after, NULL };
    pid_t pid;
    posix_spawn(&pid, path, NULL, NULL, argv, environ);
    return pid;
}
```

The demo worker deliberately dereferences `NULL` after N heartbeats, so you'll see the cycle repeat.

## Build and run
Duration: 5:00

On your host, with the SDP environment sourced:

```bash
cd src
make                        # aarch64le; use PLATFORM=x86_64 for QEMU
scp supervisor worker qnxuser@<target-ip>:
```

On the target:

```bash
./supervisor ./worker 100
```

Output looks like this (PIDs and times will differ):

```
supervisor: started worker pid 401434
worker 401434: crashing now
supervisor: kernel says worker is gone (2304 us after its last heartbeat) - restarting
supervisor: started worker pid 413725
```

Try `kill -9` on the worker from another shell. You get the same instant restart. Try `kill -STOP` instead: the process is alive but stuck, so this time the **deadline** detector reports it.

## Make it real-time
Duration: 3:00

For a safety supervisor, two more lines matter:

```c
struct sched_param sp = { .sched_priority = 60 };
pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
int chid = ChannelCreate(_NTO_CHF_DISCONNECT | _NTO_CHF_FIXED_PRIORITY);
```

By default a QNX server thread temporarily takes on the priority of the client whose message it is handling (client-driven priority inheritance). That's ideal for drivers, but a supervisor must never drop to the priority of the thing it supervises. `_NTO_CHF_FIXED_PRIORITY` turns inheritance off for this channel.

## Next steps
Duration: 1:00

This pattern is the core of **Vigil**, a real-time guardian for AI-driven robots. There, the worker is a neural network proposing motor speeds, the supervisor checks every proposal at 1 kHz against an independent sensor, and a crash turns into a motor stop through exactly the disconnect pulse you just used. See the repository README.

Further reading:

* QNX 8.0 *Programmer's Guide*: Interprocess Communication
* `name_attach()`, `ChannelCreate()`, `MsgReceive()`, `procmgr_ability()` in the C Library Reference
