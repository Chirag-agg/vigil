# Vigil architecture

## 1. The Simplex pattern

```
             proposes                     decides                    acts
 perceptiond ────────► vigild (decision module) ────────► motord ────────► wheels
 (complex,             final = min(proposal,               (own watchdog)
  unverified)                  envelope(own sensor),
                               state cap)
```

* The **complex controller** (`perceptiond`) is allowed to be wrong, late or dead.
* The **safety controller** is a single line of arithmetic: the physics envelope. A vehicle moving at `v` with actuation latency `t` and guaranteed deceleration `a` stops within `v·t + v²/2a`. Vigil only allows speeds where that is less than `distance − margin`. The distance is corrected for the age of the reading.
* The **decision module** (`src/core/safety.c`) is pure: no I/O, no clock, no OS calls. Time is an input. That is what makes it exhaustively unit-testable on a host and simple to review.

## 2. State machine

```mermaid
stateDiagram-v2
    [*] --> BOOT
    BOOT --> RECOVERING: first valid proposal + sensor
    NOMINAL --> DEGRADED: output late (>120 ms) / one invalid output
    DEGRADED --> NOMINAL: healthy again
    NOMINAL --> SAFE_STOP: AI dead / >250 ms late / 3 invalid / sensor stale
    DEGRADED --> SAFE_STOP: same
    SAFE_STOP --> RECOVERING: healthy for 1 s
    RECOVERING --> NOMINAL: 1 s soft start (cap ramps 0→100 %)
    RECOVERING --> SAFE_STOP: any fault
```

| State | Motor gets |
|---|---|
| BOOT | 0 |
| NOMINAL | `min(AI, envelope)` |
| DEGRADED | `min(AI, 0.35 × envelope)` |
| SAFE_STOP | 0, brake |
| RECOVERING | `min(AI, envelope × ramp)` |

Speed increases are rate-limited (0.8/s). Decreases are never delayed.

## 3. Crash detection: milliseconds, not a timeout

```mermaid
sequenceDiagram
    participant P as perceptiond (prio 10)
    participant K as QNX microkernel
    participant V as vigild (prio 60)
    participant M as motord
    P->>V: MsgSend(PROPOSAL)   [scoid recorded]
    V-->>P: MsgReply(verdict)
    Note over P: SIGSEGV
    K->>V: _PULSE_CODE_DISCONNECT(scoid)
    V->>V: vigil_safety_on_perception_dead() + immediate control step
    V->>M: devctl(SET, speed 0, brake)
    M-->>V: reply after the brake is applied  (= reaction time)
    V->>V: launcher thread: waitpid() returns → posix_spawn new perceptiond
```

vigild's channel has `_NTO_CHF_DISCONNECT`. When the last connection from a client process goes away, for any reason, including SIGKILL, the kernel queues a disconnect pulse on that channel. vigild doesn't poll and doesn't wait for a heartbeat timeout. The deadline monitor exists only for failures where the process is still alive (hang, starvation, slowness).

Measured on QNX 8.0 in KVM, a crash is stopped 4.34 ms after injection (median of 19 runs, worst 5.43 ms) and a kill -9 5.62 ms after (median of 20, worst 6.74 ms). Most of that is the kernel tearing the process down before it queues the pulse. From the pulse to the motor's acknowledgement takes 9–137 µs. A heartbeat scheme would instead wait for a timeout of at least one missed period.

Reaction time is measured end to end. The tool that injects the fault first sends `VIGIL_MSG_MARK` carrying a `CLOCK_MONOTONIC` timestamp; vigild reports *detect* (first override) and *reaction* (motord's reply to the stop command) relative to that mark.

## 4. Priorities

| Thread | Policy / prio | Why |
|---|---|---|
| motord watchdog | FIFO 62 | must preempt everything that could stop commands from arriving |
| vigild control | FIFO 60 | the guarantee everything else relies on |
| sonard sensor thread | FIFO 55 | echo timestamps: 1 ms late = 17 cm wrong |
| motord / sonard resmgr threads | inherit from client | run at vigild's 60 when vigild calls, at 10 when the AI calls |
| vigil-dash | RR 35 | stays responsive during the CPU-hog demo |
| vigild launcher | RR 20 | restarting the AI is important, not urgent |
| CPU hog (demo) | FIFO 15 | above the AI, below everything safety-related |
| perceptiond | SPORADIC 10 → 2 | the AI gets what's left, and at most 10 ms per 50 ms at priority 10 |

vigild's channel is created with `_NTO_CHF_FIXED_PRIORITY` so a message from priority-10 perceptiond can't drop the supervisor to priority 10 while it handles the message. perceptiond also locks away `PROCMGR_AID_PRIORITY`, so it can't raise itself.

## 5. Sandboxing the AI

After it has opened its connections, `perceptiond` calls `procmgr_ability()` with `PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK` for both root and non-root domains for: `SPAWN`, `FORK`, `IO`, `INTERRUPT`, `MEM_PHYS`, `PATHSPACE`, `SETUID`, `PRIORITY`. A compromised or misbehaving model process can still *propose* speeds, which vigild filters anyway. It can't start processes, touch hardware, map physical memory, register paths, change user, or out-prioritize the supervisor. The dashboard shows how many abilities were locked.

### CPU budget

vigild spawns perceptiond with `posix_spawnattr_setschedpolicy(SCHED_SPORADIC)`: an initial budget of 10 ms per 50 ms replenishment period at priority 10, and priority 2 once the budget is spent (`vigild -b`, `-q`, `-l`). Normal inference takes microseconds, so the budget only matters when the AI misbehaves. perceptiond keeps the scheduling it inherits, and receives its frame pulses on a `_NTO_CHF_FIXED_PRIORITY` channel so a pulse cannot raise a throttled thread back to priority 10.

The AI can still call `pthread_setschedparam()` on itself. Ten times a second vigild reads the policy of the AI's threads back with `SchedGet()`; if any thread is no longer SCHED_SPORADIC, vigild restores the budget with `SchedSet()` and counts it. The `escape` fault exercises this: the AI switches itself to SCHED_FIFO and spins.

## 6. Messages and devices

* `include/vigil/proto.h` holds every wire format. Private message types start at `0x7601`, above `_IO_MAX`.
* `/dev/name/local/vigil`: PROPOSAL, STATUS, MARK, CONFIG (bypass, deadlines), RESET_STATS.
* `/dev/name/local/vigil-perception`: FAULT, INFO.
* `/dev/vigil/motor0`: `DCMD_VIGIL_MOTOR_SET`, `DCMD_VIGIL_MOTOR_GET`, `read()` → text.
* `/dev/vigil/sonar0`: `DCMD_VIGIL_SONAR_GET`, `DCMD_VIGIL_SONAR_SPAWN` (simulator), `read()` → text.

## 7. Measuring timing honestly

* vigild records **period jitter**: |actual interval between wake-ups − 1 ms|, into a fixed histogram (`<1, 1–2, 2–5 … ≥5000 µs`), plus the worst time spent inside one tick. Measuring between consecutive wake-ups makes it immune to drift between the kernel timer grid and `CLOCK_MONOTONIC`.
* `rtbench` measures **absolute wake-up latency** against `clock_nanosleep(TIMER_ABSTIME)` deadlines, cyclictest-style. The same source builds for QNX and Linux, so the comparison is fair: same board, same load, same code.
* `tools/closed_loop` measures the **decision logic** only. It says nothing about kernel timing, and the README says so.
