# Vigil: an emergency-braking guardian for AI driving stacks

**Let the AI drive. When it fails, the guardian brakes. Built on QNX 8.0.**

**Demo video (5 min, recorded live on the QNX 8.0 target):** https://youtu.be/wqZlKS38Dws

[![Vigil demo: a crash injected into the AI, motor stopped in 4.37 ms](https://img.youtube.com/vi/wqZlKS38Dws/maxresdefault.jpg)](https://youtu.be/wqZlKS38Dws)

Vigil puts a neural network in charge of a vehicle's speed and *assumes the network will fail*. A small, deterministic supervisor checks every decision at 1 kHz against an independent range sensor and the physics of braking, the way automatic emergency braking (AEB) backs up a driver. It learns that the AI process died **from the microkernel itself, in the same control tick**, and brings the vehicle to a safe stop. It holds the AI to a **CPU budget** enforced by the kernel, so a runaway model cannot starve anything else. Then it restarts the AI and eases back into motion.

The demonstration vehicle is a small wheeled platform: a closed-loop simulator, or a Raspberry Pi robot. The architecture is the one automotive safety standards call for when an unverified machine-learning component sits in a control path: a *doer* that may fail and a *checker* that may not.

**Platform:** QNX SDP 8.0 · `x86_64` (QEMU/KVM, measured) · `aarch64le` (Raspberry Pi 4/5) · **License:** Apache-2.0

![architecture](docs/img/architecture.png)

![dashboard](docs/img/dashboard.png)

---

## The problem

Driver-assistance and automated-driving stacks increasingly put a learned model in the control loop. Learned models fail in ways traditional code doesn't: the process segfaults, it hangs, it gets starved of CPU, it outputs `NaN`, or it confidently says "all clear" while something is in the way. On a general-purpose OS these failures usually surface as *latency*: a missed deadline, a stale command still applied to the motors.

The answer from safety engineering is the **Simplex architecture**. You let an unverified, high-performance controller (the AI) *propose* actions, and a small, verifiable checker *decides*. A Simplex checker is only as good as three guarantees from the OS underneath it:

1. **The checker always runs on time**, whatever the AI and the rest of the system are doing.
2. **A failing AI cannot corrupt, block or starve the checker, or anything else on the system.**
3. **The checker finds out immediately when the AI is gone.**

Those three guarantees are exactly what QNX's microkernel provides, which is why Vigil is built on it.

### Where it sits in an automotive safety argument

| Concept (ISO 26262 / ISO 21448) | How Vigil implements it |
|---|---|
| **Doer / checker**, the pattern behind ASIL decomposition (ISO 26262-9) | The AI (`perceptiond`) is the untrusted doer. The checker's decision module (`src/core/safety.c`) is small, OS-free C with 317 unit-test checks. |
| **Freedom from interference: spatial** | Separate processes with separate address spaces. The AI locks itself out of 8 privileges with `procmgr_ability()`: no spawning, no hardware I/O, no physical memory, no raising its priority. |
| **Freedom from interference: temporal** | The checker runs at SCHED_FIFO 60 on a fixed-priority channel. The AI runs under a **SCHED_SPORADIC budget** (10 ms of CPU per 50 ms) imposed by the checker from outside and re-imposed if the AI changes its own scheduling. |
| **Freedom from interference: communication** | Every proposal is validated: finite, in range, fresh, in sequence, from the current AI instance. |
| **Detection of software faults and transition to a safe state** | A crash or kill is reported by the kernel (`_PULSE_CODE_DISCONNECT`) within the same control tick; a hang or slowdown by deadline monitoring. The safe state is stopped. |
| **SOTIF triggering conditions** (ISO 21448): the model runs, but is wrong | An AI that misses the obstacle and asks for full speed is overruled by the checker's own sensor reading and braking physics. |
| **Defense in depth** | The motor driver has its own 50 ms watchdog in case the checker itself goes away. |

Vigil is not certified, and it runs on the general-purpose QNX SDP 8.0, not QNX OS for Safety. The table shows where each mechanism would sit in such a safety case.

## What Vigil does

| Process | Role | QNX mechanism |
|---|---|---|
| `perceptiond` | **The AI.** A 17→32→16→3 neural network classifies the last 0.8 s of range readings plus the vehicle's own speed as *clear / obstacle / closing* (a pedestrian walking toward the vehicle) and proposes a speed. Untrusted. | `MsgSend()` proposals at 20 Hz; runs under a SCHED_SPORADIC CPU budget set by vigild; fixed-priority channel; locks itself out of 8 abilities with `procmgr_ability()` |
| `vigild` | **The guardian.** Validates every proposal (finite, in range, fresh, sequenced), reads the sensor *itself*, and computes `final = min(AI, physics envelope, state cap)`. State machine: NOMINAL → DEGRADED → SAFE_STOP → RECOVERING. Spawns the AI under a CPU budget, restarts it, and if needed kills it. Re-imposes the budget if the AI changes its own scheduling. | One SCHED_FIFO 60 thread, one channel, one `MsgReceive()` loop; 1 kHz timer **pulse**; `_NTO_CHF_DISCONNECT` → instant `_PULSE_CODE_DISCONNECT` when the AI dies; `_NTO_CHF_FIXED_PRIORITY` so the AI's messages can't lower its priority; `posix_spawnattr_setschedpolicy(SCHED_SPORADIC)`, `SchedGet()` / `SchedSet()` on the AI's threads |
| `motord` | The drive motor as a **resource manager**: `/dev/vigil/motor0`. Has its *own* watchdog: no command for 50 ms → brake. | `secpol_resmgr_attach()` (a security policy can set its owner and mode), `devctl()`, `cat /dev/vigil/motor0`; FIFO 62 watchdog thread; priority-inheriting mutex |
| `sonard` | The forward range sensor as a **resource manager**: `/dev/vigil/sonar0`. HC-SR04 on a Pi, or a closed-loop world simulator. | Echo edges arrive as **pulses** and are timestamped by a FIFO 55 thread (1 ms of latency = 17 cm of error) |
| `vigil-dash` | Live web dashboard on the target, with buttons that break the AI. | Talks to everything with `MsgSend()` / `devctl()` like any other client |
| `vigilctl` | The same, from the shell: status, fault injection, CPU hog, A/B bypass. | |
| `rtbench` | Portable cyclictest-style latency benchmark, *one source* for QNX and Linux. | `clock_nanosleep(TIMER_ABSTIME)` at SCHED_FIFO |

### What you can break, and what happens

| Fault (button or `vigilctl fault …`) | What the AI does | How Vigil notices | What the vehicle does |
|---|---|---|---|
| **crash** | dereferences NULL → SIGSEGV | kernel `_PULSE_CODE_DISCONNECT` on vigild's channel, handled immediately (not at the next tick) | SAFE_STOP; AI restarted; after 1 s of healthy output, ramps back up |
| **kill** | `kill -9` | same | same |
| **hang** | spins forever at its own priority | its CPU budget runs out after 10 ms, and the kernel drops it to priority 2; output age > 120 ms → DEGRADED; > 250 ms → SAFE_STOP; silent for 1.5 s → vigild `SIGKILL`s it | stops, AI restarted |
| **escape** | switches itself to SCHED_FIFO to get out of its budget, then spins | vigild reads the AI's scheduling back 10 times a second and re-imposes SCHED_SPORADIC; then as for hang | stops, AI restarted |
| **slow** | each inference takes 4× its budget | output age crosses the soft deadline | DEGRADED: speed capped at 35 % of the envelope |
| **garbage** | `NaN`, `1.7`, `-0.4`, `inf`… | validation rejects them; 3 in a row → SAFE_STOP | never sees a bad value |
| **blind** | ignores the obstacle, asks for full speed (the SOTIF case) | its own sensor reading + braking physics: `v·t_react + v²/2a ≤ d − margin` | slows and stops short of the obstacle |
| **CPU hog** | busy + memcpy threads on *every core* at priority 15 starve the AI | deadline monitor | degrades gracefully; **vigild's 1 kHz loop is unaffected** |

---

## Results

### 1. Decision logic, closed loop (host simulation, reproducible with `make sim`)

The *same C files* that run in `vigild` and `perceptiond` (network, policy, safety module) driven against the world model for 10 simulated hours per run, with a random AI fault every 15 to 40 s:

![closed loop](docs/img/closed_loop.png)

| | AI drives the motor directly | With Vigil |
|---|---:|---:|
| Collisions, no faults (10 h) | 0 | 0 |
| Avg speed, no faults | 0.383 m/s | 0.381 m/s |
| **Collisions, 1,169 injected faults (10 h)** | **128** | **0** |
| Avg speed, with faults | 0.392 m/s | 0.312 m/s |
| Closest approach, with faults | 0.02 m (contact) | 0.24 m |

With no faults, Vigil costs nothing: the speed difference is 0.5 %. With faults, it trades some speed for zero collisions. Full output: [`results/closed_loop.txt`](results/closed_loop.txt).

### 2. The perception network

Trained with plain numpy on 240 k windows from the world model, validated on 60 k unseen ones: **99.2 % accuracy**; recall clear 99.2 %, obstacle 99.3 %, closing 99.1 % ([`results/model_metrics.json`](results/model_metrics.json)). The network compensates for ego-motion: the same shrinking distance reads as *closing* when the vehicle is stopped and as *obstacle* when the vehicle itself is moving (`tests/test_main.c: test_nn_behaviour`). The C inference matches numpy to within 1e-4 on golden vectors. These are simulation numbers; see *Limitations*.

### 3. On QNX 8.0, in a KVM virtual machine (measured on target)

> **Setup.** QNX 8.0.0 quick-start image (`x86pc x86_64`) and Ubuntu 24.04 (Linux 6.8) each booted in the same KVM guest configuration on an AWS `c7i-flex.large` (Intel Xeon 8488C, nested virtualization, 2 vCPU, 2 GB, `-cpu host`). The one difference: the QNX guest had Intel AMX masked (`-amx-tile,-amx-int8,-amx-bf16`), because with the full host CPU model the QNX 8.0 kernel stopped during boot; AMX is a matrix-math extension neither benchmark uses. One guest at a time on an otherwise idle host. Scripts: [`scripts/kvm/`](scripts/kvm/), [`scripts/measure.sh`](scripts/measure.sh), [`scripts/bench.sh`](scripts/bench.sh). Raw logs and CSVs: [`results/kvm/`](results/kvm/). This is a VM, not bare metal: nested virtualization adds noise, so treat maxima as upper bounds. How to reproduce: [`docs/MEASUREMENTS.md`](docs/MEASUREMENTS.md).

**Vigil on QNX**

| Measurement | Value |
|---|---|
| vigild 1 kHz loop period jitter, avg / max, idle (120 s, 119,987 ticks, 7 overruns) | `28.5 µs / 9.3 ms` |
| … with a CPU hog on every core at priority 15 (120 s, 119,758 ticks, 102 overruns) | `10.1 µs / 4.5 ms` |
| Crash (SIGSEGV) → motor stop acknowledged, median / max (19 runs, 2 sessions) | `4.34 ms / 5.43 ms` |
| Kill -9 → motor stop acknowledged, median / max (20 runs, 2 sessions) | `5.62 ms / 6.74 ms` |
| … of which: kernel disconnect pulse → motor acknowledged | `9–137 µs` |
| Hang / too slow / garbage output → motor limited (deadline-bound by design) | `94 / 85 / 86 ms` |
| Perception (17→32→16→3 MLP) inference | `4 µs` |

**The AI's CPU budget.** A SCHED_FIFO priority-5 `rtbench` task (a stand-in for any lower-priority real-time work) was pinned to each CPU while the AI misbehaved 3 times, with and without the budget ([`scripts/budget_ab.sh`](scripts/budget_ab.sh), raw data in [`results/kvm/qnx/ai_budget/`](results/kvm/qnx/ai_budget/)):

| AI fault | Budget | Worst delay of the priority-5 task | Wake-ups ≥ 10 ms late (of 24,000) |
|---|---|---:|---:|
| hang (spins at priority 10) | none | `559.7 ms` | 3,256 |
| hang | 10 ms / 50 ms | **`13.3 ms`** | 74 |
| escape (switches itself to SCHED_FIFO 10, spins) | none | `892.9 ms` | 2,901 |
| escape | 10 ms / 50 ms, re-imposed by vigild | **`49.9 ms`** | 213 |

A hung AI can take at most its budget; one that escapes its budget is put back within vigild's 100 ms check interval.

Crash and kill times run from the moment `vigilctl` injects the fault to the moment `motord` acknowledges the stop, so they include the kernel tearing down the dead process before it delivers `_PULSE_CODE_DISCONNECT`. That teardown is almost all of the 3–7 ms. Once the pulse arrives, the motor stop is acknowledged within 9–137 µs. A SIGKILL is not faster than a SIGSEGV: both wait for the same teardown. These are QNX-in-KVM numbers on a cloud instance with nested virtualization; Vigil has not been timed on bare-metal hardware. Raw data: [`measure_hog_faults.log`](results/kvm/qnx/measure_hog_faults.log) and [`faults_2026-12-13.log`](results/kvm/qnx/faults_2026-12-13.log). Under the CPU hog the AI is starved (as intended), Vigil drops to SAFE_STOP, kills and restarts it, and the supervisor's loop keeps its rate.

**rtbench, QNX 8.0 vs Linux 6.8, same VM, same load** (`SCHED_FIFO 60`, 1 ms period, 60 s each; Linux in its default `voluntary` and in `preempt=full` mode)

| Load | QNX 8.0 p99.999 / max | Linux voluntary p99.999 / max | Linux preempt=full p99.999 / max |
|---|---|---|---|
| idle | `1387 / 1388 µs` | `1076 / 1077 µs` | `859 / 859 µs` |
| every core busy, `SCHED_OTHER` | `4366 / 4367 µs` | `3497 / 3498 µs` | `6657 / 6657 µs` |
| every core busy, `SCHED_FIFO 50` | **`4291 / 4292 µs`** | `≥10000 / 50399 µs` | `≥10000 / 50708 µs` |

![rtbench under RT load](docs/img/latency_kvm_rtload.png)

Notes on interpretation:
* **QNX timer expiry is tick-aligned.** QNX 8.0 timers fire on the 1 ms system tick (and `ClockPeriod()` can no longer shorten it), while Linux uses high-resolution timers. rtbench's deadlines are not tick-aligned, so every QNX sample includes up to 1 ms of rounding: that is the cluster around 860 µs and why QNX's *average* (495–864 µs) is higher than Linux's (41–1320 µs). The rounding only *adds* to QNX's numbers. vigild's own loop is driven by a tick-aligned timer pulse, which is why its jitter (above) is tens of microseconds.
* **Under real-time load, Linux's worst case is 50 ms.** That is Linux's default RT throttling (`sched_rt_runtime_us = 950000`): when real-time threads use 95 % of a CPU, *all* of them, including the priority-60 one being measured, are paused for the remaining 50 ms of each second; about 4 % of Linux samples were ≥ 10 ms. QNX has no such throttle: priority 60 always preempts priority 50, and its worst case stayed at 4.3 ms. Linux can be configured otherwise (`sched_rt_runtime_us = -1`, PREEMPT_RT); these are both kernels' defaults.

---

## Evidence of QNX use

Every QNX-specific mechanism, and where to find it:

| QNX feature | Where |
|---|---|
| Native message passing: `MsgReceive` / `MsgReply` / `MsgError` server loop | `src/vigild/main.c`: `main()`, `handle_message()` |
| `MsgSend` clients | `src/perceptiond/main.c`: `frame()`; `src/vigilctl/main.c`; `src/vigil-dash/main.c` |
| Named channels: `name_attach` / `name_open` (`/dev/name/local/vigil`) | `src/vigild/main.c`: `main()`; `src/perceptiond/main.c`: `main()` |
| Custom channel flags `_NTO_CHF_FIXED_PRIORITY \| _NTO_CHF_DISCONNECT`, `dispatch_create_channel` | `src/vigild/main.c`: `main()`; `src/perceptiond/main.c`: `main()` |
| **SCHED_SPORADIC CPU budget** imposed at spawn (`posix_spawnattr_setschedpolicy`), observed with `SchedGet()`, restored with `SchedSet()` | `src/vigild/main.c`: `launcher_thread()`, `watch_ai_sched()` |
| Kernel **disconnect pulses** for instant crash detection | `src/vigild/main.c`: `handle_pulse()` |
| Timer → **pulse** delivery (`timer_create` + `SIGEV_PULSE_INIT`) | `src/common/qnx_util.c`: `vigil_pulse_timer()` |
| **Resource managers** (`iofunc`/`dispatch`/`secpol_resmgr_attach`, `devctl`, `read`) | `src/motord/main.c`, `src/sonard/main.c`: `io_devctl()`, `io_read()` |
| Custom `devctl` commands (`__DIOT`/`__DIOF`) | `include/vigil/qnx_util.h` |
| Client-driven priority inheritance across the whole message chain (vigild → motord → rpi_gpio) | `src/motord/backend_rpi.c` header comment |
| Priority-inheriting mutexes (`PTHREAD_PRIO_INHERIT`) | `src/motord/main.c`, `src/sonard/main.c`: `main()` |
| **Security policy**: `procmgr_ability()` deny + lock (spawn, fork, io, interrupt, mem_phys, pathspace, setuid, priority) | `src/perceptiond/main.c`: `sandbox()` |
| GPIO interrupt events as pulses on a private channel (`_NTO_CHF_PRIVATE`, `MsgReceivePulse`, `TimerTimeout`) | `src/sonard/main.c`: `hcsr04_thread()` |
| `ClockPeriod`, `mlockall`, SCHED_FIFO priorities | `src/common/qnx_util.c`, `src/vigild/main.c` |
| QNX `rpi_gpio` resource manager (DRV8833 PWM, HC-SR04) | `src/motord/backend_rpi.c`, `src/sonard/main.c` |
| QNX tooling: `qcc`, `waitfor`, `slay`, `/dev/name/local` | `Makefile`, `scripts/vigil-start.sh`, `scripts/vigil-stop.sh` |

---

## Build and run

**QNX version:** QNX SDP 8.0 (QNX Everywhere, non-commercial). **Targets:** Raspberry Pi 5 / 4 (`aarch64le`) with the QNX 8.0 quick-start image, or QEMU (`x86_64`). **Toolchain:** `qcc` from SDP 8.0 (cross), or `clang` on QNX Developer Desktop (self-hosted).

```bash
# 1. on your development host, with the SDP environment
source ~/qnx800/qnxsdp-env.sh
git clone https://github.com/Chirag-agg/vigil.git && cd vigil
make                      # -> build/aarch64le-release/{vigild,perceptiond,motord,sonard,vigilctl,vigil-dash,rtbench}
# make PLATFORM=x86_64    # for a QEMU target

# 2. copy to the target
make deploy TARGET=qnxuser@<pi-ip>

# 3. on the target
cd vigil
su -c ./vigil-start.sh    # simulator backends, no hardware needed
# open http://<pi-ip>:8080/  - or:
./vigilctl status -w
./vigilctl fault crash
./vigilctl kill
./vigilctl hog -t 20
cat /dev/vigil/motor0 /dev/vigil/sonar0
su -c ./vigil-stop.sh
```

**Real hardware (optional):** a Raspberry Pi with a DRV8833 motor driver on GPIO 18 (PWM, nSLEEP), GPIO 8/9/10/11 and an HC-SR04 on GPIO 13 (trigger) / 25 (echo). This is the [QNX hardware samples](https://github.com/qnx/Raspberry-Pi-Hardware-Component-Samples) pin-out, which matches a Pimoroni Trilobot.

```bash
git clone https://github.com/qnx/Raspberry-Pi-Hardware-Component-Samples ../Raspberry-Pi-Hardware-Component-Samples
make HW_SAMPLES_REPO=../Raspberry-Pi-Hardware-Component-Samples
su -c './vigil-start.sh rpi'
```

**No QNX at hand?** The portable core builds and runs anywhere:

```bash
make host test   # 317 unit-test checks: safety state machine, envelope physics, NN parity
make sim         # the 10-hour closed-loop fault-injection experiment
make model       # regenerate training data and retrain the network
```

## Repository layout

```
include/vigil/       wire formats (proto.h), safety module, NN, world model, QNX helpers
src/core/            portable, OS-free: safety.c (Simplex decision module), nn.c, policy.c,
                     world.c, model_weights.h (generated)
src/vigild/          the supervisor            src/perceptiond/   the AI
src/motord/          motor resource manager     src/sonard/        sensor resource manager
src/vigil-dash/      web dashboard server       src/vigilctl/      CLI / fault injection / load
src/rtbench/         QNX-vs-Linux latency benchmark
web/dashboard.html   the dashboard (embedded into vigil-dash at build time)
tools/               dataset generator, numpy trainer, closed-loop simulator, plotting
tests/               host unit tests
docs/                architecture, measurement procedure, codelab
```

## Design notes

* **Why a separate process per role?** On a microkernel, a process is the unit of fault containment. The AI can segfault, leak or spin without touching the supervisor's memory or its CPU budget.
* **Why does vigild read the sensor itself?** A checker that trusts the AI's idea of the world isn't a checker. The physics envelope comes from `/dev/vigil/sonar0` directly, and it accounts for the age of the reading.
* **Why a fixed-priority channel?** By default a QNX server inherits the priority of the client it is serving. That is right for motord (it should run at vigild's priority), but wrong for vigild, which must never drop to the AI's priority 10.
* **Why a CPU budget on the AI?** Priorities alone protect what runs *above* the AI. The budget also protects everything below it: a model stuck in a loop at priority 10 gets 10 ms of every 50 ms and then waits at priority 2. The budget is set by vigild, not by the AI, and vigild checks that it is still in place.
* **Pulse priorities.** Every timer pulse carries an explicit priority (`SIGEV_PULSE_INIT`), and both vigild and perceptiond receive on `_NTO_CHF_FIXED_PRIORITY` channels. Receiving a pulse therefore never changes a thread's priority: vigild stays at 60, and the AI's frame timer cannot lift a throttled AI back to full priority.
* **Defense in depth:** if vigild itself dies, motord's own watchdog brakes within 50 ms.

More in [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md).

## Limitations

* The network is small and trained on a simulated world. On real hardware the HC-SR04's noise and the motor's real dynamics differ from the model, so expect to retrain (`make model`, adapting `src/core/world.c`), or to see more DEGRADED time, before relying on it.
* Without wheel encoders, the real-hardware backend reports the *commanded* duty as "applied speed".
* vigild checks the AI's scheduling 10 times a second, on its first 8 threads. An AI that escapes its budget can run unbudgeted until the next check.
* Vigil demonstrates an architecture on a small vehicle. It is not a certified safety product.

## License

Apache-2.0. See [LICENSE](LICENSE).
