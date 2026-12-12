# Reproducing the measurements

This document describes how the on-target numbers in the README were produced
and how to reproduce them, either in KVM virtual machines (the published
results) or on a Raspberry Pi.

## 1. QNX 8.0 and Linux in KVM

Requirements: an x86_64 Linux host with `/dev/kvm`, and the QNX SDP 8.0
quick-start QEMU image (`qnx_sdp8.0_qemu_quickstart_*.tar.gz.N`). The
published results used an AWS `c7i-flex.large` instance launched with
*Nested virtualization: Enable*.

```sh
./scripts/kvm/host-setup.sh ~/qnx-src   # installs QEMU, unpacks the QNX image, prepares an Ubuntu 24.04 guest
./scripts/kvm/run-vm.sh qnx             # ssh -p 2222 qnxuser@localhost
./scripts/kvm/run-vm.sh linux           # ssh -p 2223 -i ~/vigil-kvm/guest_key ubuntu@localhost
./scripts/kvm/run-vm.sh stop
```

Run one guest at a time. Both use the same machine options (`-cpu host`,
2 vCPU, 2 GB); the QNX guest masks Intel AMX, without which the QNX 8.0
kernel does not boot on Sapphire Rapids hosts.

**On the QNX guest**, copy `build/x86_64-release/*` and `scripts/*.sh`, then:

```sh
sudo ./vigil-start.sh
sudo nohup ./measure.sh 120 10 > measure.log &   # jitter (idle, CPU hog) and 10x crash / kill
sudo ./vigil-stop.sh
sudo ./bench.sh 60 "QNX 8.0 (KVM)"               # rtbench: idle, SCHED_OTHER load, SCHED_FIFO load
```

`measure.sh` runs detached because the CPU-hog phase deliberately starves
everything below priority 15, including `sshd`.

**On the Linux guest**, build rtbench from the same source and run the same
script:

```sh
gcc -O2 -o rtbench src/rtbench/rtbench.c -lpthread -lm
sudo ./bench.sh 60 "Linux $(uname -r)"
echo full | sudo tee /sys/kernel/debug/sched/preempt   # optional: repeat with full preemption
```

**AI CPU budget**, with Vigil running on the QNX guest:

```sh
sudo ./budget_ab.sh budget-hang hang 3
sudo ./budget_ab.sh budget-escape escape 3
sudo ./vigil-stop.sh; sudo env VIGILD_ARGS="-b 0" ./vigil-start.sh   # no budget
sudo ./budget_ab.sh nobudget-hang hang 3
sudo ./budget_ab.sh nobudget-escape escape 3
```

## 2. QNX 8.0 vs Linux on a Raspberry Pi

The same scripts work on a Raspberry Pi 4/5: run section 1's QNX steps on the
QNX 8.0 quick-start image, then boot Raspberry Pi OS on the same board and run
the Linux steps. Record whether the Linux kernel is stock or `PREEMPT_RT`.

## 3. Individual measurements

**Supervisor jitter.** `vigilctl reset`, wait, then `vigilctl status` reports
the 1 kHz loop's period jitter (average, maximum, histogram) and overruns.
`vigilctl hog -t 120` saturates every core at priority 15 for the loaded case.

**Fault reaction.** Each command below prints the time from fault to
detection and to the motor's acknowledgement of the stop:

```sh
./vigilctl fault crash          # SIGSEGV in perceptiond
./vigilctl kill                 # SIGKILL
./vigilctl fault garbage        # NaN / out-of-range output
./vigilctl fault hang           # bounded by the hard deadline by design
./vigilctl fault clear
```

Crash and kill are detected through the kernel's disconnect pulse; hang and
slow are bounded by the configured deadlines.

**Plots.**

```sh
python3 tools/plot_latency.py results/kvm/qnx/rtbench_QNX_rtload.csv \
    results/kvm/linux-voluntary/rtbench_Linux_rtload.csv -o latency.png -t "RT load"
```

## 4. Closed-loop simulation

```sh
make sim && python3 tools/plot_closed_loop.py
```

## Raw data

| File | Contents |
|---|---|
| `results/kvm/qnx/measure_idle.log` | vigild jitter, idle, 120 s |
| `results/kvm/qnx/measure_hog_faults.log` | vigild jitter under CPU hog; crash, kill, garbage, hang, slow reactions |
| `results/kvm/qnx/vigild.log` | supervisor log for the same session |
| `results/kvm/qnx/rtbench.log`, `rtbench_QNX_*.csv` | rtbench on QNX 8.0 |
| `results/kvm/qnx/ai_budget/` | priority-5 rtbench tasks during AI hang / escape, with and without the CPU budget |
| `results/kvm/linux-voluntary/`, `linux-preempt-full/` | rtbench on Linux 6.8 in both preemption modes |
| `results/closed_loop.txt`, `closed_loop.json` | 10-hour closed-loop simulation |
| `results/model_metrics.json` | perception network validation metrics |
