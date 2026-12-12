#!/bin/sh
# Copyright (c) 2026 Chirag Aggarwal
# SPDX-License-Identifier: Apache-2.0
#
# Boot QNX 8.0 or Ubuntu 24.04 in a KVM guest. Both guests get the same
# virtual machine: KVM, host CPU model, the same vCPU count and RAM.
#
#   ./run-vm.sh qnx      ssh -p 2222 qnxuser@localhost   (dashboard on :8080)
#   ./run-vm.sh linux    ssh -p 2223 -i guest_key ubuntu@localhost
#   ./run-vm.sh stop
#
# SMP / MEM / CPU can be overridden from the environment.

WORK=${WORK:-$HOME/vigil-kvm}
SMP=${SMP:-$(nproc)}
MEM=${MEM:-2G}
# QNX 8.0 stops during boot with the full model of recent Xeons; masking
# Intel AMX fixes it (and does not matter to the benchmarks).
CPU=${CPU:-host,-amx-tile,-amx-int8,-amx-bf16}
cd "$WORK" || exit 1

common="-enable-kvm -cpu $CPU -smp $SMP -m $MEM -display none -daemonize"

case "$1" in
qnx)
    exec qemu-system-x86_64 $common -pidfile qnx.pid \
        -serial file:qnx-serial.log \
        -kernel qemu/output/ifs.bin \
        -drive file=qemu/output/disk-qemu.vmdk,if=ide,id=drv0 \
        -netdev user,id=net0,hostfwd=tcp:127.0.0.1:2222-:22,hostfwd=tcp:127.0.0.1:8080-:8080 \
        -device virtio-net-pci,netdev=net0 \
        -object rng-random,filename=/dev/urandom,id=rng0 -device virtio-rng-pci,rng=rng0
    ;;
linux)
    exec qemu-system-x86_64 $common -pidfile linux.pid \
        -serial file:linux-serial.log \
        -drive file=noble.img,if=virtio \
        -drive file=seed.img,if=virtio,format=raw \
        -netdev user,id=net0,hostfwd=tcp:127.0.0.1:2223-:22 \
        -device virtio-net-pci,netdev=net0 \
        -object rng-random,filename=/dev/urandom,id=rng0 -device virtio-rng-pci,rng=rng0
    ;;
stop)
    for p in qnx.pid linux.pid; do
        [ -f "$p" ] && kill "$(cat "$p")" 2>/dev/null && rm -f "$p"
    done
    ;;
*)
    echo "usage: $0 qnx|linux|stop"; exit 1 ;;
esac
