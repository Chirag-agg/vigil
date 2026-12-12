#!/bin/sh
# Copyright (c) 2026 Chirag Aggarwal
# SPDX-License-Identifier: Apache-2.0
#
# Prepare an x86_64 Linux host with KVM (e.g. an AWS c7i-flex/c8i instance
# launched with nested virtualization enabled) to run QNX 8.0 and Ubuntu
# side by side in identical KVM guests.
#
#   ./host-setup.sh <dir-with-qnx_sdp8.0_qemu_quickstart_*.tar.gz.N>
#
# The QNX quick-start image is NOT redistributed here: download it yourself
# from QNX Everywhere and copy it to the host.

set -e
SRC=${1:?usage: host-setup.sh <dir with qnx_sdp8.0_qemu_quickstart_*.tar.gz.N>}
WORK=${WORK:-$HOME/vigil-kvm}
mkdir -p "$WORK"

[ -c /dev/kvm ] || { echo "no /dev/kvm: enable nested virtualization on the instance"; exit 1; }

sudo apt-get update -q
sudo apt-get install -y -q qemu-system-x86 qemu-utils cloud-image-utils sshpass gcc make

# QNX image: the archive holds a 50 GB raw disk that is mostly zeros, so
# write it sparse (only ~5 GB is allocated).
cd "$WORK"
if [ ! -f qemu/output/disk-qemu ]; then
    cat "$SRC"/qnx_sdp8.0_qemu_quickstart_*.tar.gz.* | tar xzf - --exclude=qemu/output/disk-qemu
    cat "$SRC"/qnx_sdp8.0_qemu_quickstart_*.tar.gz.* | tar xzOf - qemu/output/disk-qemu |
        dd of=qemu/output/disk-qemu bs=1M conv=sparse status=progress
    truncate -s 50826834432 qemu/output/disk-qemu
fi
du -h qemu/output/disk-qemu

# Ubuntu 24.04 guest with the same QEMU machine options.
if [ ! -f noble.img ]; then
    curl -fL -o noble-base.img \
        https://cloud-images.ubuntu.com/noble/current/noble-server-cloudimg-amd64.img
    qemu-img create -f qcow2 -F qcow2 -b noble-base.img noble.img 10G
fi
[ -f guest_key ] || ssh-keygen -q -t ed25519 -N '' -f guest_key
cat > user-data <<EOF
#cloud-config
users:
  - name: ubuntu
    sudo: ALL=(ALL) NOPASSWD:ALL
    ssh_authorized_keys: [$(cat guest_key.pub)]
EOF
echo "instance-id: vigil-linux" > meta-data
cloud-localds seed.img user-data meta-data

echo "ready in $WORK"
