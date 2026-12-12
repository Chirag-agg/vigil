# Cross-compile with the QNX SDP 8.0 environment sourced:
#   make            (aarch64le, e.g. Raspberry Pi)
#   make PLATFORM=x86_64
PLATFORM ?= aarch64le
CC := qcc -Vgcc_nto$(PLATFORM)
ifneq ($(findstring qnx,$(MAKE_HOST)),)
CC := clang
endif
all: supervisor worker
supervisor: supervisor.c
	$(CC) -O2 -Wall -o $@ $<
worker: worker.c
	$(CC) -O2 -Wall -o $@ $<
clean:
	rm -f supervisor worker
