# Copyright (c) 2026 Chirag Aggarwal
# SPDX-License-Identifier: Apache-2.0
#
# Vigil build.
#
#   QNX target (cross, with the SDP 8.0 environment sourced):
#     source ~/qnx800/qnxsdp-env.sh
#     make                         # aarch64le (Raspberry Pi 4/5)
#     make PLATFORM=x86_64         # QEMU / x86 targets
#     make HW_SAMPLES_REPO=../Raspberry-Pi-Hardware-Component-Samples   # + real motor/sonar
#
#   QNX Developer Desktop / self-hosted QNX: just `make`.
#
#   Development host (Linux/macOS), no QNX needed:
#     make host test               # unit tests of the portable core
#     make sim                     # closed-loop fault-injection experiment
#     make model                   # regenerate training data + retrain the network
#
#   Deploy to a target over ssh:
#     make deploy TARGET=qnxuser@<pi-ip>

PLATFORM      ?= aarch64le
BUILD_PROFILE ?= release
SANDBOX       ?= 1
OUT           := build/$(PLATFORM)-$(BUILD_PROFILE)
HOSTOUT       := build/host

# ---------------------------------------------------------------- toolchain --
ifneq ($(findstring qnx,$(MAKE_HOST)),)
  QNX_SELF_HOSTED := 1
  CC := clang
else ifeq ($(origin QNX_HOST),environment)
  CC := qcc -Vgcc_nto$(PLATFORM)
endif

CFLAGS_release := -O2
CFLAGS_debug   := -O0 -g
CFLAGS  := -std=gnu11 -Wall -Wextra -Wno-unused-parameter $(CFLAGS_$(BUILD_PROFILE)) \
           -Iinclude -Isrc/core -D_QNX_SOURCE
LDLIBS  := -lm
ifdef QNX_SELF_HOSTED
LDLIBS  += -lc
endif
ifeq ($(SANDBOX),0)
CFLAGS  += -DVIGIL_NO_SANDBOX
endif

# Optional real hardware support through QNX's rpi_gpio client library.
ifdef HW_SAMPLES_REPO
RPI_GPIO_LIB := $(HW_SAMPLES_REPO)/common/rpi_gpio/build/$(PLATFORM)-debug/librpi_gpio.a
CFLAGS  += -DVIGIL_HAVE_RPI_GPIO -I$(HW_SAMPLES_REPO)/common/rpi_gpio/public \
           -I$(HW_SAMPLES_REPO)/common/system/gpio
HWLIBS  := $(RPI_GPIO_LIB)
endif

CORE_SRC   := src/core/safety.c src/core/world.c src/core/nn.c src/core/policy.c src/core/histo.c
COMMON_SRC := src/common/qnx_util.c
CORE_OBJ   := $(patsubst %.c,$(OUT)/%.o,$(CORE_SRC) $(COMMON_SRC))

BINS := vigild perceptiond motord sonard vigilctl vigil-dash rtbench
TARGETS := $(addprefix $(OUT)/,$(BINS))

.PHONY: all qnx host test sim model embed deploy clean check-env
all: qnx

qnx: check-env $(TARGETS)
	@echo "built for $(PLATFORM): $(TARGETS)"

check-env:
ifndef QNX_SELF_HOSTED
ifneq ($(origin QNX_HOST),environment)
	@echo "QNX SDP environment not found. Run 'source <sdp>/qnxsdp-env.sh' first,"; \
	 echo "or use 'make host test' / 'make sim' to build the portable parts on this machine."; exit 1
endif
endif

$(OUT)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c -o $@ $<

$(OUT)/vigild: $(OUT)/src/vigild/main.o $(CORE_OBJ)
	$(CC) -o $@ $^ $(LDLIBS)

$(OUT)/perceptiond: $(OUT)/src/perceptiond/main.o $(CORE_OBJ)
	$(CC) -o $@ $^ $(LDLIBS)

$(OUT)/vigilctl: $(OUT)/src/vigilctl/main.o $(CORE_OBJ)
	$(CC) -o $@ $^ $(LDLIBS)

$(OUT)/vigil-dash: $(OUT)/src/vigil-dash/main.o $(CORE_OBJ)
	$(CC) -o $@ $^ $(LDLIBS) -lsocket

$(OUT)/motord: $(OUT)/src/motord/main.o $(OUT)/src/motord/backend_sim.o \
               $(OUT)/src/motord/backend_rpi.o $(CORE_OBJ) $(RPI_GPIO_LIB)
	$(CC) -o $@ $(filter %.o,$^) $(HWLIBS) $(LDLIBS) -lsecpol

$(OUT)/sonard: $(OUT)/src/sonard/main.o $(CORE_OBJ) $(RPI_GPIO_LIB)
	$(CC) -o $@ $(filter %.o,$^) $(HWLIBS) $(LDLIBS) -lsecpol

$(OUT)/rtbench: $(OUT)/src/rtbench/rtbench.o
	$(CC) -o $@ $^ $(LDLIBS)

ifdef HW_SAMPLES_REPO
$(RPI_GPIO_LIB):
	$(MAKE) -C $(HW_SAMPLES_REPO)/common/rpi_gpio PLATFORM=$(PLATFORM)
endif

$(OUT)/src/vigil-dash/main.o: src/vigil-dash/web_dashboard.h

# The dashboard is embedded in the binary; regenerate after editing web/.
embed: src/vigil-dash/web_dashboard.h
src/vigil-dash/web_dashboard.h: web/dashboard.html tools/embed.py
	python3 tools/embed.py $< $@ web_dashboard_html

# ---------------------------------------------------------------- host side --
HOSTCC     ?= cc
HOSTCFLAGS := -std=c11 -O2 -Wall -Wextra -Iinclude -Isrc/core -Itests

host: $(HOSTOUT)/test_vigil $(HOSTOUT)/closed_loop $(HOSTOUT)/gen_dataset $(HOSTOUT)/rtbench

$(HOSTOUT)/test_vigil: tests/test_main.c tests/nn_vectors.h $(CORE_SRC) src/core/model_weights.h
	@mkdir -p $(HOSTOUT)
	$(HOSTCC) $(HOSTCFLAGS) -o $@ tests/test_main.c $(CORE_SRC) -lm

$(HOSTOUT)/closed_loop: tools/closed_loop/closed_loop.c $(CORE_SRC) src/core/model_weights.h
	@mkdir -p $(HOSTOUT)
	$(HOSTCC) $(HOSTCFLAGS) -o $@ tools/closed_loop/closed_loop.c $(CORE_SRC) -lm

$(HOSTOUT)/gen_dataset: tools/gen_dataset/gen_dataset.c src/core/world.c src/core/policy.c
	@mkdir -p $(HOSTOUT)
	$(HOSTCC) $(HOSTCFLAGS) -o $@ $^ -lm

$(HOSTOUT)/rtbench: src/rtbench/rtbench.c
	@mkdir -p $(HOSTOUT)
	$(HOSTCC) -O2 -Wall -o $@ $< -lpthread

test: $(HOSTOUT)/test_vigil
	./$(HOSTOUT)/test_vigil

sim: $(HOSTOUT)/closed_loop
	./$(HOSTOUT)/closed_loop 10 2026 results/closed_loop.json | tee results/closed_loop.txt

model: $(HOSTOUT)/gen_dataset
	./$(HOSTOUT)/gen_dataset $(HOSTOUT)/train.bin 240000 1
	./$(HOSTOUT)/gen_dataset $(HOSTOUT)/val.bin 60000 99
	python3 tools/train/train.py --train $(HOSTOUT)/train.bin --val $(HOSTOUT)/val.bin \
	    --out src/core/model_weights.h --vectors tests/nn_vectors.h --metrics results/model_metrics.json

# ------------------------------------------------------------------- deploy --
TARGET_DIR ?= vigil
deploy:
	@test -n "$(TARGET)" || (echo "usage: make deploy TARGET=qnxuser@<target-ip>"; exit 1)
	ssh $(TARGET) "mkdir -p $(TARGET_DIR)"
	scp $(TARGETS) scripts/vigil-start.sh scripts/vigil-stop.sh scripts/bench.sh $(TARGET):$(TARGET_DIR)/
	@echo "on the target:  cd $(TARGET_DIR) && su -c ./vigil-start.sh" 

clean:
	rm -rf build
