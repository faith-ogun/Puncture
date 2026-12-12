# Builds Puncture's QNX programs for the aarch64 QEMU target.
# Run inside the QNX build container with the SDP environment loaded
# (scripts/qnx-make.sh does this from the Mac).

CC      := qcc
TARGET  := -Vgcc_ntoaarch64le
CFLAGS  := $(TARGET) -std=gnu11 -O2 -g -Wall -Wextra -Werror=implicit-function-declaration -Iinclude -Icommon -Iguard -Iplanner
LDFLAGS := $(TARGET)
OUT     := build

PROGRAMS := $(OUT)/rm_force $(OUT)/rm_needle $(OUT)/guard $(OUT)/guardctl $(OUT)/planner $(OUT)/rm_smoke $(OUT)/secpol_probe

all: $(PROGRAMS)

$(OUT):
	mkdir -p $(OUT)

$(OUT)/link.o: common/link.c common/link.h | $(OUT)
	$(CC) $(CFLAGS) -c -o $@ $<

$(OUT)/rm_force: rm_force/rm_force.c $(OUT)/link.o include/puncture_dev.h | $(OUT)
	$(CC) $(CFLAGS) -o $@ rm_force/rm_force.c $(OUT)/link.o $(LDFLAGS) -lsocket

$(OUT)/rm_needle: rm_needle/rm_needle.c $(OUT)/link.o include/puncture_dev.h | $(OUT)
	$(CC) $(CFLAGS) -o $@ rm_needle/rm_needle.c $(OUT)/link.o $(LDFLAGS) -lsocket

$(OUT)/guard: guard/guard.c guard/rules.c guard/rules.h guard/detector.c guard/detector.h $(OUT)/link.o include/puncture_dev.h include/puncture_guard.h | $(OUT)
	$(CC) $(CFLAGS) -o $@ guard/guard.c guard/rules.c guard/detector.c $(OUT)/link.o $(LDFLAGS) -lsocket

$(OUT)/guardctl: guard/guardctl.c $(OUT)/link.o include/puncture_guard.h | $(OUT)
	$(CC) $(CFLAGS) -o $@ guard/guardctl.c $(OUT)/link.o $(LDFLAGS) -lsocket

$(OUT)/planner: planner/planner.c planner/pmodel.c planner/pmodel.h $(OUT)/link.o include/puncture_dev.h include/puncture_guard.h | $(OUT)
	$(CC) $(CFLAGS) -o $@ planner/planner.c planner/pmodel.c $(OUT)/link.o $(LDFLAGS) -lsocket -lm

$(OUT)/rm_smoke: tests/rm_smoke.c include/puncture_dev.h | $(OUT)
	$(CC) $(CFLAGS) -o $@ tests/rm_smoke.c $(LDFLAGS)

$(OUT)/secpol_probe: tests/secpol_probe.c | $(OUT)
	$(CC) $(CFLAGS) -o $@ tests/secpol_probe.c $(LDFLAGS)

# The detector's, the stop rules' and the planner model's tests run on the Mac (or any host)
# with its own compiler:
#     make -C qnx host-test
# The rules test also replays the rig's two 1 kOhm push recordings of 11 Dec 2026 through the
# rules (RIG_PUSHES; runs/ is not in the repository, so where they are missing the replay is
# skipped and the test says so).
# host-lib builds the planner model's code as a shared library, which
# ai/train_planner.py loads so that training computes the network's inputs
# with the same code as the planner on QNX.
HOSTCC ?= cc
RIG_PUSHES ?= ../runs/2026-12-11_190103_push.csv ../runs/2026-12-11_190321_push.csv ../runs/2026-12-12_123938_push.csv
host-test: host-lib
	mkdir -p $(OUT)/host
	$(HOSTCC) -std=gnu11 -O2 -Wall -Wextra -Iguard -o $(OUT)/host/detector_test tests/detector_test.c guard/detector.c -lm
	$(OUT)/host/detector_test
	$(HOSTCC) -std=gnu11 -O2 -Wall -Wextra -Iguard -o $(OUT)/host/rules_test tests/rules_test.c guard/rules.c guard/detector.c -lm
	$(OUT)/host/rules_test $(RIG_PUSHES)
	$(HOSTCC) -std=gnu11 -O2 -Wall -Wextra -Iplanner -o $(OUT)/host/pmodel_test tests/pmodel_test.c planner/pmodel.c -lm
	$(OUT)/host/pmodel_test

host-lib:
	mkdir -p $(OUT)/host
	$(HOSTCC) -std=gnu11 -O2 -Wall -Wextra -shared -fPIC -o $(OUT)/host/libpmodel.so planner/pmodel.c -lm

clean:
	rm -rf $(OUT)

.PHONY: all clean host-test host-lib
