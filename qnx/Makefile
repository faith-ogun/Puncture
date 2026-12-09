# Builds Puncture's QNX programs for the aarch64 QEMU target.
# Run inside the QNX build container with the SDP environment loaded
# (scripts/qnx-make.sh does this from the Mac).

CC      := qcc
TARGET  := -Vgcc_ntoaarch64le
CFLAGS  := $(TARGET) -std=gnu11 -O2 -g -Wall -Wextra -Werror=implicit-function-declaration -Iinclude -Icommon -Iguard
LDFLAGS := $(TARGET)
OUT     := build

PROGRAMS := $(OUT)/rm_force $(OUT)/rm_needle $(OUT)/guard $(OUT)/guardctl $(OUT)/rm_smoke

all: $(PROGRAMS)

$(OUT):
	mkdir -p $(OUT)

$(OUT)/link.o: common/link.c common/link.h | $(OUT)
	$(CC) $(CFLAGS) -c -o $@ $<

$(OUT)/rm_force: rm_force/rm_force.c $(OUT)/link.o include/puncture_dev.h | $(OUT)
	$(CC) $(CFLAGS) -o $@ rm_force/rm_force.c $(OUT)/link.o $(LDFLAGS) -lsocket

$(OUT)/rm_needle: rm_needle/rm_needle.c $(OUT)/link.o include/puncture_dev.h | $(OUT)
	$(CC) $(CFLAGS) -o $@ rm_needle/rm_needle.c $(OUT)/link.o $(LDFLAGS) -lsocket

$(OUT)/guard: guard/guard.c guard/detector.c guard/detector.h $(OUT)/link.o include/puncture_dev.h include/puncture_guard.h | $(OUT)
	$(CC) $(CFLAGS) -o $@ guard/guard.c guard/detector.c $(OUT)/link.o $(LDFLAGS) -lsocket

$(OUT)/guardctl: guard/guardctl.c $(OUT)/link.o include/puncture_guard.h | $(OUT)
	$(CC) $(CFLAGS) -o $@ guard/guardctl.c $(OUT)/link.o $(LDFLAGS) -lsocket

$(OUT)/rm_smoke: tests/rm_smoke.c include/puncture_dev.h | $(OUT)
	$(CC) $(CFLAGS) -o $@ tests/rm_smoke.c $(LDFLAGS)

# The detector's tests run on the Mac (or any host) with its own compiler:
#     make -C qnx host-test
HOSTCC ?= cc
host-test:
	mkdir -p $(OUT)/host
	$(HOSTCC) -std=gnu11 -O2 -Wall -Wextra -Iguard -o $(OUT)/host/detector_test tests/detector_test.c guard/detector.c -lm
	$(OUT)/host/detector_test

clean:
	rm -rf $(OUT)

.PHONY: all clean host-test
