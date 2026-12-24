# SPDX-License-Identifier: GPL-2.0
# Copyright (c) 2026 Heeseung Jo, AngryOvO
# ROSE kernel module build
#
#   make            # build rose_core.ko (and rose_dmatest.ko) against the running kernel
#   make POISON=1   # same, with freed payload pages filled with a poison byte
#   make dmatest    # the above plus the userspace driver for the IOMMU probe
#   make tests      # test_dmabuf, test_multirel, test_owner (run with sudo)
#   make bench      # bench_dmabuf, bench_v4l2
#   make clean
#
# The header rose_ioctl.h lives in this directory and is the single source of
# truth for the kernel/userspace contract (rmw_rose_cpp symlinks to it).

obj-m += rose_core.o
obj-m += rose_dmatest.o
obj-m += rose_cp210x.o

# make POISON=1 fills every freed payload page with 0x5A so a stale reader fails
# deterministically instead of passing by luck (run_stress_poison.sh). Debug
# only: it adds a memset per freed page to every measurement.
ifeq ($(POISON),1)
ccflags-y += -DROSE_DEBUG_POISON
endif

KDIR ?= /lib/modules/$(shell uname -r)/build
PWD  := $(shell pwd)

all:
	$(MAKE) -C $(KDIR) M=$(PWD) modules

# rose_dmatest answers what vivid cannot: does a device genuinely behind an IOMMU accept
# the arena's scattered pages as one contiguous buffer? See rose_dmatest.c.
dmatest: all rose_dmatest_tool

rose_dmatest_tool: rose_dmatest_tool.c rose_dmatest.h rose_ioctl.h
	$(CC) -O2 -Wall -Wextra -I. $< -o $@

TESTS = test_dmabuf test_multirel test_owner test_query test_types test_fence test_graph test_reader_export test_watch test_lapped test_huge test_release test_mirror test_vine
BENCH = bench_dmabuf bench_v4l2

tests: $(TESTS)
bench: $(BENCH)

# rose_vine keeps this host's links to other hosts up (see rose_vine_tool.c).
vine: rose_vine
rose_vine: rose_vine_tool.c rose_ioctl.h
	$(CC) -O2 -Wall -Wextra -I. $< -o $@

$(TESTS) $(BENCH): %: %.c rose_ioctl.h
	$(CC) -O2 -Wall -I. $< -o $@

clean:
	$(MAKE) -C $(KDIR) M=$(PWD) clean
	rm -f rose_dmatest_tool rose_vine $(TESTS) $(BENCH)

.PHONY: all dmatest tests bench vine clean
