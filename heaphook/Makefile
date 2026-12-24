# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
# Copyright (c) 2026 Heeseung Jo, AngryOvO
# ROSE heap hook (LD_PRELOAD)
#
#   make                                  # librose_heaphook.so
#   make test_heaphook test_multinode     # standalone checks against /dev/rose
#   make clean
CC      ?= gcc
# NOTE: do NOT use -fvisibility=hidden here. This is an LD_PRELOAD interposer;
# malloc/free/calloc/realloc MUST be exported (default visibility) so the dynamic
# linker binds them ahead of libc. Hiding them silently disables all hooking.
CFLAGS  ?= -O2 -fPIC -Wall -Wextra
INCLUDES = -I../kernel
LDFLAGS  = -shared -ldl -lpthread

TARGET = librose_heaphook.so

all: $(TARGET)

$(TARGET): rose_heaphook.c ../kernel/rose_ioctl.h
	$(CC) $(CFLAGS) $(INCLUDES) $< -o $@ $(LDFLAGS)

clean:
	rm -f $(TARGET) test_heaphook test_multinode

.PHONY: all clean

# standalone hook unit test (links against the hook)
test_heaphook: test_heaphook.c $(TARGET)
	$(CC) -O2 $(INCLUDES) $< -o $@ -L. -lrose_heaphook -Wl,-rpath,.

# explicit node_id addressing on one fd (ioctl level, no hook needed)
test_multinode: test_multinode.c ../kernel/rose_ioctl.h
	$(CC) -O2 $(INCLUDES) $< -o $@