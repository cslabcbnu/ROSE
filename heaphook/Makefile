# ROSE Phase 2 heap hook (LD_PRELOAD)
CC      ?= gcc
CFLAGS  ?= -O2 -fPIC -Wall -Wextra -fvisibility=hidden
INCLUDES = -I../kernel
LDFLAGS  = -shared -ldl -lpthread

TARGET = librose_heaphook.so

all: $(TARGET)

$(TARGET): rose_heaphook.c ../kernel/rose_ioctl.h
	$(CC) $(CFLAGS) $(INCLUDES) $< -o $@ $(LDFLAGS)

clean:
	rm -f $(TARGET)

.PHONY: all clean