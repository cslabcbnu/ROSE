# ROSE kernel module build
#
#   make            # build rose_core.ko against the running kernel
#   make clean
#
# The header rose_ioctl.h lives in this directory and is the single source of
# truth for the kernel/userspace contract (rmw_rose_cpp symlinks to it).

obj-m += rose_core.o

KDIR ?= /lib/modules/$(shell uname -r)/build
PWD  := $(shell pwd)

all:
	$(MAKE) -C $(KDIR) M=$(PWD) modules

clean:
	$(MAKE) -C $(KDIR) M=$(PWD) clean
