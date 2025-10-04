# Makefile for MPU6050 IIO driver

obj-m += mpu6050.o

# For out-of-tree build
KERNELDIR ?= /home/issam/embedded_linux/linux-6.6.2/build
PWD := $(shell pwd)

all:
	$(MAKE) -C $(KERNELDIR) M=$(PWD) modules

clean:
	$(MAKE) -C $(KERNELDIR) M=$(PWD) clean

# install:
# 	$(MAKE) -C $(KERNELDIR) M=$(PWD) modules_install
# 	depmod -a

# For in-kernel build (add to drivers/iio/imu/Makefile)
# obj-$(CONFIG_MPU6050_IIO) += mpu6050.o

# obj-m += gpio-button.o

# KERNEL_SRC ?= /home/issam/embedded_linux/linux-6.6.2
# KERNEL_BUILD ?= /home/issam/embedded_linux/linux-6.6.2/build

# all:
# 	$(MAKE) -C $(KERNEL_SRC) O=$(KERNEL_BUILD) M=$(PWD) modules

# clean:
# 	$(MAKE) -C $(KERNEL_SRC) O=$(KERNEL_BUILD) M=$(PWD) clean

# .PHONY: all clean