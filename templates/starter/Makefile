# SPDX-License-Identifier: MIT OR Apache-2.0
# make               builds a RAM image. It leaves the flash alone and runs until the next reset.
# make TARGET=flash  builds a flash image. It starts after every reset.
EBM_ROOT ?= ../..
CHIP = s3
TARGET = ram
# The name of the image. The core accepts only these two on the C5 and C6.
APP = $(if $(filter c5,$(CHIP)),bringup,starter)

# To use a driver, name its files and the folders of its headers here, seen from the baremetal folder. For the ADC, for example:
# EXTRA_SRC = drivers/ebm_adc.c
# EXTRA_INC = -Idrivers

# The C5 and C6 need a folder of their own as well.
all:
	@$(MAKE) -s -C $(EBM_ROOT)/baremetal CHIP=$(CHIP) TARGET=$(TARGET) APP=$(APP) MAIN=$(CURDIR)/main.c OUT=$(CURDIR)/build \
	  $(if $(EXTRA_SRC),EXTRA_SRC="$(EXTRA_SRC)") $(if $(EXTRA_INC),EXTRA_INC="$(EXTRA_INC) $(if $(filter c5 c6,$(CHIP)),-I$(CHIP) -Idrivers)")
clean:
	rm -rf build
.PHONY: all clean
