# SPDX-License-Identifier: MIT OR Apache-2.0
# make               builds a RAM image. It leaves the flash alone and runs until the next reset.
# make TARGET=flash  builds a flash image. It starts after every reset.
EBM_ROOT ?= ../..
CHIP = s3
TARGET = ram
# The name of the image. The core accepts only these two on the C5 and C6.
APP = $(if $(filter c5,$(CHIP)),bringup,starter)

# To use a driver, name its files in EXTRA_SRC and their folders in EXTRA_INC, as templates/pie_stream/Makefile does.
all:
	@$(MAKE) -s -C $(EBM_ROOT)/baremetal CHIP=$(CHIP) TARGET=$(TARGET) APP=$(APP) MAIN=$(CURDIR)/main.c OUT=$(CURDIR)/build
clean:
	rm -rf build
.PHONY: all clean
