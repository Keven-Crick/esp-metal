# SPDX-License-Identifier: MIT OR Apache-2.0
# make               builds a RAM image. It leaves the flash alone and runs until the next reset.
# make TARGET=flash  builds a flash image. It starts after every reset.
EBM_ROOT ?= ../..
CHIP = esp32
TARGET = ram
APP = dualcore_sram0
# What main.c uses besides core/, seen from the baremetal folder.
EXTRA_SRC = drivers/cpu1_entry.S drivers/cpu1_rt.c
EXTRA_INC = -Idrivers

all:
	@$(MAKE) -s -C $(EBM_ROOT)/baremetal CHIP=$(CHIP) TARGET=$(TARGET) APP=$(APP) MAIN=$(CURDIR)/main.c OUT=$(CURDIR)/build \
	  EXTRA_SRC="$(EXTRA_SRC)" EXTRA_INC="$(EXTRA_INC)"
clean:
	rm -rf build
.PHONY: all clean
