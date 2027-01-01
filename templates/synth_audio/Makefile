# SPDX-License-Identifier: MIT OR Apache-2.0
# make               builds a RAM image. It leaves the flash alone and runs until the next reset.
# make TARGET=flash  builds a flash image. It starts after every reset.
EBM_ROOT ?= ../..
CHIP = s3
TARGET = ram
APP = synth_audio
# What main.c uses besides core/, seen from the baremetal folder.
EXTRA_SRC = audio/audio_synth.c audio/audio_hw.c audio/audio_dac_lx6_isr.S drivers/spi_display.c
EXTRA_INC = -Idrivers -Iaudio

all:
	@$(MAKE) -s -C $(EBM_ROOT)/baremetal CHIP=$(CHIP) TARGET=$(TARGET) APP=$(APP) MAIN=$(CURDIR)/main.c OUT=$(CURDIR)/build \
	  EXTRA_SRC="$(EXTRA_SRC)" EXTRA_INC="$(EXTRA_INC)"
clean:
	rm -rf build
.PHONY: all clean
