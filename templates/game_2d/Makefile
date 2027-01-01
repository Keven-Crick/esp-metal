# SPDX-License-Identifier: MIT OR Apache-2.0
# make               builds a RAM image. It leaves the flash alone and runs until the next reset.
# make TARGET=flash  builds a flash image. It starts after every reset.
EBM_ROOT ?= ../..
CHIP = s3
TARGET = ram
APP = game_2d
# What main.c uses besides core/, seen from the baremetal folder.
EXTRA_SRC = gfx/screen.c gfx/gfx.c gfx/gfx_pie_s3.S gfx/gfx_font8x8.c drivers/qspi_display.c drivers/spi_display.c \
            drivers/i2c_master.c drivers/i2c_devices.c audio/audio_synth.c audio/audio_hw.c
EXTRA_INC = -Idrivers -Igfx -Iaudio

all:
	@$(MAKE) -s -C $(EBM_ROOT)/baremetal CHIP=$(CHIP) TARGET=$(TARGET) APP=$(APP) MAIN=$(CURDIR)/main.c OUT=$(CURDIR)/build \
	  EXTRA_SRC="$(EXTRA_SRC)" EXTRA_INC="$(EXTRA_INC)"
clean:
	rm -rf build
.PHONY: all clean
