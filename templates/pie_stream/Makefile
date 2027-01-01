# SPDX-License-Identifier: MIT OR Apache-2.0
# make                   builds a RAM image. It leaves the flash alone and runs until the next reset.
# make TARGET=flash      builds a flash image. It starts after every reset.
# make record PORT=...   starts the program, saves what it sends in build/capture.ebm and checks it.
EBM_ROOT ?= ../..
CHIP = s3
TARGET = ram
APP = pie_stream
# What main.c uses besides core/, seen from the baremetal folder.
EXTRA_SRC = dsp/pie_kernels_s3.S drivers/capture_stream.c drivers/usb_packets.c drivers/crc32c.c ../usb/src/iq_codec_rice.c dsp/rice_pie_s3.S
EXTRA_INC = -DEBM_BAREMETAL -Idrivers -Idsp -I../usb/include

all:
	@$(MAKE) -s -C $(EBM_ROOT)/baremetal CHIP=$(CHIP) TARGET=$(TARGET) APP=$(APP) MAIN=$(CURDIR)/main.c OUT=$(CURDIR)/build \
	  EXTRA_SRC="$(EXTRA_SRC)" EXTRA_INC="$(EXTRA_INC)"
record:
	exec 3<>$(PORT); stty raw -echo <&3; printf G >&3; timeout 5 cat <&3 | LC_ALL=C sed '/^EBM1/,$$!d' >build/capture.ebm
	python3 -B $(EBM_ROOT)/host/bench.py verify build/capture.ebm
clean:
	rm -rf build
.PHONY: all record clean
