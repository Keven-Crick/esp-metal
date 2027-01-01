# SPDX-License-Identifier: MIT OR Apache-2.0
# make: the two images with esp-metal, esp_metal_serial.bin and esp_metal_otg.bin, in build/fir64 of this repository. README.md says how to build the others and how to run them.
BARE := ../../baremetal
OUT ?= ../../build/fir64
to := $(abspath $(OUT))
SRC_serial := drivers/usb_packets.c
SRC_otg := drivers/dwc2_otg_s3.c
INC_otg := -DBENCH_OTG=75u -DEBM_OTG_LONGEST=75u

.PHONY: all serial otg
all: serial otg
serial otg:
	@$(MAKE) -s --no-print-directory -C $(BARE) CHIP=s3 TARGET=ram APP=fir64_$@ MAIN=$(CURDIR)/esp_metal/main.c OUT=$(to)/$@ \
	  EXTRA_SRC="dsp/pie_kernels_c99.c dsp/pie_kernels_s3.S drivers/cpu1_rt.c drivers/cpu1_entry.S $(SRC_$@)" EXTRA_INC="-Idrivers -Idsp -I$(CURDIR) -DEBM_BAREMETAL $(INC_$@)"
	@cp $(to)/$@/ebm_s3_fir64_$@_ram.bin $(to)/esp_metal_$@.bin && echo "$(to)/esp_metal_$@.bin"
