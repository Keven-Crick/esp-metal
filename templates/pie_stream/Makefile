# SPDX-License-Identifier: MIT OR Apache-2.0
# make                   builds a RAM image. It leaves the flash alone and runs until the next reset.
# make TARGET=flash      builds a flash image. It starts after every reset.
# make info              prints the file of the image, its size and its SHA-256 as one line of JSON. Builds it first if needed.
#                        From any other folder: make -s -C FOLDER info
# make record PORT=...   starts the program, saves what it sends in build/capture.ebm and checks it.
EBM_ROOT ?= ../..
ESP_METAL_REV ?= $(shell exec 2>/dev/null; cd $(EBM_ROOT) && git --git-dir=.git describe --always --dirty --exclude='*' || echo unknown)
CHIP = s3
TARGET = ram
APP = pie_stream
# What main.c uses besides core/, seen from the baremetal folder.
EXTRA_SRC = dsp/pie_kernels_s3.S drivers/capture_stream.c drivers/usb_packets.c drivers/crc32c.c ../usb/src/iq_codec_rice.c dsp/rice_pie_s3.S
EXTRA_INC = -DEBM_BAREMETAL -Idrivers -Idsp -I../usb/include

IMAGE = $(CURDIR)/build/ebm_$(CHIP)_$(APP)_$(TARGET)
BUILD = test -e $(EBM_ROOT)/baremetal || echo "No esp-metal in $(EBM_ROOT). Clone https://github.com/Keven-Crick/esp-metal to there, or set EBM_ROOT" >&2; \
  $(MAKE) -s -C $(EBM_ROOT)/baremetal CHIP=$(CHIP) TARGET=$(TARGET) APP=$(APP) MAIN=$(CURDIR)/main.c OUT=$(CURDIR)/build \
  EXTRA_SRC="$(EXTRA_SRC)" EXTRA_INC="$(EXTRA_INC)"

all:
	@+$(BUILD)
info: $(IMAGE).json $(IMAGE).bin
	@python3 -c 'import hashlib, json; m = json.load(open("$(IMAGE).json")); \
	  ok = m["sha256"] == hashlib.sha256(open("$(IMAGE).bin", "rb").read()).hexdigest(); \
	  print(json.dumps(dict(ok=ok, project_dir="$(CURDIR)", chip=m["chip"], target=m["mode"], app="$(APP)", binary_path="$(IMAGE).bin", \
	    bytes=m["bytes"], sha256=m["sha256"], rom_calls=m["rom_calls"], esp_metal_rev="$(or $(OTHER_REV),$(ESP_METAL_REV))"))); raise SystemExit(not ok)'
# One rule for both files. It only builds for make info, and only if they are missing or older than the code here or in esp-metal.
$(IMAGE)%json $(IMAGE)%bin: Makefile $(wildcard *.[chS] */*.[chS] $(addprefix $(EBM_ROOT)/baremetal/,Makefile l*.ld */l*.ld */*.[chS] tools/*.py ../usb/*/*.[ch]))
	@+$(BUILD) >&2 || { echo '{"ok": false, "project_dir": "$(CURDIR)", "error": "the build failed"}'; exit 1; }
record:
	exec 3<>$(PORT); stty raw -echo <&3; printf G >&3; timeout 5 cat <&3 | LC_ALL=C sed '/^EBM1/,$$!d' >build/capture.ebm
	python3 -B $(EBM_ROOT)/host/bench.py verify build/capture.ebm
clean:
	rm -rf build
.PHONY: all info record clean
