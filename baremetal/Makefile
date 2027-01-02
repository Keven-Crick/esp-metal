# SPDX-License-Identifier: MIT OR Apache-2.0
CHIP ?= c3
TARGET ?= ram
APP ?= starter
ifeq ($(APP),gfx_amoled18)
MAIN ?= apps/game_demo_s3_main.c
else ifeq ($(APP),gfx_bench)
MAIN ?= apps/gfx_bench_s3_main.c
else ifeq ($(APP),audio_i2c)
MAIN ?= apps/audio_i2c_c3_main.c
else ifeq ($(APP),dac_audio)
MAIN ?= apps/dac_audio_esp32_main.c
else ifeq ($(APP),dsp_rmt)
ifeq ($(CHIP),c3)
MAIN ?= apps/rmt_c3_main.c
else
MAIN ?= apps/dsp_rmt_s3_main.c
endif
else ifeq ($(APP),rmt)
MAIN ?= apps/rmt_c3_main.c
else
MAIN ?= apps/$(APP)_main.c
endif
OUT ?= build
CLOCK ?= pll
HOST_CC ?= gcc
ifeq (,$(filter $(TARGET),ram flash))
$(error choose TARGET=ram or TARGET=flash)
endif
ifeq (,$(filter $(CHIP),s3 c3 c5 c6 p4 esp32))
$(error choose CHIP=s3, c3, c5, c6, p4 or esp32)
endif
P := $(OUT)/ebm_$(CHIP)_$(APP)_$(TARGET)
CH := $(if $(filter c3,$(CHIP)),C3,$(if $(filter c5,$(CHIP)),C5,$(if $(filter c6,$(CHIP)),C6,$(if $(filter p4,$(CHIP)),P4,$(if $(filter s3,$(CHIP)),S3,LX6)))))
MHz := $(if $(filter xtal,$(CLOCK)),40,$(if $(filter c3 esp32,$(CHIP)),160,240))
X := xtensa-$(if $(filter s3,$(CHIP)),esp32s3,esp32)-elf-
ARCH := -mabi=call0 -mtext-section-literals
SRC := core/crt0.S core/boot.c core/serial.c core/sensor.c core/vectors.S core/irq.c
ifneq (,$(filter s3 c3,$(CHIP)))
SRC += core/voltage.c core/adc.c
endif
ifeq ($(CHIP),c3)
X := riscv32-esp-elf-
ARCH := -march=rv32imc_zicsr_zifencei -mabi=ilp32 -mno-relax -msmall-data-limit=0
else
SRC += core/secondary.S core/multicore.c
endif
ifeq ($(TARGET),flash)
ifneq ($(APP),edma40_zero_discard)
SRC += core/xip.c
endif
endif
ifeq ($(APP),instrument)
SRC += core/frame.c
ifeq ($(CHIP),s3)
SRC += core/capture.c
ifeq ($(TARGET),flash)
SRC += core/psram.c
endif
endif
endif
# The software radio on any chip. Only the S3 has vector instructions, and a port that drivers/usb_packets.c knows.
SDR_SRC := drivers/crc32c.c dsp/sdr_decim.c dsp/harmonic_sdr.c
XIP_OFF ?= 0x6000
XIP_TEXT_LEN ?= 0x1000
XIP_RO_LEN ?= 0x1000
OPT := -O2
EXTRA_INC :=
ifeq ($(APP),toolkit_stress)
ifeq ($(CHIP),s3)
XIP_OFF := 0xa000
endif
endif
ifeq ($(APP),sci_instrument)
EXTRA_INC := -Isci -Idrivers
SRC += core/frame.c sci/sci_common.c sci/freq_cnt.c sci/sar_scope.c
ifeq ($(CHIP),s3)
XIP_OFF := 0x7000
SRC += drivers/opi_psram.c sci/edma40.c sci/la_rle.c
endif
else ifeq ($(APP),edma40_zero_discard)
ifneq ($(CHIP),s3)
$(error APP=edma40_zero_discard requires CHIP=s3)
endif
MAIN :=
XIP_OFF := 0x8000
XIP_TEXT_LEN := 0x2000
XIP_RO_LEN := 0x2000
EXTRA_INC := -Idrivers -Isci
SRC += core/frame.c drivers/opi_psram.c drivers/cpu1_entry.S drivers/cpu1_rt.c \
       sci/zero_discard_audit.c sci/zero_discard_xip.c apps/edma40_zero_discard_main.c
ifeq ($(TARGET),flash)
SRC += core/xip.c
endif
else ifeq ($(APP),gfx_amoled18)
XIP_OFF := 0x7000
EXTRA_INC := -Idrivers -Igfx -Iaudio -Iradio
SRC += drivers/cpu1_entry.S drivers/cpu1_rt.c drivers/spi_display.c drivers/qspi_display.c \
       drivers/i2c_master.c drivers/i2c_devices.c drivers/ebm_telemetry.c \
       gfx/gfx_pie_s3.S gfx/gfx.c gfx/gfx_font8x8.c audio/audio_synth.c audio/audio_hw.c
else ifeq ($(APP),gfx_bench)
EXTRA_INC := -Idrivers -Igfx -Iaudio -Iradio
SRC += drivers/spi_display.c drivers/i2c_master.c drivers/i2c_devices.c drivers/ebm_telemetry.c \
       gfx/gfx_pie_s3.S gfx/gfx.c gfx/gfx_font8x8.c audio/audio_synth.c audio/audio_hw.c radio/radio_inspect.c
else ifeq ($(APP),audio_i2c)
EXTRA_INC := -Idrivers -Igfx -Iaudio -Iradio
SRC += drivers/spi_display.c drivers/i2c_master.c drivers/i2c_devices.c drivers/ebm_telemetry.c \
       gfx/gfx.c gfx/gfx_font8x8.c audio/audio_synth.c audio/audio_hw.c radio/radio_inspect.c
else ifeq ($(APP),dac_audio)
EXTRA_INC := -Idrivers -Igfx -Iaudio -Iradio
SRC += drivers/cpu1_entry.S drivers/cpu1_rt.c drivers/i2c_master.c drivers/i2c_devices.c \
       drivers/ebm_telemetry.c audio/audio_synth.c audio/audio_dac_lx6_isr.S audio/audio_hw.c \
       radio/radio_inspect.c
else ifeq ($(APP),dsp_rmt)
EXTRA_INC := -Idrivers -Idsp
ifeq ($(CHIP),c3)
SRC += drivers/ebm_telemetry.c dsp/fft_q15.c drivers/rmt_hw.c
else
XIP_OFF := 0x7000
SRC += drivers/cpu1_entry.S drivers/cpu1_rt.c drivers/ebm_telemetry.c \
       dsp/fft_pie_s3.S dsp/fft_q15.c drivers/sar_adc_dma.c drivers/rmt_hw.c drivers/mcpwm_hw.c
endif
else ifeq ($(APP),rmt)
EXTRA_INC := -Idrivers -Idsp
SRC += drivers/ebm_telemetry.c dsp/fft_q15.c drivers/rmt_hw.c
else ifeq ($(APP),sec_bus)
EXTRA_INC := -Idrivers
ifeq ($(CHIP),s3)
XIP_OFF := 0x7000
endif
SRC += drivers/ebm_telemetry.c drivers/crypto_hw.c drivers/twai_hw.c \
       drivers/spi_uart_loop.c drivers/rtc_persist.c
else ifeq ($(APP),mcp_rpc)
EXTRA_INC := -Idrivers
OPT := -Os
XIP_OFF := $(if $(filter esp32,$(CHIP)),0x5000,0x4000)
SRC += drivers/i2c_master.c drivers/ebm_telemetry.c drivers/mcp_rpc_core.c
else ifeq ($(APP),sx1262_rx)
ifneq ($(CHIP),s3)
$(error APP=sx1262_rx requires CHIP=s3)
endif
XIP_OFF := 0x7000
EXTRA_INC := -Idrivers -Iradio
SRC += drivers/ebm_telemetry.c drivers/sx1262_rx.c drivers/quad_psram.c radio/radio_inspect.c
else ifeq ($(APP),toolkit_stress)
EXTRA_INC := -Idrivers -Igfx -Iaudio
ifeq ($(CHIP),s3)
SRC += drivers/cpu1_entry.S drivers/cpu1_rt.c drivers/opi_psram.c drivers/ebm_telemetry.c \
       drivers/spi_display.c drivers/crypto_hw.c drivers/twai_hw.c drivers/spi_uart_loop.c \
       drivers/rmt_hw.c gfx/gfx_pie_s3.S gfx/gfx.c gfx/gfx_font8x8.c \
       audio/audio_synth.c audio/audio_hw.c
else
SRC += drivers/ebm_telemetry.c drivers/spi_display.c drivers/crypto_hw.c drivers/twai_hw.c \
       drivers/spi_uart_loop.c drivers/rmt_hw.c drivers/i2c_master.c \
       audio/audio_synth.c audio/audio_hw.c
endif
else ifeq ($(APP),capture_stream)
ifneq ($(CHIP),s3)
$(error APP=capture_stream requires CHIP=s3)
endif
EXTRA_INC := -DEBM_BAREMETAL -DEBM_STREAM_ENCODED -Idrivers -Idsp -I../usb/include
SRC += drivers/capture_stream.c drivers/usb_packets.c drivers/crc32c.c ../usb/src/iq_codec_rice.c dsp/rice_pie_s3.S \
       drivers/ebm_telemetry.c ../usb/src/iq_codec_c99.c ../usb/src/iq_codec_pie.c dsp/codec_pie_s3.S \
       apps/capture_stream_predict.S apps/capture_stream_choose.S
else ifeq ($(APP),otg_stream)
# RAM only: this image takes the USB port away from esptool for a while.
ifneq ($(CHIP)_$(TARGET),s3_ram)
$(error APP=otg_stream requires CHIP=s3 and TARGET=ram)
endif
EXTRA_INC := -DEBM_BAREMETAL -Idrivers -Idsp -I../usb/include
SRC += drivers/dwc2_otg_s3.c drivers/capture_stream.c drivers/crc32c.c ../usb/src/iq_codec_rice.c dsp/rice_pie_s3.S
else ifeq ($(APP),otg_stall)
# Only for the bench: bench/otg_stall_test.py runs it. From RAM, like otg_stream.
ifneq ($(CHIP)_$(TARGET),s3_ram)
$(error APP=otg_stall requires CHIP=s3 and TARGET=ram)
endif
MAIN := ../bench/firmware/otg_stall_main.c
EXTRA_INC := -DEBM_BAREMETAL -DEBM_OTG_LONGEST=75u -Idrivers -Idsp -I../usb/include
SRC += drivers/cpu1_entry.S drivers/cpu1_rt.c drivers/dwc2_otg_s3.c drivers/capture_stream.c drivers/crc32c.c \
       ../usb/src/iq_codec_rice.c dsp/rice_pie_s3.S
else ifeq ($(APP),live_scope)
ifneq ($(CHIP),s3)
$(error APP=live_scope requires CHIP=s3)
endif
EXTRA_INC := -DEBM_BAREMETAL -Idrivers -Idsp -I../usb/include
SRC += drivers/cpu1_entry.S drivers/cpu1_rt.c drivers/capture_stream.c drivers/usb_packets.c drivers/crc32c.c \
       ../usb/src/iq_codec_rice.c dsp/rice_pie_s3.S drivers/ebm_telemetry.c
else ifeq ($(APP),accel_suite)
XIP_OFF := 0xa000
EXTRA_INC := -DEBM_BAREMETAL -DEBM_STREAM_ENCODED -Idrivers -Idsp -I../usb/include
SRC += drivers/ebm_telemetry.c ../usb/src/iq_codec_c99.c ../usb/src/iq_codec_pie.c \
       drivers/rsa_mpi_hw.c
ifeq ($(CHIP),s3)
SRC += dsp/codec_pie_s3.S
endif
ifneq ($(CHIP),c3)
SRC += drivers/cpu1_entry.S drivers/cpu1_rt.c drivers/smp_ipc_asm.S drivers/smp_ipc.c drivers/pcnt_hw.c
endif
else ifneq (,$(filter $(APP),split_bank split_bank_bench))
ifneq ($(CHIP),esp32)
$(error APP=$(APP) requires CHIP=esp32)
endif
EXTRA_INC := -Idrivers
SRC += drivers/cpu1_entry.S drivers/cpu1_rt.c
ifeq ($(APP),split_bank_bench)
XIP_OFF := 0xa000
SRC += drivers/ebm_telemetry.c drivers/smp_ipc_asm.S drivers/smp_ipc.c
endif
else ifeq ($(APP),pie_dsp_bench)
ifneq ($(CHIP),s3)
$(error APP=pie_dsp_bench requires CHIP=s3)
endif
EXTRA_INC := -Idrivers -Idsp
SRC += drivers/ebm_telemetry.c dsp/pie_kernels_c99.c dsp/pie_kernels_s3.S
else ifeq ($(APP),sdr_dsp_bench)
ifeq ($(CHIP),esp32)
$(error APP=sdr_dsp_bench requires CHIP=s3, c3, c5 or c6)
endif
EXTRA_INC := -Idrivers -Idsp
SRC += $(SDR_SRC)
ifeq ($(CHIP),s3)
SRC += drivers/usb_packets.c dsp/sdr_decim_s3.S
endif
else ifeq ($(APP),rf_sense)
EXTRA_INC := -Idrivers -Idsp
SRC += drivers/ebm_telemetry.c dsp/rf_sense.c dsp/fft_q15.c dsp/pie_kernels_c99.c
ifeq ($(CHIP),s3)
SRC += dsp/fft_pie_s3.S dsp/pie_kernels_s3.S
endif
else ifeq ($(APP),rx_timing)
ifeq ($(CHIP),esp32)
$(error APP=rx_timing requires CHIP=c3, s3, c5 or c6)
endif
EXTRA_INC := -Idrivers -Iradio
SRC += drivers/ebm_telemetry.c radio/rx_timing.c
endif
# Smallest image: its own start-up code and nothing in mapped flash.
ifeq ($(APP),heltec_park)
ifneq ($(CHIP),s3)
$(error APP=heltec_park requires CHIP=s3)
endif
SRC := core/crt0.S
XIP_TEXT_LEN := 0
EXTRA_INC := -Idrivers
endif
# ESP32-C5 shares crt0, linker layout and image packer; its register map needs its own boot and drivers.
ifeq ($(CHIP),c5)
C5_RADIO := rf_rx c5_iq_probe live_sdr# where its driver comes from: docs/C5_RADIO.md
ifeq (,$(filter $(APP),bringup sdr_dsp_bench rf_sense rx_timing $(C5_RADIO)))
$(error CHIP=c5 supports APP=bringup, sdr_dsp_bench, rf_sense, rx_timing, $(C5_RADIO))
endif
ifneq (,$(filter $(APP),$(C5_RADIO)))
ifneq ($(TARGET),ram)
$(error APP=$(APP) runs only from RAM)
endif
endif
X := riscv32-esp-elf-
ARCH := -march=rv32imac_zicsr_zifencei -mabi=ilp32 -mno-relax -msmall-data-limit=0
MHz := 240
XIP_OFF := 0x8000
EXTRA_INC := -Ic5 -Idrivers
MAIN := apps/$(APP)_c5_main.c
SRC := core/crt0.S c5/math.c c5/serial.c c5/boot.c c5/periph.c c5/analog_bus.c drivers/ebm_telemetry.c
ifneq (,$(filter $(APP),$(C5_RADIO)))
SRC += c5/rf_rx.c c5/rf_math.c c5/stream.c
endif
ifeq ($(APP),c5_iq_probe)
MAIN := apps/c5_iq_probe_main.c
endif
ifeq ($(APP),sdr_dsp_bench)
MAIN := apps/$(APP)_main.c
EXTRA_INC += -Idsp
SRC += $(SDR_SRC)
endif
ifeq ($(APP),rf_sense)
EXTRA_INC += -Idsp
MAIN := apps/rf_sense_main.c
SRC += dsp/rf_sense.c dsp/fft_q15.c dsp/pie_kernels_c99.c
endif
ifeq ($(APP),rx_timing)
EXTRA_INC += -Iradio
MAIN := apps/rx_timing_main.c
SRC += radio/rx_timing.c
endif
endif
LD_SCRIPT := link_$(TARGET).ld
ifeq ($(APP),otg_stall)
# Both stacks end 40 KiB into the data RAM instead of at its end. So everything above them is one piece, for a queue that is as large as possible.
LD_SCRIPT := '-DLENGTH(region)=(40K)' $(LD_SCRIPT)
endif
# ESP32-C6 (RV32IMAC) zero-SDK core: self-contained startup, linker scripts, drivers and apps.
ifeq ($(CHIP),c6)
ifeq (,$(filter $(APP),starter mcp_rpc sdr_dsp_bench rf_sense rx_timing))
$(error CHIP=c6 supports APP=starter, APP=mcp_rpc, APP=sdr_dsp_bench, APP=rf_sense or APP=rx_timing)
endif
X := riscv32-esp-elf-
ARCH := -march=rv32imac_zicsr_zifencei -mabi=ilp32 -mno-relax -msmall-data-limit=0
MHz := $(if $(filter xtal,$(CLOCK)),40,160)
LD_SCRIPT := c6/link_$(TARGET).ld
EXTRA_INC := -Ic6
MAIN := c6/$(APP)_main.c
SRC := c6/crt0.S c6/vectors.S c6/boot.c c6/serial.c c6/periph.c c6/irq.c
ifeq ($(TARGET),flash)
SRC += c6/xip.c
endif
ifeq ($(APP),mcp_rpc)
OPT := -Os
XIP_OFF := 0x6000
EXTRA_INC += -Idrivers
SRC += drivers/ebm_telemetry.c drivers/mcp_rpc_core.c
else ifeq ($(APP),sdr_dsp_bench)
MAIN := apps/$(APP)_main.c
EXTRA_INC += -Idrivers -Idsp
SRC += $(SDR_SRC)
endif
ifeq ($(APP),rf_sense)
EXTRA_INC += -Idrivers -Idsp
MAIN := apps/rf_sense_main.c
SRC += dsp/rf_sense.c dsp/fft_q15.c dsp/pie_kernels_c99.c
endif
ifeq ($(APP),rx_timing)
EXTRA_INC += -Idrivers -Iradio
MAIN := apps/rx_timing_main.c
SRC += radio/rx_timing.c
endif
endif
# ESP32-P4 (RV32IMAFC) zero-SDK core: self-contained startup, linker scripts, drivers and apps.
ifeq ($(CHIP),p4)
ifeq (,$(filter $(APP),starter mcp_rpc))
$(error CHIP=p4 supports APP=starter or APP=mcp_rpc)
endif
X := riscv32-esp-elf-
ARCH := -march=rv32imafc_zicsr_zifencei -mabi=ilp32 -mno-relax -msmall-data-limit=0
MHz := $(if $(filter xtal,$(CLOCK)),40,360)
LD_SCRIPT := p4/link_$(TARGET).ld
EXTRA_INC := -Ip4
MAIN := p4/$(APP)_main.c
SRC := p4/crt0.S p4/vectors.S p4/boot.c p4/serial.c p4/periph.c p4/irq.c
ifeq ($(TARGET),flash)
SRC += p4/xip.c
endif
ifeq ($(APP),mcp_rpc)
OPT := -Os
XIP_OFF := 0x8000
EXTRA_INC += -Idrivers
SRC += drivers/ebm_telemetry.c drivers/mcp_rpc_core.c
endif
endif
# The compiler is the first one on the PATH. If there is none: the one from scripts/doctor.py, or else the one from PlatformIO. doctor.py looks in the same places.
# X then has its folder. Exporting a PATH is not enough: GNU Make 3.81, the one of macOS, does not use it for commands that it starts without a shell.
ifeq (,$(shell command -v $(X)gcc 2>/dev/null))
FOUND := $(lastword $(sort $(wildcard $(HOME)/.esp-metal/toolchains/*/bin/$(X)gcc))) $(sort $(wildcard $(HOME)/.platformio/packages/toolchain-*/bin/$(X)gcc))
X := $(dir $(firstword $(FOUND)))$(X)
endif
# More sources for your own program, relative to this folder or absolute. The templates use it.
# Parts can share a file, and the core has some of them already. Each is linked once, in the order in which they are named.
once = $(if $1,$(firstword $1) $(call once,$(filter-out $(firstword $1),$1)))
SRC += $(filter-out $(SRC),$(call once,$(EXTRA_SRC)))
FLAGS := $(ARCH) -D$(CH) -DCPU_MHZ=$(MHz) -DHF=$(if $(filter flash,$(TARGET)),1,0) -Icore $(EXTRA_INC) $(OPT) $(if $(filter s3 c5,$(CHIP)),-fno-strict-aliasing) -nostdlib -nostdinc -ffreestanding -fno-builtin -fno-stack-protector -fno-unwind-tables -fno-asynchronous-unwind-tables -fno-tree-loop-distribute-patterns -fno-pic -fno-pie -Wall -Wextra -Werror -ffunction-sections -fdata-sections
# Host suites: each is built once, at -O2 with ASan and UBSan, as $(OUT)/host_<suite>_asan.
SRCS_pillars := gfx/gfx.c gfx/gfx_font8x8.c drivers/spi_display.c drivers/qspi_display.c \
                drivers/i2c_master.c drivers/i2c_devices.c drivers/ebm_telemetry.c \
                audio/audio_synth.c audio/audio_hw.c radio/radio_inspect.c tests/test_pillars.c
INC_pillars := -Idrivers -Igfx -Iaudio -Iradio
SRCS_screen := gfx/screen.c gfx/gfx.c gfx/gfx_font8x8.c tests/test_screen.c
INC_screen := -DCPU_MHZ=240 -Idrivers -Igfx
SRCS_adc_pwm_s3 := tests/test_adc_pwm.c -lm
INC_adc_pwm_s3 := -DS3 -DCPU_MHZ=240 -DXTAL_MHZ=40
SRCS_adc_pwm_c3 := tests/test_adc_pwm.c -lm
INC_adc_pwm_c3 := -DC3 -DCPU_MHZ=160 -DXTAL_MHZ=40
SRCS_adc_pwm_esp32 := tests/test_adc_pwm.c -lm
INC_adc_pwm_esp32 := -DLX6 -DCPU_MHZ=160 -DXTAL_MHZ=40
SRCS_spi_uart_irq_s3 := tests/test_spi_uart_irq.c -lm
INC_spi_uart_irq_s3 := -DS3 -DCPU_MHZ=240
SRCS_spi_uart_irq_c3 := tests/test_spi_uart_irq.c -lm
INC_spi_uart_irq_c3 := -DC3 -DCPU_MHZ=160
SRCS_spi_uart_irq_esp32 := tests/test_spi_uart_irq.c -lm
INC_spi_uart_irq_esp32 := -DLX6 -DCPU_MHZ=160
SRCS_dsp := dsp/fft_q15.c drivers/rmt_hw.c drivers/mcpwm_hw.c drivers/ebm_telemetry.c tests/test_dsp_rmt.c
INC_dsp := -Idrivers -Idsp
SRCS_sec := drivers/crypto_hw.c drivers/twai_hw.c drivers/spi_uart_loop.c \
            drivers/rtc_persist.c drivers/ebm_telemetry.c tests/test_sec_bus.c
INC_sec := -Idrivers
SRCS_zero_discard := sci/zero_discard_audit.c tests/test_zero_discard_audit.c
INC_zero_discard := -Idrivers -Isci
SRCS_mcp := drivers/mcp_rpc_core.c drivers/ebm_telemetry.c tests/test_mcp_rpc.c
INC_mcp := -Idrivers
SRCS_accel := ../usb/src/iq_codec_c99.c ../usb/src/iq_codec_pie.c drivers/ebm_telemetry.c \
              drivers/smp_ipc.c drivers/pcnt_hw.c drivers/rsa_mpi_hw.c tests/test_accel_suite.c
INC_accel := -DEBM_STREAM_ENCODED -Idrivers -Idsp -I../usb/include
SRCS_capture := drivers/capture_stream.c drivers/usb_packets.c drivers/crc32c.c ../usb/src/iq_codec_rice.c \
                ../usb/src/iq_codec_c99.c drivers/ebm_telemetry.c tests/test_capture_stream.c
INC_capture := -DCPU_MHZ=240 -Idrivers -Idsp -I../usb/include
ARGS_capture = $(OUT)/host_capture.ebm1
SRCS_otg := drivers/dwc2_otg_s3.c drivers/capture_stream.c drivers/crc32c.c ../usb/src/iq_codec_rice.c \
            ../usb/src/iq_codec_c99.c drivers/ebm_telemetry.c tests/test_dwc2_otg_s3.c
INC_otg := -DCPU_MHZ=240 -DEBM_OTG_LONGEST=75u -Idrivers -Idsp -I../usb/include
SRCS_sx1262 := drivers/sx1262_rx.c drivers/quad_psram.c drivers/ebm_telemetry.c tests/test_sx1262_rx.c
INC_sx1262 := -Idrivers
SRCS_c5 := c5/math.c tests/test_c5_host.c
INC_c5 := -Ic5
SRCS_split := drivers/smp_ipc.c drivers/ebm_telemetry.c tests/test_split_bank.c
INC_split := -Idrivers
SRCS_pie_kernels := dsp/pie_kernels_c99.c tests/test_pie_kernels.c
INC_pie_kernels := -Idrivers -Idsp
SRCS_live := drivers/capture_stream.c drivers/usb_packets.c drivers/crc32c.c ../usb/src/iq_codec_rice.c \
             ../usb/src/iq_codec_c99.c drivers/ebm_telemetry.c tests/test_live_scope.c
INC_live := -DS3 -DHF=0 -DCPU_MHZ=240 -DBLOCK_LIMIT=1000u -Idrivers -Idsp -I../usb/include -pthread
ARGS_live = $(OUT)/host_live.ebm1 $(OUT)/host_live_lost.ebm1
# Built as for the S3. If its image is there too, the test also executes the image's vector code.
SRCS_sdr := $(SDR_SRC) dsp/fft_q15.c dsp/pie_kernels_c99.c drivers/usb_packets.c tests/test_multiband_sdr.c -lm
INC_sdr := -DS3 -DCPU_MHZ=240 -Idrivers -Idsp
ARGS_sdr = $(firstword $(wildcard $(OUT)/ebm_s3_sdr_dsp_bench_*.asm))
# Private, like C5_RADIO: the receiver of the ESP32-C5 with a simulated radio, and the arithmetic behind its tuning
SRCS_live_sdr := c5/math.c c5/rf_math.c tests/test_live_sdr.c -lm
INC_live_sdr := -std=gnu99 -Ic5 -Itests
SRCS_c5_radio := c5/math.c c5/rf_math.c tests/test_c5_radio.c
INC_c5_radio := -Ic5
SRCS_rf_sense := dsp/fft_q15.c dsp/pie_kernels_c99.c tests/test_rf_sense.c -lm
INC_rf_sense := -Idrivers -Idsp
SRCS_rx_timing := radio/rx_timing.c tests/test_rx_timing.c
INC_rx_timing := -Idrivers -Iradio
# The benchmark beside ESP-IDF. check-stream gives its output to the program that checks the boards.
SRCS_fir64 := dsp/pie_kernels_c99.c tests/test_bench_fir64.c
INC_fir64 := -Idrivers -Idsp -I../examples/bench_fir64_usb
ARGS_fir64 = $(OUT)/host_fir64.bin
# ebm_radio.h on a simulated ESP32-S3 and ESP32-C6, and bench/firmware/radio_bringup_main.c
RADIO_SRC := radio/radio_math.c radio/radio_core.c radio/radio_capture.c radio/radio_stream.c
SRCS_radio_s3 := $(RADIO_SRC) radio/s3_radio_backend.c tests/test_radio_unified.c -lm
INC_radio_s3 := -DS3 -DCPU_MHZ=240 -Idrivers -Iradio -Idsp
SRCS_radio_c6 := $(RADIO_SRC) radio/c6_radio_backend.c tests/test_radio_unified.c -lm
INC_radio_c6 := -DC6 -DCPU_MHZ=160 -Idrivers -Iradio -Idsp
SRCS_radio_c5 := c5/math.c radio/c5_radio_backend.c tests/test_radio_c5.c -lm
RADIO_SAMPLES_SRC := $(RADIO_SRC) drivers/crc32c.c tests/test_radio_samples.c -lm
SRCS_radio_samples_s3 := $(RADIO_SAMPLES_SRC) radio/s3_radio_backend.c
INC_radio_samples_s3 := -DS3 -DCPU_MHZ=240 -Idrivers -Iradio
ARGS_radio_samples_s3 = $(OUT)/host_radio_s3.samples
SRCS_radio_samples_c6 := $(RADIO_SAMPLES_SRC) radio/c6_radio_backend.c
INC_radio_samples_c6 := -DC6 -DCPU_MHZ=160 -Idrivers -Iradio
ARGS_radio_samples_c6 = $(OUT)/host_radio_c6.samples
INC_radio_c5 := -std=gnu99 -DC5 -DCPU_MHZ=240 -Icore -Ic5 -Idrivers -Iradio -Itests -include tests/radio_c5_host.h
HOST_SUITES := pillars screen adc_pwm_s3 adc_pwm_c3 adc_pwm_esp32 spi_uart_irq_s3 spi_uart_irq_c3 spi_uart_irq_esp32 dsp sec zero_discard mcp accel capture otg sx1262 c5 split pie_kernels live sdr rf_sense rx_timing live_sdr c5_radio fir64 radio_s3 radio_c6 radio_c5
HOST_FLAGS := -std=c99 -Wall -Wextra -Werror -DEBM_HOST -O2 -g -fsanitize=address,undefined -fno-sanitize-recover=all
# For ARM, GCC 13 never frees the stack frames that this check of AddressSanitizer copies. Once they are used up, every call searches through all of them.
ifeq ($(shell uname -m),aarch64)
export ASAN_OPTIONS ?= detect_stack_use_after_return=0
endif
.PHONY: all check check-all check-e2e check-stream check-rom check-live-races check-bridge clean
# In $(case ... in (*.c) ...), the first parenthesis is for bash 3.2, the /bin/sh of macOS.
all:
	@command -v $(X)gcc >/dev/null || { echo 'No $(X)gcc on the PATH, in ~/.esp-metal/toolchains or from PlatformIO. Get it with: python3 $(abspath ../scripts/doctor.py) --install-toolchain --chip $(CHIP)' >&2; exit 1; }
	mkdir -p $(OUT)
	$(X)gcc --version | head -1
	$(X)gcc -D$(CH) -DXIP_OFF=$(XIP_OFF) -DXIP_TEXT_LEN=$(XIP_TEXT_LEN) -DXIP_RO_LEN=$(XIP_RO_LEN) -E -P -x c $(LD_SCRIPT) -o $(P).ld
	set -e; for s in $(SRC) $(MAIN); do $(X)gcc $(FLAGS) $$(case $$s in (*.c) echo -std=c99;; esac) -c $$s -o $(P).$$(basename $$s).o; done
	$(X)gcc $(FLAGS) -nostartfiles -nodefaultlibs -T$(P).ld -Wl,--no-undefined,--gc-sections,--build-id=none,-Map,$(P).map,-t $(foreach s,$(SRC) $(MAIN),$(P).$(notdir $(s)).o) -o $(P).elf >$(P).link
	$(X)nm -u $(P).elf >$(P).undefined; test ! -s $(P).undefined
	$(X)nm -n $(P).elf >$(P).nm
	$(X)size -A $(P).elf >$(P).size
	$(X)readelf -lSW $(P).elf >$(P).readelf
	$(X)objdump -d $(P).elf >$(P).asm
	python3 -B tools/pack_$(TARGET)_bin.py $(CHIP) $(P) $(MHz) $(XIP_OFF) $(XIP_TEXT_LEN) $(XIP_RO_LEN)

# One job per CPU core unless the caller chose a -j. Each suite's output is printed in one piece.
check:
	+$(MAKE) $(if $(filter -j%,$(MAKEFLAGS)),,-j$(shell nproc)) --output-sync=target --no-print-directory check-all

check-all: $(HOST_SUITES:%=check-%) check-e2e check-stream check-rom check-bridge check-radio

check-e2e: check-pillars
	python3 -B tests/test_pillars_e2e.py $(OUT)/host_pillars_asan

check-stream: check-capture check-otg check-live check-fir64
	python3 -B ../host/bench.py verify $(OUT)/host_capture.ebm1
	$(OUT)/host_otg_asan $(OUT)/host_otg_raw.ebm1 $(OUT)/host_otg_rice.ebm1
	python3 -B ../host/bench.py verify $(OUT)/host_otg_raw.ebm1
	python3 -B ../host/bench.py verify $(OUT)/host_otg_rice.ebm1
	$(OUT)/host_otg_asan $(OUT)/host_otg_live.ebm1
	python3 -B ../bench/otg_stall_test.py --self-test
	python3 -B ../bench/otg_stall_test.py --check $(OUT)/host_otg_live.ebm1
	python3 -B ../host/bench.py verify $(OUT)/host_live.ebm1
	python3 -B ../host/bench.py verify $(OUT)/host_live_lost.ebm1 2>&1 | grep 'sequence expected 114 got 400'
	python3 -B ../examples/bench_fir64_usb/verify.py --self-test
	python3 -B ../examples/bench_fir64_usb/verify.py --check $(OUT)/host_fir64.bin

check-rom:
	python3 -B tests/test_rom_calls.py
	python3 -B tests/test_c6_image.py
	python3 -B tests/test_p4_image.py
	python3 -B tests/test_radio_audit.py

# What the radio firmware for the bench sends, and the script that takes it apart. That needs NumPy and SciPy, which nothing else here does.
check-radio: check-radio_samples_s3 check-radio_samples_c6
	@if python3 -c 'import numpy, scipy' 2>/dev/null; then set -e; \
	python3 -B ../bench/radio_samples.py $(OUT)/host_radio_s3.samples --check; python3 -B ../bench/radio_samples.py $(OUT)/host_radio_c6.samples --check; \
	python3 -B tests/test_radio_samples.py; else echo "SKIPPED bench/radio_samples.py: no NumPy or SciPy"; fi

# The rtl_tcp server on the PC, with this program at the other end of a serial line.
check-bridge: check-sdr check-live_sdr
	python3 -B ../tests/test_sdr_bridge.py $(OUT)/host_sdr_asan $(OUT)/host_live_sdr_asan

check-%:
	mkdir -p $(OUT)
	$(HOST_CC) $(HOST_FLAGS) $(INC_$*) $(SRCS_$*) -o $(OUT)/host_$*_asan
	$(OUT)/host_$*_asan $(ARGS_$*)

# Not part of check: ThreadSanitizer does not start on every kernel.
check-live-races:
	mkdir -p $(OUT)
	$(HOST_CC) $(filter-out -fsanitize=%,$(HOST_FLAGS)) -fsanitize=thread --param tsan-distinguish-volatile=1 -Wno-tsan $(INC_live) $(SRCS_live) -o $(OUT)/host_live_tsan
	setarch $$(uname -m) -R $(OUT)/host_live_tsan

clean:
	test -n "$(OUT)"
	rm -f -- "$(OUT)"/ebm_*.* "$(OUT)"/host_*_asan "$(OUT)"/host_*.ebm1 "$(OUT)"/host_*.samples "$(OUT)"/host_fir64.bin "$(OUT)"/host_live_tsan
	rm -f -- build/first/ebm_*.* build/second/ebm_*.*
