# SPDX-License-Identifier: MIT OR Apache-2.0
"""L2 host verification suite for the ESP32-C6 (RV32IMAC) zero-SDK bare-metal core.

Verifies:
  1. Pure-Python ESP32-C6 ROM v2 image validator (chip_id=13, HP SRAM bounds below ROM stack
     0x4087C610, entry point in IRAM, XOR checksum, SHA-256 digest, Flash XIP 0x42000000 layout)
     plus fail-closed negative controls.
  2. ROM-call analyzer coverage for ESP32-C6 mask ROM range (0x40000000..0x40050000).
  3. Host C99 (-O2 ASan+UBSan) behavioral checks of c6/periph.c pin allowlist, ADC1 map,
     and TSENS scaling.
  4. Only with --require-toolchain: full 2x reproducible build (cmp=0) of all 4 CHIP=c6 images
     (starter & mcp_rpc, ram & flash), empty nm -u, object-only link trace (zero -lgcc / .a archives),
     0 ROM calls, and esptool --chip esp32c6 image-info validation if esptool is installed.
"""
import argparse
import hashlib
import json
import os
import shutil
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

BAREMETAL_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BAREMETAL_DIR / "tools"))
from rom_calls import rom_calls

C6_CHIP_ID = 13
C6_HP_SRAM_LO = 0x40800000
C6_HP_SRAM_HI = 0x40880000
C6_ROM_STACK_LO = 0x4087C610  # SOC_ROM_STACK_START (0x4087e610) - SOC_ROM_STACK_SIZE (0x2000)
C6_XIP_BASE = 0x42000000
C6_XIP_END = 0x43000000
C6_IRAM_ORIGIN = 0x40800000
C6_IRAM_SIZE = 64 * 1024
C6_DRAM_ORIGIN = 0x40810000
C6_DRAM_SIZE = 128 * 1024
C6_STACK_RESERVE = 8192


def verify_c6_image(image_bytes: bytes, mode: str, manifest: dict | None = None) -> dict:
    """Parse and strictly validate an ESP32-C6 ROM v2 image; raises ValueError on any defect."""
    if len(image_bytes) < 24 + 1 + 32:
        raise ValueError("image too short for header + checksum + SHA-256")

    (
        magic,
        seg_count,
        spi_mode,
        spi_size_freq,
        entry,
        wp_pin,
        chip_id,
        min_rev_legacy,
        min_rev_full,
        max_rev_full,
        hash_appended,
    ) = struct.unpack_from("<4BIB3xHBHH4xB", image_bytes, 0)

    if magic != 0xE9:
        raise ValueError(f"bad ESP image magic: {magic:#x}")
    if chip_id != C6_CHIP_ID:
        raise ValueError(f"expected ESP32-C6 chip_id={C6_CHIP_ID}, got {chip_id}")
    if seg_count != 2:
        raise ValueError(f"expected 2 ROM SRAM segments, got {seg_count}")
    if spi_mode != 2:
        raise ValueError(f"expected DIO spi_mode=2, got {spi_mode}")
    if spi_size_freq != 0x20:
        raise ValueError(f"expected 4MB/80MHz header byte 0x20, got {spi_size_freq:#x}")
    if wp_pin != 0xEE:
        raise ValueError(f"expected disabled wp_pin=0xEE, got {wp_pin:#x}")
    if hash_appended != 1:
        raise ValueError(f"expected hash_appended=1, got {hash_appended}")
    if entry % 4 != 0:
        raise ValueError(f"unaligned entry point: {entry:#x}")
    if min_rev_legacy != 0 or min_rev_full != 0 or max_rev_full != 0xFFFF:
        raise ValueError("unexpected chip revision range in extended header")

    pos = 24
    xor = 0xEF
    parsed_segs = []
    for idx in range(seg_count):
        if pos + 8 > len(image_bytes):
            raise ValueError(f"truncated segment {idx} header")
        load_addr, seg_len = struct.unpack_from("<II", image_bytes, pos)
        pos += 8
        if seg_len == 0 or seg_len % 4 != 0 or pos + seg_len > len(image_bytes):
            raise ValueError(f"invalid segment {idx} length {seg_len}")
        if not (C6_HP_SRAM_LO <= load_addr and load_addr + seg_len <= C6_ROM_STACK_LO):
            raise ValueError(
                f"segment {idx} [{load_addr:#x}..{load_addr + seg_len:#x}) leaves safe HP SRAM below ROM stack"
            )
        payload = image_bytes[pos : pos + seg_len]
        for byte in payload:
            xor ^= byte
        parsed_segs.append((load_addr, seg_len, pos, hashlib.sha256(payload).hexdigest()))
        pos += seg_len

    iram_addr, iram_len, _, _ = parsed_segs[0]
    dram_addr, dram_len, _, _ = parsed_segs[1]
    if iram_addr != C6_IRAM_ORIGIN or iram_len > C6_IRAM_SIZE:
        raise ValueError(f"IRAM segment out of contract: {iram_addr:#x} len={iram_len}")
    if dram_addr != C6_DRAM_ORIGIN or dram_len + C6_STACK_RESERVE > C6_DRAM_SIZE:
        raise ValueError(f"DRAM segment out of contract: {dram_addr:#x} len={dram_len}")
    if not (iram_addr <= entry < iram_addr + iram_len):
        raise ValueError(f"entry {entry:#x} outside IRAM segment [{iram_addr:#x}..{iram_addr + iram_len:#x})")

    pad_len = (-1 - pos) % 16
    if pos + pad_len + 1 + 32 > len(image_bytes):
        raise ValueError("truncated checksum/digest footer")
    if any(b != 0 for b in image_bytes[pos : pos + pad_len]):
        raise ValueError("non-zero alignment padding before XOR checksum")
    checksum_pos = pos + pad_len
    got_xor = image_bytes[checksum_pos]
    if got_xor != xor:
        raise ValueError(f"XOR checksum mismatch: got {got_xor:#x}, expected {xor:#x}")

    digest_start = checksum_pos + 1
    digest_end = digest_start + 32
    got_digest = image_bytes[digest_start:digest_end]
    exp_digest = hashlib.sha256(image_bytes[:digest_start]).digest()
    if got_digest != exp_digest:
        raise ValueError("SHA-256 validation digest mismatch")

    if mode == "ram":
        if digest_end != len(image_bytes):
            raise ValueError(f"unexpected trailing bytes in RAM image: {len(image_bytes) - digest_end}")
    elif mode == "flash":
        if manifest is None:
            raise ValueError("flash verification requires manifest for XIP segments")
        if manifest.get("write_offset") != 0:
            raise ValueError(f"expected ESP32-C6 flash write_offset=0, got {manifest.get('write_offset')}")
        xip_segs = manifest["segments"][2:]
        if len(xip_segs) != 2:
            raise ValueError(f"expected 2 XIP segments in flash manifest, got {len(xip_segs)}")
        prev_end = digest_end
        for xidx, seg in enumerate(xip_segs):
            vaddr = int(seg["addr"], 16)
            off = seg["offset"]
            size = seg["file"]
            if not (C6_XIP_BASE <= vaddr and vaddr + size <= C6_XIP_END):
                raise ValueError(f"XIP segment {xidx} vaddr {vaddr:#x} outside 0x42000000..0x43000000")
            if (vaddr & 0xFFFF) != (off & 0xFFFF):
                raise ValueError(f"XIP segment {xidx} MMU 64KiB page alignment mismatch: vaddr={vaddr:#x} off={off:#x}")
            if off < prev_end or off + size > len(image_bytes):
                raise ValueError(f"XIP segment {xidx} file bounds invalid: off={off} size={size}")
            if any(b != 0xFF for b in image_bytes[prev_end:off]):
                raise ValueError(f"non-0xFF flash padding before XIP segment {xidx}")
            got_hash = hashlib.sha256(image_bytes[off : off + size]).hexdigest()
            if got_hash != seg["sha256"]:
                raise ValueError(f"XIP segment {xidx} SHA-256 mismatch")
            prev_end = off + size
        if prev_end != len(image_bytes):
            raise ValueError("unexpected trailing bytes after final XIP segment")
    else:
        raise ValueError(f"unknown mode: {mode}")

    if manifest is not None:
        if manifest.get("chip") != "c6" or manifest.get("mode") != mode:
            raise ValueError("manifest chip/mode mismatch")
        if manifest.get("rom_calls") != 0:
            raise ValueError(f"manifest reports rom_calls={manifest.get('rom_calls')}")
        if manifest.get("dram", 0) + manifest.get("bss", 0) + C6_STACK_RESERVE > C6_DRAM_SIZE:
            raise ValueError("DRAM + BSS + stack exceeds 128 KiB C6 DRAM budget")
        if manifest.get("sha256") != hashlib.sha256(image_bytes).hexdigest():
            raise ValueError("manifest whole-file SHA-256 mismatch")

    return {
        "chip_id": chip_id,
        "entry": entry,
        "iram_len": iram_len,
        "dram_len": dram_len,
        "checksum": got_xor,
        "validation_hash": got_digest.hex(),
    }


def _make_synthetic_c6_ram_image(
    chip_id: int = C6_CHIP_ID,
    entry: int = 0x40800100,
    iram_addr: int = 0x40800000,
    dram_addr: int = 0x40810000,
) -> bytearray:
    iram = b"\x13\x00\x00\x00" * 128  # 512 bytes of RISC-V NOPs
    dram = b"\xaa\x55\xaa\x55" * 16
    img = bytearray(struct.pack("<4BIB3xHBHH4xB", 0xE9, 2, 2, 0x20, entry, 0xEE, chip_id, 0, 0, 0xFFFF, 1))
    xor = 0xEF
    for addr, chunk in ((iram_addr, iram), (dram_addr, dram)):
        img += struct.pack("<II", addr, len(chunk))
        for b in chunk:
            xor ^= b
        img += chunk
    img += bytes((-1 - len(img)) % 16) + bytes([xor])
    img += hashlib.sha256(img).digest()
    return img


def test_verifier_and_negative_controls() -> None:
    good = _make_synthetic_c6_ram_image()
    info = verify_c6_image(bytes(good), "ram")
    assert info["chip_id"] == C6_CHIP_ID and info["entry"] == 0x40800100

    # Negative 1: corrupted XOR checksum byte (with recomputed SHA-256) must still fail
    bad_xor = bytearray(good[:-32])
    bad_xor[-1] ^= 0x01
    bad_xor += hashlib.sha256(bad_xor).digest()
    _must_fail(lambda: verify_c6_image(bytes(bad_xor), "ram"), "bad XOR checksum")

    # Negative 2: corrupted SHA-256 digest
    bad_sha = bytearray(good)
    bad_sha[-1] ^= 0x80
    _must_fail(lambda: verify_c6_image(bytes(bad_sha), "ram"), "bad SHA-256")

    # Negative 3: wrong chip_id (ESP32-C5=23 and ESP32-C3=5)
    for wrong_cid in (5, 23):
        wrong = _make_synthetic_c6_ram_image(chip_id=wrong_cid)
        _must_fail(lambda w=wrong: verify_c6_image(bytes(w), "ram"), f"wrong chip_id {wrong_cid}")

    # Negative 4: DRAM segment colliding with ESP32-C6 ROM stack (0x4087C610)
    bad_dram = _make_synthetic_c6_ram_image(dram_addr=0x4087D000)
    _must_fail(lambda: verify_c6_image(bytes(bad_dram), "ram"), "ROM stack overlap")

    # Negative 5: entry point outside IRAM segment
    bad_entry = _make_synthetic_c6_ram_image(entry=0x40800400)
    _must_fail(lambda: verify_c6_image(bytes(bad_entry), "ram"), "entry outside IRAM")

    # Negative 6: ROM-call analyzer must catch jumps/calls into ESP32-C6 mask ROM (0x40000000..0x40050000)
    c6_code = [(0x40800000, 0x40801000)]
    bad_asm = (
        "40800100 <evil>:\n"
        "40800100:\t40000537 \tlui\ta0,0x40000\n"
        "40800104:\t60050513 \taddi\ta0,a0,1536\n"
        "40800108:\t000500e7 \tjalr\ta0\n"
        "4080010c:\t00008067 \tret\n"
    )
    hits = rom_calls(bad_asm, c6_code)
    assert len(hits) == 1 and "40800108" in hits[0], f"expected C6 ROM call detection, got {hits}"


def _must_fail(fn, label: str) -> None:
    try:
        fn()
    except ValueError:
        return
    raise AssertionError(f"negative control did not fail: {label}")


def test_c6_periph_host_c99() -> None:
    cc = shutil.which(os.environ.get("HOST_CC", "gcc"))
    if not cc:
        return
    harness = r"""
#include <stdio.h>
#include <stdlib.h>
#include "ebm_c6.h"
static void need(int c, const char *m) {
    if (!c) { fprintf(stderr, "FAIL: %s\n", m); exit(1); }
}
int main(void) {
    /* USB-Serial/JTAG D-/D+ (12, 13) strictly blocked */
    need(!c6_mcp_pin_allowed(12u, 1), "block USB D- GPIO12");
    need(!c6_mcp_pin_allowed(13u, 1), "block USB D+ GPIO13");
    /* MSPI Flash + VDD_SPI (24..30) strictly blocked */
    for (u32 p = 24u; p <= 30u; ++p) need(!c6_mcp_pin_allowed(p, 1), "block flash pin");
    /* Strapping pins (4, 5, 8, 9, 15) strictly blocked */
    need(!c6_mcp_pin_allowed(4u, 1), "block strap GPIO4");
    need(!c6_mcp_pin_allowed(5u, 1), "block strap GPIO5");
    need(!c6_mcp_pin_allowed(8u, 1), "block strap GPIO8");
    need(!c6_mcp_pin_allowed(9u, 1), "block strap GPIO9 BOOT");
    need(!c6_mcp_pin_allowed(15u, 1), "block strap GPIO15");
    need(!c6_mcp_pin_allowed(31u, 0), "block out-of-range GPIO31");
    /* Safe GPIOs allowed */
    need(c6_mcp_pin_allowed(0u, 1), "allow GPIO0");
    need(c6_mcp_pin_allowed(1u, 1), "allow GPIO1");
    need(c6_mcp_pin_allowed(2u, 1), "allow GPIO2");
    need(c6_mcp_pin_allowed(3u, 1), "allow GPIO3");
    need(c6_mcp_pin_allowed(6u, 1), "allow GPIO6");
    need(c6_mcp_pin_allowed(7u, 1), "allow GPIO7");
    need(c6_mcp_pin_allowed(10u, 1), "allow GPIO10");
    need(c6_mcp_pin_allowed(23u, 1), "allow GPIO23");
    /* ADC1 channel map: CH0..CH3 & CH6 allowed; CH4/CH5 strapping blocked; CH7 OOB */
    need(c6_mcp_adc_channel_pin(0u) == 0, "ADC1 CH0 -> GPIO0");
    need(c6_mcp_adc_channel_pin(3u) == 3, "ADC1 CH3 -> GPIO3");
    need(c6_mcp_adc_channel_pin(4u) == -1, "ADC1 CH4 (GPIO4 strap) blocked");
    need(c6_mcp_adc_channel_pin(5u) == -1, "ADC1 CH5 (GPIO5 strap) blocked");
    need(c6_mcp_adc_channel_pin(6u) == 6, "ADC1 CH6 -> GPIO6");
    need(c6_mcp_adc_channel_pin(7u) == -1, "ADC1 CH7 OOB blocked");
    /* TSENS scaling: raw=120 => ~32.11 C; raw=195 => ~65.00 C (<68 C ceiling) */
    i32 t120 = c6_tsens_raw_to_c_x100(120u);
    i32 t195 = c6_tsens_raw_to_c_x100(195u);
    need(t120 == 3211, "tsens raw 120 == 32.11 C");
    need(t195 == 6500, "tsens raw 195 == 65.00 C");
    return 0;
}
"""
    with tempfile.TemporaryDirectory(prefix="ebm_c6_host_") as tmp:
        src = Path(tmp) / "harness.c"
        src.write_text(harness)
        exe = Path(tmp) / "c6_host"
        subprocess.run(
            [
                cc,
                "-std=c99",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-O2",
                "-g",
                "-fsanitize=address,undefined",
                "-fno-sanitize-recover=all",
                "-DEBM_HOST",
                f"-I{BAREMETAL_DIR / 'c6'}",
                str(BAREMETAL_DIR / "c6" / "periph.c"),
                str(src),
                "-o",
                str(exe),
            ],
            check=True,
        )
        subprocess.run([str(exe)], check=True)


def _find_rv32_bin_dir() -> str | None:
    found = shutil.which("riscv32-esp-elf-gcc")
    if found:
        return str(Path(found).parent)
    pio = Path.home() / ".platformio" / "packages" / "toolchain-riscv32-esp" / "bin"
    if (pio / "riscv32-esp-elf-gcc").is_file():
        return str(pio)
    return None


def _find_esptool() -> str | None:
    for cand in ("esptool", "esptool.py"):
        found = shutil.which(cand)
        if found:
            return found
    pio = Path.home() / ".platformio" / "penv" / "bin" / "esptool"
    if pio.is_file():
        return str(pio)
    return None


def test_c6_cross_builds() -> list[dict]:
    rv32_dir = _find_rv32_bin_dir()
    if not rv32_dir:
        raise RuntimeError("riscv32-esp-elf-gcc not found")

    env = os.environ.copy()
    env["PATH"] = rv32_dir + os.pathsep + env.get("PATH", "")
    esptool_bin = _find_esptool()
    results = []

    with tempfile.TemporaryDirectory(prefix="ebm_c6_build_") as tmp:
        tmp_path = Path(tmp)
        for app in ("starter", "mcp_rpc"):
            for target in ("ram", "flash"):
                out1 = tmp_path / "first"
                out2 = tmp_path / "second"
                for out in (out1, out2):
                    subprocess.run(
                        ["make", "CHIP=c6", f"APP={app}", f"TARGET={target}", f"OUT={out}"],
                        cwd=BAREMETAL_DIR,
                        env=env,
                        check=True,
                        stdout=subprocess.DEVNULL,
                    )
                stem = f"ebm_c6_{app}_{target}"
                for ext in ("elf", "bin", "json"):
                    b1 = (out1 / f"{stem}.{ext}").read_bytes()
                    b2 = (out2 / f"{stem}.{ext}").read_bytes()
                    if b1 != b2:
                        raise AssertionError(f"2x reproducibility mismatch for {stem}.{ext}")

                undef = (out1 / f"{stem}.undefined").read_bytes()
                assert len(undef) == 0, f"non-empty nm -u for {stem}: {undef!r}"

                link_lines = [ln.strip() for ln in (out1 / f"{stem}.link").read_text().splitlines() if ln.strip()]
                assert link_lines, f"empty link trace for {stem}"
                for ln in link_lines:
                    assert ln.endswith(".o"), f"non-object archive linked into {stem}: {ln}"
                    assert "libgcc" not in ln and "-lgcc" not in ln, f"libgcc linked into {stem}: {ln}"

                manifest = json.loads((out1 / f"{stem}.json").read_text())
                bin_bytes = (out1 / f"{stem}.bin").read_bytes()
                info = verify_c6_image(bin_bytes, target, manifest)

                code_ranges = []
                for idx, seg in enumerate(manifest["segments"]):
                    if idx in (0, 2):  # IRAM (.text) and Flash XIP (.xip_text)
                        addr = int(seg["addr"], 16)
                        code_ranges.append((addr, addr + seg["file"]))
                calls = rom_calls((out1 / f"{stem}.asm").read_text(), code_ranges)
                assert calls == [], f"ROM calls found in {stem}: {calls}"

                if esptool_bin:
                    proc = subprocess.run(
                        [esptool_bin, "--chip", "esp32c6", "image-info", str(out1 / f"{stem}.bin")],
                        capture_output=True,
                        text=True,
                        check=True,
                    )
                    out_txt = proc.stdout
                    assert "Chip ID: 13 (ESP32-C6)" in out_txt, out_txt
                    assert "(valid)" in out_txt and "Validation hash:" in out_txt, out_txt
                    assert out_txt.count("(valid)") >= 2, out_txt

                results.append(
                    {
                        "name": f"{stem}.bin",
                        "bytes": len(bin_bytes),
                        "entry": hex(info["entry"]),
                        "sha256": manifest["sha256"],
                    }
                )
    return results


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--require-toolchain", action="store_true", help="also build all four images twice")
    args = ap.parse_args()

    test_verifier_and_negative_controls()
    test_c6_periph_host_c99()
    if not args.require_toolchain:
        print("C6_HOST_CHECKS_PASS (no images built)")
        return
    built = test_c6_cross_builds()
    print(f"C6_IMAGE_TEST_PASS built={len(built)} (L2 compile/image-format verified)")
    for row in built:
        print(f"  {row['sha256']}  {row['name']}  bytes={row['bytes']} entry={row['entry']}")


if __name__ == "__main__":
    main()
