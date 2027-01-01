# SPDX-License-Identifier: MIT OR Apache-2.0
"""L2 host verification suite for the ESP32-P4 (RV32IMAFC) zero-SDK bare-metal core.

Verifies:
  1. Pure-Python ESP32-P4 ROM v2 image validator (chip_id=18, universal collision-free HP L2MEM
     window 0x4FF40000..0x4FF80000 across rev1 and rev3+, entry point in IRAM, XOR checksum,
     SHA-256 digest, Flash write_offset=0x2000 & XIP 0x40000000..0x44000000 layout) plus
     fail-closed negative controls.
  2. ROM-call analyzer coverage for ESP32-P4 HP mask ROM (0x4FC00000..0x4FC20000) and LP mask
     ROM (0x50100000..0x50104000), while allowing legitimate Flash XIP code at 0x40006000.
  3. Host C99 (-O2 ASan+UBSan) behavioral checks of p4/periph.c pin allowlist, ADC1 map
     (GPIO16..GPIO23), and TSENS scaling.
  4. Only with --require-toolchain: full 2x reproducible build (cmp=0) of all 4 CHIP=p4 images
     (starter & mcp_rpc, ram & flash), CLOCK=xtal clean builds, empty nm -u, object-only link
     trace (zero -lgcc / .a archives), 0 ROM calls, and esptool --chip esp32p4 image-info
     validation if esptool is installed.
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

P4_CHIP_ID = 18
P4_SAFE_L2MEM_LO = 0x4FF40000  # above rev1 ROM reserve (0x4FF40000) & rev3 max 256 KiB L2 Cache
P4_SAFE_L2MEM_HI = 0x4FF80000  # below rev1 max 256 KiB L2 Cache (0x4FF80000) & rev3 ROM buffers (0x4FFA96B8)
P4_FLASH_OFFSET = 0x2000       # ESP32P4ROM.BOOTLOADER_FLASH_OFFSET
P4_XIP_BASE = 0x40000000       # SOC_IROM_LOW / SOC_DROM_LOW
P4_XIP_END = 0x44000000        # SOC_IROM_HIGH / SOC_DROM_HIGH
P4_IRAM_ORIGIN = 0x4FF40000
P4_IRAM_SIZE = 64 * 1024
P4_DRAM_ORIGIN = 0x4FF50000
P4_DRAM_SIZE = 128 * 1024
P4_STACK_RESERVE = 8192


def verify_p4_image(image_bytes: bytes, mode: str, manifest: dict | None = None) -> dict:
    """Parse and strictly validate an ESP32-P4 ROM v2 image; raises ValueError on any defect."""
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
    if chip_id != P4_CHIP_ID:
        raise ValueError(f"expected ESP32-P4 chip_id={P4_CHIP_ID}, got {chip_id}")
    if seg_count != 2:
        raise ValueError(f"expected 2 ROM SRAM segments, got {seg_count}")
    if spi_mode != 2:
        raise ValueError(f"expected DIO spi_mode=2, got {spi_mode}")
    if spi_size_freq != 0x20:
        raise ValueError(f"expected 4MB/40MHz header byte 0x20, got {spi_size_freq:#x}")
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
        if not (P4_SAFE_L2MEM_LO <= load_addr and load_addr + seg_len <= P4_SAFE_L2MEM_HI):
            raise ValueError(
                f"segment {idx} [{load_addr:#x}..{load_addr + seg_len:#x}) leaves universal safe HP L2MEM window"
            )
        payload = image_bytes[pos : pos + seg_len]
        for byte in payload:
            xor ^= byte
        parsed_segs.append((load_addr, seg_len, pos, hashlib.sha256(payload).hexdigest()))
        pos += seg_len

    iram_addr, iram_len, _, _ = parsed_segs[0]
    dram_addr, dram_len, _, _ = parsed_segs[1]
    if iram_addr != P4_IRAM_ORIGIN or iram_len > P4_IRAM_SIZE:
        raise ValueError(f"IRAM segment out of contract: {iram_addr:#x} len={iram_len}")
    if dram_addr != P4_DRAM_ORIGIN or dram_len + P4_STACK_RESERVE > P4_DRAM_SIZE:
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
        if manifest.get("write_offset") != P4_FLASH_OFFSET:
            raise ValueError(
                f"expected ESP32-P4 flash write_offset={P4_FLASH_OFFSET:#x}, got {manifest.get('write_offset')}"
            )
        xip_segs = manifest["segments"][2:]
        if len(xip_segs) != 2:
            raise ValueError(f"expected 2 XIP segments in flash manifest, got {len(xip_segs)}")
        prev_end = digest_end
        for xidx, seg in enumerate(xip_segs):
            vaddr = int(seg["addr"], 16)
            off = seg["offset"]
            size = seg["file"]
            if not (P4_XIP_BASE <= vaddr and vaddr + size <= P4_XIP_END):
                raise ValueError(f"XIP segment {xidx} vaddr {vaddr:#x} outside 0x40000000..0x44000000")
            if (vaddr & 0xFFFF) != ((off + P4_FLASH_OFFSET) & 0xFFFF):
                raise ValueError(
                    f"XIP segment {xidx} MMU 64KiB page alignment mismatch: "
                    f"vaddr={vaddr:#x} flash_paddr={off + P4_FLASH_OFFSET:#x}"
                )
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
        if manifest.get("chip") != "p4" or manifest.get("mode") != mode:
            raise ValueError("manifest chip/mode mismatch")
        if manifest.get("rom_calls") != 0:
            raise ValueError(f"manifest reports rom_calls={manifest.get('rom_calls')}")
        if manifest.get("dram", 0) + manifest.get("bss", 0) + P4_STACK_RESERVE > P4_DRAM_SIZE:
            raise ValueError("DRAM + BSS + stack exceeds 128 KiB P4 DRAM budget")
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


def _make_synthetic_p4_ram_image(
    chip_id: int = P4_CHIP_ID,
    entry: int = 0x4FF40100,
    iram_addr: int = 0x4FF40000,
    dram_addr: int = 0x4FF50000,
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


def _must_fail(fn, label: str) -> None:
    try:
        fn()
    except ValueError:
        return
    raise AssertionError(f"negative control did not fail: {label}")


def test_verifier_and_negative_controls() -> None:
    good = _make_synthetic_p4_ram_image()
    info = verify_p4_image(bytes(good), "ram")
    assert info["chip_id"] == P4_CHIP_ID and info["entry"] == 0x4FF40100

    # Negative 1: corrupted XOR checksum byte (with recomputed SHA-256) must still fail
    bad_xor = bytearray(good[:-32])
    bad_xor[-1] ^= 0x01
    bad_xor += hashlib.sha256(bad_xor).digest()
    _must_fail(lambda: verify_p4_image(bytes(bad_xor), "ram"), "bad XOR checksum")

    # Negative 2: corrupted SHA-256 digest
    bad_sha = bytearray(good)
    bad_sha[-1] ^= 0x80
    _must_fail(lambda: verify_p4_image(bytes(bad_sha), "ram"), "bad SHA-256")

    # Negative 3: wrong chip_id (C3=5, S3=9, C6=13, C5=23)
    for wrong_cid in (5, 9, 13, 23):
        wrong = _make_synthetic_p4_ram_image(chip_id=wrong_cid)
        _must_fail(lambda w=wrong: verify_p4_image(bytes(w), "ram"), f"wrong chip_id {wrong_cid}")

    # Negative 4: IRAM colliding with rev1 ROM / rev3 L2 Cache (< 0x4FF40000)
    bad_low = _make_synthetic_p4_ram_image(iram_addr=0x4FF10000, entry=0x4FF10100)
    _must_fail(lambda: verify_p4_image(bytes(bad_low), "ram"), "rev1 ROM / rev3 L2 cache overlap")

    # Negative 5: DRAM colliding with rev1 L2 Cache / rev3 ROM buffers (>= 0x4FF80000)
    bad_high = _make_synthetic_p4_ram_image(dram_addr=0x4FFA0000)
    _must_fail(lambda: verify_p4_image(bytes(bad_high), "ram"), "rev1 L2 cache / rev3 ROM overlap")

    # Negative 6: entry point outside IRAM segment
    bad_entry = _make_synthetic_p4_ram_image(entry=0x4FF40400)
    _must_fail(lambda: verify_p4_image(bytes(bad_entry), "ram"), "entry outside IRAM")

    # Negative 7: ROM-call analyzer must catch indirect calls into ESP32-P4 HP ROM (0x4FC00000)
    # and LP ROM (0x50100000) while allowing legitimate P4 Flash XIP at 0x40006000.
    p4_code = [(0x4FF40000, 0x4FF41000), (0x40006000, 0x40007000)]
    bad_hp_rom = (
        "4ff40100 <evil_hp>:\n"
        "4ff40100:\t4fc00537 \tlui\ta0,0x4fc00\n"
        "4ff40104:\t60050513 \taddi\ta0,a0,1536\n"
        "4ff40108:\t000500e7 \tjalr\ta0\n"
        "4ff4010c:\t00008067 \tret\n"
    )
    hits_hp = rom_calls(bad_hp_rom, p4_code)
    assert len(hits_hp) == 1 and "4ff40108" in hits_hp[0], f"expected P4 HP ROM detection, got {hits_hp}"

    bad_lp_rom = (
        "4ff40200 <evil_lp>:\n"
        "4ff40200:\t50100537 \tlui\ta0,0x50100\n"
        "4ff40204:\t10050513 \taddi\ta0,a0,256\n"
        "4ff40208:\t000500e7 \tjalr\ta0\n"
        "4ff4020c:\t00008067 \tret\n"
    )
    hits_lp = rom_calls(bad_lp_rom, p4_code)
    assert len(hits_lp) == 1 and "4ff40208" in hits_lp[0], f"expected P4 LP ROM detection, got {hits_lp}"

    good_xip = (
        "40006000 <xip_helper>:\n"
        "40006000:\t00008067 \tret\n"
        "\n"
        "40006010 <xip_caller>:\n"
        "40006010:\t00000097 \tauipc\tra,0x0\n"
        "40006014:\tff0080e7 \tjalr\t-16(ra) # 40006000 <xip_helper>\n"
        "40006018:\t00008067 \tret\n"
    )
    hits_xip = rom_calls(good_xip, p4_code)
    assert hits_xip == [], f"false positive on P4 Flash XIP at 0x40006000: {hits_xip}"


def test_p4_periph_host_c99() -> None:
    cc = shutil.which(os.environ.get("HOST_CC", "gcc"))
    if not cc:
        return
    harness = r"""
#include <stdio.h>
#include <stdlib.h>
#include "ebm_p4.h"
static void need(int c, const char *m) {
    if (!c) { fprintf(stderr, "FAIL: %s\n", m); exit(1); }
}
int main(void) {
    /* USB-Serial/JTAG PHY0 (24, 25) and USB-OTG PHY1 (26, 27) strictly blocked */
    for (u32 p = 24u; p <= 27u; ++p) need(!p4_mcp_pin_allowed(p, 1), "block USB PHY pin");
    /* Strapping pins + UART0 TX/RX (32..38) strictly blocked */
    for (u32 p = 32u; p <= 38u; ++p) need(!p4_mcp_pin_allowed(p, 1), "block strap/UART0 pin");
    /* Out-of-range (>54) blocked */
    need(!p4_mcp_pin_allowed(55u, 0), "block OOB GPIO55");
    need(!p4_mcp_pin_allowed(99u, 1), "block OOB GPIO99");
    /* Safe GPIOs allowed across bank 0 and bank 1 */
    need(p4_mcp_pin_allowed(0u, 1), "allow GPIO0");
    need(p4_mcp_pin_allowed(16u, 1), "allow GPIO16");
    need(p4_mcp_pin_allowed(23u, 1), "allow GPIO23");
    need(p4_mcp_pin_allowed(28u, 1), "allow GPIO28");
    need(p4_mcp_pin_allowed(31u, 1), "allow GPIO31");
    need(p4_mcp_pin_allowed(39u, 1), "allow GPIO39");
    need(p4_mcp_pin_allowed(54u, 1), "allow GPIO54");
    /* ADC1 channel map: CH0..CH7 -> GPIO16..GPIO23; CH8 OOB */
    for (u32 ch = 0u; ch <= 7u; ++ch) {
        need(p4_mcp_adc_channel_pin(ch) == (int)(16u + ch), "ADC1 CH0..7 -> GPIO16..23");
    }
    need(p4_mcp_adc_channel_pin(8u) == -1, "ADC1 CH8 OOB blocked");
    /* TSENS scaling: raw=120 => 32.11 C; raw=195 => 65.00 C */
    need(p4_tsens_raw_to_c_x100(120u) == 3211, "tsens raw 120 == 32.11 C");
    need(p4_tsens_raw_to_c_x100(195u) == 6500, "tsens raw 195 == 65.00 C");
    return 0;
}
"""
    with tempfile.TemporaryDirectory(prefix="ebm_p4_host_") as tmp:
        src = Path(tmp) / "harness.c"
        src.write_text(harness)
        exe = Path(tmp) / "p4_host"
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
                f"-I{BAREMETAL_DIR / 'p4'}",
                str(BAREMETAL_DIR / "p4" / "periph.c"),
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


def test_p4_cross_builds() -> list[dict]:
    rv32_dir = _find_rv32_bin_dir()
    if not rv32_dir:
        raise RuntimeError("riscv32-esp-elf-gcc not found")

    env = os.environ.copy()
    env["PATH"] = rv32_dir + os.pathsep + env.get("PATH", "")
    esptool_bin = _find_esptool()
    results = []

    with tempfile.TemporaryDirectory(prefix="ebm_p4_build_") as tmp:
        tmp_path = Path(tmp)
        for app in ("starter", "mcp_rpc"):
            for target in ("ram", "flash"):
                out1 = tmp_path / "first"
                out2 = tmp_path / "second"
                for out in (out1, out2):
                    subprocess.run(
                        ["make", "CHIP=p4", f"APP={app}", f"TARGET={target}", f"OUT={out}"],
                        cwd=BAREMETAL_DIR,
                        env=env,
                        check=True,
                        stdout=subprocess.DEVNULL,
                    )
                stem = f"ebm_p4_{app}_{target}"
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
                info = verify_p4_image(bin_bytes, target, manifest)

                code_ranges = []
                for idx, seg in enumerate(manifest["segments"]):
                    if idx in (0, 2):  # IRAM (.text) and Flash XIP (.xip_text)
                        addr = int(seg["addr"], 16)
                        code_ranges.append((addr, addr + seg["file"]))
                calls = rom_calls((out1 / f"{stem}.asm").read_text(), code_ranges)
                assert calls == [], f"ROM calls found in {stem}: {calls}"

                if esptool_bin:
                    proc = subprocess.run(
                        [esptool_bin, "--chip", "esp32p4", "image-info", str(out1 / f"{stem}.bin")],
                        capture_output=True,
                        text=True,
                        check=True,
                    )
                    out_txt = proc.stdout
                    assert "Chip ID: 18 (ESP32-P4)" in out_txt, out_txt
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

        # Verify CLOCK=xtal builds cleanly with -Werror for both apps (RAM + Flash)
        for app, target in (("starter", "ram"), ("mcp_rpc", "flash")):
            xtal_out = tmp_path / f"xtal_{app}_{target}"
            subprocess.run(
                ["make", "CHIP=p4", f"APP={app}", f"TARGET={target}", "CLOCK=xtal", f"OUT={xtal_out}"],
                cwd=BAREMETAL_DIR,
                env=env,
                check=True,
                stdout=subprocess.DEVNULL,
            )
            stem = f"ebm_p4_{app}_{target}"
            manifest = json.loads((xtal_out / f"{stem}.json").read_text())
            assert manifest["mhz"] == 40, manifest
            verify_p4_image((xtal_out / f"{stem}.bin").read_bytes(), target, manifest)

    return results


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--require-toolchain", action="store_true", help="also build all four images twice")
    args = ap.parse_args()

    test_verifier_and_negative_controls()
    test_p4_periph_host_c99()
    if not args.require_toolchain:
        print("P4_HOST_CHECKS_PASS (no images built)")
        return
    built = test_p4_cross_builds()
    print(f"P4_IMAGE_TEST_PASS built={len(built)} (L2 compile/image-format verified)")
    for row in built:
        print(f"  {row['sha256']}  {row['name']}  bytes={row['bytes']} entry={row['entry']}")


if __name__ == "__main__":
    main()
