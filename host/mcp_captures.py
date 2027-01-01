# SPDX-License-Identifier: MIT OR Apache-2.0
"""Capture-handle LRU artifact store, EBM1 verification, waveform stats, slicing, and VCD export."""

from __future__ import annotations

import datetime
import hashlib
import io
import json
import math
import os
import re
import statistics
import time
import uuid
from pathlib import Path
from typing import Any

import ebm_stream

DEFAULT_MAX_CAPTURES = 50
DEFAULT_MAX_BYTES = 256 * 1024 * 1024  # 256 MiB
DEFAULT_OUTPUT_LIMIT_BYTES = 24 * 1024  # 24 KiB

_SAFE_ID_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_-]{0,63}$")

_EBM1_ERR_MAP = {
    "crc": "EBM1 CRC-32C mismatch",
    "header": "bad EBM1 header",
    "length": "bad EBM1 frame length",
    "close shape": "bad EBM1 close frame",
    "unfinished": "EBM1 close frame marked unfinished",
    "conservation": "EBM1 close conservation failed",
    "trailing": "trailing bytes after EBM1 close",
    "truncated or missing close": "truncated EBM1 stream or missing close frame",
}


def default_capture_dir() -> Path:
    override = os.environ.get("ESP32_MCP_CAPTURE_DIR")
    if override:
        return Path(override).expanduser()
    return Path.home() / ".cache" / "esp-metal" / "captures"


def _utc_now() -> str:
    return datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


def _sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def verify_ebm1_stream(raw: bytes) -> tuple[int, list[int], int]:
    """Verify a finite EBM1 v1 stream + CLOSE frame via ebm_stream; fail closed on any error."""
    samples: list[int] = []
    try:
        frames, count, wire = ebm_stream.verify(
            io.BytesIO(raw),
            on_frame=lambda _seq, vals: samples.extend(vals),
        )
    except ValueError as exc:
        msg = str(exc)
        raise ValueError(_EBM1_ERR_MAP.get(msg, f"EBM1 verify failed: {msg}")) from exc
    if count != len(samples):
        raise ValueError("EBM1 sample count mismatch")
    return frames, samples, wire


def summarize_waveform(
    samples: list[int],
    rate_hz: float = 0.0,
    threshold: int | None = None,
) -> dict[str, Any]:
    """Compute compact statistics, edge/frequency/duty estimates, and narrow-glitch scan."""
    n = len(samples)
    if n == 0:
        return {
            "samples": 0,
            "rate_hz": rate_hz,
            "duration_ms": 0.0 if rate_hz > 0 else None,
            "min": None,
            "max": None,
            "mean": None,
            "std_dev": None,
            "vpp_codes": 0,
            "unit": "raw_12bit_adc_code",
            "flat": True,
            "threshold": threshold,
            "rising_edges": 0,
            "falling_edges": 0,
            "edge_count": 0,
            "est_freq_hz": 0.0,
            "duty_pct": 0.0,
            "glitches": {"count": 0, "indices": []},
        }

    min_v = min(samples)
    max_v = max(samples)
    vpp = max_v - min_v
    mean_v = sum(samples) / n
    var_v = sum((x - mean_v) ** 2 for x in samples) / n
    std_v = math.sqrt(var_v)

    thr = float(threshold) if threshold is not None else (min_v + max_v) / 2.0
    high_cnt = sum(1 for x in samples if x >= thr)
    duty_pct = round(100.0 * high_cnt / n, 2)

    flat = threshold is None and vpp < 64
    rising: list[int] = []
    falling: list[int] = []
    edges: list[tuple[int, int]] = []  # (sample_idx, new_state 0|1)

    if not flat:
        hyst = max(8.0, vpp * 0.08) if vpp >= 64 else 0.0
        hi = thr + hyst
        lo = thr - hyst
        state = 1 if samples[0] >= thr else 0
        for idx, val in enumerate(samples[1:], 1):
            if state == 0 and val >= hi:
                state = 1
                rising.append(idx)
                edges.append((idx, 1))
            elif state == 1 and val <= lo:
                state = 0
                falling.append(idx)
                edges.append((idx, 0))

    est_freq_hz = 0.0
    if rate_hz > 0:
        ref_edges = rising if len(rising) >= 2 else falling
        if len(ref_edges) >= 2:
            periods = [ref_edges[i + 1] - ref_edges[i] for i in range(len(ref_edges) - 1)]
            med_period = statistics.median(periods)
            if med_period > 0:
                est_freq_hz = round(rate_hz / med_period, 2)

    glitch_indices: list[int] = []
    if len(edges) >= 2:
        widths = [edges[i + 1][0] - edges[i][0] for i in range(len(edges) - 1)]
        med_w = statistics.median(widths) if len(widths) >= 4 else 0.0
        short_cut = max(2.0, med_w * 0.25) if med_w > 0 else 2.0
        for i, w in enumerate(widths):
            if w == 1 or (len(widths) >= 4 and w < short_cut):
                glitch_indices.append(edges[i][0])

    return {
        "samples": n,
        "rate_hz": rate_hz,
        "duration_ms": round(n * 1000.0 / rate_hz, 4) if rate_hz > 0 else None,
        "min": min_v,
        "max": max_v,
        "mean": round(mean_v, 3),
        "std_dev": round(std_v, 3),
        "vpp_codes": vpp,
        "unit": "raw_12bit_adc_code",
        "flat": flat,
        "threshold": round(thr, 2),
        "rising_edges": len(rising),
        "falling_edges": len(falling),
        "edge_count": len(edges),
        "est_freq_hz": est_freq_hz,
        "duty_pct": duty_pct,
        "glitches": {"count": len(glitch_indices), "indices": glitch_indices[:10]},
    }


def slice_waveform(
    samples: list[int],
    start_sample: int,
    count: int,
    max_points: int = 200,
) -> dict[str, Any]:
    """Return an exact window (when <= max_points) or spike-preserving min/max envelope."""
    total = len(samples)
    if start_sample < 0 or count < 1 or max_points < 2:
        raise ValueError("invalid slice parameters")
    if start_sample >= total:
        return {
            "mode": "exact",
            "start_sample": start_sample,
            "count": 0,
            "total_samples": total,
            "samples": [],
        }

    end = min(total, start_sample + count)
    window = samples[start_sample:end]
    n = len(window)
    if n <= max_points:
        return {
            "mode": "exact",
            "start_sample": start_sample,
            "count": n,
            "total_samples": total,
            "samples": window,
        }

    buckets = min(max_points, n)
    envelope: list[list[int]] = []
    for b in range(buckets):
        i0 = (b * n) // buckets
        i1 = ((b + 1) * n) // buckets
        if i1 <= i0:
            i1 = i0 + 1
        seg = window[i0:i1]
        envelope.append([start_sample + i0, min(seg), max(seg)])
    return {
        "mode": "minmax_envelope",
        "start_sample": start_sample,
        "count": n,
        "total_samples": total,
        "buckets": len(envelope),
        "envelope_format": "[sample_index, min_code, max_code]",
        "envelope": envelope,
    }


def export_vcd_text(
    samples: list[int],
    rate_hz: float,
    threshold: int | None = None,
    include_bits: bool = True,
    module_name: str = "esp32_scope",
) -> tuple[str, dict[str, Any]]:
    """Build standard IEEE 1364 VCD text for a waveform."""
    eff_rate = rate_hz if rate_hz and rate_hz > 0 else 50000.0
    dt_ns = max(1, round(1_000_000_000.0 / eff_rate))
    min_v = min(samples) if samples else 0
    max_v = max(samples) if samples else 0
    thr = float(threshold) if threshold is not None else (min_v + max_v) / 2.0
    bus_width = 12 if (0 <= min_v and max_v <= 4095) else 16
    bus_mask = (1 << bus_width) - 1

    lines = [
        f"$date {_utc_now()} $end",
        "$version esp-metal-mcp 0.3.0 $end",
        "$timescale 1 ns $end",
        f"$scope module {module_name} $end",
        "$var wire 1 ! dig $end",
    ]
    signals = ["dig"]
    if include_bits:
        lines.append(f'$var wire {bus_width} " adc [{bus_width - 1}:0] $end')
        signals.append(f"adc[{bus_width - 1}:0]")
    lines.extend(["$upscope $end", "$enddefinitions $end"])

    if samples:
        dig0 = 1 if samples[0] >= thr else 0
        adc0 = samples[0] & bus_mask
        lines.append("#0")
        lines.append("$dumpvars")
        lines.append(f"{dig0}!")
        if include_bits:
            lines.append(f'b{adc0:0{bus_width}b} "')
        lines.append("$end")

        prev_dig = dig0
        prev_adc = adc0
        for idx, val in enumerate(samples[1:], 1):
            cur_dig = 1 if val >= thr else 0
            cur_adc = val & bus_mask
            changed_dig = cur_dig != prev_dig
            changed_adc = include_bits and cur_adc != prev_adc
            if changed_dig or changed_adc:
                lines.append(f"#{idx * dt_ns}")
                if changed_dig:
                    lines.append(f"{cur_dig}!")
                    prev_dig = cur_dig
                if changed_adc:
                    lines.append(f'b{cur_adc:0{bus_width}b} "')
                    prev_adc = cur_adc
        lines.append(f"#{len(samples) * dt_ns}")

    text = "\n".join(lines) + "\n"
    meta = {
        "timescale": "1 ns",
        "step_ns": dt_ns,
        "samples": len(samples),
        "threshold": round(thr, 2),
        "signals": signals,
    }
    return text, meta


class CaptureStore:
    """LRU-bounded capture and spill artifact store on local disk (lazy-created)."""

    def __init__(
        self,
        root: Path | str | None = None,
        max_captures: int = DEFAULT_MAX_CAPTURES,
        max_bytes: int = DEFAULT_MAX_BYTES,
    ):
        self.root = Path(root).expanduser() if root is not None else default_capture_dir()
        self.max_captures = max(1, int(max_captures))
        self.max_bytes = max(4096, int(max_bytes))
        self._access_tick = 0

    def _ensure_dir(self) -> None:
        self.root.mkdir(parents=True, exist_ok=True)
        try:
            os.chmod(self.root, 0o700)
        except OSError:
            pass

    @property
    def _index_path(self) -> Path:
        return self.root / "index.json"

    def _next_tick(self, index: dict[str, Any]) -> int:
        self._access_tick = max(self._access_tick, int(index.get("tick", 0))) + 1
        index["tick"] = self._access_tick
        return self._access_tick

    def _load_index(self) -> dict[str, Any]:
        if not self._index_path.exists():
            return {"version": 1, "tick": 0, "captures": {}, "spills": {}}
        try:
            data = json.loads(self._index_path.read_text(encoding="utf-8"))
            if isinstance(data, dict) and isinstance(data.get("captures"), dict):
                data.setdefault("spills", {})
                data.setdefault("tick", 0)
                return data
        except (OSError, ValueError):
            pass
        return {"version": 1, "tick": 0, "captures": {}, "spills": {}}

    def _save_index(self, index: dict[str, Any]) -> None:
        self._ensure_dir()
        tmp = self.root / f".index.{os.getpid()}.{uuid.uuid4().hex[:8]}.tmp"
        tmp.write_text(json.dumps(index, separators=(",", ":"), sort_keys=True) + "\n", encoding="utf-8")
        try:
            os.chmod(tmp, 0o600)
        except OSError:
            pass
        os.replace(tmp, self._index_path)

    @staticmethod
    def _validate_id(capture_id: str) -> str:
        if not isinstance(capture_id, str) or not _SAFE_ID_RE.fullmatch(capture_id):
            raise ValueError(f"invalid capture_id: {capture_id!r}")
        return capture_id

    def _entry_bytes(self, files: list[str]) -> int:
        total = 0
        for name in files:
            p = self.root / name
            try:
                total += p.stat().st_size
            except OSError:
                pass
        return total

    def _remove_files(self, files: list[str]) -> None:
        for name in files:
            try:
                (self.root / name).unlink(missing_ok=True)
            except OSError:
                pass

    def _evict_lru(self, index: dict[str, Any]) -> list[str]:
        evicted: list[str] = []
        captures: dict[str, dict[str, Any]] = index["captures"]
        spills: dict[str, dict[str, Any]] = index["spills"]

        # Recompute actual file sizes and drop ghost entries whose .ebm1 vanished.
        for cid in list(captures.keys()):
            ebm_path = self.root / f"{cid}.ebm1"
            if not ebm_path.exists():
                self._remove_files(captures[cid].get("files", []))
                captures.pop(cid, None)
            else:
                captures[cid]["disk_bytes"] = self._entry_bytes(captures[cid].get("files", []))

        for sid in list(spills.keys()):
            p = self.root / spills[sid].get("file", "")
            if not p.exists():
                spills.pop(sid, None)
            else:
                spills[sid]["disk_bytes"] = p.stat().st_size

        def total_bytes() -> int:
            return sum(e.get("disk_bytes", 0) for e in captures.values()) + sum(
                e.get("disk_bytes", 0) for e in spills.values()
            )

        # Enforce capture count cap first (oldest LRU evicted).
        while len(captures) > self.max_captures:
            victim = min(captures.items(), key=lambda kv: (kv[1].get("lru_tick", 0), kv[1].get("created_at", "")))[0]
            self._remove_files(captures[victim].get("files", []))
            captures.pop(victim, None)
            evicted.append(victim)

        # Enforce total byte cap (evict oldest spills first, then oldest captures).
        while total_bytes() > self.max_bytes and spills:
            victim = min(spills.items(), key=lambda kv: (kv[1].get("lru_tick", 0), kv[1].get("created_at", "")))[0]
            self._remove_files([spills[victim].get("file", "")])
            spills.pop(victim, None)
            evicted.append(victim)

        while total_bytes() > self.max_bytes and len(captures) > 1:
            victim = min(captures.items(), key=lambda kv: (kv[1].get("lru_tick", 0), kv[1].get("created_at", "")))[0]
            self._remove_files(captures[victim].get("files", []))
            captures.pop(victim, None)
            evicted.append(victim)

        return evicted

    def save_capture(
        self,
        raw_ebm1: bytes,
        *,
        chip: str = "unknown",
        ch: int = 0,
        rate_hz: float = 0.0,
        requested_rate_hz: float | None = None,
        actual_rate_hz: float | None = None,
        stim: int = 0,
        port: str | None = None,
        extra: dict[str, Any] | None = None,
        return_samples: bool = False,
    ) -> dict[str, Any]:
        """Verify raw EBM1 bytes fail-closed, persist to LRU store, and return receipt + summary."""
        frames, samples, wire = verify_ebm1_stream(raw_ebm1)
        self._ensure_dir()
        ts = time.strftime("%Y%m%d_%H%M%S", time.gmtime())
        capture_id = f"cap_{ts}_{uuid.uuid4().hex[:6]}"
        ebm_name = f"{capture_id}.ebm1"
        meta_name = f"{capture_id}.meta.json"
        ebm_path = self.root / ebm_name
        meta_path = self.root / meta_name

        eff_rate = actual_rate_hz if actual_rate_hz else rate_hz
        summary = summarize_waveform(samples, rate_hz=eff_rate)
        digest = _sha256_bytes(raw_ebm1)
        created = _utc_now()

        meta = {
            "capture_id": capture_id,
            "created_at": created,
            "chip": chip,
            "ch": ch,
            "rate_hz": rate_hz,
            "requested_rate_hz": requested_rate_hz if requested_rate_hz is not None else rate_hz,
            "actual_rate_hz": eff_rate,
            "stim": stim,
            "port": port,
            "frames": frames,
            "samples": len(samples),
            "wire_bytes": wire,
            "sha256": digest,
            "verified": True,
            "summary": summary,
        }
        if extra:
            meta["extra"] = extra

        ebm_path.write_bytes(raw_ebm1)
        meta_path.write_text(json.dumps(meta, separators=(",", ":"), sort_keys=True) + "\n", encoding="utf-8")
        for p in (ebm_path, meta_path):
            try:
                os.chmod(p, 0o600)
            except OSError:
                pass

        index = self._load_index()
        tick = self._next_tick(index)
        files = [ebm_name, meta_name]
        index["captures"][capture_id] = {
            "capture_id": capture_id,
            "created_at": created,
            "accessed_at": created,
            "lru_tick": tick,
            "chip": chip,
            "ch": ch,
            "rate_hz": eff_rate,
            "samples": len(samples),
            "frames": frames,
            "wire_bytes": wire,
            "sha256": digest,
            "verified": True,
            "files": files,
            "disk_bytes": self._entry_bytes(files),
        }
        evicted = self._evict_lru(index)
        self._save_index(index)
        receipt = {
            "capture_id": capture_id,
            "ebm1_path": str(ebm_path),
            "sha256": digest,
            "frames": frames,
            "samples": len(samples),
            "wire_bytes": wire,
            "verified": True,
            "summary": summary,
            "evicted": evicted,
        }
        if return_samples:
            receipt["decoded_samples"] = samples
        return receipt

    def list_captures(self, limit: int = 20) -> dict[str, Any]:
        index = self._load_index()
        captures = index.get("captures", {})
        ordered = sorted(
            captures.values(),
            key=lambda e: (e.get("lru_tick", 0), e.get("created_at", "")),
            reverse=True,
        )
        items = [
            {
                "capture_id": e["capture_id"],
                "created_at": e.get("created_at"),
                "chip": e.get("chip"),
                "ch": e.get("ch"),
                "rate_hz": e.get("rate_hz"),
                "samples": e.get("samples"),
                "wire_bytes": e.get("wire_bytes"),
                "sha256": e.get("sha256"),
                "verified": e.get("verified", True),
            }
            for e in ordered[:limit]
        ]
        total_b = sum(e.get("disk_bytes", 0) for e in captures.values()) + sum(
            e.get("disk_bytes", 0) for e in index.get("spills", {}).values()
        )
        return {
            "ok": True,
            "store_dir": str(self.root),
            "count": len(captures),
            "total_bytes": total_b,
            "max_captures": self.max_captures,
            "max_bytes": self.max_bytes,
            "captures": items,
        }

    def _load_capture(self, capture_id: str) -> tuple[dict[str, Any], bytes, int, list[int], int]:
        cid = self._validate_id(capture_id)
        ebm_path = self.root / f"{cid}.ebm1"
        meta_path = self.root / f"{cid}.meta.json"
        if not ebm_path.exists():
            raise FileNotFoundError(f"capture not found: {cid}")
        raw = ebm_path.read_bytes()
        frames, samples, wire = verify_ebm1_stream(raw)
        meta: dict[str, Any] = {}
        if meta_path.exists():
            try:
                meta = json.loads(meta_path.read_text(encoding="utf-8"))
            except (OSError, ValueError):
                meta = {}

        # Touch LRU access order.
        index = self._load_index()
        if cid in index["captures"]:
            index["captures"][cid]["lru_tick"] = self._next_tick(index)
            index["captures"][cid]["accessed_at"] = _utc_now()
            self._save_index(index)
        return meta, raw, frames, samples, wire

    def get_summary(self, capture_id: str, threshold: int | None = None) -> dict[str, Any]:
        meta, raw, frames, samples, wire = self._load_capture(capture_id)
        rate_hz = float(meta.get("actual_rate_hz") or meta.get("rate_hz") or 0.0)
        summary = summarize_waveform(samples, rate_hz=rate_hz, threshold=threshold)
        return {
            "ok": True,
            "capture_id": capture_id,
            "chip": meta.get("chip", "unknown"),
            "ch": meta.get("ch"),
            "requested_rate_hz": meta.get("requested_rate_hz", rate_hz),
            "actual_rate_hz": rate_hz,
            "frames": frames,
            "wire_bytes": wire,
            "sha256": _sha256_bytes(raw),
            "verified": True,
            "summary": summary,
        }

    def get_slice(
        self,
        capture_id: str,
        start_sample: int,
        count: int,
        max_points: int = 200,
    ) -> dict[str, Any]:
        meta, _raw, _frames, samples, _wire = self._load_capture(capture_id)
        sliced = slice_waveform(samples, start_sample, count, max_points=max_points)
        return {
            "ok": True,
            "capture_id": capture_id,
            "rate_hz": float(meta.get("actual_rate_hz") or meta.get("rate_hz") or 0.0),
            **sliced,
        }

    def verify_capture(self, capture_id: str | None = None, file_path: str | None = None) -> dict[str, Any]:
        if capture_id:
            cid = self._validate_id(capture_id)
            target = self.root / f"{cid}.ebm1"
            if not target.exists():
                raise FileNotFoundError(f"capture not found: {cid}")
        elif file_path:
            target = Path(file_path).expanduser()
            if not target.is_file():
                raise FileNotFoundError(f"file not found: {file_path}")
        else:
            raise ValueError("either capture_id or file_path is required")

        raw = target.read_bytes()
        digest = _sha256_bytes(raw)
        try:
            frames, samples, wire = verify_ebm1_stream(raw)
        except ValueError as exc:
            return {
                "ok": False,
                "code": "hardware_error",
                "verified": False,
                "capture_id": capture_id,
                "file_path": str(target),
                "sha256": digest,
                "bytes": len(raw),
                "message": str(exc),
                "hint": "EBM1 integrity check failed closed; discard corrupted stream and re-capture.",
            }

        if capture_id:
            index = self._load_index()
            if capture_id in index["captures"]:
                index["captures"][capture_id]["lru_tick"] = self._next_tick(index)
                index["captures"][capture_id]["accessed_at"] = _utc_now()
                self._save_index(index)

        return {
            "ok": True,
            "verified": True,
            "capture_id": capture_id,
            "file_path": str(target),
            "frames": frames,
            "samples": len(samples),
            "wire_bytes": wire,
            "sha256": digest,
            "drops": 0,
            "crc32c": "pass",
        }

    def export_vcd(
        self,
        capture_id: str,
        out_path: str | None = None,
        threshold: int | None = None,
        include_bits: bool = True,
    ) -> dict[str, Any]:
        meta, _raw, _frames, samples, _wire = self._load_capture(capture_id)
        rate_hz = float(meta.get("actual_rate_hz") or meta.get("rate_hz") or 50000.0)
        text, vcd_meta = export_vcd_text(
            samples,
            rate_hz=rate_hz,
            threshold=threshold,
            include_bits=include_bits,
        )
        if out_path is not None:
            if "\x00" in out_path:
                raise ValueError("invalid out_path")
            dest = Path(out_path).expanduser()
            dest.parent.mkdir(parents=True, exist_ok=True)
            tracked_in_store = dest.resolve().parent == self.root.resolve()
        else:
            self._ensure_dir()
            dest = self.root / f"{capture_id}.vcd"
            tracked_in_store = True

        tmp = dest.parent / f".{dest.name}.{os.getpid()}.tmp"
        tmp.write_text(text, encoding="utf-8")
        try:
            os.chmod(tmp, 0o600)
        except OSError:
            pass
        os.replace(tmp, dest)

        if tracked_in_store:
            index = self._load_index()
            if capture_id in index["captures"]:
                files = index["captures"][capture_id].setdefault("files", [])
                if dest.name not in files:
                    files.append(dest.name)
                index["captures"][capture_id]["disk_bytes"] = self._entry_bytes(files)
                index["captures"][capture_id]["lru_tick"] = self._next_tick(index)
                self._evict_lru(index)
                self._save_index(index)

        return {
            "ok": True,
            "capture_id": capture_id,
            "out_path": str(dest),
            "bytes": len(text.encode("utf-8")),
            **vcd_meta,
        }

    def bound_output(
        self,
        payload: dict[str, Any],
        max_bytes: int = DEFAULT_OUTPUT_LIMIT_BYTES,
    ) -> dict[str, Any]:
        """Enforce the <= 24 KiB UTF-8 output ceiling, spilling larger results to disk."""
        encoded = json.dumps(payload, separators=(",", ":"), ensure_ascii=True).encode("utf-8")
        if len(encoded) <= max_bytes:
            return payload

        self._ensure_dir()
        ts = time.strftime("%Y%m%d_%H%M%S", time.gmtime())
        spill_id = f"spill_{ts}_{uuid.uuid4().hex[:6]}"
        spill_name = f"{spill_id}.json"
        spill_path = self.root / spill_name
        spill_path.write_bytes(encoded)
        try:
            os.chmod(spill_path, 0o600)
        except OSError:
            pass

        index = self._load_index()
        tick = self._next_tick(index)
        index["spills"][spill_id] = {
            "file": spill_name,
            "created_at": _utc_now(),
            "lru_tick": tick,
            "disk_bytes": len(encoded),
        }
        self._evict_lru(index)
        self._save_index(index)

        head_text = encoded[: min(2048, max(256, max_bytes // 4))].decode("ascii", errors="ignore")
        bounded = {
            "ok": bool(payload.get("ok", True)),
            "truncated": True,
            "full_bytes": len(encoded),
            "limit_bytes": max_bytes,
            "file_path": str(spill_path),
            "sha256": _sha256_bytes(encoded),
            "head": head_text,
            "hint": "Output exceeded 24 KiB ceiling and was spilled to file_path; filter or slice results.",
        }
        # Guarantee bounded wrapper itself never exceeds max_bytes even for tiny test limits.
        while len(json.dumps(bounded, separators=(",", ":"), ensure_ascii=True).encode("utf-8")) > max_bytes and bounded["head"]:
            bounded["head"] = bounded["head"][: len(bounded["head"]) // 2]
        return bounded
