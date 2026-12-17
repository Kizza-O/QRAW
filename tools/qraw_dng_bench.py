#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 David Clift-Reaves
"""Objective quality & shadow-blockiness benchmark harness for QRAW / Lossy DNG.

Measures the exact metrics that matter when tuning Lossy DCT DNG (including
quarter-res Bayer 4:2:0 chroma and companding curves):
  - File size & compression ratio vs 12-bit packed / 16-bit uncompressed
  - Linear PSNR (dB) across the full sensor range
  - Shadow-weighted Log-PSNR (dB) — exposes shadow banding & crushed blacks
  - Shadow RMSE (ADU) in the bottom 10% of the active dynamic range
  - 16-px shadow grid ratio (16pxGrid): boundary-gradient ratio at 16-pixel
    Bayer (8x8 sub-plane DCT) seams vs interior pixels. 1.00 = zero blocking.

Two modes:
  1. Compare a test DNG/TIFF against a reference RAW DNG:
       python3 tools/qraw_dng_bench.py compare ref.dng test.dng --black 240 --white 4095

  2. A/B companding curves (Linear vs Gamma-2.2 vs Generalized Anscombe + Tag 50712)
     on any reference Bayer DNG using 8-bit JPEG DCT per Bayer sub-plane:
       python3 tools/qraw_dng_bench.py curves ref.dng --quality 85 --sensor imx585_12bit_lcg --gain 1.0
"""

import argparse
import io
import json
import math
import os
from pathlib import Path
import struct
import sys

import numpy as np


def _read_uncompressed_dng_stdlib(path: Path):
    """Minimal zero-dependency reader for uncompressed 8/16-bit single-strip TIFF/DNG."""
    data = path.read_bytes()
    if data[:2] not in (b"II", b"MM"):
        raise ValueError("Not a TIFF/DNG file")
    bo = "<" if data[:2] == b"II" else ">"
    ifd_off = struct.unpack_from(bo + "I", data, 4)[0]
    n_entries = struct.unpack_from(bo + "H", data, ifd_off)[0]
    type_sizes = {1: 1, 2: 1, 3: 2, 4: 4, 5: 8, 7: 1, 9: 4, 10: 8}
    tags = {}
    for i in range(n_entries):
        off = ifd_off + 2 + i * 12
        tag, typ, cnt = struct.unpack_from(bo + "HHI", data, off)
        ts = type_sizes.get(typ, 1)
        total = ts * cnt
        val_off = off + 8 if total <= 4 else struct.unpack_from(bo + "I", data, off + 8)[0]
        if typ == 3:
            vals = struct.unpack_from(bo + f"{cnt}H", data, val_off)
        elif typ == 4:
            vals = struct.unpack_from(bo + f"{cnt}I", data, val_off)
        elif typ == 5:
            raw_r = struct.unpack_from(bo + f"{2 * cnt}I", data, val_off)
            vals = tuple(raw_r[2 * k] / max(1, raw_r[2 * k + 1]) for k in range(cnt))
        else:
            continue
        tags[tag] = vals
    comp = tags.get(259, (1,))[0]
    if comp != 1:
        raise ValueError(f"Compression={comp} requires 'tifffile' + 'imagecodecs' or 'rawpy'")
    w, h = int(tags[256][0]), int(tags[257][0])
    bps = int(tags.get(258, (16,))[0])
    offs = tags[273]
    cnts = tags[279]
    buf = b"".join(data[o : o + c] for o, c in zip(offs, cnts))
    dt = np.dtype(bo + ("u2" if bps > 8 else "u1"))
    arr = np.frombuffer(buf, dtype=dt, count=w * h).reshape((h, w)).astype(np.int64)
    if 50712 in tags:
        lut = np.asarray(tags[50712], dtype=np.int64)
        arr = lut[np.clip(arr, 0, len(lut) - 1)]
    black = float(tags[50714][0]) if 50714 in tags else None
    white = float(tags[50717][0]) if 50717 in tags else None
    return arr.astype(np.float64), black, white


def load_bayer_dng(path: Path):
    """Load a Bayer DNG/TIFF as float64 2D array (applying LinearizationTable if present)."""
    try:
        import tifffile
    except ImportError:
        return _read_uncompressed_dng_stdlib(path)

    with tifffile.TiffFile(str(path)) as tf:
        page = tf.pages[0]
        black = None
        bl_tag = page.tags.get(50714)  # BlackLevel
        if bl_tag is not None:
            v = bl_tag.value
            black = float(v[0]) if isinstance(v, (tuple, list)) else float(v)
        white = None
        wl_tag = page.tags.get(50717)  # WhiteLevel
        if wl_tag is not None:
            v = wl_tag.value
            white = float(v[0]) if isinstance(v, (tuple, list)) else float(v)
        lin_tag = page.tags.get(50712)  # DNG LinearizationTable
        try:
            arr = page.asarray()
        except ValueError:
            try:
                import rawpy
            except ImportError:
                sys.exit("ERROR: Compressed LJ92/Lossy DNG requires 'imagecodecs' or 'rawpy' (pip install imagecodecs)")
            with rawpy.imread(str(path)) as raw:
                arr = raw.raw_image.copy()
                lin_tag = None  # rawpy already applies LinearizationTable
        if arr.ndim == 3:
            arr = arr[..., 0]
        arr = arr.astype(np.int64)
        if lin_tag is not None:
            lut = np.asarray(lin_tag.value, dtype=np.int64)
            arr = lut[np.clip(arr, 0, len(lut) - 1)]
        return arr.astype(np.float64), black, white


def shadow_grid_ratio_16px(rec: np.ndarray, ref: np.ndarray, black: float, white: float) -> float:
    """Measure 16-pixel Bayer (= 8x8 per-plane DCT) seam blockiness in shadows.

    A ratio of ~1.00 means no visible 8x8 DCT grid; >1.4 indicates noticeable
    block seams when lifting shadows in grading.
    """
    h, w = rec.shape
    span = max(1.0, white - black)
    shadow_thresh = black + 0.15 * span

    # Work on the 4 Bayer sub-planes separately (stride 2 -> 8-px plane seams = 16-px mosaic seams)
    ratios = []
    for dy in (0, 1):
        for dx in (0, 1):
            p = rec[dy::2, dx::2]
            r = ref[dy::2, dx::2]
            # Horizontal differences across columns
            diff = np.abs(p[:, 1:] - p[:, :-1])
            mask = (r[:, 1:] < shadow_thresh) & (r[:, :-1] < shadow_thresh)
            cols = np.arange(p.shape[1] - 1)
            seam = (cols % 8) == 7
            seam_mask = mask & seam[None, :]
            intr_mask = mask & (~seam[None, :])
            if np.any(seam_mask) and np.any(intr_mask):
                s_val = float(np.mean(diff[seam_mask]))
                i_val = float(np.mean(diff[intr_mask]))
                if i_val > 1e-6:
                    ratios.append(s_val / i_val)
    return float(np.mean(ratios)) if ratios else 1.0


def compute_metrics(ref: np.ndarray, rec: np.ndarray, black: float, white: float) -> dict:
    span = max(1.0, white - black)
    err = rec - ref
    mse = float(np.mean(err * err))
    lin_psnr = 99.99 if mse <= 1e-12 else 10.0 * math.log10((span * span) / mse)

    # Log-domain PSNR (ARRI-like log1p(k*x)/log1p(k), k=200) — weights shadow fidelity
    k = 200.0
    ref_n = np.clip((ref - black) / span, 0.0, 1.0)
    rec_n = np.clip((rec - black) / span, 0.0, 1.0)
    ref_log = np.log1p(k * ref_n) / math.log1p(k)
    rec_log = np.log1p(k * rec_n) / math.log1p(k)
    log_mse = float(np.mean((rec_log - ref_log) ** 2))
    log_psnr = 99.99 if log_mse <= 1e-12 else 10.0 * math.log10(1.0 / log_mse)

    # Shadow RMSE in bottom 10% of active range
    sh_mask = ref < (black + 0.10 * span)
    sh_rmse = float(np.sqrt(np.mean(err[sh_mask] ** 2))) if np.any(sh_mask) else 0.0

    grid16 = shadow_grid_ratio_16px(rec, ref, black, white)
    return {
        "linear_psnr_db": round(lin_psnr, 2),
        "log_psnr_db": round(log_psnr, 2),
        "shadow_rmse_adu": round(sh_rmse, 2),
        "grid_16px_ratio": round(grid16, 2),
    }


def build_curve_luts(kind: str, black: float, white: float, alpha: float, rsig: float):
    """Return (fwd_u8[4096], inv_u16[256]) for 'linear', 'gamma22', or 'anscombe'."""
    x = np.maximum(0.0, np.arange(4096, dtype=np.float64) - black)
    x_max = max(1.0, white - black)
    q = np.arange(256, dtype=np.float64) / 255.0

    if kind == "linear":
        fwd = np.clip(np.rint(255.0 * x / x_max), 0, 255).astype(np.uint8)
        inv = np.clip(np.rint(black + q * x_max), black, white).astype(np.uint16)
    elif kind == "gamma22":
        fwd = np.clip(np.rint(255.0 * np.power(np.clip(x / x_max, 0.0, 1.0), 1.0 / 2.2)), 0, 255).astype(np.uint8)
        inv = np.clip(np.rint(black + np.power(q, 2.2) * x_max), black, white).astype(np.uint16)
    elif kind == "anscombe":
        c = 0.375 * alpha * alpha + rsig * rsig
        z = (2.0 / alpha) * np.sqrt(alpha * x + c)
        z0 = (2.0 / alpha) * math.sqrt(c)
        z1 = (2.0 / alpha) * math.sqrt(alpha * x_max + c)
        fwd = np.clip(np.rint(255.0 * (z - z0) / (z1 - z0)), 0, 255).astype(np.uint8)
        zq = z0 + q * (z1 - z0)
        t = 0.5 * alpha * zq
        xq = np.maximum(0.0, (t * t - c) / alpha)
        inv = np.clip(np.rint(black + xq), black, white).astype(np.uint16)
    else:
        raise ValueError(f"Unknown curve: {kind}")
    inv[0] = int(round(black))
    inv[255] = int(round(white))
    return fwd, inv


def jpeg_roundtrip_bayer_u8(u8_mosaic: np.ndarray, quality: int):
    """Simulate 8-bit Lossy DCT DNG by JPEG-encoding each of the 4 Bayer sub-planes."""
    try:
        from PIL import Image
    except ImportError:
        sys.exit("ERROR: Pillow is required for 'curves' mode (pip install pillow)")

    rec = np.empty_like(u8_mosaic)
    total_bytes = 0
    for dy in (0, 1):
        for dx in (0, 1):
            plane = u8_mosaic[dy::2, dx::2]
            buf = io.BytesIO()
            Image.fromarray(plane, mode="L").save(buf, format="JPEG", quality=quality)
            total_bytes += buf.tell()
            buf.seek(0)
            rec[dy::2, dx::2] = np.asarray(Image.open(buf), dtype=np.uint8)
    return rec, total_bytes


def cmd_compare(args):
    ref, r_bl, r_wl = load_bayer_dng(Path(args.ref))
    rec, _, _ = load_bayer_dng(Path(args.test))
    black = args.black if args.black is not None else (r_bl if r_bl is not None else 256.0)
    white = args.white if args.white is not None else (r_wl if r_wl is not None else 4095.0)
    if ref.shape != rec.shape:
        sys.exit(f"Shape mismatch: ref={ref.shape} vs test={rec.shape}")

    m = compute_metrics(ref, rec, black, white)
    test_bytes = os.path.getsize(args.test)
    raw12_bytes = (ref.shape[0] * ref.shape[1] * 12) // 8
    raw16_bytes = ref.shape[0] * ref.shape[1] * 2
    m["test_bytes"] = test_bytes
    m["ratio_vs_raw12"] = round(raw12_bytes / max(1, test_bytes), 2)
    m["ratio_vs_raw16"] = round(raw16_bytes / max(1, test_bytes), 2)

    print(f"Reference : {args.ref} ({ref.shape[1]}x{ref.shape[0]}, black={black:.0f}, white={white:.0f})")
    print(f"Test      : {args.test} ({test_bytes / 1e6:.2f} MB, {m['ratio_vs_raw12']:.2f}:1 vs RAW12, {m['ratio_vs_raw16']:.2f}:1 vs RAW16)")
    print(f"Linear PSNR     : {m['linear_psnr_db']:.2f} dB")
    print(f"Log-PSNR        : {m['log_psnr_db']:.2f} dB")
    print(f"Shadow RMSE     : {m['shadow_rmse_adu']:.2f} ADU")
    print(f"16px Shadow Grid: {m['grid_16px_ratio']:.2f} (1.00 = no blocking)")


def cmd_curves(args):
    ref, r_bl, r_wl = load_bayer_dng(Path(args.ref))
    prof_path = Path(__file__).resolve().parent / "sensor_ptc_profiles.json"
    alpha, rsig = args.alpha, args.read_sigma
    black, white = args.black, args.white

    if args.sensor and prof_path.exists():
        data = json.loads(prof_path.read_text())
        s = data["sensors"][args.sensor]
        g = args.gain
        if alpha is None:
            alpha = s["alpha_per_unit_gain"] * g
        if rsig is None:
            rsig = s["read_sigma_slope"] * g + s["read_sigma_intercept"]
        if black is None and r_bl is None:
            black = float(s["black_level"])
        if white is None and r_wl is None:
            white = float(s["white_level"])

    black = black if black is not None else (r_bl if r_bl is not None else 240.0)
    white = white if white is not None else (r_wl if r_wl is not None else 4095.0)
    alpha = alpha if alpha is not None else 0.105
    rsig = rsig if rsig is not None else 1.22

    raw12_bytes = (ref.shape[0] * ref.shape[1] * 12) // 8
    ref_i = np.clip(np.rint(ref), 0, 4095).astype(np.int32)

    print(f"Input: {args.ref} ({ref.shape[1]}x{ref.shape[0]}), JPEG Q={args.quality}, black={black:.0f}, white={white:.0f}, alpha={alpha:.4f}, rsig={rsig:.2f}")
    print(f"{'Curve':<12} {'Size MB':>8} {'Ratio12':>8} {'LinPSNR':>9} {'LogPSNR':>9} {'ShRMSE':>8} {'16pxGrid':>9}")
    print("-" * 68)
    for kind in ("linear", "gamma22", "anscombe"):
        fwd, inv = build_curve_luts(kind, black, white, alpha, rsig)
        u8 = fwd[ref_i]
        rec_u8, nbytes = jpeg_roundtrip_bayer_u8(u8, args.quality)
        rec = inv[rec_u8].astype(np.float64)
        m = compute_metrics(ref, rec, black, white)
        ratio12 = raw12_bytes / max(1, nbytes)
        print(f"{kind:<12} {nbytes/1e6:>8.2f} {ratio12:>7.2f}x {m['linear_psnr_db']:>8.2f}dB {m['log_psnr_db']:>8.2f}dB {m['shadow_rmse_adu']:>7.2f} {m['grid_16px_ratio']:>9.2f}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)

    c = sub.add_parser("compare", help="Compare a test DNG/TIFF against a reference RAW DNG")
    c.add_argument("ref", help="Reference 12/16-bit Bayer DNG")
    c.add_argument("test", help="Test Lossy/QRAW DNG to evaluate")
    c.add_argument("--black", type=float, default=None)
    c.add_argument("--white", type=float, default=None)
    c.set_defaults(func=cmd_compare)

    v = sub.add_parser("curves", help="A/B Linear vs Gamma-2.2 vs Anscombe (+ Tag 50712) on a Bayer DNG")
    v.add_argument("ref", help="Reference 12/16-bit Bayer DNG")
    v.add_argument("--quality", type=int, default=85, help="8-bit JPEG DCT quality (default: 85)")
    v.add_argument("--sensor", default="imx585_12bit_lcg", help="Sensor key from sensor_ptc_profiles.json")
    v.add_argument("--gain", type=float, default=1.0, help="Analogue gain multiplier (default: 1.0)")
    v.add_argument("--black", type=float, default=None)
    v.add_argument("--white", type=float, default=None)
    v.add_argument("--alpha", type=float, default=None)
    v.add_argument("--read-sigma", type=float, default=None)
    v.set_defaults(func=cmd_curves)

    args = ap.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
