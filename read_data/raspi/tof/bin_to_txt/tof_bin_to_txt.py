#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from __future__ import annotations

import argparse
import struct
import sys
from pathlib import Path
from typing import Iterable, List

# =========================
# STM-TOF payload (Hypothese 1.1)
# =========================
HDR_FMT = "<IxxxxdBBxxI"
HDR_STRUCT = struct.Struct(HDR_FMT)
HDR_SIZE = HDR_STRUCT.size

FULL_PAYLOAD_SIZE = 1152
FRAME_SIZE = HDR_SIZE + FULL_PAYLOAD_SIZE

DIST_FMT = "<64h"
DIST_STRUCT = struct.Struct(DIST_FMT)
DIST_OFFSET = HDR_SIZE

F_DISTANCE = 1 << 0
F_TARGET_STATUS = 1 << 1
F_RANGE_SIGMA = 1 << 2
F_SIGNAL_SPAD = 1 << 3
F_AMBIENT_SPAD = 1 << 4
F_NB_SPADS = 1 << 5
F_REFLECTANCE = 1 << 6

FIELDS_MASK_ALLOWED = (
    F_DISTANCE
    | F_TARGET_STATUS
    | F_RANGE_SIGMA
    | F_SIGNAL_SPAD
    | F_AMBIENT_SPAD
    | F_NB_SPADS
    | F_REFLECTANCE
)


def plausible_header(frame_bytes: bytes):
    if len(frame_bytes) < HDR_SIZE:
        return None

    try:
        t_int_us, angle_x100, rw, rh, mask = HDR_STRUCT.unpack_from(frame_bytes, 0)
    except struct.error:
        return None

    if rw not in (4, 8) or rh not in (4, 8):
        return None
    if (mask & ~FIELDS_MASK_ALLOWED) != 0:
        return None
    if not (0.0 <= angle_x100 < 36100.0):
        return None

    return t_int_us, angle_x100, rw, rh, mask


def parse_frame_min(frame_bytes: bytes) -> dict:
    header = plausible_header(frame_bytes)
    if header is None:
        raise ValueError("Ungueltiger Frame-Header")

    t_int_us, angle_x100, rw, rh, mask = header

    try:
        distance_mm = DIST_STRUCT.unpack_from(frame_bytes, DIST_OFFSET)
    except struct.error as e:
        raise ValueError(f"Ungueltige Distanzdaten: {e}") from e

    count = rw * rh
    return {
        "t_int_us": t_int_us,
        "angle_x100": angle_x100,
        "res": (rw, rh),
        "mask": mask,
        "distance_mm": distance_mm[:count],
    }


def fmt_grid(values, rw, rh, width=5) -> str:
    lines = []
    for r in range(rh):
        row = values[r * rw:(r + 1) * rw]
        lines.append(" ".join(f"{v:{width}d}" for v in row))
    return "\n".join(lines)


def frame_to_text(f: dict, frame_no: int) -> str:
    rw, rh = f["res"]
    angle_deg = f["angle_x100"] / 100.0

    d = [x for x in f["distance_mm"] if x > 0]
    if d:
        d_min = min(d)
        d_max = max(d)
        d_avg = sum(d) // len(d)
        stats = f"distance stats: min={d_min} avg={d_avg} max={d_max} (mm)"
    else:
        stats = "distance stats: n/a"

    return (
        f"sensor_min_frame_t | frame/angle={frame_no}/{angle_deg:0.2f}°\n"
        f"t={f['t_int_us']} us res={rw}x{rh} mask=0x{f['mask']:08X}\n"
        f"{stats}\n"
        f"\n"
        f"distance_mm:\n"
        f"{fmt_grid(f['distance_mm'], rw, rh, width=5)}\n"
        f"\n\n"
    )


def convert_bin_to_txt(bin_path: Path, out_path: Path | None = None, strict: bool = False) -> Path:
    if out_path is None:
        out_path = bin_path.with_suffix(".txt")

    data = bin_path.read_bytes()
    if len(data) == 0:
        raise ValueError(f"Datei ist leer: {bin_path}")

    if strict and (len(data) % FRAME_SIZE) != 0:
        raise ValueError(
            f"Dateigroesse ist kein Vielfaches von FRAME_SIZE={FRAME_SIZE}: {len(data)} Bytes"
        )

    frame_count = len(data) // FRAME_SIZE
    remainder = len(data) % FRAME_SIZE

    if frame_count == 0:
        raise ValueError(f"Datei ist kleiner als ein Frame ({FRAME_SIZE} Bytes): {bin_path}")

    with out_path.open("w", encoding="utf-8", newline="\n") as txt_f:
        for i in range(frame_count):
            start = i * FRAME_SIZE
            end = start + FRAME_SIZE
            frame_bytes = data[start:end]

            try:
                f = parse_frame_min(frame_bytes)
            except Exception as e:
                raise ValueError(
                    f"Fehler in Frame {i + 1} bei Datei {bin_path.name}: {e}"
                ) from e

            txt_f.write(frame_to_text(f, i + 1))

        if remainder != 0:
            txt_f.write(
                f"[WARN] {remainder} Rest-Bytes am Dateiende ignoriert "
                f"(Datei nicht exakt durch {FRAME_SIZE} teilbar).\n"
            )

    return out_path


def collect_bin_files(inputs: Iterable[str], recursive: bool = False) -> List[Path]:
    files: List[Path] = []
    for item in inputs:
        p = Path(item)
        if not p.exists():
            raise FileNotFoundError(f"Pfad nicht gefunden: {p}")

        if p.is_file():
            if p.suffix.lower() == ".bin":
                files.append(p)
            continue

        if p.is_dir():
            pattern = "**/*.bin" if recursive else "*.bin"
            files.extend(sorted(p.glob(pattern)))
            continue

        raise ValueError(f"Ungueltiger Pfad: {p}")

    unique_sorted = sorted(set(files))
    return unique_sorted


def main() -> None:
    ap = argparse.ArgumentParser(
        description=(
            "Wandelt .bin-Dateien aus tof_rx.py in .txt um. "
            "Erwartet genau das gleiche sensor_min_frame_t-Format, das in den .bin-Dateien gespeichert wurde."
        )
    )
    ap.add_argument(
        "inputs",
        nargs="+",
        help="Eine oder mehrere .bin-Dateien oder Ordner mit .bin-Dateien",
    )
    ap.add_argument(
        "-o",
        "--output",
        help="Ausgabedatei .txt. Nur erlaubt, wenn genau eine Eingabedatei angegeben wurde.",
    )
    ap.add_argument(
        "--recursive",
        action="store_true",
        help="Ordner rekursiv nach .bin-Dateien durchsuchen",
    )
    ap.add_argument(
        "--strict",
        action="store_true",
        help="Fehler, wenn Dateigroesse kein exaktes Vielfaches von FRAME_SIZE ist",
    )
    ap.add_argument(
        "--overwrite",
        action="store_true",
        help="Existierende .txt-Dateien ueberschreiben",
    )
    args = ap.parse_args()

    try:
        input_files = collect_bin_files(args.inputs, recursive=args.recursive)
    except Exception as e:
        print(f"Fehler: {e}", file=sys.stderr)
        sys.exit(1)

    if not input_files:
        print("Fehler: Keine .bin-Dateien gefunden.", file=sys.stderr)
        sys.exit(1)

    if args.output and len(input_files) != 1:
        print(
            "Fehler: -o/--output ist nur mit genau einer Eingabedatei erlaubt.",
            file=sys.stderr,
        )
        sys.exit(1)

    try:
        if len(input_files) == 1:
            out_path = Path(args.output) if args.output else input_files[0].with_suffix(".txt")
            if out_path.exists() and not args.overwrite:
                print(f"Fehler: Zieldatei existiert bereits: {out_path}", file=sys.stderr)
                sys.exit(1)
            written = convert_bin_to_txt(input_files[0], out_path=out_path, strict=args.strict)
            print(f"[OK] Geschrieben: {written}")
        else:
            for p in input_files:
                out_path = p.with_suffix(".txt")
                if out_path.exists() and not args.overwrite:
                    print(f"[SKIP] Existiert bereits: {out_path}")
                    continue
                written = convert_bin_to_txt(p, out_path=out_path, strict=args.strict)
                print(f"[OK] Geschrieben: {written}")
    except Exception as e:
        print(f"Fehler: {e}", file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()
