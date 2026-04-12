#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import argparse
import struct
import sys
from pathlib import Path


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

ROUND_MARKER_STRUCT = struct.Struct("<4sII")
ROUND_MARKER_MAGIC = b"RND0"
ROUND_MARKER_SIZE = ROUND_MARKER_STRUCT.size


def remap_angle_x100_for_one_based(angle_x100: float) -> float:
    return angle_x100


def plausible_header_from_buffer(buf: bytes):
    if len(buf) < HDR_SIZE:
        return None

    t_int_us, angle_x100, rw, rh, mask = HDR_STRUCT.unpack_from(buf, 0)

    if rw not in (4, 8) or rh not in (4, 8):
        return None
    if (mask & ~FIELDS_MASK_ALLOWED) != 0:
        return None
    if not (0.0 <= angle_x100 < 36000.0):
        return None

    return t_int_us, angle_x100, rw, rh, mask


def parse_frame_min(frame_bytes: bytes) -> dict:
    t_int_us, angle_x100, rw, rh, mask = HDR_STRUCT.unpack_from(frame_bytes, 0)
    distance_mm = DIST_STRUCT.unpack_from(frame_bytes, DIST_OFFSET)

    count = rw * rh
    return {
        "t_int_us": t_int_us,
        "angle_x100": angle_x100,
        "res": (rw, rh),
        "mask": mask,
        "distance_mm": distance_mm[:count],
    }


def fmt_grid(values, rw, rh, width=5):
    lines = []
    for r in range(rh):
        row = values[r * rw:(r + 1) * rw]
        lines.append(" ".join(f"{v:{width}d}" for v in row))
    return "\n".join(lines)


def frame_to_text(f: dict, frame_no: int, round_no: int) -> str:
    rw, rh = f["res"]
    angle = remap_angle_x100_for_one_based(f["angle_x100"]) / 100.0

    lines = []
    lines.append(
        f"sensor_min_frame_t  |  round/frame/angle={round_no}/{frame_no}/{angle:0.2f}°  "
        f"t={f['t_int_us']} µs  res={rw}x{rh}  mask=0x{f['mask']:08X}"
    )

    d = [x for x in f["distance_mm"] if x > 0]
    if d:
        d_min = min(d)
        d_max = max(d)
        d_avg = sum(d) // len(d)
        lines.append(f"distance stats: min={d_min} avg={d_avg} max={d_max} (mm)")
    else:
        lines.append("distance stats: n/a")

    lines.append("")
    lines.append("distance_mm:")
    lines.append(fmt_grid(f["distance_mm"], rw, rh, width=5))
    lines.append("")
    return "\n".join(lines)


def build_output_path(bin_path: Path) -> Path:
    txt_dir = bin_path.parent / "txt"
    txt_dir.mkdir(parents=True, exist_ok=True)
    return txt_dir / f"{bin_path.stem}.txt"


def convert_bin_to_txt(bin_path: Path, txt_path: Path) -> None:
    raw = bin_path.read_bytes()

    buf = bytearray(raw)
    frame_no = 0
    total_frames = 0
    bad_resyncs = 0
    round_markers = 0
    current_round = 0

    with txt_path.open("w", encoding="utf-8") as out:
        out.write(f"# input_file: {bin_path}\n")
        out.write(f"# input_size_bytes: {len(raw)}\n")
        out.write(f"# frame_size_bytes: {FRAME_SIZE}\n")
        out.write(f"# header_size_bytes: {HDR_SIZE}\n")
        out.write(f"# round_marker_size_bytes: {ROUND_MARKER_SIZE}\n\n")

        while True:
            if len(buf) < min(HDR_SIZE, ROUND_MARKER_SIZE):
                break

            # 1) zuerst Rundemarker prüfen
            if len(buf) >= ROUND_MARKER_SIZE and buf[:4] == ROUND_MARKER_MAGIC:
                magic, round_no, ts_ms = ROUND_MARKER_STRUCT.unpack_from(buf, 0)
                del buf[:ROUND_MARKER_SIZE]

                round_markers += 1
                current_round = round_no
                frame_no = 0

                out.write(f"\n===== RUNDE {round_no} =====\n")
                out.write(f"round_marker_ts_ms={ts_ms}\n\n")
                continue

            # 2) normaler Frame
            meta = plausible_header_from_buffer(buf)
            if meta is None:
                del buf[0]
                bad_resyncs += 1
                continue

            if len(buf) < FRAME_SIZE:
                break

            frame_bytes = bytes(buf[:FRAME_SIZE])
            del buf[:FRAME_SIZE]

            total_frames += 1
            frame_no += 1

            if current_round == 0:
                current_round = 1

            parsed = parse_frame_min(frame_bytes)
            out.write(frame_to_text(parsed, frame_no, current_round))
            out.write("\n\n")

        out.write("[SUMMARY]\n")
        out.write(f"round_markers={round_markers}\n")
        out.write(f"frames_parsed={total_frames}\n")
        out.write(f"bad_resyncs={bad_resyncs}\n")
        out.write(f"bytes_left_in_buffer={len(buf)}\n")


def main():
    ap = argparse.ArgumentParser(
        description="Konvertiert sensor_min_frame_t .bin mit RND0-Markern zu lesbarer .txt"
    )
    ap.add_argument("infile", help="Eingabe .bin")
    args = ap.parse_args()

    bin_path = Path(args.infile).expanduser().resolve()

    if not bin_path.exists():
        print(f"[ERROR] Datei nicht gefunden: {bin_path}", file=sys.stderr)
        sys.exit(1)

    txt_path = build_output_path(bin_path)

    try:
        convert_bin_to_txt(bin_path, txt_path)
        print(f"[OK] TXT geschrieben: {txt_path}")
    except Exception as e:
        print(f"[ERROR] {e}", file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()