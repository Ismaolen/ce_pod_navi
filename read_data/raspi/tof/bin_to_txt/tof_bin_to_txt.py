#!/usr/bin/env python3
# -*- coding: utf-8 -*-


"""
Read .bin files created by tof_rx.py,
decode the stored STM-ToF records,
and write readable .txt files.

This script expects the current .bin format written by tof_rx.py.

Stored .bin file format:
Each stored record is written as:

    [raspi_timestamp_ns + record_type + payload_len] + [payload]

Capture record header:
    uint64_t raspi_timestamp_ns
    uint8_t  record_type
    uint16_t payload_len

Record types:
    1 = ToF frame
    2 = ToF sync-start

ToF sync-start payload:
    uint32_t t0_us

ToF frame payload:
    compact UsbTofFramePayload as saved by tof_rx.py

UsbTofFramePayload layout:
    uint32_t t_int_us
    float    angle_encoder_deg
    uint16_t angle_x100
    uint8_t  res_w
    uint8_t  res_h
    int16_t  distance_mm[64]

This script:
- reads capture records from the .bin file
- extracts the RasPi timestamp and record type
- decodes ToF sync-start records
- validates and decodes compact ToF frame records
- writes readable text output including:
    time=HH:MM:SS.mmm
    ts_ns=...
    STM-ToF sync-start or frame content
"""

from __future__ import annotations

import argparse
import struct
import sys
from pathlib import Path
from typing import Iterable, List
import datetime as dt


# =========================
# STM-TOF compact payload
# =========================

# Definiert das Little-Endian-Format mit Distanz, Status, Zielanzahl und Sigma.
TOF_FRAME_FMT = "<IfHBB64h64B64B"
# Erstellt die Python-Struktur für das erweiterte ToF-Payload.
TOF_FRAME_STRUCT = struct.Struct(TOF_FRAME_FMT)
# Ermittelt die Größe des erweiterten ToF-Payloads.
FRAME_SIZE = TOF_FRAME_STRUCT.size


# =========================
# Capture record format
# =========================

# Q = RasPi timestamp in ns
# B = record type
# H = payload length in bytes
CAPTURE_REC_STRUCT = struct.Struct("<QBH")

REC_TYPE_TOF_FRAME = 1
REC_TYPE_TOF_SYNC_START = 2

SYNC_START_STRUCT = struct.Struct("<I")
SYNC_START_SIZE = SYNC_START_STRUCT.size


def plausible_tof_frame_payload(payload: bytes):
    if len(payload) != FRAME_SIZE:
        return None

    try:
        unpacked = TOF_FRAME_STRUCT.unpack_from(payload, 0)
    except struct.error:
        return None

    t_int_us = unpacked[0]
    angle_encoder_deg = unpacked[1]
    angle_x100 = unpacked[2]
    rw = unpacked[3]
    rh = unpacked[4]

    if rw not in (4, 8) or rh not in (4, 8):
        return None

    if rw != rh:
        return None

    if not (0 <= angle_x100 <= 36000):
        return None

    return t_int_us, angle_encoder_deg, angle_x100, rw, rh


def parse_frame_min(payload: bytes) -> dict:
    header = plausible_tof_frame_payload(payload)
    if header is None:
        raise ValueError("Ungueltiger UsbTofFramePayload")

    unpacked = TOF_FRAME_STRUCT.unpack_from(payload, 0)

    t_int_us = unpacked[0]
    angle_encoder_deg = unpacked[1]
    angle_x100 = unpacked[2]
    rw = unpacked[3]
    rh = unpacked[4]


    # Liest die 64 Distanzwerte aus dem erweiterten ToF-Payload.
    distance_mm = unpacked[5:69]
    # Liest die 64 Zielstatuswerte aus dem erweiterten ToF-Payload.
    target_status = unpacked[69:133]
    # Liest die 64 Anzahlen erkannter Ziele aus dem erweiterten ToF-Payload.
    nb_target_detected = unpacked[133:197]

    count = rw * rh

    return {
        "t_int_us": t_int_us,
        "angle_x100": angle_x100,
        "angle_encoder_deg": angle_encoder_deg,
        "res": (rw, rh),
        # Speichert die Distanzwerte der tatsächlich verwendeten Zonen.
        "distance_mm": distance_mm[:count],
        # Speichert die Zielstatuswerte der tatsächlich verwendeten Zonen.
        "target_status": target_status[:count],
        # Speichert die Anzahlen erkannter Ziele der tatsächlich verwendeten Zonen.
        "nb_target_detected": nb_target_detected[:count],
    }




def parse_sync_start(payload: bytes) -> dict:
    if len(payload) != SYNC_START_SIZE:
        raise ValueError(
            f"Ungueltige Sync-Start-Laenge: {len(payload)} statt {SYNC_START_SIZE}"
        )

    t0_us, = SYNC_START_STRUCT.unpack_from(payload, 0)

    return {
        "t0_us": t0_us,
    }


def format_ts_ns(ts_ns: int) -> str:
    sec = ts_ns // 1_000_000_000
    ms = (ts_ns % 1_000_000_000) // 1_000_000
    t = dt.datetime.fromtimestamp(sec)
    return f"{t:%H:%M:%S}.{ms:03d}"


def fmt_grid(values, rw, rh, width=5) -> str:
    lines = []
    for r in range(rh):
        row = values[r * rw:(r + 1) * rw]
        lines.append(" ".join(f"{v:{width}d}" for v in row))
    return "\n".join(lines)


def sync_start_to_text(sync: dict, sync_no: int, ts_ns: int) -> str:
    return (
        f"time={format_ts_ns(ts_ns)} ts_ns={ts_ns}  "
        f"tof_sync_start | sync={sync_no}\n"
        f"t0_us={sync['t0_us']} us\n"
        f"\n\n"
    )


# Formatiert einen vollständigen ToF-Frame mit allen aktiv übertragenen Zonenfeldern als Text.
def frame_to_text(f: dict, frame_no: int, ts_ns: int) -> str:
    # Liest Breite und Höhe der ToF-Zonenmatrix aus dem Frame.
    rw, rh = f["res"]

    # Berechnet den gespeicherten Winkelwert in Grad.
    angle_deg = f["angle_x100"] / 100.0

    # Filtert positive Distanzwerte für die bisherige Distanzstatistik.
    d = [x for x in f["distance_mm"] if x > 0]

    # Prüft, ob mindestens ein positiver Distanzwert vorhanden ist.
    if d:
        # Ermittelt die kleinste positive Distanz.
        d_min = min(d)

        # Ermittelt die größte positive Distanz.
        d_max = max(d)

        # Ermittelt den ganzzahligen Mittelwert der positiven Distanzen.
        d_avg = sum(d) // len(d)

        # Formatiert die Distanzstatistik als Text.
        stats = f"distance stats: min={d_min} avg={d_avg} max={d_max} (mm)"
    # Behandelt Frames ohne positive Distanzwerte.
    else:
        # Kennzeichnet die Distanzstatistik als nicht verfügbar.
        stats = "distance stats: n/a"

    # Gibt Kopf, Distanzmatrix, Zielstatus, Zielanzahl und Sigmawerte als Text zurück.
    return (
        f"time={format_ts_ns(ts_ns)} ts_ns={ts_ns}  "
        f"UsbTofFramePayload | frame/angle={frame_no}/{angle_deg:0.2f}°\n"
        f"t={f['t_int_us']} us "
        f"angle_encoder={f['angle_encoder_deg']:0.6f}° "
        f"res={rw}x{rh}\n"
        f"{stats}\n"
        f"\n"
        f"distance_mm:\n"
        f"{fmt_grid(f['distance_mm'], rw, rh, width=5)}\n"
        f"\n"
        f"target_status:\n"
        f"{fmt_grid(f['target_status'], rw, rh, width=5)}\n"
        f"\n"
        f"nb_target_detected:\n"
        f"{fmt_grid(f['nb_target_detected'], rw, rh, width=5)}\n"
        f"\n\n"
    )

def iter_capture_records(data: bytes):
    offset = 0
    total = len(data)

    while offset + CAPTURE_REC_STRUCT.size <= total:
        ts_ns, rec_type, payload_len = CAPTURE_REC_STRUCT.unpack_from(data, offset)
        offset += CAPTURE_REC_STRUCT.size

        if payload_len == 0 or offset + payload_len > total:
            raise ValueError(
                f"Unvollstaendiger Capture-Record: "
                f"rec_type={rec_type}, payload_len={payload_len}, remaining={total - offset}"
            )

        payload = data[offset:offset + payload_len]
        offset += payload_len

        yield ts_ns, rec_type, payload

    if offset != total:
        raise ValueError(f"Rest-Bytes nach Capture-Records: {total - offset}")


def convert_bin_to_txt(bin_path: Path, out_path: Path | None = None, strict: bool = False) -> Path:
    if out_path is None:
        out_path = bin_path.with_suffix(".txt")

    data = bin_path.read_bytes()
    if len(data) == 0:
        raise ValueError(f"Datei ist leer: {bin_path}")

    frame_count = 0
    display_frame_no = 1
    sync_count = 0
    record_count = 0

    with out_path.open("w", encoding="utf-8", newline="\n") as txt_f:
        try:
            for ts_ns, rec_type, payload in iter_capture_records(data):
                record_count += 1

                if rec_type == REC_TYPE_TOF_SYNC_START:
                    sync_count += 1

                    try:
                        sync = parse_sync_start(payload)
                    except Exception as e:
                        raise ValueError(
                            f"Fehler in Sync-Start-Record {sync_count} bei Datei {bin_path.name}: {e}"
                        ) from e

                    txt_f.write(sync_start_to_text(sync, sync_count, ts_ns))
                    continue

                if rec_type == REC_TYPE_TOF_FRAME:
                    frame_count += 1

                    if strict and len(payload) != FRAME_SIZE:
                        raise ValueError(
                            f"Frame {frame_count} hat ungueltige Laenge: "
                            f"{len(payload)} statt {FRAME_SIZE}"
                        )

                    try:
                        f = parse_frame_min(payload)
                    except Exception as e:
                        raise ValueError(
                            f"Fehler in Frame {frame_count} bei Datei {bin_path.name}: {e}"
                        ) from e

                    is_zero_frame = (
                            f["angle_x100"] == 0
                            and abs(f["angle_encoder_deg"]) < 1e-6
                    )

                    if is_zero_frame:
                        txt_f.write(frame_to_text(f, 0, ts_ns))
                    else:
                        txt_f.write(frame_to_text(f, display_frame_no, ts_ns))
                        display_frame_no += 1

                    continue








                raise ValueError(
                    f"Unbekannter Record-Typ {rec_type} bei Record {record_count}"
                )

        except Exception as e:
            raise ValueError(f"Fehler beim Lesen der Capture-Records in {bin_path.name}: {e}") from e

    if frame_count == 0 and sync_count == 0:
        raise ValueError(f"Keine gueltigen Records gefunden: {bin_path}")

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
            "Erwartet das aktuelle Record-Format mit kompakten ToF-Frame- und ToF-Sync-Start-Records."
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
        help="Fehler, wenn ein ToF-Frame nicht exakt FRAME_SIZE Bytes hat",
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