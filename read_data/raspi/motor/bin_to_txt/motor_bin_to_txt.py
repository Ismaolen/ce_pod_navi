#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Liest STM-motor .bin Dateien mit Binärpaketen und schreibt .txt Dateien.

Neu:
- verarbeitet standardmäßig alle passenden Dateien in:
    /home/ismai/repo/raspi/data
- nimmt nur Dateien vom Muster:
    tof_*.bin
- schreibt Ausgaben nach:
    /home/ismai/repo/raspi/data/txt
- überspringt Dateien, wenn die passende .txt schon existiert
"""

from __future__ import annotations

import argparse
import struct
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Optional, Tuple
import datetime as dt

# ============================================================
# Standardpfade
# ============================================================

DEFAULT_BIN_DIR = Path("/home/ismai/repo/raspi/data")
DEFAULT_TXT_DIR = DEFAULT_BIN_DIR / "txt"
DEFAULT_PATTERN = "motor_*.bin"


# ============================================================
# Protokoll-Konstanten
# ============================================================

USB_PROTO_MAGIC = 0xA55A

USB_PKT_ROT_START = 0x01
USB_PKT_ROT_RUN = 0x02
USB_PKT_ROT_REACH = 0x03
USB_PKT_ROT_END = 0x04
USB_PKT_BAT = 0x05
USB_PKT_STOP_DBG = 0x06
USB_PKT_MOT_DEG = 0x07
USB_PKT_STATUS = 0x08
USB_PKT_ODOM = 0x09
USB_PKT_ERROR = 0x0A
USB_PKT_BOOT_INFO = 0x0B
USB_PKT_ROT_MARKER = 0x0C

USB_PKT_TYPE_NAMES = {
    USB_PKT_ROT_START: "ROT_START",
    USB_PKT_ROT_RUN: "ROT_RUN",
    USB_PKT_ROT_REACH: "ROT_REACH",
    USB_PKT_ROT_END: "ROT_END",
    USB_PKT_BAT: "BAT",
    USB_PKT_STOP_DBG: "STOP_DBG",
    USB_PKT_MOT_DEG: "MOT_DEG",
    USB_PKT_STATUS: "STATUS",
    USB_PKT_ODOM: "ODOM",
    USB_PKT_ERROR: "ERROR",
    USB_PKT_BOOT_INFO: "BOOT_INFO",
    USB_PKT_ROT_MARKER: "ROT_MARKER",
}

USB_PKT_FLAG_NONE = 0x00

USB_BAT_FLAG_START = 0x01
USB_BAT_FLAG_PERIODIC = 0x02
USB_BAT_FLAG_END = 0x03

USB_STATUS_FLAG_ENC0 = 0x10

USB_BOOT_READY = 0x01

USB_ROT_MARKER_START = 0x01
USB_ROT_MARKER_NUMBER = 0x02

USB_ERR_STOP_WARN = 0x1001
USB_ERR_STOP_ABORT = 0x1002


# ============================================================
# Structs
# ============================================================

HDR_FULL_STRUCT = struct.Struct("<HBBHH")

ROT_START_STRUCT = struct.Struct("<ffb3xII")
ROT_RUN_STRUCT = struct.Struct("<IIfiI")
ROT_REACH_STRUCT = struct.Struct("<IIfIIf")
ROT_END_STRUCT = struct.Struct("<IfffIII")
BAT_STRUCT = struct.Struct("<HHHHf")
STOP_DBG_STRUCT = struct.Struct("<HHHHH")
MOT_DEG_STRUCT = struct.Struct("<HH")
ODOM_STRUCT = struct.Struct("<HhhhB")
ERROR_STRUCT = struct.Struct("<III")
BOOT_INFO_STRUCT = struct.Struct("<II")
ROT_MARKER_STRUCT = struct.Struct("<II")
ROT_ENC0_STRUCT = struct.Struct("<HHHI")

# Q = timestamp_ns vom Raspi (time.time_ns())
# H = Länge des vollständigen USB-Pakets in Bytes
CAPTURE_REC_STRUCT = struct.Struct("<QH")
# ============================================================
# Datenklassen
# ============================================================

@dataclass
class PacketHeader:
    magic: int
    pkt_type: int
    flags: int
    payload_len: int
    seq: int


@dataclass
class Packet:
    header: PacketHeader
    payload: bytes


# ============================================================
# Parser
# ============================================================

class PacketParser:
    def __init__(self) -> None:
        self.buffer = bytearray()
        self.bad_magic_resyncs = 0

    def feed(self, data: bytes) -> None:
        self.buffer.extend(data)

    def _find_magic(self) -> int:
        return self.buffer.find(b"\x5A\xA5")

    def try_parse_one(self) -> Optional[Packet]:
        if len(self.buffer) < HDR_FULL_STRUCT.size:
            return None

        if self.buffer[0:2] != b"\x5A\xA5":
            idx = self._find_magic()
            if idx < 0:
                if len(self.buffer) > 1:
                    del self.buffer[:-1]
                self.bad_magic_resyncs += 1
                return None
            if idx > 0:
                del self.buffer[:idx]
                self.bad_magic_resyncs += 1
                if len(self.buffer) < HDR_FULL_STRUCT.size:
                    return None

        magic, pkt_type, flags, payload_len, seq = HDR_FULL_STRUCT.unpack_from(self.buffer, 0)
        total_len = HDR_FULL_STRUCT.size + payload_len

        if len(self.buffer) < total_len:
            return None

        payload = bytes(self.buffer[HDR_FULL_STRUCT.size:total_len])
        del self.buffer[:total_len]

        hdr = PacketHeader(
            magic=magic,
            pkt_type=pkt_type,
            flags=flags,
            payload_len=payload_len,
            seq=seq,
        )

        return Packet(header=hdr, payload=payload)


# ============================================================
# Decoder / Pretty Print
# ============================================================

def pkt_type_name(pkt_type: int) -> str:
    return USB_PKT_TYPE_NAMES.get(pkt_type, f"UNKNOWN_0x{pkt_type:02X}")


def fmt_header(pkt: Packet) -> str:
    h = pkt.header
    return f"[{pkt_type_name(h.pkt_type):10}] seq={h.seq:5d} flags=0x{h.flags:02X} len={h.payload_len:3d}"


def unpack_exact(s: struct.Struct, payload: bytes) -> Tuple:
    if len(payload) != s.size:
        raise ValueError(f"payload len mismatch: got={len(payload)} expected={s.size}")
    return s.unpack(payload)


def format_ts_ns(ts_ns: int) -> str:
    sec = ts_ns // 1_000_000_000
    ms = (ts_ns % 1_000_000_000) // 1_000_000
    t = dt.datetime.fromtimestamp(sec)
    return f"{t:%H:%M:%S}.{ms:03d}"

def decode_payload(pkt: Packet) -> str:
    h = pkt.header
    p = pkt.payload

    try:
        if h.pkt_type == USB_PKT_ROT_START:
            deg_cmd, rate_deg_s, dir_sign, target_cnt, tol_cnt = unpack_exact(ROT_START_STRUCT, p)
            return (
                f"deg_cmd={deg_cmd:.2f} rate={rate_deg_s:.2f} dir={dir_sign:+d} "
                f"target_cnt={target_cnt} tol_cnt={tol_cnt}"
            )

        if h.pkt_type == USB_PKT_ROT_RUN:
            t_rel_ms, prog, deg_now, err_cnt, tol_cnt = unpack_exact(ROT_RUN_STRUCT, p)
            return f"t_rel_ms={t_rel_ms} prog={prog} deg_now={deg_now:.2f} err_cnt={err_cnt} tol_cnt={tol_cnt}"

        if h.pkt_type == USB_PKT_ROT_REACH:
            t_rel_ms, prog, deg_prog, target_cnt, tol_cnt, tol_deg = unpack_exact(ROT_REACH_STRUCT, p)
            return (
                f"t_rel_ms={t_rel_ms} prog={prog} deg_prog={deg_prog:.2f} "
                f"target_cnt={target_cnt} tol_cnt={tol_cnt} tol_deg={tol_deg:.2f}"
            )

        if h.pkt_type == USB_PKT_ROT_END:
            prog_end, deg_end, deg_cmd, deg_err, u1, u2, u3 = unpack_exact(ROT_END_STRUCT, p)
            return (
                f"prog_end={prog_end} deg_end={deg_end:.2f} cmd={deg_cmd:.2f} "
                f"err={deg_err:.2f} u1={u1} u2={u2} u3={u3}"
            )

        if h.pkt_type == USB_PKT_BAT:
            start_mv, last_mv, min_mv, max_mv, scale = unpack_exact(BAT_STRUCT, p)
            flag_name = {
                USB_BAT_FLAG_START: "START",
                USB_BAT_FLAG_PERIODIC: "PERIODIC",
                USB_BAT_FLAG_END: "END",
            }.get(h.flags, f"0x{h.flags:02X}")
            return (
                f"phase={flag_name} start={start_mv}mV last={last_mv}mV "
                f"min={min_mv}mV max={max_mv}mV scale={scale:.3f}"
            )

        if h.pkt_type == USB_PKT_STOP_DBG:
            dt_ms, dmed, a1, a2, a3 = unpack_exact(STOP_DBG_STRUCT, p)
            return f"dt_ms={dt_ms} dmed={dmed} a1={a1} a2={a2} a3={a3}"

        if h.pkt_type == USB_PKT_MOT_DEG:
            deg_now, _reserved = unpack_exact(MOT_DEG_STRUCT, p)
            return f"deg={deg_now}"

        if h.pkt_type == USB_PKT_STATUS:
            if h.flags == USB_STATUS_FLAG_ENC0 and len(p) == ROT_ENC0_STRUCT.size:
                c1, c2, c3, t0_ms = unpack_exact(ROT_ENC0_STRUCT, p)
                return f"ENC0 c1={c1} c2={c2} c3={c3} t0_ms={t0_ms}"
            return f"status_flags=0x{h.flags:02X} raw={p.hex()}"

        if h.pkt_type == USB_PKT_ODOM:
            dt_ms, d1, d2, d3, flags = unpack_exact(ODOM_STRUCT, p)
            return f"dt_ms={dt_ms} d1={d1} d2={d2} d3={d3} flags=0x{flags:02X}"

        if h.pkt_type == USB_PKT_ERROR:
            code, arg0, arg1 = unpack_exact(ERROR_STRUCT, p)
            code_name = {
                USB_ERR_STOP_WARN: "STOP_WARN",
                USB_ERR_STOP_ABORT: "STOP_ABORT",
            }.get(code, f"0x{code:08X}")
            return f"code={code_name} arg0={arg0} arg1={arg1}"

        if h.pkt_type == USB_PKT_BOOT_INFO:
            code, value = unpack_exact(BOOT_INFO_STRUCT, p)
            code_name = {
                USB_BOOT_READY: "BOOT_READY",
            }.get(code, f"0x{code:08X}")
            return f"code={code_name} value={value}"

        if h.pkt_type == USB_PKT_ROT_MARKER:
            rotation_num, marker = unpack_exact(ROT_MARKER_STRUCT, p)
            marker_name = {
                USB_ROT_MARKER_START: "START",
                USB_ROT_MARKER_NUMBER: "NUMBER",
            }.get(marker, f"0x{marker:08X}")
            return f"rotation_num={rotation_num} marker={marker_name}"

        return f"raw={p.hex()}"

    except Exception as exc:
        return f"decode_error={exc!s} raw={p.hex()}"


# ============================================================
# Dateifunktionen
# ============================================================

def build_output_path(bin_path: Path, txt_dir: Path) -> Path:
    txt_dir.mkdir(parents=True, exist_ok=True)
    return txt_dir / f"{bin_path.stem}.txt"

def convert_one_file(bin_path: Path, txt_dir: Path) -> Path:
    data = bin_path.read_bytes()

    pkt_count = 0
    last_seq: Optional[int] = None
    seq_gaps = 0
    capture_records = 0
    bad_capture_records = 0
    packet_resyncs_total = 0

    txt_path = build_output_path(bin_path, txt_dir)

    off = 0
    data_len = len(data)

    with txt_path.open("w", encoding="utf-8") as fout:
        fout.write(f"# input_file: {bin_path}\n")
        fout.write(f"# input_size_bytes: {len(data)}\n")
        fout.write(f"# capture_record_header_bytes: {CAPTURE_REC_STRUCT.size}\n")

        while off + CAPTURE_REC_STRUCT.size <= data_len:
            ts_ns, raw_len = CAPTURE_REC_STRUCT.unpack_from(data, off)
            off += CAPTURE_REC_STRUCT.size

            if raw_len == 0 or off + raw_len > data_len:
                bad_capture_records += 1
                break

            raw_packet = data[off:off + raw_len]
            off += raw_len
            capture_records += 1

            parser = PacketParser()
            parser.feed(raw_packet)
            pkt = parser.try_parse_one()

            if pkt is None:
                bad_capture_records += 1
                packet_resyncs_total += parser.bad_magic_resyncs
                fout.write(
                    f"[BAD_CAPTURE] time={format_ts_ns(ts_ns)} "
                    f"raw_len={raw_len} raw={raw_packet.hex()}\n"
                )
                continue

            packet_resyncs_total += parser.bad_magic_resyncs
            pkt_count += 1

            seq = pkt.header.seq
            if last_seq is not None:
                expected = (last_seq + 1) & 0xFFFF
                if seq != expected:
                    seq_gaps += 1
                    fout.write(
                        f"[SEQ_GAP   ] time={format_ts_ns(ts_ns)} expected={expected} got={seq} "
                        f"delta={(seq - expected) & 0xFFFF}\n"
                    )
            last_seq = seq

            fout.write(
                f"time={format_ts_ns(ts_ns)}  "
                f"{fmt_header(pkt)}  {decode_payload(pkt)}\n"
            )

        bytes_left = data_len - off

        fout.write("\n[SUMMARY]\n")
        fout.write(f"  raw_input_bytes      : {len(data)}\n")
        fout.write(f"  capture_records      : {capture_records}\n")
        fout.write(f"  packets              : {pkt_count}\n")
        fout.write(f"  seq_gaps             : {seq_gaps}\n")
        fout.write(f"  packet_resyncs       : {packet_resyncs_total}\n")
        fout.write(f"  bad_capture_records  : {bad_capture_records}\n")
        fout.write(f"  bytes_left           : {bytes_left}\n")
        fout.write(f"  saved_to             : {txt_path}\n")

    return txt_path


def convert_all_bins(bin_dir: Path, txt_dir: Path, force: bool = False, pattern: str = DEFAULT_PATTERN) -> int:
    if not bin_dir.exists():
        print(f"[ERROR] Ordner nicht gefunden: {bin_dir}", file=sys.stderr)
        return 1

    bin_files = sorted(bin_dir.glob(pattern))

    if not bin_files:
        print(f"[INFO] Keine passenden Dateien gefunden: {pattern} in {bin_dir}")
        return 0

    converted = 0
    skipped = 0
    failed = 0

    txt_dir.mkdir(parents=True, exist_ok=True)

    for bin_path in bin_files:
        txt_path = build_output_path(bin_path, txt_dir)

        if txt_path.exists() and not force:
            print(f"[SKIP] Bereits vorhanden: {txt_path.name}")
            skipped += 1
            continue

        try:
            convert_one_file(bin_path, txt_dir)
            print(f"[OK] {bin_path.name} -> {txt_path.name}")
            converted += 1
        except Exception as exc:
            print(f"[ERROR] {bin_path.name}: {exc}", file=sys.stderr)
            failed += 1

    print("")
    print("[SUMMARY]")
    print(f"bin_dir={bin_dir}")
    print(f"txt_dir={txt_dir}")
    print(f"pattern={pattern}")
    print(f"converted={converted}")
    print(f"skipped={skipped}")
    print(f"failed={failed}")

    return 1 if failed > 0 else 0


# ============================================================
# Main
# ============================================================

def parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser(description="Konvertiert STM-motor .bin in menschenlesbare .txt")
    ap.add_argument(
        "-i", "--in",
        dest="infile",
        type=Path,
        help="Optionale einzelne Eingabedatei .bin"
    )
    ap.add_argument(
        "--bin-dir",
        default=str(DEFAULT_BIN_DIR),
        help=f"Ordner mit .bin Dateien (Default: {DEFAULT_BIN_DIR})"
    )
    ap.add_argument(
        "--txt-dir",
        default=str(DEFAULT_TXT_DIR),
        help=f"Zielordner für .txt Dateien (Default: {DEFAULT_TXT_DIR})"
    )
    ap.add_argument(
        "--pattern",
        default=DEFAULT_PATTERN,
        help=f"Dateimuster für die Sammelverarbeitung (Default: {DEFAULT_PATTERN})"
    )
    ap.add_argument(
        "--force",
        action="store_true",
        help="Vorhandene .txt Dateien trotzdem neu erzeugen"
    )
    return ap.parse_args()


def main() -> int:
    args = parse_args()

    txt_dir = Path(args.txt_dir).expanduser().resolve()

    if args.infile:
        bin_path = Path(args.infile).expanduser().resolve()

        if not bin_path.exists():
            print(f"[ERROR] Datei nicht gefunden: {bin_path}", file=sys.stderr)
            return 1

        txt_path = build_output_path(bin_path, txt_dir)
        if txt_path.exists() and not args.force:
            print(f"[SKIP] TXT existiert bereits: {txt_path}")
            return 0

        try:
            out_path = convert_one_file(bin_path, txt_dir)
            print(f"[OK] TXT geschrieben: {out_path}")
            return 0
        except Exception as exc:
            print(f"[ERROR] {exc}", file=sys.stderr)
            return 1

    bin_dir = Path(args.bin_dir).expanduser().resolve()
    return convert_all_bins(
        bin_dir=bin_dir,
        txt_dir=txt_dir,
        force=args.force,
        pattern=args.pattern,
    )


if __name__ == "__main__":
    raise SystemExit(main())