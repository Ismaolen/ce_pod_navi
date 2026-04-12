#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Liest eine STM-motor .bin Datei mit Binärpaketen und schreibt eine .txt Datei.

Passend zu folgendem Paketformat (Little Endian):

    magic | type | flags | len | seq | payload

Header:
    uint16_t magic   = 0xA55A
    uint8_t  type
    uint8_t  flags
    uint16_t len
    uint16_t seq

Beispiel:
    python3 motor_bin_to_txt.py --in stm_motor_capture.bin --out stm_motor_capture.txt
"""

from __future__ import annotations

import argparse
import struct
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Optional, Tuple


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
# Main
# ============================================================

def parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser(description="Konvertiert STM-motor .bin in menschenlesbare .txt")
    ap.add_argument("--in", dest="infile", required=True, type=Path, help="Eingabedatei .bin")
    ap.add_argument("--out", dest="outfile", required=True, type=Path, help="Ausgabedatei .txt")
    return ap.parse_args()


def main() -> int:
    args = parse_args()

    if not args.infile.exists():
        print(f"[ERROR] Datei nicht gefunden: {args.infile}", file=sys.stderr)
        return 1

    data = args.infile.read_bytes()

    parser = PacketParser()
    parser.feed(data)

    pkt_count = 0
    last_seq: Optional[int] = None
    seq_gaps = 0

    args.outfile.parent.mkdir(parents=True, exist_ok=True)

    with open(args.outfile, "w", encoding="utf-8") as fout:
        fout.write(f"# input_file: {args.infile}\n")
        fout.write(f"# input_size_bytes: {len(data)}\n")

        while True:
            pkt = parser.try_parse_one()
            if pkt is None:
                break

            pkt_count += 1

            seq = pkt.header.seq
            if last_seq is not None:
                expected = (last_seq + 1) & 0xFFFF
                if seq != expected:
                    seq_gaps += 1
                    fout.write(
                        f"[SEQ_GAP   ] expected={expected} got={seq} "
                        f"delta={(seq - expected) & 0xFFFF}\n"
                    )
            last_seq = seq

            fout.write(f"{fmt_header(pkt)}  {decode_payload(pkt)}\n")

        fout.write("\n[SUMMARY]\n")
        fout.write(f"  raw_input_bytes   : {len(data)}\n")
        fout.write(f"  packets           : {pkt_count}\n")
        fout.write(f"  seq_gaps          : {seq_gaps}\n")
        fout.write(f"  resyncs           : {parser.bad_magic_resyncs}\n")
        fout.write(f"  saved_to          : {args.outfile}\n")

    print(f"[OK] TXT geschrieben: {args.outfile}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
