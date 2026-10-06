#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Read a .bin file created by motor_rx.py,
decode the stored STM-motor binary packets,
and write them to a readable .txt file.


Input format:
    [raspi_timestamp_ns + packet_len] + [full STM packet]
    [raspi_timestamp_ns + packet_len] + [full STM packet]
    ...

Each capture record starts with:
    uint64_t raspi_timestamp_ns
    uint16_t packet_len

After that, the full STM packet follows.

Each stored STM packet contains this header, little endian:
    uint16_t magic   = 0xA55A
    uint8_t  type
    uint8_t  flags
    uint16_t len
    uint16_t seq
"""

from __future__ import annotations

import argparse
import datetime as dt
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

# USB_PKT_MOTOR_SYNC_START = 0x0D
# Payload:
# UsbRotSyncStartPayload { uint32_t t0_us; }
USB_PKT_MOTOR_SYNC_START = 0x0D

USB_BAT_FLAG_START = 0x01
USB_BAT_FLAG_PERIODIC = 0x02
USB_BAT_FLAG_END = 0x03

USB_STATUS_FLAG_ENC0 = 0x10

USB_BOOT_READY = 0x01

USB_ROT_MARKER_START = 0x01
USB_ROT_MARKER_NUMBER = 0x02

USB_ERR_STOP_WARN = 0x1001
USB_ERR_STOP_ABORT = 0x1002

# Der alte Text nutzte thresh=%u. Im aktuellen Error-Paket ist dieser Wert
# nicht enthalten. Für die hier betrachtete Variante ist STOP_STILL_THRESH_CNT = 1.
STOP_STILL_THRESH_CNT_TEXT = 1


# ============================================================
# Structs
# ============================================================

HDR_FULL_STRUCT = struct.Struct("<HBBHH")

# ältere 1.1-Variante
ROT_START_V1_STRUCT = struct.Struct("<ffb3xII")
# spätere 1.1-Verfeinerung mit min_tol_cnt und min_step_cnt
ROT_START_V2_STRUCT = struct.Struct("<ffb3xIII")

# ROT_RUN:
# t_rel_us, prog, deg_prog, err_cnt, tol_cnt
ROT_RUN_STRUCT = struct.Struct("<IIfiI")

# ROT_REACH:
# t_rel_us, prog, deg_prog, target_cnt, tol_cnt, tol_deg
ROT_REACH_STRUCT = struct.Struct("<IIfIIf")

ROT_END_STRUCT = struct.Struct("<IfffIII")

# MOTOR_SYNC_START:
# t0_us
MOTOR_SYNC_START_STRUCT = struct.Struct("<I")

BAT_SUMMARY_STRUCT = struct.Struct("<HHHHf")

# BAT PERIODIC:
# t_rel_us, bat_mv, reserved, prog, deg_prog
BAT_PERIODIC_STRUCT = struct.Struct("<IHHIf")

STOP_DBG_STRUCT = struct.Struct("<HHHHH")
MOT_DEG_STRUCT = struct.Struct("<HH")
ODOM_STRUCT = struct.Struct("<HhhhB")
ERROR_STRUCT = struct.Struct("<III")
BOOT_INFO_STRUCT = struct.Struct("<II")
ROT_MARKER_STRUCT = struct.Struct("<II")

# STATUS ENC0:
# c1, c2, c3, t0_us
STATUS_ENC0_STRUCT = struct.Struct("<HHHI")

# Q = RasPi timestamp in ns
# H = length of the following full STM packet in bytes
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
    raw: bytes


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

        raw_packet = bytes(self.buffer[:total_len])
        payload = bytes(self.buffer[HDR_FULL_STRUCT.size:total_len])
        del self.buffer[:total_len]

        return Packet(
            header=PacketHeader(
                magic=magic,
                pkt_type=pkt_type,
                flags=flags,
                payload_len=payload_len,
                seq=seq,
            ),
            payload=payload,
            raw=raw_packet,
        )


# ============================================================
# Helpers
# ============================================================

def unpack_exact(s: struct.Struct, payload: bytes) -> Tuple:
    if len(payload) != s.size:
        raise ValueError(f"payload len mismatch: got={len(payload)} expected={s.size}")
    return s.unpack(payload)


def default_outfile(bin_path: Path) -> Path:
    return bin_path.with_suffix(".txt")



def format_ts_ns(ts_ns: int) -> str:
    sec = ts_ns // 1_000_000_000
    ms = (ts_ns % 1_000_000_000) // 1_000_000
    t = dt.datetime.fromtimestamp(sec)
    return f"{t:%H:%M:%S}.{ms:03d}"


def iter_capture_records(data: bytes):
    """
    Iterate over capture records stored in the .bin file.

    Each record starts with a RasPi-side header:
    - timestamp in nanoseconds
    - length of the following STM packet

    File layout:
        [raspi_timestamp_ns + packet_len] + [full STM packet]
    """
    offset = 0
    total = len(data)

    while offset + CAPTURE_REC_STRUCT.size <= total:
        ts_ns, packet_len = CAPTURE_REC_STRUCT.unpack_from(data, offset)
        offset += CAPTURE_REC_STRUCT.size

        if packet_len == 0 or offset + packet_len > total:
            raise ValueError(
                f"Incomplete capture record: packet_len={packet_len}, remaining={total - offset}"
            )

        raw_packet = data[offset:offset + packet_len]
        offset += packet_len

        yield ts_ns, raw_packet

    if offset != total:
        raise ValueError(f"Trailing bytes after capture records: {total - offset}")


def parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser(
        description=(
            "Dekodiert eine STM-Motor-.bin-Datei und schreibt eine .txt-Datei. "
        )
    )
    ap.add_argument("bin_file", type=Path, help="Eingabedatei .bin")
    ap.add_argument("--out", type=Path, default=None, help="Ausgabedatei .txt")
    ap.add_argument("--encoding", default="utf-8", help="Encoding für die Textausgabe")
    return ap.parse_args()


# ============================================================
# Textformat rekonstruieren
# ============================================================

def decode_to_old_text(pkt: Packet) -> Optional[str]:
    """
    Rekonstruiert ein menschenlesbares Textformat.
    """
    h = pkt.header
    p = pkt.payload

    try:
        if h.pkt_type == USB_PKT_BOOT_INFO:
            code, value = unpack_exact(BOOT_INFO_STRUCT, p)
            if code == USB_BOOT_READY:
                return "CRC OK ✅"
            return f"[BOOT] code={code} value={value}"

        if h.pkt_type == USB_PKT_ROT_MARKER:
            rotation_num, marker = unpack_exact(ROT_MARKER_STRUCT, p)
            if marker == USB_ROT_MARKER_NUMBER:
                return f"Rotation-Nummer: {rotation_num}"
            return None

        if h.pkt_type == USB_PKT_MOTOR_SYNC_START:
            t0_us, = unpack_exact(MOTOR_SYNC_START_STRUCT, p)
            return f"[ROT] SYNC_START t0_us={t0_us}"

        if h.pkt_type == USB_PKT_ROT_START:
            if len(p) == ROT_START_V2_STRUCT.size:
                deg_cmd, rate_deg_s, dir_sign, target_cnt, min_tol_cnt, min_step_cnt = unpack_exact(
                    ROT_START_V2_STRUCT,
                    p,
                )
                return (
                    f"[ROT] START deg_cmd={deg_cmd:.6f} rate={rate_deg_s:.6f} "
                    f"dir={dir_sign} target_cnt={target_cnt} "
                    f"min_tol={min_tol_cnt} min_step={min_step_cnt}"
                )

            if len(p) == ROT_START_V1_STRUCT.size:
                deg_cmd, rate_deg_s, dir_sign, target_cnt, tol_cnt = unpack_exact(
                    ROT_START_V1_STRUCT,
                    p,
                )
                return (
                    f"[ROT] START deg_cmd={deg_cmd:.6f} rate={rate_deg_s:.6f} "
                    f"dir={dir_sign} target_cnt={target_cnt} tol={tol_cnt}"
                )
            return f"[ROT] START raw={p.hex()}"

        if h.pkt_type == USB_PKT_STATUS:
            if h.flags == USB_STATUS_FLAG_ENC0 and len(p) == STATUS_ENC0_STRUCT.size:
                c1, c2, c3, t0_us = unpack_exact(STATUS_ENC0_STRUCT, p)
                return f"[ROT] ENC0 c1={c1} c2={c2} c3={c3} t0_us={t0_us}"

            return f"[STATUS] flags=0x{h.flags:02X} raw={p.hex()}"

        if h.pkt_type == USB_PKT_BAT:
            if h.flags == USB_BAT_FLAG_START and len(p) == BAT_SUMMARY_STRUCT.size:
                start_mv, _last_mv, _min_mv, _max_mv, _scale = unpack_exact(BAT_SUMMARY_STRUCT, p)
                return f"[BAT] START bat={start_mv}mV"

            if h.flags == USB_BAT_FLAG_PERIODIC and len(p) == BAT_PERIODIC_STRUCT.size:
                t_rel_us, bat_mv, _reserved, prog, deg_prog = unpack_exact(
                    BAT_PERIODIC_STRUCT,
                    p,
                )
                return (
                    f"[BAT] t_us={t_rel_us} bat={bat_mv}mV "
                    f"prog={prog} ({deg_prog:.6f}deg)"
                )

            if h.flags == USB_BAT_FLAG_END and len(p) == BAT_SUMMARY_STRUCT.size:
                start_mv, last_mv, min_mv, max_mv, _scale = unpack_exact(BAT_SUMMARY_STRUCT, p)
                return (
                    f"[BAT] END start={start_mv}mV last={last_mv}mV "
                    f"min={min_mv}mV max={max_mv}mV"
                )

            return f"[BAT] raw={p.hex()}"

        if h.pkt_type == USB_PKT_ROT_RUN:
            t_rel_us, prog, deg_prog, err_cnt, tol_cnt = unpack_exact(ROT_RUN_STRUCT, p)
            return (
                f"[ROT] RUN t_us={t_rel_us} prog={prog} "
                f"({deg_prog:.6f}deg) err_cnt={err_cnt} tol={tol_cnt}"
            )

        if h.pkt_type == USB_PKT_ROT_REACH:
            t_rel_us, prog, deg_prog, target_cnt, tol_cnt, tol_deg = unpack_exact(
                ROT_REACH_STRUCT,
                p,
            )
            return (
                f"[ROT] REACH t_us={t_rel_us} prog={prog} ({deg_prog:.6f}deg) "
                f"target={target_cnt} tol={tol_cnt} ({tol_deg:.6f}deg)"
            )

        if h.pkt_type == USB_PKT_STOP_DBG:
            dt_ms, dmed, a1, a2, a3 = unpack_exact(STOP_DBG_STRUCT, p)
            return f"[STOP] dt={dt_ms} dmed={dmed} (a1={a1} a2={a2} a3={a3})"

        if h.pkt_type == USB_PKT_ERROR:
            code, arg0, arg1 = unpack_exact(ERROR_STRUCT, p)
            if code == USB_ERR_STOP_WARN:
                return (
                    f"[STOP] WARN: still not reached after {arg0} ms "
                    f"(dmed={arg1}, thresh={STOP_STILL_THRESH_CNT_TEXT}). Waiting..."
                )
            if code == USB_ERR_STOP_ABORT:
                return f"[STOP] ERROR: still not reached after {arg0} ms -> abort stop-check."
            return f"[ERROR] code={code} arg0={arg0} arg1={arg1}"

        if h.pkt_type == USB_PKT_ROT_END:
            prog_end, deg_end, deg_cmd, deg_err, u1, u2, u3 = unpack_exact(ROT_END_STRUCT, p)
            return (
                f"[ROT] END  prog_end={prog_end} ({deg_end:.6f}deg) "
                f"cmd={deg_cmd:.6f}deg err={deg_err:.6f}deg  "
                f"u1={u1} u2={u2} u3={u3}"
            )

        if h.pkt_type == USB_PKT_MOT_DEG:
            deg_now, _reserved = unpack_exact(MOT_DEG_STRUCT, p)
            return f"[MOT] deg={deg_now}"

        if h.pkt_type == USB_PKT_ODOM:
            dt_ms, d1, d2, d3, flags = unpack_exact(ODOM_STRUCT, p)
            return f"[ODOM] dt={dt_ms} d1={d1} d2={d2} d3={d3} flags={flags}"

        return f"[UNKNOWN] type=0x{h.pkt_type:02X} flags=0x{h.flags:02X} raw={p.hex()}"

    except Exception as exc:
        return f"[DECODE_ERROR] {exc!s} raw={p.hex()}"


# ============================================================
# Main
# ============================================================

def main() -> int:
    args = parse_args()
    bin_path = args.bin_file
    out_path = args.out or default_outfile(bin_path)

    if not bin_path.is_file():
        print(f"[ERROR] Input file not found: {bin_path}", file=sys.stderr)
        return 1

    try:
        data = bin_path.read_bytes()
    except Exception as exc:
        print(f"[ERROR] Could not read input file: {exc}", file=sys.stderr)
        return 1

    lines = []
    pkt_count = 0
    bad_magic_resyncs_total = 0

    try:
        for ts_ns, raw_packet in iter_capture_records(data):
            parser = PacketParser()
            parser.feed(raw_packet)

            pkt = parser.try_parse_one()
            if pkt is None:
                lines.append(
                    f"[BAD_CAPTURE] time={format_ts_ns(ts_ns)} ts_ns={ts_ns} "
                    f"raw_len={len(raw_packet)} raw={raw_packet.hex()}"
                )
                bad_magic_resyncs_total += parser.bad_magic_resyncs
                continue

            pkt_count += 1
            bad_magic_resyncs_total += parser.bad_magic_resyncs

            line = decode_to_old_text(pkt)
            if line is not None:
                lines.append(f"time={format_ts_ns(ts_ns)} ts_ns={ts_ns}  {line}")

            if parser.buffer:
                lines.append(
                    f"[WARNING] Unparsed trailing bytes inside record: {len(parser.buffer)} "
                    f"(bad_magic_resyncs={parser.bad_magic_resyncs})"
                )

    except Exception as exc:
        lines.append(f"[ERROR] Could not parse capture records: {exc}")
    try:
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text("\n".join(lines) + ("\n" if lines else ""), encoding=args.encoding)
    except Exception as exc:
        print(f"[ERROR] Could not write output file: {exc}", file=sys.stderr)
        return 1

    print(f"[INFO] Input  : {bin_path}")
    print(f"[INFO] Output : {out_path}")
    print(f"[INFO] Packets: {pkt_count}")
    print(f"[INFO] Resyncs: {bad_magic_resyncs_total}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())