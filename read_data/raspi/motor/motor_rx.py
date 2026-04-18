#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Empfängt STM-motor Binärpakete über USB-CDC (Serial),
gibt die Pakete sauber aus und speichert den Rohdatenstrom in eine .bin Datei.

Passend zu folgendem Paketformat (Little Endian):

    magic | type | flags | len | seq | payload

Header:
    uint16_t magic   = 0xA55A
    uint8_t  type
    uint8_t  flags
    uint16_t len
    uint16_t seq

Voraussetzungen:
    pip install pyserial

Beispiel:
    python3 stm_motor_rx.py --port /dev/ttyACM0 --baud 115200 --out stm_motor_capture.bin
"""

from __future__ import annotations

import argparse
import datetime as dt
import os
import struct
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Optional, Tuple

import serial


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
        """
        Sucht Little-Endian Magic 0xA55A = bytes 5A A5.
        """
        return self.buffer.find(b"\x5A\xA5")

    def try_parse_one(self) -> Optional[Packet]:
        # Mindestens voller Header
        if len(self.buffer) < HDR_FULL_STRUCT.size:
            return None

        # Resync auf Magic
        if self.buffer[0:2] != b"\x5A\xA5":
            idx = self._find_magic()
            if idx < 0:
                # Nur das letzte Byte behalten, falls Magic geteilt ist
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

        hdr = PacketHeader(
            magic=magic,
            pkt_type=pkt_type,
            flags=flags,
            payload_len=payload_len,
            seq=seq,
        )

        return Packet(header=hdr, payload=payload, raw=raw_packet)


# ============================================================
# Decoder / Pretty Print
# ============================================================

def pkt_type_name(pkt_type: int) -> str:
    return USB_PKT_TYPE_NAMES.get(pkt_type, f"UNKNOWN_0x{pkt_type:02X}")


def fmt_header(pkt: Packet) -> str:
    h = pkt.header
    return (
        f"[{pkt_type_name(h.pkt_type):10}] "
        f"seq={h.seq:5d} flags=0x{h.flags:02X} len={h.payload_len:3d}"
    )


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

def default_outfile() -> Path:
    ts = dt.datetime.now().strftime("%Y_%m_%d__%H_%M")
    return Path(f"/home/ismai/repo/raspi/data/motor_{ts}.bin")

def parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser(
        description="Empfängt STM-motor Binärpakete über USB-CDC und speichert Rohdaten in .bin"
    )
    ap.add_argument("--port", required=True, help="Serial-Port, z.B. /dev/ttyACM0 oder COM5")
    ap.add_argument("--baud", type=int, default=115200, help="Baudrate (CDC ignoriert das oft, aber pyserial braucht einen Wert)")
    ap.add_argument("--out", type=Path, default=None, help="Ausgabedatei .bin für den Rohdatenstrom")
    ap.add_argument("--chunk", type=int, default=4096, help="Leseblockgröße")
    ap.add_argument("-q", "--quiet", action="store_true", help="Keine Paket-Ausgabe; nur Start/Ende/Fehler im Terminal, .bin wird normal weiter geschrieben")
    ap.add_argument("--flush-every", type=int, default=65536, help="Datei nach so vielen Rohbytes flushen")
    return ap.parse_args()


def open_serial(port: str, baud: int) -> serial.Serial:
    return serial.Serial(
        port=port,
        baudrate=baud,
        timeout=0.05,
        bytesize=serial.EIGHTBITS,
        parity=serial.PARITY_NONE,
        stopbits=serial.STOPBITS_ONE,
        xonxoff=False,
        rtscts=False,
        dsrdtr=False,
        exclusive=None,
    )


def main() -> int:
    args = parse_args()
    out_path = args.out or default_outfile()

    parser = PacketParser()
    raw_written = 0
    pkt_count = 0
    last_seq: Optional[int] = None
    seq_gaps = 0

    print(f"[INFO] Port: {args.port}")
    print(f"[INFO] Baud: {args.baud}")
    print(f"[INFO] Raw output: {out_path}")

    try:
        ser = open_serial(args.port, args.baud)
    except Exception as exc:
        print(f"[ERROR] Serial open failed: {exc}", file=sys.stderr)
        return 1

    out_path.parent.mkdir(parents=True, exist_ok=True)

    try:
        with ser, open(out_path, "wb", buffering=1024 * 1024) as fout:
            t0 = time.monotonic()

            while True:
                data = ser.read(args.chunk)
                if not data:
                    continue

                

                parser.feed(data)

                while True:
                    pkt = parser.try_parse_one()
                    if pkt is None:
                        break

                    pkt_count += 1


                    ts_ns = time.time_ns()
                    rec = CAPTURE_REC_STRUCT.pack(ts_ns, len(pkt.raw))
                    fout.write(rec)
                    fout.write(pkt.raw)

                    raw_written += len(rec) + len(pkt.raw)

                    if (args.flush_every > 0) and (raw_written % args.flush_every < (len(rec) + len(pkt.raw))):
                        fout.flush()
                        os.fsync(fout.fileno())

                    seq = pkt.header.seq
                    if last_seq is not None:
                        expected = (last_seq + 1) & 0xFFFF
                        if seq != expected:
                            seq_gaps += 1
                            if not args.quiet:
                                print(
                                    f"[SEQ_GAP   ] expected={expected} got={seq} "
                                    f"delta={(seq - expected) & 0xFFFF}"
                                )
                    last_seq = seq

                    if not args.quiet:
                        print(f"{fmt_header(pkt)}  {decode_payload(pkt)}")

    except KeyboardInterrupt:
        pass
    finally:
        dt_s = max(1e-9, time.monotonic() - t0) if 't0' in locals() else 0.0
        print("\n[SUMMARY]")
        print(f"  raw_written_bytes : {raw_written}")
        print(f"  packets           : {pkt_count}")
        print(f"  seq_gaps          : {seq_gaps}")
        print(f"  resyncs           : {parser.bad_magic_resyncs}")
        if dt_s > 0.0:
            print(f"  duration_s        : {dt_s:.2f}")
            print(f"  throughput_Bps    : {raw_written / dt_s:.1f}")
        print(f"  saved_to          : {out_path}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
