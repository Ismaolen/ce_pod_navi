#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Empfängt STM-motor Binärpakete über USB-CDC (Serial),
gibt die Pakete lesbar aus und speichert den Rohdatenstrom in eine .bin-Datei.

Unterstützte Inhalte (Hypothese 1.1):
- BOOT_INFO
- ROT_MARKER
- ROT_START
- ROT_RUN
- ROT_REACH
- ROT_END
- BAT (START / PERIODIC / END)
- STATUS mit ENC0

Rohdatenformat:
    usb_packet_raw[packet_1] usb_packet_raw[packet_2] usb_packet_raw[packet_3] ...

Jedes gespeicherte Paket enthält bereits seinen STM-Header (Little Endian):
    uint16_t magic   = 0xA55A
    uint8_t  type
    uint8_t  flags
    uint16_t len
    uint16_t seq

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
# Protokoll-Konstanten (Hypothese 1.1)
# ============================================================

USB_PROTO_MAGIC = 0xA55A

USB_PKT_ROT_START = 0x01
USB_PKT_ROT_RUN = 0x02
USB_PKT_ROT_REACH = 0x03
USB_PKT_ROT_END = 0x04
USB_PKT_BAT = 0x05
USB_PKT_STATUS = 0x08
USB_PKT_BOOT_INFO = 0x0B
USB_PKT_ROT_MARKER = 0x0C

USB_PKT_TYPE_NAMES = {
    USB_PKT_ROT_START: "ROT_START",
    USB_PKT_ROT_RUN: "ROT_RUN",
    USB_PKT_ROT_REACH: "ROT_REACH",
    USB_PKT_ROT_END: "ROT_END",
    USB_PKT_BAT: "BAT",
    USB_PKT_STATUS: "STATUS",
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


# ============================================================
# Structs
# ============================================================

HDR_FULL_STRUCT = struct.Struct("<HBBHH")

ROT_START_V1_STRUCT = struct.Struct("<ffb3xII")
ROT_START_V2_STRUCT = struct.Struct("<ffb3xIII")

ROT_RUN_STRUCT = struct.Struct("<IIfiI")
ROT_REACH_STRUCT = struct.Struct("<IIfIIf")
ROT_END_STRUCT = struct.Struct("<IfffIII")

# Start/End-Batteriezusammenfassung
BAT_SUMMARY_STRUCT = struct.Struct("<HHHHf")
# periodische Batterieausgabe passend zu:
# [BAT] t=... bat=...mV prog=... (...deg)
BAT_PERIODIC_STRUCT = struct.Struct("<IHHIf")

BOOT_INFO_STRUCT = struct.Struct("<II")
ROT_MARKER_STRUCT = struct.Struct("<II")
STATUS_ENC0_STRUCT = struct.Struct("<HHHI")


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
        # Little Endian 0xA55A -> 5A A5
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
            if len(p) == ROT_START_V2_STRUCT.size:
                deg_cmd, rate_deg_s, dir_sign, target_cnt, min_tol_cnt, min_step_cnt = unpack_exact(ROT_START_V2_STRUCT, p)
                return (
                    f"deg_cmd={deg_cmd:.2f} rate={rate_deg_s:.2f} dir={dir_sign:+d} "
                    f"target_cnt={target_cnt} min_tol_cnt={min_tol_cnt} min_step_cnt={min_step_cnt}"
                )
            if len(p) == ROT_START_V1_STRUCT.size:
                deg_cmd, rate_deg_s, dir_sign, target_cnt, tol_cnt = unpack_exact(ROT_START_V1_STRUCT, p)
                return (
                    f"deg_cmd={deg_cmd:.2f} rate={rate_deg_s:.2f} dir={dir_sign:+d} "
                    f"target_cnt={target_cnt} tol_cnt={tol_cnt}"
                )
            return f"raw={p.hex()}"

        if h.pkt_type == USB_PKT_ROT_RUN:
            t_rel_ms, prog, deg_prog, err_cnt, tol_cnt = unpack_exact(ROT_RUN_STRUCT, p)
            return (
                f"t_rel_ms={t_rel_ms} prog={prog} deg_prog={deg_prog:.2f} "
                f"err_cnt={err_cnt} tol_cnt={tol_cnt}"
            )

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
            if h.flags == USB_BAT_FLAG_PERIODIC and len(p) == BAT_PERIODIC_STRUCT.size:
                t_rel_ms, bat_mv, _reserved, prog, deg_prog = unpack_exact(BAT_PERIODIC_STRUCT, p)
                return (
                    f"phase=PERIODIC t_rel_ms={t_rel_ms} bat={bat_mv}mV "
                    f"prog={prog} deg_prog={deg_prog:.2f}"
                )

            if len(p) == BAT_SUMMARY_STRUCT.size:
                start_mv, last_mv, min_mv, max_mv, scale = unpack_exact(BAT_SUMMARY_STRUCT, p)
                flag_name = {
                    USB_BAT_FLAG_START: "START",
                    USB_BAT_FLAG_PERIODIC: "PERIODIC",
                    USB_BAT_FLAG_END: "END",
                }.get(h.flags, f"0x{h.flags:02X}")
                return (
                    f"phase={flag_name} start={start_mv}mV last={last_mv}mV "
                    f"min={min_mv}mV max={max_mv}mV scale={scale:.3f}"
                )

            return f"raw={p.hex()}"

        if h.pkt_type == USB_PKT_STATUS:
            if h.flags == USB_STATUS_FLAG_ENC0 and len(p) == STATUS_ENC0_STRUCT.size:
                c1, c2, c3, t0_ms = unpack_exact(STATUS_ENC0_STRUCT, p)
                return f"ENC0 c1={c1} c2={c2} c3={c3} t0_ms={t0_ms}"
            return f"status_flags=0x{h.flags:02X} raw={p.hex()}"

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


def quiet_rotation_marker_text(pkt: Packet) -> Optional[str]:
    """Nur die Rotationsnummer für -q ausgeben."""
    h = pkt.header
    if h.pkt_type != USB_PKT_ROT_MARKER:
        return None
    try:
        rotation_num, marker = unpack_exact(ROT_MARKER_STRUCT, pkt.payload)
    except Exception:
        return None
    if marker == USB_ROT_MARKER_NUMBER:
        return f"Rotation-Nummer: {rotation_num}"
    return None


# ============================================================
# Main
# ============================================================

def default_outfile() -> Path:
    ts = dt.datetime.now().strftime("%Y_%m_%d__%H_%M")
    return Path(f"/home/ismai/tmp/test/motor/data/motor_{ts}.bin")


def parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser(
        description="Empfängt STM-motor Binärpakete für Hypothese 1.1 und speichert nur den STM-Rohdatenstrom in .bin"
    )
    ap.add_argument("--port", required=True, help="Serial-Port, z.B. /dev/ttyACM0 oder COM5")
    ap.add_argument("--baud", type=int, default=115200,
                    help="Baudrate (CDC ignoriert das oft, pyserial braucht aber einen Wert)")
    ap.add_argument("--out", type=Path, default=None,
                    help="Ausgabedatei .bin für den Rohdatenstrom")
    ap.add_argument("--chunk", type=int, default=4096, help="Leseblockgröße")
    ap.add_argument("-q", "--quiet", action="store_true",
                    help="Keine normale Paket-Ausgabe; nur Rotation-Nummer sowie Start/Ende-Infos")
    ap.add_argument("--flush-every", type=int, default=65536,
                    help="Datei nach so vielen Rohbytes flushen")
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

    t0 = time.monotonic()
    try:
        with ser, open(out_path, "wb", buffering=1024 * 1024) as fout:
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

                    fout.write(pkt.raw)
                    raw_written += len(pkt.raw)

                    if (args.flush_every > 0) and (raw_written % args.flush_every < len(pkt.raw)):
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

                    if args.quiet:
                        quiet_line = quiet_rotation_marker_text(pkt)
                        if quiet_line is not None:
                            print(quiet_line)
                    else:
                        print(f"{fmt_header(pkt)}  {decode_payload(pkt)}")

    except KeyboardInterrupt:
        pass
    finally:
        dt_s = max(1e-9, time.monotonic() - t0)
        print("\n[SUMMARY]")
        print(f"  raw_written_bytes : {raw_written}")
        print(f"  packets           : {pkt_count}")
        print(f"  seq_gaps          : {seq_gaps}")
        print(f"  resyncs           : {parser.bad_magic_resyncs}")
        print(f"  duration_s        : {dt_s:.2f}")
        print(f"  throughput_Bps    : {raw_written / dt_s:.1f}")
        print(f"  saved_to          : {out_path}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
