#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Receive binary STM-motor packets over USB CDC (serial),
show them in a readable form, and save the received data to a .bin file.

This script:
- reads STM-motor USB packets
- parses the packet header and payload
- prints decoded packet content in the terminal
- stores each packet together with a RasPi timestamp

Supported packet types:
- BOOT_INFO
- ROT_MARKER
- MOTOR_SYNC_START
- ROT_START
- ROT_RUN
- ROT_REACH
- ROT_END
- BAT (START / PERIODIC / END)
- STOP_DBG
- MOT_DEG
- STATUS with ENC0
- ODOM
- ERROR

Saved file format:
Each received packet is stored as:

    [raspi_timestamp_ns + packet_len] + [full STM packet]

The STM packet itself contains this header, little endian:

    uint16_t magic   = 0xA55A
    uint8_t  type
    uint8_t  flags
    uint16_t len
    uint16_t seq

How to run:
    python3 motor_rx.py --port /dev/ttyACM0

Example:
    python3 motor_rx.py --port /dev/ttyACM0 --baud 115200

Optional arguments:
    --out PATH         save output to a custom .bin file
    --chunk N          serial read block size
    --flush-every N    flush file after N bytes
    -q, --quiet        do not print normal packets, only rotation numbers and key start/end events
"""

from __future__ import annotations

import argparse
import datetime as dt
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


# USB_PKT_MOTOR_SYNC_START = 0x0D
# Payload:
# UsbRotSyncStartPayload { uint32_t t0_us; }
USB_PKT_MOTOR_SYNC_START = 0x0D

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
    USB_PKT_MOTOR_SYNC_START: "MOTOR_SYNC_START",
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
# STM-printf-Diagnose
# ============================================================

H1_FLUSH_DIAG_PREFIX = b"[MOTOR_DIAG]"
# ============================================================
# Structs
# ============================================================

HDR_FULL_STRUCT = struct.Struct("<HBBHH")

ROT_START_V1_STRUCT = struct.Struct("<ffb3xII")
ROT_START_V2_STRUCT = struct.Struct("<ffb3xIII")
ROT_RUN_STRUCT = struct.Struct("<IIfiI")
ROT_REACH_STRUCT = struct.Struct("<IIfIIf")
ROT_END_STRUCT = struct.Struct("<IfffIII")

MOTOR_SYNC_START_STRUCT = struct.Struct("<I")

# Start/End-Batteriezusammenfassung
BAT_SUMMARY_STRUCT = struct.Struct("<HHHHf")

# Periodische Batterieausgabe:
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


# Q = timestamp_ns vom RasPi (time.time_ns())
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


class PrintfDiagParser:
    """
    Erkennt printf-Diagnosen mit dem Präfix [MOTOR_DIAG]
    im gemischten USB-Datenstrom.
    """

    def __init__(self) -> None:
        self.buffer = bytearray()

    def feed(self, data: bytes) -> list[str]:
        self.buffer.extend(data)
        lines: list[str] = []

        while True:
            start = self.buffer.find(H1_FLUSH_DIAG_PREFIX)

            if start < 0:
                # Nur wenige Bytes behalten, falls das Präfix über
                # zwei serielle Lesevorgänge geteilt wurde.
                keep = len(H1_FLUSH_DIAG_PREFIX) - 1

                if len(self.buffer) > keep:
                    del self.buffer[:-keep]

                break

            # Zufällige Binärbytes vor dem eindeutigen Präfix entfernen.
            if start > 0:
                del self.buffer[:start]

            # printf endet mit \r\n; \n reicht als sichere Zeilengrenze.
            end = self.buffer.find(b"\n")

            if end < 0:
                break

            raw_line = bytes(self.buffer[:end + 1])
            del self.buffer[:end + 1]

            line = raw_line.decode("ascii", errors="replace").rstrip("\r\n")
            lines.append(line)

        return lines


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
    return (
        f"[{pkt_type_name(h.pkt_type):17}] "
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
        if h.pkt_type == USB_PKT_MOTOR_SYNC_START:
            t0_us, = unpack_exact(MOTOR_SYNC_START_STRUCT, p)
            return f"t0_us={t0_us}"

        if h.pkt_type == USB_PKT_ROT_START:
            if len(p) == ROT_START_V2_STRUCT.size:
                deg_cmd, rate_deg_s, dir_sign, target_cnt, min_tol_cnt, min_step_cnt = unpack_exact(
                    ROT_START_V2_STRUCT,
                    p,
                )
                return (
                    f"deg_cmd={deg_cmd:.2f} rate={rate_deg_s:.2f} dir={dir_sign:+d} "
                    f"target_cnt={target_cnt} min_tol_cnt={min_tol_cnt} min_step_cnt={min_step_cnt}"
                )

            if len(p) == ROT_START_V1_STRUCT.size:
                deg_cmd, rate_deg_s, dir_sign, target_cnt, tol_cnt = unpack_exact(
                    ROT_START_V1_STRUCT,
                    p,
                )
                return (
                    f"deg_cmd={deg_cmd:.2f} rate={rate_deg_s:.2f} dir={dir_sign:+d} "
                    f"target_cnt={target_cnt} tol_cnt={tol_cnt}"
                )

            return f"raw={p.hex()}"

        if h.pkt_type == USB_PKT_ROT_RUN:
            t_rel_us, prog, deg_prog, err_cnt, tol_cnt = unpack_exact(ROT_RUN_STRUCT, p)
            return (
                f"t_rel_us={t_rel_us} prog={prog} deg_prog={deg_prog:.2f} "
                f"err_cnt={err_cnt} tol_cnt={tol_cnt}"
            )

        if h.pkt_type == USB_PKT_ROT_REACH:
            t_rel_us, prog, deg_prog, target_cnt, tol_cnt, tol_deg = unpack_exact(ROT_REACH_STRUCT, p)
            return (
                f"t_rel_us={t_rel_us} prog={prog} deg_prog={deg_prog:.2f} "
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
                t_rel_us, bat_mv, _reserved, prog, deg_prog = unpack_exact(BAT_PERIODIC_STRUCT, p)
                return (
                    f"phase=PERIODIC t_rel_us={t_rel_us} bat={bat_mv}mV "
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

        if h.pkt_type == USB_PKT_STOP_DBG:
            dt_ms, dmed, a1, a2, a3 = unpack_exact(STOP_DBG_STRUCT, p)
            return f"dt_ms={dt_ms} dmed={dmed} a1={a1} a2={a2} a3={a3}"

        if h.pkt_type == USB_PKT_MOT_DEG:
            deg_now, _reserved = unpack_exact(MOT_DEG_STRUCT, p)
            return f"deg={deg_now}"

        if h.pkt_type == USB_PKT_STATUS:
            if h.flags == USB_STATUS_FLAG_ENC0 and len(p) == STATUS_ENC0_STRUCT.size:
                c1, c2, c3, t0_us = unpack_exact(STATUS_ENC0_STRUCT, p)
                return f"ENC0 c1={c1} c2={c2} c3={c3} t0_us={t0_us}"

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


def quiet_packet_text(pkt: Packet, show_bat: bool = False) -> Optional[str]:
    """
    Reduzierte Ausgabe für -q.

    Wichtig:
    MOTOR_SYNC_START wird bewusst angezeigt, weil dieses Paket jetzt
    den motorseitigen STM-Startanker nahe 0 us markiert.
    """
    h = pkt.header

    if h.pkt_type == USB_PKT_ROT_MARKER:
        try:
            rotation_num, marker = unpack_exact(ROT_MARKER_STRUCT, pkt.payload)
        except Exception:
            return None

        if marker == USB_ROT_MARKER_NUMBER:
            return f"Rotation-Nummer: {rotation_num}"
        if marker == USB_ROT_MARKER_START:
            return f"Rotation-Marker: START rotation_num={rotation_num}"
        return None

    if h.pkt_type == USB_PKT_MOTOR_SYNC_START:
        try:
            t0_us, = unpack_exact(MOTOR_SYNC_START_STRUCT, pkt.payload)
        except Exception:
            return None
        return f"[ROT] SYNC_START t0_us={t0_us}"

    if h.pkt_type == USB_PKT_ROT_START:
        return f"[ROT] START {decode_payload(pkt)}"

    if h.pkt_type == USB_PKT_ROT_END:
        return f"[ROT] END {decode_payload(pkt)}"

    if h.pkt_type == USB_PKT_ERROR:
        return f"[ERROR] {decode_payload(pkt)}"

    if show_bat and h.pkt_type == USB_PKT_BAT:
        return f"[BAT] {decode_payload(pkt)}"

    return None


# ============================================================
# Main
# ============================================================

def default_outfile() -> Path:
    ts = dt.datetime.now().strftime("%Y_%m_%d__%H_%M")
    return Path(f"/home/ismai/Desktop/Tests/sync_tests/motor/bin/motor_{ts}.bin")


def parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser(
        description=(
            "Empfängt STM-Motor-Binärpakete und speichert den Rohdatenstrom in .bin. "
            "Kompatibel mit Motor-Firmware mit MOTOR_SYNC_START und t_rel_us-Zeitfeldern."
        )
    )
    ap.add_argument("--port", required=True, help="Serial-Port, z. B. /dev/ttyACM0 oder COM5")
    ap.add_argument(
        "--baud",
        type=int,
        default=115200,
        help="Baudrate. USB CDC ignoriert das oft, pyserial braucht aber einen Wert.",
    )
    ap.add_argument(
        "--out",
        type=Path,
        default=None,
        help="Ausgabedatei .bin für den Rohdatenstrom",
    )
    ap.add_argument("--chunk", type=int, default=8192, help="Leseblockgröße")
    ap.add_argument(
        "-q",
        "--quiet",
        action="store_true",
        help="Keine normale Paket-Ausgabe; nur Rotation-Nummer sowie Start/Ende-Infos",
    )
    ap.add_argument(
        "-b",
        "--bat",
        action="store_true",
        help="Bei aktivem -q zusätzlich BAT-Pakete ausgeben.",
    )
    ap.add_argument(
        "--flush-every",
        type=int,
        default=65536,
        help="Datei nach so vielen Rohbytes flushen",
    )
    ap.add_argument(
        "-r",
        "--rounds",
        type=int,
        default=None,
        help="Geplante Anzahl der Runden. Wenn gesetzt, beendet sich das Script nach BAT END der letzten Runde.",
    )
    ap.add_argument(
        "--stop-delay",
        type=float,
        default=1.0,
        help="Wartezeit in Sekunden nach BAT END der letzten Runde, bevor das Script beendet wird.",
    )


    args = ap.parse_args()

    # The motor STM receives the round count as one uint8_t byte.
    if args.rounds is not None and not (1 <= args.rounds <= 255):
        ap.error("--rounds must be between 1 and 255.")

    return args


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

def send_test_round_count(ser: serial.Serial, round_count: int) -> None:
    """
    Sends one RND1 packet to the motor STM.

    Packet layout:
    byte 0..3: ASCII prefix RND1
    byte 4:    round count as uint8
    byte 5:    XOR checksum over byte 0..4
    """
    packet_without_checksum = struct.pack("<4sB", b"RND1", round_count)

    checksum = 0
    for byte in packet_without_checksum:
        checksum ^= byte

    ser.write(packet_without_checksum + bytes([checksum]))
    ser.flush()

def main() -> int:
    args = parse_args()
    out_path = args.out or default_outfile()

    parser = PacketParser()
    printf_diag_parser = PrintfDiagParser()
    raw_written = 0
    pkt_count = 0
    last_seq: Optional[int] = None
    seq_gaps = 0
    current_rotation: Optional[int] = None
    stop_deadline: Optional[float] = None

    print(f"[INFO] Port: {args.port}")
    print(f"[INFO] Baud: {args.baud}")
    print(f"[INFO] Raw output: {out_path}")

    try:
        ser = open_serial(args.port, args.baud)
    except Exception as exc:
        print(f"[ERROR] Serial open failed: {exc}", file=sys.stderr)
        return 1

    if args.rounds is not None:
        time.sleep(1.0)
        send_test_round_count(ser, args.rounds)
        print(
            f"[INFO] Sent test round count to motor STM: "
            f"{args.rounds}"
        )

    out_path.parent.mkdir(parents=True, exist_ok=True)

    t0 = time.monotonic()
    try:
        with ser, open(out_path, "wb", buffering=1024 * 1024) as fout:
            while True:
                if stop_deadline is not None and time.monotonic() >= stop_deadline:
                    fout.flush()
                    print(
                        f"[INFO] Letzte Runde abgeschlossen. "
                        f"Beende nach {args.stop_delay:.1f} s Sicherheitswartezeit."
                    )
                    return 0

                data = ser.read(args.chunk)
                if not data:
                    continue

                # Unabhängig von -q, -b oder normalen Binärpaket-Ausgaben:
                # erkannte H1-printf-Zeilen sofort ausgeben.
                for diag_line in printf_diag_parser.feed(data):
                    print(diag_line, flush=True)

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

                    if (
                            args.flush_every > 0
                            and raw_written % args.flush_every < (len(rec) + len(pkt.raw))
                    ):
                        fout.flush()

                    seq = pkt.header.seq
                    if last_seq is not None:
                        expected = (last_seq + 1) & 0xFFFF
                        if seq != expected:
                            seq_gaps += 1
                            if not args.quiet:
                                print(
                                    f"[SEQ_GAP          ] expected={expected} got={seq} "
                                    f"delta={(seq - expected) & 0xFFFF}"
                                )
                    last_seq = seq

                    if args.quiet:
                        quiet_line = quiet_packet_text(pkt, show_bat=args.bat)
                        if quiet_line is not None:
                            print(quiet_line)
                    else:
                        print(f"{fmt_header(pkt)}  {decode_payload(pkt)}")
                    # Aktuelle Rotationsnummer aus ROT_MARKER übernehmen
                    if pkt.header.pkt_type == USB_PKT_ROT_MARKER:
                        try:
                            rotation_num, marker = unpack_exact(ROT_MARKER_STRUCT, pkt.payload)
                            if marker == USB_ROT_MARKER_NUMBER:
                                current_rotation = int(rotation_num)
                        except Exception:
                            pass

                    # Nach BAT END der letzten gewünschten Runde automatisch beenden
                    if (
                            args.rounds is not None
                            and current_rotation is not None
                            and current_rotation >= args.rounds
                            and pkt.header.pkt_type == USB_PKT_BAT
                            and pkt.header.flags == USB_BAT_FLAG_END
                    ):
                        if stop_deadline is None:
                            fout.flush()
                            stop_deadline = time.monotonic() + args.stop_delay
                            print(
                                f"[INFO] BAT END nach Rotation {current_rotation}/{args.rounds} erkannt. "
                                f"Beende in {args.stop_delay:.1f} s."
                            )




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