#!/usr/bin/env python3
# -*- coding: utf-8 -*-


"""
Receive STM-ToF binary packets over USB CDC (serial),
show frames live in readable form, and save them to .bin files.

Supported STM USB packet types:
- USB_PKT_TOF_FRAME (0x01)
- USB_PKT_TOF_SYNC_START (0x02)

Each received USB frame packet contains:
- a small STM USB packet header
- one compact UsbTofFramePayload

The compact UsbTofFramePayload contains only:
- TIM5-based STM-ToF timestamp
- encoder-based actual angle
- triggered angle in 0.01 degree units
- resolution
- distance map

Saved .bin file format:
Each stored record is written as:

    [raspi_timestamp_ns + record_type + payload_len] + [payload]

This means:
- a RasPi timestamp is added for every received record
- the record type identifies whether the payload is a ToF frame or a ToF sync-start packet
- the payload is stored exactly as received or reconstructed for the corresponding record type

Capture record header:
    uint64_t raspi_timestamp_ns
    uint8_t  record_type
    uint16_t payload_len

USB packet header (little endian):
    uint16_t magic = 0xA55A
    uint8_t  type
    uint8_t  flags
    uint16_t len
    uint16_t seq

Stored payload types:
- REC_TYPE_TOF_FRAME:
    compact UsbTofFramePayload
- REC_TYPE_TOF_SYNC_START:
    uint32_t t0_us

This script:
- reads STM USB packets from the serial port
- validates the USB packet header
- extracts compact UsbTofFramePayload packets
- extracts ToF sync-start packets
- adds a RasPi timestamp to each stored record
- writes one .bin file per detected round
- optionally prints live frame output
"""

import argparse
import struct
import sys
import time
from pathlib import Path

import serial
OUTPUT_DIR = Path("/home/ismai/Desktop/Tests/sync_tests/tof/bin")

# =========================
# STM-TOF payload
# =========================


'''
Header
<I      uint32_t t_int_us
f       float angle_encoder_deg
H       uint16_t angle_x100
B       uint8_t res_w
B       uint8_t res_h
64h     int16_t distance_mm[64]
'''
TOF_FRAME_FMT = "<IfHBB64h"
TOF_FRAME_STRUCT = struct.Struct(TOF_FRAME_FMT)
FRAME_SIZE = TOF_FRAME_STRUCT.size  # 140 Byte



# =========================
# USB packet header
# =========================
USB_PROTO_MAGIC = 0xA55A
USB_PKT_TOF_FRAME = 0x01
USB_PKT_TOF_SYNC_START = 0x02
USB_PKT_TOF_END_DIAG = 0x03

USB_HDR_FMT = "<HBBHH"
USB_HDR_STRUCT = struct.Struct(USB_HDR_FMT)
USB_HDR_SIZE = USB_HDR_STRUCT.size



SYNC_START_STRUCT = struct.Struct("<I")
SYNC_START_SIZE = SYNC_START_STRUCT.size


# UsbTofEndDiagPayload:
# uint32_t t_end_us
# uint32_t scan_idx
# uint64_t acc_counts_abs
# uint32_t next_counts
# uint8_t retry_condition
# uint8_t retry_success
# uint8_t retry_timeout
# uint8_t reserved
END_DIAG_STRUCT = struct.Struct("<IIQIBBBB")
END_DIAG_SIZE = END_DIAG_STRUCT.size



# Neues .bin-Record-Format:
# Q = RasPi-Zeitstempel in Nanosekunden
# B = Record-Typ
# H = Payload-Laenge in Bytes
CAPTURE_REC_STRUCT = struct.Struct("<QBH")

REC_TYPE_TOF_FRAME = 1
REC_TYPE_TOF_SYNC_START = 2

def plausible_tof_frame_payload_from_buffer(buf: bytearray):
    if len(buf) < FRAME_SIZE:
        return None

    unpacked = TOF_FRAME_STRUCT.unpack_from(buf, 0)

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


def plausible_usb_header_from_buffer(buf: bytearray):
    if len(buf) < USB_HDR_SIZE:
        return None

    magic, pkt_type, flags, payload_len, seq = USB_HDR_STRUCT.unpack_from(buf, 0)

    if magic != USB_PROTO_MAGIC:
        return None

    if pkt_type == USB_PKT_TOF_FRAME:
        if payload_len != FRAME_SIZE:
            return None

    elif pkt_type == USB_PKT_TOF_SYNC_START:
        if payload_len != SYNC_START_SIZE:
            return None
    elif pkt_type == USB_PKT_TOF_END_DIAG:
        if payload_len != END_DIAG_SIZE:
            return None
    else:
        return None


    return magic, pkt_type, flags, payload_len, seq



def usb_packet_to_tof_frame_payload(packet_bytes: bytes) -> bytes:
    if len(packet_bytes) < USB_HDR_SIZE:
        raise ValueError("USB-Paket zu kurz")

    magic, pkt_type, flags, payload_len, seq = USB_HDR_STRUCT.unpack_from(packet_bytes, 0)

    if magic != USB_PROTO_MAGIC:
        raise ValueError(f"Ungueltige Magic: 0x{magic:04X}")
    if pkt_type != USB_PKT_TOF_FRAME:
        raise ValueError(f"Ungueltiger Packet-Typ: 0x{pkt_type:02X}")
    if payload_len != FRAME_SIZE:
        raise ValueError(f"Ungueltige Payload-Laenge: {payload_len}, erwartet {FRAME_SIZE}")

    end = USB_HDR_SIZE + payload_len
    if len(packet_bytes) < end:
        raise ValueError("USB-Paket unvollstaendig")

    frame_bytes = packet_bytes[USB_HDR_SIZE:end]

    if plausible_tof_frame_payload_from_buffer(bytearray(frame_bytes)) is None:
        raise ValueError("USB-Nutzlast enthaelt kein plausibles UsbTofFramePayload")

    return frame_bytes


def usb_packet_to_sync_start(packet_bytes: bytes) -> dict:
    if len(packet_bytes) < USB_HDR_SIZE:
        raise ValueError("USB-Paket zu kurz")

    magic, pkt_type, flags, payload_len, seq = USB_HDR_STRUCT.unpack_from(packet_bytes, 0)

    if magic != USB_PROTO_MAGIC:
        raise ValueError(f"Ungueltige Magic: 0x{magic:04X}")
    if pkt_type != USB_PKT_TOF_SYNC_START:
        raise ValueError(f"Ungueltiger Sync-Start Packet-Typ: 0x{pkt_type:02X}")
    if payload_len != SYNC_START_SIZE:
        raise ValueError(f"Ungueltige Sync-Start Payload-Laenge: {payload_len}")

    start = USB_HDR_SIZE
    end = start + payload_len
    if len(packet_bytes) < end:
        raise ValueError("Sync-Start Paket unvollstaendig")

    t0_us, = SYNC_START_STRUCT.unpack_from(packet_bytes, start)

    return {
        "t0_us": t0_us,
        "seq": seq,
        "flags": flags,
    }


def usb_packet_to_end_diag(packet_bytes: bytes) -> dict:
    if len(packet_bytes) < USB_HDR_SIZE:
        raise ValueError("USB-Paket zu kurz")

    magic, pkt_type, flags, payload_len, seq = USB_HDR_STRUCT.unpack_from(packet_bytes, 0)

    if magic != USB_PROTO_MAGIC:
        raise ValueError(f"Ungueltige Magic: 0x{magic:04X}")
    if pkt_type != USB_PKT_TOF_END_DIAG:
        raise ValueError(f"Ungueltiger End-Diag Packet-Typ: 0x{pkt_type:02X}")
    if payload_len != END_DIAG_SIZE:
        raise ValueError(f"Ungueltige End-Diag Payload-Laenge: {payload_len}")

    start = USB_HDR_SIZE
    end = start + payload_len
    if len(packet_bytes) < end:
        raise ValueError("End-Diag Paket unvollstaendig")

    (
        t_end_us,
        scan_idx,
        acc_counts_abs,
        next_counts,
        retry_condition,
        retry_success,
        retry_timeout,
        reserved,
    ) = END_DIAG_STRUCT.unpack_from(packet_bytes, start)

    return {
        "t_end_us": t_end_us,
        "scan_idx": scan_idx,
        "acc_counts_abs": acc_counts_abs,
        "next_counts": next_counts,
        "retry_condition": retry_condition,
        "retry_success": retry_success,
        "retry_timeout": retry_timeout,
        "seq": seq,
        "flags": flags,
    }


def parse_frame_min(frame_bytes: bytes) -> dict:
    if len(frame_bytes) != FRAME_SIZE:
        raise ValueError(f"Ungueltige Frame-Laenge: {len(frame_bytes)}")
    unpacked = TOF_FRAME_STRUCT.unpack_from(frame_bytes, 0)

    t_int_us = unpacked[0]
    angle_encoder_deg = unpacked[1]
    angle_x100 = unpacked[2]
    rw = unpacked[3]
    rh = unpacked[4]
    distance_mm = unpacked[5:]

    count = rw * rh

    return {
        "t_int_us": t_int_us,
        "angle_x100": angle_x100,
        "angle_encoder_deg": angle_encoder_deg,
        "res": (rw, rh),
        "distance_mm": distance_mm[:count],
    }


def fmt_grid(values, rw, rh, width=5):
    lines = []
    for r in range(rh):
        row = values[r * rw:(r + 1) * rw]
        lines.append(" ".join(f"{v:{width}d}" for v in row))
    return "\n".join(lines)


def print_frame_live(f: dict, fps: float | None, frame_no: int):
    rw, rh = f["res"]
    angle = f["angle_x100"] / 100.0

    print(
        f"UsbTofFramePayload | frame/angle={frame_no}/{angle:0.2f}°\n"
        f"t={f['t_int_us']} us "
        f"angle_encoder={f['angle_encoder_deg']:0.6f}° "
        f"res={rw}x{rh}"
    )

    if fps is not None:
        print(f"FPS (host calc): {fps:0.2f}")

    d = [x for x in f["distance_mm"] if x > 0]
    if d:
        d_min = min(d)
        d_max = max(d)
        d_avg = sum(d) // len(d)
        print(f"distance stats: min={d_min} avg={d_avg} max={d_max} (mm)")
    else:
        print("distance stats: n/a")

    print("\ndistance_mm:")
    print(fmt_grid(f["distance_mm"], rw, rh, width=5))

    print("\n\n\n", end="")
    sys.stdout.flush()


def read_stream(
        ser: serial.Serial,
        total_rounds: int,
        live_every: int = 10,
        idle_timeout_s: float = 3.5,
        flush_every: int = 200,
        quiet: bool = False,
):
    buf = bytearray()
    last_frame_t = time.monotonic()
    fps = None
    frame_no = 0

    log_f = None
    diag_f = None
    frames_in_log = 0
    round_no = 0
    round_digits = max(2, len(str(total_rounds)))

    def open_new_log():
        nonlocal log_f, diag_f, frames_in_log, round_no, frame_no

        if round_no >= total_rounds:
            if not quiet:
                print(
                    f"[FERTIG] Angegebene Rundenzahl erreicht: {round_no}/{total_rounds}",
                    file=sys.stderr,
                )
            return False

        round_no += 1
        frame_no = 0

        ts = time.strftime("%Y_%m_%d__%H_%M")
        filename = OUTPUT_DIR / Path(
            f"scan_{ts}_round_{round_no:0{round_digits}d}_of_{total_rounds}.bin"
        )

        log_f = open(filename, "wb", buffering=1024 * 1024)
        diag_filename = filename.with_suffix(".diag.csv")
        diag_f = open(diag_filename, "w", buffering=1)
        diag_f.write(
            "raspi_timestamp_ns,t_end_us,seq,scan_idx,acc_counts_abs,next_counts,"
            "retry_condition,retry_success,retry_timeout\n"
        )
        frames_in_log = 0

        print(f"[RUNDE] {round_no}/{total_rounds}", file=sys.stderr)

        return True







    def close_log():
        nonlocal log_f, diag_f

        if log_f is not None:
            log_f.flush()
            log_f.close()
            log_f = None

        if diag_f is not None:
            diag_f.flush()
            diag_f.close()
            diag_f = None

        if not quiet:
            print("[LOG] Messpause – Datei geschlossen.", file=sys.stderr)


    while True:
        now_loop = time.monotonic()
        if log_f is not None and (now_loop - last_frame_t) > idle_timeout_s:
            close_log()
            frame_no = 0

            if round_no >= total_rounds:
                if not quiet:
                    print(
                        f"[FERTIG] Letzte Runde abgeschlossen. Script wird beendet.",
                        file=sys.stderr,
                    )
                return

        n = ser.in_waiting
        if n <= 0:
            chunk = ser.read(USB_HDR_SIZE + FRAME_SIZE)
        else:
            chunk = ser.read(max(n, USB_HDR_SIZE + FRAME_SIZE))

        if not chunk:
            time.sleep(0.001)
            continue

        buf.extend(chunk)

        while True:
            if len(buf) < USB_HDR_SIZE:
                break

            meta = plausible_usb_header_from_buffer(buf)
            if meta is None:
                del buf[0]
                continue

            _, pkt_type, _, payload_len, _ = meta
            packet_size = USB_HDR_SIZE + payload_len

            if len(buf) < packet_size:
                break

            packet_bytes = bytes(buf[:packet_size])
            del buf[:packet_size]


            # =========================
            # TOF SYNC START speichern
            # =========================
            if pkt_type == USB_PKT_TOF_SYNC_START:
                try:
                    sync_info = usb_packet_to_sync_start(packet_bytes)
                except ValueError as e:
                    if not quiet:
                        print(f"[WARN] Sync-Start-Paket verworfen: {e}", file=sys.stderr)
                    continue

                if log_f is None:
                    if not open_new_log():
                        return
                assert log_f is not None

                ts_ns = time.time_ns()
                sync_payload = SYNC_START_STRUCT.pack(sync_info["t0_us"])

                rec = CAPTURE_REC_STRUCT.pack(
                    ts_ns,
                    REC_TYPE_TOF_SYNC_START,
                    len(sync_payload),
                )

                log_f.write(rec)
                log_f.write(sync_payload)
                log_f.flush()

                last_frame_t = time.monotonic()

                if not quiet:
                    print(
                        f"[TOF] SYNC_START t0_us={sync_info['t0_us']} "
                        f"seq={sync_info['seq']}",
                        file=sys.stderr,
                    )

                continue



            # =========================
            # TOF END-DIAG separat speichern
            # =========================
            if pkt_type == USB_PKT_TOF_END_DIAG:
                try:
                    diag = usb_packet_to_end_diag(packet_bytes)
                except ValueError as e:
                    if not quiet:
                        print(f"[WARN] End-Diag-Paket verworfen: {e}", file=sys.stderr)
                    continue

                if log_f is None:
                    if not open_new_log():
                        return

                assert diag_f is not None

                ts_ns = time.time_ns()

                diag_f.write(
                    f"{ts_ns},"
                    f"{diag['t_end_us']},"
                    f"{diag['seq']},"
                    f"{diag['scan_idx']},"
                    f"{diag['acc_counts_abs']},"
                    f"{diag['next_counts']},"
                    f"{diag['retry_condition']},"
                    f"{diag['retry_success']},"
                    f"{diag['retry_timeout']}\n"
                )
                diag_f.flush()

                last_frame_t = time.monotonic()

                if not quiet:
                    print(
                        "[TOF] END_DIAG "
                        f"scan_idx={diag['scan_idx']} "
                        f"acc={diag['acc_counts_abs']} "
                        f"next={diag['next_counts']} "
                        f"cond={diag['retry_condition']} "
                        f"success={diag['retry_success']} "
                        f"timeout={diag['retry_timeout']} "
                        f"seq={diag['seq']}",
                        file=sys.stderr,
                    )

                continue





            # =========================
            # TOF FRAME speichern
            # =========================
            if pkt_type == USB_PKT_TOF_FRAME:
                try:
                    frame_bytes = usb_packet_to_tof_frame_payload(packet_bytes)
                except ValueError as e:
                    if not quiet:
                        print(f"[WARN] Frame-Paket verworfen: {e}", file=sys.stderr)
                    continue

                if log_f is None:
                    if not open_new_log():
                        return
                assert log_f is not None



                ts_ns = time.time_ns()
                rec = CAPTURE_REC_STRUCT.pack(
                    ts_ns,
                    REC_TYPE_TOF_FRAME,
                    len(frame_bytes),
                )

                log_f.write(rec)
                log_f.write(frame_bytes)


            frames_in_log += 1
            if (frames_in_log % flush_every) == 0:
                log_f.flush()

            now = time.monotonic()
            dt = now - last_frame_t
            if dt > 0:
                fps = 1.0 / dt
            last_frame_t = now
            frame_no += 1

            if (not quiet) and live_every > 0 and ((frame_no % live_every) == 0):
                f_parsed = parse_frame_min(frame_bytes)
                print_frame_live(f_parsed, fps, frame_no)


def main():
    ap = argparse.ArgumentParser(
        description="Live-Ansicht + Logging: kompakte ToF-Nutzlast mit Distanzmatrix."
    )
    ap.add_argument("-p", "--port", default="/dev/ttyACM0", help="Serieller Port")
    ap.add_argument("-b", "--baud", type=int, default=115200, help="Baudrate")
    ap.add_argument("-t", "--timeout", type=float, default=0.02, help="Read-Timeout in s")
    ap.add_argument("-r", "--rounds", type=int, required=True,
                    help="Geplante Anzahl der Runden, z.B. 5 oder 10")
    ap.add_argument("--live-every", type=int, default=1, help="Nur jedes N-te Frame live anzeigen (0=aus)")
    ap.add_argument("--idle-timeout", type=float, default=3.5, help="Sekunden bis Log-Datei bei Pause geschlossen wird")
    ap.add_argument("--flush-every", type=int, default=200, help="Datei alle N Frames flushen")
    ap.add_argument("-q", "--quiet", action="store_true",
                    help="Keine Frame-/Statusausgabe, nur Rundennummern anzeigen")
    args = ap.parse_args()

    try:
        with serial.Serial(args.port, args.baud, timeout=args.timeout) as ser:
            ser.reset_input_buffer()
            if not args.quiet:
                print(
                    f"Opened {args.port} @ {args.baud} baud. "
                    f"Warte auf USB-Pakete ({USB_HDR_SIZE}+{FRAME_SIZE} Bytes)..."
                )
            time.sleep(0.2)
            read_stream(
                ser,
                total_rounds=args.rounds,
                live_every=args.live_every,
                idle_timeout_s=args.idle_timeout,
                flush_every=args.flush_every,
                quiet=args.quiet,
            )
    except KeyboardInterrupt:
        print("Abbruch.")
    except serial.SerialException as e:
        print(f"SerialError: {e}", file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()
