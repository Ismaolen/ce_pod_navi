#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import argparse
import struct
import sys
import time
from pathlib import Path

import serial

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

# =========================
# USB packet header (neu in 1.1)
# =========================
USB_PROTO_MAGIC = 0xA55A
USB_PKT_TOF_FRAME = 0x01

USB_HDR_FMT = "<HBBHH"
USB_HDR_STRUCT = struct.Struct(USB_HDR_FMT)
USB_HDR_SIZE = USB_HDR_STRUCT.size


def remap_angle_x100_for_one_based(angle_x100: float) -> float:
    return angle_x100 + 100.0


def plausible_legacy_header_from_buffer(buf: bytearray):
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


def plausible_usb_header_from_buffer(buf: bytearray):
    if len(buf) < USB_HDR_SIZE:
        return None

    magic, pkt_type, flags, payload_len, seq = USB_HDR_STRUCT.unpack_from(buf, 0)

    if magic != USB_PROTO_MAGIC:
        return None
    if pkt_type != USB_PKT_TOF_FRAME:
        return None
    if payload_len != FRAME_SIZE:
        return None

    return magic, pkt_type, flags, payload_len, seq


def usb_packet_to_legacy_frame(packet_bytes: bytes) -> bytes:
    if len(packet_bytes) < USB_HDR_SIZE:
        raise ValueError("USB-Paket zu kurz")

    magic, pkt_type, flags, payload_len, seq = USB_HDR_STRUCT.unpack_from(packet_bytes, 0)

    if magic != USB_PROTO_MAGIC:
        raise ValueError(f"Ungueltige Magic: 0x{magic:04X}")
    if pkt_type != USB_PKT_TOF_FRAME:
        raise ValueError(f"Ungueltiger Packet-Typ: 0x{pkt_type:02X}")
    if payload_len != FRAME_SIZE:
        raise ValueError(f"Ungueltige Payload-Laenge: {payload_len}")

    end = USB_HDR_SIZE + payload_len
    if len(packet_bytes) < end:
        raise ValueError("USB-Paket unvollstaendig")

    frame_bytes = packet_bytes[USB_HDR_SIZE:end]

    # Sicherheitscheck: Inhalt soll weiterhin ein plausibles sensor_min_frame_t sein.
    if plausible_legacy_header_from_buffer(bytearray(frame_bytes)) is None:
        raise ValueError("USB-Nutzlast enthaelt kein plausibles sensor_min_frame_t")

    return frame_bytes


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


def patch_frame_angle_for_log(frame_bytes: bytes) -> bytes:
    t_int_us, angle_x100, rw, rh, mask = HDR_STRUCT.unpack_from(frame_bytes, 0)
    angle_x100 = remap_angle_x100_for_one_based(angle_x100)

    patched = bytearray(frame_bytes)
    patched[:HDR_SIZE] = HDR_STRUCT.pack(t_int_us, angle_x100, rw, rh, mask)
    return bytes(patched)


def fmt_grid(values, rw, rh, width=5):
    lines = []
    for r in range(rh):
        row = values[r * rw:(r + 1) * rw]
        lines.append(" ".join(f"{v:{width}d}" for v in row))
    return "\n".join(lines)


def print_frame_live(f: dict, fps: float | None, frame_no: int):
    rw, rh = f["res"]
    angle = remap_angle_x100_for_one_based(f["angle_x100"]) / 100.0

    print(
        f"sensor_min_frame_t | frame/angle={frame_no}/{angle:0.2f}°\n"
        f"t={f['t_int_us']} us res={rw}x{rh} mask=0x{f['mask']:08X}"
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
    frames_in_log = 0
    round_no = 0
    round_digits = max(2, len(str(total_rounds)))

    def open_new_log():
        nonlocal log_f, frames_in_log, round_no

        round_no += 1
        ts = time.strftime("%Y_%m_%d__%H_%M")
        filename = Path(
            f"scan_{ts}_round_{round_no:0{round_digits}d}_of_{total_rounds}.bin"
        )

        log_f = open(filename, "wb", buffering=1024 * 1024)
        frames_in_log = 0

        print(f"[RUNDE] {round_no}/{total_rounds}", file=sys.stderr)

        if (not quiet) and round_no > total_rounds:
            print(
                f"[WARN] Mehr Runden erkannt als angegeben: "
                f"{round_no} > {total_rounds}",
                file=sys.stderr,
            )

    def close_log():
        nonlocal log_f
        if log_f is not None:
            log_f.flush()
            log_f.close()
            if not quiet:
                print("[LOG] Messpause – Datei geschlossen.", file=sys.stderr)
            log_f = None

    while True:
        now_loop = time.monotonic()
        if log_f is not None and frames_in_log > 0 and (now_loop - last_frame_t) > idle_timeout_s:
            close_log()
            frame_no = 0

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

            _, _, _, payload_len, _ = meta
            packet_size = USB_HDR_SIZE + payload_len

            if len(buf) < packet_size:
                break

            packet_bytes = bytes(buf[:packet_size])
            del buf[:packet_size]

            try:
                frame_bytes = usb_packet_to_legacy_frame(packet_bytes)
            except ValueError as e:
                if not quiet:
                    print(f"[WARN] Paket verworfen: {e}", file=sys.stderr)
                continue

            if log_f is None:
                open_new_log()

            patched_frame_bytes = patch_frame_angle_for_log(frame_bytes)
            log_f.write(patched_frame_bytes)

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
        description="Live-Ansicht + Logging fuer Hypothese 1.1: USB-Header neu, sensor_min_frame_t-Nutzlast unveraendert."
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
