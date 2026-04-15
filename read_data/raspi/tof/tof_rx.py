#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import argparse
import struct
import sys
import time
from pathlib import Path

import serial





USB_PROTO_MAGIC = 0xA55A
USB_PKT_TOF_FRAME = 0x01

# Neues STM-USB-Paket:
# UsbPktHdr + UsbTofFramePayload
USB_HDR_FMT = "<HBBHH"
USB_HDR_STRUCT = struct.Struct(USB_HDR_FMT)
USB_HDR_SIZE = USB_HDR_STRUCT.size

USB_TOF_PAYLOAD_FMT = "<IHBB64h"
USB_TOF_PAYLOAD_STRUCT = struct.Struct(USB_TOF_PAYLOAD_FMT)
USB_TOF_PAYLOAD_SIZE = USB_TOF_PAYLOAD_STRUCT.size

# Feste Paketgröße für den STM-TOF-Frame:
USB_PACKET_SIZE = USB_HDR_SIZE + USB_TOF_PAYLOAD_SIZE

# Legacy-Format beibehalten für Log/Speicherung/Ausgabe
LEGACY_HDR_FMT = "<IxxxxdBBxxI"
LEGACY_HDR_STRUCT = struct.Struct(LEGACY_HDR_FMT)
LEGACY_HDR_SIZE = LEGACY_HDR_STRUCT.size

LEGACY_FULL_PAYLOAD_SIZE = 1152
LEGACY_FRAME_SIZE = LEGACY_HDR_SIZE + LEGACY_FULL_PAYLOAD_SIZE

DIST_FMT = "<64h"
DIST_STRUCT = struct.Struct(DIST_FMT)
DIST_OFFSET = LEGACY_HDR_SIZE

F_DISTANCE = 1 << 0




ROUND_MARKER_STRUCT = struct.Struct("<4sII")
ROUND_MARKER_MAGIC = b"RND0"


# Q = Raspi-Zeitstempel in Nanosekunden
# H = Länge des gespeicherten Legacy-Frames in Bytes
CAPTURE_REC_STRUCT = struct.Struct("<QH")

def remap_angle_x100_for_one_based(angle_x100: float) -> float:
    return angle_x100


def plausible_header_from_buffer(buf: bytearray):
    if len(buf) < USB_HDR_SIZE:
        return None

    magic, pkt_type, flags, payload_len, seq = USB_HDR_STRUCT.unpack_from(buf, 0)

    if magic != USB_PROTO_MAGIC:
        return None
    if pkt_type != USB_PKT_TOF_FRAME:
        return None
    if payload_len != USB_TOF_PAYLOAD_SIZE:
        return None

    return magic, pkt_type, flags, payload_len, seq



def usb_packet_to_legacy_frame(packet_bytes: bytes) -> bytes:
    magic, pkt_type, flags, payload_len, seq = USB_HDR_STRUCT.unpack_from(packet_bytes, 0)

    if magic != USB_PROTO_MAGIC:
        raise ValueError(f"Ungueltige Magic: 0x{magic:04X}")
    if pkt_type != USB_PKT_TOF_FRAME:
        raise ValueError(f"Ungueltiger Packet-Typ: 0x{pkt_type:02X}")
    if payload_len != USB_TOF_PAYLOAD_SIZE:
        raise ValueError(f"Ungueltige Payload-Laenge: {payload_len}")
    payload = packet_bytes[USB_HDR_SIZE:USB_HDR_SIZE + payload_len]
    unpacked = USB_TOF_PAYLOAD_STRUCT.unpack(payload)
    t_int_us = unpacked[0]
    angle_x100 = unpacked[1]
    rw = unpacked[2]
    rh = unpacked[3]
    distance_mm = unpacked[4:]

    legacy = bytearray(LEGACY_FRAME_SIZE)

    legacy[:LEGACY_HDR_SIZE] = LEGACY_HDR_STRUCT.pack(
        t_int_us,
        float(angle_x100),
        rw,
        rh,
        F_DISTANCE,
    )

    legacy[DIST_OFFSET:DIST_OFFSET + DIST_STRUCT.size] = DIST_STRUCT.pack(*distance_mm)

    return bytes(legacy)



def parse_frame_min(frame_bytes: bytes) -> dict:
    t_int_us, angle_x100, rw, rh, mask = LEGACY_HDR_STRUCT.unpack_from(frame_bytes, 0)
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
    t_int_us, angle_x100, rw, rh, mask = LEGACY_HDR_STRUCT.unpack_from(frame_bytes, 0)
    angle_x100 = remap_angle_x100_for_one_based(angle_x100)

    patched = bytearray(frame_bytes)
    patched[:LEGACY_HDR_SIZE] = LEGACY_HDR_STRUCT.pack(t_int_us, angle_x100, rw, rh, mask)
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
    live_every: int = 1,
    flush_every: int = 200,
    round_gap_min_s: float = 3.0,
    round_gap_max_s: float = 8.0,
    finish_gap_s: float = 10.0,
    quiet: bool = False,
):
    buf = bytearray()
    fps = None
    frame_no = -1

    log_f = None
    frames_total = 0
    actual_rounds = 0

    ts = None
    tmp_path = None
    final_path = None

    last_frame_t = None
    finished = False

    def open_log_once():
        nonlocal log_f, ts, tmp_path
        if log_f is not None:
            return

        ts = time.strftime("%Y_%m_%d__%H_%M")
        tmp_path = Path(f"/home/ismai/repo/raspi/data/tof_{ts}__rounds_in_progress.bin")
        log_f = open(tmp_path, "wb", buffering=1024 * 1024)

        if not quiet:
            print(f"[LOG] Neue Datei: {tmp_path}", file=sys.stderr)

    def finalize_log():
        nonlocal log_f, final_path
        if log_f is not None:
            log_f.flush()
            log_f.close()
            log_f = None

        if tmp_path is not None:
            final_path = Path(f"/home/ismai/repo/raspi/data/tof_{ts}__{actual_rounds}_rounds.bin")
            tmp_path.rename(final_path)
            
            print(f"[LOG] Final gespeichert: {final_path}", file=sys.stderr)

    try:
        while not finished:
            now_loop = time.monotonic()

            # Wenn länger als 10 s gar kein Frame kam -> fertig
            if last_frame_t is not None:
                idle = now_loop - last_frame_t
                if idle > finish_gap_s:
                    print("[LOG] Pause > 10 s -> Ende der Messung", file=sys.stderr)
                    finished = True
                    break





            n = ser.in_waiting
            if n <= 0:
                chunk = ser.read(USB_PACKET_SIZE)  # Blockieren bis neues Paket oder Timeout
            else:
                chunk = ser.read(max(n, USB_PACKET_SIZE))  # Alle verfügbaren Daten lesen (kann mehrere Pakete enthalten)





            if not chunk:
                time.sleep(0.001)
                continue

            buf.extend(chunk)

            while True:
                if len(buf) < USB_HDR_SIZE:
                    break

                meta = plausible_header_from_buffer(buf)
                if meta is None:
                    del buf[0]
                    continue

                _, _, _, payload_len, _ = meta
                packet_size = USB_HDR_SIZE + payload_len

                if len(buf) < packet_size:
                    break

                packet_bytes = bytes(buf[:packet_size])
                del buf[:packet_size]

                frame_bytes = usb_packet_to_legacy_frame(packet_bytes)



                now_frame = time.monotonic()

                # Runde erkennen
                if last_frame_t is None:
                    actual_rounds = 1
                    frame_no = -1
                    print(f"[LOG] Runde erkannt: {actual_rounds}", file=sys.stderr)

                    if log_f is None:
                        open_log_once()

                    round_marker = ROUND_MARKER_STRUCT.pack(
                        ROUND_MARKER_MAGIC,
                        actual_rounds,
                        int(time.time() * 1000) & 0xFFFFFFFF
                    )
                    log_f.write(round_marker)

                else:
                    gap = now_frame - last_frame_t

                    if round_gap_min_s < gap < round_gap_max_s:
                        actual_rounds += 1
                        frame_no = -1
                        print(f"[LOG] Runde erkannt: {actual_rounds}", file=sys.stderr)

                        if log_f is None:
                            open_log_once()

                        round_marker = ROUND_MARKER_STRUCT.pack(
                            ROUND_MARKER_MAGIC,
                            actual_rounds,
                            int(time.time() * 1000) & 0xFFFFFFFF
                        )
                        log_f.write(round_marker)

                    elif gap > finish_gap_s:
                        print("[LOG] Pause > 10 s zwischen zwei Frames -> Ende", file=sys.stderr)
                        finished = True
                        break

                if log_f is None:
                    open_log_once()

                patched_frame_bytes = patch_frame_angle_for_log(frame_bytes)

                ts_ns = time.time_ns()
                rec = CAPTURE_REC_STRUCT.pack(ts_ns, len(patched_frame_bytes))

                log_f.write(rec)
                log_f.write(patched_frame_bytes)





                frames_total += 1
                frame_no += 1

                if (frames_total % flush_every) == 0:
                    log_f.flush()

                if last_frame_t is not None:
                    dt = now_frame - last_frame_t
                    if dt > 0:
                        fps = 1.0 / dt

                last_frame_t = now_frame

                if (not quiet) and live_every > 0 and ((frame_no % live_every) == 0):
                    f_parsed = parse_frame_min(frame_bytes)
                    print_frame_live(f_parsed, fps, frame_no)

    finally:
        finalize_log()


def main():
    ap = argparse.ArgumentParser(
        description="Live-Ansicht + Logging für den aktuellen sensor_min_frame_t-Stream."
    )
    ap.add_argument("-p", "--port", default="/dev/ttyACM0", help="Serieller Port")
    ap.add_argument("-b", "--baud", type=int, default=115200, help="Baudrate")
    ap.add_argument("-t", "--timeout", type=float, default=0.02, help="Read-Timeout in s")
    ap.add_argument("--live-every", type=int, default=1, help="Nur jedes N-te Frame live anzeigen (0=aus)")
    ap.add_argument("--flush-every", type=int, default=200, help="Datei alle N Frames flushen")

    ap.add_argument("--round-gap-min", type=float, default=3.0,
                     help="Pause > diesem Wert startet neue Runde (Default: 3.0)")
    ap.add_argument("--round-gap-max", type=float, default=8.0,
                     help="Pause < diesem Wert zählt noch als neue Runde (Default: 8.0)")
    ap.add_argument("--finish-gap", type=float, default=10.0,
                     help="Pause > diesem Wert beendet die Messung (Default: 10.0)")

    ap.add_argument("-q", "--quiet", action="store_true",
                     help="Keine Frame-Ausgabe, nur .bin speichern")
    args = ap.parse_args()
    if not (0.0 <= args.round_gap_min < args.round_gap_max < args.finish_gap):
        ap.error("Es muss gelten: 0 <= round-gap-min < round-gap-max < finish-gap")

    try:
        with serial.Serial(args.port, args.baud, timeout=args.timeout) as ser:
            ser.reset_input_buffer()
            print(
                f"Opened {args.port} @ {args.baud} baud. "
                f"Warte auf Frames ({USB_PACKET_SIZE} Bytes pro Frame)..."
            )
            time.sleep(0.2)
            read_stream(
                ser,
                live_every=args.live_every,
                flush_every=args.flush_every,
                round_gap_min_s=args.round_gap_min,
                round_gap_max_s=args.round_gap_max,
                finish_gap_s=args.finish_gap,
                quiet=args.quiet,
            )
    except KeyboardInterrupt:
        print("Abbruch.")
    except serial.SerialException as e:
        print(f"SerialError: {e}", file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()
