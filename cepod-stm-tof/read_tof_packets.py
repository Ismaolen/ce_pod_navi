#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import argparse
import struct
import sys
import time
from statistics import mean
import serial

# ---- Frame-Layout (muss zu sensor_min_frame_t passen) ----
HDR_FMT = "<IxxxxdBBxxI"   # 24 Bytes: 4 (I) + 4 pad + 8 (d) + 1 + 1 + 2 pad + 4
#HDR_FMT = "<IdBBxxI"   # I=uint32 t_int_us, d=double angle, B,B, xx=2 bytes pad, I=mask
HDR_SIZE = struct.calcsize(HDR_FMT)         # 24
PAYLOAD_FMT  = "<" + "64h" + "64B" + "64H" + "64I" + "64I" + "64I" + "64B"
PAYLOAD_SIZE = 1152
FRAME_SIZE   = HDR_SIZE + PAYLOAD_SIZE      # 24 + 1152

# Masken-Bits wie im Header
F_DISTANCE         = 1 << 0
F_TARGET_STATUS    = 1 << 1
F_RANGE_SIGMA      = 1 << 2
F_SIGNAL_SPAD      = 1 << 3
F_AMBIENT_SPAD     = 1 << 4
F_NB_SPADS         = 1 << 5
F_REFLECTANCE      = 1 << 6
FIELDS_MASK_ALLOWED = (F_DISTANCE | F_TARGET_STATUS | F_RANGE_SIGMA |
                       F_SIGNAL_SPAD | F_AMBIENT_SPAD |
                       F_NB_SPADS | F_REFLECTANCE)


def plausible_header(hdr: bytes):
    (t_int_us, angle_x100, rw, rh, mask) = struct.unpack(HDR_FMT, hdr)
    if rw not in (4, 8) or rh not in (4, 8):
        return None
    if (mask & ~FIELDS_MASK_ALLOWED) != 0:
        return None
    if not (0 <= angle_x100 < 36000):
        return None
    return (t_int_us, angle_x100, rw, rh, mask)


def parse_frame(frame_bytes: bytes) -> dict:
    (t_int_us, angle_x100, rw, rh, mask) = struct.unpack_from(HDR_FMT, frame_bytes, 0)
    vals = struct.unpack_from(PAYLOAD_FMT, frame_bytes, HDR_SIZE)
    i = 0
    distance_mm        = list(vals[i:i+64]); i += 64   # int16
    target_status      = list(vals[i:i+64]); i += 64   # uint8
    range_sigma_mm     = list(vals[i:i+64]); i += 64   # uint16
    signal_per_spad    = list(vals[i:i+64]); i += 64   # uint32
    ambient_per_spad   = list(vals[i:i+64]); i += 64   # uint32
    nb_spads_enabled   = list(vals[i:i+64]); i += 64   # uint32
    reflectance        = list(vals[i:i+64]); i += 64   # uint8

    count = rw * rh
    return {
        "t_int_us": t_int_us,
        "angle_x100": angle_x100,
        "res": (rw, rh),
        "mask": mask,
        "distance_mm":        distance_mm[:count],
        "target_status":      target_status[:count],
        "range_sigma_mm":     range_sigma_mm[:count],
        "signal_per_spad":    signal_per_spad[:count],
        "ambient_per_spad":   ambient_per_spad[:count],
        "nb_spads_enabled":   nb_spads_enabled[:count],
        "reflectance":        reflectance[:count],
    }

# ---------- Rendering (ohne Scrollen, mit ANSI-Clear) ----------
CSI = "\x1b["

def clear_screen():
    sys.stdout.write(CSI + "2J" + CSI + "H")  # Clear & Cursor Home


def fmt_grid(values, rw, rh, width=4):
    lines = []
    for r in range(rh):
        row = values[r*rw:(r+1)*rw]
        lines.append(" ".join(f"{v:{width}d}" for v in row))
    return "\n".join(lines)


def print_frame_live(f: dict, fps: float | None):
    clear_screen()
    rw, rh = f["res"]
    angle = f["angle_x100"] / 100.0

    # Header
    print(f"sensor_min_frame_t  |  t={f['t_int_us']} µs  angle={angle:0.2f}°  res={rw}x{rh}  mask=0x{f['mask']:08X}")
    if fps is not None:
        print(f"FPS (host calc): {fps:0.2f}")

    # Distanz-Statistik
    d = [x for x in f["distance_mm"] if x > 0]
    if d:
        print(f"distance stats: min={min(d)}  avg={int(mean(d))}  max={max(d)}  (mm)")
    else:
        print("distance stats: n/a")

    # Felder drucken, die laut Maske aktiv sind – jeweils als 2D-Gitter
    sections = [
        ("distance_mm",        f["distance_mm"],        F_DISTANCE,      5),
        ("target_status",      f["target_status"],      F_TARGET_STATUS, 3),
        ("range_sigma_mm",     f["range_sigma_mm"],     F_RANGE_SIGMA,   5),
        ("signal_per_spad",    f["signal_per_spad"],    F_SIGNAL_SPAD,   5),
        ("ambient_per_spad",   f["ambient_per_spad"],   F_AMBIENT_SPAD,  5),
        ("nb_spads_enabled",   f["nb_spads_enabled"],   F_NB_SPADS,      3),
        ("reflectance",        f["reflectance"],        F_REFLECTANCE,   3),
    ]
    for name, arr, bit, w in sections:
        if f["mask"] & bit:
            print("\n" + name + ":")
            print(fmt_grid(arr, rw, rh, width=w))

    sys.stdout.flush()


def read_stream(ser: serial.Serial):
    buf = bytearray()
    last_frame_t = time.time()
    fps = None

    # --- Logging-Zustand (volle Frames binär) ---
    log_f = None
    frames_in_log = 0
    last_angle_x100 = None
    idle_timeout_s = 3.5  # wenn so lange kein Frame kommt → Datei schließen

    def open_new_log():
        nonlocal log_f, frames_in_log
        ts = time.strftime("%m%d_um_%H_und_%M_minuten")
        filename = f"scan_{ts}.bin"
        log_f = open(filename, "wb")
        frames_in_log = 0
        print(f"[LOG] Neue Datei: {filename}", file=sys.stderr)

    while True:
        # Messpause erkennen → Datei schließen
        now_loop = time.time()
        if log_f is not None and frames_in_log > 0 and (now_loop - last_frame_t) > idle_timeout_s:
            log_f.close()
            print("[LOG] Messpause – Datei geschlossen.", file=sys.stderr)
            log_f = None

        chunk = ser.read(4096)
        if not chunk:
            time.sleep(0.005)
            continue
        buf += chunk

        # Frames aus dem Puffer ziehen
        while True:
            if len(buf) < HDR_SIZE:
                break

            hdr = bytes(buf[:HDR_SIZE])
            meta = plausible_header(hdr)
            if meta is None:
                # ein Byte verwerfen, bis wir einen plausiblen Header finden
                del buf[0:1]
                continue

            if len(buf) < FRAME_SIZE:
                # auf restliche Bytes warten
                break

            # kompletten Frame abtrennen
            frame_bytes = bytes(buf[:FRAME_SIZE])
            del buf[:FRAME_SIZE]

            # Logging: Datei bei Bedarf öffnen oder rotieren
            f_parsed = parse_frame(frame_bytes)
            angle_x100 = f_parsed["angle_x100"]

            if log_f is None:
                open_new_log()
            else:
                # Neue Datei, wenn Winkel von <350° auf >=350° springt
                if last_angle_x100 is not None and last_angle_x100 < 35000 <= angle_x100:
                    log_f.close()
                    print("[LOG] 350° erreicht – neue Datei.", file=sys.stderr)
                    open_new_log()

            # Frame binär in die aktuelle Datei schreiben (alle Daten!)
            if log_f is not None:
                log_f.write(frame_bytes)
                # optional: nicht bei jedem Frame flushen, aber sicherheitshalber:
                log_f.flush()
                frames_in_log += 1

            last_angle_x100 = angle_x100

            # FPS & Live-Ansicht
            now = time.time()
            dt = now - last_frame_t
            if dt > 0:
                fps = 1.0 / dt
            last_frame_t = now

            print_frame_live(f_parsed, fps)


def main():
    ap = argparse.ArgumentParser(description="Live-Ansicht + Logging für sensor_min_frame_t.")
    ap.add_argument("-p", "--port", default="/dev/ttyACM0", help="Serieller Port (Default: /dev/ttyACM0)")
    ap.add_argument("-b", "--baud", type=int, default=115200, help="Baudrate (Default: 115200)")
    ap.add_argument("-t", "--timeout", type=float, default=0.05, help="Read-Timeout (s, Default 0.05)")
    args = ap.parse_args()

    try:
        with serial.Serial(args.port, args.baud, timeout=args.timeout) as ser:
            ser.reset_input_buffer()
            print(f"Opened {args.port} @ {args.baud} baud. Warte auf Frames ({FRAME_SIZE} Bytes pro Frame)...")
            time.sleep(0.2)
            read_stream(ser)
    except KeyboardInterrupt:
        clear_screen()
        print("Abbruch.")
    except serial.SerialException as e:
        print(f"SerialError: {e}", file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()
