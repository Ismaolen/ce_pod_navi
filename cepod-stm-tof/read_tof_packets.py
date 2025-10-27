#!/usr/bin/env python3
import argparse, sys, struct, time
from collections import deque

try:
    import serial
except ImportError:
    print("Bitte 'pyserial' installieren:  pip install pyserial", file=sys.stderr)
    sys.exit(1)

# ---------- Protokollparameter (aus sensor_min.h) ----------
FRAME_PAYLOAD_LEN = 716  # sizeof(sensor_min_frame_t) (Header 12 + Arrays 704) :contentReference[oaicite:1]{index=1}
FRAME_TOTAL_LEN   = FRAME_PAYLOAD_LEN + 2  # + CRC16 (LE angehängt)

_HDR_FMT   = "<I H B B I"  # t_int_us, angle_x100(u16), res_w(u8), res_h(u8), fields_mask(u32)
_HDR_SIZE  = struct.calcsize(_HDR_FMT)  # 12
# Offsets/Größen der Arrays im Payload (Little Endian)
_OFF = _HDR_SIZE
_SZ_U16x64 = 2 * 64
_SZ_U8x64  = 1 * 64

# Reihenfolge laut sensor_min.h :contentReference[oaicite:2]{index=2}
DIST_OFS = _OFF;                          _OFF += _SZ_U16x64
STAT_OFS = _OFF;                          _OFF += _SZ_U8x64
SIGMA_OFS = _OFF;                         _OFF += _SZ_U16x64
SIGSPAD_OFS = _OFF;                       _OFF += _SZ_U16x64
AMBSPAD_OFS = _OFF;                       _OFF += _SZ_U16x64
NBSPADS_OFS = _OFF;                       _OFF += _SZ_U8x64
REFLECT_OFS = _OFF;                       _OFF += _SZ_U8x64
assert _OFF == FRAME_PAYLOAD_LEN, f"Layout-Mismatch: {_OFF=} != {FRAME_PAYLOAD_LEN}"

# ---------- CRC16/CCITT-FALSE (poly=0x1021, init=0xFFFF, no reflect, xorout=0) ----------
def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= (b << 8)
        for _ in range(8):
            if (crc & 0x8000) != 0:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc  # 16-bit

# ---------- Serial Helpers ----------
def open_serial(port: str, baud: int, timeout: float):
    # Viele USB-CDC Stacks senden erst, wenn DTR=1. Setze DTR/RTS explizit.
    ser = serial.Serial(
        port=port,
        baudrate=baud,
        bytesize=serial.EIGHTBITS,
        parity=serial.PARITY_NONE,
        stopbits=serial.STOPBITS_ONE,
        timeout=timeout,
        xonxoff=False,
        rtscts=False,
        dsrdtr=False,
        exclusive=True if hasattr(serial.Serial, "exclusive") else False,
    )
    try:
        ser.reset_input_buffer()
        ser.reset_output_buffer()
        # DTR/RTS setzen (einige Stacks brauchen das)
        ser.dtr = True
        ser.rts = True
    except Exception:
        pass
    return ser

def find_frames(ser, max_frames=None, dump_raw=None):
    """
    Stream-Parser mit Re-Sync: schiebt Byte für Byte, bis CRC passt.
    Gibt gültige Payloads (716 B) zurück.
    """
    out = []
    buf = bytearray()
    # Optionales Raw-Dumping
    rawf = open(dump_raw, "wb") if dump_raw else None
    try:
        while True:
            # Bytes nachladen
            chunk = ser.read(ser.in_waiting or 1)
            if not chunk:
                # Timeout – weiter versuchen
                continue
            buf += chunk
            if rawf:
                rawf.write(chunk)
                rawf.flush()

            # So lange wie eine volle Frame-Länge im Puffer ist, prüfen
            i = 0
            while len(buf) - i >= FRAME_TOTAL_LEN:
                window = buf[i:i+FRAME_TOTAL_LEN]
                payload = window[:FRAME_PAYLOAD_LEN]
                crc_le  = window[FRAME_PAYLOAD_LEN:FRAME_TOTAL_LEN]
                crc_rx  = crc_le[0] | (crc_le[1] << 8)
                crc_calc = crc16_ccitt_false(payload)
                if crc_calc == crc_rx:
                    # Gültiger Frame gefunden → Bytes bis Frame-Ende verwerfen
                    # und Payload liefern
                    del buf[:i+FRAME_TOTAL_LEN]
                    yield payload
                    if max_frames is not None:
                        max_frames -= 1
                        if max_frames <= 0:
                            return
                    i = 0  # nach Löschen immer ab 0
                else:
                    # Kein Treffer → 1 Byte weiterschieben
                    i += 1
            # Puffer klein halten (falls viel Müll ankommt)
            if len(buf) > 10 * FRAME_TOTAL_LEN:
                del buf[:-FRAME_TOTAL_LEN]
    finally:
        if rawf:
            rawf.close()

# ---------- Parsing/Printing ----------
def parse_frame(payload: bytes):
    (t_int_us, angle_x100, res_w, res_h, fields_mask) = struct.unpack_from(_HDR_FMT, payload, 0)
    count = int(res_w) * int(res_h)
    if count > 64:
        count = 64  # Safety

    # Felder lesen (immer komplett, zuschneiden beim Print)
    distance_mm     = list(struct.unpack_from("<64H", payload, DIST_OFS))
    target_status   = list(payload[STAT_OFS:STAT_OFS+64])  # u8
    range_sigma_mm  = list(struct.unpack_from("<64H", payload, SIGMA_OFS))
    signal_per_spad = list(struct.unpack_from("<64H", payload, SIGSPAD_OFS))
    ambient_per_spad= list(struct.unpack_from("<64H", payload, AMBSPAD_OFS))
    nb_spads_en     = list(payload[NBSPADS_OFS:NBSPADS_OFS+64])  # u8
    reflectance     = list(payload[REFLECT_OFS:REFLECT_OFS+64])  # u8

    return {
        "t_int_us": t_int_us,
        "angle_x100": angle_x100,  # uint16
        "res_w": res_w,
        "res_h": res_h,
        "count": count,
        "fields_mask": fields_mask,
        "distance_mm": distance_mm[:count],
        "target_status": target_status[:count],
        "range_sigma_mm": range_sigma_mm[:count],
        "signal_per_spad": signal_per_spad[:count],
        "ambient_per_spad": ambient_per_spad[:count],
        "nb_spads_enabled": nb_spads_en[:count],
        "reflectance": reflectance[:count],
    }

def print_frame(idx: int, f: dict, brief: bool):
    angle_deg = f["angle_x100"] / 100.0  # uint16→0..359.99°
    print(f"\nFrame {idx}:")
    print(f"  t_int_us     : {f['t_int_us']}")
    print(f"  angle_deg    : {angle_deg:.2f}")
    print(f"  resolution   : {f['res_w']} x {f['res_h']}  (count={f['count']})")
    print(f"  fields_mask  : 0x{f['fields_mask']:08X}")

    if brief:
        n = min(8, f["count"])
        print(f"  distance_mm  : {f['distance_mm'][:n]}{' ...' if f['count']>n else ''}")
        print(f"  target_status: {f['target_status'][:n]}{' ...' if f['count']>n else ''}")
    else:
        for key in ("distance_mm","target_status","range_sigma_mm",
                    "signal_per_spad","ambient_per_spad",
                    "nb_spads_enabled","reflectance"):
            arr = f[key]
            # in Zeilen mit res_w gruppieren (schönere Ausgabe)
            rw = max(1, int(f["res_w"]))
            rows = [arr[i:i+rw] for i in range(0, len(arr), rw)]
            print(f"  {key}:")
            for r in rows:
                print("    ", r)

# ---------- CLI ----------
def main():
    ap = argparse.ArgumentParser(description="Leser für STM32 ToF-Pakete (716B payload + 2B CRC16).")
    ap.add_argument("--port", required=True, help="z.B. /dev/ttyACM0 oder COM3")
    ap.add_argument("--baud", type=int, default=115200, help="CDC Baud (oft egal), Default 115200")
    ap.add_argument("--frames", type=int, default=0, help="Anzahl Frames, 0=unendlich")
    ap.add_argument("--timeout", type=float, default=0.5, help="Serieller Read-Timeout in s")
    ap.add_argument("--brief", action="store_true", help="Kurzinfo (nur wenige Werte zeigen)")
    ap.add_argument("--dump-raw", default=None, help="Optional: rohen Stream in Datei mitschreiben")
    args = ap.parse_args()

    print("CRC check: CRC-16/CCITT-FALSE (poly=0x1021, init=0xFFFF), LE appended")
    print(f"Opening {args.port} @ {args.baud} baud; expecting {FRAME_PAYLOAD_LEN}+2={FRAME_TOTAL_LEN} bytes per frame.\n")

    try:
        ser = open_serial(args.port, args.baud, args.timeout)
    except Exception as e:
        print(f"Serial open failed: {e}", file=sys.stderr)
        sys.exit(2)

    # Kurze Anlaufpause, dann Input flushen
    time.sleep(0.2)
    ser.reset_input_buffer()

    try:
        idx = 0
        for payload in find_frames(ser, max_frames=(None if args.frames==0 else args.frames), dump_raw=args.dump_raw):
            f = parse_frame(payload)
            # Sanity-Hinweise
            if f["res_w"] not in (4, 8) or f["res_h"] not in (4, 8):
                print(f"[Warn] Unplausible resolution {f['res_w']}x{f['res_h']} (erwarte 4x4 oder 8x8). "
                      f"Prüfe Payload-Layout & Headergröße!", file=sys.stderr)
            print_frame(idx, f, args.brief)
            idx += 1
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()

if __name__ == "__main__":
    main()
