/**
 * @file    sensor_min.c
 * @brief   STM32G474 ToF-Minimalmodul – State/Mask/Getter + ULD-Init/Fehler.
 *
 * Ableitungen:
 *  - vl53l5cx_api.h:
 *      * Default I²C-Adresse 0x52; Auflösungen 4x4/8x8; Modi CONTINUOUS/AUTONOMOUS.
 *      * Gültige FPS-Bereiche: 4x4 → 1..60 Hz, 8x8 → 1..15 Hz; ULD-API (init/start/stop/set/*).
 *  - platform.c:
 *      * I²C blocking über hi2c1 (Rd/Wr-Byte/-Multi); VL53L5CX_WaitMs→HAL_Delay.
 *      * Optionaler Sensor-Reset: VL53L5CX_Reset_Sensor(&platform).
 *  - .ioc:
 *      * I²C1 als Sensorbus; TIM6 (1 MHz) als Zeitbasis, keine EXTI-Nutzung in diesem Modul.
 */

#include "../../app/Inc/sensor_min.h"
#include <string.h>

#include "main.h"
#include "usbd_cdc_if.h"

#include <stdarg.h>
#include <stdio.h>

extern TIM_HandleTypeDef htim5;

/* +++ DEBUG: Helfer +++*/
static inline void smi_dbg_raw(const char *s)
{
    extern USBD_HandleTypeDef hUsbDeviceFS;
    if (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED) {
        (void)CDC_Transmit_FS((uint8_t*)s, (uint16_t)strlen(s));
    }
}
static void smi_dbgf(const char *fmt, ...)
{
    char buf[160];
    va_list ap; va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n > 0) smi_dbg_raw(buf);
}

/* Zeitbasis: TIM5 bei 1 MHz → 1 Tick = 1 µs, 32-bit Counter (~71 min bis Wrap) */
static inline uint32_t smi_now_us(void)
{
     return __HAL_TIM_GET_COUNTER(&htim5);
}

/* ======================== Interner Modulzustand ============================ */

typedef struct
{
    sensor_min_state_t state;
    sensor_min_error_t last_err;
    uint32_t           fields_mask;

    /* Platz für spätere ULD-Nutzung */
    VL53L5CX_Configuration cfg;

    /* Platz für spätere Flags/Puffer – derzeit ungenutzt */
    uint8_t reserved;
} sensor_min_module_t;

static sensor_min_module_t s_state;

/* Vollständige Feldmaske aller unterstützten Ausgaben */
#define SENSOR_MIN_FIELDS_ALL ( \
    SENSOR_MIN_F_DISTANCE_MM       | \
    SENSOR_MIN_F_TARGET_STATUS     | \
    SENSOR_MIN_F_RANGE_SIGMA_MM    | \
    SENSOR_MIN_F_SIGNAL_PER_SPAD   | \
    SENSOR_MIN_F_AMBIENT_PER_SPAD  | \
    SENSOR_MIN_F_NB_SPADS_ENABLED  | \
    SENSOR_MIN_F_REFLECTANCE)

/* =========================== Öffentliche API (Teil 1) ====================== */

/**
 * @brief  Grundinitialisierung des Moduls.
 *         - setzt internen Zustand/Masken/Fehler zurück
 *         - keine Timer/EXTI-Konfiguration (Polling-Betrieb)
 */
void sensor_min_init(void)
{
    (void)memset(&s_state, 0, sizeof(s_state));

    s_state.state       = SENSOR_MIN_STATE_INIT;
    s_state.last_err    = SENSOR_MIN_ERR_NONE;
    s_state.fields_mask = SENSOR_MIN_FIELDS_DEFAULT;

    /* Adress-Initialisierung beibehalten (zusätzlich zur Setzung in sensor_min_tof_init) */
    s_state.cfg.platform.address = VL53L5CX_DEFAULT_I2C_ADDRESS;
}

/**
 * @brief  Setzt die Ausgabe-Feldmaske. Unbekannte Bits werden verworfen.
 *         Ergibt die bereinigte Maske 0, wird auf den Default zurückgesetzt.
 * @param  fields_mask  Bitmaske aus SENSOR_MIN_F_*.
 */
void sensor_min_set_output_mask(uint32_t fields_mask)
{
    uint32_t sanitized = (fields_mask & SENSOR_MIN_FIELDS_ALL);
    if (sanitized == 0u) {
        sanitized = SENSOR_MIN_FIELDS_DEFAULT;
    }
    s_state.fields_mask = sanitized;
}

/**
 * @brief  Liefert den aktuellen Modulzustand.
 * @return State.
 */
sensor_min_state_t sensor_min_state(void)
{
    return s_state.state;
}

/**
 * @brief  Liefert den zuletzt gesetzten Fehlercode.
 * @return Fehlercode.
 */
sensor_min_error_t sensor_min_last_error(void)
{
    return s_state.last_err;
}

/* =========================== Öffentliche API (Teil 2) ====================== */

/**
 * @brief  ULD/Sensor initialisieren und konfigurieren (ohne Timer/EXTI-Start).
 *         Sequenz: Reset → is_alive → init → 8x8 → AUTONOMOUS → 15 Hz → IT → start.
 * @return true bei Erfolg; false bei Fehler (State→ERROR, last_err gesetzt).
 */
bool sensor_min_tof_init(void)
{
    /* RUN/ERROR nicht neu initialisieren, BOOT ist ebenfalls ungültig. */
    if (s_state.state == SENSOR_MIN_STATE_BOOT ||
        s_state.state == SENSOR_MIN_STATE_RUN  ||
        s_state.state == SENSOR_MIN_STATE_ERROR) {
        sensor_min_error_set(SENSOR_MIN_ERR_CONFIG);
        return false;
    }

    /* Bereits konfiguriert? Dann nichts tun. */
    if (s_state.state == SENSOR_MIN_STATE_CONFIG) {
        return true;
    }

    /* I²C-Adresse für die ULD setzen. */
    s_state.cfg.platform.address = VL53L5CX_DEFAULT_I2C_ADDRESS;

    /* Einmaliger Hard-Reset vor Probe/Init. */
    (void)VL53L5CX_Reset_Sensor(&s_state.cfg.platform);
    VL53L5CX_WaitMs(&s_state.cfg.platform, 50);

    /* 0) Sensor lebendig? */
    uint8_t alive = 0u;
    uint8_t rc = vl53l5cx_is_alive(&s_state.cfg, &alive);
    if ((rc != 0u) || (alive == 0u)) {
        sensor_min_error_set(SENSOR_MIN_ERR_ULD);
        return false;
    }

    /* 1) Firmware laden / ULD-Init */
    rc = vl53l5cx_init(&s_state.cfg);
    if (rc != 0u) {
        sensor_min_error_set(SENSOR_MIN_ERR_ULD);
        return false;
    }

    /* 2) Auflösung 8x8 */
    rc = vl53l5cx_set_resolution(&s_state.cfg, VL53L5CX_RESOLUTION_8X8);
    if (rc != 0u) {
        sensor_min_error_set(SENSOR_MIN_ERR_ULD);
        return false;
    }

    /* 3) Ranging-Mode AUTONOMOUS */
    rc = vl53l5cx_set_ranging_mode(&s_state.cfg, VL53L5CX_RANGING_MODE_CONTINUOUS);
    if (rc != 0u) {
        sensor_min_error_set(SENSOR_MIN_ERR_ULD);
        return false;
    }

    /* 4) Frequenz 15 Hz (gültig für 8x8: 1..15 Hz) */
    rc = vl53l5cx_set_ranging_frequency_hz(&s_state.cfg, (uint8_t)15);
    if (rc != 0u) {
        sensor_min_error_set(SENSOR_MIN_ERR_ULD);
        return false;
    }

    /* 5) Optional: Integrationszeit auf 20 ms setzen (Fehler ignorierbar). */

    /*
    (void)vl53l5cx_set_integration_time_ms(&s_state.cfg, (uint32_t)30);
    */

    /* 6) Start des Ranging-Streams */
    rc = vl53l5cx_start_ranging(&s_state.cfg);
    if (rc != 0u) {
        sensor_min_error_set(SENSOR_MIN_ERR_ULD);
        return false;
    }

    /* State → CONFIG (Sensor streamt; endgültig RUN erst nach erstem erfolgreichen Poll). */
    s_state.state    = SENSOR_MIN_STATE_CONFIG;
    s_state.last_err = SENSOR_MIN_ERR_NONE;

    return true;
}


bool start_rang() {
    uint8_t rc = vl53l5cx_start_ranging(&s_state.cfg);
    if (rc != 0u) {
        sensor_min_error_set(SENSOR_MIN_ERR_ULD);
        return false;
    }
    return true;
}

bool stop_rang() {
    uint8_t rc = vl53l5cx_stop_ranging(&s_state.cfg);
    if (rc != 0u) {
        sensor_min_error_set(SENSOR_MIN_ERR_ULD);
        return false;
    }
    return true;
}

/**
 * @brief  Fehlercode setzen; bei != NONE wechselt der State nach ERROR.
 */
void sensor_min_error_set(sensor_min_error_t err)
{
    s_state.last_err = err;
    if (err != SENSOR_MIN_ERR_NONE) {
        s_state.state = SENSOR_MIN_STATE_ERROR;
    }
}

/**
 * @brief  Lokaler Wiederanlauf im Fehlerfall (best-effort).
 *         Stop-Ranging, Sensor-Reset; State → INIT, Fehler löschen.
 * @return true nach lokalem Reset der Zustände.
 */
bool sensor_min_try_recover(void)
{
    if (s_state.last_err == SENSOR_MIN_ERR_NONE) {
        return true;
    }

    /* best-effort Stop */
    int32_t stop_ret = (int32_t)vl53l5cx_stop_ranging(&s_state.cfg);

    /* Hardware-Reset über Platform */
    uint8_t rst_ret = VL53L5CX_Reset_Sensor(&s_state.cfg.platform);

    /* Verifizieren, dass der Sensor wieder ansprechbar ist */
    uint8_t  alive     = 0u;
    int32_t  alive_ret = (int32_t)vl53l5cx_is_alive(&s_state.cfg, &alive);

    if ((stop_ret == 0) && (rst_ret == 0u) && (alive_ret == 0) && (alive == 1u)) {
        s_state.last_err = SENSOR_MIN_ERR_NONE;
        s_state.state    = SENSOR_MIN_STATE_INIT;
        return true;
    } else {
        if (s_state.state != SENSOR_MIN_STATE_ERROR) {
            s_state.state = SENSOR_MIN_STATE_ERROR;
        }
        if (s_state.last_err == SENSOR_MIN_ERR_NONE) {
            s_state.last_err = SENSOR_MIN_ERR_ULD;
        }
        return false;
    }
}

/* ====================== Frame-Ring & Feldkopier-Helfer ===================== */

/* Frame-Ringpuffer (Produzent: sensor_min_poll, Konsument: sensor_min_pop_packet) */
static volatile uint16_t s_frame_w = 0u;  /* write index */
static volatile uint16_t s_frame_r = 0u;  /* read  index */
static sensor_min_frame_t s_frame_ring[SENSOR_MIN_FRAME_RING_CAP];

/* ULD-Ergebniscontainer (blocking Fetch, ohne DMA) */
static VL53L5CX_ResultsData s_results;

static void frame_ring_push(const sensor_min_frame_t *f)
{
    const uint16_t cap = (uint16_t)SENSOR_MIN_FRAME_RING_CAP;
    uint16_t w = s_frame_w;
    uint16_t next = (uint16_t)((w + 1u) % cap);

    if (next == s_frame_r) {
        /* Überlauf: ältestes Paket verwerfen */
        s_frame_r = (uint16_t)((s_frame_r + 1u) % cap);
    }

    s_frame_ring[w] = *f;
    /* Write zuletzt (volatile) */
    s_frame_w = next;
}

static inline void copy_selected_fields(sensor_min_frame_t *restrict dst,
                                        const VL53L5CX_ResultsData *restrict src,
                                        uint16_t count,
                                        uint32_t mask)
{
    /* Zähler begrenzen */
    if (count > SENSOR_MIN_MAX_ZONES) {
        count = SENSOR_MIN_MAX_ZONES;
    }

    if ((mask & SENSOR_MIN_F_DISTANCE_MM) != 0u) {
        (void)memcpy(dst->distance_mm,
                     src->distance_mm,
                     (size_t)count * sizeof(int16_t));
    }

    if ((mask & SENSOR_MIN_F_TARGET_STATUS) != 0u) {
        (void)memcpy(dst->target_status,
                     src->target_status,
                     (size_t)count * sizeof(uint8_t));
    }

    if ((mask & SENSOR_MIN_F_RANGE_SIGMA_MM) != 0u) {
        (void)memcpy(dst->range_sigma_mm,
                     src->range_sigma_mm,
                     (size_t)count * sizeof(uint16_t));
    }

    if ((mask & SENSOR_MIN_F_SIGNAL_PER_SPAD) != 0u) {
        (void)memcpy(dst->signal_per_spad,
                     src->signal_per_spad,
                     (size_t)count * sizeof(uint32_t));
    }

    if ((mask & SENSOR_MIN_F_AMBIENT_PER_SPAD) != 0u) {
        (void)memcpy(dst->ambient_per_spad,
                     src->ambient_per_spad,
                     (size_t)count * sizeof(uint32_t));
    }

    if ((mask & SENSOR_MIN_F_NB_SPADS_ENABLED) != 0u) {
        (void)memcpy(dst->nb_spads_enabled,
                     src->nb_spads_enabled,
                     (size_t)count * sizeof(uint32_t));
    }

    if ((mask & SENSOR_MIN_F_REFLECTANCE) != 0u) {
        (void)memcpy(dst->reflectance,
                     src->reflectance,
                     (size_t)count * sizeof(uint8_t));
    }
}

/* ====================== Öffentliche API: Poll & Pop ======================== */

bool sensor_min_poll(double angle_deg_x100)
{
    /* State-Guards: nur in CONFIG/RUN pollen, ERROR/BOOT/INIT liefern false. */
    if (s_state.state == SENSOR_MIN_STATE_ERROR) {
        return false;
    }
    if ((s_state.state != SENSOR_MIN_STATE_CONFIG) &&
        (s_state.state != SENSOR_MIN_STATE_RUN)) {
        return false;
    }

    /* Ready-Check */
    uint8_t ready = 0u;
    uint8_t rc = vl53l5cx_check_data_ready(&s_state.cfg, &ready);
    if (rc != 0u) {
        sensor_min_error_set(SENSOR_MIN_ERR_ULD);
        return false;
    }
    if (ready == 0u) {
        /* nichts Neues */
        return false;
    }

    /* Fetch */
    rc = vl53l5cx_get_ranging_data(&s_state.cfg, &s_results);
    if (rc != 0u) {
        sensor_min_error_set(SENSOR_MIN_ERR_ULD);
        return false;
    }

    /* Auflösung & Zonenanzahl */
    uint8_t res = 0u;
    (void)vl53l5cx_get_resolution(&s_state.cfg, &res);
    uint16_t zones = (res == VL53L5CX_RESOLUTION_8X8) ? 64u : 16u;
    uint8_t  rw    = (res == VL53L5CX_RESOLUTION_8X8) ? 8u  : 4u;
    uint8_t  rh    = rw;

    /* Frame befüllen */
    sensor_min_frame_t f;
    f.t_int_us        = smi_now_us();
    f.angle_deg_x100  = angle_deg_x100;
    f.res_w           = rw;
    f.res_h           = rh;
    f.fields_mask     = s_state.fields_mask;

    copy_selected_fields(&f, &s_results, zones, s_state.fields_mask);

    /* Ring push & State-Update */
    frame_ring_push(&f);
    if (s_state.state == SENSOR_MIN_STATE_CONFIG) {
        s_state.state = SENSOR_MIN_STATE_RUN;
    }

    return true;
}

bool sensor_min_pop_packet(sensor_min_frame_t *out)
{
    /* leer? */
    if (s_frame_r == s_frame_w) {
        return false;
    }
    const uint16_t r = s_frame_r;
    *out = s_frame_ring[r];
    s_frame_r = (uint16_t)((r + 1u) % (uint16_t)SENSOR_MIN_FRAME_RING_CAP);
    return true;
}
