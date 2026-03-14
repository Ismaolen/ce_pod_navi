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

#include <math.h>
#include <string.h>

#include "main.h"
#include "usbd_cdc_if.h"

#include <stdarg.h>
#include <stdio.h>

#include "../Inc/Vl53lcx_driver/vl53l5cx_plugin_detection_thresholds.h"
extern I2C_HandleTypeDef hi2c1;
static void tim6_delay_ms_local(uint32_t ms)
{
    // Falls TIM5 auf 1 MHz läuft (1 tick = 1 us):
    while (ms--) {
        uint32_t start = TIM5->CNT;
        while ((uint32_t)(TIM5->CNT - start) < 1000u) { __NOP(); }
    }
}


/* ---- Mini-Debug-Helfer (einfügen vor Nutzung, z.B. oben in USER CODE 2) --- */
static inline void dbg(const char *s)
{
    extern USBD_HandleTypeDef hUsbDeviceFS;
    if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) return;

    // kurze Busy-Entzerrung (max ~50ms)
    for (int i = 0; i < 50; ++i) {
        if (CDC_Transmit_FS((uint8_t*)s, (uint16_t)strlen(s)) == (uint8_t)USBD_OK) return;
        tim6_delay_ms_local(1);
    }
}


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
 * @brief  VL53L5CX initialisieren und für beste Bild-/Frame-Qualität trimmen.
 *         Sequenz: Reset → is_alive → init → 8x8 → CONTINUOUS → 15 Hz
 *         → TargetOrder=Closest → Sharpener=25% → (optional) Thresholds → Start.
 * @return true bei Erfolg; false bei Fehler (State→ERROR, last_err gesetzt).
 *
 * Voraussetzungen:
 *  - In platform.h unnötige Outputs per VL53L5CX_DISABLE_* deaktivieren
 *    (z.B. nur NB_TARGET_DETECTED, DISTANCE_MM, RANGE_SIGMA_MM, TARGET_STATUS),
 *    damit Daten klein & stabil bleiben.
 */
bool sensor_min_tof_init(void)
{
    if (s_state.state == SENSOR_MIN_STATE_BOOT ||
        s_state.state == SENSOR_MIN_STATE_RUN  ||
        s_state.state == SENSOR_MIN_STATE_ERROR) {
        sensor_min_error_set(SENSOR_MIN_ERR_CONFIG);
        printf("Sensor_min_tof_init Fehlgeschlagen 262\n\r");
        return false;
    }
    if (s_state.state == SENSOR_MIN_STATE_CONFIG) {
        return true;
    }

    s_state.cfg.platform.address = VL53L5CX_DEFAULT_I2C_ADDRESS;

    /* Hard-Reset */
    (void)VL53L5CX_Reset_Sensor(&s_state.cfg.platform);
    VL53L5CX_WaitMs(&s_state.cfg.platform, 150);

    /* 0) Lebendig? */
    uint8_t alive = 0u;
    uint8_t rc = vl53l5cx_is_alive(&s_state.cfg, &alive);

    if ((rc != 0u) || (alive == 0u)) {
        sensor_min_error_set(SENSOR_MIN_ERR_ULD);
        printf("\n\r[INFO] Fehlgeschlagen:\t%i, %s\n\r", __LINE__, __FUNCTION__);
        return false;
    }


    /* 1) Firmware laden / ULD init */
    rc = vl53l5cx_init(&s_state.cfg);
    if (rc != 0u) { printf("vl53l5cx_init Fehlgeschlagen 288\n\r");
        sensor_min_error_set(SENSOR_MIN_ERR_ULD); return false; }

    /* 2) Auflösung 8x8 (max. 15 Hz) */
    rc = vl53l5cx_set_resolution(&s_state.cfg, VL53L5CX_RESOLUTION_8X8);
    if (rc != 0u) { printf("vl53l5cx_set_resolution Fehlgeschlagen 293\n\r"); sensor_min_error_set(SENSOR_MIN_ERR_ULD); return false; }

    /* 3) Ranging-Mode = CONTINUOUS (beste Reichweite/Robustheit) */
    rc = vl53l5cx_set_ranging_mode(&s_state.cfg, VL53L5CX_RANGING_MODE_AUTONOMOUS);
    if (rc != 0u) { printf("vl53l5cx_set_ranging_mode Fehlgeschlagen 297\n\r"); sensor_min_error_set(SENSOR_MIN_ERR_ULD); return false; }  /*  */

    /* 4) Frequenz 15 Hz (Limit für 8x8) */
    rc = vl53l5cx_set_ranging_frequency_hz(&s_state.cfg, (uint8_t)15);
    if (rc != 0u) { printf("vl53l5cx_set_ranging_frequency_hz Fehlgeschlagen 301\n\r"); sensor_min_error_set(SENSOR_MIN_ERR_ULD); return false; }

    rc = vl53l5cx_set_integration_time_ms(&s_state.cfg, (uint32_t)20);
    if (rc != 0u) { printf("vl53l5cx_set_integration_time_ms Fehlgeschlagen 301\n\r"); sensor_min_error_set(SENSOR_MIN_ERR_ULD); return false; }
    /* 5) Qualitäts-Hebel:
          a) Target-Order: Closest  (stabile Obstacle-Maps),
          b) Sharpener: 25%         (Spillover reduzieren; 20–35% je nach Szene testen).
     */
    //rc = vl53l5cx_set_target_order(&s_state.cfg, VL53L5CX_TARGET_ORDER_CLOSEST);
    //if (rc != 0u) { sensor_min_error_set(SENSOR_MIN_ERR_ULD); return false; }  /*  */

    //rc = vl53l5cx_set_sharpener_percent(&s_state.cfg, (uint8_t)10);
    //if (rc != 0u) { sensor_min_error_set(SENSOR_MIN_ERR_ULD); return false; }  /*  */

    /* 6) (Optional, aber empfehlenswert) Sanfte Detection-Thresholds als Qualitätsfilter.
          - Min. Signal/Spad >= 5 kcps  (GREATER_THAN_MAX_CHECKER),
          - Max. Sigma <= 30 mm         (LESS_THAN_EQUAL_MIN_CHECKER).
          Werte sind konservativ – je nach Szene nachschärfen.
     */


/*
#if SENSOR_MIN_ENABLE_THRESHOLDS
    {
        VL53L5CX_DetectionThresholds thresholds[VL53L5CX_NB_THRESHOLDS] = {0};
        memset(&thresholds, 0, sizeof(thresholds));

        uint8_t idx = 0;

        //* Checker 0: Signal/Spad >= 5 kcps in ALLEN Zonen #2#
        thresholds[idx].param_low_thresh       = 5000;   // kcps/spad (x1000)
        thresholds[idx].param_high_thresh      = 0;      // ungenutzt für GREATER_THAN_MAX
        thresholds[idx].measurement            = VL53L5CX_SIGNAL_PER_SPAD_KCPS;
        thresholds[idx].type                   = VL53L5CX_GREATER_THAN_MAX_CHECKER;
        thresholds[idx].zone_num               = VL53L5CX_LAST_THRESHOLD;  // global auf alle Zonen
        thresholds[idx].mathematic_operation   = VL53L5CX_OPERATION_NONE;
        idx++;

        // Checker 1: Sigma <= 30 mm #2#
        thresholds[idx].param_low_thresh       = 30;     // mm
        thresholds[idx].param_high_thresh      = 0;
        thresholds[idx].measurement            = VL53L5CX_RANGE_SIGMA_MM;
        thresholds[idx].type                   = VL53L5CX_LESS_THAN_EQUAL_MIN_CHECKER;
        thresholds[idx].zone_num               = VL53L5CX_LAST_THRESHOLD;
        thresholds[idx].mathematic_operation   = VL53L5CX_OPERATION_OR;
        idx++;

        // Checker 2: Distance <= 800 mm  (nur Ziele bis 0.8 m „gelten“) #2#
        thresholds[idx].param_low_thresh       = 800;   // mm
        thresholds[idx].param_high_thresh      = 0;     // ungenutzt
        thresholds[idx].measurement            = VL53L5CX_DISTANCE_MM;               // <-- Distanz
        thresholds[idx].type                   = VL53L5CX_LESS_THAN_EQUAL_MIN_CHECKER;
        thresholds[idx].zone_num               = VL53L5CX_LAST_THRESHOLD;            // alle Zonen
        thresholds[idx].mathematic_operation   = VL53L5CX_OPERATION_OR;             // UND zu den anderen
        idx++;


        rc  = vl53l5cx_set_detection_thresholds(&s_state.cfg, thresholds);
        rc |= vl53l5cx_set_detection_thresholds_enable(&s_state.cfg, 1);
        if (rc != 0u) { sensor_min_error_set(SENSOR_MIN_ERR_ULD); return false; }
    }
#endif*/

    /* 7) (Optional) Wenn Cover-Glas vorhanden: vorher separat Xtalk kalibrieren
          und ggf. Margin setzen – reduziert Fehldetektionen durch Reflexe.
          rc = vl53l5cx_calibrate_xtalk(&s_state.cfg, 3, 8, 600);
          rc = vl53l5cx_set_xtalk_margin(&s_state.cfg, 50);
       (Siehe AN5856 – Design & Kalibrierhinweise.)
     */

    /* 8) Start des Ranging-Streams */
    rc = vl53l5cx_start_ranging(&s_state.cfg);
    if (rc != 0u) { printf("vl53l5cx_start_ranging Fehlgeschlagen 370\n\r"); sensor_min_error_set(SENSOR_MIN_ERR_ULD); return false; }

    s_state.state    = SENSOR_MIN_STATE_CONFIG;  // endgültig RUN nach erstem Poll
    s_state.last_err = SENSOR_MIN_ERR_NONE;
    return true;
}






/*
Debug Version
bool sensor_min_tof_init(void)
{
    printf("Start sensor_min_tof_init\n\n");
    tim6_delay_ms_local(25);
    if (s_state.state == SENSOR_MIN_STATE_BOOT ||
        s_state.state == SENSOR_MIN_STATE_RUN  ||
        s_state.state == SENSOR_MIN_STATE_ERROR) {
        sensor_min_error_set(SENSOR_MIN_ERR_CONFIG);
        printf("Sensor_min_tof_init Fehlgeschlagen 262\r\n");
        tim6_delay_ms_local(150);
        return false;
    }
    if (s_state.state == SENSOR_MIN_STATE_CONFIG) {
        return true;
    }

    s_state.cfg.platform.address = VL53L5CX_DEFAULT_I2C_ADDRESS;

    // Hard-Reset
    // (void)VL53L5CX_Reset_Sensor(&s_state.cfg.platform);
    //VL53L5CX_WaitMs(&s_state.cfg.platform, 150);
    //tim6_delay_ms_local(150);
    //HAL_GPIO_WritePin(S1_LPN_GPIO_Port, S1_LPN_Pin, GPIO_PIN_SET);
    //HAL_Delay(100);

    // 0) Lebendig?
    printf("Start vl53l5cx_is_alive Lebendig?\r\n");

    uint8_t ret = HAL_I2C_IsDeviceReady(&hi2c1, 0x52, 5, 50);
    printf("[PRE-ALIVE] IsDeviceReady 0x52 -> ret=%d err=0x%08lX\r\n",
           ret, (unsigned long)hi2c1.ErrorCode);

    tim6_delay_ms_local(25);
    uint8_t alive = 0u;
    uint8_t rc = vl53l5cx_is_alive(&s_state.cfg, &alive);

    if ((rc != 0u) || (alive == 0u)) {
        sensor_min_error_set(SENSOR_MIN_ERR_ULD);
        printf("\n\r[INFO] Fehlgeschlagen:\t%i, %s\n\r", __LINE__, __FUNCTION__);
        tim6_delay_ms_local(150);
        printf("[INFO] Sensor_min_tof_init Fehlgeschlagen 282\r\n");
        tim6_delay_ms_local(150);

        return false;
    }


    // 1) Firmware laden / ULD init
    printf("[INFO] Start vl53l5cx_init 282\r\n");
    rc = vl53l5cx_init(&s_state.cfg);
    if (rc != 0u) { printf("vl53l5cx_init Fehlgeschlagen 288\r\n");
        tim6_delay_ms_local(150);
        sensor_min_error_set(SENSOR_MIN_ERR_ULD); return false; }

    // 2) Auflösung 8x8 (max. 15 Hz)
    printf("[INFO] Start vl53l5cx_set_resolution\r\n");
    rc = vl53l5cx_set_resolution(&s_state.cfg, VL53L5CX_RESOLUTION_8X8);

    if (rc != 0u) { printf("vl53l5cx_set_resolution Fehlgeschlagen 293\r\n"); tim6_delay_ms_local(150); sensor_min_error_set(SENSOR_MIN_ERR_ULD); return false; }

    //  3) Ranging-Mode = CONTINUOUS (beste Reichweite/Robustheit)
    printf("[INFO] Start vl53l5cx_set_ranging_mode\r\n");
    rc = vl53l5cx_set_ranging_mode(&s_state.cfg, VL53L5CX_RANGING_MODE_AUTONOMOUS);
    if (rc != 0u) { printf("vl53l5cx_set_ranging_mode Fehlgeschlagen 297\r\n"); tim6_delay_ms_local(150); sensor_min_error_set(SENSOR_MIN_ERR_ULD); return false; }

    // 4) Frequenz 15 Hz (Limit für 8x8)
    printf("[INFO] Start vl53l5cx_set_ranging_frequency_hz\r\n");
    rc = vl53l5cx_set_ranging_frequency_hz(&s_state.cfg, (uint8_t)10);
    if (rc != 0u) { printf("vl53l5cx_set_ranging_frequency_hz Fehlgeschlagen 301\r\n"); tim6_delay_ms_local(150); sensor_min_error_set(SENSOR_MIN_ERR_ULD); return false; }

    // 5) Integration Time setzen (muss < Periodendauer sein; bei 5 Hz ist Periode 200 ms)
    //rc = vl53l5cx_set_integration_time_ms(&s_state.cfg, (uint32_t)50);
    //if (rc != 0u) { dbg("vl53l5cx_set_integration_time_ms Fehlgeschlagen 301\n\r"); sensor_min_error_set(SENSOR_MIN_ERR_ULD); return false; }
    printf("[INFO] Start vl53l5cx_set_target_order\r\n");
    rc = vl53l5cx_set_target_order(&s_state.cfg, VL53L5CX_TARGET_ORDER_CLOSEST);
    if (rc != 0u) { printf("[INFO] vl53l5cx_set_target_order Fehlgeschlagen 309\r\n"); tim6_delay_ms_local(150);
        sensor_min_error_set(SENSOR_MIN_ERR_ULD); return false;
    }

    // 8) Start des Ranging-Streams
    printf("[INFO] Start vl53l5cx_start_ranging\r\n");
    rc = vl53l5cx_start_ranging(&s_state.cfg);

    if (rc != 0u) { printf("vl53l5cx_start_ranging Fehlgeschlagen 370\r\n"); tim6_delay_ms_local(150); sensor_min_error_set(SENSOR_MIN_ERR_ULD); return false; }

    s_state.state    = SENSOR_MIN_STATE_CONFIG;  // endgültig RUN nach erstem Poll
    s_state.last_err = SENSOR_MIN_ERR_NONE;
    return true;
}
*/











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

    //if ((mask & SENSOR_MIN_F_NB_TARGET_DETECTED) != 0u) {
    //    memcpy(dst->nb_target_detected,
    //           src->nb_target_detected, (size_t)count * sizeof(uint8_t));
    //}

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



