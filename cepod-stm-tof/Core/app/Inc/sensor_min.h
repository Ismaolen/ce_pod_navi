//
// Created by dondo on 10/26/25.
//

#ifndef CEPOD_STM_TOF_SENSOR_MIN_H
#define CEPOD_STM_TOF_SENSOR_MIN_H








#ifdef __cplusplus
extern "C" {
#endif

/* -------------------------------------------------------------------------- */
/*  Minimaler STM32G474 Sensor-Header (ohne DMA, I2C blocking via platform.c) */
/*  Bezug: vl53l5cx_api.h, platform.c, .ioc (I2C1, TIM2 IC an PA0, EXTI PC13) */
/* -------------------------------------------------------------------------- */

#include <stdint.h>
#include <stdbool.h>
#include "stm32g4xx_hal.h"

#include "../../Inc/Vl53lcx_driver/vl53l5cx_api.h"

/* ============================== 1) Version ================================= */
#define SENSOR_MIN_VERSION_MAJOR  1u
#define SENSOR_MIN_VERSION_MINOR  0u
#define SENSOR_MIN_VERSION_PATCH  0u

/* ==================== 2) Konfigurierbare Konstanten ======================== */
/* Maximale Zonenanzahl (8x8). Bei 4x4 werden die ersten 16 Einträge genutzt. */
#define SENSOR_MIN_MAX_ZONES        64u

/* Ringpuffer-Größen (klein halten; Verarbeitung erfolgt extern am Host). */
#define SENSOR_MIN_FRAME_RING_CAP   2u
#define SENSOR_MIN_SYNC_RING_CAP    16u

/* SYNC-Pulsbreiten-Schwellen in Mikrosekunden (TIM2: 1 µs/Tick).            */
/* Kurzpuls → Gradinkrement, Langpuls → Index/0°.                            */
#define SENSOR_MIN_SYNC_SHORT_US    20u     /* typische Kurzpulsdauer   */
#define SENSOR_MIN_SYNC_LONG_US     100u    /* Schwelle (zwischen kurz/lang) */

/* Optionales Logging (0 = aus, 1 = an). */
#define SENSOR_MIN_ENABLE_LOG       0u

/* ==================== 3) Feldmasken für ULD-Ausgaben ====================== */
#define SENSOR_MIN_F_DISTANCE_MM        (1u << 0)
#define SENSOR_MIN_F_TARGET_STATUS      (1u << 1)
#define SENSOR_MIN_F_RANGE_SIGMA_MM     (1u << 2)
#define SENSOR_MIN_F_SIGNAL_PER_SPAD    (1u << 3)
#define SENSOR_MIN_F_AMBIENT_PER_SPAD   (1u << 4)
#define SENSOR_MIN_F_NB_SPADS_ENABLED   (1u << 5)
#define SENSOR_MIN_F_REFLECTANCE        (1u << 6)

/* Default-Auswahl: Distanz + Status (leichtgewichtig, robust). */
#define SENSOR_MIN_FIELDS_DEFAULT ( \
    SENSOR_MIN_F_DISTANCE_MM |    \
    SENSOR_MIN_F_TARGET_STATUS)

/* ============================ 4) öffentliche Typen ========================= */
/** Zustandsautomat der Minimal-Implementierung. */
typedef enum {
  SENSOR_MIN_STATE_BOOT = 0,
  SENSOR_MIN_STATE_INIT,
  SENSOR_MIN_STATE_CONFIG,
  SENSOR_MIN_STATE_RUN,
  SENSOR_MIN_STATE_ERROR
} sensor_min_state_t;

/** Klassifikation des SYNC-Pulses. */
typedef enum {
  SENSOR_MIN_SYNC_KIND_STEP = 0,   /* Kurzpuls → Winkel inkrementieren (Grad) */
  SENSOR_MIN_SYNC_KIND_INDEX       /* Langpuls → Index/0°                      */
} sensor_min_sync_kind_t;

/** Zeit-/Winkelereignis aus dem SYNC-Strom. */
typedef struct {
  uint32_t               t_sync_us;       /* TIM2-Zeitstempel (µs)              */
  uint16_t                angle_deg_x100;  /* Winkel *100                        */
  sensor_min_sync_kind_t kind;            /* STEP oder INDEX                    */
} sensor_min_sync_t;

/** Komplettes Messpaket eines ToF-Frames (ohne dynamische Allokation). */
typedef struct {
  /* Header */
  uint32_t t_int_us;           /* INT-Zeitstempel (TIM2 µs)                     */
  uint16_t  angle_deg_x100;     /* Winkel *100, zugeordnet zu diesem Frame       */
  uint8_t  res_w;              /* 4 oder 8                                      */
  uint8_t  res_h;              /* 4 oder 8                                      */
  uint32_t fields_mask;        /* aktive Felder (Bitmaske, siehe oben)          */

  /* Nutzdaten-Arrays (nur die ersten res_w*res_h Einträge sind gültig)        */
  int16_t distance_mm[SENSOR_MIN_MAX_ZONES];
  uint8_t  target_status[SENSOR_MIN_MAX_ZONES];
  uint16_t range_sigma_mm[SENSOR_MIN_MAX_ZONES];
  uint32_t signal_per_spad[SENSOR_MIN_MAX_ZONES];
  uint32_t ambient_per_spad[SENSOR_MIN_MAX_ZONES];
  uint32_t  nb_spads_enabled[SENSOR_MIN_MAX_ZONES];
  uint8_t  reflectance[SENSOR_MIN_MAX_ZONES];
} sensor_min_frame_t;

/** Fehlercodes der Minimal-Implementierung. */
typedef enum {
  SENSOR_MIN_ERR_NONE = 0,
  SENSOR_MIN_ERR_I2C,
  SENSOR_MIN_ERR_ULD,
  SENSOR_MIN_ERR_TIMEOUT,
  SENSOR_MIN_ERR_CONFIG
} sensor_min_error_t;

/* ============================ 5) Öffentliche API =========================== */
/**
 * @brief   Grundinitialisierung (lokale Zustände, Puffer, Flags).
 *          TIM2-IC/EXTI werden hier noch nicht gestartet.
 */
void sensor_min_init(void);

/**
 * @brief   VL53L5CX konfigurieren (Resolution, Mode, Frequency, ggf. Integration Time)
 *          und Ranging starten. I²C läuft blocking (ohne DMA) über platform.c.
 * @return  true bei Erfolg, false bei Fehler (siehe sensor_min_last_error()).
 */
bool sensor_min_tof_init(void);

/**
 * @brief   Ausgabe-Felder (Bitmaske) setzen, bestimmt die in sensor_min_frame_t
 *          zu befüllenden Arrays.
 */
void sensor_min_set_output_mask(uint32_t fields_mask);

/**
 * @brief   Hauptbearbeitung; reagiert auf gesetzte Flags (ToF-Ready, SYNC),
 *          holt bei Bedarf blocking die ToF-Daten vom ULD und legt fertige Frames
 *          im internen Ringpuffer ab.
 */
void sensor_min_process(void);

/**
 * @brief   Liefert das älteste fertige Paket aus dem Frame-Ring.
 * @param   out  Zeiger auf Zielstruktur
 * @return  true, wenn ein Paket kopiert wurde; false, wenn keins verfügbar ist.
 */
bool sensor_min_pop_packet(sensor_min_frame_t *out);

/* --------------------------- Fehler/Status --------------------------------- */
/** Fehlercode setzen. */
void  sensor_min_error_set(sensor_min_error_t err);
/** Versuch, aus Fehlerzustand wieder anlaufen zu lassen (Neu-Init etc.). */
bool  sensor_min_try_recover(void);
/** Letzten Fehlercode abfragen. */
sensor_min_error_t sensor_min_last_error(void);
/** Aktuellen State der Minimal-Implementierung. */
sensor_min_state_t sensor_min_state(void);

/* ====================== 6) ISR-Brücken (HAL-Callbacks) ===================== */
/**
 * @brief   SYNC Rising erkannt (TIM2_CH1, Direct TI1): Startzeit des Pulses.
 * @param   t_rise_us  CCR1-Zeitstempel (TIM2 µs)
 */
void sensor_min_on_sync_rise(uint32_t t_rise_us);

/**
 * @brief   SYNC Falling erkannt (TIM2_CH2, Indirect TI1): Pulslänge klassifizieren,
 *          Winkelzähler aktualisieren, Zeit/Winkel in SYNC-Timeline ablegen.
 * @param   t_fall_us  CCR2-Zeitstempel (TIM2 µs)
 */
void sensor_min_on_sync_fall(uint32_t t_fall_us);

/**
 * @brief   ToF-INT (PC13 EXTI) – Frame-Ready-Flag setzen und INT-Zeit stempeln.
 * @param   t_int_us  Zeitstempel (TIM2->CNT in µs)
 */
void sensor_min_on_tof_int(uint32_t t_int_us);

/* ===================== 7) Kontext (aus .ioc, rein informativ) ============== */
/*
 * - I²C1 als Sensorbus, ohne DMA (blocking über platform.c).
 * - TIM2: 1 µs Zeitbasis; CH1 = Rising/Direct TI1 (PA0), CH2 = Falling/Indirect TI1.
 * - EXTI PC13 (ToF-INT) über EXTI15_10 IRQ.
 * - IRQ-Namen: TIM2_IRQHandler → HAL_TIM_IC_CaptureCallback,
 *              EXTI15_10_IRQHandler → HAL_GPIO_EXTI_Callback.
 */

#ifdef __cplusplus
}
#endif












#endif //CEPOD_STM_TOF_SENSOR_MIN_H