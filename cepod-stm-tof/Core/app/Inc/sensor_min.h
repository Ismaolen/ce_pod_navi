/* sensor_min.h
 * TIM6 als µs-Zeitbasis; Kommentare auf reinen Polling-Betrieb ohne EXTI/SYNC angepasst
 */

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
/*  Bezug: vl53l5cx_api.h, platform.c, .ioc (I2C1, TIM6 als 1-MHz-Zeitbasis)  */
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
// #define SENSOR_MIN_FRAME_RING_CAP   2u
#define SENSOR_MIN_FRAME_RING_CAP   2u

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
/* Definiert das Maskenbit für die Anzahl erkannter Ziele pro Zone. */
#define SENSOR_MIN_F_NB_TARGET_DETECTED (1u << 7)

/* Default-Auswahl: Distanz + Status (leichtgewichtig, robust). */
#define SENSOR_MIN_FIELDS_DEFAULT ( \
    SENSOR_MIN_F_DISTANCE_MM |    \
    SENSOR_MIN_F_TARGET_STATUS)

#define SENSOR_MIN_ENABLE_THRESHOLDS 1
/* ============================ 4) öffentliche Typen ========================= */
/** Zustandsautomat der Minimal-Implementierung. */
typedef enum {
  SENSOR_MIN_STATE_BOOT = 0,
  SENSOR_MIN_STATE_INIT,
  SENSOR_MIN_STATE_CONFIG,
  SENSOR_MIN_STATE_RUN,
  SENSOR_MIN_STATE_ERROR
} sensor_min_state_t;

/** Komplettes Messpaket eines ToF-Frames (ohne dynamische Allokation). */
typedef struct {
  /* Header */
  uint32_t t_int_us;           /* Zeitstempel (µs, Herkunft modular)           */
  double angle_deg_x100;     /* Winkel *100, zugeordnet zu diesem Frame      */
  float  angle_encoder_deg;  /* encoderbasierter Ist-Winkel in Grad */
  uint8_t  res_w;              /* 4 oder 8                                     */
  uint8_t  res_h;              /* 4 oder 8                                     */
  uint32_t fields_mask;        /* aktive Felder (Bitmaske, siehe oben)         */

  /* Nutzdaten-Arrays (nur die ersten res_w*res_h Einträge sind gültig)        */
  int16_t  distance_mm[SENSOR_MIN_MAX_ZONES];
  uint8_t  target_status[SENSOR_MIN_MAX_ZONES];
  /* Speichert die Anzahl erkannter Ziele für jede ToF-Zone. */
  uint8_t  nb_target_detected[SENSOR_MIN_MAX_ZONES];
  uint16_t range_sigma_mm[SENSOR_MIN_MAX_ZONES];
  uint32_t signal_per_spad[SENSOR_MIN_MAX_ZONES];
  uint32_t ambient_per_spad[SENSOR_MIN_MAX_ZONES];
  uint32_t nb_spads_enabled[SENSOR_MIN_MAX_ZONES];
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
 *          Kein Start von Timer/EXTI – reiner Polling-Betrieb.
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
 * @brief   Pollt den VL53L5CX einmal. Wenn ein neues Frame bereit ist,
 *          wird es blocking gelesen, mit angle_deg_x100 annotiert und in den
 *          Frame-Ring gelegt.
 * @param   angle_deg_x100  Aktueller Winkel *100 (extern ermittelt).
 * @param angle_encoder_deg Encoderbasierter Ist-Winkel in Grad.
 * @return  true, wenn ein neues Frame abgelegt wurde; sonst false.
 */
bool sensor_min_poll(double angle_deg_x100, float angle_encoder_deg);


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

  /* ===================== 7) Kontext  ============== */
  /*
  - * - I²C1 als Sensorbus (blocking über platform.c).
  - * - TIM6 (1 MHz) als µs-Zeitbasis, keine EXTI/INT-Abhängigkeit im Modul.
  + * - I²C1 als Sensorbus (blocking über platform.c).
  + * - TIM5 (1 MHz, 32-bit) als µs-Zeitbasis, keine EXTI/INT-Abhängigkeit im Modul.
   */


  bool start_rang();

  bool stop_rang();


  void tof_test_20_scans_matrix(void);


#ifdef __cplusplus
}
#endif

#endif //CEPOD_STM_TOF_SENSOR_MIN_H
