//
// Created by dondo on 11/11/25.
//

#ifndef CEPOD_STM_MOTOR_CONFIG_H
#define CEPOD_STM_MOTOR_CONFIG_H
#include "ce_pod.h"


// CONFIG
// *** EINMALIGE 360°-Rotation, sehr langsam (z.B. 1°/s) ***
// Hinweis: 'cnt_per_360_m3' passt bereits (900). Wenn  das kalibriert wird:
// - größerer Wert = längere Drehung; kleinerer = kürzere.
// const uint32_t cnt_per_360_m3 = 5726;
extern const uint32_t cnt_per_360_m3;
extern const float    rate_deg_s;    // sehr langsam
extern const int8_t   dir_sign;      // +1 oder -1

// cnt_per_360_m3 = 900 * (126 / 24) = 900 * 5.25 = 4725
// cnt_per_360_m3 = 900 * (152.71 / 24) = 5726.625u




extern MotorDef motor1;
extern MotorDef motor2;
extern MotorDef motor3;

extern PodDef pod;
extern PodCtrlState pod_ctrl;

#define CTRL_PERIOD_MS         20u     // Regler-Aufrufperiode (wie ~ Hz)
#define TOF_PERIOD_MS         10u     // Tof-Aufrufperiode (wie ~ Hz)

#define STALL_DT_MS            20000u   // 20s ohne Fortschritt -> Abbruch
#define MIN_STEP_DEG           1.0f    // "Fortschritt" wird ab 1° gezählt
// #define MIN_TOL_DEG            0.5f    // mind. 0.5° Toleranz beim Ziel // alt
#define MIN_TOL_DEG            0.1f    // mind. 0.5° Toleranz beim Ziel // new
#define STOP_CONFIRM_MS        2000u    // nach STOP: bis zu 0.8s prüfen
#define STOP_WIN_SIZE          7       // 3/5 Messungen müssen "still" sein
// #define STOP_STILL_THRESH_CNT  2       // "still" = |Δcnt| <= 2 Counts je Probe alt
#define STOP_STILL_THRESH_CNT  1      // "still" = |Δcnt| <= 2 Counts je Probe neu

#define ROT_FINE_MARGIN_CNT   20u    // ab target-20 Counts in die Feinphase
#define ROT_FINE_RATE_DEG_S   2.0f   // langsame Endphase

// Alle 5–20 ms aufrufen (nicht öfter nötig)
#define ENC_SIM_MIN_EDGES_HZ 0.1f         // Schweigeschwelle
#define ENC_SIM_CLK_HZ       1000000.0f   // Timer-Grundtakt bei PSC=169 → 1 MHz

/// Zeitfenster für die Nachführung der Encoder-Simulation.
/// Innerhalb dieses Fensters werden die realen Encoderfortschritte gesammelt.
/// Erst danach wird daraus die neue simulierte Encoder-Rate für TIM15 berechnet.
#define ENC_SIM_UPDATE_WINDOW_MS 200u






/*
 * Endkorrektur als Winkelanteil, nicht als feste Counts.
 * X1000 bedeutet: 1000 = 1,000 Grad.
 */
#define ENC_SIM_END_MAX_CATCHUP_DEG_X1000  1000u  /* 1,0° */
#define ENC_SIM_END_GUARD_DEG_X1000         400u  /* 0,4° */



/* Eine Diagnosezeile pro Runde nach Sync-Ende ausgeben. */
#define ENC_SIM_END_DIAG_PRINTF 0u

/* Geschwindigkeit der schnellen Endkorrektur. */
#define ENC_SIM_END_CATCHUP_TOF_CPS  200u

/* Nur Sicherheitswartezeit, falls die schnelle Korrektur beim Stillstand
   ausnahmsweise noch nicht fertig ist. */
#define ENC_SIM_END_CATCHUP_TIMEOUT_MS  120u




#endif //CEPOD_STM_MOTOR_CONFIG_H