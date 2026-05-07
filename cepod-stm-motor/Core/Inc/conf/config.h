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




#define VBAT_UPDATE_MS      100u    // Batterie alle 100 ms aktualisieren
#define VBAT_ALPHA          0.10f   // Glättung für Batteriespannung
#define VBAT_SCALE_MIN      0.88f   // minimale PWM-Skalierung
#define VBAT_SCALE_MAX      1.08f   // maximale PWM-Skalierung
#define VBAT_NOMINAL_MV     18500u   // Spannungswert/Referenzspannung für saubere Regelung muss angepasst werden



#endif //CEPOD_STM_MOTOR_CONFIG_H