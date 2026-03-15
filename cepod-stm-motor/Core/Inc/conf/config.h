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

#define CTRL_PERIOD_MS         20u     // Regler-Aufrufperiode (wie ~50 Hz)
#define STALL_DT_MS            20000u   // 2s ohne Fortschritt -> Abbruch
#define MIN_STEP_DEG           1.0f    // "Fortschritt" wird ab 1° gezählt
//#define MIN_TOL_DEG            0.5f    // mind. 0.5° Toleranz beim Ziel // alt
#define MIN_TOL_DEG            0.1f    // mind. 0.5° Toleranz beim Ziel // alt
// #define STOP_CONFIRM_MS        800u    // nach STOP: bis zu 0.8s prüfen // alt
#define STOP_CONFIRM_MS        2000u    // nach STOP: bis zu 0.8s prüfen // new
// #define STOP_WIN_SIZE          5       // 3/5 Messungen müssen "still" sein // alt
#define STOP_WIN_SIZE          7       // 3/5 Messungen müssen "still" sein // new
// #define STOP_STILL_THRESH_CNT  2       // "still" = |Δcnt| <= 2 Counts je Probe alt
#define STOP_STILL_THRESH_CNT  0       // "still" = |Δcnt| <= 2 Counts je Probe neu






#endif //CEPOD_STM_MOTOR_CONFIG_H