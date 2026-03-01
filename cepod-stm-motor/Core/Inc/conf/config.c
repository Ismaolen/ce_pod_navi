//
// Created by dondo on 11/11/25.
//


#include "config.h"

// CONFIG
// *** EINMALIGE 360°-Rotation, sehr langsam (z.B. 1°/s) ***
// Hinweis: 'cnt_per_360_m3' passt bereits (900). Wenn das kalibriert wird:
    // - größerer Wert = längere Drehung; kleinerer = kürzere.
    // const uint32_t cnt_per_360_m3 = 5726;
// const uint32_t cnt_per_360_m3 = 5726;
const uint32_t cnt_per_360_m3 = 5688;
const float    rate_deg_s      = 2.0f;    // sehr langsam
const int8_t   dir_sign        = 1;      // +1 oder -1

const uint32_t CTRL_PERIOD  = 20;     // ms: bewusst etwas größer, damit speed_ctrl_step nicht „0-Delta“ sieht
const uint32_t LOOP_SLEEP  = 1;     // ms


// cnt_per_360_m3 = 900 * (126 / 24) = 900 * 5.25 = 4725
// cnt_per_360_m3 = 900 * (152.71 / 24) = 5726.625u
// cnt_per_360_m3 = 900 * (151,7 / 24) = 5688





MotorDef motor1;
MotorDef motor2;
MotorDef motor3;

PodDef pod;
PodCtrlState pod_ctrl;
