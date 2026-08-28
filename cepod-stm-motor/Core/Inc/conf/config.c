//
// Created by dondo on 11/11/25.
//


#include "config.h"

// CONFIG

const float    rate_deg_s      = 8.0f;
const int8_t   dir_sign        = 1;      // +1 oder -1
// Soll: 360°
const uint32_t cnt_per_360_m3 = 5689;

MotorDef motor1;
MotorDef motor2;
MotorDef motor3;

PodDef pod;
PodCtrlState pod_ctrl;
