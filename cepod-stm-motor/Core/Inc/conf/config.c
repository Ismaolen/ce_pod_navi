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
//const uint32_t cnt_per_360_m3 = 5688;
// const uint32_t cnt_per_360_m3 = 5661;
const float    rate_deg_s      = 8.0f;
const int8_t   dir_sign        = 1;      // +1 oder -1

const uint32_t CTRL_PERIOD  = 20;     // ms: bewusst etwas größer, damit speed_ctrl_step nicht „0-Delta“ sieht
const uint32_t LOOP_SLEEP  = 1;     // ms

// cnt_per_360_m3 = 900 * (126 / 24) = 900 * 5.25 = 4725
// cnt_per_360_m3 = 900 * (152.71 / 24) = 5726.625u
// cnt_per_360_m3 = 900 * (151,7 / 24) = 5688
// cnt_per_360_m3 = 900 * (151,5 / 24) = 5681


// Soll: 360°

// Ist: 360° + Δ (Δ = 1..2°)
// cnt_per_360_neu= cnt_per_360_alt * ( (360) / ( 360 + Δ) )
// Δ = 1° → neu ≈ 5688 * 360/361 ≈ 5672
// Δ = 2° → neu ≈ 5688 * 360/362 ≈ 5656
// Δ = 3° → neu ≈ 5688 * 360/363 ≈ 5641
// const uint32_t cnt_per_360_m3 = 5670; ///  Bei der kleinen Batterie funktioniert es besser.
// const uint32_t cnt_per_360_m3 = 5647; ///  Mit der größeren Batterie funktioniert es gut. // Die Abweichung ist sehr minimal bei der Drehung Drehung




const uint32_t cnt_per_360_m3 = 5646; ///  Mit der größeren Batterie funktioniert es gut.






MotorDef motor1;
MotorDef motor2;
MotorDef motor3;

PodDef pod;
PodCtrlState pod_ctrl;
