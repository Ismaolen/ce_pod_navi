//
// Created by dondo on 11/11/25.
//

#ifndef CEPOD_STM_MOTOR_ROTATE_IN_PLACE_H
#define CEPOD_STM_MOTOR_ROTATE_IN_PLACE_H


#include <stdint.h>



// ===
void rotate_in_place_deg_blocking(const float deg, const float rate_deg_s,
                                         const uint32_t cnt_per_360_m3,
                                         int8_t  dir_sign);

/* Wird bei einer tatsächlichen TIM15-CH2-Vergleichsflanke aufgerufen. */
void encoder_ab_sim_on_tim15_ch2_irq(void);





















/*
// --- Einmal-Rotation auf der Stelle (blocking) -----------------------------
static void rotate_in_place_deg_blocking2(const float deg, const float rate_deg_s,
                                         const uint32_t cnt_per_360_m3,
                                         int8_t  dir_sign)   // +1 / -1
{
  if (dir_sign == 0) dir_sign = +1;


  // --- Ziel in Encoder-Counts: rechne in Double, runde dann ---


  const double target_counts_d = ((double)cnt_per_360_m3) * ((double)deg / 360.0);
  const uint32_t target_counts = (uint32_t)llround(target_counts_d);


  //  uint32_t target_counts = (uint32_t)llroundf(cnt_per_360_m3 * (deg / 360.0f));



  // - sehr langsame Winkelgeschwindigkeit in rad/s ---
  const float omega = (rate_deg_s * (float)M_PI) / 180.0f;


  // (Sicherstellen, dass die Motorregler aktiv sind)
  enable_motor(&motor1); enable_speed_ctrl(&motor1);
  enable_motor(&motor2); enable_speed_ctrl(&motor2);
  enable_motor(&motor3); enable_speed_ctrl(&motor3);

  // Heartbeat sofort „primen“, damit keine Safe-Mode-Sperre greift
  pod_ctrl.last_heartbeat  = HAL_GetTick();
  pod_ctrl.good_heartbeats = MAX_GOOD_HEARTBEATS;
  pod.safe_mode            = false;



  // --- In-place drehen (x=y=0) ---
  float dir_xy[2] = {0.0f, 0.0f};
  set_joint_movement(&pod, dir_xy, ((float)dir_sign) * omega);

  // --- Start-Zähler erfassen (Motor3-Encoder/TIM4 ) ---
  const uint32_t cnt0 = (uint32_t)(htim4.Instance->CNT);

  // --- Timeout als Netz & dämpfende Wartezeit pro Loop ---
  const uint32_t t_start     = HAL_GetTick();
  const uint32_t TIMEOUT_MS  = 60000;

  uint32_t       last_ctrl_ms = t_start;

  for (;;) {
    // ====== HEARTBEAT / SAFETY GATE (selbst-gefüttert) ======
    const  uint32_t t = HAL_GetTick();

    // Wir füttern den Heartbeat selbst, damit die Regler während
    // der Rotation nicht in safe_mode fallen:
    pod_ctrl.last_heartbeat = t;

    if (t - pod_ctrl.last_heartbeat > HEARTBEAT_MAXTIME) {
      pod.safe_mode = true;
      disable_motor(&motor1);
      disable_motor(&motor2);
      disable_motor(&motor3);
      pod_ctrl.good_heartbeats = 0;
    } else {
      if (pod_ctrl.good_heartbeats < MAX_GOOD_HEARTBEATS) {
        pod_ctrl.good_heartbeats++;
      }
      if ((pod.safe_mode == true) && (pod_ctrl.good_heartbeats == MAX_GOOD_HEARTBEATS)) {
        enable_motor(&motor1);
        enable_speed_ctrl(&motor1);
        enable_motor(&motor2);
        enable_speed_ctrl(&motor2);
        enable_motor(&motor3);
        enable_speed_ctrl(&motor3);
        pod.safe_mode = false;
      }
    }

    // ====== Regler laufen lassen ======
    // ===== Regler mit definierter Schrittweite takten =====
   if ((t - last_ctrl_ms) >= CTRL_PERIOD) {
    speed_ctrl_step(&motor1);
    speed_ctrl_step(&motor2);
    speed_ctrl_step(&motor3);
      last_ctrl_ms = t;
   }

    // ====== Fortschritt in Soll-Richtung prüfen (wrap-sicher) ======
    const  uint32_t cnt_now = (uint32_t)(htim4.Instance->CNT);
    const int32_t  d       = (int32_t)(cnt_now - cnt0);   // vorzeichenbehaftet
    const int32_t  d_dir_i = ((int32_t)dir_sign) * d;        // nur Sollrichtung

    const uint32_t prog = (d_dir_i >= 0) ? (uint32_t)d_dir_i : 0u;




    if (prog >= target_counts) break;
    if ((t - t_start) > TIMEOUT_MS) break;

    HAL_Delay(LOOP_SLEEP);

  }

  // --- sauber stoppen (Soll=0, PWM=0) ---
  set_joint_movement(&pod, dir_xy, 0.0f);
  *(motor1.in1_ccr) = *(motor1.in2_ccr) = 0;
  *(motor2.in1_ccr) = *(motor2.in2_ccr) = 0;
  *(motor3.in1_ccr) = *(motor3.in2_ccr) = 0;

  // kleine Haltezeit
  HAL_Delay(150);
}
*/






#endif //CEPOD_STM_MOTOR_ROTATE_IN_PLACE_H