//
// Created by dondo on 11/11/25.
//




#include "rotation/Inc/rotate_in_place.h"
#include <math.h>
#include <stdint.h>
#include "tim.h"

#include "conf/config.h"
#include <stdint.h>
#include <stdio.h>

#include "rotation/Inc/usb_ring.h"








// send short pulse (blocking, short OK)
void sync_pulse_ms(uint32_t ms)
{
  HAL_GPIO_WritePin(SYNC_OUT_GPIO_Port, SYNC_OUT_Pin, GPIO_PIN_SET);
  // tim6_delay_ms(ms);   // oder dwt_delay_us(ms*1000)
  HAL_GPIO_WritePin(SYNC_OUT_GPIO_Port, SYNC_OUT_Pin, GPIO_PIN_RESET);
}




// Alle 5–20 ms aufrufen (nicht öfter nötig)
#define ENC_SIM_PERIOD_MS    1u          // Aufrufperiode
#define ENC_SIM_MIN_EDGES_HZ 1.0f         // Schweigeschwelle
#define ENC_SIM_CLK_HZ       1000000.0f   // Timer-Grundtakt bei PSC=169 → 1 MHz


/*
static void encoder_ab_sim_update(uint32_t now_ms)
{
  static uint32_t last_ms     = 0;
  static int32_t  last_cnt_m3 = 0;
  static uint32_t last_ARR    = 0;

  // Nur alle ENC_SIM_PERIOD_MS arbeiten
  // if ((now_ms - last_ms) < ENC_SIM_PERIOD_MS) return;
  uint32_t dt_ms = now_ms - last_ms;
  last_ms = now_ms;

  // 1) Motor3-Encoder abgreifen (TIM4)
  const int32_t cnt  = (int32_t)(*pod.m3->encoder);   // == (int32_t)htim4.Instance->CNT
  int32_t      dcnt = cnt - last_cnt_m3;
  last_cnt_m3       = cnt;

  // 2) counts/s → nur Betrag, Richtung ist egal
  float cps_abs = (float)((dcnt < 0) ? -dcnt : dcnt) * (1000.0f / (float)dt_ms);

  // RISING/RISING + OC-TOGGLE auf beiden Kanälen:
  // Wir wollen, dass die effektive Zählrate von TIM2 ≈ cps_abs ist.
  float toggle_rate = cps_abs;

  if (toggle_rate < ENC_SIM_MIN_EDGES_HZ) {
    // zu langsam → Ausgänge disable
    if ((TIM15->CCER & (TIM_CCER_CC1E | TIM_CCER_CC2E)) != 0u) {
      TIM15->CCER &= ~(TIM_CCER_CC1E | TIM_CCER_CC2E);
      last_ARR = 0u;
    }
    return;
  } else {
    // genug Drehzahl → Ausgänge enable
    if ((TIM15->CCER & (TIM_CCER_CC1E | TIM_CCER_CC2E)) == 0u) {
      TIM15->CCER |= (TIM_CCER_CC1E | TIM_CCER_CC2E);
    }
  }

  // Upcount + OC-TOGGLE → Toggles/s ≈ ENC_SIM_CLK_HZ / (ARR+1)
  // uint32_t ARR = (uint32_t)(ENC_SIM_CLK_HZ / toggle_rate) - 1u;
  uint32_t ARR = (uint32_t)(ENC_SIM_CLK_HZ / toggle_rate) - 1u;
  if (ARR < 1u) ARR = 1u;

  // Nur updaten, wenn sich ARR merklich ändert (sonst flackert's ständig)
  if (last_ARR == 0u ||
      (ARR > (last_ARR + last_ARR / 50u)) ||
      (ARR + ARR / 50u < last_ARR))
  {
    TIM15->ARR = ARR;

    // Feste Phasenlage: A führt B um 90° (Richtung egal)
    TIM15->CCR1 = 0u;
    // 04_01_2026 TIM15->CCR2 = (ARR + 1u) / 2u;
    TIM15->CCR2 = (ARR + 1u) / 2u; // 05_01_2026



    TIM15->EGR  = TIM_EGR_UG;  // Register übernehmen
    last_ARR    = ARR;
  }
}
*/

static void encoder_ab_sim_update(uint32_t now_ms)
{
  static uint32_t last_ms     = 0;
  static int32_t  last_cnt_m3 = 0;
  static uint32_t last_ARR    = 0;
  static int32_t  dcnt_acc = 0;
  static uint32_t ms_acc   = 0;
  // Nur alle ENC_SIM_PERIOD_MS arbeiten
  // if ((now_ms - last_ms) < ENC_SIM_PERIOD_MS) return;
  uint32_t dt_ms = now_ms - last_ms;
  last_ms = now_ms;

  if (dt_ms == 0) return;

  // 1) Motor3-Encoder abgreifen (TIM4)
  const int32_t cnt  = (int32_t)(*pod.m3->encoder);   // == (int32_t)htim4.Instance->CNT
  int32_t      dcnt = cnt - last_cnt_m3;
  last_cnt_m3       = cnt;





  // counts über Fenster sammeln (ABS, Richtung egal)
  dcnt_acc += (dcnt < 0) ? -dcnt : dcnt;
  ms_acc   += dt_ms;

  // erst alle 200ms neu berechnen (200..500ms ist okay)
  if (ms_acc < 200u) {
    return;  // ganz wichtig: letzte TIM15-Einstellung beibehalten
  }

  float cps_abs = (float)dcnt_acc * (1000.0f / (float)ms_acc);
  dcnt_acc = 0;
  ms_acc   = 0;

  float toggle_rate = cps_abs;


  if (toggle_rate < 0.1f) {   // wirklich still
    if ((TIM15->CCER & (TIM_CCER_CC1E | TIM_CCER_CC2E)) != 0u) {
      TIM15->CCER &= ~(TIM_CCER_CC1E | TIM_CCER_CC2E);
      last_ARR = 0u;
    }
    return;
  } else {
    // genug Drehzahl → Ausgänge enable
    if ((TIM15->CCER & (TIM_CCER_CC1E | TIM_CCER_CC2E)) == 0u) {
      TIM15->CCER |= (TIM_CCER_CC1E | TIM_CCER_CC2E);
    }
  }

  // Upcount + OC-TOGGLE → Toggles/s ≈ ENC_SIM_CLK_HZ / (ARR+1)
  // uint32_t ARR = (uint32_t)(ENC_SIM_CLK_HZ / toggle_rate) - 1u;
  uint32_t ARR = (uint32_t)(ENC_SIM_CLK_HZ / toggle_rate) - 1u;
  if (ARR < 1u) ARR = 1u;

  // Nur updaten, wenn sich ARR merklich ändert (sonst flackert's ständig)
  if (last_ARR == 0u ||
      (ARR > (last_ARR + last_ARR / 50u)) ||
      (ARR + ARR / 50u < last_ARR))
  {
    TIM15->ARR = ARR;

    // Feste Phasenlage: A führt B um 90° (Richtung egal)
    TIM15->CCR1 = 0u;
    // 04_01_2026 TIM15->CCR2 = (ARR + 1u) / 2u;
    TIM15->CCR2 = (ARR + 1u) / 4u; // 05_01_2026

    TIM15->EGR  = TIM_EGR_UG;  // Register übernehmen
    last_ARR    = ARR;
  }
}


































// kleine Hilfsfunktion: absoluter Wert für int32
static inline uint32_t uabs32(int32_t v) { return (uint32_t)((v < 0) ? -v : v); }

void rotate_in_place_deg_blocking(const float deg, const float rate_deg_s,
                                         const uint32_t cnt_per_360_m3,
                                         int8_t  dir_sign)   // +1 / -1
{
  if (dir_sign == 0) dir_sign = +1;

  // 1) Ziel in Counts (double für exakte Rundung)
  const double target_counts_d = ((double)cnt_per_360_m3) * ((double)deg / 360.0);
  const uint32_t target_counts = (uint32_t)llround(target_counts_d);

  // 2) sehr langsame Winkelgeschwindigkeit in rad/s
  const float omega = (rate_deg_s * (float)M_PI) / 180.0f;

  // 3) Derived helper: Counts pro Grad, min. Fortschritt & Toleranz in Counts
  const double cnt_per_deg_d   = (cnt_per_360_m3 / 360.0);
  const uint32_t min_step_counts = (uint32_t)llround(cnt_per_deg_d * (double)MIN_STEP_DEG);
  const uint32_t min_tol_counts  = (uint32_t)llround(cnt_per_deg_d * (double)MIN_TOL_DEG);



  bool start_sig_send_sucseffully = false;


  // 4) Safety/Heartbeat "primen", Regler aktivieren
  enable_motor(&motor1); enable_speed_ctrl(&motor1);
  enable_motor(&motor2); enable_speed_ctrl(&motor2);
  enable_motor(&motor3); enable_speed_ctrl(&motor3);






  pod_ctrl.last_heartbeat  = HAL_GetTick();
  pod_ctrl.good_heartbeats = MAX_GOOD_HEARTBEATS;
  pod.safe_mode            = false;

  // 5) In-place drehen (x=y=0)
  float dir_xy[2] = {0.0f, 0.0f};
  set_joint_movement(&pod, dir_xy, ((float)dir_sign) * omega);

  // 6) Start-Referenz & Zeitleisten
  const uint32_t cnt0        = (uint32_t)(htim4.Instance->CNT);
  const uint32_t t_start     = HAL_GetTick();
  uint32_t       last_ctrl_t = t_start;

  // Für Look-Ahead/Toleranz: erwarteter Schritt bis zum nächsten Kontrollzyklus
  const float dt_s = (float)CTRL_PERIOD_MS / 1000.0f;

  // Fortschritts-Watchdog
  uint32_t last_prog_counts = 0;
  uint32_t last_prog_t      = t_start;




  for (;;)
  {
    const uint32_t t = HAL_GetTick();

    // ===== Heartbeat selbst füttern (damit safe_mode nicht greift) =====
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
        enable_motor(&motor1); enable_speed_ctrl(&motor1);
        enable_motor(&motor2); enable_speed_ctrl(&motor2);
        enable_motor(&motor3); enable_speed_ctrl(&motor3);
        pod.safe_mode = false;
      }
    }

    // ===== Regler in fixer Periode takten =====
    if ((t - last_ctrl_t) >= CTRL_PERIOD_MS) {
      // 1) send START pulse
      if (!start_sig_send_sucseffully) {
        sync_pulse_ms(1);
        start_sig_send_sucseffully = true;
      }
      speed_ctrl_step(&motor1);
      speed_ctrl_step(&motor2);
      speed_ctrl_step(&motor3);
      encoder_ab_sim_update(HAL_GetTick());


      // Quadratur-Simulation nachführen (TIM15)
      // encoder_ab_sim_update(HAL_GetTick());


      last_ctrl_t = t;
    }


    // ===== Fortschritt Richtung Soll (wrap-sicher) =====
    const uint32_t cnt_now_u = (uint32_t)(htim4.Instance->CNT);
    const int32_t  d         = (int32_t)(cnt_now_u - cnt0);         // vorzeichenbehaftet
    const int32_t  d_dir_i   = ((int32_t)dir_sign) * d;             // nur Sollrichtung
    const uint32_t prog      = (d_dir_i >= 0) ? (uint32_t)d_dir_i : 0u;

    // ===== Look-Ahead/Toleranz wie Python =====
    // physikalisch erwartete Zunahme bis zum nächsten steuernden Schritt (2*Compare pro Periode berücksichtigen
    // ist hier nicht nötig, da wir in 'ω' denken): step_a = |ω| * dt
    const float    step_a_rad  = fabsf(omega) * dt_s * 1.2f; // *1.2 "look ahead"
    const double   step_a_deg  = (double)step_a_rad * (180.0 / M_PI);
    const uint32_t step_a_cnt  = (uint32_t)llround(step_a_deg * cnt_per_deg_d);

    const uint32_t tol_counts  = (step_a_cnt > min_tol_counts) ? step_a_cnt : min_tol_counts;
    // const uint32_t tol_counts  = 2;





    if ((t % 333) == 0) {


      /*
      printf("[ROT] prog=%lu  target=%lu  tol=%lu  deg=%lu\n",
             (unsigned long)prog,
             (unsigned long)target_counts,
             (unsigned long)tol_counts,
             (int32_t)
             (
               (unsigned long)prog * 360.0 / (unsigned long)cnt_per_360_m3)
               );
               */
      printf("[MOT] deg=%lu\n",
                   (int32_t)
                   (
                     (unsigned long)prog * 360.0 / (unsigned long)cnt_per_360_m3)
                     );

    }




    usb_tx_service();

    // 10-ms-Takt einhalten – im Wait noch mal TX pumpen #2#
    while (HAL_GetTick() - t < 1) {
      usb_tx_service();      // Puffer leeren, falls USB beschäftigt
    }


    // Ziel erreicht?
    if (prog + tol_counts >= target_counts) {
      sync_pulse_ms(1);
      break;
    }

    // Fortschritt-Watchdog (≥ 1° seit letzter Marke?)
    if (prog >= last_prog_counts + (min_step_counts ? min_step_counts : 1u)) {
      last_prog_counts = prog;
      last_prog_t      = t;
    } else if ((t - last_prog_t) > STALL_DT_MS) {
      // Keine Fortschritte → sicher abbrechen
      break;
    }

    // HAL_Delay(LOOP_SLEEP); // kleine Ruhe (schont CPU), CTRL_PERIOD taktet den Regler ohnehin
  }












  // ===== Robuster Stop (Mehrheitsentscheid wie Python) =====
  set_joint_movement(&pod, dir_xy, 0.0f);

  uint8_t win[STOP_WIN_SIZE] = {0};
  uint8_t win_pos = 0;
  uint32_t t0_stop = HAL_GetTick();
  uint32_t last_cnt = (uint32_t)(htim4.Instance->CNT);


  for (;;) {
    // PWM "hart" auf 0 halten (falls noch Rest-Sollwerte reinsickern)
    *(motor1.in1_ccr) = *(motor1.in2_ccr) = 0;
    *(motor2.in1_ccr) = *(motor2.in2_ccr) = 0;
    *(motor3.in1_ccr) = *(motor3.in2_ccr) = 0;

    HAL_Delay(20);

    const uint32_t cnt_now = (uint32_t)(htim4.Instance->CNT);
    const uint32_t dabs    = uabs32((int32_t)(cnt_now - last_cnt));
    last_cnt = cnt_now;

    const uint8_t still = (dabs <= STOP_STILL_THRESH_CNT) ? 1u : 0u;
    win[win_pos] = still;
    win_pos = (uint8_t)((win_pos + 1) % STOP_WIN_SIZE);

    // 3 von 5 "still"?
    uint8_t sum = 0;
    for (uint8_t i = 0; i < STOP_WIN_SIZE; ++i) sum += win[i];
    if (sum >= 3) break;

    if ((HAL_GetTick() - t0_stop) > STOP_CONFIRM_MS) break;
  }

  // endgültig still
  set_joint_movement(&pod, dir_xy, 0.0f);
  *(motor1.in1_ccr) = *(motor1.in2_ccr) = 0;
  *(motor2.in1_ccr) = *(motor2.in2_ccr) = 0;
  *(motor3.in1_ccr) = *(motor3.in2_ccr) = 0;

  HAL_Delay(150);
}

























/*
// --- Einmal-Rotation auf der Stelle (blocking) -----------------------------
// Nutzt Motor3-Encoder (TIM4->CNT)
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

  // --- Start-Zähler erfassen (Motor3-Encoder/TIM4 ---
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



