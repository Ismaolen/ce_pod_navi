//
// Created by dondo on 11/11/25.
//




#include "rotation/Inc/rotate_in_place.h"
#include <math.h>
#include <stdint.h>
#include "tim.h"
#include "conf/config.h"
#include "adc.h"
#include "rotation/Inc/usb_ring.h"


typedef struct __attribute__((packed)) {
  uint16_t c1;
  uint16_t c2;
  uint16_t c3;
  uint32_t t0_ms;
} UsbRotEnc0Payload;

enum {
  USB_BAT_FLAG_START    = 0x01,
  USB_BAT_FLAG_PERIODIC = 0x02,
  USB_BAT_FLAG_END      = 0x03,

  USB_STATUS_FLAG_ENC0  = 0x10,

  USB_ERR_STOP_WARN     = 0x1001,
  USB_ERR_STOP_ABORT    = 0x1002
};





// send short pulse (blocking, short OK)
void sync_pulse_ms(uint32_t ms)
{
  HAL_GPIO_WritePin(SYNC_OUT_GPIO_Port, SYNC_OUT_Pin, GPIO_PIN_SET);
  tim6_delay_ms(ms);
  // // oder dwt_delay_us(ms*1000)
  HAL_GPIO_WritePin(SYNC_OUT_GPIO_Port, SYNC_OUT_Pin, GPIO_PIN_RESET);
}




// Alle 5–20 ms aufrufen (nicht öfter nötig)
#define ENC_SIM_PERIOD_MS    1u          // Aufrufperiode
#define ENC_SIM_MIN_EDGES_HZ 1.0f         // Schweigeschwelle
#define ENC_SIM_CLK_HZ       1000000.0f   // Timer-Grundtakt bei PSC=169 → 1 MHz





static volatile uint8_t encsim_reset_req = 0;


static inline void tim15_encoder_sim_stop_clean(void)
{
  // Outputs aus
  TIM15->CCER &= ~(TIM_CCER_CC1E | TIM_CCER_CC2E);

  // Timer stoppen
  TIM15->CR1 &= ~TIM_CR1_CEN;

  // Force inactive auf beiden Kanälen (verhindert Glitch beim nächsten Start)
  // OC1M bits: CCMR1[6:4], OC2M: CCMR1[14:12]
  TIM15->CCMR1 = (TIM15->CCMR1 & ~((7u<<4) | (7u<<12))) | (4u<<4) | (4u<<12);

  // Counter/Flags reset
  TIM15->CNT = 0;
  TIM15->SR  = 0;
  TIM15->EGR = TIM_EGR_UG;
}

static inline void tim15_encoder_sim_start_safe(uint32_t arr)
{
  tim15_encoder_sim_stop_clean();

  TIM15->ARR  = arr;
  TIM15->CCR1 = 0u;
  TIM15->CCR2 = (arr + 1u) / 4u;     // 90° Phase

  // Toggle Mode wieder setzen
  TIM15->CCMR1 = (TIM15->CCMR1 & ~((7u<<4) | (7u<<12))) | (3u<<4) | (3u<<12);

  TIM15->CNT = 0;
  TIM15->SR  = 0;
  TIM15->EGR = TIM_EGR_UG;

  TIM15->CR1 |= TIM_CR1_CEN;
  TIM15->CCER |= (TIM_CCER_CC1E | TIM_CCER_CC2E);
}

static void encoder_ab_sim_update(uint32_t now_ms)
{

  static uint32_t last_ms     = 0;
  static int32_t  last_cnt_m3 = 0;
  static uint32_t last_ARR    = 0;
  static int32_t  dcnt_acc = 0;
  static uint32_t ms_acc   = 0;
  // Nur alle ENC_SIM_PERIOD_MS arbeiten
  // if ((now_ms - last_ms) < ENC_SIM_PERIOD_MS) return;
  if (encsim_reset_req) {
    encsim_reset_req = 0;
    last_ms     = now_ms;
    last_cnt_m3 = (int32_t)(*pod.m3->encoder);
    last_ARR    = 0u;
    dcnt_acc    = 0;
    ms_acc      = 0;
    return;
  }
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

  // erst alle 20ms oder 200ms neu berechnen?##TODO
  if (ms_acc < 200u) {
    return;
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




static void rot_send_start(const float deg, const float rate_deg_s,
                           const int8_t dir_sign,
                            const uint32_t target_counts,
                            const uint32_t tol_counts)
 {
   UsbRotStartPayload rot_start = {
     .deg_cmd    = deg,
     .rate_deg_s = rate_deg_s,
     .dir_sign   = dir_sign,
     .reserved   = {0, 0, 0},
     .target_cnt = target_counts,
     .tol_cnt    = tol_counts
  };
   usb_send_packet(USB_PKT_ROT_START, USB_PKT_FLAG_NONE,
                   &rot_start, sizeof(rot_start));
 }

static void rot_send_enc0(const uint16_t c10, const uint16_t c20,
                           const uint16_t c30, const uint32_t t_start)
 {
   UsbRotEnc0Payload enc0 = {
     .c1    = c10,
     .c2    = c20,
     .c3    = c30,
     .t0_ms = t_start
   };
   usb_send_packet(USB_PKT_STATUS, USB_STATUS_FLAG_ENC0,
                   &enc0, sizeof(enc0));
 }

 static void rot_send_bat_start(const Millivolt bat_start_mv)
 {
   UsbBatPayload bat_start = {
     .start_mv = (uint16_t)bat_start_mv,
     .last_mv  = (uint16_t)bat_start_mv,
     .min_mv   = (uint16_t)bat_start_mv,
     .max_mv   = (uint16_t)bat_start_mv,
     .scale    = 0.0f
   };
   usb_send_packet(USB_PKT_BAT, USB_BAT_FLAG_START,
                   &bat_start, sizeof(bat_start));
}

 static void rot_send_bat_periodic(const Millivolt bat_start_mv,
                                   const Millivolt bat_mv,
                                   const Millivolt bat_min_mv,
                                 const Millivolt bat_max_mv)
{
   UsbBatPayload bat_periodic = {
     .start_mv = (uint16_t)bat_start_mv,
     .last_mv  = (uint16_t)bat_mv,
     .min_mv   = (uint16_t)bat_min_mv,
     .max_mv   = (uint16_t)bat_max_mv,
     .scale    = 0.0f
   };
   usb_send_packet(USB_PKT_BAT, USB_BAT_FLAG_PERIODIC,
                   &bat_periodic, sizeof(bat_periodic));
}

static void rot_send_run(const uint32_t t_rel_ms, const uint32_t prog,
                          const int32_t deg_now, const int32_t err_cnt,
                          const uint32_t tol_counts)
{
   UsbRotRunPayload rot_run = {
     .t_rel_ms = t_rel_ms,
     .prog     = prog,
     .deg_now  = (float)deg_now,
     .err_cnt  = err_cnt,
     .tol_cnt  = tol_counts
   };
   usb_send_packet(USB_PKT_ROT_RUN, USB_PKT_FLAG_NONE,
                   &rot_run, sizeof(rot_run));
}

static void rot_send_reach(const uint32_t t_rel_ms, const uint32_t prog,
                            const double deg_prog, const uint32_t target_counts,
                            const uint32_t tol_counts,
                            const uint32_t cnt_per_360_m3)
{
   UsbRotReachPayload rot_reach = {
     .t_rel_ms   = t_rel_ms,
     .prog       = prog,
     .deg_prog   = (float)deg_prog,
     .target_cnt = target_counts,
     .tol_cnt    = tol_counts,
     .tol_deg    = (float)((double)tol_counts * 360.0 / (double)cnt_per_360_m3)
   };
   usb_send_packet(USB_PKT_ROT_REACH, USB_PKT_FLAG_NONE,
                   &rot_reach, sizeof(rot_reach));
}
 static void rot_send_stop_dbg(const uint16_t dt_ms, const uint16_t dmed,
                               const uint16_t a1, const uint16_t a2,
                               const uint16_t a3)
{
   UsbStopDbgPayload stop_dbg = {
     .dt_ms = dt_ms,
     .dmed  = dmed,
     .a1    = a1,
     .a2    = a2,
     .a3    = a3
  };
   usb_send_packet(USB_PKT_STOP_DBG, USB_PKT_FLAG_NONE,
                   &stop_dbg, sizeof(stop_dbg));
}

static void rot_send_error(const uint16_t code,
                            const uint32_t arg0, const uint32_t arg1)
{
   UsbErrorPayload stop_err = {
     .code = code,
     .arg0 = arg0,
     .arg1 = arg1
   };
   usb_send_packet(USB_PKT_ERROR, USB_PKT_FLAG_NONE,
                   &stop_err, sizeof(stop_err));
}

 static void rot_send_end(const uint32_t prog_end, const double deg_end,
                          const float deg_cmd, const double deg_err,
                         const uint32_t u1_end, const uint32_t u2_end,
                          const uint32_t u3_end)
{
   UsbRotEndPayload rot_end = {
     .prog_end = prog_end,
     .deg_end  = (float)deg_end,
     .deg_cmd  = deg_cmd,
     .deg_err  = (float)deg_err,
     .u1       = u1_end,
     .u2       = u2_end,
     .u3       = u3_end
   };
   usb_send_packet(USB_PKT_ROT_END, USB_PKT_FLAG_NONE,
                   &rot_end, sizeof(rot_end));
}

static void rot_send_bat_end(const Millivolt bat_start_mv,
                             const Millivolt bat_last_mv,
                              const Millivolt bat_min_mv,
                              const Millivolt bat_max_mv)
{
  // Batterie-Zusammenfassung für diese Drehung
  // start = Spannung vor Beginn
  // last  = zuletzt gemessener Wert
  // min   = kleinster Wert während der Drehung
  // max   = größter Wert während der Drehung
   UsbBatPayload bat_end = {
     .start_mv = (uint16_t)bat_start_mv,
    .last_mv  = (uint16_t)bat_last_mv,
     .min_mv   = (uint16_t)bat_min_mv,
     .max_mv   = (uint16_t)bat_max_mv,
     .scale    = 0.0f
   };
   usb_send_packet(USB_PKT_BAT, USB_BAT_FLAG_END,
                   &bat_end, sizeof(bat_end));
}
























static inline uint32_t uabs32(int32_t v) { return (uint32_t)((v < 0) ? -v : v); }

// kleine Hilfsfunktion: absoluter Wert für int32

static inline uint32_t median3_u32(uint32_t a, uint32_t b, uint32_t c)
{
  if (a > b) { uint32_t t=a; a=b; b=t; }
  if (b > c) { uint32_t t=b; b=c; c=t; }
  if (a > b) { uint32_t t=a; a=b; b=t; }
  return b;
}

static Millivolt MeasureBatteryVoltageAvg(uint8_t n)
{
  if (n == 0) n = 1;

  uint32_t sum = 0;
  for (uint8_t i = 0; i < n; ++i) {
    sum += (uint32_t)MeasureBatteryVoltage();
  }

  return (Millivolt)(sum / n);
}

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
  const uint16_t c10 = get_encoder(pod.m1);
  const uint16_t c20 = get_encoder(pod.m2);
  const uint16_t c30 = get_encoder(pod.m3);
  const uint32_t t_start     = HAL_GetTick();
  uint32_t       last_ctrl_t = t_start;
  uint32_t       last_f_t = t_start;

  // Für Look-Ahead/Toleranz: erwarteter Schritt bis zum nächsten Kontrollzyklus
  const float dt_s = (float)CTRL_PERIOD_MS / 1000.0f;

  // Fortschritts-Watchdog
  uint32_t last_prog_counts = 0;
  uint32_t last_prog_t      = t_start;

  // ===== Batterie-Debug =====
  // Einmalige Startmessung der Batteriespannung
  const Millivolt bat_start_mv = MeasureBatteryVoltageAvg(16);

  // Letzter gemessener Wert während der Drehung
  Millivolt bat_last_mv = bat_start_mv;

  // Kleinster und größter gemessener Wert während der Drehung
  Millivolt bat_min_mv  = bat_start_mv;
  Millivolt bat_max_mv  = bat_start_mv;

  // Zeitmarke für die periodische Batterie-Debug-Ausgabe
  // -> damit nicht in jedem Loop gemessen/gedruckt wird
  uint32_t last_bat_dbg_t = t_start;

  bool reached = false;
  uint32_t t_reach_ms = 0;
  int32_t last_run_deg = -1;

  bool sync_pulse_start = false;

  for (;;){
    const uint32_t t = HAL_GetTick();
    pod_ctrl.last_heartbeat = t;   // Heartbeat füttern, damit safe_mode NICHT triggert

    // ===== Heartbeat selbst füttern (damit safe_mode nicht greift) =====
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

    if ((t - last_f_t) >= (TOF_PERIOD_MS) ) {
      if (!start_sig_send_sucseffully) {
        encsim_reset_req = 1;

        // Der mittlere zeitliche Versatz zwischen Motor-Winkel und passendem ToF-Frame betrug bei den Messungen:
        /*
        2800u 18:46: -107.3 ms (Raspi), -137.6 ms (STM)
        3000u 19:34: -41.6 ms (Raspi), -69.6 ms (STM)
        21:14 / 3160u: +4.4 ms (Raspi), -24.3 ms (STM)
        22:01 / 3080u: -3.9 ms (Raspi), -37.6 ms (STM)
        Die mittlere absolute Zeitdifferenz betrug:

        18:46: 107.3 ms (Raspi), 137.6 ms (STM)
        19:34: 45.5 ms (Raspi), 69.6 ms (STM)
        21:14 / 3160u: 47.8 ms (Raspi), 43.2 ms (STM)
        22:01 / 3080u: 60.3 ms (Raspi), 53.3 ms (STM)
        */
        // tim15_encoder_sim_start_safe(2800u);

        // tim15_encoder_sim_start_safe(3000u);
        // tim15_encoder_sim_start_safe(3110u);
        tim15_encoder_sim_start_safe(3110u);

        start_sig_send_sucseffully = true;

        // "[ROT] START deg_cmd=%.2f rate=%.2f dir=%d target_cnt=%lu min_tol=%lu min_step=%lu\r\n",
        rot_send_start(deg, rate_deg_s, dir_sign, target_counts, min_tol_counts);

        // "[ROT] ENC0 c1=%u c2=%u c3=%u t0=%lu\r\n"
        rot_send_enc0(c10, c20, c30, t_start);


        // Batterie-Startwert einmal ausgeben
        // So sieht man in den Tests direkt, mit welcher Spannung die Drehung begonnen hat
        // "[BAT] START bat=%lumV\r\n"
        rot_send_bat_start(bat_start_mv);
      }
      encoder_ab_sim_update(HAL_GetTick());
      last_f_t = t;
    }

    // ===== Regler in fixer Periode takten =====
    if ((t - last_ctrl_t) >= CTRL_PERIOD_MS) {

      // 1) send START pulse
      // if (!start_sig_send_sucseffully) {
        // sync_pulse_ms(1);

        // Diese ist wichtig damit Tim15 zwischen Drehungen resetet wird,
        // sodass Tim15 nicht bei einem undefinierten Zustand anfängt
        // Flanken zu simulieren, was zu unvorhersehbaren
        // Verhalten auf der STM-TOF führt.
        // Dieses Reset ist bei eine einzige Drehung nicht pflicht. Allerdings bei mehr als eine Drehung entscheidend.
        // 1) sicherstellen: vorher wirklich keine Flanken
        // encsim_reset_req = 1;
        // 3) Encoder-Sim sauber starten (ab jetzt darf ToF zählen)
        //#TODO
        // Entscheidende Parameter
        // größeres arr → langsamere Encoder-Simulation
        // kleineres arr → schnellere Encoder-Simulation
        // z.B.
        // 50000 = langsam
        // 1000 = viel schneller
        // Wenn diese Wert geändert wird, dann ändert sich für stm-tof folgendes:
        // dann änderst du für STM-TOF:
        //    - wie schnell die simulierten Encoder-Flanken kommen
        //    - wie schnell der Winkel auf STM-TOF hochzählt
        //    - wie viele Grad/Frames STM-TOF bis zum End-SYNC noch schafft
        /// tim15_encoder_sim_start_safe(5300u);
        //
        // tim15_encoder_sim_start_safe(2500u);
        // tim15_encoder_sim_start_safe(2800u);

        // start_sig_send_sucseffully = true;

        // "[ROT] START deg_cmd=%.2f rate=%.2f dir=%d target_cnt=%lu min_tol=%lu min_step=%lu\r\n",
        // rot_send_start(deg, rate_deg_s, dir_sign, target_counts, min_tol_counts);

        // "[ROT] ENC0 c1=%u c2=%u c3=%u t0=%lu\r\n"
        // rot_send_enc0(c10, c20, c30, t_start);


        // Batterie-Startwert einmal ausgeben
        // So sieht man in den Tests direkt, mit welcher Spannung die Drehung begonnen hat
        // "[BAT] START bat=%lumV\r\n"
        // rot_send_bat_start(bat_start_mv);
      // }


      // encoder_ab_sim_update(HAL_GetTick());
      speed_ctrl_step(&motor1);
      speed_ctrl_step(&motor2);
      speed_ctrl_step(&motor3);


      last_ctrl_t = t;
    }

    if (!sync_pulse_start) {
      sync_pulse_ms(1);
      sync_pulse_start = true;
    }



    // ===== Fortschritt Richtung Soll (wrap-sicher) =====
    const uint16_t c1 = get_encoder(pod.m1);
    const uint16_t c2 = get_encoder(pod.m2);
    const uint16_t c3 = get_encoder(pod.m3);

    // wrap-sicher (16-bit): int16 Subtraktion
    const int16_t d1 = (int16_t)(c1 - c10);
    const int16_t d2 = (int16_t)(c2 - c20);
    const int16_t d3 = (int16_t)(c3 - c30);

    // nur Sollrichtung zählen
    const int32_t p1 = (int32_t)dir_sign * (int32_t)d1;
    const int32_t p2 = (int32_t)dir_sign * (int32_t)d2;
    const int32_t p3 = (int32_t)dir_sign * (int32_t)d3;

    const uint32_t u1 = (p1 > 0) ? (uint32_t)p1 : 0u;
    const uint32_t u2 = (p2 > 0) ? (uint32_t)p2 : 0u;
    const uint32_t u3 = (p3 > 0) ? (uint32_t)p3 : 0u;

    // Average Fortschritt (robuster als nur ein Rad)
    const uint32_t prog = median3_u32(u1, u2, u3);

    // ===== Look-Ahead/Toleranz wie Python =====
    // physikalisch erwartete Zunahme bis zum nächsten steuernden Schritt (2*Compare pro Periode berücksichtigen
    // ist hier nicht nötig, da wir in 'ω' denken): step_a = |ω| * dt
    // const float    step_a_rad  = fabsf(omega) * dt_s * 1.2f; // *1.2 "look ahead"
    const float    step_a_rad  = fabsf(omega) * dt_s * 0.6f; // *1.2 "look ahead"
    const double   step_a_deg  = (double)step_a_rad * (180.0 / M_PI);
    const uint32_t step_a_cnt  = (uint32_t)llround(step_a_deg * cnt_per_deg_d);

    const uint32_t tol_counts  = 1;

    usb_tx_service();


    // ===== Batterie-Debug nur selten ausgeben =====
    // Nicht in jedem Loop messen, sondern z. B. nur einmal pro 2-Sekunde.
    // Grund: MeasureBatteryVoltage() ist blockierend und soll die Regelung nicht stören.
    if ((t - last_bat_dbg_t) >= 4000u) {
      last_bat_dbg_t = t;

      // Aktuelle Batteriespannung messen
      const Millivolt bat_mv = MeasureBatteryVoltageAvg(16);
      bat_last_mv = bat_mv;

      // Min/Max während dieser Drehung mitführen
      if (bat_mv < bat_min_mv) bat_min_mv = bat_mv;
      if (bat_mv > bat_max_mv) bat_max_mv = bat_mv;

      // Aktuellen Fortschritt zusätzlich mit ausgeben,
      // damit man Batteriespannung und Drehfortschritt zusammen sehen kann
      const double deg_prog = (double)prog * 360.0 / (double)cnt_per_360_m3;
      // "[BAT] t=%lu bat=%lumV prog=%lu (%.2fdeg)\r\n"
      rot_send_bat_periodic(bat_start_mv, bat_mv, bat_min_mv, bat_max_mv);
    }

    int32_t deg_now = (int32_t)((prog * 360u + (cnt_per_360_m3 / 2u)) / cnt_per_360_m3);

    if (deg_now != last_run_deg) {
      last_run_deg = deg_now;
      const int32_t err_cnt = (int32_t)target_counts - (int32_t)prog;


      // "[ROT] RUN t=%lu prog=%lu (%.2fdeg) err_cnt=%ld tol=%lu\r\n"
      rot_send_run((uint32_t)(t - t_start), prog, deg_now, err_cnt, tol_counts);

      }

    // 10-ms-Takt einhalten – im Wait noch mal TX pumpen
    while (HAL_GetTick() - t < 1) {
      usb_tx_service();      // Puffer leeren, falls USB beschäftigt
    }

    // Ziel erreicht? // Für die letzten Counts kein frühes REACH mehr
    if (prog >= target_counts) {
      t_reach_ms = HAL_GetTick();
      const uint32_t t_reach = HAL_GetTick();
      const double deg_prog = (double)prog * 360.0 / (double)cnt_per_360_m3;

      // "[ROT] REACH t=%lu prog=%lu (%.2fdeg) target=%lu tol=%lu (%.2fdeg)\r\n"
      rot_send_reach((uint32_t)(t_reach - t_start), prog, deg_prog, target_counts, tol_counts, cnt_per_360_m3);

      reached = true;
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
  }

  encoder_ab_sim_update(HAL_GetTick());



  // ===== Robuster Stop (Median über 3 Encoder, Timeout != Erfolg) =====
  // Ziel erreicht -> Bewegungssoll sofort auf 0
  set_joint_movement(&pod, dir_xy, 0.0f);

  // PID-Zustände löschen, damit nichts nachschiebt
  motor_pid_reset(&motor1);
  motor_pid_reset(&motor2);
  motor_pid_reset(&motor3);


  motor1.speed_target = 0;
  motor2.speed_target = 0;
  motor3.speed_target = 0;

  motor1.cur_speed = 0;
  motor2.cur_speed = 0;
  motor3.cur_speed = 0;


  uint8_t  win[STOP_WIN_SIZE] = {0};
  uint8_t  win_pos = 0;

  const uint32_t t0_stop = HAL_GetTick();
  uint32_t last_c1 = (uint32_t)get_encoder(pod.m1);
  uint32_t last_c2 = (uint32_t)get_encoder(pod.m2);
  uint32_t last_c3 = (uint32_t)get_encoder(pod.m3);

  // 3/5-Mehrheit verallgemeinert: bei 7 -> 5, bei 5 -> 3, etc.
  const uint8_t need = (uint8_t)((STOP_WIN_SIZE * 3u + 4u) / 5u);

  bool warned_timeout = false;



  for (;;) {
    // WICHTIG: TIM15-Sim auch im Auslauf weiter nachführen
    encoder_ab_sim_update(HAL_GetTick());

    // PWM hart auf 0 (coast).
    set_motor_pwm(&motor1, 0);
    set_motor_pwm(&motor2, 0);
    set_motor_pwm(&motor3, 0);
    tim6_delay_ms(10);



    const uint16_t c1 = get_encoder(pod.m1);
    const uint16_t c2 = get_encoder(pod.m2);
    const uint16_t c3 = get_encoder(pod.m3);

    // wrap-sicheres Delta (uint16 -> int16)
    const int16_t d1 = (int16_t)((uint16_t)c1 - (uint16_t)last_c1);
    const int16_t d2 = (int16_t)((uint16_t)c2 - (uint16_t)last_c2);
    const int16_t d3 = (int16_t)((uint16_t)c3 - (uint16_t)last_c3);

    last_c1 = c1;
    last_c2 = c2;
    last_c3 = c3;

    const uint32_t a1 = uabs32((int32_t)d1);
    const uint32_t a2 = uabs32((int32_t)d2);
    const uint32_t a3 = uabs32((int32_t)d3);

    // robust: Median der 3 Encoder-Schritte
    const uint32_t dmed = median3_u32(a1, a2, a3);

    if (dmed > STOP_STILL_THRESH_CNT) {
      // nur selten loggen (z.B. alle 200ms)
      static uint32_t last_stop_dbg = 0;
      uint32_t nowms = HAL_GetTick();
      if ((nowms - last_stop_dbg) >= 200u) {
        last_stop_dbg = nowms;

        // "[STOP] dt=%lu dmed=%lu (a1=%lu a2=%lu a3=%lu)\r\n"
        rot_send_stop_dbg((uint16_t)(nowms - t0_stop), (uint16_t)dmed, (uint16_t)a1, (uint16_t)a2, (uint16_t)a3);

      }
    }

    const uint8_t still = (dmed <= STOP_STILL_THRESH_CNT) ? 1u : 0u;

    win[win_pos] = still;
    win_pos = (uint8_t)((win_pos + 1u) % STOP_WIN_SIZE);

    uint8_t sum = 0;
    for (uint8_t i = 0; i < STOP_WIN_SIZE; ++i) sum += win[i];

    if (sum >= need) {
      // wirklich still -> Erfolg
      break;
    }
    // Timeout ist jetzt KEIN Erfolg mehr: wir warnen nur, laufen aber weiter,
    // damit der Roboter nicht "halb rollend" als fertig gilt.
    const uint32_t dt = HAL_GetTick() - t0_stop;
    if (!warned_timeout && (dt > STOP_CONFIRM_MS)) {
      warned_timeout = true;


      // "[STOP] WARN: still not reached after %lu ms (dmed=%lu, thresh=%u). Waiting...\r\n" STOP_STILL_THRESH_CNT
      rot_send_error(USB_ERR_STOP_WARN, dt, dmed);

    }
    // Hard-Cap gegen Endlos-Hängen (optional, aber sinnvoll):
    // 5 Sekunden nach STOP_CONFIRM_MS -> Abbruch, aber NICHT "erfolgreich".
    if (dt > (STOP_CONFIRM_MS + 5000u)) {

      // "[STOP] ERROR: still not reached after %lu ms -> abort stop-check.\r\n"
      rot_send_error(USB_ERR_STOP_ABORT, dt, dmed);
      // optional safe_mode setzen oder sofort returnen
      // Wir brechen nur aus der Stop-Schleife aus, aber markieren es als Problem.
      break;
    }


  }

  if (reached) {
    const uint32_t t_flush0 = HAL_GetTick();

    // nur kleine Nachlauf-Flush-Zeit für TIM15-Sim,
    // jetzt aber bei bereits gestopptem Roboter
    while ((HAL_GetTick() - t_flush0) < 50u) {
      usb_tx_service();
    encoder_ab_sim_update(HAL_GetTick());
      // tim6_delay_ms(1);
    }

    //sync_pulse_ms(1);
    //tim15_encoder_sim_stop_clean();
  }

  // endgültig still / endgültig aus
  set_joint_movement(&pod, dir_xy, 0.0f);
  set_motor_pwm(&motor1, 0);
  set_motor_pwm(&motor2, 0);
  set_motor_pwm(&motor3, 0);

  if (reached) {
    sync_pulse_ms(1);
    tim15_encoder_sim_stop_clean();
  }
  tim6_delay_ms(150);

  const uint16_t c1_end = get_encoder(pod.m1);
  const uint16_t c2_end = get_encoder(pod.m2);
  const uint16_t c3_end = get_encoder(pod.m3);

  const int16_t d1_end = (int16_t)(c1_end - c10);
  const int16_t d2_end = (int16_t)(c2_end - c20);
  const int16_t d3_end = (int16_t)(c3_end - c30);

  const int32_t p1_end = (int32_t)dir_sign * (int32_t)d1_end;
  const int32_t p2_end = (int32_t)dir_sign * (int32_t)d2_end;
  const int32_t p3_end = (int32_t)dir_sign * (int32_t)d3_end;

  const uint32_t u1_end = (p1_end > 0) ? (uint32_t)p1_end : 0u;
  const uint32_t u2_end = (p2_end > 0) ? (uint32_t)p2_end : 0u;
  const uint32_t u3_end = (p3_end > 0) ? (uint32_t)p3_end : 0u;

  const uint32_t prog_end = median3_u32(u1_end, u2_end, u3_end);
  const double deg_end = (double)prog_end * 360.0 / (double)cnt_per_360_m3;
  const double deg_err = deg_end - (double)deg;

  // [ROT] END  prog_end=%lu (%.2fdeg) cmd=%.2fdeg err=%.2fdeg  u1=%lu u2=%lu u3=%lu\r\n"
  rot_send_end(prog_end, deg_end, deg, deg_err, u1_end, u2_end, u3_end);

  rot_send_bat_end(bat_start_mv, bat_last_mv, bat_min_mv, bat_max_mv);

  // Neu: 03.03.2026, für mehrere Drehungen
  // --- Hard Idle nach jeder Drehung: verhindert Zappeln zwischen Runs ---
  disable_speed_ctrl(&motor1);
  disable_speed_ctrl(&motor2);
  disable_speed_ctrl(&motor3);

  disable_motor(&motor1);
  disable_motor(&motor2);
  disable_motor(&motor3);
  // PWM sicher auf 0 lassen
  *(motor1.in1_ccr) = *(motor1.in2_ccr) = 0;
  *(motor2.in1_ccr) = *(motor2.in2_ccr) = 0;
  *(motor3.in1_ccr) = *(motor3.in2_ccr) = 0;
}




















