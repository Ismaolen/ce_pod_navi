//
// Created by dondo on 11/11/25.
//
#include "rotation/Inc/rotate_in_place.h"
#include <math.h>
#include <stdint.h>
#include "tim.h"

#include "conf/config.h"
#include <stdio.h>

#include "adc.h"
#include "rotation/Inc/usb_ring.h"






static inline uint32_t motor_now_us(void)
{
  uint32_t overflows_1;
  uint32_t counter;
  uint32_t overflows_2;

  do {
    overflows_1 = tim6_overflow_count;
    counter = __HAL_TIM_GET_COUNTER(&htim6);
    overflows_2 = tim6_overflow_count;
  } while (overflows_1 != overflows_2);

  return overflows_1 * 65536u + counter;
}

static inline void motor_timer_reset(void)
{
  __disable_irq();

  tim6_overflow_count = 0;
  __HAL_TIM_CLEAR_FLAG(&htim6, TIM_FLAG_UPDATE);
  __HAL_TIM_SET_COUNTER(&htim6, 0);
  __enable_irq();
}


static void rot_send_sync_start(const uint32_t t_sync_us)
{
  UsbRotSyncStartPayload sync_start = {
    .t0_us = t_sync_us
  };

  usb_send_packet(
      USB_PKT_MOTOR_SYNC_START,
      USB_PKT_FLAG_NONE,
      &sync_start,
      sizeof(sync_start)
  );
}



// send short pulse (blocking, short OK)
void sync_pulse_ms_start(uint32_t ms)
{
  motor_timer_reset();
  const uint32_t t_sync_us = motor_now_us();
  HAL_GPIO_WritePin(SYNC_OUT_GPIO_Port, SYNC_OUT_Pin, GPIO_PIN_SET);

  /* [ROT] SYNC_START t0_us=0 */
  rot_send_sync_start(t_sync_us);
  tim6_delay_ms(ms);
  HAL_GPIO_WritePin(SYNC_OUT_GPIO_Port, SYNC_OUT_Pin, GPIO_PIN_RESET);
}

// send short pulse (blocking, short OK)
void sync_pulse_ms_end(uint32_t ms)
{
  HAL_GPIO_WritePin(SYNC_OUT_GPIO_Port, SYNC_OUT_Pin, GPIO_PIN_SET);
  tim6_delay_ms(ms);
  HAL_GPIO_WritePin(SYNC_OUT_GPIO_Port, SYNC_OUT_Pin, GPIO_PIN_RESET);
}






/* Anzahl der tatsächlich an PA3/TIM15_CH2 ausgegebenen steigenden Flanken.
   Eine solche Flanke entspricht bei der ToF-TIM2-Konfiguration genau
   einem ToF-Encoder-Count. */
static volatile uint32_t encsim_emitted_counts = 0u;

/* Zielwert, bei dem die gezielte Endkorrektur stoppt. */
static volatile uint32_t encsim_stop_at_counts = 0u;

/* Status der laufenden Flankenzählung und der Endkorrektur. */
static volatile bool encsim_counting_active = false;
static volatile bool encsim_stop_at_target  = false;

/* Diagnose der gezielten Endkorrektur. */
static volatile bool     encsim_catchup_done       = false;
static volatile uint32_t encsim_catchup_done_counts = 0u;
static volatile uint32_t encsim_catchup_done_ms     = 0u;



static volatile uint8_t encsim_reset_req = 0;


static inline void tim15_encoder_sim_stop_clean(void)
{
  /* Keine weiteren CH2-Compare-Ereignisse auswerten. */
  TIM15->DIER &= ~TIM_DIER_CC2IE;
  TIM15->SR   &= ~TIM_SR_CC2IF;

  encsim_counting_active = false;
  encsim_stop_at_target  = false;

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

  /*
   * ARR und CCR werden während der normalen Rotation nur noch
   * am nächsten TIM15-Update übernommen. Dadurch bleibt die
   * CH1-/CH2-Phasenlage erhalten.
   */
  TIM15->CR1 |= TIM_CR1_ARPE;

  TIM15->CCMR1 =
      (TIM15->CCMR1 & ~((7u << 4) | (7u << 12))) |
      (3u << 4) |
      (3u << 12) |
      TIM_CCMR1_OC1PE |
      TIM_CCMR1_OC2PE;

  TIM15->ARR  = arr;
  TIM15->CCR1 = 0u;
  TIM15->CCR2 = (arr + 1u) / 4u;





  /* Während der Initialisierung dürfen keine CH2-Ereignisse gezählt werden. */
  TIM15->DIER &= ~TIM_DIER_CC2IE;

  TIM15->CNT = 0u;
  TIM15->SR  = 0u;
  TIM15->EGR = TIM_EGR_UG;
  TIM15->SR  = 0u;

  /* Neue Rotation: Ausgangszustand und echte Flankenzählung zurücksetzen. */
  encsim_emitted_counts = 0u;
  encsim_stop_at_counts = 0u;
  encsim_stop_at_target = false;
  encsim_counting_active = true;

  encsim_catchup_done        = false;
  encsim_catchup_done_counts = 0u;
  encsim_catchup_done_ms     = 0u;

  /* Erst ab jetzt werden reale CH2-Compare-Flanken gezählt. */
  TIM15->CCER |= (TIM_CCER_CC1E | TIM_CCER_CC2E);
  TIM15->DIER |= TIM_DIER_CC2IE;
  TIM15->CR1  |= TIM_CR1_CEN;
}



/* Startet nach REACH parallel zur motorseitigen Stillstandsprüfung
   eine begrenzte virtuelle Encoder-Endkorrektur.
   Der TIM15-Ausgang wird dafür auf einen bekannten Low-Zustand
   gesetzt und erzeugt anschließend exakt die fehlenden
   steigenden CH2-Flanken. */
static bool tim15_encoder_sim_start_end_catchup(uint32_t target_counts)
{
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();

  const uint32_t emitted_counts = encsim_emitted_counts;

  if (emitted_counts >= target_counts) {
    if (primask == 0u) {
      __enable_irq();
    }
    return false;
  }




  /*
   * Schnelle Endkorrektur:
   * Die noch fehlenden Counts werden nacheinander mit einer festen,
   * deutlich höheren Frequenz übertragen. Kein 200-ms-Spread.
   */
  const uint32_t ch2_toggle_hz =
      2u * ENC_SIM_END_CATCHUP_TOF_CPS;

  uint32_t arr =
      (uint32_t)(ENC_SIM_CLK_HZ / (float)ch2_toggle_hz) - 1u;

  if (arr < 1u) {
    arr = 1u;
  }







  /* Alte geschwindigkeitsbasierte Simulation sicher anhalten. */
  TIM15->DIER &= ~TIM_DIER_CC2IE;
  TIM15->CCER &= ~(TIM_CCER_CC1E | TIM_CCER_CC2E);
  TIM15->CR1  &= ~TIM_CR1_CEN;

  /* CH1 und CH2 sicher auf Low setzen.
     Ein eventuell entstehender Low-Wechsel erzeugt keinen zusätzlichen
     ToF-Count, weil die ToF-Seite nur steigende CH2-Flanken zählt. */
  TIM15->CCMR1 =
      (TIM15->CCMR1 & ~((7u << 4) | (7u << 12))) |
      (4u << 4) |
      (4u << 12);

  TIM15->ARR  = arr;
  TIM15->CCR1 = 0u;
  TIM15->CCR2 = (arr + 1u) / 4u;

  TIM15->CNT = 0u;
  TIM15->SR  = 0u;
  TIM15->EGR = TIM_EGR_UG;
  TIM15->SR  = 0u;

  /* Ab jetzt startet CH2 definiert bei Low.
     Die erste CC2-Flanke ist daher eine steigende Flanke und zählt
     exakt als erster nachgesendeter ToF-Encoder-Count. */
  TIM15->CCMR1 =
      (TIM15->CCMR1 & ~((7u << 4) | (7u << 12))) |
      (3u << 4) |
      (3u << 12);

  encsim_catchup_done        = false;
  encsim_catchup_done_counts = 0u;
  encsim_catchup_done_ms     = 0u;

  encsim_stop_at_counts = target_counts;
  encsim_stop_at_target = true;
  encsim_counting_active = true;

  TIM15->BDTR |= TIM_BDTR_MOE;
  TIM15->CCER |= (TIM_CCER_CC1E | TIM_CCER_CC2E);
  TIM15->SR   &= ~TIM_SR_CC2IF;
  TIM15->DIER |= TIM_DIER_CC2IE;
  TIM15->CR1  |= TIM_CR1_CEN;

  if (primask == 0u) {
    __enable_irq();
  }

  return true;
}

/* Wird nach jedem TIM15-CH2-Compare-Ereignis aufgerufen.
   Gezählt wird nur dann, wenn PA3 nach dem Compare-Ereignis tatsächlich
   High ist. Das entspricht einer real ausgegebenen steigenden CH2-Flanke,
   welche auf der ToF-Seite einen Encoder-Count auslöst. */
void encoder_ab_sim_on_tim15_ch2_irq(void)
{
  if (!encsim_counting_active) {
    return;
  }

  /* Ohne aktivierten CH2-Ausgang wurde keine ToF-relevante Umschaltung erzeugt. */
  if ((TIM15->CCER & TIM_CCER_CC2E) == 0u) {
    return;
  }

  /*
   * Jeder TIM15-CH2-Compare erzeugt eine CH2-Umschaltung.
   * In der aktuellen ToF-Timerkonfiguration entspricht jede dieser
   * Umschaltungen einem ToF-Encoder-Count.
   */
  encsim_emitted_counts++;

  /* Endkorrektur beim exakt vorgegebenen Zielcount beenden. */
  if (encsim_stop_at_target &&
      (encsim_emitted_counts >= encsim_stop_at_counts)) {

    /* Ziel der Endkorrektur erreicht. */
    encsim_catchup_done_counts = encsim_emitted_counts;
    encsim_catchup_done_ms     = HAL_GetTick();
    encsim_catchup_done        = true;

    TIM15->DIER &= ~TIM_DIER_CC2IE;
    TIM15->CCER &= ~(TIM_CCER_CC1E | TIM_CCER_CC2E);
    TIM15->CR1  &= ~TIM_CR1_CEN;

    TIM15->CCMR1 =
        (TIM15->CCMR1 & ~((7u << 4) | (7u << 12))) |
        (4u << 4) |
        (4u << 12);

    encsim_counting_active = false;
    encsim_stop_at_target  = false;
      }
}

static void encoder_ab_sim_update(uint32_t now_ms, uint32_t sim_prog_counts)
{
  static uint32_t last_ms        = 0;
  static int32_t  last_prog_sim  = 0;
  static uint32_t last_ARR       = 0;
  static int32_t  dcnt_acc       = 0;
  static uint32_t ms_acc         = 0;

  if (encsim_reset_req) {
    encsim_reset_req = 0;
    last_ms        = now_ms;
    last_prog_sim  = (int32_t)sim_prog_counts;
    last_ARR       = 0u;
    dcnt_acc       = 0;
    ms_acc         = 0;
    return;
  }

  uint32_t dt_ms = now_ms - last_ms;
  last_ms = now_ms;

  if (dt_ms == 0u) return;

  int32_t dcnt = (int32_t)sim_prog_counts - last_prog_sim;
  last_prog_sim = (int32_t)sim_prog_counts;

  // Fortschritt über Fenster sammeln
  dcnt_acc += (dcnt < 0) ? -dcnt : dcnt;
  ms_acc   += dt_ms;

  /* Falls noch nicht genug Fortschrittsdaten
   * für eine stabile Neuberechnung gesammelt werden, dann return.
   */
  if (ms_acc < ENC_SIM_UPDATE_WINDOW_MS) {
    return;
  }

  float cps_abs = (float)dcnt_acc * (1000.0f / (float)ms_acc);
  dcnt_acc = 0;
  ms_acc   = 0;

  float toggle_rate = cps_abs;

  if (toggle_rate < ENC_SIM_MIN_EDGES_HZ) {
    if ((TIM15->CCER & (TIM_CCER_CC1E | TIM_CCER_CC2E)) != 0u) {
      TIM15->CCER &= ~(TIM_CCER_CC1E | TIM_CCER_CC2E);
      last_ARR = 0u;
    }
    return;
  } else {
    if ((TIM15->CCER & (TIM_CCER_CC1E | TIM_CCER_CC2E)) == 0u) {
      TIM15->CCER |= (TIM_CCER_CC1E | TIM_CCER_CC2E);
    }
  }

  uint32_t ARR = (uint32_t)(ENC_SIM_CLK_HZ / toggle_rate) - 1u;
  if (ARR < 1u) ARR = 1u;

  if (last_ARR == 0u ||
      (ARR > (last_ARR + last_ARR / 50u)) ||
      (ARR + ARR / 50u < last_ARR))
  {
    /*
     * Wegen ARPE und OCxPE werden ARR und CCR erst beim nächsten
     * natürlichen Timer-Update übernommen. Kein künstliches UG:
     * Die laufende Quadraturphase bleibt dadurch unverändert.
     */
    TIM15->ARR  = ARR;
    TIM15->CCR1 = 0u;
    TIM15->CCR2 = (ARR + 1u) / 4u;

    last_ARR = ARR;
  }


}










static void rot_send_start(const float deg, const float rate_deg_s,
                           const int8_t dir_sign,
                            const uint32_t target_counts,
                            const uint32_t min_tol_counts, const uint32_t min_step_counts)
 {
   UsbRotStartPayload rot_start = {
     .deg_cmd    = deg,
     .rate_deg_s = rate_deg_s,
     .dir_sign   = dir_sign,
     .reserved   = {0, 0, 0},
     .target_cnt = target_counts,
     .min_tol_cnt  = min_tol_counts,
     .min_step_cnt  = min_step_counts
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
     .t0_us = t_start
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

static void rot_send_bat_periodic(const uint32_t t_rel_us,
                                  const Millivolt bat_mv,
                                  const uint32_t prog,
                                  const double deg_prog)
{
  UsbBatPeriodicPayload bat_periodic = {
    .t_rel_us = t_rel_us,
    .bat_mv   = (uint16_t)bat_mv,
    .reserved = 0u,
    .prog     = prog,
    .deg_prog = (float)deg_prog
};

  usb_send_packet(USB_PKT_BAT, USB_BAT_FLAG_PERIODIC,
                  &bat_periodic, sizeof(bat_periodic));
}

static void rot_send_run(const uint32_t t_rel_us, const uint32_t prog,
                          const double  deg_prog, const int32_t err_cnt,
                          const uint32_t tol_counts)
{
   const UsbRotRunPayload rot_run = {
     .t_rel_us = t_rel_us,
     .prog     = prog,
     .deg_prog  = (float)deg_prog,
     .err_cnt  = err_cnt,
     .tol_cnt  = tol_counts
   };
   usb_send_packet(USB_PKT_ROT_RUN, USB_PKT_FLAG_NONE,
                   &rot_run, sizeof(rot_run));
}

static void rot_send_reach(const uint32_t t_rel_us, const uint32_t prog,
                            const double deg_prog, const uint32_t target_counts,
                            const uint32_t tol_counts,
                            const uint32_t cnt_per_360_m3)
{
   UsbRotReachPayload rot_reach = {
     .t_rel_us   = t_rel_us,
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

/*
 * Wandelt einen Winkel in Tausendstelgrad in Counts um.
 * Rundung auf den nächstliegenden vollständigen Count.
 */
static inline uint32_t counts_for_angle_x1000(
    uint32_t cnt_per_360,
    uint32_t angle_deg_x1000)
{
  const uint64_t numerator =
      (uint64_t)cnt_per_360 * (uint64_t)angle_deg_x1000;

  uint32_t counts =
      (uint32_t)((numerator + 180000u) / 360000u);

  return (counts == 0u) ? 1u : counts;
}

void rotate_in_place_deg_blocking(const float deg, const float rate_deg_s,
                                         const uint32_t cnt_per_360_m3,
                                         int8_t  dir_sign)   // +1 / -1
{
  if (dir_sign == 0) dir_sign = +1;

  // 1) Ziel in Counts (double für exakte Rundung)
  const double target_counts_d = ((double)cnt_per_360_m3) * ((double)deg / 360.0);
  const uint32_t target_counts = (uint32_t)llround(target_counts_d);

  /*
 * Dynamisch aus cnt_per_360_m3 berechnet.
 * Bei 5689 Counts pro Umdrehung:
 * max = 16 Counts, guard = 6 Counts.
 */
  const uint32_t end_max_catchup_counts =
      counts_for_angle_x1000(
          cnt_per_360_m3,
          ENC_SIM_END_MAX_CATCHUP_DEG_X1000
      );

  const uint32_t end_guard_counts =
      counts_for_angle_x1000(
          cnt_per_360_m3,
          ENC_SIM_END_GUARD_DEG_X1000
      );

  /* Die Endkorrektur gilt ausschließlich für vollständige 360°-Drehungen.
   Vier zusätzliche Counts stellen sicher, dass die reguläre 360°-Schwelle
   auf der ToF-Seite sicher überschritten wird. */
  const bool is_full_turn =
      (target_counts == cnt_per_360_m3);

  uint32_t end_catchup_target_counts =
      target_counts + end_guard_counts;

  // 2) sehr langsame Winkelgeschwindigkeit in rad/s
  const float omega = (rate_deg_s * (float)M_PI) / 180.0f;

  // 3) Derived helper: Counts pro Grad, min. Fortschritt & Toleranz in Counts
  const double cnt_per_deg_d   = (cnt_per_360_m3 / 360.0);
  const uint32_t min_step_counts = (uint32_t)llround(cnt_per_deg_d * (double)MIN_STEP_DEG);
  const uint32_t min_tol_counts  = (uint32_t)llround(cnt_per_deg_d * (double)MIN_TOL_DEG);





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
  uint32_t       last_ctrl_t = 0;
  uint32_t       last_f_t = 0;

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
  int32_t last_run_deg = -1;
  bool start_sig_send_sucseffully = false;
  bool sync_pulse_start = false;
  uint32_t sim_prog_counts = 0;   // Fortschritt für die Encoder-Simulation
  uint32_t last_encsim_t = 0;
  bool stop_confirmed = false;

  /* Wird nach REACH gestartet und läuft parallel zur Stillstandsprüfung. */
  bool end_catchup_started = false;
  uint32_t end_catchup_emitted_counts = 0u;
  uint32_t end_catchup_needed_counts  = 0u;

  bool end_catchup_allowed = false;
  uint32_t diag_catchup_start_ms     = 0u;
  uint32_t diag_emitted_at_stop      = 0u;
  uint32_t diag_emitted_before_sync  = 0u;
  uint32_t diag_sync_ms              = 0u;

  uint32_t diag_tim15_arr_before_sync  = 0u;
  uint32_t diag_tim15_cnt_before_sync  = 0u;
  uint32_t diag_tim15_ccer_before_sync = 0u;
  uint32_t diag_tim15_dier_before_sync = 0u;
  uint32_t diag_tim15_cr1_before_sync  = 0u;

  uint8_t diag_catchup_active_before_sync = 0u;
  uint8_t diag_catchup_done               = 0u;
  for (;;)
    {
    const uint32_t t = HAL_GetTick();
    pod_ctrl.last_heartbeat = t;   // Heartbeat füttern, damit safe_mode NICHT triggert

    if (!sync_pulse_start) {
      sync_pulse_ms_start(1);
      sync_pulse_start = true;
      uint32_t t_sync_start_ms = HAL_GetTick();
      last_f_t = t_sync_start_ms;
      last_ctrl_t = t_sync_start_ms;
      last_encsim_t = t_sync_start_ms;
      continue;
    }

    if (!start_sig_send_sucseffully && (t - last_f_t) >= TOF_PERIOD_MS) {
        // Diese ist wichtig damit Tim15 zwischen Drehungen resetet wird,
        // sodass Tim15 nicht bei einem undefinierten Zustand anfängt
        // Flanken zu simulieren, was zu unvorhersehbaren
        // Verhalten auf der STM-TOF führt.
        // Dieses Reset ist bei eine einzige Drehung nicht pflicht. Allerdings bei mehr als eine Drehung entscheidend.
        // 1) sicherstellen: vorher wirklich keine Flanken
        encsim_reset_req = 1;
        // 3) Encoder-Sim sauber starten (ab jetzt darf ToF zählen)
        tim15_encoder_sim_start_safe(8000u);

        start_sig_send_sucseffully = true;

        // "[ROT] START deg_cmd=%.2f rate=%.2f dir=%d target_cnt=%lu min_tol=%lu min_step=%lu\r\n",
        rot_send_start(deg, rate_deg_s, dir_sign, target_counts, min_tol_counts, min_step_counts);



        // "[ROT] ENC0 c1=%u c2=%u c3=%u t0=%lu\r\n"
        rot_send_enc0(c10, c20, c30, motor_now_us());

        // Batterie-Startwert einmal ausgeben
        // So sieht man in den Tests direkt, mit welcher Spannung die Drehung begonnen hat
        //"[BAT] START bat=%lumV\r\n"
        rot_send_bat_start(bat_start_mv);
      last_f_t = t;
    }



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

    // ===== Regler in fixer Periode takten =====
    if (start_sig_send_sucseffully && (t - last_ctrl_t) >= CTRL_PERIOD_MS) {
      // 1) send START pulse

      speed_ctrl_step(&motor1);
      speed_ctrl_step(&motor2);
      speed_ctrl_step(&motor3);
      last_ctrl_t = t;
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

    sim_prog_counts = prog;

    if (start_sig_send_sucseffully && (t - last_encsim_t) >= TOF_PERIOD_MS) {
      encoder_ab_sim_update(HAL_GetTick(), sim_prog_counts);
      last_encsim_t = t;
    }

    // const uint32_t tol_counts  = (step_a_cnt > min_tol_counts) ? step_a_cnt : min_tol_counts;
    const uint32_t tol_counts  = 1;

    usb_tx_service();


    // ===== Batterie-Debug nur selten ausgeben =====
    // Nicht in jedem Loop messen, sondern z. B. nur einmal pro 5-Sekunde.
    // Grund: MeasureBatteryVoltage() ist blockierend und soll die Regelung nicht stören.
    if ((t - last_bat_dbg_t) >= 5000u) {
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
      rot_send_bat_periodic(motor_now_us(), bat_mv, prog, deg_prog);
    }

    /* Round the current encoder progress to the nearest whole degree.
     * This integer degree is only used as a trigger so we send at most one RUN
     * packet per degree step.
     */
    int32_t deg_now = (int32_t)((prog * 360u + (cnt_per_360_m3 / 2u)) / cnt_per_360_m3);

    /* Send a new RUN packet only when a new whole degree is reached.
     * The payload still contains the precise continuous angle (deg_prog),
     * while deg_now is only used for the one-packet-per-degree check.
     */
    if (start_sig_send_sucseffully && deg_now != last_run_deg){
      /* Continuous rotation angle in degrees based on the current encoder progress.
       * Unlike deg_now, this keeps the fractional part and is sent for finer analysis.
       */
      const double deg_prog = (double)prog * 360.0 / (double)cnt_per_360_m3;

      /* Remaining encoder counts until the target position is reached.
       * Positive means there are still counts left to rotate.
       */
      const int32_t err_cnt = (int32_t)target_counts - (int32_t)prog;
      last_run_deg = deg_now;
      /* Old text format:
       * "[ROT] RUN t=%lu prog=%lu (%.2fdeg) err_cnt=%ld tol=%lu\r\n"
       */
      rot_send_run(motor_now_us(), prog, deg_prog, err_cnt, tol_counts);
    }

    // 10-ms-Takt einhalten – im Wait noch mal TX pumpen
    while (HAL_GetTick() - t < 1) {
      usb_tx_service();      // Puffer leeren, falls USB beschäftigt
    }


    // Ziel erreicht? // Für die letzten Counts kein frühes REACH mehr
    if (prog >= target_counts) {
      const double deg_prog = (double)prog * 360.0 / (double)cnt_per_360_m3;
      // "[ROT] REACH t=%lu prog=%lu (%.2fdeg) target=%lu tol=%lu (%.2fdeg)\r\n"
      rot_send_reach(motor_now_us(), prog, deg_prog, target_counts, tol_counts, cnt_per_360_m3);
      usb_tx_service();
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

    // HAL_Delay(LOOP_SLEEP); // kleine Ruhe (schont CPU), CTRL_PERIOD taktet den Regler ohnehin
  }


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

  /* Direkt nach REACH wird nur die virtuelle Encoder-Endkorrektur gestartet.
     Die reale Motorstillstandsprüfung läuft danach weiter. */
  if (reached && is_full_turn) {
    end_catchup_emitted_counts = encsim_emitted_counts;

    /*
     * Fehlende Counts bis 5689 auffüllen und danach immer vier
     * zusätzliche Counts übertragen.
     */
    const uint32_t catchup_base_counts =
        (end_catchup_emitted_counts >= target_counts)
            ? end_catchup_emitted_counts
            : target_counts;

    end_catchup_target_counts =
        catchup_base_counts + end_guard_counts;

    end_catchup_needed_counts =
        end_catchup_target_counts - end_catchup_emitted_counts;

    end_catchup_allowed =
        (end_catchup_needed_counts > 0u) &&
        (end_catchup_needed_counts <= end_max_catchup_counts);

    if (end_catchup_allowed) {
      end_catchup_started =
          tim15_encoder_sim_start_end_catchup(
              end_catchup_target_counts
          );

      if (end_catchup_started) {
        diag_catchup_start_ms = HAL_GetTick();
      }
    }
  }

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

    // PWM auf 0 setzen: Motoren elektrisch bremsen/halten
    set_motor_pwm(&motor1, 0);
    set_motor_pwm(&motor2, 0);
    set_motor_pwm(&motor3, 0);
    tim6_delay_ms(10);





/*
    motor1.speed_ctrl = false;
    motor2.speed_ctrl = false;
    motor3.speed_ctrl = false;

    motor_coast(&motor1);
    motor_coast(&motor2);
    motor_coast(&motor3);

    tim6_delay_ms(150);
  */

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



    const int16_t d1_total = (int16_t)(c1 - c10);
    const int16_t d2_total = (int16_t)(c2 - c20);
    const int16_t d3_total = (int16_t)(c3 - c30);

    const int32_t p1_stop = (int32_t)dir_sign * (int32_t)d1_total;
    const int32_t p2_stop = (int32_t)dir_sign * (int32_t)d2_total;
    const int32_t p3_stop = (int32_t)dir_sign * (int32_t)d3_total;

    const uint32_t u1_stop = (p1_stop > 0) ? (uint32_t)p1_stop : 0u;
    const uint32_t u2_stop = (p2_stop > 0) ? (uint32_t)p2_stop : 0u;
    const uint32_t u3_stop = (p3_stop > 0) ? (uint32_t)p3_stop : 0u;

    sim_prog_counts = median3_u32(u1_stop, u2_stop, u3_stop);
    const uint32_t now_stop = HAL_GetTick();
    /*
     * Während der gezielten Endkorrektur darf die normale
     * geschwindigkeitsbasierte Simulation TIM15 nicht überschreiben.
     */
    if (!end_catchup_started &&
        ((now_stop - last_encsim_t) >= TOF_PERIOD_MS)) {

      encoder_ab_sim_update(HAL_GetTick(), sim_prog_counts);
      last_encsim_t = now_stop;
        }



    if (dmed > STOP_STILL_THRESH_CNT) {
      // nur selten loggen (z.B. alle 200ms)
      static uint32_t last_stop_dbg = 0;
      uint32_t nowms = HAL_GetTick();
      if ((nowms - last_stop_dbg) >= 200u) {
        last_stop_dbg = nowms;
        // "[STOP] dt=%lu dmed=%lu (a1=%lu a2=%lu a3=%lu)\r\n",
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
      stop_confirmed = true;
      break;
    }

    // Timeout ist jetzt KEIN Erfolg mehr: wir warnen nur, laufen aber weiter,
    // damit der Roboter nicht "halb rollend" als fertig gilt.
    const uint32_t dt = HAL_GetTick() - t0_stop;
    if (!warned_timeout && (dt > STOP_CONFIRM_MS)) {
      warned_timeout = true;
    // "[STOP] WARN: still not reached after %lu ms (dmed=%lu, thresh=%u). Waiting...\r\n",
      rot_send_error(USB_ERR_STOP_WARN, dt, dmed);


    }

    // Hard-Cap gegen Endlos-Hängen (optional, aber sinnvoll):
    // 5 Sekunden nach STOP_CONFIRM_MS -> Abbruch, aber NICHT "erfolgreich".
    if (dt > (STOP_CONFIRM_MS + 5000u)) {

      // "[STOP] ERROR: still not reached after %lu ms -> abort stop-check.\r\n",
      rot_send_error(USB_ERR_STOP_ABORT, dt, dmed);
      // optional safe_mode setzen oder sofort returnen.
      // Wir brechen nur aus der Stop-Schleife aus, aber markieren es als Problem.
      break;
    }
  }


  diag_emitted_at_stop = encsim_emitted_counts;

    if (start_sig_send_sucseffully) {
    if (reached && stop_confirmed) {

      if (end_catchup_started) {
        /* Die Korrektur begann bereits direkt nach REACH parallel zum
           Stopvorgang. Nur falls sie beim bestätigten Stillstand noch
           aktiv ist, wird kurz auf den letzten Count gewartet. */
        const uint32_t t_wait0 = HAL_GetTick();

        while (encsim_stop_at_target &&
               ((HAL_GetTick() - t_wait0) <
                ENC_SIM_END_CATCHUP_TIMEOUT_MS)) {
          usb_tx_service();
          tim6_delay_ms(1);
        }

        /*
        * Die schnelle Endkorrektur ist abgeschlossen.
        * Danach folgt Sync-Ende ohne zusätzlichen Nachlauf.
         */

      }
    }

    /* Sync-Ende erst nach:
       - bestätigtem Motorstillstand und
       - abgeschlossener Encoder-Endkorrektur. */
#if ENC_SIM_END_DIAG_PRINTF
      diag_emitted_before_sync =
    encsim_emitted_counts;

      diag_sync_ms =
          HAL_GetTick();

      diag_catchup_active_before_sync =
          encsim_stop_at_target ? 1u : 0u;

      diag_catchup_done =
          encsim_catchup_done ? 1u : 0u;

      diag_tim15_arr_before_sync =
          TIM15->ARR;

      diag_tim15_cnt_before_sync =
          TIM15->CNT;

      diag_tim15_ccer_before_sync =
          TIM15->CCER;

      diag_tim15_dier_before_sync =
          TIM15->DIER;

      diag_tim15_cr1_before_sync =
          TIM15->CR1;



      for (int i = 0; i < 8; ++i) {
        const uint32_t catchup_done_ms =
            encsim_catchup_done_ms;

        const uint32_t catchup_done_counts =
            encsim_catchup_done_counts;

        const uint32_t catchup_duration_ms =
            (diag_catchup_done && (diag_catchup_start_ms != 0u))
                ? (catchup_done_ms - diag_catchup_start_ms)
                : 0u;

        const uint32_t post_catchup_wait_ms =
            (diag_catchup_done &&
             (diag_sync_ms >= catchup_done_ms))
                ? (diag_sync_ms - catchup_done_ms)
                : 0u;

        printf(
            "\n\n[ENDCATCHUP_DIAG] \r\n"
            "reach=%lu target=%lu need=%lu max=%lu allowed=%u started=%u \r\n"
            "emit_stop=%lu emit_sync=%lu \r\n"
            "done=%u done_count=%lu catchup_ms=%lu post_ms=%lu \r\n"
            "active_sync=%u arr=%lu cnt=%lu ccer=0x%08lX dier=0x%08lX cr1=0x%08lX\r\n\n\n",

            (unsigned long)end_catchup_emitted_counts,
            (unsigned long)end_catchup_target_counts,
            (unsigned long)end_catchup_needed_counts,
            (unsigned long)end_max_catchup_counts,
            (unsigned)end_catchup_allowed,
            (unsigned)end_catchup_started,

            (unsigned long)diag_emitted_at_stop,
            (unsigned long)diag_emitted_before_sync,

            (unsigned)diag_catchup_done,
            (unsigned long)catchup_done_counts,
            (unsigned long)catchup_duration_ms,
            (unsigned long)post_catchup_wait_ms,

            (unsigned)diag_catchup_active_before_sync,
            (unsigned long)diag_tim15_arr_before_sync,
            (unsigned long)diag_tim15_cnt_before_sync,
            (unsigned long)diag_tim15_ccer_before_sync,
            (unsigned long)diag_tim15_dier_before_sync,
            (unsigned long)diag_tim15_cr1_before_sync
        );
        usb_tx_service();
        tim6_delay_ms(100);
      }
#endif


      sync_pulse_ms_end(1);
      tim15_encoder_sim_stop_clean();
  }

  // endgültig still / endgültig aus
  set_joint_movement(&pod, dir_xy, 0.0f);
  set_motor_pwm(&motor1, 0);
  set_motor_pwm(&motor2, 0);
  set_motor_pwm(&motor3, 0);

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

  // Batterie-Zusammenfassung für diese Drehung
  // start = Spannung vor Beginn
  // last  = zuletzt gemessener Wert
  // min   = kleinster Wert während der Drehung
  // max   = größter Wert während der Drehung
  // "[BAT] END start=%lumV last=%lumV min=%lumV max=%lumV\r\n"
  rot_send_bat_end(bat_start_mv, bat_last_mv, bat_min_mv, bat_max_mv);

  /*
 * Wichtig für die letzte Rotation:
 * ROT_END und BAT_END liegen zunächst nur in der USB-Sendewarteschlange.
 * Bei der letzten Runde folgt kein weiterer Regelzyklus, der sie leert.
 */
  const uint32_t tx_flush_t0 = HAL_GetTick();

  while ((HAL_GetTick() - tx_flush_t0) < 50u) {
    usb_tx_service();
    tim6_delay_ms(1u);
  }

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




















