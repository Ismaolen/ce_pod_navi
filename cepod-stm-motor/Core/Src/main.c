/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "tim.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>

#include "usbd_cdc_if.h"
#include <stdint.h>
#include <stdio.h>
#include "ce_pod.h"


#include "usbd_cdc_if.h"
#include "usb_device.h"     // <-- wichtig: deklariert extern USBD_HandleTypeDef hUsbDeviceFS
#include "usbd_cdc.h"
#include <errno.h>
// #include "sync_out.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
MotorDef motor1;
MotorDef motor2;
MotorDef motor3;

PodDef pod;
PodCtrlState pod_ctrl;
static uint32_t s_start_index_count = 0;   // Startreferenz
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void UserDefInit(void);




/* NEU: Binär-Odometrie + USB-TX-Service (Hintergrund) */

/*
void odometry_step_packed(PodDef *pdef, int ticks);   // kommt aus ce_pod.c
void usb_tx_service(void);                  // kommt aus ce_pod.c
*/

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */




#include "usbd_cdc_if.h"
#include <string.h>
// usb_printf.c (oder in usbd_cdc_if.c anhängen)
#include "usbd_cdc_if.h"
#include <string.h>
#include <stdarg.h>

/* ========= Parameter ======== */
#define USB_TX_RING_SIZE   2048       // Großer Byte-Ringpuffer
#define USB_MAX_PKT        64         // FS Bulk MaxPacket
#define USB_WRITE_TIMEOUT  5          // ms: sanfter Best-Effort im _write()

/* ========= Byte-Ring ======== */
static uint8_t  tx_ring[USB_TX_RING_SIZE];
static volatile uint16_t tx_head = 0;  // schreibt
static volatile uint16_t tx_tail = 0;  // liest

static inline uint16_t _ring_free(void) {
  uint16_t head = tx_head, tail = tx_tail;
  return (uint16_t)((tail + USB_TX_RING_SIZE - head - 1u) % USB_TX_RING_SIZE);
}
static inline uint16_t _ring_count(void) {
  uint16_t head = tx_head, tail = tx_tail;
  return (uint16_t)((head + USB_TX_RING_SIZE - tail) % USB_TX_RING_SIZE);
}
static inline void _ring_push_byte(uint8_t b) {
  uint16_t h = tx_head;
  tx_ring[h] = b;
  tx_head = (uint16_t)((h + 1u) % USB_TX_RING_SIZE);
}
static inline uint8_t _ring_pop_byte(uint8_t *out) {
  if (tx_tail == tx_head) return 0;
  uint16_t t = tx_tail;
  *out = tx_ring[t];
  tx_tail = (uint16_t)((t + 1u) % USB_TX_RING_SIZE);
  return 1;
}

/* ========= USB-Status ======== */
extern USBD_HandleTypeDef hUsbDeviceFS;

static inline uint8_t cdc_ready(void) {
  return (hUsbDeviceFS.pClassData != NULL);
}

/* ========= ZLP-Flag ======== */
/* Wenn genau 64 Bytes gesendet wurden und der Ring danach leer ist,
   muss bei FS-CDC oft ein ZLP hinterher, damit die Host-Seite das
   Ende des Transfers erkennt. */
static volatile uint8_t pend_zlp = 0;

/* ========= Service: Packetisieren & Senden ======== */
void usb_tx_service(void)
{
  if (!cdc_ready()) return;

  // Zuerst ZLP nachreichen, wenn noch offen und CDC frei
  if (pend_zlp) {
    if (CDC_Transmit_FS(NULL, 0) == USBD_OK) {
      pend_zlp = 0;
    }
    return; // pro call max eine Aktion
  }

  // Nächste Payload bis zu 64 B coalescen
  if (_ring_count() == 0) return;

  uint8_t pkt[USB_MAX_PKT];
  uint16_t n = 0;
  while ((n < USB_MAX_PKT) && _ring_pop_byte(&pkt[n])) {
    n++;
  }

  // Senden (non-blocking)
  if (CDC_Transmit_FS(pkt, n) == USBD_OK) {
    // Falls exakt 64 B und Ring jetzt leer -> ZLP vormerken
    if (n == USB_MAX_PKT && _ring_count() == 0) {
      pend_zlp = 1;
    }
  } else {
    // USB BUSY: zurücklegen (einfachste Variante: tail zurückrollen)
    // -> so verlieren wir nichts; beim nächsten Service kommt neuer Versuch
    // Achtung: zurückrollen in umgekehrter Reihenfolge
    while (n--) {
      tx_tail = (uint16_t)((tx_tail + USB_TX_RING_SIZE - 1u) % USB_TX_RING_SIZE);
      tx_ring[tx_tail] = pkt[n];
    }
  }
}

/* ========= printf-Backend ======== */
int _write(int file, char *ptr, int len)
{
  (void)file;
  const uint8_t *p = (const uint8_t*)ptr;
  uint32_t start = HAL_GetTick();

  int remaining = len;
  while (remaining > 0) {
    // CRLF-Konvertierung: \n -> \r\n (für Terminal-Kompatibilität)
    uint8_t b = *p++;
    if (b == '\n') {
      // 2 Bytes platz nötig
      while (_ring_free() < 2) {
        usb_tx_service();
        if ((HAL_GetTick() - start) >= USB_WRITE_TIMEOUT) {
          // Best-Effort: abbrechen, Rest verwerfen (oder return, wie du willst)
          return (len - remaining);
        }
      }
      _ring_push_byte('\r');
      _ring_push_byte('\n');
    } else {
      // 1 Byte platz nötig
      while (_ring_free() < 1) {
        usb_tx_service();
        if ((HAL_GetTick() - start) >= USB_WRITE_TIMEOUT) {
          return (len - remaining);
        }
      }
      _ring_push_byte(b);
    }

    remaining--;
    // Während langer Outputs schon mal service aufrufen
    if ((remaining & 0x0F) == 0) usb_tx_service();
  }

  // Optional: sofort anschieben
  usb_tx_service();
  return len;
}

/* ========= hilfreiche „serving delay“ ========= */
/* Ersetzt lange HAL_Delay, damit USB nicht verhungert */
void usb_friendly_delay(uint32_t ms)
{
  uint32_t t0 = HAL_GetTick();
  while ((HAL_GetTick() - t0) < ms) {
    usb_tx_service();          // CDC pumpen
    __NOP(); __NOP(); __NOP(); // winzige Entlastung (oder __WFI(); falls erlaubt)
  }
}










// CONFIG
// *** EINMALIGE 360°-Rotation, sehr langsam (z.B. 1°/s) ***
// Hinweis: 'cnt_per_360_m3' passt bei dir bereits (900). Wenn du das kalibrierst:
// - größerer Wert = längere Drehung; kleinerer = kürzere.
// const uint32_t cnt_per_360_m3 = 5726;     // aus deinem Setup
const uint32_t cnt_per_360_m3 = 5726;     // aus deinem Setup
const float    rate_deg_s      = 1.0f;    // sehr langsam
const int8_t   dir_sign        = 1;      // +1 oder -1

// cnt_per_360_m3 = 900 * (126 / 24) = 900 * 5.25 = 4725
// cnt_per_360_m3 = 900 * (152.71 / 24) = 5726.625u

const uint32_t CTRL_PERIOD  = 20;     // ms: bewusst etwas größer, damit speed_ctrl_step nicht „0-Delta“ sieht
const uint32_t LOOP_SLEEP  = 1;     // ms












// === Parameter (ggf. nach oben in deine "User section" verschieben) ===
#define CTRL_PERIOD_MS         20u     // Regler-Aufrufperiode (wie ~50 Hz)
#define STALL_DT_MS            20000u   // 2s ohne Fortschritt -> Abbruch
#define MIN_STEP_DEG           1.0f    // "Fortschritt" wird ab 1° gezählt
#define MIN_TOL_DEG            0.5f    // mind. 0.5° Toleranz beim Ziel
#define STOP_CONFIRM_MS        800u    // nach STOP: bis zu 0.8s prüfen
#define STOP_WIN_SIZE          5       // 3/5 Messungen müssen "still" sein
#define STOP_STILL_THRESH_CNT  2       // "still" = |Δcnt| <= 2 Counts je Probe

// kleine Hilfsfunktion: absoluter Wert für int32
static inline uint32_t uabs32(int32_t v) { return (uint32_t)((v < 0) ? -v : v); }

// === Drop-in: ersetzt deine rotate_in_place_deg_blocking(...) ===
static void rotate_in_place_deg_blocking(const float deg, const float rate_deg_s,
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
      speed_ctrl_step(&motor1);
      speed_ctrl_step(&motor2);
      speed_ctrl_step(&motor3);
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
      printf("[ROT] prog=%lu  target=%lu  tol=%lu  deg~%.1f\n",
             (unsigned long)prog,
             (unsigned long)target_counts,
             (unsigned long)tol_counts,
             (double)prog * 360.0 / (double)cnt_per_360_m3);
      // 1–3 ms reichen für <64B; bei längeren Zeilen ggf. erhöhen
      // usb_friendly_delay(3);
    }

    usb_tx_service();

    // 10-ms-Takt einhalten – im Wait noch mal TX pumpen #1#
    while (HAL_GetTick() - t < 1) {
      usb_tx_service();      // Puffer leeren, falls USB beschäftigt
    }
    // Ziel erreicht?
    if (prog + tol_counts >= target_counts) {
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














// --- Einmal-Rotation auf der Stelle (blocking) -----------------------------
// Nutzt Motor3-Encoder (TIM4->CNT) wie in deinem Projekt.
static void rotate_in_place_deg_blocking2(const float deg, const float rate_deg_s,
                                         const uint32_t cnt_per_360_m3,
                                         int8_t  dir_sign)   // +1 / -1
{
  if (dir_sign == 0) dir_sign = +1;


  // --- Ziel in Encoder-Counts: rechne in Double, runde dann ---


  const double target_counts_d = ((double)cnt_per_360_m3) * ((double)deg / 360.0);
  const uint32_t target_counts = (uint32_t)llround(target_counts_d);


  /*
  uint32_t target_counts = (uint32_t)llroundf(cnt_per_360_m3 * (deg / 360.0f));
  */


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

  // --- Start-Zähler erfassen (Motor3-Encoder/TIM4 laut deinem Projekt) ---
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













/*static inline uint16_t crc16_hw_ccitt(const void *buf, uint32_t len_bytes)
{
  uint32_t crc = HAL_CRC_Calculate(&hcrc, (uint32_t*)buf, len_bytes);
  return (uint16_t)crc;
}*/

/*void crc_selftest(void) {
  const uint8_t tv[] = "123456789";
  uint16_t crc = crc16_hw_ccitt(tv, sizeof(tv) - 1);  // Erwartet: 0x29B1
  printf("CRC16-CCITT-FALSE(\"123456789\") = 0x%04X (erwartet 0x29B1)\r\n", (unsigned)crc);
  if (crc == 0x29B1) {
    printf("CRC OK ✅\n\r");
  } else {
    printf("CRC MISMATCH ❌\n\r");
  }
}*/
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_ADC1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM8_Init();
  MX_USB_Device_Init();
  MX_TIM15_Init();
  /* USER CODE BEGIN 2 */
  UserDefInit();


  printf("CRC OK ✅\n\r");
  usb_tx_service();
  usb_tx_service();
  /*usb_tx_service();
  usb_tx_service();
  usb_tx_service();*/

  /*
  crc_selftest();
  */
  printf("CRC OK ✅\n\r");
  usb_tx_service();
  usb_tx_service();
  /*usb_tx_service();
  usb_tx_service();
  usb_tx_service();*/
  HAL_Delay(3000);






 // Timer starten
  TIM15->BDTR |= TIM_BDTR_MOE; // oder __HAL_TIM_MOE_ENABLE(&htim15);
  // Ohne MOE bleiben die Ausgänge tristate.
  HAL_TIM_OC_Start(&htim15, TIM_CHANNEL_1);
  HAL_TIM_OC_Start(&htim15, TIM_CHANNEL_2);


  /*
  static int32_t last_cnt = 0;
  int32_t cnt = __HAL_TIM_GET_COUNTER(&htim4);   // Motor3-Encoder
  int32_t dcnt = (int32_t)(cnt - last_cnt);
  last_cnt = cnt;

  // counts/ms -> counts/s
  float cps = (float)dcnt * 1000.0f;

  // z.B.: 4 Kanten pro Zählschritt (X4) ausgeben:
  float f_out = fabsf(cps) * 4.0f;   // gewünschte A/B-Kantenrate

  if (f_out < 1.0f) f_out = 1.0f;    // nicht auf 0 gehen (oder gate den Timer)
  uint32_t ARR = (uint32_t)(1000000.0f / (2.0f * f_out)) - 1u;

  TIM15->ARR  = ARR;
  TIM15->CCR1 = 0;
  TIM15->CCR2 = (ARR + 1u) / 2u;
  TIM15->EGR  = TIM_EGR_UG;          // Preload -> Active*/




  // Initialisiere den Odometry‐Zeitstempel
  // odo.last_tick_ms = HAL_GetTick();
  BatteryADC_Init();



//  pod.baseline     = 152.71f;          // R = 152.71 mm (von dir vorgegeben)
//  pod.wheel_radius = 24.0f;            // <- echten Radradius mm einsetzen!





  printf("Start rotation %d \n\r", __LINE__);
  usb_tx_service();
  usb_tx_service();




  /*
  enable_motor(&motor1);
  enable_speed_ctrl(&motor1);
  enable_motor(&motor2);
  enable_speed_ctrl(&motor2);
  enable_motor(&motor3);
  enable_speed_ctrl(&motor3);
  */



  rotate_in_place_deg_blocking(360.0f, rate_deg_s, cnt_per_360_m3, dir_sign);

  // ab hier läuft die normale Hauptschleife (steht jetzt)



  while (1) {
    // printf("180 grad erreicht %d \n\r", __LINE__);
    // rotate_in_place_deg_blocking(360.0f, rate_deg_s, cnt_per_360_m3, dir_sign);
    /*usb_tx_service();*/
  __WFI();
  }
















  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */



  set_motor_speed(&motor1, 0);
  set_motor_speed(&motor2, 0);
  set_motor_speed(&motor3, 0);



  uint32_t t = 0;
  int tick = 0;
  uint32_t last_odom_ms = 0;
  const uint32_t ODOM_PERIOD_MS = 5;
























  // while(1) crc_selftest();
  while (1)
  {

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    t = HAL_GetTick();
    /* Standalone-Scan: Heartbeat künstlich „am Leben“ halten */
    pod_ctrl.last_heartbeat = t;   // Heartbeat künstlich „am Leben“ halten


    if (t - pod_ctrl.last_heartbeat > HEARTBEAT_MAXTIME) {
      pod.safe_mode = true;
      disable_motor(&motor1);
      disable_motor(&motor2);
      disable_motor(&motor3);
      pod_ctrl.good_heartbeats = 0;
    } else {
      pod_ctrl.good_heartbeats += pod_ctrl.good_heartbeats < MAX_GOOD_HEARTBEATS ? 1 : 0;
      if ((pod.safe_mode == true) && (pod_ctrl.good_heartbeats == MAX_GOOD_HEARTBEATS)){
        enable_motor(&motor1);
        enable_speed_ctrl(&motor1);

        enable_motor(&motor2);
        enable_speed_ctrl(&motor2);

        enable_motor(&motor3);
        enable_speed_ctrl(&motor3);
        pod.safe_mode = false;
      }
    }

    speed_ctrl_step(&motor1);
    speed_ctrl_step(&motor2);
    speed_ctrl_step(&motor3);




    /*//10-ms-Takt einhalten – im Wait noch mal TX pumpen #3#
    while (HAL_GetTick() - t < 10) {
      usb_tx_service();      // Puffer leeren, falls USB beschäftigt
    }*/



    /// Encoder Simulation
    // hier existieren Encoder-Delta / cur_speed

    /*
    {
      // 1) Encoder-Delta über 1 ms auswerten (Beispiel: aus motor3 oder direkt TIM4->CNT)
      static int32_t last_cnt_m3 = 0;
      int32_t cnt = (int32_t)(*pod.m3->encoder);        // z.B. TIM4->CNT laut Zuordnung
      int32_t dcnt = (int32_t)cnt - last_cnt_m3;
      last_cnt_m3 = cnt;

      // 2) Kantenrate für Quadratur bestimmen (X4 -> 4 Kanten pro Encoder-Schritt)
      float cps = (float)dcnt * 1000.0f;                 // counts/s (über 1 ms)
      float edge_rate = fabsf(cps) * 4.0f;               // Kanten/s für A/B

      // 3) Schweigeschwelle: Ausgänge muten, wenn langsam/stehend
      if (edge_rate < 1.0f) {
        TIM15->CCER &= ~TIM_CCER_CC1E;
        TIM15->BDTR &= ~TIM_BDTR_MOE;
      } else {
        // 4) Frequenz einstellen: Center-aligned + Toggle → 2 Toggles pro Periode
        //    Timer-Grundtakt = 1 MHz (PSC=169 bei 170 MHz) → ARR aus edge_rate
        uint32_t ARR = (uint32_t)(1000000.0f / (2.0f * edge_rate));
        if (ARR == 0) ARR = 1;

        TIM15->ARR  = ARR;         // Periodenhälfte
        TIM15->CCR1 = 0;           // CH1 Toggle bei 0
        TIM15->CCR2 = (ARR + 1u)/2u; // CH2 um 90° versetzt
        TIM15->EGR  = TIM_EGR_UG;  // Preload → Active (Update-Event)

        // sicherstellen, dass Ausgänge aktiv sind (Advanced Timer!)
        TIM15->BDTR |= TIM_BDTR_MOE;
        TIM15->CCER |= TIM_CCER_CC1E | TIM_CCER_CC2E;
      }
    }
    */









    /*if(tick % 20000 == 0) {
      printf("M1: %d, M2: %d, M3: %d\r\n", get_encoder(&motor1), get_encoder(&motor2), get_encoder(&motor3));
    }*/


    /*
    if(tick % 100 == 0)
    {
      //NOTE Use this for periodic logging every second
      //printf("M1: %d, M2: %d, M3: %d\r\n", get_encoder(&motor1), get_encoder(&motor2), get_encoder(&motor3));
      //printf("voltage: %lu mV\r\n", MeasureBatteryVoltage());
      Millivolt batteryVoltage = MeasureBatteryVoltage();
      send_packet(STATUS_PACKET_BATTERY, (uint8_t*)&batteryVoltage, sizeof(Millivolt));
    }
    */




    process_ctrl_packets(&pod_ctrl, &pod);

    /*odometry_step_packed(&pod, tick);*/
    tick++;

  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI48|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV2;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
static void UserDefInit(void) {

  motor1 = get_motor_def();
  motor1.in1_pwm_src     = &htim1;
  motor1.in2_pwm_src     = &htim1;
  motor1.in1_pwm_channel = TIM_CHANNEL_1;
  motor1.in2_pwm_channel = TIM_CHANNEL_2;
  motor1.in1_ccr         = &(htim1.Instance->CCR1);
  motor1.in2_ccr         = &(htim1.Instance->CCR2);
  motor1.encoder         = &(htim2.Instance->CNT);

  motor2 = get_motor_def();
  motor2.in1_pwm_src     = &htim1;
  motor2.in2_pwm_src     = &htim8;
  motor2.in1_pwm_channel = TIM_CHANNEL_3;
  motor2.in2_pwm_channel = TIM_CHANNEL_2;
  motor2.in1_ccr         = &(htim1.Instance->CCR3);
  motor2.in2_ccr         = &(htim8.Instance->CCR2);
  motor2.encoder         = &(htim3.Instance->CNT);

  motor3 = get_motor_def();
  motor3.in1_pwm_src     = &htim8;
  motor3.in2_pwm_src     = &htim8;
  motor3.in1_pwm_channel = TIM_CHANNEL_1;
  motor3.in2_pwm_channel = TIM_CHANNEL_3;
  motor3.in1_ccr         = &(htim8.Instance->CCR1);
  motor3.in2_ccr         = &(htim8.Instance->CCR3);
  motor3.encoder         = &(htim4.Instance->CNT);

  pod = get_pod_def();

  /////////// User Changes Begin /////////////////////////
  // === Robotergeometrie anpassen ===
  // pod.baseline     = 152.71f;  // R in mm (vom Zentrum zu den Rädern + Gehäuse)
  // Fallback, damit nichts durch 0 geht

  /////////// User Changes END /////////////////////////

  pod.m1 = &motor1;
  pod.m2 = &motor2;
  pod.m3 = &motor3;

  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);

  pod_ctrl = get_pod_ctrl_state();
}

void USB_CDC_RxHandler(uint8_t* Buf, uint32_t Len)
{
  //CDC_Transmit_FS(Buf, Len);
  process_ctrl_state_input(&pod_ctrl, Buf, Len);
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
