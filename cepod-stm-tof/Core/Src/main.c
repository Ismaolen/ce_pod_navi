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
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <tgmath.h>

#include "../app/Inc/sensor_min.h"
#include "../app/Inc/debug_helper.h"
#include <string.h>
#include "time.h"
#include "../app/Inc/usb_ring.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* Diagnose des tatsächlichen TIM2-Zählerstands beim Sync-Ende. */
#define TOF_END_TIM2_DIAG_PRINTF             0u
#define TOF_END_TIM2_DIAG_REPEAT_COUNT       8u
#define TOF_END_TIM2_DIAG_REPEAT_DELAY_MS  100u
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim5;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM5_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */



static void tim6_delay_ms_local(uint32_t ms)
{
  // Falls TIM5 auf 1 MHz läuft (1 tick = 1 us):
  while (ms--) {
    uint32_t start = TIM5->CNT;
    while ((uint32_t)(TIM5->CNT - start) < 1000u) {
      __NOP();
    }
  }
}

int8_t timer_init() {
  printf("__HAL_TIM_SET_COUNTER erfolgreich: %d, %s\n\r", __LINE__, __FUNCTION__);
  HAL_StatusTypeDef tim_status = HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
  if (tim_status == HAL_ERROR) {
    printf("HAL_TIM_Encoder_Start HAL_ERROR: %d, %s\n\r", __LINE__, __FUNCTION__);
    while (1) {
      printf("HAL_TIM_Encoder_Start HAL_ERROR: %d, %s\n\r", __LINE__, __FUNCTION__);
      HAL_Delay(500);
    }
  }
  __HAL_TIM_SET_COUNTER(&htim2, 0);
  // HAL_Delay(1000);

  printf("HAL_TIM2_Encoder_Start erfolgreich: %d, %s\n\r", __LINE__, __FUNCTION__);

  // TIM5 als 32-bit µs-Zeitbasis starten (PSC=169 bei 170MHz → 1MHz)
  __HAL_TIM_SET_COUNTER(&htim5, 0);
  if (HAL_TIM_Base_Start(&htim5) != HAL_OK) {
    return false;
  }


}

// global: Count an der Stelle, wo Start-Gap erkannt wurde
uint32_t enc_sync_zero = 0;

// --- die Flag, die in der ISR gesetzt wird ---
// volatile, weil sie von ISR und von Main/Loop gelesen/geschrieben wird.
volatile uint8_t sync_start_flag = 0;
volatile uint32_t sync_event_us = 0;
volatile bool measuring = false;
/* --------------------------
   EXTI Callback (ISR-seitig)
   --------------------------
   Nur die Flag setzen - kein printf, kein Blocking!
   HAL ruft diese Callback nachdem IRQ pending gecleart wurde.
   (Keep ISR short).
*/
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == SYNC_IN_Pin) {

    if (!measuring) {
      __HAL_TIM_SET_COUNTER(&htim5, 0);
      __HAL_TIM_CLEAR_FLAG(&htim5, TIM_FLAG_UPDATE);
      sync_event_us = __HAL_TIM_GET_COUNTER(&htim5);
    }
    //else { // später wenn wir sync end senden möchten
    //  sync_event_us = __HAL_TIM_GET_COUNTER(&htim5);
    //}

    // sehr kurz: nur die shared volatile-Flag setzen
    sync_start_flag = 1;
    return;
    // fertig — ISR beendet sich schnell
  }
}




// optional: Warte-Helfer bis USB konfiguriert
static inline void wait_usb_configured(void)
{
  extern USBD_HandleTypeDef hUsbDeviceFS;
  // max ~2s warten, dann trotzdem weiter
  uint32_t t0 = HAL_GetTick();
  while (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) {
    if ((HAL_GetTick() - t0) > 2000u) break;
    tim6_delay_ms_local(100);
  }
}




// static uint32_t g_tof_usb_drop_cnt = 0u;
static inline void tof_usb_send_pending_packets(void)
{
  sensor_min_frame_t pkt;

  while (sensor_min_pop_packet(&pkt)) {
    UsbTofFramePayload out;
    uint16_t angle_x100;

    if (pkt.angle_deg_x100 <= 0.0) {
      angle_x100 = 0u;
    } else if (pkt.angle_deg_x100 >= 36000.0) {
      angle_x100 = 36000u;
    } else {
      angle_x100 = (uint16_t)(pkt.angle_deg_x100 + 0.5);
    }

    memset(&out, 0, sizeof(out));
    out.t_int_us   = pkt.t_int_us;
    out.angle_x100 = angle_x100;
    out.angle_encoder_deg = pkt.angle_encoder_deg;
    out.res_w      = pkt.res_w;
    out.res_h      = pkt.res_h;
    (void)memcpy(out.distance_mm, pkt.distance_mm, sizeof(out.distance_mm));

    if (!usb_send_packet(USB_PKT_TOF_FRAME,
                         USB_PKT_FLAG_NONE,
                         &out,
                         (uint16_t)sizeof(out))) {
      // g_tof_usb_drop_cnt++;
      break;
                         }

  }
}



static void tof_send_sync_start(uint32_t tof_sync_start_us)
{
  const UsbTofSyncStartPayload sync_start = {
    .t0_us = tof_sync_start_us
  };

  usb_send_packet(
      USB_PKT_TOF_SYNC_START,
      USB_PKT_FLAG_NONE,
      &sync_start,
      (uint16_t)sizeof(sync_start)
  );
}





static void tof_send_end_diag(uint32_t scan_idx,
                              uint64_t acc_counts_abs_u64,
                              uint32_t next_counts,
                              uint8_t retry_condition,
                              uint8_t retry_success,
                              uint8_t retry_timeout)
{
  const UsbTofEndDiagPayload diag = {
    .t_end_us        = __HAL_TIM_GET_COUNTER(&htim5),
    .scan_idx        = scan_idx,
    .acc_counts_abs  = acc_counts_abs_u64,
    .next_counts     = next_counts,
    .retry_condition = retry_condition,
    .retry_success   = retry_success,
    .retry_timeout   = retry_timeout,
    .reserved        = 0u
  };

  (void)usb_send_packet(
      USB_PKT_TOF_END_DIAG,
      USB_PKT_FLAG_NONE,
      &diag,
      (uint16_t)sizeof(diag)
  );
}

bool tof_usb_preinit(void)
{

  __HAL_TIM_SET_COUNTER(&htim5, 0);

  // Minimal-ToF-Modul initialisieren (reiner Polling-Betrieb)
  sensor_min_init();

  // Feldauswahl: Distanz + Status (leicht) — beliebig erweiterbar
  sensor_min_set_output_mask(
      SENSOR_MIN_F_DISTANCE_MM
      // | SENSOR_MIN_F_TARGET_STATUS
      // | SENSOR_MIN_F_SIGNAL_PER_SPAD
      // | SENSOR_MIN_F_AMBIENT_PER_SPAD
      // | SENSOR_MIN_F_RANGE_SIGMA_MM
      // | SENSOR_MIN_F_NB_SPADS_ENABLED
      // | SENSOR_MIN_F_REFLECTANCE
  );

  // VL53L5CX konfigurieren & Ranging starten (blocking, ohne DMA)
  if (!sensor_min_tof_init()) {
    printf("\n\r[INFO] Sensor_min_tof_init Fehlgeschlagen %i, %s\r\n", __LINE__, __FUNCTION__);
    tim6_delay_ms_local(150);
    return false;
  }

  // (Optional) kurz warten, bis USB bereit (nur Komfort)
  // wait_usb_configured();

  return true;
}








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

  /* nötig, weil das Macro SYSCFG->CFGR1 schreibt */
  // Sicherstellen das das aktiviert wurde: __HAL_RCC_SYSCFG_CLK_ENABLE();
  // stm32g4xx_hal_msp.c: void HAL_MspInit(void)

  /* Fast Mode Plus aktivieren*/
  // HAL_I2CEx_EnableFastModePlus(I2C_FASTMODEPLUS_I2C1);

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM2_Init();
  MX_USB_Device_Init();
  MX_I2C1_Init();
  MX_TIM5_Init();
  /* USER CODE BEGIN 2 */



  timer_init();
  tim6_delay_ms_local(100);

  wait_usb_configured();
  usb_proto_reset_seq();
  // printf("[BOOT] USB CDC ready\r\n");
  tim6_delay_ms_local(200);

  //i2c_scan_table();
  //tim6_delay_ms_local(25);


  if (!tof_usb_preinit()) {
    printf("[INFO] tof_usb_preinit Fehlgeschlagen\r\n");
  }
  else {
    // printf("[MAIN] tof_usb_preinit ok\r\n");
    tim6_delay_ms_local(50);
    // tof_test_20_scans_matrix();
  }



int mood = 1;
  if (mood == 1) {
    // Encoder-Konfiguration
    //#define CNT_PER_360  5726u   // Encoder-Counts pro 360°
    // #define CNT_PER_360  5688u   // Encoder-Counts pro 360°
#define CNT_PER_360  5689u   // Encoder-Counts pro 360°


    // kommt aus EXTI-ISR
    int DEBUG_timing = 0;
    // Aufsummierte |Δcnt| seit Start
    static int64_t  acc_counts_abs = 0;
    // Referenz-Count beim Start
    static uint32_t cnt_zero       = 0;
    // letzter gelesener Counter
    static uint32_t last_cnt       = 0;

    // 1°, 2°, 3°, ..., 360°
#define SCANS_PER_REV 360u

/* Endtoleranz nur für das letzte reguläre 360°-Frame:
   360° werden bei CNT_PER_360 = 5689 Counts erreicht.
   Pro Grad gilt: 5689 / 360 ≈ 15,8 Counts/°.

   Mit einer Toleranz von 8 Counts wird der letzte begrenzte
   Sensorabfrageversuch bereits ab 5689 - 8 = 5681 Counts zugelassen,
   also bei 5681 bis 5689 Counts. Dies entspricht maximal
   (8 / 5689) * 360 ≈ 0,51° vor der regulären 360°-Schwelle.

   Ein 360°-Frame wird weiterhin nur erzeugt, wenn der ToF-Sensor
   dabei tatsächlich ein gültiges Messframe liefert.
*/
#define TOF_END_360_TOL_COUNTS 9u

/*
* Begrenztes Abschlussfenster nur für das letzte 360°-Frame.
* Der Wert deckt ungefähr eine VL53L5CX-Periode bei 15 Hz ab.
*/
#define TOF_END_360_RETRY_MS 80u

    static uint32_t next_counts = 0;   // nächste Count-Schwelle, bei der wir ein Frame wollen
    static uint32_t scan_idx    = 0;   // Interner Index 0..359 fuer 1..360 Grad
    static uint32_t err_acc     = 0;   // Rest-Verteilung für 15/16 counts Schritte


    static int64_t acc_counts = 0;   // signed





    // void tof_encoder_loop(void)
    // Initialzustand
    cnt_zero       = __HAL_TIM_GET_COUNTER(&htim2);
    last_cnt       = cnt_zero;
    acc_counts_abs = 0;

    // bool measuring = false;
    bool first     = true;
    bool is_end = false;
    /* Sync-Ende wurde erkannt, aber die ToF-Verarbeitung soll
       in dieser Schleifenrunde noch sauber abgeschlossen werden. */
    bool end_requested = false;

    while (1) {
      // USB-Ring regelmäßig leeren, damit fertige Pakete herausgeschoben werden
      usb_tx_service();
      DEBUG_timing++;

      uint32_t now_cnt = __HAL_TIM_GET_COUNTER(&htim2);

      // --- SYNC-Interrupt auswerten: Start/Ende der Messung ---
      if (sync_start_flag) {

        sync_start_flag = 0;  // Flag zurücksetzen
        DEBUG_timing = 0;

        if (!measuring) {

          uint32_t tof_sync_start_us = sync_event_us;
          tof_send_sync_start(tof_sync_start_us);

          // START einer neuen Messung
          measuring     = true;
          cnt_zero       = now_cnt;
          last_cnt       = now_cnt;
          acc_counts_abs = 0;
          acc_counts = 0;


          start_rang();


          // 0° sofort auslösen (optional)
          //(void)sensor_min_poll((double)0, 0.0f);
          //tof_usb_send_pending_packets();

          // naechste Schwelle = erstes regulaeres Grad
          const uint32_t base_step = CNT_PER_360 / SCANS_PER_REV;
          const uint32_t rem_step  = CNT_PER_360 % SCANS_PER_REV;

          next_counts = base_step;
          scan_idx    = 0;           // scan_idx=0 entspricht spaeter 1°
          err_acc     = rem_step;    // Restverteilung ab dem ersten Grad korrekt starten




          // printf("[ENC] SYNC START -> MEASURING\r\n");
          is_end = false;

          /* Altes End-Anforderungsflag sicher zurücksetzen. */
          end_requested = false;


        } else {
          DEBUG_timing = 0;

          /* Sync-Ende nur vormerken.
             Wichtig: measuring bleibt hier noch true, damit die letzte
             Encoder-Differenz und offene Winkelschwellen noch verarbeitet werden. */
          end_requested = true;
        }
      }

      /* Wenn in dieser Schleifenrunde das Sync-Ende erkannt wurde,
      den Encoderstand nochmals lesen, damit die letzten Counts
      nicht mit einem älteren now_cnt abgeschnitten werden. */
      if (end_requested) {
        now_cnt = __HAL_TIM_GET_COUNTER(&htim2);
      }

      // Δ (wrap-sicher, TIM2 = 32-bit)
      // int32_t dcnt = (int16_t)(now_cnt - last_cnt);
      int32_t dcnt = (int32_t)(now_cnt - last_cnt);
      last_cnt = now_cnt;
      if (measuring) {
        acc_counts += (int64_t)dcnt;   // KEIN abs!
      }
      // erstes gültiges Δ überspringen
      if (first) {
        first = false;
        // goto TOF_POLL_SEND; // erstes Δ überspringen, aber ToF trotzdem pollen/senden
        // continue;
      }

      if (measuring) {
        if (dcnt < 0) dcnt = -dcnt;
        acc_counts_abs += (int64_t)dcnt;
      }

      if (measuring && !is_end) {

        // Schrittweite in Counts, verteilt auf 360 Schritte:
        const uint32_t base_step = CNT_PER_360 / SCANS_PER_REV;  // bei 5726 -> 15
        const uint32_t rem_step  = CNT_PER_360 % SCANS_PER_REV;  // bei 5726 -> 326


        // Wenn wir viel zu schnell drehen und mehrere Grad “überspringen”:
        while (scan_idx < SCANS_PER_REV && (uint64_t)acc_counts_abs >= (uint64_t)next_counts) {

          // scan_idx=0 -> 1°
          // scan_idx=1 -> 2°
          // ...
          // scan_idx=359 -> 360°
          const uint16_t angle_x100 = (uint16_t)((scan_idx + 1u) * 100u);
          double angle_encoder_deg = (double)acc_counts_abs * 360.0 / (double)CNT_PER_360;


          // 1) Poll mit festem Gradstempel
          bool got = sensor_min_poll((double)angle_x100, (float)angle_encoder_deg);

          // Fertige Pakete sofort weiterschieben
          tof_usb_send_pending_packets();


          if (got) {
            // nächste Schwelle vorbereiten
            scan_idx++;
            next_counts += base_step;

            // Rest gleichmäßig verteilen: 326 mal +1 Count extra über die Umdrehung
            err_acc += rem_step;
            if (err_acc >= SCANS_PER_REV) {
              next_counts += 1;
              err_acc -= SCANS_PER_REV;
            }
          }
          else {
            break;
          }


        }
      }



        /* Erst jetzt das Messende wirklich ausführen.
           Bis hierhin wurden die letzten Encoder-Counts übernommen und
           offene Winkelschwellen noch einmal regulär verarbeitet. */
        if (end_requested) {

          /* Diagnosewerte vor Maßnahme B sichern.
             Dadurch beschreibt scan_idx den Zustand vor dem Abschluss-Retry. */
          const uint32_t diag_scan_idx = scan_idx;
          const uint64_t diag_acc_counts_abs =
              (acc_counts_abs > 0) ? (uint64_t)acc_counts_abs : 0u;
          const uint32_t diag_next_counts = next_counts;


          /* DIAGNOSE: TIM2-Rohzustand nach Übernahme der letzten dcnt-Differenz sichern. */
          const uint32_t diag_tim2_cnt_at_end =
              __HAL_TIM_GET_COUNTER(&htim2);
          /* DIAGNOSE: */
          const uint32_t diag_cnt_zero_at_end =
              cnt_zero;
          /* DIAGNOSE: */
          const uint32_t diag_last_cnt_at_end =
              last_cnt;
          /* DIAGNOSE: */
          const int32_t diag_tim2_from_zero_at_end =
              (int32_t)(diag_tim2_cnt_at_end - diag_cnt_zero_at_end);
          /* DIAGNOSE: */
          const int32_t diag_tim2_minus_last_at_end =
              (int32_t)(diag_tim2_cnt_at_end - diag_last_cnt_at_end);
          /* DIAGNOSE: */
          const int64_t diag_acc_counts_signed =
              acc_counts;

          uint8_t diag_retry_condition = 0u;
          uint8_t diag_retry_success   = 0u;
          uint8_t diag_retry_timeout   = 0u;



          /* Endtoleranz für das letzte reguläre 360°-Frame:
             Der Abschlussversuch darf nur gestartet werden, wenn das nächste
             noch offene Frame 360° ist. Die zugehörige Countschwelle darf
             entweder bereits erreicht sein oder höchstens um die festgelegte
             Endtoleranz unterschritten werden.

             Bei bereits erreichter oder überschrittener Schwelle beträgt die
             Differenz null. Dadurch bleibt der bisherige exakte Fall erhalten. */
          const uint64_t end_missing_counts =
              (diag_acc_counts_abs < (uint64_t)diag_next_counts)
                  ? ((uint64_t)diag_next_counts - diag_acc_counts_abs)
                  : 0u;

          diag_retry_condition =
              ((diag_scan_idx == (SCANS_PER_REV - 1u)) &&
               (end_missing_counts <= (uint64_t)TOF_END_360_TOL_COUNTS))
                  ? 1u
                  : 0u;



          if (diag_retry_condition != 0u) {

            const uint32_t t_retry0 = HAL_GetTick();
            bool got_360_at_end = false;

            while ((HAL_GetTick() - t_retry0) < TOF_END_360_RETRY_MS) {

              const uint16_t angle_x100 = 36000u;
              double angle_encoder_deg =
                  (double)acc_counts_abs * 360.0 / (double)CNT_PER_360;

              got_360_at_end =
                  sensor_min_poll((double)angle_x100, (float)angle_encoder_deg);

              /* Falls ein Frame erzeugt wurde, sofort in den USB-Ring weiterreichen. */
              tof_usb_send_pending_packets();
              usb_tx_service();

              if (got_360_at_end) {
                const uint32_t base_step = CNT_PER_360 / SCANS_PER_REV;
                const uint32_t rem_step  = CNT_PER_360 % SCANS_PER_REV;

                diag_retry_success = 1u;

                /* 360°-Frame wurde erfolgreich erzeugt.
                   scan_idx wird wie in der normalen Winkelschleife weitergeschaltet. */
                scan_idx++;
                next_counts += base_step;

                err_acc += rem_step;
                if (err_acc >= SCANS_PER_REV) {
                  next_counts += 1u;
                  err_acc -= SCANS_PER_REV;
                }

                break;
              }
            }

            if (diag_retry_success == 0u) {
              diag_retry_timeout = 1u;
            }
          }

          /* Eventuell erzeugte ToF-Pakete vor dem Stop noch in den USB-Ring schieben. */
          tof_usb_send_pending_packets();

          /* Diagnose als eigenes USB-Paket senden.
             Der Python-Empfänger schreibt dieses Paket in eine separate .diag.csv
             und nicht in die reguläre .bin-Datei. */
          tof_send_end_diag(
              diag_scan_idx,
              diag_acc_counts_abs,
              diag_next_counts,
              diag_retry_condition,
              diag_retry_success,
              diag_retry_timeout
          );

          /* USB-Ring noch einmal bedienen, bevor die Messung beendet wird. */
          usb_tx_service();

          measuring = false;
          is_end = true;
          end_requested = false;

          stop_rang();

          #if TOF_END_TIM2_DIAG_PRINTF
          /*
           * Nur Diagnose nach dem Beenden der ToF-Messung.
           * Die Werte werden absichtlich viermal ausgegeben, damit sie
           * im gemeinsamen USB-CDC-Datenstrom sicher sichtbar sind.
           */
          const uint32_t diag_tim2_cnt_after_stop =
              __HAL_TIM_GET_COUNTER(&htim2);

          const int32_t diag_tim2_from_zero_after_stop =
              (int32_t)(diag_tim2_cnt_after_stop - diag_cnt_zero_at_end);

          /*
           * Bereits erzeugte Binärpakete zuerst weiter senden, damit die
           * Textdiagnose möglichst sauber danach im CDC-Strom erscheint.
           */
          usb_tx_service();
          tim6_delay_ms_local(20u);

          for (uint32_t rep = 1u;
               rep <= TOF_END_TIM2_DIAG_REPEAT_COUNT;
               ++rep) {

            printf(
                "\n\n[TOF_END_TIM2_DIAG] \n\r"
                "rep=%lu/%lu \n\r"
                "tim2_end=%lu cnt_zero=%lu last_cnt=%lu \n\r"
                "raw_from_zero=%ld raw_minus_last=%ld \n\r"
                "tim2_after_stop=%lu raw_after_stop=%ld \n\r"
                "acc_abs=%lu acc_signed=%ld \n\r"
                "scan_pre=%lu next_pre=%lu \n\r"
                "scan_post=%lu next_post=%lu \n\r"
                "retry_cond=%u retry_ok=%u retry_timeout=%u\r\n\n\n",

                (unsigned long)rep,
                (unsigned long)TOF_END_TIM2_DIAG_REPEAT_COUNT,

                (unsigned long)diag_tim2_cnt_at_end,
                (unsigned long)diag_cnt_zero_at_end,
                (unsigned long)diag_last_cnt_at_end,

                (long)diag_tim2_from_zero_at_end,
                (long)diag_tim2_minus_last_at_end,

                (unsigned long)diag_tim2_cnt_after_stop,
                (long)diag_tim2_from_zero_after_stop,

                (unsigned long)diag_acc_counts_abs,
                (long)diag_acc_counts_signed,

                (unsigned long)diag_scan_idx,
                (unsigned long)diag_next_counts,

                (unsigned long)scan_idx,
                (unsigned long)next_counts,

                (unsigned)diag_retry_condition,
                (unsigned)diag_retry_success,
                (unsigned)diag_retry_timeout
            );

            usb_tx_service();
            tim6_delay_ms_local(TOF_END_TIM2_DIAG_REPEAT_DELAY_MS);
          }
#endif
        }


    }
  }

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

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
  RCC_CRSInitTypeDef pInit = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_HSI48;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV4;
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

  /** Enable the SYSCFG APB clock
  */
  __HAL_RCC_CRS_CLK_ENABLE();

  /** Configures CRS
  */
  pInit.Prescaler = RCC_CRS_SYNC_DIV1;
  pInit.Source = RCC_CRS_SYNC_SOURCE_USB;
  pInit.Polarity = RCC_CRS_SYNC_POLARITY_RISING;
  pInit.ReloadValue = __HAL_RCC_CRS_RELOADVALUE_CALCULATE(48000000,1000);
  pInit.ErrorLimitValue = 34;
  pInit.HSI48CalibrationValue = 32;

  HAL_RCCEx_CRSConfig(&pInit);
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x4052060F;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }

  /** I2C Fast mode Plus enable
  */
  HAL_I2CEx_EnableFastModePlus(I2C_FASTMODEPLUS_I2C1);
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI2;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 10;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 10;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */
  // wenn nicht sConfig.EncoderMode = TIM_ENCODERMODE_TI1; dann TIM_ENCODERMODE_TI2 und ch1 und ch2 umtauschen
  // sConfig.EncoderMode = TIM_ENCODERMODE_TI2;


  /*
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 65535;
  // htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI2;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 10;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 10;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM5 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM5_Init(void)
{

  /* USER CODE BEGIN TIM5_Init 0 */

  /* USER CODE END TIM5_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM5_Init 1 */

  /* USER CODE END TIM5_Init 1 */
  htim5.Instance = TIM5;
  htim5.Init.Prescaler = 169;
  htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim5.Init.Period = 4294967295;
  htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim5) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim5, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim5, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM5_Init 2 */

  /* USER CODE END TIM5_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, S1_LPN_Pin|S1_I2C_RST_Pin|S1_PWREN_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : S1_INT_Pin */
  GPIO_InitStruct.Pin = S1_INT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(S1_INT_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : S1_LPN_Pin S1_I2C_RST_Pin S1_PWREN_Pin */
  GPIO_InitStruct.Pin = S1_LPN_Pin|S1_I2C_RST_Pin|S1_PWREN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : SYNC_IN_Pin */
  GPIO_InitStruct.Pin = SYNC_IN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(SYNC_IN_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 3, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */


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
