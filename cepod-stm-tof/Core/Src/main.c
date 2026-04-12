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

#include "usbd_cdc.h"
#include "usbd_cdc_if.h"
#include "../app/Inc/sensor_min.h"
#include "../app/Inc/debug_helper.h"
#include "time.h"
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

#include "usbd_cdc_if.h"
#include "usbd_core.h"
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

static int cdc_write_blocking(const uint8_t *buf, uint16_t len)
{
  extern USBD_HandleTypeDef hUsbDeviceFS;

  if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) {
    return 0;   // USB noch nicht verbunden
  }

  while (len > 0) {
    uint16_t chunk = (len > 64u) ? 64u : len;

    uint32_t t0 = HAL_GetTick();
    while (CDC_Transmit_FS((uint8_t *)buf, chunk) == USBD_BUSY) {
      if ((HAL_GetTick() - t0) > 100u) {
        return 0;   // Timeout
      }
    }

    buf += chunk;
    len -= chunk;
  }

  return 1;
}

int _write(int file, char *ptr, int len)
{
  (void)file;
  extern USBD_HandleTypeDef hUsbDeviceFS;

  if (ptr == NULL || len <= 0) {
    return 0;
  }

  uint32_t t0 = HAL_GetTick();
  while (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) {
    if ((HAL_GetTick() - t0) > 2000u) {
      return 0;
    }
  }

  if (cdc_write_blocking((const uint8_t *)ptr, (uint16_t)len)) {
    return len;
  }

  return 0;
}

/*
int _write(int file, char *ptr, int len) {
  CDC_Transmit_FS((uint8_t*) ptr, len); return len;
}
*/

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
    // sehr kurz: nur die shared volatile-Flag setzen
    sync_start_flag = 1;
    return;
    // fertig — ISR beendet sich schnell
  }
}





static uint8_t cdc_send_blocking_chunked(const uint8_t *buf, uint16_t len)
{
  const uint16_t mtu = 64; // CDC_DATA_FS_MAX_PACKET_SIZE
  while (len) {
    uint16_t chunk = (len > mtu) ? mtu : len;

    while (CDC_Transmit_FS((uint8_t*)buf, chunk) == USBD_BUSY) {
      // kurz atmen, während USB sendet
      // tim6_delay_ms_local(1);
      //HAL_Delay(1);
    }


    buf += chunk;
    len -= chunk;
  }
  return 0;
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
  printf("[BOOT] USB CDC ready\r\n");
  tim6_delay_ms_local(200);

  //i2c_scan_table();
  //tim6_delay_ms_local(25);


  if (!tof_usb_preinit()) {
    printf("[INFO] tof_usb_preinit Fehlgeschlagen\r\n");
  }
  else {
    printf("[MAIN] tof_usb_preinit ok\r\n");
    tim6_delay_ms_local(50);
    tof_test_20_scans_matrix();
  }



int mood = 1;
  if (mood == 1) {
    // Encoder-Konfiguration
//#define CNT_PER_360  5726u   // Encoder-Counts pro 360°
// #define CNT_PER_360  5688u   // Encoder-Counts pro 360°
#define CNT_PER_360  5645u   // Encoder-Counts pro 360°


    // kommt aus EXTI-ISR
    int DEBUG_timing = 0;
    // Aufsummierte |Δcnt| seit Start
    static int64_t  acc_counts_abs = 0;
    // Referenz-Count beim Start
    static uint32_t cnt_zero       = 0;
    // letzter gelesener Counter
    static uint32_t last_cnt       = 0;


#define SCANS_PER_REV 361u

    static uint32_t next_counts = 0;   // nächste Count-Schwelle, bei der wir ein Frame wollen
    static uint32_t scan_idx    = 0;   // 0..360 (ein Frame pro Grad)
    static uint32_t err_acc     = 0;   // Rest-Verteilung für 15/16 counts Schritte


    static int64_t acc_counts = 0;   // signed





    // void tof_encoder_loop(void)
    // Initialzustand
    cnt_zero       = __HAL_TIM_GET_COUNTER(&htim2);
    last_cnt       = cnt_zero;
    acc_counts_abs = 0;

    bool measuring = false;
    bool first     = true;
    bool is_end = false;

    while (1) {
      DEBUG_timing++;

      uint32_t now_cnt = __HAL_TIM_GET_COUNTER(&htim2);

      // --- SYNC-Interrupt auswerten: Start/Ende der Messung ---
      if (sync_start_flag) {

        sync_start_flag = 0;  // Flag zurücksetzen
        DEBUG_timing = 0;

        if (!measuring) {
          // START einer neuen Messung
          measuring     = true;
          cnt_zero       = now_cnt;
          last_cnt       = now_cnt;
          acc_counts_abs = 0;

          scan_idx    = 0;

          err_acc     = 0;



          // 0° sofort auslösen (optional)
          (void)sensor_min_poll((double)0);
          sensor_min_frame_t pkt;
          while (sensor_min_pop_packet(&pkt)) {
            (void)cdc_send_blocking_chunked((const uint8_t*)&pkt, (uint16_t)sizeof(pkt));
          }

          // nächste Schwelle = erstes Grad
          const uint32_t base_step = CNT_PER_360 / SCANS_PER_REV;
          next_counts = base_step;   // statt 0
          scan_idx = 1;              // weil 0° schon gemacht

          // printf("[ENC] SYNC START -> MEASURING\r\n");
          is_end = false;
          start_rang();

        } else {
          DEBUG_timing = 0;
          // ENDE der Messung
          measuring = false;
          double final_deg = (double)acc_counts_abs * 360.0 / (double)CNT_PER_360;
          // printf("[ENC] SYNC END -> IDLE  (deg_abs=%.2f°)\r\n", final_deg);
          is_end = true;



          /*
          // Letzte ToF-Frames nach END-SYNC noch kurz abholen
          //    - damit der letzte 360°-Frame noch ankommt
          //      weil nach END-SYNC oft noch ein letzter Frame fertig wird
          //      sonst endet das Log bei 359 statt 360
          const uint32_t t_flush0 = HAL_GetTick();
          while ((HAL_GetTick() - t_flush0) < 120u) {
            // 360° weiter pollen, damit der End-Frame nicht verloren geht
            (void)sensor_min_poll((double)36000.0);
            // Alle fertigen Frames sofort noch senden
            sensor_min_frame_t pkt;
            while (sensor_min_pop_packet(&pkt)) {
              (void)cdc_send_blocking_chunked((const uint8_t*)&pkt,
                                              (uint16_t)sizeof(pkt));
            }
          }
          */
          // Ring leeren
          sensor_min_frame_t pkt;
          while (sensor_min_pop_packet(&pkt)) {
            (void)cdc_send_blocking_chunked((const uint8_t*)&pkt,
                                            (uint16_t)sizeof(pkt));
          }

          stop_rang();
        }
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

      // aktueller Winkelbetrag seit Start (ohne Richtung)
      //double deg_abs = (double)acc_counts_abs * 360.0 / (double)CNT_PER_360;


      if (measuring && !is_end) {

        // Schrittweite in Counts, verteilt auf 360 Schritte:
        const uint32_t base_step = CNT_PER_360 / SCANS_PER_REV;  // bei 5726 -> 15
        const uint32_t rem_step  = CNT_PER_360 % SCANS_PER_REV;  // bei 5726 -> 326


        // Wenn wir viel zu schnell drehen und mehrere Grad “überspringen”:
        while (scan_idx < SCANS_PER_REV && (uint64_t)acc_counts_abs >= (uint64_t)next_counts) {

          // genau 1 Frame pro Grad: 0..360
          const uint16_t angle_x100 = (uint16_t)(scan_idx * 100u);

          // 1) Poll mit festem Gradstempel
          bool got = sensor_min_poll((double)angle_x100);

          // 2) alles fertige sofort rausschieben
          sensor_min_frame_t pkt;
          while (sensor_min_pop_packet(&pkt)) {
            (void)cdc_send_blocking_chunked((const uint8_t*)&pkt, (uint16_t)sizeof(pkt));
          }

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


    }
  }

  // 3-Frames pro Grad
  if (mood == 2) {
  // Encoder-Konfiguration
  #define CNT_PER_360  5688u   // Encoder-Counts pro 360°

  // Ziel: 3 Frames pro Grad => 1080 Frames pro Umdrehung
  #define SCANS_PER_REV    360u
  #define FRAMES_PER_DEG   3u
  #define STEPS_PER_REV    (SCANS_PER_REV * FRAMES_PER_DEG)   // 1080

  int DEBUG_timing = 0;

  static int64_t   acc_counts_abs = 0;
  static uint32_t  cnt_zero       = 0;
  static uint32_t  last_cnt       = 0;

  // Trigger-Logik (jetzt pro "Step", nicht pro Grad)
  static uint32_t  next_counts = 0;   // nächste Count-Schwelle für den nächsten Frame
  static uint32_t  step_idx    = 0;   // 0..(STEPS_PER_REV-1) => 0..1079
  static uint32_t  err_acc     = 0;   // Rest-Verteilung für base_step/base_step+1

  // Initialzustand
  cnt_zero       = __HAL_TIM_GET_COUNTER(&htim2);
  last_cnt       = cnt_zero;
  acc_counts_abs = 0;

  bool measuring = false;
  bool first     = true;
  bool is_end    = false;

  while (1) {
    DEBUG_timing++;

    uint32_t now_cnt = __HAL_TIM_GET_COUNTER(&htim2);

    // --- SYNC-Interrupt auswerten: Start/Ende der Messung ---
    if (sync_start_flag) {
      sync_start_flag = 0;
      DEBUG_timing    = 0;

      if (!measuring) {
        // START
        measuring      = true;
        cnt_zero       = now_cnt;
        last_cnt       = now_cnt;
        acc_counts_abs = 0;

        step_idx = 0;
        err_acc  = 0;

        // 0° sofort auslösen (Frame #0 von 3 für Grad 0)
        (void)sensor_min_poll((double)0);
        sensor_min_frame_t pkt;
        while (sensor_min_pop_packet(&pkt)) {
          (void)cdc_send_blocking_chunked((const uint8_t*)&pkt, (uint16_t)sizeof(pkt));
        }

        // nächste Schwelle: erster "Step" nach base_step counts (1/3 Grad)
        const uint32_t base_step = CNT_PER_360 / STEPS_PER_REV;
        next_counts = base_step;
        step_idx = 1;  // weil Step 0 (0°) schon getriggert wurde

        printf("[ENC] SYNC START -> MEASURING\r\n");
        is_end = false;

        start_rang();
      } else {
        // ENDE
        measuring = false;
        double final_deg = (double)acc_counts_abs * 360.0 / (double)CNT_PER_360;
        printf("[ENC] SYNC END -> IDLE  (deg_abs=%.2f°)\r\n", final_deg);
        is_end = true;
        stop_rang();
      }
    }

    // Δ (wrap-sicher, TIM2 = 32-bit)
    int32_t dcnt = (int32_t)(now_cnt - last_cnt);
    last_cnt = now_cnt;

    if (first) {
      first = false;
    }

    if (measuring) {
      if (dcnt < 0) dcnt = -dcnt;
      acc_counts_abs += (int64_t)dcnt;
    }

    if (measuring && !is_end) {
      // Schrittweite in Counts, verteilt auf 1080 Steps:
      const uint32_t base_step = CNT_PER_360 / STEPS_PER_REV;
      const uint32_t rem_step  = CNT_PER_360 % STEPS_PER_REV;

      // Wenn schnell gedreht wird, mehrere Steps nachholen:
      while (step_idx < STEPS_PER_REV && (uint64_t)acc_counts_abs >= (uint64_t)next_counts) {

        // 3 Frames pro Grad: 0..0..0, 1..1..1, ..., 359..359..359
        const uint16_t deg_idx    = (uint16_t)(step_idx / FRAMES_PER_DEG); // 0..359
        const uint16_t angle_x100 = (uint16_t)(deg_idx * 100u);

        // 1) ToF pollen mit festem Gradstempel
        bool got = sensor_min_poll((double)angle_x100);

        // 2) alles fertige sofort rausschieben
        sensor_min_frame_t pkt;
        while (sensor_min_pop_packet(&pkt)) {
          (void)cdc_send_blocking_chunked((const uint8_t*)&pkt, (uint16_t)sizeof(pkt));
        }

        // Nur weiterzählen, wenn wir wirklich einen neuen Frame bekommen haben
        if (got) {
          step_idx++;
          next_counts += base_step;

          err_acc += rem_step;
          if (err_acc >= STEPS_PER_REV) {
            next_counts += 1u;
            err_acc -= STEPS_PER_REV;
          }
        } else {
          // nichts ready -> NICHT step_idx erhöhen, sonst fehlen Frames
          break; // raus aus while, später erneut probieren
        }
      }
    }
  }
}
  else if (mood == 3) {

    // Encoder-Konfiguration
  #define CNT_PER_360  5726u   // Encoder-Counts pro 360°

    // kommt aus EXTI-ISR
    int DEBUG_timing = 0;
    // Aufsummierte |Δcnt| seit Start
    static int64_t  acc_counts_abs = 0;
    // Referenz-Count beim Start
    static uint32_t cnt_zero       = 0;
    // letzter gelesener Counter
    static uint32_t last_cnt       = 0;



    // void tof_encoder_loop(void)
    // Initialzustand
    cnt_zero       = __HAL_TIM_GET_COUNTER(&htim2);
    last_cnt       = cnt_zero;
    acc_counts_abs = 0;

    bool measuring = false;
    bool first     = true;
    bool is_end = false;

    while (1) {
      DEBUG_timing++;

      uint32_t now_cnt = __HAL_TIM_GET_COUNTER(&htim2);

      // --- SYNC-Interrupt auswerten: Start/Ende der Messung ---
      if (sync_start_flag) {

        sync_start_flag = 0;  // Flag zurücksetzen
        DEBUG_timing = 0;

        if (!measuring) {
          // START einer neuen Messung
          measuring     = true;
          cnt_zero       = now_cnt;
          last_cnt       = now_cnt;
          acc_counts_abs = 0;
          printf("[ENC] SYNC START -> MEASURING\r\n");
          is_end = false;

          start_rang();

        } else {
          DEBUG_timing = 0;
          // ENDE der Messung
          measuring = false;
          double final_deg = (double)acc_counts_abs * 360.0 / (double)CNT_PER_360;
          printf("[ENC] SYNC END -> IDLE  (deg_abs=%.2f°)\r\n", final_deg);
          is_end = true;
          stop_rang();
        }
      }

      // Δ (wrap-sicher, TIM2 = 32-bit)
      int32_t dcnt = (int16_t)(now_cnt - last_cnt);
      last_cnt = now_cnt;

      // erstes gültiges Δ überspringen
      if (first) {
        first = false;
        goto TOF_POLL_SEND; // erstes Δ überspringen, aber ToF trotzdem pollen/senden
        // continue;
      }

      if (measuring) {
        if (dcnt < 0) dcnt = -dcnt;
        acc_counts_abs += (int64_t)dcnt;
      }

      // aktueller Winkelbetrag seit Start (ohne Richtung)
      //double deg_abs = (double)acc_counts_abs * 360.0 / (double)CNT_PER_360;



      /*
      // einfache Ausgabe
      if (DEBUG_timing == 50000) {
      //  printf("[TOF] deg_abs=%.2f°\r\n", deg_abs);
        DEBUG_timing = 0;


      }
      */





    if (!is_end && DEBUG_timing == 500) {
      TOF_POLL_SEND:
      // ------------------------- ToF: pollen + senden --------------------------
      // Winkel*100 aus vorhandenem Wert ableiten – KEINE weitere Logik.
      // const uint16_t angle_x100 = (uint16_t)(deg_abs * 100.0 + 0.5);
      //printf("\n\rDebug_Timing_erreicht\n\r");
      const double angle_x100 =
          (uint16_t)(( (uint64_t)acc_counts_abs * 36000u ) / (uint64_t)CNT_PER_360);
      // 1) Einmal pollen (DataReady → Fetch → Frame in internen Ring)
      (void)sensor_min_poll(angle_x100);

      // 2) Alles, was fertig ist, sofort über USB schicken (Chunked 64B)
      sensor_min_frame_t pkt;
      while (sensor_min_pop_packet(&pkt)) {
        (void)cdc_send_blocking_chunked((const uint8_t*)&pkt, (uint16_t)sizeof(pkt));
      }
      DEBUG_timing = 0;

      // -------------------- Ende der minimalen ToF-Integration ------------------
    }



    }

  }














  /*
  sensor_min_set_output_mask(
        SENSOR_MIN_F_DISTANCE_MM
      | SENSOR_MIN_F_TARGET_STATUS
      | SENSOR_MIN_F_RANGE_SIGMA_MM
      | SENSOR_MIN_F_SIGNAL_PER_SPAD
      | SENSOR_MIN_F_AMBIENT_PER_SPAD
      | SENSOR_MIN_F_NB_SPADS_ENABLED
      | SENSOR_MIN_F_REFLECTANCE
  );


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
