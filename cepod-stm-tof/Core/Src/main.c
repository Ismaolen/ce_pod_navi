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
TIM_HandleTypeDef htim6;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM6_Init(void);
/* USER CODE BEGIN PFP */

#include "usbd_cdc_if.h"
#include "usbd_core.h"
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static uint8_t cdc_send_blocking_chunked(const uint8_t *buf, uint16_t len)
{
  const uint16_t mtu = 64; // CDC_DATA_FS_MAX_PACKET_SIZE
  while (len) {
    uint16_t chunk = (len > mtu) ? mtu : len;

    while (CDC_Transmit_FS((uint8_t*)buf, chunk) == USBD_BUSY) {
      // kurz atmen, während USB sendet
      // optional: sensor_min_process();
      HAL_Delay(1);
    }


    buf += chunk;
    len -= chunk;
  }
  return 0;
}


/* ---- Mini-Debug-Helfer (einfügen vor Nutzung, z.B. oben in USER CODE 2) --- */
static inline void dbg(const char *s)
{
  extern USBD_HandleTypeDef hUsbDeviceFS;
  if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) return;

  // kurze Busy-Entzerrung (max ~50ms)
  for (int i = 0; i < 50; ++i) {
    if (CDC_Transmit_FS((uint8_t*)s, (uint16_t)strlen(s)) == (uint8_t)USBD_OK) return;
    HAL_Delay(1);
  }
}

int _write(int file, char *ptr, int len) {
  CDC_Transmit_FS((uint8_t*) ptr, len); return len;
}

































static void tim6_delay_ms_local(uint32_t ms)
{
  // Falls TIM6 auf 1 MHz läuft (1 tick = 1 us):
  while (ms--) {
    uint32_t start = TIM6->CNT;
    while ((uint32_t)(TIM6->CNT - start) < 1000u) { __NOP(); }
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

  /* ToF-INT liegt auf PC13 laut .ioc */
  if (GPIO_Pin == S1_INT_Pin) {
    /* TIM2 zählt in 1 µs; Zeitstempel aus Counter lesen */
    uint32_t t_int_us = __HAL_TIM_GET_COUNTER(&htim2);
    /*smi_dbg_raw("HAL_GPIO_EXTI_Callback\n\r");*/
    sensor_min_on_tof_int(t_int_us);
  }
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
  MX_TIM6_Init();
  /* USER CODE BEGIN 2 */


  dbg("[INFO] Start-STM-Sensor\n\r");
  HAL_Delay(1000);

  // --- nach MX_Init() und TIM2-Init ---



  printf("__HAL_TIM_SET_COUNTER erfolgreich: %d, %s\n\r", __LINE__, __FUNCTION__);
  HAL_StatusTypeDef tim_status = HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);   // X4-Decoder läuft jetzt. :contentReference[oaicite:0]{index=0}
  if (tim_status == HAL_ERROR) {
    printf("HAL_TIM_Encoder_Start HAL_ERROR: %d, %s\n\r", __LINE__, __FUNCTION__);
    while (1) {
      printf("HAL_TIM_Encoder_Start HAL_ERROR: %d, %s\n\r", __LINE__, __FUNCTION__);
      HAL_Delay(500);
    }
  }
  __HAL_TIM_SET_COUNTER(&htim2, 0);
  HAL_Delay(1000);

  printf("HAL_TIM_Encoder_Start erfolgreich: %d, %s\n\r", __LINE__, __FUNCTION__);




  HAL_TIM_Base_Start(&htim6);




  /*// Encoder-Konfiguration
#define CNT_PER_360         5726u         // Encoder-Counts pro 360°
#define SAMPLE_MS           50u           // Abtastintervall in ms
#define MA_WINDOW           1             // Moving-Average-Fenster (hier 1 = aus)
// #define MA_WINDOW           5
#define PRINT_MIN_DEG_STEP  1             // nur drucken, wenn sich Winkel >= 1° ändert
#define PRINT_MAX_PERIOD_MS 500u          // spätestens alle 500ms drucken


static int64_t acc_counts_abs = 0;         // aufsummierte |Δcnt| seit Start
static int32_t d_hist[MA_WINDOW] = {0};
static uint8_t d_pos            = 0;
static float edges_lp         = 0.0f;

static uint32_t cnt_zero        = 0;       // Referenz-Count für deg_mod
static double last_deg_abs    = 0.0;      // letzter ausgegebener Winkel


// --- einfache Winkelmessung ohne Richtung (nur Grad-Betrag seit Referenz) ---

uint32_t last_ms  = HAL_GetTick();
uint32_t last_prn = last_ms;

// Referenz & Akkumulatoren initialisieren
cnt_zero       = __HAL_TIM_GET_COUNTER(&htim2);
acc_counts_abs = 0;
last_deg_abs   = 0.0;

uint32_t last_cnt = cnt_zero;
bool     first    = true;

                                // Einfacher Mess-Zustand: 0 = wartet auf Start, 1 = misst
bool measuring = false;        // wird per sync_start_flag gesteuert

// MA / Filter-Init, falls global: d_hist[], d_pos, edges_lp müssen vorher deklariert sein
for (uint8_t i = 0; i < MA_WINDOW; ++i) d_hist[i] = 0;
d_pos   = 0;
edges_lp = 0.0f;

while (1) {

  uint32_t now_ms = HAL_GetTick();
  if ((now_ms - last_ms) < SAMPLE_MS) {
    // HAL_Delay(1);
    continue;
  }
  uint32_t dt_ms = now_ms - last_ms;
  last_ms = now_ms;

  uint32_t now_cnt = __HAL_TIM_GET_COUNTER(&htim2);

  // --- SYNC-Interrupt auswerten: Start/Ende der Messung ---
  if (sync_start_flag) {
    // Flag zurücksetzen (damit der nächste Puls wieder erkannt wird)
    sync_start_flag = 0;

    if (!measuring) {
      // *** START einer neuen Messung ***
      measuring     = true;

      // Referenz und Zähler zurücksetzen
      cnt_zero       = now_cnt;
      last_cnt       = now_cnt;
      acc_counts_abs = 0;
      last_deg_abs   = 0.0;

      // Filter-Fenster „frisch“ machen, damit edges_lp sauber startet
      for (uint8_t i = 0; i < MA_WINDOW; ++i) d_hist[i] = 0;
      d_pos   = 0;
      edges_lp = 0.0f;

      printf("[ENC] SYNC START -> MEASURING\r\n");
    } else {
      // *** ENDE der Messung ***
      measuring = false;

      // An dieser Stelle bleibt acc_counts_abs eingefroren.
      double final_deg = (double)acc_counts_abs * 360.0 / (double)CNT_PER_360;
      printf("[ENC] SYNC END -> IDLE  (deg_abs=%.2f°)\r\n", final_deg);
    }
  }

  // Δ wrap-sicher (TIM2 = 32-bit)
  int32_t dcnt_raw = (int32_t)(now_cnt - last_cnt);
  last_cnt = now_cnt;

  if (first) {
    // erstes echtes Sample überspringen (kein gültiges dcnt)
    first = false;
    continue;
  }

  // --- Winkel: IMMER aus dcnt_raw, aber nur im Messfenster aufsummieren ---
  int32_t dcnt_abs = (dcnt_raw < 0) ? -dcnt_raw : dcnt_raw;
  if (measuring) {
    acc_counts_abs += (int64_t)dcnt_abs;
  }

  // --- edges/s nur als Info (gefiltert) ---
  int32_t dcnt_filt = dcnt_raw;
  const int32_t NOISE_THRESH_CNT = 2;
  if (dcnt_filt > -NOISE_THRESH_CNT && dcnt_filt < NOISE_THRESH_CNT) {
    dcnt_filt = 0;
  }

  // Moving Average auf Δ (mit Vorzeichen, nur für edges/s)
  d_hist[d_pos] = dcnt_filt;
  d_pos = (uint8_t)((d_pos + 1) % MA_WINDOW);
  int32_t dsum = 0;
  for (uint8_t i = 0; i < MA_WINDOW; ++i) dsum += d_hist[i];
  float dcnt_avg = (float)dsum / (float)MA_WINDOW;

  // edges/s (geglättet) + IIR (rein informativ)
  float dt_s    = (float)dt_ms * 1e-3f;
  float edges_ps = dcnt_avg / dt_s;
  const float alpha = 0.3f;
  edges_lp += alpha * (edges_ps - edges_lp);

  // --- Winkelbetrag seit Referenz (ohne Richtung!) ---
  double deg_abs = (double)acc_counts_abs * 360.0 / (double)CNT_PER_360;

  // Optional: wenn eine aktuelle Mod-Position gewünscht:
  // uint32_t rel_cnt = (uint32_t)(now_cnt - cnt_zero);
  // double deg_mod = fmod((double)rel_cnt * 360.0 / (double)CNT_PER_360, 360.0);
  // if (deg_mod < 0.0) deg_mod += 360.0;

  bool do_print = (fabs(deg_abs - last_deg_abs) >= (double)PRINT_MIN_DEG_STEP)
                  || ((now_ms - last_prn) >= PRINT_MAX_PERIOD_MS);

  if (do_print) {
    last_prn     = now_ms;
    last_deg_abs = deg_abs;

    /*
    printf("[ENC] deg_abs=%.2f°  cnt=%lu  d_avg=%.1f  edges/s=%+.1f\r\n",
           deg_abs,
           (unsigned long)now_cnt,
           (double)dcnt_avg,
           (double)edges_lp);
           #1#
    printf("[TOF] deg_abs=%lu°\r\n",
           (int32_t)deg_abs);


  }
}*/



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

        if (!measuring) {
          // START einer neuen Messung
          measuring     = true;
          cnt_zero       = now_cnt;
          last_cnt       = now_cnt;
          acc_counts_abs = 0;
          printf("[ENC] SYNC START -> MEASURING\r\n");
        } else {
          // ENDE der Messung
          measuring = false;
          double final_deg = (double)acc_counts_abs * 360.0 / (double)CNT_PER_360;
          printf("[ENC] SYNC END -> IDLE  (deg_abs=%.2f°)\r\n", final_deg);
          is_end = true;




        }
      }

      // Δ (wrap-sicher, TIM2 = 32-bit)
      int32_t dcnt = (int16_t)(now_cnt - last_cnt);
      last_cnt = now_cnt;

      // erstes gültiges Δ überspringen
      if (first) {
        first = false;
        continue;
      }

      if (measuring) {
        if (dcnt < 0) dcnt = -dcnt;
        acc_counts_abs += (int64_t)dcnt;
      }

      // aktueller Winkelbetrag seit Start (ohne Richtung)
      double deg_abs = (double)acc_counts_abs * 360.0 / (double)CNT_PER_360;



      // einfache Ausgabe
      if (DEBUG_timing == 50000) {
        printf("[TOF] deg_abs=%.2f°\r\n", deg_abs);
        DEBUG_timing = 0;


      }
    }













  /* ========================= Stelle 1: Bring-up/Init ========================= */

  /* kurz: Power OFF (reset sequence) */
  dbg("[RST] OFF\r\n");
  HAL_GPIO_WritePin(S1_PWREN_GPIO_Port, S1_PWREN_Pin, GPIO_PIN_RESET);
  HAL_Delay(100);
  HAL_GPIO_WritePin(S1_LPN_GPIO_Port, S1_LPN_Pin, GPIO_PIN_RESET);
  HAL_Delay(100);
  HAL_GPIO_WritePin(S1_PWREN_GPIO_Port, S1_PWREN_Pin, GPIO_PIN_SET);
  HAL_Delay(200);


  /* Power ON + wake LPN */
  dbg("[RST] ON\r\n");
  HAL_GPIO_WritePin(S1_LPN_GPIO_Port, S1_LPN_Pin, GPIO_PIN_SET);
  HAL_Delay(200);

  /* USB warten */
  dbg("[USB] wait cfg\r\n");
  HAL_Delay(4000);
  extern USBD_HandleTypeDef hUsbDeviceFS;
  /* Warten, bis die CDC-Schnittstelle konfiguriert ist (max. ~3 s) */
  uint32_t t0 = HAL_GetTick();
  while (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) {
    if ((HAL_GetTick() - t0) > 3000u) break;
  }
  if (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED) {
    dbg("[USB] OK\r\n");
  } else {
    dbg("[USB] TIMEOUT\r\n");
  }

  /* Einmaliger Probe-Text → verifiziert, dass Minicom am richtigen Port hängt */
  (void)CDC_Transmit_FS((uint8_t*)"CDC OK\r\n", 8);
  HAL_Delay(100);

  /* Nur TIM2-Basis starten (für µs-Zeitstempel im EXTI); KEIN IC-Start */
  dbg("[TIM2] base start\r\n");
  __HAL_TIM_SET_COUNTER(&htim2, 0);
  HAL_TIM_Base_Start(&htim2);

  /* USB/CDC & CRC sind bereits per MX_* initialisiert */

  dbg("[SMI] init\r\n");
  sensor_min_init();

  sensor_min_set_output_mask(
        SENSOR_MIN_F_DISTANCE_MM
      | SENSOR_MIN_F_TARGET_STATUS
      | SENSOR_MIN_F_RANGE_SIGMA_MM
      | SENSOR_MIN_F_SIGNAL_PER_SPAD
      | SENSOR_MIN_F_AMBIENT_PER_SPAD
      | SENSOR_MIN_F_NB_SPADS_ENABLED
      | SENSOR_MIN_F_REFLECTANCE
  );

  /* ToF/ULD initialisieren – Retry/Recover bei Fehler */
  int retry = 0;
  for (; retry < 3; ++retry) {
    dbg("[TOF] try\r\n");
    if (sensor_min_tof_init()) {
      dbg("[TOF] ok\r\n");
      break;  /* Erfolg */
    }
    dbg("[TOF] err,recover\r\n");
    (void)sensor_min_try_recover();
    HAL_Delay(10);
  }

  char m[32];
  snprintf(m, sizeof(m), "[POST] st=%d\r\n", (int)sensor_min_state());
  dbg(m);   // sollte 2 (CONFIG) sein
  if (retry == 3) {
    dbg("[TOF] FATAL\r\n");
    Error_Handler();
  }


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    /* ========================= Stelle 2: Main-Loop/Tx ========================== */
    {
      static sensor_min_frame_t pkt;

      /* Debug-Zähler/Herzschlag */
      static uint32_t last_pkt_ms = 0;
      static uint32_t last_hb_ms  = 0;
      static uint32_t tx_cnt      = 0;

      /* 1) ALLE INT-Events verarbeiten (nicht nur eins!) */
      /*int proc_count = 0;
      while (proc_count < 10) { /* max 10 Iterationen pro Loop #1#
        sensor_min_process();
        proc_count++;
        /* Wenn keine Events mehr da sind, bricht process intern ab #1#
      }*/
      sensor_min_process();

      /* 2) alle fertigen Frames holen und per USB senden (ohne CRC) */
      while (sensor_min_pop_packet(&pkt)) {
        /* direkt die Payload senden, chunked in 64-Byte */
        cdc_send_blocking_chunked((const uint8_t *)&pkt, (uint16_t)sizeof(pkt));

        last_pkt_ms = HAL_GetTick();
      }

      /* nur recovern, wenn der State wirklich ERROR ist */
      const sensor_min_error_t err = sensor_min_last_error();
      const sensor_min_state_t st  = sensor_min_state();
      if (st == SENSOR_MIN_STATE_ERROR && err != SENSOR_MIN_ERR_NONE) {
        /*dbg("[ERR] recover\r\n");*/
        (void)sensor_min_try_recover();
      }

      /*/* 4) Heartbeat, wenn >1s keine Pakete #1#
      const uint32_t now = HAL_GetTick();
      if ((now - last_pkt_ms) > 1000u && (now - last_hb_ms) > 1000u) {
        dbg("[HB] nopkt\r\n");
        last_hb_ms = now;
      }*/
    }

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
  /* USER CODE BEGIN TIM2_Init 2 */

  /*
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI1;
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
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 169;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 65535;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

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
