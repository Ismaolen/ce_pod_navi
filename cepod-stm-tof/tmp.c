// --- einfache Winkelmessung ohne Richtung (nur Grad-Betrag seit Referenz) ---

uint32_t last_ms  = HAL_GetTick();
uint32_t last_prn = last_ms;

cnt_zero       = __HAL_TIM_GET_COUNTER(&htim2);
acc_counts_abs = 0;
last_deg_abs   = 0.0;

uint32_t last_cnt = cnt_zero;
bool     first    = true;

// Schwellen für "still" / "movement" Erkennung
#define ENC_STILL_EDGES_THRESH       2.0f   // |edges/s| < 2 -> "still"
#define ENC_STILL_MIN_SAMPLES        5      // wie viele stille Samples nötig (IDLE)
#define ENC_MOVE_EDGES_THRESH       10.0f   // |edges/s| > 10 -> "Bewegung gestartet"
#define ENC_MEAS_STILL_MIN_SAMPLES   8      // wie lange still in MEASURING, bevor wir re-armen

enc_state   = ENC_STATE_IDLE;
still_count = 0;

while (1) {

  uint32_t now_ms = HAL_GetTick();
  if ((now_ms - last_ms) < SAMPLE_MS) {
    HAL_Delay(1);
    continue;
  }
  uint32_t dt_ms = now_ms - last_ms;
  last_ms = now_ms;

  uint32_t now_cnt = __HAL_TIM_GET_COUNTER(&htim2);

  // Δ wrap-sicher (TIM2 = 32-bit)
  int32_t dcnt_raw = (int32_t)(now_cnt - last_cnt);  // ROH-Delta
  last_cnt = now_cnt;

  if (first) {
    first = false;
    for (uint8_t i = 0; i < MA_WINDOW; ++i) d_hist[i] = 0;
    edges_lp = 0.0f;
    continue;
  }

  // Winkel: IMMER aus dcnt_raw zählen
  int32_t dcnt_abs = (dcnt_raw < 0) ? -dcnt_raw : dcnt_raw;
  if (enc_state == ENC_STATE_MEASURING) {
    acc_counts_abs += (int64_t)dcnt_abs;
  }

  // Für edges/s: gefiltertes Delta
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

  // edges/s (geglättet) + IIR (mit Vorzeichen, rein informativ)
  float dt_s = (float)dt_ms * 1e-3f;
  float edges_ps = dcnt_avg / dt_s;
  const float alpha = 0.3f;
  edges_lp += alpha * (edges_ps - edges_lp);

  float edges_abs = fabsf(edges_lp);

  // --- Auto-Reset-Zustandsautomat ---
  switch (enc_state) {

    case ENC_STATE_IDLE:
      if (edges_abs < ENC_STILL_EDGES_THRESH && dcnt_raw == 0) {
        if (still_count < 255) still_count++;
        if (still_count >= ENC_STILL_MIN_SAMPLES) {
          enc_state   = ENC_STATE_WAIT_MOVEMENT;
          still_count = 0;
        }
      } else {
        still_count = 0;
      }
      break;

    case ENC_STATE_WAIT_MOVEMENT:
      if (edges_abs > ENC_MOVE_EDGES_THRESH) {
        printf("[ENC] WAIT_MOVEMENT -> MEASURING (movement detected)\r\n");

        tof_encoder_set_reference();
        cnt_zero   = now_cnt;
        last_cnt   = now_cnt;

        acc_counts_abs = 0;
        last_deg_abs   = 0.0;

        enc_state   = ENC_STATE_MEASURING;
        still_count = 0;
      }
      break;

    case ENC_STATE_MEASURING:
      if ((edges_abs < ENC_STILL_EDGES_THRESH) && (dcnt_raw == 0)) {
        if (still_count < 255) still_count++;
        if (still_count >= ENC_MEAS_STILL_MIN_SAMPLES) {
          enc_state   = ENC_STATE_WAIT_MOVEMENT;
          still_count = 0;
          printf("[ENC] MEASURING -> WAIT_MOVEMENT (still after rotation)\r\n");
        }
      } else {
        still_count = 0;
      }
      break;
  }

  // Winkelberechnung aus acc_counts_abs
  double deg_abs = (double)acc_counts_abs * 360.0 / (double)CNT_PER_360;

  bool do_print = (fabs(deg_abs - last_deg_abs) >= (double)PRINT_MIN_DEG_STEP)
                  || ((now_ms - last_prn) >= PRINT_MAX_PERIOD_MS);

  if (do_print) {
    last_prn     = now_ms;
    last_deg_abs = deg_abs;

    printf("[ENC] deg_abs=%.2f°  cnt=%lu  d_avg=%.1f  edges/s=%+.1f\r\n",
           deg_abs,
           (unsigned long)now_cnt,
           (double)dcnt_avg,
           (double)edges_lp);
  }
}