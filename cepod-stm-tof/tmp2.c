
// --- einfache Winkelmessung ohne Richtung (nur Grad-Betrag seit Referenz) ---

uint32_t last_ms  = HAL_GetTick();
uint32_t last_prn = last_ms;

cnt_zero       = __HAL_TIM_GET_COUNTER(&htim2);
acc_counts_abs = 0;
last_deg_abs   = 0.0;

uint32_t last_cnt = cnt_zero;
bool     first    = true;

// Schwellen für "still" / "movement" Erkennung
#define ENC_STILL_EDGES_THRESH   5.0f   // |edges/s| < 5 -> "still"
#define ENC_STILL_MIN_SAMPLES    5      // wie viele stille Samples nötig
#define ENC_MOVE_EDGES_THRESH   8.0f   // |edges/s| > 20 -> "Bewegung gestartet"

// wie viele "stille" Samples im MEASURING-Zustand,
// bevor wir zurück in WAIT_MOVEMENT gehen:
#define ENC_MEAS_STILL_MIN_SAMPLES 7      // z.B. 10 * 50ms = 500ms
enc_state   = ENC_STATE_IDLE;
still_count = 0;
while (1) {

  uint32_t now_ms = HAL_GetTick();
  if ((now_ms - last_ms) < SAMPLE_MS) {
    // HAL_Delay(1);
    continue;
  }
  uint32_t dt_ms = now_ms - last_ms;
  last_ms = now_ms;

  uint32_t now_cnt = __HAL_TIM_GET_COUNTER(&htim2);

  // Δ wrap-sicher (TIM2 = 32-bit)
  int32_t dcnt = (int32_t)(now_cnt - last_cnt);

  if (first) {
    last_cnt = now_cnt;
    first    = false;
    for (uint8_t i = 0; i < MA_WINDOW; ++i) d_hist[i] = 0;
    edges_lp = 0.0f;
    continue;
  }

  last_cnt = now_cnt;

  // Rauschen filtern: sehr kleine Bewegungen ignorieren
  const int32_t NOISE_THRESH_CNT = 2;
  if (dcnt > -NOISE_THRESH_CNT && dcnt < NOISE_THRESH_CNT) {
    dcnt = 0;
  }

  // *** WICHTIG: nur den Betrag zählen -> keine Richtung ***
  int32_t dcnt_abs = (dcnt < 0) ? -dcnt : dcnt;
  // Nur im MEASURING-Zustand tatsächlich aufsummieren
  if (enc_state == ENC_STATE_MEASURING) {
    acc_counts_abs += (int64_t)dcnt_abs;
  }

  // Moving Average auf Δ (mit Vorzeichen, nur für edges/s)
  d_hist[d_pos] = dcnt;
  d_pos = (uint8_t)((d_pos + 1) % MA_WINDOW);
  int32_t dsum = 0;
  for (uint8_t i = 0; i < MA_WINDOW; ++i) dsum += d_hist[i];
  float dcnt_avg = (float)dsum / (float)MA_WINDOW;

  // edges/s (geglättet) + IIR (mit Vorzeichen, rein informativ)
  float dt_s = (float)dt_ms * 1e-3f;
  float edges_ps = dcnt_avg / dt_s;
  const float alpha = 0.3f;
  edges_lp += alpha * (edges_ps - edges_lp);

  // --- Auto-Reset-Zustandsautomat "Ruhe -> Bewegung" ---
  float edges_abs = fabsf(edges_lp);  // geglättete Kantenrate

  switch (enc_state) {

    case ENC_STATE_IDLE:
      // Wir suchen zuerst eine wirklich stille Phase
      if (edges_abs < ENC_STILL_EDGES_THRESH) {

        if (still_count < 255) still_count++;
        if (still_count >= ENC_STILL_MIN_SAMPLES) {
          // genug stille Samples gesehen -> nächster Schritt
          enc_state   = ENC_STATE_WAIT_MOVEMENT;
          // still_count bleibt, spielt ab hier aber keine große Rolle mehr
        }
      } else {
        // Nicht still, Zähler zurücksetzen
        still_count = 0;
      }
      break;

    case ENC_STATE_WAIT_MOVEMENT:
      // Ruhe war da, jetzt auf Start der Bewegung warten
      if (edges_abs > ENC_MOVE_EDGES_THRESH) {
        printf("[ENC] WAIT_MOVEMENT -> MEASURING (movement detected)\r\n");
        // *** HIER: Reset ausführen ***
        tof_encoder_set_reference();
        // Referenz-Counter synchron zum aktuellen Count
        cnt_zero   = now_cnt;
        last_cnt   = now_cnt;

        // Auto-Reset einmalig abgeschlossen:
        enc_state   = ENC_STATE_MEASURING;
        still_count = 0;

        // Optionales Debug:
        // printf("[ENC] AUTO-RESET: movement detected -> start at 0°\r\n");
      }
      break;

    case ENC_STATE_MEASURING:
      if (edges_abs < ENC_STILL_EDGES_THRESH) {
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

  // Winkel:
  // 1) Absoluter Mod-Winkel (optional, hier eher "Position")
  uint32_t rel_cnt = (uint32_t)(now_cnt - cnt_zero);
  double deg_mod = fmod((double)rel_cnt * 360.0 / (double)CNT_PER_360, 360.0);
  if (deg_mod < 0.0) deg_mod += 360.0;

  // 2) Winkelbetrag seit Referenz (ohne Richtung!)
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

  // HAL_Delay(1);
}