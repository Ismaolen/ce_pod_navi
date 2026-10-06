//
// Created by dondo on 11/2/25.
//


/* === Teil 1: Init & Pulse-Set (ohne Start) === */
#include "sync_out.h"
#include <string.h>

/* ---------- file-scope Zustand (nur für Teil 1 benötigt) ------------------ */
static sync_out_cfg_t s_cfg;                     /* vollständige Konfig-Kopie   */
static volatile bool  s_enabled = false;         /* Ausgabefreigabe             */
static volatile uint32_t s_steps_emitted = 0u;
static volatile uint32_t s_index_emitted = 0u;
static volatile uint32_t s_suppressed   = 0u;
static volatile int32_t        s_angle_acc_x100 = 0;      /* 0..35999                    */
static int32_t        s_tick_deg_x100  = 0;      /* vorberechnete Skala         */

#ifndef SYNC_OUT_MAX_PULSES_PER_CALL
#define SYNC_OUT_MAX_PULSES_PER_CALL  360  /* Deckel pro Aufruf (Index + Steps zusammen) */
#endif


/* nur für Teil 1 genutzt */
static inline uint16_t prv_clamp_min_u16(uint16_t v, uint16_t minv)
{
    return (v < minv) ? minv : v;
}

/* 1) Initialisiert das Modul, übernimmt TIM/Channel & Defaults, setzt State zurück. */
void sync_out_init(const sync_out_cfg_t *cfg)
{
    if ((cfg == NULL) || (cfg->pulse_tim == NULL)) {
        return; /* keine HW-Aktion, sauber aussteigen */
    }

    /* strukturweise Kopie der übergebenen Konfiguration */
    s_cfg = *cfg;

    /* Defaults/Bounds anwenden */
    {
        const uint16_t step_def  = (SYNC_OUT_STEP_DEFAULT_US  >= SYNC_OUT_STEP_MIN_US)
                                   ? SYNC_OUT_STEP_DEFAULT_US  : SYNC_OUT_STEP_MIN_US;
        const uint16_t index_def = (SYNC_OUT_INDEX_DEFAULT_US >= SYNC_OUT_INDEX_MIN_US)
                                   ? SYNC_OUT_INDEX_DEFAULT_US : SYNC_OUT_INDEX_MIN_US;

        if (s_cfg.step_pulse_us == 0u)  { s_cfg.step_pulse_us  = step_def;  }
        if (s_cfg.index_pulse_us == 0u) { s_cfg.index_pulse_us = index_def; }

        s_cfg.step_pulse_us  = prv_clamp_min_u16(s_cfg.step_pulse_us,  SYNC_OUT_STEP_MIN_US);
        s_cfg.index_pulse_us = prv_clamp_min_u16(s_cfg.index_pulse_us, SYNC_OUT_INDEX_MIN_US);
    }

    /* State zurücksetzen */
    s_enabled = false;
    s_angle_acc_x100 = 0;
    s_tick_deg_x100  = 0;
    s_steps_emitted = 0u;
    s_index_emitted = 0u;
    s_suppressed    = 0u;

    /* sichere Defaults in die Register schreiben (ohne Start) */
    if ((s_cfg.pulse_tim != NULL) && (s_cfg.pulse_channel != 0u)) {
        __HAL_TIM_SET_COMPARE(s_cfg.pulse_tim, s_cfg.pulse_channel, (uint32_t)s_cfg.step_pulse_us);
        __HAL_TIM_SET_AUTORELOAD(s_cfg.pulse_tim, (uint32_t)(s_cfg.step_pulse_us + 1u));
    }
}

/* 2) Setzt Pulsbreiten (µs), clamp auf Minima; kein Start, keine Enable-Änderung. */
void sync_out_set_pulse_us(uint16_t step_us, uint16_t index_us)
{
    step_us  = prv_clamp_min_u16(step_us,  SYNC_OUT_STEP_MIN_US);
    index_us = prv_clamp_min_u16(index_us, SYNC_OUT_INDEX_MIN_US);

    s_cfg.step_pulse_us  = step_us;
    s_cfg.index_pulse_us = index_us;

    /* Step-Default preloaden (ohne Start) */
    if ((s_cfg.pulse_tim != NULL) && (s_cfg.pulse_channel != 0u)) {
        __HAL_TIM_SET_COMPARE(s_cfg.pulse_tim, s_cfg.pulse_channel, (uint32_t)s_cfg.step_pulse_us);
        __HAL_TIM_SET_AUTORELOAD(s_cfg.pulse_tim, (uint32_t)(s_cfg.step_pulse_us + 1u));
    }
}









/* === Teil 2: Encoder-Config & Enable === */

void sync_out_config_encoder(uint32_t cpr, float gear_ratio, bool invert)
{
    /* Parameter übernehmen */
    s_cfg.cpr        = cpr;
    s_cfg.gear_ratio = gear_ratio;
    s_cfg.invert     = invert;

    /* Validierung */
    if ((cpr == 0u) || (gear_ratio <= 0.0f)) {
        s_tick_deg_x100 = 0; /* Skala invalid */
        return;
    }

    /* Skalenberechnung: tick -> deg×100 */
    {
        const double denom = (double)cpr * (double)gear_ratio;
        const double scale = 36000.0 / denom;  /* deg×100 pro Tick */

        /* Rundung ohne math.h */
        int32_t k = (int32_t)((scale >= 0.0) ? (scale + 0.5) : (scale - 0.5));

        /* Invertierung */
        if (invert) {
            k = -k;
        }

        /* Null vermeiden (sonst „Stillstand“ durch Rundung) */
        if (k == 0) {
            k = invert ? -1 : 1;
        }

        /* Sicherheits-Clamp: nicht mehr als 36000 (deg×100) pro Tick zulassen */
        {
            const int32_t limit = (int32_t)SYNC_OUT_FULL_TURN_X100; /* = 36000 */
            if (k >  limit) k =  limit;
            if (k < -limit) k = -limit;
        }

        s_tick_deg_x100 = k;
    }
}

void sync_out_enable(bool on)
{
    s_enabled = (on ? true : false);

    /* Optionales Preload (ohne Start) */
    if ((s_cfg.pulse_tim != NULL) && (s_cfg.pulse_channel != 0u)) {
        __HAL_TIM_SET_COMPARE(s_cfg.pulse_tim, s_cfg.pulse_channel, (uint32_t)s_cfg.step_pulse_us);
        __HAL_TIM_SET_AUTORELOAD(s_cfg.pulse_tim, (uint32_t)(s_cfg.step_pulse_us + 1u));
    }
}








/* === Teil 3: Reset-Angle & Encoder-Delta → Pulse (OPM, ohne ISR) === */

/* ---- minimale Helper nur für Teil 3 -------------------------------------- */
static inline void angle_wrap_0_36000(void)
{
    if (s_angle_acc_x100 >= SYNC_OUT_FULL_TURN_X100) {
        s_angle_acc_x100 -= SYNC_OUT_FULL_TURN_X100;
    } else if (s_angle_acc_x100 < 0) {
        s_angle_acc_x100 += SYNC_OUT_FULL_TURN_X100;
    }
}

static HAL_StatusTypeDef pulse_start_us(uint16_t pulse_us)
{
    if ((s_cfg.pulse_tim == NULL) || (s_cfg.pulse_channel == 0u)) {
        return HAL_ERROR;
    }

    /* 1) Läuft gerade ein One-Pulse? Dann nicht neu starten. */
    if ((s_cfg.pulse_tim->Instance->CR1 & TIM_CR1_CEN) != 0u) {
        return HAL_BUSY;  // Aufrufer erhöht s_suppressed++
    }

    /* 2) ARR/CCR für gewünschte Breite programmieren (1 MHz → 1 Tick = 1 µs) */
    //__HAL_TIM_SET_AUTORELOAD(s_cfg.pulse_tim, (uint32_t)(pulse_us + 1u));  // ARR > CCR
    //__HAL_TIM_SET_COMPARE  (s_cfg.pulse_tim, s_cfg.pulse_channel, (uint32_t)pulse_us);

    /* 3) Counter & Flags säubern, Preloads übernehmen */
    //__HAL_TIM_DISABLE(s_cfg.pulse_tim);                             // defensiv, CEN=0
   // __HAL_TIM_CLEAR_FLAG(s_cfg.pulse_tim, TIM_FLAG_UPDATE);         // evtl. altes UIF löschen
    //__HAL_TIM_SET_COUNTER(s_cfg.pulse_tim, 0u);                     // Start bei CNT=0
    //s_cfg.pulse_tim->Instance->EGR = TIM_EGR_UG;                    // Preload → aktiv

    /* 4) Sicherheitsgurt: MOE an (TIM15 ist „advanced“) */
    //__HAL_TIM_MOE_ENABLE(s_cfg.pulse_tim);

    /* 5) One-Pulse starten (OPM ist in Cube gesetzt) */
    return HAL_TIM_PWM_Start(s_cfg.pulse_tim, s_cfg.pulse_channel);
}




static void pulse_fire_step(void)
{
    if (pulse_start_us(s_cfg.step_pulse_us) == HAL_OK) {
        s_steps_emitted++;
    } else {
        s_suppressed++;
    }
}

static void pulse_fire_index(void)
{
    if (pulse_start_us(s_cfg.index_pulse_us) == HAL_OK) {
        s_index_emitted++;
    } else {
        s_suppressed++;
    }
}

/* ---- öffentliche Funktionen dieses Teils --------------------------------- */
void sync_out_reset_angle(void)
{
    s_angle_acc_x100 = 0;
}

void sync_out_on_encoder_delta(int16_t delta_ticks)
{
    if (!s_enabled || (s_tick_deg_x100 == 0) || (delta_ticks == 0)) {
        return;
    }

    uint16_t budget = SYNC_OUT_MAX_PULSES_PER_CALL;
    bool exhausted = false;

    /* Akkumulation in deg×100 */
    const int32_t delta_a = (int32_t)delta_ticks * (int32_t)s_tick_deg_x100;
    s_angle_acc_x100 += delta_a;

    /* Mehrfach-Wrap: Index in beiden Richtungen emittieren */
    while (s_angle_acc_x100 >= SYNC_OUT_FULL_TURN_X100) {
        if (budget == 0) { exhausted = true; s_suppressed++; break; }
        s_angle_acc_x100 -= SYNC_OUT_FULL_TURN_X100;
        pulse_fire_index();
        budget--;
    }
    while (!exhausted && (s_angle_acc_x100 < 0)) {
        if (budget == 0) { exhausted = true; s_suppressed++; break; }
        s_angle_acc_x100 += SYNC_OUT_FULL_TURN_X100;
        pulse_fire_index();
        budget--;
    }

    /* Step-Pulse je vollem Grad (±100) */
    while (!exhausted && (s_angle_acc_x100 >= SYNC_OUT_DEG_X100)) {
        if (budget == 0) { exhausted = true; s_suppressed++; break; }
        s_angle_acc_x100 -= SYNC_OUT_DEG_X100;
        pulse_fire_step();
        budget--;
    }
    while (!exhausted && (s_angle_acc_x100 < 0)) {
        if (budget == 0) { exhausted = true; s_suppressed++; break; }
        s_angle_acc_x100 += SYNC_OUT_DEG_X100;
        pulse_fire_step();
        budget--;
    }

    /* Nur normalisieren, wenn Budget nicht erschöpft.
       Sonst bleibt Rest für den nächsten Aufruf „offen“ (keine Pulse verlieren). */
    if (!exhausted) {
        angle_wrap_0_36000();
    }
}


/* === Teil 4: Index-EXTI, Process, Status-Get (final) === */

void sync_out_on_index_exti(void)
{
    /* Winkelreferenz auf 0° setzen */
    s_angle_acc_x100 = 0;
    angle_wrap_0_36000();

    /* Nur wenn aktiv und Kanal gültig → genau einen Index-Puls ausgeben */
    if (s_enabled && (s_cfg.pulse_tim != NULL) && (s_cfg.pulse_channel != 0u)) {
        pulse_fire_index();
    }
}

void sync_out_process(void)
{
    /* Leichte Pflege, nicht-blockierend */
    angle_wrap_0_36000();
}

void sync_out_status_get(sync_out_diag_t *out)
{
    if (!out) return;
    uint32_t prim = __get_PRIMASK();
    __disable_irq();
    out->steps_emitted = s_steps_emitted;
    out->index_emitted = s_index_emitted;
    out->suppressed    = s_suppressed;
    __set_PRIMASK(prim);
}