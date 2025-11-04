#ifndef SYNC_OUT_H
#define SYNC_OUT_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "stm32g4xx_hal.h"

    /* Winkelskala */
#define SYNC_OUT_DEG_X100          100
#define SYNC_OUT_FULL_TURN_X100    36000

    /* Puls-Grenzen (Sensor-kompatibel) */
#define SYNC_OUT_STEP_MIN_US       20
#define SYNC_OUT_INDEX_MIN_US      100

    /* Default-Pulslängen */
#define SYNC_OUT_STEP_DEFAULT_US   30
#define SYNC_OUT_INDEX_DEFAULT_US  200

/* Konfiguration (öffentlich) */
typedef struct {
    TIM_HandleTypeDef *pulse_tim;   /* TIM15 Handle (OPM/PWM CH1) */
    uint32_t           pulse_channel; /* i.d.R. TIM_CHANNEL_1 */

    /* Encoder-Parametrisierung (runtime) */
    uint32_t cpr;          /* Counts per revolution des Scanner-Encoders */
    float    gear_ratio;   /* Übersetzung Scanner-Mechanik */
    bool     invert;       /* Drehsinn invertieren? */

    /* Pulsbreiten (µs) – Bounds: Step ≥20, Index ≥100 */
    uint16_t step_pulse_us;   /* default 30 */
    uint16_t index_pulse_us;  /* default 200 */

    /* optional: Fallback/Diagnose-GPIO */
    GPIO_TypeDef *sync_port;  /* kann NULL bleiben */
    uint16_t      sync_pin;   /* kann 0 bleiben */
} sync_out_cfg_t;

    /* Diagnose (öffentlich, optional) */
typedef struct {
    uint32_t steps_emitted;   /* erzeugte Step-Pulse */
    uint32_t index_emitted;   /* erzeugte Index-Pulse */
    uint32_t suppressed;      /* verworfene Pulse (z.B. Timer busy) */
} sync_out_diag_t;



/** Initialisiert das Modul, übernimmt TIM/Channel & Defaults, setzt internen State zurück. */
void sync_out_init(const sync_out_cfg_t *cfg);

/** Setzt Pulsbreiten (µs). Anforderungen: step_us >= SYNC_OUT_STEP_MIN_US, index_us >= SYNC_OUT_INDEX_MIN_US. */
void sync_out_set_pulse_us(uint16_t step_us, uint16_t index_us);

/** Parametriert Encoder: CPR, Übersetzung und Drehsinn; bereitet tick->deg×100-Skala vor. */
void sync_out_config_encoder(uint32_t cpr, float gear_ratio, bool invert);

/** Modul scharf/unscharf schalten. */
void sync_out_enable(bool on);

/** Winkelakkumulator auf 0° (deg×100 = 0) setzen. */
void sync_out_reset_angle(void);

/** Haupt-Eingang je Zyklus: Δ-Ticks des Scanner-Encoders. Erzeugt Step-/Index-Pulse gemäß Skala. */
void sync_out_on_encoder_delta(int16_t delta_ticks);

/** (optional) Physischer Index (EXTI) → auf 0° setzen und Index-Puls ausgeben. */
void sync_out_on_index_exti(void);

/** (optional) Zyklische Pflege (Diagnose/Drops), falls genutzt. */
void sync_out_process(void);

/** (optional) Liest Diagnosedaten (Zähler etc.) aus. */
void sync_out_status_get(sync_out_diag_t *out);



#ifdef __cplusplus
}
#endif

#endif /* SYNC_OUT_H */