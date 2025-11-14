/**
 * @file    sensor_min.c
 * @brief   STM32G474 ToF-Minimalmodul – Teil 1+2 (State/Mask/Getter + ULD-Init/Fehler).
 *
 * Ableitungen:
 *  - vl53l5cx_api.h:
 *      * Default I²C-Adresse 0x52; Auflösungen 4x4/8x8; Modi CONTINUOUS/AUTONOMOUS.
 *      * Gültige FPS-Bereiche: 4x4 → 1..60 Hz, 8x8 → 1..15 Hz; ULD-API (init/start/stop/set/*).
 *  - platform.c:
 *      * I²C blocking über hi2c1 (Rd/Wr-Byte/-Multi); VL53L5CX_WaitMs→HAL_Delay.
 *      * Optionaler Sensor-Reset: VL53L5CX_Reset_Sensor(&platform).
 *  - .ioc:
 *      * I²C1 als Sensorbus; TIM2 IC an PA0; EXTI PC13. (Enable/Start erfolgt erst später.)
 */



#include "../../app/Inc/sensor_min.h"
#include <string.h>

#include "main.h"
#include "usbd_cdc_if.h"






#include <stdarg.h>
#include <stdio.h>
/* +++ DEBUG: Helfer +++*/
static inline void smi_dbg_raw(const char *s)
{
    extern USBD_HandleTypeDef hUsbDeviceFS;
    if (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED) {
        (void)CDC_Transmit_FS((uint8_t*)s, (uint16_t)strlen(s));
    }
}
static void smi_dbgf(const char *fmt, ...)
{
    char buf[160];
    va_list ap; va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n > 0) smi_dbg_raw(buf);
}






/* ======================== Interner Modulzustand ============================ */

typedef struct
{
    sensor_min_state_t state;
    sensor_min_error_t last_err;
    uint32_t           fields_mask;

    /* Platz für spätere ULD-Nutzung */
    VL53L5CX_Configuration cfg;

    /* Platz für spätere Flags/Puffer – derzeit ungenutzt */
    uint8_t reserved;
} sensor_min_module_t;

static sensor_min_module_t s_state;
static volatile uint32_t s_sync_epoch_us = 0;  /* absoluter Startzeitpunkt des aktuellen Pulses (µs) */



/* ToF-Start wird aus dem IRQ nur angefordert, im Main-Kontext ausgeführt */
static volatile uint8_t s_start_req = 0u;

/* ---- DEBUG FILTERS ---- */
#ifndef SENSOR_MIN_LOG_INDEX
#define SENSOR_MIN_LOG_INDEX          1   /* 1 = INDEX loggen */
#endif
#ifndef SENSOR_MIN_LOG_STEP
#define SENSOR_MIN_LOG_STEP           0   /* 0 = STEP standardmäßig aus */
#endif
#ifndef SENSOR_MIN_LOG_STEP_EVERY_DEG
#define SENSOR_MIN_LOG_STEP_EVERY_DEG 10  /* STEP nur alle 10° loggen; 0 => jedes STEP-Event */
#endif



/* Vollständige Feldmaske aller unterstützten Ausgaben */
#define SENSOR_MIN_FIELDS_ALL ( \
    SENSOR_MIN_F_DISTANCE_MM       | \
    SENSOR_MIN_F_TARGET_STATUS     | \
    SENSOR_MIN_F_RANGE_SIGMA_MM    | \
    SENSOR_MIN_F_SIGNAL_PER_SPAD   | \
    SENSOR_MIN_F_AMBIENT_PER_SPAD  | \
    SENSOR_MIN_F_NB_SPADS_ENABLED  | \
    SENSOR_MIN_F_REFLECTANCE)

/* =========================== Öffentliche API (Teil 1) ====================== */

/**
 * @brief  Grundinitialisierung des Moduls.
 *         - setzt internen Zustand/Masken/Fehler zurück
 *         - startet weder TIM2-IC noch EXTI
 */
void sensor_min_init(void)
{
    (void)memset(&s_state, 0, sizeof(s_state));

    s_state.state       = SENSOR_MIN_STATE_INIT;
    s_state.last_err    = SENSOR_MIN_ERR_NONE;
    s_state.fields_mask = SENSOR_MIN_FIELDS_DEFAULT;

    /* Teil 1: Adress-Initialisierung beibehalten (zusätzlich zur Setzung in sensor_min_tof_init) */
    s_state.cfg.platform.address = VL53L5CX_DEFAULT_I2C_ADDRESS;
}

/**
 * @brief  Setzt die Ausgabe-Feldmaske. Unbekannte Bits werden verworfen.
 *         Ergibt die bereinigte Maske 0, wird auf den Default zurückgesetzt.
 * @param  fields_mask  Bitmaske aus SENSOR_MIN_F_*.
 */
void sensor_min_set_output_mask(uint32_t fields_mask)
{
    uint32_t sanitized = (fields_mask & SENSOR_MIN_FIELDS_ALL);
    if (sanitized == 0u) {
        sanitized = SENSOR_MIN_FIELDS_DEFAULT;
    }
    s_state.fields_mask = sanitized;
}

/**
 * @brief  Liefert den aktuellen Modulzustand.
 * @return State.
 */
sensor_min_state_t sensor_min_state(void)
{
    return s_state.state;
}

/**
 * @brief  Liefert den zuletzt gesetzten Fehlercode.
 * @return Fehlercode.
 */
sensor_min_error_t sensor_min_last_error(void)
{
    return s_state.last_err;
}

/* =========================== Öffentliche API (Teil 2) ====================== */

/**
 * @brief  ULD/Sensor initialisieren und konfigurieren (ohne TIM/EXTI-Start).
 *         Sequenz: init → 8x8 → CONTINUOUS → 10 Hz → (optional IT) → start.
 * @return true bei Erfolg; false bei Fehler (State→ERROR, last_err gesetzt).
 */

bool sensor_min_tof_init(void)
{
    /* --- DEBUG: Einstieg und State prüfen --- */
    /*
    smi_dbgf("[tof] init: enter, state=%u\r\n", (unsigned)s_state.state);
    */

    /* Zustandsprüfung: mindestens INIT; RUN/ERROR sind hier unzulässig. */
    if (s_state.state == SENSOR_MIN_STATE_BOOT) {
        /*
        smi_dbgf("[tof] fail: bad state=BOOT\r\n");
        */
        sensor_min_error_set(SENSOR_MIN_ERR_CONFIG);
        return false;
    }
    if (s_state.state == SENSOR_MIN_STATE_ERROR) {
        /*
        smi_dbgf("[tof] fail: bad state=ERROR\r\n");
        */
        sensor_min_error_set(SENSOR_MIN_ERR_CONFIG);
        return false;
    }
    if (s_state.state == SENSOR_MIN_STATE_RUN) {
        /*
        smi_dbgf("[tof] fail: bad state=RUN\r\n");
        */
        sensor_min_error_set(SENSOR_MIN_ERR_CONFIG);
        return false;
    }
    /*/* Wenn bereits konfiguriert, als Erfolg betrachten. #1#
    if (s_state.state == SENSOR_MIN_STATE_CONFIG) {
        /*
        smi_dbgf("[tof] already configured → OK\r\n");
        #1#
        return true;
    }*/

    /* Bereits vorbereitet? (konfiguriert, aber evtl. noch nicht gestartet) */
    if (s_state.state == SENSOR_MIN_STATE_INIT || s_state.state == SENSOR_MIN_STATE_CONFIG) {
        /*smi_dbgf("[tof] already configured → OK\r\n");*/
        return true;
    }





    /* Adresse für die ULD setzen. */
    s_state.cfg.platform.address = VL53L5CX_DEFAULT_I2C_ADDRESS;
    /*
    smi_dbgf("[tof] set I2C addr=0x%02X\r\n", (unsigned)VL53L5CX_DEFAULT_I2C_ADDRESS);
    */

    /* >>> einmaliger Hard-Reset vor dem Probe/Init <<< */
    (void)VL53L5CX_Reset_Sensor(&s_state.cfg.platform);
    VL53L5CX_WaitMs(&s_state.cfg.platform, 50);
    /*
    smi_dbgf("[tof] reset + 50ms wait done\r\n");
    */

    /* Optional: Sensor lebt? */
    uint8_t alive = 0u;
    uint8_t rc = vl53l5cx_is_alive(&s_state.cfg, &alive);
    /*
    smi_dbgf("[tof] is_alive rc=%u alive=%u\r\n", (unsigned)rc, (unsigned)alive);
    */
    if (rc != 0u || alive == 0u) {
        /*
        smi_dbgf("[tof] fail: is_alive\r\n");
        */
        sensor_min_error_set(SENSOR_MIN_ERR_ULD);
        return false;
    }

    /* 1) Firmware laden / ULD-Init */
    rc = vl53l5cx_init(&s_state.cfg);
    /*
    smi_dbgf("[tof] init rc=%u\r\n", (unsigned)rc);
    */
    if (rc != 0u) {
        sensor_min_error_set(SENSOR_MIN_ERR_ULD);
        return false;
    }

    /* 2) Auflösung 8x8 */
    rc = vl53l5cx_set_resolution(&s_state.cfg, VL53L5CX_RESOLUTION_8X8);
    /*
    smi_dbgf("[tof] set_resolution 8x8 rc=%u\r\n", (unsigned)rc);
    */
    if (rc != 0u) {
        sensor_min_error_set(SENSOR_MIN_ERR_ULD);
        return false;
    }

    /* 3) Ranging-Mode CONTINUOUS */
    // rc = vl53l5cx_set_ranging_mode(&s_state.cfg, VL53L5CX_RANGING_MODE_CONTINUOUS);
    rc = vl53l5cx_set_ranging_mode(&s_state.cfg, VL53L5CX_RANGING_MODE_AUTONOMOUS);
    /*
    smi_dbgf("[tof] set_mode CONTINUOUS rc=%u\r\n", (unsigned)rc);
    */
    if (rc != 0u) {
        sensor_min_error_set(SENSOR_MIN_ERR_ULD);
        return false;
    }

    /* 4) Frequenz 10 Hz (gültig für 8x8: 1..15 Hz) */
    rc = vl53l5cx_set_ranging_frequency_hz(&s_state.cfg, (uint8_t)10);
    /*
    smi_dbgf("[tof] set_fps=10Hz rc=%u\r\n", (unsigned)rc);
    */
    if (rc != 0u) {
        sensor_min_error_set(SENSOR_MIN_ERR_ULD);
        return false;
    }

    /* 5) Optional: Integrationszeit (in CONTINUOUS ohne Wirkung, toleriert). */
    (void)vl53l5cx_set_integration_time_ms(&s_state.cfg, (uint32_t)20);
    /*
    smi_dbgf("[tof] set_integration 20ms (optional)\r\n");
    */

    /* 6) Start */
    /*rc = vl53l5cx_start_ranging(&s_state.cfg);
    /*
    smi_dbgf("[tof] start_ranging rc=%u\r\n", (unsigned)rc);
    #1#
    if (rc != 0u) {
        sensor_min_error_set(SENSOR_MIN_ERR_ULD);
        return false;
    }*/

    /*/* Noch kein TIM/EXTI-Enable – das passiert später.
       State → CONFIG (Sensor streamt; Framework noch nicht in RUN). #1#
    s_state.state    = SENSOR_MIN_STATE_CONFIG;
    s_state.last_err = SENSOR_MIN_ERR_NONE;*/

    /* Gating: noch NICHT starten. Wir bleiben in INIT und starten erst auf INDEX-Puls. */
    s_state.state    = SENSOR_MIN_STATE_INIT;
    s_state.last_err = SENSOR_MIN_ERR_NONE;


    /*
    uint8_t res = 0u;
    (void)vl53l5cx_get_resolution(&s_state.cfg, &res);

    smi_dbgf("[tof] ready: state=CONFIG, res=%u, fps=10\r\n", (unsigned)res);
    */
    return true;
}



/*bool sensor_min_tof_init(void)
{
    /* Zustandsprüfung: mindestens INIT; RUN/ERROR sind hier unzulässig. #1#
    if (s_state.state == SENSOR_MIN_STATE_BOOT) {
        sensor_min_error_set(SENSOR_MIN_ERR_CONFIG);
        return false;
    }
    if (s_state.state == SENSOR_MIN_STATE_ERROR) {
        sensor_min_error_set(SENSOR_MIN_ERR_CONFIG);
        return false;
    }
    if (s_state.state == SENSOR_MIN_STATE_RUN) {
        sensor_min_error_set(SENSOR_MIN_ERR_CONFIG);
        return false;
    }
    /* Wenn bereits konfiguriert, als Erfolg betrachten. #1#
    if (s_state.state == SENSOR_MIN_STATE_CONFIG) {
        return true;
    }

    /* Adresse für die ULD setzen. #1#
    s_state.cfg.platform.address = VL53L5CX_DEFAULT_I2C_ADDRESS;


    /* >>> einmaliger Hard-Reset vor dem Probe/Init <<< #1#
    (void)VL53L5CX_Reset_Sensor(&s_state.cfg.platform);

    /* Optional: kleine Stabilisierungspause (nicht zwingend) #1#
    VL53L5CX_WaitMs(&s_state.cfg.platform, 50);


    /* Optional: Sensor lebt? #1#
    uint8_t alive = 0u;
    if (vl53l5cx_is_alive(&s_state.cfg, &alive) != 0u || alive == 0u) {
        sensor_min_error_set(SENSOR_MIN_ERR_ULD);
        return false;
    }

    /* 1) Firmware laden / ULD-Init #1#
    if (vl53l5cx_init(&s_state.cfg) != 0u) {
        sensor_min_error_set(SENSOR_MIN_ERR_ULD);
        return false;
    }

    /* 2) Auflösung 8x8 #1#
    if (vl53l5cx_set_resolution(&s_state.cfg, VL53L5CX_RESOLUTION_8X8) != 0u) {
        sensor_min_error_set(SENSOR_MIN_ERR_ULD);
        return false;
    }

    /* 3) Ranging-Mode CONTINUOUS #1#
    if (vl53l5cx_set_ranging_mode(&s_state.cfg, VL53L5CX_RANGING_MODE_CONTINUOUS) != 0u) {
        sensor_min_error_set(SENSOR_MIN_ERR_ULD);
        return false;
    }

    /* 4) Frequenz 10 Hz (gültig für 8x8: 1..15 Hz) #1#
    if (vl53l5cx_set_ranging_frequency_hz(&s_state.cfg, (uint8_t)10) != 0u) {
        sensor_min_error_set(SENSOR_MIN_ERR_ULD);
        return false;
    }

    /* 5) Optional: Integrationszeit (in CONTINUOUS ohne Wirkung, toleriert). #1#
    (void)vl53l5cx_set_integration_time_ms(&s_state.cfg, (uint32_t)20);

    /* 6) Start #1#
    if (vl53l5cx_start_ranging(&s_state.cfg) != 0u) {
        sensor_min_error_set(SENSOR_MIN_ERR_ULD);
        return false;
    }

    /* Noch kein TIM/EXTI-Enable – das passiert später.
       State → CONFIG (Sensor streamt; Framework noch nicht in RUN). #1#
    s_state.state = SENSOR_MIN_STATE_CONFIG;
    s_state.last_err = SENSOR_MIN_ERR_NONE;
    return true;
}*/

/**
 * @brief  Fehlercode setzen; bei != NONE wechselt der State nach ERROR.
 */
void sensor_min_error_set(sensor_min_error_t err)
{
    s_state.last_err = err;
    if (err != SENSOR_MIN_ERR_NONE) {
        s_state.state = SENSOR_MIN_STATE_ERROR;
    }
}

/**
 * @brief  Lokaler Wiederanlauf im Fehlerfall (best-effort).
 *         Stop-Ranging, Sensor-Reset; State → INIT, Fehler löschen.
 * @return true nach lokalem Reset der Zustände.
 */
bool sensor_min_try_recover(void)
{
    if (s_state.last_err == SENSOR_MIN_ERR_NONE) {
        /*
        smi_dbg_raw("[REC] noop (no error)\r\n");
        */
        return true;
    }

    /*
    smi_dbgf("[REC] enter: last_err=%d state=%d\r\n", (int)s_state.last_err, (int)s_state.state);
    */

    /* best-effort Stop */
    int32_t stop_ret = (int32_t)vl53l5cx_stop_ranging(&s_state.cfg);
    /*
    smi_dbgf("[REC] vl53l5cx_stop_ranging ret=%ld\r\n", (long)stop_ret);
    */

    /* Hardware-Reset über Platform */
    uint8_t rst_ret = VL53L5CX_Reset_Sensor(&s_state.cfg.platform);
    /*
    smi_dbgf("[REC] VL53L5CX_Reset_Sensor ret=%u\r\n", (unsigned)rst_ret);
    */

    /* Verifizieren, dass der Sensor wieder ansprechbar ist */
    uint8_t  alive     = 0u;
    int32_t  alive_ret = (int32_t)vl53l5cx_is_alive(&s_state.cfg, &alive);
    /*
    smi_dbgf("[REC] vl53l5cx_is_alive ret=%ld alive=%u\r\n", (long)alive_ret, (unsigned)alive);
    */

    if ((stop_ret == 0) && (rst_ret == 0u) && (alive_ret == 0) && (alive == 1u)) {
        s_state.last_err = SENSOR_MIN_ERR_NONE;
        s_state.state    = SENSOR_MIN_STATE_INIT;
        /*
        smi_dbgf("[REC] success: last_err=%d state=%d\r\n", (int)s_state.last_err, (int)s_state.state);
        */
        return true;
    } else {
        /* Fehler bleibt bestehen; State bleibt/geht auf ERROR */
        if (s_state.state != SENSOR_MIN_STATE_ERROR) {
            s_state.state = SENSOR_MIN_STATE_ERROR;
        }
        if (s_state.last_err == SENSOR_MIN_ERR_NONE) {
            s_state.last_err = SENSOR_MIN_ERR_ULD;
        }
        /*smi_dbgf("[REC] fail: stop=%ld reset=%u alive_ret=%ld alive=%u -> stay ERROR (err=%d,state=%d)\r\n",
                 (long)stop_ret, (unsigned)rst_ret, (long)alive_ret, (unsigned)alive,
                 (int)s_state.last_err, (int)s_state.state);*/
        return false;
    }
}


/*/**
 * @brief  Lokaler Wiederanlauf im Fehlerfall (best-effort).
 *         Stop-Ranging, Sensor-Reset; State → INIT, Fehler löschen.
 * @return true nach lokalem Reset der Zustände.
 #1#
bool sensor_min_try_recover(void)
{
    if (s_state.last_err != SENSOR_MIN_ERR_NONE) {
        (void)vl53l5cx_stop_ranging(&s_state.cfg);                /* best-effort #1#
        (void)VL53L5CX_Reset_Sensor(&s_state.cfg.platform);       /* best-effort #1#
        s_state.last_err = SENSOR_MIN_ERR_NONE;
        s_state.state    = SENSOR_MIN_STATE_INIT;
    }
    return true;
}*/








/* ====================== Teil 3: IRQ-Brücken & SYNC-Timeline ================= */

/* --- neue Modulvariablen (interrupt-sicher, ohne DMA) ---------------------- */
static volatile uint32_t s_sync_t_rise_us = 0u;     /* letzte Rising-Zeit */
static volatile int16_t s_angle_deg_x100 = 0u;      /* aktueller Winkel in x100 */

static volatile uint16_t s_sync_w = 0u;             /* Write-Index (ISR)  */
static volatile uint16_t s_sync_r = 0u;             /* Read-Index (Main)  */
static sensor_min_sync_t s_sync_ring[SENSOR_MIN_SYNC_RING_CAP];



static const uint16_t k_step_deg_x100 = 100;         /* 1° = 100 */

/* --- Hilfsfunktionen ------------------------------------------------------- */
static inline void angle_wrap(void) {
    if (s_angle_deg_x100 >= 36000u) {
        s_angle_deg_x100 = (uint16_t)(s_angle_deg_x100 - 36000u);
    }
}

static inline void sync_ring_push(const sensor_min_sync_t *e)
{
    uint16_t w = s_sync_w;
    uint16_t next = (uint16_t)((w + 1u) % SENSOR_MIN_SYNC_RING_CAP);

    /* Überlauf: ältesten Eintrag verwerfen (advance read) */
    if (next == s_sync_r) {
        s_sync_r = (uint16_t)((s_sync_r + 1u) % SENSOR_MIN_SYNC_RING_CAP);
    }

    s_sync_ring[w] = *e;
    s_sync_w = next; /* atomar genug auf 16-bit, volatile */
}

/* --- IRQ-Brücken ----------------------------------------------------------- */
void sensor_min_on_sync_rise(uint32_t t_rise_us)
{

    /* absolute Epoche in µs merken (1 ms Auflösung reicht) */
    s_sync_epoch_us = HAL_GetTick() * 1000u;

    s_sync_t_rise_us = t_rise_us;
}

void sensor_min_on_sync_fall(uint32_t t_fall_us)
{
    /* wrap-safe Differenz in µs */
    /*
    uint32_t dt = (uint32_t)(t_fall_us - s_sync_t_rise_us);
    */



    uint32_t dt = (uint32_t)(t_fall_us);

    if (dt >= (uint32_t)SENSOR_MIN_SYNC_LONG_US) {
        /* INDEX → 0° */
        s_angle_deg_x100 = 0;
        /* ToF erst ab erstem Index starten: Start im Main-Kontext anfordern */
        if (s_state.state == SENSOR_MIN_STATE_INIT) {
            s_start_req = 1u;
        }

        sensor_min_sync_t e;
        uint32_t t_abs_us = s_sync_epoch_us + dt;   /* Fall-Zeitpunkt absolut */
        e.t_sync_us        = t_abs_us;
        e.angle_deg_x100   = s_angle_deg_x100;
        e.kind             = SENSOR_MIN_SYNC_KIND_INDEX;
#if SENSOR_MIN_LOG_INDEX
       // smi_dbgf("[SYNC] INDEX dt=%luus angle=%d\r\n",(unsigned long)dt, (int)s_angle_deg_x100);
#endif
        sync_ring_push(&e);
    } else if (dt >= (uint32_t)SENSOR_MIN_SYNC_SHORT_US) {
        /* STEP → +1° */
        s_angle_deg_x100 = (int16_t)(s_angle_deg_x100 + k_step_deg_x100);
        angle_wrap();
        sensor_min_sync_t e;
        uint32_t t_abs_us = s_sync_epoch_us + dt;   /* Fall-Zeitpunkt absolut */
        e.t_sync_us        = t_abs_us;
        e.angle_deg_x100   = s_angle_deg_x100;
        e.kind             = SENSOR_MIN_SYNC_KIND_STEP;
        sync_ring_push(&e);
    } else {
        /* Rauschen/Glitch: ignorieren */
    }
}





















/* === ToF-INT Zeitstempel-Ring (lock-frei) ================================== */
#define SENSOR_MIN_TOF_INT_RING_CAP 8u
static volatile uint16_t s_tof_q_w = 0u;
static volatile uint16_t s_tof_q_r = 0u;
static uint32_t          s_tof_q[SENSOR_MIN_TOF_INT_RING_CAP];

/* === Helfer: Ring-Push/Pop ================================================== */
static inline void tofq_push(uint32_t ts_us)
{
    uint16_t w    = s_tof_q_w;
    uint16_t next = (uint16_t)((w + 1u) % SENSOR_MIN_TOF_INT_RING_CAP);
    /* Überlauf: ältestes Element verwerfen */
    if (next == s_tof_q_r) {
        s_tof_q_r = (uint16_t)((s_tof_q_r + 1u) % SENSOR_MIN_TOF_INT_RING_CAP);
    }
    s_tof_q[w] = ts_us;
    s_tof_q_w  = next; /* Write zuletzt (volatile) */
}




static inline bool tofq_pop(uint32_t *out_ts_us)
{
    uint16_t r = s_tof_q_r;
    uint16_t w = s_tof_q_w;  /* für Debug kopieren */

    if (r == w) {
        // smi_dbg_raw("[TOFQ] empty\r\n");
        return false; /* leer */
    }

    uint32_t ts = s_tof_q[r];
    *out_ts_us  = ts;
    s_tof_q_r   = (uint16_t)((r + 1u) % SENSOR_MIN_TOF_INT_RING_CAP);

    /*smi_dbgf("[TOFQ] pop: ts=%lu r=%u->%u w=%u\r\n",
             (unsigned long)ts,
             (unsigned)r,
             (unsigned)s_tof_q_r,
             (unsigned)w);*/

    return true;
}
/*static inline bool tofq_pop(uint32_t *out_ts_us)
{
    uint16_t r = s_tof_q_r;
    if (r == s_tof_q_w) {
        return false; /* leer #1#
    }
    *out_ts_us = s_tof_q[r];
    s_tof_q_r  = (uint16_t)((r + 1u) % SENSOR_MIN_TOF_INT_RING_CAP);
    return true;
}*/




/* === ERSETZEN: sensor_min_on_tof_int() ===================================== */
void sensor_min_on_tof_int(uint32_t t_int_us)
{
    /* Statt 1-Bit-Flag: Zeitstempel lossless in Ring einreihen */
    tofq_push(t_int_us);
}


























/* ====================== Teil 4: Processing & Frame-Ring ==================== */

/* --- neue Modulvariablen --------------------------------------------------- */
/* Frame-Ringpuffer (Produzent: process, Konsument: pop_packet) */
static volatile uint16_t s_frame_w = 0u;  /* write index */
static volatile uint16_t s_frame_r = 0u;  /* read  index */
static sensor_min_frame_t s_frame_ring[SENSOR_MIN_FRAME_RING_CAP];

/* ULD-Ergebniscontainer (blocking Fetch, ohne DMA) */
static VL53L5CX_ResultsData s_results;

/* --- Hilfsfunktionen ------------------------------------------------------- */
static uint16_t sync_find_angle_for(uint32_t t_int_us)
{
    /* Suche letzten SYNC <= t_int_us; konsumiere Timeline bis dahin. */
    const uint16_t cap = (uint16_t)SENSOR_MIN_SYNC_RING_CAP;
    uint16_t r = s_sync_r;
    const uint16_t w_end = s_sync_w;

    int found = 0;
    uint16_t found_idx = r;

    while (r != w_end) {
        const sensor_min_sync_t *e = &s_sync_ring[r];
        if (e->t_sync_us <= t_int_us) {
            found = 1;
            found_idx = r;
            r = (uint16_t)((r + 1u) % cap);
        } else {
            /* künftige Einträge -> abbrechen */
            break;
        }
    }

    if (found) {
        /* Konsum bis inkl. gefundenem Eintrag */
        s_sync_r = (uint16_t)((found_idx + 1u) % cap);
        return (uint16_t)(s_sync_ring[found_idx].angle_deg_x100);
    }

    /* Kein passender SYNC → aktuellen Winkel zurückgeben (keine Konsumtion) */
    return (uint16_t)s_angle_deg_x100;
}

static void frame_ring_push(const sensor_min_frame_t *f)
{
    const uint16_t cap = (uint16_t)SENSOR_MIN_FRAME_RING_CAP;
    uint16_t w = s_frame_w;
    uint16_t next = (uint16_t)((w + 1u) % cap);

    if (next == s_frame_r) {
        /* Überlauf: ältestes Paket verwerfen */
        s_frame_r = (uint16_t)((s_frame_r + 1u) % cap);
    }

    s_frame_ring[w] = *f;
    /* Write zuletzt (volatile) */
    s_frame_w = next;
}

static void copy_selected_fields(sensor_min_frame_t *dst,
                                 const VL53L5CX_ResultsData *src,
                                 uint16_t count,
                                 uint32_t mask)
{
    /* Zähler begrenzen */
    if (count > SENSOR_MIN_MAX_ZONES) {
        count = SENSOR_MIN_MAX_ZONES;
    }

    /* Distance (mandatory in default mask) */
    if ((mask & SENSOR_MIN_F_DISTANCE_MM) != 0u) {
        for (uint16_t i = 0; i < count; ++i) {
            dst->distance_mm[i] = src->distance_mm[i];
        }
    }

    if ((mask & SENSOR_MIN_F_TARGET_STATUS) != 0u) {
        for (uint16_t i = 0; i < count; ++i) {
            dst->target_status[i] = src->target_status[i];
        }
    }

    if ((mask & SENSOR_MIN_F_RANGE_SIGMA_MM) != 0u) {
        for (uint16_t i = 0; i < count; ++i) {
            dst->range_sigma_mm[i] = src->range_sigma_mm[i];
        }
    }

    if ((mask & SENSOR_MIN_F_SIGNAL_PER_SPAD) != 0u) {
        for (uint16_t i = 0; i < count; ++i) {
            dst->signal_per_spad[i] = src->signal_per_spad[i];
        }
    }

    if ((mask & SENSOR_MIN_F_AMBIENT_PER_SPAD) != 0u) {
        for (uint16_t i = 0; i < count; ++i) {
            dst->ambient_per_spad[i] = src->ambient_per_spad[i];
        }
    }

    if ((mask & SENSOR_MIN_F_NB_SPADS_ENABLED) != 0u) {
        for (uint16_t i = 0; i < count; ++i) {
            dst->nb_spads_enabled[i] = src->nb_spads_enabled[i];
        }
    }

    if ((mask & SENSOR_MIN_F_REFLECTANCE) != 0u) {
        for (uint16_t i = 0; i < count; ++i) {
            dst->reflectance[i] = src->reflectance[i];
        }
    }
}

/* --- Öffentliche API: Processing & Pop ------------------------------------ */
void sensor_min_process(void)
{
    /* Nur arbeiten, wenn nicht im ERROR-State */
    if (s_state.state == SENSOR_MIN_STATE_ERROR) {
        return;
    }


    /* Deferred-Start: Wenn noch in INIT und Start angefordert, jetzt starten */
    if (s_state.state == SENSOR_MIN_STATE_INIT) {
        if (s_start_req != 0u) {
            uint8_t rc = vl53l5cx_start_ranging(&s_state.cfg);
            if (rc == 0u) {
                s_state.state    = SENSOR_MIN_STATE_CONFIG;
                s_state.last_err = SENSOR_MIN_ERR_NONE;
            } else {
                sensor_min_error_set(SENSOR_MIN_ERR_ULD);
            }
            s_start_req = 0u;
        }
        /* In INIT noch keine Frames verarbeiten */
        return;
    }


    /* Erwartet: CONFIG (ULD läuft), RUN wäre ebenfalls ok */
    if (s_state.state != SENSOR_MIN_STATE_CONFIG && s_state.state != SENSOR_MIN_STATE_RUN) {
        return;
    }




    uint32_t t_int;
    /* genau EIN INT-Ereignis aus der Queue verarbeiten */
    if (!tofq_pop(&t_int)) {
        return;
    }


    /*smi_dbgf("[PROC] got INT @%lu us\r\n", (unsigned long)t_int);*/


    uint8_t ready=0;
    if (vl53l5cx_check_data_ready(&s_state.cfg, &ready)!=0 || ready==0) return;
    /* Blocking Fetch (ohne DMA) */
    if (vl53l5cx_get_ranging_data(&s_state.cfg, &s_results) != 0u) {
        smi_dbg_raw("[PROC] get_ranging_data FAILED\r\n");

        sensor_min_error_set(SENSOR_MIN_ERR_ULD);
        return;
    }
    /*smi_dbg_raw("[PROC] data fetched\r\n");*/

    /* Auflösung ermitteln */
    uint8_t res = 64u;
    vl53l5cx_get_resolution(&s_state.cfg, &res);
    uint8_t side = (res == 16u) ? 4u : 8u;
    uint8_t res_w = side;
    uint8_t res_h = side;
    uint16_t count = (uint16_t)((uint16_t)res_w * (uint16_t)res_h);
    if (count > SENSOR_MIN_MAX_ZONES) {
        count = SENSOR_MIN_MAX_ZONES;
    }

    /* Winkel aus Timeline bestimmen (nächstliegender SYNC <= t_int) */
    uint16_t angle_x100_u16 = sync_find_angle_for(t_int);

    /*smi_dbgf("[PROC] angle=%u\r\n", (unsigned)angle_x100_u16);*/

    /* Frame füllen */

    sensor_min_frame_t f;
    memset(&f, 0, sizeof(f));  // bevor Header + copy_selected_fields()
    f.t_int_us        = t_int;
    f.angle_deg_x100  = angle_x100_u16;
    f.res_w           = res_w;
    f.res_h           = res_h;
    f.fields_mask     = s_state.fields_mask;

    copy_selected_fields(&f, &s_results, count, s_state.fields_mask);

    /* In Frame-Ring ablegen */
    frame_ring_push(&f);
    /*smi_dbg_raw("[PROC] frame pushed\r\n");*/

}

bool sensor_min_pop_packet(sensor_min_frame_t *out)
{
    /* leer? */
    if (s_frame_r == s_frame_w) {
        return false;
    }
    const uint16_t r = s_frame_r;
    *out = s_frame_ring[r];
    s_frame_r = (uint16_t)((r + 1u) % (uint16_t)SENSOR_MIN_FRAME_RING_CAP);
    return true;
}






/* TIM2 wird im .ioc als 1 µs-Zeitbasis genutzt */
extern TIM_HandleTypeDef htim2;

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    if (htim == NULL) {
        return;
    }
    /* Nur TIM2 behandeln */
    if (htim->Instance != TIM2) {
        return;
    }

    /* CH1 (Rising, Direct TI1) → CCR1 */
    if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1) {
        // smi_dbg_raw("HAL_TIM_ACTIVE_CHANNEL_1\n\r");

        uint32_t t_rise = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);

        /*
        if (t_rise > 2000u || t_rise == 0u) {
            return;
        }
        */


        smi_dbgf("[C1] %lu\n\n\r", (unsigned long)t_rise);
        sensor_min_on_sync_rise(t_rise);
        return;
    }

    /* CH2 (Falling, Indirect TI1) → CCR2 */
    if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_2) {
        // smi_dbg_raw("HAL_TIM_ACTIVE_CHANNEL_2\n\r");
        uint32_t width_us  = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_2);


        /*
        if (width_us > 2000u || width_us == 0u) {
            return;
        }
        */


        smi_dbgf("[C2] %lu\n\r", (unsigned long)width_us);
        sensor_min_on_sync_fall(width_us );

        return;
    }

    /* andere Channels werden nicht genutzt */
}

/*void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    /* ToF-INT liegt auf PC13 laut .ioc #1#
    if (GPIO_Pin == S1_INT_Pin) {
        /* TIM2 zählt in 1 µs; Zeitstempel aus Counter lesen #1#
        //uint32_t t_int_us = __HAL_TIM_GET_COUNTER(&htim2);
        /*smi_dbg_raw("HAL_GPIO_EXTI_Callback\n\r");#1#
        uint32_t t_int_us = HAL_GetTick() * 1000u;
        sensor_min_on_tof_int(t_int_us);
        // sensor_min_on_tof_int(t_int_us);
    }
}*/