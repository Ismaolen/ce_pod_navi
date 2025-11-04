
#include <stdlib.h>
#include <stdio.h>
#include <math.h>
#include <string.h>
#include "ce_pod.h"

#include <tim.h>

#include "crc.h"
#include "usbd_cdc_if.h"
#include "sync_out.h"

// ODOM-Statusbits
#define ODOM_FLAG_SAFE_MODE  0x01  // Bit0: safe_mode aktiv (Motoren gesperrt)
#define ODOM_FLAG_ARMED      0x02  // Bit1: Regler aktiv (alle Motoren "armed")

// ====== Klein, klar: Binär-Frame (binary frame) ======
#pragma pack(push, 1)
typedef struct {
    uint16_t header;   // 0xAA55
    uint16_t seq;      // laufende Nummer
    uint16_t dt_ms;    // Δt seit letztem Frame [ms]
    int16_t  d1;       // ΔEncoder Rad1 [Ticks]
    int16_t  d2;       // ΔEncoder Rad2 [Ticks]
    int16_t  d3;       // ΔEncoder Rad3 [Ticks]
    uint8_t  flags;    // Statusbits (optional)
    uint16_t crc16;    // CRC-CCITT (0x1021, init 0xFFFF)
} OdomFrame;
#pragma pack(pop)

// ====== Kleiner Ringpuffer (ring buffer) für TX ======
#define TX_RING_CAP 32
typedef struct {
    OdomFrame buf[TX_RING_CAP];
    volatile uint8_t head; // write idx
    volatile uint8_t tail; // read idx
} TxRing;

static TxRing g_tx = {0};
static uint16_t g_seq = 0;



static inline uint16_t crc16_hw_ccitt(const void *buf, uint32_t len_bytes)
{
    uint32_t crc = HAL_CRC_Calculate(&hcrc, (uint32_t*)buf, len_bytes);
    return (uint16_t)crc;
}




/*

// CRC-CCITT (Kermit/0x1021, init 0xFFFF) [de: Prüfsumme]
static uint16_t crc16_ccitt(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < len; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t b = 0; b < 8; ++b) {
            if (crc & 0x8000) crc = (crc << 1) ^ 0x1021;
            else              crc = (crc << 1);
        }
    }
    return crc;
}
*/
// in main-loop zyklisch aufrufen [de: Hintergrund-TX bedienen]
void usb_tx_service(void)
{
    if (g_tx.tail == g_tx.head) return; // leer
    uint8_t next_tail = (uint8_t)((g_tx.tail + 1) % TX_RING_CAP);
    // Versuche, EIN Frame zu senden (non-blocking)
    if (CDC_Transmit_FS((uint8_t*)&g_tx.buf[g_tx.tail], sizeof(OdomFrame)) == USBD_OK) {
        g_tx.tail = next_tail;
    }
}

// Frame in Ringpuffer schieben
/*
static inline void tx_enqueue(const OdomFrame *f)
{
    uint8_t next_head = (uint8_t)((g_tx.head + 1) % TX_RING_CAP);
    if (next_head == g_tx.tail) {
        // Puffer voll → ältestes verwerfen (oder: return)
        g_tx.tail = (uint8_t)((g_tx.tail + 1) % TX_RING_CAP);
    }
    g_tx.buf[g_tx.head] = *f;
    g_tx.head = next_head;
}
*/
static inline void tx_enqueue_build(uint16_t dt_ms, int16_t d1, int16_t d2, int16_t d3, uint8_t flags) {
    uint8_t next_head = (uint8_t)((g_tx.head + 1) % TX_RING_CAP);
    if (next_head == g_tx.tail) { // voll → ältestes verwerfen
        g_tx.tail = (uint8_t)((g_tx.tail + 1) % TX_RING_CAP);
    }
    OdomFrame *f = &g_tx.buf[g_tx.head];
    f->header = 0xAA55;
    f->seq    = g_seq++;
    f->dt_ms  = dt_ms;
    f->d1     = d1; f->d2 = d2; f->d3 = d3;
    f->flags  = flags;
    f->crc16  = 0;
    f->crc16  = crc16_hw_ccitt((const uint8_t*)f, (uint16_t)(sizeof(OdomFrame)-2));
    g_tx.head = next_head;
}

// ====== Encoder-Abfrage (de: deine vorhandene Funktion verwenden) ======
// extern uint16_t get_encoder(MotorDef *m);

// ====== Minimal-Odometrie: nur ΔTicks + Δt senden ======
typedef struct {
    uint32_t last_tick_ms;
    uint16_t last_enc1, last_enc2, last_enc3;
    uint8_t  primed;
} OdoLite;

static OdoLite odolite = {0};




void odometry_step_packed(PodDef *pdef, int ticks)
{
    // 1) Zeitdifferenz [ms]
    uint32_t now = HAL_GetTick();
    uint16_t dt_ms = (uint16_t)(now - odolite.last_tick_ms);
    odolite.last_tick_ms = now;
    if (dt_ms == 0) return; // nothing to do

    // 2) Encoderstände
    uint16_t cur1 = get_encoder(pdef->m1);
    uint16_t cur2 = get_encoder(pdef->m2);
    uint16_t cur3 = get_encoder(pdef->m3);

    if (!odolite.primed) {
        odolite.last_enc1 = cur1;
        odolite.last_enc2 = cur2;
        odolite.last_enc3 = cur3;
        odolite.primed = 1;
        return; // erst ab nächstem Tick deltas
    }

    // 3) ΔTicks (Überlauf korrekt durch 16-bit Subtraktion → int16)
    int16_t d1 = (int16_t)(cur1 - odolite.last_enc1);
    int16_t d2 = (int16_t)(cur2 - odolite.last_enc2);
    int16_t d3 = (int16_t)(cur3 - odolite.last_enc3);

	// NEW: SYNC_OUT anstoßen (Scanner = Motor 3 / TIM4)
	// Nur melden, wenn tatsächlich Ticks angefallen sind
	if (d3 != 0) {
	// sync_out_on_encoder_delta(d3);



		/*
		// Beispiel: 30 µs Schrittpuls auf TIM15_CH1
		__HAL_TIM_DISABLE(&htim15);                       // 1) sicher anhalten
		__HAL_TIM_SET_COUNTER(&htim15, 0);                // 2) sauber bei 0
		__HAL_TIM_SET_AUTORELOAD(&htim15, 30 + 1);        // 3) ARR = Breite+1 (1 µs Takt)
		__HAL_TIM_SET_COMPARE(&htim15, TIM_CHANNEL_1, 30);// 4) CCR1 = Breite
		// __HAL_TIM_GENERATE_EVENT(&htim15, TIM_EVENTSOURCE_UPDATE); // 5) Preload -> Shadow laden (WICHTIG!)
		__HAL_TIM_MOE_ENABLE(&htim15);                    // 6) Advanced-Timer-Ausgang scharf
		HAL_TIM_PWM_Start(&htim15, TIM_CHANNEL_1);        // Start: OPM feuert genau 1 Puls
		*/




		/*
		// === 30 µs Puls auf TIM15_CH1 (1 MHz Grundtakt) ===
		TIM15->CR1 &= ~TIM_CR1_CEN;   // Timer sicher anhalten
		TIM15->CNT  = 0;              // sauber ab 0
		TIM15->ARR  = 200 + 1;         // ARR = Breite+1 (Preload -> Shadow bei UG)
		TIM15->CCR1 = 200;             // CCR1 = Breite (Preload)
		TIM15->EGR  = TIM_EGR_UG;     // *** WICHTIG: Update-Event -> Preload nach Active ***
		TIM15->BDTR |= TIM_BDTR_MOE;  // Main Output Enable (Advanced Timer)
		TIM15->CCER |= TIM_CCER_CC1E; // Kanal einschalten (falls nicht schon via Cube)
		TIM15->CR1  |= TIM_CR1_CEN;   // Start -> OPM feuert genau 1 Puls
		HAL_Delay(1000);
		*/



		// === EIN Puls (z.B. 200 µs) auf TIM15_CH1, dann sofort stumm ===
		// Voraussetzung: MX_TIM15_Init() war aufgerufen (PWM1 + One-Pulse/Single, PSC=169 → 1 MHz)
	if (ticks % 12189 == 0) {
		printf("odometry_step_packed senden(1000): \td3=%i\ttick=%i\r\n", d3, ticks);




		/*
		// === 30 µs Puls auf TIM15_CH1 (1 MHz Grundtakt) ===
		TIM15->CR1 &= ~TIM_CR1_CEN;   // Timer sicher anhalten
		TIM15->CNT  = 0;              // sauber ab 0
		TIM15->ARR  = 80 + 1;         // ARR = Breite+1 (Preload -> Shadow bei UG)
		TIM15->CCR1 = 80;             // CCR1 = Breite (Preload)
		TIM15->EGR  = TIM_EGR_UG;     // *** WICHTIG: Update-Event -> Preload nach Active ***
		TIM15->BDTR |= TIM_BDTR_MOE;  // Main Output Enable (Advanced Timer)
		TIM15->CCER |= TIM_CCER_CC1E; // Kanal einschalten (falls nicht schon via Cube)
		TIM15->CR1  |= TIM_CR1_CEN;   // Start -> OPM feuert genau 1 Puls
		*/






		//// 1) Pulse vorbereiten
		TIM15->CR1  &= ~TIM_CR1_CEN;      // Timer sicher anhalten
		TIM15->CNT   = 0;
		TIM15->ARR   = 1000 + 1;           // ARR = Breite+1 bei 1 MHz
		TIM15->CCR1  = 1000;               // CCR1 = Breite
		TIM15->EGR   = TIM_EGR_UG;        // *** Update-Event: Preload -> Active ***

		//// 2) Ausgang freigeben & EINMAL starten (One-Pulse)
		TIM15->BDTR |= TIM_BDTR_MOE;      // Main Output Enable (Advanced-Timer)
		TIM15->CCER |= TIM_CCER_CC1E;     // CH1 einschalten (falls nicht schon an)
		TIM15->CR1  |= TIM_CR1_CEN;       // Start → OPM feuert GENAU einen Puls

		//// 3) Auf Ende des One-Pulse warten (CEN wird von HW wieder 0)
		while (TIM15->CR1 & TIM_CR1_CEN) {
		// warten bis Puls fertig
		}

		/// 4) Leitung sofort „hard mute“
		TIM15->CCER &= ~TIM_CCER_CC1E;    // Kanal aus
		TIM15->BDTR &= ~TIM_BDTR_MOE;     // MOE aus → Ausgänge tristate




	}

		if (ticks % 8326 == 0) {
			printf("odometry_step_packed senden(600): \td3=%i\ttick=%i\r\n", d3, ticks);


			/*
			// === 30 µs Puls auf TIM15_CH1 (1 MHz Grundtakt) ===
			TIM15->CR1 &= ~TIM_CR1_CEN;   // Timer sicher anhalten
			TIM15->CNT  = 0;              // sauber ab 0
			TIM15->ARR  = 50 + 1;         // ARR = Breite+1 (Preload -> Shadow bei UG)
			TIM15->CCR1 = 50;             // CCR1 = Breite (Preload)
			TIM15->EGR  = TIM_EGR_UG;     // *** WICHTIG: Update-Event -> Preload nach Active ***
			TIM15->BDTR |= TIM_BDTR_MOE;  // Main Output Enable (Advanced Timer)
			TIM15->CCER |= TIM_CCER_CC1E; // Kanal einschalten (falls nicht schon via Cube)
			TIM15->CR1  |= TIM_CR1_CEN;   // Start -> OPM feuert genau 1 Puls
			*/


			//// 1) Pulse vorbereiten
			TIM15->CR1  &= ~TIM_CR1_CEN;      // Timer sicher anhalten
			TIM15->CNT   = 0;
			TIM15->ARR   = 600 + 1;           // ARR = Breite+1 bei 1 MHz
			TIM15->CCR1  = 600;               // CCR1 = Breite
			TIM15->EGR   = TIM_EGR_UG;        // *** Update-Event: Preload -> Active ***

			//// 2) Ausgang freigeben & EINMAL starten (One-Pulse)
			TIM15->BDTR |= TIM_BDTR_MOE;      // Main Output Enable (Advanced-Timer)
			TIM15->CCER |= TIM_CCER_CC1E;     // CH1 einschalten (falls nicht schon an)
			TIM15->CR1  |= TIM_CR1_CEN;       // Start → OPM feuert GENAU einen Puls

			//// 3) Auf Ende des One-Pulse warten (CEN wird von HW wieder 0)
			while (TIM15->CR1 & TIM_CR1_CEN) { /* warten bis Puls fertig */ }

			//// 4) Leitung sofort „hard mute“
			TIM15->CCER &= ~TIM_CCER_CC1E;    // Kanal aus
			TIM15->BDTR &= ~TIM_BDTR_MOE;     // MOE aus → Ausgänge tristate
			// Optional: Pin kurzfristig als GPIO-Output Low umschalten, wenn du absolute Ruhe willst




		}

	}
    odolite.last_enc1 = cur1;
    odolite.last_enc2 = cur2;
    odolite.last_enc3 = cur3;

    // 4) Frame bauen
    OdomFrame f;
    f.header = 0xAA55;
    f.seq    = g_seq++;
    f.dt_ms  = dt_ms;
    f.d1     = d1;
    f.d2     = d2;
    f.d3     = d3;
    // f.flags  = 0; // optional: Fehlerbits

	// NEU: Statusbits setzen

	uint8_t flags = 0;
	if (pdef->safe_mode) flags |= ODOM_FLAG_SAFE_MODE;
	if (pdef->m1 && pdef->m2 && pdef->m3 &&
		pdef->m1->speed_ctrl && pdef->m2->speed_ctrl && pdef->m3->speed_ctrl) {
		flags |= ODOM_FLAG_ARMED;
		}
	tx_enqueue_build(dt_ms, d1, d2, d3, flags);
	/*
	uint8_t flags = 0;
	if (pdef->safe_mode) flags |= ODOM_FLAG_SAFE_MODE;
	if (pdef->m1 && pdef->m2 && pdef->m3 &&
		pdef->m1->speed_ctrl && pdef->m2->speed_ctrl && pdef->m3->speed_ctrl) {
		flags |= ODOM_FLAG_ARMED;
		}
	f.flags  = flags;



    // CRC über alles außer crc16 selbst
    f.crc16  = 0;
    // f.crc16  = crc16_ccitt((const uint8_t*)&f, (uint16_t)(sizeof(OdomFrame) - 2));
	f.crc16 = crc16_hw_ccitt((const uint8_t*)&f, sizeof(OdomFrame) - 2);

    // 5) Enqueue; tatsächliches Senden macht usb_tx_service() im main loop
    tx_enqueue(&f);
*/

}

/**
 * Setzt die drei Omniwheel-Geschwindigkeiten.
 *
 * @param pdef       Pointer auf Pod-Definition (enthält F‑Vektoren, baseline, wheel_radius)
 * @param dir_speed  Linear-Geschwindigkeit [mm/s], dir_speed[0]=x, dir_speed[1]=y
 * @param rot_speed  Rotations­geschwindigkeit [rad/s]
 */
void set_joint_movement(PodDef *pdef, float dir_speed[2], float rot_speed)
{
	// 1) Linearen Anteil für jedes Rad berechnen (mm/s)
	//    + Rotationsanteil: rot_speed [rad/s] * baseline [mm] = mm/s
	float lin1 = dir_speed[0] * pdef->F1[0]
			   + dir_speed[1] * pdef->F1[1]
			   + rot_speed  * pdef->baseline;
	float lin2 = dir_speed[0] * pdef->F2[0]
			   + dir_speed[1] * pdef->F2[1]
			   + rot_speed  * pdef->baseline;
	float lin3 = dir_speed[0] * pdef->F3[0]
			   + dir_speed[1] * pdef->F3[1]
			   + rot_speed  * pdef->baseline;

	// 2) mm/s → Umdrehungen pro Sekunde (rev/s):
	//    Durch Radumfang = 2π * wheel_radius [mm]
	float rev1_per_s = lin1 / (2.0f * M_PI * pdef->wheel_radius);
	float rev2_per_s = lin2 / (2.0f * M_PI * pdef->wheel_radius);
	float rev3_per_s = lin3 / (2.0f * M_PI * pdef->wheel_radius);

	// 3) rev/s → RPM (revolutions per minute)
	float spd_1 = rev1_per_s * 60.0f;
	float spd_2 = rev2_per_s * 60.0f;
	float spd_3 = rev3_per_s * 60.0f;

	// 4) An die Motorregler weitergeben
	set_motor_speed(pdef->m1, spd_1);
	set_motor_speed(pdef->m2, spd_2);
	set_motor_speed(pdef->m3, spd_3);
}





void enable_motor(MotorDef *mdef)
{

	if (mdef->enabled == true) return;

	*(mdef->in1_ccr) = 1000;
	*(mdef->in2_ccr) = 1000;

	HAL_TIM_PWM_Start(mdef->in1_pwm_src,mdef->in1_pwm_channel);
	HAL_TIM_PWM_Start(mdef->in2_pwm_src,mdef->in2_pwm_channel);

	mdef->enabled = true;
}

void disable_motor(MotorDef *mdef)
{

	if (mdef->enabled == false) return;

	disable_speed_ctrl(mdef);

	*(mdef->in1_ccr) = 0;
	*(mdef->in2_ccr) = 0;

	HAL_TIM_PWM_Stop(mdef->in1_pwm_src,mdef->in1_pwm_channel);
	HAL_TIM_PWM_Stop(mdef->in2_pwm_src,mdef->in2_pwm_channel);

	mdef->enabled = false;
}











void set_motor_pwm(MotorDef *mdef, int16_t pwm)
{
    if (!mdef->enabled) return;

    if (pwm >  1000) pwm =  1000;
    if (pwm < -1000) pwm = -1000;

    // kleine Totzone
    if (pwm != 0 && (pwm > -10 && pwm < 10)) pwm = (pwm > 0) ? 10 : -10;

    // nur bei Änderung arbeiten
    if (mdef->cur_pwm == pwm) return;

    bool dir_change = ((mdef->cur_pwm < 0) != (pwm < 0));
    mdef->cur_pwm = pwm;

    uint16_t abs_pwm = 1000 - (uint16_t)abs(pwm);

    if (dir_change) {
        // Deadtime: beide aus, neue Richtung im nächsten Loop setzen
        *(mdef->in1_ccr) = 1000;
        *(mdef->in2_ccr) = 1000;
        return;
    }

    if (pwm < 0) {
        *(mdef->in2_ccr) = 1000;
        *(mdef->in1_ccr) = abs_pwm;
    } else if (pwm > 0) {
        *(mdef->in1_ccr) = 1000;
        *(mdef->in2_ccr) = abs_pwm;
    } else {
        *(mdef->in1_ccr) = 1000;
        *(mdef->in2_ccr) = 1000;
    }
}




void set_motor_pwm0(MotorDef *mdef, int16_t pwm)
{
	if (mdef->enabled == false) return;

	if (pwm >  1000) pwm =  1000;
	if (pwm < -1000) pwm = -1000;

	if (mdef->cur_pwm == pwm)
		return;

	mdef->cur_pwm = pwm;

	if ((pwm < 10) && (pwm > -10)) pwm = 0;

	uint16_t abs_pwm = 1000-abs(pwm); // we need to invert the pwm in the current H-Bridge operating mode

	if (pwm < 0) {

		*(mdef->in2_ccr) = 1000;
		HAL_Delay(1);								 // it is not guaranteed that both pwm signals come from the same timer
													  // the delay ensures a safe deadtime if the direction is switched
		*(mdef->in1_ccr) = abs_pwm;

	} else {

		*(mdef->in1_ccr) = 1000;
		HAL_Delay(1);								  // see above
		*(mdef->in2_ccr) = abs_pwm;

	}
}












void enable_speed_ctrl(MotorDef *mdef)
{

	if (mdef->enabled == false) return;

	if (mdef->speed_ctrl == true) return;

	set_motor_pwm(mdef,0);

	reset_encoder(mdef);

	mdef->cur_speed	= 0;
	mdef->cur_pwm	  = 0;
	mdef->speed_target = 0;
	mdef->last_spd_ctrl_err = 0;
	mdef->spd_ctrl_err_sum  = 0.0;
	mdef->last_enc	 = get_encoder(mdef);
	mdef->last_time	= HAL_GetTick();
	mdef->speed_ctrl   = true;
}

void disable_speed_ctrl(MotorDef *mdef)
{

	if (mdef->enabled == false) return;

	if (mdef->speed_ctrl == false) return;

	mdef->speed_ctrl   = false;	
	set_motor_pwm(mdef,0);
}

void set_motor_speed(MotorDef *mdef, int16_t rpm)
{

	if (mdef->enabled == false) return;

	if (mdef->speed_ctrl == false) return;

	if (rpm > mdef->max_speed) {
		rpm = mdef->max_speed;
	}

	if (rpm < -1 * (int16_t)(mdef->max_speed)) {
		rpm = -1 * (int16_t)(mdef->max_speed);
	}

	mdef->speed_target = rpm;
}














void speed_ctrl_step(MotorDef *mdef)
{
    if (mdef->speed_ctrl == false) return;

    /* Zeitbasis */
    uint32_t now_ms  = HAL_GetTick();
    uint32_t dt_ms   = now_ms - mdef->last_time;
    if (dt_ms == 0) return;

    /* Zeitbasierte Rampe – kompatibel zu „rpm pro 10 ms“:
       bei 10 ms identisch, bei 20 ms doppelt so großer Step, etc. */
    if (mdef->cur_speed != mdef->speed_target) {
        int32_t dir  = (mdef->cur_speed < mdef->speed_target) ? +1 : -1;
        int32_t step = ((int32_t)mdef->speed_ramp * (int32_t)dt_ms + 9) / 10;  // ~round
        if (step == 0) step = 1;  // immer vorankommen
        int32_t s = (int32_t)mdef->cur_speed + dir * step;
        if (dir > 0) {
            if (s > mdef->speed_target) s = mdef->speed_target;
        } else {
            if (s < mdef->speed_target) s = mdef->speed_target;
        }
        mdef->cur_speed = (int16_t)s;
    }

    /* Encoder-Differenz */
    uint16_t cur_enc   = get_encoder(mdef);
    int32_t  enc_delta = (int16_t)(cur_enc - mdef->last_enc);

    /* Erwartete Ticks im Fenster – auf nächsten Tick runden */
    float exp_ticks_f = ((float)mdef->cur_speed *
                         (float)mdef->enc_steps_per_rotation *
                         (float)dt_ms) / 60000.0f;            // [ticks]
    int32_t expected_enc_delta = (int32_t)lrintf(exp_ticks_f);

    /* Bei sehr kleinen Geschwindigkeiten sicherstellen, dass wir nicht „0“ erwarten */
    if ((expected_enc_delta == 0) && (mdef->speed_target != 0)) {
        expected_enc_delta = (mdef->cur_speed >= 0) ? +1 : -1;
    }

    /* Regelfehler (Einheit: Ticks pro Fenster) */
    int32_t speed_ctrl_err = expected_enc_delta - enc_delta;

    /* Ableitung (pro ms, wie bei dir getunt) */
    float err_delta = (float)(speed_ctrl_err - mdef->last_spd_ctrl_err) / (float)dt_ms;
    mdef->last_spd_ctrl_err = speed_ctrl_err;

    /* I-Anteil (Ticks aufsummiert) + sanfte Anti-Windup-Klammer */
    mdef->spd_ctrl_err_sum += speed_ctrl_err;
    if (mdef->spd_ctrl_err_sum >  32767) mdef->spd_ctrl_err_sum =  32767;
    if (mdef->spd_ctrl_err_sum < -32767) mdef->spd_ctrl_err_sum = -32767;

    /* PID → PWM-Inkrement (Gains bleiben in deinen bisherigen Einheiten) */
    float pwm_update =
        (float)speed_ctrl_err            * mdef->k_p +
        (float)mdef->spd_ctrl_err_sum    * mdef->k_i +
        err_delta                        * mdef->k_d;

    int16_t new_pwm = (int16_t)((float)mdef->cur_pwm + pwm_update);
    if (new_pwm >  1000) new_pwm =  1000;
    if (new_pwm < -1000) new_pwm = -1000;

    /* Zustände committen und ausgeben */
    mdef->last_enc  = cur_enc;
    mdef->last_time = now_ms;
    set_motor_pwm(mdef, new_pwm);
}






void speed_ctrl_step1(MotorDef *mdef)
{
	if (mdef->speed_ctrl == false) return;

	uint16_t cur_enc   = get_encoder(mdef);
	int32_t  enc_delta = (int16_t)(cur_enc - mdef->last_enc);

	uint32_t cur_time   = HAL_GetTick();
	uint32_t time_delta = cur_time - mdef->last_time;

	if (time_delta == 0) return;

	if (mdef->cur_speed < mdef->speed_target)
	{
		mdef->cur_speed += mdef->speed_ramp;
		if (mdef->cur_speed > mdef->speed_target) mdef->cur_speed = mdef->speed_target;
	} 
	else if (mdef->cur_speed > mdef->speed_target) 
	{
		mdef->cur_speed -= mdef->speed_ramp;
		if (mdef->cur_speed < mdef->speed_target) mdef->cur_speed = mdef->speed_target;			
	}


	int32_t expected_enc_delta = 
		(int32_t)(mdef->cur_speed) * 
		(int32_t)(mdef->enc_steps_per_rotation) * 
		(int32_t)time_delta / 60000;

	// check if we want to go so slow that we need a bigger time delta
	// early return to avoid updating
	if ((expected_enc_delta == 0) && (mdef->speed_target != 0)) return; 

	mdef->last_enc  = cur_enc;
	mdef->last_time = cur_time;

	int32_t speed_ctrl_err = expected_enc_delta - enc_delta;

	float err_delta = (float)(speed_ctrl_err - mdef->last_spd_ctrl_err) / (float)time_delta;

	mdef->last_spd_ctrl_err = speed_ctrl_err;

	mdef->spd_ctrl_err_sum += speed_ctrl_err;

	float pwm_update = 
		(float)speed_ctrl_err		   * mdef->k_p + 
		(float)(mdef->spd_ctrl_err_sum) * mdef->k_i +
		err_delta					   * mdef->k_d;

	int16_t new_pwm = (int16_t)((float)(mdef->cur_pwm) + pwm_update);

	if (new_pwm >  1000) new_pwm = 1000;
	if (new_pwm < -1000) new_pwm = -1000;

	set_motor_pwm(mdef,new_pwm);
}

uint16_t get_encoder(MotorDef *mdef)
{

	return *(mdef->encoder);
}

void reset_encoder(MotorDef *mdef)
{

	*(mdef->encoder) = 0;
	mdef->last_enc   = 0;
}










void process_ctrl_state_input(PodCtrlState *pcd, uint8_t* Buf, uint32_t Len)
{
	uint32_t cur_rcv_idx = 0;

	while (cur_rcv_idx != Len) {
		switch(pcd->ctrl_state) {
			case pcsWait: {
				if (Buf[cur_rcv_idx++] == 0x55 ) {
					pcd->ctrl_state = pcsType;
				}
			} break;
			case pcsType: {
				pcd->cur_type   = Buf[cur_rcv_idx++];
				pcd->ctrl_state = pcsSize;
			} break;
			case pcsSize: {
				pcd->cur_size   = Buf[cur_rcv_idx++];
				pcd->ctrl_state = pcsCheck;
			} break;
			case pcsCheck: {
				uint8_t check_val = Buf[cur_rcv_idx++] ^ 0x55 ^ pcd->cur_type ^ pcd->cur_size;
				if (check_val == 0) {
					pcd->ctrl_state = pcsPayload;
					pcd->cur_payload_idx = 0;
					memset(&(pcd->cur_packets[pcd->cur_packet_write_idx]),0,sizeof(PodCtrlPacket));
					pcd->cur_packets[pcd->cur_packet_write_idx].id = pcd->cur_type;
					if (pcd->cur_size > PAYLOAD_BUF_SIZE) pcd->cur_size = 0;
				} else {
					pcd->ctrl_state = pcsWait;
				}
			} break;
			case pcsPayload: {
				if (pcd->cur_payload_idx < pcd->cur_size) {
					pcd->cur_packets[pcd->cur_packet_write_idx].payload.data[pcd->cur_payload_idx++] = Buf[cur_rcv_idx++];
				} else {
					pcd->cur_packet_write_idx = (pcd->cur_packet_write_idx + 1) % PACKET_BUFFERS;
					pcd->ctrl_state = pcsWait;
				}
			} break;
		}		
	}
	//printf("leaving process_ctrl_state_input\r\n");
	
}

void process_ctrl_packets(PodCtrlState *pcd, PodDef *pdef)
{
	while (pcd->cur_packet_read_idx != pcd->cur_packet_write_idx) {
		PodCtrlPacket *packet = &pcd->cur_packets[pcd->cur_packet_read_idx];
		switch(packet->id){
			// heartbeat packet
			case CTRL_PACKET_HEARTBEAT : {
				//printf("received heartbeat\r\n");
				pcd->last_heartbeat = HAL_GetTick();

			} break;

			// joint movement
			case CTRL_PACKET_JOINT_MOVEMENT : {
				float dir_speed[2];
				float rot_speed;

				dir_speed[0] = packet->payload.movement.x;
				dir_speed[1] = packet->payload.movement.y;
				rot_speed	= packet->payload.movement.rot;

				set_joint_movement(pdef,dir_speed,rot_speed);

				//printf("received joint_movement: %d, %d, %d\r\n",(int)dir_speed[0], (int)dir_speed[1], (int)rot_speed);
			} break;

			case CTRL_PACKET_PID: {
				float kp = packet->payload.pid.kp;
				float ki = packet->payload.pid.ki;
				float kd = packet->payload.pid.kd;

				// Apply PID parameters to all motors
				if(pdef->m1) 
				{
					pdef->m1->k_p = kp;
					pdef->m1->k_i = ki;
					pdef->m1->k_d = kd;
				}
				
				if(pdef->m2) 
				{
					pdef->m2->k_p = kp;
					pdef->m2->k_i = ki;
					pdef->m2->k_d = kd;
				}
				
				if(pdef->m3) 
				{
					pdef->m3->k_p = kp;
					pdef->m3->k_i = ki;
					pdef->m3->k_d = kd;
				}
			} break;

			case CTRL_PACKET_SPEEDRAMP: {
				int16_t speed_ramp = packet->payload.ramp.speedramp;

				if(pdef->m1) pdef->m1->speed_ramp = speed_ramp;
				if(pdef->m2) pdef->m2->speed_ramp = speed_ramp;
				if(pdef->m3) pdef->m3->speed_ramp = speed_ramp;
			} break;
		}
		pcd->cur_packet_read_idx = (pcd->cur_packet_read_idx + 1) % PACKET_BUFFERS;
	}
}

MotorDef get_motor_def(void) {
	MotorDef result;

	result.in1_pwm_src	 = NULL;
	result.in2_pwm_src	 = NULL;
	result.in1_pwm_channel = 0;
	result.in2_pwm_channel = 0;
	result.in1_ccr		 = NULL;
	result.in2_ccr		 = NULL;
	result.encoder		 = NULL;

	result.max_speed			  = 270;
	result.enc_steps_per_rotation = 900;

	result.enabled	  = false;
	result.speed_ctrl   = false;
	result.speed_target = 0;
	result.cur_speed	= 0;
	// result.speed_ramp   = 15; // User changes
	// result.speed_ramp   = 60; // User changes
	result.speed_ramp   = 2; // User changes

	result.last_enc	 = 0;
	result.last_time	= 0;
	result.cur_pwm	  = 0;

	result.last_spd_ctrl_err = 0;
	result.spd_ctrl_err_sum  = 0.0;

	/*result.k_p = 7.0;
	result.k_i = 0.02;
	result.k_d = 375;*/
	// user changes: Das dämpft Peaks bei jedem einzelnen Encoder-Tick (kleines Messfenster).
	result.k_p = 5.0;   // vorher 7.0
	result.k_i = 0.02;  // ok für langsames Nachregeln
	result.k_d = 250;   // vorher 375

	return result;
}

PodDef get_pod_def(void) {
	PodDef result;

	result.m1	 = NULL;
	result.m2	 = NULL;
	result.m3	 = NULL;

	
	// result.baseline	 = 126; // User Änderung
	result.baseline	 = 126;

	result.wheel_radius = 24;

	result.F1[0] = -1.0;
	result.F1[1] =  0.0;

	result.F2[0] = 0.5;
	result.F2[1] = -sqrt(3.0)/2.0;

	result.F3[0] = 0.5;
	result.F3[1] = sqrt(3.0)/2.0;

	result.safe_mode = false;

	return result;
}

PodCtrlState get_pod_ctrl_state(void) {
	PodCtrlState result;

	result.ctrl_state = pcsWait;

	result.cur_type = 0;
	result.cur_size = 0;
	result.cur_payload_idx = 0;

//	memset(result.rcv_buf,	0,RCV_BUF_SIZE);
//	result.cur_rcv_idx = 0;

	memset(result.cur_packets, 0,sizeof(PodCtrlPacket)*PACKET_BUFFERS);

	result.cur_packet_read_idx  = 0;
	result.cur_packet_write_idx = 0;

	result.last_heartbeat = 0;

	return result;
}

static uint32_t prepare_packet(uint8_t *buf, uint8_t packetType, uint8_t *payload, uint8_t payloadSize)
{
	buf[0] = 0x55; // Header
	buf[1] = packetType;
	buf[2] = payloadSize;
	buf[3] = buf[0] ^ buf[1] ^ buf[2]; // Checksum

	// Copy payload data (if any)
	if((payloadSize > 0) && (payload != NULL))
	{
		memcpy(&buf[4], payload, payloadSize);
	}

	// Return total packet size
	return payloadSize + 4; // Size of payload + overhead
}

void send_packet(uint8_t packetType, uint8_t *payload, uint8_t payloadSize)
{
	uint8_t buf[payloadSize + 4]; // Max packet size + header
	uint32_t packetSize = prepare_packet(buf, packetType, payload, payloadSize);

	// Send the packet
	// CDC_Transmit_FS(buf, packetSize);
}