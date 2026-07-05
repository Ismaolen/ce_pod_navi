#ifndef __CE_POD_H
#define __CE_POD_H

#include <stdint.h>
#include <stdbool.h>

#include "stm32g4xx_hal.h"

typedef struct {
	// hardware
	TIM_HandleTypeDef* in1_pwm_src;
	TIM_HandleTypeDef* in2_pwm_src;
	uint32_t           in1_pwm_channel;
	uint32_t           in2_pwm_channel;
	volatile uint32_t* in1_ccr;
	volatile uint32_t* in2_ccr;
	volatile uint32_t* encoder;
	// config
	float           max_speed;
	uint16_t           enc_steps_per_rotation;

	// state
	bool               enabled;
	bool               speed_ctrl;
	// int16_t            speed_target;
	float            speed_target;
	float            cur_speed;
	float            speed_ramp;
	uint16_t           last_enc;
	uint32_t           last_time;
	float			   expected_tick_remainder;
	int16_t            cur_pwm;

	// PWM vor Batterie-Kompensation
	int16_t cur_pwm_nom;

	int32_t            last_spd_ctrl_err;
	int32_t            spd_ctrl_err_sum;

	float              k_p;
	float              k_i;
	float              k_d;



} MotorDef;


/*
	get default-initialized MotorDef struct
*/
MotorDef get_motor_def(void);

/*
	enables PWM output for the respective motor
	starting in brake mode
*/
void enable_motor(MotorDef *mdef);

/*
	disables PWM output and resets the brake mode
*/
void disable_motor(MotorDef *mdef);

/*
	set raw motor pwm for the respective motor
	input range -1000 to 1000
	sign signals motor direction
*/
void set_motor_pwm(MotorDef *mdef, int16_t pwm);


void motor_coast(MotorDef *mdef);


/*
	enables speed control
	motor must be enabled
*/
void enable_speed_ctrl(MotorDef *mdef);

/*
	disables speed control
	motor must be enabled
*/
void disable_speed_ctrl(MotorDef *mdef);

/*
	set motor speed for the respective motor
	input is signed rpm, range to be determined
*/
void set_motor_speed(MotorDef *mdef, float rpm);

/*
	execute a single step of the speed control
	good execution speed e.g. 100 Hz
*/
void speed_ctrl_step(MotorDef *mdef);

/*
	returns the raw encoder value for the respective motor
	return value spans full uint16_t range
*/
uint16_t get_encoder(MotorDef *mdef);

/*
	resets the encoder for the respective motor, 
	i.e., sets encoder value to 0
*/
void reset_encoder(MotorDef *mdef);
void motor_pid_reset(MotorDef *mdef);
typedef struct {
	// motor control
	MotorDef *m1;
	MotorDef *m2;
	MotorDef *m3;

	// distance of the motors from the center in mm
	float baseline;

	float wheel_radius; // in mm

	// force vectors
	float F1[2];
	float F2[2];
	float F3[2];

	bool safe_mode;

} PodDef;


/*
	get default-initialized PodDef struct
*/
PodDef get_pod_def(void);

/*
	control all three motors to drive in a given direction and rotate with a given speed
	dir_speed is in robot coordinates, mm/s
	rot_speed is angular velocity in rp/s
*/
void set_joint_movement(PodDef *pdef, float dir_speed[2], float rot_speed);


void ce_pod_set_battery_voltage_mv(uint16_t mv); // aktuelle Batteriespannung setzen
uint16_t ce_pod_get_battery_voltage_mv(void); // aktuelle Batteriespannung lesen
float ce_pod_get_battery_scale(void); // aktuellen Batterie-Skalierungsfaktor lesen



/*
COM Protocol

general structure:

[0x55] magic byte
[1]    packet type 
[1]    packet size S
[1]    XOR of first three bytes as "checksum"
[S]    packet data (S bytes)

known packet types:

------------------------------------
heartbeat
type 0x01

expected to arrive every HEARTBEAT_MAXTIME ms


------------------------------------
joint movement
type 0x02
size 0x0C
check ...
4 bytes float x
4 bytes float y
4 bytes float rot

------------------------------------
PID parameters
type 0x03
size 0x0C
check ...
4 bytes float kp
4 bytes float ki
4 bytes float kd

------------------------------------
speed ramp
type 0x04
size 0x02
check ...
2 bytes int16_t speedramp

*/

#define HEARTBEAT_MAXTIME   500
#define MAX_GOOD_HEARTBEATS 4
#define RCV_BUF_SIZE        32
#define PAYLOAD_BUF_SIZE    15
#define PACKET_BUFFERS      3

#define CTRL_PACKET_HEARTBEAT 0x01
#define CTRL_PACKET_JOINT_MOVEMENT 0x02
#define CTRL_PACKET_PID 0x03
#define CTRL_PACKET_SPEEDRAMP 0x04
#define STATUS_PACKET_BATTERY 0x05

typedef enum {
	pcsWait,
	pcsType,
	pcsSize,
	pcsCheck,
	pcsPayload
} PodCtrlRcvState;

// Unified packet structure with different payload types
typedef struct {
	uint8_t id;
	union {
		uint8_t data[PAYLOAD_BUF_SIZE];
		// Joint movement payload
		struct {
			float x;
			float y;
			float rot;
		} movement;
		// PID parameters payload
		struct {
			float kp;
			float ki;
			float kd;
		} pid;
		// Speed ramp payload
		struct {
			int16_t speedramp;
		} ramp;
	} payload;
} PodCtrlPacket;

typedef struct {

	PodCtrlRcvState ctrl_state;

	uint8_t cur_type;
	uint8_t cur_size;
	uint8_t cur_payload_idx;

//	uint8_t rcv_buf[RCV_BUF_SIZE];
//	uint8_t cur_rcv_idx;

	PodCtrlPacket cur_packets[PACKET_BUFFERS];
	uint8_t      cur_packet_read_idx;
	uint8_t      cur_packet_write_idx;

	uint8_t  good_heartbeats;
	uint32_t last_heartbeat;

} PodCtrlState;


/*
	get default-initialized PodCtrlState struct
*/
PodCtrlState get_pod_ctrl_state(void);


/*
	processes new ctrl inputs if they are available
*/
//void process_ctrl_state_input(PodCtrlState *pcd, uint8_t rx_end);
void process_ctrl_state_input(PodCtrlState *pcd, uint8_t* Buf, uint32_t Len); // version for USB CDC VCP

/*
	process new ctrl packets
*/
void process_ctrl_packets(PodCtrlState *pcd, PodDef *pdef);

void send_packet(uint8_t packetType, uint8_t *payload, uint8_t payloadSize);

void odometry_step(PodDef *pdef);

typedef struct {
	float    x;            // aktuelle Position X [mm]
	float    y;            // aktuelle Position Y [mm]
	float    th;           // aktueller Winkel θ [rad]
	uint32_t last_tick_ms; // letzter odometry_step-Zeitstempel
} Odometry;


// Hier die externe Sichtbarkeit
extern Odometry odo;
extern volatile uint32_t tim6_overflow_count;

void tim6_delay_ms(uint32_t ms);

void tim6_delay_us(uint32_t us);






#endif
