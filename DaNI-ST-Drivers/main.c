#include "stm32f4xx.h"                  // Device header
#include "arm_math.h"                   // CMSIS-DSP
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "DANI.h"

static uint32_t baudrate = 115200;

// Encoder counters (16-bit timers) and accumulated wheel counts (32-bit, no wrap-around jumps)
static uint16_t cnt_L_ant = 0;
static uint16_t cnt_R_ant = 0;
static int32_t pos_L = 0;
static int32_t pos_R = 0;

// Telemetry: snapshot taken in the control loop, sent from main() when streaming is on
typedef struct {
	uint32_t t_ms;
	int32_t pos_R, pos_L;
	float32_t pwm_R, pwm_L;
} sample_t;
static volatile uint32_t ticks = 0;
static volatile uint8_t stream_on = 0;
static volatile uint8_t sample_ready = 0;
static sample_t sample;

// Left wheel state
static float32_t omega_L_mean = 0.0f;
static arm_pid_instance_f32 L_PID;
static float32_t L_error;
static float32_t L_Motor;
static float32_t buffer_L[BLOCKSIZE];

// Right wheel state
static float32_t omega_R_mean = 0.0f;
static arm_pid_instance_f32 R_PID;
static float32_t R_error;
static float32_t R_Motor;
static float32_t buffer_R[BLOCKSIZE];

static char string[4*BLOCKSIZE];     // TX formatting buffer
static char rx_string[4*BLOCKSIZE];  // RX command accumulation buffer
static char * tokens[] = {" ", " ", " "};
static uint8_t n = 0;
static uint8_t cmd_ready = 0;
static uint8_t receiving = 0;

// Wheel velocity setpoints in rad/s (written from USART, read in SysTick)
static float32_t SETPOINT_R = 0.0f;
static float32_t SETPOINT_L = 0.0f;

void tokenizer(void);


int main(void){
	Timer2_Init();

	// PID gains for left and right motors
	L_PID.Kp = PID_L_KP;        /* Proportional */
	L_PID.Ki = PID_L_KI;        /* Integral */
	R_PID.Kp = PID_R_KP;        /* Proportional */
	R_PID.Ki = PID_R_KI;        /* Integral */

	Encoder_Init(0);
	Encoder_Init(1);
	cnt_R_ant = (uint16_t)TIM1->CNT;
	cnt_L_ant = (uint16_t)TIM8->CNT;
	PWM_config();
	GPIOA_config();
	SysTick_Config(SystemCoreClock/FREQ);
	USART_config(baudrate);

	// Seed PID errors before starting the controllers
	L_error = SETPOINT_L - omega_L_mean;
	R_error = SETPOINT_R - omega_R_mean;

	arm_pid_init_f32(&L_PID,1);
	arm_pid_init_f32(&R_PID,1);

	while(1)
	{
		if(cmd_ready){
			tokenizer();
			// "RM/<vel_R>/<vel_L>/" — update wheel velocity setpoints (rad/s)
			if(!strcmp(tokens[0],"RM")){
				SETPOINT_R = (float)atof(tokens[1]);
				SETPOINT_L = (float)atof(tokens[2]);

				// Clamp setpoints to ±VEL_LIMIT rad/s (wheel speed)
				if (SETPOINT_L > VEL_LIMIT){
					SETPOINT_L = VEL_LIMIT;
				}else if(SETPOINT_L < -VEL_LIMIT){
					SETPOINT_L = -VEL_LIMIT;
				}

				if (SETPOINT_R > VEL_LIMIT){
					SETPOINT_R = VEL_LIMIT;
				} else if(SETPOINT_R < -VEL_LIMIT){
					SETPOINT_R = -VEL_LIMIT;
				}
			// "VEL" — reply with measured wheel velocities
			}else if(!strcmp(tokens[0],"VEL")){
				sprintf(string, "VEL,%.4f,%.4f\r", (double)omega_R_mean, (double)omega_L_mean);
				USART_putString(string);
			// "STREAM/1/" or "STREAM/0/" — start or stop the 50 Hz encoder telemetry
			}else if(!strcmp(tokens[0],"STREAM") && tokens[1] != NULL){
				stream_on = (uint8_t)(atoi(tokens[1]) != 0);
			}
			cmd_ready = 0;
		}
		// "ENC,<t_ms>,<counts_R>,<counts_L>,<pwm_R>,<pwm_L>" — accumulated wheel encoder counts
		// (RAD_PER_COUNT rad each, same sign as VEL), MCU time and PWM duty in [-1, 1]
		if(sample_ready){
			sample_t s;
			__disable_irq();
			s = sample;
			sample_ready = 0;
			__enable_irq();
			sprintf(string, "ENC,%lu,%ld,%ld,%.3f,%.3f\r", (unsigned long)s.t_ms, (long)s.pos_R, (long)s.pos_L,
			        (double)s.pwm_R, (double)s.pwm_L);
			USART_putString(string);
		}
	}
}


// 500 Hz control loop: read encoders → estimate velocity → run PID → drive motors.
static uint8_t k = 0;
void SysTick_Handler(void){
	// Count increments since the last tick: the difference of the 16-bit counters taken as int16_t
	// is correct across the counter wrap-around (the old int16_t cast of the absolute count jumped
	// by 65536 counts every time the counter crossed 32767).
	uint16_t cnt_L = (uint16_t)TIM8->CNT;
	uint16_t cnt_R = (uint16_t)TIM1->CNT;
	int16_t d_L = (int16_t)(uint16_t)(cnt_L - cnt_L_ant);
	int16_t d_R = (int16_t)(uint16_t)(cnt_R - cnt_R_ant);
	cnt_L_ant = cnt_L;
	cnt_R_ant = cnt_R;
	pos_L -= d_L;   // same sign convention as the velocity below
	pos_R -= d_R;

	// Left motor: finite-difference wheel velocity, moving-average smoothing, PID update.
	// One buffer index per tick, shared by both wheels (before, each wheel advanced k, so each buffer
	// filled only half of its slots and the mean was half the wheel speed).
	buffer_L[k] = (-1)*d_L*RAD_PER_COUNT*FREQ; // velocity in buffer
	arm_mean_f32(buffer_L, BLOCKSIZE,&omega_L_mean);
	L_Motor = arm_pid_f32(&L_PID, L_error);
	L_error = SETPOINT_L - omega_L_mean;
	L_Motor = Power_Verification(&L_Motor);
	changeDir(L_Motor, 1);

	// Right motor: finite-difference wheel velocity, moving-average smoothing, PID update
	buffer_R[k] = (-1)*d_R*RAD_PER_COUNT*FREQ; // velocity in buffer
	k = (uint8_t)((k + 1) % BLOCKSIZE);
	arm_mean_f32(buffer_R, BLOCKSIZE,&omega_R_mean);
	R_Motor = arm_pid_f32(&R_PID, R_error);
	R_error = SETPOINT_R - omega_R_mean;
	R_Motor = Power_Verification(&R_Motor);
	changeDir(R_Motor,0);

	// Telemetry snapshot (counts and duty of this same tick)
	ticks++;
	if(stream_on && (ticks % STREAM_DIV) == 0){
		sample.t_ms = ticks * (1000u / FREQ);
		sample.pos_R = pos_R;
		sample.pos_L = pos_L;
		sample.pwm_R = R_Motor;
		sample.pwm_L = L_Motor;
		sample_ready = 1;
	}

	//sprintf(string, "VEL,%.4f,%.4f\r", (double)omega_R_mean, (double)omega_L_mean);
	//USART_putString(string);
	//sprintf(string, "%.4f\r",omega_L_mean);
	//USART_putString(string);
}


// Accumulate incoming bytes into rx_string; set cmd_ready on '\r' terminator.
void USART3_IRQHandler(void){
	receiving = 1;
	volatile uint8_t data ;
	data = USART3->DR;
	if(data != '\r'){
		if(n < sizeof(rx_string) - 1){   // keep room for the terminator
			rx_string[n] = data;
			n++;
		}
		cmd_ready = 0;
	}else{
		rx_string[n] = '\0';            // terminate: a shorter command must not keep old characters
		n=0;
		cmd_ready = 1;
		receiving = 0;
	}
}

// TIM2 update ISR — clears the flag; periodic USART TX is disabled (see block below).
void TIM2_IRQHandler(void) {
	if (TIM2->SR & TIM_SR_UIF) {
		TIM2->SR &= ~TIM_SR_UIF;   // Clear update interrupt flag
		/*if(!receiving){
			sprintf(string, "VEL,%.4f,%.4f\r", (double)omega_R_mean, (double)omega_L_mean);
			USART_putString(string);
		}*/
	}
}

// Split rx_string on '/' separators and store pointers in tokens[0..2].
void tokenizer(void){
	tokens[0] = strtok(rx_string,"/");
	tokens[1] = strtok(NULL,"/");
	tokens[2] = strtok(NULL,"/");
}
