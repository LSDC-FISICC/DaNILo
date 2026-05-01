#include "stm32f4xx.h"                  // Device header
#include "arm_math.h"                   // CMSIS-DSP
#include <stdio.h>
#include <stdlib.h>
#include "DANI.h"

static uint32_t baudrate = 115200;

// Left wheel state
static float32_t angle_L_ant = 0;
static float32_t angle_L;
static float32_t omega_L_mean = 0.0f;
static arm_pid_instance_f32 L_PID;
static float32_t L_error;
static float32_t L_Motor;
static float32_t buffer_L[BLOCKSIZE];

// Right wheel state
static float32_t angle_R_ant = 0;
static float32_t angle_R;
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

				// Clamp setpoints to ±3.0 rad/s
				if (SETPOINT_L > 3.0f){
					SETPOINT_L = 3.0f;
				}else if(SETPOINT_L < -3.0f){
					SETPOINT_L = -3.0f;
				}

				if (SETPOINT_R > 3.0f){
					SETPOINT_R = 3.0f;
				} else if(SETPOINT_R < -3.0f){
					SETPOINT_R = -3.0f;
				}
			// "VEL" — reply with measured wheel velocities
			}else if(!strcmp(tokens[0],"VEL")){
				sprintf(string, "VEL,%.4f,%.4f\r", (double)omega_R_mean, (double)omega_L_mean);
				USART_putString(string);
			}
			cmd_ready = 0;
		}
	}
}


// 500 Hz control loop: read encoders → estimate velocity → run PID → drive motors.
static uint8_t k = 0;
void SysTick_Handler(void){
	// Convert raw timer counts to angle in radians (cast to int16_t handles counter wrap-around)
	angle_L = (PI*(int16_t)(TIM8->CNT))/(CPR-1);
	angle_R = (PI*(int16_t)(TIM1->CNT))/(CPR-1);

	// Left motor: finite-difference velocity, moving-average smoothing, PID update
	buffer_L[k++%BLOCKSIZE] = (-1)*(angle_L-angle_L_ant)*FREQ; // velocity in buffer
	angle_L_ant = angle_L;
	arm_mean_f32(buffer_L, BLOCKSIZE,&omega_L_mean);
	L_Motor = arm_pid_f32(&L_PID, L_error);
	L_error = SETPOINT_L - omega_L_mean;
	L_Motor = Power_Verification(&L_Motor);
	changeDir(L_Motor, 1);

	// Right motor: finite-difference velocity, moving-average smoothing, PID update
	buffer_R[k++%BLOCKSIZE] = (-1)*(angle_R-angle_R_ant)*FREQ; // velocity in buffer
	angle_R_ant = angle_R;
	arm_mean_f32(buffer_R, BLOCKSIZE,&omega_R_mean);
	R_Motor = arm_pid_f32(&R_PID, R_error);
	R_error = SETPOINT_R - omega_R_mean;
	R_Motor = Power_Verification(&R_Motor);
	changeDir(R_Motor,0);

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
		rx_string[n] = data;
		n++;
		cmd_ready = 0;
	}else{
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
