#include "stm32f4xx.h"                  // Device header
#include "arm_math.h"                   // CMSIS:DSP&&Source
#include <stdio.h>
#include <stdlib.h>
#include "DANI.h"

static uint32_t baudrate = 115200;
//static int16_t cuenta;
//static float32_t vel_L;
static float32_t angle_L_ant = 0;
static float32_t angle_L;
static float32_t omega_L_mean = 0.0f;
static arm_pid_instance_f32 L_PID;
static float32_t L_error;
static float32_t L_Motor;
static float32_t buffer_L[BLOCKSIZE];

static float32_t angle_R_ant = 0;
static float32_t angle_R;
static float32_t omega_R_mean = 0.0f;
static arm_pid_instance_f32 R_PID;
static float32_t R_error;
static float32_t R_Motor;
static float32_t buffer_R[BLOCKSIZE];	

static char string[4*BLOCKSIZE];

static char rx_string[4*BLOCKSIZE];
static char * tokens[] = {" ", " ", " "};
static uint8_t n = 0;
static uint8_t cmd_ready = 0;
static uint8_t recibiendo = 0;

static float32_t SETPOINT_R = 0.0f;
static float32_t SETPOINT_L = 0.0f;

void tokenizer(void);




int main(void){
	Timer2_Init();
	// Right Motor PID Definitions
  L_PID.Kp = PID_L_KP;        /* Proporcional */
  L_PID.Ki = PID_L_KI;        /* Integral */
	R_PID.Kp = PID_R_KP;        /* Proporcional */
  R_PID.Ki = PID_R_KI;        /* Integral */
	
	Encoder_Init(0);
	Encoder_Init(1);
	PWM_config();
	GPIOA_config();
	SysTick_Config(SystemCoreClock/FREQ);
	USART_config(baudrate);
	
	L_error = SETPOINT_L - omega_L_mean;
	R_error = SETPOINT_R - omega_R_mean;
	
	arm_pid_init_f32(&L_PID,1);
	arm_pid_init_f32(&R_PID,1);
	
	while(1)
	{
		if(cmd_ready){
			tokenizer();
			if(!strcmp(tokens[0],"RM")){
				SETPOINT_R = (float)atof(tokens[1]);
				SETPOINT_L = (float)atof(tokens[2]);
				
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
			}else if(!strcmp(tokens[0],"VEL")){
				sprintf(string, "VEL,%.4f,%.4f\r", (double)omega_R_mean, (double)omega_L_mean);
				USART_putString(string);
			}
			cmd_ready = 0;
		}
	}
}


static uint8_t k = 0;
void SysTick_Handler(void){
	//cuenta_L = TIM8->CNT;	
	//cuenta_R = TIM1->CNT;
	//angle_L =  (PI*(float)cuenta)/(CPR-1
	
	angle_L = (PI*(int16_t)(TIM8->CNT))/(CPR-1);
	angle_R = (PI*(int16_t)(TIM1->CNT))/(CPR-1);
	
	
	buffer_L[k++%BLOCKSIZE] = (-1)*(angle_L-angle_L_ant)*FREQ;//velocidad en buffer
	angle_L_ant = angle_L; 
	arm_mean_f32(buffer_L, BLOCKSIZE,&omega_L_mean);	
	L_Motor = arm_pid_f32(&L_PID, L_error);
	L_error = SETPOINT_L - omega_L_mean;
	L_Motor = Power_Verification(&L_Motor);
	changeDir(L_Motor, 1);
	
	buffer_R[k++%BLOCKSIZE] = (-1)*(angle_R-angle_R_ant)*FREQ; //velocidad en buffer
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


void USART3_IRQHandler(void){
	recibiendo = 1;
	volatile uint8_t data ;
	data = USART3->DR;
	if(data != '\r'){
		rx_string[n] = data;
		n++;
		cmd_ready = 0;
	}else{
		n=0;
		cmd_ready = 1;
		recibiendo = 0;
	}
}

void TIM2_IRQHandler(void) {
    // Verificar si la interrupción fue causada por la actualización del contador
    if (TIM2->SR & TIM_SR_UIF) {
        TIM2->SR &= ~TIM_SR_UIF;   // Limpiar el flag de interrupción
				/*if(!recibiendo){
					sprintf(string, "VEL,%.4f,%.4f\r", (double)omega_R_mean, (double)omega_L_mean);
					USART_putString(string);
				}*/
    }
}

void tokenizer(void){
	tokens[0] = strtok(rx_string,"/");
	tokens[1] = strtok(NULL,"/");
	tokens[2] = strtok(NULL,"/");
}
