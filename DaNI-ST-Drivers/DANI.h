#ifndef __DANI_H__
#define __DANI_H__

#include "stm32f4xx.h"                 // Device header
#include "arm_math.h"                  // CMSIS:DSP&&Source
#include <stdio.h>
#include <stdlib.h>

#define FORWARD     1
#define BACKWARD   -1
#define FREQ 500
#define	PI	3.14159265358979f
#define BLOCKSIZE 16
#define PPR 100
#define CPR 400
#define PID_R_KP 0.125f
#define PID_R_KI 0.001f
#define PID_L_KP 0.125f
#define PID_L_KI 0.001f
#define COUNTS   3999


void Encoder_Init(uint8_t motor);
void changeDir(float dir, uint8_t motor);
void PWM_config(void);
void GPIOA_config(void);
void USART_config(uint32_t baudrate);
void USART7_config(uint32_t baudrate);
void USART_Send(char c);
void USART_putString(char * string);
float Power_Verification(float * pid);
void Timer2_Init(void);

#endif
