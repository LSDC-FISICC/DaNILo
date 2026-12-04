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
#define CPR 400                 // quadrature counts per motor-shaft revolution
#define GEAR 2                  // motor shaft -> wheel (secondary 2:1 stage); encoder is on the motor shaft
#define RAD_PER_COUNT (2.0f*PI/(CPR*GEAR))   // wheel angle per encoder count [rad]
// PID gains. Halved on 2026-12-04: the velocity estimate used to be half the wheel speed (both
// moving-average buffers shared one index, so each filled only 8 of its 16 slots). With the true
// speed in the loop, half the gains keep the same closed-loop behaviour.
#define PID_R_KP 0.0625f
#define PID_R_KI 0.0005f
#define PID_L_KP 0.0625f
#define PID_L_KI 0.0005f
#define VEL_LIMIT 6.0f          // wheel speed command limit [rad/s] (the old +-3.0 acted as about +-6)
#define STREAM_DIV 10           // telemetry every STREAM_DIV control ticks (500 Hz / 10 = 50 Hz)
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
