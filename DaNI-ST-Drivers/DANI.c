#include "stm32f4xx.h"
#include "DANI.h"

TIM_TypeDef *encoder[] = {TIM1, TIM8};


// Configure quadrature encoder interface for the given motor (0 = right/TIM1, 1 = left/TIM8).
void Encoder_Init(uint8_t motor) {
	switch (motor) {
		case 0:
			// TIM1 and GPIOA clocks
			RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
			RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
			// PA8, PA9 → Alternate Function (AF1 = TIM1_CH1/CH2)
			GPIOA->MODER |= GPIO_MODER_MODER8_1 + GPIO_MODER_MODER9_1;
			GPIOA->AFR[1] |= GPIO_AFRH_AFSEL8_0 + GPIO_AFRH_AFSEL9_0; // PA8-Green, PA9-Yellow
			break;

		case 1:
			// TIM8 and GPIOC clocks
			RCC->APB2ENR |= RCC_APB2ENR_TIM8EN;
			RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN;
			// PC6, PC7 → Alternate Function (AF3 = TIM8_CH1/CH2)
			GPIOC->MODER |= GPIO_MODER_MODER6_1 + GPIO_MODER_MODER7_1;
			GPIOC->AFR[0] |= GPIO_AFRL_AFSEL6_0 + GPIO_AFRL_AFSEL6_1
			               + GPIO_AFRL_AFSEL7_0 + GPIO_AFRL_AFSEL7_1; // PC6-Yellow, PC7-Green
			break;
	}

	// Encoder mode: IC1→TI1, IC2→TI2
	encoder[motor]->CCMR1 |= TIM_CCMR1_CC1S_0 + TIM_CCMR1_CC2S_0;
	// Non-inverted polarity on both channels
	encoder[motor]->CCER  &= ~(TIM_CCER_CC1P | TIM_CCER_CC1NP | TIM_CCER_CC2P | TIM_CCER_CC2NP);
	// SMS = 011: encoder mode 3 (count on both edges)
	encoder[motor]->SMCR  |= TIM_SMCR_SMS_0 + TIM_SMCR_SMS_1;
	// Enable counter
	encoder[motor]->CR1   |= TIM_CR1_CEN;
}


// Set PWM duty cycle and direction for the given motor.
// dir > 0: forward, dir < 0: backward. |dir| is normalized to [0, 1].
void changeDir(float dir, uint8_t motor) {
	switch (motor) {
		case 0:
			if (dir > 0) {
				TIM3->CCR2 = (uint32_t)(COUNTS * dir);  // PWM on PA7
				GPIOA->ODR &= ~(GPIO_ODR_OD3);          // Direction low on PA3
			} else {
				TIM3->CCR2 = (uint32_t)(-COUNTS * dir);
				GPIOA->ODR |= (GPIO_ODR_OD3);
			}
			break;

		case 1:
			if (dir > 0) {
				TIM3->CCR1 = (uint32_t)(COUNTS * dir);  // PWM on PA6
				GPIOA->ODR &= ~(GPIO_ODR_OD0);          // Direction low on PA0
			} else {
				TIM3->CCR1 = (uint32_t)(-COUNTS * dir);
				GPIOA->ODR |= (GPIO_ODR_OD0);
			}
			break;
	}
}


// Configure TIM3 in PWM mode 1 on PA6 (CH1) and PA7 (CH2) at 1 kHz.
void PWM_config(void) {
	// Enable TIM3 and GPIOA clocks
	RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;
	RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;

	// PA6, PA7 → Alternate Function (AF2 = TIM3_CH1/CH2)
	GPIOA->MODER |= GPIO_MODER_MODER6_1 + GPIO_MODER_MODER7_1;
	GPIOA->AFR[0] |= GPIO_AFRL_AFSEL6_1 + GPIO_AFRL_AFSEL7_1;

	// 16 MHz / (PSC+1) = 4 MHz; ARR → 1 kHz PWM
	TIM3->PSC = 3;
	TIM3->ARR = (SystemCoreClock / 4) / 1000 - 1; // = 3999

	// Duty cycle starts at 0%
	TIM3->CCR1 = 0;
	TIM3->CCR2 = 0;

	// Channel 1: PWM mode 1, preload enable
	TIM3->CCMR1 |= TIM_CCMR1_OC1M_1 + TIM_CCMR1_OC1M_2 + TIM_CCMR1_OC1PE;
	// Channel 2: PWM mode 1, preload enable
	TIM3->CCMR1 |= TIM_CCMR1_OC2M_1 + TIM_CCMR1_OC2M_2 + TIM_CCMR1_OC2PE;

	TIM3->CR1  |= TIM_CR1_ARPE + TIM_CR1_CEN; // Auto-reload preload, enable counter
	TIM3->EGR  |= TIM_EGR_UG;                 // Generate update event to load registers
	TIM3->CCER |= TIM_CCER_CC1E + TIM_CCER_CC2E; // Enable CH1 and CH2 outputs
	TIM3->BDTR |= TIM_BDTR_MOE;               // Enable main output
}


// Configure PA0 and PA3 as GPIO outputs for motor direction control.
void GPIOA_config(void) {
	RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
	// PA0 → direction Motor 1 / PA3 → direction Motor 0
	GPIOA->MODER |= GPIO_MODER_MODER0_0 + GPIO_MODER_MODER3_0;
}


// Configure USART3 on PB10 (TX) / PB11 (RX) at the given baud rate with RX interrupt.
void USART_config(uint32_t baudrate) {
	// Enable GPIOB and USART3 clocks
	RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
	RCC->APB1ENR |= RCC_APB1ENR_USART3EN;

	// PB10 (TX3), PB11 (RX3) → Alternate Function (AF7 = USART3)
	GPIOB->MODER  |= GPIO_MODER_MODER10_1 + GPIO_MODER_MODER11_1;
	GPIOB->AFR[1] |= GPIO_AFRH_AFSEL10_0 + GPIO_AFRH_AFSEL10_1 + GPIO_AFRH_AFSEL10_2; // PB10 as TX3
	GPIOB->AFR[1] |= GPIO_AFRH_AFSEL11_0 + GPIO_AFRH_AFSEL11_1 + GPIO_AFRH_AFSEL11_2; // PB11 as RX3

	USART3->BRR  = (uint32_t)(SystemCoreClock / baudrate); // Baud rate divisor
	USART3->CR1 |= USART_CR1_TE + USART_CR1_RE;           // Enable TX and RX
	USART3->CR1 |= USART_CR1_RXNEIE;                      // RX not-empty interrupt
	USART3->CR1 |= USART_CR1_UE;                          // Enable USART

	NVIC_EnableIRQ(USART3_IRQn);
}


// Transmit a single character over USART3 (blocking until the previous transfer completes).
void USART_Send(char c) {
	while (!(USART3->SR & USART_SR_TC));
	USART3->DR = c;
}


// Transmit a null-terminated string over USART3.
void USART_putString(char *string) {
	while (*string) {
		USART_Send(*string);
		string++;
	}
}


// Clamp the PID output to [-1, 1] and apply a deadband around zero (|x| < 0.20 → 0).
float Power_Verification(float *pid) {
	if (*pid >= 0.0f) {
		if (*pid > 1.0f)    return  1.0f;
		if (*pid < 0.20f)   return  0.0f;
		return *pid;
	} else {
		if (*pid < -1.0f)   return -1.0f;
		if (*pid > -0.20f)  return  0.0f;
		return *pid;
	}
}


// Initialize TIM2 to fire an update interrupt at 100 Hz (used for periodic telemetry).
void Timer2_Init(void) {
	RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
	TIM2->PSC  = 15;    // 16 MHz / (15+1) = 1 MHz tick
	TIM2->ARR  = 9999;  // 1 MHz / 10000 = 100 Hz overflow
	TIM2->DIER |= TIM_DIER_UIE; // Update interrupt enable
	TIM2->CR1  |= TIM_CR1_CEN;  // Enable counter
	NVIC_EnableIRQ(TIM2_IRQn);
}


// Configure USART7 on PE10 (TX) / PE11 (RX) at the given baud rate with RX interrupt.
void USART7_config(uint32_t baudrate) {
	// Enable GPIOE and USART3 clocks
	RCC->AHB1ENR |= RCC_AHB1ENR_GPIOEEN;
	RCC->APB1ENR |= RCC_APB1ENR_USART3EN;

	// PE10, PE11 → Alternate Function
	GPIOE->MODER  |= GPIO_MODER_MODER10_1 + GPIO_MODER_MODER11_1;
	GPIOB->AFR[1] |= GPIO_AFRH_AFSEL10_0 + GPIO_AFRH_AFSEL10_1 + GPIO_AFRH_AFSEL10_2; // PE8 as TX7

	USART3->BRR  = (uint32_t)(SystemCoreClock / baudrate); // Baud rate divisor
	USART3->CR1 |= USART_CR1_TE + USART_CR1_RE;           // Enable TX and RX
	USART3->CR1 |= USART_CR1_RXNEIE;                      // RX not-empty interrupt
	USART3->CR1 |= USART_CR1_UE;                          // Enable USART

	NVIC_EnableIRQ(USART3_IRQn);
}
