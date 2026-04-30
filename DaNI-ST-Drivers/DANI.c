#include "stm32f4xx.h"  
#include "DANI.h"

TIM_TypeDef *encoder[] = {TIM1, TIM8};


void Encoder_Init(uint8_t motor){
	switch(motor){
		case 0:{
			RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;//CLK TIM1
			RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;//CLK GPIOA
			GPIOA->MODER |= GPIO_MODER_MODER8_1 + GPIO_MODER_MODER9_1;//PA8 Alternate Mode //PA9 Alternate Mode
			GPIOA->AFR[1]|= GPIO_AFRH_AFSEL8_0 + GPIO_AFRH_AFSEL9_0;//AF1 TIMCH1 PA8-Verde//AF1 TIMCH1 PA9-Amarillo
			
		}break;
		case 1:{
			RCC->APB2ENR |= RCC_APB2ENR_TIM8EN;//CLK TIM8
			RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN;//CLK GPIOC
			GPIOC->MODER |= GPIO_MODER_MODER6_1 + GPIO_MODER_MODER7_1;//PC6 Alternate Mode //PC7 Alternate Mode
			GPIOC->AFR[0]|= GPIO_AFRL_AFSEL6_0+GPIO_AFRL_AFSEL6_1 + GPIO_AFRL_AFSEL7_0+GPIO_AFRL_AFSEL7_1;//AF3 TIMCH1 Pc6-Amarillo //AF3 TIMCH1 PC7-Verde
		}break;
	}
	
	encoder[motor]->CCMR1 |= TIM_CCMR1_CC1S_0 + TIM_CCMR1_CC2S_0;// IC1 -> TI1, IC2 -> TI2
	encoder[motor]->CCER &= ~(TIM_CCER_CC2P + TIM_CCER_CC2NP + TIM_CCER_CC1P + TIM_CCER_CC1NP); // Polarity and filter
	encoder[motor]->SMCR |= TIM_SMCR_SMS_0+TIM_SMCR_SMS_1;// SMS <- 011, active on, both edges
	encoder[motor]->CR1 |= TIM_CR1_CEN;  // Counter enable	
}

void changeDir(float dir, uint8_t motor){
	switch(motor){
		case 0:{
			if(dir>0){ 
				TIM3->CCR2 = (uint32_t)(CUENTAS*dir); //PA7
				GPIOA->ODR &= ~(GPIO_ODR_OD3);				//PA3
			}else{
				TIM3->CCR2 = (uint32_t)(-CUENTAS*dir); 
				GPIOA->ODR |= (GPIO_ODR_OD3);
			}
		}break;
		
		case 1:{
			if(dir>0){
				TIM3->CCR1 = (uint32_t)(CUENTAS*dir); //PA6
				GPIOA->ODR &= ~(GPIO_ODR_OD0);				//PA0
			}else{
				TIM3->CCR1 = (uint32_t)(-CUENTAS*dir); 
				GPIOA->ODR |= (GPIO_ODR_OD0);
			}
		}break;
	}
}


void PWM_config(void){
	RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;//Habilito el reloj para el TIM3
	RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
	
	
	GPIOA->MODER |= GPIO_MODER_MODER6_1 + GPIO_MODER_MODER7_1; //PA6 Alternate Mode //PA7 Alternate Mode
	GPIOA->AFR[0] |= GPIO_AFRL_AFSEL6_1 + GPIO_AFRL_AFSEL7_1;  //AF2 TIMCH1 PA6     //AF2 TIMCH1 PA7
	
	TIM3->PSC = 3; //16MHz/(3+1) = 4MHz
	TIM3->ARR = (SystemCoreClock/4)/1000 - 1; // fclocl/fdeseada = 3999
	
	TIM3->CCR1 = 0; //DutyCycle 0%
	TIM3->CCR2 = 0; //DutyCycle 0% 
	
	
	//Canal 1
	TIM3->CCMR1 |= TIM_CCMR1_OC1M_1+TIM_CCMR1_OC1M_2 + TIM_CCMR1_OC1PE;// PWM MODE 1 Preload Enable
	//Canal 2
	TIM3->CCMR1 |= TIM_CCMR1_OC2M_1 + TIM_CCMR1_OC2M_2 + TIM_CCMR1_OC2PE; // PWM MODE 1 Preload Enable
	TIM3->CR1 |= TIM_CR1_ARPE + TIM_CR1_CEN; //Active cuenta y autoreload
	TIM3->EGR |= TIM_EGR_UG;// Reinicio cuentas
	TIM3->CCER |= TIM_CCER_CC1E + TIM_CCER_CC2E; //CC1 enable //CC2 enable
	TIM3->BDTR |= TIM_BDTR_MOE; // Habilitar salida principal
}

void GPIOA_config(void){
	RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
	GPIOA->MODER |= GPIO_MODER_MODER0_0 + GPIO_MODER_MODER3_0; //PA0 - Motor 2 / PA3 - Motor 1
}

void USART_config(uint32_t baudrate){
	RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;						//Clock Enbale GPIOB
	RCC->APB1ENR |= RCC_APB1ENR_USART3EN;					//Clock Enbale USART3

	GPIOB->MODER |= GPIO_MODER_MODER10_1 + GPIO_MODER_MODER11_1;				//Alternate Function PB10 - PB11
	GPIOB->AFR[1] |= GPIO_AFRH_AFSEL10_0+GPIO_AFRH_AFSEL10_1+GPIO_AFRH_AFSEL10_2;//PB10 as TX3
	GPIOB->AFR[1] |= GPIO_AFRH_AFSEL11_0+GPIO_AFRH_AFSEL11_1+GPIO_AFRH_AFSEL11_2;//PB11 as RX3
	
	USART3->BRR = (uint32_t)(SystemCoreClock/baudrate);  //round(16MHz/115200)
	USART3->CR1 |= USART_CR1_TE + USART_CR1_RE;					// Habiliar recepcion y transmision
	USART3->CR1 |= USART_CR1_RXNEIE;										// Interrupción recepcion
	USART3->CR1 |= USART_CR1_UE;												// Habilitar modulo UART (puerto serial)
	
	NVIC_EnableIRQ(USART3_IRQn);
}

void USART_Send(char c){
	while(!(USART3->SR & USART_SR_TC));
	USART3->DR = c;
}

void USART_putString(char * string){
	while(*string){
		USART_Send(*string);
		string++;
	}
}

float Power_Verification(float * pid){
	if(*pid>=0.0f){
		if(*pid>1.0f) return 1.0f;
		else if(*pid<0.20f) return 0.0f;
		else return *pid;
	}
	else{
		if(*pid<-1.0f) return -1.0f;
		else if(*pid>-0.20f) return 0.0f;
		else return *pid;
	}
}

////
void Timer2_Init(void) {
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    TIM2->PSC = 15;      // Prescaler = 15
    TIM2->ARR = 9999;     // Autoreload = 9999
    TIM2->DIER |= TIM_DIER_UIE;   // Enable interrupt on update (UIE)
    TIM2->CR1 |= TIM_CR1_CEN;     // Habilitar el contador
    NVIC_EnableIRQ(TIM2_IRQn);
}

void USART7_config(uint32_t baudrate){					
	RCC->AHB1ENR |= RCC_AHB1ENR_GPIOEEN;					//Clock Enbale GPIOE
	RCC->APB1ENR |= RCC_APB1ENR_USART3EN;					//Clock Enbale USART3

	GPIOE->MODER |= GPIO_MODER_MODER10_1 + GPIO_MODER_MODER11_1;				//Alternate Function PB10 - PB11
	GPIOB->AFR[1] |= GPIO_AFRH_AFSEL10_0+GPIO_AFRH_AFSEL10_1+GPIO_AFRH_AFSEL10_2;//PE8 as TX7
	
	USART3->BRR = (uint32_t)(SystemCoreClock/baudrate);  //round(16MHz/115200)
	USART3->CR1 |= USART_CR1_TE + USART_CR1_RE;					// Habiliar recepcion y transmision
	USART3->CR1 |= USART_CR1_RXNEIE;										// Interrupción recepcion
	USART3->CR1 |= USART_CR1_UE;												// Habilitar modulo UART (puerto serial)
	
	NVIC_EnableIRQ(USART3_IRQn);
}

////



