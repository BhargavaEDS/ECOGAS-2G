/******************** (C) COPYRIGHT 2018 EDS-INDIA *****************************
* File Name     : Configure_STM32.h				 	       *
* Author        : DILEEP SINGH                                                 *
* Date          : 24/01/2018                                                   *
* Description   : This page contains all config function declaration           *
* Revision	: Rev0                                                         *
*******************************************************************************/
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __Configure_CPU_H
#define __Configure_CPU_H

void INIT_SYSTEM(void);
void MCU_STNDBY(void);
void INIT_LSI(void);
void Enable_Alarm(void);

static void INIT_BKP(void);                                                            // RTC BACKUP REGISTER 
static void INIT_GPIO(void);                                                    // GPIO FUNCTION
static void INIT_ADC(void);                                                     // ADC FINCTION
static void INIT_NVIC(void);                                                    // INTERRUPT CONTROL FUCNTION
static void INIT_SysTick(void);                                                 // SYSTICK TIMER FUNCTION
static void INIT_USART(void);                                                   // USART FUNCTION
static void INIT_IWDG(void);                                                    // INDEPENDENT WATCH DOG FUNCTION
static void INIT_EXTI(void);
static void INIT_CAN(void);


#define ADC1_DR_Address   0x40012440                                            // ADC 1 DATA REGISTER ADDRESS 


/*---------- VARIABLES -------------------------------------------------------*/
typedef void (*pFunction)(void);
static pFunction Jump_To_IAP;
static uint32_t JumpAddress;                                                           // JUMP ADDRESS TO JUST BETWEEN IAP OR MAIN PROGRAM


#endif