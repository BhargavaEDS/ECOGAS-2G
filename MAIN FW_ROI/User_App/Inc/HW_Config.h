/******************** (C) COPYRIGHT 2018 EDS-INDIA ***********************
* File Name     : HW_Config.h					       	       *
* Author        : DILEEP SINGH                                                 *
* Date          : 24/01/2018                                                   *
* Description   : This file provides all Application hardware Details          *
* Revision	: Rev0                                  		       *
*******************************************************************************/

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __Configure_HW_H
#define __Configure_HW_H



#define BAUD_RATE_COM           115200                                          // RS-232 BAUD RATE 
#define BAUD_RATE_COM2          9600                                            // RS-232 BAUD RATE 

// points to check before making file
// 1. check for SW_Date in this page
// 2. check for SW_Ver  in GPRS.c page
// 3. check for watchdog in configure page
// 4. check for SIM DEFINITION type airtel/voda
// 5. comment IAR DEBUG 
// 6. check for FW_VER as SW_Ver 


// Client Defination
#define HW_Ver          "3.0"
#define HW_DATE_TIME    "2024-10-28 11:39:17"


//#define SW_Date         "2026-10-30 130'466 Byte" //2.0
#define SW_Date         "2026-12-12 130'466 Byte" //2.1


/*-------SERVER --------------*/
#define BSNL_PC            0
//#define DIMTS_PC           1
#define UK                 1     
#define UK_PC              2
#define HP_PC              3
#define NIC_PC             4
#define BSNL_MH            5

/*------- IAR DEBUG ------------*/
////#define DEBUG_ENB

#define APPLICATION_ADDRESS    (uint32_t)0x08006800                             //(uint32_t)0x08006800 (Tysis)//(uint32_t)0x08005000 (Sensorise)
#define CLIENT_ID         "1"
#define TAISYS                                                                  // SENSORISE / IOTVT / TAISYS
#define TAISYS_AB                                                               // VODA_BSNL / AIRTEL_BSNL / TAISYS_AB / TAISYS_VB
#define VENDOR_ID         "EGAS"
#define HEADER_ID         'E'
#define FW_VER            "1.1.14"                                              // also change version number in gprs.c  //2.0.1 is with sensorise Idea BSNL  //2.0.2 is with sensorise Airtel BSNL SMS authentication change
                                                                               
/***************************** HARDWARE MAPING ********************************/
/**************************  USART PIN Definations ****************************/
// USART 3 used for RS-232
#define COM_USART               USART3
#define COM_PORT                GPIOB
#define COM_Tx                  GPIO_Pin_10                                     // USART3(RS-232) TRANSMITTER PIN
#define COM_Rx                  GPIO_Pin_11                                     // USART3(RS-232) RECEIVER PIN

#define COM2_USART              USART6
#define COM2_PORT               GPIOC
#define COM2_Tx                 GPIO_Pin_0                                      // USART3(RS-232) TRANSMITTER PIN
#define COM2_Rx                 GPIO_Pin_1                                      // USART3(RS-232) RECEIVER PIN

/******************************  ON/OFF CONTROL  ******************************/
#define PORT_CHRG               GPIOB
#define PIN_CHRG                GPIO_Pin_7                                      // TO CONTROL CHARGING OF INTERNAL BATTERY 
#define PORT_DEVICE_ON          GPIOB
#define PIN_DEVICE_ON           GPIO_Pin_9                                      // TO ENABLE/DISABLE VEHICLE POWER SUPPLY
#define PORT_PL                 GPIOB
#define PIN_PL                  GPIO_Pin_2

#define PORT_BON                GPIOB
#define PIN_BON                 GPIO_Pin_8
#define PORT_STTS               GPIOD
#define PIN_STTS                GPIO_Pin_2

/******************************  DIGITAL INPUTS  ******************************/
#define PORT_IGN                GPIOC
#define PIN_IGN                 GPIO_Pin_3                                      // TO SENSE VEHICLE IGINITION STATUS 
#define PORT_DIN1               GPIOC                                      
#define PIN_DIN1                GPIO_Pin_10                                     // TO SENSE DIGITAL INPUT 1
#define PORT_DIN2               GPIOC
#define PIN_DIN2                GPIO_Pin_5                                      // TO SENSE DIGITAL INPUT 2
#define PORT_DIN3               GPIOC
#define PIN_DIN3                GPIO_Pin_4                                      // TO SENSE DIGITAL INPUT 4
#define PORT_BATT               GPIOA
#define PIN_BATT                GPIO_Pin_1                                      // TO SENSE EXTERNAL POWER SUPPLY 
/******************************  ANALOG INPUTS  ******************************/
#define PIN_TEMP                GPIO_Pin_4                                      // TO SENSE LDR
#define PIN_IBV                 GPIO_Pin_5                                      // TO SENSE INTERNAL BATTERY VOLTAGE
#define PIN_AIN1                GPIO_Pin_6                                      // TO SENSE ANALOG INPUT 1
#define PIN_AIN2                GPIO_Pin_7                                      // TO SENSE ANALOG INPUT 3
#define PORT_ANALOG             GPIOA                                           // ANALOG INPUT PORT
#define PIN_EBV                 GPIO_Pin_0                                      // TO SENSE EXTERNAL BATTERY VOLTAGE
#define PORT_EBV                GPIOB                                           // TO SENSE EXTERNAL BATTERY VOLTAGE
#define PIN_PB                  GPIO_Pin_1
#define PORT_PB                 GPIOB
/***************************** DIGITAL OUTPUT *********************************/
#define PIN_DOUT2               GPIO_Pin_8                                      // TO CONTROL DIGITAL OUTPUT 1 HIGH/LOW
#define PIN_DOUT1               GPIO_Pin_9                                      // TO CONTROL DIGITAL OUTPUT 2 HIGH/LOW
#define PORT_DOUT               GPIOC                                           // DIGITAL OUTPUT PORT


/*------------- RESERVED PINS FOR FUTURE -------------------------------------*/
#define PORT_DTR                GPIOC
#define PIN_DTR                 GPIO_Pin_2

#define PORT_RI                 GPIOA
#define PIN_RI                  GPIO_Pin_8

/******************************************************************************/

#define IS_BIT_SET(REG, BIT)         (((REG) & (BIT)) != RESET)
#define IS_BIT_CLR(REG, BIT)         (((REG) & (BIT)) == RESET)

#endif