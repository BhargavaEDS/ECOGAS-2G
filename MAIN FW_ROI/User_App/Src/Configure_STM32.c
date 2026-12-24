/******************** (C) COPYRIGHT 2018 EDS-INDIA *****************************
* File Name     : Configure_STM32.c					       *
* Author        : DILEEP SINIGH                                                *
* Date          : 24/01/2018                                                   *
* Description   : This file Configures the STM32 Microcontroller & Periferals  *
* Revision	: Rev0						               *
*******************************************************************************/
#include "Main.h"
#include "Configure_STM32.h"							// CONFIGURE CPU AS PER APPLICATION	

__IO uint32_t LsiFreq = 0;
__IO uint32_t CaptureNumber = 0, PeriodValue = 0;

static uint32_t GetLSIFrequency(void);

extern void INIT_USART_GPRS(void);

FlagStatus
Flag_DeepSleep;

uint8_t
Wake_Mode;


__no_init extern FlagStatus
Flag_TxENB,
Flag_LogIn,
Flag_Debug_GNSS,
Flag_Debug_GPRS;


void GPIO_INIT(uint16_t PIN);
void New_Function(void);
/*******************************************************************************
* Function Name  : INIT_BKP
* Description    : Initialize the BACK UP DOMAIN
* Input          : None
* Output         : None
* Return         : None
*******************************************************************************/
static void INIT_BKP(void)                                                             
{
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_PWR, ENABLE);                           // BACKUP DOMAIN POWER ENABLE  
  
  PWR_BackupAccessCmd(ENABLE);                                                  // ALLOW TO ACCESS BACKUP DOMAIN RTC REGISTER

  
}
/*******************************************************************************
* Function Name  : INIT_GPIO
* Description    : Initialize the GPIO Registers
* Input          : None
* Output         : None
* Return         : None
*******************************************************************************/
static void INIT_GPIO(void)
{
  GPIO_InitTypeDef        GPIO_InitStructure;
  
  /*----- GPIO PERIPHERAL CLOCK ENABLE ---------------------------------------*/
  RCC_AHBPeriphClockCmd(RCC_AHBPeriph_GPIOA | RCC_AHBPeriph_GPIOB | RCC_AHBPeriph_GPIOC | RCC_AHBPeriph_GPIOD, ENABLE);
  
  /*----- DISABLE PERIFERAL RESET FOR GPIO -----------------------------------*/ 
  RCC_AHBPeriphResetCmd(RCC_AHBPeriph_GPIOA | RCC_AHBPeriph_GPIOB | RCC_AHBPeriph_GPIOC | RCC_AHBPeriph_GPIOD,DISABLE);

  /*----- DEFAULT STATE INITIALIZE -------------------------------------------*/
  GPIO_DeInit(GPIOA);                                                           // RESET GPIOA TO DEFAULT STATE  
  GPIO_DeInit(GPIOB);                                                           // RESET GPIOB TO DEFAULT STATE  
  GPIO_DeInit(GPIOC);                                                           // RESET GPIOC TO DEFAULT STATE  
  GPIO_DeInit(GPIOD);
 /*----- CONFIGURE GPIO PIN SPEED -------------------------------------------*/ 
   GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
   
 /*----- CONFIGURE GPIO PIN MODE --------------------------------------------*/
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
  
 
  /*----- CONFIGURE STATUS LED & DEVICE ON/OFF -------------------------------*/ 
  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
  GPIO_InitStructure.GPIO_Pin = PIN_DEVICE_ON; GPIO_Init(PORT_DEVICE_ON, &GPIO_InitStructure);
  REG_LM2576(ENABLE);                                                                     // 4.5 VOLT REGULATOR IN OPERATION 
  
  GPIO_InitStructure.GPIO_Pin = PIN_PL;GPIO_Init(PORT_PL, &GPIO_InitStructure);
  PL_OFF;                                                                        // PANIC LED SWITCHED ON 
      
  GPIO_InitStructure.GPIO_Pin = PIN_DTR;GPIO_Init(PORT_DTR, &GPIO_InitStructure);
  DTR_RST;
 
  
    
  /*----- CONFIGURE FOR DIGITAL OUTPUT ---------------------------------------*/
  GPIO_InitStructure.GPIO_Pin = PIN_DOUT1 | PIN_DOUT2;
  GPIO_Init(PORT_DOUT, &GPIO_InitStructure);
  

  //GPIO_InitStructure.GPIO_Pin =  PIN_BON; GPIO_Init(PORT_BON, &GPIO_InitStructure);
  IB_ENB;
  GPIO_InitStructure.GPIO_Pin =  PIN_CHRG; GPIO_Init(PORT_CHRG, &GPIO_InitStructure);
  CHRG_OFF;
  GPIO_InitStructure.GPIO_Pin =  PIN_STTS; GPIO_Init(PORT_STTS, &GPIO_InitStructure);  
   

    
  /*----- ON/OFF CONTROL GPS, GPRS, DEVICE -----------------------------------*/
  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
  GPIO_InitStructure.GPIO_Pin = PIN_GNSS_WKP;GPIO_Init(PORT_GNSS_WKP, &GPIO_InitStructure);
  
  GPIO_InitStructure.GPIO_OType = GPIO_OType_OD;
  GPIO_InitStructure.GPIO_Pin = PIN_GNSS;GPIO_Init(PORT_GNSS, &GPIO_InitStructure);
  MODULE_L89(DISABLE);GNSS_RUN;                                                 // GNSS OFF
  GPIO_InitStructure.GPIO_Pin = PIN_GPRS;GPIO_Init(PORT_GPRS, &GPIO_InitStructure);
  MODULE_M66(DISABLE); //already                                                                    
  

  
  
 
  /*----- CONFIGURE FOR DIGITAL INPUTS ---------------------------------------*/ 
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;                                  // MODE INPUT PULL UP
  
  GPIO_InitStructure.GPIO_Pin = PIN_DIN1;                            // DIGITAL INPUT 1 & 2 SENSE
  GPIO_Init(PORT_DIN1, &GPIO_InitStructure);
 
  GPIO_InitStructure.GPIO_Pin = PIN_DIN2;                            // DIGITAL INPUT 1 & 2 SENSE
  GPIO_Init(PORT_DIN2, &GPIO_InitStructure);
 
  GPIO_InitStructure.GPIO_Pin = PIN_DIN3;                                       // DIGITAL INPUT 3  SENSE
  GPIO_Init(PORT_DIN3, &GPIO_InitStructure);
  
  GPIO_InitStructure.GPIO_Pin = PIN_BATT;
  GPIO_Init(PORT_BATT, &GPIO_InitStructure);                                    // VEHICLE BATTERY SENSE


  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;                              // MODE INPUT OPEN DRAIN
  GPIO_InitStructure.GPIO_Pin = PIN_IGN;                                        // IGNITION SENSE 
  GPIO_Init(PORT_IGN, &GPIO_InitStructure); 
  
  GPIO_InitStructure.GPIO_Pin = PIN_RI;
  GPIO_Init(PORT_RI, &GPIO_InitStructure);
    

}
/*******************************************************************************
* Function Name  : INIT_ADC
* Description    : Initialize the ADC Along with DMA
* Input          : None
* Output         : None
* Return         : None
*******************************************************************************/
static void INIT_ADC(void)
{
  ADC_InitTypeDef ADC_InitStructure;
  DMA_InitTypeDef DMA_InitStructure;
  GPIO_InitTypeDef GPIO_InitStructure;
  
  /*---------- GPIO CLOCK ENABLE ---------------------------------------------*/
  RCC_AHBPeriphClockCmd(RCC_AHBPeriph_GPIOA | RCC_AHBPeriph_GPIOB, ENABLE);     // ENABLE GPIO CLOCK 
  
  /*---------- DMA1 CLOCK ENABLE ---------------------------------------------*/
  RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1 , ENABLE);                           // ENABLE DMA FOR ADC 

  /*---------- ADC1 PERIPHERAL CLOCK ENABLE ----------------------------------*/
  RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC1, ENABLE);                          // ENABLE ADC
  
  /*---------- CONFIGURE ANALOG PINS -----------------------------------------*/
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AN;                                  
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL ;
  
  GPIO_InitStructure.GPIO_Pin = PIN_TEMP | PIN_IBV | PIN_AIN1 | PIN_AIN2;       // ANALOG PINS FOR LDR, INTERNAL BATTERY , ANALOG 1 & ANALOG 2 SENSE 
  GPIO_Init(PORT_ANALOG, &GPIO_InitStructure); 
  
  GPIO_InitStructure.GPIO_Pin = PIN_EBV | PIN_PB;GPIO_Init(GPIOB, &GPIO_InitStructure);// ANALOG PIN FOR EXTERNAL BATTERY SENSE 
  
  /*---------- DMA1 CHANNEL1 CONFIGURATION -----------------------------------*/
  DMA_DeInit(DMA1_Channel1);                                                    // DE-INITIALIZE DMA CHANNEL 1
  DMA_InitStructure.DMA_PeripheralBaseAddr = (uint32_t)ADC1_DR_Address;         // ADC DATA REGISTER VALUE 
  DMA_InitStructure.DMA_MemoryBaseAddr     = (uint32_t)ADCConvertedValue;       // DESTINATION BUFFER TO STORE CONVERTED VALUES 
  DMA_InitStructure.DMA_DIR                = DMA_DIR_PeripheralSRC;             // PERIPHERAL IS SOURCE 
  DMA_InitStructure.DMA_BufferSize         = 6;                                 // NUMBER OF CHANNELS IS 5 
  DMA_InitStructure.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;         // NO AUTO-INCREMENT IN PERIPHERAL ADDRESS
  DMA_InitStructure.DMA_MemoryInc          = DMA_MemoryInc_Enable;              // AUTO-INCREMENT IN MEMORY ADDRESS  
  DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;   // PERIPHERAL DATA SIZE IS HALF WORD 
  DMA_InitStructure.DMA_MemoryDataSize     = DMA_MemoryDataSize_HalfWord;       // DMA MEMORY DATA SIZE IS HALF WORD 
  DMA_InitStructure.DMA_Mode               = DMA_Mode_Circular;                 // DATA FILL IN CIRCULAR MODE 
  DMA_InitStructure.DMA_Priority           = DMA_Priority_Medium;               // DMA PRIORITY MEDIUM 
  DMA_InitStructure.DMA_M2M                = DMA_M2M_Disable;                   // MEMORY TO MEMORY DISABLE 
  DMA_Init(DMA1_Channel1, &DMA_InitStructure);                                  // INITIALIZE DMA CHANNEL 1
  
  /*---------- ENABLE DMA1 CHANNEL1 ------------------------------------------*/
  DMA_Cmd(DMA1_Channel1, ENABLE);                                               // ENABLE DMA1 CHANNEL 1
   
  
  
  /*---------- ADC1 CONFIGURATION --------------------------------------------*/
  ADC_DeInit(ADC1);                                                             // RESET TO DEFAULT STATE ADC 1   
  ADC_StructInit(&ADC_InitStructure);
  
  /*---------- CONFIGURE ADC1 IN CONTINUOUS SCAN MODE IN 12 BIT RESOLUTION ---*/
  ADC_InitStructure.ADC_Resolution = ADC_Resolution_12b;                        // SET 12 BIT RESOLUTION 
  ADC_InitStructure.ADC_ContinuousConvMode = ENABLE;                            // CONTINUOUS CONVERSION MODE ENABLE 
  ADC_InitStructure.ADC_ExternalTrigConvEdge = ADC_ExternalTrigConvEdge_None;   // EXTERNAL TRIGGER CONVERSION EDGE NONE  
  ADC_InitStructure.ADC_DataAlign = ADC_DataAlign_Right;                        // DATA ALIGNMENT TO RIGHT 
  ADC_InitStructure.ADC_ScanDirection = ADC_ScanDirection_Upward;               // SCAN DIRECTION 
  ADC_Init(ADC1, &ADC_InitStructure);                                           // INITIALIZE ADC1
  
  /*---------- ADC1 REGULAR CHANNELS CONFIGURATIONS --------------------------*/ 
  /*----------------------------------------------------------------------------
    CHANNEL 0 => LDR FOR TAMPER SENSE
    CHANNEL 1 => INTERNAL BATTERY VOLTAGE SENSE 
    CHANNEL 4 => ANALOG 1 SENSE 
    CHANNEL 5 => ANALOG 2 SENSE 
    CHANNEL 8 => EXTERNAL/ VEHICLE BATTERY VOLTAGE SENSE 
    CHANNEL 9 => PANIC BUTTON  VOLTAGE SENSE 
  ----------------------------------------------------------------------------*/
  ADC_ChannelConfig(ADC1, (ADC_Channel_4 | ADC_Channel_5 | ADC_Channel_6 | ADC_Channel_7 | ADC_Channel_8 | ADC_Channel_9), ADC_SampleTime_239_5Cycles);           
  
  
  
//  /*------------------ SET DATA FOR ADC INTERRUPT ----------------------------*/
//  /* Analog watchdog config ******************************************/
//  /* Configure the ADC Thresholds between 1.5V and 2.5V (1861, 3102) */
//  ADC_AnalogWatchdogThresholdsConfig(ADC1, 4095, 2500);                         // LDR
//
//  /* Enable the ADC1 single channel  */
//  ADC_AnalogWatchdogSingleChannelCmd(ADC1, ENABLE);
//  
//  ADC_OverrunModeCmd(ADC1, ENABLE);
//  /* Enable the ADC1 analog watchdog */
//  ADC_AnalogWatchdogCmd(ADC1,ENABLE);
//  
//  /* Select a single ADC1 channel 4 */
//
//  ADC_AnalogWatchdogSingleChannelConfig(ADC1, ADC_AnalogWatchdog_Channel_4);
//   
//  /* Enable AWD interrupt */
//  ADC_ITConfig(ADC1, ADC_IT_AWD, ENABLE);
//  
//  /* Configure and enable ADC1 interrupt */
//  NVIC_InitStructure.NVIC_IRQChannel = ADC1_COMP_IRQn;
//  NVIC_InitStructure.NVIC_IRQChannelPriority = 0;
//  NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
//  NVIC_Init(&NVIC_InitStructure);
  
  
  /*---------- ADC CALIBRATION -----------------------------------------------*/
  ADC_GetCalibrationFactor(ADC1);                                               // GET CALIBRATION FACTOR 
  
  /*---------- ADC DMA REQUEST IN CIRCULAR MODE ------------------------------*/
  ADC_DMARequestModeConfig(ADC1, ADC_DMAMode_Circular);                         // ADC_DMA REQUEST MODE CIRCULAR
  
  /*---------- ENABLE ADC DMA ------------------------------------------------*/
  ADC_DMACmd(ADC1, ENABLE);                                                     // ADC DMA ENABLE 
  
  /*---------- ENABLE ADC PERIPHERAL -----------------------------------------*/
  ADC_Cmd(ADC1, ENABLE);                                                        // ADC1 ENABLE    
  
  /*---------- WAIT THE ADC READY FLAG ---------------------------------------*/
  while(!ADC_GetFlagStatus(ADC1, ADC_FLAG_ADRDY));                              // WAIT UNTILL ADC GET READY  
  
  /*---------- ADC1 REGULAR SOFTWARE START CONVERSION ------------------------*/ 
  ADC_StartOfConversion(ADC1);                                                  // CONVERSION START 
}
/*******************************************************************************
* Function Name  : INIT_NVIC
* Description    : Initialize the Usarts 
* Input          : None
* Output         : None
* Return         : None
*******************************************************************************/
static void INIT_NVIC(void)
 {
   
   NVIC_InitTypeDef             NVIC_InitStructure;

  /*----- SET THE VECTOR TABLE BASE LOCATION AT 0x08000000 -------------------*/
  //NVIC_SetVectorTable(NVIC_VectTab_FLASH,0x08000000);				// VECTOR TABLE IN FLASH NOT AVAILABLE IN M0

  /*----- ENABLE USART1 INTERRUPT - GPRS/GSM ---------------------------------*/
  NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;             // USART 1 INTERRUPT 			
  NVIC_InitStructure.NVIC_IRQChannelPriority = 1;				// SUB GROUP PRIORITY 
  NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;				// ENABLE INTERRUPT
  NVIC_Init(&NVIC_InitStructure);						        // WRITE CONFIGURATION
  
  /*----- ENABLE USART2 INTERRUPT - GNSS --------------------------------------*/
  NVIC_InitStructure.NVIC_IRQChannel = USART2_IRQn;             // USART 2 INTERRUPT 		
  NVIC_InitStructure.NVIC_IRQChannelPriority = 0;				// SUB GROUP PRIORITY
  NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;				// ENABLE INTERRUPT 
  NVIC_Init(&NVIC_InitStructure);						        // WRITE CONFIGURATION

  /*----- ENABLE USART3 INTERRUPT RS-232 -------------------------------------*/
  NVIC_InitStructure.NVIC_IRQChannel =  USART3_8_IRQn;                          // USART 3 INTERRUPT     
  NVIC_InitStructure.NVIC_IRQChannelPriority = 2;			 	// SUB PRIORITY   
  NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;			        // ENABLE INTERRUPT 
  NVIC_Init(&NVIC_InitStructure);
  
   /*----- ENABLE RCC FAILURE INTRUPT -------------------------------------*/
  NVIC_InitStructure.NVIC_IRQChannel =  EXTI2_3_IRQn;                          // VEHICLE BATTERY INPUT      
  NVIC_InitStructure.NVIC_IRQChannelPriority = 3;				// SUB PRIORITY   
  NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;				// ENABLE INTERRUPT 
  NVIC_Init(&NVIC_InitStructure);
  
  
  NVIC_InitStructure.NVIC_IRQChannel =  EXTI4_15_IRQn;                          // EXT INTERRUPT 
  NVIC_InitStructure.NVIC_IRQChannelPriority = 3;                         // SUB PRIORITY 
  NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;                               // ENABLE INTERRUPT 
  NVIC_Init(&NVIC_InitStructure); 
  
  NVIC_InitStructure.NVIC_IRQChannel = DMA1_Ch2_3_DMA2_Ch1_2_IRQn;
  NVIC_InitStructure.NVIC_IRQChannelPriority = 4;
  NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
  NVIC_Init(&NVIC_InitStructure);
  
}
/*******************************************************************************
* Function Name  : INIT_SysTick
* Description    : Initialize the 1ms Timer
* Input          : None
* Output         : None
* Return         : None
*******************************************************************************/
static void INIT_SysTick(void)
{
  SysTick_Config(SystemCoreClock / 1000);                                       // 1 MILI SECOND TICK 
}
/*******************************************************************************
* Function Name  : INIT_USART for RS-232
* Description    : Initialize the USART 3
* Input          : None
* Output         : None
* Return         : None
*******************************************************************************/
static void INIT_USART(void)
{
  GPIO_InitTypeDef              GPIO_InitStructure;
  USART_InitTypeDef             USART_InitStructure;
  DMA_InitTypeDef               DMA_InitStructure;
  
  
  GPIO_PinAFConfig(GPIOB,GPIO_PinSource10,GPIO_AF_4);                           // PIN CONFIGURE TO ALTERNATE FUNCTION 
  GPIO_PinAFConfig(GPIOB,GPIO_PinSource11,GPIO_AF_4);                           // PIN CONFIGURE TO ALTERNATE FUNCTION 
 
  /* CONFIGURE USART3_Tx AS ALTERNATE FUNCTION -------------------------------*/
  GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;                                 // PIN IS DEFINED AS ALTERNATE FUNCTION 
  GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_NOPULL;                             // NO INTERNALLY PULL UP/PULL DOWN  
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;                             // PIN SPEED MAXIMUM = 50MHz                             
  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;                                // OUTPUT TYPE PUSH PULL
  GPIO_InitStructure.GPIO_Pin   = COM_Tx;                                       // TX PIN OF MICRO
  GPIO_Init(COM_PORT, &GPIO_InitStructure);                                     // INITIALIZE COM PORT FOR RS-232 COMMUNICATION
  
   /*----- CONFIGURE USART3 Rx AS ALTERNATE FUNCTION  -------------------------*/
  GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;                                 // INTERNALLY PULL UP 
  GPIO_InitStructure.GPIO_Pin   = COM_Rx ;                                      // RX PIN OF MICRO
  GPIO_Init(COM_PORT, &GPIO_InitStructure);                                     // INITIALIZE COM PORT FOR RS-232 COMMUNICATION
 
  /* USART3 CONFIGURATION - FOR RS-232----------------------------------------*/
  /* USART3 CONFIGURED AS FOLLOW:
        - BAUDRATE = DEFINE IN BOARD DEFINATION
        - WORD LENGTH = 8 BITS 
        - ONE STOP BIT 
        - NO PARITY 
        - HARDWARE FLOW CONTROL DISABLED (RTS & CTS SIGNALS)
        - RECIEVE AND TRANSMIT ENABLED 
  ----------------------------------------------------------------------------*/

  RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);                        // ENABLE USART CLOCK
  USART_DeInit(COM_USART);                                                      // RESET TO DEFAULT STATE 

  USART_InitStructure.USART_BaudRate   = BAUD_RATE_COM;                         // SET RS-232 BAUDRATE DEFINED IN HEADER FILE 
  USART_InitStructure.USART_WordLength = USART_WordLength_8b;                   // 8 BIT
  USART_InitStructure.USART_StopBits = USART_StopBits_1;                        // 1 STOP BIT
  USART_InitStructure.USART_Parity   = USART_Parity_No;                         // PARITY NONE
  USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;// HARDWARE FLOW CONTROL NONE
  USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;                // Tx & Rx ENABLED 

  /*----- INITIALIZE USART 3 -------------------------------------------------*/
  USART_Init(COM_USART, &USART_InitStructure);                                  // INITIALIZE USART 3

  /*----- ENABLE USART3 RECIEVE INTERRUPT : THIS INTERRUPT IS GENERATED WHEN 
  USART RECIEVE DATA REGISTER IS NOT EMPTY -----------------------------------*/
  USART_ITConfig(COM_USART, USART_IT_RXNE, ENABLE);                            // ENABLE RECEIVE INTERRUPT

  /*----- ENABLE USART3 ------------------------------------------------------*/
  //USART_Cmd(COM_USART, ENABLE);                                                 // ENABLE RS-232 USART 

  
  
  
  /*---------- USART 6 -------------------------------------------------------*/
  GPIO_PinAFConfig(GPIOC,GPIO_PinSource0,GPIO_AF_2);                           // PIN CONFIGURE TO ALTERNATE FUNCTION 
  GPIO_PinAFConfig(GPIOC,GPIO_PinSource1,GPIO_AF_2);                           // PIN CONFIGURE TO ALTERNATE FUNCTION 
 
  /* CONFIGURE USART3_Tx AS ALTERNATE FUNCTION -------------------------------*/
  GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;                                 // PIN IS DEFINED AS ALTERNATE FUNCTION 
  GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_NOPULL;                             // NO INTERNALLY PULL UP/PULL DOWN  
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;                             // PIN SPEED MAXIMUM = 50MHz                             
  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;                                // OUTPUT TYPE PUSH PULL
  GPIO_InitStructure.GPIO_Pin   = COM2_Tx;                                       // TX PIN OF MICRO
  GPIO_Init(COM2_PORT, &GPIO_InitStructure);                                     // INITIALIZE COM PORT FOR RS-232 COMMUNICATION
  
   /*----- CONFIGURE USART3 Rx AS ALTERNATE FUNCTION  -------------------------*/
  GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;                                 // INTERNALLY PULL UP 
  GPIO_InitStructure.GPIO_Pin   = COM2_Rx ;                                      // RX PIN OF MICRO
  GPIO_Init(COM2_PORT, &GPIO_InitStructure);                                     // INITIALIZE COM PORT FOR RS-232 COMMUNICATION
 
  /* USART3 CONFIGURATION - FOR RS-232----------------------------------------*/
  /* USART3 CONFIGURED AS FOLLOW:
        - BAUDRATE = DEFINE IN BOARD DEFINATION
        - WORD LENGTH = 8 BITS 
        - ONE STOP BIT 
        - NO PARITY 
        - HARDWARE FLOW CONTROL DISABLED (RTS & CTS SIGNALS)
        - RECIEVE AND TRANSMIT ENABLED 
  ----------------------------------------------------------------------------*/

  RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART6, ENABLE);                        // ENABLE USART CLOCK
  USART_DeInit(COM2_USART);                                                      // RESET TO DEFAULT STATE 

  USART_InitStructure.USART_BaudRate   = BAUD_RATE_COM2;                         // SET RS-232 BAUDRATE DEFINED IN HEADER FILE 
  USART_InitStructure.USART_WordLength = USART_WordLength_8b;                   // 8 BIT
  USART_InitStructure.USART_StopBits = USART_StopBits_1;                        // 1 STOP BIT
  USART_InitStructure.USART_Parity   = USART_Parity_No;                         // PARITY NONE
  USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;// HARDWARE FLOW CONTROL NONE
  USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;                // Tx & Rx ENABLED 

  /*----- INITIALIZE USART 3 -------------------------------------------------*/
  USART_Init(COM2_USART, &USART_InitStructure);                                  // INITIALIZE USART 3

  /*----- ENABLE USART3 RECIEVE INTERRUPT : THIS INTERRUPT IS GENERATED WHEN 
  USART RECIEVE DATA REGISTER IS NOT EMPTY -----------------------------------*/
  USART_ITConfig(COM2_USART, USART_IT_RXNE, ENABLE);                            // ENABLE RECEIVE INTERRUPT

  /*----- ENABLE USART3 ------------------------------------------------------*/
  USART_Cmd(COM2_USART, ENABLE);                                                 // ENABLE RS-232 USART 

  
  RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA2 , ENABLE);                           // ENABLE DMA FOR ADC 


  
   /* Common DMA configuration */
  DMA_InitStructure.DMA_BufferSize = 0;
  DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
  DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;
  DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
  DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Disable;//DMA_MemoryInc_Enable;
  DMA_InitStructure.DMA_Mode = DMA_Mode_Normal;//DMA_Mode_Circular
  DMA_InitStructure.DMA_M2M = DMA_M2M_Disable;
  
  /* DMA2 Channel1 configuration */
  DMA_InitStructure.DMA_MemoryBaseAddr = (uint32_t)TxData;
  DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralDST;
  DMA_InitStructure.DMA_Priority = DMA_Priority_High;
  DMA_InitStructure.DMA_PeripheralBaseAddr = 0x40004828;                        // USART 3 TDR 
  DMA_Init(DMA2_Channel1, &DMA_InitStructure);
  
  /* DMA remap Channel1 to USART1 Tx */
  DMA_RemapConfig(DMA2, DMA2_CH1_USART3_TX);
  
     
  /* Enable the USART2 Rx and Tx DMA2 requests */
  USART_DMACmd(USART3, USART_DMAReq_Tx, ENABLE);
  
  
  /* Enable the DMA2 channels */
 // DMA_Cmd(DMA2_Channel1, ENABLE); 
  //DMA_Cmd(DMA2_Channel1, DISABLE); 
  
  /* Enable Usart */
  USART_Cmd(USART3, ENABLE);
  
  
  DMA_ITConfig(DMA2_Channel1, DMA_IT_TC, ENABLE);
  /* Test on Channels DMA_FLAG_TC flag */
  //while(!DMA_GetFlagStatus(DMA2_FLAG_TC1));
 
  /* Disable DMA2 channels */
    
 
  
}
/*******************************************************************************
* Function Name  : INIT_IWGD
* Description    : Initialize the Watchdog Timer for 5 Sec
* Input          : None
* Output         : None
* Return         : None
*******************************************************************************/
static void INIT_IWDG(void)
{
  
  /*---------- ENABLE WRITE ACCESS TO IWDG_PR & IWDG_RLR REGISTER ------------*/
  IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);					

  /*---------- STOP THE WATCH DOG TIMER WHEN MCU ENTER INTO DEBUD MODE -------*/
  //DBGMCU_APB1PeriphConfig(DBGMCU_IWDG_STOP,ENABLE);
  
  /*---------- IWDG COUNTER CLOCK : 40KHz(LSI) / 256 = 156 Hz i.e 6.4 ms------*/
  IWDG_SetPrescaler(IWDG_Prescaler_256);					// SET PRESCALER

  /*---------- Set counter reload value to 1563 i.e 6.4 ms * 1563 ~ 10 Sec----*/
 // IWDG_SetReload(1562);		        //10 sec						// SET RELOAD VALUE 
    IWDG_SetReload((LsiFreq*10)/256);
  
  
  /*---------- RELOAD IWDG COUNTER -------------------------------------------*/
  IWDG_ReloadCounter();								// Reload Counter

  /*---------- ENABLE IWDG (LSI OSCILLATOR WILL BE ENABLED BY HW )------------*/
  IWDG_Enable();								// ENABLE IWDT
}
/*******************************************************************************
* Function Name  : INIT_EXTI
* Description    : Initialize External Interuppt 
* Input          : None
* Output         : None
* Return         : None
*******************************************************************************/
static void INIT_EXTI(void)
{
  
  EXTI_InitTypeDef   EXTI_InitStructure;
  GPIO_InitTypeDef   GPIO_InitStructure;
  
 /* Disable the SYSCFG peripheral clock*/ 
 RCC_APB2PeriphResetCmd(RCC_APB2Periph_SYSCFG,DISABLE);

  /* Enable GPIOA clock */
  RCC_AHBPeriphClockCmd(RCC_AHBPeriph_GPIOC, ENABLE);
  
  if(Flag_DS_RM == RESET)
   { 
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_GPIOA, ENABLE);
   }

  /* Configure PB1  pins as input floating */
  
  GPIO_InitStructure.GPIO_Pin = PIN_IGN;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
  GPIO_Init(PORT_IGN, &GPIO_InitStructure);
  
  
   if(Flag_DS_RM == RESET)
   { 
    GPIO_InitStructure.GPIO_Pin = PIN_RI;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_Init(PORT_RI, &GPIO_InitStructure);
   }

  /* Enable SYSCFG clock */
  RCC_APB2PeriphClockCmd(RCC_APB2Periph_SYSCFG, ENABLE);
  /* Connect EXTI1 Line to PB1 pin */

   
  
  SYSCFG_EXTILineConfig(EXTI_PortSourceGPIOC, EXTI_PinSource3);
  EXTI_InitStructure.EXTI_Line = EXTI_Line3;

  if(Flag_DS_RM == RESET)
   { 
    SYSCFG_EXTILineConfig(EXTI_PortSourceGPIOA, EXTI_PinSource8);
    EXTI_InitStructure.EXTI_Line = EXTI_Line8;
   }
  //SYSCFG->CFGR1 |= 0x00040000;
  
  /* Configure EXTI1 line */
  
  EXTI_InitStructure.EXTI_Mode = EXTI_Mode_Interrupt;
  EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Falling;
  EXTI_InitStructure.EXTI_LineCmd = ENABLE;
  EXTI_Init(&EXTI_InitStructure);
 
  
  
  GPIO_InitStructure.GPIO_Pin   = PIN_MEMS_INT1;
  GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IN;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
  GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;
  GPIO_Init(PORT_MEMS_INT, &GPIO_InitStructure);
  
   SYSCFG_EXTILineConfig(EXTI_PortSourceGPIOC, EXTI_PinSource7);
    
      /* Configure EXTI1 line */
  EXTI_InitStructure.EXTI_Line = EXTI_Line7;
  EXTI_InitStructure.EXTI_Mode = EXTI_Mode_Interrupt;
  EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Falling;
  EXTI_InitStructure.EXTI_LineCmd = ENABLE;
  EXTI_Init(&EXTI_InitStructure); 
  

  PWR_WakeUpPinCmd(PWR_WakeUpPin_1, ENABLE);                                    // PA0
  
}
/*******************************************************************************
* Function Name  : INIT_CAN
* Description    : Initialize CAN 
* Input          : None
* Output         : None
* Return         : None
*******************************************************************************/
//static void INIT_CAN(void)
//{
//  GPIO_InitTypeDef              GPIO_InitStructure;
//  NVIC_InitTypeDef              NVIC_InitStructure;
//  CAN_InitTypeDef               CAN_InitStructure;
//  CAN_FilterInitTypeDef         CAN_FilterInitStructure;
//    
//  /* CAN GPIOs configuration **************************************************/
//
//  /* Enable GPIO clock */
//  RCC_AHBPeriphClockCmd(RCC_AHBPeriph_GPIOA, ENABLE);
//
//  /* Connect CAN pins to AF7 */
//  GPIO_PinAFConfig(GPIOA, GPIO_PinSource11, GPIO_AF_4);
//  GPIO_PinAFConfig(GPIOA, GPIO_PinSource12, GPIO_AF_4); 
//  
//  /* Configure CAN RX and TX pins */
//  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11 | GPIO_Pin_12;
//  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
//  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
//  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
//  GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;
//  GPIO_Init(GPIOA, &GPIO_InitStructure);
//
//  /* NVIC configuration *******************************************************/
//  NVIC_InitStructure.NVIC_IRQChannel = CEC_CAN_IRQn;
//  NVIC_InitStructure.NVIC_IRQChannelPriority = 0x0;
//  NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
//  NVIC_Init(&NVIC_InitStructure);
//  
//  /* CAN configuration ********************************************************/  
//  /* Enable CAN clock */
//  RCC_APB1PeriphClockCmd(RCC_APB1Periph_CAN, ENABLE);
//  
//  /* CAN register init */
//  CAN_DeInit(CAN);
//  CAN_StructInit(&CAN_InitStructure);
//
//  /* CAN cell init */
//  CAN_InitStructure.CAN_TTCM = DISABLE;
//  CAN_InitStructure.CAN_ABOM = DISABLE;
//  CAN_InitStructure.CAN_AWUM = DISABLE;
//  CAN_InitStructure.CAN_NART = DISABLE;
//  CAN_InitStructure.CAN_RFLM = DISABLE;
//  CAN_InitStructure.CAN_TXFP = DISABLE;
//  CAN_InitStructure.CAN_Mode = CAN_Mode_Normal;
//  CAN_InitStructure.CAN_SJW = CAN_SJW_1tq;
//    
//  /* CAN Baudrate = 500 (CAN clocked at 36 MHz) */// 48 MHz
//  CAN_InitStructure.CAN_BS1 = CAN_BS1_7tq;
//  CAN_InitStructure.CAN_BS2 = CAN_BS2_4tq;
//  CAN_InitStructure.CAN_Prescaler = 8;                                          // 48/6 = 
//  CAN_Init(CAN, &CAN_InitStructure);
//
//  /* CAN filter init */
//  CAN_FilterInitStructure.CAN_FilterNumber = 0;
//  CAN_FilterInitStructure.CAN_FilterMode = CAN_FilterMode_IdMask;
//  CAN_FilterInitStructure.CAN_FilterScale = CAN_FilterScale_32bit;
//  CAN_FilterInitStructure.CAN_FilterIdHigh = 0x0000;
//  CAN_FilterInitStructure.CAN_FilterIdLow = 0x0000;
//  CAN_FilterInitStructure.CAN_FilterMaskIdHigh = 0x0000;
//  CAN_FilterInitStructure.CAN_FilterMaskIdLow = 0x0000;
//  CAN_FilterInitStructure.CAN_FilterFIFOAssignment = 0;
//  CAN_FilterInitStructure.CAN_FilterActivation = ENABLE;
//  CAN_FilterInit(&CAN_FilterInitStructure);
//  
//  /* Transmit Structure preparation */
////  TxMessage.StdId = 0x321;
////  TxMessage.ExtId = 0x01;
////  TxMessage.RTR = CAN_RTR_DATA;
////  TxMessage.IDE = CAN_ID_STD;
////  TxMessage.DLC = 1;
//  
//  /* Enable FIFO 0 message pending Interrupt */
//  CAN_ITConfig(CAN, CAN_IT_FMP0, ENABLE);
//  }
/*******************************************************************************
* Function Name  : INIT_SYSTEM
* Description    : Initialize the MCU & OTHER IC 
* Input          : None
* Output         : None
* Return         : None
*******************************************************************************/
void INIT_SYSTEM(void)
{
  RTC_InitTypeDef   RTC_InitStruct;
  uint16_t              GP_Counter;
  long SECSAVE;
  long SECRTC4;
  
  
  SECSAVE = 0;
  SECRTC4 = 0;
  GP_Counter = 0;
  INIT_BKP();                                                                   // INITIALIZE BACK UP DOMAIN
  INIT_LSI();                                                                   // INITIALIZE RTC CALEDDAR
  
  /* Get the LSI frequency:  TIM14 is used to measure the LSI frequency */
  LsiFreq = GetLSIFrequency();
  
  /* Configure the RTC data register and RTC prescaler */                       // 40Khz 
  RTC_InitStruct.RTC_AsynchPrediv = 99;                                       //0x63 is 99;                                     
  RTC_InitStruct.RTC_SynchPrediv  = (LsiFreq/100) - 1;
  RTC_InitStruct.RTC_HourFormat = RTC_HourFormat_24;
  RTC_Init(&RTC_InitStruct);
  
  
  RTC_GetDate(RTC_Format_BIN, &RTC_Date);                                   // READ DATE FROM RTC DOMAIN
  if(RTC_Date.RTC_Year > 18)                                                    // year should be > 2018
  {
    sprintf(Date,"%02d%02d20%02d,",RTC_Date.RTC_Date,RTC_Date.RTC_Month,RTC_Date.RTC_Year);
    
    RTC_GetTime(RTC_Format_BIN, &RTC_Time);  
  }
  else
  {
    memset(Date,0,10);
    sprintf(Date,"01012000,");
  }

  if(RTC_ReadBackupRegister(RTC_BKP_DR4) == 'I')                                // OTA REQUEST IS PENDING
  {
    JumpAddress = *(__IO uint32_t*) 0x08000004;                                 // JUMP LOCATION
    Jump_To_IAP = (pFunction) JumpAddress;                                      // PASS THE LOCATION 
    /* Initialize user application's Stack Pointer */
    __set_MSP(*(__IO uint32_t*) 0x08000004);
    Jump_To_IAP();                                                              // RUN IAP PROGRAM 
   }
  if((RCC_GetFlagStatus(RCC_FLAG_PORRST)) == SET)
  {
      KM = 0;
      MTR = 0;
      DSC = 0;
      memset(IMEI,0,16);
      memset(OFF_LAT,0,15);
      memset(OFF_LON,0,15);
      memset(Last_Lat,0,15);
      memset(Last_Lon,0,15);
       
      Flag_SleepMode = RESET;
      Flag_DeepSleep = RESET;
      Flag_OFFGNSS = RESET; 
      Flag_SIM2    = RESET;
      Flag_Debug_GPRS = RESET;
      Flag_Debug_GNSS = RESET;
      Flag_LogIn = RESET;
      Flag_TxENB = RESET;
      Flag_PowerOff = RESET;
      Flag_DS_RM = RESET;
      RTC_WriteBackupRegister(RTC_BKP_DR1,((Frame_Num_TER << 8) | (Flag_PowerOff)));
      Flag_POR = SET;
   }

  INIT_ADC();    // tO CHECK iNTERNAL bATTERY VOLTAGE
   
  if((RTC_ReadBackupRegister(RTC_BKP_DR2) & 0x0000FFFF) == 'S')
  {
    if(Flag_DS_RM == RESET)
    {   
       RCC_AHBPeriphClockCmd(RCC_AHBPeriph_GPIOC, ENABLE); 
       GPIO_InitTypeDef    GPIO_InitStructure;
       GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
       GPIO_InitStructure.GPIO_OType = GPIO_OType_OD;
       GPIO_InitStructure.GPIO_Pin = PIN_GPRS;GPIO_Init(PORT_GPRS, &GPIO_InitStructure);   
       PORT_GPRS->BRR = PIN_GPRS ;
    }
   
     
   GPIO_INIT(PIN_BON | PIN_CHRG | PIN_DEVICE_ON);
      
   
   //IB_ENB;
   for(int n = 0; n < 5000; n++)__NOP();
   Flag_PowerOff = (FlagStatus)(RTC_ReadBackupRegister(RTC_BKP_DR1));
   Vehicle.INT_VOLT = (ADCConvertedValue[1])*0.0016;
   Frame_Num_TER = (RTC_ReadBackupRegister(RTC_BKP_DR1) >> 8); 
                                                                  // INITIALIZE ADC WITH DMA
   if(Vehicle.INT_VOLT > 3.6)
   {
     if(Flag_DS_RM == SET)
     {
       REG_LM2576(DISABLE);
     }
     else
     {
      if(Flag_PowerOff == RESET)
      {
        REG_LM2576(ENABLE);                                                           /*  ENABLE EXTERNAL POWER SUPPLY  */
      }
      else
      {
        REG_LM2576(DISABLE);                                                           /*  DISABLE EXTERNAL POWER SUPPLY  */
      }
     }
   }

    Flag_DeepSleep = SET;
    Flag_SleepMode = SET;
  }
  else{Flag_DeepSleep = RESET; Flag_SleepMode = RESET;}
    
  INIT_GPIO();
 
  INIT_IWDG();                                                                  // INITIALIZE I-WATCHDOG

  /***************** WAKEUP SOURCE DETECTION **********************************/
  if((RTC_ReadBackupRegister(RTC_BKP_DR2) & 0x0000FFFF) == 'N')
   {
     Wake_Mode = 0;
   }    
  
  else if((RTC_ReadBackupRegister(RTC_BKP_DR2) & 0x0000FFFF) == 'I')
  {
    Flag_IgnOn = SET; AID = 7;
    RTC_WriteBackupRegister(RTC_BKP_DR2,((ServerHit_Time << 16) | 'N')); 
    Wake_Mode = 2;
  }
  else if((RTC_ReadBackupRegister(RTC_BKP_DR2) & 0x0000FFFF) == 'E')
  {
    RTC_WriteBackupRegister(RTC_BKP_DR2,((ServerHit_Time << 16) | 'N')); 
    Wake_Mode = 3;
  }
  else if((RTC_ReadBackupRegister(RTC_BKP_DR2) & 0x0000FFFF) == 'W')
  {
    RTC_WriteBackupRegister(RTC_BKP_DR2,((ServerHit_Time << 16) | 'N')); 
    Wake_Mode = 4;
  }
  else if((RTC_ReadBackupRegister(RTC_BKP_DR2) & 0x0000FFFF) == 'Q')
  {
    RTC_WriteBackupRegister(RTC_BKP_DR2,((ServerHit_Time << 16) | 'N')); 
    Wake_Mode = 6;
  }
  
  if((RTC_ReadBackupRegister(RTC_BKP_DR4) & 0x000000FF) == 'T')
  {
     SECRTC4 = (RTC_ReadBackupRegister(RTC_BKP_DR4) >> 8);
   }
 
  /*-------------------------------------------------------------------------*/
  if((RTC_ReadBackupRegister(RTC_BKP_DR2) & 0x0000FFFF) == 'S')
  {    
    RTC_GetTime(RTC_Format_BIN, &RTC_Time);  
    
    SECSAVE = (RTC_Time.RTC_Hours * 3600) + (RTC_Time.RTC_Minutes * 60) + RTC_Time.RTC_Seconds ;                        // get from above calendar RTC                        
    ServerHit_Time = RTC_ReadBackupRegister(RTC_BKP_DR2) >> 16;                 // get server time

    if(SECSAVE > SECRTC4)
    {
      if((ServerHit_Time - (SECSAVE - SECRTC4)) > 10){ServerHit_Time = ServerHit_Time - (SECSAVE - SECRTC4);}
      else ServerHit_Time = 60;
      
      if(((DSC - (SECSAVE - SECRTC4)) > 0) && (DSC > 1))
      {
        if(DSC > (SECSAVE - SECRTC4))
        {
         DSC = DSC - (SECSAVE - SECRTC4);
        }
        else DSC = 0;
      }
      else DSC = 0;
      
    }
    else
    {
      if((ServerHit_Time - ((SECSAVE + 86400) - SECRTC4)) > 10)ServerHit_Time = ServerHit_Time - ((SECSAVE + 86400) - SECRTC4);
      else ServerHit_Time = 60;
  
      if(((DSC - ((SECSAVE + 86400) - SECRTC4)) > 0) && (DSC > 1))
      {
        if(DSC > ((SECSAVE + 86400) - SECRTC4))
        {
           DSC = DSC - ((SECSAVE + 86400) - SECRTC4);
        }
        else DSC = 0;
      }
      else DSC = 0;
    }

    if(ServerHit_Time > 60)
    {
        
        for(GP_Counter = 0; GP_Counter < 999; GP_Counter++)__NOP();
        
        if(GPIO_ReadInputDataBit(PORT_IGN,PIN_IGN) == RESET){RTC_WriteBackupRegister(RTC_BKP_DR2,((ServerHit_Time << 16) | 'I')); Flag_IgnOn = SET; Wake_Mode = 2; Flag_DeepSleep = RESET; Flag_SleepMode = RESET; SYSTEM_SW_RESET;}
        else if(ADCConvertedValue[0] < 2500)
         {
           RTC_WriteBackupRegister(RTC_BKP_DR2,((ServerHit_Time << 16) | 'N'));
           Wake_Mode = 1;                                                       // TAMPER 
           Flag_DeepSleep = RESET;
           Flag_SleepMode = RESET; 
         }
        else
        {
          RTC_WriteBackupRegister(RTC_BKP_DR4,(((RTC_Time.RTC_Hours*3600)+(RTC_Time.RTC_Minutes*60)+RTC_Time.RTC_Seconds) << 8) | 'T');
          RTC_WriteBackupRegister(RTC_BKP_DR2,((ServerHit_Time << 16) | 'S'));
          MCU_STNDBY();
        }
      }
    else 
    {
       Flag_DeepSleep = SET;
       Flag_SleepMode = RESET;
       Wake_Mode = 5;  
     }
  }

  INIT_SysTick();                                                               // INITIALIZE SYSTICK
  INIT_EXTI();                                                                  // INITIALIZE EXTERNAL INTERUPT
  INIT_NVIC();                                                                  // INITIALIZE NVIC  
 
  INIT_USART();             						        // INITIALIZE USART-RS 232
  INIT_USART_GPRS();                                                            // INITIALIZE GPRS USART                                                                 
  INIT_USART_GNSS();                                                            // INITIALIZE GPS USART
  SPI_FLASH_Init();                                                             // SPI FLASH INITIALIZE                                                          
  SPI_MEMS_Init();                                                              // SPI MEMS INITIALIZE 
 
  
//  INIT_CAN();
}
/*******************************************************************************
* Function Name : MCU_STNDBY
* Description   : PUT MCU IN STANDBY MODE 
* Input         : None
* Output        : None
* Return        : None
*******************************************************************************/
void MCU_STNDBY(void)
{
  
  GPIO_InitTypeDef    GPIO_InitStructure;
  EXTI_InitTypeDef    EXTI_InitStructure;
  NVIC_InitTypeDef    NVIC_InitStructure;
  
  RCC_AHBPeriphClockCmd(RCC_AHBPeriph_GPIOC, ENABLE);
  
  /*----- DISABLE PERIFERAL RESET FOR GPIO -----------------------------------*/ 
  RCC_AHBPeriphResetCmd(RCC_AHBPeriph_GPIOC,DISABLE);

  Flag_SleepMode = SET;
  Flag_DeepSleep = SET;

  if(DSC == 0){Flag_DS_RM = SET;}
  
  Flag_PowerOff = (FlagStatus)(RTC_ReadBackupRegister(RTC_BKP_DR1));
  Frame_Num_TER = (RTC_ReadBackupRegister(RTC_BKP_DR1) >> 8);

  if(Vehicle.INT_VOLT > 3.6)
  {
   if(Flag_PowerOff == RESET)
    {
      REG_LM2576(ENABLE);
    }
    else 
    {
      REG_LM2576(DISABLE);
    }

   if(Flag_DS_RM == SET)
    {
      REG_LM2576(DISABLE);
    }
  }
  
  PL_OFF;
  LED_OFF;
  MODULE_L89(DISABLE);

  if(Flag_DS_RM == SET){MODULE_M66(DISABLE);}
  else{MODULE_M66(ENABLE);}
  
  
 
  ADC_Cmd(ADC1, DISABLE);

  RCC_AHBPeriphClockCmd(RCC_AHBPeriph_GPIOB, ENABLE);
  
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;                                  // MODE INPUT PULL UP
  GPIO_InitStructure.GPIO_Pin = PIN_PB;                            // DIGITAL INPUT 1 & 2 SENSE
  GPIO_Init(PORT_PB, &GPIO_InitStructure);
 
  SYSCFG_EXTILineConfig(EXTI_PortSourceGPIOB, EXTI_PinSource1);
  EXTI_InitStructure.EXTI_Line = EXTI_Line1;

  //SYSCFG->CFGR1 |= 0x00040000;
  
  /* Configure EXTI1 line */
  
  EXTI_InitStructure.EXTI_Mode = EXTI_Mode_Interrupt;
  EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Rising;
  EXTI_InitStructure.EXTI_LineCmd = ENABLE;
  EXTI_Init(&EXTI_InitStructure);
  
  
  NVIC_InitStructure.NVIC_IRQChannel =  EXTI0_1_IRQn;                          // VEHICLE BATTERY INPUT      
  NVIC_InitStructure.NVIC_IRQChannelPriority = 0;				// SUB PRIORITY   
  NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;				// ENABLE INTERRUPT 
  NVIC_Init(&NVIC_InitStructure);
  
  
 
  RCC_AHBPeriphClockCmd(RCC_AHBPeriph_GPIOA, DISABLE);
  RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, DISABLE); 
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, DISABLE);
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, DISABLE);
  RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART6, DISABLE); 
  RCC_APB2PeriphClockCmd(RCC_APB2Periph_SPI1, DISABLE);
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_SPI2, DISABLE);
  RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, DISABLE);                       // Disable DMA for ADC
  RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA2, DISABLE);                       // Disable DMA for ADC
  RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC1, DISABLE);                     // Disable ADC   
  
  New_Function();
  
  
  SysTick->CTRL  &= 0xFFFE;
  PWR_EnterSTOPMode(PWR_Regulator_LowPower, PWR_STOPEntry_WFI); 
  //PWR_EnterSTANDBYMode();
  SYSTEM_SW_RESET;   
}
void New_Function(void)
{
  GPIO_InitTypeDef    GPIO_InitStructure;
  
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
  GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AN;
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
  
  if(Flag_DS_RM == RESET)
  {
  GPIO_InitStructure.GPIO_Pin = (GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_3 | GPIO_Pin_5 | GPIO_Pin_6 | GPIO_Pin_7 | /*GPIO_Pin_8 |*/ GPIO_Pin_9 | GPIO_Pin_10 | GPIO_Pin_11 | GPIO_Pin_12 | GPIO_Pin_15);   //8 for RI
  GPIO_Init(GPIOA, &GPIO_InitStructure);
  }
  else if(Flag_DS_RM == SET)
  {
  GPIO_InitStructure.GPIO_Pin = (GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_3 | GPIO_Pin_5 | GPIO_Pin_6 | GPIO_Pin_7 | GPIO_Pin_8 | GPIO_Pin_9 | GPIO_Pin_10 | GPIO_Pin_11 | GPIO_Pin_12 | GPIO_Pin_15);   //8 for RI
  GPIO_Init(GPIOA, &GPIO_InitStructure);
  }
  
   
  GPIO_InitStructure.GPIO_Pin = (GPIO_Pin_0 | GPIO_Pin_2 | GPIO_Pin_3 | GPIO_Pin_4 | GPIO_Pin_5 | GPIO_Pin_10 | GPIO_Pin_11 | GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15);
  GPIO_Init(GPIOB, &GPIO_InitStructure);
   
  if(Flag_DS_RM == RESET)
  {
  GPIO_InitStructure.GPIO_Pin = (GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_4 | GPIO_Pin_5 | GPIO_Pin_8 | GPIO_Pin_9 | GPIO_Pin_10 |/* GPIO_Pin_11 |*/ GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15);   // 11 for M66  //2 for DTR not use
  GPIO_Init(GPIOC, &GPIO_InitStructure);
  }
  else if(Flag_DS_RM == SET)
  {
  GPIO_InitStructure.GPIO_Pin = (GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_4 | GPIO_Pin_5 | GPIO_Pin_8 | GPIO_Pin_9 | GPIO_Pin_10 | GPIO_Pin_11 | GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15);   // 11 for M66  //2 for DTR not use
  GPIO_Init(GPIOC, &GPIO_InitStructure);   
  }
   
  GPIO_InitStructure.GPIO_Pin = (GPIO_Pin_2);
  GPIO_Init(GPIOD, &GPIO_InitStructure);
  
}
void GPIO_INIT(uint16_t PIN)
{
  GPIO_InitTypeDef    GPIO_InitStructure;
  
  RCC_AHBPeriphClockCmd(RCC_AHBPeriph_GPIOB, ENABLE);

  
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_10MHz;
  GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_OUT;
  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
  GPIO_InitStructure.GPIO_Pin = PIN;
  GPIO_Init(GPIOB, &GPIO_InitStructure);
}
/*******************************************************************************
* Function Name : INIT_LSI
* Description   : INITIALISE LSI RTC FOR DATE & TIME  
* Input         : None
* Output        : None
* Return        : None
*******************************************************************************/
void INIT_LSI(void)
{
   RTC_InitTypeDef   RTC_InitStruct;
  
    /* Enable LSI */
    RCC_LSICmd(ENABLE);

    /* Wait till LSI is ready */  
    while(RCC_GetFlagStatus(RCC_FLAG_LSIRDY) == RESET)
    {
    }
    /* Select the RTC Clock Source */
    RCC_RTCCLKConfig(RCC_RTCCLKSource_LSI);

    /* Configure the RTC data register and RTC prescaler */                     // 40Khz 
    RTC_InitStruct.RTC_AsynchPrediv = 99;                                       //0x63 is 99;                                     
    RTC_InitStruct.RTC_SynchPrediv  = 399;                                       /* (40KHz / 100) - 1 = 399*/
    RTC_InitStruct.RTC_HourFormat = RTC_HourFormat_24;
  
    RTC_Init(&RTC_InitStruct);

    /* Enable the RTC Clock */
    RCC_RTCCLKCmd(ENABLE); 
  
    /* Wait for RTC APB registers synchronisation */
    RTC_WaitForSynchro();
  
    /* Enable the RTC Alarm A Interrupt */
    RTC_ITConfig(RTC_IT_ALRA, ENABLE);  
}
static uint32_t GetLSIFrequency(void)
{
  NVIC_InitTypeDef   NVIC_InitStructure;
  TIM_ICInitTypeDef  TIM_ICInitStructure;
  RCC_ClocksTypeDef  RCC_ClockFreq;

  /* TIM14 configuration *******************************************************/ 
  /* Enable TIM14 clock */
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM14, ENABLE);
  
  /* Reset TIM14 registers */
  TIM_DeInit(TIM14);

  /* Configure TIM14 prescaler */
  TIM_PrescalerConfig(TIM14, 0, TIM_PSCReloadMode_Immediate);

  /* Connect internally the TIM14_CH1 to the RTC clock output */
  TIM_RemapConfig(TIM14, TIM14_RTC_CLK);

  /* TIM14 configuration: Input Capture mode ---------------------
     The reference clock(LSE or external) is connected to TIM14 CH1
     The Rising edge is used as active edge,
     The TIM14 CCR1 is used to compute the frequency value 
  ------------------------------------------------------------ */
  TIM_ICInitStructure.TIM_Channel     = TIM_Channel_1;
  TIM_ICInitStructure.TIM_ICPolarity  = TIM_ICPolarity_Rising;
  TIM_ICInitStructure.TIM_ICSelection = TIM_ICSelection_DirectTI;
  TIM_ICInitStructure.TIM_ICPrescaler = TIM_ICPSC_DIV8;
  TIM_ICInitStructure.TIM_ICFilter = 0x0;
  TIM_ICInit(TIM14, &TIM_ICInitStructure);

  /* Enable the TIM14 global Interrupt */
  NVIC_InitStructure.NVIC_IRQChannel = TIM14_IRQn;
  NVIC_InitStructure.NVIC_IRQChannelPriority = 0;
  NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
  NVIC_Init(&NVIC_InitStructure);

  /* Enable TIM14 counter */
  TIM_Cmd(TIM14, ENABLE);

  /* Reset the flags */
  TIM14->SR = 0;
    
  /* Enable the CC1 Interrupt Request */  
  TIM_ITConfig(TIM14, TIM_IT_CC1, ENABLE);


  /* Wait until the TIM14 get 2 LSI edges (refer to TIM14_IRQHandler() in 
    stm32F0xx_it.c file) ******************************************************/
  while(CaptureNumber != 2)
  {
  }
  /* Deinitialize the TIM14 peripheral registers to their default reset values */
  TIM_DeInit(TIM14);


  /* Compute the LSI frequency, depending on TIM14 input clock frequency (PCLK1)*/
  /* Get SYSCLK, HCLK and PCLKx frequency */
  RCC_GetClocksFreq(&RCC_ClockFreq);
  
  /* PCLK1 prescaler equal to 1 => TIMCLK = PCLK1 */
  return ((RCC_ClockFreq.PCLK_Frequency / PeriodValue) * 8);
}

