/******************** (C) COPYRIGHT 2018 EDS-INDIA *****************************
* File Name     : App_RAM.c					       	       *
* Author        : DILEEP SINGH                                                 *
* Date          : 24/01/2018                                                   *
* Description   : This file Define all Variables used                          *
* Revision	: Rev0                                                         *
*******************************************************************************/

#include "Main.h"

//char VALID_SIGNAL = 10;

/*----- FLAGS ----------------------------------------------------------------*/
FlagStatus
Flag_PDPDeact,                                                                  // Context Deactivated
Flag_SETProto,                                                                  // SET Proto
Flag_TCPPkt,                                                                    // TCP packet generation
Flag_NoUpdateFOTA,                                                              // No IP Chage after FOTA Factory
Flag_DSF_ENB,
Flag_SET_RTC,
Flag_POR,
Flag_EXT_Batt_Cut,
Flag_PowerOff,
Flag_SendEMRResp,                                                               // Send Response of EMR packet
Flag_Check_EXT_PWR,
Flag_Serial_IAP,
Flag_EM_LED,                                                                    // EMERGENCY LED STATUS 
Flag_Emrgcy,                                                                    // EMERGENCY STATUS 
Flag_EA,                                                                        // EMERGENCY ALERT ONLY FOR HEADER & PACKET SHOOT "$EA"
Flag_KeyScan,                                                                   // DIGITAL INPUT SCANNING
Flag_MEMSOK,                                                                    // MEMS-SPI2 CHECK                                            

Flag_HitServ,                                                                   // REQUEST TO HIT TCP SERVER   

Flag_Second,                                                                    // FLAG SET EVERY SECOND




Flag_SleepMode,                                                                 // SLEEP MODE STATUS
Flag_SerialConfig;                                                              // SET CONFIGURATION BY SERIAL 

/*----- STRUCTURE ------------------------------------------------------------*/
Device_InitTypeDef                      Vehicle;                                // VEHICLE STRUCTURE THAT INCLUDE ALL INFO ABOUT VEHICLE 
/*----- CHARACTERS -----------------------------------------------------------*/


RTC_TimeTypeDef       RTC_Time;
RTC_DateTypeDef       RTC_Date; 


char
Date[10],                                                                       // INTERNAL RTC DATE
SER_PWD[12],
SER_USN[12];

uint8_t
GNSS_FailCnt,                                                                   // TO check GNSS USART Stuck
DIN_FINAL,
FactoryTime,                                                                    // factory reset after FOTA
EBL_Count,
EBL,
EXT_PWR_FCTR,
Protocol,
TxData[2],
Hitting_Try,
IBL,                                                                  
VTS_State;                                                                      // VTS OPERATING STATE

/*----- SHORTS ---------------------------------------------------------------*/
uint16_t
EMG_BP_FREQ,
EMG_WC_Timeout,                                                                 // EMERGENCY WIRECUT DETECTION
Current_Hit_Time = 60,                                                          // CURRENT HITTING TIME ACTIVE/NORMAL/STANDBY
LastWriteTime,                                                                  // LAST ODO METER WRITE TIME 120 Seconds
No_Hit_Time;                                                                    // TIME COUNTS IN SECONDS UNTILL SUCCESSFULLY UPLOADING DATA

vu16 
ADCConvertedValue[6];                                                           // 6 ADC CHANNEL BUFFER  CH0 - AIN1, CH1- AIN2, CH2 - EXT BATTERY, CH3 - INT BATTERY VOLT  

float
EXT_Batt_CutOff,
EXT_BATT_END;

unsigned int
DeepSleepFreq;

/*----- NO INITIALIZE VARIABLES ----------------------------------------------*/
__no_init
char
IMEI[16];                                                                             // TRIP MILI UNIT IN METER
__no_init
unsigned short 
MTR;

__no_init
unsigned int
KM;

__no_init
unsigned int
DSC;

__no_init
FlagStatus
Flag_DS_RM;