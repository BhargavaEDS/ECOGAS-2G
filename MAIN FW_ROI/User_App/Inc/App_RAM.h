/******************** (C) COPYRIGHT 2018 EDS-INDIA *****************************
* File Name     : App_RAM.h					       	       *
* Author        : DILEEP SINGH                                                 *
* Date          : 24/01/2018                                                   *
* Description   : This file Define all Variables used                          *
* Revision	: Rev0                                                         *
*******************************************************************************/

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __Application_RAM_H
#define __Application_RAM_H

#define VALID_SIGNAL 10

//extern char VALID_SIGNAL;

#define MODEM_INIT           0                                                  // MODEM INITIALIZATION
#define NORMAL               1                                                  // VTS NORMAL RUNNING MODE

#define INT_BATT_END         3.50                                               // INTERNAL BATTERY END VOLTAGE   

/*----- FLASH PROGRAMMING FOR WRITTING CONFIG TABLE --------------------------*/
#define StartAddr           APPLICATION_ADDRESS                                 // MICRO FLASH START ADDRESS => 24kB
#define EndAddr             ((u32)0x08040000)                                   // MICRO FLASH END ADDRESS => 256 KB 
#define FLASH_PAGE_SIZE     ((u16)0x800)                                        // MICRO FLASH PAGE SIZE => 2KB


/*----- SECONDARY SPI FLASH WRITTING DATA TABLE ------------------------------*/
#define SPIFLASH_CONFIG          0x0000                                         // SPI FLASH CONFIGURATION TABLE FOR BACKUP PACKETS FOR ALL (SERVER 1 ,SERVER 2 & EMERGENCY)  
#define SPIFLASH_BAKUP1          0x1000                                         // SPI FLASH PRIMARY SERVER BACKUP 
#define SPIFLASH_BAKUP2          0x9C5000                                       // SPI FLASH SECONDARY SERVER BACKUP
#define SPIFLASH_EMRGCY          0xFB0000                                       // SPI FLASH EMERGENCY 1 PACKET 
#define SPIFLASH_FOTA            0xF00000                                       // FOR STORE PROGRAM DURING FOTA // address above 15 MB of flash

#define SPIFLASH_CONFIG_ODO      0xFFF000

typedef struct									// DATA STRUCTURE FOR VEHICLE 
  {
    //char HDR[5];
    //char VID[5];                                                               //VENDOR ID
    char VRN[17];                                                               //VEHICLE REGISTRATION NO.
    char Master_No[5][15];                                                         // MASTER NUMBER TO UPDATE/CHANGE CONF
    char Ignition[2];                                                           // IGNITION STATUS 
    char DIN;                                                                   // DIGITAL INPUT BITWISE
    char DOUT;                                                                  // DIGITAL OUTPUT BITWISE 
    char Tamper[2];                                                             // DEVICE TAMPER LDR SENSE 
    char Battery[2];                                                            // BATTERY IN USE
    char Batt_Status[2];                                                        // INTERNAL BATTERY STATUS 
    float AIN1;                                                                 // ANALOG INPUT 1
    float AIN2;                                                                 // ANALOG INPUT 2
    float EXT_VOLT;                                                             // EXT BATTERY VOLATGE UPTO 30 VOLT 
    float INT_VOLT;                                                             // INTERNAL BATTERY VOLTAGE 
  }Device_InitTypeDef;
extern Device_InitTypeDef    Vehicle;



extern RTC_TimeTypeDef       RTC_Time;
extern RTC_DateTypeDef       RTC_Date; 

 

extern FlagStatus
Flag_Hit_4Server,                                                               // Hit 4th Server Health Packet
Flag_MsgSrvr,
Flag_SETProto,                                                                  // SET Proto
Flag_SelfTest,                                                                  // Self Test mode
Flag_NewConf,                                                                   // New Configuration
Flag_TCPPkt,                                                                    // TCP packet generation
Flag_NoUpdateFOTA,                                                              // No IP Chage after FOTA Factory
Flag_TestMode,                                                                  // Test Mode 
Flag_DSF_ENB,
Flag_SET_RTC,
Flag_POR,
Flag_EXT_Batt_Cut,
Flag_PowerOff,
Flag_SendEMRResp,                                                               // Send Response of EMR packet
Flag_PDPDeact,                                                                  // Context Deactivated


Flag_SWAP_SAME,
Flag_SWAPCMD_OK,
Flag_STK_RNR,

Flag_ServerConf[3],


Flag_Check_EXT_PWR,
Flag_Serial_IAP,
Flag_EM_LED,
Flag_Emrgcy,                                                                    // EMERGENCY STATUS 
Flag_EA,                                                                        // EMERGENCY ALERT EMERGENCY ALERT ONLY FOR HEADER & PACKET SHOOT "$EA"
Flag_KeyScan,                                                                   // DIGITAL INPUT SCANNING
Flag_MEMSOK,                                                                  // MEMS-SPI2 CHECK 

Flag_HitServ,                                                                   // REQUEST TO HIT TCP SERVER 
 
Flag_Second,                                                                    // FLAG SET EVERY SECOND

Flag_IgnOn,                                                                     // Ignition Turned On
Flag_IgnOff,                                                                     // Ignition Turned On

Flag_SleepMode,                                                                 // SLEEP MODE STATUS
Flag_SerialConfig;                                                              // SET CONFIGURATION BY SERIAL 

extern uint8_t
GNSS_FailCnt,                                                                   // TO check GNSS USART Stuck
AID,
IBV_LEV_T;

extern char
Date[10],                                                                       // INTERNAL RTC DATE
SER_PWD[12],
SER_USN[12];

extern uint8_t
FactoryTime,                                                                    // factory reset after FOTA
EMRGY_PKT_No,
EBL_Count,
EBL,
EXT_PWR_FCTR,
Protocol,
TxData[2],
Hitting_Try,
IBL,
VTS_State;                                                                      // VTS OPERATING STATE

extern uint16_t

EMG_BP_FREQ,
EMG_WC_Timeout,                                                                 // EMERGENCY WIRECUT DETECTION
Current_Hit_Time,                                                               // CURRENT HITTING TIME                            
LastWriteTime,                                                                  // LAST ODO METER WRITE TIME 120 Seconds
No_Hit_Time;                                                                    // TIME COUNTS IN SECONDS UNTILL SUCCESSFULLY UPLOADING DATA

extern vu16 
ADCConvertedValue[6];                                                           // ADC BUFFER FOR CH-1,4,5,6,7

extern float
EXT_Batt_CutOff,
EXT_BATT_END;

extern unsigned int
DeepSleepFreq;

extern uint8_t SP_REQ;

__no_init
extern char
IMEI[16];

__no_init
extern unsigned short 
MTR;

__no_init
extern unsigned int
KM;

__no_init
extern unsigned int
DSC;

__no_init
extern FlagStatus
Flag_DS_RM;

#endif