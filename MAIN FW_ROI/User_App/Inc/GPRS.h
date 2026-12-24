/******************** (C) COPYRIGHT 2018 EDS INDIA *****************************
* File Name     : GPRS.h					       	       *
* Author        : DILEEP SINGH                                                 *
* Date          : 24/01/2018                                                   *
* Description   : This File Defines variables & function used in GPRS          * 
* Revision	: Rev0 						      	       *
*******************************************************************************/

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __GPRS_H
#define __GPRS_H


/* FUNCTIONS -----------------------------------------------------------------*/
void Modem_PutString(char *);
void Gen_PKT(void);
void Hit_HLT_IP(void);
void WAIT_MODEM_RESP(uint8_t);
void Take_Backup(uint8_t);
void Take_EMRGY_BKP(void);
void Get_EMRGY_PKT(void);
void Get_Operator(void);
void Write_Oddo(void);
void MODULE_M66_RST(void);
void MODULE_M66(uint8_t state);
void Set_TCPData(uint8_t);
void Get_RAMBackup(uint8_t);
void SET_RTC(void);
void Save_EMR(void);
void SendResp(void);
#if defined(DEBUG_ENB)
void GET_SYS_TIME(void);
#endif


/* DEFINATIONS----------------------------------------------------------------*/
// GPRS BAUD RATE
#define BAUD_RATE_GPRS          9600                                            // GPRS BAUD RATE

// USART 1 used for GPRS/GSM - GPRS Modem Auto Buad Rate
#define GPRS_USART              USART1     
#define GPRS_Tx                 GPIO_Pin_9                                      // USART1(GPRS) TRANSMITTER PIN
#define GPRS_Rx                 GPIO_Pin_10                                     // USART1(GPRS) RECEIVER PIN
#define PORT_GPRSUSART          GPIOA

// GPRS PIN & PORT 
#define PORT_GPRS               GPIOC
#define PIN_GPRS                GPIO_Pin_11                                     // TO ENABLE/DISABLE GPRS POWER SUPPLY


// GPRS ON/OFF
#define GPRS_ENB               PORT_GPRS->BRR   = PIN_GPRS                      // INVERSE LOGIC TRANSISTOR
#define GPRS_DSB               PORT_GPRS->BSRR  = PIN_GPRS                      // INVERSE LOGIC TRANSISTOR


//Defination for sending SMS 
#define OP1_STARTED             0
#define OP1_STOPPED             1
#define OP2_STARTED             2
#define OP2_STOPPED             3
#define CONF                    5
#define ACKN                    6
#define DEBUG                   7
#define UNATHU                  8
#define UPGRADE                 9
#define DFU                     10
#define LOCATION                11
#define GPSDATA                 12
#define GPRSDATA                14
#define INFO                    15
#define EMG                     16
#define DFU_DETAIL              17
#define DFU_DNF                 18
#define HEALTH                  19
#define HLTH_ACTV               20
#define GEO_FENCE               21
#define INVALID                 22

#define GETSTS                  31
#define GETVID                  32
#define MOBNUM1                 33
#define MOBNUM2                 34
#define MOBNUM3                 35
#define MOBNUM4                 36
#define MOBNUM5                 37
#define IOSTATUS                38
#define HW_VER                  39
#define SMSPKT                  40
#define CONFIG                  41
#define GEOFENCE                42
#define PARAMS                  43

#define EMRN                    44
#define EMRF                    45
#define OVS                     46
#define TLT                     47
#define GEN                     48
#define GEX                     49

#define WARNING                 50
#define FLASH_ERR               51
#define NA                      52
#define ATC                     53


#define SYN_ERR                 99

// SERVER 
#define MAIN                    0
#define TER                     1
#define EMR                     2
#define HLP                     3


#define GPRSBuffer_Size         500


/* VARIABLES -----------------------------------------------------------------*/

typedef struct									// DATA STRUCTURE FOR GPRS 
  {
    char IMEI_No[16];                                                           // IMEI NUMBER        
    char SIM_Present[2];                                                        // SIM PRESENT 
    char ICCID[25];
    char Operator[11];								// OPERATOR 
    char APN_Name[33];                                                          // ACCESS POINT NAME 
    char SET_APN[33];                                                           // SET APN BY USER 
    char Cell_ID[5];                                                            // CELL TOWER ID                    
    char Cell_Lat[15];                                                          // CELL TOWER LATITUDE 
    char Cell_Long[15];                                                         // CELL TOWER LONGITUDE 
    char Cell_Time[8];                                                          // CELL TOWER TIME 
    char Cell_Date[10];                                                         // CELL TOWER DATE 
    unsigned char Signal_Strength;							// SIGNAL STRENGTH 
    char Network_Status;							// NETWORK STATUS 
    FlagStatus Home_Network;							// HOME NETWORK 
    FlagStatus Roaming_Network;							// ROAMING NETWORK 
    char Mobile_No[16];								// SENDER MOBILE NUMBER
    char LAC[5];                                                                // LOCATION AREA CODE
    u16 MCC;                                                                    // MOBILE COUNTRY COCDE 
    u16 MNC;                                                                    // MOBILE NETWORK CODE
  }GPRS_InitTypeDef;

extern GPRS_InitTypeDef    GPRSData;

typedef struct                                                                  // DATA STRUCTURE FOR DFU 
{ 
  char IP[4];                                                                   // DFU/FTP IP ADDRESS 
  char Username[15];                                                            // DFU/FTP USERNAME 
  char Password[15];                                                            // DFU/FTP PASSWORD 
  unsigned int Port;                                                            // FTP SERVER PORT NUMBER 
}FTP_InitTypeDef;

//extern FTP_InitTypeDef DFU_ftp;

typedef struct                                                                  // DATA STRUCTURE FOR DFU 
{ 
  char CELLID[5];                                                               // DFU/FTP USERNAME 
  char LAC[5];                                                                  // DFU/FTP PASSWORD 
  unsigned char SIG;
 }NBR_InitTypeDef;

extern NBR_InitTypeDef NBRCell[4];

extern FlagStatus
Flag_PKTErr,
Flag_MEMS_ENB,
Flag_RnR,                                                                       // REFRESH & RESET
Flag_SWAP,
Flag_CSQErr,


Flag_MAINServer,                                                                // PRIMARY SERVER STATUS
Flag_TERServer,
Flag_EMRServer,
Flag_NoResp,                                                                    // MODEM NO RESPONSE FLAG
Flag_ModemRdy,                                                                  // INITIAL MODEM BOOT SUCCESS 
Flag_TCPConnect[3],                                                             // TCP SERVER CONNECTION STATUS
Flag_TCPCloseAfterResp[3],                                                      // Socket Close after sending Response                                                          // TCP SERVER CONNECTION STATUS

Flag_ModemOK,                                                                   // GPRS SENT COMMAND SUCCESS RESPONSE 
Flag_GPRSFix,                                                                   // GPRS LOCATION FIXED 
Flag_ValidNetwork,                                                              // VALID NETWORK DETECTED
Flag_WrongIMEI,                                                                 // WRONG IMEI NUMBER 
Flag_APNSet,                                                                    // APN NAME SET 
Flag_CellChange;                                                                // CELL CHANGED 

extern char
TCP_ServerData[256],
GPRS_Buffer[500],                                                               // GPRS DATA BUFFER 
GPRS_MsgBuffer[256],                                                            // GPRS MESSAGE BUFFER FOR SMS OR CONFIG                    
GPRS_SendBuffer[512];                                                           // GENERAL PURPOSE GPRS SEND BUFFER 


extern uint8_t
SIM_SWAPTimer,
SIM_Err,
Server_AckTime[2],                                                                 // TIME GAP BETWEEN CONTINUOUS HITTING HISTORY PACKETS

RAM_BakCnt[2],                                                                  // BACKUP COUNT OF RAM 
SHOOT_CNT[3],                                                                   // SHOOTED PACKET COUNTS 
RESENT_CNT[3],                                                                  // Resend Data Max 3 Times
Upload_CNT[3],
RECHECK_CNT[3],                                                                 // Re try for connection in 60 Seconds
RespCheck,                                                                      // CHECK 0X0D FOR SMS RECIEVED 
SMS_LOC,                                                                        // LOCATION OF SMS IN SIM                                                                 
Reg_Error,                                                                      // SIM REGISTRATION ERROR 
GPRS_ModemErr,                                                                  // Modem Registration Error
Modem_NoResp,                                                                   // MODEM NO RESPONSE COUNT
Init_Time;                                                                      // MODEM INITIALIZATION TIME

//extern short
//RT;                                                                             // RUSH TURNING THRESOLD VALUE IN DEGREE

extern uint16_t
HLTH_FRQ,
HLTH_TIMER,

TCP_BackCnt[2],                                                                 // DATA BACKUP COUNTER SAVE AS HISTORY ON FLASH 
StandBy_Time,                                                                   // STANDBY TIME FOR SERVER HITTING                                                               

EMRGY_BKP_No,
EMRGY_PKTHit_Time,
ES_Time,

SMS_FAllBack_Check,
ERROR_Cnt,
GPRS_Count,                                                                     // GPRS DATA COUNTER 
ServerHit_Time,

RT;                                                                 // REQUESED TO HIT SERVER WITHIN SERVERHIT TIME 
                                                                    // GPRS DATA UPLOAD TIME 

extern uint32_t
Frame_Num,
Frame_Num_TER;

extern float 
HB,                                                                             // HARSH BREAKING 
HA;                                                                             // HARSH ACCELERATION 
                                                                            // HARSH TURNING


extern __no_init
FlagStatus 
Flag_SIM2;
#endif