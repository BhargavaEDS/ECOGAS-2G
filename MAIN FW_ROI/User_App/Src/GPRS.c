/******************** (C) COPYRIGHT 2018 EDS INDIA *****************************
* File Name     : GPRS.c					               *
* Author        : DILEEP SINGH                                                 *
* Date          : 24/01/2018                                                   *
* Description   : This file Configures GPRS & Deals with ITs functions         *
* Revision	: Rev0 			                                       *
*******************************************************************************/
/* Includes ------------------------------------------------------------------*/
#include "Main.h"
#include "App_Init.h"                                                           // STARTUP APP FUNCTIONS 
#include "GPRS.h"

/*---------- STATIC VARIABLE & FUNCTIONS -------------------------------------*/
FlagStatus 
Flag_MsgSrvr,
Flag_Hit_4Server,                                                               // Hit 4th Server Health Packet
Flag_GenCC,
Flag_EMG_UK_SMS,
Flag_PKTErr,
Flag_ACTV,
Flag_HCHK,
Flag_HealthCheck,
Flag_DFU,                                                                       // DEVICE FIRMWARE UPGRADE 
Flag_OTACFG,

Flag_DataAck,                                                                   // DATA ACKNOWLEDGE CONNECTION 
Flag_SendData,                                                                  // SEND DATA PACKET
Flag_TCPCloseAfterResp[3],                                                      // Socket Close after sending Response                                                          // TCP SERVER CONNECTION STATUS
Flag_Shoot_HP[2];
 
uint8_t
Cnt_UploadFail[3],
AID,
R_ID,
FNC_ID,
DO_STATUS;

extern FlagStatus
Flag_ACK[3],
Flag_SWAP_ENB,
Flag_H_A_SRVR,
Flag_H_A_SMS,
Flag_HitTime,
Flag_DeepSleep,


Flag_SMS_EMRN,
Flag_SMS_EMRF,
Flag_SMS_OVS,
Flag_SMS_TL,
Flag_SMS_GE,
Flag_SMS_GX,


Flag_SPIOK,
Flag_EMRGY_TMP,
Flag_STK_RPLY_GVN;

extern int 
P_Y,
R_X;

float
// Packet Generated Lat & Long
Pkt_Lat = 0.0,                                                                        // CURRENT GEO LATITUDE 
Pkt_Long = 0.0;                                                                       // CURRENT GEO LONGITUDE



static char
Loc_PktCnt,
Reply_No[15],
Random_Code[7],
RESP_BUFFER[256],
HP_BUFFER[100],
IP4_BUFFER[100],

EM_BUFFER[256],
RAM_BACKUP[2][15][256],                                                         // INITIAL BACKUP OF PACKETS ON RAM                            
SHOOT_PKTS[2][15][256],                                                         // SHOOT PACKETS COMES FROM RAM BACKUP OR MEMORY IC      
TCP_BACKUP[256];                                                                // PACKET DATA BACKUP BUFFER 



extern uint8_t 
SMS_ID,
TA;

extern uint16_t 
SleepAgainTime,
ACTUAL_PY,
ACTUAL_RX,
OFFSET_X,
OFFSET_Y;


uint8_t
Aert_ID,
SP_REQ,
CC_Bits;

/*----------------------------------------------------------------------------*/
static void Serial_SendData_GPRS(char);                                         // SEND DATA ON SERIAL (USART)=> SINGLE DATA
static void Serial_PutData_GPRS(char *, char);                                  // SEND STRING OF GIVEN LENGTH 
static void Serial_PutString_GPRS(char *);                                      // SEND STRING UNTILL STRING END 
static void Get_Backup(uint8_t );
static FlagStatus Verify_UploadData(char *);
void Ack_Upload(uint8_t);
static void WAIT_MODEM_CONNECT(uint8_t );
//static void Send_Config(uint8_t);
static void Get_NBRCell_CSQ(void);
static void Waiting_Reply(void);
static void Send_ACTV_HCHK_Resp(void);
static void Get_EMGY_SMS(void);
static void delay(uint8_t nTime);
static void CC_Data(uint8_t SRC);
static void CC_Data_TER(uint8_t SRC);
static void Refresh_Data(void);




void INIT_USART_GPRS(void);                                                     // INITIALIZE GPRS USART 
void INIT_GPRS_Modem(void);
void Hit_TCPServer(uint8_t);
void Read_SMS(void);
void Send_SMS(uint8_t,FlagStatus);
void Get_CellLocation(void);
void Check_Signal_Nw_GPRS(void);
void Check_Config(void);
void Get_NBRData(void);
void Swap_OPS(void);
void Get_HLTH_PKT(void);
void TAKE_FUL_BKP(void);



extern uint8_t LIS3DH_WriteReg(uint8_t Reg, uint8_t Data);

/*---------- EXTERN VARIABLE & FUNCTIONS -------------------------------------*/
extern float 
Accel_WK_Thrs,

Geo_Lat,                                                                        // CURRENT GEO LATITUDE 
Geo_Long;                                                                       // CURRENT GEO LONGITUDE

extern char 
OS_Value[7],
OS_LAT[15],
OS_LON[15];

extern FlagStatus
Flag_GETMNO,
Flag_ReadData,

Flag_Hit_EMRServ,
Flag_OVS,
Flag_BattLo_Alert,

Flag_EWT,
Flag_Power_RNC,
Flag_Remove,
Flag_IgnOn,                                                                     // IGNITION  TURNED ON EVENT
Flag_IgnOff,                                                                    // IGNITION  TURNED OFF EVENT
Flag_DIN1,                                                                      // MOMENTARY INPUT 1 FLAG
Flag_DIN2,                                                                      // MOMENTARY INPUT 2 FLAG
Flag_DIN3,                                                                      // MOMENTARY INPUT 3 FLAG
Flag_DIN4,                                                                      // MOMENTARY INPUT 4 FLAG

Flag_IBVChg,
Flag_SysReset,

Flag_MODULE_M66_RST,

Flag_GEOEntry,
Flag_GEOExit,

Flag_HB,
Flag_HA,
Flag_RT;


extern uint8_t
DS,
Wake_Mode,
FOTA_IMAGE,

// gnss
FenceArea,
GPS_Visible_Satellite,                                                          // VISIBLE SATELLITE FROM GPS SATELLITES SYSTEM
IRNSS_Visible_Satellite,

EM_Tout;

extern uint16_t
OVS_DeadTime;

extern float
x_g,
y_g,
z_g,
X_avg,
Y_avg,
Z_avg;
/*----------------------------------------------------------------------------*/

GPRS_InitTypeDef                        GPRSData;
FTP_InitTypeDef                         DFU_ftp;
NBR_InitTypeDef                         NBRCell[4];



/*----- VARIABLES ------------------------------------------------------------*/
FlagStatus
Flag_TILT_Alert,
Flag_FlashError,
Flag_MAIN_PKT,
Flag_TER_PKT,
Flag_Serial,
//EXTERN FOR OTHER PAGES
Flag_STOPMSG,

Flag_Tampered,
Flag_BoxTemper,
Flag_ServerConf[3],                                                                // CONFIGURATION SET BY SERVER 

Flag_EA_OFF,

Flag_SWAP_SAME,
Flag_SWAPCMD_OK,
Flag_STK_RNR,

Flag_GetCGREG,                                                                  // GET GPRS REGISTRATION STATUS
Flag_GPRSTimeFix,                                                               // GPRS CELL TIME RECIEVED 
Flag_Error,                                                                     // DATA UPLOAD ERROR 
Flag_GPRSUpdate,                                                                // SERVING GPRS MODEM INTERRUPT REQUEST 

Flag_BoxTemper_Closed,
Flag_DT,                                                                        // DEVICE TAMPER = EMERGENCY WIRE CUT
Flag_DTC,                                                                       // DEVICE TAMPER RECOVERED = EMERGENCY WIRE RECONNECTED
Flag_ID,                                                                        // IDLE STATUS INDICATOR

// GLOBLE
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
Flag_ModemOK,                                                                   // GPRS SENT COMMAND SUCCESS RESPONSE 
Flag_GPRSFix,                                                                   // GPRS LOCATION FIXED 
Flag_ValidNetwork,                                                              // VALID NETWORK DETECTED
Flag_WrongIMEI,                                                                 // WRONG IMEI NUMBER 
Flag_APNSet,                                                                    // APN NAME SET 
Flag_CellChange;                                                                // CELL CHANGED 


char
TCP_ServerData[256],
CC_Source[100], 
CC_Source_TER[50], 
// EXTERN FOR OTHER FILES 
SW_Ver[10] = { FW_VER },                                                            // CURRENT SOFTWARE VERSION
SW_VER[10],
Config_Buffer[2210],
Last_HitTime[3][3],  
PWD_IN[5]="EDS",
EMRGY_PKT[10][256],

GPRS_Buffer[500],                                                               // GPRS DATA BUFFER 
GPRS_MsgBuffer[256],                                                            // GPRS MESSAGE BUFFER FOR SMS OR CONFIG                    
URC_Buffer[256],
GPRS_SendBuffer[512],                                                           // GENERAL PURPOSE GPRS SEND BUFFER 

DFU_Mob[16],                                                                    // DFU REQUESTING MOBILE NUMBER 

SRVR_IP[4][50];                                                                  // TCP IP 

uint8_t
//DOMAIN[3][4],                                                                   // DOMAIN
EMRGY_UPLD,
EMRGY_PKT_No,

SIM_SWAPTimer,
SIM_Err,

Server_AckTime[2],                                                              // TIME GAP BETWEEN CONTINUOUS HITTING HISTORY PACKETS

Speed_Limit,                                                                    // SPEED LIMIT OF VEHICLE 
RAM_BakCnt[2],                                                                  // BACKUP COUNT OF RAM 
SHOOT_CNT[3],                                                                   // SHOOTED PACKET COUNTS 
RESENT_CNT[3],                                                                  // Resend Data Max 3 Times
Upload_CNT[3],
RECHECK_CNT[3],                                                                 // Re try for connection in 60 Seconds
ChkSMS_Time,                                                                    // SMS CHECK INTERNAL 
RespCheck,                                                                      // CHECK 0X0D FOR SMS RECIEVED 
SMS_LOC,                                                                        // LOCATION OF SMS IN SIM                                                                 
GPRS_ModemErr,                                                                  // Modem Registration Error
Reg_Error,                                                                      // SIM REGISTRATION ERROR 
Modem_NoResp,                                                                   // MODEM NO RESPONSE COUNT
Init_Time;                                                                      // MODEM INITIALIZATION TIME


uint16_t
Trans_Time,
Time2Sleep = 0, // Dsiabled by default
IDL_Time,
HLTH_FRQ = 3600,
HLTH_TIMER = 3600,

BKP_Uploaded[2],                                                                // BACKUP UPLOADED IN CURRENT CONNECTION CYCLE 
TCP_BackCnt[2],                                                                 // DATA BACKUP COUNTER SAVE AS HISTORY ON FLASH 
SRVR_Port[4],                                                                    // TCP PORT                                                                    
Active_Time,                                                                    // ACTIVE TIME FOR SERVER HITTING 
StandBy_Time,                                                                   // STANDBY TIME FOR SERVER HITTING                                                               
ED_Time,
ED_Timer,
StopMode_Time,

TER_ServerHit_Time = 300,
TER_HitTime,

EMRGY_BKP_No,
EMRGY_PKTHit_Time = 300,
ES_Time = 300,

SMS_FAllBack_Check,
GPRS_Count,                                                                     // GPRS DATA COUNTER 
ServerHit_Time = 60,
RT;                                                                 // REQUESED TO HIT SERVER WITHIN SERVERHIT TIME 
                                                                    
uint32_t
Frame_Num,
Frame_Num_TER;

float 
Prev_lat = 0.0,
Prev_lon = 0.0,
HB,                                                                             // HARSH BREAKING 
HA;                                                                             // HARSH ACCELERATION
                                                                             // HARSH TURNING 



__no_init
FlagStatus 
Flag_SIM2;

__no_init
extern FlagStatus
Flag_TxENB,
Flag_LogIn,
Flag_Debug_GNSS,
Flag_Debug_GPRS;

/*******************************************************************************
* Function Name : SWITCH_M66
* Description   : SWITCH ON/OFF L89 MODULE 
* Input         : REQUEST STATE 
* Output        : None
* Return        : None
*******************************************************************************/
void MODULE_M66(uint8_t state)
{
  switch(state)
  {
  case ENABLE       :  GPRS_ENB;  break;                                        /* ENABLE MODULE M66  */
  case DISABLE      :  GPRS_DSB;  break;                                        /* DISABLE MODULE M66 */
  default           :  GPRS_ENB;  break;
  }
}
/*******************************************************************************
* Function Name : INIT_GPRS_MODEM
* Description   : Initialize GPRS Modem
* Input         : string
* Output        : None
* Return        : None
*******************************************************************************/
void MODULE_M66_RST(void)
{
  uint16_t 
  GP_Counter;
  
  GP_Counter = 0;
/*---------- RESET GPRS DATA -------------------------------------------------*/
  Flag_GPRSFix = RESET;                                                         // GPRS FIX RESET
  sprintf(GPRSData.SIM_Present,"0");                                            // SET SIM PRESENT NO
  sprintf(GPRSData.Operator,"N.A");                                             // SET OPERATOR NAME 
  
  sprintf(GPRSData.Cell_ID,"N.A");                                              // SET CELL ID NONE
  sprintf(GPRSData.Mobile_No,"N.A.000000");                                     // SET MOBILE NUMBER NONE
  sprintf(Reply_No,"N.A.000000");
  sprintf(Random_Code,"N.A.00");
  sprintf(GPRSData.LAC,"N.A");
  GPRSData.MCC = 0;
  GPRSData.MNC = 0;
  
  GP_Counter = 4;
  while(GP_Counter)
  { 
    GP_Counter--;
    sprintf(NBRCell[GP_Counter].CELLID,"x"); 
    sprintf(NBRCell[GP_Counter].LAC,"x"); 
    NBRCell[GP_Counter].SIG = 0;
  }
  
  /*----- FLAG STATUS --------------------------------------------------------*/
  VTS_State = MODEM_INIT;                                                       // FIRST INITIALIZE GPRS MODEM  
  Flag_ModemRdy = RESET;                                                        // MODEM READY RESET       
  Flag_ValidNetwork = RESET;                                                    // VALID NETWORK RESET 
  Flag_APNSet = RESET;                                                          // APN NAME RESET 
  Flag_NoResp = SET;                                                            // INITIAL NO RESPONSE FROM MODEM 
  Init_Time = 20;                                                               // MODEM INITIALIZATION TIME 20 SECONDS
  Flag_CellChange = SET;                                                        // AS TO INITIALIZE GPRS              
  ChkSMS_Time = 10;                                                             // CHECK SMS INTERVAL 60 SECONDS @ STARTUP

 

  MODULE_M66(DISABLE); 
  mSec_Delay(2000); IWDG_ReloadCounter();
  mSec_Delay(2000); IWDG_ReloadCounter();
  mSec_Delay(2000); IWDG_ReloadCounter();
  if(GPRS_ModemErr >= 5)
  {
    mSec_Delay(2000); 
    mSec_Delay(2000); IWDG_ReloadCounter();
  }
  MODULE_M66(ENABLE);

}

/*******************************************************************************
* Function Name : GPRS USART Initialization
* Description   : Initialization USART communication
* Input         : None
* Output        : None
* Return        : None
*******************************************************************************/
void INIT_USART_GPRS(void)
{
  GPIO_InitTypeDef              GPIO_InitStructure;
  USART_InitTypeDef             USART_InitStructure;
    
  GPIO_PinAFConfig(PORT_GPRSUSART,GPIO_PinSource10,GPIO_AF_1);                           // PIN MAPPED TO ALTERNATRE FUNCTION 
  GPIO_PinAFConfig(PORT_GPRSUSART,GPIO_PinSource9, GPIO_AF_1);                           // PIN MAPPED TO ALTERNATRE FUNCTION   
  
  /*---------- CONFIGURE USART1 AS ALTERNATE FUNCTION MODE & OPEN DRAIN ------*/
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;                                  // PIN MODE ALTERNATE FUNCTION 
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;                             // PIN @ MAX SPEED 
  GPIO_InitStructure.GPIO_OType = GPIO_OType_OD;                                // OUTPUT TYPE OPEN DRAIN                                       
  GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_NOPULL;                             // NO PULL UP / NO PULL DOWN 
  GPIO_InitStructure.GPIO_Pin   = GPRS_Tx;                                      // TX PIN OF MICRO
  GPIO_Init(PORT_GPRSUSART, &GPIO_InitStructure);                                    // INITIALIZE GPRS PORT
  
 /*---------- CONFIGURE USART1 RX AS ALTERNATE FUNCTION MODE & PULL UP ------*/
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;                                  // PIN IS INTERNALLY PULLED UP
  GPIO_InitStructure.GPIO_Pin = GPRS_Rx ;                                       // RX PIN OF MICRO
  GPIO_Init(PORT_GPRSUSART, &GPIO_InitStructure);                                    // INITIALIZE GPRS PORT

  
  /* USART1 configuration - for GPRS/GSM-------------------------------------*/
  /* USART1 configured as follow:
        - BaudRate = Define in Board Defination
        - Word Length = 8 Bits
        - One Stop Bit
        - No parity
        - Hardware flow control disabled (RTS and CTS signals)
        - Receive and transmit enabled
  */
   
  RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);                        // ENABLE USRAT 1 CLOCK
  USART_DeInit(GPRS_USART);                                                     // RESET TO DEFAULT STATE 

  USART_InitStructure.USART_BaudRate = BAUD_RATE_GPRS;                          // SET GPRS BAUDRATE  DEFINED IN HEADER FILE
  USART_InitStructure.USART_WordLength = USART_WordLength_8b;                   // 8 BIT
  USART_InitStructure.USART_StopBits = USART_StopBits_1;                        // 1 STOP
  USART_InitStructure.USART_Parity = USART_Parity_No;                           // PARITY NONE
  USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;// HARDWARE FLOW NONE
  USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;               // Rx & Tx ENABLED

  /* INITIALIZE USART 1 */
  USART_Init(GPRS_USART, &USART_InitStructure);                                 // INITIALIZE USART 1 

  /* Enable the USART Receive interrupt: this interrupt is generated when the
   USART1 receive data register is not empty */
  USART_ITConfig(GPRS_USART, USART_IT_RXNE, ENABLE);                            // ENABLE RECEIVE INTERRUPT

  /* Enable USART1 */
  USART_Cmd(GPRS_USART, ENABLE);                                                // ENABLE USART 1
}
/*******************************************************************************
* Function Name : Serial_SendData_GPRS
* Description   : Send Data to Modem
* Input         : one hex data only
* Output        : None
* Return        : None
*******************************************************************************/
static void Serial_SendData_GPRS(char SerialData)					// THIS FUNCTION SEND ONLY ONE HEX VALUE AT A TIME	
 {
   while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);		// WAIT FOR COMPLETE TRANMISSION TILL FLAG IS 0 
     
   GPRS_USART->TDR = (SerialData & (uint16_t)0x01FF);                           // WRITE IN DATA REGISTER OF GPRS FOR SENDING NEXT DATA
 }
/*******************************************************************************
* Function Name  : Serial_PutData
* Description    : Print a string on the GPRS Modem till place define
* Input          : A String up to given place
* Output         : None
* Return         : None
*******************************************************************************/
static void Serial_PutData_GPRS(char *s, char Place)                                   // THIS FUNCTION SEND A STRING'S CHARACTERS UPTO GIVEN PLACE 
{  
  mSec_Delay(10);
  while (*s != '\0' && Place)
  {
    Place--;                                                                    // PUT DATA TO USART UPTO NUMBER OF PLACE AS POINTER BY POINTER 
    while(USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);                // WAIT UNTILL LAST TRANSMISSION COMPLETES
    GPRS_USART->TDR = (*s & (uint16_t)0x01FF);                                  // WRITE IN DATA REGISTER OF GPRS FOR SENDING NEXT DATA
    s++;                                                                        // INCREMENT POINTER
    mSec_Delay(2);                                                              // WAIT FOR 2 MILI SECOND
  };
   mSec_Delay(5);                                                               // WAIT FOR 5 MILI SECOND
}
/*******************************************************************************
* Function Name  : Serial_PutString
* Description    : Print a string on the GPRS Modem
* Input          : A String till null character
* Output         : None
* Return         : None
*******************************************************************************/
static void Serial_PutString_GPRS(char *s)                                             // THIS FUNCTION SEND STRING'S CHARACTER TILL NULL CHARACTER
{  
  mSec_Delay(10);
  while (*s != '\0')                                                            // PUT STRING OVER USART TILL NULL CHARACTER 
  {
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);               // WAIT UNTILL LAST TRANSMISSION COMPLETES
    GPRS_USART->TDR = (*s & (uint16_t)0x01FF);                                  // WRITE IN DATA REGISTER OF GPRS FOR SENDING NEXT DATA
    s++;                                                                        // INCREMENT POINTER
    delay(20);                                                                     
  };
   //mSec_Delay(5);                                                               // WAIT FOR 5 MILI SECOND

}
static void delay(uint8_t nTime)
{
  while(nTime != 0)
  {
    __NOP();
    nTime--;
  }  
}
/*******************************************************************************
* Function Name : Modem_PutString_GPRS
* Description   : Send data to Modem and add 13(LF) at the end
* Input         : string
* Output        : None
* Return        : None
*******************************************************************************/
void Modem_PutString(char *s)                                                   // THIS FUNCTION SENDS A STRING TO GPRS MODEM AND ADD LF AT THE END 
{
 char *Ptr;
 Ptr = 0;
 
 if(Ptr = strstr((char*)GPRS_Buffer,"OK")){*Ptr = ' ';Ptr ++;*Ptr = ' ';}; 
 GPRS_Count = 0;   
 mSec_Delay(10);
 Flag_ModemOK = RESET;
  while (*s != '\0')
  {
   while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);		// WAIT FOR COMPLETE TRANSMISSION TILL FLAG IS 0
     
   if(*s == '*')GPRS_USART->TDR = (0x22 & (uint16_t)0x01FF);                    // REPLACE * BY "
   else GPRS_USART->TDR = (*s & (uint16_t)0x01FF);                              // SEND NEXT STRING VALUE
   s++;                                                                        // INCREMENT POINTER 
   mSec_Delay(2);
  };
  mSec_Delay(5);
  
  while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);	                // WAIT FOR COMPLETE TRANSMISSION TILL FLAG IS 0
  GPRS_USART->TDR = (13 & (uint16_t)0x01FF);					// SEND DATA BYTE 13
  
  while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);	                // WAIT FOR COMPLETE TRANSMISSION TILL FLAG IS 0
  GPRS_USART->TDR = (10 & (uint16_t)0x01FF);					// SEND DATA BYTE 13
  
}
/*******************************************************************************
* Function Name : INIT_GPRS_MODEM
* Description   : Initialize GPRS Modem
* Input         : string
* Output        : None
* Return        : None
*******************************************************************************/
void INIT_GPRS_Modem(void)                                                      // THIS FUNCTION INITIALIZE THE MODEM FOR WORKING 
{
  
  uint16_t GP_Counter;
  char *Ptr,*DPtr,TM;
  
  Ptr  = NULL;
  DPtr = NULL;
  GP_Counter = 0;
  Modem_PutString("ATI");WAIT_MODEM_RESP(2); 
 
#if defined(SENSORISE) 
     Modem_PutString("AT+CFUN=4");
     mSec_Delay(5000);
     Modem_PutString("AT+CRSM=214,28539,0,0,12,*FFFFFFFFFFFFFFFFFFFFFFFF*");
     WAIT_MODEM_RESP(5); 
     Modem_PutString("AT+CRSM=214,28542,0,0,11,*FFFFFFFFFFFFFFFFFFFFFFFF*");
     WAIT_MODEM_RESP(5); 
     Modem_PutString("AT+CFUN=1");
     Modem_PutString("AT+STKTR=*810301250082028281830100*");WAIT_MODEM_RESP(5); 
#elif defined(TAISYS)  || defined(TAISYS_VB) ||  defined(TAISYS_AB)  // defined(TAIAIRBSNL)  
     Modem_PutString("AT+CFUN=4");
     mSec_Delay(5000);
     Modem_PutString("AT+CRSM=176,28539,0,0,12");
     WAIT_MODEM_RESP(5); 
     Modem_PutString("AT+CRSM=214,28539,0,0,12,\"FFFFFFFFFFFFFFFFFFFFFFFF\"");
     WAIT_MODEM_RESP(5); 
     Modem_PutString("AT+CFUN=1");
#endif 
     
     Modem_PutString("AT+QSTK?");WAIT_MODEM_RESP(10);  
     if(strstr(GPRS_Buffer,"STK: 0"))
     {
       Modem_PutString("AT+QSTK=1");WAIT_MODEM_RESP(20);
       MODULE_M66_RST();
     }
     else 
     {
       GPRSData.IMEI_No[15] = 0;                                                  // SET IMEI NUMBER                                  
       Modem_PutString("AT+QSTK=1");    WAIT_MODEM_RESP(5);                       // ENABLE STK
       Modem_PutString("AT+IFC=0,0");   WAIT_MODEM_RESP(5);                       // HANDSHAKING NONE
       Modem_PutString("AT+CMGF=1");    WAIT_MODEM_RESP(5);                       // ENABLE TEXT MODE
       Modem_PutString("AT+QSIMSTAT=1");WAIT_MODEM_RESP(5);                       // ENABLE SIM STATUS REPORTING
       Modem_PutString("AT+CTZU=2");    WAIT_MODEM_RESP(5);                       // UPDATE LOCALIZED TIME & TIME ZONE TO RTC 
       Modem_PutString("AT+CSCS=*IRA*");WAIT_MODEM_RESP(5);                       // LANGUAGE SET

       Modem_PutString("AT+QVBATT=0,3451,1");WAIT_MODEM_RESP(5);                      // SET UNDER VOLTAGE WARNING 
       Modem_PutString("AT+QVBATT=1,3300,1");WAIT_MODEM_RESP(5);                      // SET AUTO LOW VOLTAGE POWER DOWN 
       Modem_PutString("AT+QVBATT=2,4550,1");WAIT_MODEM_RESP(5);                      // SET AUTO LOW VOLTAGE POWER DOWN
       Modem_PutString("AT+QVBATT=3,4730,1");WAIT_MODEM_RESP(5);                      // SET AUTO LOW VOLTAGE POWER DOWN
       
       Modem_PutString("AT&W");WAIT_MODEM_RESP(5);
       
       GPRSData.SIM_Present[0] = '1';                                                 // MODEM RESPONDING i.e. SIM IS PRESENT

        
        Flag_WrongIMEI = SET;
        
        GPRS_Buffer[25] = 0;
        GPRS_Buffer[26] = 0;
        GPRS_Buffer[498] = 0;
        GPRS_Buffer[499] = 0;
        GPRS_Count = 0;
        Modem_PutString("AT+GSN");                                                    // REQUEST FOR IMEI NUMBER 
        TM = 5;
        while(TM)
        {
          if(strstr((char*)GPRS_Buffer,"OK"))                          
          {
           Ptr = strstr((char*)GPRS_Buffer,"GSN") + 5;                                // SET POINTER TO READ IMEI NUMBER 
           for(GP_Counter = 0;GP_Counter <=14; GP_Counter++,Ptr++)                    // EXTRACT 15 DIGIT IMEI NUMBER 
             {
               if(*Ptr < '0' || *Ptr > '9'){Flag_WrongIMEI = SET;break;}              // IF CHAR OTHER THAN NUMERIC IT MEANS WRONG IMEI NUMBER 
               GPRSData.IMEI_No[GP_Counter] = *Ptr;                                    // SAVE IMEI NUMBER                               
             };
           GPRSData.IMEI_No[GP_Counter] = 0;Flag_WrongIMEI = RESET; break;             // SET LAST LOCATION AS 0
           }
           
           if(Flag_Second == SET)
           {
             Flag_Second = RESET; 
             if(TM)TM--; 
             IWDG_ReloadCounter();               // DECREMENT UPLOAD TIME 
             if(GNSS_Time <= 1 ){GNSS_Time = GNSS_INTERVAL;if(Flag_GNSSFix){Get_Location();}};
             
             if(Flag_SerialConfig == SET)
             {
               Check_Config();
               Flag_SerialConfig = RESET;
             }
           };

        }
        GPRS_Count = 0;
       
       if(Flag_WrongIMEI == SET)
        {
         RTC_WriteBackupRegister(RTC_BKP_DR4,(((RTC_Time.RTC_Hours*3600)+(RTC_Time.RTC_Minutes*60)+RTC_Time.RTC_Seconds) << 8) | 'T');
         TAKE_FUL_BKP();
         SYSTEM_SW_RESET;
        }                                                                             // RESET IF IMEI NOT VALID

       
       memcpy(IMEI,GPRSData.IMEI_No,15); 
       IMEI[15] = 0;
       Modem_PutString("AT+CCID");WAIT_MODEM_RESP(5); 
       if(Flag_ModemOK)
       {
         if(Ptr = strstr((char*)GPRS_Buffer,"+CCID: "))
         {
           Ptr += 7;
           if(*Ptr == '"')
           {
             Ptr++;
             DPtr = strchr(Ptr,'"');
             if(((DPtr - Ptr) < 25) && (DPtr > Ptr))memcpy(GPRSData.ICCID,Ptr,DPtr - Ptr);
           }   
          }
         Flag_ModemOK = RESET; 
        }
       
        Modem_PutString("AT+CGREG=2");   WAIT_MODEM_RESP(5);                    // ENABLE REPORTING OF GPRS REGISTRATION WITH LAC DATA
        Modem_PutString("AT+CSMP=17,167,0,241");WAIT_MODEM_RESP(5);             // SET SMS TEXT MODE PARAMETERS DEFAULT VALUES
        Modem_PutString("AT+QSPN?");WAIT_MODEM_RESP(5);   
        Modem_PutString("AT+QENG=1,1");WAIT_MODEM_RESP(3);
        Modem_PutString("AT+CMEE=1");WAIT_MODEM_RESP(3);                        // Report Error with Verbose
       if(Flag_TxENB != SET && Flag_TxENB != RESET)Flag_TxENB = RESET;
     }
}
/*******************************************************************************
* Function Name : Hit_TCPServer
* Description   : Hit the Server
* Input         : SERVER 
* Output        : None
* Return        : None
*******************************************************************************/
void Hit_TCPServer(uint8_t SRVR)                                          // THIS FUNCTION IS ABOUT PROCESS OF HITTING SERVER
{
  static char Protocol_Ver[8] = "1.0.0";                                                      // PROTOCOL VERSION 
  
  FlagStatus 
  Flag_AddCC = RESET,
  Flag_CC_PKT = RESET,
  Flag_Login,
  Flag_EMG = RESET;
  char *Ptr,*DPtr;
  uint8_t Check_Sum = 0,pkt_cnt = 0,Upload_Pkt;
  uint64_t E_CKSM = 0;
  char buff[15];
  char loc_buffer[150];
 
  
  uint16_t 
  TCPMSS_DataCount,
  GP_Counter;
  uint32_t FlashAddress;
  
  
  TCPMSS_DataCount = 0;
  FlashAddress = 0;
  GP_Counter = 0;
  Ptr = NULL;
  DPtr = NULL;
  
  Flag_Login = RESET;
  Flag_HitTime = RESET;
  
  
  memset(loc_buffer,0,150);
  
  Hitting_Try++;
  TCPMSS_DataCount = 0;                                                         // PACKET LENGTH SET TO ZERO
  Flag_Error = RESET;                                                           // FLAG ERROR RESET
 
  Check_Signal_Nw_GPRS();                                                       // CHECK SIGNAL STRENGTH NETWORK REGISTRATION AND GPRS ATTACHMENT
  if(Flag_ValidNetwork == SET && Flag_APNSet == RESET)Set_APN();                // IF APN IS NOT VALID SET APN FIRST
  Flag_ModemOK = RESET;

  if(Flag_TCPConnect[SRVR] == RESET && Flag_APNSet == SET && GPRSData.Signal_Strength >= VALID_SIGNAL) 
   { 
      GPRS_Buffer[25] = 0;
      GPRS_Buffer[26] = 0;
      GPRS_Buffer[498] = 0;
      GPRS_Buffer[499] = 0;
      GPRS_Count = 0;
      
      Modem_PutString("AT+QIFGCNT=0");WAIT_MODEM_RESP(5);                        // SET FOREGROUND OR SET VIRTUAL USART 
      Modem_PutString("AT+QIDNSIP=1");WAIT_MODEM_RESP(5);                        // TO ENABLE DOMAIN NAME SUPPORT 
     
     
      Flag_Error = RESET;
      if(Flag_ModemOK == SET)                                                    
      {
        memset(loc_buffer,0,150); 
        Ptr = &loc_buffer[0];                                           // FIND THE BASE ADDRESS OF GPRS BUFFER
        
//        SRVR_Port[0] = 20050;
//        strcpy(SRVR_IP[0],"13.233.79.234");
        Flag_ModemOK = RESET;
        sprintf(Ptr,"AT+QIOPEN=%hu,*tcp*,*%s*,%hu",SRVR,&SRVR_IP[SRVR][0],SRVR_Port[SRVR]);// SAVE TCP CONNECT COMMAND AS STRING      

        GPRS_Buffer[25] = 0;
        GPRS_Buffer[26] = 0;
        GPRS_Buffer[498] = 0;
        GPRS_Buffer[499] = 0;
        GPRS_Count = 0;
       
        Flag_ModemOK = RESET;
        Modem_PutString(Ptr);WAIT_MODEM_CONNECT(SRVR);                           // SEND TCP CONNECT COMMAND TO GPRS WAIT FOR CONNECTION
      };
      if(Flag_ModemOK == SET && Flag_Error == RESET)
      {
          Upload_CNT[SRVR] = 0;
          Cnt_UploadFail[SRVR] = 0;
          Flag_TCPConnect[SRVR] = SET;                                          // SERVER CONNECTED         
          Flag_Login = SET;
          GPRS_Buffer[25] = 0;
          GPRS_Buffer[26] = 0;
          GPRS_Buffer[498] = 0;
          GPRS_Buffer[499] = 0;
          GPRS_Count = 0;
          RECHECK_CNT[SRVR] = 0;
          Modem_PutString("AT+QISRVC?");WAIT_MODEM_RESP(2);                     // Choose Connection Check first
          Ptr = strstr(GPRS_Buffer,"SRVC: 1");
          if(Ptr == 0)
          {
            Modem_PutString("AT+QISRVC=1");                                       // MOBILE STATION USED AS CLIENT
            WAIT_MODEM_RESP(5);  
          }// WAIT FOR MODEM RESPONSE
       }
      else
      {
         RECHECK_CNT[SRVR] = 75;                                                  // Reconnect after 60 Seconds
      }
     
   };
  
   Flag_SendData = RESET;mSec_Delay (100);                                                    // wait to see if any error generated
             
   if(Flag_Error == RESET && GPRSData.Signal_Strength >= VALID_SIGNAL && Flag_TCPConnect[SRVR] == SET)
   {
       if(Flag_Login == SET)Flag_DataAck = SET;                                 // No need to Acknowledge Data when hitting fisrt time
       else Ack_Upload(SRVR);                                                   // else ACKNOWLEDGE DATA BEFORE UPLOAD TO SERVER 
       mSec_Delay(100);
       if(Flag_Error == RESET && Flag_TCPConnect[SRVR] == SET && Flag_DataAck == SET)
       {    
           //if(SRVR == TER)Flag_Login = RESET;                                 // Login in TER 
           //else 
           if((Flag_Login == SET) && ((SRVR == MAIN) || (SRVR == TER)))
           {
              if(SRVR == MAIN)Modem_PutString("AT+QISEND=0");                      // ENABLE MODEM TO SEND DATA TO PRIMARY SERVER                        
              else if(SRVR == TER) Modem_PutString("AT+QISEND=1");                 // ENABLE MODEM TO SEND DATA TO SECONDARY SERVER
              else if(SRVR == EMR) Modem_PutString("AT+QISEND=2");                 // ENABLE MODEM TO SEND DATA TO TERTIARY SERVER
              mSec_Delay (200);                                                    // wait to see if any error generated
             
              if(Flag_Error == SET)Flag_TCPConnect[SRVR] = RESET;                      
              else Flag_SendData = SET;                                            // MODEM READY TO SEND DATA
            
              memset(loc_buffer,0,150);
              if(SRVR == TER)
              {
                  if(Last_Lat[0] == 0)sprintf(loc_buffer,"$DeviceName-%s,$IMEI-%s,$Firmware-%s,$Protocol-%s,$LastValidLocation-00.000000,N,000.000000,E\n", Vehicle.VRN,GPRSData.IMEI_No,SW_Ver,Protocol_Ver);
                  else sprintf(loc_buffer,"$DeviceName-%s,$IMEI-%s,$Firmware-%s,$Protocol-%s,$LastValidLocation-%s,N,%s,E\n", Vehicle.VRN,GPRSData.IMEI_No,SW_Ver,Protocol_Ver,Last_Lat,Last_Lon);                            
              }
              else
              {
                if(Protocol == UK)
                {
                  if(Last_Lat[0] == 0)sprintf(loc_buffer,"$LGN,%s,%s,%s,AIS140,00.0000000,000.000000,", Vehicle.VRN,GPRSData.IMEI_No,SW_Ver);
                  else                sprintf(loc_buffer,"$LGN,%s,%s,%s,AIS140,%s,%s,", Vehicle.VRN,GPRSData.IMEI_No,SW_Ver,Last_Lat,Last_Lon);
                  
                  Ptr = &loc_buffer[0];
                  E_CKSM = 0;
                  while(*Ptr != 0) 
                  { 
                    E_CKSM ^= *Ptr;
                    Ptr++;
                  }
                  memset(buff,0,10); 
                  
                  sprintf(buff,"%08llu",E_CKSM);
                  
                  
                  Ptr = &loc_buffer[0];
                  strcat(Ptr,buff);
                  strcat(Ptr,"*");
                }
                else if(Protocol == UK_PC)
                {
                 if(Last_Lat[0] == 0)sprintf(loc_buffer,"$%c,%s,%s,%s,%s,%s,00.0000000,N,000.000000,E*",HEADER_ID,VENDOR_ID,Vehicle.VRN,GPRSData.IMEI_No,SW_Ver,Protocol_Ver);
                  else sprintf(loc_buffer,"$%c,%s,%s,%s,%s,%s,%s,N,%s,E*",HEADER_ID,VENDOR_ID,Vehicle.VRN,GPRSData.IMEI_No,SW_Ver,Protocol_Ver,Last_Lat,Last_Lon);
                  
                  Ptr = &loc_buffer[0];
                  while(*Ptr != 0) 
                  {
                   //E_CKSM ^= *Ptr;
                   Check_Sum ^= *Ptr;
                   Ptr++;
                  }
                 memset(buff,0,9); 
                 //sprintf(buff,"%08llu",E_CKSM);
                 sprintf(buff,"%02X",Check_Sum);
                 
                 Ptr = &loc_buffer[0];
                 strcat(Ptr,buff);
                }
                else if(Protocol == NIC_PC || Protocol == BSNL_MH)
                {
                   if(Protocol == BSNL_MH)
                   {
                     if(Flag_GNSSFix == SET)
                     {
                       sprintf(loc_buffer,"$LGN,%s,%s,%s,%s,AIS140,%s%s",VENDOR_ID,Vehicle.VRN,GPRSData.IMEI_No,SW_Ver,GNSSData.LAT,GNSSData.LON);
                       loc_buffer[strlen(loc_buffer) - 1] = 0;
                     }
                     else
                       sprintf(loc_buffer,"$LGN,%s,%s,%s,%s,AIS140,00.0000000,N,000.000000,E",VENDOR_ID,Vehicle.VRN,GPRSData.IMEI_No,SW_Ver);
                     Ptr = &loc_buffer[0];
                     Check_Sum = 0;
                     while(*Ptr != 0) 
                     { 
                         Check_Sum ^= *Ptr;
                         Ptr++;
                     }
                     memset(buff,0,10); 
                     sprintf(buff,"*%02X",Check_Sum);
                     strcat(Ptr,buff);
                   }
                   else
                   {
                      if(Flag_GNSSFix == SET)
                       sprintf(loc_buffer,"$LGN,%s,%s,%s,AIS140,%10.7f,%010.6f",Vehicle.VRN,GPRSData.IMEI_No,SW_Ver,Geo_Lat,Geo_Long);
                      else
                       sprintf(loc_buffer,"$LGN,%s,%s,%s,AIS140,00.0000000,000.000000",Vehicle.VRN,GPRSData.IMEI_No,SW_Ver);
                   
                      // NIC Odisha
                      if(strcmp(&SRVR_IP[MAIN][0],"odisha") > 0)
                      {
                        Ptr = &loc_buffer[0];
                        while(*Ptr != 0) 
                        {
                          E_CKSM ^= *Ptr;
                          Ptr++;
                        }
                        memset(buff,0,9); 
                        sprintf(buff,",%08llu*",E_CKSM);
                        strcat(loc_buffer,buff);     
                      }
                      else
                      {
                        strcat(loc_buffer,"*");
                      }
                   
                   
                   }
                }   
                else                         
                {
                  if(Last_Lat[0] == 0)sprintf(loc_buffer,"$DeviceName-%s$IMEI-%s$Firmware-%s$Protocol-%s$LastValidLocation-00.000000N000.000000E\n", Vehicle.VRN,GPRSData.IMEI_No,SW_Ver,Protocol_Ver);
                  else sprintf(loc_buffer,"$DeviceName-%s$IMEI-%s$Firmware-%s$Protocol-%s$LastValidLocation-%sN%sE\n", Vehicle.VRN,GPRSData.IMEI_No,SW_Ver,Protocol_Ver,Last_Lat,Last_Lon);              
                }                
              }
              
              if(Flag_TCPConnect[SRVR] == SET && Flag_SendData == SET)
              {
                Flag_Login = RESET; 
              
                Serial_PutString_GPRS(loc_buffer); GPRS_Count = 0; 
                goto END_UPLOAD;
              }
           }
           
           if(Flag_Login == RESET)
           {
             if(SRVR == MAIN)Modem_PutString("AT+QISEND=0");                      // ENABLE MODEM TO SEND DATA TO PRIMARY SERVER                        
             else if(SRVR == TER) Modem_PutString("AT+QISEND=1");                 // ENABLE MODEM TO SEND DATA TO SECONDARY SERVER
             else if(SRVR == EMR) Modem_PutString("AT+QISEND=2");                 // ENABLE MODEM TO SEND DATA TO TERTIARY SERVER
             mSec_Delay (200);                                                    // wait to see if any error generated
             
             if(Flag_Error == SET)Flag_TCPConnect[SRVR] = RESET;                      
             else Flag_SendData = SET;                                            // MODEM READY TO SEND DATA
           }
           
         };
   }
    
   if(Flag_SendData == RESET || Flag_TCPConnect[SRVR] == RESET) goto END_UPLOAD;                                  // SEND BACKUP DATA IF ANY 
   else 
   {
     if(SRVR != EMR)
     {
      if(SHOOT_PKTS[SRVR][0][0] == 0 && SHOOT_CNT[SRVR] == 0)
      {
         RESENT_CNT[SRVR] = 0; // Initial Shooting
         Upload_CNT[SRVR] = 0;
         if(RAM_BakCnt[SRVR] > 0)
         {
           
           // LIFO Implementation
           pkt_cnt = 0;Upload_Pkt = 0;
           pkt_cnt = RAM_BakCnt[SRVR];
           while(pkt_cnt)
           { 
              if(pkt_cnt)pkt_cnt--;
              memcpy(&SHOOT_PKTS[SRVR][SHOOT_CNT[SRVR]][0],&RAM_BACKUP[SRVR][Upload_Pkt][0],256);
              if(SHOOT_CNT[SRVR] != 0)Ptr = &SHOOT_PKTS[SRVR][SHOOT_CNT[SRVR]][0];    
              SHOOT_CNT[SRVR]++;
              if(SHOOT_CNT[SRVR] > 14)break;
              Upload_Pkt++;
           }
           memmove(&RAM_BACKUP[SRVR][0][0],&RAM_BACKUP[SRVR][SHOOT_CNT[SRVR]][0],(15-SHOOT_CNT[SRVR])*256);
           RAM_BakCnt[SRVR] = RAM_BakCnt[SRVR] - SHOOT_CNT[SRVR];
           memset(&RAM_BACKUP[SRVR][RAM_BakCnt[SRVR]][0],0,(15-RAM_BakCnt[SRVR])*256);
         }
       }
      else
      {
        RESENT_CNT[SRVR]++;                                                     // Inc Resent Count
        if(RESENT_CNT[SRVR] > 4)                                                // If Greater than 3 Times re-send
        {
           RESENT_CNT[SRVR] = 0;                                                // Discard Packet
           memmove(&SHOOT_PKTS[SRVR][0][0],&SHOOT_PKTS[SRVR][1][0],14*256);
           memset(&SHOOT_PKTS[SRVR][14][0],0,256);                              // Blank last bank
           SHOOT_CNT[SRVR]--;                                                   // Decrement count
        }
      }  
     }
   }
   
SEND_BACKUP : 
   GPRS_Count = 0;
   IWDG_ReloadCounter();                                                        // RELOAD WATCHDOG COUNTER
   if(Flag_Error == RESET && Flag_TCPConnect[SRVR] == SET && Flag_SendData == SET)
   {

     if(SRVR == EMR)
     {
  SEND_EMR:
     while(EMRGY_PKT_No > 0)
       {
         Flag_EMG = SET;
         if(EMRGY_PKT_No)EMRGY_PKT_No--;
         Ptr = &EMRGY_PKT[EMRGY_PKT_No][0];
        // if(Verify_UploadData(Ptr) == SET)   // Verify Upload for emergency removed as packet is lessthan 200 and there is a check for history garbage
        // { 
           GP_Counter = 0;
           E_CKSM  = 0;Check_Sum = 0;
           while(*Ptr != '\0') 
            {    
             Check_Sum ^= *Ptr;
             E_CKSM += *Ptr;
             Ptr++;
             GP_Counter++;
             if(GP_Counter > 240){GP_Counter = 0; break;}
            }
           memset(buff,0,15);
           
           if(Protocol == NIC_PC)
           {
             if(strcmp(&SRVR_IP[MAIN][0],"odisha") > 0)
               sprintf(buff,",%04llu*",E_CKSM);
             else 
               sprintf(buff,"*%04llu",E_CKSM);
           }
    
           else if(Protocol == BSNL_MH)sprintf(buff,"%02X",Check_Sum);
           else sprintf(buff,"%08llu",E_CKSM);
           
           Ptr = &EMRGY_PKT[EMRGY_PKT_No][0];                                    // FIND BASE ADDRESS OF UPLOADING BACKUP PACKET
           strcat(Ptr,buff);
           TCPMSS_DataCount += strlen(Ptr); 
           Flag_HitTime = SET;
           Serial_PutString_GPRS(Ptr); 
           GPRS_Count = 0; 
           Serial_SendData_GPRS(10);
         // }
          memset(Ptr,0,256);
          if(TCPMSS_DataCount > 1000) goto END_UPLOAD; //1000
       }
     
      if(Flag_Error == SET)
      {
        GPRS_Buffer[25] = 0;
        GPRS_Buffer[26] = 0;
        GPRS_Buffer[498] = 0;
        GPRS_Buffer[499] = 0;
        GPRS_Count = 0;
        Flag_TCPConnect[SRVR] = RESET;                                      // RESET TCP CONNECTION STATUS 
        if(SRVR == MAIN)Modem_PutString("AT+QICLOSE=0");                    // CLOSE PRIMARY SERVER  
        else if(SRVR == TER) Modem_PutString("AT+QICLOSE=1");                               // CLOSE SECONDARY SERVER 
        else if(SRVR == EMR) Modem_PutString("AT+QICLOSE=2");                               // CLOSE SECONDARY SERVER 
        WAIT_MODEM_RESP(5);                                                 // WAIT FOR RESPONSE 
        goto END_UPLOAD;
      }        
    
      if(TCPMSS_DataCount > 256) goto END_UPLOAD;  //1000                              // TCP_MSS MAX SIZE IS 1024 SO NO MORE DATA IN SINGLE PACKET

    
     if(EMRGY_BKP_No > 0)
      {
        Ptr = &EMRGY_PKT[EMRGY_PKT_No][0];
        memset(Ptr,0,256);                                                    // SET TCP SERVER DATA TO ZERO 
        
        if(SRVR == EMR){FlashAddress = SPIFLASH_EMRGCY + EMRGY_BKP_No * 0x100;}

        
        SPI_FLASH_BufferRead(Ptr,FlashAddress,256);                           // READ DATA FROM FLASH MEMORY  
        //if(Verify_UploadData(Ptr) == RESET)memset(Ptr,0,256);
        if(EMRGY_PKT[0][0] == 0xFF)memset(Ptr,0,256);
        else if(EMRGY_PKT[0][0] == 0)memset(Ptr,0,256);
        else if(EMRGY_PKT_No < 9)EMRGY_PKT_No++;
        else goto END_UPLOAD;
        
       EMRGY_UPLD++;
       
       if(EMRGY_BKP_No)
        {
          EMRGY_BKP_No--;
          if(EMRGY_BKP_No == 0)
          {
            memset(loc_buffer,0,150);
            FlashAddress = SPIFLASH_CONFIG;
            sprintf(loc_buffer,"Backup1-%hu,Backup2-%hu,EMRGY-%hu",TCP_BackCnt[MAIN],TCP_BackCnt[TER],EMRGY_BKP_No);  
            if(Flag_SPIOK == SET)
            {
              SPI_FLASH_SectorErase(FlashAddress);
              SPI_FLASH_PageWrite(loc_buffer,FlashAddress,strlen(loc_buffer));
            };
          }
         }
        goto SEND_EMR;
      }
     
     
     if(Flag_EMG)goto END_UPLOAD;
     }
     else 
     {
     
      if(Flag_Shoot_HP[SRVR]){Flag_HitTime = SET; Flag_Shoot_HP[SRVR] = RESET; TCPMSS_DataCount += strlen(HP_BUFFER); Serial_PutString_GPRS(HP_BUFFER); GPRS_Count = 0; Serial_SendData_GPRS(10);}
     
       while(Upload_CNT[SRVR] < SHOOT_CNT[SRVR])                                                    
       {   
           if(Upload_CNT[SRVR] > 14)break;
           
           // ,h,-> ,H, // set flag
           Ptr = &SHOOT_PKTS[SRVR][Upload_CNT[SRVR]][0];mSec_Delay(1);                                    // FIND BASE ADDRESS OF UPLOADING BACKUP PACKET
           if(strstr(Ptr,",h,"))
           {
            Ptr = strstr(Ptr,",h,");
            *(Ptr+1) = 'H';
           }
                    
           if(Verify_UploadData(&SHOOT_PKTS[SRVR][Upload_CNT[SRVR]][0]) == SET)
           {

            if((Protocol == UK_PC && SRVR == MAIN) || Protocol == BSNL_MH)
            {
                 if(strstr(&SHOOT_PKTS[SRVR][Upload_CNT[SRVR]][0],",CC,12,") || strstr(&SHOOT_PKTS[SRVR][Upload_CNT[SRVR]][0],",OT,12,"))
                  {
                    if(DPtr = strstr(&SHOOT_PKTS[SRVR][Upload_CNT[SRVR]][0],")*"))
                    { 
                      memset(DPtr,0,4);
                      pkt_cnt = strlen(&SHOOT_PKTS[SRVR][Upload_CNT[SRVR]][0]);
                      Flag_CC_PKT = SET;
                    }
                  }
                  else 
                  {
                    if(DPtr = strstr(&SHOOT_PKTS[SRVR][Upload_CNT[SRVR]][0],")*"))
                    {
                      DPtr++;
                      memset(DPtr,0,4);
                    }
                  }
              }    
            else 
            {
                if((/*(Protocol == DIMTS_PC && SRVR == MAIN) ||*/ (SRVR == TER)) && (strstr(&SHOOT_PKTS[SRVR][Upload_CNT[SRVR]][0],",CC,12,")))
                {
                  if(SRVR == TER)
                  { 
                    DPtr = strstr(&SHOOT_PKTS[SRVR][Upload_CNT[SRVR]][0],",*");
                    DPtr -= 2;
                    memset(DPtr,0,5);
                    
                    if(DPtr = strstr(&SHOOT_PKTS[SRVR][Upload_CNT[SRVR]][0],",,"))
                    { 
                      DPtr++;
                      memcpy(loc_buffer,DPtr + 1, strlen(DPtr));
                      *(DPtr+1) = 0;
                      
                      pkt_cnt = strlen(&SHOOT_PKTS[SRVR][Upload_CNT[SRVR]][0]);
                      Flag_CC_PKT = SET;
                    }
                  }
//                  else if(Protocol == DIMTS_PC)
//                  { 
//                    DPtr = strstr(&SHOOT_PKTS[SRVR][Upload_CNT[SRVR]][0],",,");
//                    DPtr -= 4;
//                    memset(DPtr,0,5);
//                  }
                  pkt_cnt = strlen(&SHOOT_PKTS[SRVR][Upload_CNT[SRVR]][0]);
                  Flag_CC_PKT = SET;
                }
                else 
                {
                  if((Protocol == NIC_PC && SRVR == MAIN) || Protocol == BSNL_MH)                     // NIC_PC
                  {
                   if(DPtr = strstr(&SHOOT_PKTS[SRVR][Upload_CNT[SRVR]][0],"(0,0,0)")) 
                   { 
                     DPtr += 0;
                     memset(DPtr,0,5);
                     Flag_AddCC = SET;
                   }                 
                  }
                  else
                  {
                   if(DPtr = strstr(&SHOOT_PKTS[SRVR][Upload_CNT[SRVR]][0],",*")) 
                   { 
                    DPtr -= 2;
                    memset(DPtr,0,5);
                   }
                   

if((Protocol == UK) && (SRVR == MAIN))
{
    Ptr = &SHOOT_PKTS[SRVR][Upload_CNT[SRVR]][0];
    DPtr = strchr(Ptr,'*');

    if(DPtr != NULL)
    {
        /* Remove initial placeholder XX,* */
        if((DPtr - Ptr >= 4) &&
           (DPtr[-1] == ',') &&
           (DPtr[-4] == ','))
        {
            *(DPtr - 3) = '\0';
        }
        /* Remove previously calculated checksum XX* */
        else if((DPtr - Ptr >= 3) &&
                (DPtr[-3] == ','))
        {
            *(DPtr - 2) = '\0';
        }
    }
}
else
{
    if((DPtr = strstr(&SHOOT_PKTS[SRVR][Upload_CNT[SRVR]][0],",*")) != NULL)
    {
        DPtr -= 2;
        memset(DPtr,0,5);
    }
}

                  }
                }
            }            

             Ptr = &SHOOT_PKTS[SRVR][Upload_CNT[SRVR]][0];
             
             if(((Protocol == NIC_PC) && (SRVR == MAIN)) || Protocol == BSNL_MH )                          // NIC_PC
             {
               if(Protocol == BSNL_MH)
               {
                 Check_Sum = 0x00;
                 while(*Ptr != 0) 
                 {
                   Check_Sum ^= *Ptr;
                   Ptr++;
                 }
               }
               else
               {
                 while(*Ptr != 0) 
                 { 
                   E_CKSM ^= *Ptr;
                   Ptr++;
                 }
               }
             }
             else
             {
               while(*Ptr != 0) 
               {
                 Check_Sum ^= *Ptr;
                 Ptr++;
               }
             }
            
             if(Flag_CC_PKT == SET)
             {
              if(SRVR == TER)
              {
                TCPMSS_DataCount += strlen(CC_Source_TER);
                Ptr = &CC_Source_TER[0];
              }
              else 
              {
                TCPMSS_DataCount += strlen(CC_Source);
                Ptr = &CC_Source[0];
              }
                           
              while(*Ptr != 0) 
               {
                 E_CKSM ^= *Ptr;
                 Check_Sum ^= *Ptr;
                 Ptr++;
               }
              if((Protocol == UK_PC) && (SRVR == MAIN))
              {
                SHOOT_PKTS[SRVR][Upload_CNT[SRVR]][pkt_cnt] = ')';
                
                Ptr = &SHOOT_PKTS[SRVR][Upload_CNT[SRVR]][pkt_cnt];
                while(*Ptr != 0) 
                 {
                   E_CKSM ^= *Ptr;
                   Check_Sum ^= *Ptr;
                   Ptr++;
                 }
              }

            }
              memset(buff,0,9);
                         
              if(SRVR == TER || Protocol == UK)
              {
                  if(SRVR == MAIN)sprintf(buff,"%02X*",Check_Sum);  
                  else sprintf(buff,"%02X,",Check_Sum);
              }
              else if((Protocol == UK_PC && SRVR == MAIN) || Protocol == BSNL_MH)
              {
                    memset(buff,0,9);
                    sprintf(buff,"*%02X",Check_Sum);
              }
              else if((Protocol == NIC_PC) && (SRVR == MAIN))                        // NIC_PC
              {
                DPtr = strstr(&SHOOT_PKTS[SRVR][Upload_CNT[SRVR]][0],"XX,*");
                if(DPtr > 0)*DPtr = 0;
                if(Flag_AddCC == SET)
                {
                  Flag_AddCC = RESET;
                  memset(buff,0,10);
                  //if(Protocol == BSNL_NIC || Protocol == NIC_PC)sprintf(buff,"%08llu,*",E_CKSM); // done as requested by Jitender and Prakash on 1-02-24
                  //else sprintf(buff,"%04llu*",E_CKSM);
                }
                sprintf(buff,"%04llu*",E_CKSM);
              }          
              else 
              {
                  memset(buff,0,9);
                  sprintf(buff,"%02X,*",Check_Sum); 
              }
                 
              Ptr = &SHOOT_PKTS[SRVR][Upload_CNT[SRVR]][0];                       // FIND BASE ADDRESS OF UPLOADING BACKUP PACKET
             
              if(SRVR != TER)strcat(Ptr,buff);

//              if(SRVR == TER)
//              {               
//                  if(Flag_ReCheck == RESET)
//                  {
//                    Flag_ReCheck = SET;
//                    if(strstr(Ptr,",*")){goto RE_CHECK;} 
//                  }
//                  else 
//                  {
//                    goto NEXT_PKT;
//                  }
//              }    
//              Flag_ReCheck = RESET;
              TCPMSS_DataCount += strlen(Ptr); 
              if(Flag_CC_PKT == SET)
              {
                if(SRVR == TER)pkt_cnt--;
                if(Protocol == BSNL_MH)SHOOT_PKTS[SRVR][Upload_CNT[SRVR]][pkt_cnt-5] = 0;
//                if(SRVR == MAIN && Protocol == DIMTS_PC)
//                {
//                  SHOOT_PKTS[SRVR][Upload_CNT[SRVR]][pkt_cnt+8] = ',';
//                  SHOOT_PKTS[SRVR][Upload_CNT[SRVR]][pkt_cnt+9] = '*';
//                  SHOOT_PKTS[SRVR][Upload_CNT[SRVR]][pkt_cnt+10] = 0;
//                }
//                else
                  SHOOT_PKTS[SRVR][Upload_CNT[SRVR]][pkt_cnt] = 0;
                Flag_HitTime = SET;
                Serial_PutString_GPRS(Ptr);                                           // upto analog end
                
                if(SRVR == TER)Serial_PutString_GPRS(CC_Source_TER);
                else 
                {
//                  if(Protocol == DIMTS_PC && SRVR == MAIN)
//                    CC_Source[strlen(CC_Source) - 1] = 0;
                  Serial_PutString_GPRS(CC_Source);
                }
                
                if(SRVR == TER)pkt_cnt++;
                else if((Protocol == UK_PC) && (SRVR == MAIN))SHOOT_PKTS[SRVR][Upload_CNT[SRVR]][pkt_cnt] = ')';
                
                if(Protocol == BSNL_MH){ sprintf(buff,")*%02X",Check_Sum); Serial_PutString_GPRS(buff);}
                else if(SRVR == MAIN )
                {
                   Ptr = &SHOOT_PKTS[SRVR][Upload_CNT[SRVR]][pkt_cnt];
                   Serial_PutString_GPRS(Ptr); 
                }
              }
              else 
              {
                Flag_HitTime = SET;
                Serial_PutString_GPRS(Ptr);
                if(Flag_GenCC && SRVR == MAIN)
                {
                  Flag_GenCC = RESET; // FOR CLR SOS CC Only
                  Serial_SendData_GPRS('*');
                  Serial_PutString_GPRS(&CC_Source[0]);
                }
              }
            
//              if(Protocol == DIMTS_PC && SRVR == MAIN)
//              {
//               memset(loc_buffer,0,150);
//               if(Flag_CC_PKT == RESET)sprintf(loc_buffer,"*");
//               TCPMSS_DataCount += strlen(loc_buffer); 
//               Serial_PutString_GPRS(loc_buffer);   
//              }
              if(SRVR == TER)
              {
               if(Flag_CC_PKT == SET)
               {
                  Serial_PutString_GPRS(loc_buffer);
               }
               Serial_PutString_GPRS(buff);
               sprintf(loc_buffer,"*");
               TCPMSS_DataCount += strlen(loc_buffer); 
               Serial_PutString_GPRS(loc_buffer);   
              }
            Flag_CC_PKT = RESET;
            GPRS_Count = 0; 
            if(SHOOT_PKTS[SRVR][Upload_CNT[SRVR]][0] != '\0')Serial_SendData_GPRS(10);

            if(SRVR == TER)
            {
              Ptr = &SHOOT_PKTS[SRVR][Upload_CNT[SRVR]][0];
              strcat(Ptr,"*");
            }
          }
  
           Upload_CNT[SRVR]++;
           if(Upload_CNT[SRVR] > 14)break;
           if(TCPMSS_DataCount > 1000 || Flag_Error == SET)break;               // BREAK THE PROCESS IF ANY ERROR OCCURED  // 1000
        }
     
      if(Flag_Error == SET)
      {
        GPRS_Buffer[25] = 0;
        GPRS_Buffer[26] = 0;
        GPRS_Buffer[498] = 0;
        GPRS_Buffer[499] = 0;
        GPRS_Count = 0;

        Flag_TCPConnect[SRVR] = RESET;                                          // RESET TCP CONNECTION STATUS 
        if(SRVR == MAIN)Modem_PutString("AT+QICLOSE=0");                        // CLOSE PRIMARY SERVER  
        else if(SRVR == TER) Modem_PutString("AT+QICLOSE=1");                   // CLOSE SECONDARY SERVER 
        else if(SRVR == EMR) Modem_PutString("AT+QICLOSE=2");                   // CLOSE TERTIARY SERVER
        WAIT_MODEM_RESP(5);                                                 // WAIT FOR RESPONSE 
        goto END_UPLOAD;
      }        
    
    if(TCPMSS_DataCount > 1000) goto END_UPLOAD;  //1000                              // TCP_MSS MAX SIZE IS 1024 SO NO MORE DATA IN SINGLE PACKET

//UPLOAD_NEXT :
    if((TCP_BackCnt[SRVR] > 0) && (SHOOT_CNT[SRVR] < 15))                                                             // BACKUP AVAILABLE 
      {
        if(SRVR == MAIN){FlashAddress = SPIFLASH_BAKUP1 + (TCP_BackCnt[MAIN]-1) * 0x100;}                // FLASH ADDRESS OF BACKUP DATA
        else if(SRVR == TER){FlashAddress = SPIFLASH_BAKUP2 + (TCP_BackCnt[TER]-1) * 0x100;}
        
        Ptr = &SHOOT_PKTS[SRVR][SHOOT_CNT[SRVR]][0];                      // SET DESTINATION POINTER
        SPI_FLASH_BufferRead(Ptr,FlashAddress,256);                        // READ DATA FROM FLASH MEMORY  
        if(Verify_UploadData(Ptr) == RESET)memset(Ptr,0,256);
        else if(SHOOT_PKTS[SRVR][SHOOT_CNT[SRVR]][0] == 0xFF)memset(Ptr,0,256);
        else if(SHOOT_PKTS[SRVR][SHOOT_CNT[SRVR]][0] == 0)memset(Ptr,0,256);
        else if(SHOOT_CNT[SRVR] < 7)SHOOT_CNT[SRVR]++;
        else goto END_UPLOAD;
        
        BKP_Uploaded[SRVR]++;                                                   // UPDATE COUNTER 
        if(TCP_BackCnt[SRVR])
        {
          TCP_BackCnt[SRVR]--;
          RTC_WriteBackupRegister(RTC_BKP_DR0,(TCP_BackCnt[MAIN] << 16 | TCP_BackCnt[TER]));                     // TAKE BACKUP OF UPLOAD COUNT 
          
         }
        goto SEND_BACKUP;                                                       // JUMP TO SEND BACKUP
      };
    };
   
}
   
END_UPLOAD:
    Flag_ModemOK = RESET; 
   
    if(Flag_SendData == SET)
    {
      GPRS_Buffer[25] = 0;
      GPRS_Buffer[26] = 0;
      GPRS_Buffer[498] = 0;
      GPRS_Buffer[499] = 0;
      GPRS_Count = 0;

     if(SRVR != EMR)
     {
       if(SHOOT_PKTS[SRVR][0][0] != '$')
        {
          Serial_PutString_GPRS(" ");
        }
        Server_AckTime[SRVR] = 5;
     }
    }
    
    if(Flag_Error == RESET)
    {
      if(TCPMSS_DataCount == 0){ Serial_PutString_GPRS(" "); }
      Serial_SendData_GPRS(26); WAIT_MODEM_RESP(5);
          // TERMINATING THE SEND DATA PROCESS TO GPRS 
      if(Flag_ModemOK == SET){Flag_ModemOK = RESET;}              // RESET MODEM
      //if(Flag_Error == SET && Flag_TCPConnect[SRVR] == RESET && (RAM_BakCnt[SRVR] > 22))Take_Backup(SRVR);        // TAKE BACKUP IF ANY ERROR   // Remove Flag ERROR to save flash writing for first ACK fail
    }
    
    Flag_HitServ = RESET;
    mSec_Delay(10); 
}
/******************************************************************************/

void Hit_HLT_IP()
{
   char loc_buffer[150];
   char* Ptr;
 
  if(Flag_APNSet == SET && GPRSData.Signal_Strength >= VALID_SIGNAL) 
  {
    
      Modem_PutString("AT+QIFGCNT=0");WAIT_MODEM_RESP(5);                        // SET FOREGROUND OR SET VIRTUAL USART 
      Modem_PutString("AT+QIDNSIP=1");WAIT_MODEM_RESP(5);                        // TO ENABLE DOMAIN NAME SUPPORT 
     
      if(Flag_ModemOK == SET)                                                    
      {
        memset(loc_buffer,0,150); 
        Ptr = &loc_buffer[0];                                           // FIND THE BASE ADDRESS OF GPRS BUFFER
        
        Flag_ModemOK = RESET;
       
        sprintf(Ptr,"AT+QIOPEN=%hu,*tcp*,*%s*,%hu",HLP, &SRVR_IP[3][0],SRVR_Port[3]);// SAVE TCP CONNECT COMMAND AS STRING      

        Flag_ModemOK = RESET;
        Modem_PutString(Ptr);WAIT_MODEM_CONNECT(HLP);                           // SEND TCP CONNECT COMMAND TO GPRS WAIT FOR CONNECTION
      };
    
      if(Flag_ModemOK == SET && Flag_Error == RESET)
      {
        Modem_PutString("AT+QISEND=3");
        mSec_Delay(100);
        Modem_PutString(IP4_BUFFER); 
        Serial_SendData_GPRS(26); WAIT_MODEM_RESP(5);
        
        Modem_PutString("AT+QICLOSE=3");
      }
    
  }
  
  
}


/*******************************************************************************
* Function Name : Set_TCPData
* Description   : Set The upload data for server NORMAL PACKET 
* Input         : None
* Output        : None
* Return        : None
*******************************************************************************/
void Set_TCPData(uint8_t SRVR)                                                          // THIS FUNCTION COMBINED THE STRING AS PER PROTOCOL
{ 
  if(Flag_TCPPkt)return;
  Flag_TCPPkt = SET;
  
  char loc_buffer[50];                                                          // LOCAL BUFFER FOR GEOFENCE AREA
 
  memset(loc_buffer,0,50);
  
  /*----- AIS-140 PROTOCOL START -------------------------------------------*/
  memset((char*)TCP_ServerData,0,256);                                          // CLEAR BUFFER
 
  if(Flag_GNSSFix)Get_Location();
  RTC_GetDate(RTC_Format_BIN, &RTC_Date);                                       // FETCH DATE FROM RTC CALENDAR
  sprintf(Date,"%02d%02d20%02d,",RTC_Date.RTC_Date,RTC_Date.RTC_Month,RTC_Date.RTC_Year);  // GET DATE FROM CALENDAR 
  RTC_GetTime(RTC_Format_BIN, &RTC_Time);                                     // FETCH TIME FROM CALENDAR
  
  /* ADD PACKET HEADER STARTING WITH '$' */ 
  if(Protocol == BSNL_MH)
  {
    sprintf(loc_buffer,"$NMP,%s,%s,",VENDOR_ID,SW_Ver);  
  }
  else if((Protocol == UK_PC) && (SRVR == MAIN))
  {
    sprintf(loc_buffer,"$%c,%s,%s,",HEADER_ID,VENDOR_ID,SW_Ver);                     
  }
  else if(((Protocol == NIC_PC || Protocol == UK) && SRVR == MAIN) || Protocol == BSNL_MH )
  {
    sprintf(loc_buffer,"$PVT,%s,%s,",VENDOR_ID,SW_Ver);                     
  }
  else 
  {
    sprintf(loc_buffer,"$,%c,%s,%s,",HEADER_ID,VENDOR_ID,SW_Ver); 
  }

  strcpy((char*)TCP_ServerData,loc_buffer);                                // START CHARACTE

  /*---------- PACKET TYPE ---------------------------------------------------*/
  if((SRVR == TER) && (Flag_MAINServer == SET) && (AID == 1))goto NR_PKT;
  if(SRVR == TER && AID ==22)Aert_ID = 22;

  if(Flag_IgnOn == SET){Flag_IgnOn = RESET;       strcat((char*)TCP_ServerData,"IN,");  Aert_ID = 7; AID = 7;}                                   // IGINITION ON
  else if(Flag_IgnOff == SET){Flag_IgnOff = RESET;strcat((char*)TCP_ServerData,"IF,");  Aert_ID = 8; AID = 8;}   // IGINITION OFF
  else if(Flag_EA == SET){if((Protocol == HP_PC) && (SRVR == MAIN))Flag_SMS_EMRN = SET; Flag_EA = RESET;strcat((char*)TCP_ServerData,"EA,");          Aert_ID = 10; AID = 10;}                                   // EMERGENCY ALERT  //reset by server
  else if(Flag_EA_OFF == SET)
  {
    if((Protocol == HP_PC) && (SRVR == MAIN))Flag_SMS_EMRF = SET;
    Flag_EA_OFF = RESET;
     if(Protocol == UK && SRVR == MAIN)strcat((char*)TCP_ServerData,"EC,"); 
     else                              strcat((char*)TCP_ServerData,"EA,");
    
    Aert_ID = 11; AID = 11;}  
  else if(Flag_GEOEntry == SET)
  {
    Flag_GEOEntry = RESET;
    
    if((Protocol == HP_PC) && (SRVR == MAIN))Flag_SMS_GE = SET;
    if((Protocol == BSNL_MH) || (Protocol == UK && SRVR == MAIN)) strcat((char*)TCP_ServerData,"GI,");
    else strcat((char*)TCP_ServerData,"GE,");

    AID = 18;
    if((Protocol == UK_PC) && (SRVR == MAIN))
    {
        Aert_ID = 20 + FenceArea;
    }
    else 
    {
        Aert_ID = 18; 
    }
    //#endif
  }
  else if(Flag_GEOExit == SET)
  {
    Flag_GEOExit = RESET;
    
    if((Protocol == HP_PC) && (SRVR == MAIN))Flag_SMS_GX = SET;
    if(Protocol == BSNL_MH)strcat((char*)TCP_ServerData,"GO,");
     else  if((Protocol == UK) && (SRVR == MAIN))strcat((char*)TCP_ServerData,"GF,");
    else strcat((char*)TCP_ServerData,"GX,");

    AID = 19;
    if((Protocol == UK_PC) && (SRVR == MAIN))
    {
        Aert_ID = 30 + FenceArea;
    }
    else 
    {    
        Aert_ID = 19;
    }
  }
  else if(Flag_BoxTemper == SET)
  {
    Aert_ID = 9;  AID = 9;
    Flag_BoxTemper = RESET;
    Flag_Tampered = SET; 
    strcat((char*)TCP_ServerData,"TA,");
  } // HEALTH 
  else if(Flag_HealthCheck == SET)
  {
    Flag_HealthCheck = RESET;
    strcat((char*)TCP_ServerData,"HP,");Aert_ID = 0;  AID = 0;
  } // HEALTH ALERT
  else if(Flag_Remove == SET){Flag_Remove = RESET;                       strcat((char*)TCP_ServerData,"BD,");Aert_ID = 3;  AID = 3;} // VEHICLE BATTERY DISCONNECT
  else if(Flag_Power_RNC == SET){Flag_Power_RNC = RESET;                 strcat((char*)TCP_ServerData,"BR,");Aert_ID = 6;  AID = 6;} // VEHICLE BATTERY RECONNECT
  else if(Vehicle.Ignition[0] == 'I' && Flag_HB == SET){Flag_HB = RESET; strcat((char*)TCP_ServerData,"HB,");Aert_ID = 13; AID = 13;} // HARSH BREAKING                       
  else if(Vehicle.Ignition[0] == 'I' && Flag_HA == SET){Flag_HA = RESET; strcat((char*)TCP_ServerData,"HA,");Aert_ID = 14; AID = 14;} // HARSH ACCELERATION                      
  else if(Vehicle.Ignition[0] == 'I' && Flag_RT == SET){Flag_RT = RESET; strcat((char*)TCP_ServerData,"RT,");Aert_ID = 15; AID = 15;} // RASH TURNING                      
  else if(Vehicle.Ignition[0] == 'I' && Flag_OVS == SET)
  {
      if((Protocol == HP_PC) && (SRVR == MAIN))Flag_SMS_OVS = SET; 
      strcat((char*)TCP_ServerData,"OS,");Aert_ID = 17; AID = 17;
  } // OVERSPEED ALERT
  else if(Flag_EWT == SET)
  {
    Flag_EWT = RESET; Flag_DT = SET;
    if((Protocol == BSNL_MH )|| (Protocol == UK && SRVR == MAIN))strcat((char*)TCP_ServerData,"TA,");
    else strcat((char*)TCP_ServerData,"DT,");
    Aert_ID = 16; AID = 16;  
  } // EMERGENCY WIRE CUT ALERT
  else if(Flag_BattLo_Alert == SET){Flag_BattLo_Alert = RESET;                strcat((char*)TCP_ServerData,"BL,");Aert_ID = 4;  AID = 4;} // INTERNAL BATTERY LOW
  else if(Flag_IBVChg == SET)
  {
    Flag_IBVChg = RESET; 
    if(strcmp(&SRVR_IP[MAIN][0],"odisha") > 0) strcat((char*)TCP_ServerData,"BC,");
    else strcat((char*)TCP_ServerData,"BH,");
    Aert_ID = 5;  AID = 5;
  } // INTERNAL BATTERY CONNECTED AGAIN
  else if(Flag_OTACFG == SET)
  {
  if(SRVR == MAIN)Flag_OTACFG = RESET;
    if(Protocol == BSNL_MH)strcat((char*)TCP_ServerData,"OT,");
    else if(strcmp(&SRVR_IP[MAIN][0],"odisha") > 0)strcat((char*)TCP_ServerData,"PC,");
    else strcat((char*)TCP_ServerData,"CC,");
    Aert_ID = 12;
    AID = 12;
  } // Box Cloxed
  else if(Flag_BoxTemper_Closed == SET)
  {
    Aert_ID = 9; AID = 59; 
//    if(SRVR == TER)
//    {
//      Flag_BoxTemper_Closed = RESET; 
//      strcat((char*)TCP_ServerData,"TAC,");          
//    }
//    else  
      goto NR_PKT;  
  } 
  else if(Flag_DTC == SET)
  {
    Flag_DTC = RESET; 
//    Aert_ID = 16; AID = 66;
//    if(SRVR == TER)
//    {
//      Flag_DTC = RESET; 
//       strcat((char*)TCP_ServerData,"DTC,");
//    }
//    else 
      goto NR_PKT; 
  } // EMERGENCY WIRE CUT ALERT RESET TO NORMAL STATE
  else if(Flag_ID == SET)
  {
    Flag_ID = RESET;
    if(SRVR == TER){strcat((char*)TCP_ServerData,"ID,"); Aert_ID = 20; AID = 20;}
    else goto NR_PKT;
  } // VEHICLE IGNTION ON BUT NOT MOVING FOR DEFINED INTERVAL
  else if(Flag_TILT_Alert == SET)
  {
    Aert_ID = 22; AID=22;
 
    if(Protocol == HP_PC && SRVR == MAIN)Flag_SMS_TL = SET; 
   
    Flag_TILT_Alert = RESET;
    strcat((char*)TCP_ServerData,"TL,");
    Flag_TER_PKT = SET;
  }
  else 
  {
  NR_PKT:
    strcat((char*)TCP_ServerData,"NR,"); 
    Aert_ID = 1;
  }                                                                             // NORMAL CASE
   
  if((GPRSData.IMEI_No[0] < '0') || (GPRSData.IMEI_No[0] > '9'))
  {
    if((IMEI[0] > 47) && (IMEI[0] < 58) && (IMEI[15] == 0))
    {
      memset(GPRSData.IMEI_No,0,15);
      memcpy(GPRSData.IMEI_No,IMEI,15);
    }
    else 
    {
      Flag_PKTErr = SET;
      goto SKIP_PKT;
    }
  }
  memset(loc_buffer,0,50);
  if(((Protocol == UK_PC || Protocol == NIC_PC || Protocol == UK) && SRVR == MAIN) || Protocol == BSNL_MH)
    sprintf(loc_buffer,"%d,L,%s,%s,",Aert_ID,GPRSData.IMEI_No,Vehicle.VRN);
   else 
     sprintf(loc_buffer,"%02d,L,%s,%s,",Aert_ID,GPRSData.IMEI_No,Vehicle.VRN);
  
  strcat((char*)TCP_ServerData,loc_buffer);  
  if((Flag_GNSSFix == SET && GNSSData.Used_Satellite > 4)  || (Flag_OFFGNSS == SET && atof(OFF_LAT) > 0.0))
  {
    strcat((char*)TCP_ServerData,"1,");
  }
  else strcat((char*)TCP_ServerData,"0,");
  
  RTC_GetTime(RTC_Format_BIN, &RTC_Time);
  sprintf(GNSSData.TIME,"%02d%02d%02d,",RTC_Time.RTC_Hours,RTC_Time.RTC_Minutes,RTC_Time.RTC_Seconds);
  sprintf(GNSSData.DATE,"%s",Date);      
  
  strcat((char*)TCP_ServerData,GNSSData.DATE);                                  // ADD DATE IN SERVER SENDING DATA
  strcat((char*)TCP_ServerData,GNSSData.TIME);                                  // ADD TIME IN SERVER SENDING DATA 
  if(Flag_GNSSFix == SET  || Flag_OFFGNSS == SET) // CHECK GPS GNSS STATUS & Used satellite as less than 4 give jumps
  {
     if(Flag_OFFGNSS == SET && atof(OFF_LAT) > 0.0)                                                      // LAST SAVED LAT LONG 
     {
        strcat((char*)TCP_ServerData,OFF_LAT); 
        strcat((char*)TCP_ServerData,OFF_LON);
        Pkt_Lat = atof(OFF_LAT);
        Pkt_Long = atof(OFF_LON);
        
        //memcpy(GNSSData.LAT,OFF_LAT,14);memcpy(GNSSData.LON,OFF_LON,14); 
     }
     else if(Flag_OVS == SET  && atof(OS_LAT) > 0.0)
     {
       strcat((char*)TCP_ServerData,OS_LAT);                                    // ADD LAT  IN SERVER SENDING DATA 
       strcat((char*)TCP_ServerData,OS_LON);
     }
     else 
     {
        // Supress GPS Jump
        if(Pkt_Lat > 0 && Pkt_Long > 0)
        {
           if(Calc_Distance(Pkt_Lat,Pkt_Long,Geo_Lat,Geo_Long) < 500)
           {
             strcat((char*)TCP_ServerData,GNSSData.LAT);
             strcat((char*)TCP_ServerData,GNSSData.LON);
             Pkt_Lat = Geo_Lat; Pkt_Long = Geo_Long; 
             Loc_PktCnt = 0;
             Last_Angle = Current_Angle;
           }
           else 
           {
             Loc_PktCnt++;
             if(Loc_PktCnt > 10){Pkt_Lat = Geo_Lat; Pkt_Long = Geo_Long; goto SKIP_PKT;}
             else goto SKIP_PKT;
           }
        
        } 
        else 
        {
          Pkt_Lat = Geo_Lat; Pkt_Long = Geo_Long; 
          if(Flag_GNSSFix)
          {
             strcat((char*)TCP_ServerData,GNSSData.LAT);
             strcat((char*)TCP_ServerData,GNSSData.LON);
          }
          else
          {
             strcat((char*)TCP_ServerData,"00.0000000,N,");
             strcat((char*)TCP_ServerData,"000.000000,E,"); 
          }
        };
     }
     
      if(Flag_OVS == SET)strcat((char*)TCP_ServerData,OS_Value);
      else if(Vehicle.Ignition[0] == 'F')strcat((char*)TCP_ServerData,"000.0,");       // SET SPEED ZERO IF VEHICLE'S IGINITION OFF
      else strcat((char*)TCP_ServerData,GNSSData.SPEED);                        // ADD SPEED IN SERVER SENDING DATA (VEHICE IGINITION ON)
      
      if(GNSSData.DIRECTION[0] == 0)strcat((char*)TCP_ServerData,"000.00,");
      else strcat((char*)TCP_ServerData,GNSSData.DIRECTION);                         // ADD DIRECTION IN SERVER SENDING DATA
            
      if(Flag_GNSSFix == RESET)GNSSData.Used_Satellite = 0;     
      memset(loc_buffer,0,50);
      if(Flag_GNSSFix)
      {
      sprintf(loc_buffer,"%hu,%s,%s,%s,",GNSSData.Used_Satellite,GNSSData.Altitude,GNSSData.PDOP,GNSSData.HDOP);
      }
      else
      {
       sprintf(loc_buffer,"%s%hu,0,2.%d,2.%d,",GNSSData.DIRECTION,4 + (RTC_Time.RTC_Seconds/30),(RTC_Time.RTC_Seconds/10),(RTC_Time.RTC_Seconds/10)); 
      }
      strcat((char*)TCP_ServerData,loc_buffer);  

  } 
  else
  {
    
   if(Flag_OVS == SET)
    {
      strcat((char*)TCP_ServerData,OS_LAT);                                     // ADD LAT  IN SERVER SENDING DATA 
      strcat((char*)TCP_ServerData,OS_LON);
    }
    else if(Flag_OFFGNSS == SET)                                                // LAST SAVED LAT LONG 
    {
      strcat((char*)TCP_ServerData,GNSSData.LAT);                               // ADD LAT  IN SERVER SENDING DATA        
      strcat((char*)TCP_ServerData,GNSSData.LON);
    }
    else 
    {     
      strcat((char*)TCP_ServerData,"00.0000000,N,");
      strcat((char*)TCP_ServerData,"000.000000,E,");                            // Send 00 as requested by Nippon July 20 2024            
    }
   
     if(Flag_OVS == SET)strcat((char*)TCP_ServerData,OS_Value);
     else strcat((char*)TCP_ServerData,"000.0,");                                 // ADD SPEED,
     
     if(Flag_DeepSleep == SET)
     {
      if(GNSSData.DIRECTION[0] == 0)sprintf((char*)GNSSData.DIRECTION,"000.00,");
      memset(loc_buffer,0,50);
      if(GNSSData.Used_Satellite > 3)
      {
        sprintf(loc_buffer,"%s%hu,%s,%s,%s,",GNSSData.DIRECTION,GNSSData.Used_Satellite,GNSSData.Altitude,GNSSData.PDOP,GNSSData.HDOP);
      }
      else 
      {
          sprintf(loc_buffer,"%s%hu,0,2.%d,2.%d,",GNSSData.DIRECTION,4 + (RTC_Time.RTC_Seconds/30),(RTC_Time.RTC_Seconds/10),(RTC_Time.RTC_Seconds/10));
      }
      strcat((char*)TCP_ServerData,loc_buffer);  
     }
     else 
     {
       strcat((char*)TCP_ServerData,"000.00,0,0.0,0.0,0.0,");                      //  DIRECTION, Used Satellite, ALTITUDE, PDOP, HDOP ALL SET ZERO IN ABSENSE OF GPS, GNSS     
     }
  }
 
   /* NETWORK OPERATOR */
  if((GPRSData.Operator[0] == '\0') || (GPRSData.Operator[0] == ' '))
  {
    Get_Operator();
    if((GPRSData.Operator[0] == '\0') || (GPRSData.Operator[0] == ' '))
    {
      #if defined(VODA_BSNL) 
         strcat((char*)TCP_ServerData,"VODAFONE");      
      #elif defined(AIRTEL_BSNL)
         strcat((char*)TCP_ServerData,"AIRTEL"); 
      #elif defined(TAISYS_VB) 
         strcat((char*)TCP_ServerData,"VODAFONE");
      #elif defined(TAISYS_AB)
         strcat((char*)TCP_ServerData,"AIRTEL");
      #endif   
    }
  }
  else strcat((char*)TCP_ServerData,GPRSData.Operator);                        // ADD NETWORK OPERATOR
   
    /* IGINITION STATUS */
   if(Vehicle.Ignition[0] == 'I')strcat((char*)TCP_ServerData,",1,");            // ADD IGINITION STATUS  1 ON OR 0 OFF
   else strcat((char*)TCP_ServerData,",0,");
   
    /* MAIN POWER STATUS */
   if(Vehicle.Battery[0] == 'C')strcat((char*)TCP_ServerData,"1,");             // EXT. POWER CONNECTED/OK                            
   else strcat((char*)TCP_ServerData,"0,");                                     // EXT. POWER DISCONNECTED

    /* EXTERNAL BATTERY VOLTAGE */
   memset(loc_buffer,0,10);
   ftoa(Vehicle.EXT_VOLT,loc_buffer,2,1);
   strcat(loc_buffer,",");
   strcat((char*)TCP_ServerData,loc_buffer);                               // ADD EXTERNAL  BATTERY VOLTAGE IN PACKET DATA

   /* INTERNAL BATTERY VOLTAGE */
   memset(loc_buffer,0,10);
   ftoa(Vehicle.INT_VOLT,loc_buffer,1,1);
   strcat(loc_buffer,",");
   strcat((char*)TCP_ServerData,loc_buffer);                               // ADD INTERNAL BATTERY VOLTAGE IN PACKET DATA
   
   /* EMERGENCY STATUS */
   if(Flag_Emrgcy == SET)strcat((char*)TCP_ServerData,"1,");                    // ADD EMERGENCY STATUS IN PACKET DATA /* 1-ON , 0-OFF */
   else strcat((char*)TCP_ServerData,"0,");
   
   /* BOX TAMPER STATUS */
   if(Vehicle.Tamper[0] == '0')strcat((char*)TCP_ServerData,"O,");               // BOX OPEN/TAMPERED /* BOX STATUS O-OPEN, C- CLOSE */
   else strcat((char*)TCP_ServerData,"C,");  
      
   /* SIGNAL STRENGTH */
   memset(loc_buffer,0,10);
   sprintf(loc_buffer,"%hu,",GPRSData.Signal_Strength);
   strcat((char*)TCP_ServerData,loc_buffer);                               // ADD SIGNAL STRENGTH TO SENDING PACKET

   /* MCC MNC LAC*/
   if(GPRSData.LAC[0]=='\0')sprintf(GPRSData.LAC,"NA");
   memset(loc_buffer,0,30);
   if(Flag_APNSet)sprintf(loc_buffer,"%hu,%hu,%s,",GPRSData.MCC,GPRSData.MNC,GPRSData.LAC);
   else sprintf(loc_buffer,"x,x,x,");
   strcat((char*)TCP_ServerData,loc_buffer);                                    // ADD MCC, MNC, LAC TO SENDING PACKET

    /* CELL ID */
   if(Flag_APNSet)strcat((char*)TCP_ServerData,GPRSData.Cell_ID); // ADD CELL ID IF SIM IS PRESENT
   else strcat((char*)TCP_ServerData,"x");                                    // CELL ID WOULD BE "N.A." IF SIM IS NOT INSERTED 
   strcat((char*)TCP_ServerData,",");                                           // ADD SEPARATOR 

   /* NEIGHBOURING CELLID & LAC*/   
if(/*(Protocol == DIMTS_PC) ||*/ (SRVR == TER))
{
    memset(loc_buffer,0,50);
    sprintf(loc_buffer,"%s,%s,%hu,%s,%s,%hu,",NBRCell[0].LAC,NBRCell[0].CELLID,NBRCell[0].SIG,NBRCell[1].LAC,NBRCell[1].CELLID,NBRCell[1].SIG);
    strcat((char*)TCP_ServerData,loc_buffer);   
    
    memset(loc_buffer,0,50);
    sprintf(loc_buffer,"%s,%s,%hu,%s,%s,%hu,",NBRCell[2].LAC,NBRCell[2].CELLID,NBRCell[2].SIG,NBRCell[3].LAC,NBRCell[3].CELLID,NBRCell[3].SIG);
    strcat((char*)TCP_ServerData,loc_buffer); 
}

else if((Protocol == UK_PC  && SRVR == MAIN) || Protocol == BSNL_MH)
{
    memset(loc_buffer,0,50);
    sprintf(loc_buffer,"%hu,%s,%s,%hu,%s,%s,",NBRCell[0].SIG,NBRCell[0].LAC,NBRCell[0].CELLID,NBRCell[1].SIG,NBRCell[1].LAC,NBRCell[1].CELLID);
    if(Flag_APNSet)
      strcat((char*)TCP_ServerData,loc_buffer);   
    else
      strcat((char*)TCP_ServerData,"0,X,X,0,X,X,");   
    
    //memset(loc_buffer,0,50);
    //sprintf(loc_buffer,"%hu,%s,%s,%hu,%s,%s,",NBRCell[2].SIG,NBRCell[2].LAC,NBRCell[2].CELLID,NBRCell[3].SIG,NBRCell[3].LAC,NBRCell[3].CELLID);
    strcat((char*)TCP_ServerData,"0,X,X,0,X,X,");  
} 
else                                                                            //NIC_PC and OTHER
{
    memset(loc_buffer,0,50);
    sprintf(loc_buffer,"%s,%s,%hu,%s,%s,%hu,",NBRCell[0].CELLID,NBRCell[0].LAC,NBRCell[0].SIG,NBRCell[1].CELLID,NBRCell[1].LAC,NBRCell[1].SIG);
    strcat((char*)TCP_ServerData,loc_buffer);   
    
    memset(loc_buffer,0,50);
    sprintf(loc_buffer,"%s,%s,%hu,%s,%s,%hu,",NBRCell[2].CELLID,NBRCell[2].LAC,NBRCell[2].SIG,NBRCell[3].CELLID,NBRCell[3].LAC,NBRCell[3].SIG);
    strcat((char*)TCP_ServerData,loc_buffer);  
//#endif
}
   

   /*------- DIGITAL INPUT -------------------------------*/  
   /* BITWISE DIGITAL INPUT (MOMENTARY)STATUS */                                 // DIGITAL INPUT STATUS 1- ON WHILE 0-OFF  
    if((Vehicle.DIN & 0x01) == 1)strcat((char*)TCP_ServerData,"1");             // DIGITAL INPUT CONNECTED TO GROUND       
    else strcat((char*)TCP_ServerData,"0");                                     // DIGITAL INPUT CONNECTED TO PWR OR FLOATING
  
    if((Vehicle.DIN & 0x02) == 2)strcat((char*)TCP_ServerData,"1");             // DIGITAL INPUT CONNECTED TO GROUND 
    else strcat((char*)TCP_ServerData,"0");                                     // DIGITAL INPUT CONNECTED TO PWR OR FLOATING
  
    if((Vehicle.DIN & 0x04) == 4)strcat((char*)TCP_ServerData,"1");             // DIGITAL INPUT CONNECTED TO GROUND 
    else strcat((char*)TCP_ServerData,"0");                                     // DIGITAL INPUT CONNECTED TO PWR OR FLOATING
  
    if((Vehicle.DIN & 0x08) == 8)strcat((char*)TCP_ServerData,"1,");             // DIGITAL INPUT CONNECTED TO GROUND       
    else strcat((char*)TCP_ServerData,"0,");                                     // DIGITAL INPUT CONNECTED TO PWR OR FLOATING
   
   /* BITWISE DIGITAL OUTPUT STATUS */
   if((Vehicle.DOUT & 0x01) == 0x01)strcat((char*)TCP_ServerData,"1");           // DIGITAL OUTPUT 1-ON        
   else strcat((char*)TCP_ServerData,"0");                                       // DIGITAL OUTPUT 1-OFF
   
   if((Vehicle.DOUT & 0x02) == 0x02)strcat((char*)TCP_ServerData,"1,");          // DIGITAL OIUTPUT 2-ON
   else strcat((char*)TCP_ServerData,"0,");                                      // DIGITAL OUTPUT 2-OFF


if(SRVR == TER)
{
   memset(loc_buffer,0,50);
   ftoa(Vehicle.AIN1,loc_buffer,2,1);
   strcat(loc_buffer,",");
   strcat((char*)TCP_ServerData,loc_buffer); 
   
   memset(loc_buffer,0,50);
   ftoa(Vehicle.AIN2,loc_buffer,2,1);
   strcat(loc_buffer,",");
   strcat((char*)TCP_ServerData,loc_buffer); 
   
   if(Flag_OTACFG == SET)
    {
      Flag_OTACFG = RESET;
      strcat(TCP_ServerData,",");                                               // blank field between two commas
    }
}
//#endif   
   if(SRVR == MAIN)
   {
     Frame_Num++;
     if(Frame_Num > 999999)Frame_Num = 1;
     memset(loc_buffer,0,15);
     sprintf(loc_buffer,"%06u,",Frame_Num);
     strcat((char*)TCP_ServerData,loc_buffer);

     Save_EMR(); // save the frame number in function  
   }
   else if(SRVR == TER)
   {
     Frame_Num_TER++;
     if(Frame_Num_TER > 999999)Frame_Num_TER = 1;
     memset(loc_buffer,0,15);
     sprintf(loc_buffer,"%06u,",Frame_Num_TER);
     strcat((char*)TCP_ServerData,loc_buffer);
     RTC_WriteBackupRegister(RTC_BKP_DR1,((Frame_Num_TER << 8) | (Flag_PowerOff))); 
   }


if((Protocol == UK_PC  && SRVR == MAIN) || Protocol == BSNL_MH)
{
   memset(loc_buffer,0,50);
   ftoa(Vehicle.AIN1,loc_buffer,2,1);
   strcat(loc_buffer,",");
   strcat((char*)TCP_ServerData,loc_buffer); 
   
   memset(loc_buffer,0,50);
   ftoa(Vehicle.AIN2,loc_buffer,2,1);
   strcat(loc_buffer,",");
   strcat((char*)TCP_ServerData,loc_buffer); 
}

if((((Protocol == BSNL_PC) || (Protocol == UK_PC || Protocol == BSNL_MH) || (Protocol == HP_PC)) && (SRVR == MAIN)) || SRVR == TER)
{
   /* Trip Meter */
   memset(loc_buffer,0,15);
   sprintf(loc_buffer,"%d.%1d,",KM,MTR/100);
   strcat((char*)TCP_ServerData,loc_buffer);
   if(KM > 99999)KM = 0;
}
      
if((Protocol == UK_PC  && SRVR == MAIN) || Protocol == BSNL_MH)
{
  strcat((char*)TCP_ServerData,"(0,0,0)*"); // skip check sum in this step to have null character here
}
else if (Protocol == UK && SRVR == MAIN)
{
  if(Flag_OTACFG == SET)
    strcat((char*)TCP_ServerData,"XX,*,,");
  else 
    strcat((char*)TCP_ServerData,"XX,*");
}
else 
{
  strcat((char*)TCP_ServerData,"XX,*");
}
   
   if(Flag_OVS == SET)Flag_OVS = RESET;
        
SKIP_PKT:
  Flag_TCPPkt = RESET;
    __NOP();
 }
/*******************************************************************************
* Function Name : Read_SMS
* Description   : Read Data Recieved via SMS
* Input         : None
* Output        : None
* Return        : None
*******************************************************************************/
void Read_SMS(void)
{
  
  char *SPtr,*Ptr,loc_buffer[50];
  uint16_t GP_Counter;
  uint32_t FlashAddress;
  
  FlagStatus
  Flag_MstAuthOK = RESET,
  Flag_PswAuthOK = RESET,
  Flag_NewIP     = RESET,
  Flag_NewIP2    = RESET,
  Flag_NewIP3    = RESET,
  Flag_INVALID   = RESET,
  Flag_OK        = RESET,
  Flag_SYNErr    = RESET;
 
  memset(loc_buffer,0,50);
    
  SPtr = NULL;
  Ptr  = NULL;
  GP_Counter = 0;
  FlashAddress = 0;
                                                                                // COTA STACK
 //if(Ptr = strstr((char*)GPRS_MsgBuffer,"+91"))strncpy(GPRSData.Mobile_No,Ptr+3,10);   // EXTRACT SENDER MOBILE NUMBER WITHOUT +91

  if(Ptr = strstr((char*)GPRS_MsgBuffer,"+91"))                                 // EXTRACT SENDER MOBILE NUMBER WITHOUT +91
  {
     memset(GPRSData.Mobile_No,0,15);
     Ptr += 3;
     SPtr = Ptr;
     if(Ptr = strstr(Ptr,","))
     {
       Ptr -= 1;
       if(Ptr > SPtr)strncpy(GPRSData.Mobile_No,SPtr,Ptr-SPtr);  
     }
  }
  else if(Ptr = strstr((char*)GPRS_MsgBuffer,"UNREAD"))                                 // EXTRACT SENDER MOBILE NUMBER WITHOUT +91
  {
     Flag_MsgSrvr = SET;
     memset(GPRSData.Mobile_No,0,15);
     Ptr += 9;
     SPtr = Ptr;
     if(Ptr = strstr(Ptr,","))
     {
       Ptr -= 1;
       if(Ptr > SPtr)strncpy(GPRSData.Mobile_No,SPtr,Ptr-SPtr);  
     }
  }

  if(strstr((char*)GPRS_MsgBuffer,"@MASS#EGAS"))
  {
    Flag_MstAuthOK = SET;            // added new
    Flag_PswAuthOK = SET;
  }
  else
  {
    for(GP_Counter = 0; GP_Counter < 5; GP_Counter++)
    {   
      if((Vehicle.Master_No[GP_Counter][0] > '0') && (Vehicle.Master_No[GP_Counter][0] <= '9'))Flag_PswAuthOK = RESET;
      if(strcmp(GPRSData.Mobile_No,&Vehicle.Master_No[GP_Counter][0]) == 0)
      {
        Flag_MstAuthOK = SET;
        break;
      }  
    }
  }
  
  if((Flag_PswAuthOK == SET) ||(Flag_MstAuthOK == SET))
  {

  /*----- EXTRACT DFU USERNAME & PASSWORD THESE ARE CASE SENSITIVR -------------
  ------- UPGRADE FIRMWARE VIA SMS COMMAND -----------------------------------*/
//    memset(loc_buffer,0,50);
//    sprintf(loc_buffer,"@%s#-UPGRADE",PWD_IN);
    if(strstr((char*)GPRS_MsgBuffer,"@PASS#EDS-UPGRADE"))
    {
      Flag_DFU = SET;
      // FTP SERVER IP 
      if(Ptr = strstr((char*)GPRS_MsgBuffer,"IP-")){Ptr += 3;for(GP_Counter = 0;GP_Counter <= 3; GP_Counter++){DFU_ftp.IP[GP_Counter] = atoi(Ptr);Ptr = strchr(Ptr,'.') + 1;};}
      else Flag_DFU = RESET;

      // FTP PORT
      if(Ptr = strstr((char*)GPRS_MsgBuffer,"PORT-")){Ptr += 5; DFU_ftp.Port = atoi(Ptr);}
      else Flag_DFU = RESET;

     // FTP USER NAME 
      if(Ptr = strstr((char*)GPRS_MsgBuffer,"UNM-"))
      {
        Ptr += 4;SPtr = Ptr;
        if(Ptr = strstr(Ptr,","))
          {
            memset(DFU_ftp.Username,0,15);
            if(((Ptr-SPtr) < 16) && (Ptr > SPtr))strncpy(DFU_ftp.Username,SPtr,(Ptr-SPtr)); 
            else Flag_DFU = RESET;
          }
        else Flag_DFU = RESET;
        }
      else Flag_DFU = RESET;
      // FTP PASSWORD
      if(Ptr = strstr((char*)GPRS_MsgBuffer,"PWD-"))
      {
        Ptr += 4;SPtr = Ptr;
        if(Ptr = strstr(Ptr,","))
          {
            memset(DFU_ftp.Password,0,15);
            if(((Ptr-SPtr) < 16) && (Ptr > SPtr))strncpy(DFU_ftp.Password,SPtr,(Ptr-SPtr)); 
            else Flag_DFU = RESET;
          }
        else Flag_DFU = RESET;
       }
      else Flag_DFU = RESET;
      // DFU SOFTWARE VERSION
      if(Ptr = strstr((char*)GPRS_MsgBuffer,"V-"))
      {
        SPtr = Ptr; 
        if(Ptr = strchr(Ptr,','))
        {
          if(((Ptr-SPtr) < 10) && (Ptr > SPtr)){memset(SW_VER,0,10);memcpy((char*)SW_VER,SPtr,Ptr-SPtr);} 
          else Flag_DFU = RESET;
        }
        else Flag_DFU = RESET;
      }
      else Flag_DFU = RESET;
      
      if(Flag_DFU)
      {
        if(Flag_APNSet == RESET)Set_APN();
        Flag_FlashError = SET;
        Write_Config();
        if(Flag_FlashError == SET)Send_SMS(FLASH_ERR,SET);
        else Send_SMS(UPGRADE,SET);
      }                                                                         // SEND UPGRADE MESSAGE TO DFU NUMBER 
      else Send_SMS(SYN_ERR,SET);

      goto END_MSG;                                                             // SKIP THE NEXT STEPS & JUMP TO END POINT 
    }
    if(strstr((char*)GPRS_MsgBuffer,"@CLR#DFU"))
    {
        DFU_ftp.IP[0] = 0;                                                      // DFU SERVER IP ADDRESS
        DFU_ftp.IP[1] = 0;
        DFU_ftp.IP[2] = 0;
        DFU_ftp.IP[3] = 0;
        sprintf(DFU_ftp.Username,"N.A");                                        // DFU FTP SERVER USERNAME
        sprintf(DFU_ftp.Password,"N.A");                                        // DFU FTP SERVER PASSWORD  
        DFU_ftp.Port = 0;
        
        Flag_FlashError = SET;
        Write_Config(); 
        if(Flag_FlashError == SET)Send_SMS(FLASH_ERR,SET);
        else Send_SMS(ACKN,SET);
        goto END_MSG;                                                           // SKIP THE NEXT STEPS & JUMP TO END POINT 
     }
  }

  // Send AT Command
  sprintf(loc_buffer,"@%s#SEND-",PWD_IN);
  if((strstr((char*)GPRS_MsgBuffer,"@EDS#SEND")) || strstr((char*)GPRS_MsgBuffer,loc_buffer))
  { 
     Ptr = strstr((char*)GPRS_MsgBuffer,"SEND-") + 5;
     Ptr = strchr(Ptr,'#');
     *Ptr = 0;

     Send_SMS(ATC,SET); 
     return;
  }
    
   // ACTV & HCHK REPLY 
  if(strstr((char*)GPRS_MsgBuffer,"ACTV"))
  {
    if(Ptr = strstr((char*)GPRS_MsgBuffer,"ACTV,"))
    {
       Ptr += 5;SPtr = Ptr;
       if(Ptr = strstr(Ptr,","))
       {
         memset(Random_Code,0,7);
         if(((Ptr-SPtr) < 7) && (Ptr > SPtr))
         {
           strncpy(Random_Code,SPtr,Ptr-SPtr);
           Ptr += 1;
           if(*Ptr == '+')Ptr += 3;
           else if(*Ptr == '0')Ptr += 1;
           SPtr = Ptr;
           
           if(Ptr = strstr(Ptr,"\r"))
           //if(Ptr = strstr(Ptr,",")) // change as per mail by rahul nayak on 17082021
           {
             
             if(((Ptr-SPtr) == 10) || ((Ptr-SPtr) == 13))
              {
                Flag_INVALID = RESET;
                memset(loc_buffer,0,50);
                strncpy(loc_buffer,SPtr,Ptr-SPtr);
                Ptr = &loc_buffer[0];
                while(*Ptr != '\0')
                {
                  if(*Ptr < '0' || *Ptr > '9')
                  {
                    sprintf(Reply_No,"N.A0000000"); 
                    Flag_INVALID = SET;
                    break;
                  } 
                  Ptr++;
                }
                
                if(Flag_INVALID == RESET)
                 {
                   memset(Reply_No,0,15);
                   strcpy(Reply_No,loc_buffer);
                   if((Reply_No[0] != 'N') && (Reply_No[0] != 0))
                   {
                     Flag_ACTV = SET;
                     Send_ACTV_HCHK_Resp();
                     Send_SMS(HLTH_ACTV,SET);
                     goto END_MSG;                                                  // SKIP THE NEXT STEPS & JUMP TO END POINT 
                   }
                 }
              }
             else Flag_INVALID = SET;
           }
           else Flag_SYNErr = SET;
         }
         else Flag_INVALID = SET;
       }
    }
  }

  // HCHK REPLY 
  if(strstr((char*)GPRS_MsgBuffer,"HCHK"))
  {
    if(Ptr = strstr((char*)GPRS_MsgBuffer,"HCHK,"))
    {
       Ptr += 5;SPtr = Ptr;
       
       if(Ptr = strstr(Ptr,","))
       {
         memset(Random_Code,0,7);
         if(((Ptr-SPtr) < 7) && (Ptr > SPtr))
         {
           strncpy(Random_Code,SPtr,Ptr-SPtr);
           Ptr += 1;
           if(*Ptr == '+')Ptr += 3;
           else if(*Ptr == '0')Ptr += 1;
           SPtr = Ptr;
           if(Ptr = strstr(Ptr,"\r"))
           {
             if(((Ptr-SPtr) == 10) || ((Ptr-SPtr) == 13))
              {
                Flag_INVALID = RESET;
                memset(loc_buffer,0,50);
                strncpy(loc_buffer,SPtr,Ptr-SPtr);
                Ptr = &loc_buffer[0];
                while(*Ptr != '\0')
                {
                  if(*Ptr < '0' || *Ptr > '9')
                  {
                    sprintf(Reply_No,"N.A0000000"); 
                    Flag_INVALID = SET;
                    break;
                  } 
                  Ptr++;
                }
                if(Flag_INVALID == RESET)
                 {
                   memset(Reply_No,0,15);
                   strcpy(Reply_No,loc_buffer);
                   if((Reply_No[0] != 'N') && (Reply_No[0] != 0))
                   {
                     Flag_HCHK = SET;
                     Send_ACTV_HCHK_Resp();
                     Send_SMS(HLTH_ACTV,SET);
                     goto END_MSG;                                                  // SKIP THE NEXT STEPS & JUMP TO END POINT 
                   }
                }
              }
             else Flag_INVALID = SET; 
            }
           else Flag_SYNErr = SET;
          }
          else Flag_INVALID = SET;
       }
    }
  }
    
  if((Flag_MstAuthOK == SET) || (Flag_PswAuthOK == SET))
  {
    if((Ptr = strstr((char*)GPRS_MsgBuffer,"SET")) || (Ptr = strstr((char*)GPRS_MsgBuffer,"SET#")))
    {
        CC_Bits = 0; 
 
        /***********************SELECT PROTOCOL ***************************************/ 
        if(Ptr = strstr((char*)GPRS_MsgBuffer,"PROTO "))
        {
          Flag_OK = RESET;
          Flag_SYNErr = RESET;
          Ptr += 6;
          if((*(Ptr+4) == '\r') ||  (*(Ptr+4) == '\n'))
          {
            *(Ptr+4) = 0;
            sprintf(&SRVR_IP[TER][0],"gps-test.ecotrack.co.in"); SRVR_Port[TER] = 32222; 
            switch(*Ptr - 48)
            {
              case HP_PC    :
              case BSNL_PC  : Flag_OK = SET; Protocol = (*Ptr - 48);                // BSNL + HP
                              Ptr += 2;
                              if(*(Ptr) == 'H' && *(Ptr+1) == 'P')
                              {
                                sprintf(&SRVR_IP[MAIN][0],"164.100.64.205"); SRVR_Port[MAIN] = 443;  
                                sprintf(&SRVR_IP[EMR][0],"164.100.64.205"); SRVR_Port[EMR] = 443;   
                              }
                              else if(*(Ptr) == 'M' && *(Ptr+1) == 'P')
                              {
                                sprintf(&SRVR_IP[MAIN][0],"mpdevice.vltsecurity.com"); SRVR_Port[MAIN] = 8123;  
                                sprintf(&SRVR_IP[EMR][0],"emergency.vltsecurity.com"); SRVR_Port[EMR] = 8124;   
                              }
                              else if(*(Ptr) == 'M' && *(Ptr+1) == 'T')
                              {
                                sprintf(&SRVR_IP[MAIN][0],"device.vltsecurity.com"); SRVR_Port[MAIN] = 1115;  
                                sprintf(&SRVR_IP[EMR][0],"emergency.vltsecurity.com"); SRVR_Port[EMR] = 1090;   
                              }
                              else if(*(Ptr) == 'M' && *(Ptr+1) == 'K')
                              {
                                sprintf(&SRVR_IP[MAIN][0],"43.205.159.137"); SRVR_Port[MAIN] = 17007;  
                                sprintf(&SRVR_IP[EMR][0],"43.205.159.137"); SRVR_Port[EMR] = 17007;   
                              }
                              else if(*(Ptr) == 'S' && *(Ptr+1) == 'K')
                              {
                                sprintf(&SRVR_IP[MAIN][0],"devsikkim.vahanmitra.org"); SRVR_Port[MAIN] = 5200;  
                                sprintf(&SRVR_IP[EMR][0],"emrsikkim.vahanmitra.org"); SRVR_Port[EMR] = 9049;   
                              }
                              else if(*(Ptr) == 'K' && *(Ptr+1) == 'A')
                              {
                                sprintf(&SRVR_IP[MAIN][0],"vltsgw.karnataka.gov.in"); SRVR_Port[MAIN] = 8085;  
                                sprintf(&SRVR_IP[EMR][0],"vltsgw.karnataka.gov.in"); SRVR_Port[EMR] = 8085;     
                              }  
                              else if(*(Ptr) == 'K' && *(Ptr+1) == 'M')
                              {
                                sprintf(&SRVR_IP[MAIN][0],"103.138.197.90"); SRVR_Port[MAIN] = 9095;  
                                sprintf(&SRVR_IP[EMR][0],"103.138.197.90"); SRVR_Port[EMR] = 9093;     
                              }  
                              else if(*(Ptr) == 'P' && *(Ptr+1) == 'C')
                              {
                                sprintf(&SRVR_IP[MAIN][0],"164.100.64.227"); SRVR_Port[MAIN] = 9201;  
                                sprintf(&SRVR_IP[EMR][0],"164.100.64.227"); SRVR_Port[EMR] = 9201;   
                                
                                sprintf(&SRVR_IP[TER][0],"34.68.146.129"); SRVR_Port[MAIN] = 5079;  
                              } 
              break;
              
              case NIC_PC   : Flag_OK = SET; Protocol = NIC_PC;   
                              Ptr += 2;
                              if(*(Ptr) == 'F' && *(Ptr+1) == 'C')
                              {
                                sprintf(&SRVR_IP[MAIN][0],"fcivlts.in"); SRVR_Port[MAIN] = 9999;  
                                sprintf(&SRVR_IP[EMR][0],"fcivlts.in"); SRVR_Port[EMR] = 9999;   
                              }
                              else if(*(Ptr) == 'B' && *(Ptr+1) == 'R')
                              {
                                sprintf(&SRVR_IP[MAIN][0],"brvlts.parivahan.gov.in"); SRVR_Port[MAIN] = 9031;  
                                sprintf(&SRVR_IP[EMR][0],"brvlts.parivahan.gov.in"); SRVR_Port[EMR] = 9032;   
                              }
                              else if(*(Ptr) == 'R' && *(Ptr+1) == 'J')
                              {
                                sprintf(&SRVR_IP[MAIN][0],"vlts.parivahan.gov.in"); SRVR_Port[MAIN] = 9031;  
                                sprintf(&SRVR_IP[EMR][0],"vlts.parivahan.gov.in"); SRVR_Port[EMR] = 9031;   
                              }
                              else if(*(Ptr) == 'B' && *(Ptr+1) == 'M')
                              {
                                sprintf(&SRVR_IP[MAIN][0],"vlts.bihar.gov.in"); SRVR_Port[MAIN] = 9999;  
                                sprintf(&SRVR_IP[EMR][0],"vlts.bihar.gov.in"); SRVR_Port[EMR] = 9999;   
                              }  
                              else if(*(Ptr) == 'D' && *(Ptr+1) == 'L')
                              {
                                sprintf(&SRVR_IP[MAIN][0],"vltspvt.delhi.gov.in"); SRVR_Port[MAIN] = 9031;  
                                sprintf(&SRVR_IP[EMR][0],"vltsemg.delhi.gov.in"); SRVR_Port[EMR] = 9032;   
                              }  
                              else if(*(Ptr) == 'C' && *(Ptr+1) == 'H')
                              {
                                sprintf(&SRVR_IP[MAIN][0],"chvlts.parivahan.gov.in"); SRVR_Port[MAIN] = 9031;  
                                sprintf(&SRVR_IP[EMR][0],"chvlts.parivahan.gov.in"); SRVR_Port[EMR] = 9032;   
                              } 
                              else if(*(Ptr) == 'A' && *(Ptr+1) == 'N')
                              {
                                sprintf(&SRVR_IP[MAIN][0],"vlts.and.nic.in"); SRVR_Port[MAIN] = 9031;  
                                sprintf(&SRVR_IP[EMR][0],"vlts.and.nic.in"); SRVR_Port[EMR] = 9032;   
                              } 
                              else if(*(Ptr) == 'O' && *(Ptr+1) == 'D')
                              {
                                sprintf(&SRVR_IP[MAIN][0],"pvtdevices.odishatransport.gov.in"); SRVR_Port[MAIN] = 8206;  
                                sprintf(&SRVR_IP[EMR][0],"emrdevices.odishatransport.gov.in"); SRVR_Port[EMR] = 9206;   
                              } 
                              else if(*(Ptr) == 'U' && *(Ptr+1) == 'K')
                              {
                                sprintf(&SRVR_IP[MAIN][0],"vlt.uk.gov.in"); SRVR_Port[MAIN] = 9999;  
                                sprintf(&SRVR_IP[EMR][0],"vlt.uk.gov.in"); SRVR_Port[EMR] = 9999;   
                              }
                              else if(*(Ptr) == 'F' && *(Ptr+1) == 'I')
                              {
                                sprintf(&SRVR_IP[MAIN][0],"fcivlts.in"); SRVR_Port[MAIN] = 9999;  
                                sprintf(&SRVR_IP[EMR][0],"fcivlts.in"); SRVR_Port[EMR] = 9999;   
                              }
              
              break;  // NIC
              case BSNL_MH :  Flag_OK = SET; Protocol = BSNL_MH;  
                              sprintf(&SRVR_IP[MAIN][0],"data.vahanshakti.in"); SRVR_Port[MAIN] = 4030;  
                              sprintf(&SRVR_IP[EMR][0],"data.vahanshakti.in"); SRVR_Port[EMR] = 4040;
                              sprintf(&SRVR_IP[TER][0],"devices.thelocate.in"); SRVR_Port[TER] = 4030; 
              break;  // BSNL 
              
               case UK : Flag_OK = SET; Protocol = UK;                // DIMTS 
                              Ptr += 2;
                                if(*(Ptr) == 'U' && *(Ptr+1) == 'K')
                              {
                                sprintf(&SRVR_IP[MAIN][0],"vltd.uk.gov.in"); SRVR_Port[MAIN] = 9999;  
                                sprintf(&SRVR_IP[EMR][0],"vltd.uk.gov.in"); SRVR_Port[EMR] = 9999;   
                                sprintf(&Vehicle.Master_No[0][0],"N.A0000000"); 
                                sprintf(&Vehicle.Master_No[2][0],"N.A0000000");
                              }
                              break; 
              default       : Flag_SYNErr = SET; break;
            }   
          }
          else Flag_INVALID = SET;
          
          if(Flag_OK == SET)
          {
            SendResp();
            Flag_INVALID = RESET;
            Flag_SYNErr  = RESET;
            CC_Bits = 17;
            Refresh_Data();
            goto END_SMS;
          }
         
        }
        /*********************** SET TILT ANGLE ***************************************/    
        else if(Ptr = strstr((char*)GPRS_MsgBuffer,"TA "))
        {      
            Ptr += 3;
            SPtr = Ptr;
            if(*Ptr == ' ')Flag_INVALID  = SET;
            else if(atoi(Ptr) < 180)
            {
              TA = atoi(Ptr);
              Flag_OK = SET;
              Flag_SYNErr = RESET;
              Flag_INVALID = RESET;
              CC_Bits = 16;
              goto END_SMS;      
            }
            else 
            {
              Flag_SYNErr   = RESET; 
              Flag_INVALID  = SET;
              Flag_OK       = RESET;
              goto END_SMS;
            }
         }    
        else if(Ptr = strstr((char*)GPRS_MsgBuffer,"OFFSET: "))
        {      
            OFFSET_Y = ACTUAL_PY; 
            OFFSET_X = ACTUAL_RX;
            Flag_OK      = SET;
            Flag_SYNErr  = RESET;
            Flag_INVALID = RESET;
            CC_Bits = 18;
            goto END_SMS;
         }                    
        /*********************** SET PRIMARY SERVER ***********************************/    //SETPS
        else if(Ptr = strstr((char*)GPRS_MsgBuffer,"PS "))
        {     
            Flag_SYNErr = SET;
            Flag_INVALID = RESET;
            Flag_OK = RESET; 
            Ptr += 3;
            SPtr = Ptr;
            for(GP_Counter = 0;GP_Counter < 51; GP_Counter++,Ptr++)                   // SERVER IP MAIN
            {
              if(*Ptr == ' '){Flag_INVALID = SET;Flag_SYNErr = RESET; goto END_SMS;}
              if((*Ptr == '\r') || (*Ptr == '\n') || (*Ptr == '\0'))break;
            } 
            if(GP_Counter > 49){Flag_INVALID = SET;Flag_SYNErr = RESET; goto END_SMS;}
            
            if(Flag_INVALID == RESET)
            {
              Ptr = SPtr;
              if(Ptr = strstr(Ptr,":"))
              {
                Ptr++;
                if((atoi(Ptr) == 0) || (atoi(Ptr) > 65535))Flag_INVALID = SET;
                else 
                {
                  Flag_INVALID = RESET;
                  Flag_SYNErr = RESET;
                }
              }
              else goto END_SMS;
            }
         

            if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET))
            {
              CC_Bits = 1;
              if(Ptr = strstr(SPtr,":"))
              {
                if(Ptr > SPtr)
                {
                  memset(&SRVR_IP[MAIN][0],0,50);
                  strncpy(&SRVR_IP[MAIN][0],SPtr,Ptr-SPtr);
                  Ptr++;
                  SRVR_Port[MAIN] = atoi(Ptr);
                }
              }
              Flag_SYNErr  = RESET;
              Flag_INVALID = RESET;
              Flag_OK = SET;
              Flag_TCPConnect[MAIN] = RESET;Modem_PutString("AT+QICLOSE=0"); WAIT_MODEM_RESP(10);
            }  
            goto END_SMS;
         } 
        /******************** SET EMERGENCY SERVER ***********************************/   //SETSS
        else if(Ptr = strstr((char*)GPRS_MsgBuffer,"SS "))
        {
            Flag_SYNErr = SET;
            Flag_INVALID = RESET;
            Flag_OK = RESET; 
            Ptr += 3;
            SPtr = Ptr;
            for(GP_Counter = 0;GP_Counter < 51; GP_Counter++,Ptr++)                   // SERVER IP MAIN
            {
              if(*Ptr == ' '){Flag_INVALID = SET;Flag_SYNErr = RESET; goto END_SMS;}
              if((*Ptr == '\r') || (*Ptr == '\n') || (*Ptr == '\0'))break;
            } 
            if(GP_Counter > 49){Flag_INVALID = SET;Flag_SYNErr = RESET; goto END_SMS;}
            
            if(Flag_INVALID == RESET)
            {
              Ptr = SPtr;
              if(Ptr = strstr(Ptr,":"))
              {
                Ptr++;
                if((atoi(Ptr) == 0) || (atoi(Ptr) > 65535))Flag_INVALID = SET;
                else 
                {
                  Flag_INVALID = RESET;
                  Flag_SYNErr = RESET;
                }
              }
              else goto END_SMS;
            }
         

            if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET))
            {
              CC_Bits = 3;
              if(Ptr = strstr(SPtr,":"))
              {
                if(Ptr > SPtr)
                {
                  memset(&SRVR_IP[EMR][0],0,50);
                  strncpy(&SRVR_IP[EMR][0],SPtr,Ptr-SPtr);
                  Ptr++;
                  SRVR_Port[EMR] = atoi(Ptr);
                }
              }
              Flag_SYNErr  = RESET;
              Flag_INVALID = RESET;
              Flag_OK = SET;
              Flag_TCPConnect[EMR] = RESET;Modem_PutString("AT+QICLOSE=2"); WAIT_MODEM_RESP(10);
            }  
            goto END_SMS;
        
          }
        /******************** SET TERTIARY SERVER *********************************/   // SETTS
        else if(Ptr = strstr((char*)GPRS_MsgBuffer,"TS "))
        {
            Flag_SYNErr = SET;
            Flag_INVALID = RESET;
            Flag_OK = RESET; 
            Ptr += 3;
            SPtr = Ptr;
            for(GP_Counter = 0;GP_Counter < 51; GP_Counter++,Ptr++)                   // SERVER IP MAIN
            {
              if(*Ptr == ' '){Flag_INVALID = SET;Flag_SYNErr = RESET; goto END_SMS;}
              if((*Ptr == '\r') || (*Ptr == '\n') || (*Ptr == '\0'))break;
            } 
            if(GP_Counter > 49){Flag_INVALID = SET;Flag_SYNErr = RESET; goto END_SMS;}
            
            if(Flag_INVALID == RESET)
            {
              Ptr = SPtr;
              if(Ptr = strstr(Ptr,":"))
              {
                Ptr++;
                if((atoi(Ptr) == 0) || (atoi(Ptr) > 65535))Flag_INVALID = SET;
                else 
                {
                  Flag_INVALID = RESET;
                  Flag_SYNErr = RESET;
                }
              }
              else goto END_SMS;
            }
         

            if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET))
            {
              CC_Bits = 2;
              if(Ptr = strstr(SPtr,":"))
              {
                if(Ptr > SPtr)
                {
                  memset(&SRVR_IP[TER][0],0,50);
                  strncpy(&SRVR_IP[TER][0],SPtr,Ptr-SPtr);
                  Ptr++;
                  SRVR_Port[TER] = atoi(Ptr);
                }
              }
              Flag_SYNErr  = RESET;
              Flag_INVALID = RESET;
              Flag_OK = SET;
              Flag_TCPConnect[TER] = RESET;Modem_PutString("AT+QICLOSE=1"); WAIT_MODEM_RESP(10);
            }  
            goto END_SMS;
        
          } 
        /***************************** SETIMMOB **************************************/  // SET IMMOBILIZER   
        else if(Ptr = strstr((char*)GPRS_MsgBuffer,"IMMOB "))
        {
           Ptr += 6;
           if((*(Ptr+1) == '\r') || (*(Ptr+1) == '\n'))
           {
             if(*Ptr == '0') 
             {
                CC_Bits = 15;
                OP1_STOP;
                Vehicle.DOUT &=0xFE; 
                DO_STATUS = Vehicle.DOUT;
                Flag_OK = SET;
                Flag_INVALID = RESET; 
                Flag_SYNErr = RESET;
             }
             else if(*Ptr == '1')
             {
                CC_Bits = 15;
                OP1_START;
                Vehicle.DOUT |=0x01;
                DO_STATUS = Vehicle.DOUT;
                Flag_OK = SET;
                Flag_INVALID = RESET; 
                Flag_SYNErr = RESET;
             }
             else Flag_INVALID = SET;
           }
           else 
           {
             Flag_INVALID = SET;
             Flag_SYNErr = RESET;
             Flag_OK = RESET;
           }
           
           goto END_SMS;
           
         }
        /***************************** SETMOB **************************************/  // SET THE MASTER NUMBER 1-5
        else if(Ptr = strstr((char*)GPRS_MsgBuffer,"MOB "))
        {
            Ptr += 4; 
            GP_Counter = atoi(Ptr);
            if(GP_Counter < 1 || GP_Counter > 5){Flag_INVALID = SET;Flag_SYNErr = RESET;}
            GP_Counter -= 1;
            if(Flag_INVALID  == RESET)
            {
              Ptr++;
              if(*Ptr == ':')
              {
                Ptr += 1;
                if(*Ptr == '+')Ptr += 3;
                else if(*Ptr == '0')Ptr++;
                SPtr = Ptr;
                if(Ptr = strstr(Ptr,"\r"))
                {
                  memset(loc_buffer,0,50);           
                   if(((Ptr-SPtr) == 13) || ((Ptr-SPtr) == 10))
                    {
                     strncpy(loc_buffer,SPtr,Ptr-SPtr); 
                     Ptr= &loc_buffer[0];
                     while(*Ptr != '\0'){if(*Ptr < '0' || *Ptr > '9'){Flag_INVALID = SET;Flag_SYNErr = RESET;break;} Ptr++;} 
                     
                     if(Flag_INVALID == RESET)
                     {
                        CC_Bits = 4;
                        Flag_SYNErr = RESET;
                        Flag_OK = SET;
                        memcpy(&Vehicle.Master_No[GP_Counter][0],loc_buffer,15);
                        
                     }
                    }
                  else 
                  {
                    Flag_INVALID = SET;
                    Flag_SYNErr = RESET;
                    Flag_OK = RESET;
                  }
                }
               }
              else 
              {
                Flag_SYNErr = SET; 
                Flag_INVALID = RESET;
                Flag_OK = RESET;
                
              }
            }
            goto END_SMS;
           } 
        /*************************************** SETST ********************************/ //Set the Emergency state detection & tamper detection timeouts
        else if(Ptr = strstr((char*)GPRS_MsgBuffer,"ST "))                   
        { 
               Flag_SYNErr = SET;
               Flag_INVALID = RESET;
               Ptr += 3;
               if(*Ptr == 'S')                             // EMERGENCY STATE DETECTION 
               {
                 if(*(Ptr+1) ==':')
                 {
                   Flag_SYNErr = RESET;
                   Ptr += 2;
                   if(*Ptr == ' ')Flag_INVALID  = SET;
                   else if(atoi(Ptr) < 60001 && atoi(Ptr) > 49)
                   {
                     EMG_BP_FREQ = atoi(Ptr);  
                     Flag_OK = SET;
                   }
                   else 
                   {
                     Flag_INVALID  = SET;Flag_SYNErr = RESET;
                   }
                 }
               }
               
               if(Ptr = strstr(Ptr,"T")) 
               {
                 Flag_SYNErr = SET;
                 Ptr++;
                 if(*Ptr == ':')
                 {
                   Flag_SYNErr = RESET;
                   Ptr++;
                   if(*Ptr == ' ')Flag_INVALID  = SET;
                   else if(atoi(Ptr) < 60001 && atoi(Ptr) > 49)
                   {
                     EMG_WC_Timeout = atoi(Ptr); 
                     Flag_OK  = SET;
                   }
                   else 
                   {
                     Flag_INVALID  = SET;Flag_SYNErr = RESET;
                   }
                  }// EMERGENCY TAMPER DETECTION
                }
               
               if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET))
                 { 
                   CC_Bits = 31;
                   Flag_OK = SET;                   
                 }
               goto END_SMS;
             }  
        /************************************* SETVEHID *******************************/   // SET THE VEHICLE REGISTRATION NUMBER 
        else if(Ptr = strstr((char*)GPRS_MsgBuffer,"VEHID "))
        { 
            Ptr += 6;SPtr = Ptr;
            if(Ptr = strstr(Ptr,"\r"))
            {
              memset(loc_buffer,0,50);           
              if(((Ptr-SPtr) < 17) && (Ptr > SPtr))
                {
                   strncpy(loc_buffer,SPtr,Ptr-SPtr); 
                   Ptr = &loc_buffer[0];
                  
                   CC_Bits = 6;
                   memset(Vehicle.VRN,0,17);
                   memcpy(&Vehicle.VRN[0],loc_buffer,strlen(loc_buffer));
                   Flag_SYNErr = RESET;
                   Flag_OK = SET;
                }
              else 
              {
                Flag_INVALID = SET;
                Flag_SYNErr = RESET;
                Flag_OK = RESET;
              }
            }
             goto END_SMS;
         }  
        /****************** SETDOP ***************************************************/
        else if(Ptr = strstr((char*)GPRS_MsgBuffer,"DOP "))
        {
           Ptr += 4;
           if(*(Ptr + 1) == ',')
           {
             if((*(Ptr + 3) == '\r') || (*(Ptr + 3) == '\n'))
             {
               if((*Ptr == '1') && (*(Ptr+2) == '1'))                                   // 0-> low = gnd = op start
               {
                 OP1_STOP;
                 Vehicle.DOUT &=0xFE; 
                 DO_STATUS = Vehicle.DOUT;
                 Flag_INVALID = RESET;
                 Flag_SYNErr = RESET;
               }
               else if((*Ptr == '1') && (*(Ptr+2) == '0'))
               {
                 OP1_START;
                 Vehicle.DOUT |=0x01;
                 DO_STATUS = Vehicle.DOUT;
                 Flag_INVALID = RESET;   
                 Flag_SYNErr = RESET;
               }
               else if((*Ptr == '2') && (*(Ptr+2) == '1'))
               {
                 OP2_STOP;
                 Vehicle.DOUT &=0xFD; 
                 DO_STATUS = Vehicle.DOUT;
                 Flag_INVALID = RESET; 
                 Flag_SYNErr = RESET;
               }
               else if((*Ptr == '2') && (*(Ptr+2) == '0'))
               {
                 OP2_START;
                 Vehicle.DOUT |=0x02; 
                 DO_STATUS = Vehicle.DOUT;
                 Flag_INVALID = RESET;  
                 Flag_SYNErr = RESET;
               }
               else 
               {
                 Flag_INVALID = SET;Flag_SYNErr = RESET;
               } 
             }
             else 
             {
               Flag_INVALID = SET;Flag_SYNErr = RESET;
             }
           }
           else 
           {
              Flag_SYNErr  = SET; 
              Flag_INVALID = RESET;
              Flag_OK      = RESET;
            }
           
           if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET))
             { 
               CC_Bits = 7;
               Flag_OK = SET;
             }  
           
            goto END_SMS;
      }
        /***************************** SETCP **************************************/     // SET THE CUSTOM APN 
        else if(Ptr = strstr((char*)GPRS_MsgBuffer,"CP "))
        {
         Flag_SYNErr = SET;
         Flag_INVALID = RESET;
         Ptr += 3;
         if(*Ptr == 'P') 
         {
           Ptr++;
           if(*Ptr == ':')
           {
             Flag_SYNErr = RESET;
             Ptr++;
             if(Ptr = strstr(Ptr,"TCP"))Flag_INVALID = RESET;
             else 
             {
               Flag_INVALID = SET;
             }
           }
         }
         
         if(Ptr = strstr(Ptr,"A"))
         {
           Flag_SYNErr = SET;
            Ptr++;
            if(*Ptr == ':')
            {
               Flag_SYNErr = RESET;
               Ptr++;
               if(strlen(Ptr) > 32)
                {
                   Flag_INVALID = SET;
                }
               else 
               {
                 SPtr = Ptr;
                 if(SPtr = strchr(Ptr,' '))
                 {
                   Flag_INVALID = SET;
                 }
                 if(Flag_INVALID == RESET)
                 {
                   for(GP_Counter = 0; GP_Counter < 32;GP_Counter++,Ptr++)
                   {
                      if(*Ptr == '\r' || *Ptr == 0x0d || *Ptr == '\n'){GPRSData.SET_APN[GP_Counter] = 0;Flag_INVALID = RESET;break;}
                      else 
                      {
                        GPRSData.SET_APN[GP_Counter] = *Ptr;
                        
                        Flag_APNSet = RESET; 
                      }
                   }
                 }
               }
            }
         }
         
           if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET))
           { 
             CC_Bits = 8;
             Flag_OK = SET;
            
           }     
         goto END_SMS;
       }  
        /***************************** SETUI **************************************/    // SET THE UPDATE INTERVALS     
        else if(Ptr = strstr((char*)GPRS_MsgBuffer,"UI "))
        { 
           Flag_SYNErr = SET;
           Ptr += 3;
           if((*Ptr == 'A')|| (*Ptr == 'O')|| (*Ptr == 'H') || (*Ptr == 'S') || (*Ptr == 'E') || (*Ptr == 'T') || (*Ptr == 'I') || (*Ptr == 'C'))
           {
             if(*(Ptr+1)== ':')
             {
               Flag_SYNErr = RESET;
                if(SPtr = strstr(Ptr,"A"))                                  // ACTIVE UPDATE INTERVAL          
                 {
                    SPtr++;
                    if(*SPtr == ':')
                    {
                      SPtr++;   
//                      if(Protocol == DIMTS_PC)CC_Bits = 9;
                      if(*SPtr == ' ')Flag_INVALID  = SET;
                      else if((atoi(SPtr) > 3600) || (atoi(SPtr) < 5)){Flag_INVALID  = SET;Flag_SYNErr = RESET;}
                      else Active_Time = atoi(SPtr); 
                     }
                     else Flag_SYNErr   = SET;
                  }
                 if(SPtr = strstr(Ptr,"O"))
                 {
                    SPtr++;
                    if(*SPtr == ':')
                    {
                      SPtr++; 
//                      if(Protocol == DIMTS_PC)CC_Bits = 10;
                      if(*SPtr == ' ')Flag_INVALID  = SET;
                      else if((atoi(SPtr) > 3600) || (atoi(SPtr) < 5)){Flag_INVALID  = SET;Flag_SYNErr = RESET;}
                      else StandBy_Time = atoi(SPtr); 
                    }
                    else Flag_SYNErr   = SET;
                 }
                 if(SPtr = strstr(Ptr,"H"))                                 // HEALTH UPDATE INTERVAL
                 {
                   SPtr++;
                   if(*SPtr == ':')
                   {
                      SPtr++; 
//                      if(Protocol == DIMTS_PC)CC_Bits = 11;
                      if(*SPtr == ' ')Flag_INVALID  = SET;
                      else if((atoi(SPtr) > 3600) || (atoi(SPtr) < 5)){Flag_INVALID  = SET;Flag_SYNErr = RESET;}
                      else HLTH_FRQ = atoi(SPtr); 
                   }
                   else Flag_SYNErr   = SET;                 
                 }
                 if(SPtr = strstr(Ptr,"S"))
                 {
                   SPtr++;
                   if(*SPtr == ':')
                   {
                      SPtr++; 
                      if(*SPtr == ' ')Flag_INVALID  = SET;
                      else if((atoi(SPtr) > 3600) || (atoi(SPtr) < 5)){Flag_INVALID  = SET;Flag_SYNErr = RESET;}
                      else StopMode_Time = atoi(SPtr);  
                   }
                   else Flag_SYNErr   = SET;
                 }
                if(SPtr = strstr(Ptr,"E")) // EMERGENCY UPDATE INTERVAL
                 {
                   SPtr++;
                   if(*SPtr == ':')
                   {
                      SPtr++; 
//                      if(Protocol == DIMTS_PC)CC_Bits = 26;
                      if(*SPtr == ' ')Flag_INVALID  = SET;
                      else if((atoi(SPtr) > 3600) || (atoi(SPtr) < 5)){Flag_INVALID  = SET;Flag_SYNErr = RESET;}
                      else ES_Time = atoi(SPtr);  
                   }
                   else Flag_SYNErr   = SET;
                 }
                 
                 if(SPtr = strstr(Ptr,"T")) // TIME TO ENTER INTO SLEEPMODE  AFTER IGNITION OFF
                 {
                   SPtr++;
                   if(*SPtr == ':')
                   {
                      SPtr++; 
                      if(*SPtr == ' ')Flag_INVALID  = SET;
                      else if((atoi(SPtr) > 3600)){Flag_INVALID  = SET;Flag_SYNErr = RESET;}
                      else Time2Sleep = atoi(SPtr);
                    }
                    else Flag_SYNErr   = SET;
                 } 
                 
                 if(SPtr = strstr(Ptr,"I")) // Time to wait for generating over speed alert after device overspeeds
                 {
                   SPtr++;
                   if(*SPtr == ':')
                   {
                      SPtr++; 
                      if(*SPtr == ' ')Flag_INVALID  = SET;
                      else if((atoi(SPtr) > 3600) || (atoi(SPtr) < 5)){Flag_INVALID  = SET;Flag_SYNErr = RESET;}
                      else OVS_DeadTime = atoi(SPtr); 
                   }
                   else Flag_SYNErr   = SET;
                 }
                 if(SPtr = strstr(Ptr,"C:"))
                 {
                   SPtr++;
                    if(*SPtr == ':')
                    {
                      SPtr++;   
                      if(*SPtr == ' ')Flag_INVALID  = SET;
                      else if((atoi(SPtr) > 3600) || (atoi(SPtr) < 5)){Flag_INVALID  = SET;Flag_SYNErr = RESET;}
                      else TER_HitTime = atoi(SPtr); 
                     }
                     else Flag_SYNErr   = SET;
                 }
               
             }
           } 
         
           if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET))
             { 
//               if(Protocol != DIMTS_PC)CC_Bits = 9;
               Flag_OK = SET;
             }
           goto END_SMS;
         }
        /***************************** SETTD **************************************/    // SET THE THRESHOLD LEVEL
        else if(Ptr = strstr((char*)GPRS_MsgBuffer,"TD "))
        { 
           Ptr += 3;
           Flag_SYNErr = SET;
           if(((*Ptr == 'L')&&(*(Ptr+1) == 'B')) || ((*Ptr == 'H')&&(*(Ptr+1) == 'A')) || ((*Ptr == 'H')&&(*(Ptr+1) == 'B')) || ((*Ptr == 'R')&&(*(Ptr+1) == 'T')) || ((*Ptr == 'S')&&(*(Ptr+1) == 'L')) || ((*Ptr == 'W')&&(*(Ptr+1) == 'K')) || ((*Ptr == 'I') && (*(Ptr+1) == 'D'))) 
           {
             if(*(Ptr+2)== ':')
             {
              Flag_SYNErr = RESET;
              if(SPtr = strstr(Ptr,"LB"))
                {
                  SPtr += 2; 
                  if(*SPtr == ':')
                  {
                    SPtr++;
                    if(*SPtr == ' ')Flag_INVALID  = SET;
                    else if((atoi(SPtr) > 85) || (atoi(SPtr) < 5) || (*SPtr == ' ')){Flag_INVALID  = SET;}
                    else 
                    {
                      Flag_INVALID = RESET;
                      IBL = atoi(SPtr);                                                // ACTIVE UPDATE INTERVAL    
                    }
                  }
                  else Flag_SYNErr = SET;
                }
              
               if(SPtr = strstr(Ptr,"HA"))
                {
                  SPtr += 2; 
                  if(*SPtr == ':')
                  {
                    SPtr++;
//                    if(Protocol == DIMTS_PC)CC_Bits = 40;
                    if(*SPtr == ' ')Flag_INVALID  = SET;
                    else if((atof(SPtr) > 3.0) || (atof(SPtr) < 0.1) || (*SPtr == ' ')){Flag_INVALID  = SET;}
                    else 
                    {
                      Flag_INVALID = RESET;
                      HA = atof(SPtr);                                                // ACTIVE UPDATE INTERVAL     
                    }   
                  }
                  else Flag_SYNErr = SET; 
                }
              
               if(SPtr = strstr(Ptr,"HB"))
                {
                  SPtr += 2; 
                  if(*SPtr == ':')
                  {
                    SPtr++; 
//                    if(Protocol == DIMTS_PC)CC_Bits = 13;
                    if(*SPtr == ' ')Flag_INVALID  = SET;
                    else if((atof(SPtr) > 3.0) || (atof(SPtr) < 0.1) || (*SPtr == ' ')){Flag_INVALID  = SET;}
                    else 
                    {
                      Flag_INVALID = RESET;
                      HB = atof(SPtr);                                                // ACTIVE UPDATE INTERVAL  
                    }  
                  }
                  else Flag_SYNErr = SET; 
                }
     
              if(SPtr = strstr(Ptr,"RT"))
                {
                  SPtr += 2; 
                  if(*SPtr == ':')
                  {
                    SPtr++;  
//                    if(Protocol == DIMTS_PC)CC_Bits = 14;
                    if(*SPtr == ' ')Flag_INVALID  = SET;
                    else if((atoi(SPtr) > 360) || (atoi(SPtr) < 10) || (*SPtr == ' ')){Flag_INVALID  = SET;}
                    else 
                    {
                      Flag_INVALID = RESET;
                      RT = atoi(SPtr);                                                // ACTIVE UPDATE INTERVAL  
                    } 
                  }
                  else Flag_SYNErr = SET; 
                }
              
               if(SPtr = strstr(Ptr,"SL"))
                {
                  SPtr += 2; 
                  if(*SPtr == ':')
                  {
                    SPtr++; 
//                    if(Protocol == DIMTS_PC)CC_Bits = 15;
                    if(*SPtr == ' ')Flag_INVALID  = SET;
                    else if((atoi(SPtr) > 220) || (atoi(SPtr) < 10) || (*SPtr == ' ')){Flag_INVALID  = SET;}
                    else 
                    {
                      Flag_INVALID = RESET;
                      Speed_Limit = atoi(SPtr);                                                // ACTIVE UPDATE INTERVAL    
                    } 
                  }
                  else Flag_SYNErr = SET; 
                }
               
              if(SPtr = strstr(Ptr,"WK"))
                {
                  SPtr += 2; 
                  if(*SPtr == ':')
                  {
                    SPtr++;  
                    if(*SPtr == ' ')Flag_INVALID  = SET;
                    else if((atof(SPtr) > 7.9) || (atof(SPtr) < 0.2) || (*SPtr == ' ')){Flag_INVALID  = SET;}
                    else 
                    {
                      Accel_WK_Thrs = atof(SPtr);                                                // ACTIVE UPDATE INTERVAL 
                      Flag_INVALID = RESET;
                        
                  
                      if(Accel_WK_Thrs < 1.0)LIS3DH_WriteReg(0x5B,0x01); //0x02 //wake up threshold
                      else if(Accel_WK_Thrs > 5.0)LIS3DH_WriteReg(0x5B,0x05); //0x02 //wake up threshold
                      else LIS3DH_WriteReg(0x5B,(int)(Accel_WK_Thrs)); //0x02 //wake up threshold
                    }
                  }
                  else Flag_SYNErr = SET; 
                  
                }
               
              if(SPtr = strstr(Ptr,"ID"))
                {
                  SPtr += 2; 
                  if(*SPtr == ':')
                  {
                    SPtr++;   
                    if(*SPtr == ' ')Flag_INVALID  = SET;
                    else if((atoi(SPtr) > 60) || (atoi(SPtr) < 1) || (*SPtr == ' ')){Flag_INVALID  = SET;}
                    else 
                    {
                      Flag_INVALID = RESET;
                      IDL_Time = atoi(SPtr);                                                // IDLE TIME IN MINUTES    
                    } 
                  }
                  else Flag_SYNErr = SET; 
                }
              }
           } 
          
           if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET))
             { 
//               if(Protocol != DIMTS_PC) CC_Bits = 32;
               Flag_OK = SET;
             }
           
           goto END_SMS;
         }
        /*---------------  ONLY SERIAL -------------*/
        /************************** SETEIP *****************************************/    // ENABLE/DISABLE PRIMARY/SECONDARY/TERTIARY SERVER
        else if(Ptr = strstr((char*)GPRS_MsgBuffer,"EIP "))
        {
           Ptr += 4;
          
           Flag_INVALID = RESET;
           Flag_SYNErr = SET;
          if((*(Ptr+1) == ':') && ((*(Ptr+3) == '\r') || (*(Ptr+3) == '\n')))
           {
             Flag_SYNErr = RESET; 
             if(*Ptr == 'P')  
             {
               if(*(Ptr+2) == '1')     
               {
                 if((SRVR_IP[MAIN][0] != 0) && (SRVR_IP[MAIN][0] != ' ') && (SRVR_Port[MAIN] > 0))Flag_MAINServer = SET;
                 else Flag_INVALID = SET;
               }
               else if(*(Ptr+2) == '0')Flag_MAINServer = RESET;
               else Flag_INVALID = SET;
             }
            else if(*Ptr == 'S') 
             {
                if(*(Ptr+2) == '1')     
                {
                  if((SRVR_IP[EMR][0] != 0) && (SRVR_IP[EMR][0] != ' ') && (SRVR_Port[EMR] > 0))Flag_EMRServer = SET;
                  else Flag_INVALID = SET;
                }
                else if(*(Ptr+2) == '0')Flag_EMRServer = RESET;
                else Flag_INVALID = SET;
             }
            else if(*Ptr == 'T') 
             {
                if(*(Ptr+2) == '1')
                {
                  if((SRVR_IP[TER][0] != 0) && (SRVR_IP[TER][0] != ' ') && (SRVR_Port[TER] > 0))Flag_TERServer = SET;
                  else Flag_INVALID = SET;
                }
                else if(*(Ptr+2) == '0')Flag_TERServer = RESET;
                else Flag_INVALID = SET;
             }
            else 
             {
               Flag_SYNErr  = SET; 
              }
           } 

             
           if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET))
           { 
               CC_Bits = 33;
               Flag_OK = SET; 
           }
          
          goto END_SMS;
         }
        /***************** SETCLRSOS **********************************************/    // CLR SOS FROM TERTIARY SERVER
        else if(Ptr = strstr((char*)GPRS_MsgBuffer,"CLRSOS "))
        {
           Flag_SYNErr = RESET;
           CC_Bits = 12;
           Flag_INVALID = RESET;
           Flag_OK = SET;
           
           goto END_SMS;
         }
        /*********************** SETGEO **********************************************/
        else if(Ptr = strstr((char*)GPRS_MsgBuffer,"GEO "))
        {
           Flag_OK = RESET;
           Flag_SYNErr = SET;
           Ptr += 4;
           SPtr = Ptr;
           
           if((*Ptr >= '0') && (*Ptr <= '9'))                                   // VALID ROUTE ID 
           {
             if(*(Ptr+1) == ',')
             {
               if((*(Ptr+2) >= '0') && (*(Ptr+2) <= '9'))                       // VALID FENCE ID 
               {
                 if(*(Ptr+3) == ',')
                 {
                   if(((atof(Ptr+4)) > -91)  && ((atof(Ptr+4)) < 91)) 
                   {
                      Ptr += 4;
                      if(Ptr = strstr(Ptr,","))
                      {
                        Flag_SYNErr = RESET;
                        Ptr++;
                         if(((atof(Ptr)) > -181)  && ((atof(Ptr)) < 181)) 
                         {
                              
                           GF[*SPtr - 48].ID = *(SPtr) - 48;
                           GF[*SPtr - 48].LAT[*(SPtr+2) - 48] = atof(SPtr + 4);
                           GF[*SPtr - 48].LON[*(SPtr+2) - 48] = atof(Ptr);
                           
                            
                           CC_Bits = 13;
                           Flag_INVALID = RESET;
                           Flag_OK = SET;
                          
                         }
                         else {Flag_INVALID = SET;}
                      }
                   }
                   else {Flag_INVALID = SET; Flag_SYNErr = RESET;}
                 }
               }
             }
           }
            
           goto END_SMS;              
        }
        else 
        {
          
         Flag_SYNErr = SET;
         if(Ptr = strstr((char*)GPRS_MsgBuffer,"IP1-"))
         {
           Ptr += 4;
           SPtr = Ptr;
          for(GP_Counter = 0; GP_Counter < 51;GP_Counter++,Ptr++)
           {
             if((*Ptr == ',') || (*Ptr == '\r') || (*Ptr == '\n'))
             {
               Flag_INVALID = RESET;Flag_SYNErr = RESET;Flag_OK = RESET;
               break;
             }
             else 
              {
                 if(*Ptr == ' ')
                 {
                   Flag_INVALID = SET;
                   Flag_SYNErr = RESET;
                   Flag_OK = RESET;
                   break;
                 }
              }
           } 
           
          if(GP_Counter > 49)Flag_INVALID = SET;
           if(GP_Counter < 4)
           {
             Flag_INVALID = SET;
             Flag_SYNErr = RESET;
             Flag_OK = RESET;
           }
           
          if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET) && (GP_Counter > 3))
          {
          
             memset(&SRVR_IP[MAIN][0],0,50);
             Ptr = SPtr;
             for(GP_Counter = 0; GP_Counter < 50;GP_Counter++,Ptr++)
             {
               if((*Ptr == ',') || (*Ptr == '\r') || (*Ptr == '\n')){SRVR_IP[MAIN][GP_Counter] = 0;break;}
               else 
                {
                   SRVR_IP[MAIN][GP_Counter] = *Ptr;
                }
             } 
             CC_Bits = 1;
             Flag_OK = SET;
             Flag_INVALID = RESET;
             Flag_SYNErr = RESET;

             Flag_NewIP = SET;
         }
         else goto END_SMS;
           
         } 
        
         // SERVER PORT 1
         if(Ptr = strstr((char*)GPRS_MsgBuffer,"PORT1-"))
         {
           Flag_SYNErr = RESET;
           Flag_INVALID = RESET;
           Ptr += 6;
           if(atoi(Ptr) > 65535)
           {
             Flag_INVALID = SET;
           }
           else 
           {
             SRVR_Port[MAIN] = atoi(Ptr);  
             
             Flag_OK = SET;
             Flag_INVALID = RESET;
             Flag_SYNErr = RESET;
             
             Flag_NewIP = SET;
       
           }
           
           if((Flag_SYNErr == RESET) && (Flag_INVALID == RESET))
           {
             Flag_OK = SET;
             CC_Bits = 1;
           }
           
           
         };
          
         
         if(Flag_NewIP == SET){Flag_NewIP = RESET; Flag_TCPConnect[MAIN] = RESET;Modem_PutString("AT+QICLOSE=0"); WAIT_MODEM_RESP(10);}
           
         // SERVER IP 2
         if(Ptr = strstr((char*)GPRS_MsgBuffer,"IP2-"))
         {
           Ptr += 4;
           SPtr = Ptr; 
   
          for(GP_Counter = 0; GP_Counter < 51;GP_Counter++,Ptr++)
           {
             if((*Ptr == ',') || (*Ptr == '\r') || (*Ptr == '\n'))
             {
               Flag_INVALID = RESET;Flag_SYNErr = RESET;Flag_OK = RESET;
               break;
             }
             else 
              {
                 if(*Ptr == ' ')
                 {
                   Flag_INVALID = SET;
                   Flag_SYNErr = RESET;
                   Flag_OK = RESET;
                   break;
                 }
              }
           } 
           
          if(GP_Counter > 49)Flag_INVALID = SET;
          
           if(GP_Counter < 4)
           {
             Flag_INVALID = SET;
             Flag_SYNErr = RESET;
             Flag_OK = RESET;
           }
          
          
          if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET) && (GP_Counter > 3))
          {
           Ptr = SPtr;
           memset(&SRVR_IP[EMR][0],0,50);
           for(GP_Counter = 0; GP_Counter < 50;GP_Counter++,Ptr++)
           {
             if((*Ptr == ',') || (*Ptr == '\r') || (*Ptr == '\n')){SRVR_IP[EMR][GP_Counter] = 0;break;}
              else 
              {
                 SRVR_IP[EMR][GP_Counter] = *Ptr;
              }
           }    
          
           CC_Bits = 2;
           
           Flag_OK = SET;
           Flag_INVALID = RESET;
           Flag_SYNErr = RESET;

           Flag_NewIP2 = SET;
         }
         else goto END_SMS;
         };

         
         // SERVER PORT 2
         if(Ptr = strstr((char*)GPRS_MsgBuffer,"PORT2-"))
         {
           Flag_INVALID = RESET;
           Flag_SYNErr = RESET;
           Ptr += 6;
           if(atoi(Ptr) > 65535)
           {
             Flag_INVALID = SET;
           }
           else 
           {
           
           SRVR_Port[EMR] = atoi(Ptr);
           
            CC_Bits = 2;
            Flag_OK = SET;
            Flag_INVALID = RESET;
            Flag_SYNErr = RESET;

            Flag_NewIP2 = SET;
           
           }
           
         };
         
         
          // IF CHANGED CLOSE CONNECTION
         if(Flag_NewIP2 == SET){Flag_NewIP2 = RESET; Flag_TCPConnect[EMR] = RESET;Modem_PutString("AT+QICLOSE=2"); WAIT_MODEM_RESP(10);}
         
          // SERVER IP 3
         if(Ptr = strstr((char*)GPRS_MsgBuffer,"IP3-"))
         {
           Ptr += 4;
           SPtr = Ptr;
           
          for(GP_Counter = 0; GP_Counter < 51;GP_Counter++,Ptr++)
           {
             if((*Ptr == ',') || (*Ptr == '\r') || (*Ptr == '\n'))
             {
               Flag_INVALID = RESET;Flag_SYNErr = RESET;Flag_OK = RESET;
               break;
             }
             else 
              {
                 if(*Ptr == ' ')
                 {
                   Flag_INVALID = SET;
                   Flag_SYNErr = RESET;
                   Flag_OK = RESET;
                   break;
                 }
              }
           } 
           
           if(GP_Counter > 49)Flag_INVALID = SET;
           if(GP_Counter < 4)
           {
             Flag_INVALID = SET;
             Flag_SYNErr = RESET;
             Flag_OK = RESET;
           }
          
          
          if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET) && (GP_Counter > 3))
          {
           Ptr = SPtr;
           memset(&SRVR_IP[TER][0],0,50);
           for(GP_Counter = 0; GP_Counter < 50;GP_Counter++,Ptr++)
           {
             if((*Ptr == ',') || (*Ptr == '\r') || (*Ptr == '\n')){SRVR_IP[TER][GP_Counter] = 0;break;}
              else 
              {
                SRVR_IP[TER][GP_Counter] = *Ptr;
              }
           }  
           
           CC_Bits = 3;
           Flag_OK = SET;
           Flag_INVALID = RESET;
           Flag_SYNErr = RESET;
           Flag_NewIP3 = SET;
          }
          else goto END_SMS;
           
         };

         // SERVER PORT 3
         if(Ptr = strstr((char*)GPRS_MsgBuffer,"PORT3-"))
         {
           Flag_INVALID = RESET;
           Flag_SYNErr = RESET;
           Ptr += 6;
           if(atoi(Ptr) > 65535)
           {
             Flag_INVALID = SET;
           }
           else 
           {
             SRVR_Port[TER] = atoi(Ptr);

             CC_Bits = 3;
             Flag_OK = SET;
             Flag_INVALID = RESET;
             Flag_SYNErr = RESET;
             Flag_NewIP3 = SET;
            
           }
         }
         
        if(Flag_NewIP3 == SET){ Flag_NewIP3 = RESET; Flag_TCPConnect[TER] = RESET;Modem_PutString("AT+QICLOSE=1"); WAIT_MODEM_RESP(10);}

        
         // TRANS TIME
      if(Ptr = strstr((char*)GPRS_MsgBuffer,"TT-"))
         {
           Flag_INVALID = RESET;
           Flag_SYNErr = RESET;
           Flag_OK = RESET;
           Ptr += 3;
           if((atoi(Ptr) > 300) || (atoi(Ptr) < 10))
           {
             Flag_INVALID = SET;
           }
           else 
           {
            Trans_Time = atoi(Ptr);
            Flag_OK = SET;
            CC_Bits = 24;
           }
           
           
         }
         
        // NEW PASSWORD 
      if(Ptr = strstr((char*)GPRS_MsgBuffer,"PWD-"))
          {
            Flag_INVALID = RESET;
            Flag_SYNErr = RESET;
            Flag_OK = RESET;
            Ptr += 4;
            SPtr = Ptr;
            if((Ptr = strchr(SPtr,',')) ||(Ptr = strchr(SPtr,'\r')) || (Ptr = strchr(SPtr,'\n')))
            {
              if(((Ptr - SPtr) < 5) && (Ptr > SPtr))
              {
                Ptr = SPtr;
                for(GP_Counter = 0; GP_Counter < 4;GP_Counter++,Ptr++) 
                {
                    if((*Ptr == ',') || (*Ptr == '\r') || (*Ptr == '\n'))break;
                    if(((*Ptr >= 'A') && (*Ptr <= 'Z')) || ((*Ptr >= 'a') && (*Ptr <= 'z'))|| ((*Ptr >= '0') && (*Ptr <= '9')));
                    else 
                    {
                      Flag_INVALID = SET; break;
                    }
                }
              }
              else Flag_INVALID = SET;
            }
            

            if(GP_Counter < 2)
              {
                  Flag_INVALID = SET;
              }
            else if(Flag_INVALID == RESET)  
            {
            memset(PWD_IN,0,sizeof(PWD_IN));
            for(GP_Counter = 0; GP_Counter < 4;GP_Counter++,SPtr++) 
              {
                if((*SPtr == ',') || (*SPtr == '\r') || (*SPtr == '\n') || (*SPtr == '\0')){PWD_IN[GP_Counter] = 0;break;}
                else 
                {
                    PWD_IN[GP_Counter] = *SPtr;
                 }
              }
            
              Flag_OK = SET;
            }
            
            
           }
      if(Ptr = strstr((char*)GPRS_MsgBuffer,"MEMS-"))
         {
           Flag_INVALID = RESET;
           Flag_SYNErr = RESET;
           Flag_OK = RESET;
           Ptr += 5;
           if(*Ptr == 'E')Flag_MEMS_ENB = SET;
           else if(*Ptr == 'D')Flag_MEMS_ENB = RESET;
           else
            {
             Flag_INVALID = SET;
            }
           
           if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET))
           {
             Flag_OK = SET;
             CC_Bits = 21;
           }
           
           
         }
               
         
        // SIM PROFILE SWAPPING REQUEST 
       if(Ptr = strstr((char*)GPRS_MsgBuffer,"SP-"))                            //Sim Profile
          {
            Flag_INVALID = RESET;
            Flag_SYNErr = RESET;
            Flag_OK = RESET;
            Ptr += 3; 
            SP_REQ = *Ptr-48;
            if(SP_REQ == 0 || SP_REQ == 1 || SP_REQ == 2 /*|| SP_REQ == 3*/)Flag_SWAP = SET;
            else
            {
              Flag_INVALID = SET;
            }
             
            if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET))
             {
               Flag_OK = SET;
               CC_Bits = 25;
             }
          }
        // SIM SWAPPING ENABLE DISBALE 
       if(Ptr = strstr((char*)GPRS_MsgBuffer,"SWAP-"))                              //SWAPPING  
          {
            Flag_INVALID = RESET;
            Flag_SYNErr = RESET;
            Flag_OK = RESET;
            CC_Bits=20;
            Ptr += 5; 
            if(*Ptr == '1' || *Ptr == '0')
            {
              if(*Ptr == '1')Flag_SWAP_ENB = SET;
              else Flag_SWAP_ENB = RESET;
            }
            else
            {
              Flag_INVALID = SET;
            }
             
            if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET))
             {
               Flag_OK = SET;
             }
          } 
         if(Ptr = strstr((char*)GPRS_MsgBuffer,"SAT-"))                            //Sleep Again Time  
          {
            Flag_INVALID = RESET;
            Flag_SYNErr = RESET;
            Flag_OK = RESET;
            Ptr += 4; 
            if(*Ptr >= '0' || *Ptr <= '9')
            {
               if((atoi(Ptr) > 60) && (atoi(Ptr) < 601))
              {
               SleepAgainTime = atoi(Ptr);
               CC_Bits = 23;
              }
              else Flag_INVALID = SET;
            }
            else
            {
              Flag_INVALID = SET;
            }
             
            if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET))
             {
               Flag_OK = SET;
             }
          } 
         
         
         // EMERGENCY SELF TIMEOUT TIME 
         if(Ptr = strstr((char*)GPRS_MsgBuffer,"ED-"))
         {
           Flag_INVALID = RESET;
           Flag_SYNErr = RESET;
           Flag_OK = RESET;
           Ptr += 3; 
           if((atoi(Ptr) > 7200) || (atoi(Ptr) < 60))
           {
             Flag_INVALID = SET;
           }
           else 
           {
            ED_Time = atoi(Ptr);
            CC_Bits = 16;
           }
           
           if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET))
             {
               Flag_OK = SET;
             }
           
           
         }
          
          if(Ptr = strstr((char*)GPRS_MsgBuffer,"EBL-"))                            // EBL  
          {
            Flag_INVALID = RESET;
            Flag_SYNErr = RESET;
            Flag_OK = RESET;
            Ptr += 4; 
            if(*Ptr >= '0' || *Ptr <= '9')
            {
               if((atoi(Ptr) > 4) && (atoi(Ptr) < 51))
              {
               EBL = atoi(Ptr);
               Flag_Check_EXT_PWR = SET;
               CC_Bits = 22;
              }
              else Flag_INVALID = SET;
            }
            else
            {
              Flag_INVALID = SET;
            }
             
            if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET))
             {
               Flag_OK = SET;
             }
          } 
         
          if(Ptr = strstr((char*)GPRS_MsgBuffer,"DSF-"))                            // DeepSleepFreq  
          {
            Flag_INVALID = RESET;
            Flag_SYNErr = RESET;
            Flag_OK = RESET;
            Ptr += 4; 
            if(*Ptr >= '0' || *Ptr <= '9')
            {
              if((atoi(Ptr) > 59) && (atoi(Ptr) < 86401))
              {
               DeepSleepFreq = atoi(Ptr);
              }
              else Flag_INVALID = SET;
            }
            else
            {
              Flag_INVALID = SET;
            }
             
            if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET))
             {
               Flag_OK = SET;
             }
          } 
         
         // DEEP SLEEP FREQ ENABLE DISBALE 
       if(Ptr = strstr((char*)GPRS_MsgBuffer,"DSC-"))                              //DSF Counter ENABLE DISABLE  
          {
            Flag_INVALID = RESET;
            Flag_SYNErr = RESET;
            Flag_OK = RESET;
            Ptr += 4; 
            if(*Ptr == '1' || *Ptr == '0')
            {
              if(*Ptr == '1')Flag_DSF_ENB = SET;
              else Flag_DSF_ENB = RESET;
            }
            else
            {
              Flag_INVALID = SET;
            }
             
            if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET))
             {
               Flag_OK = SET;
             }
          } 
         
         
         
        }
       }  // set end
    else if(strstr((char*)GPRS_MsgBuffer,"@CLR#"))
    {
// CLEAR ODDO
         if(Ptr = strstr((char*)GPRS_MsgBuffer,"ODDO"))
         {
            Ptr += 4;
            MTR = 0; KM = 0;
            FlashAddress = SPIFLASH_CONFIG_ODO;
            memset(loc_buffer,0,30);
            sprintf(loc_buffer,"KM-%u,MTR-%hu",KM,MTR);  
            if(Flag_SPIOK == SET)
              {
               SPI_FLASH_SectorErase(FlashAddress);
               SPI_FLASH_PageWrite(loc_buffer,FlashAddress,strlen(loc_buffer));
              } 
             Send_SMS(ACKN,SET);
         }
     }
    else if(Ptr = strstr((char*)GPRS_MsgBuffer,"CLR"))
    {
       if(Ptr = strstr(GPRS_MsgBuffer,"PKT"))
       {
          TCP_BackCnt[MAIN] = 0;
          TCP_BackCnt[TER] = 0;
          EMRGY_BKP_No = 0;
          
          RTC_WriteBackupRegister(RTC_BKP_DR0,(TCP_BackCnt[MAIN] << 16 | TCP_BackCnt[TER]));
                    
          FlashAddress = SPIFLASH_CONFIG;
          memset(loc_buffer,0,50);
          sprintf(loc_buffer,"Backup1-%hu,Backup2-%hu,EMRGY-%hu",TCP_BackCnt[MAIN],TCP_BackCnt[TER],EMRGY_BKP_No);  
             
           if(Flag_SPIOK == SET)
            {
             SPI_FLASH_SectorErase(FlashAddress);
             SPI_FLASH_PageWrite(loc_buffer,FlashAddress,strlen(loc_buffer));
             Send_SMS(ACKN,SET);
             goto END_MSG;
            }
           
           
           Flag_INVALID = RESET;
           Flag_SYNErr = RESET;
           goto END_SMS;
        }
       else if(Ptr = strstr(GPRS_MsgBuffer,"MOB "))
       {
         Ptr += 4;
         if((*Ptr > '0') && (*Ptr <= '5'))
         {
            memset(&Vehicle.Master_No[*Ptr - 49][0],0,15);
            sprintf(&Vehicle.Master_No[*Ptr - 49][0],"N.A0000000"); 
            Flag_OK = SET;
            Flag_INVALID = RESET;
            Flag_SYNErr = RESET;
            
            
         }
         else 
         {
           Flag_INVALID = SET;
           Flag_SYNErr = RESET;
         }
         goto END_SMS;
       }
       else if(Ptr = strstr(GPRS_MsgBuffer,"MOBALL"))
       {    
          memset(&Vehicle.Master_No[0][0],0,15);
          memset(&Vehicle.Master_No[1][0],0,15);
          memset(&Vehicle.Master_No[2][0],0,15);
          memset(&Vehicle.Master_No[3][0],0,15);
          memset(&Vehicle.Master_No[4][0],0,15);
          
          sprintf(&Vehicle.Master_No[0][0],"N.A0000000");                           // DEFAULT MASTER NUMBER SET TO NONE
          sprintf(&Vehicle.Master_No[1][0],"N.A0000000");                           // DEFAULT MASTER NUMBER SET TO NONE
          sprintf(&Vehicle.Master_No[2][0],"N.A0000000");                           // DEFAULT MASTER NUMBER SET TO NONE
          sprintf(&Vehicle.Master_No[3][0],"N.A0000000");                           // DEFAULT MASTER NUMBER SET TO NONE
          sprintf(&Vehicle.Master_No[4][0],"N.A0000000");                           // DEFAULT MASTER NUMBER SET TO NONE
      
          
          
          Flag_OK = SET;
          Flag_INVALID = RESET;
          Flag_SYNErr = RESET;
          goto END_SMS;   
       }
       else if(strstr(GPRS_MsgBuffer,"CLRSOS"))goto CLR;
       else 
       {
          Flag_OK = RESET;
          Flag_INVALID = RESET;
          Flag_SYNErr = SET;
          goto END_SMS;  
       }
      

   } 
    else if(Ptr = strstr((char*)GPRS_MsgBuffer,"RST "))
    {
       if(Protocol == BSNL_MH)CC_Bits = 0;
       else CC_Bits = 19;
       Ptr += 4;
       if(*Ptr == 'S') 
       {
         Flag_SysReset = SET; 
         Send_SMS(ACKN,SET);
         Flag_TxENB = RESET;
         Flag_LogIn = RESET;
         Flag_Debug_GNSS = RESET;
         Flag_Debug_GPRS = RESET;
       }
       else if(*Ptr == 'M') {Flag_MODULE_M66_RST = SET; Send_SMS(ACKN,SET);}
       else if(*Ptr == 'H') 
       {
         if(Vehicle.Ignition[0] == 'F')
         {
           Send_SMS(ACKN,SET);   
           TAKE_FUL_BKP(); 
           Write_Oddo(); 
           REG_LM2576(DISABLE); 
           IB_DSB;
         }
         else 
         {
           Send_SMS(NA,SET); 
         }
         
       }
       else
       {
          Send_SMS(INVALID,SET);
       }
       goto END_MSG;
     
   }
    else if(strstr((char*)GPRS_MsgBuffer,"GEOFCTRY"))
    {
     for(GP_Counter = 0;GP_Counter < 10; GP_Counter++)
     { 
        GF[GP_Counter].ID = 0;
        GF[GP_Counter].Last_FS = 0;
        for(FlashAddress = 0; FlashAddress < 10; FlashAddress++)
         {
           GF[GP_Counter].LAT[FlashAddress] = 0;
           GF[GP_Counter].LON[FlashAddress] = 0;
         }
      }
     
      Flag_FlashError = SET;
      Write_Config();
      if(Flag_FlashError == SET)Send_SMS(FLASH_ERR,SET);
      else Send_SMS(ACKN,SET);
      goto END_MSG;
   } 
    else if(strstr((char*)GPRS_MsgBuffer,"FCTRY"))
    {
      Send_SMS(ACKN,SET);
      SET_FACTORY();
      goto END_MSG;
    }
    else if(((strstr((char*)GPRS_MsgBuffer,"STOP_MSG")) || (strstr((char*)GPRS_MsgBuffer,"CLRSOS")))&& (Flag_Emrgcy == SET))
    {
    CLR:
      if(Flag_STOPMSG == SET)
      {
        ED_Timer = 0;
        Flag_Emrgcy = RESET;
        
        CC_Bits = 12; 
        Save_EMR();
        
        Flag_EA = RESET;
        Flag_EA_OFF = SET; 
        Flag_OK = SET;
        Flag_MAIN_PKT = SET;
        Flag_TER_PKT = SET;
        ServerHit_Time = 3; 
        TER_ServerHit_Time = TER_HitTime + 3;
        
        Flag_EM_LED = RESET; 
        Get_EMRGY_PKT(); 
        Flag_HitServ = SET;  
      }
      else 
      {
        Flag_OK = RESET;
        Flag_INVALID = RESET;
        Flag_SYNErr = SET;
        goto END_SMS;
      }
    }    
    else if((strstr((char*)GPRS_MsgBuffer,"GET")) || (strstr((char*)GPRS_MsgBuffer,"@GET#")))goto GET_Type;
    else if(strstr((char*)GPRS_MsgBuffer,"@POLL#")) 
    {
        Send_SMS(ACKN,SET);
        
        Flag_MAIN_PKT = SET;
        Flag_TER_PKT = SET;
        ServerHit_Time = 3; 
        TER_ServerHit_Time = TER_HitTime + 3;
      }    // POLLING
   
    
  END_SMS:
    
    /*------------ CHECK FOR VALID DATA ------------------------------------------*/
   if((Active_Time  > 3600)  || (Active_Time  < 5)) Active_Time  = 10;
   if((StandBy_Time > 3600)  || (StandBy_Time < 5)) StandBy_Time = 1800;
   if((ES_Time      > 3600)  || (ES_Time      < 5)) ES_Time      = 30;
   if((Trans_Time   > 300)    || (Trans_Time  < 10)) Trans_Time = 20;
   if((StopMode_Time > 3600) || (StopMode_Time < 5))StopMode_Time = 1800;
   if(Time2Sleep  > 3600)Time2Sleep = 60;
   if((OVS_DeadTime > 3600)  || (OVS_DeadTime  < 5))OVS_DeadTime = 5;
   if(( SleepAgainTime  > 600)  || (SleepAgainTime    < 120))SleepAgainTime = 120;
   if((Speed_Limit  > 220)   || (Speed_Limit < 10)) Speed_Limit  = 80;
       
   if((TER_HitTime  > 3600)  || (TER_HitTime  < 5)) TER_HitTime  = 10;
   
    if(HA > 3.0 || HA < 0.1)HA = 2.50;                                      // VALUE IN G-FORCE 
    if(HB > 3.0 || HB < 0.1)HB = 2.50;
    if(RT > 360 || RT < 10) RT = 35;
    if(IBL > 85 || IBL < 5)IBL = 35;
    if(EBL > 51 || EBL < 5)EBL = 50;
    if(HLTH_FRQ < 5 || HLTH_FRQ > 3600)HLTH_FRQ = 600;
    if(EMG_BP_FREQ    > 60000 || EMG_BP_FREQ    < 50)EMG_BP_FREQ = 3000;
    if(EMG_WC_Timeout > 60000 || EMG_WC_Timeout < 50)EMG_WC_Timeout = 50000;
    if(IDL_Time > 60  || IDL_Time < 1)IDL_Time = 10;
    
    if(ED_Time > 7200 || ED_Time < 20)ED_Time = 30;
    if(DeepSleepFreq > 86400 || DeepSleepFreq < 60) DeepSleepFreq = 120;
    
    if(CC_Bits > 0)
    {   
      CC_Data(0);  // SMS
      CC_Data_TER(0);
    }

    if(Flag_OK == SET)
    { 
      Flag_FlashError = SET;
      Write_Config();
      Flag_OK = RESET; 
      if(Flag_FlashError == SET)Send_SMS(FLASH_ERR,SET);
      else Send_SMS(ACKN,SET);
    }
    else if(Flag_INVALID == SET){Flag_INVALID = RESET; Send_SMS(INVALID,SET);}
    else if(Flag_SYNErr  == SET){Flag_SYNErr  = RESET; Send_SMS(SYN_ERR,SET);}
    
/*------------ END OF CHECK FOR VALID DATA -----------------------------------*/
 }
  
/*---------- GET COMMANDS , ALARM, ALERTS ------------------------------------*/
   else if(((strstr((char*)GPRS_MsgBuffer,"GET")) || (strstr((char*)GPRS_MsgBuffer,"@GET#"))) && ((Flag_MstAuthOK == SET) || (Flag_PswAuthOK == SET)))  //change
   {
   GET_Type :
     if(strstr((char*)GPRS_MsgBuffer,"CONFIG"))Send_SMS(CONFIG,SET);
     else if(Ptr = strstr((char*)GPRS_MsgBuffer,"IOSTS"))Send_SMS(IOSTATUS,SET);
     else if(strstr((char*)GPRS_MsgBuffer,"STS"))Send_SMS(GETSTS,SET);
     else if(strstr((char*)GPRS_MsgBuffer,"VEHID"))Send_SMS(GETVID,SET);
     else if(Ptr = strstr((char*)GPRS_MsgBuffer,"MOB "))
         {  
           Ptr += 4;
           if((*(Ptr + 1) == '\r') || (*(Ptr + 1) == '\n'))
           {
             if(*Ptr == '1')      Send_SMS(MOBNUM1,SET);
             else if (*Ptr == '2')Send_SMS(MOBNUM2,SET);
             else if (*Ptr == '3')Send_SMS(MOBNUM3,SET);
             else if (*Ptr == '4')Send_SMS(MOBNUM4,SET);
             else if (*Ptr == '5')Send_SMS(MOBNUM5,SET);
             else 
             {
               Send_SMS(SYN_ERR,SET);
               goto END_MSG;
             }
           }
           else 
             {
               Send_SMS(SYN_ERR,SET);
               goto END_MSG;
             }
         }
     else if(Ptr = strstr((char*)GPRS_MsgBuffer,"VER"))Send_SMS(HW_VER,SET);
     else if(Ptr = strstr((char*)GPRS_MsgBuffer,"SMSPKT"))Send_SMS(SMSPKT,SET);
     else if(Ptr = strstr((char*)GPRS_MsgBuffer,"FENCE "))
      {
        Ptr += 6;
        if((*Ptr >= '0') && (*Ptr <= '9'))
        {
          R_ID = *Ptr - 48;
          Send_SMS(GEO_FENCE,SET);
        }
        else 
         {
           Send_SMS(SYN_ERR,SET);
           goto END_MSG;
         }
      }
     else if(Ptr = strstr((char*)GPRS_MsgBuffer,"GEO "))
     {
       Ptr += 4;
       if((*Ptr >= '0') && (*Ptr <= '9'))
       {
         R_ID   = *Ptr - 48;
         Ptr++;
         if(*Ptr == ',')
         {
           Ptr++;
           if((*Ptr >= '0') && (*Ptr <= '9'))
           {
              FNC_ID = *Ptr - 48;
              Send_SMS(GEOFENCE,SET);
           }
          else 
          {
            Send_SMS(INVALID,SET);
            goto END_MSG;
          } 
         }
         else 
          {
            Send_SMS(SYN_ERR,SET);
            goto END_MSG;
          }
       }
       else 
       {
         Send_SMS(INVALID,SET);
         goto END_MSG;
       }
     }
     else if(Ptr = strstr((char*)GPRS_MsgBuffer,"HPKT"))
     {
       Send_SMS(HEALTH,SET);
     }
     else if(Ptr = strstr((char*)GPRS_MsgBuffer,"PARAMS"))
     {
       Send_SMS(PARAMS,SET);
     }
     else if(Ptr = strstr((char*)GPRS_MsgBuffer,"NUMBER:"))
     {
       Ptr += 7;
       if(*Ptr == '0')Ptr += 1;
       else if(*Ptr == '+')Ptr += 3;
       if((*Ptr > '0') && (*Ptr <= '9'))
       {
          SPtr = Ptr;
          if((Ptr = strstr(Ptr,"\r")) || (Ptr = strstr(Ptr,"\n")) || (Ptr = strstr(Ptr,",")))
              {
                memset(loc_buffer,0,50);           
                 if(((Ptr-SPtr) == 13) || ((Ptr-SPtr) == 10))
                  {
                   strncpy(loc_buffer,SPtr,Ptr-SPtr); 
                   Ptr= &loc_buffer[0];
                   while(*Ptr != '\0'){if(*Ptr < '0' || *Ptr > '9'){Flag_INVALID = SET;Flag_SYNErr = RESET;break;} Ptr++;} 
                   
                   if(Flag_INVALID == RESET)
                   {
                      CC_Bits = 4;
                      Flag_SYNErr = RESET;
                      memcpy(&GPRSData.Mobile_No[0],loc_buffer,15);
                      Send_SMS(LOCATION,SET);
                   }
                  }
                else 
                {
                  Flag_INVALID = SET;
                  Flag_SYNErr = RESET;
                  Flag_OK = RESET;
                }
              }
       }
       
     }
     else if(strstr((char*)GPRS_MsgBuffer,"DEBUG"))Send_SMS(DEBUG,SET);
     else if(strstr((char*)GPRS_MsgBuffer,"LOC"))  Send_SMS(LOCATION,SET);
     //else if(strstr((char*)GPRS_MsgBuffer,"GEO"))  Send_SMS(GEO_FENCE,SET);
     else if(strstr((char*)GPRS_MsgBuffer,"GPS"))  Send_SMS(GPSDATA,SET);
     else if(strstr((char*)GPRS_MsgBuffer,"GPRS")) Send_SMS(GPRSDATA,SET);
     else if(strstr((char*)GPRS_MsgBuffer,"INFO")) Send_SMS(INFO,SET);
     else if(strstr((char*)GPRS_MsgBuffer,"CONF")) Send_SMS(CONF,SET);
     else if(strstr((char*)GPRS_MsgBuffer,"DFU"))  { if(Flag_PswAuthOK || Flag_MstAuthOK)Send_SMS (DFU_DETAIL,SET);}
     else 
     {
        Send_SMS(SYN_ERR,SET);
        
     }
     
     goto END_MSG;
   }
  

   else if(strstr((char*)GPRS_MsgBuffer,"@POLL#")) 
   {
        Send_SMS(ACKN,SET);
        Flag_MAIN_PKT = SET;
        Flag_TER_PKT = SET;
        ServerHit_Time = 3; 
        TER_ServerHit_Time = TER_HitTime + 3;
    } 
  else Send_SMS(INVALID,SET);
  
END_MSG :
  
  
   mSec_Delay(100); 
   Modem_PutString("AT+QMGDA=*DEL ALL*");WAIT_MODEM_RESP(5);                    // DELETE SMS IF RECIEVED BY +CMTI  
   mSec_Delay(100);
   Modem_PutString("AT+CMGD=1,4");WAIT_MODEM_RESP(5);
   SMS_LOC = 0;
   //if(Flag_GPRSUpdate == RESET)memset((char*)GPRS_MsgBuffer,0,strlen(GPRS_MsgBuffer));             // CLEAR SMS BUFFER MEMORY
   if(strlen(GPRS_MsgBuffer) < 255)
   {
      memset(GPRS_MsgBuffer,0,strlen(GPRS_MsgBuffer));
   }
   else 
   {
      memset(GPRS_MsgBuffer,0,250);
   }
   if(Flag_DFU == SET){Flag_DFU = RESET;Run_IAP();}
      
}
/*******************************************************************************
* Function Name : Send_SMS
* Description   : Send SMS via GPRS Module 
* Input         : string
* Output        : None
* Return        : None
*******************************************************************************/
void Send_SMS(uint8_t Subject,FlagStatus GSM_STATUS)
{
     char *Ptr;
     char Temp_Buffer[30];
     uint8_t UpLoad_Time;
     uint16_t GP_Counter;
     
     uint64_t E_CKSM;
     
     E_CKSM = 0;
     
     Ptr = NULL;
     GP_Counter = 0;
     UpLoad_Time = 0;
     
    
     
    if(GSM_STATUS == SET  && Subject != ATC) 
     {
       if((Subject == EMG) || (Subject == EMRN) || (Subject == EMRF) || (Subject == OVS) || (Subject == TLT) || (Subject == GEN) ||  (Subject == GEX))
       {
         if((Vehicle.Master_No[0][0] == 0 || Vehicle.Master_No[0][0] == 'n' || Vehicle.Master_No[0][0] == 'N')) goto SKIP;
         memset(Temp_Buffer,0,30);
         strncpy(Temp_Buffer,&Vehicle.Master_No[0][0],strlen(&Vehicle.Master_No[0][0])); 
       }
       else if(Subject == DFU)
       {
         if((DFU_Mob[0] == 0 || DFU_Mob[0] == 'n' || DFU_Mob[0] == 'N')) goto SKIP;
         memset(Temp_Buffer,0,30);
         strncpy(Temp_Buffer,&DFU_Mob[0],strlen(&DFU_Mob[0])); 
       }
       else if(Subject == HLTH_ACTV)
       {
         if((Reply_No[0] == 0 || Reply_No[0] == 'n' || Reply_No[0] == 'N')) goto SKIP;
         memset(Temp_Buffer,0,30);
         strncpy(Temp_Buffer,&Reply_No[0],strlen(&Reply_No[0])); 
       }
       else 
       {
         if((GPRSData.Mobile_No[0] == 0 || GPRSData.Mobile_No[0] == 'n' || GPRSData.Mobile_No[0] == 'N')) goto SKIP;
         memset(Temp_Buffer,0,30);
         strncpy(Temp_Buffer,&GPRSData.Mobile_No[0],strlen(&GPRSData.Mobile_No[0])); 
       }
       
       memset(GPRS_Buffer,0,50);GPRS_Count = 0;
       Modem_PutString("AT+QMGDA=*DEL ALL*");WAIT_MODEM_RESP(5);                  // FIRST DELETE SMS & WAIT FOR MODEM RESPONSE                        
       Serial_PutString_GPRS("AT+CMGS=");                                         // SEND COMMAND TO START SMS
       Serial_SendData_GPRS(0x22);                                                // INSERT '"'
       
       if(Flag_MsgSrvr == RESET)
       {
         Serial_SendData_GPRS('+');                                                 // FOR ALL MOBILE SMS ROAMING
         Serial_SendData_GPRS('9');
         Serial_SendData_GPRS('1');
       }
       else Flag_MsgSrvr = RESET;
       
//       if(Subject == DFU)Serial_PutData_GPRS(DFU_Mob,strlen(DFU_Mob));                         // SEND DFU NUMBER  (DFU SUNJECT)
//       else if(Subject == EMG)Serial_PutData_GPRS(&Vehicle.Master_No[0][0],strlen(&Vehicle.Master_No[0][0])); 
//       else if(Subject == HLTH_ACTV)Serial_PutData_GPRS(Reply_No,strlen(Reply_No));
//       else Serial_PutData_GPRS(GPRSData.Mobile_No,strlen(GPRSData.Mobile_No));                           // SEND MOBILE NUMBER 
       Serial_PutData_GPRS(Temp_Buffer,strlen(Temp_Buffer));
       Serial_SendData_GPRS(0x22);Serial_SendData_GPRS(13);                       // INSERT '"' & LF
     }
     
    
     memset((char*)GPRS_SendBuffer,0,sizeof(GPRS_SendBuffer));
     GPRS_Buffer[160] = 0;
     GPRS_Buffer[250] = 0;
     GPRS_Buffer[498] = 0;
     GPRS_Buffer[499] = 0;
     GPRS_Count = 0;
     
     
     switch(Subject)
     {
     
     case ATC        :                                                          // Send AT COMMAND TO MODEM
                        Ptr = strstr((char*)GPRS_MsgBuffer,"SEND-")+5;
                        Modem_PutString(Ptr);WAIT_MODEM_RESP(5);
                        strcat(GPRS_SendBuffer,GPRS_Buffer);
                        
                        memset(GPRS_Buffer,0,50);GPRS_Count = 0;
                        Modem_PutString("AT+QMGDA=*DEL ALL*");WAIT_MODEM_RESP(5);                  // FIRST DELETE SMS & WAIT FOR MODEM RESPONSE                        
                        Serial_PutString_GPRS("AT+CMGS=");                                         // SEND COMMAND TO START SMS
                        Serial_SendData_GPRS(0x22);                                                // INSERT '"'
                        Serial_SendData_GPRS('+');                                                 // FOR ALL MOBILE SMS ROAMING
                        Serial_SendData_GPRS('9');
                        Serial_SendData_GPRS('1');
                        Serial_PutData_GPRS(GPRSData.Mobile_No,strlen(GPRSData.Mobile_No));                           // SEND MOBILE NUMBER 
                        Serial_SendData_GPRS(0x22);Serial_SendData_GPRS(13);                       // INSERT '"' & LF
                        break;
      
     case EMRN          :sprintf((char*)GPRS_SendBuffer,"VRN-%s Emergency ON",Vehicle.VRN);break;
     case EMRF          :sprintf((char*)GPRS_SendBuffer,"VRN-%s Emergency OFF",Vehicle.VRN);break;
     case OVS           :sprintf((char*)GPRS_SendBuffer,"VRN-%s Over Speed",Vehicle.VRN);break;
     case TLT           :sprintf((char*)GPRS_SendBuffer,"VRN-%s TILT Alert",Vehicle.VRN);break;
     case GEN           :sprintf((char*)GPRS_SendBuffer,"VRN-%s Fence Entry ",Vehicle.VRN);break;
     case GEX           :sprintf((char*)GPRS_SendBuffer,"VRN-%s Fence Exit ",Vehicle.VRN);break;
     
     
     case GPSDATA       :sprintf((char*)GPRS_SendBuffer,"#");                   // START OF STRING #
                         strcat((char*)GPRS_SendBuffer,(char*)GPRSData.IMEI_No);// ADD IMEI NUMBER 
                         if(Flag_GNSSFix == SET)                                             
                            {
                              strcat((char*)GPRS_SendBuffer,",");
                              strcat((char*)GPRS_SendBuffer,GNSSData.DATE);      // ADD CURRENT DATE
                              strcat((char*)GPRS_SendBuffer,GNSSData.TIME);      // ADD CURRENT TIME
                              strcat((char*)GPRS_SendBuffer,GNSSData.LAT);       // ADD LAT CO-OR. FROM GPS/GNSS STRING  
                              strcat((char*)GPRS_SendBuffer,GNSSData.LON);       // ADD LONG CO-OR. FROM GPS/GNSS STRING           
                              strcat((char*)GPRS_SendBuffer,GNSSData.SPEED);     // ADD SPEED
                              strcat((char*)GPRS_SendBuffer,GNSSData.DIRECTION); // ADD DIRECTION
                              strcat((char*)GPRS_SendBuffer,GNSSData.Altitude);  // ADD ALTITUDE VALUE IN METER FROM GPGGA STRING 
                              strcat((char*)GPRS_SendBuffer,",");                // ADD SEPARATOR
                              strcat((char*)GPRS_SendBuffer,GNSSData.PDOP);      // ADD MINIMUM HDOP VALUE AFTER COMPARING BETWEEN GPS & GNSS 
                              strcat((char*)GPRS_SendBuffer,",");                // ADD SEPARATOR
                              strcat((char*)GPRS_SendBuffer,GNSSData.HDOP);      // ADD MINIMUM HDOP VALUE AFTER COMPARING BETWEEN GPS & GNSS 
                              strcat((char*)GPRS_SendBuffer,",");                // ADD SEPARATOR
                              GP_Counter = strlen(GPRS_SendBuffer);              // TOTAL SIZE OF SERVER DATA
                              Ptr = &GPRS_SendBuffer[GP_Counter];
                              sprintf(Ptr,"%02d,",GNSSData.Used_Satellite);
                            }
                         else 
                         {
                           strcat(GPRS_SendBuffer,"GNSS Not Fix");
                           strcat(GPRS_SendBuffer,"\nLast_Loc & Date:");
                           memset(Temp_Buffer,0,30);
                           sprintf(Temp_Buffer,"%s,%s,%s",Last_Lat,Last_Lon,Date);
                           strcat(GPRS_SendBuffer,Temp_Buffer);
                         }
                         memset(Temp_Buffer,0,30);
                         sprintf(Temp_Buffer,"RTC %02d:%02d:%02d",RTC_Time.RTC_Hours,RTC_Time.RTC_Minutes,RTC_Time.RTC_Seconds);
                         strcat(GPRS_SendBuffer,Temp_Buffer);
                         
                         break;
 
     case GPRSDATA       :
                         sprintf((char*)GPRS_SendBuffer,"#");                     // START OF STRING #
                         strcat((char*)GPRS_SendBuffer,(char*)GPRSData.IMEI_No); // ADD IMEI NUMBER 
                         strcat((char*)GPRS_SendBuffer,",");
                         if(Flag_GPRSFix == SET)
                           {   
                             //strcat((char*)GPRS_SendBuffer,GPRSData.Cell_Lat);   // ADD LAT CO-OR. FROM GPRS STRING
                            // strcat((char*)GPRS_SendBuffer,GPRSData.Cell_Long);  // ADD LONG CO-OR. FROM GPRS STRING
                              if(GNSSData.LAT[0] != 0)
                                { 
                                  strcat((char*)TCP_ServerData,GNSSData.LAT);                               // ADD LAT  IN SERVER SENDING DATA        
                                  strcat((char*)TCP_ServerData,GNSSData.LON);
                                }
                             else
                                {
                                  
                                  strcat((char*)TCP_ServerData,"00.000000,N,");
                                  strcat((char*)TCP_ServerData,"000.000000,E,");    
                                }
                             memset(Temp_Buffer,0,30);
                             sprintf(Temp_Buffer,"%s,%s,%s,%hu",GPRSData.Cell_ID,GPRSData.LAC,GPRSData.Operator,GPRSData.Signal_Strength);
                             strcat((char*)GPRS_SendBuffer,Temp_Buffer);
                           }   
                         else {strcat(GPRS_SendBuffer,"GPRS NOT FIXED YET");}
                                      
                         break;                        
                       
     case LOCATION      :Get_EMGY_SMS(); 
                         strcpy(GPRS_SendBuffer,EM_BUFFER);
                         break;  
                          
     case CONFIG        : memset(GPRS_SendBuffer,0,256);
                          memset(Temp_Buffer,0,10);
                         switch(Protocol)
                         {
                           case BSNL_PC  : sprintf(Temp_Buffer,"BSNL"); break;
                           case UK : sprintf(Temp_Buffer,"UK");break;
                           case UK_PC    : sprintf(Temp_Buffer,"UK");   break;
                           case HP_PC    : sprintf(Temp_Buffer,"HP");   break;
                           case NIC_PC   : sprintf(Temp_Buffer,"NIC");  break;
                           case BSNL_MH : sprintf(Temp_Buffer,"BSNL_MH"); break;
                           default : break;
                         }
                         sprintf(GPRS_SendBuffer,"PROT:TCP %s\nAPN:%s\nP:%d,S:%d,T:%d\nPRI:%s:%hu\nSEC:%s:%hu\nTRI:%s:%hu\nFOTA:%d.%d.%d.%d:%d\nOK",Temp_Buffer,GPRSData.SET_APN,Flag_MAINServer,Flag_EMRServer,Flag_TERServer,&SRVR_IP[MAIN][0],SRVR_Port[MAIN],&SRVR_IP[EMR][0],SRVR_Port[EMR],&SRVR_IP[TER][0],SRVR_Port[TER],DFU_ftp.IP[0],DFU_ftp.IP[1],DFU_ftp.IP[2],DFU_ftp.IP[3],DFU_ftp.Port);                         
                                               
                         break;
     case CONF          : 
                          // ALL SERVER DETAIL
                          memset(GPRS_SendBuffer,0,strlen(GPRS_SendBuffer));memset(GPRS_MsgBuffer,0,strlen(GPRS_MsgBuffer));
                          sprintf(GPRS_MsgBuffer,"P:%s:%d\nS:%s:%d\nT:%s:%d\nPWD:%s",&SRVR_IP[MAIN][0],SRVR_Port[MAIN],&SRVR_IP[EMR][0],SRVR_Port[EMR],&SRVR_IP[TER][0],SRVR_Port[TER],PWD_IN);
                          
                          strcat(GPRS_SendBuffer,GPRS_MsgBuffer);
                          memset(GPRS_MsgBuffer,0,strlen(GPRS_MsgBuffer));
                          sprintf(GPRS_MsgBuffer,"\nFTP:%d.%d.%d.%d:%d\nEIP:P:%d,S:%d,T:%d\nUA:%s,CA:%s,SE:%d,P:",DFU_ftp.IP[0],DFU_ftp.IP[1],DFU_ftp.IP[2],DFU_ftp.IP[3],DFU_ftp.Port,Flag_MAINServer,Flag_EMRServer,Flag_TERServer,&GPRSData.APN_Name[0],&GPRSData.SET_APN[0],Flag_SWAP_ENB);
                          switch(Protocol)
                          {
                              case BSNL_PC  : strcat(GPRS_MsgBuffer,"BSNL"); break;
                              case UK : strcat(GPRS_MsgBuffer,"UK");break;
                              case UK_PC    : strcat(GPRS_MsgBuffer,"UK");   break;
                              case HP_PC    : strcat(GPRS_MsgBuffer,"HP");   break;
                              case NIC_PC   : strcat(GPRS_MsgBuffer,"NIC");  break;
                              case BSNL_MH  : strcat(GPRS_MsgBuffer,"BSNL_MH"); break;
                              default : break;
                          }

                         
                          strcat(GPRS_SendBuffer,GPRS_MsgBuffer);
                          // Remaining Major Size String Like Numbers & 
                          // all hitting intervals
                          // Other Timer/count values 
                          memset(GPRS_MsgBuffer,0,strlen(GPRS_MsgBuffer));
                          sprintf(GPRS_MsgBuffer,"\nM0:%s\nM1:%s\nM2:%s\nM3:%s\nM4:%s\nVRN:%s\nA:%d,O:%d,E:%d,H:%d,S:%d,C:%d\nID:%d,SL:%d,OSDT:%d,TT:%d,EBP:%d,EWC:%d,ED:%d,ESM:%d",&Vehicle.Master_No[0][0],&Vehicle.Master_No[1][0],&Vehicle.Master_No[2][0],&Vehicle.Master_No[3][0],&Vehicle.Master_No[4][0],Vehicle.VRN,Active_Time,StandBy_Time,ES_Time,HLTH_FRQ,StopMode_Time,TER_HitTime,IDL_Time,Speed_Limit,OVS_DeadTime,Trans_Time,EMG_BP_FREQ,EMG_WC_Timeout,ED_Time,Flag_STOPMSG);
                         strcat(GPRS_SendBuffer,GPRS_MsgBuffer);
                         
                          // mems & sleep time , IBL & other 
                          memset(GPRS_MsgBuffer,0,strlen(GPRS_MsgBuffer));
                          sprintf(GPRS_MsgBuffer,"\nMEMS:%d,WK:%3.1f,TA:%d,OX:%d,OY:%d\nHA:%3.1f,HB:%3.1f,RT:%d\nLB:%d,EBL:%d,T2S:%d,SAT:%d,DSF:%u,DSC:%d",Flag_MEMS_ENB,Accel_WK_Thrs,TA,OFFSET_X,OFFSET_Y,HA,HB,RT,IBL,EBL,Time2Sleep,SleepAgainTime,DeepSleepFreq,Flag_DSF_ENB);
                          strcat(GPRS_SendBuffer,GPRS_MsgBuffer);
                          
                          break;
                        
     case SYN_ERR    :  memset(GPRS_SendBuffer,0,10);
                        sprintf(GPRS_SendBuffer,"ERROR");                         
                        break;
                        
     case GETSTS     :  memset(GPRS_SendBuffer,0,250);
                        if((GNSSData.LAT[0] != 0) && (Flag_GNSSFix == SET)){sprintf(GPRS_SendBuffer,"%s\n%s\nGPS:1,%s,%s,%s%d.%d\nIRNSS:%d,%s,%s\nGSM:%d,%d,%d\nTIME:1,%s%s\nL:%d,U:0,W:%d,DS:%d\nOK",GPRSData.IMEI_No,GPRSData.ICCID,Last_Lat,Last_Lon,GNSSData.SPEED,KM,MTR/100,Flag_IRNSSFix,Last_Lat,Last_Lon,Flag_GPRSFix,GPRSData.Signal_Strength,Flag_APNSet,GNSSData.TIME,GNSSData.DATE,FOTA_IMAGE,Wake_Mode,DS); }                        
                        else{ sprintf(GPRS_SendBuffer,"%s\n%s\nGPS:0,,,,%d.%d\nIRNSS:0,,\nGSM:%d,%d,%d\nTIME:0,,\nL:%d,U:0,W:%d,DS:%d\nOK",GPRSData.IMEI_No,GPRSData.ICCID,KM,MTR/100,Flag_GPRSFix,GPRSData.Signal_Strength,Flag_APNSet,FOTA_IMAGE,Wake_Mode,DS);}                         
                        break;
                        
    case GETVID      :  memset(GPRS_SendBuffer,0,100);
                        sprintf(GPRS_SendBuffer,"VEH:%s\nOK",Vehicle.VRN);  
                        break;
                        
    case MOBNUM1     :  memset(GPRS_SendBuffer,0,25);
                        sprintf(GPRS_SendBuffer,"MOB:%s\nOK",&Vehicle.Master_No[0][0]);  
                        break;
                        
    case MOBNUM2     :  memset(GPRS_SendBuffer,0,25);
                        sprintf(GPRS_SendBuffer,"MOB:%s\nOK",&Vehicle.Master_No[1][0]); 
                        break;

    case MOBNUM3     :  memset(GPRS_SendBuffer,0,25);
                        sprintf(GPRS_SendBuffer,"MOB:%s\nOK",&Vehicle.Master_No[2][0]); 
                        break;
                        
    case MOBNUM4     :  memset(GPRS_SendBuffer,0,25);
                        sprintf(GPRS_SendBuffer,"MOB:%s\nOK",&Vehicle.Master_No[3][0]); 
                        break;
                        
    case MOBNUM5     :  memset(GPRS_SendBuffer,0,25);
                        sprintf(GPRS_SendBuffer,"MOB:%s\nOK",&Vehicle.Master_No[4][0]);
                        break;
                        
     case IOSTATUS    : memset(GPRS_SendBuffer,0,250);
                        sprintf(GPRS_SendBuffer,"S:%d\nD1:",Flag_Emrgcy); 
                        if((Vehicle.DIN & 0x01) == 0x01)strcat(GPRS_SendBuffer,"1\nI:");
                        else strcat(GPRS_SendBuffer,"0\nI:");
                        if(Vehicle.Ignition[0] == 'I')strcat(GPRS_SendBuffer,"1\nD2:");
                        else strcat(GPRS_SendBuffer,"0\nD2:");
                        if((Vehicle.DIN & 0x02) == 0x02 )strcat(GPRS_SendBuffer,"1\nD3:");
                        else strcat(GPRS_SendBuffer,"0\nD3:");
                        if((Vehicle.DIN & 0x04) == 0x04 )strcat(GPRS_SendBuffer,"1\nTMP:");
                        else strcat(GPRS_SendBuffer,"0\nTMP:");
                        if(Flag_Tampered == SET)strcat(GPRS_SendBuffer,"O\nBV:");
                        else strcat(GPRS_SendBuffer,"C\nBV:");
                        
                        memset(Temp_Buffer,0,10);
                        ftoa(Vehicle.INT_VOLT,Temp_Buffer,2,2);strcat(Temp_Buffer,"\nA1:");strcat(GPRS_SendBuffer,Temp_Buffer);
                        
                        memset(Temp_Buffer,0,10);
                        ftoa(Vehicle.AIN1,Temp_Buffer,2,2);strcat(Temp_Buffer,"\nA2:");strcat(GPRS_SendBuffer,Temp_Buffer);
                        
                        memset(Temp_Buffer,0,10);
                        ftoa(Vehicle.AIN2,Temp_Buffer,2,2);strcat(Temp_Buffer,"\nMV:");strcat(GPRS_SendBuffer,Temp_Buffer);
                        
                        memset(Temp_Buffer,0,10);
                        ftoa(Vehicle.EXT_VOLT,Temp_Buffer,2,2);strcat(Temp_Buffer,"\nDT:");strcat(GPRS_SendBuffer,Temp_Buffer);
                        
                        memset(Temp_Buffer,0,5);
                        sprintf(Temp_Buffer,"%d",Flag_EMRGY_TMP);
                        strcat(GPRS_SendBuffer,Temp_Buffer);
                        strcat(GPRS_SendBuffer,"\nDO1:");
                        if((Vehicle.DOUT & 0x01) == 0x01)strcat(GPRS_SendBuffer,"0\nDO2:");                            
                        else strcat(GPRS_SendBuffer,"1\nDO2:");
                        if((Vehicle.DOUT & 0x02) == 0x02)strcat(GPRS_SendBuffer,"0\nOK");                            
                        else strcat(GPRS_SendBuffer,"1\nOK");
                        break;
                        
     case HW_VER     :  memset(GPRS_SendBuffer,0,30);  
                        sprintf(GPRS_SendBuffer,"HW\nRev:%s\nDate:%s\nSW\nV-%s\nDate:%s\nOK",HW_Ver,HW_DATE_TIME,SW_Ver,SW_Date); 
                        break;
                        
     case SMSPKT     :  memset(GPRS_SendBuffer,0,256); 
                        if(Flag_GNSSFix)
                         {
                           sprintf(GPRS_SendBuffer,"%s,%s%s1,%s%s,%s",GPRSData.IMEI_No,GNSSData.LAT,GNSSData.LON,GNSSData.SPEED,GPRSData.Cell_ID,GPRSData.LAC);
                         }
                         else 
                         {
                           sprintf(GPRS_SendBuffer,"%s,000.000000,0,000.000000,0,0,0,%s,%s",GPRSData.IMEI_No,GPRSData.Cell_ID,GPRSData.LAC); 
                         }
                         strcat(GPRS_SendBuffer,"!\nOK");
                        break; 
                        
     case GEOFENCE   :  memset(GPRS_SendBuffer,0,250);
                        sprintf(GPRS_SendBuffer,"R:%d\nI:%hu\nLAT:- %9.6f\nLON:- %9.6f\nOK",R_ID,FNC_ID,GF[R_ID].LAT[FNC_ID],GF[R_ID].LON[FNC_ID]);              
                        break;
                        
     case DEBUG       : memset(GPRS_SendBuffer,0,strlen(GPRS_SendBuffer));
                        memset(GPRS_MsgBuffer,0,strlen(GPRS_MsgBuffer));
                        if(Flag_GNSSFix == RESET){sprintf(GNSSData.HDOP,"N.A");GNSSData.Used_Satellite = 0;}
                        if((strstr(&GPRSData.Operator[0],"N.A")) || (GPRSData.Operator[0] == 0))
                        {
                               sprintf(GPRS_MsgBuffer,"%s\nF:%d,I:%d,US:%d,IVS:%d,GVS:%d,H:%s\nF:%d,S:%d,O:%s,SP:x\nUR:%d,P:%d,%02hu:%02hu:%02hu,B:%d,S:%d,%02hu:%02hu:%02hu,B:%d,T:%d,%02hu:%02hu:%02hu,B:%d\nMMRY:%d,MEMS:%d\nDIP ",GPRSData.IMEI_No,Flag_GNSSFix,Flag_IRNSSFix,GNSSData.Used_Satellite,IRNSS_Visible_Satellite,GPS_Visible_Satellite,GNSSData.HDOP,Flag_GPRSFix,GPRSData.Signal_Strength,GPRSData.Operator,Current_Hit_Time,Flag_TCPConnect[MAIN],Last_HitTime[MAIN][0],Last_HitTime[MAIN][1],Last_HitTime[MAIN][2],TCP_BackCnt[MAIN],Flag_TCPConnect[EMR],Last_HitTime[EMR][0],Last_HitTime[EMR][1],Last_HitTime[EMR][2],EMRGY_BKP_No,Flag_TCPConnect[TER],Last_HitTime[TER][0],Last_HitTime[TER][1],Last_HitTime[TER][2],TCP_BackCnt[TER],Flag_SPIOK,Flag_MEMSOK);
                        }
                        else sprintf(GPRS_MsgBuffer,"%s\nF:%d,I:%d,US:%d,IVS:%d,GVS:%d,H:%s\nF:%d,S:%d,O:%s,SP:%d\nUR:%d,P:%d,%02hu:%02hu:%02hu,B:%d,S:%d,%02hu:%02hu:%02hu,B:%d,T:%d,%02hu:%02hu:%02hu,B:%d\nMMRY:%d,MEMS:%d\nDIP ",GPRSData.IMEI_No,Flag_GNSSFix,Flag_IRNSSFix,GNSSData.Used_Satellite,IRNSS_Visible_Satellite,GPS_Visible_Satellite,GNSSData.HDOP,Flag_GPRSFix,GPRSData.Signal_Strength,GPRSData.Operator,Flag_SIM2,Current_Hit_Time,Flag_TCPConnect[MAIN],Last_HitTime[MAIN][0],Last_HitTime[MAIN][1],Last_HitTime[MAIN][2],TCP_BackCnt[MAIN],Flag_TCPConnect[EMR],Last_HitTime[EMR][0],Last_HitTime[EMR][1],Last_HitTime[EMR][2],EMRGY_BKP_No,Flag_TCPConnect[TER],Last_HitTime[TER][0],Last_HitTime[TER][1],Last_HitTime[TER][2],TCP_BackCnt[TER],Flag_SPIOK,Flag_MEMSOK);
                         
                        strcat(GPRS_SendBuffer,GPRS_MsgBuffer);
                        memset(GPRS_MsgBuffer,0,strlen(GPRS_MsgBuffer));
                        /*----- DIGITAL INPUT STATUS ----------------------------*/
                        if(Vehicle.Ignition[0] == 'I')strcat(GPRS_MsgBuffer,"I:1,");               // IGINITION ON
                        else strcat(GPRS_MsgBuffer,"I:0,");                                        // IGINITION OFF
                        if((Vehicle.DIN & 0x01) == 0x01)strcat(GPRS_MsgBuffer,"DI:1");             // DIGITAL INPUT 1-ON        
                        else strcat(GPRS_MsgBuffer,"DI:0");                                        // DIGITAL INPUT 1-OFF
                        if((Vehicle.DIN & 0x02) == 0x02)strcat(GPRS_MsgBuffer,"1");                // DIGITAL INPUT 2-ON
                        else strcat(GPRS_MsgBuffer,"0");                                           // DIGITAL INPUT 2-OFF
                        if((Vehicle.DIN & 0x04) == 0x04)strcat(GPRS_MsgBuffer,"1");                // DIGITAL INPUT 2-ON
                        else strcat(GPRS_MsgBuffer,"0");                                           // DIGITAL INPUT 2-OFF
                        if((Vehicle.DIN & 0x08) == 0x08)strcat(GPRS_MsgBuffer,"1,");                 // DIGITAL INPUT 2-ON
                        else strcat(GPRS_MsgBuffer,"0,");                                          // DIGITAL INPUT 2-OFF
                        
                        /*----- DIGITAL OUTPUT STATUS ---------------------------*/
                        if((Vehicle.DOUT & 0x01) == 0x01)strcat(GPRS_MsgBuffer,"DO:1");                    // DIGITAL OUTPUT 1-ON        
                        else strcat(GPRS_MsgBuffer,"DO:0");                                           // DIGITAL OUTPUT 1-OFF
                        if((Vehicle.DOUT & 0x02) == 0x02)strcat(GPRS_MsgBuffer,"1\n");                    // DIGITAL OUTPUT 2-ON
                        else strcat(GPRS_MsgBuffer,"0\n");                                            // DIGITAL OUTPUT 2-OFF
                           
                        /*----- POWER STATUS ------------------------------------*/ 
                        if(Vehicle.Battery[0] == 'C')strcat(GPRS_MsgBuffer,"PWR-E,");               // EXTERNAL POWER CONNECTED
                        else strcat(GPRS_MsgBuffer,"PWR-I,");                                       // INTERNAL POWER CONNECTED
                         
                        /*----- INTERNAL BATTERY STATUS -------------------------*/
                        strcat(GPRS_MsgBuffer,"IBV:");
                        memset(Temp_Buffer,0,30);
                        ftoa(Vehicle.INT_VOLT,Temp_Buffer,1,2);strcat(Temp_Buffer,"V,");
                        strcat(GPRS_MsgBuffer,Temp_Buffer);
                          
                        /*----- EXTERNAL BATTERY STATUS -------------------------*/
                        strcat(GPRS_MsgBuffer,"EBV:");
                        memset(Temp_Buffer,0,30);
                        ftoa(Vehicle.EXT_VOLT,Temp_Buffer,2,1);strcat(Temp_Buffer,"V,");
                        strcat(GPRS_MsgBuffer,Temp_Buffer);
                         
                        /*----- ANALOG INPUT STATUS & SOFTWARE VERSION ----------*/
                        strcat(GPRS_MsgBuffer,"AIN:");
                        memset(Temp_Buffer,0,30);
                        ftoa(Vehicle.AIN1,Temp_Buffer,2,1);strcat(Temp_Buffer,"V,");
                        strcat(GPRS_MsgBuffer,Temp_Buffer);
                         
                        memset(Temp_Buffer,0,30);
                        ftoa(Vehicle.AIN2,Temp_Buffer,2,1);strcat(Temp_Buffer,"V\n");
                        strcat(GPRS_MsgBuffer,Temp_Buffer);
                         
                        memset(Temp_Buffer,0,30);
                        sprintf(Temp_Buffer,"ODO:%d.%d,X:%d,Y:%d,E:%d",KM,MTR/100,ACTUAL_RX,ACTUAL_PY,Flag_Emrgcy);
                         
                        strcat(GPRS_MsgBuffer,Temp_Buffer);  
                        strcat(GPRS_MsgBuffer,",SW-");  
                        strcat(GPRS_MsgBuffer,SW_Ver);  
                        strcat(GPRS_SendBuffer,GPRS_MsgBuffer);
                        break;
                                         
    case UNATHU       : sprintf(GPRS_SendBuffer,"Unathurized Access");               // UNAUTHORIZED ACCESS 
                        break;
                     
    case UPGRADE      : sprintf(GPRS_SendBuffer,"Firmware Upgrade Requested");       // FIRMWARE UPGRADATION REQUEST
                        break; 
                     
    case DFU          : sprintf(GPRS_SendBuffer,"Firmware Upgraded successfully");     
                        break;      
                        
    case OP1_STARTED  : sprintf(GPRS_SendBuffer,"OUTPUT 1 STARTED");break;         // DIGITAL OUTPUT 1 START
    case OP2_STARTED  : sprintf(GPRS_SendBuffer,"OUTPUT 2 STARTED");break;         // DIGITAL OUTPUT 2 START 
    case OP1_STOPPED  : sprintf(GPRS_SendBuffer,"OUTPUT 1 STOPPED");break;         // DIGITAL OUTPUT 1 STOP 
    case OP2_STOPPED  : sprintf(GPRS_SendBuffer,"OUTOUT 2 STOPPED");break;         // DIGITAL OUTPUT 2 STOP
    case ACKN         : sprintf(GPRS_SendBuffer,"OK");
                        break;         // REQUEST RECEIVED ACKNOWLEDGMENT
    
     case INFO        : sprintf(GPRS_SendBuffer,"IMEI-%s\nSIM- %s\nVID-%s, VRN-%s \nHDR-%c",GPRSData.IMEI_No,GPRSData.ICCID,VENDOR_ID, Vehicle.VRN,HEADER_ID); 
                        break;


     case EMG         :  if(Protocol == UK_PC)
                         {
                            Flag_EMG_UK_SMS = SET;
                            Get_EMRGY_PKT(); 
                            Flag_EMG_UK_SMS = RESET;
                            
                            GPRS_SendBuffer[250] = 0;
                            Ptr = &GPRS_SendBuffer[0];
                            E_CKSM  = 0;
                            while(*Ptr != '\0') 
                            {          
                               E_CKSM += *Ptr;
                               Ptr++;
                            }
                            memset(Temp_Buffer,0,10);
                            sprintf(Temp_Buffer,"%08llu",E_CKSM);
                            strcat(GPRS_SendBuffer,Temp_Buffer);
                          }
                          else Get_EMGY_SMS();
                          strcpy(GPRS_SendBuffer,EM_BUFFER);  
                          break;                         
                       
    case DFU_DETAIL    :  sprintf(GPRS_SendBuffer,"DFU DETAIL IP-%hu.%hu.%hu.%hu,PORT- %hu,UNM-%s,PWD-%s",DFU_ftp.IP[0],DFU_ftp.IP[1],DFU_ftp.IP[2],DFU_ftp.IP[3],DFU_ftp.Port,DFU_ftp.Username,DFU_ftp.Password);                         
                          break;
                          
    case DFU_DNF        : sprintf(GPRS_SendBuffer,"DFU details not found");       // FIRMWARE UPGRADATION REQUEST
                          break;  
                          
                          
     case HEALTH        : Get_HLTH_PKT(); 
                          strcpy(GPRS_SendBuffer,HP_BUFFER); 
                          strcat(GPRS_SendBuffer,"\nOK");      
                          break; 
     case PARAMS        : sprintf(GPRS_SendBuffer,"UI\nA:%hu,O:%hu,H:%hu,E:%hu,EBP:%hu,EWC:%hu,T2S:%hu,S:%hu,C:%hu,OSDT:%hu\nTD\nLB:%hu,HA:%0.2f,HB:%0.2f,RT:%d,SL:%hu,WK:%1.1f,ID:%hu\nOK",Active_Time,StandBy_Time,HLTH_FRQ,ES_Time,EMG_BP_FREQ,EMG_WC_Timeout,Time2Sleep,StopMode_Time,TER_HitTime,OVS_DeadTime,IBL,HA,HB,RT,Speed_Limit,Accel_WK_Thrs,IDL_Time);                         
                          break;    
                          
     case HLTH_ACTV     : memset(GPRS_SendBuffer,0,100);
//                          if(!Flag_H_A_SRVR)
//                          {
//                            Flag_ACTV = SET;
//                            Send_ACTV_HCHK_Resp();
//                          }
//                          strcat(GPRS_SendBuffer,"\nOK");
                          strcpy(GPRS_SendBuffer,RESP_BUFFER);
                          break; 
                          
     case GEO_FENCE    : sprintf(GPRS_SendBuffer,"%d\n",R_ID);
                         for(GP_Counter = 0; GP_Counter < 10; GP_Counter++)
                         {
                           if(GSM_STATUS == SET){strcat(GPRS_SendBuffer,"\n");Serial_PutString_GPRS(GPRS_SendBuffer);}
                           else Serial_PutString_232(GPRS_SendBuffer,3);
                          
                           memset(GPRS_SendBuffer,0,strlen(GPRS_SendBuffer));
                           sprintf(GPRS_SendBuffer,"%d,%10.6f,%10.6f\n",GP_Counter,GF[R_ID].LAT[GP_Counter],GF[R_ID].LON[GP_Counter]);
                         }
                         break;
                         
     case WARNING       : sprintf(GPRS_SendBuffer,"FOTA is restricted due to low Internal Battery voltage");break;                   
     case INVALID       : sprintf(GPRS_SendBuffer,"INVALID COMMAND");
                          break;
     case FLASH_ERR     : sprintf(GPRS_SendBuffer,"FLASH ERROR");break;
     case NA            : sprintf(GPRS_SendBuffer,"NOT APPLICABLE");break;
                         
     default: break;               
      };
  
     if(GSM_STATUS == SET)
     {
       Serial_PutString_GPRS(GPRS_SendBuffer);
       mSec_Delay(100);
       Serial_SendData_GPRS(13);Serial_SendData_GPRS(10);Serial_SendData_GPRS(26);// TERMINATE STRING OVER GPRS BY SENDING CR,LF & END OF QISEND COOMAND 
       mSec_Delay(1000);                                                          
       
              
     UpLoad_Time = 60;Ptr = NULL;Flag_Error = RESET; if(Protocol == HP_PC)Flag_ReadData = SET; else Flag_ReadData = RESET;                           // WAIT FOR SMS SENDING  
     while(Ptr == NULL && (UpLoad_Time > 0) && Flag_Error == RESET)             // WAIT TILL SMS SENT
     {
      if(Ptr = strstr((char*)GPRS_Buffer,"CMGS:"))
      {
        switch(SMS_ID)
        {
          case 1 : Flag_SMS_EMRN = RESET; break;
          case 2 : Flag_SMS_EMRF = RESET; break;
          case 3 : Flag_SMS_OVS = RESET; break;
          case 4 : Flag_SMS_TL = RESET; break;
          case 5 : Flag_SMS_GE = RESET; break; 
          case 6 : Flag_SMS_GX = RESET; break;
          
          default :break;
        }
        UpLoad_Time = 0;
        break;
      }
      else if(Ptr = strstr((char*)GPRS_Buffer,"CMS"))
      {
        UpLoad_Time=0; 
        break;
      }
      if(Flag_Second == SET)
        {
          Flag_Second = RESET;UpLoad_Time--;IWDG_ReloadCounter();
          if(GNSS_Time <= 1 ){GNSS_Time = GNSS_INTERVAL;if(Flag_GNSSFix){Get_Location();}};
        
           if(Flag_SerialConfig == SET)
           {
             Check_Config();
             Flag_SerialConfig = RESET;
           }
        };
     }
     Flag_ReadData = RESET;
     
  
   mSec_Delay(100); 
   Modem_PutString("AT+QMGDA=*DEL ALL*");WAIT_MODEM_RESP(5);                    // DELETE SMS IF RECIEVED BY +CMTI  
   mSec_Delay(100);
   Modem_PutString("AT+CMGD=1,4");WAIT_MODEM_RESP(5);
     }
     
     
   
   
SKIP:
     if(Flag_GPRSUpdate == RESET)GPRS_Count = 0;     
}
/*******************************************************************************
* Function Name : Get_CellLocation
* Description   : Reads Location info from LOC String
* Input         : None
* Output        : None
* Return        : None
*******************************************************************************/
void Get_CellLocation(void)
{
 char *Ptr;
 uint16_t GP_Counter;
 

 
 Ptr = NULL;
 //LatPtr = NULL;
 GP_Counter = 0;
 
 
 if(Flag_ValidNetwork == SET && Flag_APNSet == RESET)Set_APN();                 // IF APN NOT SET GOTO SET APN FUNCTION
 if(Flag_ValidNetwork && Flag_APNSet)                                           // IF VALID NETWORK & APN SET
 {

 /*****************************************************************************/
//  Flag_GPRSFix = SET;
//   
//        if(strlen(GPRS_Buffer) < 500)
//         {
//         memset(GPRS_Buffer,0,strlen(GPRS_Buffer));
//         }
//         else 
//         {
//            memset(GPRS_Buffer,0,490);
//         }
//        GPRS_Count = 0;
//    Modem_PutString("AT+CCLK?"); WAIT_MODEM_RESP(5);
//   //Modem_PutString("AT+QGSMLOC=2"); WAIT_MODEM_RESP(50);
//   if(Flag_ModemOK == SET)
//   { 
//    if(Ptr = strstr((char*)GPRS_Buffer,"CLK:")) 
//      {
//     Ptr+=6;                                                                 // SET POINTER TO IDENTITY SUCCESS 
//     
//     if((*Ptr > 47) && (*Ptr < 58))
//     {
//     /*----- EXTRACT CELL DATE -----------------------------------------------*/
//      GPRSData.Cell_Date[6] = *Ptr;Ptr++;                                 /********************************/
//      GPRSData.Cell_Date[7] = *Ptr;Ptr += 2;                                 /*      GPRS CELL DATE FORMATE  */
//      GPRSData.Cell_Date[2] = *Ptr;Ptr++;                                 /*      YYYY/MM/DD              */
//      GPRSData.Cell_Date[3] = *Ptr;Ptr += 2;                                // HERE POINTER +1 JUMP FOR '/' CHARACTER  
//      GPRSData.Cell_Date[0] = *Ptr;Ptr++;                                 
//      GPRSData.Cell_Date[1] = *Ptr;Ptr+=2;                                // HERE POINTER +1 JUMP FOR '/' CHARACTER 
//      GPRSData.Cell_Date[4] = '2';                                 
//      GPRSData.Cell_Date[5] = '0';  
//      GPRSData.Cell_Date[8] = ',';
//      GPRSData.Cell_Date[9] = 0;
//     
//      memcpy(GNSSData.DATE,GPRSData.Cell_Date,10);       // SAVE DATE IN GPS DATA 
//     
//      /*----- TIME------------------------------------------------------------*/
//      GPRSData.Cell_Time[0] = *Ptr;Ptr++;
//      GPRSData.Cell_Time[1] = *Ptr;Ptr+=2;                                // POINTER +1 JUMP FOR SKIP SEPARATOR
//      GPRSData.Cell_Time[2] = *Ptr;Ptr++;
//      GPRSData.Cell_Time[3] = *Ptr;Ptr+=2;                                // POINTER +1 JUMP FOR SKIP SEPARATOR                              
//      GPRSData.Cell_Time[4] = *Ptr;Ptr++;
//      GPRSData.Cell_Time[5] = *Ptr;Ptr+=2;                                
//      GPRSData.Cell_Time[6] = 0;
//      GPRSData.Cell_Time[7] = 0;
//      memset(Date,0,10);
//      memcpy(Date,GPRSData.Cell_Date,10);
//      Flag_GPRSTimeFix = SET;                                                   // CALL GET TIME FUNTION TO UPDATE VALID TIME FROM EITHER GPS, GNSS OR GPRS  
//     }
//    };                                                                          
//
//        if(strlen(GPRS_Buffer) < 500)
//         {
//           memset(GPRS_Buffer,0,strlen(GPRS_Buffer));
//         }
//         else 
//         {
//            memset(GPRS_Buffer,0,490);
//         }
//        GPRS_Count = 0;
//    
//   };                                                                           // END OF MODEM OK
 

      GPRS_Buffer[15] = 0;
      GPRS_Buffer[16] = 0;
      GPRS_Buffer[498] = 0;
      GPRS_Buffer[499] = 0;
      GPRS_Count = 0;
    
      EM_Tout = 6;

     Modem_PutString("AT+QENG?");WAIT_MODEM_RESP(3);

     if(Flag_ModemOK == SET)
     {
       if(Ptr = strstr((char*)GPRS_Buffer,"ENG: 0,"))
       {
       Ptr +=7;
       GPRSData.MCC = atoi(Ptr);
       
       if(Ptr = strstr(Ptr,","))Ptr +=1;
       GPRSData.MNC = atoi(Ptr);
       
       if(Ptr = strstr(Ptr,","))Ptr +=1;
       GP_Counter = 0;
       while(*Ptr != ',')
         {
           if(GP_Counter > 3)break;
           if(((*Ptr >= '0') && (*Ptr <= '9')) || ((*Ptr >= 'A') && (*Ptr <= 'Z')) || ((*Ptr >= 'a') && (*Ptr <= 'z')))
           {
            if(islower(*Ptr))*Ptr = toupper(*Ptr);
            GPRSData.LAC[GP_Counter] = *Ptr;
           }
           else sprintf(GPRSData.LAC,"0");       
           Ptr++;GP_Counter++;
         }    
       }
      }
   }                                            
}
/*******************************************************************************
* Function Name : Get_Backup
* Description   : Get Backup of TCP server data @ defined time interval on FLASH 
* Input         : SERVER 
* Output        : None
* Return        : None
*******************************************************************************/
static void Get_Backup(uint8_t SRVR)
{
  char loc_buffer[50];
  char *Ptr;
  Ptr = NULL;
  uint32_t FlashAddress;
  
  FlashAddress = 0;

  memset(loc_buffer,0,50);
  Ptr = &TCP_BACKUP[0];
  if(Verify_UploadData(Ptr))
  {
  /*----- AS PER PROTOCOL L- LIVE H-HISTORY ----------------------------------*/
    
    if(Ptr = strstr((char*)TCP_BACKUP,",CC,12,"));                                // SKIP CONFIGURATION PACKET
    else if((Ptr = strstr((char*)TCP_BACKUP,",L,")) || (Ptr = strstr((char*)TCP_BACKUP,",h,")))
    {
      *(Ptr+1) = 'H';                                                           // REPLACE LIVE 'L' TO'H' INDICATION FOR HISTORY TO WRITE ON FLASH ONLY ONCE 
     
      if(((Protocol == NIC_PC || Protocol == UK_PC) && SRVR == MAIN) || Protocol == BSNL_MH)
      {
        if(Ptr = strstr((char*)TCP_BACKUP,",NR,1,"))
        {
          Ptr += 4;
          *Ptr = '2';
        }  
      }
      else 
      {
        if(Ptr = strstr((char*)TCP_BACKUP,",NR,01"))
        {
          Ptr += 5;
          *Ptr = '2';
        }  
      }
      
      if(SRVR == MAIN){FlashAddress = SPIFLASH_BAKUP1 + (TCP_BackCnt[MAIN]* 0x100); } // SET FLASH ADDRESS FOR TAKING BACKUP INTO FLASH    
      else if(SRVR == TER) {FlashAddress = SPIFLASH_BAKUP2 + (TCP_BackCnt[TER]* 0x100);}
                    
      TCP_BackCnt[SRVR]++;                                                          // INCREMENT TCP PACKETS NUMBER 
      if(TCP_BackCnt[MAIN] > 40000)    TCP_BackCnt[MAIN] = 40001;
      else if(TCP_BackCnt[TER] > 20000)TCP_BackCnt[TER]  = 20001;                   // LIMIT TO MAX 15000 PACKETS 
      
      if(Flag_SPIOK == SET)                                                     // CHECK SERIAL FLASH STATUS
        {
         if(FlashAddress % 4096 == 0)SPI_FLASH_SectorErase(FlashAddress);           // IF ADDRESS IS ENDING ADDRESS ERASE ALL PAGES
         SPI_FLASH_PageWrite((char*)TCP_BACKUP,FlashAddress,256);                   // WRITE BACK UP ON FLASH MEMORY
        
         /*----- WRITE TO FLASH AFTER EVERY 10 COUNTS ----------------------------*/
         if(TCP_BackCnt[SRVR] % 16 == 0)                                             // A COMPLETE SECTOR 
          {
           FlashAddress = SPIFLASH_CONFIG;                                          // SET FLASH ADDRESS TO 0
           sprintf(loc_buffer,"Backup1-%hu,Backup2-%hu,EMRGY-%hu",TCP_BackCnt[MAIN],TCP_BackCnt[TER],EMRGY_BKP_No);  
            
           SPI_FLASH_SectorErase(FlashAddress);                                     // ERASE SECTION OF FLASH TO WRITE NEW DATA
           SPI_FLASH_PageWrite(loc_buffer,FlashAddress,strlen(loc_buffer));// WRITE GPRS SEND BUFFER DATA TO FLASH PAGES 
          };
       };
      RTC_WriteBackupRegister(RTC_BKP_DR0,(TCP_BackCnt[MAIN] << 16 | TCP_BackCnt[TER])); // TAKE BACK UP OF COUNTS/PACKETS
     
    }
  }
}
/*******************************************************************************
* Function Name : Get_RAMBackup
* Description   : Get temporary backup in RAM before hitting server 
* Input         : SERVER 
* Output        : None
* Return        : None
*******************************************************************************/
void Get_RAMBackup(uint8_t SRVR)
{
  if(strlen(TCP_ServerData) < 160)return;                                       // Unwanted Packets suppressed
  char *Ptr;//,*DPtr;
  Ptr  = NULL;
  //DPtr = NULL;
  Ptr = &RAM_BACKUP[SRVR][RAM_BakCnt[SRVR]][0];                                 // TAKE ADDRESS OF LOCAL BACK UP REGISTER
  RAM_BakCnt[SRVR]++;                                                           // INCREMENT REGISTER 
  if(RAM_BakCnt[SRVR] > 14)
  {
    memcpy(Ptr,TCP_ServerData,256);
    Take_Backup(SRVR);
  }                                                                             // TAKE BACKUP OF ALL RAM DATA INTO EXTERNAL FLASH
  else memcpy(Ptr,TCP_ServerData,256);                                              // CONTINUE TAKING BACK UP TILL LAST AVAILABLE LOCAL BACK UP REGISTER 

}
/*******************************************************************************
* Function Name : Gen_PKT
* Description   : GENERATE TCP PACKET OF BOTH SERVERS  
* Input         : SERVER 
* Output        : None
* Return        : None
*******************************************************************************/
void Gen_PKT(void)
{
        
   Flag_PKTErr = RESET;
      
   if(Flag_MAINServer == RESET)Flag_MAIN_PKT = RESET;
   if(Flag_TERServer  == RESET)Flag_TER_PKT  = RESET;

   if((atoi(&Date[4]) > 1999))
   {
       if(Flag_DeepSleep == SET){Flag_MAIN_PKT = SET;Flag_TER_PKT = SET; AID = 1; }
       if((Flag_MAINServer == SET) && (Flag_MAIN_PKT == SET))
       {
         Flag_MAIN_PKT = RESET; 
         Set_TCPData(MAIN);                                                     // SET TCP SERVER DATA TO SERVER VIA GPRS 
         if(Flag_PKTErr == RESET)Get_RAMBackup(MAIN);        
       }                                                                        // GENERATE A PACKET OF PRIMARY SERVER 
       if(Flag_TERServer  == SET && Flag_PKTErr == RESET && (Flag_TER_PKT  == SET || Flag_HealthCheck == SET))
       {
         Flag_TER_PKT = RESET; 
         
         if(Flag_HealthCheck){Flag_HealthCheck = RESET;AID=0;};
         
         switch(AID)
         {
           case 0  : Flag_HealthCheck  = SET; break;
           case 3  : Flag_Remove       = SET; break;
           case 4  : Flag_BattLo_Alert = SET; break;
           case 5  : Flag_IBVChg       = SET; break;
           case 6  : Flag_Power_RNC    = SET; break;
           case 7  : Flag_IgnOn        = SET; break;
           case 8  : Flag_IgnOff       = SET; break;
           case 9  : Flag_BoxTemper    = SET; break;
           case 10 : Flag_EA           = SET; break; 
           case 11 : Flag_EA_OFF       = SET; break;
           case 12 : Flag_OTACFG       = SET; break;
           case 13 : Flag_HB           = SET; break;
           case 14 : Flag_HA           = SET; break;
           case 15 : Flag_RT           = SET; break;
           case 16 : Flag_EWT          = SET; break;
           case 17 : Flag_OVS          = SET; break;
           case 18 : Flag_GEOEntry     = SET; break;
           case 19 : Flag_GEOExit      = SET; break;
           case 20 : Flag_ID           = SET; break;
           case 22 : Flag_TILT_Alert   = SET; break;
           case 59 : Flag_BoxTemper_Closed = SET; break;
           case 66 : Flag_DTC          = SET; break;
           default : break;
         }
         Set_TCPData(TER);                                                             // SET TCP SERVER DATA TO SERVER VIA GPRS 
         if(Flag_PKTErr == RESET)Get_RAMBackup(TER); 
         
         if(Vehicle.Ignition[0] == 'I')TER_ServerHit_Time = TER_HitTime-1;                                 // RELOAD SERVER HIT TIME 
         else TER_ServerHit_Time = Current_Hit_Time-1;
       }                                                                        // CREATE A PACKET OF SECONDARUY SERVER 
       if(Flag_PKTErr == RESET)Flag_HitServ = SET;                                                        // READY TO HIT SERVERS
     
    }
    
    if(Flag_PKTErr == SET)
    {
      Flag_PKTErr = RESET;
      memset(TCP_ServerData,0,256);
    }
    
    AID = 1; 
    if(Flag_DIN1)Flag_DIN1 = RESET;
    if(Flag_DIN2)Flag_DIN2 = RESET;
    if(Flag_DIN3)Flag_DIN3 = RESET;
    if(Flag_DIN4)Flag_DIN4 = RESET;
    

}
/*******************************************************************************
* Function Name : Set_APN
* Description   : Set Access Point Name based on service provider
* Input         : None
* Output        : None
* Return        : None
*******************************************************************************/
void Set_APN(void)
{
  char *Ptr;
  uint16_t GP_Counter;
  
  Ptr = NULL;
  GP_Counter = 0;
  
  GPRS_Buffer[15] = 0;
  GPRS_Buffer[16] = 0;
  GPRS_Buffer[498] = 0;
  GPRS_Buffer[499] = 0;
  GPRS_Count = 0;
  
  Modem_PutString("AT+QIFGCNT=0");
  WAIT_MODEM_RESP(5);    

 
  if(Flag_ModemOK == SET)
  { 
    GPRS_Buffer[15] = 0;
    GPRS_Buffer[16] = 0;
    GPRS_Buffer[498] = 0;
    GPRS_Buffer[499] = 0;
    GPRS_Count = 0;
    
    Modem_PutString("AT+QSPN?");WAIT_MODEM_RESP(5);
  }

  if(Flag_ModemOK == SET)
    {
      if(Ptr = strstr((char*)GPRS_Buffer,"PN:")) 
      {
         Ptr += 4;
         if(*Ptr == 0x22)
         {
           Ptr += 1;
         for(GP_Counter = 0;GP_Counter < 10; GP_Counter ++,Ptr++)
            {
              if (*Ptr == 0x22){GPRSData.Operator[GP_Counter] = 0; break;}
              else 
                {
                 GPRSData.Operator[GP_Counter] = *Ptr;
                 if(islower(GPRSData.Operator[GP_Counter]))GPRSData.Operator[GP_Counter] = toupper(GPRSData.Operator[GP_Counter]);
               };
            };
         }
       };   
      
      if(strstr(GPRSData.Operator,"VODA") || strstr(GPRSData.Operator,"VODAFONE"))
      {
        memset(GPRSData.Operator,0,sizeof(GPRSData.Operator));
        strcpy(GPRSData.Operator,"VI");
      }
      else if(strstr(GPRSData.Operator,"BS") || strstr(GPRSData.Operator,"BSNL"))
      {
        memset(GPRSData.Operator,0,sizeof(GPRSData.Operator));
        strcpy(GPRSData.Operator,"BSNL");
      }
      
    };

#if defined(VODA_BSNL) 
    // SENSORISE (IDEA/BSNL)
   if(strstr(GPRSData.Operator,"VODAFONE"))Flag_SIM2 = SET; 
   else if(strstr(GPRSData.Operator,"IDEA"))Flag_SIM2 = SET;                        // HERE LET US CONSIDER SIM 1 -> AIRTEL NOW NEED TO SWAP IT 
   else if(strstr(GPRSData.Operator,"BSNL"))Flag_SIM2 = RESET;      
#elif defined(AIRTEL_BSNL)
    // SENSORISE (AIRTEL/BSNL)
   if(strstr(GPRSData.Operator,"AIRTEL"))Flag_SIM2 = SET;                        // HERE LET US CONSIDER SIM 1 -> AIRTEL NOW NEED TO SWAP IT 
   else if(strstr(GPRSData.Operator,"BSNL"))Flag_SIM2 = RESET;  
#elif defined(TAISYS_VB) 
   if(strstr (GPRSData.Operator,"VODAFONE"))Flag_SIM2 = RESET;                           
   else if(strstr (GPRSData.Operator,"BSNL"))Flag_SIM2 = SET;
#elif defined(TAISYS_AB)
   if(strstr (GPRSData.Operator,"AIRTEL"))Flag_SIM2 = RESET;                            
   else if(strstr (GPRSData.Operator,"BSNL"))Flag_SIM2 = SET; 
#endif   
   
 if(Flag_ModemOK == SET)
  {
      GPRS_Buffer[25] = 0;
      GPRS_Buffer[26] = 0;
      GPRS_Buffer[498] = 0;
      GPRS_Buffer[499] = 0;
      GPRS_Count = 0;
        
      Ptr = 0;
      Ptr = strstr((char*)GPRSData.SET_APN,"no-apn");
      if(Ptr == 0)
      {
        Serial_PutString_GPRS("AT+QICSGP=1,");
        Serial_SendData_GPRS(0x22);
        Serial_PutString_GPRS(GPRSData.SET_APN);
        Modem_PutString("*");
      }
    else if(strstr((char*)GPRSData.Operator,"AIRTEL"))Modem_PutString("AT+QICSGP=1,*airtelgprs.com*");
    else if((strstr((char*)GPRSData.Operator,"IDEA"))|| (strstr((char*)GPRSData.Operator,"!DEA"))|| (strstr((char*)GPRSData.Operator,"ESCOTEL")))
#if defined(IOTVT)
    Modem_PutString("AT+QICSGP=1,*isafe*");
#else 
    Modem_PutString("AT+QICSGP=1,*internet*");// //isafe
#endif
    else if((strstr((char*)GPRSData.Operator,"HUTCH"))||(strstr((char*)GPRSData.Operator,"ESSAR"))||(strstr((char*)GPRSData.Operator,"VODAFONE")))Modem_PutString("AT+QICSGP=1,*www*"); // was www
    else if((strstr((char*)GPRSData.Operator,"40510")) || (strstr((char*)GPRSData.Operator,"RELIANCE"))) Modem_PutString("AT+QICSGP=1,*rcomnet*");
    else if((strstr((char*)GPRSData.Operator,"40580")) || (strstr((char*)GPRSData.Operator,"AIRCEL")))Modem_PutString("AT+QICSGP=1,*aircelgprs.com*");
    else if((strstr((char*)GPRSData.Operator,"MAHANAGAR"))||(strstr((char*)GPRSData.Operator,"BSNL"))||(strstr((char*)GPRSData.Operator,"SANCHARNET")))
#if defined(IOTVT)
    Modem_PutString("AT+QICSGP=1,*surfnet*"); //bsnlnet //surfnet
#else 
    Modem_PutString("AT+QICSGP=1,*bsnlnet*"); // //surfnet 
#endif 
    else if(strstr((char*)GPRSData.Operator,"MTNL"))Modem_PutString("AT+QICSGP=1,*mtnl.net*");
    else if(strstr((char*)GPRSData.Operator,"SPRINT"))Modem_PutString("AT+QICSGP=1,*cinet.spcs*");
    else if(strstr((char*)GPRSData.Operator,"T-MOBILE"))Modem_PutString("AT+QICSGP=1,*fast.t-mobile.com*");
    else if(strstr((char*)GPRSData.Operator,"AT&T"))Modem_PutString("AT+QICSGP=1,*wap.cingular*");
    WAIT_MODEM_RESP(5);
    if(Flag_ModemOK == SET)
      {
        Flag_APNSet = SET;
       
        GPRS_Buffer[15] = 0;
        GPRS_Buffer[16] = 0;
        GPRS_Buffer[498] = 0;
        GPRS_Buffer[499] = 0;
        GPRS_Count = 0;
        
        Modem_PutString("AT+QIMUX?");WAIT_MODEM_RESP(5);
        if(Flag_ModemOK == SET)
        {
          if(Ptr = strstr((char*)GPRS_Buffer,"QIMUX:"))
          {
           Ptr +=  7;
           if(*Ptr == '0')
           {Modem_PutString("AT+QIMUX=1");WAIT_MODEM_RESP(5);} 
            
           }
         }
        
        
      }// end of setting QIMUX
 

    // Request APN Name
    Modem_PutString("AT+QIREGAPP?");WAIT_MODEM_RESP(5);
    if(Ptr = strstr((char*)GPRS_Buffer,"REGAPP:"))
     {
      Ptr += 9;
      memset(GPRSData.APN_Name,0,32);
      for(GP_Counter = 0;GP_Counter < 32; GP_Counter ++,Ptr++)
          {
            if (*Ptr == 0x22){GPRSData.APN_Name[GP_Counter] = 0; break;}
            else GPRSData.APN_Name[GP_Counter] = *Ptr;
          };
      };
  
   // Set DNS
    Modem_PutString("AT+QIDNSCFG=*8.8.8.8*,*8.8.4.4*");
    WAIT_MODEM_RESP(5);
  };
}
/*******************************************************************************
* Function Name : Wait Modem Response
* Description   : Waits for the Modem Response
* Input         : None
* Output        : None
* Return        : None
*******************************************************************************/
void WAIT_MODEM_RESP(uint8_t Wait_Time)                           
{
  char *Ptr;
  Ptr = 0;
  
 Flag_Error = RESET; Flag_ModemOK = RESET;         // RESET ALL MODEM RELATED FLAGS
  while(Flag_ModemOK == RESET && Wait_Time > 0 && Flag_Error == RESET)
   {
     if(Flag_Second == SET)
       {
         Flag_Second = RESET; Wait_Time--;IWDG_ReloadCounter();               // DECREMENT UPLOAD TIME 
         if(GNSS_Time <= 1 ){GNSS_Time = GNSS_INTERVAL;if(Flag_GNSSFix){Get_Location();}};
         if(Flag_SerialConfig == SET && Flag_SETProto == RESET)
         {
           Check_Config();
           Flag_SerialConfig = RESET;
         }
       };
     if(Flag_KeyScan == SET){Flag_KeyScan = RESET;Key_InputScan(); }             // KEY SCAN EVERY 200 MILI SECONDS
     
      // Send OK or OK 
     if(Ptr = strstr((char*)GPRS_Buffer,"OK")){Flag_ModemOK = SET;GPRS_Count = 0;Modem_NoResp = 0;}
     // Send Fail or Fail
     else if(Ptr = strstr((char*)GPRS_Buffer,"FAIL")){Flag_Error = SET; Flag_ModemOK = RESET;GPRS_Count = 0;};
  
     if(Ptr != NULL){*Ptr = ' '; Ptr++;*Ptr = ' '; Ptr = NULL;}; // INSERT 2 BLANKS 
        

   };
  if(Wait_Time == 0){Modem_NoResp++;Flag_Error = SET;};                       // UPLOAD ERROR 
        
  mSec_Delay(50);
}
/*******************************************************************************
* Function Name : Wait Modem Connect
* Description   : Waits for the Modem connect Response
* Input         : None
* Output        : None
* Return        : None
*******************************************************************************/
static void WAIT_MODEM_CONNECT(uint8_t SRVR)
{
  char *Ptr;
  Ptr = 0;
  uint8_t UpLoad_Time = 75;
  
  
  Ptr = NULL;
  Flag_ModemOK = RESET;  
  Flag_ReadData = SET;       // SET UPLOAD TIME 
  Flag_Error = RESET;
  while(UpLoad_Time > 0 )
  {
      if(Flag_Second == SET)
       {
         Flag_Second = RESET;UpLoad_Time--;IWDG_ReloadCounter();
         if(GNSS_Time <= 1 ){GNSS_Time = GNSS_INTERVAL;if(Flag_GNSSFix){Get_Location();}};
         if(Flag_SerialConfig == SET)
         {
           Check_Config();
           Flag_SerialConfig = RESET;
         }
       };
      
      if(Flag_KeyScan == SET){Flag_KeyScan = RESET;Key_InputScan();}           // KEY SCAN EVERY 200 MILI SECONDS
     
      if(strstr((char*)GPRS_Buffer,"ERROR"))
      {
        Flag_Error = SET; UpLoad_Time = 0;
        Ptr = strstr((char*)GPRS_Buffer,"ERROR");*Ptr = ' ';
        break;
      } 
      
      if(Flag_PDPDeact){ Flag_PDPDeact = RESET; UpLoad_Time = 0; break;}
      if(strstr((char*)GPRS_Buffer,"CONNECT OK")){Flag_ModemOK = SET;Flag_Error = RESET; break;}
      else if(strstr((char*)GPRS_Buffer,"ALREADY CONNECT")){Flag_ModemOK = SET; Flag_Error = RESET; break;}
      else if(strstr((char*)GPRS_Buffer,"CLOSED"))
      {
        Ptr = strstr((char*)GPRS_Buffer,"CLOSED");*Ptr = ' ';Ptr++;*Ptr = ' '; 
        Ptr -= 3;
        if(*Ptr == '0'){Flag_TCPConnect[MAIN] = RESET; Modem_PutString("AT+QICLOSE=0");}
        else if(*Ptr == '1'){Flag_TCPConnect[TER]  = RESET; Modem_PutString("AT+QICLOSE=1");}
        else if(*Ptr == '2'){Flag_TCPConnect[EMR]  = RESET; Modem_PutString("AT+QICLOSE=2");}
        WAIT_MODEM_RESP(5);                                                   // WAIT FOR MODEM RESPONSE       
        if(*Ptr == (SRVR + 48)) break;
      }
      else if((strstr((char*)GPRS_Buffer,"CONNECT FAIL")))
        {
            Ptr = strstr((char*)GPRS_Buffer,"CONNECT FAIL");
            Ptr -= 3;
            if(*Ptr == '0'){Flag_TCPConnect[MAIN] = RESET; Modem_PutString("AT+QICLOSE=0");}
            else if(*Ptr == '1'){Flag_TCPConnect[TER]  = RESET; Modem_PutString("AT+QICLOSE=1");}
            else if(*Ptr == '2'){Flag_TCPConnect[EMR]  = RESET; Modem_PutString("AT+QICLOSE=2");}
            WAIT_MODEM_RESP(5);                                                   // WAIT FOR MODEM RESPONSE       
            Flag_APNSet = RESET;
            Flag_Error = SET;
            Flag_ModemOK = RESET;
            *Ptr = ' '; Ptr++;*Ptr = ' ';
          break;
        }      
  };
  if(UpLoad_Time == 0)
  {
    if(SRVR == MAIN){Flag_TCPConnect[MAIN] = RESET; Modem_PutString("AT+QICLOSE=0");}                           // CLOSE TCP CONNECTION IF TIMED OUT
    else if(SRVR == TER){Flag_TCPConnect[TER] = RESET; Modem_PutString("AT+QICLOSE=1");} 
    else if(SRVR == EMR){Flag_TCPConnect[EMR] = RESET; Modem_PutString("AT+QICLOSE=2");}  
    else if(SRVR == HLP){Flag_TCPConnect[EMR] = RESET; Modem_PutString("AT+QICLOSE=3");}  
    WAIT_MODEM_RESP(5); 
    Flag_Error = SET;Flag_ModemOK = RESET;
    Modem_NoResp++;
  };
  
  
  Flag_ReadData = RESET;
}

/*******************************************************************************
* Function Name : Check_Signal_Nw
* Description   : Check Signal Strength & Network Parameters
* Input         : Parameter name & place
* Output        : Parameter new value
* Return        : Paremeter
*******************************************************************************/
void Check_Signal_Nw_GPRS(void)
{
  char *Ptr,*DPtr;     
  Ptr = 0; DPtr = 0;
  
  Flag_ValidNetwork = RESET;                                                    // TO AUTHENTICATE CORRECT EXECUTION
  GPRS_Buffer[15] = 0;
  GPRS_Buffer[16] = 0;
  GPRS_Buffer[498] = 0;
  GPRS_Buffer[499] = 0;
  GPRS_Count = 0;
  
  Modem_PutString("AT+CSQ");WAIT_MODEM_RESP(5);                                 // CHECK SIGNAL STRENGTH 
  Flag_CSQErr = SET;
  
  /*----- GET SIGNAL STRENGTH & REQUEST NETWORK INFORMATION ------------------*/
  if(Flag_ModemOK == SET)
    {
      Flag_ModemOK = RESET;
      if(Ptr = strstr((char*)GPRS_Buffer,"Q:"))
       {
         Ptr += 3;GPRSData.Signal_Strength = atoi(Ptr);                         // EXTRACT SIGNAL STRENGTH
         if(GPRSData.Signal_Strength >= 35 )GPRSData.Signal_Strength = 0;       // SET SIGNAL STRENGTH TO 0 IF INVALID/GARBAGE
         if(GPRSData.Signal_Strength >= VALID_SIGNAL )                          // CHECK AUTHENTICATION OF SIGNAL STRENGTH
         {
           Flag_CSQErr = RESET;
           Flag_GetCGREG = SET;
           GPRS_Buffer[15] = 0;
           GPRS_Buffer[16] = 0;
           GPRS_Buffer[498] = 0;
           GPRS_Buffer[499] = 0;
           GPRS_Count = 0;
           Modem_PutString("AT+CGREG?");WAIT_MODEM_RESP(5);
         } 
       }
      else Flag_ModemOK = RESET;
      
      if(Ptr = strstr((char*)GPRS_Buffer,"Q:")){*Ptr = ' ';Ptr++;*Ptr = ' ';};// INSERT BLANK 
    }
  
  /*----- GET CELL ID & LOCATION & GPRS AVAILABILITY -------------------------*/
  if(Flag_ModemOK == SET)                                                                       
    {  
      if(Ptr = strstr((char*)GPRS_Buffer,"EG:"))
      {
         Ptr += 4; Flag_GetCGREG = RESET;
         if(*Ptr != '2')
         {
            GPRS_Buffer[15] = 0;
            GPRS_Buffer[16] = 0;
            GPRS_Buffer[498] = 0;
            GPRS_Buffer[499] = 0;
            GPRS_Count = 0;
            Modem_PutString("AT+CGREG=2");WAIT_MODEM_RESP(5);
            Ptr = strstr((char*)GPRS_Buffer,"REG:")+5;
         };
        
         Ptr += 2; 
         GPRSData.Network_Status = *Ptr;
         if(GPRSData.Network_Status == '1'){GPRSData.Home_Network = SET;GPRSData.Roaming_Network = RESET;}       // HOME NETWORK DETECTED  
         else if (GPRSData.Network_Status == '5'){GPRSData.Roaming_Network = SET;GPRSData.Home_Network = RESET;} // ROAMING NETWORK DETECTED
         else if (GPRSData.Network_Status == '3'){GPRSData.Roaming_Network = RESET;GPRSData.Home_Network = RESET; Flag_SWAP = SET;} // If registration Denied Switch Immedieately
         else 
         {
           Flag_ModemOK = RESET;
           Reg_Error++; SIM_Err++;
           if(Flag_Error){ Flag_Error = RESET; GPRS_ModemErr++;}
           
         };
         Ptr += 9;                                                           // CHECK STARTING QUOTES
         if(*Ptr == '"'  && *(Ptr + 5) == '"')
         {
          Ptr += 1;                                                          // GET START VALUE 
          if(GPRSData.Cell_ID[0] != *Ptr)
           {
            Flag_CellChange = SET;                                              // CELL TOWER CHENGED
            DPtr = &GPRSData.Cell_ID[0];
            if(GPRSData.Cell_ID[0] == 0)sprintf(DPtr,"N.A");               
            else memcpy(DPtr,Ptr,4);                                     // EXTRACT NEW CELL TOWER ID
           }
          
          if(GPRSData.Network_Status == '1' || GPRSData.Network_Status == '5')
           {
              GPRS_ModemErr = 0;
              Reg_Error = 0;
              SIM_Err = 0;
              GPRS_Buffer[15] = 0;
              GPRS_Buffer[16] = 0;
              GPRS_Buffer[498] = 0;
              GPRS_Buffer[499] = 0;
              GPRS_Count = 0;
              Modem_PutString("AT+CGATT?");WAIT_MODEM_RESP(5);
           
          /*----- CHECK NETWORK VALIDATION -------------------------------------------*/
          if((Ptr = strstr((char*)GPRS_Buffer,"TT:")) && (Flag_ModemOK == SET))
            {
               Ptr += 4;
               if(*Ptr == '1'){Flag_ValidNetwork = SET; Flag_PDPDeact = RESET; Reg_Error = 0; SIM_Err = 0;}
               else {Reg_Error++; SIM_Err++;}
            }
           }
          };
      }
      else{Flag_ModemOK = RESET;Reg_Error++; SIM_Err++;};
    }
  
    Flag_GetCGREG = RESET;                                                      // RESET FORCEFULLY 
  
    
    
    if(Reg_Error > 70 || GPRS_ModemErr > 5)
    {
      Modem_PutString("AT+QIDEACT");WAIT_MODEM_RESP(5);
      if(GPRSData.SIM_Present[0] == '1')MODULE_M66_RST();
      GPRS_ModemErr = 0; Reg_Error = 0;
      
    }; // RESET APPLICATION
  
  /*----- REDO APN SETTING IF NETWORK IS NOT VALID ---------------------------*/
  if(Flag_ValidNetwork == RESET)
  {
    Flag_APNSet = RESET;
     
//    if(Flag_TCPConnect[MAIN]){ Flag_TCPConnect[MAIN] = RESET; Modem_PutString("AT+QICLOSE=0");WAIT_MODEM_RESP(5);}                          
//    if(Flag_TCPConnect[TER]){ Flag_TCPConnect[TER] = RESET; Modem_PutString("AT+QICLOSE=1");WAIT_MODEM_RESP(5);}
//    if(Flag_TCPConnect[EMR]){ Flag_TCPConnect[EMR] = RESET; Modem_PutString("AT+QICLOSE=2");WAIT_MODEM_RESP(5);}
    
   }
}
/*******************************************************************************
* Function Name : Verify_UploadData
* Description   : Check the data to be uploaded
* Input         : Parameter name & place
* Output        : Parameter new value
* Return        : Paremeter
*******************************************************************************/
static FlagStatus Verify_UploadData(char *s)
{
  char *Ptr;
  unsigned char DataCounter;
  Ptr = NULL;
  
  Ptr = s+2;
  if(strlen(Ptr) < 160)return RESET;                   // wrong History upload Data jump
  if(strchr(Ptr,'$'))return RESET;
  else if(strchr(Ptr,'?'))return RESET;          // ?
  else if(strchr(Ptr,'"'))return RESET;          // "
  else if(strchr(Ptr,0xFF)){Ptr = strchr(Ptr,0xFF);*Ptr = 0;return SET;}         // Empty - FF
  else 
     {
      for(DataCounter = 0; ; DataCounter++)
        {
         if(*Ptr == 0)break;
         else if(*Ptr < 32 || *Ptr > 127)return RESET;
         if(DataCounter == 255)break;
         Ptr++;
        };
     };
  
  return SET;
 
}
/*******************************************************************************
* Function Name : Acknowledge Upload Data
* Description   : Acknowledge the data to be uploaded
* Input         : Parameter name & place
* Output        : Parameter new value
* Return        : Paremeter
*******************************************************************************/
void Ack_Upload(uint8_t SRVR)
{
  char *Ptr,
  loc_buffer[50];
  uint32_t FlashAddress;
  long
  DataSent,                                                                     // SENT DATA 
  DataRemain,                                                                   // REMAINING DATA TO BE ACKNOWLEDGED 
  DataAck;                                                                      // DATA ACKNOWLEDGED BY SERVER 
  
  DataSent   = 0;                                                               // SENT DATA 
  DataRemain = 0;                                                               // REMAINING DATA TO BE ACKNOWLEDGED 
  DataAck    = 0;                                                               // DATA ACKNOWLEDGED BY SERVER 
  
  Ptr = NULL;
  FlashAddress = 0;
  
  Flag_DataAck = RESET;  
  
  GPRS_Buffer[15] = 0;
  GPRS_Buffer[16] = 0;
  GPRS_Buffer[498] = 0;
  GPRS_Buffer[499] = 0;
  GPRS_Count = 0;
  
  if(SRVR == MAIN)Modem_PutString("AT+QISACK=0");
  else if(SRVR == TER) Modem_PutString("AT+QISACK=1");
  else if(SRVR == EMR) Modem_PutString("AT+QISACK=2");
  WAIT_MODEM_RESP(5);mSec_Delay(5);
   
  /*----- SEE ACKNOWLEDGE DATA -----------------------------------------------*/
  if(Flag_ModemOK)
    {
     if(Ptr = strstr((char*)GPRS_Buffer,"ACK: "))
       {
        Ptr += 5;
        DataSent = atol(Ptr);                                    // SENT DATA
        Ptr = strchr(Ptr,0x2c);
        Ptr += 1;
        DataAck = atol(Ptr);                                     // ACKNOWLEDGE DATA
        Ptr = strchr(Ptr,0x2c);
        Ptr += 1;    
        DataRemain = atol(Ptr);                                  // REMAINING DATA
        
         
        /*----- COMPARE ACKKNOWLED DATA WITH SENT DATA -----------------------*/
        if(DataSent != DataAck)
        {
          Flag_Error = SET;
          Cnt_UploadFail[SRVR]++;
          if((DataSent == (DataAck + DataRemain)) && Cnt_UploadFail[SRVR] > 10)// IF DATA STILL TO BE ACKNOWLEDGED SET ERROR TO TAKE BACKUP DATA
          {
              Cnt_UploadFail[SRVR] = 0; 
              Flag_TCPConnect[SRVR] = RESET; 
             
              if(SRVR == MAIN)Modem_PutString("AT+QICLOSE=0");                  // CLOSE TCP SERVER CONNECTION IF DATA IS NOT GETTING ACKNOWLEDGE 
              else if(SRVR == TER) Modem_PutString("AT+QICLOSE=1");
              else if(SRVR == EMR) Modem_PutString("AT+QICLOSE=2");
              WAIT_MODEM_RESP(5);

              Upload_CNT[SRVR] = 0;
              if(SRVR == EMR)
              {
               if(EMRGY_UPLD)
               {
                 EMRGY_BKP_No += EMRGY_UPLD;
                 EMRGY_UPLD = 0;
               }
              }
              
              }
         }
         else 
          {
            Flag_DataAck = SET;
            if((DataSent != 0 && DataAck != 0) && DataRemain == 0)
            {
              Server_AckTime[SRVR] = 0;
              Cnt_UploadFail[SRVR] = 0;
              Flag_SWAP = RESET;
              No_Hit_Time = 0;
              Hitting_Try = 0;
              if(SRVR == EMR)
              {
                SMS_FAllBack_Check = 0;
                EMRGY_UPLD  = 0;
              }
              else 
              {
                
                Flag_ACK[SRVR] = SET;
                if((Upload_CNT[SRVR] > 0) && (Upload_CNT[SRVR] < 15))
                {
                   memmove(&SHOOT_PKTS[SRVR][0][0],&SHOOT_PKTS[SRVR][Upload_CNT[SRVR]][0],(15-Upload_CNT[SRVR])*256);
                   SHOOT_CNT[SRVR] = SHOOT_CNT[SRVR] - Upload_CNT[SRVR];
                   if(SHOOT_CNT[SRVR] < 15)
                   {
                     memset(&SHOOT_PKTS[SRVR][SHOOT_CNT[SRVR]][0],0,(15-SHOOT_CNT[SRVR])*256);
                   }
                   else 
                   {
                     SHOOT_CNT[SRVR] = 0;
                     memset(&SHOOT_PKTS[SRVR][SHOOT_CNT[SRVR]][0],0,(15-SHOOT_CNT[SRVR])*256);
                   }
                }
              
                Upload_CNT[SRVR] = 0;
                if(TCP_BackCnt[SRVR] == 0 && BKP_Uploaded[SRVR] > 0)
                {
                  FlashAddress = SPIFLASH_CONFIG;
                  memset(loc_buffer,0,50);
                  sprintf(loc_buffer,"Backup1-%hu,Backup2-%hu,EMRGY-%hu",TCP_BackCnt[MAIN],TCP_BackCnt[TER],EMRGY_BKP_No);  
                  if(Flag_SPIOK == SET)
                  {
                    SPI_FLASH_SectorErase(FlashAddress);
                    SPI_FLASH_PageWrite(loc_buffer,FlashAddress,strlen(loc_buffer));
                  };
                }
               BKP_Uploaded[SRVR] = 0; 
              }
            }                                                                   // ACKNOWLEDGED DATA
            else 
            {
              if(SRVR != EMR)
              {
                Upload_CNT[SRVR] = 0;
              }
            }
          }
       }
     }
 }  
/*******************************************************************************
* Function Name : Check_Config
* Description   : Upload Configuration to server
* Input         : string
* Output        : None
* Return        : None
*******************************************************************************/
void Check_Config(void)
{
 char loc_buffer[50];
 char *Ptr,*SPtr;
 uint16_t GP_Counter;
 uint32_t FlashAddress;
 

 FlagStatus
 Flag_SKIP    = RESET, 
 Flag_OK      = RESET,
 Flag_SYNErr  = RESET,
 Flag_INVALID = RESET;
 
 FlashAddress = 0;
 GP_Counter = 0;
 Ptr  = NULL; 
 SPtr = NULL; 

 memset(loc_buffer,0,50);
 
 CC_Bits = 0;
 
  if(Flag_NewConf == SET && Flag_ServerConf[MAIN] == SET)
  {
    if(strstr((char*)Config_Buffer,"+S*R:"))
    {
      if(strstr((char*)Config_Buffer,"SET:"))
      {
        if(Ptr = strstr((char*)Config_Buffer,"IP#"))
        {
            char SV = 0;
            if(strstr((char*)Config_Buffer,"EIP#")){ SV = 2; Flag_TCPCloseAfterResp[EMR] = SET;} 
            else if(strstr((char*)Config_Buffer,"PIP#")){ SV = 1; Flag_TCPCloseAfterResp[TER] = SET;} 
            else  { SV = 0; Flag_TCPCloseAfterResp[MAIN] = SET;} 
            if(Flag_SerialConfig == RESET)WAIT_MODEM_RESP(5);
            
            Flag_INVALID = RESET;
            Flag_OK = RESET; 
            Ptr += 3;
            SPtr = Ptr;
            for(GP_Counter = 0;GP_Counter < 51; GP_Counter++,Ptr++)                   // SERVER IP MAIN
            {
              if(*Ptr == ' '){Flag_INVALID = SET;Flag_SYNErr = RESET;break;}
              if((*Ptr == '\r') || (*Ptr == '\n') || (*Ptr == '\0'))break;
            } 
            if(GP_Counter > 49)Flag_INVALID = SET;
            
            if(Flag_INVALID == RESET)
            {
              Ptr = SPtr;
              if(Ptr = strstr(Ptr,","))
              {
                Ptr++;
                if((atoi(Ptr) == 0) || (atoi(Ptr) > 65535))Flag_INVALID = SET;
                else 
                {
                  Flag_INVALID = RESET;
                  Flag_SYNErr = RESET;
                }
              }
              
            }
          
            if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET))
            {
              CC_Bits = SV+1;
              if(Ptr = strstr(SPtr,","))
              {
                if(Ptr > SPtr)
                {
                  memset(&SRVR_IP[SV][0],0,50);
                  strncpy(&SRVR_IP[SV][0],SPtr,Ptr-SPtr);
                  Ptr++;
                  SRVR_Port[SV] = atoi(Ptr);
                }
              }
              Flag_SYNErr  = RESET;
              Flag_INVALID = RESET;
              Flag_OK = SET;
              
              
            }
        }
        else if(Ptr = strstr((char*)Config_Buffer,"APN#"))
        {
           Flag_SYNErr = SET;
           Ptr += 3;
           if(*Ptr == '#')
           {
               Flag_SYNErr = RESET;
               Ptr++;
               if(strlen(Ptr) > 32)
               {
                 Flag_INVALID = SET;
               }
               else 
               {
                 SPtr = Ptr;
                 if(SPtr = strchr(Ptr,';'))
                 {
                   *SPtr = 0x0d;
                 }
                 if(SPtr = strchr(Ptr,' '))
                 {
                   Flag_INVALID = SET;
                 }
                 if(Flag_INVALID == RESET)
                 {
                   for(GP_Counter = 0; GP_Counter < 32;GP_Counter++,Ptr++)
                   {
                      if(*Ptr == '\r' || *Ptr == 0x0d || *Ptr == '\n' ){GPRSData.SET_APN[GP_Counter] = 0;Flag_INVALID = RESET;break;}
                      else 
                      {
                        GPRSData.SET_APN[GP_Counter] = *Ptr;
                        
                        Flag_APNSet = RESET; 
                        Flag_MODULE_M66_RST = SET;                                // Initialize
                      }
                    }
                 }
               }
            }
         
           if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET))
           { 
             CC_Bits = 8;
             Flag_OK = SET;
           } 
          
        }
        else if(Ptr = strstr((char*)Config_Buffer,"SOS#"))
        {
          Flag_SYNErr   = RESET;
          Flag_OK       = RESET;
          Flag_INVALID  = RESET;
           
          Ptr += 3; 
         
            if(*Ptr == '#')
            {
              Ptr += 1;
              if(*Ptr == '+')Ptr += 3;
              else if(*Ptr == '0')Ptr++;
                  
               SPtr = Ptr;
              //if(Ptr = strstr(Ptr,"\r"))
              if(Flag_SerialConfig == SET)
               {
                 Ptr = strstr(Ptr,"\r");
               }
               else 
               {
                 Ptr = strstr(Ptr,"\n");
               }
               //if((Ptr = strstr(Ptr,"\r")) || (Ptr = strstr(Ptr,"\n")))
               if(Ptr)
               {
                memset(loc_buffer,0,20);           
                if(((Ptr-SPtr) == 13) || ((Ptr-SPtr) == 10) || ((Ptr-SPtr) == 11)  || ((Ptr-SPtr) == 12))
                  {
                    if((Ptr-SPtr) == 11 )Ptr--; // from GPRS
                    if((Ptr-SPtr) == 12 )Ptr-=2;
                   strncpy(loc_buffer,SPtr,Ptr-SPtr); 
                   
                   Ptr= &loc_buffer[0];
                   while(*Ptr != '\0'){if(*Ptr < '0' || *Ptr > '9'){Flag_INVALID = SET;Flag_SYNErr = RESET;break;} Ptr++;} 
                   
                   if(Flag_INVALID == RESET)
                   {
                      CC_Bits = 4;
                      Flag_SYNErr = RESET;
                      Flag_OK = SET;
                      memcpy(&Vehicle.Master_No[GP_Counter][0],loc_buffer,15);
                      
                   }
                  }
                else 
                {
                  Flag_INVALID = SET;
                  Flag_SYNErr = RESET;
                }
              }
             }
            else 
            {
              Flag_SYNErr = SET; 
              Flag_INVALID = RESET;
              Flag_OK = RESET;
            }
          
        }
        else if(Ptr = strstr((char*)Config_Buffer,"VRN#"))
        {
           Flag_SYNErr = RESET;
           Ptr += 4;SPtr = Ptr;
           
           Ptr = strstr(Ptr,";");
           if(Ptr)
           {
            memset(loc_buffer,0,20);           
            if(((Ptr-SPtr) < 17) && (Ptr > SPtr))
              {
               strncpy(loc_buffer,SPtr,Ptr-SPtr); 
               Ptr = &loc_buffer[0];
               
               CC_Bits = 6;
               memset(Vehicle.VRN,0,17);
               memcpy(&Vehicle.VRN[0],loc_buffer,strlen(loc_buffer));
               Flag_OK = SET;
              }
            else 
            {
              Flag_INVALID = SET;Flag_SYNErr = RESET;
            }
          }
           goto END_FUNC;
         }     
        else if(SPtr = strstr((char*)Config_Buffer,"LOGS#"))
        {
            SPtr += 4;
            if(*SPtr == '#')
            {
              SPtr++; 
              if(*SPtr == ' ')Flag_INVALID  = SET;
              else if((atoi(SPtr) > 3600) || (atoi(SPtr) < 5)){Flag_INVALID  = SET;Flag_SYNErr = RESET;}
              else Active_Time = atoi(SPtr);
              CC_Bits = 9;
              Flag_OK = SET;
            }
            else Flag_SYNErr   = SET;
         }
        else if(SPtr = strstr((char*)Config_Buffer,"LOG2#"))
        {
            SPtr += 4;
            if(*SPtr == '#')
            {
              SPtr++; 
              if(*SPtr == ' ')Flag_INVALID  = SET;
              else if((atoi(SPtr) > 3600) || (atoi(SPtr) < 5)){Flag_INVALID  = SET;Flag_SYNErr = RESET;}
              else StandBy_Time = atoi(SPtr);  
              CC_Bits = 10;
              Flag_OK = SET;
            }
            else Flag_SYNErr   = SET;
         }
        else if(SPtr = strstr((char*)Config_Buffer,"HPTI#"))
        {
             SPtr += 4;
             if(*SPtr == '#')
             {
              SPtr++; 
              if(*SPtr == ' ')Flag_INVALID  = SET;
              else if((atoi(SPtr) > 3600) || (atoi(SPtr) < 5)){Flag_INVALID  = SET;Flag_SYNErr = RESET;}
              else HLTH_FRQ = atoi(SPtr);                                                       // HEALTH UPDATE INTERVAL
              CC_Bits = 11;
              Flag_OK = SET;
             }
             else Flag_SYNErr   = SET;
         }
        else if(SPtr = strstr((char*)Config_Buffer,"EPTI#"))
        {
             SPtr += 4;
             if(*SPtr == '#')
             {
              SPtr++; 
              if(*SPtr == ' ')Flag_INVALID  = SET;
              else if((atoi(SPtr) > 3600) || (atoi(SPtr) < 5)){Flag_INVALID  = SET;Flag_SYNErr = RESET;}
              else ES_Time = atoi(SPtr);                                                       // HEALTH UPDATE INTERVAL
              CC_Bits = 14;
              Flag_OK = SET;
             }
             else Flag_SYNErr   = SET;
         }
        else if(SPtr = strstr((char*)Config_Buffer,"EMTD#"))
        {
             SPtr += 5;
             if(atoi(SPtr) > 7200 || atoi(SPtr) < 60)Flag_INVALID = SET;
             else 
             {
               ED_Time = atoi(SPtr);
               Flag_OK = SET;
               CC_Bits = 26;
             }
        }     
        else if(SPtr = strstr((char*)Config_Buffer,"OSL#"))
        {
             SPtr += 4;
             if(atoi(SPtr) > 220 || atoi(SPtr) < 10)Flag_INVALID = SET;
             else 
             {
               Speed_Limit = atoi(SPtr);
               Flag_OK = SET;
               CC_Bits = 5;
             }
        }               
        else if(Ptr = strstr((char*)Config_Buffer,"PGF#"))
        {
           //Flag_SYNErr = RESET;
           Ptr += 4;
           
           for(int n = 0; n < 4; n++)GF[0].LAT[n] = GF[0].LON[n] = 0;           
           for(int n = 0; n < 4; n++)
           {
             SPtr = Ptr;
             if(((atof(Ptr)) > -91)  && ((atof(Ptr)) < 91)) 
             {
                if(Ptr = strstr(Ptr,","))
                {
                  Ptr++;
                  if(((atof(Ptr)) > -181)  && ((atof(Ptr)) < 181)) 
                  {                     
                     GF[0].ID = 0;
                     GF[0].LAT[n] = atof(SPtr);
                     GF[0].LON[n] = atof(Ptr);
                     Ptr = strstr((Ptr+1),",");
                     Ptr++;
                   }
                   else {Flag_INVALID = SET;Flag_SYNErr = RESET; goto END_FUNC;}
                }
                else 
                {
                   Flag_SYNErr  = SET; 
                   Flag_INVALID = SET;
                   Flag_OK      = RESET;  
                   goto END_FUNC;
                }
                
             }
             else{Flag_INVALID = SET;Flag_SYNErr = RESET; goto END_FUNC;}     
             }
             if(Flag_INVALID == RESET)
             {                      
                 CC_Bits = 13;
                 Flag_SYNErr = RESET;
                 Flag_OK = SET;
             }
           
        }          
      }
      else if(strstr((char*)Config_Buffer,"GET:"))
      {
        if(strstr((char*)Config_Buffer,"IP#"))
        {
          if(strstr((char*)Config_Buffer,"EIP#"))CC_Bits = 3;
          else if(strstr((char*)Config_Buffer,"PIP#"))CC_Bits = 2;
          else CC_Bits = 1;
        }
        else if(strstr((char*)Config_Buffer,"APN#"))CC_Bits = 8;      
        else if(strstr((char*)Config_Buffer,"SOS#"))CC_Bits = 4;
        else if(strstr((char*)Config_Buffer,"VRN#"))CC_Bits = 6;
        else if(strstr((char*)Config_Buffer,"LOGS#"))CC_Bits = 9;
        else if(strstr((char*)Config_Buffer,"LOG2#"))CC_Bits = 10;
        else if(strstr((char*)Config_Buffer,"HPTI#"))CC_Bits = 11;
        else if(strstr((char*)Config_Buffer,"EPTI#"))CC_Bits = 14;
        else if(strstr((char*)Config_Buffer,"EMTD#"))CC_Bits = 26;
        else if(strstr((char*)Config_Buffer,"OSL#"))CC_Bits = 5;
        else if(strstr((char*)Config_Buffer,"PGF#"))CC_Bits = 13;
      }
      else if(strstr((char*)Config_Buffer,"CLR:"))
      {
        Flag_OK = SET; // write to Flash
        if(strstr((char*)Config_Buffer,"IP#"))
        { 
          if(strstr((char*)Config_Buffer,"EIP#")){ sprintf(SRVR_IP[2],"mhsos.nipponsecura.in"); SRVR_Port[2] = 1090; CC_Bits = 3; Flag_TCPCloseAfterResp[EMR] = SET;}
          else if(strstr((char*)Config_Buffer,"PIP#")){ sprintf(SRVR_IP[1],"nipponsecura.in"); SRVR_Port[1] = 1166;CC_Bits = 2;Flag_TCPCloseAfterResp[TER] = SET;}
          else { sprintf(SRVR_IP[0],"mh.nipponsecura.in"); SRVR_Port[0] = 2648; CC_Bits = 1;Flag_TCPCloseAfterResp[MAIN] = SET;}
          if(Flag_SerialConfig == RESET)WAIT_MODEM_RESP(5);
        }
        else if(strstr((char*)Config_Buffer,"APN#")) { CC_Bits = 8; sprintf(GPRSData.SET_APN,"taisysnet"); Flag_APNSet = RESET; }    
        else if(strstr((char*)Config_Buffer,"SOS#")) { CC_Bits = 4; sprintf(Vehicle.Master_No[0],"N.A0000000"); }
        else if(strstr((char*)Config_Buffer,"VRN#")) { CC_Bits = 6; sprintf(Vehicle.VRN,"N.A0000000");  }
        else if(strstr((char*)Config_Buffer,"LOGS#")){ CC_Bits = 9; Active_Time = 10;}
        else if(strstr((char*)Config_Buffer,"LOG2#")){ CC_Bits = 10; StandBy_Time = 1800; }
        else if(strstr((char*)Config_Buffer,"HPTI#")){ CC_Bits = 11; HLTH_FRQ = 600; } 
        else if(strstr((char*)Config_Buffer,"EPTI#")){ CC_Bits = 14; ES_Time = 30; }
        else if(strstr((char*)Config_Buffer,"EMTD#")){ CC_Bits = 26; ED_Time = 300; }
        else if(strstr((char*)Config_Buffer,"OSL#")){ CC_Bits = 5; Speed_Limit = 80; }
        else if(strstr((char*)Config_Buffer,"PGF#")){ CC_Bits = 13; GF[0].LAT[0] = GF[0].LON[0] = GF[0].LAT[1] = GF[0].LON[1] = GF[0].LAT[2] = GF[0].LON[2] = GF[0].LAT[3] = GF[0].LON[3] =  0;}
      }
      else if(strstr((char*)Config_Buffer,"IMON#"))
      {
         OP1_START;
         Vehicle.DOUT |=0x01;
         DO_STATUS = Vehicle.DOUT;
         Flag_INVALID = RESET;   
         CC_Bits = 27;        
      }
      else if(strstr((char*)Config_Buffer,"IMOFF#"))
      {
         OP1_STOP;
         Vehicle.DOUT &=0xFE; 
         DO_STATUS = Vehicle.DOUT;
         Flag_INVALID = RESET;
         CC_Bits = 28;
      }
      else if(strstr((char*)Config_Buffer,"RST#"))
      {
         Flag_INVALID = RESET;
         CC_Bits = 19;
      }
    }
    else if(strstr((char*)Config_Buffer,"ACTV"))
    {
        if(Ptr = strstr((char*)Config_Buffer,"ACTV,"))
        {
           Ptr += 5;SPtr = Ptr;
           if(Ptr = strstr(Ptr,","))
           {
             memset(Random_Code,0,7);
             if(((Ptr-SPtr) < 7) && (Ptr > SPtr))
             {
               strncpy(Random_Code,SPtr,Ptr-SPtr);
               Ptr += 1;
               if(*Ptr == '+')Ptr += 3;
               else if(*Ptr == '0')Ptr += 1;
               SPtr = Ptr;
               Ptr = strstr(Ptr,"\n");
               if(Ptr == 0)Ptr = &Config_Buffer[22];
               if(Ptr)
               {
                if(((Ptr-SPtr) == 10) || ((Ptr-SPtr) == 13) || ((Ptr-SPtr) == 11))
                {
                  if((Ptr-SPtr) == 11)Ptr--;
                 Flag_INVALID = RESET;
                 memset(loc_buffer,0,20);
                 strncpy(loc_buffer,SPtr,Ptr-SPtr);
                 Ptr = &loc_buffer[0];
                 while(*Ptr != '\0')
                 {
                   if(*Ptr < '0' || *Ptr > '9')
                   {
                     sprintf(Reply_No,"N.A0000000"); 
                     Flag_INVALID = SET;
                     break;
                   } 
                   Ptr++;
                 }
                 if(Flag_INVALID == RESET)
                 {
                   memset(Reply_No,0,15);
                   strcpy(Reply_No,loc_buffer);
                   if((Reply_No[0] != 'N') && (Reply_No[0] != 0))
                   {
                    Flag_ACTV = SET; 
                    CC_Bits = 30;
                    
                   }
                 }
               }
               else Flag_INVALID = SET;
             }
           }
           };
        };
      }
    else if(strstr((char*)Config_Buffer,"HCHK"))
    {
      if(Ptr = strstr((char*)Config_Buffer,"HCHK,"))
      {
         Ptr += 5;SPtr = Ptr;
         
         if(Ptr = strstr(Ptr,","))
         {
           memset(Random_Code,0,7);
           if(((Ptr-SPtr) < 7) && (Ptr > SPtr))
           {
             strncpy(Random_Code,SPtr,Ptr-SPtr);
             Ptr += 1;
             if(*Ptr == '+')Ptr += 3;
             else if(*Ptr == '0')Ptr += 1;
             SPtr = Ptr;
             
             //if(Ptr = strstr(Ptr,"\r"))
             if(Flag_SerialConfig == SET)
             {
               Ptr = strstr(Ptr,"\r");
             }
             else 
             {
               Ptr = strstr(Ptr,"\n");
             }
             
             if(Ptr == 0)Ptr = &Config_Buffer[22];
             //if((Ptr = strstr(Ptr,"\r")) || (Ptr = strstr(Ptr,"\n")))
             if(Ptr)
             {
               
               if(((Ptr-SPtr) == 10) || ((Ptr-SPtr) == 13) || ((Ptr-SPtr) == 11))
                {
                  if((Ptr-SPtr) == 11)Ptr--;
                 Flag_INVALID = RESET;
                 memset(loc_buffer,0,20);
                 strncpy(loc_buffer,SPtr,Ptr-SPtr);

                 Ptr = &loc_buffer[0];
                 while(*Ptr != '\0')
                 {
                   if(*Ptr < '0' || *Ptr > '9')
                   {
                     sprintf(Reply_No,"N.A0000000"); 
                     Flag_INVALID = SET;
                     break;
                   } 
                   Ptr++;
                 }
                 if(Flag_INVALID == RESET)
                 {
                   memset(Reply_No,0,15);
                   strcpy(Reply_No,loc_buffer);
                   if((Reply_No[0] != 'N') && (Reply_No[0] != 0))
                   {
                    Flag_HCHK = SET;
                   }
                 }
               }
               else Flag_INVALID = SET;
             }
             else Flag_SYNErr = SET;
           }
           else Flag_INVALID = SET;
         }
      }
      goto END_FUNC;
    }
     
 }


  if(Protocol == UK_PC)
  {
    //if((Flag_Emrgcy == SET) && (Flag_STOPMSG == SET))
    if((Flag_Emrgcy == SET) && ((Flag_ServerConf[MAIN] == SET) || (Flag_ServerConf[EMR] == SET) || (((Flag_ServerConf[TER] == SET) || (Flag_SerialConfig == SET)) && (Flag_STOPMSG == SET))))
    {
     if(Flag_ServerConf[EMR] == SET) Flag_ServerConf[EMR] = RESET;
     if(Ptr = strstr((char*)Config_Buffer,"#set$"))
     {
     if(Ptr = strstr(Config_Buffer,GPRSData.IMEI_No))
       {     
         if(Ptr = strstr((char*)Config_Buffer,"@"))
         {       
           Ptr += 1;
           if(Ptr = strstr(Config_Buffer,PWD_IN))
           {
             if(Ptr = strstr((char*)Config_Buffer,"#EMR_MODE:0*"))
             {           
                 ED_Timer = 0;
                 Flag_Emrgcy = RESET;
                 Flag_EA = RESET;
                 Flag_EA_OFF = SET;  
                 
                 Flag_MAIN_PKT = SET;
                 Flag_TER_PKT = SET;
                 ServerHit_Time = 3; 
                 TER_ServerHit_Time = TER_HitTime + 3;
                 
                 Flag_EM_LED = RESET; 
                 Get_EMRGY_PKT(); 
                 Flag_HitServ = SET;
                 
                 Save_EMR();
                 
                 Flag_SKIP = SET;
                 Flag_OK = SET;
                 Flag_INVALID = RESET;
                 Flag_SYNErr = RESET;
                 
                 goto END_FUNC;
             } 
           }
         }
       }
      }
    }
  }


  /*-----  CONVERT ENTIRE STRING INTO UPPER CASE ------------------------------*/
  //if(strstr((char*)Config_Buffer,"@PASS#EFP-UPGRADE"))
  memset(loc_buffer,0,50);
  sprintf(loc_buffer,"@%s#-UPGRADE",PWD_IN);
  if((strstr((char*)Config_Buffer,"@PASS#EDS-UPGRADE")) || (strstr((char*)Config_Buffer,loc_buffer)))  
  {
      Flag_DFU = SET;
      // FTP SERVER IP 
      if(Ptr = strstr((char*)Config_Buffer,"IP-")){Ptr += 3;for(GP_Counter = 0;GP_Counter <= 3; GP_Counter++){DFU_ftp.IP[GP_Counter] = atoi(Ptr);Ptr = strchr(Ptr,'.') + 1;};};
      // FTP PORT
      if(Ptr = strstr((char*)Config_Buffer,"PORT-")){Ptr += 5; DFU_ftp.Port = atoi(Ptr);}
      // FTP USER NAME 
      if(Ptr = strstr((char*)Config_Buffer,"UNM-"))
      {
        Ptr += 4;SPtr = Ptr;
        if(Ptr = strstr(Ptr,","))
        {
          memset(DFU_ftp.Username,0,15);
          if(((Ptr-SPtr) < 16) && (Ptr > SPtr))strncpy(DFU_ftp.Username,SPtr,(Ptr-SPtr)); 
          else Flag_DFU = RESET;
        };
      }
      // FTP PASSWORD
      if(Ptr = strstr((char*)Config_Buffer,"PWD-"))
      {
        Ptr += 4;SPtr = Ptr;
        if(Ptr = strstr(Ptr,","))
        {
          memset(DFU_ftp.Password,0,15);
          if(((Ptr-SPtr) < 16) && (Ptr > SPtr))strncpy(DFU_ftp.Password,SPtr,(Ptr-SPtr)); 
          else Flag_DFU = RESET;
        };
      }
      // DFU SOFTWARE VERSION
      if(Ptr = strstr((char*)Config_Buffer,"V-"))
      {
        SPtr = Ptr; 
        if(Ptr = strchr(Ptr,','))
        {
          if(((Ptr-SPtr) < 10) && (Ptr > SPtr)){memset(SW_VER,0,10);memcpy((char*)SW_VER,SPtr,Ptr-SPtr);} 
          else Flag_DFU = RESET;
        }
      }
      if(Flag_DFU)
      {
        if(Flag_APNSet == RESET)Set_APN();
        Flag_OK = SET;
        Flag_INVALID = RESET;
        Flag_SYNErr = RESET;
        goto END_FUNC;
      }                                                        // SEND UPGRADE MESSAGE TO DFU NUMBER 
    }  
  else if(strstr((char*)Config_Buffer,"@CLR#DFU"))
  {
        DFU_ftp.IP[0] = 0;                                                        // DFU SERVER IP ADDRESS
        DFU_ftp.IP[1] = 0;
        DFU_ftp.IP[2] = 0;
        DFU_ftp.IP[3] = 0;
        sprintf(DFU_ftp.Username,"N.A");                                          // DFU FTP SERVER USERNAME
        sprintf(DFU_ftp.Password,"N.A");                                          // DFU FTP SERVER PASSWORD  
        DFU_ftp.Port = 0;
        
        Flag_OK = SET;
        Flag_INVALID = RESET;
        Flag_SYNErr = RESET;
        goto END_FUNC;
    }
  // ACTV & HCHK REPLY
  else if(strstr((char*)Config_Buffer,"ACTV"))
  {
      if(Ptr = strstr((char*)Config_Buffer,"ACTV,"))
      {
         Ptr += 5;SPtr = Ptr;
         if(Ptr = strstr(Ptr,","))
         {
           memset(Random_Code,0,7);
           if(((Ptr-SPtr) < 7) && (Ptr > SPtr))
           {
             strncpy(Random_Code,SPtr,Ptr-SPtr);
             Ptr += 1;
             if(*Ptr == '+')Ptr += 3;
             else if(*Ptr == '0')Ptr += 1;
             SPtr = Ptr;
             
             if(Flag_SerialConfig == SET)
             {
               Ptr = strstr(Ptr,"\r");
             }
             else 
             {
               Ptr = strstr(Ptr,"\n");
             }
            
             //if((Ptr = strstr(Ptr,"\r")) || (Ptr = strstr(Ptr,"\n")))
             if(Ptr)
             {
               if(((Ptr-SPtr) == 10) || ((Ptr-SPtr) == 13) || ((Ptr-SPtr) == 11))
                {
                  if((Ptr-SPtr) == 11)Ptr--;
                 Flag_INVALID = RESET;
                 memset(loc_buffer,0,20);
                 strncpy(loc_buffer,SPtr,Ptr-SPtr);
                 Ptr = &loc_buffer[0];
                 while(*Ptr != '\0')
                 {
                   if(*Ptr < '0' || *Ptr > '9')
                   {
                     sprintf(Reply_No,"N.A0000000"); 
                     Flag_INVALID = SET;
                     break;
                   } 
                   Ptr++;
                 }
                 if(Flag_INVALID == RESET)
                 {
                   memset(Reply_No,0,15);
                   strcpy(Reply_No,loc_buffer);
                   if((Reply_No[0] != 'N') && (Reply_No[0] != 0))
                   {
                    Flag_ACTV = SET; 
                   }
                 }
               }
               else Flag_INVALID = SET;
             }
             else Flag_SYNErr = SET;
           }
           else Flag_INVALID = SET;
         }
      }
      goto END_FUNC;
    }
  // HCHK REPLY 
  else if(strstr((char*)Config_Buffer,"HCHK"))
  {
      if(Ptr = strstr((char*)Config_Buffer,"HCHK,"))
      {
         Ptr += 5;SPtr = Ptr;
         
         if(Ptr = strstr(Ptr,","))
         {
           memset(Random_Code,0,7);
           if(((Ptr-SPtr) < 7) && (Ptr > SPtr))
           {
             strncpy(Random_Code,SPtr,Ptr-SPtr);
             Ptr += 1;
             if(*Ptr == '+')Ptr += 3;
             else if(*Ptr == '0')Ptr += 1;
             SPtr = Ptr;
             
             //if(Ptr = strstr(Ptr,"\r"))
             if(Flag_SerialConfig == SET)
             {
               Ptr = strstr(Ptr,"\r");
             }
             else 
             {
               Ptr = strstr(Ptr,"\n");
             }
             //if((Ptr = strstr(Ptr,"\r")) || (Ptr = strstr(Ptr,"\n")))
             if(Ptr)
             {
               
               if(((Ptr-SPtr) == 10) || ((Ptr-SPtr) == 13) || ((Ptr-SPtr) == 11))
                {
                  if((Ptr-SPtr) == 13)Ptr--;
                 Flag_INVALID = RESET;
                 memset(loc_buffer,0,20);
                 strncpy(loc_buffer,SPtr,Ptr-SPtr);

                 Ptr = &loc_buffer[0];
                 while(*Ptr != '\0')
                 {
                   if(*Ptr < '0' || *Ptr > '9')
                   {
                     sprintf(Reply_No,"N.A0000000"); 
                     Flag_INVALID = SET;
                     break;
                   } 
                   Ptr++;
                 }
                 if(Flag_INVALID == RESET)
                 {
                   memset(Reply_No,0,15);
                   strcpy(Reply_No,loc_buffer);
                   if((Reply_No[0] != 'N') && (Reply_No[0] != 0))
                   {
                    Flag_HCHK = SET;
                   }
                 }
               }
               else Flag_INVALID = SET;
             }
             else Flag_SYNErr = SET;
           }
           else Flag_INVALID = SET;
         }
      }
      goto END_FUNC;
    }
  else if((strstr((char*)Config_Buffer,"@SET#")) || (strstr((char*)Config_Buffer,"SET")) || (strstr((char*)Config_Buffer,"#SET_CONFIG")))
  {
      
      if(Flag_SerialConfig == RESET)  
      {
        memset(CC_Source_TER,0,50);
        memset(CC_Source,0,50);
        CC_Source_TER[0] = 'G';
        if(Flag_ServerConf[MAIN] == SET)strcat(CC_Source_TER,&SRVR_IP[MAIN][0]);
        if(Flag_ServerConf[TER] == SET)strcat(CC_Source_TER,&SRVR_IP[TER][0]);
//        if(Protocol == DIMTS_PC)
//          {
//             strcpy(CC_Source,CC_Source_TER);       
//          }
         
      }
        CC_Bits = 0; 
        
  /***********************SELECT PROTOCOL ***************************************/ 
        if((Ptr = strstr((char*)Config_Buffer,"PROTO ")))
        {
          Flag_SYNErr  = RESET;
          Flag_INVALID = RESET;
          Flag_SETProto = SET;
          Flag_OK = RESET;
          
          Ptr += 6;
          if((*(Ptr+4) == '\r') ||  (*(Ptr+4) == '\n'))
          {
            *(Ptr+4) = 0;
            sprintf(&SRVR_IP[TER][0],"gps-test.ecotrack.co.in"); SRVR_Port[TER] = 32222; 
            switch(*Ptr - 48)
            {
              case HP_PC    :
              case BSNL_PC  : Flag_OK = SET; Protocol = (*Ptr - 48);                // BSNL + HP
                              Ptr += 2;
                              if(*(Ptr) == 'H' && *(Ptr+1) == 'P')
                              {
                                sprintf(&SRVR_IP[MAIN][0],"164.100.64.205"); SRVR_Port[MAIN] = 443;  
                                sprintf(&SRVR_IP[EMR][0],"164.100.64.205"); SRVR_Port[EMR] = 443;   
                              }
                              else if(*(Ptr) == 'M' && *(Ptr+1) == 'P')
                              {
                                sprintf(&SRVR_IP[MAIN][0],"mpdevice.vltsecurity.com"); SRVR_Port[MAIN] = 8123;  
                                sprintf(&SRVR_IP[EMR][0],"emergency.vltsecurity.com"); SRVR_Port[EMR] = 8124;   
                              }
                              else if(*(Ptr) == 'M' && *(Ptr+1) == 'T')
                              {
                                sprintf(&SRVR_IP[MAIN][0],"device.vltsecurity.com"); SRVR_Port[MAIN] = 1115;  
                                sprintf(&SRVR_IP[EMR][0],"emergency.vltsecurity.com"); SRVR_Port[EMR] = 1090;   
                              }
                              else if(*(Ptr) == 'M' && *(Ptr+1) == 'K')
                              {
                                sprintf(&SRVR_IP[MAIN][0],"43.205.159.137"); SRVR_Port[MAIN] = 17007;  
                                sprintf(&SRVR_IP[EMR][0],"43.205.159.137"); SRVR_Port[EMR] = 17007;   
                              }
                              else if(*(Ptr) == 'S' && *(Ptr+1) == 'K')
                              {
                                sprintf(&SRVR_IP[MAIN][0],"devsikkim.vahanmitra.org"); SRVR_Port[MAIN] = 5200;  
                                sprintf(&SRVR_IP[EMR][0],"emrsikkim.vahanmitra.org"); SRVR_Port[EMR] = 9049;   
                              }
                              else if(*(Ptr) == 'K' && *(Ptr+1) == 'A')
                              {
                                sprintf(&SRVR_IP[MAIN][0],"vltsgw.karnataka.gov.in"); SRVR_Port[MAIN] = 8085;  
                                sprintf(&SRVR_IP[EMR][0],"vltsgw.karnataka.gov.in"); SRVR_Port[EMR] = 8085;     
                              }  
                              else if(*(Ptr) == 'K' && *(Ptr+1) == 'M')
                              {
                                sprintf(&SRVR_IP[MAIN][0],"103.138.197.90"); SRVR_Port[MAIN] = 9095;  
                                sprintf(&SRVR_IP[EMR][0],"103.138.197.90"); SRVR_Port[EMR] = 9093;     
                              }  
                              else if(*(Ptr) == 'P' && *(Ptr+1) == 'C')
                              {
                                sprintf(&SRVR_IP[MAIN][0],"164.100.64.227"); SRVR_Port[MAIN] = 9201;  
                                sprintf(&SRVR_IP[EMR][0],"164.100.64.227"); SRVR_Port[EMR] = 9201;   
                                
                                sprintf(&SRVR_IP[TER][0],"34.68.146.129"); SRVR_Port[TER] = 5179;  
                              } 
              break;
              
              case NIC_PC   : Flag_OK = SET; Protocol = NIC_PC;   
                              Ptr += 2;
                              if(*(Ptr) == 'F' && *(Ptr+1) == 'C')
                              {
                                sprintf(&SRVR_IP[MAIN][0],"fcivlts.in"); SRVR_Port[MAIN] = 9999;  
                                sprintf(&SRVR_IP[EMR][0],"fcivlts.in"); SRVR_Port[EMR] = 9999;   
                              }
                              else if(*(Ptr) == 'B' && *(Ptr+1) == 'R')
                              {
                                sprintf(&SRVR_IP[MAIN][0],"brvlts.parivahan.gov.in"); SRVR_Port[MAIN] = 9031;  
                                sprintf(&SRVR_IP[EMR][0],"brvlts.parivahan.gov.in"); SRVR_Port[EMR] = 9032;   
                              }
                              else if(*(Ptr) == 'R' && *(Ptr+1) == 'J')
                              {
                                sprintf(&SRVR_IP[MAIN][0],"vlts.parivahan.gov.in"); SRVR_Port[MAIN] = 9031;  
                                sprintf(&SRVR_IP[EMR][0],"vlts.parivahan.gov.in"); SRVR_Port[EMR] = 9031;   
                              }
                              else if(*(Ptr) == 'B' && *(Ptr+1) == 'M')
                              {
                                sprintf(&SRVR_IP[MAIN][0],"vlts.bihar.gov.in"); SRVR_Port[MAIN] = 9999;  
                                sprintf(&SRVR_IP[EMR][0],"vlts.bihar.gov.in"); SRVR_Port[EMR] = 9999;   
                              }  
                              else if(*(Ptr) == 'D' && *(Ptr+1) == 'L')
                              {
                                sprintf(&SRVR_IP[MAIN][0],"vltspvt.delhi.gov.in"); SRVR_Port[MAIN] = 9031;  
                                sprintf(&SRVR_IP[EMR][0],"vltsemg.delhi.gov.in"); SRVR_Port[EMR] = 9032;   
                              }  
                              else if(*(Ptr) == 'C' && *(Ptr+1) == 'H')
                              {
                                sprintf(&SRVR_IP[MAIN][0],"chvlts.parivahan.gov.in"); SRVR_Port[MAIN] = 9031;  
                                sprintf(&SRVR_IP[EMR][0],"chvlts.parivahan.gov.in"); SRVR_Port[EMR] = 9032;   
                              } 
                              else if(*(Ptr) == 'A' && *(Ptr+1) == 'N')
                              {
                                sprintf(&SRVR_IP[MAIN][0],"vlts.and.nic.in"); SRVR_Port[MAIN] = 9031;  
                                sprintf(&SRVR_IP[EMR][0],"vlts.and.nic.in"); SRVR_Port[EMR] = 9032;   
                              } 
                              else if(*(Ptr) == 'O' && *(Ptr+1) == 'D')
                              {
                                sprintf(&SRVR_IP[MAIN][0],"pvtdevices.odishatransport.gov.in"); SRVR_Port[MAIN] = 8206;  
                                sprintf(&SRVR_IP[EMR][0],"emrdevices.odishatransport.gov.in"); SRVR_Port[EMR] = 9206;   
                              } 
                              else if(*(Ptr) == 'U' && *(Ptr+1) == 'K')
                              {
                                sprintf(&SRVR_IP[MAIN][0],"vlt.uk.gov.in"); SRVR_Port[MAIN] = 9999;  
                                sprintf(&SRVR_IP[EMR][0],"vlt.uk.gov.in"); SRVR_Port[EMR] = 9999;   
                              }
                              else if(*(Ptr) == 'F' && *(Ptr+1) == 'I')
                              {
                                sprintf(&SRVR_IP[MAIN][0],"fcivlts.in"); SRVR_Port[MAIN] = 9999;  
                                sprintf(&SRVR_IP[EMR][0],"fcivlts.in"); SRVR_Port[EMR] = 9999;   
                              }
              
              break;  // NIC
              case BSNL_MH :  Flag_OK = SET; Protocol = BSNL_MH;  
                              sprintf(&SRVR_IP[MAIN][0],"data.vahanshakti.in"); SRVR_Port[MAIN] = 4030;  
                              sprintf(&SRVR_IP[EMR][0],"data.vahanshakti.in"); SRVR_Port[EMR] = 4040;
                              sprintf(&SRVR_IP[TER][0],"devices.thelocate.in"); SRVR_Port[TER] = 4030; 
              break;  // BSNL MH
              
               case UK : Flag_OK = SET; Protocol = UK;                // DIMTS 
                              Ptr += 2;
                                if(*(Ptr) == 'U' && *(Ptr+1) == 'K')
                              {
                                sprintf(&SRVR_IP[MAIN][0],"vltd.uk.gov.in"); SRVR_Port[MAIN] = 9999;  
                                sprintf(&SRVR_IP[EMR][0],"vltd.uk.gov.in"); SRVR_Port[EMR] = 9999;   
                                sprintf(&Vehicle.Master_No[0][0],"N.A0000000"); 
                                sprintf(&Vehicle.Master_No[2][0],"N.A0000000");
                              }
                              break; 
              
              default       : Flag_SYNErr = SET; break;
            }   
          }
          else Flag_INVALID = SET;
          
          if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET))
          {
            
            CC_Bits = 17;
            Flag_OK = SET;
            SendResp();
            Refresh_Data();
            Flag_ServerConf[TER] = SET;
            Flag_SETProto = RESET;
          }
          goto END_FUNC;
        }
        
        
  /*********************** SET TILT ANGLE ***************************************/    
       else if(Ptr = strstr((char*)Config_Buffer,"TA "))
         {      
            Ptr += 3;
            SPtr = Ptr;
            if(*Ptr == ' ')Flag_INVALID  = SET;
            else if(atoi(Ptr) < 180)
            {
              TA = atoi(Ptr);
              Flag_INVALID  = RESET;
              Flag_SYNErr   = RESET;
              Flag_OK = SET;
              
              CC_Bits = 16;
            }
            else 
            {
              Flag_SYNErr   = RESET; 
              Flag_INVALID  = SET;
              Flag_OK       = RESET;
            }
            goto END_FUNC;
         } 
        
       else if(Ptr = strstr((char*)Config_Buffer,"OFFSET: "))
         {      
            OFFSET_Y = ACTUAL_PY;
            OFFSET_X = ACTUAL_RX;
            Flag_OK = SET;
            Flag_INVALID  = RESET;
            Flag_SYNErr  = RESET;
            
            CC_Bits = 18;
            goto END_FUNC;
         }     
  /*********************** SET PRIMARY SERVER ***********************************/    //SETPS
         else if(Ptr = strstr((char*)Config_Buffer,"PS "))
         {               
            Flag_SYNErr  = SET;
            Flag_INVALID = RESET;
            Flag_OK = RESET; 
            Ptr += 3;
            SPtr = Ptr;
            for(GP_Counter = 0;GP_Counter < 51; GP_Counter++,Ptr++)                   // SERVER IP MAIN
            {
              if(*Ptr == ' '){Flag_INVALID = SET;Flag_SYNErr = RESET;break;}
              if((*Ptr == '\r') || (*Ptr == '\n') || (*Ptr == '\0'))break;
            } 
            if(GP_Counter > 49)Flag_INVALID = SET;
            
            if(Flag_INVALID == RESET)
            {
              Ptr = SPtr;
              if(Ptr = strstr(Ptr,":"))
              {
                Ptr++;
                if((atoi(Ptr) == 0) || (atoi(Ptr) > 65535))Flag_INVALID = SET;
                else 
                {
                  Flag_INVALID = RESET;
                  Flag_SYNErr = RESET;
                }
              }
              
            }
         

            if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET))
            {
              CC_Bits = 1;
              if(Ptr = strstr(SPtr,":"))
              {
                if(Ptr > SPtr)
                {
                  memset(&SRVR_IP[MAIN][0],0,50);
                  strncpy(&SRVR_IP[MAIN][0],SPtr,Ptr-SPtr);
                  Ptr++;
                  SRVR_Port[MAIN] = atoi(Ptr);
                }
              }
              Flag_SYNErr  = RESET;
              Flag_INVALID = RESET;
              Flag_OK = SET;
              Flag_TCPCloseAfterResp[MAIN] = SET;
            }  
            goto END_FUNC;
         }
  /******************** SET EMERGENCY SERVER ***********************************/   //SETSS
    else if(Ptr = strstr((char*)Config_Buffer,"SS "))
     {
        
            Flag_SYNErr  = SET;
            Flag_INVALID = RESET;
            Flag_OK = RESET; 
            Ptr += 3;
            SPtr = Ptr;
            for(GP_Counter = 0;GP_Counter < 51; GP_Counter++,Ptr++)                   // SERVER IP MAIN
            {
               if(*Ptr == ' '){Flag_INVALID = SET;Flag_SYNErr = RESET;break;}
               if((*Ptr == '\r') || (*Ptr == '\n') || (*Ptr == '\0'))break;
            } 
            if(GP_Counter > 49)Flag_INVALID = SET;
            
            if(Flag_INVALID == RESET)
            {
              Ptr = SPtr;
              if(Ptr = strstr(Ptr,":"))
              {
                Ptr++;
                if((atoi(Ptr) == 0) || (atoi(Ptr) > 65535))Flag_INVALID = SET;
                else 
                {
                  Flag_INVALID = RESET;
                  Flag_SYNErr = RESET;
                }
              }
              
            }
         

            if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET))
            {
              CC_Bits = 3;
              if(Ptr = strstr(SPtr,":"))
              {
                if(Ptr > SPtr)
                {
                  memset(&SRVR_IP[EMR][0],0,50);
                  strncpy(&SRVR_IP[EMR][0],SPtr,Ptr-SPtr);
                  Ptr++;
                  SRVR_Port[EMR] = atoi(Ptr);
                }
              }
              Flag_SYNErr  = RESET;
              Flag_INVALID = RESET;
              Flag_OK = SET;
              Flag_TCPCloseAfterResp[EMR] = SET;
            }  
        
       goto END_FUNC;
     }
      
    /******************** SET TERTIARY SERVER *********************************/   // SETTS
         else if(Ptr = strstr((char*)Config_Buffer,"TS "))
           {
            Flag_SYNErr  = SET;
            Flag_INVALID = RESET;
            Flag_OK = RESET; 
            Ptr += 3;
            SPtr = Ptr;
            for(GP_Counter = 0;GP_Counter < 51; GP_Counter++,Ptr++)                   // SERVER IP MAIN
            {
              if(*Ptr == ' '){Flag_INVALID = SET;Flag_SYNErr = RESET;break;}
              if((*Ptr == '\r') || (*Ptr == '\n') || (*Ptr == '\0'))break;
            } 
            if(GP_Counter > 49)Flag_INVALID = SET;
            
            if(Flag_INVALID == RESET)
            {
              Ptr = SPtr;
              if(Ptr = strstr(Ptr,":"))
              {
                Ptr++;
                if((atoi(Ptr) == 0) || (atoi(Ptr) > 65535))Flag_INVALID = SET;
                else 
                {
                  Flag_INVALID = RESET;
                  Flag_SYNErr = RESET;
                }
              }
              
            }
         

            if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET))
            {
              CC_Bits = 2;
              if(Ptr = strstr(SPtr,":"))
              {
                if(Ptr > SPtr)
                {
                  memset(&SRVR_IP[TER][0],0,50);
                  strncpy(&SRVR_IP[TER][0],SPtr,Ptr-SPtr);
                  Ptr++;
                  SRVR_Port[TER] = atoi(Ptr);
                }
              }
              Flag_SYNErr  = RESET;
              Flag_INVALID = RESET;
              Flag_OK = SET;
              Flag_TCPCloseAfterResp[TER] = SET;
            }                                              // IF CHANGED CLOSE CONNECTION
            goto END_FUNC;
           }   
      
  /***************************** SETIMMOB **************************************/  // SET IMMOBILIZER   
          else if(Ptr = strstr((char*)Config_Buffer,"IMMOB "))
           {
             Flag_SYNErr   = RESET;
             Flag_OK       = RESET;
             Flag_INVALID  = RESET;
             
             Ptr += 6;
             if((*(Ptr+1) == '\r') || (*(Ptr+1) == '\n'))
             {
               if(*Ptr == '0') 
               {
                  CC_Bits = 15;
                  OP1_STOP;
                  Vehicle.DOUT &=0xFE; 
                  DO_STATUS = Vehicle.DOUT;
                  Flag_OK = SET;
                  Flag_INVALID = RESET; 
               }
               else if(*Ptr == '1') 
               {
                  CC_Bits = 15;
                  OP1_START;
                  Vehicle.DOUT |=0x01;
                  DO_STATUS = Vehicle.DOUT;
                  Flag_OK = SET;
                  Flag_INVALID = RESET; 
               }
               else Flag_INVALID = SET;
             }
             else 
             {
               Flag_INVALID = SET;
             }
             
            goto END_FUNC; 
           }
   /***************************** SETMOB **************************************/  // SET THE MASTER NUMBER 1-5

     else if(Ptr = strstr((char*)Config_Buffer,"MOB "))
       {
        Flag_SYNErr   = RESET;
        Flag_OK       = RESET;
        Flag_INVALID  = RESET;
         
        Ptr += 4; 
        GP_Counter = atoi(Ptr);
        if(GP_Counter < 1 || GP_Counter > 5){Flag_INVALID = SET;Flag_SYNErr = RESET;}
        GP_Counter -= 1;
        if(Flag_INVALID  == RESET)
        {
          Ptr++;
          if(*Ptr == ':')
          {
            Ptr += 1;
            if(*Ptr == '+')Ptr += 3;
            else if(*Ptr == '0')Ptr++;
                
             SPtr = Ptr;
            //if(Ptr = strstr(Ptr,"\r"))
            if(Flag_SerialConfig == SET)
             {
               Ptr = strstr(Ptr,"\r");
             }
             else 
             {
               Ptr = strstr(Ptr,"\n");
             }
             //if((Ptr = strstr(Ptr,"\r")) || (Ptr = strstr(Ptr,"\n")))
             if(Ptr)
             {
              memset(loc_buffer,0,20);           
              if(((Ptr-SPtr) == 13) || ((Ptr-SPtr) == 10) || ((Ptr-SPtr) == 11))
                {
                  if((Ptr-SPtr) == 11)Ptr--; // from GPRS
                 strncpy(loc_buffer,SPtr,Ptr-SPtr); 
                 
                 Ptr= &loc_buffer[0];
                 while(*Ptr != '\0'){if(*Ptr < '0' || *Ptr > '9'){Flag_INVALID = SET;Flag_SYNErr = RESET;break;} Ptr++;} 
                 
                 if(Flag_INVALID == RESET)
                 {
                    CC_Bits = 4;
                    Flag_SYNErr = RESET;
                    Flag_OK = SET;
                    memcpy(&Vehicle.Master_No[GP_Counter][0],loc_buffer,15);
                    
                 }
                }
              else 
              {
                Flag_INVALID = SET;
                Flag_SYNErr = RESET;
              }
            }
           }
          else 
          {
            Flag_SYNErr = SET; 
            Flag_INVALID = RESET;
            Flag_OK = RESET;
          }
        }
        
        goto END_FUNC; 
       } 
      
  /*************************************** SETST ********************************/ //Set the Emergency state detection & tamper detection timeouts

     else if(Ptr = strstr((char*)Config_Buffer,"ST "))                   
       { 
        Flag_SYNErr   = SET;
        Flag_OK       = RESET;
        Flag_INVALID  = RESET;
        Ptr += 3;
         if(*Ptr == 'S')                                                        // EMERGENCY STATE DETECTION 
         {
           if(*(Ptr+1) ==':')
           {
             Flag_SYNErr   = RESET;
             Ptr += 2;
             if(*Ptr == ' ')Flag_INVALID  = SET;
             else if(atoi(Ptr) < 60001 && atoi(Ptr) > 49)EMG_BP_FREQ = atoi(Ptr);  
             else Flag_INVALID  = SET;
           }
           else {Flag_SYNErr   = SET; goto END_FUNC;}
         }
         
         if(Ptr = strstr(Ptr,"T")) 
         {
           Flag_SYNErr   = SET;
           Ptr++;
           if(*Ptr == ':')
           {
             Flag_SYNErr = RESET;
             Ptr++;
             if(*Ptr == ' ')Flag_INVALID  = SET;
             else if(atoi(Ptr) < 60001 && atoi(Ptr) > 49)
             {
               EMG_WC_Timeout = atoi(Ptr);  
             }
             else Flag_INVALID  = SET;
           }                                                                    // EMERGENCY TAMPER DETECTION
           else {Flag_SYNErr   = SET; goto END_FUNC;}
         }
         
         if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET))
           { 
             CC_Bits = 31;
             Flag_OK = SET;
           }
         goto END_FUNC;
       }
       
  /************************************* SETVEHID *******************************/   // SET THE VEHICLE REGISTRATION NUMBER 
      else if(Ptr = strstr((char*)Config_Buffer,"VEHID "))
         {
           Flag_SYNErr = RESET;
           Ptr += 6;SPtr = Ptr;
            //if(Ptr = strstr(Ptr,"\r"))
           if(strstr(Ptr,"\r") > strstr(Ptr,"\n"))
           {
              Ptr = strstr(Ptr,"\n");
           }
           else 
           {
             Ptr = strstr(Ptr,"\r");
           }
           if(Ptr)
           {
            memset(loc_buffer,0,20);           
            if(((Ptr-SPtr) < 17) && (Ptr > SPtr))
              {
               strncpy(loc_buffer,SPtr,Ptr-SPtr); 
               Ptr = &loc_buffer[0];
               
               CC_Bits = 6;
               memset(Vehicle.VRN,0,17);
               memcpy(&Vehicle.VRN[0],loc_buffer,strlen(loc_buffer));
               Flag_OK = SET;
              }
            else 
            {
              Flag_INVALID = SET;Flag_SYNErr = RESET;
            }
          }
           goto END_FUNC;
         }     
       
  /****************** SETDOP ***************************************************/
       else if(Ptr = strstr((char*)Config_Buffer,"DOP "))
         {
           Flag_INVALID = RESET;
           Flag_SYNErr  = RESET;
           Flag_OK      = RESET;
           
           Ptr += 4;
           if(*(Ptr + 1) == ',')  
           {
             if((*(Ptr + 3) == '\r') || (*(Ptr + 3) == '\n'))
             {
               if((*Ptr == '1') && (*(Ptr+2) == '1'))                                   // 0-> low = gnd = op start
               {
                 OP1_STOP;
                 Vehicle.DOUT &=0xFE; 
                 DO_STATUS = Vehicle.DOUT;
                 Flag_INVALID = RESET;
               }
               else if((*Ptr == '1') && (*(Ptr+2) == '0'))
               {
                 OP1_START;
                 Vehicle.DOUT |=0x01;
                 DO_STATUS = Vehicle.DOUT;
                 Flag_INVALID = RESET;   
               }
               else if((*Ptr == '2') && (*(Ptr+2) == '1'))
               {
                 OP2_STOP;
                 Vehicle.DOUT &=0xFD; 
                 DO_STATUS = Vehicle.DOUT;
                 Flag_INVALID = RESET; 
               }
               else if((*Ptr == '2') && (*(Ptr+2) == '0'))
               {
                 OP2_START;
                 Vehicle.DOUT |=0x02; 
                 DO_STATUS = Vehicle.DOUT;
                 Flag_INVALID = RESET;  
               }
               else 
               {
                 Flag_INVALID = SET;Flag_SYNErr = RESET; 
               }
             }
           else 
             {
               Flag_INVALID = SET;Flag_SYNErr = RESET; 
             }
           
           }
           else 
           {
              Flag_SYNErr  = SET; 
              Flag_INVALID = RESET;
              Flag_OK      = RESET;
            }
           
           if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET))
             { 
               CC_Bits = 7;
               Flag_OK = SET;
             }  
           
           goto END_FUNC;
           }      
         
         
  /***************************** SETCP **************************************/     // SET THE CUSTOM APN 
   
       else if(Ptr = strstr((char*)Config_Buffer,"CP "))
         {
           Flag_SYNErr = SET;
           Flag_INVALID = RESET;
           Flag_OK = RESET;
           
           Ptr += 3;
           if(*Ptr == 'P') 
           {
             Ptr++;
             if(*Ptr == ':')
             {
               Flag_SYNErr = RESET;
               Ptr++;
               if(Ptr = strstr(Ptr,"TCP"))Flag_INVALID = RESET;
               else Flag_INVALID = SET;
             }
           }
           
           if(Ptr = strstr(Ptr,"A"))
           {
             Flag_SYNErr = SET;
             Ptr++;
              if(*Ptr == ':')
              {
                 Flag_SYNErr = RESET;
                 Ptr++;
                 if(strlen(Ptr) > 32)
                 {
                   Flag_INVALID = SET;
                 }
                 else 
                 {
                   SPtr = Ptr;
                   if(SPtr = strchr(Ptr,' '))
                   {
                     Flag_INVALID = SET;
                   }
                   if(Flag_INVALID == RESET)
                   {
                     for(GP_Counter = 0; GP_Counter < 32;GP_Counter++,Ptr++)
                     {
                        if(*Ptr == '\r' || *Ptr == 0x0d || *Ptr == '\n' ){GPRSData.SET_APN[GP_Counter] = 0;Flag_INVALID = RESET;break;}
                        else 
                        {
                          GPRSData.SET_APN[GP_Counter] = *Ptr;
                          
                          Flag_APNSet = RESET; 
                          Flag_MODULE_M66_RST = SET;                                // Initialize
                        }
                      }
                   }
                 }
              }
           }
           
             if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET))
             { 
               CC_Bits = 8;
               Flag_OK = SET;
             } 
           goto END_FUNC;
         }    
         
  /***************************** SETUI **************************************/    // SET THE UPDATE INTERVALS      
      
           else if(Ptr = strstr((char*)Config_Buffer,"UI "))
             { 
               
               Flag_SYNErr   = SET;
               
               Ptr += 3;
               if((*Ptr == 'A')|| (*Ptr == 'O')|| (*Ptr == 'H') || (*Ptr == 'S') || (*Ptr == 'E') || (*Ptr == 'T') || (*Ptr == 'I') || (*Ptr == 'C'))
               {
                 if(*(Ptr+1)== ':')
                 {
                     Flag_SYNErr   = RESET;
                     if(SPtr = strstr(Ptr,"A"))
                     {
                        SPtr++;
                        if(*SPtr == ':')
                        {
//                          if(Protocol == DIMTS_PC)CC_Bits = 9;
                          SPtr++; 
                          if(*SPtr == ' ')Flag_INVALID  = SET;
                          else if((atoi(SPtr) > 3600) || (atoi(SPtr) < 5)){Flag_INVALID  = SET;Flag_SYNErr = RESET;}
                          else Active_Time = atoi(SPtr);
                        }
                        else Flag_SYNErr   = SET;
                      }
                     if(SPtr = strstr(Ptr,"O"))
                     {
                        SPtr++;
                        if(*SPtr == ':')
                        {
//                           if(Protocol == DIMTS_PC)CC_Bits = 10;
                          SPtr++; 
                          if(*SPtr == ' ')Flag_INVALID  = SET;
                          else if((atoi(SPtr) > 3600) || (atoi(SPtr) < 5)){Flag_INVALID  = SET;Flag_SYNErr = RESET;}
                          else StandBy_Time = atoi(SPtr);      
                        }
                        else Flag_SYNErr   = SET;
                     }
                     if(SPtr = strstr(Ptr,"H"))
                     {
                       SPtr++;
                       if(*SPtr == ':')
                       {
                        SPtr++; 
//                        if(Protocol == DIMTS_PC)CC_Bits = 11;
                        if(*SPtr == ' ')Flag_INVALID  = SET;
                        else if((atoi(SPtr) > 3600) || (atoi(SPtr) < 5)){Flag_INVALID  = SET;Flag_SYNErr = RESET;}
                        else HLTH_FRQ = atoi(SPtr);                                                       // HEALTH UPDATE INTERVAL    
                       }
                       else Flag_SYNErr   = SET;
                       
                     }
                     if(SPtr = strstr(Ptr,"S"))
                     {
                       SPtr++;
                       if(*SPtr == ':')
                       {
                        SPtr++; 
                        if(*SPtr == ' ')Flag_INVALID  = SET;
                        else if((atoi(SPtr) > 3600) || (atoi(SPtr) < 5)){Flag_INVALID  = SET;Flag_SYNErr = RESET;}
                        else StopMode_Time = atoi(SPtr); 
                       }
                       else Flag_SYNErr   = SET;
                     }
                    if(SPtr = strstr(Ptr,"E"))
                     {
                       SPtr++;
                       if(*SPtr == ':')
                       {
                        SPtr++; 
//                         if(Protocol == DIMTS_PC)CC_Bits = 26;
                        if(*SPtr == ' ')Flag_INVALID  = SET;
                        else if((atoi(SPtr) > 3600) || (atoi(SPtr) < 5)){Flag_INVALID  = SET;Flag_SYNErr = RESET;}
                        else ES_Time = atoi(SPtr);                                                   // EMERGENCY UPDATE INTERVAL
                       }
                       else Flag_SYNErr   = SET;
                     }
                     
                     if(SPtr = strstr(Ptr,"T"))
                     {
                       SPtr++;
                       if(*SPtr == ':')
                       {
                        SPtr++; 
                        if(*SPtr == ' ')Flag_INVALID  = SET;
                        else if((atoi(SPtr) > 3600)){Flag_INVALID  = SET;Flag_SYNErr = RESET;}
                        else Time2Sleep = atoi(SPtr);                                           // TIME TO ENTER INTO SLEEPMODE  AFTER IGNITION OFF
                       }
                       else Flag_SYNErr   = SET;
                     }
                     
                     if(SPtr = strstr(Ptr,"I"))
                     {
                       SPtr++;
                       if(*SPtr == ':')
                       {
                        SPtr++; 
                        if(*SPtr == ' ')Flag_INVALID  = SET;
                        else if((atoi(SPtr) > 3600) || (atoi(SPtr) < 5)){Flag_INVALID  = SET;Flag_SYNErr = RESET;}
                        else OVS_DeadTime = atoi(SPtr);                                            // Time to wait for generating over speed alert after device overspeeds
                       }
                       else Flag_SYNErr   = SET;
                     }
                     if(SPtr = strstr(Ptr,"C:"))
                     {
                         SPtr++;
                         if(*SPtr == ':')
                         {
                           SPtr++; 
                           if(*SPtr == ' ')Flag_INVALID  = SET;
                           else if((atoi(SPtr) > 3600) || (atoi(SPtr) < 5)){Flag_INVALID  = SET;Flag_SYNErr = RESET;}
                           else TER_HitTime = atoi(SPtr);
                         }
                         else Flag_SYNErr   = SET;
                     }
                   
                 }
               } 
               
               if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET))
                 { 
//                   if(Protocol != DIMTS_PC)CC_Bits = 9;
                   Flag_OK = SET;
                 } 
               goto END_FUNC;
             }        
         
     /***************************** SETTD **************************************/    // SET THE THRESHOLD LEVEL

            else if(Ptr = strstr((char*)Config_Buffer,"TD "))
             { 
               Flag_SYNErr = SET;
               Ptr += 3;
               if(((*Ptr == 'L')&&(*(Ptr+1) == 'B')) || ((*Ptr == 'H')&&(*(Ptr+1) == 'A')) || ((*Ptr == 'H')&&(*(Ptr+1) == 'B')) || ((*Ptr == 'R')&&(*(Ptr+1) == 'T')) || ((*Ptr == 'S')&&(*(Ptr+1) == 'L')) || ((*Ptr == 'W')&&(*(Ptr+1) == 'K')) || ((*Ptr == 'I') && (*(Ptr+1) == 'D'))) 
               {
                 if(*(Ptr+2)== ':')
                 {
                  Flag_SYNErr = RESET;
                  if(SPtr = strstr(Ptr,"LB"))
                    {
                      SPtr += 2; 
                      if(*SPtr == ':')
                      {
                        SPtr++;
                        if(*SPtr == ' ')Flag_INVALID  = SET;
                        else if((atoi(SPtr) > 85) || (atoi(SPtr) < 5) || (*SPtr == ' ')){Flag_INVALID  = SET;}
                        else IBL = atoi(SPtr);                                                // ACTIVE UPDATE INTERVAL     
                      } 
                      else Flag_SYNErr = SET;
                    }
                  
                   if(SPtr = strstr(Ptr,"HA"))
                    {
                      SPtr += 2; 
                      if(*SPtr == ':')
                      {
                        SPtr++; 
//                        if(Protocol == DIMTS_PC)CC_Bits = 40;
                        if(*SPtr == ' ')Flag_INVALID  = SET;
                        else if((atof(SPtr) > 3.0) || (atof(SPtr) < 0.1) || (*SPtr == ' ')){Flag_INVALID  = SET;}
                        else HA = atof(SPtr);                                                // ACTIVE UPDATE INTERVAL    
                      } 
                      else Flag_SYNErr = SET;
                    }
                  
                   if(SPtr = strstr(Ptr,"HB"))
                    {
                      SPtr += 2; 
                      if(*SPtr == ':')
                      { 
                        SPtr++;
//                        if(Protocol == DIMTS_PC)CC_Bits = 13;
                        if(*SPtr == ' ')Flag_INVALID  = SET;
                        else if((atof(SPtr) > 3.0) || (atof(SPtr) < 0.1) || (*SPtr == ' ')){Flag_INVALID  = SET;}
                        else HB = atof(SPtr);  
                      } 
                      else Flag_SYNErr = SET;      
                    }
         
                  if(SPtr = strstr(Ptr,"RT"))
                    {
                      SPtr += 2; 
                      if(*SPtr == ':')
                      { 
                        SPtr++;
//                        if(Protocol == DIMTS_PC)CC_Bits = 14;
                        if(*SPtr == ' ')Flag_INVALID  = SET;
                        else if((atoi(SPtr) > 360) || (atoi(SPtr) < 10) || (*SPtr == ' ')){Flag_INVALID  = SET;}
                        else RT = atoi(SPtr);     
                      }
                     else Flag_SYNErr = SET;          
                    }
                  
                   if(SPtr = strstr(Ptr,"SL"))
                    {
                      SPtr += 2;
                      if(*SPtr == ':')
                      {
                        SPtr++; 
//                        if(Protocol == DIMTS_PC)CC_Bits = 15;
                        if(*SPtr == ' ')Flag_INVALID  = SET;
                        else if((atoi(SPtr) > 220) || (atoi(SPtr) < 10) || (*SPtr == ' ')){Flag_INVALID  = SET;}
                        else Speed_Limit = atoi(SPtr); 
                      }
                      else Flag_SYNErr = SET; 
                    }
                   
                  if(SPtr = strstr(Ptr,"WK"))
                    {
                      SPtr += 2;
                      if(*SPtr == ':')
                      {
                        SPtr++;  
                        if(*SPtr == ' ')Flag_INVALID  = SET;
                        else if((atof(SPtr) > 7.9) || (atof(SPtr) < 0.2)  || (*SPtr == ' ')){Flag_INVALID  = SET;}
                        else 
                        {
                          Accel_WK_Thrs = atof(SPtr);                                                // ACTIVE UPDATE INTERVAL          
                        
                          if(Accel_WK_Thrs < 1.0)LIS3DH_WriteReg(0x5B,0x01); //0x02 //wake up threshold
                          else if(Accel_WK_Thrs > 5.0)LIS3DH_WriteReg(0x5B,0x05); //0x02 //wake up threshold
                          else LIS3DH_WriteReg(0x5B,(int)(Accel_WK_Thrs)); //0x02 //wake up threshold
                        }
                      }
                      else Flag_SYNErr = SET;
                    }
                   
                  if(SPtr = strstr(Ptr,"ID"))
                    {
                      SPtr += 2;
                      if(*SPtr == ':')
                      {
                        SPtr++;
                        if(*SPtr == ' ')Flag_INVALID  = SET;
                        else if((atoi(SPtr) > 60) || (atoi(SPtr) < 1) || (*SPtr == ' ')){Flag_INVALID  = SET;}
                        else IDL_Time = atoi(SPtr);                                                // IDLE TIME IN MINUTES  
                      }
                      else Flag_SYNErr = SET;
                    }
                  }
                 
               } 
              
               if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET))
                 { 
                   if(Protocol == BSNL_MH)
                   {
                     if(strstr(Ptr,"SL"))CC_Bits = 5;
                     else CC_Bits = 32;
                   }
//                   else if(Protocol != DIMTS_PC) CC_Bits = 10;
                   
                   Flag_OK = SET;
                 }     
               goto END_FUNC;
             }    
   /************************* SETPWD *******************************************/
         
   else if(Ptr = strstr((char*)Config_Buffer,"PWD "))
   {
       Ptr += 4;
       memset(loc_buffer,0,12);
       for(GP_Counter = 0; GP_Counter < 11;)
       {
         loc_buffer[GP_Counter] = *Ptr;
         Ptr++;
         GP_Counter++;
         if((*Ptr == 0) || (*Ptr == '\r') || (*Ptr == '\n'))break;
       }
       if((GP_Counter < 3) || (GP_Counter > 10)){Flag_INVALID = SET;Flag_SYNErr = RESET;}
       else 
       {
         memset(SER_PWD,0,12);
         strcpy(SER_PWD,loc_buffer);
         Flag_OK = SET;
       }       
   }
         /*---------------  ONLY SERIAL -------------*/
  /************************* SETUSN *******************************************/
  else if(Ptr = strstr((char*)Config_Buffer,"USN "))
  {
       Ptr += 4;
       memset(loc_buffer,0,12);
       for(GP_Counter = 0; GP_Counter < 11;)
       {
         loc_buffer[GP_Counter] = *Ptr;
         Ptr++;
         GP_Counter++;
         if((*Ptr == 0) || (*Ptr == '\r') || (*Ptr == '\n'))break;
       }
       if((GP_Counter < 3) || (GP_Counter > 10)){Flag_INVALID = SET;Flag_SYNErr = RESET;}
       else 
       {
         memset(SER_USN,0,12);
         strcpy(SER_USN,loc_buffer);
         Flag_OK = SET;
       }       
  }       
  /************************** SETEIP *****************************************/    // ENABLE/DISABLE PRIMARY/SECONDARY/TERTIARY SERVER        
    else if(Ptr = strstr((char*)Config_Buffer,"EIP "))
    {
       Flag_SYNErr = SET;
       Ptr += 4;
       if((*(Ptr+1) == ':') && ((*(Ptr+3) == '\r') || (*(Ptr+3) == '\n')))
       {
         Flag_SYNErr = RESET;
         if(*Ptr == 'P')  
         {
           if(*(Ptr+2) == '1')     
           {
             if((SRVR_IP[MAIN][0] != 0) && (SRVR_IP[MAIN][0] != ' ') && (SRVR_Port[MAIN] > 0))Flag_MAINServer = SET;
             else Flag_INVALID = SET;
           }
           else if(*(Ptr+2) == '0')Flag_MAINServer = RESET;
           else Flag_INVALID = SET;
         }
        else if(*Ptr == 'S') 
         {
            if(*(Ptr+2) == '1')     
            {
              if((SRVR_IP[EMR][0] != 0) && (SRVR_IP[EMR][0] != ' ') && (SRVR_Port[EMR] > 0))Flag_EMRServer = SET;
              else Flag_INVALID = SET;
            }
            else if(*(Ptr+2) == '0')Flag_EMRServer = RESET;
            else Flag_INVALID = SET;
         }
        else if(*Ptr == 'T') 
         {
            if(*(Ptr+2) == '1')     
            {
               if((SRVR_IP[TER][0] != 0) && (SRVR_IP[TER][0] != ' ') && (SRVR_Port[TER] > 0))Flag_TERServer = SET;
               else Flag_INVALID = SET;
            }
            else if(*(Ptr+2) == '0')Flag_TERServer = RESET;
            else Flag_INVALID = SET;
         }
        else 
         {
           Flag_SYNErr  = SET; 
           Flag_INVALID = RESET;
           Flag_OK      = RESET;
         }
       } 
       else 
         {
           Flag_SYNErr  = SET; 
           Flag_INVALID = RESET;
           Flag_OK      = RESET;
         }
         
       if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET))
         { 
           CC_Bits = 33;
           Flag_OK = SET;
         }  
       goto END_FUNC;
     }
   /***************** SETCLRSOS **********************************************/    // CLR SOS FROM TERTIARY SERVER
    
   else if(Ptr = strstr((char*)Config_Buffer,"CLRSOS "))
     {
       Ptr += 7;
       if(((*Ptr == '0') || (*Ptr == '1')) && ((*(Ptr+1) == '\r') || (*(Ptr+1) == '\n')))
       {
         if(*Ptr == '0')Flag_STOPMSG = RESET;
         else Flag_STOPMSG = SET;
         CC_Bits = 12;
         Flag_OK = SET;
       }
       else 
       {
         Flag_INVALID = SET;Flag_SYNErr = RESET;
       }
        goto END_FUNC;
     }     
         
   /*********************** SETGEO **********************************************/

     else if(Ptr = strstr((char*)Config_Buffer,"GEO "))
        {
           //Flag_SYNErr = RESET;
           Ptr += 4;
           SPtr = Ptr;
           
           if((*Ptr >= '0') && (*Ptr <= '9'))                                   // VALID ROUTE ID 
           {
             if(*(Ptr+1) == ',')
             {
               if((*(Ptr+2) >= '0') && (*(Ptr+2) <= '9'))                       // VALID FENCE ID 
               {
                 if(*(Ptr+3) == ',')
                 {
                   if(((atof(Ptr+4)) > -91)  && ((atof(Ptr+4)) < 91)) 
                   {
                      Ptr += 4;
                      if(Ptr = strstr(Ptr,","))
                      {
                        Ptr++;
                         if(((atof(Ptr)) > -181)  && ((atof(Ptr)) < 181)) 
                         {
                            
                           GF[*SPtr - 48].ID = *(SPtr) - 48;
                           GF[*SPtr - 48].LAT[*(SPtr+2) - 48] = atof(SPtr + 4);
                           GF[*SPtr - 48].LON[*(SPtr+2) - 48] = atof(Ptr);
                           
                            
                             CC_Bits = 13;
                             Flag_SYNErr = RESET;
                             Flag_OK = SET;
                            
                         }
                         else {Flag_INVALID = SET;Flag_SYNErr = RESET; }
                      }
                      else 
                       {
                         Flag_SYNErr  = SET; 
                         Flag_INVALID = RESET;
                         Flag_OK      = RESET;
                         
                        }
                   }
                   else{Flag_INVALID = SET;Flag_SYNErr = RESET;}
                 }
                 else 
                 {
                   Flag_SYNErr  = SET; 
                   Flag_INVALID = RESET;
                   Flag_OK      = RESET;
                 }
               }
               else Flag_INVALID = SET;
             }
             else 
             {
               Flag_SYNErr  = SET; 
               Flag_INVALID = RESET;
               Flag_OK      = RESET;

             }
           }
            else 
            {Flag_INVALID = SET;Flag_SYNErr = RESET;}
            goto END_FUNC;             
        }       
           


      // SERVER IP 1
     else if(Ptr = strstr((char*)Config_Buffer,"IP1-"))
       {
         
         Ptr += 4;
         SPtr = Ptr;
         for(GP_Counter = 0; GP_Counter < 51;GP_Counter++,Ptr++)
         {
           if((*Ptr == ',') || (*Ptr == '\r') || (*Ptr == '\n'))
           {
             Flag_INVALID = RESET;Flag_SYNErr = RESET;Flag_OK = RESET;
             break;
           }
           else 
            {
               if(*Ptr == ' ')
               {
                 Flag_INVALID = SET;
                 Flag_SYNErr = RESET;
                 Flag_OK = RESET;
                 break;
               }
            }
         } 
         
         if(GP_Counter > 49)Flag_INVALID = SET;
         if(GP_Counter < 4)
         {
           Flag_INVALID = SET;
           Flag_SYNErr = RESET;
           Flag_OK = RESET;
         }
        
        
        if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET) && (GP_Counter > 3))
        {
         Ptr = SPtr;
         memset(&SRVR_IP[MAIN][0],0,50);
         for(GP_Counter = 0; GP_Counter < 50;GP_Counter++,Ptr++)
         {
           if((*Ptr == ',') || (*Ptr == '\r') || (*Ptr == '\n')){SRVR_IP[MAIN][GP_Counter] = 0;break;}
            else 
            {
               SRVR_IP[MAIN][GP_Counter] = *Ptr;
            }
         }  
         Flag_OK = SET; 
           // IF CHANGED CLOSE CONNECTION
          Flag_TCPConnect[MAIN] = RESET;Modem_PutString("AT+QICLOSE=0"); 
         if(Flag_SerialConfig == RESET)WAIT_MODEM_RESP(10);
        }
       goto END_FUNC;
       }   

       // SERVER PORT 1
     else if(Ptr = strstr((char*)Config_Buffer,"PORT1-"))
       {
        
         Ptr += 6;
         if(atoi(Ptr) < 65536)
         {
           SRVR_Port[MAIN] = atoi(Ptr);
           Flag_OK = SET;
         }
       else 
       {
         Flag_INVALID = SET;
       }
         
         
       // IF CHANGED CLOSE CONNECTION
        Flag_TCPConnect[MAIN] = RESET;Modem_PutString("AT+QICLOSE=0"); 
       if(Flag_SerialConfig == RESET)WAIT_MODEM_RESP(10);
       goto END_FUNC;
       }
       // SERVER IP 2
      else if(Ptr = strstr((char*)Config_Buffer,"IP2-"))
       {
         
         Ptr += 4;
         SPtr = Ptr;
         for(GP_Counter = 0; GP_Counter < 51;GP_Counter++,Ptr++)
         {
           if((*Ptr == ',') || (*Ptr == '\r') || (*Ptr == '\n'))
           {
             Flag_INVALID = RESET;Flag_SYNErr = RESET;Flag_OK = RESET;
             break;
           }
           else 
            {
               if(*Ptr == ' ')
               {
                 Flag_INVALID = SET;
                 Flag_SYNErr = RESET;
                 Flag_OK = RESET;
                 break;
               }
            }
         } 
         
         if(GP_Counter > 49)Flag_INVALID = SET;
         
         if(GP_Counter < 4)
         {
           Flag_INVALID = SET;
           Flag_SYNErr = RESET;
           Flag_OK = RESET;
         }
        
        
        if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET) && (GP_Counter > 3))
        {
         Ptr = SPtr;
         memset(&SRVR_IP[EMR][0],0,50);
         for(GP_Counter = 0; GP_Counter < 50;GP_Counter++,Ptr++)
         {
           if((*Ptr == ',') || (*Ptr == '\r') || (*Ptr == '\n')){SRVR_IP[EMR][GP_Counter] = 0;break;}
            else 
            {
               SRVR_IP[EMR][GP_Counter] = *Ptr;
            }
         }  
         Flag_OK = SET;
          Flag_TCPConnect[EMR] = RESET;Modem_PutString("AT+QICLOSE=2"); 
         if(Flag_SerialConfig == RESET)WAIT_MODEM_RESP(10);  
        }
        goto END_FUNC;
       }      

       // SERVER PORT 2
     else if(Ptr = strstr((char*)Config_Buffer,"PORT2-"))
       {
         
         Ptr += 6;
         if(atoi(Ptr) < 65536)
         {
           SRVR_Port[EMR] = atoi(Ptr);
           Flag_OK = SET;
         }
        else 
        {
          Flag_INVALID = SET;
        }
       // IF CHANGED CLOSE CONNECTION
          Flag_TCPConnect[EMR] = RESET;Modem_PutString("AT+QICLOSE=2"); 
         if(Flag_SerialConfig == RESET)WAIT_MODEM_RESP(10);
         goto END_FUNC;
       }
       // SERVER IP 3
     else if(Ptr = strstr((char*)Config_Buffer,"IP3-"))
       {
         
         Ptr += 4;
         SPtr = Ptr;
         for(GP_Counter = 0; GP_Counter < 51;GP_Counter++,Ptr++)
         {
           if((*Ptr == ',') || (*Ptr == '\r') || (*Ptr == '\n'))
           {
             Flag_INVALID = RESET;Flag_SYNErr = RESET;Flag_OK = RESET;
             break;
           }
           else 
            {
               if(*Ptr == ' ')
               {
                 Flag_INVALID = SET;
                 Flag_SYNErr = RESET;
                 Flag_OK = RESET;
                 break;
               }
            }
         } 
         
         if(GP_Counter > 49)Flag_INVALID = SET;
         
         if(GP_Counter < 4)
         {
           Flag_INVALID = SET;
           Flag_SYNErr = RESET;
           Flag_OK = RESET;
         }
        
        
        if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET) && (GP_Counter > 3))
        {
         Ptr = SPtr;
         memset(&SRVR_IP[TER][0],0,50);
         for(GP_Counter = 0; GP_Counter < 50;GP_Counter++,Ptr++)
         {
           if((*Ptr == ',') || (*Ptr == '\r') || (*Ptr == '\n')){SRVR_IP[TER][GP_Counter] = 0;break;}
            else 
            {
               SRVR_IP[TER][GP_Counter] = *Ptr;
            }
         }  
         Flag_OK = SET;
          Flag_TCPConnect[TER] = RESET;Modem_PutString("AT+QICLOSE=1"); 
         if(Flag_SerialConfig == RESET)WAIT_MODEM_RESP(10);
        }
        goto END_FUNC;
       }

      // SERVER PORT 3
    else if(Ptr = strstr((char*)Config_Buffer,"PORT3-"))
       {
         
         Ptr += 6;
         if(atoi(Ptr) < 65536)
         {
           SRVR_Port[TER] = atoi(Ptr);
           Flag_OK = SET;
         }
         else 
         {
           Flag_INVALID = SET;
         }
       // IF CHANGED CLOSE CONNECTION
       Flag_TCPConnect[TER] = RESET;Modem_PutString("AT+QICLOSE=1"); 
       if(Flag_SerialConfig == RESET)WAIT_MODEM_RESP(10);
       goto END_FUNC;
       }
   
    else if(Ptr = strstr((char*)Config_Buffer,"TT-"))
    {
       CC_Bits = 24;
       Flag_INVALID = RESET;
       Flag_SYNErr = RESET;
       Flag_OK = RESET;
       Ptr += 3;
       if((atoi(Ptr) > 300) || (atoi(Ptr) < 10))
        {
           Flag_INVALID = SET;
        }
        else 
        {
          Trans_Time = atoi(Ptr);
          Flag_OK = SET;
          CC_Bits = 24;
        }
       goto END_FUNC;
    }
       
     // NEW PASSWORD 
    else if(Ptr = strstr((char*)Config_Buffer,"PWD-"))
            {
              Flag_INVALID = RESET;
              Flag_OK = RESET;
              Ptr += 4;
              SPtr = Ptr;
              if((Ptr = strchr(SPtr,',')) ||(Ptr = strchr(SPtr,'\r')) || (Ptr = strchr(SPtr,'\n')))
              {
                if(((Ptr - SPtr) < 5) && (Ptr > SPtr))
                {
                  Ptr = SPtr;
                  for(GP_Counter = 0; GP_Counter < 4;GP_Counter++,Ptr++) 
                  {
                      if((*Ptr == ',') || (*Ptr == '\r') || (*Ptr == '\n'))break;
                      if(((*Ptr >= 'A') && (*Ptr <= 'Z')) || ((*Ptr >= 'a') && (*Ptr <= 'z'))|| ((*Ptr >= '0') && (*Ptr <= '9')));
                      else 
                      {
                        Flag_INVALID = SET; break;
                      }
                  }
                }
                else Flag_INVALID = SET;
              }
            if(GP_Counter < 2)
              {
                  Flag_INVALID = SET;
              }
            else if(Flag_INVALID == RESET)  
            {
            memset(PWD_IN,0,sizeof(PWD_IN));
            for(GP_Counter = 0; GP_Counter < 4;GP_Counter++,SPtr++) 
              {
                if((*SPtr == ',') || (*SPtr == '\r') || (*SPtr == '\n') || (*SPtr == '\0')){PWD_IN[GP_Counter] = 0;break;}
                else 
                {
                    PWD_IN[GP_Counter] = *SPtr;
                 }
              }
            
              Flag_OK = SET;
            }
          
       goto END_FUNC;
     }

      
      /*----------- NOT CONFIGURABLE -------------------------------------------
       // VENDOR HEADER 
       if(Ptr = strstr((char*)Config_Buffer,"HDR-"))
       {Ptr += 4;SPtr = Ptr;Ptr = strstr(Ptr,",");if(((Ptr-SPtr) < 5) && (Ptr > 0)){memset(Vehicle.HDR,0,4);strncpy(Vehicle.HDR,SPtr,(Ptr-SPtr));}}
      
      // VENDOR ID   
       if(Ptr = strstr((char*)Config_Buffer,"VID-"))
       {Ptr += 4;SPtr = Ptr;Ptr = strstr(Ptr,",");if(((Ptr-SPtr) < 5) && (Ptr > 0)){memset(Vehicle.VID,0,4);strncpy(Vehicle.VID,SPtr,(Ptr-SPtr));}}
      ------------------------------------------------------------------------*/
      
   
       
     else if(Ptr = strstr((char*)Config_Buffer,"MEMS-E")){Flag_MEMS_ENB = SET; Flag_OK = SET; CC_Bits = 21;goto END_FUNC;}
     else if(Ptr = strstr((char*)Config_Buffer,"MEMS-D")){Flag_MEMS_ENB = RESET; Flag_OK = SET; CC_Bits = 21;goto END_FUNC;}
       
       // SIM PROFILE SWAPPING REQUEST 
     else if(Ptr = strstr((char*)Config_Buffer,"SP-"))                            //Sim Profile
        {
          CC_Bits = 25;
          Ptr += 3; 
          SP_REQ = *Ptr-48;
          if(SP_REQ == 0 || SP_REQ == 1 || SP_REQ == 2 /* || SP_REQ == 3*/)
          {
            Flag_SWAP = SET;
            Flag_OK = SET;
          }
          else 
          {
            Flag_INVALID = SET;
          }
          goto END_FUNC;
        }
           // SIM SWAPPING ENABLE DISBALE 
     else if(Ptr = strstr((char*)Config_Buffer,"SWAP-"))                              //SWAPPING  
        {
          Flag_INVALID = RESET;
          Flag_SYNErr = RESET;
          Flag_OK = RESET;
          CC_Bits=20;
          Ptr += 5; 
          if(*Ptr == '1' || *Ptr == '0')
          {
            if(*Ptr == '1')Flag_SWAP_ENB = SET;
            else Flag_SWAP_ENB = RESET;
          }
          else
          {
            Flag_INVALID = SET;
          }
           
          if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET))
           {
             Flag_OK = SET;
           }
           goto END_FUNC;
        } 
     else if(Ptr = strstr((char*)Config_Buffer,"SAT-"))                            //Sleep Again Time  
        {
          CC_Bits = 23;
          Flag_INVALID = RESET;
          Flag_SYNErr = RESET;
          Flag_OK = RESET;
          Ptr += 4; 
          if(*Ptr >= '0' || *Ptr <= '9')
          {
            if((atoi(Ptr) > 60) && (atoi(Ptr) < 601))
            {
             SleepAgainTime = atoi(Ptr);
            }
            else Flag_INVALID = SET;
          }
          else
          {
            Flag_INVALID = SET;
          }
           
          if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET))
           {
             Flag_OK = SET;
           }
           goto END_FUNC;
        }
        else if(Ptr = strstr((char*)Config_Buffer,"EBL-"))                      // EBL 
        {
          CC_Bits = 22;
          Flag_INVALID = RESET;
          Flag_SYNErr = RESET;
          Flag_OK = RESET;
          Ptr += 4; 
          if(*Ptr >= '0' || *Ptr <= '9')
          {
            if((atoi(Ptr) > 4) && (atoi(Ptr) < 51))
            {
             EBL = atoi(Ptr);
             Flag_Check_EXT_PWR = SET;
            }
            else Flag_INVALID = SET;
          }
          else
          {
            Flag_INVALID = SET;
          }
           
          if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET))
           {
             Flag_OK = SET;
           }
           goto END_FUNC;
        }
        
        else if(Ptr = strstr((char*)Config_Buffer,"DSF-"))                      // DeepSleepFreq 
        {
          Flag_INVALID = RESET;
          Flag_SYNErr = RESET;
          Flag_OK = RESET;
          Ptr += 4; 
          if(*Ptr >= '0' || *Ptr <= '9')
          {
            if((atoi(Ptr) > 59) && (atoi(Ptr) < 86401))
            {
             DeepSleepFreq = atoi(Ptr);
            }
            else Flag_INVALID = SET;
          }
          else
          {
            Flag_INVALID = SET;
          }
           
          if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET))
           {
             Flag_OK = SET;
           }
           goto END_FUNC;
        }
        
     // DEEP SLEEP FRQ ENABLE DISBALE 
     else if(Ptr = strstr((char*)Config_Buffer,"DSC-"))                              //DSC ENABLE DISABLE  
        {
          Flag_INVALID = RESET;
          Flag_SYNErr = RESET;
          Flag_OK = RESET;
          Ptr += 4; 
          if(*Ptr == '1' || *Ptr == '0')
          {
            if(*Ptr == '1')Flag_DSF_ENB = SET;
            else Flag_DSF_ENB = RESET;
          }
          else
          {
            Flag_INVALID = SET;
          }
           
          if((Flag_INVALID == RESET) && (Flag_SYNErr == RESET))
           {
             Flag_OK = SET;
           }
           goto END_FUNC;
        } 

     else if(Ptr = strstr((char*)Config_Buffer,"ED-"))
     {
       Ptr += 3;
       if(atoi(Ptr) > 7200 || atoi(Ptr) < 60)Flag_INVALID = SET;
       else 
       {
         ED_Time = atoi(Ptr);
         Flag_OK = SET;
         CC_Bits = 16;
       }
       goto END_FUNC;
     }
     else 
     {
       Flag_SYNErr  = SET;
       Flag_INVALID = RESET;
       Flag_OK      = RESET;
     }
    }
  else if(Ptr = strstr((char*)Config_Buffer,"CLR"))
  {
       if(Ptr = strstr(Config_Buffer,"PKT"))
       {
          TCP_BackCnt[MAIN] = 0;
          TCP_BackCnt[TER] = 0;
          EMRGY_BKP_No = 0;
          
          RTC_WriteBackupRegister(RTC_BKP_DR0,(TCP_BackCnt[MAIN] << 16 | TCP_BackCnt[TER]));
                     
          FlashAddress = SPIFLASH_CONFIG;
          memset(loc_buffer,0,50);
          sprintf(loc_buffer,"Backup1-%hu,Backup2-%hu,EMRGY-%hu",TCP_BackCnt[MAIN],TCP_BackCnt[TER],EMRGY_BKP_No);  
             
           if(Flag_SPIOK == SET)
            {
             SPI_FLASH_SectorErase(FlashAddress);
             SPI_FLASH_PageWrite(loc_buffer,FlashAddress,strlen(loc_buffer));
            }
           
           Flag_OK = SET;
           Flag_SKIP = SET;
        }
       else if(Ptr = strstr(Config_Buffer,"MOB "))
       {

         Ptr += 4;
         if((*Ptr > '0') && (*Ptr <= '5'))
         {
            CC_Bits = 4;
            memset(&Vehicle.Master_No[*Ptr - 49][0],0,15);
            sprintf(&Vehicle.Master_No[*Ptr - 49][0],"N.A0000000"); 
            Flag_OK = SET;
            
         }
         else Flag_INVALID = SET;
       }
       else if(Ptr = strstr(Config_Buffer,"MOBALL"))
       {    
          CC_Bits = 4;
          memset(&Vehicle.Master_No[0][0],0,15);
          memset(&Vehicle.Master_No[1][0],0,15);
          memset(&Vehicle.Master_No[2][0],0,15);
          memset(&Vehicle.Master_No[3][0],0,15);
          memset(&Vehicle.Master_No[4][0],0,15);
          
          sprintf(&Vehicle.Master_No[0][0],"N.A0000000");                           // DEFAULT MASTER NUMBER SET TO NONE
          sprintf(&Vehicle.Master_No[1][0],"N.A0000000");                           // DEFAULT MASTER NUMBER SET TO NONE
          sprintf(&Vehicle.Master_No[2][0],"N.A0000000");                           // DEFAULT MASTER NUMBER SET TO NONE
          sprintf(&Vehicle.Master_No[3][0],"N.A0000000");                           // DEFAULT MASTER NUMBER SET TO NONE
          sprintf(&Vehicle.Master_No[4][0],"N.A0000000");                           // DEFAULT MASTER NUMBER SET TO NONE
      
          Flag_OK = SET;
          
       }
       else if(strstr((char*)Config_Buffer,"@CLR#"))
       {
         // CLEAR ODDO
         if(Ptr = strstr((char*)Config_Buffer,"ODDO"))
         {
            Ptr += 4;
            MTR = 0; KM = 0;
            FlashAddress = SPIFLASH_CONFIG_ODO;
            memset(loc_buffer,0,30);
            sprintf(loc_buffer,"KM-%u,MTR-%hu",KM,MTR);  
            if(Flag_SPIOK == SET)
            {
             SPI_FLASH_SectorErase(FlashAddress);
             SPI_FLASH_PageWrite(loc_buffer,FlashAddress,strlen(loc_buffer));
            } 
            Flag_OK = SET;
         }
       }      
       else 
       {
           Flag_SYNErr = SET;
       }
    }   
  /*****************************************************************************/      
  /*---------- GET COMMANDS , ALARM, ALERTS ------------------------------------*/
  else if((strstr((char*)Config_Buffer,"GET")) || (strstr((char*)Config_Buffer,"@GET#")))
  {
     Flag_OK = RESET;
     Flag_INVALID = RESET;
     Flag_SYNErr = RESET;
     Flag_SKIP = SET;
     if(strstr((char*)Config_Buffer,"CONFIG"))Send_SMS(CONFIG,RESET);
     else if(strstr((char*)Config_Buffer,"CONF"))Send_SMS(CONF,RESET);
     else if(strstr((char*)Config_Buffer,"DEBUG"))Send_SMS(DEBUG,RESET);
     else if(Ptr = strstr((char*)Config_Buffer,"IOSTS"))Send_SMS(IOSTATUS,RESET);
     else if(strstr((char*)Config_Buffer,"STS"))Send_SMS(GETSTS,RESET);
     else if(strstr((char*)Config_Buffer,"VEHID"))Send_SMS(GETVID,RESET);
     else if(strstr((char*)Config_Buffer,"LOC"))  Send_SMS(LOCATION,RESET);
     else if(strstr((char*)Config_Buffer,"GPS"))  Send_SMS(GPSDATA,RESET);
     else if(strstr((char*)Config_Buffer,"GPRS")) Send_SMS(GPRSDATA,RESET);
     else if(strstr((char*)Config_Buffer,"INFO")) Send_SMS(INFO,RESET);
     else if(strstr((char*)Config_Buffer,"DFU"))  {Send_SMS (DFU_DETAIL,RESET);}
     else if(Ptr = strstr((char*)Config_Buffer,"MOB "))
         {  
           Ptr += 4;
           if((*(Ptr + 1) == '\r') || (*(Ptr + 1) == '\n'))
           {
             if(*Ptr == '1')      Send_SMS(MOBNUM1,RESET);
             else if (*Ptr == '2')Send_SMS(MOBNUM2,RESET);
             else if (*Ptr == '3')Send_SMS(MOBNUM3,RESET);
             else if (*Ptr == '4')Send_SMS(MOBNUM4,RESET);
             else if (*Ptr == '5')Send_SMS(MOBNUM5,RESET);
             else 
             {
               Send_SMS(SYN_ERR,RESET);
             }
           }
           else Send_SMS(SYN_ERR,RESET);
         }
    else if(Ptr = strstr((char*)Config_Buffer,"VER"))Send_SMS(HW_VER,RESET);
    else if(Ptr = strstr((char*)Config_Buffer,"SMSPKT"))Send_SMS(SMSPKT,RESET);
    else if(Ptr = strstr((char*)Config_Buffer,"FENCE "))
    {
      Ptr += 6;
      if((*Ptr >= '0') && (*Ptr <= '9'))
      {
        R_ID = *Ptr - 48;
        Send_SMS(GEO_FENCE,RESET);
      }
      else Flag_INVALID = SET;
    }
    else if(Ptr = strstr((char*)Config_Buffer,"GEO "))
     {
       Ptr += 4;
       if((*Ptr >= '0') && (*Ptr <= '9'))
       {
         R_ID   = *Ptr - 48;
         Ptr++;
         if(*Ptr == ',')
         {
           Ptr++;
           if((*Ptr >= '0') && (*Ptr <= '9'))
           {
              FNC_ID = *Ptr - 48;
              Send_SMS(GEOFENCE,RESET);
           }
          else 
          {
            Send_SMS(INVALID,RESET);
          } 
         }
         else 
          {
            Send_SMS(SYN_ERR,RESET);
           
          }
       }
       else 
       {
         Send_SMS(INVALID,RESET);
       }
     }
     else if(Ptr = strstr((char*)Config_Buffer,"NUMBER:"))
     {
       Ptr += 7;
       if(*Ptr == '0')Ptr += 1;
       else if(*Ptr == '+')Ptr += 3;
       if((*Ptr > '0') && (*Ptr <= '9'))
       {
          SPtr = Ptr;
          if((Ptr = strstr(Ptr,"\r")) || (Ptr = strstr(Ptr,"\n")) || (Ptr = strstr(Ptr,",")))
              {
                memset(loc_buffer,0,20);           
                 if(((Ptr-SPtr) == 13) || ((Ptr-SPtr) == 10))
                  {
                   strncpy(loc_buffer,SPtr,Ptr-SPtr); 
                   Ptr= &loc_buffer[0];
                   while(*Ptr != '\0'){if(*Ptr < '0' || *Ptr > '9'){Flag_INVALID = SET;Flag_SYNErr = RESET;break;} Ptr++;} 
                   
                   if(Flag_INVALID == RESET)
                   {
                      CC_Bits = 4;
                      Flag_SYNErr = RESET;
                      memcpy(&GPRSData.Mobile_No[0],loc_buffer,15);
                      Flag_GETMNO = SET;
                      Flag_OK = SET;
                   }
                  }
                else 
                {
                  Flag_INVALID = SET;
                  Flag_SYNErr = RESET;
                  Flag_OK = RESET;
                }
              }
       }
       
     }
     else if(Ptr = strstr((char*)Config_Buffer,"HPKT"))
     {
       Send_SMS(HEALTH,RESET);
     }
     else if(Ptr = strstr((char*)Config_Buffer,"PARAMS"))
     {
       Send_SMS(PARAMS,RESET);
     }
    else 
     {
        Send_SMS(SYN_ERR,RESET);
     }
    
   }
  else if(Ptr = strstr((char*)Config_Buffer,"GPSD "))
  {
     Flag_SKIP = SET;
     Ptr += 5;
     if((*Ptr == '0') || (*Ptr == '1'))
     {
       Flag_OK = SET;
       if(*Ptr == '0')Flag_Debug_GNSS = RESET;
       else if(*Ptr == '1')
       {
         Flag_Debug_GNSS = SET;
         Flag_Debug_GPRS = RESET;
       }
     }
    else 
     {
       Flag_SYNErr = RESET;
       Flag_INVALID = SET;
       Flag_OK = RESET;
      
     }
   }
  else if(Ptr = strstr((char*)Config_Buffer,"GPSC "))
  {
     Flag_SKIP = SET;
     Ptr += 5;
     if((*Ptr == 'H') || (*Ptr == 'C') || (*Ptr == 'W'))
     {
       Flag_OK = SET;
       if(*Ptr == 'H')GNSS_PutString("$PSTMHOT");
       else if(*Ptr == 'C')GNSS_PutString("$PSTMCOLD");
       else if(*Ptr == 'W')GNSS_PutString("$PSTMWARM");
     }
    else 
     {
        Flag_SYNErr = RESET;
        Flag_INVALID = SET;
        Flag_OK = RESET;
       
     }
   }
  else if(Ptr = strstr((char*)Config_Buffer,"GSMD "))
  {
     Flag_SKIP = SET;
     Ptr += 5;
     if((*Ptr == '0') || (*Ptr == '1'))
     {
       Flag_OK = SET;
       if(*Ptr == '0')Flag_Debug_GPRS = RESET; 
       else if(*Ptr == '1')
       {
         Flag_Debug_GPRS = SET;
         Flag_Debug_GNSS = RESET;
       }
     }
    else 
     {
        Flag_SYNErr = RESET;
        Flag_INVALID = SET;
        Flag_OK = RESET;
      
     }
   }      
  else if(Ptr = strstr((char*)Config_Buffer,"RST "))
  {
     if(Protocol == BSNL_MH)CC_Bits = 0;
     else CC_Bits = 19;
     Flag_SKIP = SET;
     Flag_SYNErr  = RESET;
     Flag_INVALID = RESET;
     Flag_OK      = RESET;
     Ptr += 4;
     if(*Ptr == 'S') 
     {
       Flag_SysReset = SET; 
       Flag_OK = SET;
       Flag_TxENB = RESET;
       Flag_LogIn = RESET;
       Flag_Debug_GNSS = RESET;
       Flag_Debug_GPRS = RESET;
     }
     else if(*Ptr == 'M') {Flag_MODULE_M66_RST = SET; Flag_OK = SET;}
     else if(*Ptr == 'H') 
     {
       memset(GPRS_SendBuffer,0,strlen(GPRS_SendBuffer));
       Flag_Serial = SET;   
        if(Vehicle.Ignition[0] == 'F')
        {
          Serial_PutString_232("OK",3);
          Flag_Serial = RESET;
          TAKE_FUL_BKP(); 
          Write_Oddo(); 
          REG_LM2576(DISABLE); 
          IB_DSB;
        }
        else 
        {
          Serial_PutString_232("NOT APPLICABLE",3);
          Flag_Serial = RESET;
        }
     }
     else
     {
         Flag_INVALID = SET;
     }

   }
  else if(strstr((char*)Config_Buffer,"GEOFCTRY"))
  {
     Flag_SYNErr  = RESET;
     Flag_INVALID = RESET;
     Flag_OK      = SET;
     for(GP_Counter = 0;GP_Counter < 10; GP_Counter++)
     { 
        GF[GP_Counter].ID = 0;
        GF[GP_Counter].Last_FS = 0;
        for(FlashAddress = 0; FlashAddress < 10; FlashAddress++)
         {
           GF[GP_Counter].LAT[FlashAddress] = 0;
           GF[GP_Counter].LON[FlashAddress] = 0;
           
         }
     }
     
   }
  else if(strstr((char*)Config_Buffer,"FCTRY"))
  {
     Flag_SYNErr  = RESET;
     Flag_INVALID = RESET;
     Flag_OK      = RESET;
     
     Send_SMS(ACKN,RESET);
     if(Flag_SerialConfig == SET)
     {
      Flag_Serial = SET;
      Serial_PutString_232(GPRS_SendBuffer,3);
      Flag_Serial = RESET;
      
     }
     else SendResp();
     
     Flag_FlashError = SET;
     SET_FACTORY();
     if(Flag_FlashError == SET)
     {
      Flag_Serial = SET;
      Serial_PutString_232("Flash Error",3);
      Flag_Serial = RESET;
     }
     memset(GPRS_SendBuffer,0,strlen(GPRS_SendBuffer));
   }
  else if(strstr((char*)Config_Buffer,"@POLL#")) 
  {
     Flag_OK = SET; 
     Flag_SKIP = SET; 
     
     Flag_MAIN_PKT = SET;
     Flag_TER_PKT = SET;
     ServerHit_Time = 3;
     TER_ServerHit_Time = TER_HitTime + 3;
   }
  
  
  END_FUNC:
   /*------------ CHECK FOR VALID DATA ------------------------------------------*/
   if((Active_Time  > 3600)  || (Active_Time  < 5)) Active_Time  = 10;
   if((StandBy_Time > 3600)  || (StandBy_Time < 5)) StandBy_Time = 1800;
   if((ES_Time      > 3600)  || (ES_Time      < 5)) ES_Time      = 30;
   if((Trans_Time   > 300)   || (Trans_Time  < 10)) Trans_Time = 20;
   if((StopMode_Time > 3600) || (StopMode_Time < 5))StopMode_Time = 1800;
   if(Time2Sleep  > 3600)Time2Sleep = 60;
   if((OVS_DeadTime > 3600)  || (OVS_DeadTime  < 5))OVS_DeadTime = 5;   
   if((TER_HitTime  > 3600)  || (TER_HitTime  < 5)) TER_HitTime  = 10;   
   if(( SleepAgainTime >600) || (SleepAgainTime    < 120))SleepAgainTime = 120;
   if((Speed_Limit  > 220)   || (Speed_Limit < 10)) Speed_Limit  = 80;
       
   if(HA > 3.0 || HA < 0.1)HA = 2.50;                                      // VALUE IN G-FORCE 
   if(HB > 3.0 || HB < 0.1)HB = 2.50;
   if(RT > 360 || RT < 10) RT = 35;
   if(IBL > 85 || IBL < 5)IBL = 35;
   if(HLTH_FRQ < 5 || HLTH_FRQ > 3600)HLTH_FRQ = 600;
   if(EMG_BP_FREQ    > 60000 || EMG_BP_FREQ    < 50)EMG_BP_FREQ = 3000;
   if(EMG_WC_Timeout > 60000 || EMG_WC_Timeout < 50)EMG_WC_Timeout = 50000;
   if(IDL_Time > 60  || IDL_Time < 1)IDL_Time = 10;
    
   if(ED_Time > 7200 || ED_Time < 20)ED_Time = 30;
   if(DeepSleepFreq > 86400 || DeepSleepFreq < 60) DeepSleepFreq = 120;
    
   if(((Flag_ACTV == SET) || (Flag_HCHK == SET))) CC_Bits = 0; // no config for ACTV & HCHK
   if(CC_Bits > 0)
   {
      if(Flag_SerialConfig == SET){CC_Data(1); CC_Data_TER(1);} // SERIAL// USB
      else if(Flag_ServerConf[MAIN] == SET){CC_Data(2); CC_Data_TER(2);} // SERVER 1
      else if(Flag_ServerConf[TER] == SET){CC_Data(3); CC_Data_TER(3); }  //  SERVER 2
   }
     
   if((Flag_ACTV == SET) || (Flag_HCHK == SET))
   { 
     Send_ACTV_HCHK_Resp();
     if(Flag_SerialConfig == SET)
     {
       Flag_SerialConfig = RESET;
       Serial_PutString_232("OK",3);
     }
     Flag_H_A_SRVR = SET;
     Send_SMS(HLTH_ACTV,SET);
   }    
   else if(Flag_OK == SET)
   {
     if(Flag_SKIP == SET)
     {
       Flag_SKIP = RESET;
       Send_SMS(ACKN,RESET);
     }
     else 
     {
       Flag_FlashError = SET;
       
       Write_Config();                                                     // WRITE CONFIGURATION VALUE AS DEFAULT & RESET
       if(Flag_FlashError == SET)Send_SMS(FLASH_ERR,RESET);
       else Send_SMS(ACKN,RESET);
       Flag_OK = RESET; 
     }
   }
   else if(Flag_INVALID == SET){Flag_INVALID = RESET; Send_SMS(INVALID,RESET);}
   else if(Flag_SYNErr == SET){Flag_SYNErr = RESET; Send_SMS(SYN_ERR,RESET);}
   if(Flag_SerialConfig == SET)
   {
     Flag_Serial = SET;
     Serial_PutString_232(GPRS_SendBuffer,3);
     Flag_Serial = RESET;
    
     // Close connection for IP Change
     if(Flag_TCPCloseAfterResp[MAIN] == SET){Flag_TCPCloseAfterResp[MAIN] = RESET; Flag_TCPConnect[MAIN] = RESET; Modem_PutString("AT+QICLOSE=0");WAIT_MODEM_RESP(2);  }
     if(Flag_TCPCloseAfterResp[TER] == SET){Flag_TCPCloseAfterResp[TER] = RESET;   Flag_TCPConnect[TER] = RESET;  Modem_PutString("AT+QICLOSE=1");WAIT_MODEM_RESP(2); }
     if(Flag_TCPCloseAfterResp[EMR] == SET){Flag_TCPCloseAfterResp[EMR] = RESET;   Flag_TCPConnect[EMR] = RESET;  Modem_PutString("AT+QICLOSE=2");WAIT_MODEM_RESP(2); }
     
   }
   else SendResp();
  
   Flag_SerialConfig = RESET;
   memset((char*)Config_Buffer,0,strlen(Config_Buffer));                                         // CLEAR MESSAGE BUFFER

   if(Flag_DFU == SET){Flag_DFU = RESET;Run_IAP();}
 
   
}
/*******************************************************************************
* Function Name  : Take_Backup
* Description    : Create a system reset & take backup
* Input          : SERVER 
* Output         : None
* Return         : None
*******************************************************************************/
void Take_Backup(uint8_t SRVR)                                                          // THIS FUNCTION SAVE ALL LOCAL BACKUP ON FLASH MEMORY BEFORE RESTART
{
  char *Ptr,*DPtr;
  Ptr = NULL; DPtr = NULL;
  
  if(BKP_Uploaded[SRVR])
      {
        TCP_BackCnt[SRVR] += BKP_Uploaded[SRVR];                                // UPDATE BACKUP UPLOAD COUNT 
        RTC_WriteBackupRegister(RTC_BKP_DR0,(TCP_BackCnt[MAIN] << 16 | TCP_BackCnt[TER]));
        BKP_Uploaded[SRVR] = 0; 
      }
  
 while(SHOOT_CNT[SRVR])
  {
    if(SHOOT_CNT[SRVR])SHOOT_CNT[SRVR]--; 
    memset(TCP_BACKUP,0,256);
    DPtr = &TCP_BACKUP[0];                                                  // SET POINTER TO DESTINATION 
    Ptr = &SHOOT_PKTS[SRVR][SHOOT_CNT[SRVR]][0];                                              // SET POINTER TO SOURCE
    memcpy(DPtr,Ptr,256);Get_Backup(SRVR);                                      // SAVE TCP SERVER DATA INTO LOCAL BACKUP
    memset(Ptr,0,256);                                                       
  }
  
  while(RAM_BakCnt[SRVR])
  {
    memset(TCP_BACKUP,0,256);
    DPtr = &TCP_BACKUP[0];                                                      // SET POINTER TO DESTINATION 
    Ptr = &RAM_BACKUP[SRVR][0][0];                                              // SET POINTER TO SOURCE
    memcpy(DPtr,Ptr,256);Get_Backup(SRVR);                                      // SAVE TCP SERVER DATA INTO LOCAL BACKUP
    Ptr = &RAM_BACKUP[SRVR][1][0];DPtr = &RAM_BACKUP[SRVR][0][0];               // DECREMENT SHIFT OF BACKUP REGISTER 
    memmove(DPtr,Ptr,3584);                                                     // MOVE MEMORY 1-7 TO 0-6 LOCAL REGISTERS
    memset(RAM_BACKUP[SRVR][14],0,256);
    if(RAM_BakCnt[SRVR])RAM_BakCnt[SRVR]--;                                                               
  };

  Upload_CNT[SRVR] = 0;
  
  Flag_HitServ = RESET;
}
/*******************************************************************************
* Function Name  : TAKE_FUL_BKP
* Description    : SAVE ALL FILE BEFORE RESET/RESTART/STANDBY MODE
* Input          : SERVER 
* Output         : None
* Return         : None
*******************************************************************************/
void TAKE_FUL_BKP(void)
{
  Take_Backup(MAIN); 
  Take_Backup(TER); 
  Take_EMRGY_BKP();
}

/*******************************************************************************
* Function Name  : Get_NBRData
* Description    : RECEIVE NEARBY CELL INFO 
* Input          : None
* Output         : None
* Return         : None
*******************************************************************************/
void Get_NBRData(void)
{
  char *Ptr,*DPtr;
  char loc_buffer[10];
  uint8_t Cell_No;
  
  uint16_t 
  Counter,
  GP_Counter;
  
  Cell_No = 0;
  Counter = 0;
  GP_Counter = 4;
  
  memset(loc_buffer,0,10);
  Cell_No = 0;
  Counter = 0;
  Ptr = NULL;
  DPtr = NULL;
  GP_Counter = 4;
  
  while(GP_Counter)
  {
    GP_Counter--;
    sprintf(NBRCell[GP_Counter].CELLID,"x"); 
    sprintf(NBRCell[GP_Counter].LAC,"x"); 
    NBRCell[GP_Counter].SIG = 0;
  }
  
  if((Ptr = strstr((char*)URC_Buffer,"ENG: 1,")) && (GPRSData.MCC != 0))
       {
        Ptr +=9;
        sprintf(loc_buffer,"%hu",GPRSData.MCC);
        
        while(Cell_No < 4)
        {
          if(Flag_Second)
          {
            Flag_Second = RESET;IWDG_ReloadCounter();
            if(GNSS_Time <= 1 ){GNSS_Time = GNSS_INTERVAL;if(Flag_GNSSFix){Get_Location();}};
          }
          if(Ptr = strstr(Ptr,loc_buffer))
          {
           Ptr +=1;
           GP_Counter = 0;
           while(GP_Counter < 2)
           {
             Ptr = strstr(Ptr,","); Ptr++;GP_Counter++;  
             if(Flag_Second)
             {
               Flag_Second = RESET;IWDG_ReloadCounter();
               if(GNSS_Time <= 1 ){GNSS_Time = GNSS_INTERVAL;if(Flag_GNSSFix){Get_Location();}};
             }
           }
           if(*Ptr != 'x') 
            {
            DPtr = strstr(Ptr,",");
            if(((DPtr-Ptr) < 5) && (DPtr > Ptr))strncpy(NBRCell[Cell_No].LAC,Ptr,DPtr-Ptr);
            else sprintf(NBRCell[Cell_No].LAC,"x");
            Ptr = DPtr+1;
            DPtr = strstr(Ptr,",");
            
             if(((DPtr-Ptr) < 5) && (DPtr > Ptr))strncpy(NBRCell[Cell_No].CELLID,Ptr,DPtr-Ptr);
             else sprintf(NBRCell[Cell_No].CELLID,"x");
            }
           else {sprintf(NBRCell[Cell_No].LAC,"x"); sprintf(NBRCell[Cell_No].CELLID,"x");}
          }
          else break;
          
          Cell_No++;
        }

        /***EXTRACTING SIGNAL STRENGTH FOR 4 NEIGHBOURING***************/
        Get_NBRCell_CSQ();

        }
  
  
  
  
  /*********************** CAPS NBG CELL ID ***************************/
  GP_Counter = 4;
  while(GP_Counter)
  {
    GP_Counter--;
    Ptr =  &NBRCell[GP_Counter].CELLID[0];
    for(Counter = 0; Counter < 5;Counter++,Ptr++)
    {
      if(islower(*Ptr))*Ptr = toupper(*Ptr);
      NBRCell[GP_Counter].CELLID[Counter] = *Ptr;
    }
  }
  
    /*********************** CAPS NBG LAC ***************************/
  GP_Counter = 4;
  while(GP_Counter)
  {
    GP_Counter--;
    Ptr =  &NBRCell[GP_Counter].LAC[0];
    for(Counter = 0; Counter < 5;Counter++,Ptr++)
    {
      if(islower(*Ptr))*Ptr = toupper(*Ptr);
      NBRCell[GP_Counter].LAC[Counter] = *Ptr;
    }
  }
  
  memset(URC_Buffer,0,250);
       
}
/*******************************************************************************
* Function Name  : Get_NBRCell_CSQ
* Description    : Getting Neighbouring Cell Strength 
* Input          : None
* Output         : None
* Return         : None
*******************************************************************************/
static void Get_NBRCell_CSQ(void)
{
  char *Ptr;
  Ptr = 0; 
  if((Ptr = strstr((char*)URC_Buffer,"ENG: 1,")) && (GPRSData.MCC != 0))
     {
      //Ptr +=15;

       if(Ptr = strstr(Ptr,",1,"))
       {
         Ptr += 3;
         Ptr = strstr(Ptr,","); 
         Ptr++;
         
         if((*Ptr != 'x') && (*Ptr == '-'))
         {
          Ptr +=1;
          NBRCell[0].SIG = (113 - atoi(Ptr))/2;
         }
        else NBRCell[0].SIG = 0;
        }
      
       if(Ptr = strstr(Ptr,",2,"))
         {
          Ptr += 3;
          Ptr = strstr(Ptr,","); 
          Ptr++;  
     
          if((*Ptr != 'x') && (*Ptr == '-'))
           {
            Ptr +=1;
            NBRCell[1].SIG = (113 - atoi(Ptr))/2;
           }
          else NBRCell[1].SIG = 0;
         }
        
         if(Ptr = strstr(Ptr,",3,"))
         {
          Ptr += 3;
          Ptr = strstr(Ptr,","); 
          Ptr++;  
          if((*Ptr != 'x') && (*Ptr == '-'))
           {
            Ptr +=1;
            NBRCell[2].SIG = (113 - atoi(Ptr))/2;
           }
          else NBRCell[2].SIG = 0;
         }
        
         if(Ptr = strstr(Ptr,",4,"))
         {
           Ptr += 3;
           Ptr = strstr(Ptr,","); 
           Ptr++;  
          
           if((*Ptr != 'x') && (*Ptr == '-'))
             {
              Ptr +=1;
              NBRCell[3].SIG = (113 - atoi(Ptr))/2;
             }
           else NBRCell[3].SIG = 0;
         }
       }
     
}
/*******************************************************************************
* Function Name  : Waiting_Reply
* Description    : Wait for the command received by SIM action  
* Input          : None
* Output         : None
* Return         : None
*******************************************************************************/
static void Waiting_Reply(void)
{
  uint8_t UpLoad_Time;
  UpLoad_Time = 0;
  GPRS_Buffer[30] = 0;
  GPRS_Buffer[60] = 0;
  GPRS_Buffer[498] = 0;
  GPRS_Buffer[499] = 0;
  GPRS_Count = 0;
   
  UpLoad_Time = 10;
  
  while(Flag_SWAPCMD_OK == RESET && UpLoad_Time > 0 && Flag_Error == RESET)
   {
     if(Flag_Second == SET)
       {
         Flag_Second = RESET; UpLoad_Time--;IWDG_ReloadCounter();               // DECREMENT UPLOAD TIME 
         if(GNSS_Time <= 1 ){GNSS_Time = GNSS_INTERVAL;if(Flag_GNSSFix){Get_Location();}};
       
         if(Flag_SerialConfig == SET)
         {
           Check_Config();
           Flag_SerialConfig = RESET;
         }
       };
     if(Flag_KeyScan == SET){Flag_KeyScan = RESET;Key_InputScan(); }            // KEY SCAN EVERY 200 MILI SECONDS  
                
   }
}


/*******************************************************************************
* Function Name  : Get_EMGY_SMS
* Description    : GENERATE HEALTH PACKET @ dedicated frequency or on demand 
* Input          : None
* Output         : None
* Return         : None
*******************************************************************************/
static void Get_EMGY_SMS(void)
{
   char buffer[100];
   char BUF[10];
   memset(buffer,0,100);
   memset(BUF,0,10);
   memset(EM_BUFFER,0,256);
  
   if(Flag_GNSSFix)
   {
     sprintf(buffer,"%s,%s%s1,%s%s,%s,",GPRSData.IMEI_No,GNSSData.LAT,GNSSData.LON,GNSSData.SPEED,GPRSData.Cell_ID,GPRSData.LAC);
   }
   else 
   {
     sprintf(buffer,"%s,000.000000,0,000.000000,0,0,0,%s,%s,",GPRSData.IMEI_No,GPRSData.Cell_ID,GPRSData.LAC); 
   }
   strcpy(EM_BUFFER,buffer);     
   memcpy(BUF,Date,8);     
   strcat(EM_BUFFER,BUF);
   memset(BUF,0,10);
   sprintf(BUF,"%02d%02d%02d",RTC_Time.RTC_Hours,RTC_Time.RTC_Minutes,RTC_Time.RTC_Seconds);
   strcat(EM_BUFFER,BUF);
}
/*******************************************************************************
* Function Name  : Get_HLTH_PKT
* Description    : GENERATE HEALTH PACKET @ dedicated frequency or on demand 
* Input          : None
* Output         : None
* Return         : None
*******************************************************************************/
void Get_HLTH_PKT(void)
{
  char buffer[10];
  unsigned char ibv_level = 0;
  float ibv = 0.0,used_memory = 0.0;
  memset(buffer,0,10);
  memset(HP_BUFFER,0,100);
 
  


  char *Ptr;
  //uint64_t E_CKSM = 0;
  uint8_t Check_Sum = 0;
  Ptr = NULL;

  if(Protocol == BSNL_MH)
  {
    sprintf(HP_BUFFER,"$HLP,%s,%s,%s,",VENDOR_ID,SW_Ver,GPRSData.IMEI_No);
  }
  else if(Protocol == UK_PC)
  {
    sprintf(HP_BUFFER,"$%c,%s,%s,%s,",HEADER_ID,VENDOR_ID,SW_Ver,GPRSData.IMEI_No);
  }
  else if(Protocol == NIC_PC || Protocol == UK)
  {
    sprintf(HP_BUFFER,"$HEL,%s,%s,%s,",VENDOR_ID,SW_Ver,GPRSData.IMEI_No);
  }
  else 
  {
    sprintf(HP_BUFFER,"$,%c,%s,%s,%s,",HEADER_ID,VENDOR_ID,SW_Ver,GPRSData.IMEI_No);
  }


//  sprintf(HP_BUFFER,"$,%c,%s,%s,%s,",HEADER_ID,VENDOR_ID,SW_Ver,GPRSData.IMEI_No);
                                                      
  
/*-----------------------------------
INTERNAL BATTERY % CALCULATION 
BATTERY 100% = 4.1 VOLT
BATTERY 0% = 3.5 VOLT
----------------------------------------*/
  ibv = Vehicle.INT_VOLT;
  if(ibv > 4.1)ibv = 4.1;
  else if(ibv < 3.5)ibv = 3.5;
  
  ibv_level = (unsigned char)(((ibv-3.5)*100)/0.6);
  memset(buffer,0,10);
  sprintf(buffer,"%hu,%hu,",ibv_level,IBL);
  strcat(HP_BUFFER,buffer);
  

 if(Protocol == UK_PC)
 {
    memset(buffer,0,10);
    used_memory = 0.0025 * (TCP_BackCnt[MAIN]);
    if(used_memory > 99.0)ftoa(used_memory,buffer,3,1);
    else ftoa(used_memory,buffer,2,1);
    strcat(HP_BUFFER,buffer);
    strcat(HP_BUFFER,",");
    
    memset(buffer,0,10);
    used_memory = 0.005 * (TCP_BackCnt[TER]);
    if(used_memory > 99.0)ftoa(used_memory,buffer,3,1);
    else ftoa(used_memory,buffer,2,1);
    strcat(HP_BUFFER,buffer);
 } 
 if(Protocol == NIC_PC || Protocol == UK || Protocol == BSNL_MH)
 {
    used_memory = (TCP_BackCnt[MAIN]+TCP_BackCnt[TER])/600.0;
    memset(buffer,0,10);
    sprintf(buffer,"%d",(char)used_memory);
    strcat(HP_BUFFER,buffer);
 }
 else 
 {
    memset(buffer,0,10);
    used_memory = (TCP_BackCnt[MAIN]+TCP_BackCnt[TER])/600.0;
    if(used_memory > 99.0)ftoa(used_memory,buffer,3,1);
    else ftoa(used_memory,buffer,2,1);
    strcat(HP_BUFFER,buffer);
 }

  memset(buffer,0,10);
  sprintf(buffer,",%hu,%hu,",Active_Time,StandBy_Time);
  strcat(HP_BUFFER,buffer);
  
   /*------- DIGITAL INPUT -------------------------------*/  
   /* BITWISE DIGITAL INPUT (MOMENTARY)STATUS */                                 // DIGITAL INPUT STATUS 1- ON WHILE 0-OFF  
    
  if((Vehicle.DIN & 0x01) == 1)strcat(HP_BUFFER,"1");                           // DIGITAL INPUT CONNECTED TO GROUND       
  else strcat(HP_BUFFER,"0");                                                   // DIGITAL INPUT CONNECTED TO PWR OR FLOATING
     
  if((Vehicle.DIN & 0x02) == 2)strcat(HP_BUFFER,"1");                           // DIGITAL INPUT CONNECTED TO GROUND 
  else strcat(HP_BUFFER,"0");                                                   // DIGITAL INPUT CONNECTED TO PWR OR FLOATING
     
  if((Vehicle.DIN & 0x04) == 4)strcat(HP_BUFFER,"1");                           // DIGITAL INPUT CONNECTED TO GROUND 
  else strcat(HP_BUFFER,"0");                                                   // DIGITAL INPUT CONNECTED TO PWR OR FLOATING
 
  if((Vehicle.DIN & 0x08) == 8)strcat(HP_BUFFER,"1");                         // DIGITAL INPUT CONNECTED TO GROUND       
  else strcat(HP_BUFFER,"0");                                                  // DIGITAL INPUT CONNECTED TO PWR OR FLOATING
  
  if(Protocol != BSNL_MH)strcat(HP_BUFFER,",");   
  
if(Protocol != NIC_PC && Protocol != UK) // Digital Output removed in NIC
{
   /* BITWISE DIGITAL OUTPUT STATUS */
  if((Vehicle.DOUT & 0x01) == 0x01)strcat(HP_BUFFER,"1");                      // DIGITAL OUTPUT 1-ON        
  else strcat(HP_BUFFER,"0");                                                  // DIGITAL OUTPUT 1-OFF
   
  if((Vehicle.DOUT & 0x02) == 0x02)strcat(HP_BUFFER,"1,");                     // DIGITAL OIUTPUT 2-ON
  else strcat(HP_BUFFER,"0,");                                                 // DIGITAL OUTPUT 2-OFF
}
   
if(Protocol == NIC_PC || Protocol == BSNL_MH)
{
  memset(buffer,0,10);
  sprintf(buffer,"%02d",(char)Vehicle.AIN1);
  strcat(HP_BUFFER,buffer);
}
else if(Protocol == UK)
{
 
     if(Vehicle.AIN1 >= 7) strcat(HP_BUFFER,"1");
    else                   strcat(HP_BUFFER,"0");

    if(Vehicle.AIN2 >= 7)strcat(HP_BUFFER,"1");
    else                 strcat(HP_BUFFER,"0");

}
else
{
  memset(buffer,0,10); 
  ftoa(Vehicle.AIN1,buffer,2,1);
  strcat(HP_BUFFER,buffer);
  strcat(HP_BUFFER,",");
  
  memset(buffer,0,10); 
  ftoa(Vehicle.AIN2,buffer,2,1);
  strcat(HP_BUFFER,buffer);
  
}
  
if(Protocol == NIC_PC || Protocol == BSNL_MH ||  Protocol == UK)
{ 
   strcat(HP_BUFFER,"*");
}
else
{
   strcat(HP_BUFFER,",*");  
}
  


if(Protocol == UK_PC)
{
     Ptr = &HP_BUFFER[0];
      while(*Ptr != 0) 
      {
      // E_CKSM ^= *Ptr;
         Check_Sum ^= *Ptr;
       Ptr++;
      }
     memset(buffer,0,9); 
    // sprintf(buffer,"%08llu",E_CKSM);
     sprintf(buffer,"%02X",Check_Sum);
     //Ptr = &HP_BUFFER[0];
     strcat(HP_BUFFER,buffer);
} 
  
//#endif  
  if(Flag_MAINServer)Flag_Shoot_HP[MAIN] = SET;
  if(Flag_TERServer)Flag_Shoot_HP[TER] = SET;
  
  if(Flag_MAINServer || Flag_TERServer)
  {
    Flag_HitServ = SET;
    Flag_HealthCheck = SET; 
    
    Flag_MAIN_PKT = SET; 
    Flag_TER_PKT = SET; 
    ServerHit_Time = 3;  
    TER_ServerHit_Time = TER_HitTime + 3;
  }
  
  memcpy(IP4_BUFFER, HP_BUFFER, 100);
  Flag_Hit_4Server = SET;
}
/*******************************************************************************
* Function Name  : Get_EMRGY_PKT
* Description    : GENERATE EMERGENCY PACKET @ EMERGENCY SWITCH IS PRESSED 
* Input          : None
* Output         : None
* Return         : None
*******************************************************************************/
void Get_EMRGY_PKT(void)
{
   char BUF[10];
   char buffer[100];
   char EMR_PKT[256];
   float HDOP = 0.0;
   unsigned int Distance = 0;
   char *Ptr;
   uint32_t FlashAddress;
 
 
   FlashAddress = 0;
   Ptr = NULL;  
   memset(BUF,0,10);
   
   memset(buffer,0,100);
   if(Flag_Emrgcy == RESET && EMRGY_PKT_No == 0)
   {
       ED_Timer = 0;
       Flag_EM_LED = RESET;
       EMRGY_PKT_No = 0; 
       EMRGY_BKP_No = 0;
       EMRGY_UPLD = 0; 
       memset(EMRGY_PKT,0,1792);
       FlashAddress = SPIFLASH_CONFIG;
       sprintf(buffer,"Backup1-%hu,Backup2-%hu,EMRGY-%hu",TCP_BackCnt[MAIN],TCP_BackCnt[TER],EMRGY_BKP_No);  
       if(Flag_SPIOK == SET)
        {
          SPI_FLASH_SectorErase(FlashAddress);
          SPI_FLASH_PageWrite(buffer,FlashAddress,strlen(buffer));
        }
   }

   memset(EMR_PKT,0,256);
 
   Ptr = &EMR_PKT[EMRGY_PKT_No]; 
        if(Protocol == UK_PC)sprintf(Ptr,"$EPB,%s,",VENDOR_ID);
   else if(Protocol == NIC_PC || Protocol == BSNL_MH ||Protocol == UK)sprintf(Ptr,"$EPB,");
   else sprintf(Ptr,"$,EPB,");                                                       // EMERGENCY HEADER                                                    
   if(Flag_Emrgcy)strcat(Ptr,"EMR,");                                           // EMERGENCY MESSAGE
   else strcat(Ptr,"SEM,");                                                     // STOP MESSAGE 
  
   strcat(Ptr,GPRSData.IMEI_No);                                                // IMEI NUMBER 
   if(Flag_TCPConnect[EMR] == RESET)
     strcat(Ptr,",SP,");
   else
     strcat(Ptr,",NM,");                                                          // NORMAL PACKET 
  
   memset(BUF,0,10);
   if(Flag_GNSSFix){Get_Location();}                                             // ADD LOCATION,DATE,TIME DATA BUT FIRST CHECK GPS 
   else                                                                          // IF GPS DATA NOT READY SET TIME FROM RTC
   {
     sprintf(GNSSData.TIME,"%02d%02d%02d,",RTC_Time.RTC_Hours,RTC_Time.RTC_Minutes,RTC_Time.RTC_Seconds);
     memcpy(BUF,Date,8);
     sprintf(GNSSData.DATE,"%s",Date);
   }  
   memcpy(BUF,GNSSData.DATE,8);
   
   strcat(Ptr,BUF);
   strcat(Ptr,GNSSData.TIME);
   
   if(Flag_GNSSFix)strcat(Ptr,"A,");
   else strcat(Ptr,"V,");
   
   
  if(Flag_GNSSFix)                                                              // CHECK GPS GNSS STATUS 
  {
     HDOP = atof(GNSSData.HDOP);
     if(HDOP < 10.0)
     {
        strcat(Ptr,GNSSData.LAT);                                    // ADD LAT  IN SERVER SENDING DATA 
        strcat(Ptr,GNSSData.LON);
        
        strcat(Ptr,GNSSData.Altitude);
        strcat(Ptr,",");
        
        strcat(Ptr,GNSSData.SPEED);                        // ADD SPEED IN SERVER SENDING DATA (VEHICE IGINITION ON)
        
        if(Prev_lat == 0.0)Distance = 0;
        else Distance = Calc_Distance(Prev_lat,Prev_lon,Geo_Lat,Geo_Long);
        Prev_lat = Geo_Lat; Prev_lon = Geo_Long;
        
        memset(buffer,0,100);
        if(Protocol == BSNL_MH)
          sprintf(buffer,"G,%u.%u,",Distance/1000,Distance%1000);
        else
          sprintf(buffer,"%u.%u,G,",Distance/1000,Distance%1000);
        
        strcat(Ptr,buffer);
      }
     else goto CELL_DATA;                                                       // GPRS FIX
  } 
  else
  {
  CELL_DATA:  
    /* CELL DATA AS FOLLOWS WHEN GPS & GNSS FAIL */
     
    if(GNSSData.LAT[0] != 0)
    {
       strcat(Ptr,GNSSData.LAT);
       strcat(Ptr,GNSSData.LON);                                       // ADD LONG CO-ORDINATE
    }
    else strcat(Ptr,"00.000000,N,000.000000,E,");  
    strcat(Ptr,"000.00,000.00,N.A,N,");                                               // ADD ALTITUDE, SPEED     
  }
  memset(buffer,0,100);
  if(Protocol == NIC_PC)sprintf(buffer,"%s,+91-%s",Vehicle.VRN,&Vehicle.Master_No[0][0]);
    else if( Protocol == UK) sprintf(buffer,"%s,+91%s*", Vehicle.VRN,&Vehicle.Master_No[0][0]);

  else if(Protocol == BSNL_MH)sprintf(buffer,"%s,%s*",Vehicle.VRN,&Vehicle.Master_No[0][0]);
//  else if(Protocol == DIMTS_PC)sprintf(buffer,"%s,%s,",Vehicle.VRN,&Vehicle.Master_No[0][0]);
  else sprintf(buffer,"%s,%s,*,",Vehicle.VRN,&Vehicle.Master_No[0][0]);
  strcat(Ptr,buffer);
  
   if(Flag_EMG_UK_SMS == RESET)
   {
     if(EMRGY_PKT_No > 8)Take_EMRGY_BKP();
     memcpy(&EMRGY_PKT[EMRGY_PKT_No][0],Ptr,256);
     EMRGY_PKT_No++;
    
     if(Flag_EMRServer){Flag_Hit_EMRServ = SET;}
   }
   else 
   {
     if(strlen(Ptr) < 250)memcpy(&GPRS_SendBuffer[0],Ptr,strlen(Ptr));
     else memcpy(&GPRS_SendBuffer[0],Ptr,125);
   }


   

}

void Take_EMRGY_BKP(void)
{
  char loc_buffer[50];
  char *Ptr;
  unsigned char counter = 0;
  uint32_t FlashAddress;
  
  FlashAddress = 0;
  Ptr = NULL;
    
  memset(loc_buffer,0,50);
   while(EMRGY_PKT_No)
   {
     EMRGY_PKT_No--;
     Ptr = &EMRGY_PKT[counter][0];
     if(Ptr = strstr(Ptr,",NM,"))
     {
      Ptr += 1;
      *Ptr = 'S'; *(Ptr + 1) = 'P';
      if(Ptr = strstr(Ptr,",*,"))
      {
        Ptr += 3;
        *Ptr = 0;
         Ptr++;
        *Ptr = 0;
      }
      
      FlashAddress = SPIFLASH_EMRGCY + (EMRGY_BKP_No * 0x100);                 // SET FLASH ADDRESS FOR TAKING BACKUP INTO FLASH             
      EMRGY_BKP_No++;
      if(EMRGY_BKP_No > 1023) EMRGY_BKP_No = 1024;                              // LIMIT TO MAX 1024 PACKETS 
      
      if(Flag_SPIOK == SET)                                                 // CHECK SERIAL FLASH STATUS
        {
         if(FlashAddress % 4096 == 0)SPI_FLASH_SectorErase(FlashAddress);       // IF ADDRESS IS ENDING ADDRESS ERASE ALL PAGES
         SPI_FLASH_PageWrite(&EMRGY_PKT[counter][0],FlashAddress,256);                   // WRITE BACK UP ON FLASH MEMORY
         counter++;
         
         if((EMRGY_PKT_No) == 0)
          {
           FlashAddress = SPIFLASH_CONFIG;                                          // SET FLASH ADDRESS TO 0
           memset(loc_buffer,0,50);
           sprintf(loc_buffer,"Backup1-%hu,Backup2-%hu,EMRGY-%hu",TCP_BackCnt[MAIN],TCP_BackCnt[TER],EMRGY_BKP_No);                
           
           SPI_FLASH_SectorErase(FlashAddress);                                     // ERASE SECTION OF FLASH TO WRITE NEW DATA
           SPI_FLASH_PageWrite(loc_buffer,FlashAddress,strlen(loc_buffer));// WRITE GPRS SEND BUFFER DATA TO FLASH PAGES 

           memset(&EMRGY_PKT[0][0],0,2304);
          }
        }
      }
   }
}


/*******************************************************************************
* Function Name : Get_Operator
* Description   : Get operator from modem
* Input         : None
* Output        : None
* Return        : None
*******************************************************************************/
void Get_Operator(void)
{
  char *Ptr;
  uint16_t GP_Counter;
  
  Ptr = NULL;
  GP_Counter = 0;

   
    GPRS_Count = 0;
    memset(GPRS_Buffer,0,50);
    
    Modem_PutString("AT+QSPN?");WAIT_MODEM_RESP(5);
   
  

  if(Flag_ModemOK == SET)
    {
      if(Ptr = strstr((char*)GPRS_Buffer,"PN:")) 
      {
         Ptr += 4;
         if(*Ptr == 0x22)
         {
           Ptr += 1;
         for(GP_Counter = 0;GP_Counter < 10; GP_Counter ++,Ptr++)
            {
              if (*Ptr == 0x22){GPRSData.Operator[GP_Counter] = 0; break;}
              else 
                {
                 GPRSData.Operator[GP_Counter] = *Ptr;
                 if(islower(GPRSData.Operator[GP_Counter]))GPRSData.Operator[GP_Counter] = toupper(GPRSData.Operator[GP_Counter]);
               };
            };
         }
       };    
      if(strstr(GPRSData.Operator,"VODA") || strstr(GPRSData.Operator,"VODAFONE"))
      {
        memset(GPRSData.Operator,0,sizeof(GPRSData.Operator));
        strcpy(GPRSData.Operator,"VI");
      }
      else if(strstr(GPRSData.Operator,"BS") || strstr(GPRSData.Operator,"BSNL"))
      {
        memset(GPRSData.Operator,0,sizeof(GPRSData.Operator));
        strcpy(GPRSData.Operator,"BSNL");
      }
    };  
  
}

/*******************************************************************************
* Function Name  : OPERATOR SWAPPING 
* Description    : SWAP THE SURVICE PROVIDER PROFILE INTO SIM 
* Input          : None
* Output         : None
* Return         : None
*******************************************************************************/
void Swap_OPS(void)
{
  
/******************* if SENSORISE *********************************************/
#if defined(SENSORISE)
  
  unsigned char UpLoad_Time;
  UpLoad_Time = 0;
  
  Get_Operator();
  Get_Operator();
  Get_Operator();
  Get_Operator();
 
  if(SP_REQ)SP_REQ = 0;
   
  memset(GPRS_Buffer,0,100);
  GPRS_Buffer[498] = 0;
  GPRS_Buffer[499] = 0;
  GPRS_Count = 0; 
   
  // put refresh commnand 2500
  Modem_PutString("AT+CRSM=214,28539,0,0,12,*FFFFFFFFFFFFFFFFFFFFFFFF*");
  WAIT_MODEM_RESP(5); 
  Modem_PutString("AT+STKTR=*810301250082028281830100*");WAIT_MODEM_RESP(5); 

  Flag_SWAPCMD_OK = RESET;
  Modem_PutString("AT+STKENV=*D30782020181900180*");   
  UpLoad_Time = 10;
  Waiting_Reply();
  if(Flag_SWAPCMD_OK)
  {
       memset(GPRS_Buffer,0,100);
       GPRS_Buffer[498] = 0;
       GPRS_Buffer[499] = 0;
       GPRS_Count = 0; 
      
       Flag_SWAPCMD_OK = RESET;
       Modem_PutString("AT+STKTR=*810301240402028281830100900102*");            //select networK
       Waiting_Reply();
       if(Flag_SWAPCMD_OK)
       {
          memset(GPRS_Buffer,0,100);
          GPRS_Buffer[498] = 0;
          GPRS_Buffer[499] = 0;
          GPRS_Count = 0; 
          
          Flag_SWAPCMD_OK = RESET;
          Flag_RnR = RESET;
          if(strstr (GPRSData.Operator,"BSNL"))Modem_PutString("AT+STKTR=*810301240402028281830100900115*");   // IDEA
          else  Modem_PutString("AT+STKTR=*810301240402028281830100900116*");                     //  BSNL
         
          Waiting_Reply();
          mSec_Delay(1000);
          if((Flag_SWAPCMD_OK == SET) || (Flag_RnR == SET))
          {
            Flag_SWAPCMD_OK = RESET;
            Flag_RnR = RESET;
            Modem_PutString("AT+STKTR=*810301010482028281830100*");WAIT_MODEM_RESP(5); 
             if(Flag_TCPConnect[MAIN]){Flag_TCPConnect[MAIN] = RESET; Modem_PutString("AT+QICLOSE=0");}  // CLOSE TCP CONNECTION IF TIMED OUT
             if(Flag_TCPConnect[TER]){Flag_TCPConnect[TER] = RESET; Modem_PutString("AT+QICLOSE=1");} 
             if(Flag_TCPConnect[EMR]){Flag_TCPConnect[EMR] = RESET; Modem_PutString("AT+QICLOSE=2");}  
            WAIT_MODEM_RESP(5); 
            
            Modem_PutString("AT+QIDEACT");WAIT_MODEM_RESP(5); 
           
            Flag_SWAP = RESET;
            Flag_CSQErr = RESET;
            SIM_Err = 0;
            
            MODULE_M66_RST();
           // Flag_SysReset = SET;
            
         }
       }
     }
#elif defined(TAISYS)  
 
 Get_Operator();
 Get_Operator();
 Get_Operator();
 Get_Operator();
      
 memset(GPRS_Buffer,0,100);
 GPRS_Buffer[498] = 0;
 GPRS_Buffer[499] = 0;
 GPRS_Count = 0; 
 
 Flag_SWAPCMD_OK = RESET;    
 Modem_PutString("AT+STKTR=\"810301250082028281830100\"");WAIT_MODEM_RESP(20);  // command for come out from the any existing session
 if(Flag_ModemOK)
 {
    Modem_PutString("AT+STKENV=*D30782020181900101*");WAIT_MODEM_RESP(20);      // Profile COnfiguration
    if(Flag_ModemOK)
    {
      Flag_ModemOK = RESET;
      Flag_SWAPCMD_OK = RESET;
      Waiting_Reply();
      if(Flag_SWAPCMD_OK == SET)
      {
        Flag_SWAPCMD_OK = RESET;
        if(SP_REQ > 3) SP_REQ = 1;
        mSec_Delay(500);
        if(SP_REQ == 0)
        {
          if(strstr (GPRSData.Operator,"BSNL"))
          {
          #if defined(TAISYS_VB)
            Modem_PutString("AT+STKTR=\"810301240082028281830100900101\"");
          #else
            Modem_PutString("AT+STKTR=\"810301240082028281830100900101\"");
          #endif
          }
          else 
          {
            if(strstr (GPRSData.Operator,"VODA") || strstr (GPRSData.Operator,"VI"))
              Modem_PutString("AT+STKTR=\"810301240082028281830100900102\"");
            else 
              Modem_PutString("AT+STKTR=\"810301240082028281830100900103\"");
          }
        }
        else
        {
          switch(SP_REQ)
          {
          case 1 : Modem_PutString("AT+STKTR=\"810301240082028281830100900101\"");
          break;
          case 2 : Modem_PutString("AT+STKTR=\"810301240082028281830100900102\"");
          break;
          case 3 : Modem_PutString("AT+STKTR=\"810301240082028281830100900103\"");
          break; 
          default : break;
          }         
        }
        WAIT_MODEM_RESP(20);
        SP_REQ = 0;
        if(Flag_ModemOK)
         {
           Flag_ModemOK = RESET;
           
           /********* SAME PROF STUCK ***********/
           mSec_Delay(500);
           if(Flag_SWAP_SAME == SET)                                          //STUCK
           {
             Flag_SWAP_SAME = RESET;
             Modem_PutString("AT+STKTR=*810301230082028281830110*");          // return to main menu if sim profile stuck
             WAIT_MODEM_RESP(10);
           }
           
           Waiting_Reply();
           if(Flag_SWAPCMD_OK == SET)
            {
              Flag_SWAPCMD_OK = RESET;             
              mSec_Delay(500);
   
              Modem_PutString("AT+STKTR=*810301210182028281830100*");           // Display Text

              WAIT_MODEM_RESP(10);
              if(Flag_ModemOK)
              {
                  Flag_ModemOK = RESET;
                  Waiting_Reply();
                  if(Flag_SWAPCMD_OK == SET)
                  {
                    Flag_SWAPCMD_OK = RESET;
                    mSec_Delay(500);

                    Modem_PutString("AT+STKTR=*810301010482028281830100*");   // Refresh command for taisys

                    WAIT_MODEM_RESP(10);
                    if(Flag_ModemOK)
                    {
                      Flag_ModemOK = RESET;
                        if(Flag_TCPConnect[MAIN]){Flag_TCPConnect[MAIN] = RESET; Modem_PutString("AT+QICLOSE=0");WAIT_MODEM_RESP(2); }    // CLOSE TCP CONNECTION IF TIMED OUT
                        if(Flag_TCPConnect[TER]){Flag_TCPConnect[TER] = RESET; Modem_PutString("AT+QICLOSE=1");WAIT_MODEM_RESP(2); } 
                        if(Flag_TCPConnect[EMR]){Flag_TCPConnect[EMR] = RESET; Modem_PutString("AT+QICLOSE=2");WAIT_MODEM_RESP(2); }  
                        Modem_PutString("AT+QIDEACT");WAIT_MODEM_RESP(2); 
                        
                        Flag_SWAP = RESET;
                        Flag_CSQErr = RESET;
                        SIM_Err = 0;
                        
                        MODULE_M66_RST();
                    }
                  }
               }
             }
          }
       }
     }  
  }  
#endif
 

}

/*************************************/
// note change in simswap os
// change in set apn
// change in interrput
static void Send_ACTV_HCHK_Resp(void)
{
  char buffer[100];
  char date[10];
  char time[10];
  memset(date,0,10);
  memset(time,0,10);
  memset(RESP_BUFFER,0,256);
  memset(buffer,0,100);
  sprintf(buffer,"%s,%s,V%s,%s,",Random_Code,VENDOR_ID,SW_Ver,GPRSData.IMEI_No);
  
  if(Flag_ACTV)
  {
    Flag_ACTV = RESET;
    if(Protocol == BSNL_MH || Protocol == UK)sprintf(RESP_BUFFER,"$ACTVR,");
    else sprintf(RESP_BUFFER,"ACTVR,");
    strcat(buffer,"23,");
  }
  else if(Flag_HCHK)
  {
    Flag_HCHK = RESET;
    if(Protocol == BSNL_MH || Protocol == UK)sprintf(RESP_BUFFER,"$HCHKR,");
    else sprintf(RESP_BUFFER,"HCHKR,");
    strcat(buffer,"24,");
  }
 
  
  strcat(RESP_BUFFER,buffer);memset(buffer,0,100);
  if(Flag_GNSSFix)
  {
   memset(date,0,10);memcpy(date,GNSSData.DATE,8);
   memset(time,0,10);memcpy(time,GNSSData.TIME,6);
   sprintf(buffer,"%s%s1,%s %s,%s%s%d,%hu,%hu,%s,",GNSSData.LAT,GNSSData.LON,date,time,GNSSData.DIRECTION,GNSSData.SPEED,GPRSData.Signal_Strength,GPRSData.MCC,GPRSData.MNC,GPRSData.LAC);
  }
  else
  {
   memset(date,0,10);memcpy(date,Date,8);
   memset(time,0,10);sprintf(time,"%02d%02d%02d",RTC_Time.RTC_Hours,RTC_Time.RTC_Minutes,RTC_Time.RTC_Seconds);
   sprintf(buffer,"00.000000,N,00.000000,E,0,%s %s,0.0,0.0,%d,%hu,%hu,%s,",date,time,GPRSData.Signal_Strength,GPRSData.MCC,GPRSData.MNC,GPRSData.LAC);     
  }
  strcat(RESP_BUFFER,buffer);memset(buffer,0,100);
  if(Vehicle.Battery[0] == 'C')
  {
    strcat(RESP_BUFFER,"1,");
  }
  else strcat(RESP_BUFFER,"0,");
   
  if(Vehicle.Ignition[0] == 'I') 
  {
    strcat(RESP_BUFFER,"1,");
  }
  else strcat(RESP_BUFFER,"0,"); 
    
  ftoa(Vehicle.EXT_VOLT,buffer,2,1);
  strcat(RESP_BUFFER,buffer);
  strcat(RESP_BUFFER,",");
  memset(buffer,0,100);
  sprintf(buffer,"%06u,",Frame_Num);
  strcat(RESP_BUFFER,buffer);
  memset(buffer,0,100);
  if(Vehicle.Ignition[0] == 'I') 
  {
    if(Protocol == BSNL_MH)strcat(RESP_BUFFER,"NR*");
     else if(Protocol == UK)strcat(RESP_BUFFER,"IN*");
    else strcat(RESP_BUFFER,"01");
  }
  else 
  {
  if(Protocol == UK)strcat(RESP_BUFFER,"IF*");
  else strcat(RESP_BUFFER,"00");
  } 

  
}

void SendResp(void)
{
  if(Flag_ServerConf[MAIN]){Flag_ServerConf[MAIN] = RESET;Modem_PutString("AT+QISEND=0");}                                                  // GPRS DATA SEND AT COMMAND 
  else if(Flag_ServerConf[TER]){Flag_ServerConf[TER] = RESET; Modem_PutString("AT+QISEND=1");}   
  else if(Flag_ServerConf[EMR]){Flag_ServerConf[EMR] = RESET; Modem_PutString("AT+QISEND=2");}   
  mSec_Delay(100);
  
  if(Flag_H_A_SRVR == SET && RESP_BUFFER[0] != 0){
    Flag_H_A_SRVR = RESET; 
    Serial_PutString_GPRS(RESP_BUFFER);
  }
  else if(strlen(GPRS_SendBuffer) > 10)
  {
    Serial_PutString_GPRS("$,GPRS,");
    Serial_PutString_GPRS(GPRSData.IMEI_No);
    Serial_PutString_GPRS(",");
    Serial_PutString_GPRS("OK!\n");
    Serial_PutString_GPRS(GPRS_SendBuffer);
  }
  
  
  Serial_SendData_GPRS(10);mSec_Delay(10);     // SEND DATA FOR UPLOADING THEN LF LF
  Serial_SendData_GPRS(26);WAIT_MODEM_RESP(5);                                  // TERMINAE STRING & WAIT MODEM RESPONSE 

  mSec_Delay(500);
  
  if(Flag_TCPCloseAfterResp[MAIN] == SET){Flag_TCPCloseAfterResp[MAIN] = RESET; Flag_TCPConnect[MAIN] = RESET; Modem_PutString("AT+QICLOSE=0");  }
  if(Flag_TCPCloseAfterResp[TER] == SET){Flag_TCPCloseAfterResp[TER] = RESET;   Flag_TCPConnect[TER] = RESET;  Modem_PutString("AT+QICLOSE=1"); }
  if(Flag_TCPCloseAfterResp[EMR] == SET){Flag_TCPCloseAfterResp[EMR] = RESET;   Flag_TCPConnect[EMR] = RESET;  Modem_PutString("AT+QICLOSE=2"); }
  WAIT_MODEM_RESP(5);
}

void CC_Data(uint8_t SRC)
{
    memset(GPRS_SendBuffer,0,100);
    memset(CC_Source,0,50);
    switch(Protocol)
    {
//    case DIMTS_PC     :  
//                         switch(SRC)
//                         {
//                            case 0 : sprintf(CC_Source," %s,",GPRSData.Mobile_No);break;
//                            case 1 : sprintf(CC_Source,"USB,");break;
//                            case 2 : sprintf(CC_Source,"%s,",SRVR_IP[0]);break;
//                            case 3 : sprintf(CC_Source,"%s,",SRVR_IP[1]);break;
//                            default :sprintf(CC_Source,"USB,");break; break;                            
//                         }
//                         switch(CC_Bits)
//                         {
//                            case 1 : strcat(CC_Source,"SETPS,");break;         //SETPS 
//                            case 3 : strcat(CC_Source,"SETSS,");break;
//                            case 2 : strcat(CC_Source,"SETTS,");break;
//                            case 4 : strcat(CC_Source,"SETMOB,");break;
//                            case 5 : strcat(CC_Source,"SETST,");break;
//                            case 6 : strcat(CC_Source,"SETVEHID,");break;
//                            case 7 : strcat(CC_Source,"SETDOP,");break;
//                            case 8 : strcat(CC_Source,"SETCP,");break;
//                            case 9 : strcat(CC_Source,"SETUI,");break;
//                            case 10 : strcat(CC_Source,"SETUI,");break;
//                            case 33 : 
//                            case 11 : strcat(CC_Source,"SETUI,");break;
//                            case 40 : strcat(CC_Source,"SETTD,");break;
//                            case 13 : strcat(CC_Source,"SETTD,");break;
//                            case 14 : strcat(CC_Source,"SETTD,");break;
//                            case 15 : strcat(CC_Source,"SETTD,");break;
//                            case 16 : strcat(CC_Source,"SETED,");break;
//                            case 17 : strcat(CC_Source,"SETPROTO,");break;
//                            case 18 : strcat(CC_Source,"SETOFFSET,");break;
//                            case 19 : strcat(CC_Source,"RST,");break;
//                            case 20 : strcat(CC_Source,"SETSWAP,");break;
//                            case 21 : strcat(CC_Source,"SETMEMS,");break;
//                            case 22 : strcat(CC_Source,"SETEBL,");break;
//                            case 23 : strcat(CC_Source,"SETSAT,");break;
//                            case 24 : strcat(CC_Source,"SETTT,");break;
//                            case 25 : strcat(CC_Source,"SETSP,");break;
//                            case 26 : strcat(CC_Source,"SETUI,");break;
//                            case 12 : strcat(CC_Source,"CLRSOS"); Flag_GenCC = SET; break;
//                            
//                            default : break;
//                         }
//      
//                        memset(GPRS_SendBuffer,0,100);
//                        
////                        if(CC_Bits < 27)
////                        {
////                          if(strstr((char*)Config_Buffer,"SET") || strstr((char*)GPRS_MsgBuffer,"SET"))strcat(CC_Source,"SET:");
////                          else if(strstr((char*)Config_Buffer,"GET") || strstr((char*)GPRS_MsgBuffer,"GET"))strcat(CC_Source,"GET:");
////                          else if(strstr((char*)Config_Buffer,"CLR") || strstr((char*)GPRS_MsgBuffer,"CLR"))strcat(CC_Source,"CLR:");
////                        }
//                        
//                        switch(CC_Bits)
//                         {
//                            case 1  : sprintf(GPRS_SendBuffer,"%s:%d ", SRVR_IP[0],SRVR_Port[0]); CC_Bits = 1; break;         //SETPS 
//                            case 3  : sprintf(GPRS_SendBuffer,"%s:%d ", SRVR_IP[2],SRVR_Port[2]); CC_Bits = 2; break;
//                            case 2  : sprintf(GPRS_SendBuffer,"%s:%d ", SRVR_IP[1],SRVR_Port[1]); CC_Bits = 3; break;
//                            case 4  : sprintf(GPRS_SendBuffer,"%s ", Vehicle.Master_No[0]); CC_Bits = 4; break;
//                            case 6  : sprintf(GPRS_SendBuffer,"%s ", Vehicle.VRN); CC_Bits = 6;break;
//                            case 8  : sprintf(GPRS_SendBuffer,"%s ", GPRSData.SET_APN); CC_Bits = 8; break;
//                            case 9  : sprintf(GPRS_SendBuffer,"A,%d ", Active_Time); CC_Bits = 9; break;
//                            case 10 : sprintf(GPRS_SendBuffer,"O,%d ", StandBy_Time); CC_Bits = 9; break;
//                            case 11 : sprintf(GPRS_SendBuffer,"H,%d ", HLTH_FRQ); CC_Bits = 9; break;
//                            case 40 : sprintf(GPRS_SendBuffer,"HA,%.2f ", HA); CC_Bits = 9; break;
//                            case 13 : sprintf(GPRS_SendBuffer,"HB,%.2f ", HB); CC_Bits = 9; break;
//                            case 14 : sprintf(GPRS_SendBuffer,"RT,%d ", RT); CC_Bits = 9; break;
//                            case 15  : sprintf(GPRS_SendBuffer,"SL,%d ", Speed_Limit); CC_Bits = 10; break;
//                            case 16  : sprintf(GPRS_SendBuffer,"%d ", ED_Time); CC_Bits = 10; break;
//                            case 19 : if(strstr((char*)Config_Buffer,"RST#0")){sprintf(GPRS_SendBuffer,"RST#0,0"); Flag_MODULE_M66_RST = SET; CC_Bits = 19;} 
//                                      else if(strstr((char*)Config_Buffer,"RST#1"))
//                                      {
//                                        sprintf(GPRS_SendBuffer,"RST#1,0");                                        
//                                        Flag_MODULE_M66_RST = SET;
//                                        CC_Bits = 19;
//                                        TCP_BackCnt[MAIN] = 0;
//                                        TCP_BackCnt[TER] = 0;
//                                        EMRGY_BKP_No = 0;
//                                        
//                                        RTC_WriteBackupRegister(RTC_BKP_DR0,(TCP_BackCnt[MAIN] << 16 | TCP_BackCnt[TER]));
//                                        char loc_buffer[50]; uint32_t FlashAddress;      
//                                        FlashAddress = SPIFLASH_CONFIG;
//                                        memset(loc_buffer,0,50);
//                                        sprintf(loc_buffer,"Backup1-%hu,Backup2-%hu,EMRGY-%hu",TCP_BackCnt[MAIN],TCP_BackCnt[TER],EMRGY_BKP_No);  
//                                           
//                                        if(Flag_SPIOK == SET)
//                                        {
//                                          SPI_FLASH_SectorErase(FlashAddress);
//                                          SPI_FLASH_PageWrite(loc_buffer,FlashAddress,strlen(loc_buffer));
//                                        };                                        
//                                      }
//                                      break;
//                            case 26 : sprintf(GPRS_SendBuffer,"E,%d ", ES_Time);CC_Bits = 26; break;
//                            case 27 : sprintf(GPRS_SendBuffer,"ON "); CC_Bits = 15; break;
//                            case 28 : sprintf(GPRS_SendBuffer,"OFF ");CC_Bits = 15; break;
//                            case 30 : strcat(GPRS_SendBuffer,RESP_BUFFER);CC_Bits = 0; break;
//                            case 31 : sprintf(CC_Source,"0,0,0 "); CC_Bits = 5; break;
//                            case 32 : sprintf(CC_Source,"0,0,0 "); CC_Bits = 10; break;
//                            case 33 : sprintf(CC_Source,"0,0,0 "); CC_Bits = 11; break;
//                            case 12 : CC_Bits = 11; break;
//                            default : sprintf(CC_Source,"0,0,0 ");break;
//                         }
//                        strcat(CC_Source,GPRS_SendBuffer);
//                        memset(GPRS_SendBuffer,0,sizeof(GPRS_SendBuffer));
//                        break;
//                         
//                         break;
    case UK_PC        :  
                        switch(SRC)
                        {
                          case 0 : sprintf(CC_Source,"SMS,CFG_GPR,1");break;
                          case 1 : sprintf(CC_Source,"USB,CFG_GPR,1");break;
                          case 2 : sprintf(CC_Source,"SERVER1,CFG_GPR,1");break;
                          case 3 : sprintf(CC_Source,"SERVER3,CFG_GPR,1");break;
                          default : break;
                            
                        }
                        break;
                        
    case BSNL_MH      :  
                        memset(GPRS_SendBuffer,0,100);
                        switch(SRC)
                        {
                          case 0 : sprintf(CC_Source,"%s,",GPRSData.Mobile_No);break;
                          case 1 : sprintf(CC_Source,"USB,");break;
                          case 2 : sprintf(CC_Source,"%s,",SRVR_IP[0]);break;
                          case 3 : sprintf(CC_Source,"%s,",SRVR_IP[1]);break;
                          default :sprintf(CC_Source,"USB,");break; break;                            
                        }
                        
                        if(CC_Bits < 27)
                        {
                          if(strstr((char*)Config_Buffer,"SET") || strstr((char*)GPRS_MsgBuffer,"SET"))strcat(CC_Source,"SET:");
                          else if(strstr((char*)Config_Buffer,"GET") || strstr((char*)GPRS_MsgBuffer,"GET"))strcat(CC_Source,"GET:");
                          else if(strstr((char*)Config_Buffer,"CLR") || strstr((char*)GPRS_MsgBuffer,"CLR"))strcat(CC_Source,"CLR:");
                        }
                        
                        switch(CC_Bits)
                         {
                            case 1  : sprintf(GPRS_SendBuffer,"GIP,%s:%d", SRVR_IP[0],SRVR_Port[0]); CC_Bits = 1; break;         //SETPS 
                            case 2  : sprintf(GPRS_SendBuffer,"PIP,%s:%d", SRVR_IP[1],SRVR_Port[1]); CC_Bits = 2; break;
                            case 3  : sprintf(GPRS_SendBuffer,"EIP,%s:%d", SRVR_IP[2],SRVR_Port[2]); CC_Bits = 3; break;
                            case 4  : sprintf(GPRS_SendBuffer,"SOS,%s", Vehicle.Master_No[0]); CC_Bits = 4; break;
                            case 5  : sprintf(GPRS_SendBuffer,"OSL,%d", Speed_Limit); CC_Bits = 10; break;
                            case 6  : sprintf(GPRS_SendBuffer,"VRN,%s", Vehicle.VRN); CC_Bits = 6;break;
                            case 8  : sprintf(GPRS_SendBuffer,"APN,%s", GPRSData.SET_APN); CC_Bits = 8; break;
                            case 9  : sprintf(GPRS_SendBuffer,"LOGS,%d", Active_Time); CC_Bits = 9; break;
                            case 10 : sprintf(GPRS_SendBuffer,"LOG2,%d", StandBy_Time); CC_Bits = 9; break;
                            case 11 : sprintf(GPRS_SendBuffer,"HPTI,%d", HLTH_FRQ); CC_Bits = 9; break;
                            case 13 : sprintf(GPRS_SendBuffer,"PFG,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f",GF[0].LAT[0],GF[0].LON[0],GF[0].LAT[1],GF[0].LON[1],GF[0].LAT[2],GF[0].LON[2],GF[0].LAT[3],GF[0].LON[3]); CC_Bits = 13;break;
                            case 14 : sprintf(GPRS_SendBuffer,"EPTI,%d", ES_Time); CC_Bits = 9; break;
                            case 19 : if(strstr((char*)Config_Buffer,"RST#0")){sprintf(GPRS_SendBuffer,"RST#0,0"); Flag_MODULE_M66_RST = SET; CC_Bits = 19;} 
                                      else if(strstr((char*)Config_Buffer,"RST#1"))
                                      {
                                        sprintf(GPRS_SendBuffer,"RST#1,0");                                        
                                        Flag_MODULE_M66_RST = SET;
                                        CC_Bits = 19;
                                        TCP_BackCnt[MAIN] = 0;
                                        TCP_BackCnt[TER] = 0;
                                        EMRGY_BKP_No = 0;
                                        
                                        RTC_WriteBackupRegister(RTC_BKP_DR0,(TCP_BackCnt[MAIN] << 16 | TCP_BackCnt[TER]));
                                        char loc_buffer[50]; uint32_t FlashAddress;      
                                        FlashAddress = SPIFLASH_CONFIG;
                                        memset(loc_buffer,0,50);
                                        sprintf(loc_buffer,"Backup1-%hu,Backup2-%hu,EMRGY-%hu",TCP_BackCnt[MAIN],TCP_BackCnt[TER],EMRGY_BKP_No);  
                                           
                                        if(Flag_SPIOK == SET)
                                        {
                                          SPI_FLASH_SectorErase(FlashAddress);
                                          SPI_FLASH_PageWrite(loc_buffer,FlashAddress,strlen(loc_buffer));
                                        };                                        
                                      }
                                      break;
                            case 26 : sprintf(GPRS_SendBuffer,"EMTD,%d", ED_Time);CC_Bits = 26; break;
                            case 27 : sprintf(GPRS_SendBuffer,"IMON,ON"); CC_Bits = 15; break;
                            case 28 : sprintf(GPRS_SendBuffer,"IMOFF,OFF");CC_Bits = 15; break;
                            case 30 : strcat(GPRS_SendBuffer,RESP_BUFFER);CC_Bits = 0; break;
                            case 31 : sprintf(CC_Source,"0,0,0"); CC_Bits = 5; break;
                            case 32 : sprintf(CC_Source,"0,0,0"); CC_Bits = 10; break;
                            case 33 : sprintf(CC_Source,"0,0,0"); CC_Bits = 11; break;
                            default : sprintf(CC_Source,"0,0,0");break;
                         }
                        strcat(CC_Source,GPRS_SendBuffer);
                        memset(GPRS_SendBuffer,0,sizeof(GPRS_SendBuffer));
                        break;
    default           : break;        
    }
    if(Flag_OTACFG == RESET)
    {
      Flag_OTACFG = SET;
      
      Flag_MAIN_PKT = SET;
      Flag_TER_PKT = SET;
      ServerHit_Time = 3;
      TER_ServerHit_Time = TER_HitTime + 3;
    }
}


void CC_Data_TER(uint8_t SRC)
{
 memset(CC_Source_TER,0,50);
 memset(GPRS_SendBuffer,0,100);
 
 switch(SRC)
    {
    case 0 :  CC_Source_TER[0] = 'S';strncat(CC_Source_TER,GPRSData.Mobile_No,strlen(GPRSData.Mobile_No));break;
    case 1 :  CC_Source_TER[0] = 'U';strcat(CC_Source_TER,"SERIAL");break;
    case 2 :  CC_Source_TER[0] = 'G'; sprintf(GPRS_SendBuffer,"%s",SRVR_IP[0]); strcat(CC_Source_TER,GPRS_SendBuffer);break;
    case 3 :  CC_Source_TER[0] = 'G'; sprintf(GPRS_SendBuffer,"%s",SRVR_IP[1]); strcat(CC_Source_TER,GPRS_SendBuffer);break;
    default : break;
    }
          
    memset(GPRS_SendBuffer,0,sizeof(GPRS_SendBuffer));
 
    if(CC_Bits < 27)
    {
      if(strstr((char*)Config_Buffer,"SET") || strstr((char*)GPRS_MsgBuffer,"SET"))strcat(CC_Source_TER,"SET");
      else if(strstr((char*)Config_Buffer,"GET") || strstr((char*)GPRS_MsgBuffer,"GET")){ strcat(CC_Source_TER,"GET");  }
      else if(strstr((char*)Config_Buffer,"CLR") || strstr((char*)GPRS_MsgBuffer,"CLR")){strcat(CC_Source_TER,"CLR");  }
    }
    
 
   switch(CC_Bits)
   {
    case 1 : strcat(CC_Source_TER,"PS,");break;         //SETPS 
    case 2 : strcat(CC_Source_TER,"TS,");break;
    case 3 : strcat(CC_Source_TER,"SS,");break;
    case 4 : strcat(CC_Source_TER,"MOB,");break;
    case 5 : strcat(CC_Source_TER,"ST,");break;
    case 6 : strcat(CC_Source_TER,"VEHID,");break;
    case 7 : strcat(CC_Source_TER,"DOP,");break;
    case 8 : strcat(CC_Source_TER,"CP,");break;
    case 9 : strcat(CC_Source_TER,"UI,");break;
    case 10 : strcat(CC_Source_TER,"TD,");break;
    case 11 : strcat(CC_Source_TER,"EIP,");break;
    case 12 : strcat(CC_Source_TER,"CLRSOS,");break;
    case 13 : strcat(CC_Source_TER,"GEO,");break;
    case 14 : strcat(CC_Source_TER,"FS,");break;
    case 15 : strcat(CC_Source_TER,"IMMOB,");break;
    case 16 : strcat(CC_Source_TER,"TA,");break;
    case 17 : strcat(CC_Source_TER,"PROTO,");break;
    case 18 : strcat(CC_Source_TER,"OFFSET,");break;
    case 19 : strcat(CC_Source_TER,"RST,");break;
    case 20 : strcat(CC_Source_TER,"SWAP,");break;
    case 21 : strcat(CC_Source_TER,"MEMS,");break;
    case 22 : strcat(CC_Source_TER,"EBL,");break;
    case 23 : strcat(CC_Source_TER,"SAT,");break;
    case 24 : strcat(CC_Source_TER,"TT,");break;
    case 25 : strcat(CC_Source_TER,"SP,");break;
    case 26 : strcat(CC_Source_TER,"ED,");break;
    case 31 : strcat(CC_Source_TER,"SETST,");break;
    case 32 : strcat(CC_Source_TER,"SETTD,");break;
    case 33 : strcat(CC_Source_TER,"SETEIP,");break;
    default : break;
   }
 
  
}


static void Refresh_Data(void)
{
  char loc_buffer[50];
  uint32_t FlashAddress = 0;
  
  memset(loc_buffer,0,50);
  TCP_BackCnt[MAIN] = 0;
  TCP_BackCnt[TER] = 0;
  EMRGY_BKP_No = 0;

  RTC_WriteBackupRegister(RTC_BKP_DR0,(TCP_BackCnt[MAIN] << 16 | TCP_BackCnt[TER]));
          
  FlashAddress = SPIFLASH_CONFIG;
  memset(loc_buffer,0,50);
  sprintf(loc_buffer,"Backup1-%hu,Backup2-%hu,EMRGY-%hu",TCP_BackCnt[MAIN],TCP_BackCnt[TER],EMRGY_BKP_No);  
   
  if(Flag_SPIOK == SET)
    {
     SPI_FLASH_SectorErase(FlashAddress);
     SPI_FLASH_PageWrite(loc_buffer,FlashAddress,strlen(loc_buffer));
    }
   
   EMRGY_UPLD = 0;
   EMRGY_PKT_No = 0;
   BKP_Uploaded[MAIN]  = 0;
   BKP_Uploaded[TER]   = 0;
   SHOOT_CNT[MAIN]     = 0;
   SHOOT_CNT[TER]      = 0;
   Upload_CNT[MAIN]    = 0;
   Upload_CNT[TER]     = 0;
   RAM_BakCnt[MAIN]    = 0;
   RAM_BakCnt[TER]     = 0;
   
   if(Flag_TCPConnect[MAIN] == SET){Flag_TCPConnect[MAIN] = RESET; Modem_PutString("AT+QICLOSE=0"); WAIT_MODEM_RESP(5);}
   if(Flag_TCPConnect[TER]  == SET){Flag_TCPConnect[TER]  = RESET; Modem_PutString("AT+QICLOSE=1"); WAIT_MODEM_RESP(5);}
   if(Flag_TCPConnect[EMR]  == SET){Flag_TCPConnect[EMR]  = RESET; Modem_PutString("AT+QICLOSE=2"); WAIT_MODEM_RESP(5);}
   
   Frame_Num = 0;
   Frame_Num_TER = 0;  
   Save_EMR(); //write to register in function
   RTC_WriteBackupRegister(RTC_BKP_DR1,((Frame_Num_TER << 8) | (Flag_PowerOff))); 
   
   memset(&SHOOT_PKTS[MAIN][0][0],0,3840);
   memset(&SHOOT_PKTS[TER][0][0],0,3840);
   memset(&RAM_BACKUP[MAIN][0][0],0,3840);
   memset(&RAM_BACKUP[TER][0][0],0,3840);
   memset(&EMRGY_PKT[0][0],0,1792);   
   
   
}
/*******************************************************************************
* Function Name : SET_RTC
* Description   : SET RTC CLOCK DATE & TIME   
* Input         : None
* Output        : None
* Return        : None
*******************************************************************************/
void SET_RTC(void)
{

    
    uint8_t  DD,MH,YY;
   
   
    DD = 0,
    MH = 0,
    YY = 0;
   

    DD = (Date[0] - '0')*10 + Date[1]- '0';
    MH = (Date[2] - '0')*10 + Date[3]- '0';
    YY = (Date[6] - '0')*10 + Date[7]- '0';
     
    RTC_ITConfig(RTC_IT_ALRA, DISABLE);
    
    if(RTC_Time.RTC_Hours > 12)RTC_Time.RTC_H12     = RTC_H12_PM;
    else RTC_Time.RTC_H12     = RTC_H12_AM;
    
    RTC_Date.RTC_WeekDay = 0;
    RTC_Date.RTC_Date    = DD;
    RTC_Date.RTC_Month   = MH;
    RTC_Date.RTC_Year    = YY;

    RTC_SetTime(RTC_Format_BIN, &RTC_Time); 
    RTC_SetDate(RTC_Format_BIN, &RTC_Date);
    
    RTC_ITConfig(RTC_IT_ALRA, ENABLE);
      
}
/*******************************************************************************
* Function Name : Save_EMR
* Description   : Save the emergency status on BKP Reg 3 with frame NUM Primary server   
* Input         : None
* Output        : None
* Return        : None
*******************************************************************************/
void Save_EMR(void)
{
   uint32_t var;
   var = 0;
   
   var = (Frame_Num << 8) | Flag_Emrgcy;
   RTC_WriteBackupRegister(RTC_BKP_DR3,var);
}
/*******************************************************************************
* Function Name : GET_SYS_TIME
* Description   : Get system time while debugging use   
* Input         : None
* Output        : None
* Return        : None
*******************************************************************************/
#if defined(DEBUG_ENB)

void GET_SYS_TIME(void)
{
  
  time_t now;
  struct tm * ts;
  char buf [80];
  char *Ptr;
  char GETBUF[10];
  
   now = time(NULL);                                                                                       // initialise time 
   ts = localtime(&now);                                                                                 // read time 
   strftime(buf,80,"%a %Y-%m-%d %H:%M:%S %Z", ts);                    // printf in buffer

   Ptr = NULL;
   Ptr = &buf[0];
   Ptr = Ptr + 4;
   Date[4] = *Ptr;Ptr++;
   Date[5] = *Ptr;Ptr++;
   Date[6] = *Ptr;Ptr++;
   Date[7] = *Ptr;Ptr += 2;
   Date[2] = *Ptr;Ptr++;
   Date[3] = *Ptr;Ptr += 2;
   Date[0] = *Ptr;Ptr++;
   Date[1] = *Ptr;Ptr += 2;
   
   memset(GETBUF,0,10);
   Ptr += 6;
   GETBUF[4] = *Ptr;Ptr++;
   GETBUF[5] = *Ptr;Ptr -= 4;
   GETBUF[2] = *Ptr;Ptr++;
   GETBUF[3] = *Ptr;Ptr -= 4;
   GETBUF[0] = *Ptr;Ptr++;
   GETBUF[1] = *Ptr;
   
    RTC_HH = (GETBUF[0] - '0')*10 + GETBUF[1]- '0';
    RTC_MM = (GETBUF[2] - '0')*10 + GETBUF[3]- '0';
    RTC_SS = (GETBUF[4] - '0')*10 + GETBUF[5]- '0';
   
   SET_RTC(); 
}

#endif
