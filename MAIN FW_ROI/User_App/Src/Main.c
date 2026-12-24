/******************** (C) COPYRIGHT 2018 EDS INDIA *****************************
* File Name     : Main.c					               *
* Author        : DILEEP SINGH                                                 *
* Date          : 24/01/2018                                                   *
* Description   : This is main file of Micro-controller     		       *
--------- Defination for Bkp Register -----------------------------------------*
* BKP_DR_0      : Main Server Backup Count "TCP_BackCnt[MAIN]"                 *
* BKP_DR_1      : Tertiary Frame Number && Flag_PowerOff                       *
* BKP_DR_2      : STOP MODE TIME                                               *
* BKP_DR_3      : FRAME NUMBER  && Flag_Emrgcy                                 *
* BKP_DR_4      : RTC TIME OR IAP Call                                         *
* REMARK        : THIS VERSION IS TO FOCUS ON AIS-140                          *

******************Revision History *********************************************
1. SW : V-1.0.0 : ICAT Testing & before finalising Protocol



*******************************************************************************/

#include "Main.h"
#include "App_Init.h"                                                           // STARTUP APP FUNCTIONS 


#if defined(DEBUG_ENB)
FlagStatus Flag_GETTIME;
#endif

// main.c 530 ,line
// ACTV number extract by , changes

FlagStatus Flag_OB_APLY;

void CONFIG_OB(void);

extern void INIT_SYSTEM(void);
extern void MCU_STNDBY(void);
extern void INIT_GPRS_Modem(void);
extern void Hit_TCPServer(unsigned char SRVR);
extern void Read_SMS(void);
extern void Send_SMS(uint8_t,FlagStatus);
extern void Get_CellLocation(void);
extern void Check_Signal_Nw_GPRS(void);
extern void Check_Config(void);
extern void Get_NBRData(void);
extern void Swap_OPS(void);
extern void TAKE_FUL_BKP(void);
extern void Ack_Upload(uint8_t SRVR);
/*---------- STATIC FUNCTION & VARIABLE --------------------------------------*/
static FlagStatus 
Flag_AckDFU;                                                                    // DFU CONFIRMATION  

/*---------- FLAGS -----------------------------------------------------------*/
FlagStatus
Flag_INIT,
Flag_SaveODO,
Flag_Warning,
Flag_H_A_SRVR,
Flag_H_A_SMS,
Flag_HitTime,

Flag_ACK[3],
Flag_SWAP_ENB,

Flag_WKP,

Flag_SMS_EMRN,
Flag_SMS_EMRF,
Flag_SMS_OVS,
Flag_SMS_TL,
Flag_SMS_GE,
Flag_SMS_GX,

Flag_Ser_Err,


Flag_USN,
Flag_SER_SYNErr,
Flag_STK_RPLY_GVN,
Flag_CheckNBR,
Flag_GETMNO,
Flag_GETIMEI,
Flag_Hit_EMRServ,
Flag_STDBY,

Flag_GetStatus,                                                                 // GET DEVICE STATUS ALONG WITH VEHICLE 0,1,2,3 : Power On, stationary, moving, internal battery

Flag_Warm,
Flag_Cold,
Flag_Hot,
Flag_NewConf,
Flag_TestMode,                                                                  // Test Mode 
Flag_SelfTest,                                                                  // ENTER INTO DEVICE TEST MODE 

Flag_BattLo_Alert,
Flag_EMG_SMS,

Flag_IBVChg,

Flag_SysReset,

Flag_URC,                                                                      // UNSOLICITED RESULT CODE OF CELL TOWERS
Flag_MODULE_M66_RST,
Flag_STK_RPLY,
 
Flag_FalseLED_OFF,

Flag_CheckCell,                                                                 // CHECK FOR CELL CHANGE 
Flag_BackupUpload[2],                                                              // UPLOADING BACKUP DATA 
Flag_SMSReady,                                                                  // NEW SMS READY TO READ 
Flag_SMSRead,                                                                   // NEW SMS ARRIVED 
Flag_ChkSMS,                                                                    // CHECK FOR NEW SMS 
Flag_MsgME;                                                                     // MESSAGE DELIVERED TO ME 

/*---------- INTERGERS -------------------------------------------------------*/
uint8_t
SMS_ID,
ReHit_Time,
FOTA_IMAGE,
DS,                                                                             // DEVICE STATUS
GS_Time,                                                                        // GET DEVICE STATUS TIMER 
EM_Tout;

uint16_t 
Idle_Time,
Send_BKPTime[2];

float 
Avg_Speed;

char GP_Buffer[30];



extern FlagStatus 
Flag_TxENB,
Flag_LogIn,
Flag_Debug_GPRS,
Flag_DeepSleep,
Flag_Serial;

extern char 
DFU_Mob[16],
TCP_ServerData[256];

extern uint16_t 
StopMode_Time,
TER_ServerHit_Time;


#if   (defined ( __CC_ARM ))
  __IO uint32_t VectorTable[48] __attribute__((at(0x20000000)));
#elif (defined (__ICCARM__))
#pragma location = 0x20000000
  __no_init __IO uint32_t VectorTable[48];
#elif defined   (  __GNUC__  )
  __IO uint32_t VectorTable[48] __attribute__((section(".RAMVectorTable")));
#elif defined ( __TASKING__ )
  __IO uint32_t VectorTable[48] __at(0x20000000);
#endif

int main()
{
  uint32_t i = 0; 
  /*------------ Copying Application to vector table ---------------------------*/  
  __disable_irq();
  
  for(i = 0; i < 48; i++)
  {
    VectorTable[i] = *(__IO uint32_t*)(APPLICATION_ADDRESS + (i<<2));
  }
  __enable_irq();

  /* RESET the SYSCFG peripheral clock */
  RCC_APB2PeriphResetCmd(RCC_APB2Periph_SYSCFG, ENABLE); 
  
  /* Enable the SYSCFG peripheral clock */
  RCC_APB2PeriphClockCmd(RCC_APB2Periph_SYSCFG, ENABLE);
  
  /* Remap SRAM at 0x00000000 */
  SYSCFG_MemoryRemapConfig(SYSCFG_MemoryRemap_SRAM);
  
  /* Disable the SYSCFG peripheral clock */
  RCC_APB2PeriphClockCmd(RCC_APB2Periph_SYSCFG, DISABLE);

#if defined(DEBUG_ENB) 
  /*----- ENABLE DEBUGGER FOR LOW POWER MODES --------------------------------*/
//  DBGMCU_APB1PeriphConfig(DBGMCU_IWDG_STOP,ENABLE);                             // DISABLE IWDG IN DEBUG MODE
//  DBGMCU_Config(DBGMCU_STOP,ENABLE);                                            // ENABLE DEBUG IN STOP MODE
//  DBGMCU_Config(DBGMCU_STANDBY,ENABLE);                                         // ENABLE DEBUG IN STANDBY MODE 
//  IP_Debug();
#endif

/*----------------------------------------------------------------------------*/   

    
  INIT_SYSTEM();

/*-------------- CHECK FIRMWARE UPGRADE REGISTER -----------------------------*/
  if((RTC_ReadBackupRegister(RTC_BKP_DR4) == 'P') && Flag_AckDFU == RESET)Flag_AckDFU = SET; 

  INIT_APP();                                              // INITIALIZE APP @ STARTUP
  MEMS_INIT();
  Flag_INIT = SET;
  PL_OFF;
  
#if defined(DEBUG_ENB)   
   
//  sprintf(Last_Lat,"28.609632");
//  sprintf(Last_Lon,"077.103114");
//  Flag_Debug_GPRS = SET;
//  Flag_LogIn = SET;
//  Flag_TxENB = SET;
//  Flag_GETTIME = SET;
#endif  
  
  
//  Flag_Debug_GPRS = SET;
//  Flag_LogIn      = SET;
//  Flag_TxENB      = SET;  
/*--------------------- Main While Loop --------------------------------------*/  

  while(1)
  {
    
#if defined(DEBUG_ENB)   
   // if(Flag_GETTIME){Flag_GETTIME = RESET;GET_SYS_TIME();SET_RTC();}
#endif    
    
    
    
    if((Flag_SET_RTC == SET) && (atoi(&GNSSData.DATE[4]) > 2023)) 
    {
      Flag_SET_RTC = RESET;
      SET_RTC();
    }
    
   if(Flag_OB_APLY == SET)
   {
     Flag_OB_APLY = RESET;
     CONFIG_OB();    
   }
   if(Flag_INIT == RESET)Flag_INIT = SET;   
      
   
   if(Flag_GPRSFix == SET && Flag_GNSSFix == RESET && RTC_Time.RTC_Hours < 1)
   {
     Modem_PutString("AT+CCLK?");WAIT_MODEM_RESP(5);
     if(Flag_ModemOK)
     {
       char *C = strstr(GPRS_Buffer,"CLK:");
       if(C > 0)
       {
         Date[0] = *(C+12);
         Date[1] = *(C+13);
         Date[2] = *(C+9);
         Date[3] = *(C+10);
         Date[4] = '2';
         Date[5] = '0';
         Date[6] = '2';
         Date[7] = *(C+7);
         
         RTC_Time.RTC_Hours = (*(C+15)-'0')*10 + (*(C+16)-'0');
         RTC_Time.RTC_Minutes = (*(C+18)-'0')*10 + (*(C+19)-'0');
         RTC_Time.RTC_Seconds = (*(C+21)-'0')*10 + (*(C+22)-'0');
         SET_RTC();
       }
     }
   }

    if(Flag_STDBY == SET)
    {
      if(TCP_BackCnt[0] ==0 && TCP_BackCnt[1] == 0)
      {
        if(ServerHit_Time > 60)
        {
          SET_RTC();
          Flag_STDBY = RESET;
          RTC_WriteBackupRegister(RTC_BKP_DR4,(((RTC_Time.RTC_Hours*3600)+(RTC_Time.RTC_Minutes*60)+RTC_Time.RTC_Seconds) << 8) | 'T');
          RTC_WriteBackupRegister(RTC_BKP_DR2,((ServerHit_Time << 16) | 'S'));  
          if(Flag_SaveODO == SET){Flag_SaveODO = RESET; Write_Oddo();}
          TAKE_FUL_BKP();

          //Modem_PutString("AT+QRIMODE=2");WAIT_MODEM_RESP(5); 
          //Modem_PutString("AT+QINDRI=1");WAIT_MODEM_RESP(5); 
          //Modem_PutString("AT+QENG=0,0");WAIT_MODEM_RESP(5); 
          //Modem_PutString("AT+CGREG=0");WAIT_MODEM_RESP(5); 
          MCU_STNDBY();    
        }
        else 
        {
          if(Current_Hit_Time != StopMode_Time)
          {
            Current_Hit_Time = StopMode_Time;
          }
        }
      }
    }
    
    if(Flag_Warning == SET)
    {
      Flag_Warning = RESET;
      if(Flag_Serial_IAP)
      {
        Flag_Serial_IAP = RESET;
        Send_SMS(WARNING,RESET);
        Flag_Serial = SET;
        Serial_PutString_232(GPRS_SendBuffer,3);
        Flag_Serial = RESET;
        Flag_USN = RESET;
        Flag_Ser_Err = RESET;

      }
      else Send_SMS(WARNING,SET);
    }
    if(Flag_USN == SET)
    {
      Flag_USN = RESET;
      Flag_Serial = SET;
      Serial_PutString_232("OK",3);
      Flag_Serial = RESET;
    }
   if(Flag_Ser_Err == SET)
   {
      Flag_Ser_Err = RESET;
      Flag_Serial = SET;
      Serial_PutString_232("INVALID ENTRY",3);
      Flag_Serial = RESET;
   }
    
    
     /*---------- TO KNOW MNO ONLY --------------------------------------------*/
    if(Flag_GETMNO == SET){Flag_GETMNO = RESET; Send_SMS(LOCATION,SET);} 
    if(Flag_H_A_SMS == SET){Flag_H_A_SMS = RESET; Send_SMS(HLTH_ACTV,SET);}
 
    
    if(Flag_FalseLED_OFF == SET)
    {
      Flag_FalseLED_OFF = RESET;
      IRNSS_ENB();                                                         // L89 FLASE 1PPS LED RESET
    }
    
#if defined(SENSORISE)
    
    if(Flag_STK_RPLY == SET)
    {
      Flag_STK_RPLY = RESET;
           
      Flag_STK_RPLY_GVN = SET;
      Modem_PutString("AT+CRSM=214,28539,0,0,12,*FFFFFFFFFFFFFFFFFFFFFFFF*");WAIT_MODEM_RESP(5); 
      Modem_PutString("AT+QSTK?");WAIT_MODEM_RESP(10);  
      if(strstr(GPRS_Buffer,"STK: 0"))
      {
       Modem_PutString("AT+QSTK=1");WAIT_MODEM_RESP(20); 
       MODULE_M66_RST();
      }
      Modem_PutString("AT+STKTR=*810301250082028281830100*");WAIT_MODEM_RESP(5); 
    }
    else if(Flag_RnR == SET)
    {
      Flag_RnR = RESET;
      Modem_PutString("AT+STKTR=*810301010482028281830100*");WAIT_MODEM_RESP(5); 
      if(Flag_TCPConnect[MAIN]){Flag_TCPConnect[MAIN] = RESET; Modem_PutString("AT+QICLOSE=0");WAIT_MODEM_RESP(5); }                           // CLOSE TCP CONNECTION IF TIMED OUT
      if(Flag_TCPConnect[TER]){ Flag_TCPConnect[TER] = RESET;  Modem_PutString("AT+QICLOSE=1");WAIT_MODEM_RESP(5); } 
      if(Flag_TCPConnect[EMR]){ Flag_TCPConnect[EMR] = RESET;  Modem_PutString("AT+QICLOSE=2");WAIT_MODEM_RESP(5); }  
      
      Modem_PutString("AT+QIDEACT");WAIT_MODEM_RESP(5); 
      
      Flag_SWAP = RESET;
      Flag_CSQErr = RESET;
      SIM_Err = 0;
      
      MODULE_M66_RST();
    }
    
#endif
#if defined(TAISYS) || defined(TAISYS_VB) ||  defined(TAISYS_AB) 
    if(Flag_STK_RNR == SET)
    {
      Flag_STK_RNR = RESET;
      if(Flag_TCPConnect[MAIN]){Flag_TCPConnect[MAIN] = RESET; Modem_PutString("AT+QICLOSE=0");WAIT_MODEM_RESP(5); }                           // CLOSE TCP CONNECTION IF TIMED OUT
      if(Flag_TCPConnect[TER]){ Flag_TCPConnect[TER] = RESET;  Modem_PutString("AT+QICLOSE=1");WAIT_MODEM_RESP(5); } 
      if(Flag_TCPConnect[EMR]){ Flag_TCPConnect[EMR] = RESET;  Modem_PutString("AT+QICLOSE=2");WAIT_MODEM_RESP(5); }  
      
      Modem_PutString("AT+QIDEACT");WAIT_MODEM_RESP(5); 
      
      Flag_SWAP = RESET;
      Flag_CSQErr = RESET;
      SIM_Err = 0;
      
      MODULE_M66_RST();
    }

#endif
    
    if(Flag_Cold){Flag_Cold = RESET;GNSS_PutString("$PSTMCOLD");}
    if(Flag_Warm){Flag_Warm = RESET;GNSS_PutString("$PSTMWARM");}
    if(Flag_Hot) {Flag_Hot = RESET; GNSS_PutString("$PSTMHOT"); }
      
    if(Flag_GETIMEI){Send_IMEI();}

    if((Flag_NewConf == SET && Flag_SendEMRResp == RESET) || (Flag_SerialConfig == SET))
    {
      Check_Config();                 // CHECK & STORE RECIEVE CONFIGURATION FROM SERVER     
      Flag_NewConf = RESET;
    }
    else if(Flag_SER_SYNErr == SET)
    {
      Flag_SER_SYNErr = RESET;
      Send_SMS(SYN_ERR,RESET);
    }
                        
  
/*-------------- SELF TEST FUNTION CAAL TO CHECK DEVICE ----------------------*/    
    if(Flag_SelfTest == SET)
    {
      mSec_Delay(100);
      Serial_PutString_232("TEST MODE ENTERED",3);
      mSec_Delay(100);
      Serial_PutString_232("TEST MODE ENTERED",3);
      
      if(Flag_TCPConnect[MAIN]){Flag_TCPConnect[MAIN] = RESET; Modem_PutString("AT+QICLOSE=0");WAIT_MODEM_RESP(5);};
      if(Flag_TCPConnect[TER]){Flag_TCPConnect[TER]= RESET; Modem_PutString("AT+QICLOSE=1");WAIT_MODEM_RESP(5);};
      MODULE_M66(DISABLE);
      Test_Mode();
      Flag_SelfTest = RESET;     
    }
    
/*-------------- RE-INITI IF REQUESTED & CLEAR COUNTER OF SOURE FALIURE ------*/     
    if(Flag_MODULE_M66_RST == SET)
    {
      Flag_MODULE_M66_RST = RESET; 
      TAKE_FUL_BKP();
      MODULE_M66_RST();
    }                                 
    
/******************************************************************************/
/*                           NEW SMS                                          */
/******************************************************************************/
    if(strstr(GPRS_MsgBuffer,"+CMGR:"))Flag_SMSRead = SET;                      // FLAG SET TO READ SMS
    if(Flag_SMSReady == SET)                                                    // CHECK SMS READY TO READ 
    {
       if(Flag_MsgME){Modem_PutString("AT+CPMS=*ME*,*ME*,*ME*"); WAIT_MODEM_RESP(5);} // SOME TIME MESSAGE GETS DELIVERED TO ME 
       if(SMS_LOC == 0)SMS_LOC = 1;                                             // RESET SMS LOCATION
       Flag_SMSReady = RESET;                                                   // CLEAR FLAG 
       Modem_PutString("AT+CMGF=1");WAIT_MODEM_RESP(5);                         
       mSec_Delay(50);
       memset(GP_Buffer,0,30);
       sprintf((char*)GP_Buffer,"AT+CMGR=%hu",SMS_LOC);
       Modem_PutString(GP_Buffer);WAIT_MODEM_RESP(5);RespCheck = 1;
       if(Flag_MsgME)
        {
          mSec_Delay(1000);
          Modem_PutString("AT+QMGDA=*DEL ALL*");WAIT_MODEM_RESP(5);             // CLEAR ALL SMS 
          Modem_PutString("AT+CPMS=*SM*,*SM*,*SM*");WAIT_MODEM_RESP(5);
          Flag_MsgME = RESET;
        }
     };
    if(Flag_SMSRead){Read_SMS();Flag_SMSRead = RESET;}                         // NEW SMS READ 
     
    if(Flag_KeyScan == SET){Flag_KeyScan = RESET;Key_InputScan();}             // KEY SCAN EVERY 200 MILI SECOND

     
/************** RECEIVE NEARBY CELL INFO **************************************/
    
     if(Flag_URC == SET) 
     {
       Get_NBRData(); 
       Flag_URC = RESET;
     }                                                                          // GET NEARBY CELL DATA
    
      if(Flag_CheckNBR == SET)
      {
        if(NBRCell[3].SIG == 0)
        {
          Modem_PutString("AT+QENG?");
          WAIT_MODEM_RESP(5);
          EM_Tout = 25;
        }
        Flag_CheckNBR = RESET;
      }
     

/******************************************************************************/
/*                  EVERY SECOND CYCLE WORK                                   */
/******************************************************************************/
    
    if((Flag_Second == SET) && (Flag_SleepMode == RESET))             
    { 
       Flag_Second = RESET;
       GS_Time++;
       if(LastWriteTime)LastWriteTime--;                                        // Odo Meter Last write         
       if((Flag_GetStatus == SET) || (GS_Time > 30))
       {
         Flag_GetStatus = RESET;
         GS_Time = 0;
         if(Vehicle.Ignition[0] == 'I') 
         {
           if(Flag_GNSSFix == SET)
           {
             if(Avg_Speed > 4.0){DS = 2; Idle_Time = 0;}                          // Device Status = Moving
             else DS = 1;                                                       // Device Status = Stationary
           }
           else 
           {
             DS = 1;                                                            // Device Status = Stationary
             Avg_Speed = 0.0;
           }
         }
         else if(Vehicle.Battery[0] == 'C') DS = 0;                              // Device Status = Power_On Status   // change on 17082021
         else DS = 3;                                                             // Device Status = Internal Battery 

         Avg_Speed = 0;
       }

        if(FactoryTime)FactoryTime--;
        if(FactoryTime == 1)
        {
           Flag_NoUpdateFOTA = SET;
           SET_FACTORY();
           Flag_NoUpdateFOTA = RESET;
        }
       
       /* GNSS Time Activity */ 
       if(GNSS_Time <= 1 ){GNSS_Time = GNSS_INTERVAL; if(Flag_GNSSFix){Get_Location();}};
                         
                         
       if(ServerHit_Time >(Current_Hit_Time+5))ServerHit_Time = Current_Hit_Time;
       
       if(GNSS_FailCnt > 30){ GNSS_FailCnt = 0; RESET_L89();}
       if(GNSS_FailTime > 400)
       {
          GPIO_InitTypeDef GPIO_InitStructure;
          /* CONFIGURE USART2_Tx AS ALTERNATE FUNCTION PUSH-PULL USED TO TRANSMIT TO GPS */
          GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;                         // PIN CONFIGURED AS ALTERNATE FUNCTION 
          GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;                     // PIN MAX SPEED IS S50 MHz                            
          GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;                        // PIN CONFIGURED AS OPEN DRAIN 
          GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_DOWN;                       // NO PULL UP / PULL DOWN 
          GPIO_InitStructure.GPIO_Pin   = GNSS_Tx | GNSS_Rx;                    // ONLY TRANSMIT FROM GNSS
          GPIO_Init(GNSS_PORT, &GPIO_InitStructure);                            // INITIALIZE GNSS PORT
          GPIO_ResetBits(GNSS_PORT, GNSS_Tx | GNSS_Rx);
            
          GNSS_RESET;
          MODULE_L89(DISABLE);         
          GNSS_ENB_Timer = 30;      
          
       }
       
       if(Flag_GNSS_EN_Tim)                                                     // ENABLE GPS MODULE
       {
          Flag_GNSS_EN_Tim = RESET;
          SYSTEM_SW_RESET;
       }


    
       // Stuck SIM Changes when in BSNL Switch to VI & Back to Airtel - 26032025
       if(Flag_SWAP)
       {
         Flag_SWAP = RESET;
         Flag_CSQErr = RESET;
         SIM_Err = 0;
         SIM_SWAPTimer = 0;
         if(Flag_SWAP_ENB == SET)
         {
#if defined(TAISYS_AB)  
           Get_Operator();
           if(strstr (GPRSData.Operator,"BSNL"))
           {
               SP_REQ = 3; // switch to 3rd profile to reactivate SIM
               //Swap_OPS(); //Commented, 2 Times swapping when it is BSNL
               SP_REQ = 1;
           }
#endif
           Swap_OPS();
         }
       }                                                                        // SWAP SIM OPERATOR 
       
       
       if(Flag_EMG_SMS){Flag_EMG_SMS = RESET; Send_SMS(EMG,SET);}
       
       
      
      
       IWDG_ReloadCounter();                                                    // RELOAD IWDT
      
      switch(VTS_State)                                                         // DO ACT AS PER VEHICLE STATUS
      {
        
      case MODEM_INIT : if(Init_Time)Init_Time--;                               // MODEM INITIALIZATION TIME 
                        if(Init_Time == 1)Flag_ModemRdy = SET;                  // IF MODEM DOES NOT GIVES CALL READY 
                        if(Flag_NoResp == SET) Modem_PutString("AT");           // SENT AT FOR AUTOBAUDING 
                        if(Flag_ModemRdy == SET)
                         {
                           Init_Time = 0;mSec_Delay(1000);
                           INIT_GPRS_Modem();                                   // IF CALL READY                          
                           VTS_State = NORMAL;
                          }
 
                        break;    
                        
    case NORMAL     :   if((GPRSData.IMEI_No[0] == 'N') || (GPRSData.IMEI_No[0] == 0))MODULE_M66_RST();
                        if(Flag_ChkSMS == SET)                                 // CHECK SMS @10 SECONDS 
                         {
                           mSec_Delay(100);
                           Flag_ChkSMS = RESET;
                           if(SMS_LOC == 0)SMS_LOC = 1;
                           if(Flag_SMSReady == SET){Flag_SMSReady = RESET;Modem_PutString("AT+CMGF=1");WAIT_MODEM_RESP(5);};
                           memset(GP_Buffer,0,30);
                           sprintf((char*)GP_Buffer,"AT+CMGR=%hu",SMS_LOC);
                           Modem_PutString(GP_Buffer);WAIT_MODEM_RESP(5);RespCheck = 1;
                         };
                        
                        if(Flag_CheckCell){Flag_CheckCell = RESET;Check_Signal_Nw_GPRS();};
                         /*----- CELL TOWER CHANGED --------------------------*/
                         if(Flag_CellChange == SET)                             // If cell tower changed
                           {           
                             Flag_ValidNetwork = RESET; Flag_APNSet = RESET;
                             Flag_ModemOK = RESET;                         
                             Check_Signal_Nw_GPRS();
                             if(GPRSData.Signal_Strength >= VALID_SIGNAL && Flag_ValidNetwork)
                             {
                               Flag_CellChange = RESET;
                               Get_CellLocation();         
                             };
                            };
                          
                         
                          if(RTC_ReadBackupRegister(RTC_BKP_DR4) == 'X')        // SW UPDATED 
                          {
                            if(Flag_TCPConnect[1])
                            {
                               RTC_WriteBackupRegister(RTC_BKP_DR4,0);
                               memset(GPRS_SendBuffer,0,sizeof(GPRS_SendBuffer));
                               sprintf(GPRS_SendBuffer,"Firmware Update Suceess");
                               Flag_ServerConf[TER] = SET;
                               SendResp();
                               FactoryTime = 10;
                            }
                          };
                          
                          if(Flag_SendEMRResp == SET){Flag_NewConf = RESET; Flag_SendEMRResp = RESET; memset(GPRS_SendBuffer,0,sizeof(GPRS_SendBuffer)); sprintf(GPRS_SendBuffer,"OK"); SendResp();}
                         /*----- GPRS TIME ACTIVITY --------------------------*/
                         
                         if(Flag_HitServ == SET)
                         {
                           if(Flag_MAINServer == SET)
                           {
                             if(((RAM_BakCnt[MAIN] > 0) || (SHOOT_CNT[MAIN] > Upload_CNT[MAIN])) && RECHECK_CNT[MAIN] == 0)
                             {
                                
                                Hit_TCPServer(MAIN); 
                                if(Flag_HitTime)
                                {
                                  Get_HitTime(MAIN);
                                  mSec_Delay(100);
                                }
                             }
                           }
                           if(Flag_TERServer  == SET)
                           {
                             if(((RAM_BakCnt[TER] > 0) || (SHOOT_CNT[TER] > Upload_CNT[TER])) && RECHECK_CNT[TER] == 0)
                             {
                                Hit_TCPServer(TER); 
                                if(Flag_HitTime)
                                {
                                  Get_HitTime(TER);
                                  mSec_Delay(100);
                                }
                             }
                           }
                           
                           
                           //if(((RTC_ReadBackupRegister(RTC_BKP_DR2) & 0x0000FFFF) == 'S') && (Flag_HitServ == RESET) && (Flag_Emrgcy == RESET))
                           if((Flag_DeepSleep == SET) && (Flag_Emrgcy == RESET))
                           {
                               if(Flag_HitTime == SET)
                               {
                                  Flag_HitTime = RESET;
                                  mSec_Delay(5000);
                                  if(Flag_MAINServer == SET){Flag_ACK[MAIN] =  RESET; Ack_Upload(MAIN);}
                                  if(Flag_TERServer  == SET){Flag_ACK[TER] =   RESET; Ack_Upload(TER);}
                                  
                                  
                                  if(Flag_MAINServer == RESET)Flag_ACK[MAIN] = SET;
                                  if(Flag_TERServer  == RESET)Flag_ACK[TER]  = SET; 
                                  if((Flag_ACK[MAIN] == SET) && (Flag_ACK[TER] == SET))
                                  {
                                    Modem_PutString("AT+CMGR=1");WAIT_MODEM_RESP(5);
                                    Flag_STDBY = SET;
                                  }
                                }
                              else 
                                {
                                  if(TCP_ServerData[0] == '$')ReHit_Time = 30;
                                }
                           }
                         }
                         if((Flag_EMRServer  == SET) && (Flag_Hit_EMRServ == SET || EMRGY_PKT_No > 0) && RECHECK_CNT[EMR] == 0)
                         {
                           Flag_Hit_EMRServ = RESET;
                           Hit_TCPServer(EMR); 
                           if(Flag_HitTime)
                           {
                             Get_HitTime(EMR);
                             mSec_Delay(1000);
                           }
                         }
                         
                         if(Flag_Hit_4Server == SET)
                         {
                           Flag_Hit_4Server = RESET;
                           Hit_HLT_IP();
                           
                         }
                        
                         if((TCP_BackCnt[MAIN] > 0) || (((RAM_BakCnt[MAIN] > 0) && (SHOOT_CNT[MAIN] < 10) || ((SHOOT_CNT[MAIN] > Upload_CNT[MAIN]) && (SHOOT_CNT[MAIN] < 10)))) && (ServerHit_Time > 2) && (Server_AckTime[MAIN] < 1) && (Flag_MAINServer == SET))
                         { 
                           if((Flag_APNSet == RESET) && (Send_BKPTime[MAIN] == 0))Send_BKPTime[MAIN] = 30; 
                           else if((Flag_APNSet == SET || Flag_BackupUpload[MAIN] == SET) && RECHECK_CNT[MAIN] == 0)
                           {
                             Flag_BackupUpload[MAIN] = RESET; mSec_Delay(100); 
                             Hit_TCPServer(MAIN);if(Flag_HitTime)Get_HitTime(MAIN);
                           }
                         };      // UPLOAD BACKUPs   
                         
                         if((TCP_BackCnt[TER] > 0)  || (((RAM_BakCnt[TER] > 0)  && (SHOOT_CNT[TER]  < 10) || ((SHOOT_CNT[TER] > Upload_CNT[TER])  && (SHOOT_CNT[TER]  < 10)))) && (TER_ServerHit_Time > 2) && (Server_AckTime[TER]  < 1) && (Flag_TERServer == SET))
                         {
                           if((Flag_APNSet == RESET) && (Send_BKPTime[TER]  == 0))Send_BKPTime[TER] = 30; 
                           else if((Flag_APNSet == SET || Flag_BackupUpload[TER] == SET)  && RECHECK_CNT[TER] == 0)
                           {
                             Flag_BackupUpload[TER] = RESET; 
                             mSec_Delay(100); 
                             Hit_TCPServer(TER); 
                             if(Flag_HitTime)Get_HitTime(TER);
                           }
                         };       // UPLOAD BACKUPs              
                         
                         if((Flag_AckDFU == SET) && (Flag_GPRSFix == SET))
                         {
                           Flag_AckDFU = RESET;
                           RTC_WriteBackupRegister(RTC_BKP_DR4,'X');
                           if((DFU_Mob[0] > '0') && (DFU_Mob[0] <= '9'))Send_SMS(DFU,SET); 
                           else 
                           {
                             Send_SMS(DFU,RESET);  
                             Flag_Serial = SET;
                             Serial_PutString_232(GPRS_SendBuffer,3);
                             Flag_Serial = RESET;
                           }
                           FOTA_IMAGE++; 
                           Write_Config();
                         }
                         if((SHOOT_CNT[MAIN] > 0) && (Upload_CNT[MAIN] > 0) && (Server_AckTime[MAIN] == 0) && (Flag_TCPConnect[MAIN] == SET))
                         {
                            Server_AckTime[MAIN] = 5;
                            Ack_Upload(MAIN);
                         }
                         if((SHOOT_CNT[TER] > 0) && (Upload_CNT[TER] > 0) && (Server_AckTime[TER] == 0) && (Flag_TCPConnect[TER] == SET))
                         {
                            Server_AckTime[TER] = 5;
                            Ack_Upload(TER);
                         }
                         

                         if(Hitting_Try > 99)Flag_SysReset = SET;
                         break;
                         
      default : VTS_State = MODEM_INIT; break;
        
      };// End of switch statement
      if(Protocol == HP_PC)
	{
          if(Flag_SMS_EMRN == SET){SMS_ID = 1; Send_SMS(EMRN,SET); }
          if(Flag_SMS_EMRF == SET){SMS_ID = 2; Send_SMS(EMRF,SET); }
          if(Flag_SMS_OVS  == SET){SMS_ID = 3; Send_SMS(OVS,SET);  }
          if(Flag_SMS_TL   == SET){SMS_ID = 4; Send_SMS(TLT,SET);  }
          if(Flag_SMS_GE   == SET){SMS_ID = 5; Send_SMS(GEN,SET);  }
          if(Flag_SMS_GX   == SET){SMS_ID = 6; Send_SMS(GEX,SET);  }
	}
	else 
	{
	  if(Flag_SMS_EMRN == SET){Flag_SMS_EMRN = RESET;}
          if(Flag_SMS_EMRF == SET){Flag_SMS_EMRF = RESET;}
          if(Flag_SMS_OVS  == SET){Flag_SMS_OVS  = RESET;}
          if(Flag_SMS_TL   == SET){Flag_SMS_TL   = RESET;}
          if(Flag_SMS_GE   == SET){Flag_SMS_GE   = RESET;}
          if(Flag_SMS_GX   == SET){Flag_SMS_GX   = RESET;}
	}
      
    };// End of Second Flag

    /*-----NO HITTING FOR LONG TIME ---------------------*/
     if(Modem_NoResp > 7)  
     {
       Flag_MODULE_M66_RST = SET;
       Modem_NoResp = 0;
     }
                      
     /* System Software Reset */
     if(Flag_SysReset == SET)
     {
       Flag_SysReset = RESET;
       RTC_WriteBackupRegister(RTC_BKP_DR4,(((RTC_Time.RTC_Hours*3600)+(RTC_Time.RTC_Minutes*60)+RTC_Time.RTC_Seconds) << 8) | 'T');
       TAKE_FUL_BKP(); 
       SYSTEM_SW_RESET;
     };
    
    
    

  };// End of for loop
  
  
  
}// End of Main


void CONFIG_OB(void)
{
  Flag_Serial = SET;
  Serial_PutString_232("SETTING OPTION BYTES",3);
  Flag_Serial = RESET;      
        
  FLASH_Unlock();
  FLASH_OB_Unlock();
  FLASH_EraseOptionBytes();
  FLASH_OB_RDPConfig(OB_RDP_Level_1);

  /* Enable the pages write protection */
  FLASH_EnableWriteProtection(OB_WRP_Pages0to1 | OB_WRP_Pages2to3 | OB_WRP_Pages4to5 | OB_WRP_Pages6to7 | OB_WRP_Pages8to9);
  FLASH_OB_Lock();
  FLASH_Lock(); 

  FLASH_OB_Launch();
  SYSTEM_SW_RESET;
}


void assert_failed(char* file, long line)
{ 
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */

   printf("Wrong parameters value: file %s on line %d\r\n", file, line);
  /* Infinite loop */
  while (1)
  {
  }
}
/******************* (C) COPYRIGHT 2015 EDS_INDIA **************END OF FILE****/
