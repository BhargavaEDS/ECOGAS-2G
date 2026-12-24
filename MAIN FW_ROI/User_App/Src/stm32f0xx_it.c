/**
  ******************************************************************************
  * @file    stm32f0xx_it.c 
  * @author  MCD Application Team
  * @version V1.3.0
  * @date    16-January-2014
  * @brief   Main Interrupt Service Routines.
  *          This file provides template for all exceptions handler and 
  *          peripherals interrupt service routine.
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; COPYRIGHT 2014 STMicroelectronics</center></h2>
  *
  * Licensed under MCD-ST Liberty SW License Agreement V2, (the "License");
  * You may not use this file except in compliance with the License.
  * You may obtain a copy of the License at:
  *
  *        http://www.st.com/software_license_agreement_liberty_v2
  *
  * Unless required by applicable law or agreed to in writing, software 
  * distributed under the License is distributed on an "AS IS" BASIS, 
  * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
  * See the License for the specific language governing permissions and
  * limitations under the License.
  *
  ******************************************************************************
  */
/* Includes ------------------------------------------------------------------*/
#include "stm32f0xx_it.h"
    
extern __IO uint32_t CaptureNumber, PeriodValue;
uint32_t IC1ReadValue1 = 0, IC1ReadValue2 =0;
      
extern FlagStatus Flag_OB_APLY,Flag_SysReset;    
    
    
extern void Get_HLTH_PKT(void);
extern void TAKE_FUL_BKP(void);

FlagStatus 
Flag_ReadData,

Flag_PWD_Req;

static FlagStatus
Flag_RecieveCfg;                                                                // RECIEVE CONFIGURATION FROM SERVER 

uint8_t 
GNSS_Check_TO,
RcvData_Time,
ibv_cnt,
IBV_LEV_T;

static char 
Recieve_Buffer[2310];

static uint16_t
Sec_Tick = 999;                                                                // EVERY 1 MILI SECOND TICK         

 
uint16_t 
TLT_Buzz_Timer,
Buzz_Tim,

AM_TimeOut;

uint8_t
CHRG_Delay = 120,
ACC,

GET_MEMS = 0,
Check_SMSTime,
DIN,
DOUT,
Sample,
EBV_Check = 0,
Low_Battery_CNT = 0,

GPS_Visible_Satellite,                                                          // VISIBLE SATELLITE FROM GPS SATELLITES SYSTEM
IRNSS_Visible_Satellite;


float
X_AVG,
Y_AVG,
Z_AVG,
X_avg,
Y_avg,
Z_avg,
IBV_sum,
IBV_T;

extern FlagStatus
Flag_TILT,
Flag_INIT,
Flag_SaveODO,

Flag_MAIN_PKT,
Flag_TER_PKT,

Flag_BattLo_Alert,
Flag_IBVChg,

Flag_Ser_Err,


Flag_USN,
Flag_Serial,
Flag_SER_SYNErr,
Flag_STOPMSG,
Flag_DeepSleep,
Flag_SPIOK,

Flag_GNSS_ENB,



// RAM
Flag_GETIMEI,
Flag_STDBY,
Flag_Warm,
Flag_Cold,
Flag_Hot,
Flag_NewConf,
Flag_SelfTest,

Flag_EMG_SMS,

Flag_URC,                                                                       // UNSOLICITED RESULT CODE OF CELL TOWERS
Flag_ServerConf[3],

Flag_BoxTemper,
Flag_Tampered,

Flag_mSec,                                                                      // FLAG SET EVERY MILI SECOND 
Flag_FalseLED_OFF,

// GNSS / GPRS
Flag_OverSpeed,
Flag_STK_RPLY,

Flag_EA_OFF,
Flag_SWAPCMD_OK,

Flag_MODULE_M66_RST,
Flag_CheckCell,                                                                 // CHECK FOR CELL CHANGE 
Flag_GetCGREG,                                                                  // GET GPRS REGISTRATION STATUS
Flag_BackupUpload[2],
Flag_SMSReady,                                                                  // NEW SMS READY TO READ 
Flag_SMSRead,                                                                    // NEW SMS ARRIVED 
Flag_ChkSMS,                                                                    // CHECK FOR NEW SMS 
Flag_MsgME,                                                                     // MESSAGE DELIVERED TO ME 
Flag_Error,                                                                     // DATA UPLOAD ERROR 
Flag_GPRSUpdate,                                                                // SERVING GPRS MODEM INTERRUPT REQUEST 


Flag_BoxTemper_Closed,
Flag_ID,

Flag_TOW,

//Flag_DIN,
Flag_DO,
Flag_LDR,
Flag_CheckLDR1,
Flag_CheckLDR2,
Flag_CheckNBR;


////////////////////
FlagStatus 
Flag_EP,
Flag_IGN,
Flag_BattLo;

extern uint8_t
ReHit_Time,
Speed_Limit,

GEO_Buzz_Time,
EM_Tout,
ChkSMS_Time,
Recheck_Time;

extern char 
SRVR_IP[4][50],                                                                   // TCP IP 
PWD_IN[5],
// ram
Config_Buffer[2210],
// gnss
Rcv_GGA[100],
Rcv_GSA[100],
URC_Buffer[256];

extern uint8_t
// ram
Wake_Mode,
HA_HB;

extern uint16_t
Time2SleepAgain,

OVS_Buzz_Timer,

Time2Sleep,
StopMode_Time,
Idle_Time,
IDL_Time,

ED_Timer,
PB_ADC,
OVS_Time,                                                                       // OVER SPEED DETECT TIME CYCLE 
Send_BKPTime[2],
STNDBY_WAITTime,
TER_HitTime,
TER_ServerHit_Time;



extern float
Current_Speed,
x_g,
y_g,
z_g;
//CanRxMsg RxMessage;


__no_init FlagStatus 
Flag_TxENB,
Flag_LogIn,
Flag_Debug_GNSS,
Flag_Debug_GPRS;

/** @addtogroup STM32F0xx_StdPeriph_Examples
  * @{
  */

/** @addtogroup DMA_FLASHRAMTransfer
  * @{
  */

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
/* Private macro -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/


/* Private function prototypes -----------------------------------------------*/
/* Private functions ---------------------------------------------------------*/

/******************************************************************************/
/*            Cortex-M0 Processor Exceptions Handlers                         */
/******************************************************************************/

/**
  * @brief  This function handles NMI exception.
  * @param  None
  * @retval None
  */
void NMI_Handler(void)
{
    RCC_ClearITPendingBit(RCC_IT_CSS);
    if(Flag_SPIOK == SET)
      {
        TAKE_FUL_BKP();
      }
    RTC_WriteBackupRegister(RTC_BKP_DR4,(((RTC_Time.RTC_Hours*3600)+(RTC_Time.RTC_Minutes*60)+RTC_Time.RTC_Seconds) << 8) | 'T');
    SYSTEM_SW_RESET; 
}

/**
  * @brief  This function handles Hard Fault exception.
  * @param  None
  * @retval None
  */
void HardFault_Handler(void)
{
  /* Go to infinite loop when Hard Fault exception occurs */
  while (1)
  {
    if(Flag_SPIOK == SET)
    {
       TAKE_FUL_BKP();
    }
    RTC_WriteBackupRegister(RTC_BKP_DR4,(((RTC_Time.RTC_Hours*3600)+(RTC_Time.RTC_Minutes*60)+RTC_Time.RTC_Seconds) << 8) | 'T');
    SYSTEM_SW_RESET; 
  }
}

/**
  * @brief  This function handles SVCall exception.
  * @param  None
  * @retval None
  */
void SVC_Handler(void)
{
}

/**
  * @brief  This function handles PendSVC exception.
  * @param  None
  * @retval None
  */
void PendSV_Handler(void)
{
}

/**
  * @brief  This function handles SysTick Handler.
  * @param  None
  * @retval None
  */
void SysTick_Handler(void)
{
 static uint8_t 
 AIN_Cnt      = 0,                                                              // ANALOG INPUT AVERAGE COUNTER   
 LDR_Count    = 0,                                                              // LDR ADC VALUE SAMPLE COUNTS
 KeyScan_Time = 0;                                                              // KEY SCAN TIME INTERVAL IN MILI SECONDS 
 
 static uint32_t
 PB_Reading,
 LDR,
 AIN_VOLT[4];                                                                    // ANALOG INPUT FOR ADC READING 
 
 static float 
 LDR_Volt;
 
 Flag_mSec = SET;                                                               // SET MILI SECOND FLAG

 if(Flag_INIT == SET)
 { 
  if((Flag_EM_LED == RESET) && (Flag_SelfTest == RESET))
   {
     if(Vehicle.Ignition[0] == 'I')PL_ON;
     else PL_OFF;
   }
  if((Protocol == HP_PC || (strstr(&SRVR_IP[MAIN][0],"odisha") > 0)) && Flag_TestMode == RESET)
  {
   if(GEO_Buzz_Time && Protocol == HP_PC)
   {
     GEO_Buzz_Time--;
     if(GEO_Buzz_Time == 0)OP2_STOP;
   }
   
   
   if(Flag_Emrgcy == SET)
   {
     Buzz_Tim++;
     if(Buzz_Tim > 199)
     {
       if(ED_Timer)OP2_TGL;
       else OP2_STOP;
       Buzz_Tim = 0;
     }
   }
   else if(Flag_OverSpeed == SET)
   {
     Buzz_Tim++;
     if(Buzz_Tim > 599)
     {
       if(OVS_Buzz_Timer < 600)OP2_TGL;
       else OP2_STOP;
       Buzz_Tim = 0;
     }
   }
   else if(Flag_TILT == SET && Protocol == HP_PC)
   {
     Buzz_Tim++;
     if(Buzz_Tim > 999)
     {
       if(TLT_Buzz_Timer < 600)OP2_TGL;
       else OP2_STOP;
       Buzz_Tim = 0;
     }
   }
   else if(GEO_Buzz_Time && Protocol == HP_PC)OP2_START;
   else OP2_STOP;
   }
  
 
 
 if(Flag_APNSet == SET)Flag_GPRSFix = SET;
 else Flag_GPRSFix = RESET;
 
 if(Flag_SelfTest == RESET)
  {
     if(KeyScan_Time)KeyScan_Time--;                                                // KEY SCAN EVERY 200 MILI SECONDS
     else 
     {
      KeyScan_Time = 250;Flag_KeyScan = SET;
      if(Flag_EM_LED)PL_TGL;
     };
  }
 /*----------------------------ADC SENSE -------------------------------*/
  if(Flag_SleepMode == RESET) 
  {
   LDR += ADCConvertedValue[0];                                                 // LDR
   AIN_VOLT[0] += ADCConvertedValue[1];                                         // INTERNAL BATTERY VOLTAGE
   AIN_VOLT[1] += ADCConvertedValue[2];                                         // ANALOG INPUT 1 = AIN1
   AIN_VOLT[2] += ADCConvertedValue[3];                                         // ANALOG INPUT 2 = AIN2
   AIN_VOLT[3] += ADCConvertedValue[4];                                         // EXTERNAL BATTERY VOLTAGE
   PB_Reading  += ADCConvertedValue[5];                                         // PANIC BUTTON VOLTAGE SENSE 
   AIN_Cnt++;
   
   if(AIN_Cnt > 49)//49
   {
      LDR_Volt         = LDR/50;
      Vehicle.INT_VOLT = (AIN_VOLT[0]/50.0)*0.0016;// + 0.05;//*0.001596+0.04;//0.001611; // INTERNAL BATTERY VOLATAGE (5 CYCLES AVERAGE VALUE)
      Vehicle.AIN1     = (AIN_VOLT[1]/50.0)*0.0088+0.0513;
      Vehicle.AIN2     = (AIN_VOLT[2]/50.0)*0.0088+0.1513;
      Vehicle.EXT_VOLT = (AIN_VOLT[3]/50.0)*0.0088+0.9002;//*0.009+1.0305;//0.0089+0.62;// EXT. BATTERY VOLTAGE (5 CYCLES AVERAGE VALUE)

      
      PB_ADC         = PB_Reading/50;
      AIN_Cnt = 0; LDR = 0; AIN_VOLT[0] = 0; AIN_VOLT[1] = 0;AIN_VOLT[2] = 0; AIN_VOLT[3] = 0; PB_Reading = 0;
      
      
      if((Vehicle.Battery[0] != 'C') && (Flag_SelfTest == RESET)){Vehicle.EXT_VOLT = 0.0;}
      // Earlier it was 2500 as EGAs is facing problem in Tamper so Raising the limit to 1500 
      if((Flag_Tampered == RESET) && (LDR_Volt < 1500.0) && (Flag_BoxTemper == RESET)){LDR_Count++; if(LDR_Count > 19 ){/*Flag_BoxTemper = SET;Vehicle.Tamper[0] = '0'; LDR_Count = 0; Flag_MAIN_PKT = SET; Flag_TER_PKT = SET; ServerHit_Time = 3;  TER_ServerHit_Time = TER_HitTime + 3; */}}
      else if((Flag_Tampered == SET) && (LDR_Volt > 1550.0))
      {
        LDR_Count++; 
        if(LDR_Count > 19 )
         {
          Flag_Tampered = RESET; 
           Vehicle.Tamper[0] = '1';
           LDR_Count = 0; 
           
           Flag_BoxTemper_Closed = SET; 
            
           if((Protocol == UK) || (Protocol == UK_PC) || (Protocol == NIC_PC) || (Protocol == BSNL_MH))
           {
             Flag_MAIN_PKT = SET;
             Flag_TER_PKT = SET;
             ServerHit_Time = 3;
             TER_ServerHit_Time = TER_HitTime + 3;
           }
           else if(Flag_TERServer == SET)
           {
            Flag_TER_PKT = SET;
            TER_ServerHit_Time = 3;
            AID = 59;
           }
         }
      }
        else LDR_Count = 0;
    
      /*----- INTERNAL BATTERY VOLATAGE ----------------------------------------*/
      if(Vehicle.INT_VOLT > 4.45) Vehicle.INT_VOLT = 8.5 -  Vehicle.INT_VOLT;   // COMPANSATION FOR REG DROP
      
      if(Vehicle.INT_VOLT < 2.8)Vehicle.Batt_Status[0] = '0';
      else if(Vehicle.INT_VOLT > 3.3)Vehicle.Batt_Status[0] = '1';
      
      if(Vehicle.AIN1 < 1.0)Vehicle.AIN1 = 0.0;
      if(Vehicle.AIN2 < 1.0)Vehicle.AIN2 = 0.0;
      if(Vehicle.EXT_VOLT < 1.0)Vehicle.EXT_VOLT = 0.0;
      //if(Vehicle.INT_VOLT < 2.8)Vehicle.INT_VOLT = 0.0;

       /**************** EXT BATT CUT OFF CHECK *******************************/      
      
  
      if(Flag_Check_EXT_PWR)
      {
        Flag_Check_EXT_PWR = RESET;
        if(Vehicle.EXT_VOLT > 6 && Vehicle.EXT_VOLT < 17){EXT_BATT_END = 10.5; EXT_PWR_FCTR=1;} // EXTERNAL POWER SOURCE 12V BATTERY            
        else if(Vehicle.EXT_VOLT > 17){EXT_BATT_END = 21;  EXT_PWR_FCTR=2;}                     // EXTERNAL POWER SOURCE 24V BATTERY
        EXT_Batt_CutOff = EXT_BATT_END + (4.0 * EXT_PWR_FCTR * (EBL))/100.0;        // SET EXTERNAL BATTERY CUT-OFF VALUE
      }
      /***********************************************************************/
   }
  }
 
  if(Flag_MEMS_ENB == SET)
  {
    if((Flag_SleepMode == RESET) && (Flag_MEMSOK == SET) && (Flag_SelfTest == RESET) && (HA_HB == 0))
    {
      GET_MEMS++;
      if(GET_MEMS > 9)
      {
        GET_MEMS = 0; 
        GET_MEMSData();
      }
    }
  }
 
  
 if(Sec_Tick)Sec_Tick--;                                                         
 else {
        Sec_Tick = 999;
        Flag_Second = SET;
        if(DSC)DSC--;
        RTC_GetTime(RTC_Format_BIN, &RTC_Time);
        
        GNSS_FailCnt++;  // Check if GNSS USART Getting stuck
       
      /********************** EXTERNAL BATTERY CUT *************************************/       
      if((GPIO_ReadInputDataBit(PORT_IGN,PIN_IGN) == SET) && (Flag_PowerOff == RESET))
      {
        if((Vehicle.EXT_VOLT < EXT_Batt_CutOff) && (Flag_EXT_Batt_Cut == SET)){EBL_Count++; }    // CUT THE MAIN SUPPLY OFF 
        else if(Vehicle.EXT_VOLT < EXT_Batt_CutOff)Flag_EXT_Batt_Cut = SET;                      // CHECK EXT. BATTERY HEALTH & SET STATUS 
        else {Flag_EXT_Batt_Cut = RESET; EBL_Count = 0; } 
      }
      
       if(GNSS_ENB_Timer)
       {
         GNSS_ENB_Timer--;
         if(GNSS_ENB_Timer == 1)Flag_GNSS_EN_Tim = SET;
       }
      
      if(EBL_Count > 9)
      {
        EBL_Count = 10;
        Flag_PowerOff = SET;
        RTC_WriteBackupRegister(RTC_BKP_DR2,((ServerHit_Time << 16) | 'S'));          
        RTC_WriteBackupRegister(RTC_BKP_DR1,((Frame_Num_TER << 8) | (Flag_PowerOff))); 
        REG_LM2576(DISABLE); 
      }
     
      /**************************************************************************/    
      if(CHRG_Delay)CHRG_Delay--;
      /*********** for kmvd ********************/

      IBV_sum += Vehicle.INT_VOLT;
      ibv_cnt++;
      if(ibv_cnt > 4)
      {
        ibv_cnt = 0;
        IBV_T = IBV_sum/5.0;
        IBV_sum = 0.0;
        if(IBV_T > 4.15)IBV_LEV_T = 100;
        else 
        {
          if(IBV_T > 4.2)IBV_T = 4.2;
          else if(IBV_T < 3.5)IBV_T = 3.5;
          
          if(IBV_T < 3.9)IBV_LEV_T = (uint8_t)(200*IBV_T - 700);
          else IBV_LEV_T = (uint8_t)(57.143*IBV_T - 140);
        }
        if(IBV_LEV_T < IBL){if(Flag_BattLo == RESET){Flag_BattLo = SET;Flag_BattLo_Alert = SET;  Flag_MAIN_PKT = SET; Flag_TER_PKT = SET; ServerHit_Time = 3;  TER_ServerHit_Time = TER_HitTime + 3;}} //3.67
        else {if((Flag_BattLo == SET) && (IBV_LEV_T > (IBL + 10))){Flag_BattLo = RESET; Flag_IBVChg = SET; Flag_MAIN_PKT = SET; Flag_TER_PKT = SET; ServerHit_Time = 3;  TER_ServerHit_Time = TER_HitTime + 3;}}   //3.72                              
      
      }
      
       if((Flag_DeepSleep == SET) && (Flag_Emrgcy == RESET) && (Flag_SelfTest == RESET)) 
       {
         if(Time2SleepAgain)
         {
           Time2SleepAgain--;
           if(Time2SleepAgain == 0)Flag_STDBY = SET;
         }
         
         if(ReHit_Time)
         {
           ReHit_Time--;
           if(ReHit_Time == 0)Flag_HitServ = SET;
         }
         
         if(Flag_DS_RM == RESET)
         {
         if(DSC)DSC--;
         }
         

       }
       
       if(GNSS_Check_TO)
       {
         GNSS_Check_TO--;
         if(GNSS_Check_TO == 0)Flag_GNSSFix = RESET;
       }
       if(Protocol == HP_PC)
       {
           if(Flag_OverSpeed == SET)
           {
             OVS_Buzz_Timer++;
             if(OVS_Buzz_Timer > 600)OVS_Buzz_Timer = 601;
           }
   
           if(Flag_TILT == SET)
           {
             TLT_Buzz_Timer++;      
             if(TLT_Buzz_Timer > 600)TLT_Buzz_Timer = 601;
           }
           else TLT_Buzz_Timer = 0;
       }
       if((Current_Speed < Speed_Limit) || (Flag_GNSSFix == RESET))
       {
         Flag_OverSpeed = RESET;
         OVS_Buzz_Timer = 0;
       }
      
       /*------- MEMS DATA CAL------------------------------------------------*/
           ACC++;       
           X_AVG += x_g;
           Y_AVG += y_g;
           Z_AVG += z_g;
           
        if(ACC > 9)
        {
          ACC = 0;

          X_avg = (X_AVG/10.0);
          Y_avg = (Y_AVG/10.0);
          Z_avg = (Z_AVG/10.0);

          X_AVG = 0; Y_AVG = 0; Z_AVG = 0;
         }

       if(STNDBY_WAITTime)STNDBY_WAITTime--;
       
       if(Flag_SelfTest == RESET)
       {                
         if(Flag_SleepMode == RESET)
         {
           
           if((Vehicle.Ignition[0] == 'F') && (Flag_Emrgcy == RESET))
           {
             if(Flag_DeepSleep == RESET)
             {
               AM_TimeOut++;
               if((Time2Sleep  > 0) && (AM_TimeOut > Time2Sleep))
               {
                 Flag_STDBY = SET;                           // ACTIVE MODE TIMEOUT -> GOTO SLEEP MODE/ STANDBY MODE 
                 Flag_SaveODO = SET;
                 Current_Hit_Time = StopMode_Time;
                 ServerHit_Time   = Current_Hit_Time;
               }
             }
           }
           else AM_TimeOut = 0;
           
              if(EM_Tout)
               {
                 EM_Tout--;
                 if(EM_Tout == 0)
                 {
                   Flag_CheckNBR = SET;
                 }
               }
             
             if(Protocol == HP_PC || (strstr(&SRVR_IP[MAIN][0],"odisha") > 0))Flag_STOPMSG = SET;// HP SHIMLA 
             if((ED_Timer > 0) && (Flag_Emrgcy == SET) && (Flag_STOPMSG == SET))
             {
               ED_Timer--;
               if(ED_Timer == 0)
               {
                   Flag_Emrgcy = RESET;
                   Flag_EA = RESET;
                   Flag_EA_OFF = SET; 
                   
                   Save_EMR();
                   
                   Flag_MAIN_PKT = SET;
                   Flag_TER_PKT = SET;
                   ServerHit_Time = 3; 
                   TER_ServerHit_Time = TER_HitTime + 3;
        
                   
                   Flag_EM_LED = RESET; 
                   Get_EMRGY_PKT(); 
                   Flag_HitServ = SET;
              }
             }
          if(Vehicle.Ignition[0] == 'I')
           {
             LED_ON;
             if((Flag_GNSSFix == SET) && (Current_Speed < 3))Idle_Time++;
             else Idle_Time = 0;
             if(Idle_Time == (IDL_Time * 60))
             {
 
             }                                // VEHICLE IDLE DETECTED 
             else if(Idle_Time > (IDL_Time * 60))Idle_Time = (IDL_Time * 60) + 1;                           
           }
           else if(Vehicle.Battery[0] == 'C'){LED_TGL;}
           else if(Vehicle.Battery[0] == 'B'){LED_OFF;}
           if(Flag_PowerOff)LED_OFF;
           
        if((SIM_Err > 0) || (Flag_CSQErr == SET)){SIM_SWAPTimer++; if(SIM_SWAPTimer > 239){SIM_SWAPTimer = 0; SIM_Err = 0; Flag_SWAP = SET; SP_REQ = 0; }}
        else if(SIM_SWAPTimer)SIM_SWAPTimer = 0;
     
        if((Flag_Emrgcy == SET) && (Flag_TCPConnect[EMR] == RESET))SMS_FAllBack_Check++;   
        if(SMS_FAllBack_Check > ES_Time * 2){SMS_FAllBack_Check = 0; Flag_EMG_SMS = SET;}
       
        if(HA_HB)HA_HB--;
        

       if(Current_Hit_Time > 0)
       {
         No_Hit_Time++;                                                         // SET SECOND FLAG
         if(Current_Hit_Time < 20)
          {
            if(No_Hit_Time == (Current_Hit_Time * 30))Flag_MODULE_M66_RST = SET;// if no hit in last 30x AT
            else if(No_Hit_Time == (Current_Hit_Time * 50)) { Flag_SWAP = SET; SP_REQ = 0;}    // Swap Profile if not hti for 50 x AT
            else if(No_Hit_Time > (Current_Hit_Time * 70))Flag_SysReset = SET;  // if no hit in last 60x hit time then system Reset   
          }
          else 
          {
            if(No_Hit_Time == (Current_Hit_Time * 3))Flag_MODULE_M66_RST = SET; // if no hit in last 50x hit time then system Reset
            else if(No_Hit_Time == (Current_Hit_Time * 5)){ Flag_SWAP = SET; SP_REQ = 0;}      // Swap Profile if not hti for 50 x AT
            else if(No_Hit_Time > (Current_Hit_Time * 7))Flag_SysReset = SET;   // if no hit in last 50x hit time then system Reset   
          }     
       }
    
       if(Server_AckTime[MAIN])Server_AckTime[MAIN]--;
       if(Server_AckTime[TER])Server_AckTime[TER]--;
       
       if(RECHECK_CNT[MAIN])RECHECK_CNT[MAIN]--;                                // 60 Second Timer before try for reconnect
       if(RECHECK_CNT[TER])RECHECK_CNT[TER]--;
       if(RECHECK_CNT[EMR])RECHECK_CNT[EMR]--;
       
       if(Flag_MAINServer)
       {
        if(Send_BKPTime[MAIN])Send_BKPTime[MAIN]--;
        if(Send_BKPTime[MAIN] == 1)Flag_BackupUpload[MAIN] = SET;
       }
       if(Flag_TERServer)  
       {
        if(Send_BKPTime[TER])Send_BKPTime[TER]--;
        if(Send_BKPTime[TER] == 1)Flag_BackupUpload[TER] = SET;
      }
       
       if(GNSS_Time >= 1)GNSS_Time--;
       if((Flag_GNSSFix == RESET) && (Flag_GNSS_ENB == SET))
       {
         GNSS_FailTime++;
       }
       
       /*----- MAIN SERVER HIT TIME MANAGMENT --------------------------------*/
       if(Flag_Emrgcy)
       {
         if((Flag_EM_LED == RESET) && (PB_ADC < 1200))Flag_EM_LED = SET;
         if(EMRGY_PKTHit_Time > ES_Time)EMRGY_PKTHit_Time = ES_Time;
         
         if(EMRGY_PKTHit_Time)EMRGY_PKTHit_Time--;
         else 
         {
           if(ES_Time)
           {
             EMRGY_PKTHit_Time = ES_Time-1;
             Get_EMRGY_PKT(); 
           }
         }
       }
       
       if(ServerHit_Time)ServerHit_Time--; 
       else
         {
           if(Current_Hit_Time)
           {
             ServerHit_Time = Current_Hit_Time-1;                                 // RELOAD SERVER HIT TIME 
             Flag_MAIN_PKT = SET;
             Gen_PKT();
           }
         };
       
     
       if((TER_ServerHit_Time > (TER_HitTime + 5)) && (TER_HitTime > 4) && (Vehicle.Ignition[0] == 'I'))TER_ServerHit_Time = TER_HitTime + 3;
       if(TER_ServerHit_Time)TER_ServerHit_Time--; 
       else
         {
           /*------AIS 140 REQUIRES ONLY TIME BASE HITTINH------*/

             if(Vehicle.Ignition[0] == 'I')TER_ServerHit_Time = TER_HitTime-1;                                 // RELOAD SERVER HIT TIME 
             else TER_ServerHit_Time = Current_Hit_Time-1;
             
             Flag_TER_PKT = SET;
             if(Flag_DeepSleep == RESET)Gen_PKT();
         };
       
       
       
        /*---------- HEALTH PACKET INTERVAL ----------------------------------*/
       if(HLTH_TIMER > HLTH_FRQ)HLTH_TIMER = HLTH_FRQ;
       if(HLTH_TIMER)HLTH_TIMER--;
       else
         {
           if(HLTH_FRQ)
           {
            HLTH_TIMER = HLTH_FRQ-1;                                             // RELOAD SERVER HIT TIME 
            Get_HLTH_PKT();
            
           }
         };
       
      
       if(VTS_State == NORMAL)
        {
          if(ChkSMS_Time > 1){ChkSMS_Time--;if(ChkSMS_Time == 1){ChkSMS_Time = 10; Flag_ChkSMS = SET;};} 
        };
      
       if(RcvData_Time)RcvData_Time--;
       if(RcvData_Time == 1)Flag_RecieveCfg = RESET;

       };
   
    }
   } 
  }
}

void USART1_IRQHandler(void)
{
 char *Ptr,*GPRSPtr,*DPtr; 
 unsigned char RcvIn;
 
 static uint16_t 
 Server_DataCnt = 0,                                                            // RECEIVED NUMBER OF BYTES FROM SERVER 
 Data_RcvCnt    = 0,                                                            // RECIEVE DATA COUNT FROM SERVER 
 Current_SRVR   = 0;
 
 Ptr = NULL;
 DPtr = NULL;
 GPRSPtr = NULL;
 
  if(USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
  {
    Flag_GPRSUpdate = SET;
   
    RcvIn = (u16)(USART1->RDR & (u16)0x01FF);

    if((Flag_LogIn == SET) && (Flag_Debug_GPRS == SET) && (Flag_Serial == RESET))
    {
      if(Flag_TxENB == SET)
      {
        Flag_TxENB = RESET;
        TxData[0] = RcvIn;
        
        DMA2_Channel1->CNDTR = 1;
        DMA_Cmd(DMA2_Channel1, ENABLE);
       }
    }
     if(Flag_RecieveCfg == SET)
     {   
        if(Server_DataCnt)
        {
          Server_DataCnt--;
          Recieve_Buffer[Data_RcvCnt] = RcvIn;
        }
        else Flag_RecieveCfg = RESET;
        
        if(Server_DataCnt == 0)
        {
          if(strstr(Recieve_Buffer,"@@") || strstr(Recieve_Buffer,"S*R") || strstr(Recieve_Buffer,"ACTV") || strstr(Recieve_Buffer,"HCHK"))
          {
                    
           Recieve_Buffer[Data_RcvCnt+1] = 0;
           Flag_RecieveCfg = RESET;
           strcpy(Config_Buffer,Recieve_Buffer);                                // COPY RECIEVE BUFFER INTO GPRS MSG BUFFER
           memset(Recieve_Buffer,0,strlen(Recieve_Buffer));
           Flag_NewConf = SET;
           RcvData_Time = 0;
           
           Data_RcvCnt = 0;Flag_RecieveCfg = RESET;RcvData_Time = 0; 
           memset(Recieve_Buffer,0,strlen(Recieve_Buffer));
          }
          else if(RcvIn == 10)
          {
             
            if(strstr(Recieve_Buffer,"+ACC "))
            {
               if((strstr(Recieve_Buffer," CLRSOS")) && (Flag_Emrgcy == SET) && (Flag_STOPMSG == SET))
               {
                 Flag_NewConf = SET;
                 Flag_SendEMRResp = SET;
                 if(Flag_ServerConf[TER] == SET)goto CLR_EMR;
                 else if(Flag_ServerConf[MAIN] == SET)goto CLR_EMR;
                 else if(Flag_ServerConf[EMR] == SET)goto CLR_EMR;
               }
               else
               { 
                 strcat(Recieve_Buffer,"\r\n");
                 Recieve_Buffer[Data_RcvCnt+3] = 0;
                 Flag_RecieveCfg = RESET;
                 strcpy(Config_Buffer,Recieve_Buffer);                                // COPY RECIEVE BUFFER INTO GPRS MSG BUFFER
                 memset(Recieve_Buffer,0,strlen(Recieve_Buffer));
                 Flag_NewConf = SET;
                 RcvData_Time = 0;
                 
                 Data_RcvCnt = 0;Flag_RecieveCfg = RESET;RcvData_Time = 0; 
                 memset(Recieve_Buffer,0,strlen(Recieve_Buffer));
               }
          
            }
           else if(((strstr((char*)Recieve_Buffer,"STOP_MSG")) || (strstr((char*)Recieve_Buffer,"CLRSOS")))&& (Flag_Emrgcy == SET) && (Flag_ServerConf[EMR] == SET))
          // else if((strstr(Recieve_Buffer,"STOP_MSG")) && (Flag_Emrgcy == SET))
           {
             
           CLR_EMR:
             ED_Timer = 0;
             Flag_Emrgcy = RESET;
             
             Save_EMR();
           
             Flag_EA = RESET;
             Flag_EA_OFF = SET;  
             
             Flag_MAIN_PKT = SET;
             Flag_TER_PKT = SET;
             ServerHit_Time = 3; 
             TER_ServerHit_Time = TER_HitTime + 3;
             
             Flag_EM_LED = RESET; 
             Get_EMRGY_PKT(); 
             //Flag_HitServ = SET;
             
           }
          
        }
          else 
          {
          Data_RcvCnt++;if(Data_RcvCnt > 2308){Data_RcvCnt = 0;Flag_RecieveCfg = RESET;RcvData_Time = 0;}
          }
          if(Server_DataCnt == 0)
          {
            Data_RcvCnt = 0;Flag_RecieveCfg = RESET;RcvData_Time = 0; 
            memset(Recieve_Buffer,0,strlen(Recieve_Buffer));
            if(Flag_NewConf == RESET)
            {
              if(Current_SRVR == 1)Flag_ServerConf[MAIN] = RESET;
              else if(Current_SRVR == 2)Flag_ServerConf[TER] = RESET;
              else if(Current_SRVR == 3)Flag_ServerConf[EMR] = RESET;
            }
           }
        }
        else 
        {
          Data_RcvCnt++;
          if(Data_RcvCnt > 2300){Data_RcvCnt = 0;Flag_RecieveCfg = RESET; RcvData_Time = 0;}
        }
     }
    else
    {  
    if(RcvIn != 0)
     {
      if((RcvIn == 10) && (Flag_ReadData == RESET))                                                          // LF
       {                                                                        // INITIAL MODEM READY

        if(Flag_ModemRdy == RESET)
        { 
#if defined(SENSORISE)          
          if(GPRSPtr = strstr((char*)GPRS_Buffer,"+STKPCI: 0"))
          {
            GPRSPtr += 12;
            if(GPRSPtr = strstr((char*)GPRS_Buffer,"180124"))
            {
              Flag_STK_RPLY = SET; 
              memset(GPRSPtr,0,10);
            }
          }
#endif          
          if(GPRSPtr = strstr((char*)GPRS_Buffer,"SMS Ready"))Flag_ModemRdy = SET;
          else if(GPRSPtr = strstr((char*)GPRS_Buffer,"OK"))Flag_NoResp = RESET;
           /*----- POWER DOWN RESPONSE -------------------------------------------*/
          //else if(GPRSPtr = strstr((char*)GPRS_Buffer,"UNDER_VOLTAGE WARNING")){Low_Battery_CNT++; if((Low_Battery_CNT > 1) && (Vehicle.Battery[0] != 'C'))Flag_STDBY = SET;}   

          GPRS_Count = 0;
          /***************************************/
#if defined(SENSORISE)
       if(GPRSPtr = strstr((char*)GPRS_Buffer,"PCI: 0"))
        {
            GPRSPtr += 8;
            //if(GPRSPtr = strstr((char*)GPRS_Buffer,"D01F810301250082028182050953656E736F726973658F0680516F53494D180124"))Flag_STK_RPLY = SET;
            if(GPRSPtr = strstr((char*)GPRS_Buffer,"180124")){ memset(GPRSPtr,0,10); Flag_STK_RPLY = SET; } // STARTUP REPLY
            else if(GPRSPtr = strstr((char*)GPRS_Buffer,"10482028182")){ memset(GPRSPtr,0,11); Flag_RnR = SET;}   // REBOOT REFRESH
            
            else if(GPRSPtr = strstr((char*)GPRS_Buffer,"F464629")){Flag_SWAPCMD_OK = SET; GPRS_Count = 0; memset(GPRSPtr,0,10);}
            else if(GPRSPtr = strstr((char*)GPRS_Buffer,"4E4C2046FF")){Flag_SWAPCMD_OK = SET; GPRS_Count = 0; memset(GPRSPtr,0,10);}
            
        }
        else if(GPRSPtr = strstr((char*)GPRS_Buffer,"PCI: 2")){Flag_SWAPCMD_OK = SET; GPRS_Count = 0; }

#elif defined(TAISYS) || defined(TAISYS_VB) ||  defined(TAISYS_AB)
       /****************************** TAISYS and VOLTY ********************************************************/
        if(GPRSPtr = strstr((char*)GPRS_Buffer,"PCI: 2")){Flag_SWAPCMD_OK = SET; GPRS_Count = 0; }
        else if(GPRSPtr = strstr((char*)GPRS_Buffer,"920616374697665")){Flag_SWAP_SAME = SET; GPRS_Count = 0;memset(GPRSPtr,0,15); }
        else if((GPRSPtr = strstr((char*)GPRS_Buffer,"42534E4C")) || (GPRSPtr = strstr((char*)GPRS_Buffer,"6520494E"))){Flag_SWAPCMD_OK = SET; GPRS_Count = 0; }
        else if(GPRSPtr = strstr((char*)GPRS_Buffer,"8696E67")){Flag_SWAPCMD_OK = SET; GPRS_Count = 0; }
        else if(GPRSPtr = strstr((char*)GPRS_Buffer,"10482028182")){Flag_SWAPCMD_OK = SET; GPRS_Count = 0; }

//        else if(GPRSPtr = strstr((char*)GPRS_Buffer,"811060780")){Flag_STKPD_OK = SET; GPRS_Count = 0;memset(GPRSPtr,0,10); }       // STKPD REPLY
//        else if(GPRSPtr = strstr((char*)GPRS_Buffer,"776F726B")){Flag_STKRPL = SET; GPRS_Count = 0;memset(GPRSPtr,0,10); }         //startup
        else if(GPRSPtr = strstr((char*)GPRS_Buffer,"D009810301260082028182")){Flag_STK_RNR = SET; GPRS_Count = 0;memset(GPRSPtr,0,22); } //Reboot refresh
#else        
              /*----- SIM PROFILE SWAPPING COMMAND RESPONSE SHAH -------------------------*/ 
       //else if(GPRSPtr = strstr((char*)GPRS_Buffer,"+STKPCI: 0"))
        
       if(GPRSPtr = strstr((char*)GPRS_Buffer,"PCI: 2")){Flag_SWAPCMD_OK = SET; GPRS_Count = 0; }  
       else if(GPRSPtr = strstr((char*)GPRS_Buffer,"6E616")){Flag_SWAPCMD_OK = SET; GPRS_Count = 0; }  
       else if(GPRSPtr = strstr((char*)GPRS_Buffer,"C453F")){Flag_SWAPCMD_OK = SET; GPRS_Count = 0; } 
       else if(GPRSPtr = strstr((char*)GPRS_Buffer,"72E2E")){Flag_SWAPCMD_OK = SET; GPRS_Count = 0; } 
   
       
  #endif 
          
          /*************************************/
        }
      else
       { 
         
         if(GPRSPtr = strstr((char*)GPRS_Buffer,"Call Ready"))
         {
           if(VTS_State != MODEM_INIT)
           {
            Flag_MODULE_M66_RST = SET; //VTS_State = MODEM_INIT;
           }
         }
       
  #if defined(SENSORISE)
       if(GPRSPtr = strstr((char*)GPRS_Buffer,"PCI: 0"))
        {
            GPRSPtr += 8;
            //if(GPRSPtr = strstr((char*)GPRS_Buffer,"D01F810301250082028182050953656E736F726973658F0680516F53494D180124"))Flag_STK_RPLY = SET;
            if(GPRSPtr = strstr((char*)GPRS_Buffer,"180124")){ memset(GPRSPtr,0,10); Flag_STK_RPLY = SET; } // STARTUP REPLY
            else if(GPRSPtr = strstr((char*)GPRS_Buffer,"10482028182")){ memset(GPRSPtr,0,11); Flag_RnR = SET;}   // REBOOT REFRESH
            else if(GPRSPtr = strstr((char*)GPRS_Buffer,"F8103012")){Flag_SWAPCMD_OK = SET; GPRS_Count = 0; memset(GPRSPtr,0,10);}
            else if(GPRSPtr = strstr((char*)GPRS_Buffer,"F464629")){Flag_SWAPCMD_OK = SET; GPRS_Count = 0; memset(GPRSPtr,0,10);}
            else if(GPRSPtr = strstr((char*)GPRS_Buffer,"4E4C2046FF")){Flag_SWAPCMD_OK = SET; GPRS_Count = 0; memset(GPRSPtr,0,10);}
            
        }
        else if(GPRSPtr = strstr((char*)GPRS_Buffer,"PCI: 2")){Flag_SWAPCMD_OK = SET; GPRS_Count = 0; }
#elif defined(TAISYS) || defined(TAISYS_VB) ||  defined(TAISYS_AB) || defined(VOLTY_VB)
       /****************************** TAISYS and VOLTY  ********************************************************/
        if(GPRSPtr = strstr((char*)GPRS_Buffer,"PCI: 2")){Flag_SWAPCMD_OK = SET; GPRS_Count = 0; }
        else if(GPRSPtr = strstr((char*)GPRS_Buffer,"920616374697665")){Flag_SWAP_SAME = SET; GPRS_Count = 0;memset(GPRSPtr,0,15); }
        else if((GPRSPtr = strstr((char*)GPRS_Buffer,"42534E4C")) || (GPRSPtr = strstr((char*)GPRS_Buffer,"6520494E"))){Flag_SWAPCMD_OK = SET; GPRS_Count = 0; }
        else if(GPRSPtr = strstr((char*)GPRS_Buffer,"8696E67")){Flag_SWAPCMD_OK = SET; GPRS_Count = 0; }
        else if(GPRSPtr = strstr((char*)GPRS_Buffer,"10482028182")){Flag_SWAPCMD_OK = SET; GPRS_Count = 0; }
        
//        else if(GPRSPtr = strstr((char*)GPRS_Buffer,"811060780")){Flag_STKPD_OK = SET; GPRS_Count = 0;memset(GPRSPtr,0,10); }       // STKPD REPLY
//        else if(GPRSPtr = strstr((char*)GPRS_Buffer,"776F726B")){Flag_STKRPL = SET; GPRS_Count = 0;memset(GPRSPtr,0,10); }         //startup
        else if(GPRSPtr = strstr((char*)GPRS_Buffer,"D009810301260082028182")){Flag_STK_RNR = SET; GPRS_Count = 0;memset(GPRSPtr,0,22); } //Reboot refresh 
#else        
              /*----- SIM PROFILE SWAPPING COMMAND RESPONSE SHAH -------------------------*/ 
       //else if(GPRSPtr = strstr((char*)GPRS_Buffer,"+STKPCI: 0"))
        
       else if(GPRSPtr = strstr((char*)GPRS_Buffer,"PCI: 2")){Flag_SWAPCMD_OK = SET; GPRS_Count = 0; }  
       else if(GPRSPtr = strstr((char*)GPRS_Buffer,"6E616")){Flag_SWAPCMD_OK = SET; GPRS_Count = 0; }  
       else if(GPRSPtr = strstr((char*)GPRS_Buffer,"C453F")){Flag_SWAPCMD_OK = SET; GPRS_Count = 0; } 
       else if(GPRSPtr = strstr((char*)GPRS_Buffer,"72E2E")){Flag_SWAPCMD_OK = SET; GPRS_Count = 0; } 
   
       
  #endif    

       /*----- OK RESPONSE ---------------------------------------------------*/  
       if((strstr((char*)GPRS_Buffer,"OK"))  && (Flag_WrongIMEI == RESET)){Flag_ModemOK = SET;GPRS_Count = 0;Modem_NoResp = 0;}                                                          

      
             
       /*----- RECIEVE DATA FROM SERVER --------------------------------------*/ 
       else if((GPRSPtr = strstr((char*)GPRS_Buffer,"+RECEIVE:")) != 0)
       {
         GPRSPtr += 10; 
         if(*GPRSPtr == '0')
         {
           Flag_ServerConf[MAIN] = SET;  
           Flag_ServerConf[TER] = RESET;
           Flag_ServerConf[EMR] = RESET;
           Current_SRVR = 1;
         } 
         else if(*GPRSPtr == '1')
         {
           Flag_ServerConf[MAIN] = RESET;  
           Flag_ServerConf[TER] = SET;
           Flag_ServerConf[EMR] = RESET;
           Current_SRVR = 2;
         }
         else if(*GPRSPtr == '2')
         {
           Flag_ServerConf[MAIN] = RESET;  
           Flag_ServerConf[TER] = RESET;
           Flag_ServerConf[EMR] = SET;
           Current_SRVR = 3;
         }
         
         GPRSPtr += 3;
         Server_DataCnt = atoi(GPRSPtr);
         Flag_RecieveCfg = SET; 
         Data_RcvCnt = 0;
         
         RcvData_Time = 10;
       }             
      
       /*----- ERROR RESPONSE ------------------------------------------------*/
       else if((GPRSPtr = strstr((char*)GPRS_Buffer,"+CME ERROR: 10")) != 0){Flag_TCPConnect[MAIN] = RESET; Flag_TCPConnect[TER] = RESET;Flag_TCPConnect[EMR] = RESET; Flag_Error = SET;GPRS_Count = 0;}
       
       /*----- PDP DEACTIVATED -----------------------------------------------*/
       else if((GPRSPtr = strstr((char*)GPRS_Buffer,"+PDP DEACT")) != 0){Flag_TCPConnect[MAIN] = RESET; Flag_TCPConnect[TER] = RESET;Flag_TCPConnect[EMR] = RESET; Flag_Error = SET;GPRS_Count = 0; Flag_PDPDeact = SET;}
       
       /*----- OTHER ERRORS --------------------------------------------------*/
       else if((GPRSPtr = strstr((char*)GPRS_Buffer,"ERROR")) != 0){Flag_Error = SET;GPRS_Count = 0; }

       /*----- POWER DOWN RESPONSE -------------------------------------------*/
       else if((GPRSPtr = strstr((char*)GPRS_Buffer,"UNDER_VOLTAGE WARNING")) != 0){Low_Battery_CNT++; if((Low_Battery_CNT > 1) && (Vehicle.Battery[0] != 'C'))Flag_STDBY = SET;}   

       
       /*----- +CGREG --------------------------------------------------------*/
       else if((GPRSPtr = strstr((char*)GPRS_Buffer,"+CGREG:")) != 0){if(Flag_GetCGREG == RESET)Flag_CheckCell = SET;GPRS_Count = 0;}
       
       
       /*----- CONNECTION CLOSED ---------------------------------------------*/
       else if((GPRSPtr = strstr((char*)GPRS_Buffer,"CLOSE")) != 0){GPRSPtr -=3; if(*GPRSPtr == '0')Flag_TCPConnect[MAIN] = RESET; else if(*GPRSPtr == '1')Flag_TCPConnect[TER] = RESET;else if(*GPRSPtr == '2')Flag_TCPConnect[EMR] = RESET;GPRS_Count = 0; }
        
       /*----- SIM STATUS ----------------------------------------------------*/ 
//       else if(GPRSPtr = strstr((char*)GPRS_Buffer,"+QSIMSTAT:"))
//         {
//           Ptr = GPRSPtr + 13; 
//           if (*Ptr == '0' && GPRSData.SIM_Present[0] == '1') {Flag_TCPConnect[MAIN] = RESET; Flag_TCPConnect[TER] = RESET;Flag_TCPConnect[EMR] = RESET;Flag_SIMTamper = SET;Flag_Error = SET;Reg_Error = 55;Flag_CheckCell = SET;}
//           GPRSData.SIM_Present[0] = *Ptr;  
//         };
        
		
        /*----- LOCATION RESPONSE ---------------------------------------------*/
       //else if(GPRSPtr = strstr((char*)GPRS_Buffer,"+QGSMLOC")){memcpy((char*)GPRS_LocBuffer,(char*)GPRS_Buffer,99);GPRS_Count = 0;}
       //else if(GPRSPtr = strstr((char*)GPRS_Buffer,"+QCELLLOC")){memcpy((char*)GPRS_LocBuffer,(char*)GPRS_Buffer,59);GPRS_Count = 0;}
       
      /*----- MESSAGE RESPONSE ----------------------------------------------*/
       if(strstr((char*)GPRS_Buffer,"+CMT") || strstr((char*)GPRS_Buffer,"MGR:"))
       {
        if(strstr((char*)GPRS_Buffer,"+CMTI") && (strstr((char*)GPRS_Buffer,"SM") || strstr((char*)GPRS_Buffer,"ME")))
         {
          if((Ptr = strstr((char*)GPRS_Buffer,"SM")) || (Ptr = strstr((char*)GPRS_Buffer,"ME")))
           {
            Ptr += 4;
            SMS_LOC = atoi(Ptr);
            Flag_SMSReady = SET;
            RespCheck = 2;
            GPRSPtr =  Ptr - 4;
            if(strstr((char*)GPRS_Buffer,"ME"))Flag_MsgME = SET;
           }
          }
        else if(strstr((char*)GPRS_Buffer,"+CMT:"))
          {
            GPRSPtr = strchr((char*)GPRS_Buffer,':');
          }
        else 
         {
           if(Ptr = strstr((char*)GPRS_Buffer,"REC"))
           {
             DPtr = Ptr;
             if(Ptr = strstr(Ptr,"\r"))
             {
               Ptr++;
               if((*Ptr == '@') || (*Ptr == 'H') || (*Ptr == 'A') || (*Ptr == 'S') || (*Ptr == 'C') || (*Ptr == 'G') || (*Ptr == 'R') || (*Ptr == 'F') || (*Ptr == PWD_IN[0]))
               {
                 if(Ptr = strstr(Ptr,"\r"))
                 {
                   memset(GPRS_MsgBuffer,0,254);
                   if((Ptr-DPtr < 250) && (Ptr > DPtr))
                   {
                     memcpy((char*)GPRS_MsgBuffer,DPtr,Ptr-DPtr+1);
                     memset(DPtr,0,Ptr-DPtr);
                   }
                   else 
                   {
                     memcpy((char*)GPRS_MsgBuffer,DPtr,250);
                     memset(DPtr,0,250);
                   }
                   GPRS_Buffer[256] = 0;
                   GPRS_Buffer[498] = 0;
                   GPRS_Buffer[499] = 0;
                   GPRS_Count = 0;

                   Flag_SMSRead = SET;
                   GPRS_Count = 0;GPRSPtr = strstr((char*)GPRS_Buffer,"+C");
                   Check_SMSTime = 0;
                 }
               }
               else 
               {
                 Check_SMSTime++;
                 if(Check_SMSTime > 9)
                 {
                   Check_SMSTime = 0;
                   Flag_SMSRead = SET;
                 }
               }
             }
           }
          }
       }
       if(GPRSPtr = strstr((char*)GPRS_Buffer,"ENG: 1,1,"))
       {
        
         if((Flag_URC == RESET) && (strlen(GPRSPtr) < 250) && (strlen(GPRSPtr) > 10))
         {
           strncpy(URC_Buffer,GPRSPtr,strlen(GPRSPtr));
           Flag_URC = SET;
         }
         
         GPRS_Count = 0; 
       }
	   
       
     }/*---------------------- END OF ELSE ---------------------------------*/
           
    if(GPRSPtr != NULL){*GPRSPtr = ' '; GPRSPtr++;*GPRSPtr = ' '; GPRSPtr = NULL;};
    }/*----- IF RECIEVED IS NOT LF -------------------------------------------*/
    
    else 
    {
     /*--------------------- STORE DATA INTO GPRS BUFFER ---------------------*/
     GPRS_Buffer[GPRS_Count] = RcvIn;                                            
     GPRS_Count++;
    // if(GPRS_Count > GPRSBuffer_Size-2)GPRS_Count = 0;
     if(GPRS_Count > 497)GPRS_Count = 0;
     if(GPRS_Buffer[498] != 0)
     {
       GPRS_Buffer[498] = 0;
       GPRS_Buffer[499] = 0;
     }
    }; 
   }/*----- END OF CHARACTER NOT 0 -------------------------------------------*/
  };
  Flag_GPRSUpdate = RESET;
  USART_ClearITPendingBit(USART1,USART_IT_RXNE);
    
  }
   else
   {
     USART_ClearITPendingBit(USART1,USART_IT_CTS);
     USART_ClearITPendingBit(USART1,USART_IT_TC);
     USART_ClearITPendingBit(USART1,USART_IT_RXNE);
     USART_ClearITPendingBit(USART1,USART_IT_ORE);
     RcvIn = (u16)(USART1->RDR & (u16)0x01FF);
   };
}

void USART2_IRQHandler(void)
{
 char *GNSSPtr;
 uint8_t RcvIn;
 static char GNSS_Buffer[101];                                                               // BUFFER TO CHECK GPRMC STRING 
 static uint8_t RcvCnt_GNSS;                                                                    // BUFFER COUNTER FOR GNSS

 GNSSPtr = NULL;
 
if(USART_GetITStatus(USART2, USART_IT_RXNE) != RESET)
  {
    
    RcvIn = (u16)(USART2->RDR & (u16)0x01FF);
    
    GNSS_Check_TO = 30;
         
    if((Flag_LogIn == SET) && (Flag_Debug_GNSS == SET) && (Flag_Serial == RESET))
    {
      if((Flag_TxENB == SET))
      {
        Flag_TxENB = RESET;
        TxData[0] = RcvIn;
        
        DMA2_Channel1->CNDTR = 1;
        DMA_Cmd(DMA2_Channel1, ENABLE);
       }
    }
    
    if(RcvIn == 10)
     {
       GNSS_Buffer[RcvCnt_GNSS] = 0;
       
       if(GNSSPtr = strstr((char*)GNSS_Buffer,"RMC,"))
        {
          GNSS_FailCnt = 0;
         GNSSPtr -= 3;
         memset(Rcv_RMC,0,99);
         strncpy(Rcv_RMC,GNSSPtr,99);
         if((strstr(Rcv_RMC,",A,")) || (strstr(Rcv_RMC,",D,")))
         {
           
           Flag_GNSSFix = SET; 
           
           if((RTC_Time.RTC_Seconds > (((Rcv_RMC[11]-'0')*10) + (Rcv_RMC[12]-'0')) + 4) || (RTC_Time.RTC_Seconds < (((Rcv_RMC[11]-'0')*10) + (Rcv_RMC[12]-'0')) - 10) || (RTC_Time.RTC_Minutes != ((Rcv_RMC[9]-'0')*10)  + (Rcv_RMC[10]-'0')) || (RTC_Time.RTC_Hours != ((Rcv_RMC[7]-'0')*10)  + (Rcv_RMC[8]-'0')) || (atoi(&Date[4]) != atoi(&GNSSData.DATE[4])))
           {

             RTC_Time.RTC_Seconds = ((Rcv_RMC[11]-'0')*10) + (Rcv_RMC[12]-'0');
             RTC_Time.RTC_Minutes = ((Rcv_RMC[9]-'0')*10)  + (Rcv_RMC[10]-'0');
             RTC_Time.RTC_Hours = ((Rcv_RMC[7]-'0')*10)  + (Rcv_RMC[8]-'0');

             Flag_SET_RTC = SET;
             Sec_Tick = 999;            
           }             
         }
         else  Flag_GNSSFix = RESET; 
       }
       else if(GNSSPtr = strstr((char*)GNSS_Buffer,"GGA,"))
        {
         GNSSPtr -= 2;RcvCnt_GNSS -= 1;
         memset(Rcv_GGA,0,99);
         strncpy(Rcv_GGA, GNSSPtr,99);
        }
        else if(GNSSPtr = strstr((char*)GNSS_Buffer,"$GPGSV,"))
         {
          GNSSPtr +=11; GPS_Visible_Satellite = atoi(GNSSPtr);   
         }
//        else if(GNSSPtr = strstr((char*)GNSS_Buffer,"$GLGSV,"))
//        {
//         GNSSPtr +=11; GNSS_Visible_Satellite = atoi(GNSSPtr);
//        }
        else if(GNSSPtr = strstr((char*)GNSS_Buffer,"$IRGSV,"))                 // IRNSS satellite view number
        {
         GNSSPtr +=11; IRNSS_Visible_Satellite = atoi(GNSSPtr);
        }
       else if(GNSSPtr = strstr((char*)GNSS_Buffer,"GSA,"))
        {
         GNSSPtr -= 2;RcvCnt_GNSS -= 1;
         memset(Rcv_GSA,0,99);
         strncpy(Rcv_GSA,GNSSPtr,99);
        }
        else if(GNSSPtr = strstr((char*)GNSS_Buffer,"GNS,"))                      //GNGNS
        {
         GNSSPtr -= 3;
         if((strstr(GNSSPtr,",DNNNND,")) || (strstr(GNSSPtr,",ANNNNA,"))){Flag_IRNSSFix = SET;}
         else {Flag_IRNSSFix = RESET;}
        }
       
       RcvCnt_GNSS = 0;
       memset(GNSS_Buffer,0,100);
     }
    else
     {
      GNSS_Buffer[RcvCnt_GNSS] = RcvIn;
      RcvCnt_GNSS++;if(RcvCnt_GNSS > 99)RcvCnt_GNSS = 0;
     };
    
    USART_ClearITPendingBit(USART2,USART_IT_RXNE);
    
   }
 else {
      USART_ClearITPendingBit(USART2,USART_IT_CTS);
      USART_ClearITPendingBit(USART2,USART_IT_TC);
      USART_ClearITPendingBit(USART2,USART_IT_RXNE);
      USART_ClearITPendingBit(USART2,USART_IT_ORE);
    
     RcvIn = (u16)(USART2->RDR & (u16)0x01FF);
      }
}

void USART3_8_IRQHandler(void)
{
  static uint16_t RcvCnt_Serial;                                                // FOR SERIAL DATA
  uint8_t RcvIn;
  FlagStatus Flag_logRST = RESET;
 
  char *SerPtr;
  SerPtr = NULL;
  if(USART_GetITStatus(USART3, USART_IT_RXNE) != RESET)
  {
    
    RcvIn = (u16)(USART3->RDR & (u16)0x01FF);
    
    // start recieving string #START_TEST
   // if(RcvIn == '#')RcvCnt_Serial = 0;
    
   if(RcvIn == 10)
    {
      Recieve_Buffer[RcvCnt_Serial] = RcvIn;
      
      
      if(strstr((char*)Recieve_Buffer,"SET_OB"))Flag_OB_APLY = SET;
      if(strstr((char*)Recieve_Buffer,"FLASH"))
      {
        Flag_Serial_IAP = SET;
        Run_IAP();
      }
      if(strstr((char*)Recieve_Buffer,"LOG_RST"))
      {
        Flag_logRST = SET;
        Flag_USN = SET;
        Flag_TxENB = RESET;
        Flag_LogIn = RESET;
        Flag_PWD_Req = RESET;
        Flag_Debug_GNSS = RESET;
        Flag_Debug_GPRS = RESET;
      }
/*------------- TEST MODE ----------------------------------------------------*/      
      if(Flag_SelfTest)
      {
        if(strstr((char*)Recieve_Buffer,"DIN1234_ON"))
        {
          DIN = 0;
          if(GPIO_ReadInputDataBit(PORT_DIN1,PIN_DIN1) == RESET)DIN |= 0x01;
          if(GPIO_ReadInputDataBit(PORT_DIN2,PIN_DIN2) == RESET)DIN |= 0x02;
          if(GPIO_ReadInputDataBit(PORT_DIN3,PIN_DIN3) == RESET)DIN |= 0x04;
          if(PB_ADC > 3600) DIN |= 0x08;   
          //if(GPIO_ReadInputDataBit(PORT_DIN4,PIN_DIN4) == SET)  DIN |= 0x08;
          
         
        }
        else if(strstr((char*)Recieve_Buffer,"DIN1234_OFF"))
        {
          if((GPIO_ReadInputDataBit(PORT_DIN1,PIN_DIN1) == SET)   && ((DIN & 0x01) == 1))Vehicle.DIN |= 0x01; else DIN &= 0xFE;
          if((GPIO_ReadInputDataBit(PORT_DIN2,PIN_DIN2) == SET)   && ((DIN & 0x02) == 2))Vehicle.DIN |= 0x02; else DIN &= 0xFD;
          if((GPIO_ReadInputDataBit(PORT_DIN3,PIN_DIN3) == SET)   && ((DIN & 0x04) == 4))Vehicle.DIN |= 0x04; else DIN &= 0xFB;
          
          if((PB_ADC < 2000) && ((DIN & 0x08) == 8))Vehicle.DIN |= 0x08; else DIN &= 0xF7;    

          //if((GPIO_ReadInputDataBit(PORT_DIN4,PIN_DIN4) == RESET) && ((DIN & 0x08) == 8))Vehicle.DIN |= 0x08; else DIN &= 0xF7;
          
         
          Flag_DO = SET;
          
          Recheck_Time = 99;
        }
        
        else if(strstr((char*)Recieve_Buffer,"EP_ON")){if(GPIO_ReadInputDataBit(PORT_BATT,PIN_BATT) == RESET)Flag_EP = SET;}
        else if(strstr((char*)Recieve_Buffer,"EP_OFF")){if((GPIO_ReadInputDataBit(PORT_BATT,PIN_BATT) == SET) && (Flag_EP == SET))Vehicle.Battery[0] = 'C'; else Vehicle.Battery[0] = 'B';}  
        
        else if(strstr((char*)Recieve_Buffer,"IGN_ON")){if(GPIO_ReadInputDataBit(PORT_IGN,PIN_IGN) == RESET)Flag_IGN = SET;}
        else if(strstr((char*)Recieve_Buffer,"IGN_OFF")){if((GPIO_ReadInputDataBit(PORT_IGN,PIN_IGN) == SET) && (Flag_IGN == SET))Vehicle.Ignition[0] = 'I'; else Vehicle.Ignition[0] = 'F';}  
        
        else if(strstr((char*)Recieve_Buffer,"EP_Test_Done"))Flag_LDR = SET;
        
        else if(strstr((char*)Recieve_Buffer,"COVER LDR"))Flag_CheckLDR1 = SET;
        else if(strstr((char*)Recieve_Buffer,"GLOW LDR")) Flag_CheckLDR2 = SET;
          
      }
      
/*-------------------- TEST MODE END -----------------------------------------*/ 
      else if(Flag_LogIn == SET)
      {
/*--------------------- GENEREAL SERIAL COMMANDS  ----------------------------*/   
         
       if(strstr((char*)Recieve_Buffer,"SET"))Flag_SerialConfig = SET; 
       else if(((strstr((char*)Recieve_Buffer,"STOP_MSG")) || (strstr((char*)Recieve_Buffer,"CLRSOS"))) && (Flag_Emrgcy == SET) && (Flag_STOPMSG == SET))
       {
           ED_Timer = 0;
           Flag_Emrgcy = RESET;
           
           Save_EMR();
           
           Flag_EA = RESET;
           Flag_EA_OFF = SET;  
           
           Flag_MAIN_PKT = SET;
           Flag_TER_PKT = SET;
           ServerHit_Time = 3; 
           TER_ServerHit_Time = TER_HitTime + 3;
        
           Flag_EM_LED = RESET; 
           Get_EMRGY_PKT(); 
           Flag_HitServ = SET;
           Flag_USN = SET;
        }
       else if(strstr((char*)Recieve_Buffer,"@SET#"))Flag_SerialConfig = SET; 
        /*---------SERIAL COMMANDS -------------------------------------------*/
        //else if(strstr((char*)Recieve_Buffer,"SET"))Flag_SerialConfig = SET; 
        else if(strstr((char*)Recieve_Buffer,"#START_TEST"))
        {
          Flag_SelfTest = SET;
          Flag_USN      = RESET;
          Flag_TxENB    = RESET;
          Flag_LogIn    = RESET;
          Flag_PWD_Req  = RESET;
          Flag_Debug_GNSS = RESET;
          Flag_Debug_GPRS = RESET;
        }
       else if(strstr((char*)Recieve_Buffer,"@GET#IMEI"))
        {
          Init_Time = 5;
          Flag_USN   = RESET;
          Flag_TxENB = RESET;
          Flag_LogIn = RESET;
          Flag_PWD_Req = RESET;
          Flag_Debug_GNSS = RESET;
          Flag_Debug_GPRS = RESET;
          Flag_GETIMEI = SET;
        }
       
        else if(strstr((char*)Recieve_Buffer,"CLR"))Flag_SerialConfig = SET; 
        else if(strstr((char*)Recieve_Buffer,"GET"))Flag_SerialConfig = SET; 
        else if(strstr((char*)Recieve_Buffer,"RST"))Flag_SerialConfig = SET; 
        else if(strstr((char*)Recieve_Buffer,"FCTRY"))Flag_SerialConfig = SET; 
        else if(strstr((char*)Recieve_Buffer,"GEOFCTRY"))Flag_SerialConfig = SET; 
        else if(strstr((char*)Recieve_Buffer,"POLL"))Flag_SerialConfig = SET; 
        
        else if(strstr((char*)Recieve_Buffer,"GPSD"))Flag_SerialConfig = SET; 
        else if(strstr((char*)Recieve_Buffer,"GPSC"))Flag_SerialConfig = SET; 
        else if(strstr((char*)Recieve_Buffer,"GSMD"))Flag_SerialConfig = SET; 
        else if(strstr((char*)Recieve_Buffer,"GSMC"))Flag_SerialConfig = SET; 
        else if(strstr((char*)Recieve_Buffer,"ACTV"))Flag_SerialConfig = SET; 
        else if(strstr((char*)Recieve_Buffer,"HCHK"))Flag_SerialConfig = SET; 
        else if(strstr((char*)Recieve_Buffer,"HLTH"))Flag_SerialConfig = SET; 
        

        else if(strstr((char*)Recieve_Buffer,"@CLR#"))Flag_SerialConfig = SET;
        else if(strstr((char*)Recieve_Buffer,"@GET#IMEI")){Init_Time = 5;Flag_GETIMEI = SET;}
        else if(strstr((char*)Recieve_Buffer,"@PASS#EFP"))Flag_SerialConfig = SET;
        else if(strstr((char*)Recieve_Buffer,"@IRNSSCOLD#"))Flag_Cold = SET;
        else if(strstr((char*)Recieve_Buffer,"@IRNSSWARM#"))Flag_Warm = SET;
        else if(strstr((char*)Recieve_Buffer,"@IRNSSHOT#"))Flag_Hot = SET;
        else if(strstr((char*)Recieve_Buffer,"#set$"))Flag_SerialConfig = SET;
        else 
        {
          Flag_SER_SYNErr = SET;
          Flag_USN  = RESET;
          Flag_PWD_Req = RESET;
        }
/*--------------------- GENEREAL SERIAL COMMANDS END -------------------------*/     
/*--------------------- SERIAL COMMANDS NIPPON -------------------------------*/   
        
       if(Flag_SerialConfig == SET)
       {
         strcpy(Config_Buffer,Recieve_Buffer); 
       }
       }
      
      else 
      {
        if(strstr((char*)Recieve_Buffer,"#START_TEST"))
        {
          Flag_SelfTest = SET;
          Flag_USN      = RESET;
          Flag_TxENB    = RESET;
          Flag_LogIn    = RESET;
          Flag_PWD_Req  = RESET;
          Flag_Debug_GNSS = RESET;
          Flag_Debug_GPRS = RESET;
        }
        else if(strstr((char*)Recieve_Buffer,"@GET#IMEI"))
        {
          Init_Time = 5;
          Flag_GETIMEI = SET;
          Flag_USN = RESET;
          Flag_TxENB = RESET;
          Flag_LogIn = RESET;
          Flag_PWD_Req = RESET;
          Flag_Debug_GNSS = RESET;
          Flag_Debug_GPRS = RESET;
        }
        else if(SerPtr = strstr((char*)Recieve_Buffer,"\r"))
        {
          *SerPtr = 0;
        
          if(Flag_PWD_Req == SET)
          {
            if((strcmp((char*)Recieve_Buffer,SER_PWD) == 0) || (strstr(Recieve_Buffer,"@MASS#PWD")))
            {
              Flag_PWD_Req = RESET;
              Flag_LogIn = SET;
              Flag_TxENB = SET;
              Flag_USN = SET;
            }
            else 
            {
              Flag_Ser_Err = SET;
            }
          }
          else if((strcmp((char*)Recieve_Buffer,SER_USN) == 0) || (strstr(Recieve_Buffer,"@MASS#PWD")))
          {
            Flag_USN = SET;
            Flag_PWD_Req = SET;
          }
          else 
          {
            if(Flag_logRST == SET)Flag_logRST = RESET;
            else Flag_Ser_Err = SET;
          }
        }
        
      }
                                         
      memset(Recieve_Buffer,0,strlen(Recieve_Buffer));
      RcvCnt_Serial = 0;
      
    }
    else
     {
      Recieve_Buffer[RcvCnt_Serial] = RcvIn;
      if(RcvIn != 0)RcvCnt_Serial++;
      if(RcvCnt_Serial > 2308)RcvCnt_Serial = 0; 
     };
    
   USART_ClearITPendingBit(USART3,USART_IT_RXNE);
  }
  
  if(USART_GetITStatus(USART6, USART_IT_RXNE) != RESET)
  {
    RcvIn = (u16)(USART6->RDR & (u16)0x01FF);
    if(RcvIn == 10)
    {
      RcvIn = 0;
    }
    else
     {
      Recieve_Buffer[RcvCnt_Serial] = RcvIn;
      RcvCnt_Serial++;if(RcvCnt_Serial > 2308)RcvCnt_Serial = 0; 
     };
    
    USART_ClearITPendingBit(USART6,USART_IT_RXNE);

  }
   else
   { 
     USART_ClearITPendingBit(USART3,USART_IT_CTS);
     USART_ClearITPendingBit(USART3,USART_IT_TC);
     USART_ClearITPendingBit(USART3,USART_IT_RXNE);
     USART_ClearITPendingBit(USART3,USART_IT_ORE);
     RcvIn = (u16)(USART3->RDR & (u16)0x01FF);
     
     USART_ClearITPendingBit(USART6,USART_IT_CTS);
     USART_ClearITPendingBit(USART6,USART_IT_TC);
     USART_ClearITPendingBit(USART6,USART_IT_RXNE);
     USART_ClearITPendingBit(USART6,USART_IT_ORE);
     //RcvIn = (u16)(USART3->RDR & (u16)0x01FF);
   };
}

void EXTI0_1_IRQHandler(void) 
{
  if(EXTI_GetITStatus(EXTI_Line1) != RESET)
  {
    /* Clear the  EXTI line 1 pending bit */
    EXTI_ClearITPendingBit(EXTI_Line1);
   
    if((RTC_ReadBackupRegister(RTC_BKP_DR2) & 0x0000FFFF) == 'S')
    {
      Flag_PowerOff = RESET;
      RTC_WriteBackupRegister(RTC_BKP_DR1,((Frame_Num_TER << 8) | (Flag_PowerOff)));
     
      RTC_WriteBackupRegister(RTC_BKP_DR2,((ServerHit_Time << 16) | 'E'));
      if(Flag_SPIOK == SET)
      {
        TAKE_FUL_BKP();
      }
      Flag_DeepSleep = RESET;
      SYSTEM_SW_RESET;
    }
  }
}

void EXTI2_3_IRQHandler(void) 
{
  if(EXTI_GetITStatus(EXTI_Line3) != RESET)
  {
    /* Clear the  EXTI line 1 pending bit */
    EXTI_ClearITPendingBit(EXTI_Line3);
   
    if((RTC_ReadBackupRegister(RTC_BKP_DR2) & 0x0000FFFF) == 'S')
    {
      
      RTC_WriteBackupRegister(RTC_BKP_DR2,((ServerHit_Time << 16) | 'I'));
      if(Flag_SPIOK == SET)
      {
        TAKE_FUL_BKP();
      }
      Flag_DeepSleep = RESET;
      SYSTEM_SW_RESET;
    }
  }
}


void EXTI4_15_IRQHandler(void)
{
  if(EXTI_GetITStatus(EXTI_Line7) != RESET)
  {
    /* Clear the  EXTI line 1 pending bit */
    EXTI_ClearITPendingBit(EXTI_Line7);
    AM_TimeOut = 0;
    if((RTC_ReadBackupRegister(RTC_BKP_DR2) & 0x0000FFFF) == 'S')                // MEMS
    {
      
      RTC_WriteBackupRegister(RTC_BKP_DR2,((ServerHit_Time << 16) | 'W'));
      if(Flag_SPIOK == SET)
      {
        TAKE_FUL_BKP();
      }
      Flag_DeepSleep = RESET;
      SYSTEM_SW_RESET;
    }
  }
  
  
   if(EXTI_GetITStatus(EXTI_Line8) != RESET)
  {
    /* Clear the  EXTI line 1 pending bit */
    EXTI_ClearITPendingBit(EXTI_Line8); 
    if(((RTC_ReadBackupRegister(RTC_BKP_DR2) & 0x0000FFFF) == 'S') && (Wake_Mode != 5) && (Flag_DS_RM == RESET))  //module RI
    {
      
      RTC_WriteBackupRegister(RTC_BKP_DR2,((ServerHit_Time << 16) | 'Q'));
      if(Flag_SPIOK == SET)
      {
        TAKE_FUL_BKP();
      }
      Flag_DeepSleep = RESET;
      
      SYSTEM_SW_RESET;
    }
  }
  
}


//void CEC_CAN_IRQHandler(void)
//{
//  CAN_Receive(CAN, CAN_FIFO0, &RxMessage);
//  
//  if((RxMessage.StdId == 0x321)&&(RxMessage.IDE == CAN_ID_STD) && (RxMessage.DLC == 1))
//  {
//    
//  }
//}

void DMA1_Ch2_3_DMA2_Ch1_2_IRQHandler(void)
{
   if(DMA_GetITStatus(DMA2_IT_TC1) == SET)
    { 
       /* Disable DMA */
       DMA_ClearFlag(DMA2_IT_TC1);
       DMA_Cmd(DMA2_Channel1, DISABLE);
       
       if(Flag_LogIn == SET)Flag_TxENB = SET; 
    }
}


/*************** TIMER 14 TO CALIBRATE LSI CLOCK ******************************/
void TIM14_IRQHandler(void)
{
  if (TIM_GetITStatus(TIM14, TIM_IT_CC1) != RESET)
  {
    /* Clear TIM14 Capture Compare 1 interrupt pending bit */
    TIM_ClearITPendingBit(TIM14, TIM_IT_CC1);
    
    if(CaptureNumber == 0)
    {
      /* Get the Input Capture value */
      IC1ReadValue1 = TIM_GetCapture1(TIM14);
      CaptureNumber = 1;
    }
    else if(CaptureNumber == 1)
    {
       /* Get the Input Capture value */
       IC1ReadValue2 = TIM_GetCapture1(TIM14); 
       TIM_ITConfig(TIM14, TIM_IT_CC1, DISABLE);

       /* Capture computation */
       if (IC1ReadValue2 > IC1ReadValue1)
       {
         PeriodValue = (IC1ReadValue2 - IC1ReadValue1);
       }
       else
       {
         PeriodValue = ((0xFFFF - IC1ReadValue1) + IC1ReadValue2);
       }
       /* capture of two values is done */
       CaptureNumber = 2;
    }
  }
}



/******************************************************************************/
/*                 STM32F0xx Peripherals Interrupt Handlers                   */
/*  Add here the Interrupt Handler for the used peripheral(s) (PPP), for the  */
/*  available peripheral interrupt handler's name please refer to the startup */
/*  file (startup_stm32f0xx.s).                                               */
/******************************************************************************/


/**
  * @brief  This function handles PPP interrupt request.
  * @param  None
  * @retval None
  */
/*void PPP_IRQHandler(void)
{
}*/

/**
  * @}
  */

/**
  * @}
  */