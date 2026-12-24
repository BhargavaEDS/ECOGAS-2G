/******************** (C) COPYRIGHT 2018 EDS-INDIA *****************************
* File Name     : App_init.c					       	       *
* Author        : DILEEP SINGH                                                 *
* Date          : 24/01/2018                                                   *
* Description   : This file provides all Application Initialization function   *
* Revision	: Rev0							       *
*******************************************************************************/
#include "Main.h"                                                               // HEADER FILE 
#include "App_Init.h"  

FlagStatus Flag_SPIOK;

uint16_t 
Time2SleepAgain,
SleepAgainTime;

extern FlagStatus Flag_DeepSleep;
extern char SRVR_IP[4][50];                                                                   // TCP IP 


extern uint8_t
CHRG_Delay,
DO_STATUS;

extern uint16_t 
SRVR_Port[4],

BKP_Uploaded[2],                                                                // BACKUP UPLOADED IN CURRENT CONNECTION CYCLE 
EMG_Button_Press,

TER_HitTime,
TER_ServerHit_Time;


void INIT_APP(void)
{
  uint16_t  var;
  char *Ptr,*SPtr;
  char loc_buffer[70];
  uint32_t FlashAddress;
  uint8_t GP_Counter;
    
  
  memset(loc_buffer,0,70);
  GP_Counter   = 0;
  FlashAddress = 0;
  var = 0;                                                                      /* RESET THE VALUE */
  Ptr = NULL;                                                                   /* SET NULL POINTER */
  SPtr = NULL;
  
  Hitting_Try = 0;
  
  
/*---------- TCP PACKET NUMBER -----------------------------------------------*/  
  
  Flag_Emrgcy = (FlagStatus)(RTC_ReadBackupRegister(RTC_BKP_DR3));
  Frame_Num = (RTC_ReadBackupRegister(RTC_BKP_DR3) >> 8);
  
  Flag_PowerOff = (FlagStatus)(RTC_ReadBackupRegister(RTC_BKP_DR1));
  Frame_Num_TER = (RTC_ReadBackupRegister(RTC_BKP_DR1) >> 8); 
  
  if(Flag_Emrgcy)Flag_Emrgcy = RESET;
  
  
  if(Flag_PowerOff == RESET)
  {
    REG_LM2576(ENABLE);                                                           /*  ENABLE EXTERNAL POWER SUPPLY  */
  }
  else
  {
    REG_LM2576(DISABLE);                                                           /*  DISABLE EXTERNAL POWER SUPPLY  */
  }

  MODULE_L89(ENABLE);                                                           /*  ENABLE MODULE L89 */                                                               
  Flag_Check_EXT_PWR = SET;
  
 /*---------- VEHICLE DATA ---------------------------------------------------*/
  
  //Vehicle.HDR[0] = HEADER_ID; Vehicle.HDR[1] = 0;                               // VENDOR HEADER 
  //sprintf(Vehicle.VID,VENDOR_ID);                                               // VENDOR ID 
  sprintf(Vehicle.VRN,"NA00000000");                                            // VEHICLE REGISTRATION NO.
  sprintf(&Vehicle.Master_No[0][0],"NA00000000");                                      // SET MASTER NUMBER 
  sprintf(&Vehicle.Master_No[1][0],"NA00000000");                                      // SET MASTER NUMBER 
  sprintf(&Vehicle.Master_No[2][0],"NA00000000");                                      // SET MASTER NUMBER 
  sprintf(&Vehicle.Master_No[3][0],"NA00000000");                                      // SET MASTER NUMBER 
  sprintf(&Vehicle.Master_No[4][0],"NA00000000");                                      // SET MASTER NUMBER 

/*---------- GNSS DATA -------------------------------------------------------*/
  Flag_GNSSFix = RESET;                                                         // GNSS FIX RESET 
  GNSS_Time    = GNSS_INTERVAL;                                                      
  GNSS_FailTime = 0;
 
/*---------- SIM RELATED VARIABLES -------------------------------------------*/
  Flag_SWAP = RESET;
  Flag_CSQErr = RESET;
  SIM_Err = 0;
  sprintf(GPRSData.SET_APN,"taisysnet");
  
/*---------- CHECK WAKE UP CAUSE ---------------------------------------------*/  
  if((RCC_GetFlagStatus(RCC_FLAG_PORRST)) == SET)
  {
    RCC_ClearFlag();                                                            // CLEAR RCC FLAGS 
  }
  else 
  {
    GP_Counter = 0;
    for(GP_Counter = 0; GP_Counter < 15; GP_Counter++)
    {
      if((IMEI[GP_Counter] < '0') || (IMEI[GP_Counter] > '9'))
      {
        memset(IMEI,0,16);
        break;
      }
      if(IMEI[0] == '0')
      {
         memset(IMEI,0,16); break;
      }
    }
    IMEI[15] = 0;
    
    if(((OFF_LAT[11] != 'N') || OFF_LON[11] != 'E')) 
    {
      memset(OFF_LAT,0,15);
      memset(OFF_LON,0,15); 
      Flag_OFFGNSS = RESET;
    }

      
  }
  
  GNSS_Time = 20;   // initial GNSS Set Time                                                         // Initial GNSS Check Time

/*---------- GET DATA FROM MICROCONTROLLER FLASH MEMORY ----------------------*/
  Get_Config();                                                                 // GET SAVED/DEFAULT CNFIGURATION FROM FLASH
  
  
/*---------- DIGITAL OUTPUT --------------------------------------------------*/
  if((DO_STATUS & 0x01) == 0x01){Vehicle.DOUT |= 0x01; OP1_START;}
  else {Vehicle.DOUT &= 0xFE; OP1_STOP;}  
  if((DO_STATUS & 0x02) == 0x02){Vehicle.DOUT |= 0x02; OP2_START;}
  else {Vehicle.DOUT &= 0xFD; OP2_STOP;} 


  
/*---------- CHECK SPI FLASH MEMORY ------------------------------------------*/
  FlashAddress = SPI_FLASH_ReadID();                                            // GET FLASH STATUS WORKING 
  if(FlashAddress == 0xEF4018 || FlashAddress == 0xEF4017 || FlashAddress == 0x852018  || FlashAddress == 0xB4018)
  {
    Flag_SPIOK   = SET;
  }
  else Flag_SPIOK = RESET;  

/*---------- READING BACKUP FROM FLASH ---------------------------------------*/
  FlashAddress = SPIFLASH_CONFIG;                                               // SET FLASH ADDRESS TO ZERO 
  if(Flag_SPIOK == SET)                                                     
  {
    memset(loc_buffer,0,70);
    SPI_FLASH_BufferRead(loc_buffer,FlashAddress,49);                        // FLASH READ FROM GPRS SEND BUFFER 
    if(Ptr = strstr(loc_buffer,"Backup1-"))
    {
      Ptr += 8;
      TCP_BackCnt[MAIN] = atoi(Ptr);                                           // TCP BACK COUNT VALUE OF PRIMARY SERVER 
   
      if(Ptr = strstr(Ptr,"Backup2-"))
       {
        Ptr += 8;
        TCP_BackCnt[TER] = atoi(Ptr);                                         // TCP BACK COUNT VALUE OF SECONDARY SERVER 
      }
      if(Ptr = strstr(Ptr,"EMRGY-"))
       {
       Ptr += 6;
       EMRGY_BKP_No = atoi(Ptr);
       }
    }
  }
  
 /*---------- READ ODOMETER VALUE FROM SPI FLASH -----------------------------*/
  FlashAddress = SPIFLASH_CONFIG_ODO;
  if(Flag_SPIOK == SET)                                                     
  {
    memset(loc_buffer,0,70);
    SPI_FLASH_BufferRead(loc_buffer,FlashAddress,69);                        // FLASH READ FROM GPRS SEND BUFFER 
    if(Ptr = strstr(loc_buffer,"KM-"))
    {
      Ptr += 3;
      if((KM < atoi(Ptr)) || (((KM - atoi(Ptr)) > 0) && ((KM - atoi(Ptr)) < 250)))
      {
        KM = atoi(Ptr); 
        if(Ptr = strstr(Ptr,"MTR-"))
         {
           Ptr += 4;
           MTR = atoi(Ptr);                                         // TCP BACK COUNT VALUE OF SECONDARY SERVER 
           if(MTR > 1000)MTR = 0;
         }
      }
      if(KM > 999999)KM = 0;
      
      if(Flag_POR == RESET)
      {
        if(Ptr = strstr(loc_buffer,"Lat-"))
        {
          Ptr += 4;
          SPtr = Ptr;
          if(Ptr = strstr(Ptr,","))
          {
            memset(Last_Lat,0,15);
            if((Ptr-SPtr < 15) && (Ptr > SPtr))memcpy(Last_Lat,SPtr,Ptr-SPtr);
            if(strlen(Last_Lat) < 5)strcat(Last_Lat,"00.000000,N,");
            else if(!strstr(Last_Lat,"N"))strcat(Last_Lat,",N,");
          }
          else strcat(Last_Lat,"00.000000,N,");
        }
        if(Ptr = strstr(loc_buffer,"Lon-"))
        {
          Ptr += 4;
          SPtr = Ptr;
          if(Ptr = strstr(Ptr,","))
          {
            memset(Last_Lon,0,15);
            if((Ptr-SPtr < 15) && (Ptr > SPtr))memcpy(Last_Lon,SPtr,Ptr-SPtr);
            if(strlen(Last_Lon) < 5)strcat(Last_Lon,"00.000000,E,");
            else if(!strstr(Last_Lon,"E"))strcat(Last_Lon,",E,");
          }
          else strcat(Last_Lon,"00.000000,E,");
        }
      }
      else 
      {
        Flag_POR = RESET;
        Write_Oddo();
      }
     }
   }
  
/*---------- READ FROM LOCAL BACKUP REGISTER ---------------------------------*/  
  var = RTC_ReadBackupRegister(RTC_BKP_DR0) >> 16;                              // MSB 16 BIT FOR MAIN SERVER 
  if(var != 0 && var < 40001 && var > TCP_BackCnt[MAIN])TCP_BackCnt[MAIN] = var;                           // EXTRACT TCP BACK COUNT OF PRIMARY SERVER FROM BACKUP REGISTER 0

  var = (RTC_ReadBackupRegister(RTC_BKP_DR0) & 0x0000FFFF);                         // LSB 16 BITS FOR TERTIARY SERVER 
  if(var != 0 && var < 20001 && var > TCP_BackCnt[TER])TCP_BackCnt[TER] = var;                            // EXTRACT TCP BACK COUNT OF SECONDARY SERVER FROM BACKUP REGISTER 1
  
  if(GPIO_ReadInputDataBit(PORT_BATT,PIN_BATT) == RESET)Vehicle.Battery[0] = 'C';  // SOURCE POWER FROM EXTERNAL BATTERY   
  else 
  {
    Vehicle.Battery[0]  = 'B';                                                  // SOURCE POWER FROM INTERNAL BATTERY 
    Vehicle.Ignition[0] = 'F';                                                  // IGNITION OFF
    if(Flag_GNSSFix)
    {
      Get_Location(); 
      if((Flag_ValidGNSSString == SET) && (Flag_OFFGNSS == RESET))
      {
        Flag_OFFGNSS = SET; 
        memset(OFF_LAT,0,15);
        memset(OFF_LON,0,15);
        memcpy(OFF_LAT,GNSSData.LAT,14);
        memcpy(OFF_LON,GNSSData.LON,14);
      }
    };
  }
  
  Vehicle.Batt_Status[0] = '1';                                                 // INITIAL BATTERY HEALTH OK CONSIDERED 
  Vehicle.Tamper[0]='1';                                                        // LET CONSIDER BOX IS OK AT START UP TIME  
    
  if(GPIO_ReadInputDataBit(PORT_DIN1,PIN_DIN1) == RESET)Vehicle.DIN |= 0x01;    // DIGITAL INPUT 1 ON/HIGH 1 ACTIVE HIGH
  else Vehicle.DIN &= 0xFE;                                                     // DIGITAL INPUT 1 OFF/LOW 0
  
  if(GPIO_ReadInputDataBit(PORT_DIN2,PIN_DIN2) == RESET)Vehicle.DIN |= 0x02;    // DIGITAL INPUT 2 ON/HIGH 1 ACTIVE HIGH
  else Vehicle.DIN &= 0xFD;                                                     // DIGITAL INPUT 2 OFF/LOW 0
                                                     
  if(GPIO_ReadInputDataBit(PORT_DIN3,PIN_DIN3) == RESET)Vehicle.DIN |= 0x04;    // DIGITAL INPUT 3 ON/HIGH 1 ACTIVE HIGH
  else Vehicle.DIN &= 0xFB;                                                     // DIGITAL INPUT 3 OFF/LOW 0
  
  /*---------- EMERGENCY BUTTON ----------------------------------------------*/
   Vehicle.DIN |= 0x08;                                                         // DIGITAL INPUT 4 OFF/LOW 0
  

  if(GPIO_ReadInputDataBit(PORT_IGN,PIN_IGN) == SET) 
   {
    Vehicle.Ignition[0] = 'F';                                                  // IGNITION OFF
    if(Flag_GNSSFix)
    {
      Get_Location(); 
      if((Flag_ValidGNSSString == SET) && (Flag_OFFGNSS == RESET))
      {
        Flag_OFFGNSS = SET; 
        memset(OFF_LAT,0,15);
        memset(OFF_LON,0,15);
        memcpy(OFF_LAT,GNSSData.LAT,14);
        memcpy(OFF_LON,GNSSData.LON,14);
      }
    };
   } 
  else
  {
    if((RTC_ReadBackupRegister(RTC_BKP_DR2) & 0x0000FFFF) == 'S'){ Flag_IgnOn = SET; AID = 7;};
    
    Vehicle.Ignition[0] = 'I';                                                  // IGNITION ON
    Flag_OFFGNSS = RESET;
    memset(OFF_LAT,0,15);
    memset(OFF_LON,0,15);

    REG_LM2576(ENABLE);
   
            
    Flag_DeepSleep = RESET;Flag_SleepMode = RESET;
    Flag_DS_RM = RESET;DSC = 0;
    RTC_WriteBackupRegister(RTC_BKP_DR2,((ServerHit_Time << 16) | 'N')); 
            
    /******** EXT BATT CUT OFF CHECH ***********/ 
    Flag_Check_EXT_PWR = SET;
  
    Flag_PowerOff = RESET;
    Flag_EXT_Batt_Cut = RESET;
            
    CHRG_Delay = 100;
    RTC_WriteBackupRegister(RTC_BKP_DR1,((Frame_Num_TER << 8) | (Flag_PowerOff))); 
          
  }
  
  /***************** EXTERNAL BATTERY CHECK ******************************/
   Vehicle.EXT_VOLT = ADCConvertedValue[4]*0.0088+0.9002;
   if(Vehicle.EXT_VOLT > 6 && Vehicle.EXT_VOLT < 17){EXT_BATT_END = 10.5; EXT_PWR_FCTR=1;} // EXTERNAL POWER SOURCE 12V BATTERY            
   else if(Vehicle.EXT_VOLT > 17){EXT_BATT_END = 21; EXT_PWR_FCTR = 2;}            // EXTERNAL POWER SOURCE 24V BATTERY
  
  
   EXT_Batt_CutOff = EXT_BATT_END + (4.0 * EXT_PWR_FCTR * (EBL))/100.0;      // SET EXTERNAL BATTERY CUT-OFF VALUE
   if(Vehicle.EXT_VOLT < EXT_Batt_CutOff && Vehicle.INT_VOLT > 3.7){ REG_LM2576(DISABLE); };
   
/***********************************************************************/
   
  sprintf(GPRSData.IMEI_No,"N.A.00000000000");                                  // SET IMEI NUMBER                                  
  MODULE_M66_RST();
               
  
  /*---------------------- Define Statup Variables -----------------------------*/
  BKP_Uploaded[MAIN]  = 0;
  BKP_Uploaded[TER]   = 0;
  SHOOT_CNT[MAIN]     = 0;
  SHOOT_CNT[TER]      = 0;
  Upload_CNT[MAIN]    = 0;
  Upload_CNT[TER]     = 0;
  RAM_BakCnt[MAIN]    = 0;
  RAM_BakCnt[TER]     = 0;
  
  Date[8] = ',';
  Date[9] = 0;
  
  No_Hit_Time  = 0;
  Modem_NoResp = 0;                                                             // RESET MODEM NO RESPONSE 
  
  HLTH_TIMER        = HLTH_FRQ;
  EMRGY_PKTHit_Time = ES_Time; 
  EMG_Button_Press  = EMG_BP_FREQ;                                              // VALUE IN MILISECONDS 

  char T = RTC_ReadBackupRegister(RTC_BKP_DR2) & 0x0000FFFF;
  if(Flag_DeepSleep == RESET && T != 'S')
  {
    ServerHit_Time    = StandBy_Time;
    Current_Hit_Time  = StandBy_Time;
  }
  
  Time2SleepAgain   = SleepAgainTime;
  TER_ServerHit_Time = Current_Hit_Time + 5;

  /*--------------- PROTOCOL SELECTION ---------------------------------------*/
  if(Protocol > 5)Protocol = 0;
 
}