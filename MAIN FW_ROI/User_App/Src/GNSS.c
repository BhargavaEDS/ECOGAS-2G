/******************** (C) COPYRIGHT 2018 EDS INDIA******************************
* File Name     : GNSS.c   	              		       	               *
* Author        : DILEEP SINGH                                                 *
* Date          : 24/01/2018                                                   *
* Description   : This file has all subroutibnes for GNSS functions            *
* Revision	: Rev0			                                       *
*******************************************************************************/
/* Includes ------------------------------------------------------------------*/
#include "Main.h"

static void Get_Satellite(void);
static float DegMin_DecDeg(float);
static void Check_Fence(void);


char 
OS_Value[7],
OS_LAT[15],
OS_LON[15];

/*----- DATA TYPES & VARIABLES -----------------------------------------------*/
GNSS_InitTypeDef        GNSSData;                                               // GNSS DATA STRUCTURE
GF_InitTypeDef          GF[10];

FlagStatus
// GLOBLE
Flag_GNSS_EN_Tim,
Flag_IRNSSFix,
Flag_ValidGNSSString,                                                           // GPS STRING RECEOVED IS VALID
Flag_GNSSFix,                                                                   // GNSS DATA FIXED 

// EXTERN 
Flag_TOW,
Flag_GNSS_ENB,
Flag_OVS,
Flag_GEOEntry,
Flag_GEOExit,
Flag_OverSpeed;                                                                 // TO SEND OVERSPEED MESSAGE

char
// extern 
Valid_RMC[100],                                                                 // VALID RMC STRING
Rcv_GGA[100],                                                                   // RECEIVED GGA STRING FROM GPS
Rcv_GSA[100],                                                                   // RECEIVED GSA STRING FROM GPS

// globle
Rcv_RMC[100];                                                                   // RECEIVED RMC STRING FROM GPS


uint8_t
GEO_Buzz_Time,


Check_StateCNT,
Check_TowCNT,
// extern for other page
CMD_Time,
FenceArea,

//globle
GNSS_Time;                                                                      // GNSS CHECK TIME INTERVAL

uint16_t
GNSS_ENB_Timer,                                                                 // COUNTER FOR GPS ENABLE

// extern for other page
OVS_Time,                                                                       // OVER SPEED DETECT TIME CYCLE 
OVS_DeadTime,
OVS_Buzz_Timer,
//globle
GNSS_FailTime;                                                                  // UP COUNTER UNTILL GPS/GNSS GET FIX

float
// extern for others
Last_Angle,
Current_Angle,
Mems_Last_Speed,
Geo_Lat = 0.0,                                                                        // CURRENT GEO LATITUDE 
Geo_Long = 0.0,                                                                       // CURRENT GEO LONGITUDE
Current_Speed;                                                                  // CURRENT VEHICLE SPEED 

extern FlagStatus 
Flag_FalseLED_OFF,
Flag_GetStatus,
Flag_TER_PKT,
Flag_MAIN_PKT;

extern uint8_t
GPS_Visible_Satellite,
IRNSS_Visible_Satellite,
Speed_Limit;

extern uint16_t
TER_ServerHit_Time,
TER_HitTime;

extern float 
Avg_Speed;

__no_init  FlagStatus 
Flag_OFFGNSS;

__no_init  char
Last_Lat[15],
Last_Lon[15],
OFF_LAT[15],                                                                    // GNSS LATITUDE WHEN IGNITION OFF
OFF_LON[15]; 
/*----- END OF DATA TYPES & VARIABLES ----------------------------------------*/
/*******************************************************************************
* Function Name : SWITCH_MODULE_L89
* Description   : SWITCH ON/OFF L89 MODULE 
* Input         : REQUEST STATE 
* Output        : None
* Return        : None
*******************************************************************************/
void MODULE_L89(uint8_t state)
{
  switch(state)
  {
    case ENABLE       :  GNSS_ENB; CMD_Time = 3; Flag_GNSS_ENB = SET; Flag_FalseLED_OFF = SET; /*RESET_L89();*/ break;                    /* ENABLE MODULE L89  */
    case DISABLE      :  if((Flag_GNSSFix == SET || Flag_IRNSSFix == SET) && Flag_SleepMode == RESET)break;   // Do not disable if fixed
                         GNSS_DSB; Flag_GNSSFix = RESET; Flag_IRNSSFix = RESET; Flag_GNSS_ENB = RESET; GPS_Visible_Satellite = 0;IRNSS_Visible_Satellite = 0;break;                                       /* DISABLE MODULE L89 */
    default           :  GNSS_ENB; CMD_Time = 3; Flag_GNSS_ENB = SET;break;
  }
  
  GNSS_FailTime = 0;
}

/*******************************************************************************
* Function Name : SWITCH_MODULE_L89
* Description   : SWITCH ON/OFF L89 MODULE 
* Input         : REQUEST STATE 
* Output        : None
* Return        : None
*******************************************************************************/
void RESET_L89(void)
{
  GNSS_RESET;
  mSec_Delay(500);
  GNSS_RUN;
  
  GNSS_FailTime = 0;
}




///*******************************************************************************
//* Function Name : IRNSS_ENB
//* Description   : Enable the IRNSS constellation and OFF False PPS
//* Input         : REQUEST STATE 
//* Output        : None
//* Return        : None
//*******************************************************************************/

void IRNSS_ENB(void)
{
//  GNSS_PutString("$PSTMSETPAR,1201,4088535F");
//  mSec_Delay(200);
//  GNSS_PutString("$PSTMSAVEPAR");
//  mSec_Delay(200);
//  GNSS_PutString("$PSTMSETCONSTMASK,1033"); 
//  mSec_Delay(200);
  GNSS_PutString("$PSTMPPS,2,8,3");
  mSec_Delay(200);
  GNSS_PutString("$PAIR070,4*25"); 
  mSec_Delay(200);
  GNSS_PutString("$PSTMSAVEPAR");
}
/*******************************************************************************
* Function Name : GNSS USART Initialization
* Description   : Initialization USART communication
* Input         : None
* Output        : None
* Return        : None
*******************************************************************************/
void INIT_USART_GNSS(void)
{
    GPIO_InitTypeDef                    GPIO_InitStructure;
    USART_InitTypeDef                   USART_InitStructure;
    
    GPIO_PinAFConfig(GNSS_PORT,GPIO_PinSource3,GPIO_AF_1);                      // PIN CONNECTED TO GNSS RX
    GPIO_PinAFConfig(GNSS_PORT,GPIO_PinSource2,GPIO_AF_1);                      // PIN CONNECTED TO GNSS TX
   
    
    /* CONFIGURE USART2_Tx AS ALTERNATE FUNCTION PUSH-PULL USED TO TRANSMIT TO GPS */
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;                                // PIN CONFIGURED AS ALTERNATE FUNCTION 
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;                           // PIN MAX SPEED IS S50 MHz                            
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;                              // PIN CONFIGURED AS OPEN DRAIN 
    GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_NOPULL;                           // NO PULL UP / PULL DOWN 
    GPIO_InitStructure.GPIO_Pin   = GNSS_Tx ;                                   // ONLY TRANSMIT FROM GNSS
    GPIO_Init(GNSS_PORT, &GPIO_InitStructure);                                  // INITIALIZE GNSS PORT
    
    
    /*---------- CONFIGURE USART2_Rx AS ALTERNATE FUNCTION -------------------*/
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;                                // INTERNALLY PULLED UP
    GPIO_InitStructure.GPIO_Pin = GNSS_Rx ;                                     // ONLY RECEIVE FROM GNSS
    GPIO_Init(GNSS_PORT, &GPIO_InitStructure);                                  // INITIALIZE GNSS PORT
    
    
    /* USART2 configuration - for GNSS-----------------------------------------*/
    /* USART2 configured as follow:
          - BaudRate = Define in Board Defination
          - Word Length = 8 Bits
          - One Stop Bit
          - No parity
          - Hardware flow control disabled (RTS and CTS signals)
          - Receive and transmit enabled
    */

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);                      // ENABLE USART CLOCK
    USART_DeInit(GNSS_USART);                                                   // RESET TO DEFAULT STATE 

    USART_InitStructure.USART_BaudRate   = BAUD_RATE_GNSS;                              // SET GPS BAUDRATE => DEFINED IN HEADER FILE 
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;                 // 8 BIT
    USART_InitStructure.USART_StopBits   = USART_StopBits_1;                    // 1 STOP BIT
    USART_InitStructure.USART_Parity     = USART_Parity_No;                     // PARITY NONE
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;// HARDWARE FLOW CONTROL NONE
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;             // TX & RX ENABLED 

    /*---------- INITIALIZE USART 2 ------------------------------------------*/
    USART_Init(GNSS_USART, &USART_InitStructure);                               // INITIALIZE USART 2

    /*---------- ENABLE USART2 RECEIVE INTERRUPT -----------------------------*/
    USART_ITConfig(GNSS_USART, USART_IT_RXNE, ENABLE);                          // ENABLE RECEIVE INTERRUPT

    /*---------- ENABLE USART2 -----------------------------------------------*/
    USART_Cmd(GNSS_USART, ENABLE);                                              // ENABLE GPS USART
}
/*******************************************************************************
* Function Name : GNSS_PutString
* Description   : Send data to GNSS Modem and add 13,10 at the end
* Input         : string
* Output        : None
* Return        : None
*******************************************************************************/
void GNSS_PutString(char *s)
{
  mSec_Delay(10);
  while (*s != '\0')
  {
   while (USART_GetFlagStatus(GNSS_USART, USART_FLAG_TXE) == RESET);		// WAIT FOR COMPLETE TRANSMISSION TILL FLAG IS 0
     
   GNSS_USART->TDR = (*s & (uint16_t)0x01FF);                                    // SEND NEXT STRING VALUE
   s ++;                                                                        // INCREMENT POINTER 
   mSec_Delay(2);
  };
  mSec_Delay(5);
  
  while (USART_GetFlagStatus(GNSS_USART, USART_FLAG_TXE) == RESET);	        
  GNSS_USART->TDR = (13 & (uint16_t)0x01FF);					// SEND DATA BYTE 13<CR>
  while (USART_GetFlagStatus(GNSS_USART, USART_FLAG_TXE) == RESET);	                  
  GNSS_USART->TDR = (10 & (uint16_t)0x01FF);					// Send Data Byte 10<LF>
}
/*******************************************************************************
* Function Name  : Get_Location
* Description    : Get current time, location, Speed, heading, & date
* Input          : None
* Output         : None
* Return         : None
*******************************************************************************/
void Get_Location(void)
{
 static float 
 Last_Speed = 0.0,
 //Last_Angle = 0.0,
 Old_Lat    = 0.0,
 Old_Long   = 0.0;

 
 static uint8_t
 SPD_CNT = 0;
 
 uint16_t
 ChkSum,
 Get_ChkSum,
 TempLength,
 GP_Counter;
 
 FlagStatus Flag_AngleHit;
 /*---------- LOCAL VARIABLES ------------------------------------------------*/ 
 float 
 loc_float;  
 
 char *Ptr_Start,*Ptr_End,*Ptr;                                                 // LOCAL POINTER VARIABLES 
 char LOC[14],temp_buffer[10];
 uint16_t Temp_Dist;
 
 Temp_Dist  = 0;
 ChkSum     = 0;
 Get_ChkSum = 0;
 TempLength = 0;
 GP_Counter = 0;
 Ptr_Start  = NULL; 
 Ptr_End    = NULL;  
 Ptr        = NULL;
 
 loc_float = 0.0;
 memset(LOC,0,14);
 memset(temp_buffer,0,10);
 Flag_AngleHit = RESET;

 Flag_ValidGNSSString = RESET;                                                  // RESET STRING STATUS 

 Mems_Last_Speed = Current_Speed;

 /*---------- RMC STRING -----------------------------------------------------*/
 memset(Valid_RMC,0,99);                                                        // CLEAR BUFFER TO LOAD NEW VALUES 
 memcpy(Valid_RMC,&Rcv_RMC[7],99);                                              // COPY NEW DATA INTO "VALID RMC" BUFFER
 
 /*---------- CALCULATE CHECKSUM ---------------------------------------------*/
 ChkSum ^= 'G';ChkSum ^= Rcv_RMC[2];ChkSum ^= 'R';ChkSum ^= 'M';ChkSum ^= 'C';ChkSum ^= ',';
 
 Ptr = strchr(Valid_RMC,'*');                                                // CHECK '*' EOF
 if(Ptr)
  {
   Ptr += 3;*Ptr = 0;                                                     // BREAK STRING AFTER CHECKSUM
   Ptr -= 2;                                                                 // SET POINTER TO CHECKSUM FIRST CHARACTER 
   Get_ChkSum = CONVERTHEX(*Ptr) *16 + CONVERTHEX(*(Ptr+1));              // EXTRACT CHECKSUM VALUE FROM STRING         
   GP_Counter = strlen(Valid_RMC) - 3;                                          // FIND LENGTH OF STRING EXCLUDING ( EOF + 2 Chksum)
   for(TempLength = 0; TempLength < GP_Counter;TempLength++)
   ChkSum ^= Valid_RMC[TempLength];                                             // CALCULATE CHECKSUM ENTRIRE STRING 
   if(Get_ChkSum == ChkSum)Flag_ValidGNSSString = SET;                          // COMPARE CHECKSUM RECEIVED AND CALCULATED 
  };
 if(Flag_ValidGNSSString == SET)                                                // EXTRACT DATA AFTER CHECKSUM VERIFICATION        
 {
  /*----- TIME ---------------------------------------------------------------*/
   Ptr_Start = &Valid_RMC[0];
   memcpy((char*)GNSSData.TIME,Ptr_Start,6);
   GNSSData.TIME[6] = ',';GNSSData.TIME[7] = 0;                                 // GET TIME FROM VALID RMC STRING
   
   
   /*----- GNSS VALID FLAG ---------------------------------------------------*/
   if(strstr(Valid_RMC,",A,"))
   {
     Ptr_End = strstr((char*)Valid_RMC,",A,");
   }
   else if(strstr(Valid_RMC,",D,"))
   {
     Ptr_End = strstr((char*)Valid_RMC,",D,");
   }
   if(Ptr_End)
   {
   GNSS_FailTime = 0;                                                             // RESET GNSS FAIL TIME 
   Ptr_End += 3;
    /*----- LATITUDE ----------------------------------------------------------*/
   
    Ptr_Start = Ptr_End;
    Ptr_End = strstr(Ptr_Start,",N,");
    if(Ptr_End)                                                                 // EXTRACT DATA USING LATITUDE DIRECTION 
      {
        if(GNSSData.LAT[0] != 0)
        {
          memset(Last_Lat,0,15);
          if(Ptr = strstr(GNSSData.LAT,",N"))strncpy(Last_Lat,GNSSData.LAT,Ptr-GNSSData.LAT);                                          // LAST VALID LATITUDE                     
        }
             
        Ptr_End  += 3;                                                          // INCREASE POINTER 
        TempLength = Ptr_End - Ptr_Start;                                       // EXTRACT DATA LENGTH 
        memset(LOC,0,14);                                                       // CLEAR LOCAL BUFFER 
        memcpy((char*)LOC,Ptr_Start,TempLength);                                // PASTE LATITUDE INTO LOCAL BUFFER
        
        memset(GNSSData.LAT,0,15);
      
        Ptr_Start = strstr(LOC,".");                                            // SEARCH "DOT" IN LOCAL BUFFER 
        Ptr_Start -= 2;                                                         // SET POINTER 2 STEPS BACKWORD TO EXTRACT MM.MMMM FROM DDDMM.MMMM
        memset(temp_buffer,0,10);                                               // CLEAR TEMP BUFFER 
        ftoa(atof(Ptr_Start)/60,temp_buffer, 0, 7);                             // CONVERT FLOAT VALUE INTO CHARACTER 
        *Ptr_Start = 0;                                                         // SEPARATE DDD FROM DDDMM.MMMM
        strcpy(GNSSData.LAT,LOC);                                               // COPY DDD INTO GNSSDATA 
        strcat(GNSSData.LAT,temp_buffer);                                       // ADD ".DDDDDD" INTO GNSSDATA
        strcat(GNSSData.LAT,",N,");                                             // ADD DIRECTION INTO GNSSDATA
      
        if(Vehicle.Ignition[0] == 'I')Geo_Lat = atof(GNSSData.LAT);
      };
   
     /*----- LONGITUDE -------------------------------------------------------*/
     Ptr_Start = Ptr_End + 1;
     Ptr_End = strstr(Ptr_Start,",E,");
     if(Ptr_End)                                                                // EXTRACT DATA USING LONGITUDE DIRECTION 
     {
       if(GNSSData.LON[0] != 0)
       {
          memset(Last_Lon,0,15);
          if(Ptr = strstr(GNSSData.LON,",E"))strncpy(Last_Lon,GNSSData.LON,Ptr-GNSSData.LON);                                          // LAST VALID LATITUDE                     
       }

       Ptr_End += 3;                                                            // INCREASE POINTER
       TempLength = Ptr_End - Ptr_Start;                                        // EXTRACT DATA LENGTH
       memset(LOC,0,14);                                                        // CLEAR LOCAL BUFFER 
       memcpy((char*)LOC,Ptr_Start,TempLength);                                 // PASTE LONGITUDE INTO LOCAL BUFFER 
       
       memset(GNSSData.LON,0,15);
       
       Ptr_Start = strstr(LOC,".");                                             // SEARCH "DOT" IN LOCAL BUFFER 
       Ptr_Start -= 2;                                                          // SET POINTER 2 STEPS BACKWARD TO EXTRACT MM.MMMM FROM DDDMM.MMMM 
       memset(temp_buffer,0,10);                                                // CLEAR TEMP BUFFER 
       
       if(Protocol == UK)ftoa(atof(Ptr_Start)/60,temp_buffer, 0, 7);                              // CONVERT FLOAT VALUE INTO CHARACTER 
       else              ftoa(atof(Ptr_Start)/60,temp_buffer, 0, 6); 
       *Ptr_Start = 0;                                                          // SEPARATE DDD FROM DDDMM.MMMM
       strcpy(GNSSData.LON,LOC);                                                // COPY DDD INTO GNSSDATA 
       strcat(GNSSData.LON,temp_buffer);                                        // ADD ".DDDDDD" INTO GNSSDATA
       strcat(GNSSData.LON,",E,");                                              // ADD DIRECTION INTO GNSSDATA
     
       if(Vehicle.Ignition[0] == 'I')Geo_Long = atof(GNSSData.LON);
     };
      
     /*----- SPEED -----------------------------------------------------------*/
     Ptr_Start = Ptr_End;
     Ptr_End = strchr(Ptr_Start,',');                                           // FIND NEXT FIELD END LOCATION 
     if(Ptr_End)
     {
       Current_Speed = atof(Ptr_Start);                                         // EXTRACT SPEED IN KNOTS 
       Current_Speed *= 1.852;                                                  // CONVERT TO KM/H
       memset((char*)GNSSData.SPEED,0,7);                                       // CLEAR GNSSDARA 
       sprintf(GNSSData.SPEED,"%05.1f,",Current_Speed);
 
       Avg_Speed += Current_Speed;
       SPD_CNT++;
       if(SPD_CNT > 4)
       {
         Avg_Speed = Avg_Speed/5;
         SPD_CNT = 0;
         Flag_GetStatus = SET;
       }
       if(Current_Speed < 5)Mems_Last_Speed = 0;
      };
     
     /*----- DIRECTION -------------------------------------------------------*/
     Ptr_Start = Ptr_End + 1;
     Ptr_End = strchr(Ptr_Start,',');
     if(Ptr_End)
     {
        if(Current_Speed > 3)
        {
             TempLength = Ptr_End - Ptr_Start;                                        // EXTRACT DATA LENGTH 
             memset((char*)GNSSData.DIRECTION,0,7);                                   // CLEAR GNSSDATA
             loc_float = atof(Ptr_Start);
             sprintf(GNSSData.DIRECTION,"%06.2f,",loc_float);
             GNSSData.DIRECTION[7] = 0;
             
          }
        else 
        {
          if(GNSSData.DIRECTION[0] == '\0')sprintf(GNSSData.DIRECTION,"000.00,");
        }
        Current_Angle = atof(GNSSData.DIRECTION);
              
      };
     
     /*----- DATE ------------------------------------------------------------*/
     Ptr_Start = Ptr_End + 1;
     Ptr_End = strchr(Ptr_Start,',');
     if(Ptr_End)                                                                // EXTRACT CURRENT DATE 
      {
       TempLength = Ptr_End - Ptr_Start;
       memcpy((char*)GNSSData.DATE,Ptr_Start,TempLength);               
       GNSSData.DATE[TempLength + 1] = GNSSData.DATE[TempLength-1];
       GNSSData.DATE[TempLength] = GNSSData.DATE[TempLength-2];
       GNSSData.DATE[TempLength-2] = '2';                                       // MODIFIED AS PER DDMMYYYY FORMAT                        
       GNSSData.DATE[TempLength-1] = '0';
       GNSSData.DATE[TempLength + 2] = ',';
       GNSSData.DATE[TempLength + 3] = 0;
      };
      memset(Date,0,10);
      strcpy(Date,GNSSData.DATE);
   };
   
   
   Get_Satellite();
   if(Vehicle.Ignition[0] == 'I')Check_Fence();
   
   
/******************************* CALCULATE TRIP METER *************************/
     /*----- ANGLE BASED HIT CALCULATION DISABLES AS PER EMAIL 03/07/2024 -------------------------------------*/  
     if(Current_Angle > Last_Angle)loc_float = Current_Angle - Last_Angle;                                              // MEASURE ANGLE DIFFERENCE 
     else loc_float = Last_Angle - Current_Angle;
     if(((Last_Speed > 5.0) || (Current_Speed > 5.0)) && Vehicle.Ignition[0] == 'I' && loc_float > 30.0) // CHECK CONDITION FOR ANGLE BASED HITTING
     {
       Last_Angle = Current_Angle; 
       Flag_AngleHit = SET;                                                     // SAVE HIT LAT & LONG
       
       Set_TCPData(MAIN);                                                       // SET TCP SERVER DATA for Angle 
       if(Flag_PKTErr == RESET)Get_RAMBackup(MAIN);
       ServerHit_Time = Current_Hit_Time-1;
       
       Set_TCPData(TER);                                                        // SET TCP SERVER DATA for Angle
       if(Flag_PKTErr == RESET)Get_RAMBackup(TER);
       if(Vehicle.Ignition[0] == 'I')TER_ServerHit_Time = TER_HitTime-1;        // RELOAD SERVER HIT TIME 
       else TER_ServerHit_Time = Current_Hit_Time-1;
      }  
     
              
      /*----- TRIP METER CALCULATION ------------------------------------------*/
     if(Old_Lat == 0.0){Old_Lat = Geo_Lat;Old_Long = Geo_Long;}
     else Temp_Dist = Calc_Distance(Geo_Lat,Geo_Long,Old_Lat,Old_Long);
    
      
      if((Temp_Dist > 70 || Flag_AngleHit) && (GNSSData.LAT[0] != 0) && (Vehicle.Ignition[0] == 'I')) // INCREMENT ODOMETER ONLY WHEN IGINITION ON & LAT, LONG IS VALID
        {
         Flag_AngleHit = RESET; 
         MTR = MTR + Temp_Dist;                                      // CALCULATE TOTAL DISTANCE TRAVELLED IN METER
         Old_Lat = Geo_Lat;Old_Long = Geo_Long;                                 // SAVE LAST LAT, LONG COORDINATES FROM WHICH DISTANCE WAS CALCULATED 
         
         if(MTR > 1000)
         {
          Temp_Dist = MTR / 1000; 
          KM  += Temp_Dist;                                                      // TRIP METER IN KM
          MTR -= Temp_Dist * 1000;                                              // DISTANCE TRAVELLED IN METER
         }             
       };
      Last_Speed = Current_Speed;
     
     if((Vehicle.Ignition[0] == 'I') && (Current_Speed > (float)Speed_Limit) && (Speed_Limit > 4) && (Current_Speed < 180) && (Flag_OverSpeed == RESET))
     {
       OVS_Buzz_Timer = 0;
       Flag_OverSpeed = SET; 
       OVS_Time = OVS_DeadTime;//300; 
       Flag_OVS = SET;
       
       Flag_MAIN_PKT = SET;
       Flag_TER_PKT = SET;
       TER_ServerHit_Time = TER_HitTime + 2;
       ServerHit_Time = 2; 
       
       memset(OS_Value,0,7); 
       memcpy(OS_Value,GNSSData.SPEED,7);
       memset(OS_LAT,0,15);
       memset(OS_LON,0,15);
       memcpy(OS_LAT,GNSSData.LAT,15);
       memcpy(OS_LON,GNSSData.LON,15);
     }
     
     // TOW CHECK 
    if((Vehicle.Ignition[0] == 'F') && (Current_Speed >  5.0))
    {
      Check_StateCNT = 0;
      Check_TowCNT ++;
      if(Check_TowCNT > 4)
      {
        Check_TowCNT = 0;
        Flag_TOW = SET;
        //Flag_OFFGNSS = RESET;
        //memset(OFF_LAT,0,15);
        //memset(OFF_LON,0,15);
      }
    }
    else 
    {
      Check_TowCNT = 0;
      Check_StateCNT++;
      if(Check_StateCNT > 4)
      {
        Check_StateCNT = 0;
        Flag_TOW = RESET;
      }
      
    }
 }// end of valid flag
  
 
 if(Flag_TOW == SET)
 {
    memcpy(OFF_LAT,GNSSData.LAT,strlen(GNSSData.LAT));
    memcpy(OFF_LON,GNSSData.LON,strlen(GNSSData.LON));
 }
 
}
/*******************************************************************************
* Function Name  : Get_Satellite
* Description    : Get used satellite, HDOP, ALTITUDE & PDOP
* Input          : None
* Output         : None
* Return         : None
*******************************************************************************/
static void Get_Satellite(void)
{
 char *Ptr_Start,*Ptr_End;
 float TempLength = 0;
 float loc_float;
 
 loc_float = 0.0;
 Ptr_Start = 0; Ptr_End = 0;
 
 if(Flag_GNSSFix)                                                               // EXTRACT DATA ONLY AFTER GPS/GNSS FIX 
   {
/***************************** GGA STRING *************************************/ 
    Ptr_Start = strstr((char*)Rcv_GGA,",E,");
    if(Ptr_Start)                                  
     {
     Ptr_Start +=3;
   
     /*----- NUMBER OF USED SATELLITE ----------------------------------------*/
     Ptr_Start = strchr(Ptr_Start,',') + 1;
     GNSSData.Used_Satellite =  atoi(Ptr_Start);
     if(GNSSData.Used_Satellite > 80)GNSSData.Used_Satellite = 80;
     
     
     /*----- HDOP VALUE ------------------------------------------------------*/
     Ptr_Start = strchr(Ptr_Start,',') + 1;
     Ptr_End = strchr(Ptr_Start,',');
     //TempLength = Ptr_End - Ptr_Start;
     loc_float = atof(Ptr_Start);
     if(loc_float > 10.0)loc_float = 9.9;
     ftoa(loc_float,GNSSData.HDOP,1,1); 
     
//     memset((char*)GNSSData.HDOP,0,5);
//     if(TempLength < 5)memcpy((char*)GNSSData.HDOP,Ptr_Start,TempLength);
//     else memcpy((char*)GNSSData.HDOP,Ptr_Start,4);
     
     /*---- ALTITUDE ---------------------------------------------------------*/ 
     Ptr_Start =Ptr_End+1;
     Ptr_End = strchr(Ptr_Start,',');
     if(Ptr_End)
      {
       TempLength = atoi(Ptr_Start);
       //TempLength = Ptr_End - Ptr_Start;
       memset((char*)GNSSData.Altitude,0,7);
       //if(TempLength < 5)memcpy((char*)GNSSData.Altitude,Ptr_Start,TempLength);
       //else memcpy((char*)GNSSData.Altitude,Ptr_Start,6);
         if(Protocol == UK)sprintf(GNSSData.Altitude,"%03.1f",TempLength);
      else sprintf(GNSSData.Altitude,"%d",(uint16_t)TempLength);
       
      }
     }
  
/***************************** GSA STRING *************************************/ 
  Ptr_Start = strstr((char*)Rcv_GSA,",");
  if(Ptr_Start )
  {
    Ptr_Start += 1;
    Ptr_Start = strstr(Ptr_Start,",");
    Ptr_Start += 1;
    
    TempLength = 13;
    while(TempLength){Ptr_Start = strstr(Ptr_Start,",");Ptr_Start += 1;TempLength--;}
    
     /*----- PDOP VALUE ------------------------------------------------------*/
    Ptr_End = strchr(Ptr_Start,',');
    if(Ptr_End)
     {
       //TempLength = Ptr_End - Ptr_Start;
       memset((char*)GNSSData.PDOP,0,5);    
       loc_float = atof(Ptr_Start);
       if(loc_float > 10.0)loc_float = 9.9;
       ftoa(loc_float,GNSSData.PDOP,1,1); 
       //if(TempLength < 5)memcpy((char*)GNSSData.PDOP,Ptr_Start,TempLength);     
      // else memcpy((char*)GNSSData.PDOP,Ptr_Start,4);
     }
  }
  
 };                                                                                                   
/**************************************************************************************************************/
}
/*******************************************************************************
* Function Name  : Calc_Distance
* Description    : This Function Calculate the Distance between Two Lat & Long
* Input          : None
* Output         : None
* Return         : None
*******************************************************************************/
int Calc_Distance(float LT1, float LN1, float LT2, float LN2)
{
  /* LOCAL VARIABLES */
  float lat1, lon1, lat2, lon2;                                                 
  float dist;                                                           
  int Dist_Mts;

  if(LT1 < 100.0){lat1 = LT1; lon1 = LN1;}                                      // NO CHANGE IF ALREADY IN DECIMAL DEGREE
  else{lat1 = DegMin_DecDeg(LT1);  lon1 = DegMin_DecDeg(LN1);}                                                                              // CONVERT LAT LONG INTO DECIMAL DEGREE minus'-' coz of West 'W' direction 
 
  if(LT2 < 100.0){lat2 = LT2; lon2 = LN2;}                                      // NO CHANGE IF ALREADY IN DECIMAL DEGREE
  else{lat2 = DegMin_DecDeg(LT2); lon2 = DegMin_DecDeg(LN2);}                                                                             // CONVERT LAT LONG INTO DECIMAL DEGREE                                                               /* CONVERT DEGREE MINUTE DATA TO DECIMAL DEGREE */

  
  if(lat1 == lat2 && lon1 == lon2)return (0);                                   // RETURN 0 IF SAME LOCATION

  /* CONVERT COORDINATES FROM DECIMAL DEGREES TO RADIANS */
  lat1*=0.0174532925;                                                           //  Pi/180 = 0.0174532925
  lat2*=0.0174532925;
  lon1*=0.0174532925;
  lon2*=0.0174532925;

  dist = acos(sin(lat1)*sin(lat2) + cos(lat1)* cos(lat2) * cos(lon2-lon1)) * 6371; // CALCULATE DISTANCE IN KM AS PER HAVERSHINE FORMULA
  if(dist > 100)dist = 100;
  Dist_Mts = (int)(dist * 1000);                                                // RETURN DISTANCE IN METERS

return (Dist_Mts);
}
/*******************************************************************************
* Function Name  : DegMin_DecDeg
* Description    : This Function converts Degree Minute to Decimal Degree
* Input          : GEO Coordinate in degree minute
* Output         : GEO Coordinate in decimal degree
* Return         : None
*******************************************************************************/
static float DegMin_DecDeg(float Lat_Lon)
{
 unsigned char Deg;
 float Min,DEC_DEG;
 
 Deg    = (int)Lat_Lon/100;                                                     // EXTRACT DEGREE  ONLY 
 Min    = Lat_Lon - (float)Deg*100.0;                                           // EXTRACT MINUTE  ONLY  
 Min    = Min/60.0;                                                             // CONVERT MINUTE INTO DEGREE
 DEC_DEG = (float)Deg + Min;                                                    // GET EQUIVALENT DECIMAL DEGREE 
 
 return(DEC_DEG);                                                               // RETURN DECIMAL DEGREE
}
/*******************************************************************************
* Function Name  : Check_Fence
* Description    : THIS FUNCTION USED FOR CHECK CURRENT POSITION AS PER GIVEN FENCE AREAS
* Input          : None
* Output         : None
* Return         : None
*******************************************************************************/
static void Check_Fence(void)
{
   unsigned char 
   GP_Counter = 0,
   NOP = 0,
   FA  = 0,                                                                      // FENCE AREA 
   FP  = 0,                                                                      // FENCE POINT 
   AFP = 0, // Previous FENCE POINT 
   Max_Point = 0,
   FS  = OUT;
  // Flag_Inside = RESET;
   
   for(FA = 0; FA < 10; FA++)
   { 
     NOP = 0;
     for(GP_Counter = 0; GP_Counter < 10; GP_Counter++)
     {
       if((GF[FA].LAT[GP_Counter] > 0) && (GF[FA].LON[GP_Counter] > 0))NOP++;
     }
     if(NOP > 2)
     {
       FS  = OUT;
       Max_Point = 0;
       while(GF[FA].LAT[Max_Point] > 0.0)
       {
         Max_Point++;
         if(Max_Point > 9)break;
       }
       AFP = Max_Point - 1;
       
       for (FP = 0; FP < Max_Point; FP++) 
        {
          if((((GF[FA].LON[FP] < Geo_Long) && (GF[FA].LON[AFP] >= Geo_Long)) || ((GF[FA].LON[AFP] < Geo_Long) && (GF[FA].LON[FP] >= Geo_Long))) && ((GF[FA].LAT[FP] <= Geo_Lat) || (GF[FA].LAT[AFP] <= Geo_Lat))) 
           {
              FS ^= (GF[FA].LAT[FP]+(Geo_Long-GF[FA].LON[FP])/(GF[FA].LON[AFP]-GF[FA].LON[FP])*(GF[FA].LAT[AFP]-GF[FA].LAT[FP]) < Geo_Lat); 
           }
          AFP = FP;    
        }
       
         if((GF[FA].Last_FS == OUT) && (FS == IN))                              // GENERATE PACKET FOR IN FENCE 
         {
           Flag_GEOEntry   = SET; 
           FenceArea = GF[FA].ID; 
           GF[FA].Last_FS = FS;
           Flag_MAIN_PKT = SET;
           Flag_TER_PKT = SET;
           Gen_PKT(); 
           if(Protocol == HP_PC)
           {     
             OP2_START;
             GEO_Buzz_Time = 200;
           }
           break;
         }
         else if((GF[FA].Last_FS == IN) && (FS == OUT))
         {
           Flag_GEOExit = SET;  
           FenceArea = GF[FA].ID; 
           GF[FA].Last_FS = FS;
           Flag_MAIN_PKT = SET;
           Flag_TER_PKT = SET;
           Gen_PKT();
           if(Protocol == HP_PC)
           {
             OP2_START;
             GEO_Buzz_Time = 200;
           }
           break;
         }        // GENERATE PACKET FOR OUT FENCE 
         
       GF[FA].Last_FS = FS;
     }
   } 
    
}