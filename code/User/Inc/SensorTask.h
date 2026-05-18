#ifndef __SENSOR_TASK_H__
#define __SENSOR_TASK_H__
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "stm32h7xx_hal_uart.h"
#include <string.h>
#include <stdbool.h>
#include <stdlib.h>
#include <stdio.h> 


#define GPS_Buffer_Length 80
#define UTCTime_Length 11
#define latitude_Length 11
#define N_S_Length 2
#define longitude_Length 12
#define E_W_Length 2 

typedef struct ImuMsgTemperature
{
    uint16_t temperature;
    uint8_t isValid;
}ImuMsgTemperature_t;
typedef struct ImuMsgAccel
{
    double accelX;
    double accelY;
    double accelZ;
    uint8_t isValid;
}ImuMsgAccel_t;
typedef struct ImuMsgGyro
{
    double gyroX;
    double gyroY;
    double gyroZ;
    uint8_t isValid;
}ImuMsgGyro_t;

typedef struct ImuMsg
{
    uint16_t id;
    uint8_t len;
    ImuMsgTemperature_t temperature;
    ImuMsgAccel_t accel;
    ImuMsgGyro_t gyro;
}ImuMsg_t;

typedef struct SaveData 
{
	char GPS_Buffer[GPS_Buffer_Length];
	volatile char isGetData;		//ÊÇ·ñ»ñÈ¡µ½GPSÊý¾Ý
	volatile char isParseData;	//ÊÇ·ñ½âÎöÍê³É
	char UTCTime[UTCTime_Length];		//UTCÊ±¼ä
	char latitude[latitude_Length];		//Î³¶È
	char N_S[N_S_Length];		//N/S
	char longitude[longitude_Length];		//¾­¶È
	char E_W[E_W_Length];		//E/W
	volatile char isUsefull;		//¶¨Î»ÐÅÏ¢ÊÇ·ñÓÐÐ§
} _SaveData;

extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart5;


#endif
