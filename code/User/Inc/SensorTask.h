#ifndef __SENSOR_TASK_H__
#define __SENSOR_TASK_H__
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "stm32h7xx_hal_uart.h"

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


extern UART_HandleTypeDef huart1;

#endif
