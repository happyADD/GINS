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
#include "queue.h"

#include "UniTypedef.h"

extern QueueHandle_t imuDataQueueHandle;
extern QueueHandle_t GNSSDataQueueHandle;

extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart5;


#endif
