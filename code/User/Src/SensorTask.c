#include "SensorTask.h"
// 串口接收配置
#define IMU_BUFFER_MAX 266
uint8_t imuUartRxBuffer[1];
uint8_t imuBuff[IMU_BUFFER_MAX];
uint8_t isReceiveCplt = 0;
ImuMsg_t newImuMsg; // 解析后的IMU数据（实体，非指针）

void SensorTask(void *argument)
{
    HAL_UART_Receive_IT(&huart1, imuUartRxBuffer, 1);
    while (1)
    {
        if (isReceiveCplt)
        {
            uint8_t *head = imuBuff + 5, *tail = imuBuff + 5 + imuBuff[4];
            while(head < tail)
            switch (*head)
            {
            case 0x01: // 温度
                newImuMsg.temperature.temperature = (double)((uint16_t)(*(head + 2)) * 0.01);
                head += 4;
                break;
            case 0x10:
                head += 2;
                newImuMsg.accel.accelX = (double)((int32_t)((head[3] << 24) + (head[2] << 16) + (head[1] << 8) + (head[0])) * 0.000001);
                head += 4;
                newImuMsg.accel.accelY = (double)((int32_t)((head[3] << 24) + (head[2] << 16) + (head[1] << 8) + (head[0])) * 0.000001);
                head += 4;
                newImuMsg.accel.accelZ = (double)((int32_t)((head[3] << 24) + (head[2] << 16) + (head[1] << 8) + (head[0])) * 0.000001);
                head += 4;
                break;
            case 0x20:
                head += 2;
                newImuMsg.gyro.gyroX = (double)((int32_t)((head[3] << 24) + (head[2] << 16) + (head[1] << 8) + (head[0])) * 0.000001);
                head += 4;
                newImuMsg.gyro.gyroY = (double)((int32_t)((head[3] << 24) + (head[2] << 16) + (head[1] << 8) + (head[0])) * 0.000001);
                head += 4;
                newImuMsg.gyro.gyroZ = (double)((int32_t)((head[3] << 24) + (head[2] << 16) + (head[1] << 8) + (head[0])) * 0.000001);
                head += 4;
                break;
            }
            isReceiveCplt = 0;
        }
        vTaskDelay(1);
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        static uint8_t CK1 = 0, CK2 = 0;
        static uint16_t receiveCnt = 0;
        static uint8_t isFindHead = 0;
        static uint8_t frameLen = 0; // ✅ 记录整帧长度
        static uint8_t temp = 0;

        if (!isReceiveCplt)
        {
            if (isFindHead)
            {
                if (receiveCnt >= IMU_BUFFER_MAX)
                {
                    receiveCnt = 0;
                    isFindHead = 0;
                    CK1 = 0;
                    CK2 = 0;
                    temp = 0;
                }
                else
                {
                    imuBuff[receiveCnt++] = imuUartRxBuffer[0];
                    if (receiveCnt == 5)
                    {
                        frameLen = 7 + imuBuff[4];
                    }
                    if (frameLen > 0 && receiveCnt >= 3 && receiveCnt <= (frameLen - 2))
                    {
                        CK1 = CK1 + imuUartRxBuffer[0];
                        CK2 = CK2 + CK1;
                    }

                    if (!isReceiveCplt)
                    {
                        if (frameLen > 0 && receiveCnt == frameLen)
                        {
                            isReceiveCplt = 1;
                            receiveCnt = 0;
                            frameLen = 0;
                            temp = 0;
                            isFindHead = 0;
                            CK1 = 0;
                            CK2 = 0;
                        }
                        else if (frameLen > 0 && receiveCnt > frameLen)
                        {
                            receiveCnt = 0;
                            frameLen = 0;
                            isFindHead = 0;
                            CK1 = 0;
                            CK2 = 0;
                            temp = 0;
                        }
                        temp = imuUartRxBuffer[0];
                    }
                }
            }
            else
            {
                if ((temp << 8) + imuUartRxBuffer[0] == 0x5953)
                {
                    isFindHead = 1;
                    imuBuff[0] = 0x59;
                    imuBuff[1] = 0x53;
                    receiveCnt = 2;
                    frameLen = 0;
                    temp = 0;
                    CK1 = 0;
                    CK2 = 0;
                }
                temp = imuUartRxBuffer[0];
            }
        }
        HAL_UART_Receive_IT(&huart1, imuUartRxBuffer, 1);
    }
}