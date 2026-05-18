#include "SensorTask.h"
// 串口接收配置
#define IMU_BUFFER_MAX 266
uint8_t imuUartRxBuffer[1];
uint8_t imuBuff[IMU_BUFFER_MAX];
uint8_t isReceiveCplt = 0;
ImuMsg_t newImuMsg; // 解析后的IMU数据（实体，非指针）

// GNSS
uint8_t Uart5_Receive_buf[1];
#define USART_REC_LEN 200
char USART_RX_BUF[USART_REC_LEN];
uint16_t point1;
_SaveData Save_Data;

#if 1 // 串口重定向
struct __FILE
{
    int handle;
};
FILE __stdout;
void _sys_exit(int x)
{
    x = x;
}
int fputc(int ch, FILE *f)
{
    while ((USART2->ISR & 0X40) == 0)
        ; // Ê¹ÓÃ´®¿Ú1
    USART2->TDR = (uint8_t)ch;
    return ch;
}
#endif

void ErrorLog(int num)
{

    while (1)
    {
        printf("ERROR%d\r\n", num);
    }
}
void ParseGpsBuffer(void)
{
    char *subString;
    char *subStringNext;
    char i = 0;

    Save_Data.isGetData = false;
    for (i = 0; i <= 6; i++)
    {
        if (i == 0)
        {
            if ((subString = strstr(Save_Data.GPS_Buffer, ",")) == NULL)
                ErrorLog(1);
        }
        else
        {
            subString++;
            if ((subStringNext = strstr(subString, ",")) != NULL)
            {
                char usefullBuffer[2];
                switch (i)
                {
                case 1:
                    memcpy(Save_Data.UTCTime, subString, subStringNext - subString);
                    break;
                case 2:
                    memcpy(usefullBuffer, subString, subStringNext - subString);
                    break;
                case 3:
                    memcpy(Save_Data.latitude, subString, subStringNext - subString);
                    break;
                case 4:
                    memcpy(Save_Data.N_S, subString, subStringNext - subString);
                    break;
                case 5:
                    memcpy(Save_Data.longitude, subString, subStringNext - subString);
                    break;
                case 6:
                    memcpy(Save_Data.E_W, subString, subStringNext - subString);
                    break;

                default:
                    break;
                }
                subString = subStringNext;
                Save_Data.isParseData = true;
                if (usefullBuffer[0] == 'A')
                    Save_Data.isUsefull = true;
                else if (usefullBuffer[0] == 'V')
                    Save_Data.isUsefull = false;
            }
            else
            {
                ErrorLog(2);
            }
        }
    }
}
void SensorTask(void *argument)
{
    HAL_UART_Receive_IT(&huart1, imuUartRxBuffer, 1);
		HAL_UART_Receive_IT(&huart5, Uart5_Receive_buf, sizeof(Uart5_Receive_buf));
    while (1)
    {
        if (isReceiveCplt)
        {
            uint8_t *head = imuBuff + 5, *tail = imuBuff + 5 + imuBuff[4];
            while (head < tail)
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
        if (Save_Data.isGetData)
            ParseGpsBuffer();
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
    if (huart->Instance == UART5)
    {
        uint8_t Res;
        Res = Uart5_Receive_buf[0];
        // printf("%c",Res);
        if (Res == '$')
            point1 = 0;

        USART_RX_BUF[point1++] = Res;
        if (USART_RX_BUF[0] == '$' && USART_RX_BUF[3] == 'G' && USART_RX_BUF[4] == 'G' && USART_RX_BUF[5] == 'A')
        {
            if (Res == '\n')
            {
                memset(Save_Data.GPS_Buffer, 0, GPS_Buffer_Length);
                memcpy(Save_Data.GPS_Buffer, USART_RX_BUF, point1);
                Save_Data.isGetData = true;
                point1 = 0;
                memset(USART_RX_BUF, 0, USART_REC_LEN);
            }
            if (point1 >= USART_REC_LEN)
                point1 = USART_REC_LEN;
        }
        HAL_UART_Receive_IT(&huart5, Uart5_Receive_buf, sizeof(Uart5_Receive_buf));
    }
}




double Convert_to_degrees(char *data)
{
    double temp_data = atof(data);
    int degree = (int)(temp_data / 100);
    double f_degree = (temp_data / 100.0 - degree) * 100 / 60.0;
    double result = degree + f_degree;
    return result;
}

void CLR_Buf(void)
{
    memset(USART_RX_BUF, 0, USART_REC_LEN);
    point1 = 0;
}

void clrStruct()
{
    Save_Data.isGetData = false;
    Save_Data.isParseData = false;
    Save_Data.isUsefull = false;
    memset(Save_Data.GPS_Buffer, 0, GPS_Buffer_Length);
    memset(Save_Data.UTCTime, 0, UTCTime_Length);
    memset(Save_Data.latitude, 0, latitude_Length);
    memset(Save_Data.N_S, 0, N_S_Length);
    memset(Save_Data.longitude, 0, longitude_Length);
    memset(Save_Data.E_W, 0, E_W_Length);
}