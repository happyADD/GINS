#include "SensorTask.h"
#include <stdlib.h>
#include "cmsis_os.h"
#include <math.h>
#include "DebugLog.h"
// 串口接收配置
#define IMU_BUFFER_MAX 266
uint8_t imuUartRxBuffer[1];
uint8_t imuBuff[IMU_BUFFER_MAX];
volatile uint8_t isReceiveCplt = 0;
static volatile uint32_t g_imu_isr_timestamp = 0;  // ISR 捕获的 IMU 帧到达时间戳
ImuMsg_t newImuMsg; // 解析后的IMU数据（实体，非指针）

// GNSS
uint8_t Uart5_Receive_buf[1];
#define USART_REC_LEN 200
char USART_RX_BUF[USART_REC_LEN];
uint16_t point1;
GnssFix_t GnssDataRaw;
GnssData_t GnssData;

#if 1 // 串口重定向（禁用半主机，printf→USART2）
struct __FILE
{
    int handle;
};
extern FILE __stdout;
void _sys_exit(int x)
{
    x = x;
}
int fputc(int ch, FILE *f)
{
    while ((USART2->ISR & 0X40) == 0)
        ;
    USART2->TDR = (uint8_t)ch;
    return ch;
}
#endif

void ErrorLog(int num)
{
    SENSOR_LOG(LOG_LVL_ERROR, "Error #%d", num);
}

inline void CopyGpsFieldNumber(uint8_t *dst, size_t dstSize, const char *src, size_t srcLen)
{
    size_t copyLen = srcLen;

    if (dstSize == 0)
        return;

    if (copyLen >= dstSize)
        copyLen = dstSize - 1;

    memcpy(dst, src, copyLen);
    for (size_t i = 0; i < copyLen; i++)
        if (dst[i] >= '0' && dst[i] <= '9')
            dst[i] = dst[i] - '0';
}
inline void CopyGpsField(char *dst, size_t dstSize, const char *src, size_t srcLen)
{
    size_t copyLen = srcLen;

    if (dstSize == 0)
        return;

    if (copyLen >= dstSize)
        copyLen = dstSize - 1;

    memcpy(dst, src, copyLen);
    dst[copyLen] = '\0';
}

/* forward declare high-resolution helper used below */
static double Convert_to_degrees(char *data);

inline void toGnssData(GnssData_t *gnssData, GnssFix_t *gnssDataRaw)
{
    gnssData->Timestamp = osKernelGetTickCount();
    gnssData->UTCTime = atof(gnssDataRaw->UTCTime);
    gnssData->latitude = Convert_to_degrees(gnssDataRaw->latitude);
    gnssData->N_S = gnssDataRaw->N_S[0];
    gnssData->longitude = Convert_to_degrees(gnssDataRaw->longitude);
    gnssData->E_W = gnssDataRaw->E_W[0];
    gnssData->altitude = atof(gnssDataRaw->altitude);
    gnssData->velo_e = gnssDataRaw->velo_e;
    gnssData->velo_n = gnssDataRaw->velo_n;
}

void ParseGpsBuffer(void)
{
    __DMB();
    char *subString;
    char *subStringNext;
    char i = 0;

    /* 更鲁棒的语句识别 — 兼容 $GPRMC, $GNRMC 等多星座前缀 */
    bool is_rmc = (strstr(GnssDataRaw.GPS_Buffer, "RMC") != NULL);
    float speed_knots = 0.0f;
    float course_deg   = 0.0f;

    GnssDataRaw.isGetData = false;
    GnssDataRaw.isParseData = false;
    int max_i = is_rmc ? 10 : 9;
    for (i = 0; i <= max_i; i++)
    {
        if (i == 0)
        {
            if ((subString = strstr(GnssDataRaw.GPS_Buffer, ",")) == NULL)
                ErrorLog(1);  /* GPS buffer首逗号缺失 */
        }
        else
        {
            subString++;
            if ((subStringNext = strstr(subString, ",")) != NULL)
            {
                size_t fieldLen = (size_t)(subStringNext - subString);

                switch (i)
                {
                case 1:
                    CopyGpsField(GnssDataRaw.UTCTime, UTCTime_Length, subString, fieldLen);
                    break;
                case 2:
                    if (is_rmc)
                        GnssDataRaw.isUsefull = (subString[0] == 'A');  // RMC status  A=有效 V=无效
                    else                                                        // GGA latitude
                        CopyGpsField(GnssDataRaw.latitude, latitude_Length, subString, fieldLen);
                    break;
                case 3:
                    if (is_rmc)                                                          // RMC latitude
                        CopyGpsField(GnssDataRaw.latitude, latitude_Length, subString, fieldLen);
                    else                                                                 // GGA N_S
                        CopyGpsField(GnssDataRaw.N_S, N_S_Length, subString, fieldLen);
                    break;
                case 4:
                    if (is_rmc)                                                          // RMC N_S
                        CopyGpsField(GnssDataRaw.N_S, N_S_Length, subString, fieldLen);
                    else                                                                 // GGA longitude
                        CopyGpsField(GnssDataRaw.longitude, longitude_Length, subString, fieldLen);
                    break;
                case 5:
                    if (is_rmc)                                                          // RMC longitude
                        CopyGpsField(GnssDataRaw.longitude, longitude_Length, subString, fieldLen);
                    else                                                                 // GGA E_W
                        CopyGpsField(GnssDataRaw.E_W, E_W_Length, subString, fieldLen);
                    break;
                case 6:
                    if (is_rmc)                                                          // RMC E_W
                        CopyGpsField(GnssDataRaw.E_W, E_W_Length, subString, fieldLen);
                    else                                                                 // GGA 定位质量
                        GnssDataRaw.isUsefull = (subString[0] != '0');
                    break;
                case 7:
                    if (is_rmc && fieldLen > 0) {
                        char tmp[16]; size_t cl = (fieldLen < 15) ? fieldLen : 15;
                        memcpy(tmp, subString, cl); tmp[cl] = '\0';
                        speed_knots = (float)atof(tmp);
                    }
                    break;
                case 8:
                    if (is_rmc && fieldLen > 0) {
                        char tmp[16]; size_t cl = (fieldLen < 15) ? fieldLen : 15;
                        memcpy(tmp, subString, cl); tmp[cl] = '\0';
                        course_deg = (float)atof(tmp);
                    }
                    break;
                case 9:
                    if (!is_rmc)
                        CopyGpsField(GnssDataRaw.altitude, altitude_Length, subString, fieldLen);
                    break;

                default:
                    break;
                }
                subString = subStringNext;
                GnssDataRaw.isParseData = true;
            }
            else
            {
                ErrorLog(2);  /* GPS字段缺失 */
            }
        }
    }

    /* 统一出口：所有字段解析完成 + RMC 速度解算完毕后，仅向外界推送一次 */
    if (GnssDataRaw.isParseData) {
        if (is_rmc && GnssDataRaw.isUsefull) {
            const float kts_to_mps = 0.5144444f;
            float speed_mps = speed_knots * kts_to_mps;
            float course_rad = course_deg * 0.0174532925f;
            GnssDataRaw.velo_e = speed_mps * sinf(course_rad);
            GnssDataRaw.velo_n = speed_mps * cosf(course_rad);
        }
        toGnssData(&GnssData, &GnssDataRaw);
        SENSOR_LOG(LOG_LVL_INFO, "GNSS %s: lat=%.6f lon=%.6f ve=%.2f vn=%.2f",
                   is_rmc ? "RMC" : "GGA",
                   GnssData.latitude, GnssData.longitude,
                   GnssData.velo_e, GnssData.velo_n);
    }
}
void ParseImuBuffer(void)
{
    __DMB();  // 确保读取 imuBuff 前强制从主存拉取最新数据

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
    newImuMsg.Timestamp = g_imu_isr_timestamp;
    isReceiveCplt = 0;
}
void SensorTask(void *argument)
{
    HAL_UART_Receive_IT(&huart1, imuUartRxBuffer, 1);
    HAL_UART_Receive_IT(&huart5, Uart5_Receive_buf, sizeof(Uart5_Receive_buf));
    while (1)
    {
        if (isReceiveCplt)
        {
            ParseImuBuffer();
            xQueueSend(imuDataQueueHandle, &newImuMsg, 0);
            memset(&newImuMsg, 0, sizeof(newImuMsg));
        }
        if (GnssDataRaw.isGetData)
        {
            ParseGpsBuffer();
            xQueueSend(GNSSDataQueueHandle, &GnssData, 0);
            memset(&GnssData, 0, sizeof(GnssData));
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
        static uint8_t frameLen = 0;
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
                            __DMB();  // 确保 imuBuff 写入对主存可见
                            isReceiveCplt = 1;
                            g_imu_isr_timestamp = xTaskGetTickCountFromISR();  // ISR 内精确时间戳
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
        {
            point1 = 0;
            memset(USART_RX_BUF, 0, USART_REC_LEN);
        }

        if (point1 < (USART_REC_LEN - 1))
        {
            USART_RX_BUF[point1++] = Res;
        }
        else
        {
            point1 = 0;
            memset(USART_RX_BUF, 0, USART_REC_LEN);
        }

        if (point1 >= 6 && USART_RX_BUF[0] == '$' &&
            ((USART_RX_BUF[3] == 'G' && USART_RX_BUF[4] == 'G' && USART_RX_BUF[5] == 'A') ||
             (USART_RX_BUF[3] == 'R' && USART_RX_BUF[4] == 'M' && USART_RX_BUF[5] == 'C')))
        {
            if (Res == '\n')
            {
                uint16_t copyLen = point1;

                if (copyLen > GPS_Buffer_Length)
                    copyLen = GPS_Buffer_Length - 1;

                memset(GnssDataRaw.GPS_Buffer, 0, GPS_Buffer_Length);
                memcpy(GnssDataRaw.GPS_Buffer, USART_RX_BUF, copyLen);
                GnssDataRaw.GPS_Buffer[copyLen] = '\0';
                __DMB();
                GnssDataRaw.isGetData = true;
                point1 = 0;
                memset(USART_RX_BUF, 0, USART_REC_LEN);
            }
        }
        HAL_UART_Receive_IT(&huart5, Uart5_Receive_buf, sizeof(Uart5_Receive_buf));
    }
}

static double Convert_to_degrees(char *data)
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
    GnssDataRaw.isGetData = false;
    GnssDataRaw.isParseData = false;
    GnssDataRaw.isUsefull = false;
    memset(GnssDataRaw.GPS_Buffer, 0, GPS_Buffer_Length);
    memset(GnssDataRaw.UTCTime, 0, UTCTime_Length);
    memset(GnssDataRaw.latitude, 0, latitude_Length);
    memset(GnssDataRaw.N_S, 0, N_S_Length);
    memset(GnssDataRaw.longitude, 0, longitude_Length);
    memset(GnssDataRaw.E_W, 0, E_W_Length);
    memset(GnssDataRaw.altitude, 0, altitude_Length);
}