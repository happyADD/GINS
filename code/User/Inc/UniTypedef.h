#ifndef __UNI_TYPEDEF_H__
#define __UNI_TYPEDEF_H__


typedef struct
{
    uint16_t temperature;
    uint8_t isValid;
}ImuMsgTemperature_t;
typedef struct
{
    double accelX;
    double accelY;
    double accelZ;
    uint8_t isValid;
}ImuMsgAccel_t;
typedef struct
{
    double gyroX;
    double gyroY;
    double gyroZ;
    uint8_t isValid;
}ImuMsgGyro_t;

typedef struct
{
    uint32_t Timestamp;
    uint16_t id;
    uint8_t len;
    ImuMsgTemperature_t temperature;
    ImuMsgAccel_t accel;
    ImuMsgGyro_t gyro;
}ImuMsg_t;


#define GPS_Buffer_Length 80
#define UTCTime_Length 11
#define latitude_Length 11
#define N_S_Length 2
#define longitude_Length 12
#define E_W_Length 2 
#define altitude_Length 8

typedef struct 
{
	char GPS_Buffer[GPS_Buffer_Length];
	volatile char isGetData;		
	char isParseData;	
    char UTCTime[UTCTime_Length];		
	char latitude[latitude_Length];		
	char N_S[N_S_Length];	
	char longitude[longitude_Length];	
	char E_W[E_W_Length];
    char altitude[altitude_Length];
    float velo_e;             // 东向速度 (m/s), 由 GPRMC speed/course 计算
    float velo_n;             // 北向速度 (m/s), 由 GPRMC speed/course 计算
	volatile char isUsefull;		
} GnssFix_t;

typedef struct 
{	
    uint32_t Timestamp;
    float UTCTime;		
	float latitude;		
	char N_S;	
	float longitude;	
	char E_W;
    float altitude;          // 海拔高度 (m)
    float velo_e;             // 东向速度 (m/s)
    float velo_n;             // 北向速度 (m/s)
} GnssData_t;

#endif /* __UNI_TYPEDEF_H__ */
