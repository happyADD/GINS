#include <iostream>
#include <Eigen/Dense> 
#include <iomanip>
#include <strapdown_inertial_navigation_system.h>
#include <gnss_ins_loosely_coulped_combination.h>
#include <stdlib.h>
#include <iostream>
#include <fstream>
#include <string>
#include <vector>


using namespace Eigen;
using namespace std;

int main()
{
    int numCount = 0;
    // 声明模块
    Inertial_Measurement_Unit *IMU = new Inertial_Measurement_Unit();
    Global_Navigation_Satellit_System *GNSS = new Global_Navigation_Satellit_System();
    Strapdown_Inertial_Navigation_System *SINS = new Strapdown_Inertial_Navigation_System(IMU);

    // 参数设定
    Vector3d attitude_uncertainty(30, 30, 80);        // 姿态不确定性(deg)
    Vector3d velocity_uncertainty(20, 20, 20);        // 速度不确定性(m/s)
    Vector3d position_uncertainty(200, 200, 200);     // 位置不确定性(m)
    Vector3d gyros_uncertainty(200, 200, 200);        // 陀螺零偏不确定性(deg/s)
    Vector3d gyros_markov_uncertainty(200, 200, 200); // 陀螺一阶马尔可夫不确定性(deg/s)
    Vector3d accel_markov_uncertainty(400, 400, 400); // 加速度计一阶马尔可夫不确定性(m/s^2)
    Vector3d gyros_noise_std(20, 20, 20);             // 陀螺零偏噪声密度(deg/s^{3/2})
    Vector3d gyros_markov_noise_std(20, 20, 20);      // 陀螺一阶马尔可夫标噪声准差(deg/s)
    Vector3d accel_markov_noise_std(20, 20, 20);      // 加速度计一阶马尔可夫噪声标准差(m/s^2)
    Vector3d Ta(10, 10, 10);                          // 加速度 一阶马尔可夫相关时间（与IMU仿真同）
    Vector3d Tg(10, 10, 10);                          // 陀螺   一阶马尔可夫相关时间（与IMU仿真同）
    Vector3d posN_meas_noise_std(5, 5, 5);            // GPS位置观测不确定性(m)

    GNSS_INS_Loosely_Coulped_Combination GILCC(SINS, GNSS, 1000,
                                            attitude_uncertainty, velocity_uncertainty, position_uncertainty,
                                            gyros_uncertainty, gyros_markov_uncertainty, accel_markov_uncertainty,
                                            gyros_noise_std, gyros_markov_noise_std, accel_markov_noise_std,
                                            Ta, Tg,
                                            posN_meas_noise_std);



    // 读取数据
    std::string filename = "/home/wcx/Project/OriData.txt";
    std::ifstream file(filename);
    std::ofstream outFile("pose.txt");

     if (!file.is_open()) 
        std::cerr << "无法打开文件: " << filename << std::endl;

    std::vector<std::string> lines;
    std::string inputString;
    double Data[30];
    std::string a ;
    bool is_full = false;
    while (std::getline(file, inputString)) 
    {
        a = "";
        int j = 0, i = 0;
        for (i = 0; i <= inputString.length(); i++)
        {
            if (inputString[i] == ',' || i == inputString.length())   //Divide between numbers
            {
                Data[j] = std::stod(a);
                a = "";
                j++;
            }
            else if(isdigit(inputString[i]) || inputString[i] == '.' || inputString[i] == '-')   //Judge whether it is a number
                a += inputString[i];
            else    //Prevent error characters
                continue;
        }

        if (Data[20] == 0 && Data[19] == 0 && Data[18] == 0) 
            is_full = false;
        else
        {
            is_full = true;

            static double time = Data[0] / 1000000.0; // 第1个数据为时间，转为double型并发送信号
            static double time_pre = time;

            time = Data[0] / 1000000.0;
            IMU->tor = time - time_pre;
            std::cout << "IMU->tor: " << IMU->tor << std::endl;
            time_pre = time;

            for (int i = 2; i < 5; i++) // 第3-5列数据为角速度
                IMU->Wibb(i - 2) = Data[i];
            
            for (int i = 5; i < 8; i++)                 // 第6-8列数据为加速度
                IMU->Fibb(i - 5) = Data[i] * 9.7803698; // 按列读取加速度，转换为double型并添加到acc中

            double tem = Data[8]; // 第9个数据为温度，转为double型并发送信号

            double bar = Data[9]; // 第10个数据为气压，转为double型并发送信号

            for (int i = 10; i < 13; i++)    // 第11-13列数据为磁场强度
                IMU->Magb(i - 10) = Data[i]; // 按列读取磁场强度，转换为double型并添加到mag中

            for (int i = 18; i < 20; i++)                     // 第19-21列数据为gps位置
                GNSS->PosNDeg(i - 18) = Data[i] / 10000000.0; // 按列读取gps位置，转换为double型并添加到gps中
            GNSS->PosNDeg(2) = Data[20] / 100.0;              // 按列读取gps位置，转换为double型并添加到gps中
        }
        std::fill(std::begin(Data), std::end(Data), 0.0);

        if (is_full)
        {   GILCC.update();
            printf("************ %d ************\n", numCount);
            printf("AttN: %f\t%f\t%f", SINS->AttN(0), SINS->AttN(1), SINS->AttN(2));
            printf("\tVelN: %f\t%f\t%f", SINS->VelN(0), SINS->VelN(1), SINS->VelN(2));
            printf("\tPosN: %f\t%f\t%f\n", SINS->PosN(0), SINS->PosN(1), SINS->PosN(2));
            
            outFile << std::fixed << std::setprecision(10);
            outFile << SINS->PosN(0) << "," << SINS->PosN(1) << ","<< "\n";
            numCount++;
        }

    }

    outFile.close();
    // 关闭文件
    file.close();
    return 0;
}