#include "gnss_ins_loosely_coulped_combination.h"

// ********************* 构造函数 *********************//
GNSS_INS_Loosely_Coulped_Combination::
GNSS_INS_Loosely_Coulped_Combination(Strapdown_Inertial_Navigation_System *INS, Global_Navigation_Satellit_System *GNSS, int staticDataNum,
                                     Vector3d attitude_uncertainty, Vector3d velocity_uncertainty,      Vector3d position_uncertainty,
                                     Vector3d gyros_uncertainty,    Vector3d gyros_markov_uncertainty,  Vector3d accel_markov_uncertainty,
                                     Vector3d gyros_noise_std,      Vector3d gyros_markov_noise_std,    Vector3d accel_markov_noise_std,
                                     Vector3d Ta, Vector3d Tg,
                                     Vector3d posN_meas_noise_std)
{
    this->INS = INS;
    this->GNSS = GNSS;
    this->staticDataNum = staticDataNum;

    this->attitude_uncertainty = attitude_uncertainty;
    this->velocity_uncertainty = velocity_uncertainty;
    this->position_uncertainty = position_uncertainty;

    this->gyros_uncertainty = gyros_uncertainty;
    this->gyros_markov_uncertainty = gyros_markov_uncertainty;
    this->accel_markov_uncertainty = accel_markov_uncertainty;

    this->gyros_noise_std = gyros_noise_std;
    this->gyros_markov_noise_std = gyros_markov_noise_std;
    this->accel_markov_noise_std = accel_markov_noise_std;

    this->Ta = Ta;
    this->Tg = Tg;

    this->posN_meas_noise_std = posN_meas_noise_std;

    kalmanFilterInitializaion();
}

// ********************* 更新函数 *********************//
void GNSS_INS_Loosely_Coulped_Combination::update()
{
    static int dataCount = 0;
    // 惯导递推
    if(!INS->isInitializedINS())     //判断是否初始化
    {
        INS->INS_Inialization(Vector3d::Zero(), GNSS->PosNDeg, 1000);   
    }
    else
    {
        INS->INS_Update();

        //卡尔曼滤波时间更新和状态更新
        Xestimated = VectorXd::Zero(18);
        system_model_cal();
        KF_time_update();
        dataCount++;
        if(dataCount>=10)
        {
            dataCount = 0;
            measur_model_cal();
            KF_meas_update();

            INS->IMU->accelMarkov = Xestimated.segment(15,3)*rad2deg;
            INS->IMU->gyrosMarkov = Xestimated.segment(12,3)*rad2deg;
            INS->IMU->gyrosBias   = Xestimated.segment(9,3)*rad2deg;

            // IMU修正
            Vector3d PosError(Xestimated(7)*rad2deg, Xestimated(6)*rad2deg, Xestimated(8));
            Vector3d VelError = Xestimated.segment(3,3);
            Vector3d AttError = Xestimated.segment(0,3);
            INS->INS_Correction(PosError, VelError, AttError);
        }
    }
}


void GNSS_INS_Loosely_Coulped_Combination::kalmanFilterInitializaion()
{
    // 初始状态协方差计算
    double Re  = 6378137.0;        //地球半径（米）
    double f   = 1/298.257;        //地球的椭圆率

    double latitude    = INS->PosN(1)* deg2rad;
    double height      = INS->PosN(2);
    double Rm          = Re*( 1 - 2*f + 3*f*sin(latitude)*sin(latitude) );
    double Rn          = Re*( 1 + f*sin(latitude)*sin(latitude) );

    Array3d position_m2rad; position_m2rad << Rm+height,(Rn+height)/cos(latitude),1;

    VectorXd Xerr_initial = VectorXd::Zero(18);
//    Xerr_initial << attitude_uncertainty*deg2rad,  velocity_uncertainty,            (position_uncertainty.array()/position_m2rad).matrix(),
//                    gyros_uncertainty*deg2rad,     gyros_markov_uncertainty*deg2rad, accel_markov_uncertainty;
    double pi = 3.14159265358979;
    Xerr_initial<<1000.0*pi/(3600.0*180.0), 1000.0*pi/(3600.0*180.0),     5*pi/180.0,
                  0.6,                      0.6,                          0.6,
                  20.0/(Rm+height),         20.0/(Rn+height)/cos(height), 50.0,
                  10*pi/(3600.0*180.0),     10*pi/(3600.0*180.0),         10*pi/(3600.0*180.0),
                  10*pi/(3600.0*180.0),     10*pi/(3600.0*180.0),         10*pi/(3600.0*180.0),
                  0.0001,                   0.0001,                       0.0001;
    Pestimated = Xerr_initial.array().pow(2).matrix().asDiagonal()*100;

    // 观测噪声标准差（m->rad）
    this->posN_meas_noise_std = (posN_meas_noise_std.array()/position_m2rad).matrix();

}


VectorXd GNSS_INS_Loosely_Coulped_Combination::getPestimated()        //不知道有没有被调用
{
    VectorXd PestimatedDiag = Pestimated.diagonal();
    return  PestimatedDiag;
}

// ********************* 私有函数 *********************//
// 计算系统状态传递矩阵、系统噪声协方差矩阵
void GNSS_INS_Loosely_Coulped_Combination::system_model_cal()
{
    MatrixXd I18  =  MatrixXd::Identity(18,18);
    //地球模型参数
    double Re=6378137.0;        // 地球半径（米）
    double f=1.0/298.257;       // 地球椭圆率
    double Wie=7.292115147e-5;  // 地球自转角速度

    //飞行器位置
    double latitude  = INS->PosN(1)*deg2rad;
    double height    = INS->PosN(2);

    //地球曲率半径求解
    double Rm = Re *( 1 - 2*f + 3*f*sin(latitude)*sin(latitude) );
    double Rn = Re *( 1 + f*sin(latitude)*sin(latitude) );

    //坐标系N-->B
    double roll  = INS->AttN(0)*deg2rad;
    double pitch = INS->AttN(1)*deg2rad;
    double head  = INS->AttN(2)*deg2rad;

    Matrix3d Cbn;
    Cbn << cos(roll)*cos(head)+sin(roll)*sin(pitch)*sin(head), -cos(roll)*sin(head)+sin(roll)*sin(pitch)*cos(head), -sin(roll)*cos(pitch),
           cos(pitch)*sin(head),                               cos(pitch)*cos(head),                                sin(pitch),
           sin(roll)*cos(head)-cos(roll)*sin(pitch)*sin(head), -sin(roll)*sin(head)-cos(roll)*sin(pitch)*cos(head), cos(roll)*cos(pitch);

    Vector3d accel_n; accel_n = Cbn.transpose()*INS->IMU->Fibb;

    //姿态、速度转换
    double velocityE = INS->VelN(0);
    double velocityN = INS->VelN(1);
    double velocityU = INS->VelN(2);

    // ***********************************求解状态转移矩阵*************************************//
    // Step 1: 位置速度姿态误差 - 位置速度姿态误差 微分方程
    MatrixXd FN = MatrixXd::Zero(9,9);
    FN(0,1) =    Wie*sin(latitude)  + velocityE/(Rn+height)*tan(latitude);
    FN(0,2) = - (Wie*cos(latitude)  + velocityE/(Rn+height));
    FN(0,4) = -  1/(Rm+height);
    FN(1,0) = - (Wie*sin(latitude)  + velocityE/(Rn+height)*tan(latitude));
    FN(1,2) = -  velocityN/(Rm+height);
    FN(1,3) =    1/(Rn+height);
    FN(1,6) = -  Wie*sin(latitude);
    FN(2,0) =    Wie*cos(latitude)  + velocityE/(Rn+height);
    FN(2,1) =    velocityN/(Rm+height);
    FN(2,3) =    1/(Rn+height)*tan(latitude);
    FN(2,6)=     Wie*cos(latitude)  + velocityE/(Rn+height)*(1.0/cos(latitude))* (1.0/cos(latitude));
    FN(3,1) = -  accel_n(2);
    FN(3,2) =    accel_n(1);
    FN(3,3) =    velocityN/(Rm+height)*tan(latitude) - velocityU/(Rm+height);
    FN(3,4) =    2*Wie*sin(latitude) + velocityE/(Rn+height)*tan(latitude);
    FN(3,5) = - (2*Wie*cos(latitude) + velocityE/(Rn+height));
    FN(3,6) =    2*Wie*cos(latitude)*velocityN + velocityE*velocityN/(Rn+height)*(1.0/cos(latitude))* (1.0/cos(latitude)) + 2*Wie*sin(latitude)*velocityU;
    FN(4,0) =    accel_n(2);
    FN(4,2) = -  accel_n(0);
    FN(4,3) = -  2*(Wie*sin(latitude)+ velocityE/(Rn+height)*tan(latitude));
    FN(4,4) = -  velocityU/(Rm+height);
    FN(4,5) = -  velocityN/(Rm+height);
    FN(4,6) = - (2*Wie*cos(latitude) + velocityE/(Rn+height)*(1.0/cos(latitude))* (1.0/cos(latitude)) )*velocityE;
    FN(5,0) = -  accel_n(1);
    FN(5,1) =    accel_n(0);
    FN(5,3) =    2*(Wie*cos(latitude)+ velocityE/(Rn+height));
    FN(5,4) =    2*velocityN/(Rm+height);
    FN(5,6) = -  2*velocityE*Wie*sin(latitude);
    FN(6,4) =    1/(Rm+height);
    FN(7,3) =    (1.0/cos(latitude))/(Rn+height);
    FN(7,6) =    velocityE/(Rn+height)*(1/cos(latitude))*tan(latitude);
    FN(8,5) =    1;

    // Step 2: 位置速度姿态误差 - 加速度计和陀螺噪声 微分方程
    MatrixXd FS = MatrixXd::Zero(9,9);
    FS << Cbn.transpose(),  Cbn.transpose(),  Matrix3d::Zero(),
          Matrix3d::Zero(), Matrix3d::Zero(), Cbn.transpose(),
          Matrix3d::Zero(), Matrix3d::Zero(), Matrix3d::Zero();

    // Step 3: 加速度计和陀螺噪声 - 加速度计和陀螺噪声 微分方程
    VectorXd FM_Vector = VectorXd::Zero(9); 
    FM_Vector <<  Vector3d::Zero(), (-1.0/Tg.array()).matrix(), (-1.0/Ta.array()).matrix();
    MatrixXd FM = FM_Vector.asDiagonal();

    // Step 4: 计算状态转移 微分方程
    MatrixXd FI  = MatrixXd::Zero(18,18);
    FI <<   FN,FS,
            MatrixXd::Zero(9,9),FM;

    MatrixXd F1  = MatrixXd::Zero(18,18); // FI^2
    F1 << FN*FN, (FN*FS+FS*FM),
        MatrixXd::Zero(9,9), FM*FM;
    F = I18+ FI*INS->IMU->tor + F1/2.0*INS->IMU->tor*INS->IMU->tor;

    // ***********************************求解系统噪声协方差矩阵*************************************//
    // Step 1: 连续系统噪声分布微分方程
    MatrixXd GI = MatrixXd::Zero(18,9);
    GI.block(0,0,3,3) = Cbn.transpose();
    GI.block(12,3,6,6) = MatrixXd::Identity(6,6);

    // Step 2: 连续系统噪声分布微分方程离散化 ----> 系统噪声分布矩阵

    /***************************************************************** */
    MatrixXd  GL = (I18+FI/2.0*INS->IMU->tor+F1/6.0*INS->IMU->tor*INS->IMU->tor)*GI*INS->IMU->tor;
    /***************************************************************** */

    // Step 3: 系统噪声向量
    VectorXd W = VectorXd::Zero(9);
//    W << gyros_noise_std*deg2rad, gyros_markov_noise_std*deg2rad, accel_markov_noise_std;
    double pi = 3.14159265358979;
    W << 208.0*pi/(3600.0*180.0),                               178.0*pi/(3600.0*180.0),                               70.0*pi/(3600.0*180.0),
         sqrt(2.0*INS->IMU->tor/Tg(0))*208.0*pi/(3600.0*180.0), sqrt(2.0*INS->IMU->tor/Tg(1))*178.0*pi/(3600.0*180.0), sqrt(2.0*INS->IMU->tor/Tg(2))*70.0*pi/(3600.0*180.0),
         sqrt(2.0*INS->IMU->tor/Ta(0))*0.0015,                  sqrt(2.0*INS->IMU->tor/Ta(0))*0.0015,                  sqrt(2.0*INS->IMU->tor/Ta(0))*0.002;

    // Step 4: 系统噪声协方差矩阵
    MatrixXd W_Matrix = MatrixXd::Zero(9,9); 
    W_Matrix = W.array().pow(2).matrix().asDiagonal()*100;
    Q = GL* W_Matrix*(GL.transpose()) ;

}

void GNSS_INS_Loosely_Coulped_Combination::measur_model_cal()   //输出H（量测矩阵）、R（标准差）、Z（位置观测向量）
{
    double fe = 1.0/298.257; //地球的椭圆率
    double Re= 6378137.0; //地球半径（米）

    double latitude  = INS->PosN(1)*deg2rad;
    double height    = INS->PosN(2);

    double Rm=Re*(1.0-2.0*fe+3.0*fe*sin(latitude)*sin(latitude));
    double Rn = Re*(1.0+fe*sin(latitude)*sin(latitude));

    // GPS/INS位置量测矩阵
    H = MatrixXd::Zero(3,18);
    Matrix3d H_Pos = Vector3d(Rm,Rn*cos(latitude),1).asDiagonal();
    H << Matrix<double,3,6>::Zero(),H_Pos,Matrix<double,3,9>::Zero();

    //位置观测标准差
    // Vector3d V = posN_meas_noise_std;
    Vector3d V(0.05, 0.05, 0.05);
    R = (V.array().pow(2).matrix().asDiagonal());

    // 位置观测向量
    Z = Vector3d( (INS->PosN(1)-GNSS->PosNDeg(1))*deg2rad*(Rm+height),
                  (INS->PosN(0)-GNSS->PosNDeg(0))*deg2rad*(Rn+height)*cos(latitude),
                   INS->PosN(2)-GNSS->PosNDeg(2) );
}
