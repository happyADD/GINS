#include "strapdown_inertial_navigation_system.h"

Strapdown_Inertial_Navigation_System::Strapdown_Inertial_Navigation_System(Inertial_Measurement_Unit *IMU)
{
    isInitialized = false;
    this->IMU = IMU;
}


/*%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%
%                             惯导初始粗对准程序
%
%  输入参数:
%           Fibb            -飞行器三轴加速度右向(米/秒/秒)、前向(米/秒/秒)、天向(米/秒/秒)；
%           Wibb            -飞行器三轴角速度右向(度/秒)、前向(度/秒)、天向(度/秒)；
%           Magb            -飞行器三轴磁场强度右向、前向、天向；
%           initPosNDeg     -卫导位置测量经度（度）、纬度（度）、高度（米）；
%           velN            - 飞行器初始速度东向（米/秒）、北向(米/秒)、天向(米/秒)；
%           staticDataNum   -飞行器初始静止时的数据总条数；
%
%  输出参数：
%           attiN           -根据重力计算的姿态角度横滚，俯仰，航向（度，度，度）；
%           posiN           -根据卫星位置测量设置的飞行器位置（经度（度）、纬度（度）、高度（米））；
%           gyrosOffset     -根据飞行器静止时角速度计算的陀螺仪偏置右向(度/秒)、前向(度/秒)、天向(度/秒)；
%
%                 丁一鸣              南京航空航天大学导航研究中心编制 2022年11月
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%*/
void Strapdown_Inertial_Navigation_System::INS_Inialization(Vector3d VelN, Vector3d initPosNDeg, int staticDataNum)
{

//用前staticDataNum数据对IMU进行初始化
    static int dataCount = 0;
    dataCount++;
    if(dataCount<=staticDataNum)      
    {
        IMU->gyrosOffset += IMU->Wibb;
    }                 
    else
    {
        IMU->gyrosOffset /= double(staticDataNum);   //修正陀螺仪零偏

        double g = 9.7803698;
        this->PosN = initPosNDeg;   // 设置初始位置
        this->VelN = VelN;          // 设置初始速度

        // 计算俯仰角和翻滚角
        AttN(0)=-atan(IMU->Fibb(0)/IMU->Fibb(2))*rad2deg;
        AttN(1)=asin(IMU->Fibb(1)/g)*rad2deg;
        // 俯仰角和翻滚角deg->rad
        double roll  = AttN(0)* deg2rad;
        double pitch = AttN(1)* deg2rad;

        //mag_b 映射到绝对姿态体坐标系
        Matrix3d C1,C2;
        C1 << cos(roll),           0,   -sin(roll),
              0        ,           1,   0         ,
              sin(roll),           0,   cos(roll) ;

        C2 << 1        ,           0,   0         ,
              0        ,  cos(pitch),   sin(pitch),
              0        , -sin(pitch),   cos(pitch);

        Vector3d mag_b2 = (C1*C2).inverse() * IMU->Magb;

        //计算航向角
        double HMR_heading2 = atan2(mag_b2(0) ,mag_b2(1))*rad2deg;
        if(mag_b2(0)<0) //x<0
            HMR_heading2 += 360;

        HMR_heading2=HMR_heading2-4.27;     //4.27是南京当地磁偏角，北偏西
        if(HMR_heading2<0)
            HMR_heading2=HMR_heading2+360;

        AttN(2) = HMR_heading2;

        isInitialized = true;
    }
}

void Strapdown_Inertial_Navigation_System::INS_Update()
{
    IMU->Correction();
    INS_Attitude_Update();
    INS_Velocity_Update();
    INS_Position_Update();
}

/*%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%
%                             卡尔曼滤波修正程序
%
%  输入参数:
%           AttN-导航计算的姿态角度横滚，俯仰，航向（度，度，度）；
%           VelN-飞行器相对机体系的运动速度东向、北向、天向（米/秒）；
%           PosN-导航计算输出的飞行器位置（经度（度）、纬度（度）、高度（米））；
%           PosNError - 位置误差修正量(经度（度）、纬度（度）、高度（米）)
            VelNError - 速度误差修正量(东向)
            AttNError - 姿态误差修正量（弧度）
%  输出参数：
%           attiN-修正后的导航计算的姿态角度横滚，俯仰，航向（度，度，度）；
%           veloN-修正后的飞行器相对机体系的运动速度东向、北向、天向（米/秒）；
%           posiN-修正后的导航计算输出的飞行器位置（经度（度）、纬度（度）、高度（米））；
%
%                 丁一鸣              南京航空航天大学导航研究中心编制 2022年11月
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%*/
void Strapdown_Inertial_Navigation_System::INS_Correction(Vector3d PosNError, Vector3d VelNError, Vector3d AttNError)
{
    // 飞行器速度修正
    VelN = VelN - VelNError;

    // 飞行器位置修正
    PosN = PosN - PosNError;

    double roll  = AttN(0)*deg2rad;
    double pitch = AttN(1)*deg2rad;
    double head  = AttN(2)*deg2rad;
    // 坐标系C-->B(机体系－－>计算系)
    Matrix3d Cbc;
    Cbc  << cos(roll)*cos(head)+sin(roll)*sin(pitch)*sin(head), -cos(roll)*sin(head)+sin(roll)*sin(pitch)*cos(head), -sin(roll)*cos(pitch),
            cos(pitch)*sin(head),                               cos(pitch)*cos(head),                                sin(pitch),
            sin(roll)*cos(head)-cos(roll)*sin(pitch)*sin(head), -sin(roll)*sin(head)-cos(roll)*sin(pitch)*cos(head), cos(roll)*cos(pitch);

    // 修正矩阵N-->C(导航坐标系－－>计算坐标系)
    Matrix3d Ccn;
    Ccn <<             1,     AttNError(2), -AttNError(1),
           -AttNError(2),                1,  AttNError(0),
            AttNError(1),    -AttNError(0),             1;
    // 姿态矩阵修正N--->B
    Matrix3d Cbn = (Ccn.transpose() * Cbc.transpose()).transpose();

    //求姿态(横滚、俯仰、航向）
    AttN(0) = atan(-Cbn(0,2)/Cbn(2,2))*rad2deg;
    AttN(1) = atan(Cbn(1,2)/sqrt(Cbn(1,0)*Cbn(1,0)+Cbn(1,1)*Cbn(1,1)))*rad2deg;
    AttN(2) = atan(Cbn(1,0)/Cbn(1,1))*rad2deg;

    // 象限判断
    if((Cbn(1,1)<0))
        AttN(2) += 180.0;
    else if(Cbn(1,0)<0)
        AttN(2) += 360.0;

    if((Cbn(2,2)<0))
    {
        if(Cbn(0,2)>0)
            AttN(0) = 180.0 - AttN(0);
        if(Cbn(0,2)<0)
            AttN(0) = -(180.0 + AttN(0));
    }



}

bool Strapdown_Inertial_Navigation_System::isInitializedINS()
{
    return isInitialized;
}

/*%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%
%                    姿态阵计算程序（四元数法含等效转动矢量修正）
%  输入参数：
%  tor        仿真步长（秒）
%  Wibb       机体系陀螺仪输出   （单位：度/秒）
%
%  使用的类成员变量
%  AttN      横滚、俯仰、航向（单位：度）
%  VelN      飞机运动速度——X东向、Y北向、Z天向（单位：米/秒）
%  PosN      经度、纬度、高度（单位：度、度、米）
%
%  函数局部静态变量：
%  WnbbA_old  角速度积分输出（单位：弧度）
%
%  更新参数：
%  AttN      横滚、俯仰、航向（单位：度）
%
%                    丁一鸣           南京航空航天大学导航研究中心编制 2022年11月
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%*/

void Strapdown_Inertial_Navigation_System::INS_Attitude_Update()
{
    static Vector3d WnbbA_old = Vector3d::Zero();

    double Re=6378137.0;        // 地球半径（米）
    double f=1/298.257;         //地球的椭圆率
    double Wie=7.292115147e-5;  //地球自转角速度

    // 飞行器位置
    double latitude = PosN(1)*deg2rad;
    double height   = PosN(2);

    // 地球曲率半径求解
    double Rm       = Re*(1-2*f+3*f*sin(latitude)*sin(latitude));
    double Rn       = Re*(1+f*sin(latitude)*sin(latitude));

    // 坐标系N-->B
    double roll  = AttN(0)*deg2rad;
    double pitch = AttN(1)*deg2rad;
    double head  = AttN(2)*deg2rad;

    Matrix3d Cbn;
    Cbn  << cos(roll)*cos(head)+sin(roll)*sin(pitch)*sin(head), -cos(roll)*sin(head)+sin(roll)*sin(pitch)*cos(head), -sin(roll)*cos(pitch),
            cos(pitch)*sin(head),                               cos(pitch)*cos(head),                                sin(pitch),
            sin(roll)*cos(head)-cos(roll)*sin(pitch)*sin(head), -sin(roll)*sin(head)-cos(roll)*sin(pitch)*cos(head), cos(roll)*cos(pitch);
    // 飞行器速度
    double Ve = VelN(0);
    double Vn = VelN(1);

    Vector3d Wenn(-Vn/(Rm+height), Ve/(Rn+height),  Ve/(Rn+height)*tan(latitude));
    Vector3d Wien(0,               Wie*cos(latitude),           Wie*sin(latitude));
        // 单位：弧度/秒
    Vector3d Wnbb  = IMU->Wibb*deg2rad-Cbn*(Wien+Wenn);
        // 单位：弧度/秒

    //  %%%%%%%%%%%%%%四元数法求姿态矩阵%%%%%%%%%%%%%%%
    Vector4d Q;
    Q    << cos(head/2)*cos(pitch/2)*cos(roll/2)+sin(head/2)*sin(pitch/2)*sin(roll/2),
            cos(head/2)*sin(pitch/2)*cos(roll/2)+sin(head/2)*cos(pitch/2)*sin(roll/2),
            cos(head/2)*cos(pitch/2)*sin(roll/2)-sin(head/2)*sin(pitch/2)*cos(roll/2),
            -1.0*sin(head/2)*cos(pitch/2)*cos(roll/2)+cos(head/2)*sin(pitch/2)*sin(roll/2);

    Vector3d WnbbA  = Wnbb*IMU->tor;
    double WnbbA0 = sqrt(WnbbA(0)*WnbbA(0)+WnbbA(1)*WnbbA(1)+WnbbA(2)*WnbbA(2));

    Matrix4d WnbbX;
    WnbbX << 0,        -WnbbA(0),   -WnbbA(1), -WnbbA(2),
             WnbbA(0),  0,           WnbbA(2), -WnbbA(1),
             WnbbA(1), -WnbbA(2),   0,          WnbbA(0),
             WnbbA(2),  WnbbA(1),  -WnbbA(0),   0       ;

    double c_q    = cos(WnbbA0/2);

    double d_q;
    if( WnbbA0<=1.0e-15 )
        d_q = 0.5;
    else
        d_q = sin(WnbbA0/2)/WnbbA0;

    // %%%%%%%%%%%等效转动矢量修正算法%%%%%%%%%%%%%%%
    Vector3d WnbbA_e = WnbbA_old.cross(WnbbA);

    Matrix4d WnbbX_e;
    WnbbX_e << 0,          -WnbbA_e(0), -WnbbA_e(1), -WnbbA_e(2),
               WnbbA_e(0),  0,           WnbbA_e(2), -WnbbA_e(1),
               WnbbA_e(1), -WnbbA_e(2),   0,          WnbbA_e(0),
               WnbbA_e(2),  WnbbA_e(1),  -WnbbA_e(0),   0       ;

    Matrix4d eye_4   = Matrix4d::Identity();
    Q       = ( c_q*eye_4+d_q*(WnbbX+1/12*WnbbX_e) )*Q; //修正算法

    WnbbA_old = WnbbA;


    // %%%%%%%%%%四元数规范化%%%%%%%%%
    double tmp_Q = sqrt(Q(0)*Q(0)+Q(1)*Q(1)+Q(2)*Q(2)+Q(3)*Q(3));

    for (int i=0; i<4; i++ )
        Q(i)=Q(i)/tmp_Q;


    // %%%%%%%%%%获取姿态矩阵%%%%%%%%%
    Cbn << Q(1)*Q(1)+Q(0)*Q(0)-Q(3)*Q(3)-Q(2)*Q(2), 2*(Q(1)*Q(2)+Q(0)*Q(3)), 2*(Q(1)*Q(3)-Q(0)*Q(2)),
            2*(Q(1)*Q(2)-Q(0)*Q(3)), Q(2)*Q(2)-Q(3)*Q(3)+Q(0)*Q(0)-Q(1)*Q(1),  2*(Q(2)*Q(3)+Q(0)*Q(1)),
            2*(Q(1)*Q(3)+Q(0)*Q(2)), 2*(Q(2)*Q(3)-Q(0)*Q(1)), Q(3)*Q(3)-Q(2)*Q(2)-Q(1)*Q(1)+Q(0)*Q(0);


    //求姿态(横滚、俯仰、航向） (还需要对分母为零的情况进行处理！！！2005年4月3日，目前还没有修改)
    AttN(0) = atan(-Cbn(0,2)/Cbn(2,2))*rad2deg;
    AttN(1) = atan(Cbn(1,2)/sqrt(Cbn(1,0)*Cbn(1,0)+Cbn(1,1)*Cbn(1,1)))*rad2deg;
    AttN(2) = atan(Cbn(1,0)/Cbn(1,1))*rad2deg;
        // 单位：度

    //象限判断
    if(Cbn(1,1)<0)
        AttN(2)=180.0+AttN(2);
    else if(Cbn(1,0)<0)
        AttN(2)=360.0+AttN(2);
        // 航向角度（单位：度）
    if(Cbn(2,2)<0)
    {
        if(Cbn(0,2)>0)
            AttN(0)=-(180.0-AttN(0));
        if(Cbn(0,2)<0)
            AttN(0)=180.0+AttN(0);
    }
}

/*%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%
%                    比力计算程序
%
%  输入参数:
%  tor        仿真步长
%  Fibb       机体系加速度计输出 （单位：米/秒/秒）
%
%  使用的类成员变量
%  AttN      横滚、俯仰、航向（单位：度）
%  VelN      飞机运动速度——X东向、Y北向、Z天向（单位：米/秒）
%  PosN      经度、纬度、高度（单位：度、度、米）
%
%  输出参数：
%  VelN      飞机运动速度——X东向、Y北向、Z天向（单位：米/秒）
%
%              丁一鸣                 南京航空航天大学导航研究中心编制 2022年11月
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%*/
void Strapdown_Inertial_Navigation_System::INS_Velocity_Update()
{
    double Re=6378137.0;        // 地球半径（米）
    double f=1/298.257;         // 地球的椭圆率
    double Wie=7.292115147e-5;  // 地球自转角速度
    double g=9.7803698;         // 重力加速度
    // 飞行器位置
    double latitude = PosN(1)*deg2rad;
    double height   = PosN(2);

    // 地球曲率半径求解
    double Rm       = Re*(1-2*f+3*f*sin(latitude)*sin(latitude));
    double Rn       = Re*(1+f*sin(latitude)*sin(latitude));

    // 坐标系N-->B
    double roll  = AttN(0)*deg2rad;
    double pitch = AttN(1)*deg2rad;
    double head  = AttN(2)*deg2rad;
    Matrix3d Cbn;
    Cbn  << cos(roll)*cos(head)+sin(roll)*sin(pitch)*sin(head), -cos(roll)*sin(head)+sin(roll)*sin(pitch)*cos(head), -sin(roll)*cos(pitch),
            cos(pitch)*sin(head),                               cos(pitch)*cos(head),                                sin(pitch),
            sin(roll)*cos(head)-cos(roll)*sin(pitch)*sin(head), -sin(roll)*sin(head)-cos(roll)*sin(pitch)*cos(head), cos(roll)*cos(pitch);

    Vector3d Fn = Cbn.transpose()*IMU->Fibb;

    double Ve = VelN(0);
    double Vn = VelN(1);

    Vector3d Wenn(-Vn/(Rm+height), Ve/(Rn+height),  Ve/(Rn+height)*tan(latitude));
    Vector3d Wien(0,               Wie*cos(latitude),           Wie*sin(latitude));

    // 一阶龙格库塔法解微分方程
    Vector3d g_matrix(0,0,-g);
    VelN = VelN + IMU->tor*(Fn - (2*Wien+Wenn).cross(VelN)+g_matrix);
}

/*%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%
%                    位置计算程序
%
%  输入参数:
%  tor        仿真步长
%  VelN      飞机运动速度——X东向、Y北向、Z天向（单位：米/秒）
%  PosN      经度、纬度、高度（单位：度、度、米）
%  输出参数：
%  PosN      经度、纬度、高度（单位：度、度、米）
%                  丁一鸣              南京航空航天大学导航研究中心编制 2022年11月
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%*/
void Strapdown_Inertial_Navigation_System::INS_Position_Update()
{
    double Re = 6378137.0; //地球半径（米）
    double fe  = 1/298.257;   //地球的椭圆率

    // 飞行器位置
    double longitude = PosN(0)*deg2rad;
    double latitude  = PosN(1)*deg2rad;
    double height    = PosN(2);

    //地球曲率半径求解
    double Rm = Re*(1-2*fe+3*fe*sin(latitude)*sin(latitude));
    double Rn = Re*(1+fe*sin(latitude)*sin(latitude));

    height    = height    + IMU->tor*VelN(2);
    latitude  = latitude  + IMU->tor*(VelN(1)/(Rm+height));
    longitude = longitude + IMU->tor*(VelN(0)/((Rn+height)*cos(latitude)));

    PosN(0) = longitude*rad2deg; //单位：度
    PosN(1) = latitude *rad2deg; //单位：度
    PosN(2) = height;
}
