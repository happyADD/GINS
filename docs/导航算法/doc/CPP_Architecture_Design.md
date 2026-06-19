# GNSS-IMU 组合导航系统 C++ 算法架构设计

> 目标：使用现代 C++（C++17/20）实现与 MATLAB 代码功能等价的卫惯组合导航系统  
> 线性代数库：Eigen 3.x  
> 设计原则：RAII、零开销抽象、模块解耦、可测试性  
> 命名规范：Google C++ Style Guide

---

## 目录

1. [项目结构概览](#1-项目结构概览)
2. [依赖与编译](#2-依赖与编译)
3. [核心数据结构](#3-核心数据结构)
4. [命名空间与模块划分](#4-命名空间与模块划分)
5. [类详细设计](#5-类详细设计)
   - [5.1 数据 I/O 层](#51-数据-io-层)
   - [5.2 地球/导航参数](#52-地球导航参数)
   - [5.3 坐标系转换](#53-坐标系转换)
   - [5.4 捷联惯导力学编排（SINS Mechanization）](#54-捷联惯导力学编排)
   - [5.5 初始对准](#55-初始对准)
   - [5.6 卡尔曼滤波器](#56-卡尔曼滤波器)
   - [5.7 量测模型](#57-量测模型)
   - [5.8 闭环反馈校正](#58-闭环反馈校正)
   - [5.9 侧向速度约束滤波](#59-侧向速度约束滤波)
   - [5.10 零速校正](#510-零速校正)
   - [5.11 系统主调度引擎](#511-系统主调度引擎)
   - [5.12 日志与结果输出](#512-日志与结果输出)
6. [类关系图](#6-类关系图)
7. [数据流接口约定](#7-数据流接口约定)
8. [线程模型与实时性考虑](#8-线程模型与实时性考虑)
9. [测试策略](#9-测试策略)

---

## 1. 项目结构概览

```
project/
├── CMakeLists.txt                 # 顶层 CMake
├── include/
│   └── gnss_ins/
│       ├── common/
│       │   ├── constants.hpp      # 地球/物理常数
│       │   ├── types.hpp          # 核心数据类型定义
│       │   └── math_utils.hpp     # 数学工具函数
│       ├── data/
│       │   ├── imu_data.hpp       # IMU 数据结构
│       │   ├── gps_data.hpp       # GPS 数据结构
│       │   ├── nav_state.hpp      # 导航状态数据结构
│       │   └── data_loader.hpp    # 数据加载接口
│       ├── earth/
│       │   └── earth_model.hpp    # WGS-84 地球模型
│       ├── transform/
│       │   └── coordinate.hpp     # 坐标转换
│       ├── sins/
│       │   ├── attitude.hpp       # 姿态更新（四元数+双子样旋转矢量）
│       │   ├── velocity.hpp       # 速度更新
│       │   ├── position.hpp       # 位置更新
│       │   └── alignment.hpp      # 初始对准
│       ├── filter/
│       │   ├── kalman_base.hpp    # 卡尔曼滤波基类
│       │   ├── kalman_18state.hpp # 18态 GPS/SINS 组合滤波
│       │   ├── kalman_lateral.hpp # 侧向速度约束滤波（9态）
│       │   ├── kalman_zupt.hpp    # 零速校正滤波（18态）
│       │   ├── correction.hpp     # 闭环反馈校正
│       │   └── system_model.hpp   # 系统矩阵 F/Φ/Γ 构建
│       └── core/
│           ├── engine.hpp         # 系统主调度引擎
│           └── logger.hpp         # 数据记录与输出
├── src/
│   ├── common/
│   │   └── math_utils.cpp
│   ├── data/
│   │   └── data_loader.cpp
│   ├── earth/
│   │   └── earth_model.cpp
│   ├── transform/
│   │   └── coordinate.cpp
│   ├── sins/
│   │   ├── attitude.cpp
│   │   ├── velocity.cpp
│   │   ├── position.cpp
│   │   └── alignment.cpp
│   ├── filter/
│   │   ├── kalman_18state.cpp
│   │   ├── kalman_lateral.cpp
│   │   ├── kalman_zupt.cpp
│   │   ├── correction.cpp
│   │   └── system_model.cpp
│   └── core/
│       ├── engine.cpp
│       └── logger.cpp
├── apps/
│   └── main.cpp                   # 主程序入口
└── tests/
    ├── test_sins.cpp
    ├── test_kalman.cpp
    └── test_coordinate.cpp
```

---

## 2. 依赖与编译

```cmake
cmake_minimum_required(VERSION 3.16)
project(gnss_ins VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Eigen3 3.3 REQUIRED)

# 可选依赖
find_package(fmt      QUIET)   # 格式化输出（可降级为 iostream）
find_package(spdlog   QUIET)   # 日志库
find_package(xlsxio   QUIET)   # Excel 读取（用于 NAVdata.xlsx）

add_library(gnss_ins STATIC ${SOURCES})
target_include_directories(gnss_ins PUBLIC include)
target_link_libraries(gnss_ins PUBLIC Eigen3::Eigen)
```

---

## 3. 核心数据结构

> 所有数据结构定义在 `include/gnss_ins/common/types.hpp`

```cpp
#pragma once
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <cstddef>
#include <array>

namespace gnss_ins {

// ==================== 基础类型别名 ====================
using Vector3d  = Eigen::Vector3d;
using Vector18d = Eigen::Matrix<double, 18, 1>;
using Vector9d  = Eigen::Matrix<double, 9,  1>;
using Matrix3d  = Eigen::Matrix3d;
using Matrix18d = Eigen::Matrix<double, 18, 18>;
using Matrix9d  = Eigen::Matrix<double, 9,  9>;
using Quatd     = Eigen::Quaterniond;  // w,x,y,z 顺序
using Radian    = double;
using Degree    = double;
using Meter     = double;
using Second    = double;

// ==================== IMU 单次采样数据 ====================
struct alignas(32) ImuSample {
    Second   timestamp;          // 时间戳（秒）
    Vector3d gyro_radps;         // 陀螺角速率 (rad/s, b系)
    Vector3d accel_mpss;         // 加速度计比力 (m/s², b系)
};

// ==================== GPS 单次量测数据 ====================
struct GpsMeasurement {
    Second   timestamp;          // 时间戳（秒）
    Degree   longitude;          // 经度（度）
    Degree   latitude;           // 纬度（度）
    Meter    altitude;           // 高度（米）
    Vector3d velo_ned;           // NED速度 (m/s)
    bool     valid = false;      // GPS 数据有效标志
};

// ==================== 导航状态 ====================
struct NavigationState {
    // 姿态角（度）
    Degree roll  = 0.0;
    Degree pitch = 0.0;
    Degree yaw   = 0.0;

    // NED速度（m/s）
    Vector3d velo_ned{0.0, 0.0, 0.0};   // Ve, Vn, Vu

    // 地理位置
    Degree  longitude = 0.0;  // 经度（度）
    Degree  latitude  = 0.0;  // 纬度（度）
    Meter   altitude  = 0.0;  // 高度（米）

    // 中间量（避免重复计算）
    Vector3d w_nbb_prev{0.0, 0.0, 0.0}; // 上一时刻 ω_{nb}^b 角增量（用于圆锥补偿）
};

// ==================== 18维误差状态 ====================
struct alignas(64) ErrorState {
    /// 状态向量 X(18)：
    ///   [0:2]  φ_en   - 平台失准角 φ_E, φ_N, φ_U (rad)
    ///   [3:5]  δV_en  - 速度误差 δVe, δVn, δVu (m/s)
    ///   [6:8]  δP     - 位置误差 δLat(rad), δLon(rad), δh(m)
    ///       注：δP[0]=δLat, δP[1]=δLon, δP[2]=δh
    ///   [9:11] ε_b    - 陀螺随机常数漂移 (rad/s)
    ///   [12:14]ε_r    - 陀螺一阶马尔可夫过程 (rad/s)
    ///   [15:17]∇_a    - 加速度计一阶马尔可夫偏置 (m/s²)
    Vector18d x = Vector18d::Zero();

    /// 协方差矩阵 P(18×18)
    Matrix18d P = Matrix18d::Zero();

    /// 估计标准差 Xerr(18) —— 与 MATLAB 的 Xerr 输出格式一致
    Vector18d std_dev = Vector18d::Zero();
};

// ==================== IMU误差补偿量 ====================
struct ImuCorrection {
    Vector3d gyro_bias{0.0, 0.0, 0.0};    // 陀螺总误差补偿量 (rad/s)
    Vector3d accel_bias{0.0, 0.0, 0.0};   // 加速度计总误差补偿量 (m/s²)
};

// ==================== 9维侧向速度约束误差状态 ====================
struct alignas(32) LateralErrorState {
    /// X[0]: δψ    航向角误差 (rad)
    /// X[1]: δVe   东向速度误差 (m/s)
    /// X[2]: δVn   北向速度误差 (m/s)
    /// X[3]: δLon  经度误差 (rad)
    /// X[4]: δLat  纬度误差 (rad)
    /// X[5]: ε_z   天向陀螺马尔可夫漂移 (rad/s)
    /// X[6]: ∇_x   加速度计X轴马尔可夫偏置 (m/s²)
    /// X[7]: ∇_y   加速度计Y轴马尔可夫偏置 (m/s²)
    Vector9d x = Vector9d::Zero();
    Matrix9d P = Matrix9d::Zero();
    Vector9d std_dev = Vector9d::Zero();
};

// ==================== 滤波器配置 ====================
struct FilterConfig {
    Second  discrete_period = 1.0;      // 离散周期 T_D（秒）
    Second  measurement_interval = 0.5;  // GPS量测间隔（秒）

    // 初始误差标准差
    double  init_att_err_deg  = 150.0;  // 初始失准角 (arcsec)
    double  init_vel_err      = 0.6;    // 初始速度误差 (m/s)
    double  init_pos_err_m    = 50.0;   // 初始位置误差 (m)
    double  init_gyro_bias_dph = 0.1;   // 初始陀螺零偏 (deg/h)
    double  init_acc_bias_ug  = 100.0;  // 初始加计零偏 (μg)

    // 系统噪声
    double  gyro_rw_arcsec     = 1.0;   // 陀螺随机游走 (arcsec/√h)
    double  acc_rw_ug          = 100.0; // 加速度计随机游走 (μg/√Hz)

    // 马尔可夫相关时间（秒）
    double  tau_gyro  = 3600.0;
    double  tau_acc   = 1800.0;

    // GPS量测噪声（米, 米/秒）
    double  gps_pos_std_east  = 0.4;
    double  gps_pos_std_north = 0.4;
    double  gps_pos_std_up    = 0.1;
    double  gps_vel_std       = 0.2;

    // 侧向速度约束噪声（米/秒）
    double  lateral_vel_std   = 0.028;

    // 零速校正噪声（米/秒）
    double  zupt_vel_std      = 0.001;
};

} // namespace gnss_ins
```

---

## 4. 命名空间与模块划分

```
gnss_ins::             # 顶层命名空间（全小写，snake_case）
├── common::           # 常数、类型、数学工具
├── data::             # 数据加载器
├── earth::            # 地球模型
├── transform::        # 坐标转换
├── sins::             # 捷联惯导解算
│   ├── attitude::     # 姿态
│   ├── velocity::     # 速度
│   ├── position::     # 位置
│   └── alignment::    # 对准
├── filter::           # 卡尔曼滤波器族
│   ├── system_model:: # 系统模型构建
│   └── correction::   # 反馈校正
└── core::             # 主引擎/日志
```

---

## 5. 类详细设计

### 5.1 数据 I/O 层

```cpp
// include/gnss_ins/data/data_loader.hpp
#pragma once
#include "gnss_ins/common/types.hpp"
#include <vector>
#include <optional>
#include <string>

namespace gnss_ins::data {

/// 数据集：包含批量加载的所有数据
struct Dataset {
    std::vector<ImuSample>      imu_samples;     // 100Hz IMU数据
    std::vector<GpsMeasurement> gps_measurements; // 2Hz GPS数据
    std::vector<NavigationState> ground_truth;   // 真值轨迹（100Hz）
    std::vector<Degree>         heading_ref;     // 航向参考
};

/// 数据加载器基类（支持多格式）
class DataLoader {
public:
    virtual ~DataLoader() = default;

    /// 加载全部数据
    [[nodiscard]] virtual Dataset LoadAll() = 0;

    /// 获取数据时长（秒）
    [[nodiscard]] virtual Second Duration() const noexcept = 0;
};

/// Excel (.xlsx) 数据加载器 —— 对应 NAVdata.xlsx 格式
class XlsxDataLoader final : public DataLoader {
public:
    /// @param filepath NAVdata.xlsx 路径
    explicit XlsxDataLoader(std::string filepath);

    [[nodiscard]] Dataset LoadAll() override;
    [[nodiscard]] Second Duration() const noexcept override;

private:
    std::string filepath_;
    // 内部解析 xlsx 文件，读取 N:S 列为 IMU 数据，T:Y 列为 GPS 数据
    // 转换坐标系：原始数据 FLU → RFU (Cen 矩阵)
    // 陀螺原始值 /10^5 → rad/s, 加速度计原始值 *g/10^5 → m/s²
};

/// CSV 数据加载器（备选格式）
class CsvDataLoader final : public DataLoader {
public:
    explicit CsvDataLoader(std::string filepath);
    [[nodiscard]] Dataset LoadAll() override;
    [[nodiscard]] Second Duration() const noexcept override;
};

/// 工厂函数
[[nodiscard]] std::unique_ptr<DataLoader> CreateLoader(std::string_view filepath);

} // namespace gnss_ins::data
```

> **命名对照**：`load_all()` → `LoadAll()`, `duration()` → `Duration()`, `create_loader()` → `CreateLoader()`

---

### 5.2 地球/导航参数

```cpp
// include/gnss_ins/earth/earth_model.hpp
#pragma once
#include "gnss_ins/common/types.hpp"

namespace gnss_ins::earth {

/// WGS-84 地球模型（所有方法 constexpr 支持编译期计算）
class EarthModel {
public:
    // ====== 常量（kPascalCase 命名）======
    static constexpr double kWgs84A     = 6378137.0;            // 长半轴 (m)
    static constexpr double kWgs84F     = 1.0 / 298.257223563;   // 扁率
    static constexpr double kWgs84Omega = 7.2921151467e-5;       // 地球自转角速率 (rad/s)
    static constexpr double kWgs84Gm    = 3.986004418e14;        // 地心引力常数
    static constexpr double kGravityEquator = 9.7803698;         // 赤道重力加速度 (m/s²)

    EarthModel() = default;

    // ====== 曲率半径 ======
    /// 子午圈曲率半径 R_M（给定纬度 rad）
    [[nodiscard]] static double MeridianRadius(double lat_rad) noexcept;

    /// 卯酉圈曲率半径 R_N（给定纬度 rad）
    [[nodiscard]] static double PrimeVerticalRadius(double lat_rad) noexcept;

    // ====== 角速率 ======
    /// 地球自转角速度在n系投影 ω_{ie}^n
    [[nodiscard]] static Vector3d EarthRateN(double lat_rad) noexcept;

    /// 转移速率 ω_{en}^n
    [[nodiscard]] static Vector3d TransportRateN(
        double vel_north, double vel_east,
        double lat_rad, double alt_m) noexcept;

    // ====== 重力 ======
    /// 正常重力（WGS-84 椭球模型）
    [[nodiscard]] static double NormalGravity(double lat_rad, double alt_m) noexcept;

    // ====== ECEF 坐标 ======
    struct Ecef {
        double x, y, z;  // 米
    };

    /// 大地坐标 → 地心地固坐标
    [[nodiscard]] static Ecef LlaToEcef(double lon_rad, double lat_rad, double alt_m) noexcept;
};

} // namespace gnss_ins::earth
```

> **命名对照**：常量 `WGS84_A`→`kWgs84A`，函数 `meridian_radius()`→`MeridianRadius()` 等

---

### 5.3 坐标系转换

```cpp
// include/gnss_ins/transform/coordinate.hpp
#pragma once
#include "gnss_ins/common/types.hpp"

namespace gnss_ins::transform {

/// 姿态角 → 方向余弦矩阵 C_n^b（n系 → b系）
/// 旋转顺序：Z(航向) → X(横滚) → Y(俯仰)
/// @return 3×3 DCM
[[nodiscard]] Matrix3d EulerToDcmNb(Degree roll_deg, Degree pitch_deg, Degree yaw_deg) noexcept;

/// 方向余弦矩阵 C_n^b → 姿态角（度）
struct EulerAngles { Degree roll, pitch, yaw; };
[[nodiscard]] EulerAngles DcmToEuler(const Matrix3d& C_nb) noexcept;

/// 姿态角 → 四元数（导航系到载体系）
[[nodiscard]] Quatd EulerToQuat(Degree roll_deg, Degree pitch_deg, Degree yaw_deg) noexcept;

/// 四元数 → 方向余弦矩阵 C_n^b
[[nodiscard]] Matrix3d QuatToDcmNb(const Quatd& q) noexcept;

/// 姿态矩阵 C_n^b → 姿态矩阵 C_b^n（转置即可）
[[nodiscard]] inline Matrix3d DcmNbToBn(const Matrix3d& C_nb) noexcept {
    return C_nb.transpose();
}

/// ECEF (X,Y,Z 米) → ENU (东,北,天 米) 相对参考点
struct Enu {
    double east, north, up;  // 米
};
[[nodiscard]] Enu EcefToEnu(
    double lon_rad, double lat_rad, double alt_m,
    double ref_lon_rad, double ref_lat_rad, double ref_alt_m) noexcept;

/// 传感器坐标变换：FLU → RFU（kCamelCase 常量）
/// 原IMU原始数据为FLU（前-左-上），需转换为载体RFU（右-前-上）
constexpr Matrix3d kFluToRfu = (Matrix3d() <<
    0.0, 1.0,  0.0,
    1.0, 0.0,  0.0,
    0.0, 0.0, -1.0
).finished();

} // namespace gnss_ins::transform
```

> **命名对照**：`euler_to_dcm_nb()`→`EulerToDcmNb()`, `C_FLU_to_RFU`→`kFluToRfu` 等

---

### 5.4 捷联惯导力学编排（SINS Mechanization）

#### 5.4.1 姿态更新

```cpp
// include/gnss_ins/sins/attitude.hpp
#pragma once
#include "gnss_ins/common/types.hpp"

namespace gnss_ins::sins::attitude {

/// 姿态更新器（四元数法 + 双子样等效旋转矢量圆锥补偿，50Hz姿态更新）
/// 
/// 工作流程（IMU 100Hz 输入，姿态 50Hz 输出）：
///   每2个IMU采样调用 Accumulate(imu1) + Accumulate(imu2) → UpdateQuaternion()
/// 
/// ⚠️ JPL 四元数惯例：q_nb_ 表示 n系→b系 的旋转，DCM 提取必须使用
///    自定义 QuatToDcmNb()，严禁使用 q.toRotationMatrix()
class AttitudeUpdater {
public:
    AttitudeUpdater() = default;

    /// 第一步：累积一步角增量（每IMU步调用，100Hz）
    /// @param dt           积分步长 T (秒)
    /// @param gyro_radps   陀螺仪角速率输出 ω_{ib}^b (rad/s)
    /// @param velo_ned     当前NED速度（用于计算 ω_{en}^n）
    /// @param posi_ned     当前位置 [lat(rad), lon(rad), alt(m)]
    void Accumulate(Second dt, const Vector3d& gyro_radps,
                    const Vector3d& velo_ned, const Vector3d& posi_ned);

    /// 第二步：执行四元数更新（每2个IMU步调用一次，即50Hz）
    /// 使用双子样等效旋转矢量 φ = Δθ₁+Δθ₂ + 2/3·[Δθ₁×Δθ₂]
    /// @param nav 当前导航状态（输出：更新后的 roll/pitch/yaw, w_nbb_prev）
    void UpdateQuaternion(NavigationState& nav);

    /// 由外部更新后的欧拉角重新同步内部四元数（卡尔曼校正后调用，关键！）
    /// 若省略此调用，下次 Accumulate 仍使用校正前的 q_nb_，导致姿态跳回
    void SyncQuaternion(const NavigationState& nav);

    /// 获取当前姿态四元数（q_n^b，即 n 系到 b 系的旋转，JPL 惯例）
    [[nodiscard]] const Quatd& quaternion() const noexcept { return q_nb_; }

    /// 获取当前方向余弦矩阵 C_n^b（使用自定义 JPL→DCM 转换）
    [[nodiscard]] Matrix3d DcmNb() const noexcept { return transform::QuatToDcmNb(q_nb_); }

    /// 获取累积的角增量（用于双子样检查）
    [[nodiscard]] const Vector3d& accumulated_dtheta() const noexcept { return dtheta_acc_; }

private:
    Quatd   q_nb_{Quatd::Identity()}; // 导航系 → 载体系 四元数（JPL惯例）
    Vector3d dtheta_acc_{0,0,0};      // 累积角增量 Δθ₁+Δθ₂
    Vector3d dtheta_prev_{0,0,0};     // 上一步角增量 Δθ₁（用于叉积补偿）
    int      sample_count_ = 0;        // 双子样计数 (0→1→更新→0)

    /// 计算单步角增量 ω_{nb}^b × dt
    Vector3d ComputeDtheta(Second dt, const Vector3d& gyro_radps,
                           const Vector3d& velo_ned, const Vector3d& posi_ned);

    /// 从内部四元数提取姿态角写入导航状态
    void ExtractToEuler(NavigationState& nav);
};

} // namespace gnss_ins::sins::attitude
```

对应 MATLAB 核心逻辑（`atti_cal_cq_modi.m`）：

| MATLAB 代码 | C++ 类/函数 |
|-------------|-------------|
| `atti_cal_cq_modi(T, Wibb, attiN, veloN, posiN, WnbbA_old)` | `Accumulate()` + `UpdateQuaternion()`（双子样接口） |
| `Cbn` 矩阵构造 (L35-37) | `transform::EulerToDcmNb()` |
| `Wnbb = Wibb*pi/180 - Cbn*(Wien+Wenn)` (L66) | `ComputeDtheta()` 内部计算 `ω_{nb}^b = ω_{ib}^b - C_n^b · (ω_{ie}^n+ω_{en}^n)` |
| 四元数更新 (L69-93) | `UpdateQuaternion()` 内部四元数动力学 |
| 双子样旋转矢量 | `UpdateQuaternion()` 内部 φ = Δθ₁+Δθ₂ + 2/3·[Δθ₁×Δθ₂] |
| 归一化 (L98-101) | `q_nb_.normalize()` (Eigen内置) |
| 提取姿态角 (L104-133) | `ExtractToEuler()` |
| 卡尔曼校正后重新同步 | `SyncQuaternion()` —— **关键**：若不调用，下次姿态更新将基于旧四元数 |

---

#### 5.4.2 速度更新

```cpp
// include/gnss_ins/sins/velocity.hpp
#pragma once
#include "gnss_ins/common/types.hpp"

namespace gnss_ins::sins::velocity {

/// 速度更新器
class VelocityUpdater {
public:
    VelocityUpdater() = default;

    /// 执行一步速度更新（一阶欧拉积分）
    /// @param dt            积分步长 T (秒)
    /// @param accel_mpss    加速度计比力输出 F^b (m/s²)
    /// @param nav           导航状态（输入：姿态角、速度、位置；输出：更新后速度）
    void Update(Second dt, const Vector3d& accel_mpss, NavigationState& nav);

private:
    /// 比力投影：F^n = (C_n^b)^T · F^b
    [[nodiscard]] Vector3d ProjectSpecificForce(
        const Vector3d& fb,
        Degree roll, Degree pitch, Degree yaw) const noexcept;

    /// 计算哥氏力+重力补偿项
    [[nodiscard]] Vector3d CoriolisGravityCorrection(
        const Vector3d& velo_ned,
        Degree lat, Degree alt) const noexcept;
};

} // namespace gnss_ins::sins::velocity
```

对应 MATLAB 逻辑（`velo_cal.m`）：

| MATLAB | C++ |
|--------|-----|
| `velo_cal(T, Fb, attiN, veloN, posiN)` | `VelocityUpdater::Update(dt, accel, nav)` |
| `Fn = Cbn'*Fb` (L39) | `ProjectSpecificForce()` |
| 速度微分方程 (L47) | `CoriolisGravityCorrection()` + 欧拉积分 |

---

#### 5.4.3 位置更新

```cpp
// include/gnss_ins/sins/position.hpp
#pragma once
#include "gnss_ins/common/types.hpp"

namespace gnss_ins::sins::position {

/// 位置更新器
class PositionUpdater {
public:
    PositionUpdater() = default;

    /// 执行一步位置更新（矩形积分）
    /// @param dt   积分步长 T (秒)
    /// @param nav  导航状态（输入：速度、位置；输出：更新后经/纬/高）
    void Update(Second dt, NavigationState& nav);
};

} // namespace gnss_ins::sins::position
```

对应 MATLAB 逻辑（`posi_cal.m`）：

| MATLAB | C++ |
|--------|-----|
| `posi_cal(T, veloN, posiN)` | `PositionUpdater::Update(dt, nav)` |
| `heig += T*Vu` (L30) | 同上 |
| `lati += T*Vn/(Rm+heig)` (L31) | 同上，调用 `EarthModel::MeridianRadius()` |
| `long += T*Ve/((Rn+heig)*cos(lati))` (L32) | 同上，调用 `EarthModel::PrimeVerticalRadius()` |

---

#### 5.4.4 四元数惯例（关键说明：JPL vs Hamiltonian）

> ⚠️ **这是整个项目最关键的设计决策之一，错误使用将导致航向角持续振荡。**

##### 背景

四元数到方向余弦矩阵（DCM）的转换公式取决于所使用的四元数惯例。本系统（与 MATLAB 源码一致）使用 **JPL 惯例**，而 Eigen 库默认使用 **Hamiltonian 惯例**。

##### 两种惯例的定义

| 属性 | JPL 惯例（本系统） | Hamiltonian 惯例（Eigen 默认） |
|------|-------------------|------------------------------|
| 四元数定义 | $q = q_0 + q_1 \mathbf{i} + q_2 \mathbf{j} + q_3 \mathbf{k}$ | 同左（数学形式相同） |
| 矢量旋转定义 | $\mathbf{v}' = q \otimes \mathbf{v} \otimes q^{-1}$ | $\mathbf{v}' = q^{-1} \otimes \mathbf{v} \otimes q$ |
| `q.toRotationMatrix()` 输出 | 不可直接使用（需自写） | 返回 $C_b^n$（b系→n系） |
| 所需矩阵 | $C_n^b$（n系→b系） | $C_n^b$ 需通过转置或其他方式获得 |
| DCM 元素 $C(1,0)$ | $2(q_1q_2 + q_0q_3)$ | $2(q_1q_2 - q_0q_3)$ |
| DCM 元素 $C(2,1)$ | $2(q_1q_2 - q_0q_3)$ | $2(q_1q_2 + q_0q_3)$ |

##### 错误使用 Hamiltonian 惯例的症状

若在 C++ 代码中错误使用 `q.toRotationMatrix()` 代替自定义 `QuatToDcmNb()`：
- ✗ 得到的矩阵是 $C_b^n$ 而非 $C_n^b$
- ✗ 非对角元素符号错误（6 个元素符号反转）
- ✗ `atan2` 提取的欧拉角出现 $180°$ 不连续跳变
- ✗ 航向角（yaw）持续振荡，幅度可达 ±5°~±10°
- ✗ 速度/位置误差随时间发散

##### 解决方案：自定义 `QuatToDcmNb()`

**必须**在所有需要从四元数提取 $C_n^b$ 的地方使用自定义函数：

```cpp
// include/gnss_ins/transform/coordinate.hpp
namespace gnss_ins::transform {

/// 四元数 → 方向余弦矩阵 C_n^b（JPL 惯例）
/// 
/// 输出矩阵 C_n^b 将导航系（n）向量旋转到载体系（b）：
///   v^b = C_n^b · v^n
///
/// 对应 MATLAB `atti_cal_cq_modi.m:104-106` 的 DCM 构建方式
inline Matrix3d QuatToDcmNb(const Quatd& q) {
    double q0 = q.w(), q1 = q.x(), q2 = q.y(), q3 = q.z();
    Matrix3d C;
    // 使用 JPL 惯例公式（与 MATLAB 一致）
    C(0,0) = q1*q1 + q0*q0 - q3*q3 - q2*q2;
    C(0,1) = 2.0 * (q1*q2 + q0*q3);
    C(0,2) = 2.0 * (q1*q3 - q0*q2);
    C(1,0) = 2.0 * (q1*q2 - q0*q3);
    C(1,1) = q2*q2 - q3*q3 + q0*q0 - q1*q1;
    C(1,2) = 2.0 * (q2*q3 + q0*q1);
    C(2,0) = 2.0 * (q1*q3 + q0*q2);
    C(2,1) = 2.0 * (q2*q3 - q0*q1);
    C(2,2) = q3*q3 - q2*q2 - q1*q1 + q0*q0;
    return C;
}

} // namespace gnss_ins::transform
```

##### 调用规则

| 场景 | 使用函数 | 禁止使用 |
|------|---------|---------|
| 姿态更新中提取 $C_n^b$ 用于 $\omega_{ie}^n+\omega_{en}^n$ 投影 | `QuatToDcmNb()` | `q.toRotationMatrix()` |
| 速度更新中比力投影 $F^n = (C_n^b)^T · F^b$ | `QuatToDcmNb()` 后转置 | `q.toRotationMatrix()` |
| 卡尔曼滤波中 $F_S$ 矩阵构建（$C_n^b$） | `QuatToDcmNb()` | `q.toRotationMatrix()` |
| 反馈校正中 $C_n^b → C_b^n$ 转换 | `QuatToDcmNb()` | `q.toRotationMatrix()` |
| 位置更新（不涉及四元数→DCM） | 无 | — |

##### 验证方法

启动时进行一致性自检：
```cpp
// 测试：相同欧拉角 → EulerToDcmNb() vs EulerToQuat() → QuatToDcmNb()
Quatd q = transform::EulerToQuat(roll, pitch, yaw);
Matrix3d C_from_quat = transform::QuatToDcmNb(q);
Matrix3d C_direct    = transform::EulerToDcmNb(roll, pitch, yaw);
assert(C_from_quat.isApprox(C_direct, 1e-12));  // 必须通过！
```

---

### 5.5 初始对准

```cpp
// include/gnss_ins/sins/alignment.hpp
#pragma once
#include "gnss_ins/common/types.hpp"
#include <vector>

namespace gnss_ins::sins::alignment {

/// 粗对准结果
struct AlignmentResult {
    NavigationState initial_state;  // 初始姿态（水平角+航向角）
    Vector3d        gyro_bias;      // 陀螺零偏估计（rad/s）
    Vector3d        accel_bias;     // 加速度计零偏估计（m/s²）
};

/// 传感器坐标映射矩阵：FLU → RFU（原始IMU数据坐标转换）
inline constexpr Matrix3d kFluToRfu = (Matrix3d() <<
    0.0, 1.0,  0.0,
    1.0, 0.0,  0.0,
    0.0, 0.0, -1.0
).finished();

/// 粗对准器（双矢量定姿 TRIAD 算法）
class CoarseAlignment {
public:
    CoarseAlignment() = default;

    /// 从IMU数据进行粗对准（静态基座）
    /// @param static_samples 静止期间采样的 IMU 数据（≥5秒）
    /// @param ref_lon_deg    参考点经度（度）
    /// @param ref_lat_deg    参考点纬度（度）
    /// @param ref_alt_m      参考点高度（米）
    [[nodiscard]] AlignmentResult Align(
        const std::vector<ImuSample>& static_samples,
        Degree ref_lon_deg,
        Degree ref_lat_deg,
        Meter  ref_alt_m) const;

    /// 快速对准：从已知姿态初值初始化（对应 MATLAB 直接赋初值方式）
    [[nodiscard]] static NavigationState FromKnownAttitude(
        Degree roll_deg, Degree pitch_deg, Degree yaw_deg,
        Degree lon_deg,   Degree lat_deg,   Meter alt_m);
};

} // namespace gnss_ins::sins::alignment
```

对应 MATLAB 逻辑（`align_cal.m` + `m_sins_gps.m` 第 111-119 行）：

| MATLAB | C++ |
|--------|-----|
| `align_cal(Wibb, Fb, posiN)` | `CoarseAlignment::Align()` |
| `Cnb = inv([Gn';Wien';Gman'])*[Fb';Wieb';Gmab']` (L32) | TRIAD 算法实现 |
| `m_sins_gps.m:101-115` 初始5秒平均求陀螺零偏 | `Align()` 内部取均值 |

---

### 5.6 卡尔曼滤波器

#### 5.6.1 系统模型构建器

```cpp
// include/gnss_ins/filter/system_model.hpp
#pragma once
#include "gnss_ins/common/types.hpp"

namespace gnss_ins::filter::system_model {

/// 18维 INS/GPS 组合导航系统模型构建器
/// 构建 F, Φ, Γ 矩阵
class SystemModelBuilder {
public:
    SystemModelBuilder() = default;

    /// 设置滤波参数
    void Configure(const FilterConfig& cfg) noexcept { config_ = cfg; }

    // ====== 矩阵构建 ======

    /// 构建9×9 INS误差动力学矩阵 F_N
    /// @param nav        当前导航状态
    /// @param fb_proj_n  投影到n系的比力 F^n (m/s²)
    [[nodiscard]] Eigen::Matrix<double, 9, 9> BuildFn(
        const NavigationState& nav, const Vector3d& fb_proj_n) const;

    /// 构建9×9 INS误差→IMU误差耦合矩阵 F_S
    [[nodiscard]] Eigen::Matrix<double, 9, 9> BuildFs(
        Degree roll, Degree pitch, Degree yaw) const;

    /// 构建9×9 IMU误差动力学矩阵 F_M
    [[nodiscard]] Eigen::Matrix<double, 9, 9> BuildFm() const;

    /// 构建完整的18×18连续系统矩阵 F = [F_N, F_S; 0, F_M]
    [[nodiscard]] Matrix18d BuildF(
        const NavigationState& nav, const Vector3d& fb_proj_n) const;

    /// 构建18×9 噪声驱动矩阵 G
    [[nodiscard]] Eigen::Matrix<double, 18, 9> BuildG(
        Degree roll, Degree pitch, Degree yaw) const;

    /// 离散化：状态转移矩阵 Φ = I + F·T_D + ½·F²·T_D²
    [[nodiscard]] Matrix18d DiscretizePhi(const Matrix18d& F, Second T_D) const;

    /// 离散化：噪声驱动矩阵 Γ = (I + ½·F·T_D + ⅙·F²·T_D²)·G·T_D
    [[nodiscard]] Eigen::Matrix<double, 18, 9> DiscretizeGamma(
        const Matrix18d& F, const Eigen::Matrix<double, 18, 9>& G, Second T_D) const;

    /// 构建18维系统噪声标准差向量 W（rad/s, m/s²）
    [[nodiscard]] Vector18d BuildProcessNoiseStd(Second T_D) const;

    /// 构建系统噪声方差阵 Q = diag(W²)
    [[nodiscard]] Matrix18d BuildQ(Second T_D) const;

private:
    FilterConfig config_{};
};

} // namespace gnss_ins::filter::system_model
```

对应 MATLAB 逻辑（`kalm_gps.m:46-107`）：

| MATLAB | C++ |
|--------|-----|
| `FN` 矩阵 (L46-78) | `BuildFn()` |
| `FS` 矩阵 (L80-82) | `BuildFs()` |
| `FM` 矩阵 (L88) | `BuildFm()` |
| `FI` 矩阵 (L90-91) | `BuildF()` |
| `GI` 矩阵 (L94-98) | `BuildG()` |
| 离散化 `FL`, `GL` (L101-102) | `DiscretizePhi()`, `DiscretizeGamma()` |
| 系统噪声 `W`, `Q` (L105-107, L121) | `BuildProcessNoiseStd()`, `BuildQ()` |

---

#### 5.6.2 量测模型构建器

```cpp
// include/gnss_ins/filter/kalman_18state.hpp
// 量测模型为 Kalman18StateFilter 的内部方法

namespace gnss_ins::filter {

/// 量测数据（7维）
struct GpsMeasurementVector {
    double z_lat_m;       // 纬度差·R_M  (米)
    double z_lon_m;       // 经度差·R_N·cosL (米)
    double z_alt_m;       // 高度差 (米)
    double z_ve_mps;      // 东速差 (m/s)
    double z_vn_mps;      // 北速差 (m/s)
    double z_vu_mps;      // 天速差 (m/s)
    double z_lat_vel_mps; // 侧向速度量测 (m/s), = V_b_x - 0

    bool has_position  = false;  // 位置量测有效
    bool has_velocity  = false;  // 速度量测有效
    bool has_lateral   = true;   // 侧向约束量测有效
};

/// 量测矩阵及噪声
struct MeasurementModel {
    Eigen::Matrix<double, 7, 18> H = Eigen::Matrix<double, 7, 18>::Zero();
    Eigen::Matrix<double, 7, 7>  R = Eigen::Matrix<double, 7, 7>::Zero();
    Eigen::Matrix<double, 7, 1>  Z = Eigen::Matrix<double, 7, 1>::Zero();
};

} // namespace gnss_ins::filter
```

对应 MATLAB 逻辑：

| MATLAB | C++ |
|--------|-----|
| `HG` 位置部分 (L111) | `MeasurementModel::H` block (0:2, 6:8) |
| `HG` 速度部分 (L115) | `MeasurementModel::H` block (3:5, 3:5) |
| `HG` 侧向约束 (L117-118) | `MeasurementModel::H` block (6, 0:2) |
| `RG` 量测噪声 (L112, L116, L119) | `MeasurementModel::R` |

---

#### 5.6.3 18态 Kalman 滤波器主类

```cpp
// include/gnss_ins/filter/kalman_18state.hpp
#pragma once
#include "gnss_ins/common/types.hpp"
#include "gnss_ins/filter/system_model.hpp"

namespace gnss_ins::filter {

/// 18维 GPS/SINS 组合导航卡尔曼滤波器
/// 量测：GPS位置(3维) + GPS速度(3维) + 侧向速度约束(1维) = 7维
class Kalman18StateFilter {
public:
    Kalman18StateFilter() = default;

    /// 初始化滤波器
    /// @param init_nav   初始导航状态（用于计算初始协方差中的曲率半径）
    /// @param cfg        滤波器配置参数
    void Initialize(const NavigationState& init_nav, const FilterConfig& cfg);

    /// 执行一次滤波周期（每 T_D 秒调用一次）
    /// @param nav            当前导航状态（只读，用于计算 F,H 矩阵）
    /// @param fb_proj_n      投影到 n 系的比力向量 F^n
    /// @param gps_meas       GPS 量测数据（可能无效）
    /// @param out_correction 输出：误差状态估计（用于反馈校正）
    void Process(
        const NavigationState&            nav,
        const Vector3d&                   fb_proj_n,
        const GpsMeasurement&             gps_meas,
        ImuCorrection&                    out_correction);

    /// 获取当前误差状态（只读）
    /// 注：Google 风格允许访问器与成员变量同名（不加 Get 前缀）
    [[nodiscard]] const ErrorState& error_state() const noexcept { return err_; }

    /// 获取滤波标准差（与 MATLAB Xerr 输出一致）
    [[nodiscard]] const Vector18d& std_dev() const noexcept { return err_.std_dev; }

    /// 重置误差状态向量为零（闭环校正后调用）
    void ResetState() noexcept { err_.x.setZero(); }

private:
    ErrorState      err_;
    FilterConfig    config_;
    SystemModelBuilder sys_model_;

    // ====== 量测模型构建（内部方法） ======

    /// 构建 GPS 位置量测向量 Z（3维，米单位）
    [[nodiscard]] Eigen::Vector3d BuildZPosition(
        const NavigationState& nav, const GpsMeasurement& gps) const;

    /// 构建 GPS 速度量测向量 Z（3维，m/s）
    [[nodiscard]] Eigen::Vector3d BuildZVelocity(
        const NavigationState& nav, const GpsMeasurement& gps) const;

    /// 构建侧向速度约束量测 Z（1维，m/s）
    [[nodiscard]] double BuildZLateralVel(
        const NavigationState& nav) const;

    /// 构建完整量测模型（H, R, Z）
    [[nodiscard]] MeasurementModel BuildMeasurement(
        const NavigationState& nav, const GpsMeasurement& gps) const;

    // ====== 核心滤波方程 ======

    /// 时间更新（预测）
    void TimeUpdate(const NavigationState& nav, const Vector3d& fb_proj_n);

    /// 量测更新（校正），Joseph 稳定形式
    /// @return 是否执行了更新
    bool MeasurementUpdate(const MeasurementModel& meas);

    /// 计算滤波标准差（对 P 对角元开方并转换单位）
    void ComputeStdDev(const NavigationState& nav);
};

} // namespace gnss_ins::filter
```

核心流程图（`Kalman18StateFilter::Process()`）：

```
Process(nav, fb_proj_n, gps_meas, out_correction)
  │
  ├─ 1. TimeUpdate(nav, fb_proj_n)
  │     ├─ sys_model_.BuildF(nav, fb_proj_n)      → F(18×18)
  │     ├─ sys_model_.BuildFn(nav, fb_proj_n)     → F_N(9×9)
  │     ├─ sys_model_.BuildFs(roll,pitch,yaw)     → F_S(9×9)
  │     ├─ sys_model_.BuildFm()                   → F_M(9×9)
  │     ├─ sys_model_.BuildG(roll,pitch,yaw)      → G(18×9)
  │     ├─ sys_model_.DiscretizePhi(F, T_D)       → Φ(18×18)
  │     ├─ sys_model_.DiscretizeGamma(F, G, T_D)  → Γ(18×9)
  │     ├─ sys_model_.BuildQ(T_D)                 → Q(18×18)
  │     └─ P = Φ·P·Φᵀ + Γ·Q·Γᵀ
  │
  ├─ 2. IF gps_meas.valid:
  │     ├─ BuildMeasurement(nav, gps_meas)
  │     │    ├─ BuildZPosition()
  │     │    ├─ BuildZVelocity()
  │     │    ├─ BuildZLateralVel()
  │     │    ├─ 组装 H(7×18), R(7×7), Z(7×1)
  │     │    └─ 返回 MeasurementModel
  │     ├─ MeasurementUpdate(meas)
  │     │    ├─ K = P·Hᵀ·(H·P·Hᵀ + R)⁻¹
  │     │    ├─ x = Φ·x + K·(Z - H·Φ·x)
  │     │    └─ P = (I-K·H)·P·(I-K·H)ᵀ + K·R·Kᵀ
  │     └─ ComputeStdDev(nav)
  │
  └─ 3. out_correction ← 构建 ImuCorrection 从 err_.x
```

---

### 5.7 量测模型

```cpp
// Kalman18StateFilter 内部实现

// ---- 位置量测 ----
Eigen::Vector3d Kalman18StateFilter::BuildZPosition(...) const {
    double Rm = EarthModel::MeridianRadius(lat_rad);
    double Rn = EarthModel::PrimeVerticalRadius(lat_rad);
    double cos_lat = std::cos(lat_rad);
    double h = nav.altitude;

    return Eigen::Vector3d(
        (nav.latitude  - gps.latitude)  * deg_to_rad * (Rm + h),          // 纬度差→北向米
        (nav.longitude - gps.longitude) * deg_to_rad * (Rn + h) * cos_lat, // 经度差→东向米
        (nav.altitude  - gps.altitude)                                      // 高度差
    );
    // 对应 kalm_gps.m:133-135
}

// ---- 速度量测 ----
Eigen::Vector3d Kalman18StateFilter::BuildZVelocity(...) const {
    return nav.velo_ned - gps.velo_ned;
    // 对应 kalm_gps.m:136
}

// ---- 侧向速度约束 ----
double Kalman18StateFilter::BuildZLateralVel(...) const {
    // V^b = C_n^b * V_en, 取 X 分量
    double yaw_rad = nav.yaw * deg_to_rad;
    double Ve = nav.velo_ned(0);
    double Vn = nav.velo_ned(1);
    // 简化：假设横滚/俯仰≈0
    return Ve * std::cos(yaw_rad) - Vn * std::sin(yaw_rad);
    // 完整：实际应通过 C_n^b(1,:) * velo_ned 计算
    // 对应 kalm_gps.m:117 和 kalm_velox.m:17
}
```

---

### 5.8 闭环反馈校正

```cpp
// include/gnss_ins/filter/correction.hpp
#pragma once
#include "gnss_ins/common/types.hpp"

namespace gnss_ins::filter::correction {

/// 闭环反馈校正器
/// 将 Kalman 滤波估计的误差状态反馈修正到导航解
class FeedbackCorrector {
public:
    FeedbackCorrector() = default;

    /// 执行完整的反馈校正
    /// @param nav            导航状态（被修正）
    /// @param err_x          18维误差状态 Xc
    /// @param out_imu_corr   IMU 误差补偿量（累积更新）
    static void ApplyFull(const Vector18d&  err_x,
                          NavigationState&  nav,
                          ImuCorrection&    out_imu_corr);

    /// 仅校正速度（用于侧向速度约束独立校正）
    static void ApplyVelocityOnly(const Vector3d& delta_vel,
                                  NavigationState& nav);

    /// 仅校正航向（用于侧向速度约束独立校正）
    static void ApplyHeadingOnly(double delta_yaw_rad,
                                 NavigationState& nav);

private:
    /// 姿态反馈校正：φ → 校正 DCM → 提取新姿态角
    /// 对应 kalm_modi.m:35-49
    static void CorrectAttitude(const Vector3d& phi_rad,
                                NavigationState& nav);

    /// 速度校正
    /// 对应 kalm_modi.m:23-25
    static void CorrectVelocity(const Vector3d& delta_vel,
                                NavigationState& nav);

    /// 位置校正（注意 Lat/Lon 顺序）
    /// 对应 kalm_modi.m:28-31
    static void CorrectPosition(double delta_lat_rad,
                                double delta_lon_rad,
                                double delta_alt_m,
                                NavigationState& nav);

    /// IMU 误差累积
    /// 对应 m_sins_gps.m:229-240
    static void AccumulateImuCorrection(const Vector18d& err_x,
                                        ImuCorrection&   imu_corr);
};

} // namespace gnss_ins::filter::correction
```

对应 MATLAB 逻辑：

| MATLAB | C++ |
|--------|-----|
| `kalm_modi(attiN, veloN, posiN, Xc)` | `FeedbackCorrector::ApplyFull()` |
| `veloN = veloN - Xc(4:6)` (L23-25) | `CorrectVelocity()` |
| `posiN = posiN - Xc(7:9)` (L28-31) | `CorrectPosition()` |
| 失准角→DCM修正 (L42-47) | `CorrectAttitude()` |
| IMU误差累积 (m_sins_gps.m:229-240) | `AccumulateImuCorrection()` |

---

### 5.9 侧向速度约束滤波

```cpp
// include/gnss_ins/filter/kalman_lateral.hpp
#pragma once
#include "gnss_ins/common/types.hpp"

namespace gnss_ins::filter {

/// 侧向速度约束卡尔曼滤波器（9维独立滤波器）
/// 可单独运行或在GPS无效时辅助导航
class LateralVelocityFilter {
public:
    LateralVelocityFilter() = default;

    /// 初始化滤波器
    void Initialize(const FilterConfig& cfg);

    /// 执行滤波
    /// @param nav           当前导航状态
    /// @param fb            加速度计比力 F^b (m/s², b系)
    /// @param dt            离散周期
    /// @param out_delta_yaw 输出：航向角校正量 (rad)
    /// @param out_delta_vel 输出：速度校正量 (m/s, n系)
    void Process(const NavigationState& nav,
                 const Vector3d&        fb,
                 Second                 dt,
                 double&                out_delta_yaw,
                 Vector3d&              out_delta_vel);

    /// 获取9维误差状态
    [[nodiscard]] const LateralErrorState& error_state() const noexcept;

    /// 重置状态
    void ResetState() noexcept;

private:
    LateralErrorState err_;
    FilterConfig      config_;

    /// 构建9×9系统矩阵 F
    [[nodiscard]] Eigen::Matrix<double, 9, 9> BuildF(
        const NavigationState& nav, const Vector3d& fb) const;

    /// 构建1×9量测矩阵 H（侧向速度量测）
    [[nodiscard]] Eigen::Matrix<double, 1, 9> BuildH(
        const NavigationState& nav) const;

    /// 构建量测噪声 R（1维）
    [[nodiscard]] Eigen::Matrix<double, 1, 1> BuildR() const;

    /// 构建系统噪声 Q（9维）
    [[nodiscard]] Eigen::Matrix<double, 9, 9> BuildQ(Second dt) const;
};

} // namespace gnss_ins::filter
```

对应 MATLAB 逻辑（`kalm_velox.m`）：

| MATLAB | C++ |
|--------|-----|
| `kalm_velox(t, T_D, Fb, attiN, veloN, ...)` | `LateralVelocityFilter::Process()` |
| `FN` 9×9 矩阵 (L22-41) | `BuildF()` |
| `HG` 1×9 向量 (L93-95) | `BuildH()` |
| `VG = [0.01]` (L102) | `BuildR()` |
| `W` 噪声标准差 (L80-82) | `BuildQ()` |

---

### 5.10 零速校正

```cpp
// include/gnss_ins/filter/kalman_zupt.hpp
#pragma once
#include "gnss_ins/common/types.hpp"
#include "gnss_ins/filter/system_model.hpp"

namespace gnss_ins::filter {

/// 零速校正卡尔曼滤波器（18态）
/// 与 Kalman18StateFilter 共享系统模型，仅量测不同
/// 量测：速度 = [0,0,0]（3维）
class ZuptFilter {
public:
    ZuptFilter() = default;

    void Initialize(const NavigationState& init_nav, const FilterConfig& cfg);

    /// 执行零速校正
    /// @param nav            当前导航状态
    /// @param fb_proj_n      投影到n系的比力
    /// @param zero_flag      零速标志（true=检测到零速）
    /// @param out_correction 输出：误差状态估计
    void Process(const NavigationState& nav,
                 const Vector3d&        fb_proj_n,
                 bool                   zero_flag,
                 Vector18d&             out_correction);

    [[nodiscard]] const ErrorState& error_state() const noexcept { return err_; }

private:
    ErrorState         err_;
    FilterConfig       config_;
    SystemModelBuilder sys_model_;

    /// 零速量测矩阵 H(3×18) = [0(3,3), I(3,3), 0(3,12)]
    [[nodiscard]] static Eigen::Matrix<double, 3, 18> BuildHZupt();

    /// 零速量测噪声 R(3×3)
    [[nodiscard]] Eigen::Matrix3d BuildRZupt() const;
};

} // namespace gnss_ins::filter
```

对应 MATLAB 逻辑（`zero_velocity.m`）：

| MATLAB | C++ |
|--------|-----|
| `zero_velocity(t, T_D, Fb, attiN, veloN, posiN, Xc, PK, Xerr, zero_flag)` | `ZuptFilter::Process()` |
| 系统模型同 18 态 (L46-108) | 复用 `SystemModelBuilder` |
| `HG = [zeros(3,3), eye(3), zeros(3,12)]` (L111) | `BuildHZupt()` |
| `VG = [0.001; 0.001; 0.001]` (L112) | `BuildRZupt()` |

---

### 5.11 系统主调度引擎

```cpp
// include/gnss_ins/core/engine.hpp
#pragma once
#include "gnss_ins/common/types.hpp"
#include "gnss_ins/data/data_loader.hpp"
#include "gnss_ins/sins/attitude.hpp"
#include "gnss_ins/sins/velocity.hpp"
#include "gnss_ins/sins/position.hpp"
#include "gnss_ins/filter/kalman_18state.hpp"
#include "gnss_ins/filter/kalman_lateral.hpp"
#include "gnss_ins/filter/kalman_zupt.hpp"
#include "gnss_ins/filter/correction.hpp"
#include "gnss_ins/core/logger.hpp"
#include <memory>

namespace gnss_ins::core {

/// 系统配置
struct EngineConfig {
    Second imu_dt      = 0.01;   // IMU更新周期 (100Hz)
    Second gps_interval = 0.5;   // GPS/滤波量测周期
    FilterConfig filter_config;   // 滤波参数
    bool enable_lateral_constraint = true;   // 启用侧向速度约束
    bool enable_zupt               = false;  // 启用零速校正
    bool enable_output_logging     = true;   // 启用输出记录
    std::string output_dir = "./output/";    // 输出目录
};

/// 系统主调度引擎（Facade 模式）
class NavigationEngine {
public:
    NavigationEngine() = default;
    explicit NavigationEngine(const EngineConfig& config);

    // ---- 初始化 ----

    /// 加载数据
    void LoadData(std::unique_ptr<data::DataLoader> loader);

    /// 执行初始对准
    void PerformAlignment();

    /// 设置已知的姿态初值（跳过对准）
    void SetInitialAttitude(Degree roll, Degree pitch, Degree yaw);

    // ---- 运行 ----

    /// 运行完整导航解算（同步，单线程）
    /// @return 运行统计（耗时、导航精度等）
    struct RunStats {
        Second  elapsed_time;
        size_t  total_imu_steps;
        size_t  total_kf_steps;
        size_t  total_gps_updates;
    };
    RunStats Run();

    // ---- 结果获取 ----

    /// 获取导航输出轨迹（时间序列）
    [[nodiscard]] const std::vector<NavigationState>& nav_history() const noexcept;

    /// 获取滤波误差状态历史
    [[nodiscard]] const std::vector<ErrorState>& filter_history() const noexcept;

    /// 获取 GPS 数据历史
    [[nodiscard]] const std::vector<GpsMeasurement>& gps_history() const noexcept;

    /// 获取真值轨迹
    [[nodiscard]] const std::vector<NavigationState>& truth_history() const noexcept;

    // ---- 输出 ----

    /// 导出结果到文件（trace.dat, sins.dat, kal.dat, err.dat）
    void ExportResults() const;

    /// 计算导航误差统计
    struct ErrorStats {
        struct Stat { double mean_abs, rms; };
        Stat roll, pitch, yaw;
        Stat vel_east, vel_north, vel_up;
        Stat lon, lat, alt;
    };
    [[nodiscard]] ErrorStats ComputeErrorStats() const;

private:
    EngineConfig config_;

    // 数据
    std::unique_ptr<data::DataLoader> data_loader_;
    data::Dataset                      dataset_;
    size_t                             dataset_size_ = 0;
    size_t                             imu_index_ = 0;
    size_t                             gps_index_ = 0;

    // 导航状态
    NavigationState nav_;              // 当前导航解
    ImuCorrection   imu_corr_;        // 当前IMU误差补偿量

    // 子模块（组合而非继承）
    sins::attitude::AttitudeUpdater  att_updater_;
    sins::velocity::VelocityUpdater vel_updater_;
    sins::position::PositionUpdater pos_updater_;
    filter::Kalman18StateFilter     kf_main_;
    filter::LateralVelocityFilter   kf_lateral_;  // 可选
    filter::ZuptFilter              kf_zupt_;      // 可选

    // 时间管理
    Second t_imu_   = 0.0;    // IMU 当前时间
    Second t_kf_    = 0.0;    // 距上次滤波的时间间隔

    // 结果记录
    Logger logger_;

    // ====== 内部步骤函数 ======

    /// 执行一步 INS 力学编排（姿态→速度→位置）
    void StepSins(const ImuSample& imu);

    /// 执行一步 Kalman 滤波（当到达量测时刻时）
    void StepKalman(const GpsMeasurement& gps);

    /// 执行反馈校正
    void ApplyCorrection();

    /// 插值获取当前时刻的 GPS 数据
    [[nodiscard]] GpsMeasurement InterpolateGps(Second t) const;
};

} // namespace gnss_ins::core
```

对应 MATLAB 主循环逻辑（`m_sins_gps.m:158-281`）：

> **GPS 数据索引重要说明**：MATLAB 代码中 GPS 数据使用 **IMU 当前索引 `kc_sins`**（即变量 `i`）访问：`GPSdata(:, kc_sins)`。这意味着 GPS 数据与 IMU 数据按相同时间索引对齐（时间戳已预处理为统一频率）。C++ 实现中 GPS 查询应使用 `imu_index_` 而非独立的 `gps_index_`。这与常见的独立索引遍历方式不同，是实现时必须注意的细节。

| MATLAB 主循环步骤 | C++ `NavigationEngine` 方法 |
|-------------------|---------------------------|
| 初始对准 | `PerformAlignment()` |
| `atti_cal_cq_modi()` | `att_updater_.Accumulate()` + `att_updater_.UpdateQuaternion()` in `StepSins()` |
| `velo_cal()` | `vel_updater_.Update()` in `StepSins()` |
| `posi_cal()` | `pos_updater_.Update()` in `StepSins()` |
| `kalm_gps()` | `kf_main_.Process()` in `StepKalman()` |
| `kalm_modi()` | `ApplyCorrection()` via `FeedbackCorrector` |
| IMU误差补偿 | `imu_corr_` 累积, 在 `StepSins()` 中减去 |
| 数据记录 | `logger_.Record()` |

---

### 5.12 日志与结果输出

```cpp
// include/gnss_ins/core/logger.hpp
#pragma once
#include "gnss_ins/common/types.hpp"
#include <vector>
#include <fstream>

namespace gnss_ins::core {

/// 导航数据记录器
/// 输出对应 MATLAB 的 trace.dat / sins.dat / kal.dat / err.dat
class Logger {
public:
    Logger() = default;

    /// 设置输出目录
    void SetOutputDir(std::string dir);

    // ====== 记录 ======

    void RecordTruth(const NavigationState& truth);
    void RecordSins(const NavigationState& nav);
    void RecordKalman(const ErrorState& err);
    void RecordGps(const GpsMeasurement& gps);
    void RecordEnu(const Vector3d& enu_truth, const Vector3d& enu_sins);

    // ====== 导出 ======

    /// 导出 ASCII 格式（.dat 文件，与 MATLAB save -ASCII 兼容）
    void ExportTraceDat();   // trace.dat  ：[t, lat, lon, h, 0, roll, pitch, yaw]
    void ExportSinsDat();    // sins.dat   ：[t, roll, pitch, yaw, Ve, Vn, Vu, lon, lat, h]
    void ExportKalDat();     // kal.dat    ：[t, Xerr(1:18)]
    void ExportErrDat();     // err.dat    ：[t, Xc(1:18)]

    /// 导出 CSV 格式（便于 Python/Excel 读取）
    void ExportCsv(const std::string& filename);

    // ====== 访问 ======

    [[nodiscard]] const std::vector<NavigationState>& sins_history() const;
    [[nodiscard]] const std::vector<ErrorState>&      kalman_history() const;
    [[nodiscard]] const std::vector<GpsMeasurement>&  gps_history() const;

    /// 获取记录总数
    [[nodiscard]] size_t size() const noexcept;

    /// 清空所有记录
    void Clear();

private:
    std::string output_dir_ = "./output/";

    // 时间序列记录（每 IMU 步记录导航解，每 KF 步记录滤波结果）
    struct Record {
        Second                     timestamp;
        NavigationState            nav;
        ErrorState                 kf_err;
        GpsMeasurement             gps;
        Eigen::Vector3d            enu_truth, enu_sins;
    };
    std::vector<Record> records_;

    // 真值轨迹（单独存储，频率可能不同）
    std::vector<NavigationState> truth_history_;

    /// 将数值写入文件流
    template<typename T>
    static void WriteMatrixAscii(std::ofstream& ofs, const T& data);
};

} // namespace gnss_ins::core
```

---

## 6. 类关系图

```
┌──────────────────────────────────────────────────────────────┐
│                      main.cpp                               │
│  EngineConfig cfg;                                          │
│  NavigationEngine engine(cfg);                              │
│  engine.LoadData(XlsxDataLoader("NAVdata.xlsx"));          │
│  engine.PerformAlignment();    // or SetInitialAttitude() │
│  auto stats = engine.Run();                                 │
│  engine.ExportResults();                                   │
└──────────────┬───────────────────────────────────────────────┘
               │ 持有 (unique_ptr)
               ▼
┌──────────────────────────────────────────────────────────────┐
│              NavigationEngine  (core/engine.hpp)            │
│  ┌────────────────────────────────────────────────────────┐ │
│  │  成员对象 (栈上组合)                                     │ │
│  │  ├── AttitudeUpdater      (att_updater_)               │ │
│  │  ├── VelocityUpdater      (vel_updater_)              │ │
│  │  ├── PositionUpdater      (pos_updater_)              │ │
│  │  ├── Kalman18StateFilter  (kf_main_)                  │ │
│  │  ├── LateralVelocityFilter (kf_lateral_) [optional]   │ │
│  │  ├── ZuptFilter           (kf_zupt_)     [optional]   │ │
│  │  ├── Logger               (logger_)                   │ │
│  │  └── DataLoader           (data_loader_)  unique_ptr  │ │
│  └────────────────────────────────────────────────────────┘ │
└──────────────────────────────────────────────────────────────┘
               │
               │ 依赖 (构建矩阵时调用)
               ▼
┌──────────────────────────────────────────────────────────────┐
│              SystemModelBuilder  (filter/system_model.hpp)  │
│  BuildFn() / BuildFs() / BuildFm() / BuildF()              │
│  BuildG() / DiscretizePhi() / DiscretizeGamma()            │
│  BuildQ() / BuildProcessNoiseStd()                         │
└──────────────────────────────────────────────────────────────┘
               │
               │ 依赖 (曲率半径、重力等)
               ▼
┌──────────────────────────────────────────────────────────────┐
│       EarthModel (static)  /  CoordinateTransform (free fn) │
│  MeridianRadius() / PrimeVerticalRadius()                  │
│  EarthRateN()      / TransportRateN()                      │
│  EulerToDcmNb()    / DcmToEuler() / QuatToDcmNb()          │
│  EcefToEnu()                                                │
└──────────────────────────────────────────────────────────────┘
```

---

## 7. 数据流接口约定

### 7.1 单位约定（与 MATLAB 一致）

| 物理量 | 内部单位 | 外部/文件单位 | 转换 |
|--------|----------|---------------|------|
| 角度 | rad | deg | × 180/π |
| 角速率 | rad/s | deg/s (陀螺原始) | × π/180 |
| 位置 | rad (lat/lon), m (alt) | deg, deg, m | × 180/π |
| 速度 | m/s | m/s | — |
| 加速度 | m/s² | m/s² (加计原始值×g/10⁵) | × g/10⁵ |
| 时间 | s | s | — |

### 7.2 传感器坐标变换约定

```
原始数据坐标系: FLU (前-左-上)
    ↓ kFluToRfu ×
载体坐标系:     RFU (右-前-上)
    ↓ C_n^b (DCM)
导航坐标系:     NEU (北-东-天)
```

### 7.3 状态向量索引约定（18维）

```
X[0]  = φ_E         平台失准角 东向 (rad)
X[1]  = φ_N         平台失准角 北向 (rad)
X[2]  = φ_U         平台失准角 天向 (rad)
X[3]  = δVe         东向速度误差 (m/s)
X[4]  = δVn         北向速度误差 (m/s)
X[5]  = δVu         天向速度误差 (m/s)
X[6]  = δLat        纬度误差 (rad)     ← 注意：纬度在前
X[7]  = δLon        经度误差 (rad)
X[8]  = δh          高度误差 (m)
X[9]  = ε_bx        陀螺X轴随机常数 (rad/s)
X[10] = ε_by        陀螺Y轴随机常数 (rad/s)
X[11] = ε_bz        陀螺Z轴随机常数 (rad/s)
X[12] = ε_rx        陀螺X轴马尔可夫过程 (rad/s)
X[13] = ε_ry        陀螺Y轴马尔可夫过程 (rad/s)
X[14] = ε_rz        陀螺Z轴马尔可夫过程 (rad/s)
X[15] = ∇_x         加计X轴马尔可夫偏置 (m/s²)
X[16] = ∇_y         加计Y轴马尔可夫偏置 (m/s²)
X[17] = ∇_z         加计Z轴马尔可夫偏置 (m/s²)
```

**特别注意**：`δLat`（纬度）在 `δLon`（经度）之前，MATLAB 代码中所有 H 矩阵、F_N 矩阵、反馈校正均遵循此顺序。这是本系统与某些常见文献的差异点，必须在实现时严格保持一致以确保与 MATLAB 结果对齐。

---

## 8. 线程模型与实时性考虑

### 8.1 离线/后处理模式（默认实现）

```
单线程同步执行：
  for each IMU sample:
     StepSins(imu)     // 100Hz, ~1μs (预期)
     if time_to_filter:
        StepKalman(gps) // 2Hz, ~10-20μs (预期)
        ApplyCorrection()
```

### 8.2 在线/实时模式的扩展设计

```cpp
// 扩展：多线程实时架构（预留接口）
class RealtimeEngine : public NavigationEngine {
    std::thread imu_thread_;
    std::thread gps_thread_;
    std::atomic<bool> running_{false};

    // 无锁环形缓冲区
    RingBuffer<ImuSample, 1024>      imu_queue_;
    RingBuffer<GpsMeasurement, 64>   gps_queue_;

    void ImuLoop();    // 100Hz IMU回调线程
    void GpsLoop();    // GPS异步接收线程
    void FilterLoop(); // 滤波线程（定时2Hz）
};
```

### 8.3 性能关键路径

- **矩阵运算**：全部使用 Eigen 静态矩阵（编译期确定大小），避免动态内存分配
- **三角函数**：在 `SystemModelBuilder::BuildFn()` 中缓存 `sin(lat)`, `cos(lat)`, `tan(lat)`, `sec(lat)` 避免重复计算
- **内存对齐**：error state 使用 `alignas(64)` 确保缓存行对齐
- **预分配**：所有 `vector` 使用 `reserve()` 预分配

---

## 9. 测试策略

### 9.1 单元测试

| 测试模块 | 测试内容 | 验证方式 |
|----------|----------|----------|
| `EarthModel` | 曲率半径计算 | 与 MATLAB `Rm`, `Rn` 输出对比 |
| `AttitudeUpdater` | 单步姿态更新 | 给定 `Wibb=0`, 静止条件下姿态不变 |
| `VelocityUpdater` | 静止速度更新 | `Fb = -g` 在 n 系投影，速度不变 |
| `PositionUpdater` | 静止位置更新 | 速度为零时位置不变 |
| `SystemModelBuilder` | F 矩阵元素 | 逐一对比 MATLAB `FN` 矩阵元素 |
| `Kalman18StateFilter` | 滤波收敛性 | 静态数据下协方差递减 |
| `CoarseAlignment` | 对准精度 | 与已知姿态对比误差 < 0.5° |

### 9.2 回归测试

```cpp
// 端到端测试：与 MATLAB 输出对比
TEST(Integration, FullRun) {
    NavigationEngine engine(config);
    engine.LoadData(std::make_unique<XlsxDataLoader>("NAVdata.xlsx"));
    engine.PerformAlignment();
    engine.Run();

    // 加载 MATLAB 的 sins.dat 输出
    auto matlab_sins = load_matlab_output("sins.dat");

    // 逐时间点对比，容差：姿态 < 1e-6°, 位置 < 0.01m
    for (size_t i = 0; i < engine.nav_history().size(); ++i) {
        auto& cpp_nav = engine.nav_history()[i];
        auto& mat_nav = matlab_sins[i];
        EXPECT_NEAR(cpp_nav.roll,   mat_nav.roll,   1e-6);
        EXPECT_NEAR(cpp_nav.latitude, mat_nav.latitude, 1e-5);
        // ...
    }
}
```

### 9.3 测试数据

- 使用 `NAVdata.xlsx` 中前 10 秒数据作为快速回归测试（1000 步 IMU）
- 全量 3600 秒数据用于精度验证

---

## 关键对照表：MATLAB 文件 → C++ 类/文件

| MATLAB 文件 | C++ 类 | 头文件 | 说明 |
|-------------|--------|--------|------|
| `m_sins_gps.m` | `NavigationEngine` | `core/engine.hpp` | 主调度 |
| `atti_cal_cq_modi.m` | `AttitudeUpdater` | `sins/attitude.hpp` | 姿态更新（双子样：Accumulate + UpdateQuaternion） |
| — (m_sins_gps.m 校正后同步) | `AttitudeUpdater::SyncQuaternion()` | 同上 | 卡尔曼校正后同步四元数（关键） |
| `velo_cal.m` | `VelocityUpdater` | `sins/velocity.hpp` | 速度更新 |
| `posi_cal.m` | `PositionUpdater` | `sins/position.hpp` | 位置更新 |
| `align_cal.m` | `CoarseAlignment` | `sins/alignment.hpp` | 初始对准 |
| `kalm_gps.m` | `Kalman18StateFilter` + `SystemModelBuilder` | `filter/kalman_18state.hpp`, `filter/system_model.hpp` | 18态主滤波器 |
| `kalm_gps_init.m` | `Kalman18StateFilter::Initialize()` | 同上 | 滤波初始化 |
| `kalm_modi.m` | `FeedbackCorrector` | `filter/correction.hpp` | 反馈校正 |
| `kalm_velox.m` | `LateralVelocityFilter` | `filter/kalman_lateral.hpp` | 侧向速度约束 |
| `zero_velocity.m` | `ZuptFilter` | `filter/kalman_zupt.hpp` | 零速校正 |
| `ecef_to_enu.m` | `transform::EcefToEnu()` | `transform/coordinate.hpp` | 坐标转换 |
| `draw.m` | (暂不在 C++ 中实现，建议用 Python 绘图) | — | 结果可视化 |

---

## 附录A：Eigen 使用注意事项

1. **四元数顺序**：Eigen 默认 `Quaterniond(w, x, y, z)`，需注意与 MATLAB 的 `[q₀, q₁, q₂, q₃]` 一致性
2. **矩阵存储**：Eigen 默认列主序（Column-major），与 MATLAB/NumPy 列主序一致
3. **反对称矩阵**：使用 `Eigen::Matrix3d::Identity()` 配合 `.cross()` 或手动构造
4. **DCM 转欧拉角**：注意 `eulerAngles(2,1,0)` 对应 ZYX 旋转顺序，需确认与 MATLAB 的 `atan` 提取结果一致

## 附录B：与 MATLAB 的量测顺序对应

MATLAB 中 `HG` 矩阵行数 = 7：

| HG 行 | 量测类型 | 单位 | 对应状态索引 |
|-------|---------|------|-------------|
| 1 | 纬度位置差×R_M | 米 | X(7) = δLat |
| 2 | 经度位置差×R_N·cosL | 米 | X(8) = δLon |
| 3 | 高度位置差 | 米 | X(9) = δh |
| 4 | 东向速度差 | m/s | X(4) = δVe |
| 5 | 北向速度差 | m/s | X(5) = δVn |
| 6 | 天向速度差 | m/s | X(6) = δVu |
| 7 | 侧向速度量测 V_x^b | m/s | X(1:3) = φ 向量 |

## 附录C：Google C++ 命名规范速查（本设计遵循）

| 元素 | 风格 | 示例 |
|------|------|------|
| 类/结构体名 | PascalCase | `Kalman18StateFilter` |
| 函数/方法名 | PascalCase | `BuildFn()`, `Process()` |
| 成员变量（类） | snake_case_ | `config_`, `err_`, `kf_main_` |
| 结构体成员（POD） | snake_case | `roll`, `timestamp`, `velo_ned` |
| 局部变量 | snake_case | `lat_rad`, `cos_lat`, `imu_index` |
| 常量/constexpr | kPascalCase | `kWgs84A`, `kFluToRfu` |
| 枚举值 | kPascalCase | `kGyroX`, `kAlignCoarse` |
| 命名空间 | snake_case(全小写) | `gnss_ins::filter::correction` |
| 文件名 | snake_case | `kalman_18state.hpp` |
| 类型别名(using) | PascalCase | `Vector18d`, `Matrix3d` |
| 访问器 | 与成员变量同名 | `error_state()` 返回 `err_` 的引用 |
| 私有函数 | PascalCase | `TimeUpdate()`, `CorrectAttitude()` |
| 静态工厂函数 | PascalCase | `CreateLoader()`, `FromKnownAttitude()` |

## 附录D：关键 Bug 修复记录

以下列出了在 C++ 实现过程中发现并修复的关键 bug，供后续维护参考。

| # | Bug 名称 | 症状 | 根因 | 修复方案 |
|---|---------|------|------|---------|
| 1 | **四元数惯例错误** | 航向角（yaw）持续振荡，幅度 ±5°~±10°；导航轨迹严重偏离 | 使用 `q.toRotationMatrix()`（Hamiltonian 惯例）提取 $C_n^b$，而非 JPL 惯例的自定义函数。两种惯例在 6 个非对角元素上符号相反 | 全部替换为 `transform::QuatToDcmNb()`；详见 [5.4.4 节](#544-四元数惯例关键说明-jpl-vs-hamiltonian) |
| 2 | **DcmToEuler: atan → atan2** | 横滚角（roll）仅在 [-90°, 90°] 范围，无法覆盖全姿态；某些姿态角计算错误 | 使用 `std::atan()` 而非 `std::atan2()` 提取欧拉角。`atan(y/x)` 丢失象限信息，`atan2(y, x)` 正确处理全 360° 范围 | 将 `DcmToEuler()` 中所有 `atan(...)` 替换为 `atan2(分子, 分母)`。对应 MATLAB `atti_cal_cq_modi.m:111-133` 使用 `atan2` |
| 3 | **GPS 时间对齐错误** | 卡尔曼滤波量测对应错误的 GPS 数据点，滤波发散 | 使用独立的 `gps_idx` 遍历 GPS 数据，与 IMU 时间轴不同步。MATLAB 使用 `GPSdata(:, kc_sins)` 即 IMU 索引 `i` 直接访问 GPS | 改用 IMU 当前索引 `imu_index_` 访问 GPS 数据；详见 [5.11 节](#511-系统主调度引擎) |
| 4 | **err.dat 记录时序错误** | 记录的误差状态 $X_c$ 全为零，无法验证滤波精度 | 在 `ResetState()`（$X_c$ 置零）**之后**才记录 `err.dat`，导致记录的总是零向量 | 将 `logger_.RecordKalman(err_)` 提前到 `ResetState()` 调用**之前**执行 |
| 5 | **SyncQuaternion 缺失** | 卡尔曼校正后姿态角短暂改善，但下一 INS 步姿态跳回校正前状态 | `FeedbackCorrector::ApplyFull()` 通过修改 $C_n^b$ 校正了 `NavigationState` 中的欧拉角，但未同步更新 `AttitudeUpdater` 内部的四元数 `q_nb_`。下次 `Accumulate()` 时仍基于旧四元数计算 $\omega_{nb}^b$ | 在 `ApplyCorrection()` 末尾调用 `att_updater_.SyncQuaternion(nav_)`；详见 [5.4.1 节](#541-姿态更新) |
| 6 | **双子样旋转矢量补偿缺失** | 高动态（转弯）时姿态角漂移 >1°/min | 原设计使用单子样（系数 1/12）或简单角增量积分，未对圆锥运动（coning）进行补偿 | 实现双子样算法：`φ = Δθ₁+Δθ₂ + 2/3·[Δθ₁×Δθ₂]`，每 2 个 IMU 采样更新一次姿态（50Hz） |

### D.1 预防措施

1. **四元数→DCM 单元测试**：对 0°, 45°, 90°, 135°, 180°, -90°, -135°, -180° 等典型欧拉角组合，验证 `QuatToDcmNb(EulerToQuat(r,p,y))` 与 `EulerToDcmNb(r,p,y)` 逐元素等同
2. **atan2 验证**：对全象限输入测试 `DcmToEuler()`，确保 roll/pitch/yaw 均在 [-180°, 180°] 且连续
3. **GPS 索引验证**：在 `StepKalman()` 开头添加断言 `gps.timestamp == imu.timestamp`（允许微小容差）
4. **闭环校正后一致性检查**：`ApplyCorrection()` 执行后，验证 `QuatToDcmNb(att_updater_.quaternion()) ≈ EulerToDcmNb(nav_.roll, nav_.pitch, nav_.yaw)`
5. **err.dat 非零检查**：在记录 `err.dat` 的代码路径添加断言 `err_.x.norm() > 0` 当 GPS 量测有效时
