#pragma once
#include "types.hpp"
#include "data_loader.hpp"
#include "attitude.hpp"
#include "velocity.hpp"
#include "position.hpp"
#include "kalman_18state.hpp"
#include "correction.hpp"
#include <fstream>
#include <vector>
#include <memory>
#include <iostream>
#include <iomanip>
#include <cmath>

namespace gnss_ins::core {

struct EngineConfig {
    Second imu_dt = 0.01;
    Second gps_interval = 0.5;
    FilterConfig filter_config;
    Degree init_roll  = -0.734720969 + 0.4462;  // deg, from MATLAB
    Degree init_pitch = 0.01819141;
    Degree init_yaw   = -111.9080199 + 360.0;
    Degree init_lon   = 121.4726636;
    Degree init_lat   = 31.41397881;
    Meter  init_alt   = 15.162;
    std::string data_dir = ".";
};

class NavigationEngine {
public:
    explicit NavigationEngine(const EngineConfig& config) : config_(config) {}

    bool LoadDataset(const std::string& dir) {
        dataset_ = data::LoadCsvFiles(dir);
        if (dataset_.imu_samples.empty()) return false;
        return true;
    }

    void Initialize() {
        // 初始5秒平均求陀螺零偏 (对应 matlab m_sins_gps.m:101-114)
        Vector3d gyro_avg_raw{0,0,0};
        Vector3d gyro_avg_degps{0,0,0};   // 处理后的陀螺均值(deg/s, 用于粗对准)
        Vector3d accel_avg_mpss{0,0,0};   // 处理后的加计均值(m/s², 用于粗对准)
        int avg_count = std::min(static_cast<int>(5.0 / config_.imu_dt),
                                 static_cast<int>(dataset_.imu_samples.size()));
        for (int i = 0; i < avg_count; ++i) {
            const auto& raw = dataset_.imu_samples[i];
            gyro_avg_raw += raw.gyro;  // FLU原始值

            // 处理IMU数据（与Run循环一致，但不减零偏）
            Vector3d g = transform::kFluToRfu * raw.gyro;
            Vector3d a = transform::kFluToRfu * raw.accel;
            g = g / 1e5;  g(2) = -g(2);     // → deg/s
            a(2) = -a(2); a = a * constants::kGravity0 / 1e5;  // → m/s²
            gyro_avg_degps += g;
            accel_avg_mpss += a;
        }
        gyro_avg_raw /= avg_count;
        gyro_bias_init_ = transform::kFluToRfu * gyro_avg_raw;  // FLU→RFU, raw
        gyro_avg_degps /= avg_count;
        accel_avg_mpss /= avg_count;

        // === 粗对准 TRIAD 算法 (align_cal.m) ===
        {
            double lat_rad = config_.init_lat * constants::kDegToRad;
            Vector3d Wien{0.0, constants::kWie * std::cos(lat_rad), constants::kWie * std::sin(lat_rad)};
            Vector3d Gn{0.0, 0.0, constants::kGravity0};
            Vector3d Gman = Gn.cross(Wien);           // n-frame 叉积

            Vector3d Wieb = gyro_avg_degps * constants::kDegToRad;  // deg/s→rad/s
            Vector3d Gmab = accel_avg_mpss.cross(Wieb);             // b-frame 叉积

            // TRIAD: C_n^b = [f^b; ω^b; f^b×ω^b] · [g^n; ω^n; g^n×ω^n]^{-1}
            Eigen::Matrix3d A_n, A_b;
            A_n.row(0) = Gn.transpose();
            A_n.row(1) = Wien.transpose();
            A_n.row(2) = Gman.transpose();
            A_b.row(0) = accel_avg_mpss.transpose();
            A_b.row(1) = Wieb.transpose();
            A_b.row(2) = Gmab.transpose();

            Matrix3d Cnb = A_n.inverse() * A_b;  // = inv(A_n) * A_b = C_n^b
            Matrix3d Cbn = Cnb.transpose();

            // 提取欧拉角 — roll/pitch 用 TRIAD，yaw 用已知初值
            // （MEMS陀螺零偏>>地球自转，TRIAD无法准确估计航向）
            Degree roll, pitch, yaw_triad;
            transform::DcmToEuler(Cbn, roll, pitch, yaw_triad);

            nav_.roll  = roll;
            nav_.pitch = pitch;
            nav_.yaw   = config_.init_yaw;  // TRIAD yaw不可靠，用预设值

            std::cout << "TRIAD: roll=" << roll << " pitch=" << pitch
                      << " yaw_triad=" << yaw_triad
                      << " yaw_used=" << nav_.yaw << "\n";
        }

        // 初始位置
        nav_.longitude = config_.init_lon;
        nav_.latitude  = config_.init_lat;
        nav_.altitude  = config_.init_alt;
        nav_.velo_ned.setZero();

        // 初始化姿态更新器
        att_updater_.Initialize(nav_.roll, nav_.pitch, nav_.yaw);

        // 初始化卡尔曼滤波器
        kf_main_.Initialize(nav_, config_.filter_config);

        // 设置GPS第一帧
        if (!dataset_.gps_measurements.empty()) {
            // GPS数据格式: lat, lon, alt, Ve, Vn, Vu (raw)
            // lat/lon in 10^9 deg, velo in 1000 m/s → need scaling like MATLAB
        }
    }

    void Run() {
        std::cout << "Starting navigation (IMU dt=" << config_.imu_dt
                  << "s, GPS interval=" << config_.gps_interval << "s)\n";

        size_t total_imu = dataset_.imu_samples.size();
        if (total_imu == 0) return;

        Second t = 0.0;
        Second t_kf = 0.0;
        size_t gps_idx = 0;
        (void)gps_idx;

        std::ofstream fsins("sins.dat");
        std::ofstream fkal("kal.dat");
        std::ofstream ferr("err.dat");
        std::ofstream ftrace("trace.dat");

        fsins << std::fixed << std::setprecision(10);
        fkal  << std::fixed << std::setprecision(10);
        ferr  << std::fixed << std::setprecision(10);
        ftrace << std::fixed << std::setprecision(10);

        for (size_t i = 0; i < total_imu; ++i) {
            // 处理IMU数据
            const auto& imu_raw = dataset_.imu_samples[i];

            // FLU→RFU转换 + 零偏扣除(raw) + 缩放 + Z轴取反
            Vector3d gyro_rfu  = transform::kFluToRfu * imu_raw.gyro;
            Vector3d accel_rfu = transform::kFluToRfu * imu_raw.accel;

            // MATLAB: Wibb = (Wibb-Wibb_Gyro_erro)/10^5; Wibb(3)=-Wibb(3) (L179-182)
            gyro_rfu = (gyro_rfu - gyro_bias_init_) / 1e5;
            gyro_rfu(2) = -gyro_rfu(2);

            // MATLAB: Fb(3)=-Fb(3); Fb = (Fb-Fb_Gyro_erro)*g/10^5 (L183-186)
            accel_rfu(2) = -accel_rfu(2);
            accel_rfu = accel_rfu * constants::kGravity0 / 1e5;

            // IMU误差补偿 (gyro in deg/s, accel in m/s²)
            gyro_rfu  -= imu_corr_.gyro_bias * constants::kRadToDeg;  // 陀螺补偿->deg/s
            accel_rfu -= imu_corr_.accel_bias;

            // INS力学编排
            // 姿态更新：双子样算法，每两步IMU累积后更新一次四元数（50Hz）
            bool do_att_update = att_updater_.Accumulate(config_.imu_dt, gyro_rfu, nav_);
            sins::velocity::Update(config_.imu_dt, accel_rfu, nav_);
            sins::position::Update(config_.imu_dt, nav_);
            if (do_att_update) {
                att_updater_.UpdateQuaternion(nav_);
            }

            // 航向归一化
            while (nav_.yaw > 360.0) nav_.yaw -= 360.0;
            while (nav_.yaw < 0.0)   nav_.yaw += 360.0;

            t += config_.imu_dt;
            t_kf += config_.imu_dt;

            // GPS处理 (每0.5s)
            if (t_kf >= config_.gps_interval - 1e-9) {
                GpsMeasurement gps;
                gps.valid = false;

                // GPS数据与IMU同频(100Hz)，按当前IMU索引读取(MATLAB: GPSdata(:,kc_sins))
                if (i < dataset_.gps_measurements.size()) {
                    auto& gps_raw = dataset_.gps_measurements[i];
                    // GPS: T=lat(*1e9), U=lon(*1e9), V=unused, W=Ve(*1000), X=Vn(*1000), Y=Vu(*1000)
                    gps.latitude  = gps_raw.latitude / 1e9;
                    gps.longitude = gps_raw.longitude / 1e9;
                    // GPS altitude not available in CSV col V; use truth alt (MATLAB: posiG(3)=Truthdata(:,3))
                    gps.altitude  = (i < dataset_.ground_truth.size())
                                    ? dataset_.ground_truth[i].altitude
                                    : nav_.altitude;
                    gps.velo_ned(0) = gps_raw.velo_ned(0) / 1000.0;
                    gps.velo_ned(1) = gps_raw.velo_ned(1) / 1000.0;
                    gps.velo_ned(2) = gps_raw.velo_ned(2) / 1000.0;
                    gps.valid = true;
                }

                // 比力投影
                Matrix3d Cnb = transform::EulerToDcmNb(nav_.roll, nav_.pitch, nav_.yaw);
                Vector3d Fn_proj = Cnb.transpose() * accel_rfu;

                // 卡尔曼滤波
                ImuCorrection kf_corr;
                kf_main_.Process(nav_, Fn_proj, gps, kf_corr);

                // 记录滤波数据（在校正前，保留有效的估计量）
                auto& std_dev = kf_main_.std_dev();
                fkal  << t;
                for (int j = 0; j < 18; ++j) fkal << " " << std_dev(j);
                fkal << "\n";

                auto& err_x = kf_main_.error_state().x;
                ferr  << t;
                for (int j = 0; j < 18; ++j) ferr << " " << err_x(j);
                ferr << "\n";

                if (gps.valid) {
                    filter::correction::ApplyFull(kf_main_.error_state().x, nav_, imu_corr_);
                    kf_main_.ResetState();
                    att_updater_.SyncQuaternion(nav_.roll, nav_.pitch, nav_.yaw);
                }

                t_kf = 0.0;
            }

            // 记录导航解
            fsins << t << " " << nav_.roll << " " << nav_.pitch << " " << nav_.yaw
                  << " " << nav_.velo_ned(0) << " " << nav_.velo_ned(1) << " " << nav_.velo_ned(2)
                  << " " << nav_.longitude << " " << nav_.latitude << " " << nav_.altitude << "\n";

            // 记录真值
            if (i < dataset_.ground_truth.size()) {
                auto& truth = dataset_.ground_truth[i];
                ftrace << t << " " << truth.longitude << " " << truth.latitude << " "
                       << truth.altitude << " 0 " << truth.roll << " " << truth.pitch
                       << " " << truth.yaw << "\n";
            }

            if (i % 10000 == 0) {
                std::cout << "  t=" << t << "s, pos=(" << nav_.longitude
                          << "," << nav_.latitude << "," << nav_.altitude
                          << "), roll=" << nav_.roll << "\n";
            }
        }

        fsins.close();
        fkal.close();
        ferr.close();
        ftrace.close();

        std::cout << "Navigation complete. Output: sins.dat, kal.dat, err.dat, trace.dat\n";
    }

private:
    EngineConfig config_;
    Dataset dataset_;
    NavigationState nav_;
    ImuCorrection imu_corr_;
    Vector3d gyro_bias_init_{0,0,0};

    sins::attitude::AttitudeUpdater att_updater_;
    filter::Kalman18StateFilter kf_main_;
};

} // namespace gnss_ins::core
