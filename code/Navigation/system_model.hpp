#pragma once
#include "types.hpp"
#include "earth_model.hpp"
#include "coordinate.hpp"
#include <cmath>

inline Eigen::Matrix<double, 9, 9> BuildFn(const NavigationState& nav, const Vector3d& Fn_proj) noexcept {
    double lat_rad = nav.latitude * constants::kDegToRad;
    double h = nav.altitude;
    double Rm = EarthMeridianRadius(lat_rad), Rn = EarthPrimeVerticalRadius(lat_rad);
    double sl = std::sin(lat_rad), cl = std::cos(lat_rad), tl = std::tan(lat_rad);
    double scl = 1.0 / cl;
    double Ve = nav.velo_ned(0), Vn = nav.velo_ned(1), Vu = nav.velo_ned(2);
    double Fe = Fn_proj(0), Fn_v = Fn_proj(1), Fu = Fn_proj(2);

    Eigen::Matrix<double, 9, 9> FN = Eigen::Matrix<double, 9, 9>::Zero();

    FN(0,1) = constants::kWie * sl + Ve / (Rn + h) * tl;
    FN(0,2) = -(constants::kWie * cl + Ve / (Rn + h));
    FN(0,4) = -1.0 / (Rm + h);

    FN(1,0) = -(constants::kWie * sl + Ve / (Rn + h) * tl);
    FN(1,2) = -Vn / (Rm + h);
    FN(1,3) = 1.0 / (Rn + h);
    FN(1,6) = -constants::kWie * sl;

    FN(2,0) = constants::kWie * cl + Ve / (Rn + h);
    FN(2,1) = Vn / (Rm + h);
    FN(2,3) = tl / (Rn + h);
    FN(2,6) = constants::kWie * cl + Ve / (Rn + h) * scl * scl;

    FN(3,1) = -Fu;  FN(3,2) = Fn_v;
    FN(3,3) = Vn / (Rm + h) * tl - Vu / (Rm + h);
    FN(3,4) = 2.0 * constants::kWie * sl + Ve / (Rn + h) * tl;
    FN(3,5) = -(2.0 * constants::kWie * cl + Ve / (Rn + h));
    FN(3,6) = 2.0 * constants::kWie * cl * Vn + Ve * Vn / (Rn + h) * scl * scl + 2.0 * constants::kWie * sl * Vu;

    FN(4,0) = Fu;  FN(4,2) = -Fe;
    FN(4,3) = -2.0 * (constants::kWie * sl + Ve / (Rn + h) * tl);
    FN(4,4) = -Vu / (Rm + h);  FN(4,5) = -Vn / (Rm + h);
    FN(4,6) = -(2.0 * constants::kWie * cl + Ve / (Rn + h) * scl * scl) * Ve;

    FN(5,0) = -Fn_v;  FN(5,1) = Fe;
    FN(5,3) = 2.0 * (constants::kWie * cl + Ve / (Rn + h));
    FN(5,4) = 2.0 * Vn / (Rm + h);
    FN(5,6) = -2.0 * Ve * constants::kWie * sl;

    FN(5,8) = 2.0 * NormalGravity(lat_rad) / (constants::kRe + h);  // 重力梯度反馈：垂直通道自不稳定

    FN(6,4) = 1.0 / (Rm + h);
    FN(7,3) = scl / (Rn + h);
    FN(7,6) = Ve / (Rn + h) * scl * tl;
    FN(8,5) = 1.0;

    return FN;
}

inline Eigen::Matrix<double, 9, 9> BuildFs(Degree roll, Degree pitch, Degree yaw) noexcept {
    Matrix3d CnbT = EulerToDcmNb(roll, pitch, yaw).transpose();
    Eigen::Matrix<double, 9, 9> FS = Eigen::Matrix<double, 9, 9>::Zero();
    FS.block<3,3>(0,0) = CnbT;  FS.block<3,3>(0,3) = CnbT;
    FS.block<3,3>(3,6) = CnbT;
    return FS;
}

inline Eigen::Matrix<double, 9, 9> BuildFm() noexcept {
    Eigen::Matrix<double, 9, 9> FM = Eigen::Matrix<double, 9, 9>::Zero();
    FM(3,3) = FM(4,4) = FM(5,5) = -1.0 / config::process_noise::kTauGyro_s;
    FM(6,6) = FM(7,7) = FM(8,8) = -1.0 / config::process_noise::kTauAcc_s;
    return FM;
}

inline void BuildFInto(Matrix18d& F, const NavigationState& nav, const Vector3d& Fn_proj,
                        Degree roll, Degree pitch, Degree yaw) noexcept {
    F.setZero();
    F.block<9,9>(0,0) = BuildFn(nav, Fn_proj);
    F.block<9,9>(0,9) = BuildFs(roll, pitch, yaw);
    F.block<9,9>(9,9) = BuildFm();
}

inline void BuildGInto(Eigen::Matrix<double, 18, 9>& G, Degree roll, Degree pitch, Degree yaw) noexcept {
    Matrix3d CnbT = EulerToDcmNb(roll, pitch, yaw).transpose();
    G.setZero();
    G.block<3,3>(0,0) = CnbT;
    G.block<3,3>(9,3) = Matrix3d::Identity();
    G.block<3,3>(15,6) = Matrix3d::Identity();
}

inline void DiscretizePhi(Matrix18d& Phi_out, const Matrix18d& F, Second T_D,
                           Matrix18d& I_scratch) noexcept {
    I_scratch.setIdentity();
    Phi_out = I_scratch + F * T_D + 0.5 * F * F * T_D * T_D;
}

inline void DiscretizeGamma(Eigen::Matrix<double, 18, 9>& Gamma_out,
                             const Matrix18d& F, const Eigen::Matrix<double, 18, 9>& G,
                             Second T_D, Matrix18d& I_scratch, Matrix18d& F2_scratch) noexcept {
    I_scratch.setIdentity();
    F2_scratch = F * F;
    Gamma_out = (I_scratch + 0.5 * F * T_D + 1.0/6.0 * F2_scratch * T_D * T_D) * G * T_D;
}

inline void BuildProcessNoiseW9Into(Vector18d& W, Second T_D) noexcept {
    W.setZero();
    double arc = constants::kPi / (3600.0 * 180.0);
    double g = constants::kGravity0;
    W(0) = config::process_noise::kAttRW_arcsec_per_rtHz * arc;
    W(1) = config::process_noise::kAttRW_arcsec_per_rtHz * arc;
    W(2) = config::process_noise::kAttRW_arcsec_per_rtHz * config::process_noise::kAttU_factor * arc;
    W(3) = std::sqrt(2.0 * T_D / config::process_noise::kTauGyro_s)
           * config::process_noise::kGyroRWS_arcsec * arc;
    W(4) = std::sqrt(2.0 * T_D / config::process_noise::kTauGyro_s)
           * config::process_noise::kGyroRWS_arcsec * arc;
    W(5) = std::sqrt(2.0 * T_D / config::process_noise::kTauGyro_s)
           * config::process_noise::kGyroRWS_arcsec * arc;
    W(6) = std::sqrt(2.0 * T_D / config::process_noise::kTauAcc_s)
           * config::process_noise::kAccRWS_ratio * g;
    W(7) = std::sqrt(2.0 * T_D / config::process_noise::kTauAcc_s)
           * config::process_noise::kAccRWS_ratio * g;
    W(8) = std::sqrt(2.0 * T_D / config::process_noise::kTauAcc_s)
           * config::process_noise::kAccRWS_ratio * g;
}
