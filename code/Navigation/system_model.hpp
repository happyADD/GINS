#pragma once
#include "types.hpp"
#include "earth_model.hpp"
#include "coordinate.hpp"
#include <cmath>

namespace gnss_ins::filter::system_model {

inline Eigen::Matrix<double, 9, 9> BuildFn(const NavigationState& nav,
                                            const Vector3d& Fn_proj) noexcept {
    double lat_rad = nav.latitude * constants::kDegToRad;
    double h = nav.altitude;
    double Rm = earth::MeridianRadius(lat_rad);
    double Rn = earth::PrimeVerticalRadius(lat_rad);
    double sl = std::sin(lat_rad), cl = std::cos(lat_rad), tl = std::tan(lat_rad);
    double scl = 1.0 / cl; // sec(lat)

    double Ve = nav.velo_ned(0);
    double Vn = nav.velo_ned(1);
    double Vu = nav.velo_ned(2);

    double Fe = Fn_proj(0), Fn_val = Fn_proj(1), Fu = Fn_proj(2);

    Eigen::Matrix<double, 9, 9> FN = Eigen::Matrix<double, 9, 9>::Zero();

    // 行1 (φ_E): rows 0
    FN(0,1) = constants::kWie * sl + Ve / (Rn + h) * tl;
    FN(0,2) = -(constants::kWie * cl + Ve / (Rn + h));
    FN(0,4) = -1.0 / (Rm + h);

    // 行2 (φ_N): row 1
    FN(1,0) = -(constants::kWie * sl + Ve / (Rn + h) * tl);
    FN(1,2) = -Vn / (Rm + h);
    FN(1,3) = 1.0 / (Rn + h);
    FN(1,6) = -constants::kWie * sl;

    // 行3 (φ_U): row 2
    FN(2,0) = constants::kWie * cl + Ve / (Rn + h);
    FN(2,1) = Vn / (Rm + h);
    FN(2,3) = tl / (Rn + h);
    FN(2,6) = constants::kWie * cl + Ve / (Rn + h) * scl * scl;

    // 行4 (δVe): row 3
    FN(3,1) = -Fu;
    FN(3,2) = Fn_val;
    FN(3,3) = Vn / (Rm + h) * tl - Vu / (Rm + h);
    FN(3,4) = 2.0 * constants::kWie * sl + Ve / (Rn + h) * tl;
    FN(3,5) = -(2.0 * constants::kWie * cl + Ve / (Rn + h));
    FN(3,6) = 2.0 * constants::kWie * cl * Vn + Ve * Vn / (Rn + h) * scl * scl
             + 2.0 * constants::kWie * sl * Vu;

    // 行5 (δVn): row 4
    FN(4,0) = Fu;
    FN(4,2) = -Fe;
    FN(4,3) = -2.0 * (constants::kWie * sl + Ve / (Rn + h) * tl);
    FN(4,4) = -Vu / (Rm + h);
    FN(4,5) = -Vn / (Rm + h);
    FN(4,6) = -(2.0 * constants::kWie * cl + Ve / (Rn + h) * scl * scl) * Ve;

    // 行6 (δVu): row 5
    FN(5,0) = -Fn_val;
    FN(5,1) = Fe;
    FN(5,3) = 2.0 * (constants::kWie * cl + Ve / (Rn + h));
    FN(5,4) = 2.0 * Vn / (Rm + h);
    FN(5,6) = -2.0 * Ve * constants::kWie * sl;

    // 行7 (δLat): row 6
    FN(6,4) = 1.0 / (Rm + h);

    // 行8 (δLon): row 7
    FN(7,3) = scl / (Rn + h);
    FN(7,6) = Ve / (Rn + h) * scl * tl;

    // 行9 (δh): row 8
    FN(8,5) = 1.0;

    return FN;
}

inline Eigen::Matrix<double, 9, 9> BuildFs(Degree roll, Degree pitch, Degree yaw) noexcept {
    Matrix3d Cnb = transform::EulerToDcmNb(roll, pitch, yaw);
    Matrix3d CnbT = Cnb.transpose();

    Eigen::Matrix<double, 9, 9> FS = Eigen::Matrix<double, 9, 9>::Zero();
    // FS(0:2, 0:5) = [CnbT, CnbT]
    FS.block<3,3>(0,0) = CnbT;
    FS.block<3,3>(0,3) = CnbT;
    // FS(3:5, 6:8) = CnbT
    FS.block<3,3>(3,6) = CnbT;

    return FS;
}

inline Eigen::Matrix<double, 9, 9> BuildFm(const FilterConfig& cfg) noexcept {
    Eigen::Matrix<double, 9, 9> FM = Eigen::Matrix<double, 9, 9>::Zero();
    // 陀螺随机常数: 0 (row 0-2)
    // 陀螺马尔可夫: -1/tau_gyro (row 3-5)
    FM(3,3) = -1.0 / cfg.tau_gyro;
    FM(4,4) = -1.0 / cfg.tau_gyro;
    FM(5,5) = -1.0 / cfg.tau_gyro;
    // 加计马尔可夫: -1/tau_acc (row 6-8)
    FM(6,6) = -1.0 / cfg.tau_acc;
    FM(7,7) = -1.0 / cfg.tau_acc;
    FM(8,8) = -1.0 / cfg.tau_acc;
    return FM;
}

inline Matrix18d BuildF(const NavigationState& nav, const Vector3d& Fn_proj,
                        Degree roll, Degree pitch, Degree yaw,
                        const FilterConfig& cfg) noexcept {
    Matrix18d F = Matrix18d::Zero();
    F.block<9,9>(0,0) = BuildFn(nav, Fn_proj);
    F.block<9,9>(0,9) = BuildFs(roll, pitch, yaw);
    F.block<9,9>(9,9) = BuildFm(cfg);
    return F;
}

inline Eigen::Matrix<double, 18, 9> BuildG(Degree roll, Degree pitch, Degree yaw) noexcept {
    Matrix3d CnbT = transform::EulerToDcmNb(roll, pitch, yaw).transpose();
    Eigen::Matrix<double, 18, 9> G = Eigen::Matrix<double, 18, 9>::Zero();
    G.block<3,3>(0,0) = CnbT;     // φ 受陀螺噪声驱动
    G.block<3,3>(9,3) = Matrix3d::Identity();  // 陀螺马尔可夫噪声
    G.block<3,3>(15,6) = Matrix3d::Identity(); // 加计马尔可夫噪声
    return G;
}

inline Matrix18d DiscretizePhi(const Matrix18d& F, Second T_D) noexcept {
    Matrix18d I = Matrix18d::Identity();
    return I + F * T_D + 0.5 * F * F * T_D * T_D;
}

inline Eigen::Matrix<double, 18, 9> DiscretizeGamma(const Matrix18d& F,
                                                      const Eigen::Matrix<double, 18, 9>& G,
                                                      Second T_D) noexcept {
    Matrix18d I = Matrix18d::Identity();
    return (I + 0.5 * F * T_D + 1.0/6.0 * F * F * T_D * T_D) * G * T_D;
}

inline Vector18d BuildProcessNoiseStd(const FilterConfig& cfg, Second T_D) noexcept {
    Vector18d W;
    double arcsec_to_rad = constants::kPi / (3600.0 * 180.0);
    double g = constants::kGravity0;

    // 陀螺随机常数噪声
    W(0) = 1.0 * arcsec_to_rad;          // rad/s
    W(1) = 1.0 * arcsec_to_rad;
    W(2) = 0.5 * arcsec_to_rad;
    // 陀螺一阶马尔可夫噪声
    W(3) = std::sqrt(2.0 * T_D / cfg.tau_gyro) * 0.1 * arcsec_to_rad;
    W(4) = std::sqrt(2.0 * T_D / cfg.tau_gyro) * 0.1 * arcsec_to_rad;
    W(5) = std::sqrt(2.0 * T_D / cfg.tau_gyro) * 0.1 * arcsec_to_rad;
    // 加计一阶马尔可夫噪声
    W(6) = std::sqrt(2.0 * T_D / cfg.tau_acc) * 0.0001 * g;
    W(7) = std::sqrt(2.0 * T_D / cfg.tau_acc) * 0.0001 * g;
    W(8) = std::sqrt(2.0 * T_D / cfg.tau_acc) * 0.0001 * g;
    // States 9-17: zeros (noise is already in the 9-dimensional W)
    return W;
}

inline Matrix18d BuildQ(const FilterConfig& cfg, Second T_D) noexcept {
    Vector18d W = BuildProcessNoiseStd(cfg, T_D);
    Matrix18d Q = Matrix18d::Zero();
    for (int i = 0; i < 9; ++i) {
        Q(i, i) = W(i) * W(i);
    }
    return Q;
}

} // namespace gnss_ins::filter::system_model
