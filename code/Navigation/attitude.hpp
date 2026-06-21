#pragma once
#include "types.hpp"
#include "earth_model.hpp"
#include "coordinate.hpp"

/// 姿态更新器（四元数法 + 100Hz 单子样递推）
/// 单子样确保姿态与速度更新频率一致，消除投影矩阵过期导致的划桨整流误差
class AttitudeUpdater {
public:
    void Initialize(Degree roll, Degree pitch, Degree yaw) {
        q_nb_ = EulerToQuat(roll, pitch, yaw);
    }

    void SyncQuaternion(Degree roll, Degree pitch, Degree yaw) {
        q_nb_ = EulerToQuat(roll, pitch, yaw);
    }

    /// 单子样旋转矢量计算 — 每次 IMU 采样调用（100 Hz）
    /// φ = ω_nb^b · dt，陆地车辆场景下圆锥误差 < 10⁻⁶ rad/step
    bool Accumulate(Second dt, const Vector3d& gyro_degps, const NavigationState& nav) {
        double lat_rad = nav.latitude * constants::kDegToRad;
        Vector3d Wien = EarthRateN(lat_rad);
        Vector3d Wenn = TransportRateN(nav.velo_ned(1), nav.velo_ned(0), lat_rad, nav.altitude);
        Matrix3d Cnb = QuatToDcmNb(q_nb_);

        Vector3d Wibb_rad = gyro_degps * constants::kDegToRad;
        Vector3d Wnbb = Wibb_rad - Cnb * (Wien + Wenn);

        phi_ = Wnbb * dt;
        return true;
    }

    void UpdateQuaternion(NavigationState& nav) {
        double phi0 = phi_.norm();
        double c_q = std::cos(phi0 * 0.5);
        double d_q = (phi0 < config::stability::kQuatNormThreshold)
                         ? 0.5
                         : std::sin(phi0 * 0.5) / phi0;

        Eigen::Matrix4d Omega = Eigen::Matrix4d::Zero();
        Omega(0,1) = -phi_(0); Omega(0,2) = -phi_(1); Omega(0,3) = -phi_(2);
        Omega(1,0) =  phi_(0); Omega(1,2) =  phi_(2); Omega(1,3) = -phi_(1);
        Omega(2,0) =  phi_(1); Omega(2,1) = -phi_(2); Omega(2,3) =  phi_(0);
        Omega(3,0) =  phi_(2); Omega(3,1) =  phi_(1); Omega(3,2) = -phi_(0);

        Eigen::Vector4d qv(q_nb_.w(), q_nb_.x(), q_nb_.y(), q_nb_.z());
        qv = c_q * qv + d_q * (Omega * qv);
        q_nb_ = Quatd(qv(0), qv(1), qv(2), qv(3));
        q_nb_.normalize();

        Matrix3d Cnb_new = QuatToDcmNb(q_nb_);
        DcmToEuler(Cnb_new, nav.roll, nav.pitch, nav.yaw);
    }

    Quatd Quaternion() const noexcept { return q_nb_; }

private:
    Quatd     q_nb_{Quatd::Identity()};
    Vector3d  phi_{0,0,0};
};
