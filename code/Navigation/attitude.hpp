#pragma once
#include "types.hpp"
#include "earth_model.hpp"
#include "coordinate.hpp"

namespace gnss_ins::sins::attitude {

/// 姿态更新器（四元数法 + 双子样等效旋转矢量圆锥补偿）
///
/// 算法：每两步 IMU 数据累积为一个双子样，计算优化旋转矢量后更新四元数。
/// 旋转矢量：φ = Δθ₁ + Δθ₂ + (2/3)·[Δθ₁ × Δθ₂]
/// 姿态更新频率：50 Hz（IMU 采样 100 Hz，速度/位置仍 100 Hz）
class AttitudeUpdater {
public:
    void Initialize(Degree roll, Degree pitch, Degree yaw) {
        q_nb_ = transform::EulerToQuat(roll, pitch, yaw);
        w_nbb_acc_.setZero();
        has_prev_ = false;
    }

    /// 卡尔曼校正后同步四元数，不重置累积器
    void SyncQuaternion(Degree roll, Degree pitch, Degree yaw) {
        q_nb_ = transform::EulerToQuat(roll, pitch, yaw);
    }

    /// 累积一步角增量。每两步返回 true 表示应执行四元数更新
    /// @return true 表示本次累积完成一个双子样，应执行 UpdateQuaternion()
    bool Accumulate(Second dt, const Vector3d& gyro_degps, const NavigationState& nav) {
        double lat_rad = nav.latitude * constants::kDegToRad;
        double h = nav.altitude;

        Vector3d Wien = earth::EarthRateN(lat_rad);
        Vector3d Wenn = earth::TransportRateN(nav.velo_ned(1), nav.velo_ned(0), lat_rad, h);
        Matrix3d Cnb = transform::QuatToDcmNb(q_nb_);

        Vector3d Wibb_rad = gyro_degps * constants::kDegToRad;
        Vector3d Wnbb = Wibb_rad - Cnb * (Wien + Wenn);

        if (!has_prev_) {
            w_nbb_acc_ = Wnbb * dt;  // Δθ₁
            has_prev_ = true;
            return false;            // 等待下一步
        }

        // 双子样：Δθ₂ = 当前角增量
        Vector3d dTheta2 = Wnbb * dt;
        Vector3d dTheta1 = w_nbb_acc_;

        // 圆锥补偿（双子样系数 2/3）
        Vector3d coning = dTheta1.cross(dTheta2);
        Vector3d phi = dTheta1 + dTheta2 + (2.0 / 3.0) * coning;

        // 存储用于四元数更新
        phi_ = phi;
        has_prev_ = false;
        w_nbb_acc_.setZero();
        return true;
    }

    /// 使用累积的双子样旋转矢量更新四元数
    void UpdateQuaternion(NavigationState& nav) {
        double phi0 = phi_.norm();
        double c_q = std::cos(phi0 * 0.5);
        double d_q;
        if (phi0 < 1.0e-15) {
            d_q = 0.5;
        } else {
            d_q = std::sin(phi0 * 0.5) / phi0;
        }

        Eigen::Matrix4d Omega = Eigen::Matrix4d::Zero();
        Omega(0,1) = -phi_(0); Omega(0,2) = -phi_(1); Omega(0,3) = -phi_(2);
        Omega(1,0) =  phi_(0); Omega(1,2) =  phi_(2); Omega(1,3) = -phi_(1);
        Omega(2,0) =  phi_(1); Omega(2,1) = -phi_(2); Omega(2,3) =  phi_(0);
        Omega(3,0) =  phi_(2); Omega(3,1) =  phi_(1); Omega(3,2) = -phi_(0);

        Eigen::Vector4d qv(q_nb_.w(), q_nb_.x(), q_nb_.y(), q_nb_.z());
        qv = c_q * qv + d_q * (Omega * qv);

        q_nb_ = Quatd(qv(0), qv(1), qv(2), qv(3));
        q_nb_.normalize();

        Matrix3d Cnb_new = transform::QuatToDcmNb(q_nb_);
        transform::DcmToEuler(Cnb_new, nav.roll, nav.pitch, nav.yaw);
    }

    Quatd Quaternion() const noexcept { return q_nb_; }
    Matrix3d DcmNb() const noexcept { return transform::QuatToDcmNb(q_nb_); }

private:
    Quatd q_nb_{Quatd::Identity()};
    Vector3d w_nbb_acc_{0.0, 0.0, 0.0};  // 累积的前一步角增量 Δθ₁
    Vector3d phi_{0.0, 0.0, 0.0};        // 当前双子样旋转矢量
    bool has_prev_ = false;              // 是否已有前一步角增量
};

} // namespace gnss_ins::sins::attitude
