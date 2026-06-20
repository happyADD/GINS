#pragma once
#include "types.hpp"
#include "earth_model.hpp"
#include "coordinate.hpp"

/// 姿态更新器（四元数法 + 双子样等效旋转矢量圆锥补偿）
class AttitudeUpdater {
public:
    void Initialize(Degree roll, Degree pitch, Degree yaw) {
        q_nb_ = EulerToQuat(roll, pitch, yaw);
        w_nbb_acc_.setZero();
        has_prev_ = false;
    }

    void SyncQuaternion(Degree roll, Degree pitch, Degree yaw) {
        q_nb_ = EulerToQuat(roll, pitch, yaw);
    }

    bool Accumulate(Second dt, const Vector3d& gyro_degps, const NavigationState& nav) {
        double lat_rad = nav.latitude * constants::kDegToRad;
        Vector3d Wien = EarthRateN(lat_rad);
        Vector3d Wenn = TransportRateN(nav.velo_ned(1), nav.velo_ned(0), lat_rad, nav.altitude);
        Matrix3d Cnb = QuatToDcmNb(q_nb_);

        Vector3d Wibb_rad = gyro_degps * constants::kDegToRad;
        Vector3d Wnbb = Wibb_rad - Cnb * (Wien + Wenn);

        if (!has_prev_) {
            w_nbb_acc_ = Wnbb * dt;
            has_prev_ = true;
            return false;
        }

        Vector3d dTheta2 = Wnbb * dt;
        Vector3d dTheta1 = w_nbb_acc_;
        Vector3d coning = dTheta1.cross(dTheta2);
        Vector3d phi = dTheta1 + dTheta2 + (2.0 / 3.0) * coning;

        phi_ = phi;
        has_prev_ = false;
        w_nbb_acc_.setZero();
        return true;
    }

    void UpdateQuaternion(NavigationState& nav) {
        double phi0 = phi_.norm();
        double c_q = std::cos(phi0 * 0.5);
        double d_q = (phi0 < 1.0e-15) ? 0.5 : std::sin(phi0 * 0.5) / phi0;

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
    Vector3d  w_nbb_acc_{0,0,0};
    Vector3d  phi_{0,0,0};
    bool      has_prev_ = false;
};
