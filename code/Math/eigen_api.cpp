// eigen_api.cpp
#include "eigen_api.h"
#include <cstdlib>
#include <Eigen/Core>
#include <Eigen/Geometry>

// ============ C++ 内部实现定义 ============

namespace eigen_internal {
    // 使用 unique_ptr 管理内存的工厂函数
    using Vec3Ptr = std::unique_ptr<Vector3fImpl>;
    using Mat3Ptr = std::unique_ptr<Matrix3fImpl>;
    using QuatPtr = std::unique_ptr<QuaternionfImpl>;
}

// ============ 向量操作实现 ============

Vector3f* vec3_create(float x, float y, float z) {
    auto impl = std::make_unique<eigen_internal::Vector3fImpl>();
    impl->data << x, y, z;
    return reinterpret_cast<Vector3f*>(impl.release());
}

void vec3_destroy(Vector3f* v) {
    if (v) {
        auto impl = reinterpret_cast<eigen_internal::Vector3fImpl*>(v);
        delete impl;
    }
}

void vec3_get(const Vector3f* v, float* x, float* y, float* z) {
    if (!v) return;
    auto impl = reinterpret_cast<const eigen_internal::Vector3fImpl*>(v);
    *x = impl->data.x();
    *y = impl->data.y();
    *z = impl->data.z();
}

float vec3_dot(const Vector3f* a, const Vector3f* b) {
    if (!a || !b) return 0.0f;
    auto ia = reinterpret_cast<const eigen_internal::Vector3fImpl*>(a);
    auto ib = reinterpret_cast<const eigen_internal::Vector3fImpl*>(b);
    return ia->data.dot(ib->data);
}

Vector3f* vec3_cross(const Vector3f* a, const Vector3f* b) {
    if (!a || !b) return nullptr;
    auto ia = reinterpret_cast<const eigen_internal::Vector3fImpl*>(a);
    auto ib = reinterpret_cast<const eigen_internal::Vector3fImpl*>(b);
    auto res = std::make_unique<eigen_internal::Vector3fImpl>();
    res->data = ia->data.cross(ib->data);
    return reinterpret_cast<Vector3f*>(res.release());
}

Vector3f* vec3_normalize(const Vector3f* v) {
    if (!v) return nullptr;
    auto iv = reinterpret_cast<const eigen_internal::Vector3fImpl*>(v);
    auto res = std::make_unique<eigen_internal::Vector3fImpl>();
    res->data = iv->data.normalized();
    return reinterpret_cast<Vector3f*>(res.release());
}

float vec3_norm(const Vector3f* v) {
    if (!v) return 0.0f;
    auto iv = reinterpret_cast<const eigen_internal::Vector3fImpl*>(v);
    return iv->data.norm();
}

// ============ 矩阵操作实现 ============

Matrix3f* mat3_identity(void) {
    auto m = std::make_unique<eigen_internal::Matrix3fImpl>();
    m->data.setIdentity();
    return reinterpret_cast<Matrix3f*>(m.release());
}

void mat3_destroy(Matrix3f* m) {
    if (m) {
        auto impl = reinterpret_cast<eigen_internal::Matrix3fImpl*>(m);
        delete impl;
    }
}

Matrix3f* mat3_from_quat(const Quaternionf* q) {
    if (!q) return nullptr;
    auto iq = reinterpret_cast<const eigen_internal::QuaternionfImpl*>(q);
    auto m = std::make_unique<eigen_internal::Matrix3fImpl>();
    m->data = iq->data.toRotationMatrix();
    return reinterpret_cast<Matrix3f*>(m.release());
}

Vector3f* mat3_mul_vec(const Matrix3f* m, const Vector3f* v) {
    if (!m || !v) return nullptr;
    auto im = reinterpret_cast<const eigen_internal::Matrix3fImpl*>(m);
    auto iv = reinterpret_cast<const eigen_internal::Vector3fImpl*>(v);
    auto res = std::make_unique<eigen_internal::Vector3fImpl>();
    res->data = im->data * iv->data;
    return reinterpret_cast<Vector3f*>(res.release());
}

Matrix3f* mat3_mul(const Matrix3f* a, const Matrix3f* b) {
    if (!a || !b) return nullptr;
    auto ia = reinterpret_cast<const eigen_internal::Matrix3fImpl*>(a);
    auto ib = reinterpret_cast<const eigen_internal::Matrix3fImpl*>(b);
    auto res = std::make_unique<eigen_internal::Matrix3fImpl>();
    res->data = ia->data * ib->data;
    return reinterpret_cast<Matrix3f*>(res.release());
}

Matrix3f* mat3_transpose(const Matrix3f* m) {
    if (!m) return nullptr;
    auto im = reinterpret_cast<const eigen_internal::Matrix3fImpl*>(m);
    auto res = std::make_unique<eigen_internal::Matrix3fImpl>();
    res->data = im->data.transpose();
    return reinterpret_cast<Matrix3f*>(res.release());
}

// ============ 四元数操作实现 ============

Quaternionf* quat_create(float w, float x, float y, float z) {
    auto q = std::make_unique<eigen_internal::QuaternionfImpl>();
    q->data.w() = w;
    q->data.x() = x;
    q->data.y() = y;
    q->data.z() = z;
    return reinterpret_cast<Quaternionf*>(q.release());
}

void quat_destroy(Quaternionf* q) {
    if (q) {
        auto impl = reinterpret_cast<eigen_internal::QuaternionfImpl*>(q);
        delete impl;
    }
}

Quaternionf* quat_mul(const Quaternionf* q1, const Quaternionf* q2) {
    if (!q1 || !q2) return nullptr;
    auto iq1 = reinterpret_cast<const eigen_internal::QuaternionfImpl*>(q1);
    auto iq2 = reinterpret_cast<const eigen_internal::QuaternionfImpl*>(q2);
    auto res = std::make_unique<eigen_internal::QuaternionfImpl>();
    res->data = iq1->data * iq2->data;
    return reinterpret_cast<Quaternionf*>(res.release());
}

void quat_normalize(Quaternionf* q) {
    if (!q) return;
    auto iq = reinterpret_cast<eigen_internal::QuaternionfImpl*>(q);
    iq->data.normalize();
}

Quaternionf* quat_conjugate(const Quaternionf* q) {
    if (!q) return nullptr;
    auto iq = reinterpret_cast<const eigen_internal::QuaternionfImpl*>(q);
    auto res = std::make_unique<eigen_internal::QuaternionfImpl>();
    res->data = iq->data.conjugate();
    return reinterpret_cast<Quaternionf*>(res.release());
}

Vector3f* quat_rotate_vec(const Quaternionf* q, const Vector3f* v) {
    if (!q || !v) return nullptr;
    auto iq = reinterpret_cast<const eigen_internal::QuaternionfImpl*>(q);
    auto iv = reinterpret_cast<const eigen_internal::Vector3fImpl*>(v);
    auto res = std::make_unique<eigen_internal::Vector3fImpl>();
    res->data = iq->data * iv->data;
    return reinterpret_cast<Vector3f*>(res.release());
}