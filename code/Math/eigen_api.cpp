// eigen_api.cpp
#include "eigen_api.h"
#include <Eigen/Core>
#include <Eigen/Geometry>

// 必须实现：C++ new/delete运算符（否则链接错误）
void* operator new(size_t size) {
    return malloc(size);
}

void operator delete(void* ptr) {
    free(ptr);
}

void* operator new[](size_t size) {
    return malloc(size);
}

void operator delete[](void* ptr) {
    free(ptr);
}

// 内部结构体定义（C层不可见）
struct Vector3f {
    Eigen::Vector3f data;
};

struct Matrix3f {
    Eigen::Matrix3f data;
};

struct Quaternionf {
    Eigen::Quaternionf data;
};

// 向量操作
Vector3f* vec3_create(float x, float y, float z) {
    Vector3f* v = new Vector3f();
    v->data << x, y, z;
    return v;
}

void vec3_destroy(Vector3f* v) {
    delete v;
}

void vec3_get(const Vector3f* v, float* x, float* y, float* z) {
    *x = v->data.x();
    *y = v->data.y();
    *z = v->data.z();
}

float vec3_dot(const Vector3f* a, const Vector3f* b) {
    return a->data.dot(b->data);
}

Vector3f* vec3_cross(const Vector3f* a, const Vector3f* b) {
    Vector3f* res = new Vector3f();
    res->data = a->data.cross(b->data);
    return res;
}

Vector3f* vec3_normalize(const Vector3f* v) {
    Vector3f* res = new Vector3f();
    res->data = v->data.normalized();
    return res;
}

// 矩阵操作
Matrix3f* mat3_identity(void) {
    Matrix3f* m = new Matrix3f();
    m->data.setIdentity();
    return m;
}

void mat3_destroy(Matrix3f* m) {
    delete m;
}

Matrix3f* mat3_from_quat(const Quaternionf* q) {
    Matrix3f* m = new Matrix3f();
    m->data = q->data.toRotationMatrix();
    return m;
}

Vector3f* mat3_mul_vec(const Matrix3f* m, const Vector3f* v) {
    Vector3f* res = new Vector3f();
    res->data = m->data * v->data;
    return res;
}

// 四元数操作
Quaternionf* quat_create(float w, float x, float y, float z) {
    Quaternionf* q = new Quaternionf();
    q->data.w() = w;
    q->data.x() = x;
    q->data.y() = y;
    q->data.z() = z;
    return q;
}

void quat_destroy(Quaternionf* q) {
    delete q;
}

Quaternionf* quat_mul(const Quaternionf* q1, const Quaternionf* q2) {
    Quaternionf* res = new Quaternionf();
    res->data = q1->data * q2->data;
    return res;
}

void quat_normalize(Quaternionf* q) {
    q->data.normalize();
}