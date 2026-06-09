// eigen_api.h
#ifndef EIGEN_API_H
#define EIGEN_API_H

#ifdef __cplusplus
#include <memory>
#include <Eigen/Core>
#include <Eigen/Geometry>

// C++ 内部实现（不透明给 C 层）
namespace eigen_internal {
    struct Vector3fImpl {
        Eigen::Vector3f data;
    };
    struct Matrix3fImpl {
        Eigen::Matrix3f data;
    };
    struct QuaternionfImpl {
        Eigen::Quaternionf data;
    };
}

// C 层只看到不透明指针
extern "C" {
#endif

// 不透明前向声明 + typedef（C 语言兼容）
struct Vector3f;
typedef struct Vector3f Vector3f;

struct Matrix3f;
typedef struct Matrix3f Matrix3f;

struct Quaternionf;
typedef struct Quaternionf Quaternionf;

/* ==================== 向量操作 ==================== */
/** 创建向量 (x, y, z) - 返回新分配对象，需传给 vec3_destroy 释放 */
Vector3f* vec3_create(float x, float y, float z);

/** 销毁向量（释放内存） */
void vec3_destroy(Vector3f* v);

/** 读取向量的 x, y, z 分量 */
void vec3_get(const Vector3f* v, float* x, float* y, float* z);

/** 点积 */
float vec3_dot(const Vector3f* a, const Vector3f* b);

/** 叉积 - 返回新对象 */
Vector3f* vec3_cross(const Vector3f* a, const Vector3f* b);

/** 归一化 - 返回新对象 */
Vector3f* vec3_normalize(const Vector3f* v);

/** 向量模长 */
float vec3_norm(const Vector3f* v);

/* ==================== 矩阵操作 ==================== */
/** 创建单位矩阵 */
Matrix3f* mat3_identity(void);

/** 销毁矩阵 */
void mat3_destroy(Matrix3f* m);

/** 从四元数转为旋转矩阵 */
Matrix3f* mat3_from_quat(const Quaternionf* q);

/** 矩阵 × 向量 - 返回新向量 */
Vector3f* mat3_mul_vec(const Matrix3f* m, const Vector3f* v);

/** 矩阵 × 矩阵 - 返回新矩阵 */
Matrix3f* mat3_mul(const Matrix3f* a, const Matrix3f* b);

/** 矩阵转置 - 返回新矩阵 */
Matrix3f* mat3_transpose(const Matrix3f* m);

/* ==================== 四元数操作 ==================== */
/** 创建四元数 (w, x, y, z) */
Quaternionf* quat_create(float w, float x, float y, float z);

/** 销毁四元数 */
void quat_destroy(Quaternionf* q);

/** 四元数乘法 - 返回新四元数 */
Quaternionf* quat_mul(const Quaternionf* q1, const Quaternionf* q2);

/** 原地归一化 */
void quat_normalize(Quaternionf* q);

/** 四元数共轭 - 返回新四元数 */
Quaternionf* quat_conjugate(const Quaternionf* q);

/** 用四元数旋转向量 - 返回新向量 */
Vector3f* quat_rotate_vec(const Quaternionf* q, const Vector3f* v);

#ifdef __cplusplus
}  // extern "C"
#endif

#endif  // EIGEN_API_H