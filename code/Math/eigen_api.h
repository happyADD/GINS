// eigen_api.h
#ifndef EIGEN_API_H
#define EIGEN_API_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// 不透明结构体指针，C层只能通过函数操作
typedef struct Vector3f Vector3f;
typedef struct Matrix3f Matrix3f;
typedef struct Quaternionf Quaternionf;

// 向量操作
Vector3f* vec3_create(float x, float y, float z);
void      vec3_destroy(Vector3f* v);
void      vec3_get(const Vector3f* v, float* x, float* y, float* z);
float     vec3_dot(const Vector3f* a, const Vector3f* b);
Vector3f* vec3_cross(const Vector3f* a, const Vector3f* b);
Vector3f* vec3_normalize(const Vector3f* v);

// 矩阵操作
Matrix3f* mat3_identity(void);
void      mat3_destroy(Matrix3f* m);
Matrix3f* mat3_from_quat(const Quaternionf* q);
Vector3f* mat3_mul_vec(const Matrix3f* m, const Vector3f* v);

// 四元数操作
Quaternionf* quat_create(float w, float x, float y, float z);
void        quat_destroy(Quaternionf* q);
Quaternionf* quat_mul(const Quaternionf* q1, const Quaternionf* q2);
void        quat_normalize(Quaternionf* q);

#ifdef __cplusplus
}
#endif

#endif // EIGEN_API_H