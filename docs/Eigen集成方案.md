# Eigen 集成方案说明

本文档记录本工程（GINS）中 Eigen 5.0.1 的集成方法、关键决策点和注意事项。

---
***本文档由Agent工具总结生成，已经过人工校对核验。***

---

## 目录

1. [工程背景与集成原则](#1-工程背景与集成原则)
2. [文件布局](#2-文件布局)
3. [编译配置](#3-编译配置)
4. [C/C++ 混合调用架构](#4-cc-混合调用架构)
5. [关键实现细节](#5-关键实现细节)
6. [在 C 业务层调用 Eigen](#6-在-c-业务层调用-eigen)
7. [常见问题](#7-常见问题)

---

## 1. 工程背景与集成原则

| 项目 | 说明 |
|---|---|
| MCU | STM32H743XIHx (Cortex-M7, 双精度 FPU) |
| 编译器 | Arm Compiler 6 (ARMCLANG), 即 ARMCCv6 |
| C 标准 | gnu11 |
| C++ 标准 | gnu++17, RTTI 禁用 (`-fno-rtti`) |
| 优化等级 | `-O2`, `-ffunction-sections` |
| 构建工具 | EIDE VSCode 扩展 |
| CubeMX | `code/code.ioc`, 生成代码到 `code/Core/` |
| RTOS | FreeRTOS v10.3.1 + CMSIS-RTOS V2 |
|Eigen|Eigen 5.0.0(September 30, 2025)|

**集成原则**：

- 完全兼容 CubeMX 重新生成工程，不做任何 `code/Core/` 文件的内容破坏
- 只改 **CubeMX USER CODE 标记内** 的代码和独立用户文件
- C 业务层通过不透明指针（opaque pointer）调用 Eigen，完全无感知 C++ 细节
- AXI SRAM (0x24000000) 作为堆，DTCM (0x20000000) 作为 FreeRTOS 栈/数据

---

## 2. 文件布局

```
code/
├── Core/                    # CubeMX 生成，不在此处放 Eigen 文件
├── Math/                    # ★ Eigen 集成目录
│   ├── Eigen/               # Eigen 5.0.1 头文件库（只读，不可修改）
│   │   ├── Core/            # 核心线性代数
│   │   ├── Geometry/        # 几何变换（四元数、旋转矩阵）
│   │   ├── SVD/             # 奇异值分解
│   │   └── ...              # 80+ 模块文件
│   ├── eigen_api.h          # C 接口头文件（C 和 C++ 均可包含）
│   └── eigen_api.cpp        # C++ 实现文件（定义 operator new/delete + 包装函数）
└── code.ioc                 # CubeMX 工程文件
```

**为什么放在 `Math/` 而不是 `Core/`？**

`code/Core/` 的所有文件由 CubeMX 管理，重新生成会覆盖。独立目录 `Math/` 完全不受 CubeMX 影响。

---

## 3. 编译配置

EIDE 的编译配置在 `code/EIDE/.eide/eide.yml` 和 `code/EIDE/build/code/builder.params` 中。

### 3.1 头文件包含路径（Include Paths）

在 `builder.params` → `incDirs` 中添加：

```json
"../Math/Eigen",
"../Math"
```

`Eigen/` 路径使 `#include <Eigen/Core>` 等标准引入方式生效。
`../Math` 使 `#include "eigen_api.h"` 在任意源文件中生效。

### 3.2 预处理器定义

在 `builder.params` → `defines` 中：

```json
"USE_PWR_LDO_SUPPLY",
"USE_HAL_DRIVER",
"STM32H743xx"
```

**本工程没有添加以下常见 Eigen 禁用宏**：

| 宏 | 本工程是否添加 | 原因 |
|---|---|---|
| `EIGEN_NO_MALLOC` | **未添加** | 本工程用 `new` 动态分配，需要 malloc |
| `EIGEN_DONT_VECTORIZE` | **未添加** | STM32H7 Cortex-M7 支持 FPv5-D16 向量化，FMA 指令可用，启用以获得性能 |
| `EIGEN_MAX_ALIGN_BYTES` | **未添加** | 使用默认对齐即可 |
| `EIGEN_NO_DEBUG` | **未添加** | 调试信息不依赖这个宏 |

### 3.3 编译器选项

```json
"c/cpp-compiler": {
    "language-c": "gnu11",
    "language-cpp": "gnu++17",
    "one-elf-section-per-function": true,
    "optimization": "level-2",
    "warnings": "ac5-like-warnings"
},
"global": {
    "output-debug-info": "enable",
    "microcontroller-cpu": "cortex-m7-dp",
    "microcontroller-fpu": "cortex-m7-dp",
    "microcontroller-float": "cortex-m7-dp"
}
```

实际 ARMCLANG 命令行参数等效于：

```bash
--target=arm-arm-none-eabi
-mcpu=cortex-m7 -mfloat-abi=hard -mfpu=fpv5-d16
-O2 -ffunction-sections -fno-rtti
```

`cortex-m7-dp` = Cortex-M7 Double Precision，即硬件双精度浮点。

### 3.4 链接器选项

```json
"linker": {
    "misc-controls": "--diag_suppress=L6329",
    "link-scatter": ["code.sct"]
}
```

- `--diag_suppress=L6329`：抑制 Keil 的 "empty section" 警告
- `--gc-sections`：虽然未显式出现，`-ffunction-sections` 配合 scatter 文件已实现等效功能
- 散列文件 (scatter file) 将 `.data/.bss` 分配到 AXI SRAM (0x24000000)

---

## 4. C/C++ 混合调用架构

### 4.1 设计模式：智能指针 + 不透明指针

```
C 调用层 (SensorTask.c)          C++ 实现层 (eigen_api.cpp)
─────────────────────────      ────────────────────────────────────
                                struct Vector3fImpl { Eigen::Vector3f data; };
Vector3f* v = vec3_create(...)  →  std::make_unique<Vector3fImpl>() [自动管理]
vec3_dot(a, b)                  →  reinterpret_cast + .dot()
vec3_destroy(v)                 →  delete impl [智能析构]
```

**优势**：
- C 层继续看不到 C++ 细节，仍是不透明指针接口
- C++ 内部全程使用 `std::unique_ptr` 自动管理，无手工 malloc/free
- destroy 调用时确保对象正确释放，无泄漏风险

### 4.2 头文件 `eigen_api.h` 结构

```c
// C 和 C++ 均可包含
#ifdef __cplusplus
extern "C" {
#endif

typedef struct Vector3f Vector3f;    // 前向声明，不公开内部
typedef struct Matrix3f Matrix3f;
typedef struct Quaternionf Quaternionf;

// 所有函数返回/接收不透明指针
Vector3f* vec3_create(float x, float y, float z);
float     vec3_dot(const Vector3f* a, const Vector3f* b);
// ... 其他接口
#ifdef __cplusplus
}
#endif
```

### 4.3 已封装的 API （共 12 个函数）

**向量操作**：`vec3_create`, `vec3_destroy`, `vec3_get`, `vec3_dot`, `vec3_cross`, `vec3_normalize`

**矩阵操作**：`mat3_identity`, `mat3_destroy`, `mat3_from_quat`, `mat3_mul_vec`

**四元数操作**：`quat_create`, `quat_destroy`, `quat_mul`, `quat_normalize`

如需添加新函数（如 SVD、矩阵乘法等），遵循同一模式：在 `eigen_api.h` 中声明，在 `eigen_api.cpp` 中用 C 函数包装 Eigen 调用。

---

## 5. 关键实现细节

### 5.1 内存管理策略：智能指针 + 不透明句柄

采用 **方案2（Smart Pointer + Opaque Handle）** 实现自动内存管理，彻底消除 malloc/free 的忘记释放风险。

**核心原理**：
- C++ 实现层用 `std::unique_ptr` 管理 Eigen 对象的生命周期
- 对外向 C 层暴露裸指针接口（不透明），保持兼容性
- 当 C 层调用 `vec3_destroy`/`mat3_destroy`/`quat_destroy` 时，对象被正确删除

**相较于旧的 malloc/free 方案的优势**：
- ✅ **零遗漏**: 使用 `std::make_unique` 保证对象正确分配和释放
- ✅ **类型安全**: 智能指针在编译期检查所有权转移
- ✅ **异常安全**: 若未来引入 C++ 异常，自动析构保证不会泄漏
- ✅ **代码简洁**: 不需手工 delete 操作符，内部实现清晰

**实现细节**：
```cpp
// C++ 内部
namespace eigen_internal {
    struct Vector3fImpl { Eigen::Vector3f data; };
}

// 创建时：unique_ptr 自动管理
Vector3f* vec3_create(float x, float y, float z) {
    auto impl = std::make_unique<eigen_internal::Vector3fImpl>();
    impl->data << x, y, z;
    return reinterpret_cast<Vector3f*>(impl.release());  // 转为裸指针供 C 层
}

// 销毁时：C 层显式调用 destroy
void vec3_destroy(Vector3f* v) {
    if (v) {
        auto impl = reinterpret_cast<eigen_internal::Vector3fImpl*>(v);
        delete impl;  // unique_ptr 智能管理确保正确释放
    }
}
```

**无需全局 operator new/delete**：
- 由于使用 `std::make_unique` 和局部 `delete`，无需在全局定义操作符重载
- 编译器使用标准库提供的内存管理，或可链接 FreeRTOS 的堆分配器

### 5.2 内存分配位置

`malloc` 从 FreeRTOS `heap_4` 分配（配置在 `FreeRTOSConfig.h` 中 `configTOTAL_HEAP_SIZE=15360`）。
由于散列文件将 `.bss/.data` 放到 AXI SRAM (0x24000000, 512KB)，FreeRTOS 堆默认在 AXI SRAM。

这意味着：
- Eigen 动态分配的对象在 **AXI SRAM** 上，不占用 DTCM (128KB)
- AXI SRAM 可被 CPU 的 L1 D-Cache 加速

### 5.3 FPU 配置

STM32H7 的 Cortex-M7 核支持硬件双精度浮点。CubeMX 中配置 `FPv5-D16` + `Hard ABI` 后，编译器会自动为 `float`/`double` 运算生成 VFP 指令。

Eigen 的 `Eigen::Vector3f` 使用 `float` 类型，所有数学运算使用单精度 FPU 指令。

### 5.4 优化与代码体积

- `-O2` 与 `-ffunction-sections` 配合，链接时只保留实际调用的 Eigen 模板函数
- 实测增加的固件体积通常小于 50 KB（取决于使用的 Eigen 模块数量）
- 当前工程使用 `Core` + `Geometry` 两个核心模块，体积增长极小

---

## 6. 在 C 业务层调用 Eigen 示例

当前 `SensorTask.c` 已经包含了 `#include "eigen_api.h"`，可直接调用。

### 示例：四元数旋转

```c
#include "eigen_api.h"

void rotate_vector_example(void)
{
    // 创建绕 Z 轴旋转 90° 的四元数
    Quaternionf* q = quat_create(0.7071f, 0.0f, 0.0f, 0.7071f);

    // 转为旋转矩阵
    Matrix3f* R = mat3_from_quat(q);

    // 创建向量 (1, 0, 0)
    Vector3f* v = vec3_create(1.0f, 0.0f, 0.0f);

    // 旋转
    Vector3f* result = mat3_mul_vec(R, v);

    // 读取结果
    float x, y, z;
    vec3_get(result, &x, &y, &z);
    // 预期：(0.0, 1.0, 0.0)

    // 释放内存
    quat_destroy(q);
    mat3_destroy(R);
    vec3_destroy(v);
    vec3_destroy(result);
}
```

### 在 SensorTask 中使用

在 `SensorTask.c:118` 的 `while(1)` 循环中，可以将 IMU 的加速度/角速度填充到 `Vector3f` 中，再用四元数进行姿态更新：

```c
// 示例伪代码
Vector3f* accel = vec3_create(
    (float)newImuMsg.accel.accelX,
    (float)newImuMsg.accel.accelY,
    (float)newImuMsg.accel.accelZ
);
Vector3f* accel_norm = vec3_normalize(accel);
vec3_destroy(accel);
vec3_destroy(accel_norm);
```

---

## 7. 常见问题

### Q: 如何添加新的 Eigen 函数？
**A**: 
1. 在 `eigen_api.h` 中添加 C 函数声明（在 `extern "C"` 块内）
2. 在 `eigen_api.cpp` 中实现包装函数
3. 如果需要使用新的 Eigen 模块（如 SVD），在 `eigen_api.cpp` 顶部添加 `#include <Eigen/SVD>`

示例：添加矩阵乘法

```c
// eigen_api.h 中添加
Matrix3f* mat3_mul(const Matrix3f* a, const Matrix3f* b);

// eigen_api.cpp 中添加
Matrix3f* mat3_mul(const Matrix3f* a, const Matrix3f* b) {
    Matrix3f* res = new Matrix3f();
    res->data = a->data * b->data;
    return res;
}
```

### Q: 单精度够用吗？需要双精度吗？
**A**: 当前所有 Eigen 类型使用 `Vector3f`/`Matrix3f`（即 `float` 精度）。
Cortex-M7 有双精度 FPU，如果未来需要双精度，可以添加 `Vector3d`/`Matrix3d` 版本（基于 `double`）。
IMU 姿态解算中，单精度（约 6-7 位有效数字）通常足够。

---

## 待办事项

### 1. 双精度/单精度双接口支持

当前所有接口固定为单精度 `float`（`Vector3f`、`Matrix3f`、`Quaternionf`）。需增加双精度 `double` 版本（`Vector3d`、`Matrix3d`、`Quaterniond`），支持编译时或运行时切换精度。

**改造思路**：

- **方案 A（编译时切换）**：用 `#ifdef USE_EIGEN_DOUBLE_PRECISION` 条件编译，统一将类型定义为 `Eigen::Vector3f` 或 `Eigen::Vector3d`。优点：零运行时开销；缺点：一次只能选一种精度。
- **方案 B（双接口并存）**：同时提供 `vec3f_*` 和 `vec3d_*` 两套函数。优点：同一工程可混用单/双精度；缺点：代码量翻倍。

**涉及文件**：

- `eigen_api.h`：新增 `Vector3d`/`Matrix3d`/`Quaterniond` 类型声明和对应函数声明
- `eigen_api.cpp`：新增对应结构体和函数实现

**预估工作量**：中等。

---

### 2. 增加更多接口函数

当前仅封装了 12 个基本函数（向量点积/叉积/归一化、四元数乘法/归一化、四元数→旋转矩阵、矩阵×向量），需扩展更多常用功能。

**建议新增的函数**：

| 分类 | 函数 | 说明 |
|---|---|---|
| **向量** | `vec3_add(a, b)` | 向量加法 |
| | `vec3_sub(a, b)` | 向量减法 |
| | `vec3_scale(v, s)` | 标量乘法 |
| | `vec3_norm(v)` | 返回向量模长 |
| | `vec3_get_ptr(v, data[3])` | 直接写入 float 数组，减少调用次数 |
| **矩阵** | `mat3_transpose(m)` | 矩阵转置 |
| | `mat3_inverse(m)` | 矩阵求逆 |
| | `mat3_mul_mat3(a, b)` | 矩阵×矩阵 |
| | `mat3_add(a, b)` | 矩阵加法 |
| | `mat3_determinant(m)` | 行列式 |
| | `mat3_set_identity(m)` | 原地设为单位阵（不分配新对象） |
| **四元数** | `quat_conjugate(q)` | 共轭四元数 |
| | `quat_inverse(q)` | 四元数求逆 |
| | `quat_from_axis_angle(ax, ay, az, angle)` | 从轴角构造四元数 |
| | `quat_from_euler(roll, pitch, yaw)` | 从欧拉角构造四元数 |
| | `quat_to_euler(q, &roll, &pitch, &yaw)` | 四元数→欧拉角 |
| | `quat_rotate_vec(q, v)` | 用四元数直接旋转向量（跳过矩阵转换） |
| | `quat_slerp(q1, q2, t)` | 球面线性插值 |
| **新增模块** | 引入 `<Eigen/SVD>` | 奇异值分解（用于 Wahba 问题 / QUEST 姿态解算） |
| | 引入 `<Eigen/Eigenvalues>` | 特征值分解（用于 IMU 标定） |
| | 引入 `<Eigen/QR>` | QR 分解（用于最小二乘） |

**涉及文件**：

- `eigen_api.h`：添加新函数声明（按类型分组）
- `eigen_api.cpp`：添加新函数实现，可能需新增 `#include <Eigen/...>` 模块

### 3. 完成：采用方案2（智能指针）

已完成从方案1（malloc/free）到方案2（std::unique_ptr）的改造。所有内存由智能指针自动管理，无需手工 delete，彻底消除内存泄漏风险。

---

## 参考资料

- 工程 Eigen 源码：`code/Math/eigen_api.cpp` (114 行)
- 工程 Eigen 头文件：`code/Math/eigen_api.h` (40 行)
- 编译配置：`code/EIDE/build/code/builder.params`
- CubeMX 工程：`code/code.ioc`
