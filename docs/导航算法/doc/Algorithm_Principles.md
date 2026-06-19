# GPS/SINS 组合导航系统算法原理文档

> 参考来源：南京航空航天大学导航研究中心 熊智 编制  
> 原始 MATLAB 源码：`m_sins_gps.m`（主程序）, `kalm_gps.m`（卡尔曼滤波）, 等

---

## 目录

1. [系统概述](#1-系统概述)
2. [坐标系定义](#2-坐标系定义)
3. [地球参数与常数](#3-地球参数与常数)
4. [捷联惯导力学编排](#4-捷联惯导力学编排)
   - [4.1 姿态更新（四元数·双子样等效旋转矢量修正）](#41-姿态更新)
   - [4.2 速度更新](#42-速度更新)
   - [4.3 位置更新](#43-位置更新)
5. [初始对准（粗对准）](#5-初始对准粗对准)
6. [18 维卡尔曼滤波器](#6-18维卡尔曼滤波器)
   - [6.1 误差状态向量](#61-误差状态向量)
   - [6.2 系统状态方程（连续时间）](#62-系统状态方程连续时间)
   - [6.3 状态转移矩阵 φ_{k,k-1} 离散化](#63-状态转移矩阵离散化)
   - [6.4 噪声驱动矩阵 Γ 离散化](#64-噪声驱动矩阵离散化)
   - [6.5 系统噪声阵 Q](#65-系统噪声阵)
7. [量测模型](#7-量测模型)
   - [7.1 GPS 位置量测](#71-gps-位置量测)
   - [7.2 GPS 速度量测](#72-gps-速度量测)
   - [7.3 侧向速度约束（Lateral Velocity Constraint）](#73-侧向速度约束)
   - [7.4 量测矩阵 H 总成](#74-量测矩阵-h-总成)
8. [卡尔曼滤波递推方程](#8-卡尔曼滤波递推方程)
9. [闭环反馈校正](#9-闭环反馈校正)
10. [零速校正（ZUPT）](#10-零速校正zupt)
11. [独立侧向速度约束卡尔曼滤波器](#11-独立侧向速度约束卡尔曼滤波器)
12. [ECEF 到 ENU 坐标转换](#12-ecef-到-enu-坐标转换)
13. [数据流程总图](#13-数据流程总图)
14. [完整数据计算流程（公式级总结）](#14-完整数据计算流程公式级总结)
    - [14.1 初始化阶段](#141-初始化阶段)
    - [14.2 惯性导航递推循环（100Hz）](#142-惯性导航递推循环100-hz-delta-t--001s)
    - [14.3 卡尔曼滤波融合（2Hz）](#143-卡尔曼滤波融合2-hz-t_d--05s)
    - [14.4 数据流数学表达式总汇](#144-数据流数学表达式总汇)

---

## 1. 系统概述

本系统实现 **GPS/SINS 松组合**（Loosely Coupled）导航方案，使用 **18 维误差状态卡尔曼滤波器**进行数据融合，并采用 **闭环反馈校正**机制。辅助约束包括：

- **侧向速度约束（Lateral Velocity Constraint）**：假设载体无侧滑，横侧向速度为零 `Vx^b = 0`
- **零速校正（ZUPT）**：载体静止时，速度为零作为量测

系统输入：

| 数据 | 来源 | 频率 |
|------|------|------|
| 陀螺仪角速率 Wibb | IMU | 100 Hz (T=0.01s) |
| 加速度计比力 Fb | IMU | 100 Hz |
| GPS 位置/速度 | GPS 接收机 | 2 Hz (T_M=0.5s 离散周期) |
| 航向参考 | 航向传感器/轨迹真值 | 100 Hz |

核心架构：

```
IMU(100Hz) → 姿态更新 → 速度更新 → 位置更新 → 导航解
              ↑                              |
              |    反馈校正 (每0.5s)           |
              +——— 卡尔曼滤波 ←—— GPS量测(2Hz) |
              |                              |
              +—— 天向陀螺+加计随机常数修正 ———|
```

参考源码文件对应关系：

| 功能模块 | MATLAB 文件 |
|----------|-------------|
| 主程序/调度 | `m_sins_gps.m` |
| 姿态更新 | `atti_cal_cq_modi.m` |
| 速度更新 | `velo_cal.m` |
| 位置更新 | `posi_cal.m` |
| 粗对准 | `align_cal.m` |
| 18态卡尔曼滤波（GPS组合） | `kalm_gps.m` |
| 卡尔曼滤波初始化 | `kalm_gps_init.m` |
| 卡尔曼反馈校正 | `kalm_modi.m` |
| 侧向速度约束滤波 | `kalm_velox.m` |
| 零速校正滤波 | `zero_velocity.m` |
| 坐标转换 | `ecef_to_enu.m` |

---

## 2. 坐标系定义

### 2.1 导航坐标系（n系：N-E-U 东北天地理坐标系）

- X 轴（N）：指向地理北
- Y 轴（E）：指向地理东  
- Z 轴（U）：沿当地垂线指向天

### 2.2 载体坐标系（b系：右-前-上 RFU）

- X 轴（右）：沿载体横轴向右
- Y 轴（前）：沿载体纵轴向前（机头方向）
- Z 轴（上）：垂直载平面向上

### 2.3 姿态角定义（Z→X→Y 旋转顺序）

以载体坐标系 b 到导航坐标系 n 的方向余弦矩阵 $C_b^n$ 为例：

$$
C_b^n = \begin{bmatrix}
\cos r \cos\psi + \sin r \sin\theta \sin\psi & -\cos r \sin\psi + \sin r \sin\theta \cos\psi & -\sin r \cos\theta \\
\cos\theta \sin\psi & \cos\theta \cos\psi & \sin\theta \\
\sin r \cos\psi - \cos r \sin\theta \sin\psi & -\sin r \sin\psi - \cos r \sin\theta \cos\psi & \cos r \cos\theta
\end{bmatrix}
$$

其中 $r$ = roll（横滚角）, $\theta$ = pitch（俯仰角）, $\psi$ = head（航向角）, 单位弧度。

**注意**：MATLAB 代码中使用的 `Cbn` 实际是 $C_n^b$（n系到b系），即 $C_b^n$ 的转置：

$$
C_n^b = (C_b^n)^T
$$

---

## 3. 地球参数与常数

| 符号 | 数值 | 含义 | 代码位置 |
|------|------|------|----------|
| R_e | 6378137.0 m | 地球长半轴 | `kalm_gps.m:22` |
| f | 1/298.257 | 地球扁率 | `kalm_gps.m:23` |
| ω_{ie} | 7.292115147×10^{-5} rad/s | 地球自转角速率 | `kalm_gps.m:24` |
| g | 9.7803698 m/s² | 重力加速度（当地） | `kalm_gps.m:25` |
| π | 3.14159265359 | 圆周率 | — |

### 3.1 子午圈/卯酉圈曲率半径

$$
R_M = R_e(1 - 2f + 3f \cdot \sin^2 L)
$$
$$
R_N = R_e(1 + f \cdot \sin^2 L)
$$

> 参考 `kalm_gps.m:31-32`

### 3.2 导航系下地球自转角速度分量

$$
\omega_{ie}^n = \begin{bmatrix} 0 \\ \omega_{ie} \cos L \\ \omega_{ie} \sin L \end{bmatrix}
$$

### 3.3 导航系相对于地球的角速度分量（转移速率）

$$
\omega_{en}^n = \begin{bmatrix} -\dfrac{V_n}{R_M + h} \\ \dfrac{V_e}{R_N + h} \\ \dfrac{V_e}{R_N + h} \tan L \end{bmatrix}
$$

> 参考 `atti_cal_cq_modi.m:42-43`, `velo_cal.m:43-44`

---

## 4. 捷联惯导力学编排

### 4.1 姿态更新

> 参考源码：`atti_cal_cq_modi.m`

#### 4.1.1 载体角速率计算

$$
\omega_{nb}^b = \omega_{ib}^b - C_n^b \cdot (\omega_{ie}^n + \omega_{en}^n)
$$

其中 $\omega_{ib}^b = Wibb$（陀螺仪输出），单位 deg/s 转换为 rad/s：

$$
\omega_{nb}^b(\text{rad}) = Wibb(\text{deg/s}) \times \frac{\pi}{180} - C_n^b \times (\omega_{ie}^n + \omega_{en}^n)
$$

> 参考 `atti_cal_cq_modi.m:66`

#### 4.1.2 四元数姿态表示

由欧拉角（Z→X→Y 旋转顺序）计算初始四元数：

$$
\begin{aligned}
q_0 &= \cos\frac{\psi}{2}\cos\frac{\theta}{2}\cos\frac{\gamma}{2} + \sin\frac{\psi}{2}\sin\frac{\theta}{2}\sin\frac{\gamma}{2} \\
q_1 &= \cos\frac{\psi}{2}\sin\frac{\theta}{2}\cos\frac{\gamma}{2} + \sin\frac{\psi}{2}\cos\frac{\theta}{2}\sin\frac{\gamma}{2} \\
q_2 &= \cos\frac{\psi}{2}\cos\frac{\theta}{2}\sin\frac{\gamma}{2} - \sin\frac{\psi}{2}\sin\frac{\theta}{2}\cos\frac{\gamma}{2} \\
q_3 &= -\sin\frac{\psi}{2}\cos\frac{\theta}{2}\cos\frac{\gamma}{2} + \cos\frac{\psi}{2}\sin\frac{\theta}{2}\sin\frac{\gamma}{2}
\end{aligned}
$$

> 参考 `atti_cal_cq_modi.m:69-72`

#### 4.1.3 四元数约定与等效旋转矢量多子样误差补偿（双子样算法）

> **四元数约定（JPL 惯例）**：本系统使用 **JPL（Jet Propulsion Laboratory）四元数惯例**，即 `q = [q₀, q₁, q₂, q₃]` 对应的旋转算符定义为 $C_n^b = q \otimes v \otimes q^{-1}$。与 Eigen 默认的 Hamiltonian 惯例（$C_b^n$ 为旋转输出）不同，JPL 惯例直接将四元数映射为 $C_n^b$（导航系→载体系的方向余弦矩阵）。
>
> **关键区别**：
> - **Hamiltonian（Eigen 默认）**：`q.toRotationMatrix()` 返回 $C_b^n$（载体系→导航系），DCM 元素 $C(1,0) = 2xy + 2wz$
> - **JPL（本系统/MATLAB 使用）**：$C_n^b$（导航系→载体系），DCM 元素 $C(2,1) = 2xy - 2wz$
>
> ⚠️ **必须使用自定义 `QuatToDcmNb()` 函数**提取 $C_n^b$，**严禁使用** `q.toRotationMatrix()`（其输出按 Hamiltonian 惯例）。混用两种惯例是导致航向角振荡/摆动 bug 的根本原因。详见 [5.4.4 节](#544-四元数惯例关键说明-jpl-vs-hamiltonian)。

> **说明**：原 MATLAB 代码使用单子样算法（系数 1/12），本实现升级为**双子样（Two-Sample）旋转矢量优化算法**，系数为 2/3。

**角增量**（连续两步）：

设第 $n$ 步和第 $n+1$ 步的角增量分别为：

$$
\Delta\theta_1 = \omega_{nb}^b(n) \times T, \qquad \Delta\theta_2 = \omega_{nb}^b(n+1) \times T
$$

**双子样等效旋转矢量**：

将两步的角增量合并，并进行圆锥误差（coning）补偿：

$$
\phi(n) = \Delta\theta_1 + \Delta\theta_2 + \frac{2}{3} \left[ \Delta\theta_1 \times \Delta\theta_2 \right]
$$

**系数推导**：双子样算法的非交换性误差补偿系数取 $\frac{2}{3}$，该值由经典圆锥运动下的漂移误差最小化推导得出（参见 Miller, R.B., "A New Strapdown Attitude Algorithm", Journal of Guidance, 1983）。

**更新频率**：双子样算法每两步 IMU 数据（$2T$）执行一次姿态更新，即姿态更新频率为 50 Hz（IMU 采样频率保持 100 Hz）。速度与位置更新仍保持 100 Hz。

**四元数更新方程**：

$$
q(t+2T) = \left[ \cos\frac{\phi_0}{2} \cdot I + \frac{\sin(\phi_0/2)}{\phi_0} \cdot \Omega(\phi) \right] \cdot q(t)
$$

其中 $\phi_0 = |\phi|$，$\Omega(\phi)$ 为旋转矢量 $\phi$ 的反对称矩阵：

$$
\Omega(\phi) = \begin{bmatrix}
0 & -\phi_x & -\phi_y & -\phi_z \\
\phi_x & 0 & \phi_z & -\phi_y \\
\phi_y & -\phi_z & 0 & \phi_x \\
\phi_z & \phi_y & -\phi_x & 0
\end{bmatrix}
$$

**算法精度对比**：

| 算法 | 补偿系数 | 圆锥漂移量级 | 适用场景 |
|------|---------|------------|----------|
| 单子样（原始 MATLAB） | $1/12$ | $O(\alpha^2 \Omega T)$ | 低动态 |
| 双子样（本实现） | $2/3$ | $O(\alpha^2 \Omega^3 T^3)$ | 中高动态 |

> 参考 `atti_cal_cq_modi.m:74-93`（原始单子样），双子样推导见 Miller (1983)

#### 4.1.4 四元数归一化

$$
q_i = \frac{q_i'}{\sqrt{q_0'^2 + q_1'^2 + q_2'^2 + q_3'^2}}
$$

> 参考 `atti_cal_cq_modi.m:98-101`

#### 4.1.5 由四元数提取姿态矩阵

$$
C_n^b = \begin{bmatrix}
q_1^2+q_0^2-q_3^2-q_2^2 & 2(q_1q_2+q_0q_3) & 2(q_1q_3-q_0q_2) \\
2(q_1q_2-q_0q_3) & q_2^2-q_3^2+q_0^2-q_1^2 & 2(q_2q_3+q_0q_1) \\
2(q_1q_3+q_0q_2) & 2(q_2q_3-q_0q_1) & q_3^2-q_2^2-q_1^2+q_0^2
\end{bmatrix}
$$

> 参考 `atti_cal_cq_modi.m:104-106`

#### 4.1.5附 四元数惯例对 DCM 提取的影响

JPL 与 Hamiltonian 惯例的 DCM 提取公式不同，混用会导致**符号错误**：

| DCM 元素 | JPL 表达式（本系统使用） | Hamiltonian 表达式（Eigen 默认） |
|----------|------------------------|-------------------------------|
| $C(2,1)$ | $2(q_1q_2 - q_0q_3)$ | $2(q_1q_2 + q_0q_3)$ |
| $C(0,2)$ | $2(q_1q_3 + q_0q_2)$ | $2(q_1q_3 - q_0q_2)$ |
| $C(1,0)$ | $2(q_1q_2 + q_0q_3)$ | $2(q_1q_2 - q_0q_3)$ |

核心差异：具有因子 $q_0 q_k$ 的非对角元素**符号相反**。若错误使用 `q.toRotationMatrix()`（Hamiltonian），会导致 $C_n^b$ 中 6 个非对角元素符号错误，进而使 `atan2` 提取的欧拉角产生 180° 跳变或持续振荡。自定义 `QuatToDcmNb()` 的实现已在 [CPP_Architecture_Design.md 5.4.4 节](CPP_Architecture_Design.md#544-四元数惯例关键说明-jpl-vs-hamiltonian) 中详细说明。

#### 4.1.6 由姿态矩阵提取欧拉角

$$
\begin{aligned}
\text{roll}  &= \arctan2(-C(1,3), \; C(3,3)) \\
\text{pitch} &= \arctan2(C(2,3), \; \sqrt{C(2,1)^2 + C(2,2)^2}) \\
\text{head}   &= \arctan2(C(2,1), \; C(2,2))
\end{aligned}
$$

并进行象限判断（弧度→度）：
- 若 $C(2,2) < 0$，则 $\text{head} += 180°$
- 若 $C(2,1) < 0$ 且 $C(2,2) \ge 0$，则 $\text{head} += 360°$

> 参考 `atti_cal_cq_modi.m:111-133`

### 4.2 速度更新

> 参考源码：`velo_cal.m`

#### 4.2.1 比力投影

$$
F^n = (C_n^b)^T \cdot F^b
$$

其中 $F^b$ 为加速度计输出（单位 m/s²）。

#### 4.2.2 速度微分方程（一阶 Runge-Kutta / 欧拉积分）

$$
V_{en}(t+T) = V_{en}(t) + T \cdot \left[ F^n - (2\omega_{ie}^n + \omega_{en}^n) \times V_{en} + \begin{bmatrix} 0 \\ 0 \\ -g \end{bmatrix} \right]
$$

展开分量形式：

$$
\begin{aligned}
\dot{V}_e &= F_x^n + \left(2\omega_{ie}\sin L + \frac{V_e}{R_N+h}\tan L\right) V_n - \left(2\omega_{ie}\cos L + \frac{V_e}{R_N+h}\right) V_u \\
\dot{V}_n &= F_y^n - \left(2\omega_{ie}\sin L + \frac{V_e}{R_N+h}\tan L\right) V_e - \frac{V_n V_u}{R_M+h} \\
\dot{V}_u &= F_z^n + \left(2\omega_{ie}\cos L + \frac{V_e}{R_N+h}\right) V_e + \frac{V_n^2}{R_M+h} - g
\end{aligned}
$$

> 参考 `velo_cal.m:46-47`

### 4.3 位置更新

> 参考源码：`posi_cal.m`

$$
\begin{aligned}
h(t+T) &= h(t) + T \cdot V_u \\
L(t+T) &= L(t) + T \cdot \frac{V_n}{R_M + h} \\
\lambda(t+T) &= \lambda(t) + T \cdot \frac{V_e}{(R_N + h) \cos L}
\end{aligned}
$$

输出：经度 $\lambda$（度）、纬度 $L$（度）、高度 $h$（米）。

> 参考 `posi_cal.m:30-36`

---

## 5. 初始对准（粗对准）

> 参考源码：`align_cal.m`

**原理**：利用重力矢量 $g^n$ 和地球自转角速度矢量 $\omega_{ie}^n$ 在 n系和 b系的分量，通过双矢量定姿法求解姿态矩阵。

步骤：
1. 构建 n系下的参考矢量组：
   $$
   G^n = \begin{bmatrix} 0 \\ 0 \\ g \end{bmatrix}, \quad
   \omega_{ie}^n = \begin{bmatrix} 0 \\ \omega_{ie}\cos L \\ \omega_{ie}\sin L \end{bmatrix}, \quad
   G^n \times \omega_{ie}^n
   $$

2. 获取 b系下的量测矢量组（陀螺输出 deg/s 转 rad/s, 加速度计输出 Fb）：
   $$
   \omega_{ib}^b = Wibb \times \pi/180, \quad F^b, \quad \omega_{ib}^b \times F^b
   $$

3. 姿态矩阵求解（双矢量 TRIAD 算法）：
   $$
   C_n^b = \begin{bmatrix} F^b & \omega_{ib}^b & F^b \times \omega_{ib}^b \end{bmatrix} \cdot \begin{bmatrix} G^n & \omega_{ie}^n & G^n \times \omega_{ie}^n \end{bmatrix}^{-1}
   $$

4. 由 $C_n^b$ 提取欧拉角（同 4.1.6 节）。

> 参考 `align_cal.m:23-34`  
> 注：MATLAB 主程序中该对准函数被注释，实际使用已知姿态初值。

---

## 6. 18维卡尔曼滤波器

> 参考源码：`kalm_gps.m`, `kalm_gps_init.m`, `zero_velocity.m`

### 6.1 误差状态向量

| 索引 | 符号 | 含义 | 单位 |
|------|------|------|------|
| X(1) | φ_E | 东向平台失准角 | rad |
| X(2) | φ_N | 北向平台失准角 | rad |
| X(3) | φ_U | 天向平台失准角 | rad |
| X(4) | δV_e | 东向速度误差 | m/s |
| X(5) | δV_n | 北向速度误差 | m/s |
| X(6) | δV_u | 天向速度误差 | m/s |
| X(7) | δL | 纬度误差 | rad |
| X(8) | δλ | 经度误差 | rad |
| X(9) | δh | 高度误差 | m |
| X(10) | ε_bx | 陀螺 X 轴随机常数漂移 | rad/s |
| X(11) | ε_by | 陀螺 Y 轴随机常数漂移 | rad/s |
| X(12) | ε_bz | 陀螺 Z 轴随机常数漂移 | rad/s |
| X(13) | ε_rx | 陀螺 X 轴一阶马尔可夫过程 | rad/s |
| X(14) | ε_ry | 陀螺 Y 轴一阶马尔可夫过程 | rad/s |
| X(15) | ε_rz | 陀螺 Z 轴一阶马尔可夫过程 | rad/s |
| X(16) | ∇_x | 加速度计 X 轴一阶马尔可夫偏置 | m/s² |
| X(17) | ∇_y | 加速度计 Y 轴一阶马尔可夫偏置 | m/s² |
| X(18) | ∇_z | 加速度计 Z 轴一阶马尔可夫偏置 | m/s² |

### 6.2 系统状态方程（连续时间）

$$
\dot{X}(t) = F(t) \cdot X(t) + G(t) \cdot W(t)
$$

#### 6.2.1 9×9 INS 误差动力学矩阵 $F_N$

**平台失准角误差方程（φ角方程）**：

$$
\dot{\varphi} = -\omega_{in}^n \times \varphi + \delta\omega_{in}^n - C_b^n \cdot \delta\varepsilon^b
$$

展开为 F_N 矩阵元素（`kalm_gps.m:46-78`, `zero_velocity.m:46-78`）：

| 行 | 列 | 值 |
|----|-----|-----|
| 1 | 2 | ω_{ie}·sinL + V_e/(R_N+h)·tan L |
| 1 | 3 | -(ω_{ie}·cosL + V_e/(R_N+h)) |
| 1 | 5 | -1/(R_M+h) |
| 2 | 1 | -(ω_{ie}·sinL + V_e/(R_N+h)·tan L) |
| 2 | 3 | -V_n/(R_M+h) |
| 2 | 4 | 1/(R_N+h) |
| 2 | 7 | -ω_{ie}·sinL |
| 3 | 1 | ω_{ie}·cosL + V_e/(R_N+h) |
| 3 | 2 | V_n/(R_M+h) |
| 3 | 4 | tan L/(R_N+h) |
| 3 | 7 | ω_{ie}·cosL + V_e/(R_N+h)·sec²L |

**速度误差方程**：

$$
\delta\dot{V} = f^n \times \varphi + V^n \times (2\delta\omega_{ie}^n + \delta\omega_{en}^n) - (2\omega_{ie}^n + \omega_{en}^n) \times \delta V^n + C_b^n \cdot \hat{\nabla}^b
$$

展开为 F_N 元素（行 4-6）：

| 行 | 列 | 值 |
|----|-----|-----|
| 4 | 2 | -F_u (由 `-F_n(3,1)` = `-F_z^n`) |
| 4 | 3 | F_n (由 `F_n(2,1)` = `-F_n(1,2)` 即 `-(ω_{ie}·sinL+...)`) |
| 4 | 4 | V_n·tanL/(R_M+h) - V_u/(R_M+h) |
| 4 | 5 | 2ω_{ie}·sinL + V_e·tanL/(R_N+h) |
| 4 | 6 | -(2ω_{ie}·cosL + V_e/(R_N+h)) |
| 4 | 7 | 2ω_{ie}·cosL·V_n + V_e·V_n·sec²L/(R_N+h) + 2ω_{ie}·sinL·V_u |
| 5 | 1 | F_u (= F_n(3,1)) |
| 5 | 3 | -0 (= -F_n(1,1)) |
| 5 | 4 | -2(ω_{ie}·sinL + V_e·tanL/(R_N+h)) |
| 5 | 5 | -V_u/(R_M+h) |
| 5 | 6 | -V_n/(R_M+h) |
| 5 | 7 | -(2ω_{ie}·cosL + V_e·sec²L/(R_N+h)) · V_e |
| 6 | 1 | -F_n(2,1) |
| 6 | 2 | F_n(1,1) = 0 |
| 6 | 4 | 2(ω_{ie}·cosL + V_e/(R_N+h)) |
| 6 | 5 | 2V_n/(R_M+h) |
| 6 | 7 | -2V_e·ω_{ie}·sinL |

**位置误差方程**：

$$
\begin{aligned}
\delta\dot{L} &= \frac{\delta V_n}{R_M + h} \\
\delta\dot{\lambda} &= \frac{\delta V_e \sec L}{R_N + h} + \frac{V_e \sec L \tan L}{R_N + h} \cdot \delta L \\
\delta\dot{h} &= \delta V_u
\end{aligned}
$$

展开为 F_N 元素（行 7-9）：

| 行 | 列 | 值 |
|----|-----|-----|
| 7 | 5 | 1/(R_M+h) |
| 8 | 4 | secL/(R_N+h) |
| 8 | 7 | V_e·secL·tanL/(R_N+h) |
| 9 | 6 | 1 |

**特别注意**：MATLAB 代码中 `FN(7,*)` 对应纬度误差 `δL`（行7），`FN(8,*)` 对应经度误差 `δλ`（行8），`FN(9,*)` 对应高度误差 `δh`（行9）。这与常见文献中的顺序相反——通常在 INS/GPS 误差模型中，纬度对应第 7 行，经度对应第 8 行。

> 参考 `kalm_gps.m:46-78`，代码注释 "注意误差模型中先是纬度模型，然后经度模型"

#### 6.2.2 9×9 误差状态到 IMU 误差耦合矩阵 $F_S$

$$
F_S(1:3, 1:6) = \begin{bmatrix} C_n^b & C_n^b \end{bmatrix} \quad \text{# 陀螺误差投影}
$$
$$
F_S(4:6, 7:9) = C_n^b \quad \text{# 加速度计误差投影}
$$
$$
F_S(7:9, 1:9) = 0 \quad \text{# 位置误差不受IMU误差直接影响}
$$

> 参考 `kalm_gps.m:80-82`

#### 6.2.3 9×9 IMU 误差动力学矩阵 $F_M$

陀螺随机常数漂移建模为常值过程 $\dot{\varepsilon}_b = 0$：

$$
F_M(1:3, :) = 0 \quad \text{(随机常数)}
$$

陀螺一阶马尔可夫过程：

$$
\dot{\varepsilon}_r = -\frac{\varepsilon_r}{\tau_g}, \quad F_M(4:6, 4:6) = -\frac{1}{\tau_g} I_{3\times3}, \quad \tau_g = 3600s
$$

加速度计一阶马尔可夫过程：

$$
\dot{\nabla} = -\frac{\nabla}{\tau_a}, \quad F_M(7:9, 7:9) = -\frac{1}{\tau_a} I_{3\times3}, \quad \tau_a = 1800s
$$

> 参考 `kalm_gps.m:84-88`

#### 6.2.4 18×18 完整系统矩阵

$$
F = \begin{bmatrix} F_N(9\times9) & F_S(9\times9) \\ 0(9\times9) & F_M(9\times9) \end{bmatrix}
$$

#### 6.2.5 18×9 噪声驱动矩阵 $G$

$$
G = \begin{bmatrix}
C_n^b(3\times3) & 0(3\times3) & 0(3\times3) \\
0(6\times9) & & \\
0(3\times3) & I(3\times3) & 0(3\times3) \\
0(3\times3) & 0(3\times3) & I(3\times3)
\end{bmatrix}
$$

> 参考 `kalm_gps.m:94-98`

### 6.3 状态转移矩阵离散化

使用 **二阶泰勒展开** 近似：

$$
\Phi_{k,k-1} = I + F \cdot T_D + \frac{1}{2} F^2 \cdot T_D^2
$$

> 参考 `kalm_gps.m:101` — `FL = I + FI*T_D + FI*FI/2.0*T_D*T_D`

### 6.4 噪声驱动矩阵离散化

使用 **三阶泰勒展开** 近似：

$$
\Gamma_{k-1} = \left( I + \frac{1}{2} F \cdot T_D + \frac{1}{6} F^2 \cdot T_D^2 \right) \cdot G \cdot T_D
$$

> 参考 `kalm_gps.m:102` — `GL = (I + FI/2.0*T_D + FI*FI/6.0*T_D*T_D)*GI*T_D`

### 6.5 系统噪声阵

系统噪声向量 W 的方差阵 Q = diag(W²)：

| 分量 | 噪声标准差 | 含义 | 单位 |
|------|-----------|------|------|
| W(1) | 1 / (3600×180/π) | 陀螺 X 随机常数驱动噪声 | rad/s |
| W(2) | 1 / (3600×180/π) | 陀螺 Y 随机常数驱动噪声 | rad/s |
| W(3) | 0.5 / (3600×180/π) | 陀螺 Z 随机常数驱动噪声 | rad/s |
| W(4) | √(2T_D/3600) × 0.1 / (3600×180/π) | 陀螺 X 马尔可夫驱动噪声 | rad/s |
| W(5) | √(2T_D/3600) × 0.1 / (3600×180/π) | 陀螺 Y 马尔可夫驱动噪声 | rad/s |
| W(6) | √(2T_D/3600) × 0.1 / (3600×180/π) | 陀螺 Z 马尔可夫驱动噪声 | rad/s |
| W(7) | √(2T_D/1800) × 0.0001 × g | 加计 X 马尔可夫驱动噪声 | m/s² |
| W(8) | √(2T_D/1800) × 0.0001 × g | 加计 Y 马尔可夫驱动噪声 | m/s² |
| W(9) | √(2T_D/1800) × 0.0001 × g | 加计 Z 马尔可夫驱动噪声 | m/s² |

> 参考 `kalm_gps.m:105-107`

---

## 7. 量测模型

### 7.1 GPS 位置量测

量测值 = SINS位置 - GPS位置（已转换为米单位）：

$$
\begin{aligned}
Z_{pos}(1) &= (L_{sins} - L_{gps}) \times (R_M + h) \\
Z_{pos}(2) &= (\lambda_{sins} - \lambda_{gps}) \times (R_N + h) \times \cos L \\
Z_{pos}(3) &= h_{sins} - h_{gps}
\end{aligned}
$$

> 参考 `kalm_gps.m:133-135`  
> **注意**：代码中 `Yc(1)` 对应纬度差(米), `Yc(2)` 对应经度差(米)，与 $F_N$ 和状态向量中纬度/经度的顺序一致。

位置量测矩阵 $H_{pos}$：

$$
H_{pos} = \begin{bmatrix} 0(3\times6) & \operatorname{diag}(R_M, R_N\cos L, 1) & 0(3\times9) \end{bmatrix}
$$

即位置量测仅与 $\delta L, \delta\lambda, \delta h$ 有关，且需乘以曲率半径转换为米单位。

量测噪声：
$$
V_{pos} = \operatorname{diag}(0.4^2, 0.4^2, 0.1^2) \quad (\text{m}^2)
$$

> 参考 `kalm_gps.m:111-112`

### 7.2 GPS 速度量测

量测值 = SINS速度 - GPS速度：

$$
Z_{vel} = \begin{bmatrix} V_{e\_sins} - V_{e\_gps} \\ V_{n\_sins} - V_{n\_gps} \\ V_{u\_sins} - V_{u\_gps} \end{bmatrix}
$$

速度量测矩阵 $H_{vel}$：

$$
H_{vel} = \begin{bmatrix} 0(3\times3) & I(3\times3) & 0(3\times12) \end{bmatrix}
$$

量测噪声：
$$
V_{vel} = \operatorname{diag}(0.2^2, 0.2^2, 0.2^2) \quad (\text{m}^2/\text{s}^2)
$$

> 参考 `kalm_gps.m:114-116`

### 7.3 侧向速度约束（Lateral Velocity Constraint）

**物理原理**：对于地面车辆或固定翼飞机，假设无侧滑运动，载体横侧向（b 系 X 轴）速度为零。

载体 b 系速度 $V^b = C_n^b \times V_n$：

$$
V^b = C_n^b \times \begin{bmatrix} V_e \\ V_n \\ V_u \end{bmatrix}
$$

侧向速度量测（X 分量 = 0）：

$$
Z_{lat} = V_x^b = C_n^b(1,:) \cdot V_{en} - 0
$$

展开：

$$
V_x^b = [\cos r \cos\psi + \sin r \sin\theta \sin\psi] \cdot V_e + [-\cos r \sin\psi + \sin r \sin\theta \cos\psi] \cdot V_n + [-\sin r \cos\theta] \cdot V_u \approx 0
$$

**简化情况**（$r \approx 0, \theta \approx 0$）：

$$
V_x^b = V_e \cos\psi - V_n \sin\psi \approx 0
$$

> 参考 `kalm_velox.m:17` — `veloX = Ve*cos(head) - Vn*sin(head)`

量测矩阵 $H_{lat}$（1×18向量，仅与失准角 $\varphi_U$ 及速度 $\delta V_e, \delta V_n$ 有关）：

$$
H_{lat}(1, 1) = -V_e \sin\psi - V_n \cos\psi
$$
$$
H_{lat}(1, 2) = \cos\psi
$$
$$
H_{lat}(1, 3) = -\sin\psi
$$

> 参考 `kalm_gps.m:117-119` 和 `kalm_velox.m:93-96`

量测噪声：
$$
V_{lat} = [0.028^2] \; (\text{m}^2/\text{s}^2) \quad \text{在 kalm\_gps 中的值}
$$
$$
V_{lat} = [0.01^2] \; (\text{m}^2/\text{s}^2) \quad \text{在 kalm\_velox 独立滤波器中的值}
$$

### 7.4 量测矩阵 $H$ 总成

在 `kalm_gps.m` 中，量测矩阵为 7 维：

$$
H = \begin{bmatrix} H_{pos}(3\times18) \\ H_{vel}(3\times18) \\ H_{lat}(1\times18) \end{bmatrix}
$$

量测噪声：

$$
R = \operatorname{diag}(0.4^2, 0.4^2, 0.1^2, 0.2^2, 0.2^2, 0.2^2, 0.028^2)
$$

---

## 8. 卡尔曼滤波递推方程

离散卡尔曼滤波标准形式：

### 时间更新（预测）

$$
\hat{X}_{k|k-1} = \Phi_{k,k-1} \cdot \hat{X}_{k-1}
$$
$$
P_{k|k-1} = \Phi_{k,k-1} \cdot P_{k-1} \cdot \Phi_{k,k-1}^T + \Gamma_{k-1} \cdot Q \cdot \Gamma_{k-1}^T
$$

> 参考 `kalm_gps.m:124`

### 量测更新（校正）

$$
K_k = P_{k|k-1} \cdot H^T \cdot (H \cdot P_{k|k-1} \cdot H^T + R)^{-1}
$$
$$
\hat{X}_k = \hat{X}_{k|k-1} + K_k \cdot (Z_k - H \cdot \hat{X}_{k|k-1})
$$
$$
P_k = (I - K_k H) \cdot P_{k|k-1} \cdot (I - K_k H)^T + K_k \cdot R \cdot K_k^T
$$

> 参考 `kalm_gps.m:127-129`  
> 使用 Joseph 形式保证 P 阵的对称正定性。

### 滤波估计精度统计

对 P 对角元素的平方根，转换为物理单位后即为各状态的标准差估计 $X_{err}(1:18)$。

> 参考 `kalm_gps.m:142-163`

---

## 9. 闭环反馈校正

> 参考源码：`kalm_modi.m`

每次量测更新后，将估计的误差状态反馈校正到导航解中，并将误差状态 $X_c$ 置零。

#### 9.1 速度校正

$$
V_e = V_e - X_c(4), \quad V_n = V_n - X_c(5), \quad V_u = V_u - X_c(6)
$$

> 参考 `kalm_modi.m:23-26`

#### 9.2 位置校正（注意位置状态与 $F_N$ 的对应关系）

**状态向量约定**：$X_c(7) = \delta L$（纬度误差），$X_c(8) = \delta\lambda$（经度误差），$X_c(9) = \delta h$（高度误差）。

$$
\lambda = \lambda - X_c(8) \times \frac{180}{\pi}, \quad L = L - X_c(7) \times \frac{180}{\pi}, \quad h = h - X_c(9)
$$

> 参考 `kalm_modi.m:28-31`

#### 9.3 姿态校正（通过失准角构造校正 DCM）

1. 计算当前由姿态角构造的 $C_b^n$（m文件中的 `Cbc`，实际是 $C_n^b$ 的某种形式）
2. 由失准角 $\varphi = [X_c(1), X_c(2), X_c(3)]$ 构造反对称矩阵形式的校正矩阵 $C_c^n$：

   $$
   C_c^n = I - [\varphi\times] = \begin{bmatrix}
   1 & \varphi_U & -\varphi_N \\
   -\varphi_U & 1 & \varphi_E \\
   \varphi_N & -\varphi_E & 1
   \end{bmatrix}
   $$

3. 校正后的姿态矩阵：
   $$
   C_n^b = (C_c^n \cdot C_b^n)^T
   $$

4. 由校正后的 $C_n^b$ 重新提取欧拉角

> 参考 `kalm_modi.m:35-49`

#### 9.4 IMU 误差反馈修正

将估计的 IMU 误差用于实时补偿下一次 INS 更新中的陀螺和加速度计输出：

$$
\begin{aligned}
\text{Gyro\_modi}(i) &= X_c(9+i) + X_c(12+i) \quad (i=1,2,3) \\
\text{Accel\_modi}(i) &= X_c(15+i) \quad (i=1,2,3)
\end{aligned}
$$

在后续 INS 更新中使用：

$$
Wibb_{\text{compensated}} = Wibb - \text{Gyro\_modi}, \quad Fb_{\text{compensated}} = Fb - \text{Acc\_modi}
$$

> 参考 `m_sins_gps.m:229-240` 和 `m_sins_gps.m:189-190`

---

## 10. 零速校正（ZUPT）

> 参考源码：`zero_velocity.m`

**原理**：当载体静止时（`zero_flag == 1`），以 INS 解算的速度作为量测（理论真值为 0）。

### 10.1 量测模型

$$
Z_{zupt} = V_{en\_ins} - 0 = \begin{bmatrix} V_e \\ V_n \\ V_u \end{bmatrix}
$$

量测矩阵（仅与速度误差有关）：

$$
H_{zupt} = \begin{bmatrix} 0(3\times3) & I(3\times3) & 0(3\times12) \end{bmatrix}
$$

量测噪声通常极小：

$$
V_{zupt} = \operatorname{diag}(0.001^2, 0.001^2, 0.001^2) \quad (\text{m}^2/\text{s}^2)
$$

> 参考 `zero_velocity.m:111-112`

### 10.2 与 kalm_gps 的区别

零速校正状态模型与 `kalm_gps.m` 中的 18 态模型结构完全一致（`zero_velocity.m:46-98`），仅在量测部分不同：
- GPS 组合：位置+速度+侧向速度约束（7维量测）
- 零速校正：仅速度量测（3维量测）

---

## 11. 独立侧向速度约束卡尔曼滤波器

> 参考源码：`kalm_velox.m`

这是一个 **简化的 9 维**卡尔曼滤波器，可独立于 GPS 运行，或作为 GPS 组合的辅助观测。

### 11.1 状态向量（9维）

| 索引 | 符号 | 含义 |
|------|------|------|
| 1 | $\delta\psi$ | 航向角误差 |
| 2 | $\delta V_e$ | 东向速度误差 |
| 3 | $\delta V_n$ | 北向速度误差 |
| 4 | $\delta\lambda$ | 经度误差（rad） |
| 5 | $\delta L$ | 纬度误差（rad） |
| 6 | $\varepsilon_z$ | 天向陀螺马尔可夫漂移 |
| 7-8 | $\nabla_x, \nabla_y$ | 水平加速度计马尔可夫偏置 |

### 11.2 系统矩阵（9×9 简化模型）

侧向速度的 INS 误差传播方程（简化为水平通道）：

$$
\dot{V}_x^b = \dot{V}_e\cos\psi - \dot{V}_n\sin\psi + (-V_e\sin\psi - V_n\cos\psi) \cdot \delta\psi
$$

分解到状态空间：

$$
\begin{aligned}
\frac{d}{dt}\delta[V_x^b] &= (-F_x\sin\psi + F_y\cos\psi) \cdot \delta\psi + \cos\psi \cdot \nabla_x + \sin\psi \cdot \nabla_y \\
\frac{d}{dt}\delta[V_e]   &= (-F_x\cos\psi - F_y\sin\psi) \cdot \delta\psi - \sin\psi \cdot \nabla_x + \cos\psi \cdot \nabla_y \\
\delta\dot{\lambda}       &= \frac{\sec L}{R_N} \cdot \delta V_e + \frac{V_e \sec L \tan L}{R_N} \cdot \delta L \\
\delta\dot{L}             &= \frac{\delta V_n}{R_M}
\end{aligned}
$$

> 参考 `kalm_velox.m:22-41`

### 11.3 量测

$$
Z = V_x^b - 0 = V_e\cos\psi - V_n\sin\psi
$$
$$
H(1,1) = -V_e\sin\psi - V_n\cos\psi, \quad H(1,2) = \cos\psi, \quad H(1,3) = -\sin\psi
$$

> 参考 `kalm_velox.m:93-96`

### 11.4 反馈校正

$$
V_e = V_e - X_c(2), \quad V_n = V_n - X_c(3), \quad \psi = \psi - X_c(1) \times \frac{180}{\pi}
$$

> 参考 `m_sins_gps.m:218-222`（被注释的代码）

---

## 12. ECEF 到 ENU 坐标转换

> 参考源码：`ecef_to_enu.m`

将地心地固坐标（ECEF XYZ）转换为以参考点为中心的站心坐标系（ENU）。

**ECEF 坐标计算**（WGS-84 椭球）：

$$
\begin{aligned}
N(\varphi) &= \frac{a}{\sqrt{1 - e^2 \sin^2\varphi}} \\
X &= (N + h) \cos\varphi \cos\lambda \\
Y &= (N + h) \cos\varphi \sin\lambda \\
Z &= \left( N(1-e^2) + h \right) \sin\varphi
\end{aligned}
$$

**ENU 转换**（参考点 $\varphi_0, \lambda_0, h_0$）：

$$
\begin{aligned}
dx &= X - X_0, \quad dy = Y - Y_0, \quad dz = Z - Z_0 \\[4pt]
E &= -\sin\lambda_0 \cdot dx + \cos\lambda_0 \cdot dy \\
N &= -\cos\lambda_0 \sin\varphi_0 \cdot dx - \sin\lambda_0 \sin\varphi_0 \cdot dy + \cos\varphi_0 \cdot dz \\
U &= \cos\lambda_0 \cos\varphi_0 \cdot dx + \sin\lambda_0 \cos\varphi_0 \cdot dy + \sin\varphi_0 \cdot dz
\end{aligned}
$$

> 参考 `ecef_to_enu.m:38-46` 和 `m_sins_gps.m:259-262`

---

## 13. 数据流程总图

```
                        ┌──────────────────┐
                        │   NAVdata.xlsx    │
                        │ IMU + GPS + 真值  │
                        └──────┬───────────┘
                               │
                   ┌───────────┼───────────────┐
                   ▼           ▼               ▼
            ┌──────────┐ ┌──────────┐ ┌──────────────┐
            │ IMU数据  │ │ GPS数据  │ │ 真值轨迹数据  │
            │ Wibb, Fb │ │ posiG,   │ │ Truthdata    │
            │ (100Hz)  │ │ veloG    │ │ (100Hz)      │
            └────┬─────┘ │ (2Hz)    │ └──────┬───────┘
                 │       └────┬─────┘        │
     ┌───────────▼───────────▼──────────────▼──────────┐
     │              m_sins_gps 主循环                   │
     │                                                  │
     │  ┌─────────────────────────────────────────┐     │
     │  │  初始对准（5秒平均）                      │     │
     │  │  Wibb平均 → 零偏估计 / Fb平均 → 零偏估计  │     │
     │  └─────────────────────────────────────────┘     │
     │                                                  │
     │  WHILE t ≤ 3600s (T=0.01s):                     │
     │    ┌────────────────────────────────────┐        │
     │    │ 1. 姿态更新 atti_cal_cq_modi()     │        │
      │    │    - 四元数双子样旋转矢量修正         │        │
     │    │    - 提取姿态角 (roll, pitch, head)│        │
     │    └────────────────────────────────────┘        │
     │    ┌────────────────────────────────────┐        │
     │    │ 2. 速度更新 velo_cal()             │        │
     │    │    - 比力投影 + 哥氏力/重力补偿    │        │
     │    └────────────────────────────────────┘        │
     │    ┌────────────────────────────────────┐        │
     │    │ 3. 位置更新 posi_cal()             │        │
     │    │    - 速度积分 → 经/纬/高           │        │
     │    └────────────────────────────────────┘        │
     │    IF T_M ≥ 0.5s:                               │
     │    ┌────────────────────────────────────┐        │
     │    │ 4. 卡尔曼滤波 kalm_gps()            │        │
     │    │    - 预测：P = FL·P·FL' + GL·Q·GL' │        │
     │    │    - 更新：(位置+速度+侧向约束)     │        │
     │    └────────────────────────────────────┘        │
     │    ┌────────────────────────────────────┐        │
     │    │ 5. 反馈校正 kalm_modi()             │        │
     │    │    - 姿态/速度/位置/IMU误差修正     │        │
     │    └────────────────────────────────────┘        │
     │  END                                            │
     │                                                  │
     │  输出: trace.dat, sins.dat, kal.dat, err.dat     │
     └──────────────────────────────────────────────────┘
```

---

## 14. 完整数据计算流程（公式级总结）

### 14.1 初始化阶段

**输入**：IMU数据（$Wibb$, $Fb$）首 5 秒平均值用于零偏估计。

$$
\begin{aligned}
\text{Gyro\_bias} &= \frac{1}{N} \sum_{k=1}^{N} Wibb_k \\
\text{Acc\_bias} &= \frac{1}{N} \sum_{k=1}^{N} Fb_k
\end{aligned}
$$

**卡尔曼滤波器初始化**（$t=0$）：
- 误差状态 $\hat{X}_0 = 0_{(18\times1)}$
- 误差协方差 $P_0$ 按经验值设定（$\varphi_E, \varphi_N$: $20m^\circ$, $\varphi_U$: $30m^\circ$, $\delta V$: $0.01m/s$, $\delta p$: $5m$, 陀螺偏置/加计偏置按 $0.1^\circ/h$, $100\mu g$）

---

### 14.2 惯性导航递推循环（100 Hz, $\Delta t = 0.01s$）

对每个时间步 $t_k \rightarrow t_{k+1}$，执行以下计算：

#### 第1步：姿态更新

**1a.** 计算地球自转角速度在 n系的分量：

$$
\omega_{ie}^n = \begin{bmatrix} 0 \\ \omega_{ie} \cos L \\ \omega_{ie} \sin L \end{bmatrix}
$$

**1b.** 计算转移速率（n系相对地球的角速度）：

$$
\omega_{en}^n = \begin{bmatrix} -\dfrac{V_n}{R_M + h} \\ \dfrac{V_e}{R_N + h} \\ \dfrac{V_e}{R_N + h} \tan L \end{bmatrix}
$$

**1c.** 计算载体角速率（b系下相对n系的角速度）：

$$
\omega_{nb}^b = Wibb \times \frac{\pi}{180} - C_n^b \cdot (\omega_{ie}^n + \omega_{en}^n)
$$

**1d.** 累积两步角增量并执行圆锥误差补偿（双子样算法）：

$$
\Delta\theta_1 = \omega_{nb}^b(t_{n-1}) \times \Delta t, \quad \Delta\theta_2 = \omega_{nb}^b(t_n) \times \Delta t
$$
$$
\phi(n) = \Delta\theta_1 + \Delta\theta_2 + \frac{2}{3}\left[ \Delta\theta_1 \times \Delta\theta_2 \right]
$$

**1e.** 四元数更新（每两步执行一次）：

$$
\phi_0 = |\phi|, \quad \Omega = \begin{bmatrix} 0 & -\phi_x & -\phi_y & -\phi_z \\ \phi_x & 0 & \phi_z & -\phi_y \\ \phi_y & -\phi_z & 0 & \phi_x \\ \phi_z & \phi_y & -\phi_x & 0 \end{bmatrix}
$$

$$
q(t+\Delta t) = \left[ \cos\frac{\Delta\theta_0}{2} \cdot I + \frac{\sin(\Delta\theta_0/2)}{\Delta\theta_0} \cdot \Omega(\Delta\theta') \right] \cdot q(t)
$$

**1f.** 四元数归一化：

$$
q = \frac{q}{\|q\|}
$$

**1g.** 从四元数提取姿态矩阵 $C_n^b$：

$$
C_n^b = \begin{bmatrix}
q_1^2+q_0^2-q_3^2-q_2^2 & 2(q_1q_2+q_0q_3) & 2(q_1q_3-q_0q_2) \\
2(q_1q_2-q_0q_3) & q_2^2-q_3^2+q_0^2-q_1^2 & 2(q_2q_3+q_0q_1) \\
2(q_1q_3+q_0q_2) & 2(q_2q_3-q_0q_1) & q_3^2-q_2^2-q_1^2+q_0^2
\end{bmatrix}
$$

**1h.** 从 $C_n^b$ 提取欧拉角：

$$
\text{roll} = \arctan2(-C_{13}, C_{33}), \quad \text{pitch} = \arctan2(C_{23}, \sqrt{C_{21}^2 + C_{22}^2}), \quad \text{head} = \arctan2(C_{21}, C_{22})
$$

---

#### 第2步：速度更新

**2a.** 比力从 b系投影到 n系：

$$
F^n = (C_n^b)^T \cdot Fb
$$

**2b.** 速度欧拉积分（含哥氏力和重力补偿）：

$$
V_{en}(t+\Delta t) = V_{en}(t) + \Delta t \cdot \left[ F^n - (2\omega_{ie}^n + \omega_{en}^n) \times V_{en} + \begin{bmatrix} 0 \\ 0 \\ -g \end{bmatrix} \right]
$$

---

#### 第3步：位置更新

**3a.** 速度积分得到经度、纬度、高度：

$$
\begin{aligned}
h(t+\Delta t) &= h(t) + \Delta t \cdot V_u \\
L(t+\Delta t) &= L(t) + \Delta t \cdot \frac{V_n}{R_M + h} \\
\lambda(t+\Delta t) &= \lambda(t) + \Delta t \cdot \frac{V_e}{(R_N + h) \cos L}
\end{aligned}
$$

---

### 14.3 卡尔曼滤波融合（2 Hz, $T_D = 0.5s$）

每 50 个 INS 步（$T_M \ge 0.5s$），执行：

#### 第4步：时间预测

**4a.** 构造 18×18 系统矩阵 $F$：

$$
F = \begin{bmatrix} F_N(9\times9) & F_S(9\times9) \\ 0(9\times9) & F_M(9\times9) \end{bmatrix}
$$

其中 $F_N$ 由失准角、速度、位置误差动力学方程填充，$F_S$ 为 INS-IMU 误差耦合矩阵，$F_M$ 为 IMU 误差一阶马尔可夫/常值过程模型。

**4b.** 离散化状态转移矩阵（二阶泰勒展开）：

$$
\Phi_{k,k-1} = I + F \cdot T_D + \frac{1}{2} F^2 \cdot T_D^2
$$

**4c.** 离散化噪声驱动矩阵（三阶泰勒展开）：

$$
\Gamma_{k-1} = \left( I + \frac{1}{2} F \cdot T_D + \frac{1}{6} F^2 \cdot T_D^2 \right) \cdot G \cdot T_D
$$

**4d.** 状态预测（误差状态本身为零均值，故 $\hat{X}_{k|k-1}$ 实为零——闭环校正后 $X_c$ 已置零）：

$$
\hat{X}_{k|k-1} = \Phi_{k,k-1} \cdot \hat{X}_{k-1} \quad (\text{已置零时为0})
$$

**4e.** 协方差预测：

$$
P_{k|k-1} = \Phi_{k,k-1} \cdot P_{k-1} \cdot \Phi_{k,k-1}^T + \Gamma_{k-1} \cdot Q \cdot \Gamma_{k-1}^T
$$

---

#### 第5步：量测更新

**5a.** 构造 7 维量测向量 $Z_k$：

$$
Z_k = \begin{bmatrix}
(L_{sins} - L_{gps}) \cdot (R_M + h) \\
(\lambda_{sins} - \lambda_{gps}) \cdot (R_N + h) \cos L \\
h_{sins} - h_{gps} \\
V_{e\_sins} - V_{e\_gps} \\
V_{n\_sins} - V_{n\_gps} \\
V_{u\_sins} - V_{u\_gps} \\
V_e \cos\psi - V_n \sin\psi - 0
\end{bmatrix}
$$

**5b.** 构造 7×18 量测矩阵 $H$（位置+速度+侧向速度约束）：

$$
H = \begin{bmatrix}
0(3\times6) & \operatorname{diag}(R_M, R_N\cos L, 1) & 0(3\times9) \\
0(3\times3) & I(3\times3) & 0(3\times12) \\
H_{lat}(1,*): \; [-V_e\sin\psi - V_n\cos\psi,\; \cos\psi,\; -\sin\psi,\; 0(1\times15)]
\end{bmatrix}
$$

**5c.** 计算卡尔曼增益：

$$
K_k = P_{k|k-1} \cdot H^T \cdot (H \cdot P_{k|k-1} \cdot H^T + R)^{-1}
$$

**5d.** 状态估计更新与协方差更新（Joseph形式）：

$$
\begin{aligned}
\hat{X}_k &= \hat{X}_{k|k-1} + K_k \cdot (Z_k - H \cdot \hat{X}_{k|k-1}) \\
P_k &= (I - K_k H) \cdot P_{k|k-1} \cdot (I - K_k H)^T + K_k \cdot R \cdot K_k^T
\end{aligned}
$$

---

#### 第6步：闭环反馈校正

将估计的误差反馈到导航解中，并记录校正前误差。

**6a.** 姿态校正（失准角 $\rightarrow$ 构造反对称阵 $\rightarrow$ 旋转修正 $C_n^b$）：

$$
C_c^n = I - [\varphi\times], \quad C_n^b = (C_c^n \cdot C_b^n)^T
$$

**6b.** 速度校正：

$$
V_{en} \leftarrow V_{en} - \delta V_{en}
$$

**6c.** 位置校正：

$$
L \leftarrow L - \delta L, \quad \lambda \leftarrow \lambda - \delta\lambda, \quad h \leftarrow h - \delta h
$$

**6d.** IMU 漂移补偿（用于下一循环的 INS 更新）：

$$
\begin{aligned}
Wibb_{\text{comp}} &= Wibb - (\varepsilon_b + \varepsilon_r) \\
Fb_{\text{comp}} &= Fb - \nabla
\end{aligned}
$$

**6e.** 误差状态置零：$\hat{X}_k = 0_{(18\times1)}$

---

### 14.4 数据流数学表达式总汇

| 阶段 | 核心数学表达 | 频率 |
|------|-------------|------|
| 姿态更新 | $q_{k+1} = \left[\cos\frac{\theta_0}{2}I + \operatorname{sinc}\frac{\theta_0}{2}\cdot\Omega(\Delta\theta')\right] q_k$ | 100 Hz |
| 速度更新 | $V_{k+1} = V_k + \Delta t\left[F^n - (2\omega_{ie}^n + \omega_{en}^n)\times V_k + g^n\right]$ | 100 Hz |
| 位置更新 | $p_{k+1} = p_k + \Delta t \cdot \mathbf{M} \cdot V_k$ | 100 Hz |
| Kalman预测 | $P^- = \Phi P \Phi^T + \Gamma Q \Gamma^T$ | 2 Hz |
| Kalman更新 | $K = P^- H^T (H P^- H^T + R)^{-1},\; X = KZ,\; P = (I-KH)P^-(I-KH)^T + KRK^T$ | 2 Hz |
| 反馈校正 | $C_n^b \leftarrow (C_c^n C_b^n)^T,\; V \leftarrow V - \delta V,\; p \leftarrow p - \delta p$ | 2 Hz |

---

## 算法公式汇总速查表

| 功能 | 核心公式 | 源码 |
|------|----------|------|
| 曲率半径 | $R_M = R_e(1-2f+3f\sin^2 L)$ | `posi_cal.m:24` |
| $C_n^b$ | Euler角 → DCM | `atti_cal_cq_modi.m:35-37` |
| $\omega_{nb}^b$ | $\omega_{nb}^b = Wibb \cdot \frac{\pi}{180} - C_n^b(\omega_{ie}^n + \omega_{en}^n)$ | `atti_cal_cq_modi.m:66` |
| 四元数更新 | $q(t+T) = [\cos\frac{\theta_0}{2}I + \operatorname{sinc}\frac{\theta_0}{2} \cdot \Omega(\Delta\theta')] q(t)$ | `atti_cal_cq_modi.m:93` |
| 圆锥补偿（双子样） | $\phi = \Delta\theta_1 + \Delta\theta_2 + \frac{2}{3}[\Delta\theta_1 \times \Delta\theta_2]$ | `atti_cal_cq_modi.m:86`（修改） |
| 速度更新 | $V(t+T) = V(t) + T\cdot(F^n - (2\omega_{ie}^n+\omega_{en}^n)\times V + g)$ | `velo_cal.m:46-47` |
| 位置更新 | $h += T\cdot V_u;\; L += T\cdot\frac{V_n}{R_M+h};\; \lambda += T\cdot\frac{V_e}{(R_N+h)\cos L}$ | `posi_cal.m:30-32` |
| 状态转移阵 | $\Phi = I + F\cdot T_D + \frac{1}{2}F^2\cdot T_D^2$ | `kalm_gps.m:101` |
| 噪声驱动阵 | $\Gamma = (I + \frac{1}{2}F\cdot T_D + \frac{1}{6}F^2\cdot T_D^2)\cdot G\cdot T_D$ | `kalm_gps.m:102` |
| Kalman预测 | $P^- = \Phi P \Phi^T + \Gamma Q \Gamma^T$ | `kalm_gps.m:124` |
| Kalman更新 | $K = P^- H^T(H P^- H^T + R)^{-1}$ | `kalm_gps.m:128` |
| 姿态反馈校正 | $C_n^b \leftarrow ((I-[\varphi\times]) \cdot C_b^n)^T$ | `kalm_modi.m:42-47` |
| 侧向速度约束 | $Z = V_e\cos\psi - V_n\sin\psi$ | `kalm_velox.m:17` |
| ECEF→ENU | 旋转矩阵变换 | `ecef_to_enu.m:38-46` |
| 零速量测 | $Z = V_{en\_ins} - 0$ | `zero_velocity.m:127` |

---

## 参考文献

1. 秦永元. 惯性导航（第2版）. 科学出版社, 2014.
2. 严恭敏, 翁浚. 捷联惯导算法与组合导航原理. 西北工业大学出版社, 2019.
3. Groves, P.D. Principles of GNSS, Inertial, and Multisensor Integrated Navigation Systems (2nd ed.). Artech House, 2013.
4. Titterton, D.H., Weston, J.L. Strapdown Inertial Navigation Technology (2nd ed.). IET, 2004.
5. Savage, P.G. Strapdown Analytics (2nd ed.). Strapdown Associates, 2000.
6. 南京航空航天大学导航研究中心. 组合导航系统基本算法原理. 熊智, 2007(2022修订).
