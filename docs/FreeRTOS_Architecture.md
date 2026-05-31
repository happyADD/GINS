# FreeRTOS 架构方案（GNSS-IMU）

## 1. 目标与约束

目标：在 STM32H743 + FreeRTOS 上同时满足以下能力。
- 数据接收处理：IMU（USART1）与 GNSS（UART5）稳定接收、无丢帧、低抖动。
- 位置解算：高频惯导传播 + 中低频 GNSS 融合。
- 高级导航算法调用：在不破坏实时性的前提下运行路径规划/约束优化/异常检测等高算力模块。
- 芯片负载可控：在最坏情况下仍保留实时裕量。

已知工程现状（来自代码阅读）：
- 当前核心业务集中在单任务 SensorTask，接收、解析、处理耦合在一起。
- 串口接收为中断逐字节模式，任务层轮询标志位。
- 内核堆较小（FreeRTOS heap_4，15 KB），任务扩展空间受限。

## 2. 总体分层

建议按“中断采集 -> 协议解析 -> 状态估计 -> 高级导航 -> 输出/监控”分层，避免单任务大循环。

```mermaid
flowchart LR
    A[USART1 IRQ IMU Rx] --> B[IMU Rx StreamBuffer]
    C[UART5 IRQ GNSS Rx] --> D[GNSS Rx StreamBuffer]

    B --> E[Parser Task]
    D --> E

    E --> F[IMU Sample Queue]
    E --> G[GNSS Fix Queue]

    F --> H[Fusion Task 100~400Hz]
    G --> H

    H --> I[Nav Service Task 10~20Hz]
    H --> J[Control/Output Task]

    H --> K[Health Monitor Task]
    E --> K
```

## 3. 任务划分与优先级

优先级使用“数字越大优先级越高”的工程约定（与 osPriority 映射时按实际工程统一）。

| 任务 | 典型周期/触发 | 建议优先级 | 主要职责 | 设计要点 |
|---|---|---:|---|---|
| ISR（USART1/UART5） | 字节到达中断 | 中断层 | 仅搬运字节到缓冲并通知任务 | ISR 内不做解析与浮点计算 |
| ParserTask | 事件触发（通知/StreamBuffer） | 6 | 协议拆包、校验、时间戳、入队 | 状态机解析，支持坏帧快速丢弃 |
| FusionTask | 严格周期（100~400Hz，vTaskDelayUntil） | 7（最高任务） | 惯导传播、GNSS更新、输出姿态/速度/位置 | 固定执行预算，禁止阻塞调用 |
| NavServiceTask | 10~20Hz | 4 | 高级导航算法调用（路径、约束、鲁棒估计） | 超时保护，必要时分片执行 |
| OutputTask | 20~50Hz | 3 | 对外通信、日志、调试输出 | 严禁阻塞高优先级链路 |
| HealthTask | 1~2Hz | 2 | CPU统计、栈水位、队列积压、降级策略 | 汇总系统健康并触发告警 |
| Idle/后台 | 空闲 | 1 | 低优先级维护 | 可挂接低频自检 |

说明：
- FusionTask 优先级要高于 ParserTask 还是相反，取决于 IMU 频率和解析负担。推荐先让 FusionTask 最高，Parser 次高；当解析延迟成为瓶颈时再调整。
- 串口中断优先级保持可调用 FreeRTOS FromISR API 的范围内（当前工程设置方向正确）。

## 4. 实时链路设计（关键）

### 4.1 IMU 链路（高频）
- 接收：ISR 只做字节写入 StreamBuffer + xTaskNotifyFromISR。
- 解析：ParserTask 用状态机重组 0x5953 帧，完成 CK 校验。
- 产出：生成定长 ImuSample（建议使用 float 内部表示）写入无锁环形队列或 xQueue。

### 4.2 GNSS 链路（低频）
- 接收：同样走 StreamBuffer，不在 ISR 内做字符串操作。
- 解析：ParserTask 检测 NMEA 行尾后再做字段提取。
- 产出：GNSSFix（时间、经纬高、状态）入队。

### 4.3 融合链路
- FusionTask 以固定周期运行：
  1) 读取最新 IMU 样本做传播；
  2) 若有新 GNSSFix，则做量测更新；
  3) 产出 NavState 到共享只读快照（双缓冲/版本号）。

### 4.4 高级算法调用
- NavServiceTask 只读取 NavState 快照，不直接抢占融合内部数据结构。
- 对单次算法执行设置时间预算（如 1~3 ms）；超预算触发分片或降级。

## 5. 负载预算与调度准则

采用 RMS/固定优先级下的利用率核算：

$$
U = \sum_{i=1}^{n} \frac{C_i}{T_i}
$$

其中：
- $C_i$：任务最坏执行时间（WCET）
- $T_i$：任务周期

建议阈值：
- 实时核心链路（Parser + Fusion）占用不超过 45%。
- 全系统平均占用控制在 60% 以下。
- 峰值（含突发 GNSS/日志）不超过 75%，保留 25% 抖动与异常裕量。

一个可用的起始预算示例：
- ParserTask：0.25 ms @ 1 kHz 等效触发 -> 25%
- FusionTask：0.60 ms @ 400 Hz -> 24%
- NavServiceTask：1.00 ms @ 20 Hz -> 2%
- OutputTask：0.50 ms @ 20 Hz -> 1%
- HealthTask：0.50 ms @ 1 Hz -> 可忽略
- 总计约 52%

若超预算，优先级处置顺序：
1. 降低日志频率与字符串格式化；
2. 将内部 double 改为 float（只在外部接口保留 double）；
3. 降低高级算法调用频率；
4. 将 IMU 解析/接收升级为 DMA + 环形缓冲。

## 6. 内存与数据结构建议

- 任务栈：给 FusionTask 和 NavServiceTask 独立较大栈（先按 2~4 KB 起步，按高水位回收）。
- 队列长度：
  - IMU 样本队列至少覆盖 20~50 ms 峰值突发；
  - GNSS 队列 2~4 条足够。
- 堆：当前 15 KB 偏紧，若增多任务/队列建议提升到 32~64 KB（结合 map 文件实测）。
- 共享状态：使用双缓冲 + 版本号，避免长临界区。

## 7. 同步机制选型

- ISR -> ParserTask：Direct To Task Notification（最快）。
- 字节流缓存：StreamBuffer（适合串口字节流）。
- 结构化消息：Queue（固定结构体）。
- 多标志组合：EventGroup（例如 GNSS可用、IMU超时、融合降级）。
- 避免在高优先级路径使用互斥锁；必要时用短临界区与单写多读快照替代。

## 8. 可靠性与降级策略

- 数据新鲜度门限：
  - IMU 超时 > 2~5 个周期，触发惯导退化模式；
  - GNSS 超时则仅惯导传播并提高漂移告警等级。
- 异常处理：
  - 解析错误计数分桶（帧头错、长度错、校验错）；
  - 队列积压超阈值时丢弃最旧低价值数据，保证新鲜数据优先。
- 看门狗喂狗点放在 HealthTask，由各关键任务上报心跳。

## 9. 建议的落地迁移步骤

1. 第一步：拆分任务
- 从单一 SensorTask 拆出 ParserTask、FusionTask、OutputTask 三个任务。
- 先保持原算法逻辑不变，仅改变调度结构。

2. 第二步：替换通信路径
- ISR 改为 StreamBuffer + 通知。
- 去掉任务内轮询标志位 + vTaskDelay(1) 的被动等待模式。

3. 第三步：建立实时预算
- 在 HealthTask 中统计每任务执行时间、队列深度、栈高水位。
- 以 1 小时连续运行数据校准周期和优先级。

4. 第四步：接入高级导航模块
- 放入 NavServiceTask，设置调用频率和单次时间预算。
- 做超时切片与降级分支，确保不影响 FusionTask 周期。

## 10. 与当前工程对应关系

- 当前任务入口：见 [code/Core/Src/freertos.c](../code/Core/Src/freertos.c)
- 当前业务集中点：见 [code/User/Src/SensorTask.c](../code/User/Src/SensorTask.c)
- 串口与中断优先级：见 [code/Core/Src/usart.c](../code/Core/Src/usart.c)
- FreeRTOS 配置：见 [code/Core/Inc/FreeRTOSConfig.h](../code/Core/Inc/FreeRTOSConfig.h)

以上方案优先保证“数据接收与融合链路”的硬实时，再在剩余预算中承载高级导航算法，适合你当前项目从单任务版本演进到工程化版本。
