# FreeRTOS 架构与工程对齐说明（GNSS-IMU）

此文档以当前仓库代码为基准，描述实际运行时行为、限制、推荐实践与可执行迁移步骤。仅修改文档，代码保持不变。

目录要点：
- 现状与目标架构对照
- 任务与执行模型（实际与推荐）
- 同步/队列/内存建议与示例
- 工程约定与命名一致性
- 构建与工具链注意事项
- 可执行迁移 TODO 列表

---

## 1. 当前现状（精确到代码）

- 任务入口：`SensorTask`（在 [code/Core/Src/freertos.c](../code/Core/Src/freertos.c) 被创建）。
- 接收：IMU（USART1）与 GNSS（UART5）均使用 HAL 的逐字节中断接收（`HAL_UART_Receive_IT`），中断回调 `HAL_UART_RxCpltCallback()` 在 `SensorTask.c` 中对字节进行拼包与帧检测。
- 解析：`SensorTask.c` 内包含 `ParseImuBuffer()` 与 `ParseGpsBuffer()`，解析在任务上下文完成（非 ISR 内进行浮点计算或字符串解析）。
- 消息传递：IMU 解析结果通过队列发送（代码中使用 `xQueueSend(imuDataQueueHandle, &newImuMsg, 0)`），发送后立即对 `newImuMsg` 执行 `memset(...,0)` 清零以避免残留。
- 数据结构：
  - 原始 GNSS 缓冲：`GnssFix_t`（在代码中包含 NMEA 字符串缓冲区），
  - 解析后 GNSS 值：`GnssData_t`（时间戳、浮点经纬度等），
  - IMU 结构：`ImuMsg_t`。
- 时间戳：使用 `osKernelGetTickCount()` 记录（工程 `FreeRTOSConfig.h` 中 `configTICK_RATE_HZ` 为 1000，即 1 tick = 1 ms）。

## 2. 与目标架构的差异（代码/文档对照）

- 文档目标：建议采用“ISR -> StreamBuffer -> ParserTask -> Queue -> FusionTask”分层结构以提高实时性与可维护性。
- 当前实现：仍为“ISR 中拼包 + 单任务轮询解析”的工作方式（见 `SensorTask.c`）。
- 风险点：全局标志 `isReceiveCplt` 被中断与任务共享且未声明为 `volatile`，存在竞态/内存可见性风险。文档中已标注并给出替代方案。

## 3. 推荐（不改代码时的文档化建议）

下面给出与当前代码直接对应的“推荐做法”（便于后续迁移）：

- 同步原语：用 `xTaskNotifyFromISR()` 或 `xQueueSendFromISR()` 替代全局标志轮询（更稳健、ISR->Task 延迟更短）。

- 队列创建（必须）：在 `MX_FREERTOS_Init()` 或 `main()` 中显式创建队列并记录在文档中，例如：

- 在 ISR 中直接入队（可选）：如果消息大小与内存允许，可在 `HAL_UART_RxCpltCallback` 用 `xQueueSendFromISR()` 直接把解析后的样本或原始帧放入队列，避免任务轮询等待。示例：

```c
BaseType_t xHigherPriorityTaskWoken = pdFALSE;
ImuMsg_t sample = ...; // 从拼包缓冲中拷贝或构造
if (xQueueSendFromISR(imuDataQueueHandle, &sample, &xHigherPriorityTaskWoken) != pdPASS) {
    /* 丢弃或统计溢出 */
}
portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
```

- 清零策略：当前代码在 `xQueueSend` 后用 `memset(&newImuMsg,0,...)`，建议在文档中指出这是“清理临时结构”的做法，但在入队失败时应保留原数据用于诊断，或改为在解析开始时初始化结构：

```c
memset(&newImuMsg, 0, sizeof(newImuMsg));
/* 解析填充 newImuMsg */
if (xQueueSend(imuDataQueueHandle, &newImuMsg, 0) == pdPASS) {
    /* 发送成功后不必立即清零，或只清有效位 */
}
```

## 4. 任务优先级与栈建议（映射到 CMSIS 名称）

注：FreeRTOS 配置 `configMAX_PRIORITIES = 56`，但为可读性使用 CMSIS 名称：

- FusionTask（融合核心）：`osPriorityRealtime` / 最高优先级（周期 100~400 Hz），栈 2KB~4KB 起步。
- ParserTask（解析）：`osPriorityAboveNormal`，栈 1KB~2KB。
- NavServiceTask（高级算法）：`osPriorityNormal`，栈 2KB~4KB，执行时间预算严格控制（1~5 ms）。
- OutputTask（输出/日志）：`osPriorityBelowNormal`，栈 1KB。
- HealthTask（监控）：`osPriorityLow`，栈 1KB。

这些是起始建议，实际值请通过 `uxTaskGetStackHighWaterMark()` 与运行时测量依据负载调整。

## 5. 队列与缓冲尺寸建议

- IMU 队列：元素 `sizeof(ImuMsg_t)`，长度 `16`（覆盖 20~50 ms 峰值突发），如需更大留 32。
- GNSS 队列：元素 `sizeof(GnssData_t)`，长度 `4`。
- StreamBuffer（若改用）：长度至少为最大帧长的两倍，便于 ISR 写入与任务解析。

## 6. 内存/堆与对齐

- 当前 `FreeRTOSConfig.h` 中 `configTOTAL_HEAP_SIZE = 15360` 字节（heap_4）。该堆对于增加较多队列和动态分配可能偏小，建议在迁移后评估并调整到 32KB 或 64KB（视 map 文件测得的 RAM 使用留白）。
- Eigen 和大矩阵：若要把大矩阵放到 DTCM，请确保链接脚本有对应段（`.dtcmram`），并避免把非静态类成员直接使用 `__attribute__((section()))`（应把对象或静态成员放到 DTCM）。

## 7. 时间戳与精度

- 当前 `osKernelGetTickCount()` 返回以 `configTICK_RATE_HZ`（1000）为单位的 ticks，适用于毫秒級时间戳。长期运行需注意 32-bit tick 回绕（约 49.7 天）。
- 若需更高分辨率（微秒級），可结合 `osKernelGetSysTimerCount()` 与其频率 `osKernelGetSysTimerFreq()` 计算精确时间。

## 8. 构建/工具链注意

- 编译时在 `FusionTask.cpp` 包含 Eigen 会产生警告：
  - `GenericPacketMathFunctions.h: use of infinity is undefined behavior due to the currently enabled floating-point options [-Wnan-infinity-disabled]`。
- 建议处理策略（文档化后由构建负责）：
  1. 修改编译器浮点语义以保留 IEEE NaN/Inf 支持；或
  2. 局部在构建选项中为 Eigen 抑制该警告，例如对 C++ 编译器添加 `-Wno-nan-infinity-disabled`（仅对包含 Eigen 的编译单元）。

示例（EIDE `builder.params` 中 `options.c/cpp-compiler` 的 `warnings` 字段或额外 `misc` 参数）應由维护者在构建脚本处修改，文档在此提醒并给出建议，不直接改源码。

## 9. 命名与类型一致性建议（文档化）

- 建议将 `GnssFix_t`（当前含原始 NMEA 字符缓冲）重命名为 `GnssRaw_t` 或在类型定义处加注释说明以免混淆“Fix = 解析后位置”。
- 统一字符串/字节数组签名：`CopyGpsField()` 等函数应使用 `char *` 或 `uint8_t *` 保持一致，避免编译器关于指针符号的警告。

## 10. HealthTask 最小示例（供文档参考）

```c
void HealthTask(void *arg) {
  for(;;) {
    UBaseType_t stack = uxTaskGetStackHighWaterMark(NULL);
    UBaseType_t qlen = uxQueueMessagesWaiting(imuDataQueueHandle);
    /* 收集并记录或通过 EventGroup 报告 */
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}
```

## 11. 可执行迁移 TODO（优先级排序）

1. 在文档中明确并在 `MX_FREERTOS_Init()` 创建并初始化 `imuDataQueueHandle`（尺寸与元素类型）。
2. 将 `isReceiveCplt` 标注为 `volatile`（短期修复）并在后续版本中用 `xTaskNotifyFromISR()` 替换轮询机制。
3. 把 `ParseImuBuffer()` 的触发改成由通知（`xTaskNotifyFromISR`）或入队（`xQueueSendFromISR`）驱动，以减少轮询延迟。
4. 在 HealthTask 中加入运行时测量并记录任务高水位与队列深度，持续 24-48 小时以得到真实 WCET 数据。
5. 评估 `configTOTAL_HEAP_SIZE` 并根据队列/动态分配要求调整。

---

本文件旨在让后续的重构工作有清晰的目标和可执行步骤。需要我把第 1、2 步的示例代码片段写入一个独立的 `docs/migration_examples.md` 文件吗？
