# AGENTS.md

## Project

STM32H743XIHx (Cortex-M7) firmware for a GNSS-IMU sensor fusion device. FreeRTOS v10.3.1 with CMSIS-RTOS V2 wrapper.

## Build & Flash

- **Build**: EIDE VSCode extension (`cl.eide`) using Arm Compiler 6 (Keil MDK). Project config at `code/EIDE/.eide/eide.yml`.
- **Flash**: OpenOCD via ST-Link v2, target `stm32h7x`, base address `0x08000000`.
- **Secondary**: Keil uVision project at `code/MDK-ARM/code.uvprojx`.
- **CubeMX**: IOC at `code/code.ioc`. Regeneration affects `code/Core/` files.

No CLI build command exists; builds are triggered through the EIDE extension UI.

## Source Layout

| Directory | Role |
|---|---|
| `code/Core/` | CubeMX-generated HAL (main, gpio, usart, freertos, interrupts). Custom code inside `USER CODE BEGIN/END` markers only. |
| `code/Drivers/` | STM32H7xx HAL + CMSIS |
| `code/Middlewares/` | FreeRTOS kernel (heap_4, CMSIS-RTOS V2, ARM_CM4F port) |
| `code/User/` | Application code (`SensorTask.c/h` is the main file) |
| `code/Math/` | Eigen 5.0.1 + `eigen_api.cpp/h` (C wrappers, also provides `operator new/delete`) |
| `code/MDK-ARM/` | Keil project + startup assembly |
| `docs/` | WHEELTEC H30/G60 product datasheets (not build-related) |

## UART Assignments

| Peripheral | Pin | Baud | Purpose |
|---|---|---|---|
| USART1 | PB6(TX)/PB7(RX) | 115200 | IMU sensor (WHEELTEC H30, custom `0x5953` frame protocol) |
| USART2 | PA2(TX)/PA3(RX) | 115200 | `printf` debug output (fputc retargeted to USART2 TDR) |
| UART5 | PC12(TX)/PB5(RX) | 9600 | GNSS module (NMEA `$GPGGA` sentences) |

## Critical Conventions

1. **User code markers**: All files in `code/Core/` have `/* USER CODE BEGIN ... */` / `/* USER CODE END ... */` markers. Only write custom code inside these blocks. Everything outside is overwritten by CubeMX regeneration.

2. **SensorTask linkage**: `freertos.c` declares `SensorTask` as `__weak`. `User/Src/SensorTask.c` provides the strong override. If removing `SensorTask.c`, restore the weak default in `freertos.c`.

3. **C++ operator new/delete**: `code/Math/eigen_api.cpp` defines the global `operator new/delete/new[]/delete[]` on the heap. New C++ files must NOT redefine them.

4. **Eigen**: Header-only library at `code/Math/Eigen/`. No `.cpp` files to compile. The `libDirs` entry in `builder.params` serves the include path.

5. **FreeRTOS port**: Uses `ARM_CM4F` directory for port files but targets Cortex-M7 — this is normal; the CM4F port is binary-compatible with CM7.

6. **printf retarget**: `SensorTask.c` retargets `fputc` to USART2 by writing `USART2->TDR` directly (not via HAL), for performance. USART2 has no interrupt handlers enabled.

## Runtime / Implementation Notes (updated)

- `SensorTask` 已拆分为专门的解析函数：`ParseImuBuffer()`（IMU 帧解析）和 `ParseGpsBuffer()`（GNSS NMEA 解析），位于 [code/User/Src/SensorTask.c](code/User/Src/SensorTask.c#L1-L1).
- IMU 数据在解析完成后使用 FreeRTOS 队列 `imuDataQueueHandle` 通过 `xQueueSend(imuDataQueueHandle, &newImuMsg, 0)` 发送给后续处理任务，随后对 `newImuMsg` 调用 `memset` 清零以避免残留数据。
- GNSS 原始帧结构类型为 `GnssFix_t`，解析后转换为 `GnssData_t`，时间戳由 `osKernelGetTickCount()` 记录（毫秒级，取决于 `configTICK_RATE_HZ`）。
- 文件顶部已经加入 `#include "cmsis_os.h"`，以安全调用 CMSIS-RTOS 的 API（如 `osKernelGetTickCount`）。
- `Convert_to_degrees()` 在 `SensorTask.c` 中为 `static` 内部函数，负责将 NMEA 字符串格式转换为经纬度浮点值。
- IMU 串口仍使用 HAL 的逐字节中断接收（`HAL_UART_Receive_IT` + `HAL_UART_RxCpltCallback`），帧检测与校验在回调中做拼包与标记，解析在任务上下文完成。
- 项目中使用 Eigen；编译时会出现关于 `std::numeric_limits<>::infinity()` 的警告（见下文），属于工具链/编译选项与 Eigen 的交互产生的浮点语义提示。

注意与待改进项（文档化的差异）:

- `isReceiveCplt`：当前实现中为普通全局变量 `uint8_t isReceiveCplt`（定义在 `SensorTask.c`），该标志由中断回调和任务访问。文档应明确这是现状并建议改为 `volatile` 或直接使用 RTOS 原语（`xTaskNotifyFromISR` / `xQueueSendFromISR`）以保证同步安全。
- `imuDataQueueHandle`：代码中存在对 `imuDataQueueHandle` 的写入调用，但仓库未在明显位置包含该句柄的创建/初始化（`xQueueCreate`），文档中已标注为必须创建项；建议在 `main.c` 或 `MX_FREERTOS_Init` 中显式创建并在文档中记录队列长度与元素大小。
- `GnssFix_t` 与 `GnssData_t` 命名：当前代码中 `GnssFix_t` 实际包含原始字符串缓冲区（GPS NMEA 原始帧），而 `GnssData_t` 为解析后的数值结构。两者命名会使读者误解“Fix”通常指解析结果。文档中已指出此不一致并建议重命名为 `GnssRaw_t` / `GnssParsed_t`（可选迁移建议）。
- `newImuMsg` 清零策略：当前代码在成功 `xQueueSend()` 后对 `newImuMsg` 执行 `memset(&newImuMsg,0,...)`；文档中已说明并建议更保守的做法（在解析开始时初始化结构或仅清除有效位），以避免在入队失败场景下丢失信息用于调试。
- HealthTask/监控：文档提出 HealthTask 作为建议，但仓库中未发现 HealthTask 实现；已在文档中标注为 TODO 并给出最小实现示例。


## Build Warnings

- 编译时会出现两处来自 Eigen 的警告：
	- `GenericPacketMathFunctions.h: use of infinity is undefined behavior due to the currently enabled floating-point options [-Wnan-infinity-disabled]`。
	- 该警告是工具链（ARMClang）当前浮点语义与 Eigen 内部对 `infinity()` 使用的交互产物，可通过修改编译器浮点/数学语义或在构建选项中针对 Eigen 源头屏蔽该警告来消除（建议不修改第三方头文件）。

## Compiler Flags

- Language: C `gnu11`, C++ `gnu++17`
- Optimization: `-O2`, `-ffunction-sections`
- CPU: Cortex-M7, hard double-precision FPU (`-mfloat-abi=hard -mfpu=fpv5-d16`)
- Defines: `USE_PWR_LDO_SUPPLY`, `USE_HAL_DRIVER`, `STM32H743xx`
- C++ RTTI disabled (`-fno-rtti`)
- Warnings: `ac5-like-warnings`
- Linker: suppresses `L6329` diagnostic

## Memory Layout (scatter file at `code/EIDE/build/code/code.sct`)

- Flash: `0x08000000` (2 MB)
- DTCM RAM: `0x20000000` (128 KB)
- AXI SRAM: `0x24000000` (512 KB)
