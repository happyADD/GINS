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
| USART2 | PD5(TX)/PD6(RX) | 115200 | `printf` debug output (fputc retargeted to USART2 TDR) |
| UART5 | PC12(TX)/PB5(RX) | 9600 | GNSS module (NMEA `$GPGGA` sentences) |

## Critical Conventions

1. **User code markers**: All files in `code/Core/` have `/* USER CODE BEGIN ... */` / `/* USER CODE END ... */` markers. Only write custom code inside these blocks. Everything outside is overwritten by CubeMX regeneration.

2. **SensorTask linkage**: `freertos.c` declares `SensorTask` as `__weak`. `User/Src/SensorTask.c` provides the strong override. If removing `SensorTask.c`, restore the weak default in `freertos.c`.

3. **C++ operator new/delete**: `code/Math/eigen_api.cpp` defines the global `operator new/delete/new[]/delete[]` on the heap. New C++ files must NOT redefine them.

4. **Eigen**: Header-only library at `code/Math/Eigen/`. No `.cpp` files to compile. The `libDirs` entry in `builder.params` serves the include path.

5. **FreeRTOS port**: Uses `ARM_CM4F` directory for port files but targets Cortex-M7 — this is normal; the CM4F port is binary-compatible with CM7.

6. **printf retarget**: `SensorTask.c` retargets `fputc` to USART2 by writing `USART2->TDR` directly (not via HAL), for performance. USART2 has no interrupt handlers enabled.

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
