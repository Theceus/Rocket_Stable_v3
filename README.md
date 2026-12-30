# AHUAML-RocketSystem

> 火箭开仓 + 姿态自稳飞控固件 · 来源：**2026 中国大学生飞行器设计创新大赛**

## 项目简介

本工程为竞赛火箭的机载控制代码，基于 STM32 实现火箭开仓控制、姿态自稳等核心功能。
代码持续迭代优化，除大赛任务外，后续将移植拓展至更多飞行器项目。

## 工程信息

- **主控芯片**：STM32F103C8T6（Blue Pill，Cortex-M3，64KB Flash / 20KB RAM）
- **外设库**：STM32F10x 标准外设库（SPL）+ CMSIS
- **构建系统**：CMake + ARM GCC（arm-none-eabi 14.2）
- **IDE**：CLion（一键烧录 + 调试）
- **调试器**：ST-Link V2 + OpenOCD
- **主要模块**：MPU6050 姿态采集、姿态解算、PID 自稳控制、开仓执行机构驱动、OLED 显示

## 环境与依赖

| 工具 | 用途 | 备注 |
|------|------|------|
| CLion | IDE / 构建 / 调试 | 自带 CMake + Ninja |
| ARM GCC 14.2 | 交叉编译 | ⚠ 勿用 15.x / 16.x（newlib 以 ARM 模式编译，Cortex-M 链接会报 "Unknown destination type"） |
| OpenOCD | 烧录 / 调试 | 0.12+ |
| ST-Link V2 | 调试探针 | 经 SWD 连接 Blue Pill |

## 构建

**CLion（推荐）**：直接用 CLion 打开本目录，它会自动识别 `CMakeLists.txt` 并完成配置；
点 **Build** 即可生成 `build/debug/firmware.elf`。

**命令行**：

```bash
cmake --preset debug          # 配置（生成 build/debug）
cmake --build --preset debug  # 编译 + 链接
```

固件体积约 48KB（Debug `-Og`），Release `-Os` 更小，均远小于 64KB Flash。

## 烧录与调试

- **CLion 一键**：运行配置「STM32F103 烧录调试」= OpenOCD 下载 + 复位运行 + GDB 单步调试。
- **命令行烧录**：`.\scripts\flash.ps1`（把 `build/debug/firmware.elf` 写入 Flash 并校验后复位运行）。

## 工程结构

```
AHUAML-RocketSystem/
├── CMakeLists.txt            # 构建定义
├── CMakePresets.json         # Debug / Release 预设
├── STM32F103C8T6.ld          # 链接脚本（64K Flash / 20K RAM）
├── cmake/
│   ├── arm-none-eabi-toolchain.cmake   # 交叉工具链查找
│   └── openocd-stm32f103-stlink.cfg    # OpenOCD 组合配置（ST-Link + F1x）
├── scripts/
│   └── flash.ps1             # 命令行烧录脚本
├── Start/                    # CMSIS + 启动 + 系统初始化
│   ├── startup_stm32f10x_md.s   # GCC 启动文件（向量表 + Reset_Handler）
│   ├── system_stm32f10x.c/.h    # 时钟系统初始化
│   ├── core_cm3.c/.h            # CMSIS 内核（.c 不参与编译，见下文）
│   └── stm32f10x.h              # 器件寄存器定义
├── User/                     # 应用代码
│   ├── main.c                # 火箭飞控主逻辑
│   ├── stm32f10x_it.c/.h     # 中断处理
│   ├── stm32f10x_conf.h      # SPL 外设配置
│   └── syscalls.c            # 裸机系统调用桩（满足 newlib 链接）
└── Library/                  # STM32F10x 标准外设库（22 个外设驱动 + misc）
```

## 从 Keil 迁移的说明

本工程由 Keil MDK-ARM 工程（`Rocket_Stable_v3`）迁移而来，主要变化：

- 启动文件改用 GCC/Atollic 语法（原 8 个 ARMCC 启动文件只保留中等容量版本并改写）。
- **不再编译** CMSIS `core_cm3.c`：其 `__STREXB/__STREXH` 用 ARMCC 硬编码内联汇编
  （`strexb r0,r0,[r1]`），GCC 汇编器不接受；且工程内无任何代码调用它（已用链接测试证实），
  故安全移除。头文件 `core_cm3.h` 仍经 `stm32f10x.h` 正常包含。
- 新增 `User/syscalls.c` 提供裸机系统调用桩，替代 `--specs=nosys.specs`
  （后者每次链接刷 8 条 "not implemented" 警告）。
- 显式链接 `-lm`：姿态解算用到 `atan2/sqrt/sinf/cosf`（Keil 的 C 库默认已含，GCC 需显式链接）。
- `sprintf("%.2f")` 浮点显示需 `-u _printf_float`（newlib-nano 默认不含浮点 printf）。

## 迭代计划

- 优化姿态解算与 PID 参数
- 拓展多传感器融合
- 移植到其他飞行器载体（如 STM32F407）
- 新增数据存储、无线通信等扩展功能
