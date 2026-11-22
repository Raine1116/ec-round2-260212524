# ec-round2-260212524

CVIR 机甲大师 2026 电控组二轮考核 —— 四自由度舵机机械臂嵌入式控制

| 项 | 内容 |
|---|---|
| 姓名 / 学号 | 闵昕悦 / 260212524 |
| 主控板 | STM32F103C8T6 最小系统板（Blue Pill，LQFP48，64KB Flash） |
| 执行机构 | 四路 SG90 微型舵机（底座旋转 / 肩 / 肘 / 夹爪）—— 【待接入】 |
| 传感器 | MPU6050（I²C1，400kHz，AD0 接地 → 0x68）—— 【待接入】 |
| 通讯 | USART1 115200 调试打印；USB CDC 状态上报 —— 【CDC 待接入】 |
| AI 使用记录 | 见 [AI.MD](AI.MD) |
| 演示视频 | 【填链接】 |

---

## 1 当前进度

| 编号 | 项目 | 状态 |
|---|---|---|
| T0 | 板级自检与供电确认（CubeMX/CMake 工程、串口自检、LED 1Hz、按键） | ✅ 完成 |
| T1 | 单轴 PWM 驱动（四路 50Hz、角度→脉宽映射、软限位） | ⬜ 未开始 |
| T2 | 多轴联动与插补（≥200Hz、梯形/S 曲线） | ⬜ 未开始 |
| T3 | 标定与限位保护（上电回零、越界钳位） | ⬜ 未开始 |
| T4 | I²C 姿态检测（MPU6050、零偏校准、异常安全态） | ⬜ 未开始 |
| T5a | CDC 虚拟串口上报（定长二进制帧、不阻塞、可重连） | ⬜ 未开始 |

---

## 2 环境与版本

| 工具 | 版本 | 说明 |
|---|---|---|
| STM32CubeMX | 6.18.1 | 必须 6.12+ 才能选 CMake 工具链 |
| STM32Cube FW_F1 | V1.8.7 | HAL 库 |
| arm-none-eabi-gcc | 15.2.1 (xPack) | 交叉编译器 |
| CMake | 4.4.5 | 任务书要求 ≥3.22 |
| Ninja | 1.13.2 | 构建器 |
| OpenOCD | 0.12.0 (xPack) | 配合 ST-Link V2 下载/调试 |
| 调试器 | ST-Link V2（STLINK V2J48S7） | SWD 四线 |

> 完整工具链位置：`E:\MR_round2\toolchain\`（便携版，解压即用）
> 验证命令：`powershell -ExecutionPolicy Bypass -File E:\MR_round2\toolchain\check-env.ps1`

---

## 3 怎么编译

```bash
# Debug（调试用）
cmake --preset Debug
cmake --build --preset Debug

# Release（演示/验收用）
cmake --preset Release
cmake --build --preset Release
```

产物：`build/Debug/MIN.elf`

没有 CMake Presets 支持时的等价命令：

```bash
cmake -S . -B build/Debug -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build build/Debug
```

---

## 4 接线表

### 4.1 时钟与调试

| 功能 | 引脚 | 说明 |
|---|---|---|
| HSE 晶振 | PD0 / PD1 | 板载 8MHz，PLL×9 → 72MHz |
| SWDIO | PA13 | ST-Link |
| SWCLK | PA14 | ST-Link |

### 4.2 已接入

| 功能 | 引脚 | 参数 | 说明 |
|---|---|---|---|
| LED（板载） | PC13 | GPIO 输出推挽 | **低电平点亮** |
| 按键 | PA0 | GPIO 输入 + 内部上拉 | 按下接 GND |
| 调试串口 TX | PA9 | USART1 TX，115200 8N1 | 接 USB-TTL 的 RXD |
| 调试串口 RX | PA10 | USART1 RX | 接 USB-TTL 的 TXD（可不用） |

### 4.3 规划中（后续任务用）

| 功能 | 引脚 | 外设 |
|---|---|---|
| 底座舵机 | PA6 | TIM3_CH1 |
| 肩关节舵机 | PA7 | TIM3_CH2 |
| 肘关节舵机 | PB0 | TIM3_CH3 |
| 夹爪舵机 | PB1 | TIM3_CH4 |
| MPU6050 SCL | PB6 | I2C1 400kHz |
| MPU6050 SDA | PB7 | I2C1 400kHz |
| USB D− / D+ | PA11 / PA12 | USB Device FS |

### 4.4 供电（重要）

```
ST-Link 3.3V ──► 主控 3.3V（当前阶段只用这一路）
主控 GND ──────┬── ST-Link GND
               └── USB-TTL GND          ← 必须共地，否则串口乱码

【舵机接入后】需独立 5V 电源，与主控只共地、不共电源
```

**禁止**从主控板 5V / 3.3V 引脚给舵机取电。

---

## 5 已实现功能说明

### 5.1 T0 板级自检

上电后通过 USART1（115200 8N1）打印：

```
============ CVIR ec-round2 / T0 ============
project : MIN (STM32F103C8T6)
sysclk  : 72000000 Hz
hclk    : 72000000 Hz
pclk1   : 36000000 Hz
pclk2   : 72000000 Hz
reset   : SOFT PIN
protocol: v1.0 (CRC8 poly 0x07)
build   : Nov 22 2026 13:55:37
============================================
```

- **复位原因**读自 `RCC_CSR` 寄存器，按"最具体→最笼统"顺序拼接
  （IWDG / WWDG / SOFT / POR / PIN / LPWR），打印后清标志避免读到残留。
  实测验证：调试器软件复位时输出 `SOFT PIN`，按板载复位键时输出 `PIN`。
- **LED** 用 `HAL_GetTick()` 比时间戳实现 1Hz 闪烁，**非阻塞**
  （不用 `HAL_Delay`，避免卡住主循环）。
- **按键** 20ms 消抖窗口，按下切换「闪烁 ⇄ 常亮」。

### 5.2 关键取舍

| 取舍 | 原因 |
|---|---|
| 不用 `printf` 重定向，改用 `vsnprintf` + `HAL_UART_Transmit` | CubeMX 的 `syscalls.c` 里 `_write` 是空实现，printf 会静默失败；且需处理 `-specs=nano.specs` 桩函数冲突 |
| LED 用时间戳而非 `HAL_Delay` | `HAL_Delay` 阻塞主循环，后续加 PWM/I2C/USB 会导致掉线与抖动 |
| 时钟走 HSE + PLL | USB 需要精确 48MHz（72÷1.5），HSI 做不到；T0 也要求打印 72MHz |

---

## 6 目录结构

```
MIN/
├─ Core/
│  ├─ Inc/          main.h  gpio.h  usart.h  stm32f1xx_hal_conf.h ...
│  └─ Src/          main.c  gpio.c  usart.c  stm32f1xx_it.c ...
├─ Drivers/         HAL 库 + CMSIS
├─ cmake/           工具链与 CubeMX 生成的构建描述（不得手改）
├─ .vscode/         调试/任务配置（Cortex-Debug + OpenOCD）
├─ CMakeLists.txt   根构建脚本
├─ CMakePresets.json
├─ MIN.ioc          CubeMX 工程文件（评审会用它对照片重新生成）
├─ startup_stm32f103xb.s
└─ STM32F103xx_FLASH.ld
```

---

## 7 调试

VSCode 里按 **F5** 启动调试（Cortex-Debug + OpenOCD + ST-Link），
停在 `main` 入口。配置见 `.vscode/launch.json`（`armToolchainPath` 与 `serverpath` 为绝对路径）。
