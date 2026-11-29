# ec-round2-260212524

CVIR 机甲大师 2026 电控组二轮考核 —— 四自由度舵机机械臂嵌入式控制

| 项 | 内容 |
|---|---|
| 姓名 / 学号 | 闵昕悦 / 260212524 |
| 主控板 | STM32F103C8T6 最小系统板（Blue Pill，LQFP48，64KB Flash / 20KB RAM） |
| 执行机构 | 四路 SG90 微型舵机：底座旋转 / 肩 / 肘 / 夹爪（50Hz，500~2500µs） |
| 传感器 | MPU6050 兼容模块（实测 WHO_AM_I=0x70，即 MPU6500 系列），I²C1 400kHz |
| 通讯 | USART1 115200 调试打印；USB CDC 虚拟串口 40Hz 状态上报（协议 V1.0） |
| 上位机 | 实验室提供；自备联调工具见 `tools/`（本仓库外，位于交付包） |
| AI 使用记录 | 见 [AI.MD](AI.MD) |
| 设计说明 | [docs/设计说明.md](docs/设计说明.md)（1~2 页，含系统框图、插补参数、取舍、采购） |
| 安全检查表 | [docs/供电与接口安全检查表.md](docs/供电与接口安全检查表.md) + [原理图标注图](docs/原理图标注_供电与接口拓扑.png) |
| 实测数据 | [docs/实测数据汇总.md](docs/实测数据汇总.md)（T0~T6 全部判据的实测记录） |
| 采购清单 | [docs/采购清单与花销.md](docs/采购清单与花销.md) |
| 演示视频 | 按实验室通知**不单独提交视频**，以现场演示为准；关键判据的实测截图在 [docs/实测数据汇总.md](docs/实测数据汇总.md) |

---

## 1 当前进度

| 编号 | 项目 | 状态 | 实现位置 |
|---|---|---|---|
| T0 | 板级自检与供电确认（串口自检、LED 1Hz、按键） | ✅ 完成 | `main.c` 的 `T0_*` |
| T1 | 四路 50Hz PWM + 角度→脉宽映射 | ✅ 完成 | `tim.c` 的 TIM3 配置 / `main.c` 的 `Pwm_SetPulse()` / `app_joint` |
| T2 | 多轴联动插补（200Hz、梯形/S 曲线、同起同停） | ✅ 完成 | `app_motion` / `app_profile` |
| T3 | 标定与限位保护（上电回零、越界钳位、状态位） | ✅ 完成 | `app_joint` / `main.c` 的 `Run_*` |
| T4 | I²C 姿态检测 | ⚠️ 部分 | `mpu6050.c`；**已知限制见 §7.4** |
| T5a | CDC 虚拟串口上报（定长帧、不阻塞、可重连） | ✅ 完成 | `protocol` / `app_link` / `app_reporter` / `bsp_usb_cdc` |
| **T6** | **四态状态机（手动/自动/回零/故障）** | ✅ **完成（选做）** | `main.c` 的 `Run_CurrentState` / `Run_ClearFault` / `Run_ToggleAuto` |
| A1 | 运动学逆解 | ✅ 完成（选做） | `app_kinematics.c`；已加入固件构建，上电打印可达/奇异/越限三种判定；单测 18 项往返 |
| T5b | Custom HID 双向通讯 | 未做（选做） | — |
| A2 | 自制控制器 | 未做（选做） | — |

### 选做项 T6 说明

四态显式化：`手动 / 自动 / 回零 / 故障`，状态由 `Run_CurrentState()` 单一真值来源推出，
优先级 `故障 > 回零 > 手动/自动`。切换只改状态变量并复位插补，**不写任何比较寄存器**，
所以切换瞬间不会甩关节。故障态只能靠「长按按键」或 `0x21=3` 显式复位，其余入口全部拒绝。
状态迁移图见 [docs/设计说明.md](docs/设计说明.md) §5，六条验收判据的实测记录见 [docs/实测数据汇总.md](docs/实测数据汇总.md)。

---

## 2 目录结构与评审导航

### 2.1 目录

```
MIN/
├─ Core/
│  ├─ Inc/          自研: app_joint.h app_motion.h app_profile.h app_link.h
│  │                      app_reporter.h app_kinematics.h protocol.h
│  │                      bsp_usb_cdc.h mpu6050.h
│  │                CubeMX: main.h tim.h i2c.h usart.h gpio.h stm32f1xx_hal_conf.h
│  └─ Src/          对应 .c + CubeMX 生成的外设初始化（tim/i2c/usart/gpio/msp/it）
├─ USB_DEVICE/      CubeMX 生成的 USB Device（CDC）；只改了 usbd_cdc_if.c 的 USER CODE 区
├─ Middlewares/     ST USB Device Library
├─ Drivers/         HAL 库 + CMSIS
├─ tests/host/      主机端单元测试（gcc 直接编译，不接硬件）
│                   test_protocol.c   协议 30 项
│                   test_kinematics.c 逆解 18 项往返校验
├─ docs/            设计说明、供电与接口安全检查表、原理图标注图、实测数据汇总、采购清单
├─ cmake/           工具链与 CubeMX 生成的构建描述（不得手改）
├─ .vscode/         launch / tasks / settings（Cortex-Debug + OpenOCD）
├─ CMakeLists.txt   根构建脚本
├─ CMakePresets.json
├─ MIN.ioc          CubeMX 工程文件（评审会用它对照片重新生成）
├─ AI.MD            AI 使用记录（与 `git log --grep="^AI:"` 逐条对应）
└─ startup_stm32f103xb.s / STM32F103xx_FLASH.ld
```

> 说明：`bsp_usb_cdc.c` 是唯一的 `bsp_` 文件——其它外设（PWM/I²C/USART/GPIO/时基）都由
> CubeMX 生成在 `tim.c` / `i2c.c` / `usart.c` / `gpio.c` / `stm32f1xx_it.c` 里，
> 再在 `main.c` 里用薄封装（`Pwm_SetPulse()` 等）调用，没有额外套一层。

### 2.2 按评分项导航

| 评分项 | 去哪看 |
|---|---|
| **G1 构建可复现** | §4 的命令；`CMakeLists.txt`、`CMakePresets.json` |
| **G2 仓库规范** | `README.md`（本文）、`AI.MD`、`.gitignore`；`git log --oneline` |
| **G3 代码组织** | `Core/Src/`：`app_*.c` 业务层 / `protocol.c` 协议层 / `bsp_usb_cdc.c` 驱动层 / `mpu6050.c` 组件层 |
| **G4 注释** | 每个自研 `.c` 顶部有模块说明块；关键算法处写的是"为什么这么算"，不是"这行干什么" |
| **G5 抽代码讲解** | 见 2.3 按功能定位 |
| **D 文档与采购** | `docs/` 六个文件 |

### 2.3 按功能定位（答辩抽代码用）

| 想检验的功能 | 直接打开 |
|---|---|
| PWM 频率与 0.5µs 分辨率怎么来的 | `Core/Src/tim.c`（PSC/ARR 配置）+ `main.c` 的 `Pwm_SetPulse()` |
| 角度↔脉宽映射、四轴全部标定参数 | `Core/Src/app_joint.c` 的 `g_app_joint[]` 表（一张表就是全部参数）|
| 插补算法（200Hz、梯形 / S 曲线、四轴同起同停） | `Core/Src/app_motion.c` + `app_profile.c` |
| 协议帧格式、CRC8、错帧重同步 | `Core/Src/protocol.c`；单测 `tests/host/test_protocol.c` |
| USB CDC 收发、为什么不阻塞 | `Core/Src/bsp_usb_cdc.c` + `USB_DEVICE/App/usbd_cdc_if.c` 的 `CDC_Receive_FS` |
| 40Hz 上报、缓冲满丢最旧 | `Core/Src/app_reporter.c` |
| 收帧分发、3 秒超时、急停锁存 | `Core/Src/app_link.c` |
| 姿态检测、零偏校准、I²C 死锁九时钟恢复 | `Core/Src/mpu6050.c` |
| 状态机（T6：手动/自动/回零/故障） | `main.c` 的 `Run_CurrentState()` / `Run_ToggleAuto()` / `Run_ClearFault()` |
| 运动学逆解（选做 A1） | `Core/Src/app_kinematics.c`；上电自检在 `main.c` 的 `Run_KinSelfTest()`；单测 `tests/host/test_kinematics.c` |
| USB 必须 48MHz 的修复 | `main.c` 的 `USER CODE BEGIN SysInit`（`RCC_USBCLKSOURCE_PLL_DIV1_5`）|
| 越界钳位自测（只算不发） | `main.c` 的 `Run_TestClamp()` |

---

## 3 环境与版本

| 工具 | 版本 | 说明 |
|---|---|---|
| STM32CubeMX | 6.18.1 | 任务书要求 ≥6.12 才能选 CMake 工具链 |
| STM32Cube FW_F1 | V1.8.7 | HAL 库 |
| arm-none-eabi-gcc | 15.2.1（xPack） | 交叉编译器 |
| CMake | 4.4.5 | 任务书要求 ≥3.22 |
| Ninja | 1.13.2 | 构建器 |
| OpenOCD | 0.12.0（xPack） | 配合 ST-Link V2 下载/调试 |
| 调试器 | ST-Link V2（SWD 四线） | OpenOCD 或 `STM32_Programmer_CLI` 烧录 |
| 串口工具 | CH340 USB-TTL | 只看 115200 调试打印，不参与协议 |

便携工具链位于 `E:\MR_round2\toolchain\`，验证：`powershell -ExecutionPolicy Bypass -File E:\MR_round2\toolchain\check-env.ps1`

---

## 4 怎么编译

```bash
# Debug（调试用，-Og）
cmake --preset Debug
cmake --build --preset Debug

# Release（演示/验收用，-O2）
cmake --preset Release
cmake --build --preset Release
```

产物：`build/Debug/MIN.elf`、`build/Release/MIN.elf`

资源占用（实测，两个预设均**零警告**）：

| 预设 | RAM | FLASH |
|---|---|---|
| Debug | 8424 B (41.13%) | 65376 B (99.76%) |
| Release | 8424 B (41.13%) | 45716 B (69.76%) |
> 说明：Debug 预设是 `-Og` 不做优化，USB 协议栈与 HAL 占了大头，加了 A1 逆解（浮点三角，
> F103 无 FPU 需软件浮点库）之后已接近 64 KB 上限。**实机演示与烧录用 Release 预设**（69.76%）。


没有 CMake Presets 支持时的等价命令（**注意必须给工具链文件，否则会抓到宿主 gcc 导致 C17 报错**）：

```bash
cmake -S . -B build/Debug -G Ninja -DCMAKE_BUILD_TYPE=Debug \
      -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake
cmake --build build/Debug
```

> 已在干净目录验证：`git clone` 后 `cmake --preset Release` + `cmake --build --preset Release` 一次通过（任务书 G1）。

---

## 5 接线表

### 5.1 时钟与调试

| 功能 | 引脚 | 说明 |
|---|---|---|
| HSE 晶振 | PD0 / PD1 | 板载 8MHz，PLL×9 → 72MHz |
| SWDIO | PA13 | ST-Link |
| SWCLK | PA14 | ST-Link |

### 5.2 全部接线（当前实机）

| 功能 | 引脚 | 参数 | 说明 |
|---|---|---|---|
| 底座舵机 J1 | **PA6** | TIM3_CH1，50Hz | 丝印 `A6` |
| 肩关节舵机 J2 | **PA7** | TIM3_CH2，50Hz | 丝印 `A7` |
| 肘关节舵机 J3 | **PB0** | TIM3_CH3，50Hz | 丝印 `B0` |
| 夹爪舵机 J4 | **PB1** | TIM3_CH4，50Hz | 丝印 `B1` |
| MPU6050 SCL | PB6 | I²C1 400kHz | 模块自带 4.7kΩ 上拉 |
| MPU6050 SDA | PB7 | I²C1 400kHz | — |
| USB D− / D+ | PA11 / PA12 | USB Device FS（CDC） | 板载 micro-USB 口 |
| LED（板载） | PC13 | GPIO 推挽 | **低电平点亮** |
| 按键 | PA0 | GPIO 输入 + 内部上拉 | 按下接 GND，无需外接电阻 |
| 调试串口 TX | PA9 | USART1 TX，115200 8N1 | 接 CH340 的 RXD |
| 调试串口 RX | PA10 | USART1 RX | 接 CH340 的 TXD（可不用） |

> 舵机三针：**棕 = GND，红 = 5V，橙 = 信号**。

### 5.3 供电拓扑（重要）

```
12V/3A 适配器 ── DC 5.5×2.1 插头 ──► 双路电源模块 IN
                                      │
                     ┌────────────────┴────────────────┐
                     ▼                                 ▼
              5V / 3A 输出 ──► 四只 SG90 的 VCC      GND ──► 舵机 GND
                     │                                 │
                 1000µF 电解电容                        └──► 主控板 G（共地！）
                 （并在 5V 与 GND 之间，负极接 GND）
```

- **舵机独立供电，绝不从主控板 3.3V / 5V 取电**（任务书 1.4 硬性要求）
- **主控 GND 与舵机电源 GND 必须短接**，否则 PWM 没有共同参考电平，舵机会乱抖
- 1000µF 电容吸收四只舵机同时起动的电流冲击；白边/金边为负极，接反会鼓包
- 上电顺序：**先接地 → 再给舵机上电 → 最后给主控上电**；断电顺序相反
- 调试时用 USB 供主控 + 12V 供舵机；**接了 USB 就不要同时接 ST-Link 的 3.3V**

---

## 6 协议实现说明（T5a）

### 6.1 帧格式（任务书附件一 V1.0）

```
A5 | 类型 | 载荷长度 N | 载荷 N 字节 | CRC8
```

- 多字节字段**小端**；角度单位 0.1°，int16（900 = 90.0°）
- CRC8：多项式 `0x07`、初值 `0x00`、不反射、输出不异或，覆盖第 0 字节到第 3+N-1 字节

### 6.2 消息

| 类型 | 名称 | 方向 | 载荷 | 频率 |
|---|---|---|---|---|
| 0x10 | 状态上报 | 设备→上位机 | 19 字节：q1~q4 实际(0~7)、q1~q4 目标(8~15)、pitch(16~17)、status(18) | 40Hz |
| 0x20 | 目标角度 | 上位机→设备 | 11 字节：四轴目标(0~7)、duration(8~9)、profile(10) | 按需 |
| 0x21 | 模式切换 | 上位机→设备 | 1 字节：0手动/1自动/2回零/3清故障 | 事件 |
| 0x22 | 急停 | 上位机→设备 | 1 字节：1=急停 | 事件 |
| 0x23 | 心跳 | 双向 | 1 字节序号，原样回发 | 1Hz |
| 0x24 | 版本 | 双向 | 2 字节，设备回 `0x01, 0x00` | 连接时一次 |

status 位：bit0 自动 / bit1 回零中 / bit2 故障 / bit3 运动 / bit4 I²C 失效 / bit5 指令超时 / bit6~7 保留为 0。

### 6.3 分层

```
usbd_cdc_if.c (CDC_Receive_FS 回调)
        │  只把字节塞进环形缓冲
        ▼
bsp_usb_cdc.c  ──── 256 字节接收环形缓冲（满则丢最旧）
        │
        ▼
app_link.c  ──── 逐字节喂 protocol.c 解析器 → 分发 → 更新命令与 3 秒超时标志
        │
        ├──► main.c 的 Run_LinkTick：目标角/模式/急停生效
        │
        ▼
app_reporter.c ── 40Hz 组 19 字节状态帧 → 512 字节发送环形队列
        │
        ▼
bsp_usb_cdc.c  ── CDC_Transmit_FS（静态暂存区 + TxState 忙判断）
```

**关键设计：**

| 设计点 | 原因 |
|---|---|
| 解析器完全脱离 HAL（`protocol.c` 可在 PC 上跑单测） | 协议与传输层解耦，换 HID 时只改传输层 |
| CRC 错只丢 **1 字节**重新找帧头 | 避免在一个坏帧后整体错位，下一个好帧能立刻恢复 |
| 发送用**静态暂存区** | `CDC_Transmit_FS` 只传指针不拷贝，函数返回后缓冲区被复用会发出乱数据 |
| 发送**不平阻塞** | 上位机没连上时不能卡住 200Hz 插补节拍；队列满时丢最旧 |
| 收字节在**中断**、解析在**主循环** | 中断里只做搬运，避免在 ISR 里跑 memmove |
| 连续 3 秒没收到 0x20 / 心跳 → 置 bit5 并保持姿态 | 任务书「时序与超时」表 |
| 急停后只有 `0x21=3` 能解除 | 任务书「仅允许 0x21 填 3 复位」 |

### 6.4 自测

`tests/host/test_protocol.c` 在 PC 上跑协议层单测（30 项全过），并逐字节比对任务书附件一的 5 个示例帧（状态帧 CRC `A8`、目标帧 `AB`、模式 `82`、急停 `36`、版本 `4B`）。

> 注：任务书 0x20 示例帧写作 `A5 20 08 ...`，长度字段 `0x08` 与 11 字节载荷不符（按 11 字节算 CRC 才是示例的 `AB`），实现按 **0x0B** 处理，属文档笔误。

---

## 7 已实现功能说明

### 7.1 T1 角度→脉宽映射

- TIM3：`PSC=35` → 72MHz/36 = 2MHz → 1 计数 = 0.5µs；`ARR=39999` → 40000×0.5µs = **20ms = 50Hz**
- 比较值 = `脉宽(µs) × 2`，所以脉宽分辨率 0.5µs，优于任务书要求的 1µs
- 映射**全程整数**（先乘后除 + 四舍五入）：`pulse = pulse_min + (angle - angle_min) × (pulse_max - pulse_min) / (angle_max - angle_min)`
  - 理由：F103 无 FPU，浮点在 200Hz 插补里抖动大且不可复现；整数运算结果可逐位复算
- `app_joint_angle_to_pulse()` 先夹角度再夹脉宽（双保险），保证**任何输入都不会输出超出舵机行程的脉宽**

### 7.2 T2 插补

- **同步策略：四轴共用同一个归一化进度 `pm`（0~1000）**
  `out[i] = start[i] + (target[i] - start[i]) × pm / 1000`
  走得远的轴每拍走得多、走得近的走得少，`pm=1000` 时**同时到位**——这就是「同起同停」的实现方式（任务书要求起止差 ≤20ms，实测 0ms）
- 起点取**当前输出角**而非上次目标角 → 运动中途改目标不会跳变
- 速度规划 `app_profile.c`：0 阶跃 / 1 梯形 / 2 S 曲线，输出 0~1000 的归一化进度
  - 梯形：加速 1/4、匀速 1/2、减速 1/4，峰值速度 4/3 倍，**加速度恒定**
  - S 曲线：`y = 3x² − 2x³`（smoothstep），速度呈钟形、起停加速度为 0，**最柔和**
  - 两者都保证**相邻两拍增量连续无阶跃**（任务书 T2 判据），主机端逐拍模拟已验证：梯形单拍最大增量 5‰、S 曲线 6‰，且无负增量
- 插补周期 `APP_MOTION_TICK_MS = 5`（**200Hz**，任务书要求 ≥200Hz）
- 限速：`APP_MOTION_MAX_RATE_D01_PER_S = 4000`（400°/s，SG90 空载 600°/s 取保守值），时长下限 80ms、上限 8000ms

### 7.3 T3 标定与限位

四轴标定值（`app_joint.c` 的 `g_app_joint[]`）：

| 关节 | 实测顶住点 | 采用范围 | 零位 | 可达角度 |
|---|---|---|---|---|
| 底座 J1 | 1050 / 2400 µs | **1100 ~ 2350 µs** | 1725 µs | −56.3° ~ +56.3° |
| 肩 J2 | 600 / 1350 µs | **650 ~ 1300 µs** | 975 µs | −29.3° ~ +29.3° |
| 肘 J3 | 500 / 2500 µs | **550 ~ 2450 µs** | 1500 µs | −85.5° ~ +85.5° |
| 夹爪 J4 | 1450 / 1600 µs | **1470 ~ 1580 µs** | 1525 µs | −5.0° ~ +5.0° |

**三条设计理由（答辩要点）：**

1. **限位来自机械结构，不是舵机极限** —— 实测顶住点两边各留 50µs（夹爪留 20µs，因为它的机械行程只有 150µs），留余量防堵转发热与塑料齿磨损；重装舵机必须重测。
2. **零位取安全行程中点**，不取舵机出厂中位 —— 出厂中位落在极限附近时（本机 J2 就是），上电回零会直接顶死堵转；取中点后两向余量对称，插补加减速也对称。答辩口径：*每个关节的零位由标定得出，真实机械臂都有 offset*。
3. **越界钳位 + 状态位** —— 目标超限时输出被夹到上下限、置 status bit2，并记录哪个轴发生越界；自测用「只算不发」的方式对比 `amax+30°` 与 `amin−30°` 对应的脉宽是否恰好等于上下限，不驱动舵机。

### 7.4 T4 姿态检测（已知限制）

**已实现：** I²C1 400kHz 读 MPU6050 的加速度与角速度（一次连读 14 字节），静止零偏校准、一阶低通滤波、安装零点、合矢量校验（连读 3 次取最接近 1g 的那拍）、`pitch = atan2(ax, az)`、I²C 连续失败 1 秒进安全态（停输出 + 置 bit4|bit2，恢复自动解除）。

**未达标：** 目标角与实测倾角的跟随比例只有 **0.115**（≈cos83°），误差 25~85°，不满足任务书 ≤3°。

**已排除的原因（用数据判断，不是猜）：**

| 假设 | 预期特征 | 实测 | 结论 |
|---|---|---|---|
| 零点偏差 | 整体平移，但仍是 1:1 | 跟随比例 0.115 | 排除 |
| 符号接反 | −1:1 | 0.115 | 排除 |
| 行程系数错 | 0.5~0.8 且严格线性 | 0.115 且不线性 | 排除 |
| 代码错 | — | 静止读数稳定 ±0.5°，手推机械臂读数随动 | 排除 |
| **敏感轴与关节轴不平行** | **cos 投影衰减** | **cos83° = 0.12** | **根因** |

即：模块装在大臂上时，`Y 轴`（`atan2(ax,az)` 的旋转轴）与肩关节转轴夹角约 83°，重力在 X-Z 平面的投影只随 12% 的转动变化。修法是改机械安装（把模块贴到与关节轴严格平行的面上），本次考核时间不足未做，**功能代码本身完整可运行**。

任务书允许无传感器时 pitch 填 0，因此本项不阻塞 T2/T5a 的验收。


**三次重复测量（同日连续 3 次，目标位移 25°~30°）**

| 步骤 | 第 1 次 | 第 2 次 | 第 3 次 | 极差 | 跟随比 |
|---|---|---|---|---|---|
| 肩抬高 +25° | +6.2° | +10.1° | +8.4° | 3.9° | 25% / 40% / 34% |
| 肩压低 −25° | −13.8° | −17.5° | −17.9° | 4.1° | 55% / 70% / 72% |
| 肘伸出 +30° | +2.0° | +4.8° | +4.6° | 2.8° | 7% / 16% / 15% |
| 肘收回 −30° | −7.5° | −5.9° | −4.9° | 2.6° | 25% / 20% / 16% |
| 回零 0° | −3.4° | −1.5° | −1.4° | 2.0° | — |

**判定依据**（为什么确认这是机械限制、不是软件 bug）：

1. **重复性好**：位移 25°~30°，三次极差只有 2.0°~4.1° → 不是噪声、不是接线松动、不是胶带晃。
2. **误差正比于位移**：回零时误差仅 1.4°~1.5°（接近判据），位移越大误差越大 → 是**比例系数**问题，不是零点偏。
3. **两关节跟随比不同**（肩 55%~72%，肘 7%~16%）。若只是敏感轴与关节轴不平行，两关节应得到**同一个** cos 值；
   实际不同，说明传感器所在的中间连杆对两个关节的转角传递关系本身就不同——这是并联四杆的结构特性，软件无法补偿。
4. `|a|` 全程 977~1017 mg，排除采样异常。

**没有做的事**：没有用"增益系数"把实测值硬拗成目标值。那样表格会好看，但测的就不是该关节的角度了。

### 7.5 关键取舍汇总

| 取舍 | 原因 |
|---|---|
| 不用 `printf` 重定向，用 `vsnprintf` + `HAL_UART_Transmit` | CubeMX 的 `syscalls.c` 里 `_write` 是空实现；且 `printf` 走 USB 会阻塞控制节拍（任务书明令禁止） |
| LED 用时间戳而非 `HAL_Delay` | `HAL_Delay` 阻塞主循环，加了 PWM/I²C/USB 后会掉线与抖动 |
| 时钟走 HSE + PLL | USB 需要精确 48MHz（72÷1.5），HSI 做不到 |
| 标定模式下 T4 打印降到 5 秒一行 | 否则姿态流水会把 `[CAL]` 的关键反馈冲掉 |
| `Cal_*` / `Run_*` 两套代码用 `#if` 裁剪 | 两种模式共存的未使用变量会触发 `-Wunused`，任务书要求零警告 |
| `CMAKE_C_STANDARD` 写在 `project()` 之后 | 写在前面时干净目录配置会失败（工具链还没加载，抓不到 `-std=c17`） |
| Debug `-Og` / Release `-O2` 在根 CMakeLists 里追加 | `cmake/gcc-arm-none-eabi.cmake` 由 CubeMX 生成、不得手改，它给的是 `-O0 -g3` / `-Os` |

---

## 8 调试

- **烧录**：VSCode 按 **F5**（Cortex-Debug + OpenOCD + ST-Link），或跑 `flash (ST-LINK)` 任务
- **看自检打印**：CH340 USB-TTL 接 PA9/PA10，115200 8N1
- **看协议帧**：板子 micro-USB 直连电脑，用上位机或 `tools/t5a_monitor.py`
  > 接了 micro-USB 之后请拔掉 ST-Link 的 3.3V，避免两路电源顶在一起

`.vscode/launch.json` 的 `armToolchainPath` 与 `serverpath` 为绝对路径；**不要加 `runToEntryPoint`**，否则每次 F5 都会停在 `main` 入口，CPU 停着会让人误判成「程序没跑」。

---

## 9 运行模式

`main.c` 第 75 行 `#define APP_RUN_MODE`：

| 取值 | 模式 | 用途 |
|---|---|---|
| `APP_MODE_CALIB` | 标定 | 单轴点动，找上下限（短按 +50µs / 中按 −50µs / 长按切轴） |
| `APP_MODE_RUN` | 运行 | 正常验收模式（上电回零 → 收协议帧 → 40Hz 上报） |
| `APP_MODE_ASSEMBLY` | 装配 | 四路恒定 1500µs，装摇臂用 |

运行模式下按键：**短按**=翻转 LED（T0 判据）、**中按**=打印一次状态、**长按**=越界钳位自测。
