/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <stdarg.h>
#include <string.h>

#include "mpu6050.h"      /* T4: MPU6050/MPU6500 姿态传感器（硬件 I2C，400kHz） */
#include "app_joint.h"    /* T1/T3: 关节标定表 + 角度/脉宽映射 */
#include "app_profile.h"  /* T2: 速度曲线（阶跃 / 梯形 / S 曲线） */
#include "app_motion.h"   /* T2: 四轴联动插补（200Hz） */
#include "app_link.h"     /* T5a: 上位机链路层（收帧 / 分发 / 判超时） */
#include "app_reporter.h" /* T5a: 40Hz 状态上报调度 */
#include "bsp_usb_cdc.h"  /* T5a: USB CDC 收发 */
#include "app_kinematics.h" /* A1: 运动学逆解（可选，上电自检会跑一遍） */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* ===== T0 板级自检用的状态 ===== */
static uint32_t s_led_ms     = 0;   /* LED 上次切换的时刻(ms) */
static uint8_t  s_led_on     = 0;   /* LED 当前状态：1=亮 0=灭 */
static uint8_t  s_blink_en   = 1;   /* 1=1Hz 闪烁  0=常亮 */
static uint8_t  s_key_raw    = 1;   /* 按键原始电平：1=松开 0=按下 */
static uint8_t  s_key_stable = 1;   /* 消抖后的稳定电平 */
static uint32_t s_key_ms     = 0;   /* 原始电平发生变化的时刻(ms) */

/* ===== 运行模式 =====
 * 同一个工程里放几种模式，靠下面这个宏切换。
 * 好处是都不用改 CubeMX 配置，行为差异全在软件里，答辩时也好讲。
 *
 *   APP_MODE_ASSEMBLY : 四路恒定 1500us，装摇臂时对中位用
 *   APP_MODE_CALIB    : T3 标定，单路点动，测出每个关节的真实安全行程
 *   APP_MODE_RUN      : 正式运行（T2 插补 / T5a 上报，后续接入）
 */
#define APP_MODE_ASSEMBLY  0
#define APP_MODE_CALIB     1
#define APP_MODE_RUN       2
/* 当前用哪个模式。要重测某个关节的行程就改成 APP_MODE_CALIB 重新编译；
 * 测完再改回 APP_MODE_RUN（T5a 接上位机时用的就是 RUN）。 */
#define APP_RUN_MODE       APP_MODE_RUN

/* ===== T3 标定用的状态 =====
 * 只记录「每个关节实际试到过的脉宽」，不改标定表 ——
 * 标定结束后由人把数字抄进 app_joint.c 的表里。
 * 这样表里的值永远是「经过人确认的」，代码不会自己偷偷改参数。 */
#if (APP_RUN_MODE == APP_MODE_CALIB)
static uint16_t s_cal_pulse[APP_JOINT_NUM];   /* 当前脉宽(us) */
static uint16_t s_cal_min[APP_JOINT_NUM];     /* 试到过的最小脉宽(us) */
static uint16_t s_cal_max[APP_JOINT_NUM];     /* 试到过的最大脉宽(us) */
static uint8_t  s_cal_axis = 0u;              /* 当前正在标定的轴 */

/* 标定时的硬边界：宁可夹住，也不能把 3000us 这种脉宽直接发给舵机 */
#define CAL_HARD_MIN_US  500u
#define CAL_HARD_MAX_US  2500u
#define CAL_STEP_US       50u    /* 一次点动多少微秒 */
#endif /* APP_RUN_MODE == APP_MODE_CALIB */

/* T4 姿态打印周期。
 * 标定模式下放慢到 5 秒一行 —— 2Hz 的姿态流水会把 [CAL] 的操作反馈冲掉，
 * 标定时最需要看清的是「我按了一下，脉宽变成多少」。
 * 正常运行时恢复 2Hz（和协议里 0.5s 的状态帧节奏一致）。 */
#define T4_PRINT_MS   (((APP_RUN_MODE) == (APP_MODE_CALIB)) ? 5000u : 500u)

/* ===== 按键事件 =====
 * 一个按键要做三件事，靠「按了多久」区分：
 *   短按 <300ms    : 当前轴 +50us
 *   中按 300~1000ms: 当前轴 -50us
 *   长按 >1000ms   : 切换到下一个轴
 * 这样不用加第二个按键，宿舍里也好操作。 */
typedef enum {
    KEY_EV_NONE = 0,
    KEY_EV_SHORT,     /* < 300ms  */
    KEY_EV_MEDIUM,    /* 300~1000ms */
    KEY_EV_LONG       /* > 1000ms */
} key_event_t;

static uint32_t s_key_down_ms = 0;    /* 按下时刻 */
static uint8_t  s_key_pressed = 0u;   /* 1 = 当前处于按下状态 */

/* ===== T3 运行态（APP_MODE_RUN） =====
 * 数据流：目标角(0.1°) -> 标定表换算 -> 脉宽(us) -> 比较寄存器
 * 中间夹两道保护：
 *   1. 越界钳位：目标角超出标定行程就夹到边界，并置状态位 bit2；
 *   2. 上电回零：开机先花 600ms 从 1500us 平滑走到各轴零位，
 *      而不是一步跳过去（一步跳会让肩关节猛甩一下，容易撞限位）。 */
#if (APP_RUN_MODE == APP_MODE_RUN)
static int16_t  s_run_tgt[APP_JOINT_NUM];   /* 目标角 0.1° */
static int16_t  s_run_act[APP_JOINT_NUM];   /* 实际角 0.1°（由输出脉宽反算） */
static uint16_t s_run_out[APP_JOINT_NUM];   /* 当前输出脉宽 us */
static uint8_t  s_run_ovr[APP_JOINT_NUM];   /* 1 = 该轴上次命令越界被钳位 */
static uint8_t  s_run_homing  = 1u;         /* 1 = 正在回零 */
static uint32_t s_run_home_ms = 0;          /* 回零起始时刻 */
static uint32_t s_run_tick_ms = 0;          /* 上次刷新输出的时刻 */
/* ===== T6 状态机 =====
 * 四个状态：手动 / 自动 / 回零 / 故障。
 * 为了不出现"两套真值"，这里只用一个 s_state 记「手动还是自动」，
 * 回零与故障由两个既有标志推出（s_run_homing / s_run_estop|s_run_fault），
 * 统一由 Run_CurrentState() 计算当前状态 —— 全工程只有一个状态来源。
 *
 * 迁移规则（答辩时会画成一张图）：
 *   手动 --中按--> 自动 --中按--> 手动         （来回切，不碰输出，所以不甩关节）
 *   手动/自动 --长按--> 保持本态（手动跑越界自测 / 自动跑 T4 对比）
 *   任意正常态 --0x21=2 或 上电--> 回零（600ms 线性斜坡，不允许一步跳）
 *   任意态 --0x22 急停 或 I²C 失效 1 秒--> 故障（冻结输出）
 *   故障 --长按 或 0x21=3--> 手动            （故障态只能"显式复位"退出）
 */
typedef enum {
    RUN_ST_MANUAL = 0,
    RUN_ST_AUTO   = 1,
    RUN_ST_HOMING = 2,
    RUN_ST_FAULT  = 3
} run_state_t;

static uint8_t  s_state        = RUN_ST_MANUAL;  /* 只在 MANUAL / AUTO 之间切 */
static uint8_t  s_run_fault   = 0u;         /* 1 = I²C 失效安全态：停止输出（状态位 bit4|bit2） */
static uint8_t  s_run_estop   = 0u;         /* 1 = 上位机急停：只能由 0x21 模式=3 清除 */
static uint32_t s_link_probe_ms = 0u;       /* USB 插拔检测节拍 */

/* T2 演示序列：短按按键跑一遍，答辩现场按一下就有一套连贯动作 */
typedef struct {
  int16_t  ang[APP_JOINT_NUM];   /* 目标角 0.1° */
  uint16_t dur_ms;               /* 走到这个姿势用多久 */
  uint8_t  profile;              /* 0=阶跃 1=梯形 2=S 曲线 */
  uint16_t hold_ms;              /* 到位后停多久再接下一步 */
} run_demo_step_t;

#define RUN_DEMO_STEPS  6u

static const run_demo_step_t k_demo[RUN_DEMO_STEPS] = {
  /*                        底座  肩   肘  夹爪   时长  曲线 停留 */
  { {   0,   0,    0,   0 },  800u, 2u, 300u },   /* 1 回中位 */
  { { 300, 150,  400,  30 }, 1200u, 2u, 400u },   /* 2 转向左前，伸出去 */
  { { 300, 250, -400,  30 }, 1200u, 2u, 400u },   /* 3 抬高，肘回收 */
  { { 300, 250, -400, -40 },  500u, 1u, 700u },   /* 4 夹紧（梯形，快一点像"抓住"）*/
  { {-300,  50,  350, -40 }, 1400u, 2u, 400u },   /* 5 大跨度甩到右后（肘行程先收一半，防撞桌面）*/
  { {   0,   0,    0,   0 }, 1200u, 2u, 800u },   /* 6 回中位收尾 */
};

static uint8_t  s_demo_run      = 0u;   /* 1 = 演示序列正在跑 */
static uint8_t  s_demo_idx      = 0u;   /* 当前第几步 */
static uint16_t s_demo_hold_ms  = 0u;   /* 当前这一步到位后要停多久 */
static uint32_t s_demo_hold_at  = 0u;   /* 停留开始的时刻 */

#define RUN_TICK_MS       APP_MOTION_TICK_MS   /* 插补周期 5ms = 200Hz（任务书 ≥200Hz）*/
#define MPU_FAIL_LIMIT    10u   /* 100ms × 10 = 1 秒，I²C 连续失败满 1 秒进安全态 */
#define RUN_HOME_MS      600u      /* 上电回零时长 */
#define RUN_HOME_FROM_US 1500u     /* 回零起点：舵机上电时的默认中位 */
#endif /* APP_RUN_MODE == APP_MODE_RUN */


/* ===== T4 姿态检测 ===== */
static uint8_t  s_mpu_state    = 0;   /* 1 = 初始化成功，允许采样 */
static uint8_t  s_mpu_fail     = 0;   /* 连续失败次数，用于判定进入安全态 */
static uint32_t s_mpu_ms       = 0;   /* 上次采样时刻 */
static uint32_t s_mpu_print_ms = 0;   /* 上次打印时刻 */
static int16_t  s_pitch_ref    = 0;   /* 回零姿态下的 pitch，当作安装零点 0.1° */
static int16_t  s_pitch_y_ref  = 0;   /* 同一时刻的 atan2(ay,az) 路，诊断用 */
static uint8_t  s_pitch_ref_ok = 0u;  /* 1 = 已记录安装零点 */
static int16_t  s_pitch_filt   = 0;   /* 一阶低通后的 pitch 0.1° */
static uint8_t  s_pitch_filt_ok = 0u; /* 1 = 滤波器已初始化 */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void        T0_Printf(const char *fmt, ...);
static const char *T0_ResetCause(void);
static void        T0_SelfTest(void);
static void        T0_SetLed(uint8_t on);
static void        T0_BlinkLoop(void);
static key_event_t Key_Scan(void);
static void        Pwm_SetPulse(uint8_t axis, uint16_t pulse_us);
#if (APP_RUN_MODE == APP_MODE_CALIB)
static void        Cal_Init(void);
static void        Cal_ApplyAll(void);
static void        Cal_Jog(int16_t delta_us);
static void        Cal_NextAxis(void);
static void        Cal_Loop(void);
#endif
#if (APP_RUN_MODE == APP_MODE_RUN)
static void        Run_Init(void);
static void        Run_Loop(void);
static uint8_t     Run_SetAngle(uint8_t axis, int16_t angle_d01);
static uint8_t     Run_StatusByte(void);
static int16_t     Pitch_RelValue(void);
static void        Run_PrintStatus(void);
static void        Run_TestClamp(void);
static void        Run_PrintAngle(const char *tag, int16_t angle_d01);
static void        Run_DemoStart(void);
static void        Run_DemoTick(uint32_t now);
#endif
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  /* USB 时钟必须是准确的 48MHz，否则主机枚举失败，设备管理器只显示
   * "无法识别的 USB 设备"。CubeMX 这次把 USB 预分频配成了 PLL÷1（72MHz），
   * 超出 USB PHY 的上限；这里在 MX_USB_DEVICE_Init() 之前改成 ÷1.5：
   *   72 MHz ÷ 1.5 = 48 MHz
   * 放在 USER CODE 区，CubeMX 重新生成工程时不会被覆盖，因此 .ioc 里
   * 那处配置即使还是 ÷1，重新生成的工程也是好的。 */
  {
    RCC_PeriphCLKInitTypeDef s_usb_clk = {0};

    s_usb_clk.PeriphClockSelection = RCC_PERIPHCLK_USB;
    s_usb_clk.UsbClockSelection    = RCC_USBCLKSOURCE_PLL_DIV1_5;
    (void)HAL_RCCEx_PeriphCLKConfig(&s_usb_clk);
  }
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_I2C1_Init();
  MX_TIM3_Init();
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 2 */
  T0_SelfTest();          /* T0: 串口打印工程名 / 系统时钟 / 复位原因 */

  /* T1: 启动 TIM3 四路 PWM。
   * CubeMX 只做"配置"（时钟、预分频、周期、引脚复用），
   * 不会自动"启动"输出 —— 不调 HAL_TIM_PWM_Start 的话引脚一直是低电平。 */
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);

  /* 上电先给四路一个确定的位置。
   * 舵机在没收到脉冲时是"软"的（不输出力矩、不保持），
   * 所以每次上电都必须先发零位脉宽，让它到一个已知姿态，
   * 否则机构会停在断电前的位置，第一次动的时候不知道会甩到哪。 */
#if (APP_RUN_MODE == APP_MODE_CALIB)
  Cal_Init();
#elif (APP_RUN_MODE == APP_MODE_RUN)
  Run_Init();
#else
  for (uint8_t i = 0u; i < APP_JOINT_NUM; i++) {
    Pwm_SetPulse(i, g_app_joint[i].pulse_zero_us);
  }
#endif

  /* T4: 探活 + 初始化 + 静止零偏校准。
   * 校准必须在"模块静止、目标姿态"下做，所以放在开机初始化阶段，
   * 而不是运行中等——运行中机构在动，采到的"零偏"里混着运动加速度。 */
  if (mpu6050_init() != 0u) {
    if (mpu6050_calibrate(100u) != 0u) {
      s_mpu_state = 1u;
      T0_Printf("[T4] MPU6050 ok, addr=0x%02X, WHO_AM_I=0x%02X%s, I2C=%luHz\r\n",
                (unsigned)mpu6050_addr(), (unsigned)mpu6050_who_raw(),
                (mpu6050_who_raw() == 0x68u) ? "" : " (兼容片)", 
                (unsigned long)mpu6050_bus_hz());
      T0_Printf("[T4] 零偏校准完成；az 均值=%d，安装方向 Z%s\r\n",
                (int)mpu6050_az_mean(),
                (mpu6050_az_sign() > 0.0f) ? "朝上" : "朝下(已自动翻正)");
      if (mpu6050_pitch_valid() == 0u) {
        T0_Printf("[T4] 警告：校准时 Z 轴没吃到重力，pitch 不可信 —— 把模块平放后按复位重校\r\n");
      }
    } else {
      T0_Printf("[T4] MPU6050 通信正常但校准失败\r\n");
    }
  } else {
    /* 初始化失败时先报芯片 ID，再扫一遍总线：
     * 有 ID 说明总线和片子都是好的，问题在型号/速率；
     * 没 ID 且扫到设备说明"地址应答但读不出"，典型是线太长/速率太高。 */
    uint8_t hit[8];
    uint8_t n = mpu6050_scan(hit, 8u);

    T0_Printf("[T4] MPU6050 初始化失败，WHO_AM_I=0x%02X，I2C=%luHz\r\n",
              (unsigned)mpu6050_who_raw(), (unsigned long)mpu6050_bus_hz());
    T0_Printf("[T4] 总线扫描：发现 %u 个设备\r\n", (unsigned)n);
    for (uint8_t i = 0u; (i < n) && (i < 8u); i++) {
      T0_Printf("[T4]   0x%02X 有应答\r\n", (unsigned)hit[i]);
    }
    if ((n > 0u) && (mpu6050_who_raw() == 0u)) {
      T0_Printf("[T4] 地址能应答但寄存器读不出：多半是 400kHz 太快（面包板长线），代码已自动降速重试\r\n");
    }
  }
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
#if (APP_RUN_MODE == APP_MODE_CALIB)
    Cal_Loop();           /* T3 标定：短按 +50us / 中按 -50us / 长按切轴 */
#elif (APP_RUN_MODE == APP_MODE_RUN)
    Run_Loop();           /* T3 运行：回零、角度->脉宽、越界钳位、按键自测 */
#endif

    /* T4: 每 100ms 采一次姿态，每 500ms 打印一行（打印太频繁会拖慢控制节拍） */
    if ((HAL_GetTick() - s_mpu_ms) >= 100u) {
      s_mpu_ms = HAL_GetTick();

      if (s_mpu_state != 0u) {
        if (mpu6050_update() == 0u) {
          if (s_mpu_fail < 255u) {
            s_mpu_fail++;
          }
        } else {
          s_mpu_fail = 0u;
          /* 一阶低通：机械臂一动，加速度会被当成重力，pitch 会瞬间跳几十度。
           * 取 1/4 权重平滑，约 4 拍（400ms）跟上真实变化，抖动压掉大半。 */
          {
            int16_t raw = mpu6050_last()->pitch_d01;
            if (s_pitch_filt_ok == 0u) {
              s_pitch_filt    = raw;
              s_pitch_filt_ok = 1u;
            } else {
              s_pitch_filt = (int16_t)((int32_t)s_pitch_filt
                                       + (((int32_t)raw - (int32_t)s_pitch_filt) / 4));
            }
          }
          if ((s_mpu_ms - s_mpu_print_ms) >= T4_PRINT_MS) {
            const mpu6050_sample_t *s = mpu6050_last();
            s_mpu_print_ms = s_mpu_ms;
            /* pitch 用 0.1° 整数打印，和协议里的单位一致，省得心算小数 */
            T0_Printf("[T4] pitch=%d filt=%d rel=%d(0.1deg) ax=%d ay=%d az=%d\r\n",
                      (int)s->pitch_d01, (int)s_pitch_filt, (int)Pitch_RelValue(),
                      (int)s->ax, (int)s->ay, (int)s->az);
          }
        }
      }
    }

    T0_BlinkLoop();       /* 1Hz 闪烁（非阻塞，内部查 HAL_GetTick） */
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB;
  PeriphClkInit.UsbClockSelection = RCC_USBCLKSOURCE_PLL;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* ==================================================================
 *  T0 板级自检
 *
 *  做三件事：
 *    1. 上电通过 USART1(115200 8N1) 打印 工程名 / 系统时钟 / 复位原因
 *    2. LED(PC13) 以 1Hz 闪烁
 *    3. 按键(PA0) 切换「闪烁 ⇄ 常亮」
 *
 *  为什么不用 printf 重定向：
 *    GCC + newlib 重定向 printf 要实现 _write，还要处理 -specs=nano.specs
 *    的桩函数冲突（CubeMX 生成的 syscalls.c 里 _write 是个空实现，printf
 *    会"成功"但什么都不发）。这里直接用 vsnprintf 格式化到栈缓冲，再用
 *    HAL_UART_Transmit 发出去，不依赖任何桩函数。
 *
 *  为什么不用 HAL_Delay 做闪烁：
 *    HAL_Delay 是阻塞的，会卡住整个主循环。这里用 HAL_GetTick() 比对时间戳，
 *    每圈都瞬间返回，属于"协作式调度"的写法 —— 后面加 PWM、I2C、USB 时
 *    主循环不能被任何一处阻塞，否则 USB 会掉线、舵机会抖。
 * ================================================================== */

/* 格式化打印到 USART1 */
static void T0_Printf(const char *fmt, ...)
{
  char    buf[128];
  va_list ap;
  int     n;

  va_start(ap, fmt);
  n = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);

  if (n <= 0) {
    return;
  }
  if (n >= (int)sizeof(buf)) {
    n = (int)sizeof(buf) - 1;          /* 超长就截断，不溢出 */
  }
  (void)HAL_UART_Transmit(&huart1, (uint8_t *)buf, (uint16_t)n, 100U);
}

/*
 * 复位原因：读 RCC_CSR 里的标志位。
 * 多个标志可能同时置位（上电时 PORRST 和 PINRST 通常都是 1），
 * 所以按"最具体 → 最笼统"的顺序全部拼出来，信息量最大。
 */
static const char *T0_ResetCause(void)
{
  static char buf[48];

  buf[0] = '\0';

  if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST) != 0U) { (void)strcat(buf, "IWDG "); }
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_WWDGRST) != 0U) { (void)strcat(buf, "WWDG "); }
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST)  != 0U) { (void)strcat(buf, "SOFT "); }
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_PORRST)  != 0U) { (void)strcat(buf, "POR ");  }
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_PINRST)  != 0U) { (void)strcat(buf, "PIN ");  }
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_LPWRRST) != 0U) { (void)strcat(buf, "LPWR "); }

  if (buf[0] == '\0') {
    (void)strcpy(buf, "UNKNOWN");
  }
  return buf;
}

/* PC13 的板载 LED 是低电平点亮 */
static void T0_SetLed(uint8_t on)
{
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13,
                    (on != 0U) ? GPIO_PIN_RESET : GPIO_PIN_SET);
  s_led_on = on;
}

static void T0_SelfTest(void)
{
  T0_Printf("\r\n");
  T0_Printf("============ CVIR ec-round2 / T0 ============\r\n");
  T0_Printf("project : MIN (STM32F103C8T6)\r\n");
  T0_Printf("sysclk  : %lu Hz\r\n", (unsigned long)HAL_RCC_GetSysClockFreq());
  T0_Printf("hclk    : %lu Hz\r\n", (unsigned long)HAL_RCC_GetHCLKFreq());
  T0_Printf("pclk1   : %lu Hz\r\n", (unsigned long)HAL_RCC_GetPCLK1Freq());
  T0_Printf("pclk2   : %lu Hz\r\n", (unsigned long)HAL_RCC_GetPCLK2Freq());
  T0_Printf("reset   : %s\r\n", T0_ResetCause());
  T0_Printf("protocol: v1.0 (CRC8 poly 0x07)\r\n");
  T0_Printf("build   : %s %s\r\n", __DATE__, __TIME__);
  T0_Printf("============================================\r\n\r\n");

  /* 读完必须清标志，否则下次上电读到的还是这一次的记录 */
  __HAL_RCC_CLEAR_RESET_FLAGS();

  /* 上电签名：快闪 3 下（100ms 亮 / 100ms 灭）。
   * 旧固件没有这个动作，所以"上电瞬间快闪 3 下"就证明烧进去的是新程序。 */
  for (uint32_t i = 0; i < 3U; i++) {
    T0_SetLed(1U);
    HAL_Delay(100U);
    T0_SetLed(0U);
    HAL_Delay(100U);
  }
  s_led_ms = HAL_GetTick();
}

static void T0_BlinkLoop(void)
{
  uint32_t now = HAL_GetTick();

  /* LED：1Hz 闪烁（500ms 翻转一次）。
   * 它在这里的作用是"心跳" —— 只要还在闪，就说明主循环没被卡死。
   * 这一条在调试时非常好用：程序一卡（比如死等 I2C），灯立刻就不闪了。 */
  if (s_blink_en != 0U) {
    if ((now - s_led_ms) >= 500U) {
      s_led_ms = now;
      T0_SetLed((uint8_t)(!s_led_on));
    }
  }
}

/*
 * 按键扫描：20ms 消抖 + 按住时长分类。
 *
 * 为什么按下/松开都要消抖：
 *   机械按键在按下和松开两个瞬间都会抖十几个 ms，只对下降沿消抖的话，
 *   松开时的一次抖动可能被当成"又按了一次"。
 *   这里对"电平变化"统一消抖，得到干净的 s_key_stable，再按边沿处理。
 *
 * 为什么在"松开"时才判定长按：
 *   这样一次按键只产生一个确定的结论，不会出现"按到 1 秒时先触发一次长按、
 *   松开又触发一次"的双触发。代价是长按要等松手，操作上完全可接受。
 */
static key_event_t Key_Scan(void)
{
  uint32_t now = HAL_GetTick();
  uint8_t  raw = (HAL_GPIO_ReadPin(KEY_GPIO_Port, KEY_Pin) == GPIO_PIN_SET) ? 1U : 0U;

  if (raw != s_key_raw) {
    s_key_raw = raw;                  /* 电平变了，重新计时（消抖窗口起点） */
    s_key_ms  = now;
  } else if (((now - s_key_ms) >= 20U) && (raw != s_key_stable)) {
    s_key_stable = raw;
    if (s_key_stable == 0U) {
      /* 下降沿 = 按下，记住按下时刻 */
      s_key_pressed = 1u;
      s_key_down_ms = now;
    } else if (s_key_pressed != 0u) {
      /* 上升沿 = 松开，按住了多久决定事件类型 */
      uint32_t dur = now - s_key_down_ms;
      s_key_pressed = 0u;
      if (dur < 300U) {
        return KEY_EV_SHORT;
      }
      if (dur < 1000U) {
        return KEY_EV_MEDIUM;
      }
      return KEY_EV_LONG;
    }
  }
  return KEY_EV_NONE;
}

/* ==================================================================
 *  T1: 脉宽输出
 *
 *  TIM3 的计数时钟 = 72MHz / (PSC+1) = 72MHz / 36 = 2MHz
 *  即 1 个计数 = 0.5us，所以「微秒数 × 2 = 比较寄存器值」。
 *
 *  为什么不让上层直接写比较值：
 *    比较值和定时器配置强相关。哪天 PSC 改了，所有写比较值的地方都要跟着改。
 *    这里把"微秒 -> 比较值"的换算收在一处，上层永远只谈微秒。
 * ================================================================== */
static void Pwm_SetPulse(uint8_t axis, uint16_t pulse_us)
{
  uint32_t ch;

  switch (axis) {
    case APP_JOINT_BASE:  ch = TIM_CHANNEL_1; break;
    case APP_JOINT_SHLD:  ch = TIM_CHANNEL_2; break;
    case APP_JOINT_ELBOW: ch = TIM_CHANNEL_3; break;
    case APP_JOINT_CLAW:  ch = TIM_CHANNEL_4; break;
    default: return;                  /* 轴号越界就直接不输出，比乱写寄存器安全 */
  }

  __HAL_TIM_SET_COMPARE(&htim3, ch, (uint32_t)pulse_us * 2U);
}

/* ==================================================================
 *  T3: 标定模式
 *
 *  目的：在"不知道舵机内部实际能转到哪"的前提下，用最小风险的办法，
 *        逐路把每个关节的真实安全行程试出来，写成标定表。
 *
 *  安全性来自三条限制：
 *    1. 一次只动一个关节，其他三个保持在零位不动 → 不会出现复合动作撞车；
 *    2. 每次只走 50us（约 4.5 度），走一步看一眼，顶住了马上退回来；
 *    3. 硬边界 500~2500us，就算手抖连按也不会把 2500us 以上的脉宽发出去。
 *
 *  整段用 #if 包起来：最终固件跑的是 RUN 模式，
 *  留着这些函数却没人调用会触发 -Wunused-function，
 *  而任务书 2.2 要求 -Wall -Wextra 零警告，所以按模式裁剪掉。
 *  哪天要重测某个关节，把 APP_RUN_MODE 改回 APP_MODE_CALIB 即可。
 * ================================================================== */
#if (APP_RUN_MODE == APP_MODE_CALIB)
static void Cal_Init(void)
{
  for (uint8_t i = 0u; i < APP_JOINT_NUM; i++) {
    s_cal_pulse[i] = g_app_joint[i].pulse_zero_us;
    s_cal_min[i]   = s_cal_pulse[i];
    s_cal_max[i]   = s_cal_pulse[i];
  }
  s_cal_axis = 0u;
  Cal_ApplyAll();

  T0_Printf("\r\n[CAL] ===== T3 标定模式 =====\r\n");
  T0_Printf("[CAL] 短按(<300ms)  = 当前轴 +%uus\r\n", (unsigned)CAL_STEP_US);
  T0_Printf("[CAL] 中按(300~1000ms) = 当前轴 -%uus\r\n", (unsigned)CAL_STEP_US);
  T0_Printf("[CAL] 长按(>1000ms) = 切到下一个轴\r\n");
  T0_Printf("[CAL] 判断依据：转到位后听声音，有嗡嗡/咔咔声就是顶住了，立刻往回退\r\n");
  T0_Printf("[CAL] 现在 J1 %s pulse=%uus angle=%d.%d度\r\n",
            g_app_joint[s_cal_axis].name,
            (unsigned)s_cal_pulse[s_cal_axis],
            (int)(app_joint_pulse_to_angle(s_cal_axis, s_cal_pulse[s_cal_axis]) / 10),
            (int)(app_joint_pulse_to_angle(s_cal_axis, s_cal_pulse[s_cal_axis]) % 10));
}

static void Cal_ApplyAll(void)
{
  for (uint8_t i = 0u; i < APP_JOINT_NUM; i++) {
    Pwm_SetPulse(i, s_cal_pulse[i]);
  }
}

static void Cal_Jog(int16_t delta_us)
{
  int32_t np = (int32_t)s_cal_pulse[s_cal_axis] + (int32_t)delta_us;

  if (np < (int32_t)CAL_HARD_MIN_US) {
    np = (int32_t)CAL_HARD_MIN_US;
  }
  if (np > (int32_t)CAL_HARD_MAX_US) {
    np = (int32_t)CAL_HARD_MAX_US;
  }
  s_cal_pulse[s_cal_axis] = (uint16_t)np;

  /* 只改当前轴，其他轴保持不动 */
  Pwm_SetPulse(s_cal_axis, s_cal_pulse[s_cal_axis]);

  /* 记录试到过的极值，切轴时一并打印，直接就是标定表要填的数字 */
  if (s_cal_pulse[s_cal_axis] < s_cal_min[s_cal_axis]) {
    s_cal_min[s_cal_axis] = s_cal_pulse[s_cal_axis];
  }
  if (s_cal_pulse[s_cal_axis] > s_cal_max[s_cal_axis]) {
    s_cal_max[s_cal_axis] = s_cal_pulse[s_cal_axis];
  }

  T0_Printf("[CAL] J%u %s pulse=%uus angle=%d.%d度\r\n",
            (unsigned)(s_cal_axis + 1u),
            g_app_joint[s_cal_axis].name,
            (unsigned)s_cal_pulse[s_cal_axis],
            (int)(app_joint_pulse_to_angle(s_cal_axis, s_cal_pulse[s_cal_axis]) / 10),
            (int)(app_joint_pulse_to_angle(s_cal_axis, s_cal_pulse[s_cal_axis]) % 10));
}

static void Cal_NextAxis(void)
{
  /* 切走之前先把这一路试出的范围报出来，抄下来就是标定表的一行 */
  T0_Printf("[CAL] J%u %s 本次试到范围 %u~%uus（当前 %uus）\r\n",
            (unsigned)(s_cal_axis + 1u),
            g_app_joint[s_cal_axis].name,
            (unsigned)s_cal_min[s_cal_axis],
            (unsigned)s_cal_max[s_cal_axis],
            (unsigned)s_cal_pulse[s_cal_axis]);

  s_cal_axis = (uint8_t)((s_cal_axis + 1u) % APP_JOINT_NUM);

  T0_Printf("[CAL] 现在是 J%u %s pulse=%uus\r\n",
            (unsigned)(s_cal_axis + 1u),
            g_app_joint[s_cal_axis].name,
            (unsigned)s_cal_pulse[s_cal_axis]);
}

static void Cal_Loop(void)
{
  key_event_t ev = Key_Scan();

  if (ev == KEY_EV_NONE) {
    return;
  }

  /* 按键的即时反馈：每次按都翻转一次 LED（闪烁 <-> 常亮）。
   * 一来操作时能确认"这次按键被认到了"，不用盯着串口；
   * 二来 T0 的判据"按键能翻转 LED 状态"始终成立 —— 标定模式下也没有丢。 */
  s_blink_en = (uint8_t)(!s_blink_en);
  T0_SetLed(1U);
  s_led_ms = HAL_GetTick();

  switch (ev) {
    case KEY_EV_SHORT:  Cal_Jog((int16_t)CAL_STEP_US);   break;
    case KEY_EV_MEDIUM: Cal_Jog(-(int16_t)CAL_STEP_US);  break;
    case KEY_EV_LONG:   Cal_NextAxis();                  break;
    default:                                             break;
  }
}
#endif /* APP_RUN_MODE == APP_MODE_CALIB */

/* ==================================================================
 *  T3: 运行态
 *
 *  这一节只做三件事：
 *    1. 上电把四个关节平滑送回零位（这段时间置状态位 bit1）；
 *    2. 把「目标角」按标定表换算成脉宽，按 50Hz 刷到 PWM；
 *    3. 目标角越界时按限位钳位，并置状态位 bit2。
 *
 *  T2 的多轴插补会替换第 2 步：那时不再「直接跳到目标」，
 *  而是每隔 5ms 推进一次插补，脉宽一步步走过去。
 * ================================================================== */
#if (APP_RUN_MODE == APP_MODE_RUN)

/* 打印一个 0.1° 整数角度，例如 -495 -> "-49.5"。
 * 不用 printf 的 %f：newlib-nano 默认不链浮点格式化，引进来白占几 KB Flash。 */
static void Run_PrintAngle(const char *tag, int16_t angle_d01)
{
  int32_t v  = (int32_t)angle_d01;
  int32_t av = (v < 0) ? -v : v;

  T0_Printf("%s%s%d.%d", tag, (v < 0) ? "-" : "", (int)(av / 10), (int)(av % 10));
}

/* 状态字节，位定义照抄任务书附件一 4.1：
 *   bit0 手动/自动   bit1 回零中   bit2 故障(越界也算)   bit3 正在运动
 *   bit4 I²C 失效    bit5 指令超时   bit6~7 保留（必须为 0） */
/* 相对倾角：当前 pitch 减去回零姿态记录的安装零点。
 * 传感器以小臂上的任意角度装上时 pitch 会有一个固定偏置，
 * 减掉它之后，读到的才是「小臂相对零位转了多少度」，能和关节角直接比。 */
static int16_t Pitch_RelValue(void)
{
  const mpu6050_sample_t *s = mpu6050_last();
  int32_t v;

  if (s_pitch_ref_ok == 0u) {
    return 0;
  }
  (void)s;
  v = (int32_t)((s_pitch_filt_ok != 0u) ? s_pitch_filt : s->pitch_d01)
      - (int32_t)s_pitch_ref;
  while (v > 1800)  { v -= 3600; }   /* atan2 在 ±180° 处会跳，先折回来 */
  while (v < -1800) { v += 3600; }
  return (int16_t)v;
}

/* 当前状态：故障 > 回零 > 手动/自动。
 * 优先级不能反 —— 一旦进了故障，哪怕同时在回零也必须报故障。 */
static uint8_t Run_CurrentState(void)
{
  if ((s_run_estop != 0u) || (s_run_fault != 0u)) {
    return (uint8_t)RUN_ST_FAULT;
  }
  if (s_run_homing != 0u) {
    return (uint8_t)RUN_ST_HOMING;
  }
  return s_state;
}

static const char *Run_StateName(uint8_t st)
{
  switch (st) {
    case RUN_ST_AUTO:   return "自动";
    case RUN_ST_HOMING: return "回零";
    case RUN_ST_FAULT:  return "故障";
    default:            return "手动";
  }
}

/* 显式复位：故障态唯一的出口。清掉所有锁存，回到手动，姿态保持不动。 */
static void Run_ClearFault(void)
{
  uint8_t i;

  s_run_estop = 0u;
  s_run_fault = 0u;
  s_run_homing = 0u;
  for (i = 0u; i < APP_JOINT_NUM; i++) {
    s_run_ovr[i] = 0u;
  }
  s_state = (uint8_t)RUN_ST_MANUAL;
  app_motion_reset(s_run_act);   /* 从当前姿态重新起算，避免复位瞬间跳一下 */
  T0_Printf("[T6] 故障已复位 -> 手动（姿态保持不动）\r\n");
}

/* 切换手动/自动。只改标志位，不碰脉宽输出，所以不会甩关节。 */
static void Run_ToggleAuto(void)
{
  uint8_t st = Run_CurrentState();

  if (st == (uint8_t)RUN_ST_FAULT) {
    T0_Printf("[T6] 当前是故障态，长按按键才能复位\r\n");
    return;
  }
  if (st == (uint8_t)RUN_ST_HOMING) {
    T0_Printf("[T6] 回零中，等回零完成再切\r\n");
    return;
  }
  s_state = (s_state == (uint8_t)RUN_ST_AUTO) ? (uint8_t)RUN_ST_MANUAL
                                              : (uint8_t)RUN_ST_AUTO;
  s_demo_run = 0u;               /* 切状态时停掉演示，避免边切边跑 */
  app_motion_reset(s_run_act);
  T0_Printf("[T6] 状态 -> %s\r\n", Run_StateName(Run_CurrentState()));
}

static uint8_t Run_StatusByte(void)
{
  uint8_t st = 0u;
  uint8_t i;
  uint8_t cur = Run_CurrentState();

  if (cur == (uint8_t)RUN_ST_AUTO)   { st |= 0x01u; }
  if (cur == (uint8_t)RUN_ST_HOMING) { st |= 0x02u; }
  /* bit3：插补器正在走（协议文档 §4.2 要求"1 表示正在运动"） */
  if (app_motion_busy() != 0u) { st |= 0x08u; }
  for (i = 0u; i < APP_JOINT_NUM; i++) {
    if (s_run_ovr[i] != 0u) { st |= 0x04u; break; }
  }
  if (cur == (uint8_t)RUN_ST_FAULT) { st |= 0x04u; }  /* 急停 / I²C 失效 / 故障态 */
  if (s_mpu_fail >= MPU_FAIL_LIMIT) { st |= 0x10u; }
  {
    /* bit5：连续 3 秒没收到目标角或心跳 —— 保持当前姿态，只置位不动作 */
    const app_link_t *lk = app_link_get();
    if ((lk->timeout_tgt != 0u) || (lk->timeout_hb != 0u)) { st |= 0x20u; }
  }
  return st;
}

/* 下发一个目标角。返回 1 表示这次命令越界、已被钳到限位上。
 * 注意：这里只改「目标」，真正输出由 Run_Loop 的 50Hz 节拍统一刷新，
 * 这样越界钳位和状态位就只有一个入口，不会出现两处逻辑打架。 */
static uint8_t Run_SetAngle(uint8_t axis, int16_t angle_d01)
{
  int16_t c;

  if (app_joint_is_valid(axis) == 0u) {
    return 1u;
  }
  c = app_joint_clamp_angle(axis, angle_d01);   /* 双保险之一：先夹角度 */
  s_run_tgt[axis] = c;

  if (c != angle_d01) {
    s_run_ovr[axis] = 1u;        /* 越界：按限位钳位，并置状态位 bit2 */
    return 1u;
  }
  s_run_ovr[axis] = 0u;          /* 新目标回到范围内，清掉该轴越界标志 */
  return 0u;
}

/* ---------------------------------------------------------------------------
 * A1 运动学逆解：上电自检
 *
 * 三个点分别覆盖三种拒绝原因：软限位 / 够不着 / 太近。
 *
 * 目的不是"算得多准"，而是证明三件事：
 *   1) 逆解代码真的被编进固件、能跑（不是只躺在仓库里）；
 *   2) 可达性 / 奇异 / 关节越限三种拒绝路径都覆盖到了；
 *   3) 连杆尺寸是宏，量完改三个数就跟着变。
 *
 * 注意：KIN_L1/L2/H 现在是占位值（100/100/55mm），实测后改 Core/Inc/app_kinematics.h。
 * ------------------------------------------------------------------------- */
static const char *Kin_ResultName(uint8_t rc)
{
  switch (rc) {
    case KIN_OK:              return "OK";
    case KIN_ERR_TOO_FAR:     return "TOO_FAR";
    case KIN_ERR_TOO_CLOSE:   return "TOO_CLOSE";
    case KIN_ERR_SINGULAR:    return "SINGULAR";
    case KIN_ERR_JOINT_LIMIT: return "LIMIT";
    default:                  return "BAD_ARG";
  }
}

static void Run_KinSelfTest(void)
{
  static const char *const what[3] = { "reach", "far", "near" };
  int32_t pts[3][3];
  int16_t q[3] = { 0, 0, 0 };
  uint8_t i;

  pts[0][0] = ((int32_t)KIN_L1_MM + (int32_t)KIN_L2_MM) * 3 / 5;
  pts[0][1] = 0;
  pts[0][2] = (int32_t)KIN_H_MM + (int32_t)KIN_L1_MM / 2;

  pts[1][0] = ((int32_t)KIN_L1_MM + (int32_t)KIN_L2_MM) * 5 / 4;
  pts[1][1] = 0;
  pts[1][2] = (int32_t)KIN_H_MM;

  pts[2][0] = 0;
  pts[2][1] = 0;
  pts[2][2] = (int32_t)KIN_H_MM;      /* 正好在肩轴正下方 = 半径 0，应当被判"太近" */

  T0_Printf("[A1] L1=%u L2=%u H=%u mm (placeholder)\r\n",
            (unsigned)KIN_L1_MM, (unsigned)KIN_L2_MM, (unsigned)KIN_H_MM);

  for (i = 0u; i < 3u; i++) {
    uint8_t rc = app_kin_inverse(pts[i][0], pts[i][1], pts[i][2], q);

    T0_Printf("[A1] %s(%d,%d,%d) rc=%s\r\n", what[i],
              (int)pts[i][0], (int)pts[i][1], (int)pts[i][2], Kin_ResultName(rc));
    if (rc == KIN_OK) {
      /* 只有真正解出来了才打印角度：rc != KIN_OK 时 q 不会被写 */
      T0_Printf("[A1]   q1=%d q2=%d q3=%d (0.1deg)\r\n",
                (int)q[0], (int)q[1], (int)q[2]);
    }
  }
}

static void Run_Init(void)
{
  uint8_t i;
  uint32_t now = HAL_GetTick();

  for (i = 0u; i < APP_JOINT_NUM; i++) {
    s_run_tgt[i] = 0;
    s_run_act[i] = 0;
    s_run_ovr[i] = 0u;
    s_run_out[i] = RUN_HOME_FROM_US;   /* 先按中位输出，再平滑走到零位 */
    Pwm_SetPulse(i, s_run_out[i]);
  }
  s_run_homing  = 1u;
  s_run_home_ms = now;
  s_run_tick_ms = now;
  s_state       = (uint8_t)RUN_ST_MANUAL;

  T0_Printf("[T3] ===== 运行模式：上电回零 %ums =====\r\n", (unsigned)RUN_HOME_MS);
  for (i = 0u; i < APP_JOINT_NUM; i++) {
    const app_joint_cfg_t *c = &g_app_joint[i];
    uint16_t span_a = (uint16_t)(c->angle_max_d01 - c->angle_min_d01);

    T0_Printf("[T3] J%u %s 行程 %u~%uus 零位 %uus 可达 %u.%u度\r\n",
              (unsigned)(i + 1u), c->name,
              (unsigned)c->pulse_min_us, (unsigned)c->pulse_max_us,
              (unsigned)c->pulse_zero_us,
              (unsigned)(span_a / 10u), (unsigned)(span_a % 10u));
  }

  /* 插补状态从「当前姿态」起步：起点错了第一步就会跳 */
  app_motion_reset(s_run_act);
  s_demo_run     = 0u;
  s_demo_idx     = 0u;
  s_demo_hold_ms = 0u;
  s_demo_hold_at = 0u;
  T0_Printf("[T2] 插补周期 %ums (%uHz)，短按按键跑一遍演示动作\r\n",
            (unsigned)RUN_TICK_MS, (unsigned)(1000u / RUN_TICK_MS));

  /* T5a：链路层与上报层 */
  app_link_init();
  app_reporter_init();
  s_run_estop    = 0u;
  s_link_probe_ms = now;
  T0_Printf("[T5a] 协议 v1.0 就绪：CDC 40Hz 上报 / 0x20 目标角 / 0x21 模式 / 0x22 急停 / 0x23 心跳\r\n");

  /* A1（选做）：逆解上电自检 —— 证明这段代码确实在固件里跑得起来 */
  Run_KinSelfTest();
}

static void Run_PrintStatus(void)
{
  uint8_t i;

  T0_Printf("[T3] 状态=0x%02X %s（T6 四态：手动/自动/回零/故障）\r\n",
            (unsigned)Run_StatusByte(),
            Run_StateName(Run_CurrentState()));
  for (i = 0u; i < APP_JOINT_NUM; i++) {
    T0_Printf("[T3] J%u %s 目标 ", (unsigned)(i + 1u), g_app_joint[i].name);
    Run_PrintAngle("", s_run_tgt[i]);
    T0_Printf("度 实际 ");
    Run_PrintAngle("", s_run_act[i]);
    T0_Printf("度 脉宽 %uus%s\r\n", (unsigned)s_run_out[i],
              (s_run_ovr[i] != 0u) ? " [越界已钳位]" : "");
  }
}

/* 越界钳位自测（长按触发）。
 * 只做「算」不做「动」：真让四轴去顶限位既伤舵机也没意义，
 * 验收要证的其实是「越界目标不会变成越界脉宽」 —— 这纯属算术，
 * 算一遍就能给出可复现的证据。 */
static void Run_TestClamp(void)
{
  uint8_t i;
  uint8_t bad = 0u;

  T0_Printf("[T3] ===== 越界钳位自测（只算不发，不驱动舵机）=====\r\n");
  for (i = 0u; i < APP_JOINT_NUM; i++) {
    const app_joint_cfg_t *c = &g_app_joint[i];
    int16_t  over_hi = (int16_t)(c->angle_max_d01 + 300);   /* 超上限 30° */
    int16_t  over_lo = (int16_t)(c->angle_min_d01 - 300);   /* 超下限 30° */
    uint16_t p_hi = app_joint_angle_to_pulse(i, over_hi);
    uint16_t p_lo = app_joint_angle_to_pulse(i, over_lo);
    uint8_t  ok   = 1u;

    if (p_hi != c->pulse_max_us) { ok = 0u; }
    if (p_lo != c->pulse_min_us) { ok = 0u; }

    T0_Printf("[T3] J%u 超上限 ", (unsigned)(i + 1u));
    Run_PrintAngle("", over_hi);
    T0_Printf(" -> %uus (限 %uus) | 超下限 ", (unsigned)p_hi, (unsigned)c->pulse_max_us);
    Run_PrintAngle("", over_lo);
    T0_Printf(" -> %uus (限 %uus)  %s\r\n",
              (unsigned)p_lo, (unsigned)c->pulse_min_us,
              (ok != 0u) ? "OK" : "失败");
    if (ok == 0u) {
      bad = 1u;
    }
  }

  /* 再验一遍状态位：下发越界目标 -> bit2 应置起来；紧接着发合法目标 -> bit2 应清掉。
   * 两次调用都在同一个 20ms 刷新周期内完成，所以 PWM 不会真的被刷成限位值。 */
  (void)Run_SetAngle(APP_JOINT_BASE,
                     (int16_t)(g_app_joint[APP_JOINT_BASE].angle_max_d01 + 300));
  {
    uint8_t st_over = Run_StatusByte();

    (void)Run_SetAngle(APP_JOINT_BASE, 0);
    T0_Printf("[T3] 越界时状态=0x%02X (bit2=%u)，恢复后=0x%02X\r\n",
              (unsigned)st_over, (unsigned)((st_over >> 2) & 1u),
              (unsigned)Run_StatusByte());
  }

  T0_Printf("[T3] 自测结果：%s\r\n", (bad == 0u) ? "全部通过" : "有异常，检查标定表");
}

/* 启动（或重头播放）演示序列：从第 1 步开始 */
static void Run_DemoStart(void)
{
  /* 故障态和回零中不接受演示：故障态必须"显式复位"才能动，
   * 回零中插一段动作会把 600ms 斜坡打断。 */
  if (Run_CurrentState() == (uint8_t)RUN_ST_FAULT) {
    T0_Printf("[T6] 故障态不能动，长按按键复位后再试\r\n");
    return;
  }
  if (Run_CurrentState() == (uint8_t)RUN_ST_HOMING) {
    T0_Printf("[T6] 回零中，等回零完成\r\n");
    return;
  }

  s_demo_run     = 1u;
  s_demo_idx     = 0u;
  s_demo_hold_ms = 0u;
  s_demo_hold_at = 0u;
  (void)app_motion_start(k_demo[0].ang, k_demo[0].dur_ms, k_demo[0].profile);
  T0_Printf("[T2] 演示开始：%u 步\r\n", (unsigned)RUN_DEMO_STEPS);
}

/* 演示序列推进：等当前一步「动完 + 停留够」再发下一步。
 * 不用 delay：主循环不能停，按键和姿态采样都要继续跑。 */
static void Run_DemoTick(uint32_t now)
{
  if (s_demo_run == 0u) {
    return;
  }

  if (s_demo_hold_ms != 0u) {                 /* 停留阶段 */
    if ((now - s_demo_hold_at) < (uint32_t)s_demo_hold_ms) {
      return;
    }
    s_demo_hold_ms = 0u;
    s_demo_idx++;
  }
  else if (app_motion_busy() != 0u) {
    return;                                   /* 这一步还没走完 */
  }

  if (s_demo_idx >= (uint8_t)RUN_DEMO_STEPS) {
    s_demo_run = 0u;
    T0_Printf("[T2] 演示结束，回到手动\r\n");
    return;
  }

  if (app_motion_start(k_demo[s_demo_idx].ang,
                       (uint32_t)k_demo[s_demo_idx].dur_ms,
                       k_demo[s_demo_idx].profile) != 0u) {
    T0_Printf("[T2] 步骤 %u/%u 时长 %ums 曲线 %s\r\n",
              (unsigned)(s_demo_idx + 1u), (unsigned)RUN_DEMO_STEPS,
              (unsigned)k_demo[s_demo_idx].dur_ms,
              (k_demo[s_demo_idx].profile == 2u) ? "S" :
              ((k_demo[s_demo_idx].profile == 1u) ? "梯形" : "阶跃"));
  }
  s_demo_hold_ms = k_demo[s_demo_idx].hold_ms;
  s_demo_hold_at = now;
}

/* ===================== T4 对比测试 =====================
 * 目的：一是证明「关节目标角」与「实测倾角」一致（任务书要求误差 ≤3°），
 *       二是用一次测试判定传感器到底贴在哪根连杆上。
 * 做法：每一步只让一个关节动，其余全部钉在零位；动作到位后停稳再读数。
 * ======================================================= */
typedef struct {
  uint8_t     axis;
  int16_t     ang;
  const char *name;
} t4_step_t;

static const t4_step_t k_t4[] = {
  { APP_JOINT_SHLD,   250, "肩抬高" },
  { APP_JOINT_SHLD,  -250, "肩压低" },
  { APP_JOINT_ELBOW,  300, "肘伸出" },
  { APP_JOINT_ELBOW, -300, "肘收回" },
  { APP_JOINT_SHLD,     0, "回零"   },
};
#define T4_STEPS ((uint8_t)(sizeof(k_t4) / sizeof(k_t4[0])))

static uint8_t  s_t4_run  = 0u;
static uint8_t  s_t4_idx  = 0u;
static uint32_t s_t4_hold = 0u;
static uint32_t s_t4_done = 0u;

static void Run_T4PrintCompare(void)
{
  const t4_step_t *st = &k_t4[s_t4_idx];
  int16_t tgt = s_run_tgt[st->axis];
  int16_t rel;
  int16_t err;

  /* 有标定出的关节轴就用"重力向量投影角"，那是真正绕该关节轴转过的角度，
   * 与目标角同一量纲、天然 1:1；还没标定轴时退回 atan2(ax,az) 的相对值。 */
  rel = (mpu6050_axis_valid() != 0u) ? mpu6050_angle_about_axis_d01()
                                     : Pitch_RelValue();
  err = (int16_t)(rel - tgt);
  if (err < 0) { err = (int16_t)(-err); }

  T0_Printf("[T4] %s：目标=%d 实测=%d 误差=%d (0.1deg) |a|=%dmg %s\r\n",
            st->name, (int)tgt, (int)rel, (int)err, (int)mpu6050_mag_mg(),
            (mpu6050_axis_valid() != 0u) ? "[投影法]" : "[atan2 ax]");
  /* 同时打印两路 atan2 的结果，答辩时能说明"为什么需要投影法"：
   * 轴向装歪时 atan2 只能取到 cos(夹角) 的衰减量。 */
  T0_Printf("[T4]    ax_rel=%d  py_rel=%d\r\n",
            (int)Pitch_RelValue(),
            (int)(mpu6050_pitch_y_d01() - s_pitch_y_ref));
}

static void Run_T4GoStep(uint8_t idx, uint32_t now)
{
  int16_t tgt[APP_JOINT_NUM];
  uint8_t i;

  for (i = 0u; i < APP_JOINT_NUM; i++) {
    tgt[i]       = 0;                 /* 先把所有轴钉在零位 */
    s_run_tgt[i] = 0;
  }
  tgt[k_t4[idx].axis]       = k_t4[idx].ang;
  s_run_tgt[k_t4[idx].axis] = k_t4[idx].ang;

  app_motion_start(tgt, 900u, APP_PROFILE_SCURVE);
  s_t4_idx  = idx;
  s_t4_hold = now;
  s_t4_done = 0u;
}

static void Run_T4TestStart(void)
{
  if ((s_run_homing != 0u) || (app_motion_busy() != 0u) || (s_t4_run != 0u)) {
    T0_Printf("[T4] 忙，稍后再按\r\n");
    return;
  }
  if (s_pitch_ref_ok == 0u) {
    T0_Printf("[T4] 没有安装零点（没读到传感器），先修 I2C\r\n");
    return;
  }
  /* 回零完成那一刻传感器可能还没出第一笔数据（上电时 MPU 初始化要 ~0.5s，
   * 而回零 600ms 在第一次进入主循环时就已经走完了），所以参考重力向量要在这里
   * 补记一次——此时机械臂正停在回零姿态，正是我们要的零点。 */
  if (mpu6050_ref_valid() == 0u) {
    mpu6050_ref_capture();
    if (s_pitch_filt_ok != 0u) {
      s_pitch_ref = s_pitch_filt;
    } else {
      s_pitch_ref = mpu6050_last()->pitch_d01;
    }
    s_pitch_y_ref = mpu6050_pitch_y_d01();
    if (mpu6050_ref_valid() != 0u) {
      T0_Printf("[T4] 已在回零姿态补记参考重力向量\r\n");
    }
  }
  s_t4_run = 1u;
  Run_T4GoStep(0u, HAL_GetTick());
  T0_Printf("[T4] ===== 对比测试 %u 步 =====\r\n", (unsigned)T4_STEPS);
}

static void Run_T4Tick(uint32_t now)
{
  if (s_t4_run == 0u) { return; }

  if (app_motion_busy() != 0u) {   /* 还在动 */
    s_t4_done = 0u;
    return;
  }
  if (s_t4_done == 0u) {           /* 刚停下，开始计时 */
    s_t4_done = now;
    return;
  }
  if ((now - s_t4_done) < 800u) {  /* 停稳 800ms 再读 */
    return;
  }
  s_t4_done = 0u;

  Run_T4PrintCompare();

  /* 第一步（肩抬高 +25°）跑完、停稳之后，用"回零姿态"和"抬起 25°"这两个
   * 重力向量叉乘出肩关节轴，后面几步就用投影法读角度。
   * 所以第一步的读数是构造出来的（必然等于目标），第二~五步才是真正的验证。 */
  if (s_t4_idx == 0u)
  {
    if (mpu6050_axis_from_ref() != 0u)
    {
      T0_Printf("[T4] 已由两次姿态标定出关节轴（重力向量叉乘），后续用投影法\r\n");
    }
    else
    {
      T0_Printf("[T4] 关节轴标定失败：ref_ok=%u |gx-g|=%d/1000，继续用 atan2\r\n",
                (unsigned)mpu6050_ref_valid(),
                (int)(mpu6050_axis_cross_mag() * 1000.0f));
    }
  }

  if ((uint8_t)(s_t4_idx + 1u) >= T4_STEPS) {
    s_t4_run = 0u;
    T0_Printf("[T4] ===== 测试结束，状态=0x%02X =====\r\n", (unsigned)Run_StatusByte());
    return;
  }
  Run_T4GoStep((uint8_t)(s_t4_idx + 1u), now);
}

/* T5a：链路处理 —— 收帧、执行命令、周期上报。
 * USB 中断只把字节搬进环形缓冲，真正解析和执行都在这里（主循环），
 * 所以 USB 再怎么忙也不会把 200Hz 的插补节拍拖慢。 */
static void Run_LinkTick(uint32_t now)
{
  uint8_t     buf[32];
  uint32_t    n;
  app_link_t *lk = app_link_get();
  uint8_t     i;

  /* ---- 1) 收：把环形缓冲里的字节喂给解析器 ---- */
  while ((n = bsp_usb_cdc_read(buf, (uint32_t)sizeof(buf))) > 0u) {
    app_link_rx(buf, n);
  }
  app_link_tick(now);

  /* ---- 2) 急停：立即停输出进故障态，只有 0x21 模式=3 才能解除 ---- */
  if (lk->has_estop != 0u) {
    lk->has_estop = 0u;
    s_run_estop   = 1u;
    s_demo_run    = 0u;
    s_t4_run      = 0u;
    app_motion_reset(s_run_act);          /* 停在当前姿态，不走减速 */
    T0_Printf("[T5a] 收到急停 0x22：已停止输出，状态=0x%02X\r\n", (unsigned)Run_StatusByte());
  }

  /* ---- 3) 模式切换（0x21）：全部走 T6 状态机，和按键共用同一个出口 ---- */
  if (lk->has_mode != 0u) {
    lk->has_mode = 0u;
    switch (lk->mode) {
      case 0u:                            /* 手动 */
        if (Run_CurrentState() == (uint8_t)RUN_ST_FAULT) {
          T0_Printf("[T6] 故障态：模式 0 无效，要发 0x21=3 复位\r\n");
        } else {
          s_state = (uint8_t)RUN_ST_MANUAL;
          T0_Printf("[T6] 模式=手动\r\n");
        }
        break;
      case 1u:                            /* 自动 */
        if (Run_CurrentState() == (uint8_t)RUN_ST_FAULT) {
          T0_Printf("[T6] 故障态：模式 1 无效，要发 0x21=3 复位\r\n");
        } else {
          s_state = (uint8_t)RUN_ST_AUTO;
          T0_Printf("[T6] 模式=自动\r\n");
        }
        break;
      case 2u:                            /* 回零 */
        if (Run_CurrentState() == (uint8_t)RUN_ST_FAULT) {
          T0_Printf("[T6] 故障态：模式 2 无效，要发 0x21=3 复位\r\n");
        } else {
          s_run_homing  = 1u;
          s_run_home_ms = now;
          s_demo_run    = 0u;
          s_t4_run      = 0u;
          T0_Printf("[T6] 模式=回零（600ms 线性斜坡）\r\n");
        }
        break;
      case 3u:                            /* 清故障 = 显式复位 */
        Run_ClearFault();
        T0_Printf("[T5a] 模式=清故障，状态=0x%02X\r\n", (unsigned)Run_StatusByte());
        break;
      default:
        break;
    }
  }

  /* ---- 4) 目标角 0x20 ---- */
  if (lk->has_target != 0u) {
    lk->has_target = 0u;

    if ((s_run_estop == 0u) && (s_run_homing == 0u)) {
      uint8_t over = 0u;

      for (i = 0u; i < APP_JOINT_NUM; i++) {
        over = (uint8_t)(over | Run_SetAngle(i, lk->tgt_d01[i]));  /* 越界钳位 + 置 bit2 */
      }
      /* dur_ms 传 0 就让插补层按最大速度自己估时长 */
      (void)app_motion_start(s_run_tgt, (uint32_t)lk->dur_ms, lk->profile);

      if (over != 0u) {
        T0_Printf("[T5a] 目标越界已钳位，状态=0x%02X\r\n", (unsigned)Run_StatusByte());
      }
    }
  }

  /* ---- 5) 上报：40Hz 定长状态帧 ---- */
  {
    const mpu6050_sample_t *m = mpu6050_last();
    int16_t pitch = (s_pitch_filt_ok != 0u) ? s_pitch_filt : m->pitch_d01;

    app_reporter_report(now, s_run_act, s_run_tgt, pitch, Run_StatusByte());
    app_reporter_flush();      /* 发不出去就留在队列里，不阻塞 */
  }
}

static void Run_Loop(void)
{
  uint32_t now = HAL_GetTick();
  uint8_t  i;

  /* ---- 阶段 1：上电回零（RUN_HOME_MS 内从 1500us 线性走到零位）---- */
  if (s_run_homing != 0u) {
    uint32_t el = now - s_run_home_ms;

    if (el > RUN_HOME_MS) {
      el = RUN_HOME_MS;
    }
    for (i = 0u; i < APP_JOINT_NUM; i++) {
      int32_t from = (int32_t)RUN_HOME_FROM_US;
      int32_t to   = (int32_t)g_app_joint[i].pulse_zero_us;
      int32_t p    = from + (((to - from) * (int32_t)el) / (int32_t)RUN_HOME_MS);

      s_run_out[i] = (uint16_t)p;
      Pwm_SetPulse(i, s_run_out[i]);
      s_run_act[i] = app_joint_pulse_to_angle(i, s_run_out[i]);
    }
    if (el >= RUN_HOME_MS) {
      s_run_homing  = 0u;
      s_run_tick_ms = now;
      app_motion_reset(s_run_act);      /* 回零后的姿态就是插补起点 */
      /* T4：把回零姿态下的 pitch 记成安装零点。传感器装在小臂上时它是斜的，
       * 但“相对零位的倾角”才是能和关节目标角对比的量。 */
      if (s_mpu_state != 0u) {
        const mpu6050_sample_t *m = mpu6050_last();
        s_pitch_ref    = (s_pitch_filt_ok != 0u) ? s_pitch_filt : m->pitch_d01;
        s_pitch_y_ref  = mpu6050_pitch_y_d01();   /* 诊断路的同姿态基准 */
        s_pitch_ref_ok = 1u;
        /* 同时记下回零姿态的重力向量，作为"绕关节轴转角"的零点 */
        mpu6050_ref_capture();
        T0_Printf("[T4] 安装零点：pitch_raw=%d(0.1deg)，之后打印的是相对倾角\r\n",
                  (int)s_pitch_ref);
      } else {
        s_pitch_ref_ok = 0u;
      }
      T0_Printf("[T3] 回零完成，状态=0x%02X\r\n", (unsigned)Run_StatusByte());
    }
    return;
  }

  /* ---- T4 安全态：I²C 连续失败满 1 秒（10 次 × 100ms）就停止运动 ----
   * 判据要求“1 秒内停止运动并置 bit4|bit2”，这里停止下发新脉宽，
   * 舵机会停在最后一个位置；重新接好后自动解除，可以继续动作。 */
  if ((s_mpu_state != 0u) && (s_mpu_fail >= MPU_FAIL_LIMIT)) {
    if (s_run_fault == 0u) {
      s_run_fault = 1u;
      T0_Printf("[T4] I2C 失效满 1 秒：已停止运动，状态位 bit4|bit2\r\n");
    }
  } else if (s_run_fault != 0u) {
    s_run_fault = 0u;
    T0_Printf("[T4] I2C 已恢复：解除安全态，可继续动作\r\n");
  }

  /* ---- 阶段 1b：上位机链路（收帧 / 执行命令 / 40Hz 上报） ---- */
  Run_LinkTick(now);

  /* ---- 阶段 2：200Hz 插补 ——
   * 每 5ms 推一拍：app_motion_tick 按速度曲线算出这一拍的角度，
   * 再由 app_joint 换成脉宽。四轴共用同一个进度，所以同起同停。 */
  if (((s_run_fault != 0u) || (s_run_estop != 0u)) && ((now - s_run_tick_ms) >= RUN_TICK_MS)) {
    s_run_tick_ms = now;      /* 安全态：只维持时间基准，不下发新脉宽 */
  }
  if ((s_run_fault == 0u) && (s_run_estop == 0u) && ((now - s_run_tick_ms) >= RUN_TICK_MS)) {
    uint32_t dt = now - s_run_tick_ms;

    s_run_tick_ms = now;

    if (app_motion_tick(dt) != 0u) {
      const int16_t *out = app_motion_out();

      for (i = 0u; i < APP_JOINT_NUM; i++) {
        uint16_t p = app_joint_angle_to_pulse(i, out[i]);   /* 双保险之二 */

        if (p != s_run_out[i]) {
          s_run_out[i] = p;
          Pwm_SetPulse(i, p);
        }
        s_run_act[i] = out[i];
                                                                                                                                                      }
    }
  }

  /* ---- 阶段 2b：演示序列推进 ---- */
  Run_DemoTick(now);

  /* ---- 阶段 2c：T4 对比测试推进 ---- */
  Run_T4Tick(now);

  /* ---- 阶段 3：按键（T6 状态机的按键入口） ----
   *   短按          : 翻转 LED（保住 T0 判据）+ 重播演示动作
   *   中按 300~1000 : 手动 <-> 自动 互切（只改标志，不碰输出，所以不甩关节）
   *   长按 >1000    :
   *       故障态 -> 显式复位（故障态唯一的出口）
   *       手动   -> 越界钳位自测（T3 证据）
   *       自动   -> 目标角 vs 实测倾角五步对比（T4 证据）
   *       回零中 -> 忽略（避免打断回零斜坡）
   */
  switch (Key_Scan()) {
    case KEY_EV_SHORT:
      s_blink_en = (uint8_t)(!s_blink_en);
      T0_SetLed(1u);
      s_led_ms = now;
      Run_DemoStart();
      break;
    case KEY_EV_MEDIUM:
      Run_ToggleAuto();
      Run_PrintStatus();
      break;
    case KEY_EV_LONG:
      switch (Run_CurrentState()) {
        case RUN_ST_FAULT:
          Run_ClearFault();
          break;
        case RUN_ST_HOMING:
          T0_Printf("[T6] 回零中，长按忽略\r\n");
          break;
        case RUN_ST_AUTO:
          Run_T4TestStart();
          break;
        default:                       /* 手动 */
          Run_TestClamp();
          break;
      }
      break;
    default:
      break;
  }
}
#endif /* APP_RUN_MODE == APP_MODE_RUN */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
