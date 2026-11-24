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
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <stdarg.h>
#include <string.h>

#include "mpu6050.h"   /* T4: 六轴姿态传感器（硬件 I2C，400kHz） */
#include "app_joint.h" /* T1/T3: 关节标定表 + 角度/脉宽映射 */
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
#define APP_RUN_MODE       APP_MODE_CALIB

/* ===== T3 标定用的状态 =====
 * 只记录「每个关节实际试到过的脉宽」，不改标定表 ——
 * 标定结束后由人把数字抄进 app_joint.c 的表里。
 * 这样表里的值永远是「经过人确认的」，代码不会自己偷偷改参数。 */
static uint16_t s_cal_pulse[APP_JOINT_NUM];   /* 当前脉宽(us) */
static uint16_t s_cal_min[APP_JOINT_NUM];     /* 试到过的最小脉宽(us) */
static uint16_t s_cal_max[APP_JOINT_NUM];     /* 试到过的最大脉宽(us) */
static uint8_t  s_cal_axis = 0u;              /* 当前正在标定的轴 */

/* 标定时的硬边界：宁可夹住，也不能把 3000us 这种脉宽直接发给舵机 */
#define CAL_HARD_MIN_US  500u
#define CAL_HARD_MAX_US  2500u
#define CAL_STEP_US       50u    /* 一次点动多少微秒 */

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


/* ===== T4 姿态检测 ===== */
static uint8_t  s_mpu_state    = 0;   /* 1 = 初始化成功，允许采样 */
static uint8_t  s_mpu_fail     = 0;   /* 连续失败次数，用于判定进入安全态 */
static uint32_t s_mpu_ms       = 0;   /* 上次采样时刻 */
static uint32_t s_mpu_print_ms = 0;   /* 上次打印时刻 */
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
static void        Cal_Init(void);
static void        Cal_ApplyAll(void);
static void        Cal_Jog(int16_t delta_us);
static void        Cal_NextAxis(void);
static void        Cal_Loop(void);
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

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_I2C1_Init();
  MX_TIM3_Init();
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
          if ((s_mpu_ms - s_mpu_print_ms) >= T4_PRINT_MS) {
            const mpu6050_sample_t *s = mpu6050_last();
            s_mpu_print_ms = s_mpu_ms;
            /* pitch 用 0.1° 整数打印，和协议里的单位一致，省得心算小数 */
            T0_Printf("[T4] pitch=%d(0.1deg) ax=%d ay=%d az=%d\r\n",
                      (int)s->pitch_d01, (int)s->ax, (int)s->ay, (int)s->az);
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
 * ================================================================== */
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
