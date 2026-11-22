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

/* ===== T1 PWM 验证用的状态 =====
 * k_pwm_test 里是 TIM3 比较寄存器的值（不是微秒）。
 * PSC=35 让定时器跑在 2MHz，即 1 个计数 = 0.5us，
 * 所以 1000 -> 500us，3000 -> 1500us，4000 -> 2000us。
 *
 * 注意：一开始用的是 2500us（5000），结果舵机转到那一档就顶到机械限位、
 * 堵转拉电流，5V 当场被拉垮，舵机就停住不动了。
 * 现在收到 2000us，留出安全余量 —— 任务书也写明"实测多在 500~2400us，
 * 以标定结果为准"，标定完成前不要在边界上试探。 */
static const uint16_t k_pwm_test[3] = {1000u, 3000u, 4000u};
static uint8_t  s_pwm_idx = 0;      /* 当前处于第几档 */
static uint32_t s_pwm_ms  = 0;      /* 上次换档的时刻(ms) */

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
static void        T0_Loop(void);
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
    /* T1: 每 2 秒让四路同时换一次脉宽：500us -> 1500us -> 2500us -> 循环。
     * 四路同一个值，是为了先验证"四路都能出波形"，
     * 等接上舵机做标定阶段再让四路各自不同。 */
    if ((HAL_GetTick() - s_pwm_ms) >= 2000u) {
      uint16_t p = k_pwm_test[s_pwm_idx % 3u];
      s_pwm_idx++;
      s_pwm_ms = HAL_GetTick();
      __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, p);
      __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, p);
      __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, p);
      __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, p);
    }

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
          if ((s_mpu_ms - s_mpu_print_ms) >= 500u) {
            const mpu6050_sample_t *s = mpu6050_last();
            s_mpu_print_ms = s_mpu_ms;
            /* pitch 用 0.1° 整数打印，和协议里的单位一致，省得心算小数 */
            T0_Printf("[T4] pitch=%d(0.1deg) ax=%d ay=%d az=%d\r\n",
                      (int)s->pitch_d01, (int)s->ax, (int)s->ay, (int)s->az);
          }
        }
      }
    }

    T0_Loop();            /* 1Hz 闪烁 + 按键切换（非阻塞，内部查 HAL_GetTick） */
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

static void T0_Loop(void)
{
  uint32_t now = HAL_GetTick();

  /* ---------- LED：1Hz 闪烁（500ms 翻转一次） ---------- */
  if (s_blink_en != 0U) {
    if ((now - s_led_ms) >= 500U) {
      s_led_ms = now;
      T0_SetLed((uint8_t)(!s_led_on));
    }
  }

  /* ---------- 按键：20ms 消抖，按下切换 闪烁 ⇄ 常亮 ---------- */
  {
    /* PA0 内部上拉：松开读到 SET(1)，按下被拉到 GND 读到 RESET(0) */
    uint8_t raw = (HAL_GPIO_ReadPin(KEY_GPIO_Port, KEY_Pin) == GPIO_PIN_SET) ? 1U : 0U;

    if (raw != s_key_raw) {
      s_key_raw = raw;                 /* 电平变了，重新计时（消抖窗口起点） */
      s_key_ms  = now;
    } else if (((now - s_key_ms) >= 20U) && (raw != s_key_stable)) {
      /* 稳定 20ms 才认，防止机械抖动被当成多次按键 */
      s_key_stable = raw;
      if (s_key_stable == 0U) {        /* 下降沿 = 按下 */
        s_blink_en = (uint8_t)(!s_blink_en);
        T0_SetLed(1U);                 /* 先点亮，给一个即时反馈 */
        s_led_ms = now;
      }
    }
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
