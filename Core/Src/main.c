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
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "onewire.h"   /* DS18B20 温度传感器驱动（OneWire 协议） */
#include "ld2450.h"    /* LD2450 毫米波雷达驱动（人体追踪） */
#include "ir_nec.h"    /* NEC 红外遥控解码驱动 */
#include <math.h>      /* atan2f — 雷达目标方位角计算 */
#include <stdio.h>     /* printf — 串口/ITM 调试输出 */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* 系统工作模式枚举 */
typedef enum { MODE_AUTO = 0, MODE_MANUAL = 1 } Mode_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* ---- 风扇 PWM 档位（TIM3_CH1, 8位分辨率 0-255） ---- */
#define FAN_OFF   0      /* 关闭 */
#define FAN_LOW   80     /* 低速 */
#define FAN_MED   160    /* 中速 */
#define FAN_HIGH  255    /* 全速 */

/* ---- 自动模式温度阈值（单位：°C） ---- */
#define TEMP_LOW   25.0f   /* 低于此温度 → 风扇关闭 */
#define TEMP_MID   30.0f   /* 低于此温度 → 低速 + 不摆头/间歇摆头 */
#define TEMP_HIGH  35.0f   /* 低于此温度 → 中速 + 间歇摆头；高于则全速 + 连续摆头 */

/* ---- 舵机参数（TIM1_CH1, 50Hz, 0°-180°） ---- */
#define SERVO_MIN    30        /* 摆头最小角度 */
#define SERVO_MAX    150       /* 摆头最大角度 */
#define SERVO_CENTER 90        /* 居中角度 */
#define SERVO_STEP   2         /* 每步转动角度（度） */
#define SERVO_DELAY  15        /* 步进间隔（ms），控制摆头速度 */
#define OSC_INTERVAL 500       /* 间歇摆头在端点停留时间（ms） */

/* ---- 人体追踪参数 ---- */
#define TRACKING_TIMEOUT    5000   /* 目标丢失后保持追踪的超时时间（ms） */
#define TRACKING_THRESHOLD  5.0f   /* 角度变化阈值（度），避免微小抖动 */

/* ---- 红外遥控器按键编码（NEC 32位完整码） ---- */
#define IR_KEY_OK       0xF906BF40  /* OK 键：模式切换 */
#define IR_KEY_POWER    0xFA05BF40  /* 电源键：开/关机 */
#define IR_KEY_FAN_UP   0xF20DBF40  /* 风速+ 键 */
#define IR_KEY_FAN_DOWN 0xEE11BF40  /* 风速- 键 */
#define IR_KEY_STAR     0xFE01BF40  /* * 键：摆头开关 */
#define IR_KEY_HASH     0x00000000  /* # 键：急停（未配置） */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* ---- 硬件定时器句柄 ---- */
static TIM_HandleTypeDef htim1;   /* TIM1: 舵机 PWM（50Hz, PA8） */
static TIM_HandleTypeDef htim3;   /* TIM3: 风扇 PWM（~3.9kHz, PA6） */

/* ---- 系统状态 ---- */
static uint8_t  systemOn          = 0;           /* 系统开关（0=待机, 1=运行） */
static Mode_t   currentMode       = MODE_AUTO;   /* 当前工作模式 */
static int      fanSpeed          = FAN_OFF;     /* 当前风扇 PWM 值 */
static int      manualFanSpeed    = FAN_LOW;     /* 手动模式下的风速档位 */
static uint8_t  fanRunning        = 0;           /* 手动模式下风扇是否运转 */
static uint8_t  manualOscillation = 0;           /* 手动摆头开关 */
static uint8_t  oscillationActive = 0;           /* 摆头是否正在执行 */

/* ---- 舵机摆头状态 ---- */
static int      servoPos       = SERVO_CENTER;   /* 当前舵机角度 */
static uint32_t lastServoStep  = 0;              /* 上次步进时间戳 */
static uint32_t lastOscToggle  = 0;              /* 间歇摆头端点停留计时 */
static int      servoDir       = SERVO_STEP;     /* 摆头方向（+正转/-反转） */

/* ---- 温度采集状态（非阻塞式：发起转换 → 800ms后读取） ---- */
static float    cachedTemp       = 0.0f;         /* 最近一次有效温度值 */
static uint32_t lastTempRequest  = 0;            /* 上次发起转换的时间戳 */
static uint8_t  tempRequested    = 0;            /* 是否有待读取的温度数据 */

/* ---- 人体追踪状态 ---- */
static float    lastTrackingAngle    = 0;        /* 上次追踪角度（用于变化阈值判断） */
static uint8_t  hasLastTrackingAngle = 0;        /* 是否有历史角度记录 */

/* ---- 蜂鸣器状态（低电平触发型 PNP 驱动） ---- */
static uint32_t beepEndMs        = 0;            /* 蜂鸣结束时间戳 */
static uint8_t  beepBusy         = 0;            /* 蜂鸣是否正在进行 */

/* ---- LED 心跳指示 ---- */
static uint32_t lastLedToggle    = 0;            /* 上次翻转时间 */
static uint8_t  ledState         = 0;            /* 当前 LED 状态 */

/* ---- 串口状态打印节流 ---- */
static uint32_t lastPrint        = 0;            /* 上次状态打印时间 */

/* USART3 句柄：printf 备用输出通道（PB10, 115200 8N1） */
static UART_HandleTypeDef huart3;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void MX_TIM1_Init(void);              /* 舵机 PWM 定时器初始化（50Hz） */
static void MX_TIM3_Init(void);              /* 风扇 PWM 定时器初始化（~3.9kHz） */
static void SetFanPWM(int pwm);              /* 设置风扇 PWM 占空比（0-255） */
static void SetServoAngle(int angle);        /* 设置舵机角度（0-180°） */
static void BeepStart(int duration);         /* 启动蜂鸣，duration 单位 ms */
static void BeepUpdate(void);                /* 主循环中轮询，到时间自动静音 */
static void CheckIR(void);                   /* 红外遥控检测与按键处理 */
static void RunAutoMode(float temp);         /* 自动模式：温度→风速+摆头 */
static void RunManualMode(void);             /* 手动模式：用户设定风速+摆头 */
static void ContinuousOscillation(void);     /* 连续摆头（不停顿扫描） */
static void IntermittentOscillation(void);   /* 间歇摆头（端点停500ms） */
static void UpdateTracking(void);            /* 人体追踪：雷达数据→舵机角度 */
static void PrintStatus(float temp);         /* 串口打印系统状态（每秒一次） */
static int  FanSpeedUp(int current);         /* 风速升档 */
static int  FanSpeedDown(int current);       /* 风速降档 */
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/*
 * === printf 输出重定向 ===
 * 禁用 Keil 半主机模式（Semihosting），自定义 fputc 将 printf 输出
 * 同时发送到两个通道：
 *   1. ITM (SWO)  — Keil Debug (printf) Viewer，无需额外接线
 *   2. USART3     — PB10 TX, 115200 8N1，接 USB-TTL 模块查看
 */
#if !defined(DEBUG_SEMIHOSTING)
#pragma import(__use_no_semihosting_swi)

/* 标准流文件结构体（半主机模式禁用后需手动定义） */
struct __FILE { int handle; };
FILE __stdout;
FILE __stdin;
FILE __stderr;

/*
 * fputc — printf 字符输出重定向
 * 同时通过 ITM(SWO) 和 USART3 输出，双通道冗余
 */
int fputc(int ch, FILE *f) {
  /* 通道1：ITM/SWO（若已使能 Trace） */
  if (CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk) {
    ITM_SendChar(ch);
  }
  /* 通道2：USART3 硬件串口（若已初始化） */
  if (huart3.Instance == USART3) {
    HAL_UART_Transmit(&huart3, (uint8_t *)&ch, 1, 10);
  }
  return ch;
}
int fgetc(FILE *f) { return -1; }

/* 以下 _sys_xxx 桩函数满足链接器要求，禁用半主机后必须提供 */
int _sys_open(const char *name, int openmode) { return -1; }
int _sys_close(int fh) { return -1; }
int _sys_write(int fh, const unsigned char *buf, unsigned len, int mode) { return 0; }
int _sys_read(int fh, unsigned char *buf, unsigned len, int mode) { return -1; }
int _sys_istty(int fh) { return 0; }
int _sys_seek(int fh, long pos) { return -1; }
long _sys_flen(int fh) { return 0; }
void _sys_exit(int return_code) { while(1); }
void _ttywrch(int ch) { }
#endif
/* USER CODE END 0 */

int main(void)
{
  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  MX_GPIO_Init();
  /* USER CODE BEGIN 2 */
  /* ---- DWT 周期计数器初始化（用于 us 级精确延时） ---- */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;  /* 使能 DWT/ITM 跟踪 */
  DWT->CYCCNT = 0;                                   /* 清零周期计数器 */
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;               /* 启动周期计数 */

  /* ---- ITM/SWO 初始化（Keil Debug printf Viewer 输出通道） ---- */
  DBGMCU->CR |= DBGMCU_CR_TRACE_IOEN; /* 将 SWO 信号路由到 PB3 引脚 */
  ITM->LAR    = 0xC5ACCE55;            /* 解锁 ITM 寄存器写保护 */
  ITM->TER    = (1UL << 0);            /* 使能 Stimulus Port 0 */
  ITM->TCR    = ITM_TCR_ITMENA_Msk;    /* 使能 ITM */
  TPI->ACPR   = (SystemCoreClock / 2000000U) - 1;  /* SWO 波特率 = 2MHz */
  TPI->SPPR   = 2;     /* 异步 NRZ 输出模式 */

  /* ---- USART3 初始化（printf 备用串口通道, PB10=TX, 115200 8N1） ---- */
  __HAL_RCC_USART3_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  {
    GPIO_InitTypeDef g = {0};
    g.Pin       = GPIO_PIN_10;
    g.Mode      = GPIO_MODE_AF_PP;
    g.Speed     = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &g);
  }
  huart3.Instance          = USART3;
  huart3.Init.BaudRate     = 115200;
  huart3.Init.WordLength   = UART_WORDLENGTH_8B;
  huart3.Init.StopBits     = UART_STOPBITS_1;
  huart3.Init.Parity       = UART_PARITY_NONE;
  huart3.Init.Mode         = UART_MODE_TX;
  huart3.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
  HAL_UART_Init(&huart3);

  /* ---- 外设定时器初始化 + PWM 启动 ---- */
  MX_TIM1_Init();                          /* 舵机 PWM (50Hz) */
  MX_TIM3_Init();                          /* 风扇 PWM (~3.9kHz) */
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1); /* 启动风扇 PWM 输出 */
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1); /* 启动舵机 PWM 输出 */

  /* ---- 外设初始状态：风扇关闭，舵机居中 ---- */
  SetFanPWM(FAN_OFF);
  SetServoAngle(SERVO_CENTER);

  /* ---- LD2450 毫米波雷达初始化 ---- */
  LD2450_Init();                   /* USART1 配置 (256000 baud) */
  LD2450_ConfigureSingleTarget();  /* 配置为单目标追踪模式 */

  /* ---- 红外接收初始化 ---- */
  IR_Init();

  /* ---- 开机提示音：响两声 ---- */
  BeepStart(150);     /* 第一声 150ms */
  HAL_Delay(120);     /* 间隔 120ms */
  BeepStart(150);     /* 第二声 150ms */

  /* ---- 开机串口横幅 ---- */
  printf("==================================\r\n");
  printf(" Smart Fan - STM32F103C8T6\r\n");
  printf("==================================\r\n");
  printf("Fan OFF. Press POWER to start (Auto mode).\r\n");
  printf("----------------------------------\r\n");
  /* USER CODE END 2 */

  while (1)
  {
    /* USER CODE BEGIN 3 */
    /*
     * ===== 主循环 =====
     * 采用非阻塞轮询架构，每轮依次执行：
     *   1. 蜂鸣器更新（检查是否到静音时间）
     *   2. 红外遥控检测（连检3次提高响应率）
     *   3. 温度采集（每2s发起转换，800ms后读取）
     *   4. 雷达数据读取（非阻塞串口接收）
     *   5. 模式决策（自动/手动/待机）
     *   6. 人体追踪更新
     *   7. 状态打印（每秒一次）
     *   8. LED 心跳翻转（每500ms）
     */

    /* 1. 蜂鸣器状态更新 */
    BeepUpdate();

    /* 2. 红外遥控检测（循环检测3次，防止漏码） */
    for (int i = 0; i < 3; i++) {
      CheckIR();
    }

    /* 3. 温度采集：每 2 秒发起一次 DS18B20 转换 */
    if (!tempRequested && HAL_GetTick() - lastTempRequest >= 2000) {
      if (DS18B20_StartConversion()) {
        lastTempRequest = HAL_GetTick();
        tempRequested = 1;
      }
    }
    /* 转换发起后 800ms 读取结果（DS18B20 12位模式最大转换时间 750ms） */
    if (tempRequested && HAL_GetTick() - lastTempRequest >= 800) {
      float t = DS18B20_GetTemp();
      if (t > -100.0f) {
        cachedTemp = t;   /* 有效温度，更新缓存 */
      } else {
        /* 读取失败（传感器未接或线松），每10秒警告一次 */
        static uint32_t lastWarn = 0;
        if (HAL_GetTick() - lastWarn > 10000) {
          printf("[WARN] DS18B20 not found! Check PA0 and 4.7k pull-up.\r\n");
          lastWarn = HAL_GetTick();
        }
      }
      tempRequested = 0;
    }

    /* 4. 雷达数据读取（非阻塞，解析目标坐标） */
    LD2450_Read();

    /* 5. 根据系统状态执行对应模式逻辑 */
    if (!systemOn) {
      /* 待机：风扇关闭，舵机归中 */
      SetFanPWM(FAN_OFF);
      oscillationActive = 0;
      servoPos = SERVO_CENTER;
      SetServoAngle(SERVO_CENTER);
    } else if (currentMode == MODE_AUTO) {
      /* 自动模式：温度驱动风速和摆头 */
      RunAutoMode(cachedTemp);
    } else {
      /* 手动模式：用户遥控器设定 */
      RunManualMode();
    }

    /* 6. 人体追踪更新（自动模式下，追踪激活时接管舵机） */
    UpdateTracking();

    /* 7. 状态打印（节流到每秒一次） */
    PrintStatus(cachedTemp);

    /* 8. LED 心跳指示（每 500ms 翻转，低电平点亮） */
    if (HAL_GetTick() - lastLedToggle >= 500) {
      ledState = !ledState;
      HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin,
                        ledState ? GPIO_PIN_RESET : GPIO_PIN_SET);
      lastLedToggle = HAL_GetTick();
    }
    /* USER CODE END 3 */
  }
}

/*
 * SystemClock_Config — 系统时钟配置
 * HSE 8MHz 外部晶振 × PLL 9倍频 = 72MHz 系统主频
 * AHB = 72MHz, APB1 = 36MHz, APB2 = 72MHz
 * Flash 等待周期 = 2（72MHz 需要 2 个等待周期）
 */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /* 振荡器配置：HSE 8MHz + PLL 9倍频 → 72MHz */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;   /* HSE 不分频 */
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;                   /* HSI 保持开启（CSS 备用） */
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;               /* 8MHz × 9 = 72MHz */
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /* 时钟分频配置：SYSCLK=PLL, AHB=SYSCLK, APB1=HCLK/2, APB2=HCLK */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;         /* AHB = 72MHz */
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;          /* APB1 = 36MHz */
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;          /* APB2 = 72MHz */

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }

  /* 使能时钟安全系统（CSS）：HSE 故障时自动切换到 HSI */
  HAL_RCC_EnableCSS();
}

/* USER CODE BEGIN 4 */

/*
 * MX_TIM1_Init — 舵机 PWM 定时器初始化
 * TIM1 CH1 → PA8, 50Hz (20ms周期), 脉宽 250-1250 对应 0°-180°
 * 计算：72MHz / (143+1) / (9999+1) = 50Hz
 */
static void MX_TIM1_Init(void)
{
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTime = {0};

  __HAL_RCC_TIM1_CLK_ENABLE();

  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 143;                 /* 预分频：72MHz/144 = 500kHz */
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 9999;                   /* 周期：500kHz/10000 = 50Hz (20ms) */
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  HAL_TIM_PWM_Init(&htim1);

  /* PWM 通道配置：初始脉宽 750（对应 90° 居中） */
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 750;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1);

  /* 高级定时器刹车/死区配置（舵机不需要，全部禁用） */
  sBreakDeadTime.OffStateRunMode = TIM_OSSR_ENABLE;
  sBreakDeadTime.OffStateIDLEMode = TIM_OSSI_ENABLE;
  sBreakDeadTime.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTime.DeadTime = 0;
  sBreakDeadTime.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTime.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTime.BreakFilter = 0;
  sBreakDeadTime.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTime);

  /* PA8 复用推挽输出 */
  GPIO_InitTypeDef g = {0};
  __HAL_RCC_GPIOA_CLK_ENABLE();
  g.Pin = SERVO_Pin;
  g.Mode = GPIO_MODE_AF_PP;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(SERVO_GPIO_Port, &g);
}

/*
 * MX_TIM3_Init — 风扇 PWM 定时器初始化
 * TIM3 CH1 → PA6, ~3.9kHz, 8位分辨率 (0-255)
 * 计算：72MHz / (71+1) / (255+1) = 3906Hz
 */
static void MX_TIM3_Init(void)
{
  TIM_OC_InitTypeDef sConfigOC = {0};

  __HAL_RCC_TIM3_CLK_ENABLE();

  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 71;                  /* 预分频：72MHz/72 = 1MHz */
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 255;                    /* 周期：1MHz/256 = 3906Hz */
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  HAL_TIM_PWM_Init(&htim3);

  /* PWM 通道配置：初始占空比 0（风扇关闭） */
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1);

  /* PA6 复用推挽输出 */
  GPIO_InitTypeDef g = {0};
  __HAL_RCC_GPIOA_CLK_ENABLE();
  g.Pin = FAN_IA_Pin;
  g.Mode = GPIO_MODE_AF_PP;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(FAN_IA_GPIO_Port, &g);
}

/*
 * SetFanPWM — 设置风扇 PWM 占空比
 * pwm: 0-255, 通过 TIM3_CH1 输出到 HS-F04B 驱动模块
 * IN-B 固定拉低 = 正转方向
 */
static void SetFanPWM(int pwm)
{
  if (pwm > 0) {
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pwm);  /* 设置 PWM 占空比 */
    HAL_GPIO_WritePin(FAN_INB_GPIO_Port, FAN_INB_Pin, GPIO_PIN_RESET); /* 方向=正转 */
  } else {
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);     /* 占空比=0, 风扇停 */
    HAL_GPIO_WritePin(FAN_INB_GPIO_Port, FAN_INB_Pin, GPIO_PIN_RESET);
  }
  fanSpeed = pwm;  /* 记录当前风速供状态打印使用 */
}

/*
 * SetServoAngle — 设置舵机角度
 * angle: 0-180°, 映射到 TIM1_CH1 脉宽 250-1250 (对应 0.5ms-2.5ms)
 * 公式: pulse = 250 + angle * 1000 / 180
 */
static void SetServoAngle(int angle)
{
  if (angle < 0) angle = 0;         /* 角度限幅 */
  if (angle > 180) angle = 180;
  uint32_t pulse = 250 + (uint32_t)(angle * 1000UL / 180UL);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pulse);
}

/*
 * FanSpeedUp — 风速升档（4档：OFF→LOW→MED→HIGH）
 */
static int FanSpeedUp(int current)
{
  if (current >= FAN_HIGH) return FAN_HIGH;   /* 已最高档 */
  if (current >= FAN_MED)  return FAN_HIGH;
  if (current >= FAN_LOW)  return FAN_MED;
  return FAN_LOW;
}

/*
 * FanSpeedDown — 风速降档（4档：HIGH→MED→LOW→OFF）
 */
static int FanSpeedDown(int current)
{
  if (current <= FAN_OFF)  return FAN_OFF;    /* 已关闭 */
  if (current <= FAN_LOW)  return FAN_OFF;
  if (current <= FAN_MED)  return FAN_LOW;
  return FAN_MED;
}

/*
 * CheckIR — 红外遥控检测与按键处理
 * 调用 IR_Check() 解码 NEC 信号，根据按键码执行对应操作：
 *   POWER  → 开/关机
 *   OK     → 自动/手动模式切换
 *   FAN_UP → 风速+（自动切到手动模式）
 *   FAN_DN → 风速-（自动切到手动模式）
 *   STAR   → 摆头开关
 *   HASH   → 急停（风速归零、舵机归中）
 */
static void CheckIR(void)
{
  uint32_t keyCode;
  if (!IR_Check(&keyCode)) return;   /* 无有效红外信号 */

  /* --- 待机状态：只响应开机键 --- */
  if (!systemOn) {
    if (keyCode == IR_KEY_POWER) {
      systemOn = 1;
      currentMode = MODE_AUTO;       /* 开机默认自动模式 */
      manualOscillation = 0;
      printf(">> Power ON, enter [Auto Mode]\r\n");
      BeepStart(150);
    }
    return;
  }

  /* --- 运行状态：处理各功能键 --- */
  if (keyCode == IR_KEY_OK) {
    /* OK 键：自动 ↔ 手动 模式切换 */
    currentMode = (currentMode == MODE_AUTO) ? MODE_MANUAL : MODE_AUTO;
    if (currentMode == MODE_AUTO) {
      printf(">> Switch to [Auto Mode]\r\n");
      manualOscillation = 0;
    } else {
      printf(">> Switch to [Manual Mode]\r\n");
      fanRunning = 1;
      oscillationActive = manualOscillation;
    }
    BeepStart(150);

  } else if (keyCode == IR_KEY_POWER) {
    /* 电源键：关机，所有状态复位 */
    systemOn = 0;
    currentMode = MODE_AUTO;
    fanRunning = 0;
    manualFanSpeed = FAN_LOW;
    manualOscillation = 0;
    oscillationActive = 0;
    servoPos = SERVO_CENTER;
    printf(">> Power OFF\r\n");
    BeepStart(150);

  } else if (keyCode == IR_KEY_FAN_UP) {
    /* 风速+：自动模式下自动切换到手动模式 */
    if (currentMode == MODE_AUTO) {
      currentMode = MODE_MANUAL;
      printf(">> Switch to [Manual Mode]\r\n");
    }
    manualFanSpeed = FanSpeedUp(manualFanSpeed);
    fanRunning = 1;
    printf(">> Fan speed: %d\r\n", manualFanSpeed);
    BeepStart(150);

  } else if (keyCode == IR_KEY_FAN_DOWN) {
    /* 风速-：自动模式下自动切换到手动模式 */
    if (currentMode == MODE_AUTO) {
      currentMode = MODE_MANUAL;
      printf(">> Switch to [Manual Mode]\r\n");
    }
    manualFanSpeed = FanSpeedDown(manualFanSpeed);
    fanRunning = (manualFanSpeed > FAN_OFF);
    printf(">> Fan speed: %d\r\n", manualFanSpeed);
    BeepStart(150);

  } else if (keyCode == IR_KEY_STAR) {
    /* * 键：摆头开关切换 */
    manualOscillation = !manualOscillation;
    if (currentMode == MODE_AUTO) {
      printf(">> Oscillation (override): %s\r\n", manualOscillation ? "ON" : "OFF");
    } else {
      printf(">> Oscillation: %s(30-150 deg)\r\n", manualOscillation ? "ON " : "OFF");
    }
    BeepStart(150);

  } else if (IR_KEY_HASH != 0 && keyCode == IR_KEY_HASH) {
    /* # 键：急停 — 风扇停转、舵机归中、摆头关闭 */
    fanRunning = 0;
    manualFanSpeed = FAN_LOW;
    manualOscillation = 0;
    oscillationActive = 0;
    servoPos = SERVO_CENTER;
    printf(">> Emergency Stop\r\n");
    BeepStart(150);
  }
}

/*
 * RunAutoMode — 自动模式核心逻辑
 * 根据环境温度自动决策风速和摆头策略：
 *   < 25°C  → 风扇关闭
 *   25-30°C → 低速, 不摆头（居中）
 *   30-35°C → 中速, 间歇摆头（端点停 500ms 省电）
 *   > 35°C  → 全速, 连续摆头（最大覆盖范围）
 *
 * 优先级：人体追踪 > 手动摆头覆盖 > 温度自动摆头
 * 追踪激活时直接 return，由 UpdateTracking() 接管舵机
 */
static void RunAutoMode(float temp)
{
  /* 第一步：温度 → 风速 */
  if (temp < TEMP_LOW) {
    SetFanPWM(FAN_OFF);
  } else if (temp < TEMP_MID) {
    SetFanPWM(FAN_LOW);
  } else if (temp < TEMP_HIGH) {
    SetFanPWM(FAN_MED);
  } else {
    SetFanPWM(FAN_HIGH);
  }

  /* 第二步：如果人体追踪激活，跳过摆头（追踪优先级最高） */
  if (g_trackingActive) {
    return;
  }

  /* 第三步：摆头策略 */
  if (manualOscillation) {
    /* 用户手动开启了摆头覆盖 */
    ContinuousOscillation();
  } else if (temp < TEMP_MID) {
    /* 低温：不摆头，舵机居中 */
    oscillationActive = 0;
    servoPos = SERVO_CENTER;
    SetServoAngle(SERVO_CENTER);
  } else if (temp < TEMP_HIGH) {
    /* 中温：间歇摆头 */
    IntermittentOscillation();
  } else {
    /* 高温：连续摆头 */
    ContinuousOscillation();
  }
}

/*
 * RunManualMode — 手动模式逻辑
 * 风速和摆头完全由遥控器设定：
 *   - fanRunning + manualFanSpeed 决定风扇转速
 *   - manualOscillation 决定是否摆头
 */
static void RunManualMode(void)
{
  /* 风扇转速控制 */
  if (fanRunning) {
    SetFanPWM(manualFanSpeed);
  } else {
    SetFanPWM(FAN_OFF);
  }

  /* 摆头控制 */
  if (manualOscillation) {
    oscillationActive = 1;
    /* 每 SERVO_DELAY ms 步进一次，到端点反向 */
    if (HAL_GetTick() - lastServoStep > SERVO_DELAY) {
      servoPos += servoDir;
      if (servoPos >= SERVO_MAX) {        /* 到达右端点 */
        servoPos = SERVO_MAX;
        servoDir = -SERVO_STEP;
      } else if (servoPos <= SERVO_MIN) { /* 到达左端点 */
        servoPos = SERVO_MIN;
        servoDir = SERVO_STEP;
      }
      SetServoAngle(servoPos);
      lastServoStep = HAL_GetTick();
    }
  } else {
    /* 摆头关闭：舵机居中 */
    oscillationActive = 0;
    servoPos = SERVO_CENTER;
    SetServoAngle(SERVO_CENTER);
  }
}

/*
 * ContinuousOscillation — 连续摆头
 * 舵机在 30°-150° 之间匀速来回扫描，不停顿
 */
static void ContinuousOscillation(void)
{
  oscillationActive = 1;
  if (HAL_GetTick() - lastServoStep > SERVO_DELAY) {
    servoPos += servoDir;
    if (servoPos >= SERVO_MAX) {
      servoPos = SERVO_MAX;
      servoDir = -SERVO_STEP;            /* 到达右端点，反向 */
    } else if (servoPos <= SERVO_MIN) {
      servoPos = SERVO_MIN;
      servoDir = SERVO_STEP;             /* 到达左端点，反向 */
    }
    SetServoAngle(servoPos);
    lastServoStep = HAL_GetTick();
  }
}

/*
 * IntermittentOscillation — 间歇摆头
 * 舵机在 30°-150° 之间扫描，到达端点时暂停 OSC_INTERVAL(500ms)
 * 相比连续摆头更省电，适合中温场景
 */
static void IntermittentOscillation(void)
{
  oscillationActive = 1;
  /* 到达端点时暂停一段时间再继续 */
  if (servoPos <= SERVO_MIN || servoPos >= SERVO_MAX) {
    if (HAL_GetTick() - lastOscToggle < OSC_INTERVAL) return;
    lastOscToggle = HAL_GetTick();
  }
  if (HAL_GetTick() - lastServoStep > SERVO_DELAY) {
    servoPos += servoDir;
    if (servoPos >= SERVO_MAX) {
      servoPos = SERVO_MAX;
      servoDir = -SERVO_STEP;
    } else if (servoPos <= SERVO_MIN) {
      servoPos = SERVO_MIN;
      servoDir = SERVO_STEP;
    }
    SetServoAngle(servoPos);
    lastServoStep = HAL_GetTick();
  }
}

/*
 * UpdateTracking — 人体追踪逻辑（仅自动模式生效）
 *
 * 工作流程：
 *   1. 非自动模式或关机 → 清除追踪状态，退出
 *   2. 追踪激活但目标超时(5s无更新) → 复位舵机到居中
 *   3. 追踪激活且目标有效 → 舵机跟随目标角度
 *
 * 舵机角度由 ld2450.c 中 atan2(X, Y) 计算，映射到 30°-150°
 * 设置 TRACKING_THRESHOLD(5°) 变化阈值，避免雷达数据抖动导致舵机 jitter
 */
static void UpdateTracking(void)
{
  /* 非自动模式或关机：清除追踪状态 */
  if (!systemOn || currentMode != MODE_AUTO) {
    if (g_trackingActive || hasLastTrackingAngle) {
      g_trackingActive = 0;
      hasLastTrackingAngle = 0;
    }
    return;
  }

  if (g_trackingActive) {
    /* 目标丢失超时检查：超过 TRACKING_TIMEOUT(5s) 无新目标 → 退出追踪 */
    if (HAL_GetTick() - g_lastTargetTime > TRACKING_TIMEOUT) {
      g_trackingActive = 0;
      servoPos = SERVO_CENTER;
      SetServoAngle(SERVO_CENTER);        /* 舵机归中 */
      g_trackingAngle = 0;
      hasLastTrackingAngle = 0;
      g_closestX = 0;
      g_closestY = 0;
      return;
    }

    /* 角度变化阈值过滤：仅在角度变化 ≥5° 时才更新舵机，减少 jitter */
    if (!hasLastTrackingAngle ||
        fabsf(g_trackingAngle - lastTrackingAngle) >= TRACKING_THRESHOLD) {
      lastTrackingAngle = g_trackingAngle;
      hasLastTrackingAngle = 1;
    }

    /* 舵机跟随目标角度 */
    servoPos = (int)g_trackingAngle;
    SetServoAngle(servoPos);
    oscillationActive = 0;   /* 追踪时摆头标志清除 */
  }
}

/*
 * PrintStatus — 串口状态打印（每秒一次）
 * 输出格式：[STATUS] Temp | Mode | FanPWM | Osc | Servo | Track
 * 通过 ITM(SWO) 和 USART3 双通道输出
 */
static void PrintStatus(float temp)
{
  if (HAL_GetTick() - lastPrint < 1000) return;  /* 1秒节流 */
  lastPrint = HAL_GetTick();

  /* 温度 + 模式 */
  printf("[STATUS] Temp: %.1f C | Mode: %s", temp,
         !systemOn ? "Standby" :
         (currentMode == MODE_AUTO ? "Auto" : "Manual"));

  /* 风扇 PWM 档位 */
  printf(" | FanPWM: %d (", fanSpeed);
  if (fanSpeed == FAN_OFF)       printf("OFF");
  else if (fanSpeed <= FAN_LOW)  printf("Low");
  else if (fanSpeed <= FAN_MED)  printf("Med");
  else                           printf("High");
  printf(")");

  /* 摆头状态 + 舵机角度 */
  printf(" | Osc: %s", oscillationActive ? "ON" : "OFF");
  printf(" | Servo: %d deg", servoPos);

  /* 追踪目标信息 */
  if (g_trackingActive) {
    printf(" | Track: X=%dmm Y=%dmm Ang=%.1f deg",
           g_closestX, g_closestY, g_trackingAngle);
  } else {
    printf(" | Track: None");
  }
  printf("\r\n");
}

/*
 * BeepStart — 启动蜂鸣器
 * duration: 蜂鸣持续时间（ms）
 * 蜂鸣器为低电平触发型（PNP 驱动），拉低 PA1 导通发声
 */
static void BeepStart(int duration)
{
  beepEndMs = HAL_GetTick() + (uint32_t)duration;  /* 计算结束时间 */
  beepBusy = 1;
}

/*
 * BeepUpdate — 蜂鸣器状态更新（主循环中轮询）
 * 发声期间持续拉低 PA1，到时间后拉高静音
 */
static void BeepUpdate(void)
{
  if (!beepBusy) return;   /* 无蜂鸣任务 */

  if (HAL_GetTick() >= beepEndMs) {
    /* 时间到：拉高 PA1，PNP 截止，静音 */
    HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);
    beepBusy = 0;
    return;
  }

  /* 发声中：拉低 PA1，PNP 导通，发声 */
  HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_RESET);
}

/* USER CODE END 4 */

void Error_Handler(void)
{
  __disable_irq();
  while (1) { }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
}
#endif
