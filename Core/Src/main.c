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
#include "onewire.h"
#include "ld2450.h"
#include "ir_nec.h"
#include <math.h>
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum { MODE_AUTO = 0, MODE_MANUAL = 1 } Mode_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define FAN_OFF   0
#define FAN_LOW   80
#define FAN_MED   160
#define FAN_HIGH  255

#define TEMP_LOW   25.0f
#define TEMP_MID   30.0f
#define TEMP_HIGH  35.0f

#define SERVO_MIN    30
#define SERVO_MAX    150
#define SERVO_CENTER 90
#define SERVO_STEP   2
#define SERVO_DELAY  15
#define OSC_INTERVAL 500
#define TRACKING_TIMEOUT  5000
#define TRACKING_THRESHOLD 5.0f

#define IR_KEY_OK       0xF906BF40
#define IR_KEY_POWER    0xFA05BF40
#define IR_KEY_FAN_UP   0xF20DBF40
#define IR_KEY_FAN_DOWN 0xEE11BF40
#define IR_KEY_STAR     0xFE01BF40
#define IR_KEY_HASH     0x00000000
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static TIM_HandleTypeDef htim1;
static TIM_HandleTypeDef htim3;

static Mode_t   currentMode       = MODE_AUTO;
static int      fanSpeed          = FAN_OFF;
static int      manualFanSpeed    = FAN_LOW;
static uint8_t  fanRunning        = 0;
static uint8_t  manualOscillation = 0;
static uint8_t  oscillationActive = 0;

static int      servoPos       = SERVO_CENTER;
static uint32_t lastServoStep  = 0;
static uint32_t lastOscToggle  = 0;
static int      servoDir       = SERVO_STEP;

static float    cachedTemp       = 0.0f;
static uint32_t lastTempRequest  = 0;
static uint8_t  tempRequested    = 0;

static float    lastTrackingAngle   = 0;
static uint8_t  hasLastTrackingAngle = 0;

static uint32_t beepEndMs        = 0;
static uint32_t beepNextToggleUs = 0;
static uint8_t  beepBusy         = 0;

static uint32_t lastLedToggle    = 0;
static uint8_t  ledState         = 0;

static uint32_t lastPrint        = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void MX_TIM1_Init(void);
static void MX_TIM3_Init(void);
static void SetFanPWM(int pwm);
static void SetServoAngle(int angle);
static void BeepStart(int duration);
static void BeepUpdate(void);
static void CheckIR(void);
static void RunAutoMode(float temp);
static void RunManualMode(void);
static void ContinuousOscillation(void);
static void IntermittentOscillation(void);
static void UpdateTracking(void);
static void PrintStatus(float temp);
static int  FanSpeedUp(int current);
static int  FanSpeedDown(int current);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#if !defined(DEBUG_SEMIHOSTING)
#pragma import(__use_no_semihosting_swi)

struct __FILE { int handle; };
FILE __stdout;
FILE __stdin;
FILE __stderr;

int fputc(int ch, FILE *f) { return ch; }
int fgetc(FILE *f) { return -1; }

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
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  MX_TIM1_Init();
  MX_TIM3_Init();
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);

  SetFanPWM(FAN_OFF);
  SetServoAngle(SERVO_CENTER);

  LD2450_Init();
  LD2450_ConfigureSingleTarget();

  IR_Init();

  BeepStart(150);
  HAL_Delay(120);
  BeepStart(150);

  printf("==================================\r\n");
  printf(" Smart Fan - STM32F103C8T6\r\n");
  printf("==================================\r\n");
  printf("Auto mode ready. Press OK to toggle.\r\n");
  printf("----------------------------------\r\n");
  /* USER CODE END 2 */

  while (1)
  {
    /* USER CODE BEGIN 3 */
    BeepUpdate();

    for (int i = 0; i < 3; i++) {
      CheckIR();
    }

    if (!tempRequested && HAL_GetTick() - lastTempRequest >= 2000) {
      if (DS18B20_StartConversion()) {
        lastTempRequest = HAL_GetTick();
        tempRequested = 1;
      }
    }
    if (tempRequested && HAL_GetTick() - lastTempRequest >= 800) {
      float t = DS18B20_GetTemp();
      if (t > -100.0f) {
        cachedTemp = t;
      } else {
        static uint32_t lastWarn = 0;
        if (HAL_GetTick() - lastWarn > 10000) {
          printf("[WARN] DS18B20 not found! Check PA0 and 4.7k pull-up.\r\n");
          lastWarn = HAL_GetTick();
        }
      }
      tempRequested = 0;
    }

    LD2450_Read();

    if (currentMode == MODE_AUTO) {
      RunAutoMode(cachedTemp);
    } else {
      RunManualMode();
    }

    UpdateTracking();

    PrintStatus(cachedTemp);

    if (HAL_GetTick() - lastLedToggle >= 500) {
      ledState = !ledState;
      HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin,
                        ledState ? GPIO_PIN_RESET : GPIO_PIN_SET);
      lastLedToggle = HAL_GetTick();
    }
    /* USER CODE END 3 */
  }
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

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

  HAL_RCC_EnableCSS();
}

/* USER CODE BEGIN 4 */

static void MX_TIM1_Init(void)
{
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTime = {0};

  __HAL_RCC_TIM1_CLK_ENABLE();

  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 143;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 9999;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  HAL_TIM_PWM_Init(&htim1);

  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 750;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1);

  sBreakDeadTime.OffStateRunMode = TIM_OSSR_ENABLE;
  sBreakDeadTime.OffStateIDLEMode = TIM_OSSI_ENABLE;
  sBreakDeadTime.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTime.DeadTime = 0;
  sBreakDeadTime.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTime.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTime.BreakFilter = 0;
  sBreakDeadTime.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTime);

  GPIO_InitTypeDef g = {0};
  __HAL_RCC_GPIOA_CLK_ENABLE();
  g.Pin = SERVO_Pin;
  g.Mode = GPIO_MODE_AF_PP;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(SERVO_GPIO_Port, &g);
}

static void MX_TIM3_Init(void)
{
  TIM_OC_InitTypeDef sConfigOC = {0};

  __HAL_RCC_TIM3_CLK_ENABLE();

  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 71;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 255;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  HAL_TIM_PWM_Init(&htim3);

  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1);

  GPIO_InitTypeDef g = {0};
  __HAL_RCC_GPIOA_CLK_ENABLE();
  g.Pin = FAN_IA_Pin;
  g.Mode = GPIO_MODE_AF_PP;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(FAN_IA_GPIO_Port, &g);
}

static void SetFanPWM(int pwm)
{
  if (pwm > 0) {
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pwm);
    HAL_GPIO_WritePin(FAN_INB_GPIO_Port, FAN_INB_Pin, GPIO_PIN_RESET);
  } else {
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
    HAL_GPIO_WritePin(FAN_INB_GPIO_Port, FAN_INB_Pin, GPIO_PIN_RESET);
  }
  fanSpeed = pwm;
}

static void SetServoAngle(int angle)
{
  if (angle < 0) angle = 0;
  if (angle > 180) angle = 180;
  uint32_t pulse = 250 + (uint32_t)(angle * 1000UL / 180UL);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pulse);
}

static int FanSpeedUp(int current)
{
  if (current >= FAN_HIGH) return FAN_HIGH;
  if (current >= FAN_MED)  return FAN_HIGH;
  if (current >= FAN_LOW)  return FAN_MED;
  return FAN_LOW;
}

static int FanSpeedDown(int current)
{
  if (current <= FAN_OFF)  return FAN_OFF;
  if (current <= FAN_LOW)  return FAN_OFF;
  if (current <= FAN_MED)  return FAN_LOW;
  return FAN_MED;
}

static void CheckIR(void)
{
  uint32_t keyCode;
  if (!IR_Check(&keyCode)) return;

  if (keyCode == IR_KEY_OK) {
    currentMode = (currentMode == MODE_AUTO) ? MODE_MANUAL : MODE_AUTO;
    if (currentMode == MODE_AUTO) {
      printf(">> Switch to [Auto Mode]\r\n");
      manualOscillation = 0;
    } else {
      printf(">> Switch to [Manual Mode]\r\n");
      fanRunning = 1;
      oscillationActive = manualOscillation;
    }
    BeepStart(60);

  } else if (keyCode == IR_KEY_POWER) {
    if (currentMode == MODE_AUTO) {
      currentMode = MODE_MANUAL;
      printf(">> Switch to [Manual Mode]\r\n");
    }
    fanRunning = !fanRunning;
    printf(fanRunning ? ">> Fan: ON\r\n" : ">> Fan: OFF\r\n");
    if (fanRunning) {
      manualFanSpeed = FAN_LOW;
    } else {
      manualOscillation = 0;
      oscillationActive = 0;
      servoPos = SERVO_CENTER;
    }
    BeepStart(60);

  } else if (keyCode == IR_KEY_FAN_UP) {
    if (currentMode == MODE_AUTO) {
      currentMode = MODE_MANUAL;
      printf(">> Switch to [Manual Mode]\r\n");
    }
    manualFanSpeed = FanSpeedUp(manualFanSpeed);
    fanRunning = 1;
    printf(">> Fan speed: %d\r\n", manualFanSpeed);
    BeepStart(60);

  } else if (keyCode == IR_KEY_FAN_DOWN) {
    if (currentMode == MODE_AUTO) {
      currentMode = MODE_MANUAL;
      printf(">> Switch to [Manual Mode]\r\n");
    }
    manualFanSpeed = FanSpeedDown(manualFanSpeed);
    fanRunning = (manualFanSpeed > FAN_OFF);
    printf(">> Fan speed: %d\r\n", manualFanSpeed);
    BeepStart(60);

  } else if (keyCode == IR_KEY_STAR) {
    manualOscillation = !manualOscillation;
    if (currentMode == MODE_AUTO) {
      printf(">> Oscillation (override): %s\r\n", manualOscillation ? "ON" : "OFF");
    } else {
      printf(">> Oscillation: %s(30-150 deg)\r\n", manualOscillation ? "ON " : "OFF");
    }
    BeepStart(60);

  } else if (IR_KEY_HASH != 0 && keyCode == IR_KEY_HASH) {
    fanRunning = 0;
    manualFanSpeed = FAN_LOW;
    manualOscillation = 0;
    oscillationActive = 0;
    servoPos = SERVO_CENTER;
    printf(">> Emergency Stop\r\n");
    BeepStart(60);
  }
}

static void RunAutoMode(float temp)
{
  if (temp < TEMP_LOW) {
    SetFanPWM(FAN_OFF);
  } else if (temp < TEMP_MID) {
    SetFanPWM(FAN_LOW);
  } else if (temp < TEMP_HIGH) {
    SetFanPWM(FAN_MED);
  } else {
    SetFanPWM(FAN_HIGH);
  }

  if (manualOscillation) {
    ContinuousOscillation();
  } else if (temp < TEMP_MID) {
    oscillationActive = 0;
    servoPos = SERVO_CENTER;
    SetServoAngle(SERVO_CENTER);
  } else if (temp < TEMP_HIGH) {
    IntermittentOscillation();
  } else {
    ContinuousOscillation();
  }
}

static void RunManualMode(void)
{
  if (fanRunning) {
    SetFanPWM(manualFanSpeed);
  } else {
    SetFanPWM(FAN_OFF);
  }

  if (manualOscillation) {
    oscillationActive = 1;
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
  } else {
    oscillationActive = 0;
    servoPos = SERVO_CENTER;
    SetServoAngle(SERVO_CENTER);
  }
}

static void ContinuousOscillation(void)
{
  oscillationActive = 1;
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

static void IntermittentOscillation(void)
{
  oscillationActive = 1;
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

static void UpdateTracking(void)
{
  if (currentMode != MODE_AUTO) {
    if (g_trackingActive || hasLastTrackingAngle) {
      g_trackingActive = 0;
      hasLastTrackingAngle = 0;
    }
    return;
  }

  if (g_trackingActive) {
    if (HAL_GetTick() - g_lastTargetTime > TRACKING_TIMEOUT) {
      g_trackingActive = 0;
      servoPos = SERVO_CENTER;
      SetServoAngle(SERVO_CENTER);
      g_trackingAngle = 0;
      hasLastTrackingAngle = 0;
      g_closestX = 0;
      g_closestY = 0;
      return;
    }

    if (!hasLastTrackingAngle ||
        fabsf(g_trackingAngle - lastTrackingAngle) >= TRACKING_THRESHOLD) {
      lastTrackingAngle = g_trackingAngle;
      hasLastTrackingAngle = 1;
    }

    servoPos = (int)g_trackingAngle;
    SetServoAngle(servoPos);
    oscillationActive = 0;
  }
}

static void PrintStatus(float temp)
{
  if (HAL_GetTick() - lastPrint < 1000) return;
  lastPrint = HAL_GetTick();

  printf("[STATUS] Temp: %.1f C | Mode: %s", temp,
         currentMode == MODE_AUTO ? "Auto" : "Manual");

  printf(" | FanPWM: %d (", fanSpeed);
  if (fanSpeed == FAN_OFF)       printf("OFF");
  else if (fanSpeed <= FAN_LOW)  printf("Low");
  else if (fanSpeed <= FAN_MED)  printf("Med");
  else                           printf("High");
  printf(")");

  printf(" | Osc: %s", oscillationActive ? "ON" : "OFF");
  printf(" | Servo: %d deg", servoPos);

  if (g_trackingActive) {
    printf(" | Track: X=%dmm Y=%dmm Ang=%.1f deg",
           g_closestX, g_closestY, g_trackingAngle);
  } else {
    printf(" | Track: None");
  }
  printf("\r\n");
}

static void BeepStart(int duration)
{
  beepEndMs = HAL_GetTick() + (uint32_t)duration;
  beepNextToggleUs = DWT_GetUS();
  beepBusy = 1;
}

static void BeepUpdate(void)
{
  if (!beepBusy) return;
  uint32_t nowMs = HAL_GetTick();
  uint32_t nowUs = DWT_GetUS();

  if (nowMs >= beepEndMs) {
    HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);
    beepBusy = 0;
    return;
  }

  if (nowUs - beepNextToggleUs < 500000U) {
    HAL_GPIO_TogglePin(BUZZER_GPIO_Port, BUZZER_Pin);
    beepNextToggleUs = nowUs + 250;
  }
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
