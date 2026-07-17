/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f1xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
/* ---- STM32 引脚定义（与 CubeMX .ioc 文件同步） ---- */

/* PA0 — DS18B20 温度传感器数据线（OneWire，需 4.7kΩ 外部上拉） */
#define DS18B20_Pin GPIO_PIN_0
#define DS18B20_GPIO_Port GPIOA

/* PA1 — 蜂鸣器控制（PNP 驱动，低电平触发=响，高电平=静音） */
#define BUZZER_Pin GPIO_PIN_1
#define BUZZER_GPIO_Port GPIOA

/* PA2 — 风扇方向控制（固定 LOW = 正转） */
#define FAN_INB_Pin GPIO_PIN_2
#define FAN_INB_GPIO_Port GPIOA

/* PC13 — 板载 LED（低电平点亮，用作心跳指示） */
#define LED_Pin GPIO_PIN_13
#define LED_GPIO_Port GPIOC

/* PA6 — 风扇 PWM 调速（TIM3_CH1, ~3.9kHz, 0-255 占空比） */
#define FAN_IA_Pin GPIO_PIN_6
#define FAN_IA_GPIO_Port GPIOA

/* PB5 — 红外接收输入（HS0038, NEC 协议）
   原接 PA7，因与 PA2 风扇 PWM 同端口产生 EMI 串扰，移至 PB5 物理隔离 */
#define IR_RCV_Pin GPIO_PIN_5
#define IR_RCV_GPIO_Port GPIOB

/* PA8 — 舵机 PWM 信号（TIM1_CH1, 50Hz, 脉宽 250-1250 对应 0°-180°） */
#define SERVO_Pin GPIO_PIN_8
#define SERVO_GPIO_Port GPIOA

/* PA9/PA10 — LD2450 毫米波雷达串口（USART1, 256000 baud） */
#define LD2450_TX_Pin GPIO_PIN_9       /* STM32 TX → 雷达 RX */
#define LD2450_TX_GPIO_Port GPIOA
#define LD2450_RX_Pin GPIO_PIN_10      /* 雷达 TX → STM32 RX */
#define LD2450_RX_GPIO_Port GPIOA

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
