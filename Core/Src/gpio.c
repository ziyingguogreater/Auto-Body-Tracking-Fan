/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    gpio.c
  * @brief   This file provides code for the configuration
  *          of all used GPIO pins.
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
#include "gpio.h"

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/*----------------------------------------------------------------------------*/
/* Configure GPIO                                                             */
/*----------------------------------------------------------------------------*/
/* USER CODE BEGIN 1 */

/* USER CODE END 1 */

/** Configure pins as
        * Analog
        * Input
        * Output
        * EVENT_OUT
        * EXTI
*/
/*
 * MX_GPIO_Init — 所有 GPIO 引脚初始化
 *
 * 配置的引脚：
 *   PA0  (DS18B20)  — 推挽输出，初始低（OneWire 驱动中会动态切换为开漏/输入）
 *   PA1  (BUZZER)   — 推挽输出，初始高（PNP 截止 = 静音）
 *   PA2  (FAN_INB)  — 推挽输出，初始低（风扇正转方向）
 *   PC13 (LED)      — 推挽输出，初始高（低电平点亮，初始灭）
 *   PB5  (IR_RCV)   — 输入上拉（红外接收，空闲为高）
 *
 * 注意：PA6(FAN_PWM) 和 PA8(SERVO_PWM) 在 main.c 的 MX_TIMx_Init 中配置
 *       PA9/PA10(LD2450) 在 ld2450.c 的 LD2450_Init 中配置
 */
void MX_GPIO_Init(void)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO 端口时钟使能 */
  __HAL_RCC_GPIOC_CLK_ENABLE();   /* LED 在 PC13 */
  __HAL_RCC_GPIOD_CLK_ENABLE();   /* HSE 晶振 PD0/PD1 */
  __HAL_RCC_GPIOA_CLK_ENABLE();   /* DS18B20, Buzzer, Fan, Servo, LD2450 */
  __HAL_RCC_GPIOB_CLK_ENABLE();   /* IR 接收 PB5 */

  /* 设置初始输出电平 */
  HAL_GPIO_WritePin(GPIOA, DS18B20_Pin|BUZZER_Pin|FAN_INB_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOC, LED_Pin, GPIO_PIN_SET);  /* LED 初始熄灭（高电平） */

  /* 配置 PA0(DS18B20) / PA1(BUZZER) / PA2(FAN_INB) 为推挽输出 */
  GPIO_InitStruct.Pin = DS18B20_Pin|BUZZER_Pin|FAN_INB_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* 配置 PC13(LED, 低电平点亮) 为推挽输出 */
  GPIO_InitStruct.Pin = LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* 配置 PB5(红外接收输入, 从 PA7 迁移以隔离风扇 PWM EMI) 为上拉输入 */
  GPIO_InitStruct.Pin = IR_RCV_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;   /* 空闲状态为高电平 */
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* 蜂鸣器空闲置高（PNP 截止 = 静音） */
  HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);

}

/* USER CODE BEGIN 2 */

/* USER CODE END 2 */
