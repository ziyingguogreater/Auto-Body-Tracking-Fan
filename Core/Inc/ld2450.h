/*
 * ld2450.h — LD2450 毫米波雷达驱动头文件
 *
 * 硬件：LD2450 24GHz 毫米波雷达
 * 接口：USART1 (PA9/PA10), 256000 baud
 * 功能：检测目标 X/Y 坐标（mm），计算方位角驱动舵机追踪
 */
#ifndef __LD2450_H
#define __LD2450_H

#include "main.h"

/* LD2450_Init — 硬件初始化（USART1 + GPIO 配置） */
void LD2450_Init(void);

/* LD2450_Read — 非阻塞读取雷达数据帧（主循环中调用） */
void LD2450_Read(void);

/* LD2450_ConfigureSingleTarget — 配置为单目标追踪模式 */
void LD2450_ConfigureSingleTarget(void);

/* ---- 全局变量：最近目标信息（供 main.c 追踪使用） ---- */
extern int16_t g_closestX;        /* 最近目标 X 坐标（mm，左负右正） */
extern int16_t g_closestY;        /* 最近目标 Y 坐标（mm，距离） */
extern float g_trackingAngle;     /* 追踪角度（度，30-150°映射到舵机） */
extern uint32_t g_lastTargetTime; /* 最后检测到目标的时间戳（用于超时判断） */
extern uint8_t g_trackingActive;  /* 追踪状态（1=有目标, 0=无目标） */

#endif
