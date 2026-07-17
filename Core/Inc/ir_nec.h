/*
 * ir_nec.h — NEC 红外遥控解码驱动头文件
 *
 * 硬件：HS0038 红外接收模块，接 PB5
 * 协议：NEC 编码，32位完整码
 * 特性：500μs 毛刺过滤 + 5次多数投票，抗风扇 EMI 干扰
 */
#ifndef __IR_NEC_H
#define __IR_NEC_H

#include "main.h"

/* IR_Init — 红外接收初始化（引脚在 gpio.c 中配置） */
void IR_Init(void);

/*
 * IR_Check — 检测并解码 NEC 红外信号
 * keyCode: 输出 32 位按键码
 * 返回值: 1=解码成功, 0=无信号或失败
 */
uint8_t IR_Check(uint32_t *keyCode);

#endif
