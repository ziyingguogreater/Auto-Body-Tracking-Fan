/*
 * onewire.h — DS18B20 温度传感器驱动头文件（OneWire 协议）
 *
 * 硬件：DS18B20 数字温度传感器，接 PA0（需 4.7kΩ 外部上拉）
 * 精度：12位模式，分辨率 0.0625°C
 * 特性：基于 DWT 周期计数器的 μs 级精确延时
 */
#ifndef __ONEWIRE_H
#define __ONEWIRE_H

#include "main.h"

/* ---- OneWire 底层协议函数 ---- */
int     OW_Reset(void);           /* 复位脉冲，返回 1=设备存在 */
void    OW_WriteBit(uint8_t bit); /* 写一个位 */
uint8_t OW_ReadBit(void);         /* 读一个位 */
void    OW_WriteByte(uint8_t byte); /* 写一个字节（LSB先发） */
uint8_t OW_ReadByte(void);        /* 读一个字节（LSB先收） */

/* ---- DS18B20 高层接口 ---- */
uint8_t DS18B20_StartConversion(void); /* 启动温度转换，返回 1=成功 */
float   DS18B20_GetTemp(void);         /* 读取温度（°C），异常返回 -1000 */

/* ---- DWT 精确延时函数 ---- */
void    DWT_DelayUS(uint32_t us);   /* 微秒级阻塞延时 */
uint32_t DWT_GetUS(void);           /* 获取当前微秒时间戳 */

#endif
