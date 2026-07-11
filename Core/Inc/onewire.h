#ifndef __ONEWIRE_H
#define __ONEWIRE_H

#include "main.h"

int     OW_Reset(void);
void    OW_WriteBit(uint8_t bit);
uint8_t OW_ReadBit(void);
void    OW_WriteByte(uint8_t byte);
uint8_t OW_ReadByte(void);

uint8_t DS18B20_StartConversion(void);
float   DS18B20_GetTemp(void);

void    DWT_DelayUS(uint32_t us);
uint32_t DWT_GetUS(void);

#endif
