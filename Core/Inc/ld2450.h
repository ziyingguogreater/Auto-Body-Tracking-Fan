#ifndef __LD2450_H
#define __LD2450_H

#include "main.h"

void LD2450_Init(void);
void LD2450_Read(void);
void LD2450_ConfigureSingleTarget(void);

extern int16_t g_closestX;
extern int16_t g_closestY;
extern float g_trackingAngle;
extern uint32_t g_lastTargetTime;
extern uint8_t g_trackingActive;

#endif
