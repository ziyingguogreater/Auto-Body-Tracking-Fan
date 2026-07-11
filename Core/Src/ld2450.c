#include "ld2450.h"
#include <math.h>

#define LD2450_BAUD 256000

static UART_HandleTypeDef huart1;
static uint8_t rxBuf[30];
static int rxIdx = 0;
static uint8_t rxSync = 0;

int16_t g_closestX = 0;
int16_t g_closestY = 0;
float g_trackingAngle = 0;
uint32_t g_lastTargetTime = 0;
uint8_t g_trackingActive = 0;

static int16_t ld2450DecodeCoord(uint16_t raw)
{
  if (raw & 0x8000) return (int16_t)(raw - 0x8000);
  return (int16_t)(-(int16_t)raw);
}

static void LD2450_SendCmd(uint16_t cmd, const uint8_t *val, uint16_t len)
{
  uint16_t dataLen = 2 + len;

  HAL_UART_Transmit(&huart1, (uint8_t*)"\xFD\xFC\xFB\xFA", 4, 100);
  uint8_t lenBuf[2] = { (uint8_t)(dataLen & 0xFF), (uint8_t)(dataLen >> 8) };
  HAL_UART_Transmit(&huart1, lenBuf, 2, 100);
  uint8_t cmdBuf[2] = { (uint8_t)(cmd & 0xFF), (uint8_t)(cmd >> 8) };
  HAL_UART_Transmit(&huart1, cmdBuf, 2, 100);
  if (len > 0 && val) HAL_UART_Transmit(&huart1, (uint8_t*)val, len, 100);
  HAL_UART_Transmit(&huart1, (uint8_t*)"\x04\x03\x02\x01", 4, 100);

  int ackIdx = 0;
  uint8_t headerFound = 0;
  uint8_t ackBuf[20];
  uint32_t t0 = HAL_GetTick();

  while (HAL_GetTick() - t0 < 200) {
    uint8_t b;
    if (HAL_UART_Receive(&huart1, &b, 1, 1) != HAL_OK) continue;
    if (!headerFound) {
      if (b == 0xFD) { ackBuf[0] = b; ackIdx = 1; headerFound = 1; }
    } else {
      ackBuf[ackIdx++] = b;
      if (ackIdx == 2 && b != 0xFC) { headerFound = 0; ackIdx = 0; continue; }
      if (ackIdx == 3 && b != 0xFB) { headerFound = 0; ackIdx = 0; continue; }
      if (ackIdx == 4 && b != 0xFA) { headerFound = 0; ackIdx = 0; continue; }
      if (ackIdx >= 10) {
        uint16_t ackCmd = (ackBuf[6] | ((uint16_t)ackBuf[7] << 8));
        uint16_t ackStatus = (ackBuf[8] | ((uint16_t)ackBuf[9] << 8));
        if (ackCmd == (cmd | 0x0100) && ackStatus == 0x0000) {
          while (HAL_UART_Receive(&huart1, &b, 1, 1) == HAL_OK);
        }
        return;
      }
    }
  }
}

void LD2450_ConfigureSingleTarget(void)
{
  uint8_t enableVal[] = {0x01, 0x00};
  LD2450_SendCmd(0x00FF, enableVal, 2);
  HAL_Delay(50);
  LD2450_SendCmd(0x0080, NULL, 0);
  HAL_Delay(50);
  LD2450_SendCmd(0x00FE, NULL, 0);
  while (HAL_UART_Receive(&huart1, rxBuf, 1, 1) == HAL_OK);
  HAL_Delay(100);
}

static void LD2450_ProcessFrame(void)
{
  if (rxBuf[28] != 0x55 || rxBuf[29] != 0xCC) return;

  float bestY = 99999.0f;
  int16_t bestX = 0, bestYVal = 0;
  uint8_t found = 0;

  for (int i = 0; i < 3; i++) {
    int off = 4 + i * 8;
    uint16_t rawX = (uint16_t)(rxBuf[off] | (rxBuf[off+1] << 8));
    uint16_t rawY = (uint16_t)(rxBuf[off+2] | (rxBuf[off+3] << 8));
    uint16_t res  = (uint16_t)(rxBuf[off+6] | (rxBuf[off+7] << 8));
    int16_t x = ld2450DecodeCoord(rawX);
    int16_t y = ld2450DecodeCoord(rawY);
    if (res != 0 && y > 0 && y < bestY) {
      bestY = y;
      bestX = x;
      bestYVal = y;
      found = 1;
    }
  }

  if (found) {
    float angleDeg = atan2f((float)bestX, (float)bestYVal) * 57.29578f;
    g_trackingAngle = 90.0f + angleDeg;
    if (g_trackingAngle < 30.0f) g_trackingAngle = 30.0f;
    if (g_trackingAngle > 150.0f) g_trackingAngle = 150.0f;
    g_closestX = bestX;
    g_closestY = bestYVal;
    g_lastTargetTime = HAL_GetTick();
    g_trackingActive = 1;
  }
}

void LD2450_Init(void)
{
  __HAL_RCC_USART1_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  GPIO_InitTypeDef g = {0};
  g.Pin = LD2450_TX_Pin;
  g.Mode = GPIO_MODE_AF_PP;
  g.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(LD2450_TX_GPIO_Port, &g);

  g.Pin = LD2450_RX_Pin;
  g.Mode = GPIO_MODE_INPUT;
  g.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(LD2450_RX_GPIO_Port, &g);

  huart1.Instance = USART1;
  huart1.Init.BaudRate = LD2450_BAUD;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  HAL_UART_Init(&huart1);
}

void LD2450_Read(void)
{
  int cnt = 0;
  uint8_t b;
  while (cnt < 64 && HAL_UART_Receive(&huart1, &b, 1, 0) == HAL_OK) {
    cnt++;
    if (!rxSync) {
      if (b == 0xAA) { rxBuf[0] = b; rxIdx = 1; rxSync = 1; }
    } else {
      rxBuf[rxIdx++] = b;
      if (rxIdx == 2 && b != 0xFF) { rxSync = 0; rxIdx = 0; continue; }
      if (rxIdx == 3 && b != 0x03) { rxSync = 0; rxIdx = 0; continue; }
      if (rxIdx == 4 && b != 0x00) { rxSync = 0; rxIdx = 0; continue; }
      if (rxIdx >= 30) {
        LD2450_ProcessFrame();
        rxSync = 0;
      }
    }
  }
}
