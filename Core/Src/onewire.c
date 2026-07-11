#include "onewire.h"

#define OW_PORT DS18B20_GPIO_Port
#define OW_PIN  DS18B20_Pin

void DWT_DelayUS(uint32_t us)
{
  uint32_t start = DWT->CYCCNT;
  uint32_t delay = us * (SystemCoreClock / 1000000U);
  while ((DWT->CYCCNT - start) < delay);
}

uint32_t DWT_GetUS(void)
{
  return DWT->CYCCNT / (SystemCoreClock / 1000000U);
}

static void OW_SetOutput(void)
{
  GPIO_InitTypeDef g = {0};
  g.Pin = OW_PIN;
  g.Mode = GPIO_MODE_OUTPUT_OD;
  g.Pull = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(OW_PORT, &g);
}

static void OW_SetInput(void)
{
  GPIO_InitTypeDef g = {0};
  g.Pin = OW_PIN;
  g.Mode = GPIO_MODE_INPUT;
  g.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(OW_PORT, &g);
}

static inline void OW_Low(void)  { HAL_GPIO_WritePin(OW_PORT, OW_PIN, GPIO_PIN_RESET); }
static uint8_t OW_ReadPin(void) { return (HAL_GPIO_ReadPin(OW_PORT, OW_PIN) == GPIO_PIN_SET) ? 1 : 0; }

int OW_Reset(void)
{
  uint8_t presence;
  __disable_irq();
  OW_SetOutput();
  OW_Low();
  DWT_DelayUS(480);
  OW_SetInput();
  DWT_DelayUS(70);
  presence = !OW_ReadPin();
  DWT_DelayUS(410);
  __enable_irq();
  return presence;
}

void OW_WriteBit(uint8_t bit)
{
  __disable_irq();
  OW_SetOutput();
  OW_Low();
  DWT_DelayUS(2);
  if (bit) {
    OW_SetInput();
    DWT_DelayUS(60);
  } else {
    DWT_DelayUS(60);
    OW_SetInput();
  }
  DWT_DelayUS(2);
  __enable_irq();
}

uint8_t OW_ReadBit(void)
{
  uint8_t bit;
  __disable_irq();
  OW_SetOutput();
  OW_Low();
  DWT_DelayUS(2);
  OW_SetInput();
  DWT_DelayUS(12);
  bit = OW_ReadPin();
  DWT_DelayUS(50);
  __enable_irq();
  return bit;
}

void OW_WriteByte(uint8_t byte)
{
  for (int i = 0; i < 8; i++) {
    OW_WriteBit(byte & 0x01);
    byte >>= 1;
  }
}

uint8_t OW_ReadByte(void)
{
  uint8_t byte = 0;
  for (int i = 0; i < 8; i++) {
    byte >>= 1;
    if (OW_ReadBit()) byte |= 0x80;
  }
  return byte;
}

uint8_t DS18B20_StartConversion(void)
{
  if (!OW_Reset()) return 0;
  OW_WriteByte(0xCC);
  OW_WriteByte(0x44);
  return 1;
}

float DS18B20_GetTemp(void)
{
  uint8_t lsb, msb;
  int16_t raw;
  if (!OW_Reset()) return -1000.0f;
  OW_WriteByte(0xCC);
  OW_WriteByte(0xBE);
  lsb = OW_ReadByte();
  msb = OW_ReadByte();
  OW_Reset();
  raw = ((int16_t)msb << 8) | lsb;
  return raw * 0.0625f;
}
