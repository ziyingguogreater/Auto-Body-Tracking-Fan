#include "ir_nec.h"

static uint32_t IR_PulseInLow(uint32_t timeout_us)
{
  uint32_t start = DWT->CYCCNT;
  uint32_t maxTicks = timeout_us * (SystemCoreClock / 1000000U);
  while (!HAL_GPIO_ReadPin(IR_RCV_GPIO_Port, IR_RCV_Pin)) {
    if ((DWT->CYCCNT - start) > maxTicks) return 0;
  }
  return (DWT->CYCCNT - start) / (SystemCoreClock / 1000000U);
}

static uint32_t IR_PulseInHigh(uint32_t timeout_us)
{
  uint32_t start = DWT->CYCCNT;
  uint32_t maxTicks = timeout_us * (SystemCoreClock / 1000000U);
  while (HAL_GPIO_ReadPin(IR_RCV_GPIO_Port, IR_RCV_Pin)) {
    if ((DWT->CYCCNT - start) > maxTicks) return 0;
  }
  return (DWT->CYCCNT - start) / (SystemCoreClock / 1000000U);
}

void IR_Init(void)
{
}

uint8_t IR_Check(uint32_t *keyCode)
{
  if (HAL_GPIO_ReadPin(IR_RCV_GPIO_Port, IR_RCV_Pin)) return 0;

  uint32_t low = IR_PulseInLow(15000);
  if (low < 7000 || low > 11000) return 0;

  uint32_t high = IR_PulseInHigh(10000);
  if (high < 3000 || high > 6000) return 0;

  uint32_t raw = 0;
  for (int i = 0; i < 32; i++) {
    low = IR_PulseInLow(3000);
    if (low < 300 || low > 1200) return 0;
    high = IR_PulseInHigh(5000);
    raw >>= 1;
    if (high > 1000 && high < 2500) {
      raw |= 0x80000000;
    } else if (!(high > 200 && high < 1000)) {
      return 0;
    }
  }

  IR_PulseInLow(3000);

  *keyCode = raw;
  return 1;
}
