/*
 * ir_nec.c — NEC 红外遥控解码驱动
 *
 * 硬件：HS0038 红外接收模块，接 PB5（GPIO 输入，上拉）
 * 协议：NEC 编码（32位完整码），引导码 9ms LOW + 4.5ms HIGH
 *
 * 抗干扰措施：
 *   1. 500μs 毛刺过滤 — 风扇 PWM 产生的 EMI 毛刺通常 <100μs
 *   2. 5次多数投票读取 — 过滤共地噪声导致的单次误读
 *
 * 使用 DWT 周期计数器实现 us 级精确脉宽测量，不占用定时器资源
 */
#include "ir_nec.h"

#define IR_GLITCH_US  500   /* 毛刺过滤窗口（μs），小于此宽度的 LOW 视为噪声 */

/*
 * ReadIR — 多数投票读取红外引脚
 * 连续采样 5 次，取多数值（≥3 次为 1 则返回 1）
 * 过滤风扇电机 PWM 电流引起的地弹噪声（单次 GPIO 读可能踩中噪声尖峰）
 * 每次读 ~30ns，5 次共 ~150ns，远小于 NEC 最小脉宽 560μs
 */
static inline int ReadIR(void)
{
  int cnt = 0;
  if (HAL_GPIO_ReadPin(IR_RCV_GPIO_Port, IR_RCV_Pin)) cnt++;
  if (HAL_GPIO_ReadPin(IR_RCV_GPIO_Port, IR_RCV_Pin)) cnt++;
  if (HAL_GPIO_ReadPin(IR_RCV_GPIO_Port, IR_RCV_Pin)) cnt++;
  if (HAL_GPIO_ReadPin(IR_RCV_GPIO_Port, IR_RCV_Pin)) cnt++;
  if (HAL_GPIO_ReadPin(IR_RCV_GPIO_Port, IR_RCV_Pin)) cnt++;
  return cnt >= 3;
}

/*
 * IR_PulseInLow — 测量低电平脉宽（μs）
 * timeout_us: 超时时间，超时返回 0
 * 使用 DWT->CYCCNT 精确计时
 */
static uint32_t IR_PulseInLow(uint32_t timeout_us)
{
  uint32_t start = DWT->CYCCNT;
  uint32_t maxTicks = timeout_us * (SystemCoreClock / 1000000U);
  while (!ReadIR()) {    /* 等待引脚变高 */
    if ((DWT->CYCCNT - start) > maxTicks) return 0;
  }
  return (DWT->CYCCNT - start) / (SystemCoreClock / 1000000U);
}

/*
 * IR_PulseInHigh — 测量高电平脉宽（μs）
 * timeout_us: 超时时间，超时返回 0
 */
static uint32_t IR_PulseInHigh(uint32_t timeout_us)
{
  uint32_t start = DWT->CYCCNT;
  uint32_t maxTicks = timeout_us * (SystemCoreClock / 1000000U);
  while (ReadIR()) {     /* 等待引脚变低 */
    if ((DWT->CYCCNT - start) > maxTicks) return 0;
  }
  return (DWT->CYCCNT - start) / (SystemCoreClock / 1000000U);
}

/* IR_Init — 红外接收初始化（引脚已在 gpio.c 中配置，此处留空） */
void IR_Init(void)
{
}

/*
 * IR_Check — 检测并解码 NEC 红外信号
 * keyCode: 输出解码后的 32 位按键码
 * 返回值: 1=解码成功, 0=无信号或解码失败
 *
 * NEC 协议帧结构：
 *   引导码: 9ms LOW + 4.5ms HIGH
 *   数据码: 32 位（8位地址 + 8位地址反码 + 8位命令 + 8位命令反码）
 *   位编码: 0 = 560μs LOW + 560μs HIGH
 *          1 = 560μs LOW + 1680μs HIGH
 *   结束码: 560μs LOW
 */
uint8_t IR_Check(uint32_t *keyCode)
{
  /* 空闲状态为 HIGH，检测到 LOW 才可能有信号 */
  if (ReadIR()) return 0;

  /*
   * 毛刺过滤：风扇 EMI / 地弹噪声会产生短脉冲（通常 <100μs）
   * 要求 LOW 持续至少 500μs 才认为是真正的 NEC 引导码（9ms LOW）
   */
  uint32_t gStart = DWT->CYCCNT;
  uint32_t gMax   = IR_GLITCH_US * (SystemCoreClock / 1000000U);
  do {
    if (ReadIR()) return 0;   /* 500μs 内回升 HIGH → 噪声，丢弃 */
  } while ((DWT->CYCCNT - gStart) <= gMax);

  /* 测量引导码低电平：应为 9ms (允许 7-11ms) */
  uint32_t low = IR_PulseInLow(15000);
  if (low < 7000 || low > 11000) return 0;

  /* 测量引导码高电平：应为 4.5ms (允许 3-6ms) */
  uint32_t high = IR_PulseInHigh(10000);
  if (high < 3000 || high > 6000) return 0;

  /* 解码 32 位数据 */
  uint32_t raw = 0;
  for (int i = 0; i < 32; i++) {
    /* 数据位低电平：应 ~560μs (允许 300-1200μs) */
    low = IR_PulseInLow(3000);
    if (low < 300 || low > 1200) return 0;
    /* 数据位高电平：~560μs=0, ~1680μs=1 */
    high = IR_PulseInHigh(5000);
    raw >>= 1;    /* NEC 先发低位，右移填充 */
    if (high > 1000 && high < 2500) {
      raw |= 0x80000000;   /* 高电平 >1ms → 该位为 1 */
    } else if (!(high > 200 && high < 1000)) {
      return 0;   /* 既不是 0 也不是 1 → 解码失败 */
    }
  }

  /* 读取结束码（560μs LOW） */
  IR_PulseInLow(3000);

  *keyCode = raw;
  return 1;
}
