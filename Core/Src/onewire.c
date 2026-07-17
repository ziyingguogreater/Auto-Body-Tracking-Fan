/*
 * onewire.c — DS18B20 温度传感器驱动（OneWire 协议）
 *
 * 硬件：DS18B20 数字温度传感器，接 PA0（需 4.7kΩ 外部上拉到 3.3V）
 * 协议：OneWire 单总线，半双工，严格时序要求
 *
 * 时序参数：
 *   复位脉冲：拉低 480μs → 释放 → 70μs 后检测存在脉冲 → 等待 410μs
 *   写 1：拉低 2μs → 释放 → 等 60μs
 *   写 0：拉低 60μs → 释放 → 等 2μs
 *   读位：拉低 2μs → 释放 → 12μs 后采样 → 等 50μs
 *
 * 使用 DWT 周期计数器实现 μs 级精确延时
 * 关键操作期间禁用中断（__disable_irq），防止时序被打断
 */
#include "onewire.h"

#define OW_PORT DS18B20_GPIO_Port
#define OW_PIN  DS18B20_Pin

/*
 * DWT_DelayUS — 基于 DWT 周期计数器的微秒级延时
 * us: 延时时间（μs）
 * 精度：1 个时钟周期（72MHz 下约 13.9ns）
 */
void DWT_DelayUS(uint32_t us)
{
  uint32_t start = DWT->CYCCNT;
  uint32_t delay = us * (SystemCoreClock / 1000000U);
  while ((DWT->CYCCNT - start) < delay);
}

/* DWT_GetUS — 获取当前微秒时间戳 */
uint32_t DWT_GetUS(void)
{
  return DWT->CYCCNT / (SystemCoreClock / 1000000U);
}

/*
 * OW_SetOutput — 将 OneWire 引脚配置为开漏输出模式
 * 开漏模式：输出 0 时拉低总线，输出 1 时释放总线（由上拉电阻拉高）
 */
static void OW_SetOutput(void)
{
  GPIO_InitTypeDef g = {0};
  g.Pin = OW_PIN;
  g.Mode = GPIO_MODE_OUTPUT_OD;    /* 开漏输出 */
  g.Pull = GPIO_NOPULL;            /* 依赖外部 4.7kΩ 上拉 */
  g.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(OW_PORT, &g);
}

/* OW_SetInput — 将 OneWire 引脚配置为输入模式（上拉） */
static void OW_SetInput(void)
{
  GPIO_InitTypeDef g = {0};
  g.Pin = OW_PIN;
  g.Mode = GPIO_MODE_INPUT;
  g.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(OW_PORT, &g);
}

/* OW_Low — 拉低 OneWire 总线 */
static inline void OW_Low(void)  { HAL_GPIO_WritePin(OW_PORT, OW_PIN, GPIO_PIN_RESET); }
/* OW_ReadPin — 读取 OneWire 总线电平（1=高, 0=低） */
static uint8_t OW_ReadPin(void) { return (HAL_GPIO_ReadPin(OW_PORT, OW_PIN) == GPIO_PIN_SET) ? 1 : 0; }

/*
 * OW_Reset — OneWire 复位脉冲
 * 拉低总线 480μs → 释放 → 70μs 后检测存在脉冲（DS18B20 拉低总线）
 * 返回值: 1=检测到设备, 0=无设备
 */
int OW_Reset(void)
{
  uint8_t presence;
  __disable_irq();          /* 禁用中断，保证时序精确 */
  OW_SetOutput();
  OW_Low();                 /* 拉低总线 */
  DWT_DelayUS(480);         /* 保持 480μs（复位脉冲） */
  OW_SetInput();            /* 释放总线 */
  DWT_DelayUS(70);          /* 等待 70μs 后检测存在脉冲 */
  presence = !OW_ReadPin(); /* 总线为低 = 设备存在 */
  DWT_DelayUS(410);         /* 等待总线恢复 */
  __enable_irq();           /* 恢复中断 */
  return presence;
}

/*
 * OW_WriteBit — 写一个位到 OneWire 总线
 * 写 1：拉低 2μs → 释放 → 等 60μs
 * 写 0：拉低 60μs → 释放 → 等 2μs
 */
void OW_WriteBit(uint8_t bit)
{
  __disable_irq();
  OW_SetOutput();
  OW_Low();
  DWT_DelayUS(2);           /* 拉低 2μs 启动时隙 */
  if (bit) {
    OW_SetInput();          /* 写 1：释放总线，DS18B20 在 15μs 内采样到高 */
    DWT_DelayUS(60);
  } else {
    DWT_DelayUS(60);        /* 写 0：保持拉低 60μs，DS18B20 采样到低 */
    OW_SetInput();
  }
  DWT_DelayUS(2);           /* 恢复时间 */
  __enable_irq();
}

/*
 * OW_ReadBit — 从 OneWire 总线读一个位
 * 拉低 2μs → 释放 → 12μs 后采样 → 等 50μs 恢复
 * 返回值: 0 或 1
 */
uint8_t OW_ReadBit(void)
{
  uint8_t bit;
  __disable_irq();
  OW_SetOutput();
  OW_Low();
  DWT_DelayUS(2);           /* 拉低 2μs 启动读时隙 */
  OW_SetInput();            /* 释放总线 */
  DWT_DelayUS(12);          /* 等待 12μs 后采样 */
  bit = OW_ReadPin();       /* 读取总线电平 */
  DWT_DelayUS(50);          /* 等待时隙结束 */
  __enable_irq();
  return bit;
}

/*
 * OW_WriteByte — 写一个字节（LSB 先发）
 */
void OW_WriteByte(uint8_t byte)
{
  for (int i = 0; i < 8; i++) {
    OW_WriteBit(byte & 0x01);
    byte >>= 1;
  }
}

/*
 * OW_ReadByte — 读一个字节（LSB 先收）
 */
uint8_t OW_ReadByte(void)
{
  uint8_t byte = 0;
  for (int i = 0; i < 8; i++) {
    byte >>= 1;
    if (OW_ReadBit()) byte |= 0x80;
  }
  return byte;
}

/*
 * DS18B20_StartConversion — 启动温度转换
 * 发送 Skip ROM (0xCC) + Convert T (0x44)
 * 返回值: 1=成功, 0=设备未响应
 * 转换结果在 750ms 后可用（12位精度模式）
 */
uint8_t DS18B20_StartConversion(void)
{
  if (!OW_Reset()) return 0;   /* 检测设备存在 */
  OW_WriteByte(0xCC);          /* Skip ROM：跳过 ROM 匹配（单设备） */
  OW_WriteByte(0x44);          /* Convert T：启动温度转换 */
  return 1;
}

/*
 * DS18B20_GetTemp — 读取温度值
 * 发送 Skip ROM (0xCC) + Read Scratchpad (0xBE)
 * 读取 2 字节温度数据（LSB + MSB）
 * 返回值: 温度（°C），传感器异常返回 -1000.0
 *
 * DS18B20 12位模式：分辨率 0.0625°C
 * raw 为有符号 16 位补码，乘以 0.0625 得到实际温度
 */
float DS18B20_GetTemp(void)
{
  uint8_t lsb, msb;
  int16_t raw;
  if (!OW_Reset()) return -1000.0f;  /* 设备未响应 */
  OW_WriteByte(0xCC);                /* Skip ROM */
  OW_WriteByte(0xBE);                /* Read Scratchpad：读暂存器 */
  lsb = OW_ReadByte();               /* 温度低字节 */
  msb = OW_ReadByte();               /* 温度高字节 */
  OW_Reset();                        /* 提前结束读取（只需前2字节） */
  raw = ((int16_t)msb << 8) | lsb;  /* 拼接为 16 位有符号整数 */
  return raw * 0.0625f;              /* 转换为摄氏度 */
}
