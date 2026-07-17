/*
 * ld2450.c — LD2450 毫米波雷达驱动
 *
 * 硬件：LD2450 24GHz 毫米波雷达模块
 * 接口：USART1 (PA9=TX, PA10=RX), 256000 baud, 8N1
 * 功能：检测目标距离(X,Y坐标)，支持最多3个目标，取最近目标用于追踪
 *
 * 数据帧格式（目标信息帧）：
 *   帧头: AA FF 03 00
 *   数据: 3 × 8字节 (每个目标: X低 X高 Y低 Y高 速度低 速度高 分辨率低 分辨率高)
 *   帧尾: 55 CC
 *
 * 追踪算法：
 *   从 3 个目标中选取 Y 最小（距离最近）的有效目标
 *   通过 atan2(X, Y) 计算方位角，映射到舵机角度 30°-150°
 */
#include "ld2450.h"
#include <math.h>

#define LD2450_BAUD 256000   /* LD2450 固定波特率 */

/* ---- USART1 句柄和接收缓冲 ---- */
static UART_HandleTypeDef huart1;
static uint8_t rxBuf[30];    /* 接收缓冲区（一帧 30 字节） */
static int rxIdx = 0;        /* 当前写入位置 */
static uint8_t rxSync = 0;   /* 帧同步标志（0=搜索帧头, 1=接收数据） */

/* ---- 全局变量：最近目标信息（供 main.c 追踪使用） ---- */
int16_t g_closestX = 0;       /* 最近目标 X 坐标（mm，左负右正） */
int16_t g_closestY = 0;       /* 最近目标 Y 坐标（mm，距离） */
float g_trackingAngle = 0;    /* 追踪角度（度，映射到舵机 30-150°） */
uint32_t g_lastTargetTime = 0;/* 最后一次检测到目标的时间戳 */
uint8_t g_trackingActive = 0; /* 追踪是否激活（1=有目标） */

/*
 * ld2450DecodeCoord — 坐标解码
 * LD2450 原始坐标为无符号 16 位，通过位 15 区分正负
 * bit15=1: 正数，值 = raw - 0x8000
 * bit15=0: 负数，值 = -raw
 */
static int16_t ld2450DecodeCoord(uint16_t raw)
{
  if (raw & 0x8000) return (int16_t)(raw - 0x8000);
  return (int16_t)(-(int16_t)raw);
}

/*
 * LD2450_SendCmd — 发送命令帧并等待 ACK
 * cmd: 命令字（16位）
 * val: 命令参数（可为 NULL）
 * len: 参数长度（字节）
 *
 * 命令帧格式：
 *   帧头 FD FC FB FA + 长度(2B) + 命令字(2B) + 参数 + 帧尾 04 03 02 01
 * ACK 格式：
 *   帧头 FD FC FB FA + 长度(2B) + 命令字+0x0100(2B) + 状态(2B) + 帧尾
 *   状态 0x0000 = 成功
 */
static void LD2450_SendCmd(uint16_t cmd, const uint8_t *val, uint16_t len)
{
  uint16_t dataLen = 2 + len;   /* 数据长度 = 命令字(2) + 参数(len) */

  /* 发送帧头 */
  HAL_UART_Transmit(&huart1, (uint8_t*)"\xFD\xFC\xFB\xFA", 4, 100);
  /* 发送数据长度（小端） */
  uint8_t lenBuf[2] = { (uint8_t)(dataLen & 0xFF), (uint8_t)(dataLen >> 8) };
  HAL_UART_Transmit(&huart1, lenBuf, 2, 100);
  /* 发送命令字（小端） */
  uint8_t cmdBuf[2] = { (uint8_t)(cmd & 0xFF), (uint8_t)(cmd >> 8) };
  HAL_UART_Transmit(&huart1, cmdBuf, 2, 100);
  /* 发送参数（如有） */
  if (len > 0 && val) HAL_UART_Transmit(&huart1, (uint8_t*)val, len, 100);
  /* 发送帧尾 */
  HAL_UART_Transmit(&huart1, (uint8_t*)"\x04\x03\x02\x01", 4, 100);

  /* 等待并解析 ACK（超时 200ms） */
  int ackIdx = 0;
  uint8_t headerFound = 0;
  uint8_t ackBuf[20];
  uint32_t t0 = HAL_GetTick();

  while (HAL_GetTick() - t0 < 200) {
    uint8_t b;
    if (HAL_UART_Receive(&huart1, &b, 1, 1) != HAL_OK) continue;
    if (!headerFound) {
      /* 搜索 ACK 帧头 FD */
      if (b == 0xFD) { ackBuf[0] = b; ackIdx = 1; headerFound = 1; }
    } else {
      ackBuf[ackIdx++] = b;
      /* 逐字节校验帧头 FC FB FA */
      if (ackIdx == 2 && b != 0xFC) { headerFound = 0; ackIdx = 0; continue; }
      if (ackIdx == 3 && b != 0xFB) { headerFound = 0; ackIdx = 0; continue; }
      if (ackIdx == 4 && b != 0xFA) { headerFound = 0; ackIdx = 0; continue; }
      /* 接收完整 ACK（至少 10 字节） */
      if (ackIdx >= 10) {
        uint16_t ackCmd = (ackBuf[6] | ((uint16_t)ackBuf[7] << 8));
        uint16_t ackStatus = (ackBuf[8] | ((uint16_t)ackBuf[9] << 8));
        /* 验证：命令字匹配（ACK 命令 = 原命令 + 0x0100）且状态为成功 */
        if (ackCmd == (cmd | 0x0100) && ackStatus == 0x0000) {
          /* 清空接收缓冲中的残留数据 */
          while (HAL_UART_Receive(&huart1, &b, 1, 1) == HAL_OK);
        }
        return;
      }
    }
  }
}

/*
 * LD2450_ConfigureSingleTarget — 配置雷达为单目标模式
 * 发送 3 条命令：
 *   0x00FF: 使能工程模式
 *   0x0080: 设置为单目标追踪
 *   0x00FE: 保存配置并重启
 */
void LD2450_ConfigureSingleTarget(void)
{
  uint8_t enableVal[] = {0x01, 0x00};
  LD2450_SendCmd(0x00FF, enableVal, 2);   /* 使能工程模式 */
  HAL_Delay(50);
  LD2450_SendCmd(0x0080, NULL, 0);        /* 单目标追踪 */
  HAL_Delay(50);
  LD2450_SendCmd(0x00FE, NULL, 0);        /* 保存配置 */
  /* 清空重启后的残留数据 */
  while (HAL_UART_Receive(&huart1, rxBuf, 1, 1) == HAL_OK);
  HAL_Delay(100);
}

/*
 * LD2450_ProcessFrame — 处理一帧完整的雷达数据
 * 从 3 个目标中选出 Y 值最小（距离最近）的有效目标
 * 计算方位角：atan2(X, Y) × (180/π) + 90°，限制在 30°-150°
 */
static void LD2450_ProcessFrame(void)
{
  /* 校验帧尾 55 CC */
  if (rxBuf[28] != 0x55 || rxBuf[29] != 0xCC) return;

  float bestY = 99999.0f;   /* 最近目标的 Y 值（初始设为极大值） */
  int16_t bestX = 0, bestYVal = 0;
  uint8_t found = 0;

  /* 遍历 3 个目标槽位（每个 8 字节，从偏移 4 开始） */
  for (int i = 0; i < 3; i++) {
    int off = 4 + i * 8;
    uint16_t rawX = (uint16_t)(rxBuf[off]   | (rxBuf[off+1] << 8));
    uint16_t rawY = (uint16_t)(rxBuf[off+2] | (rxBuf[off+3] << 8));
    uint16_t res  = (uint16_t)(rxBuf[off+6] | (rxBuf[off+7] << 8));
    int16_t x = ld2450DecodeCoord(rawX);
    int16_t y = ld2450DecodeCoord(rawY);
    /* 选取有效目标（res≠0 且 Y>0 即在雷达前方）中距离最近的 */
    if (res != 0 && y > 0 && y < bestY) {
      bestY = y;
      bestX = x;
      bestYVal = y;
      found = 1;
    }
  }

  if (found) {
    /*
     * 计算方位角：
     * atan2(X, Y) 返回弧度，× 57.29578 (180/π) 转为角度
     * 加 90° 偏移使前方=90°（舵机居中），左 <90°，右 >90°
     */
    float angleDeg = atan2f((float)bestX, (float)bestYVal) * 57.29578f;
    g_trackingAngle = 90.0f + angleDeg;
    /* 限制在舵机可转范围 30°-150° */
    if (g_trackingAngle < 30.0f) g_trackingAngle = 30.0f;
    if (g_trackingAngle > 150.0f) g_trackingAngle = 150.0f;
    /* 更新全局目标信息 */
    g_closestX = bestX;
    g_closestY = bestYVal;
    g_lastTargetTime = HAL_GetTick();
    g_trackingActive = 1;
  }
}

/*
 * LD2450_Init — 雷达硬件初始化
 * 配置 USART1: 256000 baud, 8N1, TX=PA9(复用推挽), RX=PA10(输入上拉)
 */
void LD2450_Init(void)
{
  __HAL_RCC_USART1_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /* PA9 = USART1_TX, 复用推挽输出 */
  GPIO_InitTypeDef g = {0};
  g.Pin = LD2450_TX_Pin;
  g.Mode = GPIO_MODE_AF_PP;
  g.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(LD2450_TX_GPIO_Port, &g);

  /* PA10 = USART1_RX, 输入上拉 */
  g.Pin = LD2450_RX_Pin;
  g.Mode = GPIO_MODE_INPUT;
  g.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(LD2450_RX_GPIO_Port, &g);

  /* USART1 参数配置 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = LD2450_BAUD;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  HAL_UART_Init(&huart1);
}

/*
 * LD2450_Read — 非阻塞读取雷达数据
 * 每次最多读取 64 字节，通过状态机解析帧：
 *   搜索帧头 AA → FF → 03 → 00，然后接收 26 字节数据到帧尾 55 CC
 * 收满 30 字节后调用 LD2450_ProcessFrame() 处理
 */
void LD2450_Read(void)
{
  int cnt = 0;
  uint8_t b;
  while (cnt < 64 && HAL_UART_Receive(&huart1, &b, 1, 0) == HAL_OK) {
    cnt++;
    if (!rxSync) {
      /* 搜索帧头第一个字节 AA */
      if (b == 0xAA) { rxBuf[0] = b; rxIdx = 1; rxSync = 1; }
    } else {
      /* 接收帧数据 */
      rxBuf[rxIdx++] = b;
      /* 逐字节校验帧头 AA FF 03 00 */
      if (rxIdx == 2 && b != 0xFF) { rxSync = 0; rxIdx = 0; continue; }
      if (rxIdx == 3 && b != 0x03) { rxSync = 0; rxIdx = 0; continue; }
      if (rxIdx == 4 && b != 0x00) { rxSync = 0; rxIdx = 0; continue; }
      /* 收满 30 字节（完整帧）→ 处理 */
      if (rxIdx >= 30) {
        LD2450_ProcessFrame();
        rxSync = 0;   /* 重置状态机，等待下一帧 */
      }
    }
  }
}
