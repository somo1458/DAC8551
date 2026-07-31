/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : 通过 USART1 控制 TPS74401、REF5025 和 DAC8551 板卡
  ******************************************************************************
  */
/* USER CODE END Header */

/* 头文件 --------------------------------------------------------------------*/
#include "main.h"

/* 私有头文件 ----------------------------------------------------------------*/
/* USER CODE BEGIN Includes */ 
#include "dac8551.h"
#include "waveform.h"
#include <stdbool.h>
#include <stdarg.h>
#include <stdio.h>
/* USER CODE END Includes */

/* 私有宏定义 ----------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/*
 * 主程序模块划分：
 * 1. 板卡控制：PA3 控制 ENLD，PA4 控制 DAC8551 SYNC；
 * 2. DC 输出：把 D、V、MV 命令转换为 16 位 DAC 码并单次写入；
 * 3. 波形输出：生成正弦波、梯形方波、PAM4 和双二进制信号；
 * 4. 串口服务：USART1 中断接收并写入环形队列，主循环解析 ASCII 命令。
 */
#define DAC8551_REFERENCE_MV       2500U
#define DAC8551_DEFAULT_CODE       32768U
#define ENLD_STARTUP_DELAY_MS      100U
#define ENLD_ZERO_SETTLE_DELAY_MS    5U
#define UART_COMMAND_IDLE_MS       200U
#define FIRMWARE_VERSION_TEXT       "WAVEFORM-V5-CLOCK-AUTO"
#define UART_LINE_BUFFER_SIZE      96U
#define UART_PRINT_BUFFER_SIZE     192U
#define UART_RX_QUEUE_SIZE         128U
#define SINE_DEFAULT_FREQUENCY_HZ  1000U
#define SQUARE_DEFAULT_FREQUENCY_HZ 100U
#define WAVE_DEFAULT_LOW_MV           0U
#define WAVE_DEFAULT_HIGH_MV       2500U
#define SQUARE_DEFAULT_RISE_US      200U
#define SQUARE_DEFAULT_FALL_US      200U
#define MULTILEVEL_DEFAULT_EDGE_US   100U
#define MULTILEVEL_DEFAULT_HOLD_US   100U
#define PATTERN_STORAGE_SIZE        (WAVEFORM_MAX_PATTERN_LENGTH + 1U)
/* USER CODE END PD */

/* 私有变量 ------------------------------------------------------------------*/
SPI_HandleTypeDef hspi1;
UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
/* DAC8551、板卡电源以及 USART1 行缓冲区的运行状态。 */
static DAC8551_HandleTypeDef g_dac8551;
static uint16_t g_target_dac_code = DAC8551_DEFAULT_CODE;
static bool g_enld_enabled;
static uint8_t g_uart_interrupt_byte;
static uint8_t g_uart_rx_queue[UART_RX_QUEUE_SIZE];
static volatile uint8_t g_uart_rx_queue_head;
static volatile uint8_t g_uart_rx_queue_tail;
static volatile bool g_uart_rx_overflow;
static char g_uart_line_buffer[UART_LINE_BUFFER_SIZE];
static uint16_t g_uart_line_length;
static uint32_t g_uart_last_receive_tick;
static uint32_t g_spi1_clock_hz;

/* 下一次启动正弦波或方波时使用的用户配置。 */
static uint16_t g_wave_low_mv = WAVE_DEFAULT_LOW_MV;
static uint16_t g_wave_high_mv = WAVE_DEFAULT_HIGH_MV;
static uint16_t g_sine_frequency_hz = SINE_DEFAULT_FREQUENCY_HZ;
static uint16_t g_square_frequency_hz = SQUARE_DEFAULT_FREQUENCY_HZ;
static uint16_t g_square_rise_time_us = SQUARE_DEFAULT_RISE_US;
static uint16_t g_square_fall_time_us = SQUARE_DEFAULT_FALL_US;

/* PAM4 的四个电平、各电平保持时间、边沿时间和自定义循环图样。 */
static uint16_t g_pam4_level_mv[4] = {0U, 833U, 1667U, 2500U};
static uint16_t g_pam4_hold_time_us[4] = {100U, 100U, 100U, 100U};
static uint16_t g_pam4_rise_time_us = MULTILEVEL_DEFAULT_EDGE_US;
static uint16_t g_pam4_fall_time_us = MULTILEVEL_DEFAULT_EDGE_US;
static char g_pam4_pattern[PATTERN_STORAGE_SIZE] = "0123";
static uint8_t g_pam4_pattern_length = 4U;

/* 双二进制信号的三个电平、保持时间、边沿时间和待编码二进制序列。 */
static uint16_t g_db_level_mv[3] = {0U, 1250U, 2500U};
static uint16_t g_db_hold_time_us[3] = {100U, 100U, 100U};
static uint16_t g_db_rise_time_us = MULTILEVEL_DEFAULT_EDGE_US;
static uint16_t g_db_fall_time_us = MULTILEVEL_DEFAULT_EDGE_US;
static char g_db_bits[PATTERN_STORAGE_SIZE] = "00101101";
static uint8_t g_db_bits_length = 8U;
/* USER CODE END PV */

/* 私有函数声明 --------------------------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI1_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */
static void UART_Printf(const char *format, ...);
static void UART_PrintHelp(void);
static void UART_PrintStatus(void);
static void UART_ProcessByte(uint8_t byte);
static void UART_ProcessPendingLine(void);
static bool UART_ReadQueuedByte(uint8_t *byte);
static void UART_QueueByteFromInterrupt(uint8_t byte);
static void UART_StartInterruptReceive(void);
static void Command_ProcessLine(const char *line);
static bool ParseDacCode(const char *text, uint16_t *code);
static bool ParseVoltageMillivolts(const char *text, uint16_t *millivolts);
static uint16_t VoltageMillivoltsToCode(uint16_t millivolts);
static uint16_t CodeToVoltageMillivolts(uint16_t code);
static void SetTargetDacCode(uint16_t code);
static bool ProcessWaveformCommand(const char *line);
static void Waveform_PrintStatus(void);
static void Waveform_StartSineCommand(uint16_t frequency_hz);
static void Waveform_StartSquareCommand(uint16_t frequency_hz);
static void Waveform_StartPam4Command(void);
static void Waveform_StartDbCommand(void);
static bool Waveform_SetPattern(const char *text,
                                char *storage,
                                uint8_t *length,
                                char maximum_digit);
static bool Waveform_SetLevel(uint16_t *levels,
                              uint8_t level_count,
                              uint8_t index,
                              uint16_t value);
static bool Waveform_IsValidTime(uint16_t value, bool allow_zero);
static const char *SkipCommandSeparators(const char *text);
static bool TextStartsWithIgnoreCase(const char *text, const char *prefix);
static bool ProcessEnldCommand(const char *line);
static void Board_SetEnld(bool enabled);
static DAC8551_StatusTypeDef Board_ShutdownEnld(void);
static uint32_t SPI_SelectSafePrescaler(uint32_t peripheral_clock_hz);
static uint32_t SPI_GetPrescalerDivider(uint32_t prescaler);
/* USER CODE END PFP */

/**
  * @brief  应用程序入口函数
  * @retval int 程序返回值（嵌入式程序不会正常返回）
  */
int main(void)
{
  DAC8551_StatusTypeDef status;

  /* 依次初始化 HAL、系统时钟、GPIO、SPI1 和 USART1。 */
  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_SPI1_Init();
  MX_USART1_UART_Init();

  /* USER CODE BEGIN 2 */
  /* 先启动 USART1 中断接收，再打印启动信息，避免波形运行时丢失命令字节。 */
  UART_StartInterruptReceive();
  UART_Printf("\r\nBOOT: STM32F407 USART1 ready.\r\n");
  UART_Printf("FW: %s\r\n", FIRMWARE_VERSION_TEXT);
  UART_Printf("USART1 RX PA10 idle level: %s\r\n",
              (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_10) == GPIO_PIN_SET) ?
              "HIGH" : "LOW");

  /* 仅绑定 SPI 接口，不向尚未上电的 DAC8551 写入数据。 */
  status = DAC8551_Configure(&g_dac8551,
                             &hspi1,
                             DAC_SYNC_GPIO_Port,
                             DAC_SYNC_Pin,
                             g_target_dac_code);
  if (status != DAC8551_STATUS_OK)
  {
    UART_Printf("ERR: DAC8551 interface setup failed (%u).\r\n",
                (unsigned int)status);
  }
  /* 板卡尚未上电时把 SYNC 保持为低，避免通过数字输入反向供电。 */
  HAL_GPIO_WritePin(DAC_SYNC_GPIO_Port, DAC_SYNC_Pin, GPIO_PIN_RESET);
  /* 波形模块只配置 TIM2，收到波形启动命令后才真正启动中断。 */
  Waveform_Init(&g_dac8551);

  UART_Printf("READY: ENLD is OFF; send ENLD1 to power the DAC board.\r\n");
  UART_Printf("REF5025 reference: 2.500 V.\r\n");
  UART_PrintStatus();
  UART_PrintHelp();
  /* USER CODE END 2 */

  /* 主循环 */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    uint8_t received_byte;

    /* 中断只负责收字节，命令拼接和执行仍放在主循环中完成。 */
    while (UART_ReadQueuedByte(&received_byte))
    {
      g_uart_last_receive_tick = HAL_GetTick();
      UART_ProcessByte(received_byte);
    }

    if (g_uart_rx_overflow)
    {
      g_uart_rx_overflow = false;
      g_uart_line_length = 0U;
      UART_Printf("ERR: USART1 receive queue overflow; command discarded.\r\n");
    }

    if ((g_uart_line_length != 0U) &&
        ((HAL_GetTick() - g_uart_last_receive_tick) >=
         UART_COMMAND_IDLE_MS))
    {
      /* 串口工具未发送回车换行时，空闲一段时间后也执行已接收的命令。 */
      UART_ProcessPendingLine();
    }
  }
  /* USER CODE END WHILE */
}

/**
  * @brief  配置系统时钟
  * @retval 无
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /* 使用16 MHz HSI，经PLL产生32 MHz系统时钟。 */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8U;
  RCC_OscInitStruct.PLL.PLLN = 96U;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV6;
  RCC_OscInitStruct.PLL.PLLQ = 6U;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                               RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief  初始化 SPI1
  * @retval 无
  */
static void MX_SPI1_Init(void)
{
  uint32_t peripheral_clock_hz = HAL_RCC_GetPCLK2Freq();

  /* SPI1：主机、Mode 1、8位、MSB优先，分频自动限制SCLK不超过20 MHz。 */
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler =
      SPI_SelectSafePrescaler(peripheral_clock_hz);
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10U;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  g_spi1_clock_hz = peripheral_clock_hz /
      SPI_GetPrescalerDivider(hspi1.Init.BaudRatePrescaler);
}

/**
  * @brief  初始化 USART1
  * @retval 无
  */
static void MX_USART1_UART_Init(void)
{
  /* USART1：PA9发送、PA10接收，115200-8-N-1，无硬件流控。 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief  初始化 GPIO
  * @retval 无
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();

  /* 安全启动：PA3/ENLD和PA4/SYNC均保持低电平，避免反向供电。 */
  HAL_GPIO_WritePin(ENLD_GPIO_Port, ENLD_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(DAC_SYNC_GPIO_Port, DAC_SYNC_Pin, GPIO_PIN_RESET);

  GPIO_InitStruct.Pin = ENLD_Pin | DAC_SYNC_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}

/* USER CODE BEGIN 4 */
/* 格式化串口输出，所有命令响应都通过本函数发送。 */
static void UART_Printf(const char *format, ...)
{
  char buffer[UART_PRINT_BUFFER_SIZE];
  va_list args;
  int length;

  va_start(args, format);
  length = vsnprintf(buffer, sizeof(buffer), format, args);
  va_end(args);

  if (length <= 0)
  {
    return;
  }

  if ((uint32_t)length >= sizeof(buffer))
  {
    length = (int)sizeof(buffer) - 1;
  }

  (void)HAL_UART_Transmit(&huart1,
                          (uint8_t *)buffer,
                          (uint16_t)length,
                          1000U);
}

/* 打印完整的串口命令帮助。 */
static void UART_PrintHelp(void)
{
  UART_Printf("\r\nCommands (Enter is optional):\r\n");
  UART_Printf("  ENLD1 / ENLD0 / ENLD? : power on / off / query\r\n");
  UART_Printf("  D32768 or D0x8000     : set 16-bit raw DAC code\r\n");
  UART_Printf("  V1.250                : set voltage in volts\r\n");
  UART_Printf("  MV1250                : set voltage in millivolts\r\n");
  UART_Printf("  SIN10000              : start sine, up to 10000 Hz\r\n");
  UART_Printf("  SQ10000               : start trapezoidal square, up to 10000 Hz\r\n");
  UART_Printf("  LOW0 / HIGH2500       : set waveform limits in mV\r\n");
  UART_Printf("  RISE500 / FALL500     : set square transition time in us\r\n");
  UART_Printf("  PAM4                  : start PAM4 cyclic pattern\r\n");
  UART_Printf("  PAM4PAT=12310         : set PAM4 cyclic level sequence\r\n");
  UART_Printf("  PAM4L0=0..PAM4L3=2500: set four levels in mV\r\n");
  UART_Printf("  PAM4T0=100..PAM4T3=100: set level hold times in us\r\n");
  UART_Printf("  PAM4SLOPE=500         : set PAM4 rise and fall time in us\r\n");
  UART_Printf("  PAM4RISE / PAM4FALL   : set PAM4 edges separately\r\n");
  UART_Printf("  DB                    : start duobinary output\r\n");
  UART_Printf("  DBBITS=00101101       : set cyclic binary source bits\r\n");
  UART_Printf("  DBL0=0..DBL2=2500    : set three levels in mV\r\n");
  UART_Printf("  DBT0=100..DBT2=100   : set level hold times in us\r\n");
  UART_Printf("  DBSLOPE=500           : set DB rise and fall time in us\r\n");
  UART_Printf("  DBRISE / DBFALL       : set DB edges separately\r\n");
  UART_Printf("  STOP / WAVE?          : stop / show waveform state\r\n");
  UART_Printf("  R                     : show target and board state\r\n");
  UART_Printf("  H                     : show this help\r\n\r\n");
}

/* 打印 DC 目标、ENLD、参考电压以及当前波形状态。 */
static void UART_PrintStatus(void)
{
  uint16_t millivolts = CodeToVoltageMillivolts(g_target_dac_code);

  UART_Printf("Target: %u (0x%04X), ideal %u.%03u V\r\n",
              (unsigned int)g_target_dac_code,
              (unsigned int)g_target_dac_code,
              (unsigned int)(millivolts / 1000U),
              (unsigned int)(millivolts % 1000U));
  UART_Printf("ENLD: %s, REF: 2.500 V\r\n",
              g_enld_enabled ? "ON" : "OFF");
  Waveform_PrintStatus();
}

/*
 * 逐字节处理 USART1 输入：支持回车、换行、退格和可打印 ASCII 字符。
 * 单条命令最长为 UART_LINE_BUFFER_SIZE - 1 个字符。
 */
static void UART_ProcessByte(uint8_t byte)
{
  if ((byte == '\r') || (byte == '\n'))
  {
    UART_ProcessPendingLine();
    return;
  }

  if ((byte == 0x08U) || (byte == 0x7FU))
  {
    if (g_uart_line_length != 0U)
    {
      --g_uart_line_length;
    }
    return;
  }

  if ((byte < 0x20U) || (byte > 0x7EU))
  {
    return;
  }

  if (g_uart_line_length < (UART_LINE_BUFFER_SIZE - 1U))
  {
    g_uart_line_buffer[g_uart_line_length] = (char)byte;
    ++g_uart_line_length;
  }
  else
  {
    g_uart_line_length = 0U;
    UART_Printf("ERR: command is too long.\r\n");
  }
}

/* 给命令补上字符串结束符，打印 RX 回显并交给命令分发器。 */
static void UART_ProcessPendingLine(void)
{
  if (g_uart_line_length == 0U)
  {
    return;
  }

  g_uart_line_buffer[g_uart_line_length] = '\0';
  UART_Printf("RX: %s\r\n", g_uart_line_buffer);
  Command_ProcessLine(g_uart_line_buffer);
  g_uart_line_length = 0U;
}

/*
 * 从单生产者、单消费者环形队列中读取一个字节。
 * 队列写指针只在 USART1 中断中修改，读指针只在主循环中修改，
 * Cortex-M4 对 8 位变量的访问是原子的，因此这里不需要关闭全局中断。
 */
static bool UART_ReadQueuedByte(uint8_t *byte)
{
  uint8_t tail;

  if (byte == NULL)
  {
    return false;
  }

  tail = g_uart_rx_queue_tail;
  if (tail == g_uart_rx_queue_head)
  {
    return false;
  }

  *byte = g_uart_rx_queue[tail];
  ++tail;
  if (tail >= UART_RX_QUEUE_SIZE)
  {
    tail = 0U;
  }
  g_uart_rx_queue_tail = tail;
  return true;
}

/*
 * USART1 接收完成中断调用本函数，把新字节压入 128 字节环形队列。
 * 队列满时不覆盖旧数据，而是设置溢出标志并丢弃当前命令。
 */
static void UART_QueueByteFromInterrupt(uint8_t byte)
{
  uint8_t next_head = g_uart_rx_queue_head + 1U;

  if (next_head >= UART_RX_QUEUE_SIZE)
  {
    next_head = 0U;
  }

  if (next_head == g_uart_rx_queue_tail)
  {
    g_uart_rx_overflow = true;
    return;
  }

  g_uart_rx_queue[g_uart_rx_queue_head] = byte;
  g_uart_rx_queue_head = next_head;
}

/* 启动 USART1 单字节中断接收；每次完成后由回调函数重新挂接。 */
static void UART_StartInterruptReceive(void)
{
  if (HAL_UART_Receive_IT(&huart1, &g_uart_interrupt_byte, 1U) != HAL_OK)
  {
    Error_Handler();
  }
}

/*
 * HAL 的 USART1 单字节接收完成回调。
 * 这里只入队并立即恢复下一字节接收，不在高优先级中断中解析或打印命令。
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if ((huart == NULL) || (huart->Instance != USART1))
  {
    return;
  }

  UART_QueueByteFromInterrupt(g_uart_interrupt_byte);
  if (HAL_UART_Receive_IT(&huart1, &g_uart_interrupt_byte, 1U) != HAL_OK)
  {
    g_uart_rx_overflow = true;
  }
}

/* USART1 出现帧错误、噪声或溢出时清除状态并恢复中断接收。 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if ((huart == NULL) || (huart->Instance != USART1))
  {
    return;
  }

  __HAL_UART_DISABLE_IT(huart, UART_IT_RXNE);
  __HAL_UART_DISABLE_IT(huart, UART_IT_PE);
  __HAL_UART_DISABLE_IT(huart, UART_IT_ERR);
  __HAL_UART_CLEAR_OREFLAG(huart);
  huart->ErrorCode = HAL_UART_ERROR_NONE;
  huart->RxState = HAL_UART_STATE_READY;
  g_uart_rx_overflow = true;
  (void)HAL_UART_Receive_IT(huart, &g_uart_interrupt_byte, 1U);
}

/*
 * 串口命令总分发器：
 * 帮助/状态 → 波形命令 → ENLD 命令 → 毫伏/电压/DAC 原始码命令。
 */
static void Command_ProcessLine(const char *line)
{
  const char *argument = line;
  uint16_t value;

  while (*argument == ' ')
  {
    ++argument;
  }

  if (((argument[0] == 'H') || (argument[0] == 'h')) &&
      ((argument[1] == '\0') || (argument[1] == ' ')))
  {
    UART_PrintHelp();
    return;
  }

  if ((((argument[0] == 'R') || (argument[0] == 'r')) ||
       ((argument[0] == 'I') || (argument[0] == 'i'))) &&
      ((argument[1] == '\0') || (argument[1] == ' ')))
  {
    UART_PrintStatus();
    return;
  }

  if (ProcessWaveformCommand(argument))
  {
    return;
  }

  if (ProcessEnldCommand(argument))
  {
    return;
  }

  if (((argument[0] == 'M') || (argument[0] == 'm')) &&
      ((argument[1] == 'V') || (argument[1] == 'v')))
  {
    argument += 2;
    while ((*argument == ' ') || (*argument == '=') || (*argument == ':'))
    {
      ++argument;
    }

    if (!ParseDacCode(argument, &value) ||
        (value > DAC8551_REFERENCE_MV))
    {
      UART_Printf("ERR: use MV0..MV2500.\r\n");
      return;
    }

    SetTargetDacCode(VoltageMillivoltsToCode(value));
    return;
  }

  if ((argument[0] == 'V') || (argument[0] == 'v'))
  {
    ++argument;
    while ((*argument == ' ') || (*argument == '=') || (*argument == ':'))
    {
      ++argument;
    }

    if (!ParseVoltageMillivolts(argument, &value))
    {
      UART_Printf("ERR: use V0.000..V2.500.\r\n");
      return;
    }

    SetTargetDacCode(VoltageMillivoltsToCode(value));
    return;
  }

  if ((argument[0] == 'D') || (argument[0] == 'd'))
  {
    ++argument;
    if (((argument[0] == 'A') || (argument[0] == 'a')) &&
        ((argument[1] == 'C') || (argument[1] == 'c')))
    {
      argument += 2;
    }

    while ((*argument == ' ') || (*argument == '=') || (*argument == ':'))
    {
      ++argument;
    }
  }

  if (!ParseDacCode(argument, &value))
  {
    UART_Printf("ERR: use D0..D65535, for example D32768.\r\n");
    return;
  }

  SetTargetDacCode(value);
}

/* 解析 0～65535 的十进制或带 0x 前缀的十六进制整数。 */
static bool ParseDacCode(const char *text, uint16_t *code)
{
  uint32_t value = 0U;
  uint32_t base = 10U;
  uint32_t digit_count = 0U;
  uint32_t digit;

  if ((text == NULL) || (code == NULL))
  {
    return false;
  }

  while (*text == ' ')
  {
    ++text;
  }

  if ((text[0] == '0') && ((text[1] == 'x') || (text[1] == 'X')))
  {
    base = 16U;
    text += 2;
  }

  while (*text != '\0')
  {
    if ((*text >= '0') && (*text <= '9'))
    {
      digit = (uint32_t)(*text - '0');
    }
    else if ((base == 16U) && (*text >= 'a') && (*text <= 'f'))
    {
      digit = (uint32_t)(*text - 'a') + 10U;
    }
    else if ((base == 16U) && (*text >= 'A') && (*text <= 'F'))
    {
      digit = (uint32_t)(*text - 'A') + 10U;
    }
    else
    {
      break;
    }

    if (value > ((65535U - digit) / base))
    {
      return false;
    }

    value = (value * base) + digit;
    ++digit_count;
    ++text;
  }

  while (*text == ' ')
  {
    ++text;
  }

  if ((digit_count == 0U) || (*text != '\0'))
  {
    return false;
  }

  *code = (uint16_t)value;
  return true;
}

/* 把 V1.250 形式的字符串转换成 1250 mV，最多保留三位小数。 */
static bool ParseVoltageMillivolts(const char *text, uint16_t *millivolts)
{
  uint32_t whole = 0U;
  uint32_t fraction = 0U;
  uint32_t whole_digits = 0U;
  uint32_t fraction_digits = 0U;
  uint32_t total;

  if ((text == NULL) || (millivolts == NULL))
  {
    return false;
  }

  while (*text == ' ')
  {
    ++text;
  }

  while ((*text >= '0') && (*text <= '9'))
  {
    whole = (whole * 10U) + (uint32_t)(*text - '0');
    if (whole > 2U)
    {
      return false;
    }
    ++whole_digits;
    ++text;
  }

  if (*text == '.')
  {
    ++text;
    while ((*text >= '0') && (*text <= '9') && (fraction_digits < 3U))
    {
      fraction = (fraction * 10U) + (uint32_t)(*text - '0');
      ++fraction_digits;
      ++text;
    }
  }

  if ((whole_digits == 0U) && (fraction_digits == 0U))
  {
    return false;
  }

  while (fraction_digits < 3U)
  {
    fraction *= 10U;
    ++fraction_digits;
  }

  while (*text == ' ')
  {
    ++text;
  }

  total = (whole * 1000U) + fraction;
  if ((*text != '\0') || (total > DAC8551_REFERENCE_MV))
  {
    return false;
  }

  *millivolts = (uint16_t)total;
  return true;
}

/* 按 2.500 V 参考电压把毫伏值转换为 16 位 DAC 码。 */
static uint16_t VoltageMillivoltsToCode(uint16_t millivolts)
{
  uint32_t code;

  if (millivolts >= DAC8551_REFERENCE_MV)
  {
    return 65535U;
  }

  code = (((uint32_t)millivolts * 65536U) +
          (DAC8551_REFERENCE_MV / 2U)) /
         DAC8551_REFERENCE_MV;
  return (uint16_t)code;
}

/* 把 16 位 DAC 码换算成用于串口显示的理论毫伏值。 */
static uint16_t CodeToVoltageMillivolts(uint16_t code)
{
  return (uint16_t)((((uint32_t)code * DAC8551_REFERENCE_MV) + 32768U) /
                    65536U);
}

/*
 * 设置新的 DC 目标值。
 * 若波形正在运行则先停止 TIM2；ENLD 关闭时只保存目标，不访问 DAC。
 */
static void SetTargetDacCode(uint16_t code)
{
  DAC8551_StatusTypeDef status;

  Waveform_Stop();
  g_target_dac_code = code;

  if (!g_enld_enabled)
  {
    UART_Printf("OK: target stored; ENLD is OFF, send ENLD1 to apply.\r\n");
    UART_PrintStatus();
    return;
  }

  status = DAC8551_WriteCode(&g_dac8551, code);
  if (status == DAC8551_STATUS_OK)
  {
    UART_Printf("OK: DAC updated.\r\n");
    UART_PrintStatus();
  }
  else
  {
    UART_Printf("ERR: DAC write failed, status=%u, SPI=0x%08lX.\r\n",
                (unsigned int)status,
                (unsigned long)HAL_SPI_GetError(&hspi1));
  }
}

/*
 * 识别并执行所有波形相关命令。
 * 方波边沿时间表示从当前电平到目标电平的完整过渡时间。
 * PAM4PAT 是四电平的自定义循环序列；DBBITS 是自动编码的二进制源序列。
 */
static bool ProcessWaveformCommand(const char *line)
{
  const char *argument;
  uint16_t value;
  uint8_t index;

  if (line == NULL)
  {
    return false;
  }

  if (TextStartsWithIgnoreCase(line, "STOP"))
  {
    argument = SkipCommandSeparators(line + 4);
    if (*argument != '\0')
    {
      UART_Printf("ERR: use STOP.\r\n");
      return true;
    }
    SetTargetDacCode(g_target_dac_code);
    UART_Printf("OK: waveform stopped; DC target restored.\r\n");
    return true;
  }

  if (TextStartsWithIgnoreCase(line, "WAVE?"))
  {
    argument = SkipCommandSeparators(line + 5);
    if (*argument != '\0')
    {
      UART_Printf("ERR: use WAVE?.\r\n");
      return true;
    }
    Waveform_PrintStatus();
    return true;
  }

  if (TextStartsWithIgnoreCase(line, "PAM4PAT"))
  {
    argument = SkipCommandSeparators(line + 7);
    if (!Waveform_SetPattern(argument,
                             g_pam4_pattern,
                             &g_pam4_pattern_length,
                             '3'))
    {
      UART_Printf("ERR: PAM4PAT needs 1..32 digits, each digit 0..3.\r\n");
      return true;
    }
    UART_Printf("OK: PAM4 cyclic pattern=%s; send PAM4 to apply.\r\n",
                g_pam4_pattern);
    return true;
  }

  if (TextStartsWithIgnoreCase(line, "PAM4SLOPE"))
  {
    argument = SkipCommandSeparators(line + 9);
    if (!ParseDacCode(argument, &value) || !Waveform_IsValidTime(value, true))
    {
      UART_Printf("ERR: PAM4SLOPE must be 0 or %lu..60000 us.\r\n",
                  (unsigned long)Waveform_GetTimeResolutionUs());
      return true;
    }
    g_pam4_rise_time_us = value;
    g_pam4_fall_time_us = value;
    UART_Printf("OK: PAM4 rise=fall=%u us; send PAM4 to apply.\r\n",
                (unsigned int)value);
    return true;
  }

  if (TextStartsWithIgnoreCase(line, "PAM4RISE") ||
      TextStartsWithIgnoreCase(line, "PAM4FALL"))
  {
    bool is_rise = TextStartsWithIgnoreCase(line, "PAM4RISE");
    argument = SkipCommandSeparators(line + 8);
    if (!ParseDacCode(argument, &value) || !Waveform_IsValidTime(value, true))
    {
      UART_Printf("ERR: PAM4 edge must be 0 or %lu..60000 us.\r\n",
                  (unsigned long)Waveform_GetTimeResolutionUs());
      return true;
    }
    if (is_rise)
    {
      g_pam4_rise_time_us = value;
    }
    else
    {
      g_pam4_fall_time_us = value;
    }
    UART_Printf("OK: PAM4 %s=%u us; send PAM4 to apply.\r\n",
                is_rise ? "rise" : "fall",
                (unsigned int)value);
    return true;
  }

  if (TextStartsWithIgnoreCase(line, "PAM4L"))
  {
    index = (uint8_t)(line[5] - '0');
    argument = SkipCommandSeparators(line + 6);
    if ((line[5] < '0') || (line[5] > '3') ||
        !ParseDacCode(argument, &value) ||
        !Waveform_SetLevel(g_pam4_level_mv, 4U, index, value))
    {
      UART_Printf("ERR: use PAM4L0..PAM4L3; levels must increase within 0..2500 mV.\r\n");
      return true;
    }
    UART_Printf("OK: PAM4 level %u=%u mV; send PAM4 to apply.\r\n",
                (unsigned int)index,
                (unsigned int)value);
    return true;
  }

  if (TextStartsWithIgnoreCase(line, "PAM4T"))
  {
    index = (uint8_t)(line[5] - '0');
    argument = SkipCommandSeparators(line + 6);
    if ((line[5] < '0') || (line[5] > '3') ||
        !ParseDacCode(argument, &value) ||
        !Waveform_IsValidTime(value, false))
    {
      UART_Printf("ERR: PAM4 hold time must be %lu..60000 us.\r\n",
                  (unsigned long)Waveform_GetTimeResolutionUs());
      return true;
    }
    g_pam4_hold_time_us[index] = value;
    UART_Printf("OK: PAM4 level %u hold=%u us; send PAM4 to apply.\r\n",
                (unsigned int)index,
                (unsigned int)value);
    return true;
  }

  if (TextStartsWithIgnoreCase(line, "PAM4"))
  {
    argument = SkipCommandSeparators(line + 4);
    if (*argument != '\0')
    {
      UART_Printf("ERR: use PAM4, PAM4PAT, PAM4Lx, PAM4Tx or PAM4SLOPE.\r\n");
      return true;
    }
    Waveform_StartPam4Command();
    return true;
  }

  if (TextStartsWithIgnoreCase(line, "DBBITS"))
  {
    argument = SkipCommandSeparators(line + 6);
    if (!Waveform_SetPattern(argument, g_db_bits, &g_db_bits_length, '1'))
    {
      UART_Printf("ERR: DBBITS needs 1..32 binary digits.\r\n");
      return true;
    }
    UART_Printf("OK: DB source bits=%s; send DB to encode and apply.\r\n",
                g_db_bits);
    return true;
  }

  if (TextStartsWithIgnoreCase(line, "DBSLOPE"))
  {
    argument = SkipCommandSeparators(line + 7);
    if (!ParseDacCode(argument, &value) || !Waveform_IsValidTime(value, true))
    {
      UART_Printf("ERR: DBSLOPE must be 0 or %lu..60000 us.\r\n",
                  (unsigned long)Waveform_GetTimeResolutionUs());
      return true;
    }
    g_db_rise_time_us = value;
    g_db_fall_time_us = value;
    UART_Printf("OK: DB rise=fall=%u us; send DB to apply.\r\n",
                (unsigned int)value);
    return true;
  }

  if (TextStartsWithIgnoreCase(line, "DBRISE") ||
      TextStartsWithIgnoreCase(line, "DBFALL"))
  {
    bool is_rise = TextStartsWithIgnoreCase(line, "DBRISE");
    argument = SkipCommandSeparators(line + 6);
    if (!ParseDacCode(argument, &value) || !Waveform_IsValidTime(value, true))
    {
      UART_Printf("ERR: DB edge must be 0 or %lu..60000 us.\r\n",
                  (unsigned long)Waveform_GetTimeResolutionUs());
      return true;
    }
    if (is_rise)
    {
      g_db_rise_time_us = value;
    }
    else
    {
      g_db_fall_time_us = value;
    }
    UART_Printf("OK: DB %s=%u us; send DB to apply.\r\n",
                is_rise ? "rise" : "fall",
                (unsigned int)value);
    return true;
  }

  if (TextStartsWithIgnoreCase(line, "DBL"))
  {
    index = (uint8_t)(line[3] - '0');
    argument = SkipCommandSeparators(line + 4);
    if ((line[3] < '0') || (line[3] > '2') ||
        !ParseDacCode(argument, &value) ||
        !Waveform_SetLevel(g_db_level_mv, 3U, index, value))
    {
      UART_Printf("ERR: use DBL0..DBL2; levels must increase within 0..2500 mV.\r\n");
      return true;
    }
    UART_Printf("OK: DB level %u=%u mV; send DB to apply.\r\n",
                (unsigned int)index,
                (unsigned int)value);
    return true;
  }

  if (TextStartsWithIgnoreCase(line, "DBT"))
  {
    index = (uint8_t)(line[3] - '0');
    argument = SkipCommandSeparators(line + 4);
    if ((line[3] < '0') || (line[3] > '2') ||
        !ParseDacCode(argument, &value) ||
        !Waveform_IsValidTime(value, false))
    {
      UART_Printf("ERR: DB hold time must be %lu..60000 us.\r\n",
                  (unsigned long)Waveform_GetTimeResolutionUs());
      return true;
    }
    g_db_hold_time_us[index] = value;
    UART_Printf("OK: DB level %u hold=%u us; send DB to apply.\r\n",
                (unsigned int)index,
                (unsigned int)value);
    return true;
  }

  if (TextStartsWithIgnoreCase(line, "DB"))
  {
    argument = SkipCommandSeparators(line + 2);
    if (*argument != '\0')
    {
      UART_Printf("ERR: use DB, DBBITS, DBLx, DBTx or DBSLOPE.\r\n");
      return true;
    }
    Waveform_StartDbCommand();
    return true;
  }

  if (TextStartsWithIgnoreCase(line, "SINE"))
  {
    argument = SkipCommandSeparators(line + 4);
    value = g_sine_frequency_hz;
    if ((*argument != '\0') && !ParseDacCode(argument, &value))
    {
      UART_Printf("ERR: use SINE1..SINE10000.\r\n");
      return true;
    }
    if ((value == 0U) || (value > WAVEFORM_MAX_FREQUENCY_HZ))
    {
      UART_Printf("ERR: sine frequency must be 1..10000 Hz.\r\n");
      return true;
    }
    Waveform_StartSineCommand(value);
    return true;
  }

  if (TextStartsWithIgnoreCase(line, "SIN"))
  {
    argument = SkipCommandSeparators(line + 3);
    value = g_sine_frequency_hz;
    if ((*argument != '\0') && !ParseDacCode(argument, &value))
    {
      UART_Printf("ERR: use SIN1..SIN10000.\r\n");
      return true;
    }
    if ((value == 0U) || (value > WAVEFORM_MAX_FREQUENCY_HZ))
    {
      UART_Printf("ERR: sine frequency must be 1..10000 Hz.\r\n");
      return true;
    }
    Waveform_StartSineCommand(value);
    return true;
  }

  if (TextStartsWithIgnoreCase(line, "SQUARE"))
  {
    argument = SkipCommandSeparators(line + 6);
    value = g_square_frequency_hz;
    if ((*argument != '\0') && !ParseDacCode(argument, &value))
    {
      UART_Printf("ERR: use SQUARE1..SQUARE10000.\r\n");
      return true;
    }
    if ((value == 0U) || (value > WAVEFORM_MAX_FREQUENCY_HZ))
    {
      UART_Printf("ERR: square frequency must be 1..10000 Hz.\r\n");
      return true;
    }
    Waveform_StartSquareCommand(value);
    return true;
  }

  if (TextStartsWithIgnoreCase(line, "SQ"))
  {
    argument = SkipCommandSeparators(line + 2);
    value = g_square_frequency_hz;
    if ((*argument != '\0') && !ParseDacCode(argument, &value))
    {
      UART_Printf("ERR: use SQ1..SQ10000.\r\n");
      return true;
    }
    if ((value == 0U) || (value > WAVEFORM_MAX_FREQUENCY_HZ))
    {
      UART_Printf("ERR: square frequency must be 1..10000 Hz.\r\n");
      return true;
    }
    Waveform_StartSquareCommand(value);
    return true;
  }

  if (TextStartsWithIgnoreCase(line, "LOW"))
  {
    argument = SkipCommandSeparators(line + 3);
    if (!ParseDacCode(argument, &value) ||
        (value >= g_wave_high_mv) ||
        (value >= DAC8551_REFERENCE_MV))
    {
      UART_Printf("ERR: LOW must be below HIGH and below 2500 mV.\r\n");
      return true;
    }
    g_wave_low_mv = value;
    UART_Printf("OK: LOW=%u mV; restart SIN or SQ to apply.\r\n",
                (unsigned int)value);
    return true;
  }

  if (TextStartsWithIgnoreCase(line, "HIGH"))
  {
    argument = SkipCommandSeparators(line + 4);
    if (!ParseDacCode(argument, &value) ||
        (value <= g_wave_low_mv) ||
        (value > DAC8551_REFERENCE_MV))
    {
      UART_Printf("ERR: HIGH must be above LOW and at most 2500 mV.\r\n");
      return true;
    }
    g_wave_high_mv = value;
    UART_Printf("OK: HIGH=%u mV; restart SIN or SQ to apply.\r\n",
                (unsigned int)value);
    return true;
  }

  if (TextStartsWithIgnoreCase(line, "RISE"))
  {
    argument = SkipCommandSeparators(line + 4);
    if (!ParseDacCode(argument, &value) ||
        !Waveform_IsValidTime(value, true))
    {
      UART_Printf("ERR: RISE must be 0 or %lu..60000 us.\r\n",
                  (unsigned long)Waveform_GetTimeResolutionUs());
      return true;
    }
    g_square_rise_time_us = value;
    UART_Printf("OK: square rise time=%u us; restart SQ to apply.\r\n",
                (unsigned int)value);
    return true;
  }

  if (TextStartsWithIgnoreCase(line, "FALL"))
  {
    argument = SkipCommandSeparators(line + 4);
    if (!ParseDacCode(argument, &value) ||
        !Waveform_IsValidTime(value, true))
    {
      UART_Printf("ERR: FALL must be 0 or %lu..60000 us.\r\n",
                  (unsigned long)Waveform_GetTimeResolutionUs());
      return true;
    }
    g_square_fall_time_us = value;
    UART_Printf("OK: square fall time=%u us; restart SQ to apply.\r\n",
                (unsigned int)value);
    return true;
  }

  return false;
}

/* 区分并打印“当前实际运行参数”和“下一次启动配置”。 */
static void Waveform_PrintStatus(void)
{
  Waveform_InfoTypeDef info;
  Waveform_ModeTypeDef mode;
  const char *mode_text = "DC";

  Waveform_GetInfo(&info);
  mode = info.mode;
  if (mode == WAVEFORM_MODE_SINE)
  {
    mode_text = "SINE";
  }
  else if (mode == WAVEFORM_MODE_SQUARE)
  {
    mode_text = "SQUARE";
  }
  else if (mode == WAVEFORM_MODE_PAM4)
  {
    mode_text = "PAM4";
  }
  else if (mode == WAVEFORM_MODE_DUOBINARY)
  {
    mode_text = "DB";
  }

  UART_Printf("Clock: HCLK=%lu Hz, PCLK2=%lu Hz, SPI1=%lu Hz (limit=%lu Hz), settle=%lu us\r\n",
              (unsigned long)HAL_RCC_GetHCLKFreq(),
              (unsigned long)HAL_RCC_GetPCLK2Freq(),
              (unsigned long)g_spi1_clock_hz,
              (unsigned long)DAC8551_MAX_SPI_CLOCK_HZ,
              (unsigned long)DAC8551_SETTLING_TIME_US);
  UART_Printf("Wave: %s, sample=%lu S/s, resolution=%lu us, sine max=%u Hz",
              mode_text,
              (unsigned long)Waveform_GetSampleRateHz(),
              (unsigned long)Waveform_GetTimeResolutionUs(),
              (unsigned int)Waveform_GetMaxSineFrequencyHz());
  if ((mode == WAVEFORM_MODE_SINE) || (mode == WAVEFORM_MODE_SQUARE))
  {
    UART_Printf(", active=%u Hz, %u..%u mV",
                (unsigned int)info.frequency_hz,
                (unsigned int)CodeToVoltageMillivolts(info.low_code),
                (unsigned int)CodeToVoltageMillivolts(info.high_code));
  }
  else if ((mode == WAVEFORM_MODE_PAM4) ||
           (mode == WAVEFORM_MODE_DUOBINARY))
  {
    UART_Printf(", levels=%u, pattern length=%u",
                (unsigned int)info.level_count,
                (unsigned int)info.pattern_length);
  }
  if (info.spi_fault)
  {
    UART_Printf(", SPI_FAULT");
  }
  UART_Printf("\r\n");
  UART_Printf("Next: range=%u..%u mV; sine=%u Hz; square=%u Hz, rise=%u us, fall=%u us\r\n",
              (unsigned int)g_wave_low_mv,
              (unsigned int)g_wave_high_mv,
              (unsigned int)g_sine_frequency_hz,
              (unsigned int)g_square_frequency_hz,
              (unsigned int)g_square_rise_time_us,
              (unsigned int)g_square_fall_time_us);
  UART_Printf("PAM4: L=%u/%u/%u/%u mV, T=%u/%u/%u/%u us, edge=%u/%u us, PAT=%s\r\n",
              (unsigned int)g_pam4_level_mv[0],
              (unsigned int)g_pam4_level_mv[1],
              (unsigned int)g_pam4_level_mv[2],
              (unsigned int)g_pam4_level_mv[3],
              (unsigned int)g_pam4_hold_time_us[0],
              (unsigned int)g_pam4_hold_time_us[1],
              (unsigned int)g_pam4_hold_time_us[2],
              (unsigned int)g_pam4_hold_time_us[3],
              (unsigned int)g_pam4_rise_time_us,
              (unsigned int)g_pam4_fall_time_us,
              g_pam4_pattern);
  UART_Printf("DB: L=%u/%u/%u mV, T=%u/%u/%u us, edge=%u/%u us, BITS=%s\r\n",
              (unsigned int)g_db_level_mv[0],
              (unsigned int)g_db_level_mv[1],
              (unsigned int)g_db_level_mv[2],
              (unsigned int)g_db_hold_time_us[0],
              (unsigned int)g_db_hold_time_us[1],
              (unsigned int)g_db_hold_time_us[2],
              (unsigned int)g_db_rise_time_us,
              (unsigned int)g_db_fall_time_us,
              g_db_bits);
}

/* 检查 ENLD 状态，将毫伏范围换算为 DAC 码并启动正弦波。 */
static void Waveform_StartSineCommand(uint16_t frequency_hz)
{
  Waveform_ResultTypeDef result;
  uint16_t maximum_frequency = Waveform_GetMaxSineFrequencyHz();

  if (!g_enld_enabled)
  {
    UART_Printf("ERR: ENLD is OFF; send ENLD1 first.\r\n");
    return;
  }

  if (frequency_hz > maximum_frequency)
  {
    UART_Printf("ERR: current sample rate allows sine only up to %u Hz with %u points/period.\r\n",
                (unsigned int)maximum_frequency,
                (unsigned int)WAVEFORM_SINE_MIN_POINTS_PER_PERIOD);
    return;
  }

  result = Waveform_StartSine(frequency_hz,
                             VoltageMillivoltsToCode(g_wave_low_mv),
                             VoltageMillivoltsToCode(g_wave_high_mv));
  if (result == WAVEFORM_RESULT_SPI_ERROR)
  {
    UART_Printf("ERR: fast SPI timeout; waveform stopped.\r\n");
    return;
  }
  if (result != WAVEFORM_RESULT_OK)
  {
    UART_Printf("ERR: sine start failed (%u).\r\n", (unsigned int)result);
    return;
  }

  g_sine_frequency_hz = frequency_hz;
  UART_Printf("OK: sine started, %u Hz, %u..%u mV, %lu S/s.\r\n",
              (unsigned int)frequency_hz,
              (unsigned int)g_wave_low_mv,
              (unsigned int)g_wave_high_mv,
              (unsigned long)Waveform_GetSampleRateHz());
}

/* 检查方波边沿/周期参数并启动自动插值的梯形方波。 */
static void Waveform_StartSquareCommand(uint16_t frequency_hz)
{
  Waveform_ResultTypeDef result;

  if (!g_enld_enabled)
  {
    UART_Printf("ERR: ENLD is OFF; send ENLD1 first.\r\n");
    return;
  }

  result = Waveform_StartSquare(frequency_hz,
                               VoltageMillivoltsToCode(g_wave_low_mv),
                               VoltageMillivoltsToCode(g_wave_high_mv),
                               g_square_rise_time_us,
                               g_square_fall_time_us);
  if (result == WAVEFORM_RESULT_EDGE_TOO_SHORT)
  {
    UART_Printf("ERR: nonzero edge must be at least %lu us.\r\n",
                (unsigned long)Waveform_GetTimeResolutionUs());
    return;
  }
  if (result == WAVEFORM_RESULT_PERIOD_TOO_SHORT)
  {
    UART_Printf("ERR: rise+fall is too long for this square frequency.\r\n");
    return;
  }
  if (result == WAVEFORM_RESULT_SPI_ERROR)
  {
    UART_Printf("ERR: fast SPI timeout; waveform stopped.\r\n");
    return;
  }
  if (result != WAVEFORM_RESULT_OK)
  {
    UART_Printf("ERR: square start failed (%u).\r\n", (unsigned int)result);
    return;
  }

  g_square_frequency_hz = frequency_hz;
  UART_Printf("OK: trapezoidal square started, %u Hz, rise=%u us, fall=%u us.\r\n",
              (unsigned int)frequency_hz,
              (unsigned int)g_square_rise_time_us,
              (unsigned int)g_square_fall_time_us);
}

/* 把 PAM4 电平、保持时间和用户图样转换为通用多电平序列。 */
static void Waveform_StartPam4Command(void)
{
  Waveform_SequenceConfigTypeDef config;
  Waveform_ResultTypeDef result;
  uint8_t index;

  if (!g_enld_enabled)
  {
    UART_Printf("ERR: ENLD is OFF; send ENLD1 first.\r\n");
    return;
  }

  config.mode = WAVEFORM_MODE_PAM4;
  config.level_count = 4U;
  config.rise_time_us = g_pam4_rise_time_us;
  config.fall_time_us = g_pam4_fall_time_us;
  config.pattern_length = g_pam4_pattern_length;
  for (index = 0U; index < 4U; ++index)
  {
    config.level_code[index] = VoltageMillivoltsToCode(g_pam4_level_mv[index]);
    config.hold_time_us[index] = g_pam4_hold_time_us[index];
  }
  for (index = 0U; index < g_pam4_pattern_length; ++index)
  {
    config.pattern[index] = (uint8_t)(g_pam4_pattern[index] - '0');
  }

  result = Waveform_StartSequence(&config);
  if (result != WAVEFORM_RESULT_OK)
  {
    UART_Printf("ERR: PAM4 start failed (%u).\r\n", (unsigned int)result);
    return;
  }
  UART_Printf("OK: PAM4 started, PAT=%s, rise=%u us, fall=%u us.\r\n",
              g_pam4_pattern,
              (unsigned int)g_pam4_rise_time_us,
              (unsigned int)g_pam4_fall_time_us);
}

/*
 * 双二进制编码规则：当前输出等级等于“当前位 + 前一位”。
 * 因此 00、01/10、11 分别映射到等级 0、1、2；首位以前一周期末位为前一位。
 */
static void Waveform_StartDbCommand(void)
{
  Waveform_SequenceConfigTypeDef config;
  Waveform_ResultTypeDef result;
  uint8_t index;
  uint8_t previous_bit;
  uint8_t current_bit;

  if (!g_enld_enabled)
  {
    UART_Printf("ERR: ENLD is OFF; send ENLD1 first.\r\n");
    return;
  }

  config.mode = WAVEFORM_MODE_DUOBINARY;
  config.level_count = 3U;
  config.rise_time_us = g_db_rise_time_us;
  config.fall_time_us = g_db_fall_time_us;
  config.pattern_length = g_db_bits_length;
  for (index = 0U; index < 3U; ++index)
  {
    config.level_code[index] = VoltageMillivoltsToCode(g_db_level_mv[index]);
    config.hold_time_us[index] = g_db_hold_time_us[index];
  }

  previous_bit = (uint8_t)(g_db_bits[g_db_bits_length - 1U] - '0');
  for (index = 0U; index < g_db_bits_length; ++index)
  {
    current_bit = (uint8_t)(g_db_bits[index] - '0');
    config.pattern[index] = (uint8_t)(current_bit + previous_bit);
    previous_bit = current_bit;
  }

  result = Waveform_StartSequence(&config);
  if (result != WAVEFORM_RESULT_OK)
  {
    UART_Printf("ERR: DB start failed (%u).\r\n", (unsigned int)result);
    return;
  }
  UART_Printf("OK: duobinary started, source BITS=%s, rise=%u us, fall=%u us.\r\n",
              g_db_bits,
              (unsigned int)g_db_rise_time_us,
              (unsigned int)g_db_fall_time_us);
}

/* 校验并保存 PAM4 图样或 DB 二进制序列。 */
static bool Waveform_SetPattern(const char *text,
                                char *storage,
                                uint8_t *length,
                                char maximum_digit)
{
  uint8_t count = 0U;

  if ((text == NULL) || (storage == NULL) || (length == NULL))
  {
    return false;
  }
  while (text[count] != '\0')
  {
    if ((count >= WAVEFORM_MAX_PATTERN_LENGTH) ||
        (text[count] < '0') ||
        (text[count] > maximum_digit))
    {
      return false;
    }
    ++count;
  }
  if (count == 0U)
  {
    return false;
  }

  for (*length = 0U; *length < count; ++(*length))
  {
    storage[*length] = text[*length];
  }
  storage[count] = '\0';
  *length = count;
  return true;
}

/* 只有电平在 0..2500 mV 内严格递增时才写入新值。 */
static bool Waveform_SetLevel(uint16_t *levels,
                              uint8_t level_count,
                              uint8_t index,
                              uint16_t value)
{
  if ((levels == NULL) || (index >= level_count) ||
      (value > DAC8551_REFERENCE_MV))
  {
    return false;
  }
  if ((index > 0U) && (value <= levels[index - 1U]))
  {
    return false;
  }
  if (((index + 1U) < level_count) && (value >= levels[index + 1U]))
  {
    return false;
  }
  levels[index] = value;
  return true;
}

/* 保持时间至少为一个采样周期；边沿允许为零，表示立即跳变。 */
static bool Waveform_IsValidTime(uint16_t value, bool allow_zero)
{
  if (value > WAVEFORM_MAX_EDGE_US)
  {
    return false;
  }
  if (value == 0U)
  {
    return allow_zero;
  }
  return value >= Waveform_GetTimeResolutionUs();
}

/* 跳过命令名与参数之间允许出现的空格、等号和冒号。 */
static const char *SkipCommandSeparators(const char *text)
{
  while ((*text == ' ') || (*text == '=') || (*text == ':'))
  {
    ++text;
  }
  return text;
}

/* 不区分大小写判断字符串是否以指定命令前缀开头。 */
static bool TextStartsWithIgnoreCase(const char *text, const char *prefix)
{
  char text_character;
  char prefix_character;

  while (*prefix != '\0')
  {
    text_character = *text;
    prefix_character = *prefix;
    if ((text_character >= 'a') && (text_character <= 'z'))
    {
      text_character = (char)(text_character - ('a' - 'A'));
    }
    if ((prefix_character >= 'a') && (prefix_character <= 'z'))
    {
      prefix_character = (char)(prefix_character - ('a' - 'A'));
    }
    if ((text_character == '\0') || (text_character != prefix_character))
    {
      return false;
    }
    ++text;
    ++prefix;
  }
  return true;
}

/*
 * 从STM32F4支持的二分频到二百五十六分频中选择最快的安全档位。
 * 因此无论PCLK2怎样修改，SPI1实际时钟都不会超过20 MHz。
 */
static uint32_t SPI_SelectSafePrescaler(uint32_t peripheral_clock_hz)
{
  if ((peripheral_clock_hz / 2U) <= DAC8551_MAX_SPI_CLOCK_HZ)
  {
    return SPI_BAUDRATEPRESCALER_2;
  }
  if ((peripheral_clock_hz / 4U) <= DAC8551_MAX_SPI_CLOCK_HZ)
  {
    return SPI_BAUDRATEPRESCALER_4;
  }
  if ((peripheral_clock_hz / 8U) <= DAC8551_MAX_SPI_CLOCK_HZ)
  {
    return SPI_BAUDRATEPRESCALER_8;
  }
  if ((peripheral_clock_hz / 16U) <= DAC8551_MAX_SPI_CLOCK_HZ)
  {
    return SPI_BAUDRATEPRESCALER_16;
  }
  if ((peripheral_clock_hz / 32U) <= DAC8551_MAX_SPI_CLOCK_HZ)
  {
    return SPI_BAUDRATEPRESCALER_32;
  }
  if ((peripheral_clock_hz / 64U) <= DAC8551_MAX_SPI_CLOCK_HZ)
  {
    return SPI_BAUDRATEPRESCALER_64;
  }
  if ((peripheral_clock_hz / 128U) <= DAC8551_MAX_SPI_CLOCK_HZ)
  {
    return SPI_BAUDRATEPRESCALER_128;
  }
  return SPI_BAUDRATEPRESCALER_256;
}

/* 把HAL的SPI分频枚举转换为状态显示使用的实际整数分频值。 */
static uint32_t SPI_GetPrescalerDivider(uint32_t prescaler)
{
  if (prescaler == SPI_BAUDRATEPRESCALER_2)
  {
    return 2U;
  }
  if (prescaler == SPI_BAUDRATEPRESCALER_4)
  {
    return 4U;
  }
  if (prescaler == SPI_BAUDRATEPRESCALER_8)
  {
    return 8U;
  }
  if (prescaler == SPI_BAUDRATEPRESCALER_16)
  {
    return 16U;
  }
  if (prescaler == SPI_BAUDRATEPRESCALER_32)
  {
    return 32U;
  }
  if (prescaler == SPI_BAUDRATEPRESCALER_64)
  {
    return 64U;
  }
  if (prescaler == SPI_BAUDRATEPRESCALER_128)
  {
    return 128U;
  }
  return 256U;
}

/*
 * 处理 ENLD1、ENLD0 和 ENLD?：
 * 开启时等待电源与参考源稳定后写入 DC 目标；关闭时先停止波形。
 */
static bool ProcessEnldCommand(const char *line)
{
  const char *argument;
  char operation;
  DAC8551_StatusTypeDef status;

  if ((line == NULL) ||
      !((line[0] == 'E') || (line[0] == 'e')) ||
      !((line[1] == 'N') || (line[1] == 'n')))
  {
    return false;
  }

  argument = line + 2;
  if (((argument[0] == 'L') || (argument[0] == 'l')) &&
      ((argument[1] == 'D') || (argument[1] == 'd')))
  {
    argument += 2;
  }

  while ((*argument == ' ') || (*argument == '=') || (*argument == ':'))
  {
    ++argument;
  }

  operation = *argument;
  if (operation != '\0')
  {
    ++argument;
  }

  while (*argument == ' ')
  {
    ++argument;
  }

  if (*argument != '\0')
  {
    UART_Printf("ERR: use ENLD1, ENLD0, or ENLD?.\r\n");
    return true;
  }

  if (operation == '?')
  {
    UART_PrintStatus();
    return true;
  }

  if (operation == '0')
  {
    status = Board_ShutdownEnld();
    if (status == DAC8551_STATUS_OK)
    {
      UART_Printf("OK: DAC output set to zero, then ENLD turned OFF.\r\n");
    }
    else
    {
      UART_Printf("ERR: zero-code write failed (%u); ENLD was still turned OFF.\r\n",
                  (unsigned int)status);
    }
    UART_PrintStatus();
    return true;
  }

  if (operation == '1')
  {
    Waveform_Stop();
    if (!g_enld_enabled)
    {
      Board_SetEnld(true);
      UART_Printf("ENLD ON; waiting %u ms for LDO and REF5025.\r\n",
                  (unsigned int)ENLD_STARTUP_DELAY_MS);
      HAL_Delay(ENLD_STARTUP_DELAY_MS);
    }

    status = DAC8551_WriteCode(&g_dac8551, g_target_dac_code);
    if (status != DAC8551_STATUS_OK)
    {
      Board_SetEnld(false);
      UART_Printf("ERR: DAC startup write failed (%u); ENLD turned OFF.\r\n",
                  (unsigned int)status);
      return true;
    }

    UART_Printf("OK: ENLD ON and target applied.\r\n");
    UART_PrintStatus();
    return true;
  }

  UART_Printf("ERR: use ENLD1, ENLD0, or ENLD?.\r\n");
  return true;
}

/* 直接控制 PA3/ENLD，并使 SYNC 在板卡断电期间保持低电平。 */
static void Board_SetEnld(bool enabled)
{
  if (enabled)
  {
    /* 必须先退出片选状态，再开启板卡电源。 */
    HAL_GPIO_WritePin(DAC_SYNC_GPIO_Port, DAC_SYNC_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(ENLD_GPIO_Port, ENLD_Pin, GPIO_PIN_SET);
    g_enld_enabled = true;
  }
  else
  {
    Waveform_Stop();
    HAL_GPIO_WritePin(ENLD_GPIO_Port, ENLD_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(DAC_SYNC_GPIO_Port, DAC_SYNC_Pin, GPIO_PIN_RESET);
    g_enld_enabled = false;
  }
}

/*
 * 正常关断板卡时，先在供电和参考电压仍稳定的条件下写入零码，
 * 等待模拟输出完成建立后再关闭 ENLD。DC 目标值保持不变，下一次
 * ENLD1 会重新写入原目标值。
 */
static DAC8551_StatusTypeDef Board_ShutdownEnld(void)
{
  DAC8551_StatusTypeDef status = DAC8551_STATUS_OK;

  Waveform_Stop();
  if (g_enld_enabled)
  {
    status = DAC8551_WriteCode(&g_dac8551, 0U);
    if (status == DAC8551_STATUS_OK)
    {
      HAL_Delay(ENLD_ZERO_SETTLE_DELAY_MS);
    }
  }

  HAL_GPIO_WritePin(ENLD_GPIO_Port, ENLD_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(DAC_SYNC_GPIO_Port, DAC_SYNC_Pin, GPIO_PIN_RESET);
  g_enld_enabled = false;
  return status;
}
/* USER CODE END 4 */

void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  (void)file;
  (void)line;
}
#endif /* 完整断言功能 */
