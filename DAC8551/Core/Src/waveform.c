#include "waveform.h"

/*
 * 波形发生器模块总体流程：
 *
 * TIM2 按实际时钟产生可配置的DAC更新中断
 *                    │
 *                    ├─ 正弦：DDS 相位累加 → 四分之一正弦表 → DAC 码
 *                    │
 *                    └─ 序列：当前电平 → 自动线性过渡 → 目标电平保持
 *
 * 梯形方波、PAM4 和 DB 共用序列引擎。过渡点数量由实际采样率和
 * 过渡时间自动计算；默认100 kS/s时，1 ms为100点，500 μs为50点。
 */
#define WAVEFORM_PHASE_SCALE              4294967296ULL
#define WAVEFORM_TIMER_IRQ_PRIORITY                 1U
#define WAVEFORM_MAX_HOLD_TIME_US             1000000U

typedef enum
{
  WAVEFORM_SEQUENCE_TRANSITION = 0,
  WAVEFORM_SEQUENCE_HOLD
} Waveform_SequenceStateTypeDef;

/* 0～90°四分之一正弦表，利用象限对称关系还原完整正弦周期。 */
static const uint16_t g_quarter_sine_table[65] =
{
      0U,   804U,  1608U,  2410U,  3212U,  4011U,  4808U,  5602U,
   6393U,  7179U,  7962U,  8739U,  9512U, 10278U, 11039U, 11793U,
  12539U, 13279U, 14010U, 14732U, 15446U, 16151U, 16846U, 17530U,
  18204U, 18868U, 19519U, 20159U, 20787U, 21403U, 22005U, 22594U,
  23170U, 23731U, 24279U, 24811U, 25329U, 25832U, 26319U, 26790U,
  27245U, 27683U, 28105U, 28510U, 28898U, 29268U, 29621U, 29956U,
  30273U, 30571U, 30852U, 31113U, 31356U, 31580U, 31785U, 31971U,
  32137U, 32285U, 32412U, 32521U, 32609U, 32678U, 32728U, 32757U,
  32767U
};

/* 主循环和 TIM2 中断共同访问的波形状态。 */
static DAC8551_HandleTypeDef *g_device;
static volatile Waveform_ModeTypeDef g_mode = WAVEFORM_MODE_DC;
static volatile uint16_t g_frequency_hz;
static volatile uint16_t g_low_code;
static volatile uint16_t g_high_code;
static volatile uint32_t g_rise_time_us;
static volatile uint32_t g_fall_time_us;
static volatile uint8_t g_level_count;
static volatile uint8_t g_pattern_length;
static volatile bool g_spi_fault;
static uint32_t g_sample_rate_hz = WAVEFORM_TARGET_SAMPLE_RATE_HZ;
static uint32_t g_time_resolution_us = 10U;

/* DDS 正弦波的 32 位相位累加器。 */
static uint32_t g_sine_phase;
static uint32_t g_sine_phase_increment;

/* 梯形方波、PAM4 和 DB 共用的多电平序列参数。 */
static uint16_t g_sequence_level_code[WAVEFORM_MAX_LEVELS];
static uint32_t g_sequence_hold_ticks[WAVEFORM_MAX_LEVELS];
static uint8_t g_sequence_pattern[WAVEFORM_MAX_PATTERN_LENGTH];
static uint8_t g_sequence_pattern_index;
static uint8_t g_sequence_target_level;
static uint32_t g_sequence_rise_ticks;
static uint32_t g_sequence_fall_ticks;
static uint32_t g_sequence_hold_remaining;
static uint32_t g_sequence_transition_ticks;
static uint32_t g_sequence_transition_position;
static uint16_t g_sequence_current_code;
static uint16_t g_sequence_start_code;
static uint16_t g_sequence_target_code;
static Waveform_SequenceStateTypeDef g_sequence_state;

static void Waveform_TimerConfigure(void);
static void Waveform_TimerStart(void);
static int32_t Waveform_GetSineValue(uint8_t phase_index);
static uint16_t Waveform_GetNextSineCode(void);
static uint16_t Waveform_GetNextSequenceCode(void);
static void Waveform_SequencePrepareTarget(uint8_t level_index);
static void Waveform_SequenceAdvancePattern(void);
static Waveform_ResultTypeDef Waveform_StartSequenceInternal(
    const Waveform_SequenceConfigTypeDef *config);
static bool Waveform_ValidateSequence(
    const Waveform_SequenceConfigTypeDef *config);
static DAC8551_StatusTypeDef Waveform_WriteNextCode(void);
static uint32_t Waveform_MicrosecondsToTicks(uint32_t microseconds);
static uint32_t Waveform_TicksToMicroseconds(uint32_t ticks);
static uint32_t Waveform_GetSpiPrescalerDivider(uint32_t prescaler);

/* 绑定 DAC8551，并根据实际TIM2和SPI时钟配置更新定时器。 */
void Waveform_Init(DAC8551_HandleTypeDef *device)
{
  g_device = device;
  Waveform_TimerConfigure();
}

/* 原子地停止 TIM2；DAC 保持停止前的最后一个输出值。 */
void Waveform_Stop(void)
{
  uint32_t interrupt_state = __get_PRIMASK();

  __disable_irq();
  TIM2->CR1 &= ~TIM_CR1_CEN;
  TIM2->DIER &= ~TIM_DIER_UIE;
  TIM2->SR &= ~TIM_SR_UIF;
  HAL_NVIC_ClearPendingIRQ(TIM2_IRQn);
  g_mode = WAVEFORM_MODE_DC;

  if (interrupt_state == 0U)
  {
    __enable_irq();
  }
}

bool Waveform_IsActive(void)
{
  return g_mode != WAVEFORM_MODE_DC;
}

Waveform_ModeTypeDef Waveform_GetMode(void)
{
  return g_mode;
}

uint32_t Waveform_GetSampleRateHz(void)
{
  return g_sample_rate_hz;
}

uint32_t Waveform_GetTimeResolutionUs(void)
{
  return g_time_resolution_us;
}

uint16_t Waveform_GetMaxSineFrequencyHz(void)
{
  uint32_t maximum_frequency =
      g_sample_rate_hz / WAVEFORM_SINE_MIN_POINTS_PER_PERIOD;

  if (maximum_frequency > WAVEFORM_MAX_FREQUENCY_HZ)
  {
    maximum_frequency = WAVEFORM_MAX_FREQUENCY_HZ;
  }
  return (uint16_t)maximum_frequency;
}

/* 复制当前运行参数，供 WAVE? 和 R 命令显示。 */
void Waveform_GetInfo(Waveform_InfoTypeDef *info)
{
  if (info == NULL)
  {
    return;
  }

  info->mode = g_mode;
  info->frequency_hz = g_frequency_hz;
  info->low_code = g_low_code;
  info->high_code = g_high_code;
  info->rise_time_us = g_rise_time_us;
  info->fall_time_us = g_fall_time_us;
  info->level_count = g_level_count;
  info->pattern_length = g_pattern_length;
  info->spi_fault = g_spi_fault;
}

/* 使用 DDS 相位累加方式启动正弦波。 */
Waveform_ResultTypeDef Waveform_StartSine(uint16_t frequency_hz,
                                         uint16_t low_code,
                                         uint16_t high_code)
{
  if (g_device == NULL)
  {
    return WAVEFORM_RESULT_NOT_INITIALIZED;
  }

  if ((frequency_hz == 0U) ||
      (frequency_hz > WAVEFORM_MAX_FREQUENCY_HZ) ||
      (frequency_hz > Waveform_GetMaxSineFrequencyHz()) ||
      (low_code >= high_code))
  {
    return WAVEFORM_RESULT_BAD_ARGUMENT;
  }

  Waveform_Stop();
  g_frequency_hz = frequency_hz;
  g_low_code = low_code;
  g_high_code = high_code;
  g_rise_time_us = 0U;
  g_fall_time_us = 0U;
  g_level_count = 0U;
  g_pattern_length = 0U;
  g_sine_phase = 0U;
  g_sine_phase_increment =
      (uint32_t)(((uint64_t)frequency_hz * WAVEFORM_PHASE_SCALE) /
                 g_sample_rate_hz);
  g_spi_fault = false;
  g_mode = WAVEFORM_MODE_SINE;

  if (Waveform_WriteNextCode() != DAC8551_STATUS_OK)
  {
    g_spi_fault = true;
    g_mode = WAVEFORM_MODE_DC;
    return WAVEFORM_RESULT_SPI_ERROR;
  }

  Waveform_TimerStart();
  return WAVEFORM_RESULT_OK;
}

/*
 * 启动梯形方波。频率决定完整周期，rise/fall 是线性过渡总时间，
 * 剩余时间平均分配给低电平和高电平平台。
 */
Waveform_ResultTypeDef Waveform_StartSquare(uint16_t frequency_hz,
                                           uint16_t low_code,
                                           uint16_t high_code,
                                           uint32_t rise_time_us,
                                           uint32_t fall_time_us)
{
  Waveform_SequenceConfigTypeDef config;
  uint32_t period_ticks;
  uint32_t rise_ticks;
  uint32_t fall_ticks;
  uint32_t plateau_ticks;
  Waveform_ResultTypeDef result;

  if ((frequency_hz == 0U) ||
      (frequency_hz > WAVEFORM_MAX_FREQUENCY_HZ) ||
      (low_code >= high_code) ||
      (rise_time_us > WAVEFORM_MAX_EDGE_US) ||
      (fall_time_us > WAVEFORM_MAX_EDGE_US))
  {
    return WAVEFORM_RESULT_BAD_ARGUMENT;
  }

  if (((rise_time_us != 0U) &&
       (rise_time_us < g_time_resolution_us)) ||
      ((fall_time_us != 0U) &&
       (fall_time_us < g_time_resolution_us)))
  {
    return WAVEFORM_RESULT_EDGE_TOO_SHORT;
  }

  rise_ticks = Waveform_MicrosecondsToTicks(rise_time_us);
  fall_ticks = Waveform_MicrosecondsToTicks(fall_time_us);
  period_ticks = (g_sample_rate_hz + (frequency_hz / 2U)) /
                 frequency_hz;
  if ((rise_ticks + fall_ticks + 2U) > period_ticks)
  {
    return WAVEFORM_RESULT_PERIOD_TOO_SHORT;
  }

  plateau_ticks = period_ticks - rise_ticks - fall_ticks;
  config.mode = WAVEFORM_MODE_SQUARE;
  config.level_count = 2U;
  config.level_code[0] = low_code;
  config.level_code[1] = high_code;
  config.hold_time_us[0] =
      Waveform_TicksToMicroseconds(plateau_ticks / 2U);
  config.hold_time_us[1] =
      Waveform_TicksToMicroseconds(
          plateau_ticks - (plateau_ticks / 2U));
  config.rise_time_us = rise_time_us;
  config.fall_time_us = fall_time_us;
  config.pattern[0] = 0U;
  config.pattern[1] = 1U;
  config.pattern_length = 2U;

  result = Waveform_StartSequenceInternal(&config);
  if (result == WAVEFORM_RESULT_OK)
  {
    g_frequency_hz = frequency_hz;
  }
  return result;
}

/* 启动经过完整参数检查的 PAM4 或 DB 多电平序列。 */
Waveform_ResultTypeDef Waveform_StartSequence(
    const Waveform_SequenceConfigTypeDef *config)
{
  if ((config == NULL) ||
      ((config->mode != WAVEFORM_MODE_PAM4) &&
       (config->mode != WAVEFORM_MODE_DUOBINARY)))
  {
    return WAVEFORM_RESULT_BAD_ARGUMENT;
  }

  return Waveform_StartSequenceInternal(config);
}

/* TIM2 每次更新一个采样点；SPI 异常时自动停表，避免阻塞串口。 */
void Waveform_TIM2_IRQHandler(void)
{
  if ((TIM2->SR & TIM_SR_UIF) == 0U)
  {
    return;
  }

  TIM2->SR &= ~TIM_SR_UIF;
  if (g_mode != WAVEFORM_MODE_DC)
  {
    if (Waveform_WriteNextCode() != DAC8551_STATUS_OK)
    {
      TIM2->CR1 &= ~TIM_CR1_CEN;
      TIM2->DIER &= ~TIM_DIER_UIE;
      g_spi_fault = true;
      g_mode = WAVEFORM_MODE_DC;
    }
  }
}

/*
 * 根据实际TIM2和SPI时钟选择安全采样率。每次更新必须容纳24位传输、
 * 软件开销预算以及DAC的10 μs建立时间，再由TIM2整数周期向下取整。
 */
static void Waveform_TimerConfigure(void)
{
  uint32_t timer_clock_hz;
  uint32_t timer_period;
  uint32_t spi_clock_hz;
  uint32_t spi_divider;
  uint32_t spi_limited_sample_rate;
  uint32_t settling_limited_sample_rate;
  uint32_t requested_sample_rate;
  uint64_t serial_time_ns;
  uint64_t complete_update_time_ns;

  __HAL_RCC_TIM2_CLK_ENABLE();
  timer_clock_hz = HAL_RCC_GetPCLK1Freq();
  if ((RCC->CFGR & RCC_CFGR_PPRE1) != RCC_CFGR_PPRE1_DIV1)
  {
    timer_clock_hz *= 2U;
  }

  spi_divider = Waveform_GetSpiPrescalerDivider(
      g_device->hspi->Init.BaudRatePrescaler);
  spi_clock_hz = HAL_RCC_GetPCLK2Freq() / spi_divider;
  spi_limited_sample_rate =
      spi_clock_hz / WAVEFORM_SPI_CLOCKS_PER_UPDATE;
  serial_time_ns =
      (((uint64_t)DAC8551_FRAME_CLOCK_COUNT * 1000000000ULL) +
       spi_clock_hz - 1U) /
      spi_clock_hz;
  complete_update_time_ns = serial_time_ns +
      ((uint64_t)DAC8551_SETTLING_TIME_US * 1000ULL);
  settling_limited_sample_rate =
      (uint32_t)(1000000000ULL / complete_update_time_ns);
  requested_sample_rate = WAVEFORM_TARGET_SAMPLE_RATE_HZ;
  if (requested_sample_rate > spi_limited_sample_rate)
  {
    requested_sample_rate = spi_limited_sample_rate;
  }
  if (requested_sample_rate > settling_limited_sample_rate)
  {
    requested_sample_rate = settling_limited_sample_rate;
  }
  if (requested_sample_rate == 0U)
  {
    requested_sample_rate = 1U;
  }

  /* 向上计算定时器周期，保证实际更新率不会超过安全目标。 */
  timer_period =
      (timer_clock_hz + requested_sample_rate - 1U) /
      requested_sample_rate;
  if (timer_period == 0U)
  {
    timer_period = 1U;
  }

  TIM2->CR1 = 0U;
  TIM2->PSC = 0U;
  TIM2->ARR = timer_period - 1U;
  TIM2->CNT = 0U;
  TIM2->EGR = TIM_EGR_UG;
  TIM2->SR = 0U;
  TIM2->DIER = 0U;

  g_sample_rate_hz = timer_clock_hz / timer_period;
  g_time_resolution_us =
      (1000000U + g_sample_rate_hz - 1U) / g_sample_rate_hz;

  HAL_NVIC_SetPriority(TIM2_IRQn, WAVEFORM_TIMER_IRQ_PRIORITY, 0U);
  HAL_NVIC_ClearPendingIRQ(TIM2_IRQn);
  HAL_NVIC_EnableIRQ(TIM2_IRQn);
}

static void Waveform_TimerStart(void)
{
  TIM2->CNT = 0U;
  TIM2->SR = 0U;
  HAL_NVIC_ClearPendingIRQ(TIM2_IRQn);
  TIM2->DIER |= TIM_DIER_UIE;
  TIM2->CR1 |= TIM_CR1_CEN;
}

/* 根据 8 位相位索引和象限对称关系取得有符号正弦值。 */
static int32_t Waveform_GetSineValue(uint8_t phase_index)
{
  uint8_t quadrant = phase_index >> 6U;
  uint8_t offset = phase_index & 0x3FU;

  if (quadrant == 0U)
  {
    return (int32_t)g_quarter_sine_table[offset];
  }
  if (quadrant == 1U)
  {
    return (int32_t)g_quarter_sine_table[64U - offset];
  }
  if (quadrant == 2U)
  {
    return -(int32_t)g_quarter_sine_table[offset];
  }
  return -(int32_t)g_quarter_sine_table[64U - offset];
}

static uint16_t Waveform_GetNextSineCode(void)
{
  uint32_t normalized_value;
  uint32_t span = (uint32_t)g_high_code - g_low_code;
  int32_t sine_value =
      Waveform_GetSineValue((uint8_t)(g_sine_phase >> 24U));
  uint16_t code;

  normalized_value = (uint32_t)(sine_value + 32767);
  code = (uint16_t)(g_low_code +
                    ((normalized_value * span) / 65534U));
  g_sine_phase += g_sine_phase_increment;
  return code;
}

/*
 * 生成序列引擎的下一个采样点。
 * 过渡阶段按 elapsed/total 线性插值；到达目标后按该电平的独立时间保持。
 */
static uint16_t Waveform_GetNextSequenceCode(void)
{
  uint32_t difference;
  uint32_t scaled_difference;
  uint16_t code;

  if (g_sequence_state == WAVEFORM_SEQUENCE_TRANSITION)
  {
    ++g_sequence_transition_position;
    /* 分方向使用无符号插值，可避免高采样率中断内执行64位除法。 */
    if (g_sequence_target_code >= g_sequence_start_code)
    {
      difference = (uint32_t)g_sequence_target_code -
                   g_sequence_start_code;
      scaled_difference = difference * g_sequence_transition_position;
      code = (uint16_t)(g_sequence_start_code +
          (scaled_difference / g_sequence_transition_ticks));
    }
    else
    {
      difference = (uint32_t)g_sequence_start_code -
                   g_sequence_target_code;
      scaled_difference = difference * g_sequence_transition_position;
      code = (uint16_t)(g_sequence_start_code -
          (scaled_difference / g_sequence_transition_ticks));
    }
    g_sequence_current_code = code;

    if (g_sequence_transition_position >= g_sequence_transition_ticks)
    {
      code = g_sequence_target_code;
      g_sequence_current_code = code;
      g_sequence_state = WAVEFORM_SEQUENCE_HOLD;
      g_sequence_hold_remaining =
          g_sequence_hold_ticks[g_sequence_target_level];

      /* 当前采样点已经到达目标，计入目标电平的第一个保持点。 */
      if (g_sequence_hold_remaining != 0U)
      {
        --g_sequence_hold_remaining;
      }
      if (g_sequence_hold_remaining == 0U)
      {
        Waveform_SequenceAdvancePattern();
      }
    }
    return code;
  }

  code = g_sequence_current_code;
  if (g_sequence_hold_remaining != 0U)
  {
    --g_sequence_hold_remaining;
  }
  if (g_sequence_hold_remaining == 0U)
  {
    Waveform_SequenceAdvancePattern();
  }
  return code;
}

/* 根据当前值和目标值方向，选择上升时间或下降时间并准备下一段。 */
static void Waveform_SequencePrepareTarget(uint8_t level_index)
{
  g_sequence_target_level = level_index;
  g_sequence_start_code = g_sequence_current_code;
  g_sequence_target_code = g_sequence_level_code[level_index];
  g_sequence_transition_position = 0U;

  if (g_sequence_target_code > g_sequence_start_code)
  {
    g_sequence_transition_ticks = g_sequence_rise_ticks;
  }
  else if (g_sequence_target_code < g_sequence_start_code)
  {
    g_sequence_transition_ticks = g_sequence_fall_ticks;
  }
  else
  {
    g_sequence_transition_ticks = 0U;
  }

  if (g_sequence_transition_ticks == 0U)
  {
    g_sequence_current_code = g_sequence_target_code;
    g_sequence_state = WAVEFORM_SEQUENCE_HOLD;
    g_sequence_hold_remaining = g_sequence_hold_ticks[level_index];
  }
  else
  {
    g_sequence_state = WAVEFORM_SEQUENCE_TRANSITION;
    g_sequence_hold_remaining = 0U;
  }
}

/* 移动到循环周期中的下一个符号，并准备相应的目标电平。 */
static void Waveform_SequenceAdvancePattern(void)
{
  ++g_sequence_pattern_index;
  if (g_sequence_pattern_index >= g_pattern_length)
  {
    g_sequence_pattern_index = 0U;
  }

  Waveform_SequencePrepareTarget(
      g_sequence_pattern[g_sequence_pattern_index]);
}

/* 复制序列配置、从当前 DAC 电平开始首段过渡，并启动 TIM2。 */
static Waveform_ResultTypeDef Waveform_StartSequenceInternal(
    const Waveform_SequenceConfigTypeDef *config)
{
  uint32_t index;

  if (g_device == NULL)
  {
    return WAVEFORM_RESULT_NOT_INITIALIZED;
  }
  if (!Waveform_ValidateSequence(config))
  {
    return WAVEFORM_RESULT_BAD_ARGUMENT;
  }

  Waveform_Stop();
  g_frequency_hz = 0U;
  g_low_code = config->level_code[0];
  g_high_code = config->level_code[config->level_count - 1U];
  g_rise_time_us = config->rise_time_us;
  g_fall_time_us = config->fall_time_us;
  g_level_count = config->level_count;
  g_pattern_length = config->pattern_length;
  g_sequence_rise_ticks =
      Waveform_MicrosecondsToTicks(config->rise_time_us);
  g_sequence_fall_ticks =
      Waveform_MicrosecondsToTicks(config->fall_time_us);

  for (index = 0U; index < config->level_count; ++index)
  {
    g_sequence_level_code[index] = config->level_code[index];
    g_sequence_hold_ticks[index] =
        Waveform_MicrosecondsToTicks(config->hold_time_us[index]);
  }
  for (index = 0U; index < config->pattern_length; ++index)
  {
    g_sequence_pattern[index] = config->pattern[index];
  }

  g_sequence_pattern_index = 0U;
  g_sequence_current_code = DAC8551_GetCode(g_device);
  Waveform_SequencePrepareTarget(g_sequence_pattern[0]);
  g_spi_fault = false;
  g_mode = config->mode;

  if (Waveform_WriteNextCode() != DAC8551_STATUS_OK)
  {
    g_spi_fault = true;
    g_mode = WAVEFORM_MODE_DC;
    return WAVEFORM_RESULT_SPI_ERROR;
  }

  Waveform_TimerStart();
  return WAVEFORM_RESULT_OK;
}

/* 检查电平单调性、保持时间、边沿时间以及周期符号索引。 */
static bool Waveform_ValidateSequence(
    const Waveform_SequenceConfigTypeDef *config)
{
  uint32_t index;

  if ((config == NULL) ||
      (config->level_count < 2U) ||
      (config->level_count > WAVEFORM_MAX_LEVELS) ||
      (config->pattern_length == 0U) ||
      (config->pattern_length > WAVEFORM_MAX_PATTERN_LENGTH) ||
      (config->rise_time_us > WAVEFORM_MAX_EDGE_US) ||
      (config->fall_time_us > WAVEFORM_MAX_EDGE_US))
  {
    return false;
  }

  if (((config->rise_time_us != 0U) &&
       (config->rise_time_us < g_time_resolution_us)) ||
      ((config->fall_time_us != 0U) &&
       (config->fall_time_us < g_time_resolution_us)))
  {
    return false;
  }

  for (index = 0U; index < config->level_count; ++index)
  {
    if ((config->hold_time_us[index] < g_time_resolution_us) ||
        (config->hold_time_us[index] > WAVEFORM_MAX_HOLD_TIME_US))
    {
      return false;
    }
    if ((index != 0U) &&
        (config->level_code[index] <= config->level_code[index - 1U]))
    {
      return false;
    }
  }

  for (index = 0U; index < config->pattern_length; ++index)
  {
    if (config->pattern[index] >= config->level_count)
    {
      return false;
    }
  }
  return true;
}

/* 按当前模式计算一个采样点，并通过快速 SPI 写入 DAC8551。 */
static DAC8551_StatusTypeDef Waveform_WriteNextCode(void)
{
  uint16_t code;

  if (g_mode == WAVEFORM_MODE_SINE)
  {
    code = Waveform_GetNextSineCode();
  }
  else if ((g_mode == WAVEFORM_MODE_SQUARE) ||
           (g_mode == WAVEFORM_MODE_PAM4) ||
           (g_mode == WAVEFORM_MODE_DUOBINARY))
  {
    code = Waveform_GetNextSequenceCode();
  }
  else
  {
    return DAC8551_STATUS_BAD_ARGUMENT;
  }

  return DAC8551_WriteCodeFast(g_device, code);
}

/* 微秒转换为实际采样率下的采样点数并向上取整。 */
static uint32_t Waveform_MicrosecondsToTicks(uint32_t microseconds)
{
  if (microseconds == 0U)
  {
    return 0U;
  }

  return (uint32_t)((((uint64_t)microseconds * g_sample_rate_hz) +
                     999999ULL) /
                    1000000ULL);
}

/* 采样点数转换为微秒，方波内部向下取整以保持点数不增加。 */
static uint32_t Waveform_TicksToMicroseconds(uint32_t ticks)
{
  return (uint32_t)(((uint64_t)ticks * 1000000ULL) /
                    g_sample_rate_hz);
}

/* 把HAL的SPI分频枚举转换为实际整数分频值。 */
static uint32_t Waveform_GetSpiPrescalerDivider(uint32_t prescaler)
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
