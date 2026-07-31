#ifndef WAVEFORM_H
#define WAVEFORM_H

#ifdef __cplusplus
extern "C" {
#endif

#include "dac8551.h"
#include <stdbool.h>
#include <stdint.h>

/*
 * 波形发生器的公共参数：
 * 1. 目标采样率为100 kS/s，实际值还受SPI帧时间和10 μs建立时间限制；
 * 2. 命令最高允许10 kHz，实际正弦上限保证每周期至少10个更新点；
 * 3. 线性过渡的实际时间分辨率等于一个DAC更新周期；
 * 4. 多电平序列最多包含 4 个电平和 32 个循环符号。
 *
 * 修改 AC 分辨率时主要调整下面两个宏：目标采样率决定实际点数，
 * 每周期最少点数决定允许的正弦最高频率。
 */
#define WAVEFORM_TARGET_SAMPLE_RATE_HZ            100000U
#define WAVEFORM_MAX_FREQUENCY_HZ                   10000U
#define WAVEFORM_SINE_MIN_POINTS_PER_PERIOD            10U
#define WAVEFORM_SPI_CLOCKS_PER_UPDATE                  32U
#define WAVEFORM_MAX_EDGE_US           60000U
#define WAVEFORM_MAX_LEVELS                4U
#define WAVEFORM_MAX_PATTERN_LENGTH       32U

typedef enum
{
  WAVEFORM_MODE_DC = 0,     /* 定时器停止，由普通命令保持直流输出 */
  WAVEFORM_MODE_SINE,       /* DDS 相位累加与正弦查表输出 */
  WAVEFORM_MODE_SQUARE,     /* 带线性上升沿和下降沿的梯形方波 */
  WAVEFORM_MODE_PAM4,       /* 按用户符号周期输出四电平 PAM4 */
  WAVEFORM_MODE_DUOBINARY   /* 由二进制数据编码得到的三电平 DB */
} Waveform_ModeTypeDef;

/* 波形启动函数的执行结果，用于向串口返回明确的失败原因。 */
typedef enum
{
  WAVEFORM_RESULT_OK = 0,            /* 波形启动成功 */
  WAVEFORM_RESULT_BAD_ARGUMENT,      /* 频率、电压、时间或序列参数超出范围 */
  WAVEFORM_RESULT_EDGE_TOO_SHORT,    /* 非零边沿时间低于一个采样周期 */
  WAVEFORM_RESULT_PERIOD_TOO_SHORT,  /* 一个周期无法容纳上升沿和下降沿 */
  WAVEFORM_RESULT_NOT_INITIALIZED,   /* 尚未绑定 DAC8551 设备 */
  WAVEFORM_RESULT_SPI_ERROR          /* 高速 SPI 写入超时 */
} Waveform_ResultTypeDef;

/* 当前波形运行信息，由 WAVE? 和 R 命令读取。 */
typedef struct
{
  Waveform_ModeTypeDef mode;  /* 当前输出模式 */
  uint16_t frequency_hz;      /* 当前波形频率，单位 Hz */
  uint16_t low_code;          /* 波形最低电压对应的 DAC 码 */
  uint16_t high_code;         /* 波形最高电压对应的 DAC 码 */
  uint32_t rise_time_us;      /* 方波上升时间，单位 μs */
  uint32_t fall_time_us;      /* 方波下降时间，单位 μs */
  uint8_t level_count;        /* 当前序列使用的电平数量 */
  uint8_t pattern_length;     /* 当前循环序列的符号数量 */
  bool spi_fault;             /* 波形运行期间是否发生过 SPI 超时 */
} Waveform_InfoTypeDef;

/*
 * PAM4/DB 共用的多电平序列配置。
 * pattern 中每个数字是 level_code[] 的索引，hold_time_us[] 按电平设置保持时间。
 */
typedef struct
{
  Waveform_ModeTypeDef mode;
  uint8_t level_count;
  uint16_t level_code[WAVEFORM_MAX_LEVELS];
  uint32_t hold_time_us[WAVEFORM_MAX_LEVELS];
  uint32_t rise_time_us;
  uint32_t fall_time_us;
  uint8_t pattern[WAVEFORM_MAX_PATTERN_LENGTH];
  uint8_t pattern_length;
} Waveform_SequenceConfigTypeDef;

/* 绑定 DAC8551 并配置 TIM2，但此时不启动波形。 */
void Waveform_Init(DAC8551_HandleTypeDef *device);

/* 停止 TIM2 更新，DAC 保持停止前的最后一个电压值。 */
void Waveform_Stop(void);

/* 查询波形定时器是否正在工作。 */
bool Waveform_IsActive(void);

/* 获取当前输出模式。 */
Waveform_ModeTypeDef Waveform_GetMode(void);

/* 获取根据TIM2和SPI实际时钟计算出的采样率与时间分辨率。 */
uint32_t Waveform_GetSampleRateHz(void);
uint32_t Waveform_GetTimeResolutionUs(void);

/* 获取当前采样率能够保证最少采样点数的正弦最高频率。 */
uint16_t Waveform_GetMaxSineFrequencyHz(void);

/* 复制当前波形参数和错误状态。 */
void Waveform_GetInfo(Waveform_InfoTypeDef *info);

/* 启动指定频率和电压范围的正弦波。 */
Waveform_ResultTypeDef Waveform_StartSine(uint16_t frequency_hz,
                                         uint16_t low_code,
                                         uint16_t high_code);

/* 启动带自动线性过渡点的梯形方波。 */
Waveform_ResultTypeDef Waveform_StartSquare(uint16_t frequency_hz,
                                           uint16_t low_code,
                                           uint16_t high_code,
                                           uint32_t rise_time_us,
                                           uint32_t fall_time_us);

/* 启动 PAM4 或 DB 多电平循环序列。 */
Waveform_ResultTypeDef Waveform_StartSequence(
    const Waveform_SequenceConfigTypeDef *config);

/* TIM2 中断入口，每个采样周期计算并写入一个新的 DAC 码。 */
void Waveform_TIM2_IRQHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* 波形发生器头文件 */
