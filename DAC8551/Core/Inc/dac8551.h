#ifndef DAC8551_H
#define DAC8551_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include <stdint.h>

/*
 * 本板卡以 3.3 V 为 DAC8551 供电，SPI1 时钟按用户给定条件限制为 20 MHz。
 * 每次更新固定传输 24 个时钟，系统时钟改变后由主程序自动选择安全分频。
 */
#define DAC8551_MAX_SPI_CLOCK_HZ       20000000U
#define DAC8551_FRAME_CLOCK_COUNT            24U
#define DAC8551_SETTLING_TIME_US              10U

/* DAC8551 驱动函数统一返回的状态码。 */
typedef enum
{
  DAC8551_STATUS_OK = 0,       /* 操作成功 */
  DAC8551_STATUS_ERROR,        /* HAL 或 SPI 外设报告错误 */
  DAC8551_STATUS_TIMEOUT,      /* 等待 SPI 标志超时 */
  DAC8551_STATUS_BAD_ARGUMENT  /* 设备句柄或参数无效 */
} DAC8551_StatusTypeDef;

/*
 * 一个 DAC8551 设备的软件句柄。
 * 保存 SPI 外设、SYNC GPIO 和最近一次成功写入的 16 位 DAC 码。
 */
typedef struct
{
  SPI_HandleTypeDef *hspi;  /* DAC8551 使用的 SPI 句柄 */
  GPIO_TypeDef *sync_port;  /* SYNC 引脚所在的 GPIO 端口 */
  uint16_t sync_pin;        /* SYNC 引脚掩码 */
  uint16_t current_code;    /* 最近一次成功写入的 DAC 码 */
} DAC8551_HandleTypeDef;

/* 只绑定硬件接口，不向可能尚未上电的 DAC8551 发送数据。 */
DAC8551_StatusTypeDef DAC8551_Configure(DAC8551_HandleTypeDef *device,
                                        SPI_HandleTypeDef *hspi,
                                        GPIO_TypeDef *sync_port,
                                        uint16_t sync_pin,
                                        uint16_t initial_code);

/* 绑定硬件接口，并立即写入初始 DAC 码。 */
DAC8551_StatusTypeDef DAC8551_Init(DAC8551_HandleTypeDef *device,
                                   SPI_HandleTypeDef *hspi,
                                   GPIO_TypeDef *sync_port,
                                   uint16_t sync_pin,
                                   uint16_t initial_code);

/* 使用 HAL 阻塞接口写入一个 24 位数据帧，适用于 DC 串口命令。 */
DAC8551_StatusTypeDef DAC8551_WriteCode(DAC8551_HandleTypeDef *device,
                                        uint16_t code);

/* 使用 SPI 寄存器快速写入，适用于波形定时中断。 */
DAC8551_StatusTypeDef DAC8551_WriteCodeFast(DAC8551_HandleTypeDef *device,
                                            uint16_t code);

/* 读取软件记录的最近一次 DAC 码，不会访问 DAC8551 硬件。 */
uint16_t DAC8551_GetCode(const DAC8551_HandleTypeDef *device);

#ifdef __cplusplus
}
#endif

#endif /* DAC8551 头文件 */
