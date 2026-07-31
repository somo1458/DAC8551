#include "dac8551.h"

/*
 * DAC8551 底层驱动模块：
 * - 每次写入固定发送 24 位：控制字节 + 16 位 DAC 数据；
 * - 普通接口由 HAL 管理超时，供 DC 命令使用；
 * - 高速接口直接访问 SPI/GPIO 寄存器，供 TIM2 波形中断使用。
 */
#define DAC8551_FRAME_SIZE       3U
#define DAC8551_SPI_TIMEOUT_MS   10U
#define DAC8551_FAST_WAIT_LOOPS  1000U

/* 检查设备句柄中使用 SPI 写入所必需的成员。 */
static DAC8551_StatusTypeDef DAC8551_CheckHandle(
    const DAC8551_HandleTypeDef *device)
{
  if ((device == NULL) ||
      (device->hspi == NULL) ||
      (device->sync_port == NULL))
  {
    return DAC8551_STATUS_BAD_ARGUMENT;
  }

  return DAC8551_STATUS_OK;
}

/*
 * 保存 SPI 与 SYNC 引脚配置，并将 SYNC 置高。
 * 本函数故意不发送数据，确保板卡 ENLD 关闭时不会访问未上电的 DAC。
 */
DAC8551_StatusTypeDef DAC8551_Configure(DAC8551_HandleTypeDef *device,
                                        SPI_HandleTypeDef *hspi,
                                        GPIO_TypeDef *sync_port,
                                        uint16_t sync_pin,
                                        uint16_t initial_code)
{
  if ((device == NULL) ||
      (hspi == NULL) ||
      (sync_port == NULL))
  {
    return DAC8551_STATUS_BAD_ARGUMENT;
  }

  device->hspi = hspi;
  device->sync_port = sync_port;
  device->sync_pin = sync_pin;
  device->current_code = initial_code;

  HAL_GPIO_WritePin(device->sync_port,
                    device->sync_pin,
                    GPIO_PIN_SET);

  return DAC8551_STATUS_OK;
}

/* 完成接口绑定后，立即把 initial_code 写入 DAC8551。 */
DAC8551_StatusTypeDef DAC8551_Init(DAC8551_HandleTypeDef *device,
                                   SPI_HandleTypeDef *hspi,
                                   GPIO_TypeDef *sync_port,
                                   uint16_t sync_pin,
                                   uint16_t initial_code)
{
  DAC8551_StatusTypeDef status;

  status = DAC8551_Configure(device,
                             hspi,
                             sync_port,
                             sync_pin,
                             initial_code);
  if (status != DAC8551_STATUS_OK)
  {
    return status;
  }

  return DAC8551_WriteCode(device, initial_code);
}

/*
 * 普通 DAC 写入接口。
 * SYNC 拉低后调用 HAL_SPI_Transmit 发送三个字节，完成后恢复高电平。
 */
DAC8551_StatusTypeDef DAC8551_WriteCode(DAC8551_HandleTypeDef *device,
                                        uint16_t code)
{
  uint8_t frame[DAC8551_FRAME_SIZE];
  HAL_StatusTypeDef hal_status;

  if (DAC8551_CheckHandle(device) != DAC8551_STATUS_OK)
  {
    return DAC8551_STATUS_BAD_ARGUMENT;
  }

  /* 首字节的高六位为保留位，PD1:PD0 置 00 表示正常工作模式。 */
  frame[0] = 0x00U;
  frame[1] = (uint8_t)(code >> 8);
  frame[2] = (uint8_t)(code & 0xFFU);

  /* 发送完整的 24 位 DAC8551 数据帧期间，SYNC 必须保持低电平。 */
  HAL_GPIO_WritePin(device->sync_port,
                    device->sync_pin,
                    GPIO_PIN_RESET);

  hal_status = HAL_SPI_Transmit(device->hspi,
                                frame,
                                DAC8551_FRAME_SIZE,
                                DAC8551_SPI_TIMEOUT_MS);

  HAL_GPIO_WritePin(device->sync_port,
                    device->sync_pin,
                    GPIO_PIN_SET);

  if (hal_status == HAL_TIMEOUT)
  {
    return DAC8551_STATUS_TIMEOUT;
  }

  if (hal_status != HAL_OK)
  {
    return DAC8551_STATUS_ERROR;
  }

  device->current_code = code;
  return DAC8551_STATUS_OK;
}

/*
 * 波形专用高速写入接口。
 * 直接检查 TXE/BSY 并访问 DR，减少 HAL 调用开销；每个等待都有上限，
 * 即使 SPI 外设异常也会返回超时，不会把主循环或串口永久锁死。
 */
DAC8551_StatusTypeDef DAC8551_WriteCodeFast(DAC8551_HandleTypeDef *device,
                                            uint16_t code)
{
  uint8_t frame[DAC8551_FRAME_SIZE];
  uint32_t index;
  uint32_t wait_count;

  if (DAC8551_CheckHandle(device) != DAC8551_STATUS_OK)
  {
    return DAC8551_STATUS_BAD_ARGUMENT;
  }

  frame[0] = 0x00U;
  frame[1] = (uint8_t)(code >> 8);
  frame[2] = (uint8_t)(code & 0xFFU);

  /* 使用寄存器直接发送，缩短定时中断中的执行时间。 */
  device->sync_port->BSRR = (uint32_t)device->sync_pin << 16U;

  for (index = 0U; index < DAC8551_FRAME_SIZE; ++index)
  {
    wait_count = DAC8551_FAST_WAIT_LOOPS;
    while ((device->hspi->Instance->SR & SPI_SR_TXE) == 0U)
    {
      if (--wait_count == 0U)
      {
        device->sync_port->BSRR = device->sync_pin;
        if (device->hspi->Init.Direction == SPI_DIRECTION_2LINES)
        {
          __HAL_SPI_CLEAR_OVRFLAG(device->hspi);
        }
        return DAC8551_STATUS_TIMEOUT;
      }
    }

    *(__IO uint8_t *)&device->hspi->Instance->DR = frame[index];
  }

  wait_count = DAC8551_FAST_WAIT_LOOPS;
  while ((device->hspi->Instance->SR & SPI_SR_BSY) != 0U)
  {
    if (--wait_count == 0U)
    {
      device->sync_port->BSRR = device->sync_pin;
      if (device->hspi->Init.Direction == SPI_DIRECTION_2LINES)
      {
        __HAL_SPI_CLEAR_OVRFLAG(device->hspi);
      }
      return DAC8551_STATUS_TIMEOUT;
    }
  }

  device->sync_port->BSRR = device->sync_pin;
  if (device->hspi->Init.Direction == SPI_DIRECTION_2LINES)
  {
    /* 未使用 MISO 时，在一帧发送结束后统一清除接收溢出标志。 */
    __HAL_SPI_CLEAR_OVRFLAG(device->hspi);
  }
  device->current_code = code;
  return DAC8551_STATUS_OK;
}

/* 返回软件缓存的 DAC 码；DAC8551 是只写接口，无法从芯片回读。 */
uint16_t DAC8551_GetCode(const DAC8551_HandleTypeDef *device)
{
  if (device == NULL)
  {
    return 0U;
  }

  return device->current_code;
}
