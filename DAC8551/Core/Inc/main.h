/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : main.c 对应的头文件
  *                   包含应用程序共用的宏定义和函数声明
  ******************************************************************************
  * @attention
  *
  * 版权所有 (c) 2026 STMicroelectronics。
  * 保留所有权利。
  *
  * 本软件的许可条款位于软件组件根目录下的 LICENSE 文件中。
  * 如果未随附 LICENSE 文件，则本软件按“原样”提供。
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* 防止头文件被重复包含 ------------------------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* 头文件 --------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* 私有头文件 ----------------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* 对外类型定义 --------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* 对外常量 ------------------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* 对外宏定义 ----------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* 对外函数声明 --------------------------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* 私有宏定义 ----------------------------------------------------------------*/
/* PA3 输出高电平时使能 TPS74401/DAC8551 板卡电源。 */
#define ENLD_Pin GPIO_PIN_3
#define ENLD_GPIO_Port GPIOA

/* PA4 软件控制 DAC8551 的 SYNC，一帧 24 位数据期间保持低电平。 */
#define DAC_SYNC_Pin GPIO_PIN_4
#define DAC_SYNC_GPIO_Port GPIOA

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* 主头文件 */
