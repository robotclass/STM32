/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2020 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f1xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define DET8_Pin GPIO_PIN_0
#define DET8_GPIO_Port GPIOA
#define DET8_EXTI_IRQn EXTI0_IRQn
#define DET7_Pin GPIO_PIN_1
#define DET7_GPIO_Port GPIOA
#define DET7_EXTI_IRQn EXTI1_IRQn
#define DET6_Pin GPIO_PIN_2
#define DET6_GPIO_Port GPIOA
#define DET6_EXTI_IRQn EXTI2_IRQn
#define DET5_Pin GPIO_PIN_3
#define DET5_GPIO_Port GPIOA
#define DET5_EXTI_IRQn EXTI3_IRQn
#define DET4_Pin GPIO_PIN_4
#define DET4_GPIO_Port GPIOA
#define DET4_EXTI_IRQn EXTI4_IRQn
#define DET3_Pin GPIO_PIN_5
#define DET3_GPIO_Port GPIOA
#define DET3_EXTI_IRQn EXTI9_5_IRQn
#define DET2_Pin GPIO_PIN_6
#define DET2_GPIO_Port GPIOA
#define DET2_EXTI_IRQn EXTI9_5_IRQn
#define DET1_Pin GPIO_PIN_7
#define DET1_GPIO_Port GPIOA
#define DET1_EXTI_IRQn EXTI9_5_IRQn
#define RTCRST_Pin GPIO_PIN_0
#define RTCRST_GPIO_Port GPIOB
#define RTCINT_Pin GPIO_PIN_1
#define RTCINT_GPIO_Port GPIOB
#define REL1_Pin GPIO_PIN_11
#define REL1_GPIO_Port GPIOB
#define REL2_Pin GPIO_PIN_12
#define REL2_GPIO_Port GPIOB
#define REL3_Pin GPIO_PIN_13
#define REL3_GPIO_Port GPIOB
#define REL4_Pin GPIO_PIN_14
#define REL4_GPIO_Port GPIOB
#define REL5_Pin GPIO_PIN_15
#define REL5_GPIO_Port GPIOB
#define REL6_Pin GPIO_PIN_8
#define REL6_GPIO_Port GPIOA
#define REL7_Pin GPIO_PIN_11
#define REL7_GPIO_Port GPIOA
#define REL8_Pin GPIO_PIN_12
#define REL8_GPIO_Port GPIOA
#define LEDG_Pin GPIO_PIN_15
#define LEDG_GPIO_Port GPIOA
#define LEDR_Pin GPIO_PIN_3
#define LEDR_GPIO_Port GPIOB
#define LEDB_Pin GPIO_PIN_4
#define LEDB_GPIO_Port GPIOB
#define BTNSEL_Pin GPIO_PIN_8
#define BTNSEL_GPIO_Port GPIOB
#define BTNSEL_EXTI_IRQn EXTI9_5_IRQn
#define BTNSET_Pin GPIO_PIN_9
#define BTNSET_GPIO_Port GPIOB
#define BTNSET_EXTI_IRQn EXTI9_5_IRQn

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
