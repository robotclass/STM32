/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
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
#define WRST_Pin GPIO_PIN_1
#define WRST_GPIO_Port GPIOA
#define LED_Pin GPIO_PIN_3
#define LED_GPIO_Port GPIOA
#define WCS_Pin GPIO_PIN_0
#define WCS_GPIO_Port GPIOB
#define HWRST_Pin GPIO_PIN_2
#define HWRST_GPIO_Port GPIOB
#define HWRST_EXTI_IRQn EXTI2_IRQn

/* USER CODE BEGIN Private defines */

void SYST_time_handler(void);

void blink(void);
uint8_t scanIP( char* str, uint8_t* ip );
uint8_t scanMAC( char* str, uint8_t* mac );
void storeEEPROM( uint8_t addr, uint8_t dir, uint8_t* data, uint8_t len );
void sendUART( const uint8_t *data, uint16_t length );
void printfUART(const char* fmt, ...);

uint8_t checkEEPROM(void);
void resetEEPROM(void);
void saveEEPROM(void);
void loadEEPROM(void);
/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
