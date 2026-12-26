/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdarg.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

#include "socket.h"
//#include "dhcp.h"

#include "defines.h"
#include "net.h"
#include "mqtt.h"
#include "http.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim1;

UART_HandleTypeDef huart1;
DMA_HandleTypeDef hdma_usart1_rx;

/* USER CODE BEGIN PV */
// NET
volatile uint8_t ip_assigned = 0;
uint8_t dhcp_buffer[1024];

// UART
uint8_t uart_baud; // действительная скорость = 300<<uart_baud (300,600,1200,..,115200)
uint8_t dma_buf[DMA_BUF_SIZE] = {0,};
uint8_t fifo_buf[FIFO_BUF_SIZE] = {0,};
volatile uint16_t fifo_count = 0;
volatile uint16_t dma_count = 0;
volatile uint8_t dma_ready = 0;

// разное
volatile uint32_t hwrst_next = 0;

uint8_t auto_init = 0;
uint8_t led_state = 0;
uint8_t ethernet_on = 0;
uint8_t mqtt_on = 0;
uint8_t http_on = 0;

uint16_t error_state = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI1_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_TIM1_Init(void);
/* USER CODE BEGIN PFP */

uint8_t ethernetInit(void);

void uartHandle(void);
void buttonHandle(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// вычисление CRC-8
uint8_t crc8(uint8_t *data, uint8_t length) {
    uint8_t crc = 0x00;

    for (uint8_t i = 0; i < length; i++) {
        crc ^= data[i];

        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 0x80) {
                crc = (crc << 1) ^ CRC8_POLYNOMIAL;
            } else {
                crc <<= 1;
            }
        }
    }

    return crc;
}

// индикация ошибки
void interErrorMode(){
	HAL_TIM_Base_Start_IT(&htim1);
}

// мигание индикатором n раз
void blinkn(uint8_t n, uint8_t t){
	for(uint8_t i=0; i<n; i++){
		HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
		HAL_Delay(t);
		HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);
		HAL_Delay(t);
	}
}

// мигание индикатором
void blink(void){
	HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
	HAL_Delay(50);
	HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);
	HAL_Delay(50);
}

// извлечение из строки IP адреса
uint8_t scanIP( char* str, uint8_t* ip ){
    int i = 0;
    while (*str && i < 4) {
        ip[i] = 0;
        while (*str >= '0' && *str <= '9') {
            ip[i] = ip[i] * 10 + (*str - '0');
            str++;
        }
        i++;

        if (*str == '.') {
        	str++;
        }
    }
	if (i != 4) {
		return 0;
	}

	return 1;
}

// извлечение из строки MAC адреса
uint8_t scanMAC( char* str, uint8_t* mac ){
    int i = 0;
    while (*str && i < 6) {
    	mac[i] = (uint8_t)strtol(str, &str, 16);
        i++;

        if (*str == ':') {
        	str++;
        }
    }
	if (i != 6) {
		return 0;
	}

	return 1;
}

// сохранение значения в EEPROM
void storeEEPROM( uint8_t addr, uint8_t dir, uint8_t* data, uint8_t len ){
	if(dir){
		HAL_I2C_Mem_Write(&hi2c1, EEPROM_I2C_ADDRESS, addr, I2C_MEMADD_SIZE_8BIT, data, len, HAL_MAX_DELAY);
		HAL_Delay(5);
	} else {
		HAL_I2C_Mem_Read(&hi2c1, EEPROM_I2C_ADDRESS, addr, I2C_MEMADD_SIZE_8BIT, data, len, HAL_MAX_DELAY);
	}
}

// отправка массива байт по UART
void sendUART( const uint8_t *data, uint16_t length ){
	if( length && length < UART_MAX_PAYLOAD ){
	    uint8_t data_[length + 1];
	    memcpy(data_, data, length);

	    data_[length] = crc8(data_, length);
		HAL_UART_Transmit(&huart1, data_, length+1, HAL_MAX_DELAY);
	}
}

// отправка строки с параметрами UART
void printfUART(const char* fmt, ...) {
    char buff[256];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buff, sizeof(buff), fmt, args);
    HAL_UART_Transmit(&huart1, (uint8_t*)buff, strlen(buff),
                      HAL_MAX_DELAY);
    va_end(args);
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_I2C1_Init();
  MX_SPI1_Init();
  MX_USART1_UART_Init();
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */
    HAL_UARTEx_ReceiveToIdle_DMA(&huart1, dma_buf, DMA_BUF_SIZE); // запуск UART в DMA режиме
	__HAL_DMA_DISABLE_IT(&hdma_usart1_rx, DMA_IT_HT); // отключение прерывание по половине DMA буфера
	HAL_TIM_Base_Start_IT(&htim1);

    blinkn(1,50);

	// если eeprom пуста
	// сброс настроек в EEPROM
	if( !checkEEPROM() ){
		blinkn(10,50);
		#ifdef DEBUG
		printfUART("HW Reset\n");
		#endif
		resetEEPROM();
	// считывание настроек из EEPROM
	} else {
		loadEEPROM();
	}

	if( auto_init ){
		ethernet_on = ethernetInit(); // инциализация Ethernet
		if( !ethernet_on ){
			error_state |= ERROR_ETH_INIT;
			interErrorMode();
		} else {
			if( net_mqtt ){ // если mqtt включен в настройках
				mqtt_on = mqttInit(); // включение mqtt
				if( !mqtt_on ){
					error_state |= ERROR_MQTT_INIT;
					interErrorMode();
				}
			}

			http_on = httpInit(); // включение http
		}
	}

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  buttonHandle();
	  uartHandle();
	  if(mqtt_on) mqttHandle();
	  if(http_on) httpHandle();
	  if( net_info.dhcp == NETINFO_DHCP ){
		  DHCP_run();
	  }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_4;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 14400-1;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 5000-1;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_OC_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_TIMING;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_OC_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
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
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel5_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel5_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */
  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, WRST_Pin|LED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(WCS_GPIO_Port, WCS_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : WRST_Pin */
  GPIO_InitStruct.Pin = WRST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
  HAL_GPIO_Init(WRST_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LED_Pin */
  GPIO_InitStruct.Pin = LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : WCS_Pin */
  GPIO_InitStruct.Pin = WCS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
  HAL_GPIO_Init(WCS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : HWRST_Pin */
  GPIO_InitStruct.Pin = HWRST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(HWRST_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI2_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
// проверка не пуста ли EEPROM
uint8_t checkEEPROM(){
	uint8_t data[8];
	HAL_I2C_Mem_Read(&hi2c1, EEPROM_I2C_ADDRESS, EEPROM_SETTINGS_BASE, I2C_MEMADD_SIZE_8BIT, data, 8, HAL_MAX_DELAY);
	return data[EEPROM_SETTINGS_CRC] == crc8(data, 7);
}

// сброс EEPROM до значений по умолчанию
void resetEEPROM(void){
	#ifdef DEBUG
	printfUART("Fill EEPROM with defaults...");
	#endif

	auto_init = DEFAULT_AUTOINIT;
	net_dhcp = DEFAULT_DHCP;
	net_mqtt = DEFAULT_MQTT;

	uart_baud = DEFAULT_BAUD;

	uint8_t mac[6] = NET_MAC;
	memcpy(net_info.mac, mac, 6);

	uint8_t ip[4] = NET_IP;
	memcpy(net_info.ip, ip, 4);

	uint8_t sn[4] = NET_MASK;
	memcpy(net_info.sn, sn, 4);

	uint8_t gw[4] = NET_GATEWAY;
	memcpy(net_info.gw, gw, 4);

	mqttResetSettings();
	httpResetSettings();

	#ifdef DEBUG
	printfUART("ok\n");
	#endif
	saveEEPROM();
	NVIC_SystemReset();
}

// сохранение настроек в EEPROM
void saveEEPROM(void){
	#ifdef DEBUG
	printfUART("Save EEPROM...");
	#endif

	// сохранение настроек
	uint8_t data[8];
	data[EEPROM_SETTINGS_BASE] = (auto_init<<EEPROM_SETTINGS_AUTOINIT) | (net_dhcp<<EEPROM_SETTINGS_DHCP | (net_mqtt<<EEPROM_SETTINGS_MQTT));
	data[EEPROM_SETTINGS_BAUD] = uart_baud;
	data[EEPROM_SETTINGS_CRC] = crc8(data, 7);

	HAL_I2C_Mem_Write(&hi2c1, EEPROM_I2C_ADDRESS, EEPROM_SETTINGS_BASE, I2C_MEMADD_SIZE_8BIT, data, 8, HAL_MAX_DELAY);
	HAL_Delay(5);

	// сохранение net_info
	HAL_I2C_Mem_Write(&hi2c1, EEPROM_I2C_ADDRESS, EEPROM_ETH_MAC, I2C_MEMADD_SIZE_8BIT, net_info.mac, 6, HAL_MAX_DELAY);
	HAL_Delay(5);
	HAL_I2C_Mem_Write(&hi2c1, EEPROM_I2C_ADDRESS, EEPROM_ETH_IP, I2C_MEMADD_SIZE_8BIT, net_info.ip, 4, HAL_MAX_DELAY);
	HAL_Delay(5);
	HAL_I2C_Mem_Write(&hi2c1, EEPROM_I2C_ADDRESS, EEPROM_ETH_MASK, I2C_MEMADD_SIZE_8BIT, net_info.sn, 4, HAL_MAX_DELAY);
	HAL_Delay(5);
	HAL_I2C_Mem_Write(&hi2c1, EEPROM_I2C_ADDRESS, EEPROM_ETH_GATEWAY, I2C_MEMADD_SIZE_8BIT, net_info.gw, 4, HAL_MAX_DELAY);
	HAL_Delay(5);

	mqttSaveEEPROM();
	httpSaveEEPROM();

	#ifdef DEBUG
	printfUART("ok\n");
	#endif
}

// чтение настроек из EEPROM
void loadEEPROM(void){
	#ifdef DEBUG
	printfUART("Load EEPROM...");
	#endif

	// чтение настроек
	uint8_t data[8];
	HAL_I2C_Mem_Read(&hi2c1, EEPROM_I2C_ADDRESS, EEPROM_SETTINGS_BASE, I2C_MEMADD_SIZE_8BIT, data, 8, HAL_MAX_DELAY);

	auto_init = data[EEPROM_SETTINGS_BASE] & (1<<EEPROM_SETTINGS_AUTOINIT);
	net_dhcp = data[EEPROM_SETTINGS_BASE] & (1<<EEPROM_SETTINGS_DHCP);
	net_mqtt = data[EEPROM_SETTINGS_BASE] & (1<<EEPROM_SETTINGS_MQTT);
	uart_baud = data[EEPROM_SETTINGS_BAUD];

	switch( net_dhcp>0 ){
		case 0: net_info.dhcp = NETINFO_STATIC; break;
		case 1: net_info.dhcp = NETINFO_DHCP; break;
	}

	// чтение net_info
	HAL_I2C_Mem_Read(&hi2c1, EEPROM_I2C_ADDRESS, EEPROM_ETH_MAC, I2C_MEMADD_SIZE_8BIT, net_info.mac, 6, HAL_MAX_DELAY);
	HAL_I2C_Mem_Read(&hi2c1, EEPROM_I2C_ADDRESS, EEPROM_ETH_IP, I2C_MEMADD_SIZE_8BIT, net_info.ip, 4, HAL_MAX_DELAY);
	HAL_I2C_Mem_Read(&hi2c1, EEPROM_I2C_ADDRESS, EEPROM_ETH_MASK, I2C_MEMADD_SIZE_8BIT, net_info.sn, 4, HAL_MAX_DELAY);
	HAL_I2C_Mem_Read(&hi2c1, EEPROM_I2C_ADDRESS, EEPROM_ETH_GATEWAY, I2C_MEMADD_SIZE_8BIT, net_info.gw, 4, HAL_MAX_DELAY);

	mqttLoadEEPROM();
	httpLoadEEPROM();

	#ifdef DEBUG
	printfUART("ok\n");
	#endif
}

// обработчик нажатий на кнопки
void buttonHandle(void){
    if( hwrst_next && HAL_GetTick() > hwrst_next ){
		blinkn(5,50);
    	resetEEPROM();
    }
}

// обработчик UART сообщений
void uartHandle(void){
	uint8_t data_ready = 0;
	uint8_t data[FIFO_BUF_SIZE];
	uint8_t tmp[FIFO_BUF_SIZE];

	// реализация FIFO поведения буфера fifo_buf
	// вырезаем кусок до \n
	// сдвигаем остатки в начало буфера
	if( dma_ready ){
		dma_ready = 0;
		for( uint8_t i=0; i<fifo_count; i++ ){
			if( fifo_buf[i]=='\n' ){ // ищем \n
				data_ready = 1;
				memcpy(data, fifo_buf, i+1); // копируем в data кусок буфера до символа \n
				memcpy(tmp, fifo_buf+i+1, FIFO_BUF_SIZE-i-1); // копируем в tmp остаток буфера
				memcpy(fifo_buf, tmp, FIFO_BUF_SIZE); // копируем в буфер остаток tmp
				fifo_count -= (i+1); // уменьшаем действительный размер буфера
				break;
			}
		}
	}

	if( data_ready ){
        data_ready = 0;

        char strv[32];
        char str[32];

        uint8_t v_ready = 0;
        uint8_t v_collect_idx = 0;

        // сборка сообщения
        // начало - код команды, конец - символ \n
        uint8_t v_collect = 0;
        for( uint8_t i=0; i<FIFO_BUF_SIZE; i++){
        	if( data[i] >= 0xB0 && data[i] <= 0xEF ){
        		v_collect = 1;
        	}
            if( v_collect ){
                str[v_collect_idx++] = data[i];
                if( v_collect_idx == FIFO_BUF_SIZE ){
                	break;
                }

                if( data[i] == '\n' ){
                	if( v_collect_idx > 0 ) { // сообщение не пустое
                		v_ready = 1;
                	}
                	break;
                }
            }
        }

        if( v_ready ){
        	str[v_collect_idx-1] = '\0';

            // команды
        	switch( str[0] ){
        	case UART_CMD_INIT:
            	if( ethernet_on )
            		return;
            	ethernet_on = ethernetInit();
            	if( !ethernet_on ){
        			error_state |= ERROR_ETH_INIT;
        			interErrorMode();
        			printfUART("E001");
            	} else {
            		if( net_mqtt ){
            			mqtt_on = mqttInit();
            			if( !mqtt_on ){
                			error_state |= ERROR_MQTT_INIT;
            				interErrorMode();
            				printfUART("E002");
            			}
            		}

            		http_on = httpInit();
            		if( !error_state ){
            			printfUART("OK");
            		}
            	}
            	break;

        	case UART_CMD_NET_DHCP:
        		net_dhcp = str[2] - 48;
            	switch( net_dhcp ){
            		case 0: net_info.dhcp = NETINFO_STATIC; break;
            		case 1: net_info.dhcp = NETINFO_DHCP; break;
            	}
    			printfUART("OK");
            	break;

            case UART_CMD_NET_MQTT:
            	net_mqtt = str[2] - 48;
    			printfUART("OK");
            	break;

            case UART_CMD_NET_MAC:
            	strncpy(strv, str+1, v_collect_idx-1);
            	if( scanMAC(strv, net_info.mac) != 0 ){
    				#ifdef DEBUG
            		printfUART("Net Bad MAC\n");
    				#endif
            		printfUART("E003");
            		break;
            	}
    			printfUART("OK");
                break;

            case UART_CMD_NET_IP:
        		strncpy(strv, str+1, v_collect_idx-1);
        		if( !scanIP(strv, net_info.ip) ){
					#ifdef DEBUG
        			printfUART("Net Bad IP\n");
					#endif
        			printfUART("E004");
        			break;
        		}
    			printfUART("OK");
            	break;

        	case UART_CMD_NET_MASK:
        		strncpy(strv, str+1, v_collect_idx-1);
        		if( !scanIP(strv, net_info.sn) ){
					#ifdef DEBUG
        			printfUART("Net Bad Mask\n");
					#endif
        			printfUART("E005");
        			break;
        		}
    			printfUART("OK");
            	break;

        	case UART_CMD_NET_GATEWAY:
        		strncpy(strv, str+1, v_collect_idx-1);
        		if( !scanIP(strv, net_info.gw) ){
					#ifdef DEBUG
        			printfUART("Net Bad Gateway IP\n");
					#endif
        			printfUART("E006");
        			break;
        		}
    			printfUART("OK");
            	break;

        	case UART_CMD_HTTP_USR:
                strncpy((char*)httpGetSettings()->username, str+1, v_collect_idx-1);
    			printfUART("OK");
                break;

        	case UART_CMD_HTTP_PWD:
                strncpy((char*)httpGetSettings()->password, str+1, v_collect_idx-1);
    			printfUART("OK");
                break;

        	case UART_CMD_MQTT_BROKER:
        		strncpy(strv, str+1, v_collect_idx-1);
        		if( !scanIP(strv, mqttGetSettings()->broker_ip) ){
					#ifdef DEBUG
        			printfUART("MQTT Bad Broker IP\n");
					#endif
        			printfUART("E007");
        			break;
        		}
				#ifdef DEBUG
            	printfUART("MQTT Broker IP: %d.%d.%d.%d\n",
            		mqttGetSettings()->broker_ip[0],
					mqttGetSettings()->broker_ip[1],
					mqttGetSettings()->broker_ip[2],
					mqttGetSettings()->broker_ip[3]);
				#endif
    			printfUART("OK");
            	break;

        	case UART_CMD_PROXY:
        		strncpy(strv, str+1, v_collect_idx-1);
        		httpProxyResponse(strv);
        		break;

        	case UART_CMD_SEND:
                strncpy(strv, str+1, v_collect_idx-1);

            	if (mqttSend( strv ) < 0){
					#ifdef DEBUG
            		printfUART("MQTT Pub failed\n");
					#endif
            		break;
            	}
    			printfUART("OK");
            	break;

        	case UART_CMD_VERSION:
            	printfUART("%d", VERSION);
            	break;

        	case UART_CMD_MQTT_PUBT:
                strncpy((char*)mqttGetSettings()->pub_topic, str+1, v_collect_idx-1);
    			printfUART("OK");
            	break;

        	case UART_CMD_MQTT_SUBT:
            	strncpy((char*)mqttGetSettings()->sub_topic, str+1, v_collect_idx-1);
    			printfUART("OK");
            	break;

        	case UART_CMD_MQTT_USR:
                strncpy((char*)mqttGetSettings()->username, str+1, v_collect_idx-1);
    			printfUART("OK");
                break;

        	case UART_CMD_MQTT_PWD:
                strncpy((char*)mqttGetSettings()->password, str+1, v_collect_idx-1);
    			printfUART("OK");
                break;

        	case UART_CMD_EEPROM_SAVE:
        		saveEEPROM();
        		NVIC_SystemReset();
        		break;

        	case UART_CMD_EEPROM_LOAD:
        		loadEEPROM();
    			printfUART("OK");
        		break;

        	case UART_CMD_EEPROM_RESET:
        		blinkn(5,50);
        		resetEEPROM();
    			printfUART("OK");
        		break;

        	case UART_CMD_RESET:
				#ifdef DEBUG
        		printfUART("System Reset\n");
				#endif
        		NVIC_SystemReset();
                break;
        	}
        }
	}
}

void W5500_Select(void) {
    HAL_GPIO_WritePin(WCS_GPIO_Port, WCS_Pin, GPIO_PIN_RESET);
}

void W5500_Unselect(void) {
    HAL_GPIO_WritePin(WCS_GPIO_Port, WCS_Pin, GPIO_PIN_SET);
}

void W5500_ReadBuff(uint8_t* buff, uint16_t len) {
    HAL_SPI_Receive(&hspi1, buff, len, HAL_MAX_DELAY);
}

void W5500_WriteBuff(uint8_t* buff, uint16_t len) {
    HAL_SPI_Transmit(&hspi1, buff, len, HAL_MAX_DELAY);
}

uint8_t W5500_ReadByte(void) {
    uint8_t byte;
    W5500_ReadBuff(&byte, sizeof(byte));
    return byte;
}

void W5500_WriteByte(uint8_t byte) {
    W5500_WriteBuff(&byte, sizeof(byte));
}

// событие - IP выдан
void Callback_IPAssigned(void) {
	#ifdef DEBUG
    printfUART("Callback: IP assigned! Leased time: %d sec\n", getDHCPLeasetime());
	#endif
    ip_assigned = 1;
}

// событие - конфликт IP
void Callback_IPConflict(void) {
	#ifdef DEBUG
    printfUART("Callback: IP conflict!\n");
	#endif
}

// инициализация Ethernet
uint8_t ethernetInit(){
	#ifdef DEBUG
	printfUART("Ethernet init begin\n");
	#endif

	HAL_GPIO_WritePin(WRST_GPIO_Port, WRST_Pin, GPIO_PIN_SET);

	reg_wizchip_cs_cbfunc(W5500_Select, W5500_Unselect);
	reg_wizchip_spi_cbfunc(W5500_ReadByte, W5500_WriteByte);
	reg_wizchip_spiburst_cbfunc(W5500_ReadBuff, W5500_WriteBuff);

	#ifdef DEBUG
	printfUART("Calling wizchip_init()...\n");
	#endif
	uint8_t rx_tx_buff_sizes[] = {2, 2, 2, 2, 2, 2, 2, 2};
	wizchip_init(rx_tx_buff_sizes, rx_tx_buff_sizes);

	// ожидание физического соединения
	#ifdef DEBUG
	printfUART("Ethernet wait link...");
	#endif
	while( !wizphy_getphylink() ){
		HAL_Delay(100);
	}
	#ifdef DEBUG
	printfUART("on\n");
	#endif

	// ожидание адреса DHCP
	if( net_info.dhcp == NETINFO_DHCP ){
		#ifdef DEBUG
		printfUART("DHCP init...");
		#endif

		// set MAC address before using DHCP
		setSHAR(net_info.mac);

		DHCP_init(DHCP_SOCKET, dhcp_buffer);

		reg_dhcp_cbfunc(
				Callback_IPAssigned,
				Callback_IPAssigned,
				Callback_IPConflict
		);

		#ifdef DEBUG
		printfUART("ok\nGet IP from DHCP...");
		#endif

		// actually should be called in a loop, e.g. by timer
		uint32_t ctr = 10000;
		while((!ip_assigned) && (ctr > 0)) {
			DHCP_run();
			HAL_Delay(1);
			ctr--;
		}
		if(!ip_assigned) {
			#ifdef DEBUG
			printfUART("\r\nIP was not assigned :(\n");
			#endif

			blink();
			return 0;
		}

		printfUART("ok\n");

		getIPfromDHCP(net_info.ip);
		getGWfromDHCP(net_info.gw);
		getSNfromDHCP(net_info.sn);
	}

	#ifdef DEBUG
	printfUART(
		"IP:  %d.%d.%d.%d\n"
		"GW:  %d.%d.%d.%d\n"
	    "Net: %d.%d.%d.%d\n",
	    net_info.ip[0], net_info.ip[1], net_info.ip[2], net_info.ip[3],
	    net_info.gw[0], net_info.gw[1], net_info.gw[2], net_info.gw[3],
	    net_info.sn[0], net_info.sn[1], net_info.sn[2], net_info.sn[3]
	);
	#endif

	wizchip_setnetinfo(&net_info);

	#ifdef DEBUG
	printfUART("Ethernet init end\n");
	#endif
	return 1;
}
// ---------------- Прерывания

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM1) {
        DHCP_time_handler();
    }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin){
 	if( GPIO_Pin==HWRST_Pin ){
 		if( !HAL_GPIO_ReadPin(HWRST_GPIO_Port, HWRST_Pin) ){
 			if( !hwrst_next ){
 				hwrst_next = HAL_GetTick() + HWRST_TO;
 			}
 		} else {
 			hwrst_next = 0;
 		}
		__NOP();
	} else {
		__NOP();
	}
}

// Size - это количество накопленных байт в буфере, а не новая порция
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size){
    if(huart == &huart1){
    	uint16_t tail = DMA_BUF_SIZE - dma_count; // остаток места в буфере DMA
    	if( Size < dma_count ){ // если буфер был переполнен и пошел на второй круг
        	memcpy(fifo_buf+fifo_count, dma_buf+dma_count, tail);
        	fifo_count += tail;
        	memcpy(fifo_buf+fifo_count, dma_buf, Size);
        	fifo_count += Size;
    	} else {
        	memcpy(fifo_buf+fifo_count, dma_buf+dma_count, Size-dma_count);
        	fifo_count += (Size-dma_count);
    	}
    	dma_count = Size;
    	dma_ready = 1;

        HAL_UARTEx_ReceiveToIdle_DMA(&huart1, dma_buf, DMA_BUF_SIZE);
        __HAL_DMA_DISABLE_IT(&hdma_usart1_rx, DMA_IT_HT);
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart){
	UNUSED(huart);
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
