/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdarg.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "defines.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
struct PinType {
	GPIO_TypeDef* port;
	uint16_t pin;
};
struct Rule {
	uint16_t det;
	uint16_t sig;
	uint8_t state;
};
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

RTC_HandleTypeDef hrtc;

TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart1;
DMA_HandleTypeDef hdma_usart1_rx;

/* USER CODE BEGIN PV */
struct PinType sigs[REL_SIZE] = {
	{GPIOB, REL1_Pin},
	{GPIOB, REL2_Pin},
	{GPIOB, REL3_Pin},
	{GPIOB, REL4_Pin},
	{GPIOB, REL5_Pin},
	{GPIOA, REL6_Pin},
	{GPIOA, REL7_Pin},
	{GPIOA, REL8_Pin}
};

struct PinType dets[DET_SIZE] = {
	{GPIOA, DET1_Pin},
	{GPIOA, DET2_Pin},
	{GPIOA, DET3_Pin},
	{GPIOA, DET4_Pin},
	{GPIOA, DET5_Pin},
	{GPIOA, DET6_Pin},
	{GPIOA, DET7_Pin},
	{GPIOA ,DET8_Pin}
};

//uint8_t rules_q = 0;
struct Rule rules[RULES_SIZE];

// UART
uint8_t dma_buf[DMA_BUF_SIZE] = {0,};
uint8_t fifo_buf[FIFO_BUF_SIZE] = {0,};
volatile uint16_t fifo_count = 0;
volatile uint16_t dma_count = 0;
volatile uint8_t dma_ready = 0;

//uint8_t uart_buffer[BUFF_SIZE];
//uint8_t uart_packet[5];

// SYSTEM
uint8_t system_state = STATE_IDLE;
uint16_t relay_v = 0; // last relay vector

uint8_t det_ready = 0; // is det interrupt triggered
uint16_t det_v = 0; // last mains detection vector

// обслуживание
uint8_t mt_selected = 0; // текущее выбранное реле

//volatile uint8_t uart_ready = 0; // is uart interrupt triggered
//uint8_t uart_reading = 0; // is uart start reading packet

volatile uint16_t btn_pushed_pin = 0;
volatile uint16_t btn_pushed_long_pin = 0;
volatile uint32_t btn_next = 0;
volatile uint32_t btn_long_next = 0;

volatile uint8_t led_counter = 0;
uint8_t led_color = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_RTC_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_TIM3_Init(void);
static void MX_I2C1_Init(void);
/* USER CODE BEGIN PFP */

void resetEEPROM(void);
void saveEEPROM(void);

void handleButtons(void);
//void addRule(uint8_t det, uint16_t sig);
void resetRules(void);
void handleRules(void);
uint16_t getDetVector(void);
//uint8_t collectPacket();
void handleUART(void);
void setRelay(uint8_t n, uint8_t v);
void setRelays(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

void setSysLed(uint8_t color, uint8_t st){
	if( color & COLOR_RED )
		HAL_GPIO_WritePin(LEDR_GPIO_Port, LEDR_Pin, st);
	if( color & COLOR_GREEN )
		HAL_GPIO_WritePin(LEDG_GPIO_Port, LEDG_Pin, st);
	if( color & COLOR_BLUE )
		HAL_GPIO_WritePin(LEDB_GPIO_Port, LEDB_Pin, st);
}
void toggleSysLed(uint8_t color){
	if( color & COLOR_RED )
		HAL_GPIO_TogglePin(LEDR_GPIO_Port, LEDR_Pin);
	if( color & COLOR_GREEN )
		HAL_GPIO_TogglePin(LEDG_GPIO_Port, LEDG_Pin);
	if( color & COLOR_BLUE )
		HAL_GPIO_TogglePin(LEDB_GPIO_Port, LEDB_Pin);
}
void blinkSysLed(uint8_t n, uint16_t d, uint8_t color){
	for(uint8_t i=0; i<n*2; i++){
		toggleSysLed(color);
		HAL_Delay(d);
	}
}
void startBlinkSysLed(uint16_t d, uint8_t color){
	setSysLed(color, 0);
	htim3.Init.Period = d*2-1;
	HAL_TIM_Base_Init(&htim3);
	HAL_TIM_Base_Start_IT(&htim3);
	//led_counter = n*2;
	led_color = color;
}
void stopBlinkSysLed(){
	HAL_TIM_Base_Stop_IT(&htim3);
}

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

// преобразование строки 1,2,3,.. в массив uint8_t*
uint16_t parseList(const char* ptr){
    char tmp[64];
    uint16_t data = 0;
    char *v = NULL;

    if( *ptr==']' ){
        return 0;
    }

    const char *end = strchr(ptr, ']');
    strncpy(tmp, ptr, end-ptr);
    tmp[end-ptr] = '\0';

    v = strtok(tmp, ",");

    while (v != NULL) {
        data |= 1<<atoi(v);
        v = strtok(NULL, ",");
    }
    return data;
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

// проверка не пуста ли EEPROM
uint8_t checkEEPROM(){
	uint8_t data[8];
	HAL_I2C_Mem_Read(&hi2c1, EEPROM_I2C_ADDRESS, EEPROM_SETTINGS_BASE, I2C_MEMADD_SIZE_8BIT, data, 8, HAL_MAX_DELAY);
	return data[EEPROM_SETTINGS_CRC] == 0xA5;
}

// сброс EEPROM до значений по умолчанию
void resetEEPROM(void){
	#ifdef DEBUG
	printfUART("Fill EEPROM with defaults...");
	#endif

	struct Rule tmp_rules[RULES_SIZE] = DEFAULT_RULES;
	for(uint8_t i=0; i<RULES_SIZE; i++){
		memcpy(&rules[i], &tmp_rules[i], sizeof(struct Rule));
	}

	#ifdef DEBUG
	printfUART("ok\n");
	#endif
	saveEEPROM();
	NVIC_SystemReset();
}

// сохранение i-го правила в EEPROM
void saveRuleEEPROM(uint8_t idx){
	uint8_t data[8];

	data[0] = rules[idx].det & 0xFF;
	data[1] = (rules[idx].det>>8) & 0xFF;

	data[2] = rules[idx].sig & 0xFF;
	data[3] = (rules[idx].sig>>8) & 0xFF;

	data[4] = rules[idx].state;

	HAL_I2C_Mem_Write(&hi2c1, EEPROM_I2C_ADDRESS, EEPROM_RULES+idx*8, I2C_MEMADD_SIZE_8BIT, data, 5, HAL_MAX_DELAY);
	HAL_Delay(5);

}

// сохранение настроек в EEPROM
void saveEEPROM(void){
	#ifdef DEBUG
	printfUART("Save EEPROM...");
	#endif

	uint8_t data[8];
	data[EEPROM_SETTINGS_CRC] = 0xA5;

	HAL_I2C_Mem_Write(&hi2c1, EEPROM_I2C_ADDRESS, EEPROM_SETTINGS_BASE, I2C_MEMADD_SIZE_8BIT, data, 8, HAL_MAX_DELAY);
	HAL_Delay(5);

	for(uint8_t i=0; i<RULES_SIZE; i++){
		saveRuleEEPROM(i);
	}

	#ifdef DEBUG
	printfUART("ok\n");
	#endif
}

// чтение настроек из EEPROM
void loadEEPROM(void){
	#ifdef DEBUG
	printfUART("Load EEPROM...");
	#endif

	uint8_t data[8];
	for(uint8_t i=0; i<RULES_SIZE; i++){
		HAL_I2C_Mem_Read(&hi2c1, EEPROM_I2C_ADDRESS, EEPROM_RULES+i*8, I2C_MEMADD_SIZE_8BIT, data, 5, HAL_MAX_DELAY);

		rules[i].det = data[0] | (data[1]<<8);
		rules[i].sig = data[2] | (data[3]<<8);
		rules[i].state = data[4];
	}

	#ifdef DEBUG
	printfUART("ok\n");
	#endif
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
  MX_RTC_Init();
  MX_USART1_UART_Init();
  MX_TIM3_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */
  //HAL_UART_Receive_IT(&huart1, (uint8_t *)uart_buffer, BUFF_SIZE);
  HAL_UARTEx_ReceiveToIdle_DMA(&huart1, dma_buf, DMA_BUF_SIZE); // запуск UART в DMA режиме
	__HAL_DMA_DISABLE_IT(&hdma_usart1_rx, DMA_IT_HT); // отключение прерывание по половине DMA буфера

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

	// если eeprom пуста
	// сброс настроек в EEPROM
	if( !checkEEPROM() ){
		blinkSysLed(10, 50, COLOR_BLUE);
		#ifdef DEBUG
		printfUART("HW Reset\n");
		#endif
		resetEEPROM();
	// считывание настроек из EEPROM
	} else {
		loadEEPROM();
	}

	// активация режима обслуживания - если кнопка SET нажата при запуске
	if( !HAL_GPIO_ReadPin(BTNSET_GPIO_Port, BTNSET_Pin) ){
		while(!HAL_GPIO_ReadPin(BTNSET_GPIO_Port, BTNSET_Pin)); // пока нажата ждём
		#ifdef DEBUG
	  	printfUART("Maintenance mode\n");
		#endif

	  	system_state = STATE_MAINTENANCE;
	  	startBlinkSysLed(50, COLOR_PURPLE);
	} else {
		blinkSysLed(1, 200, COLOR_RED);
		blinkSysLed(1, 200, COLOR_GREEN);
		blinkSysLed(1, 200, COLOR_BLUE);

		system_state = STATE_IDLE; // иначе - рабочий режим
		handleRules();
	}

	while (1){
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  if(system_state == STATE_MAINTENANCE){
		  handleButtons();
	  } else {
		  handleUART();
		  if(det_ready){
			  det_ready = 0;
			  handleRules();
		  }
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSI|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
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
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_RTC;
  PeriphClkInit.RTCClockSelection = RCC_RTCCLKSOURCE_LSI;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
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
  hi2c1.Init.OwnAddress1 = 128;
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
  * @brief RTC Initialization Function
  * @param None
  * @retval None
  */
static void MX_RTC_Init(void)
{

  /* USER CODE BEGIN RTC_Init 0 */

  /* USER CODE END RTC_Init 0 */

  /* USER CODE BEGIN RTC_Init 1 */

  /* USER CODE END RTC_Init 1 */

  /** Initialize RTC Only
  */
  hrtc.Instance = RTC;
  hrtc.Init.AsynchPrediv = RTC_AUTO_1_SECOND;
  hrtc.Init.OutPut = RTC_OUTPUTSOURCE_ALARM;
  if (HAL_RTC_Init(&hrtc) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN RTC_Init 2 */

  /* USER CODE END RTC_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 36000-1;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 200-1;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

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
  HAL_GPIO_WritePin(GPIOB, RTCRST_Pin|REL1_Pin|REL2_Pin|REL3_Pin
                          |REL4_Pin|REL5_Pin|LEDR_Pin|LEDB_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, REL6_Pin|REL7_Pin|REL8_Pin|LEDG_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : DET8_Pin DET7_Pin DET6_Pin DET5_Pin
                           DET4_Pin DET3_Pin DET2_Pin DET1_Pin */
  GPIO_InitStruct.Pin = DET8_Pin|DET7_Pin|DET6_Pin|DET5_Pin
                          |DET4_Pin|DET3_Pin|DET2_Pin|DET1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : RTCRST_Pin */
  GPIO_InitStruct.Pin = RTCRST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(RTCRST_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : RTCINT_Pin */
  GPIO_InitStruct.Pin = RTCINT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(RTCINT_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : REL1_Pin REL2_Pin REL3_Pin REL4_Pin
                           REL5_Pin LEDR_Pin LEDB_Pin */
  GPIO_InitStruct.Pin = REL1_Pin|REL2_Pin|REL3_Pin|REL4_Pin
                          |REL5_Pin|LEDR_Pin|LEDB_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : REL6_Pin REL7_Pin REL8_Pin LEDG_Pin */
  GPIO_InitStruct.Pin = REL6_Pin|REL7_Pin|REL8_Pin|LEDG_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : BTNSEL_Pin BTNSET_Pin */
  GPIO_InitStruct.Pin = BTNSEL_Pin|BTNSET_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI0_IRQn);

  HAL_NVIC_SetPriority(EXTI1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI1_IRQn);

  HAL_NVIC_SetPriority(EXTI2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI2_IRQn);

  HAL_NVIC_SetPriority(EXTI3_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI3_IRQn);

  HAL_NVIC_SetPriority(EXTI4_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI4_IRQn);

  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
// обработчик кнопок
void handleButtons(void){
	if( !btn_next ){
		return;
	}

	if( HAL_GetTick() < btn_next ){
		return;
	}

	if( HAL_GPIO_ReadPin(BTNSET_GPIO_Port, BTNSET_Pin) && HAL_GPIO_ReadPin(BTNSEL_GPIO_Port, BTNSEL_Pin) ){
		btn_next = 0;
		return;
	}

	// сработка по долгому нажатию
    if( btn_pushed_long_pin && HAL_GetTick() > btn_long_next ){
		switch( btn_pushed_long_pin ){
		case BTNSET_Pin:
			blinkSysLed(10,50,COLOR_BLUE);
			resetEEPROM();
			break;
		}

    	btn_pushed_long_pin = 0;
    }

    // сработка по нажатию
	if( btn_pushed_pin ){
		btn_pushed_long_pin = btn_pushed_pin;
		switch( btn_pushed_pin ){
		case BTNSEL_Pin:
			mt_selected++;
			if( mt_selected == REL_SIZE ){
				mt_selected = 0;
			}
			break;
		case BTNSET_Pin:
			relay_v = relay_v ^ (1<<mt_selected);
			setRelays();
			break;
		}
		btn_pushed_pin = 0;
	}
}

// сброс правила
void resetRules(void){
	//rules_q = 0;
	for(uint8_t i=0; i<RULES_SIZE; i++){
		rules[i].det = 0;
		rules[i].sig = 0;
		rules[i].state = 0;
	}
}

/* обработчик правил
 * правило - [детекторы, реле, состояние]
 * 1) определяем какие именно детекторы сменили своё состояние после последнего опроса
 * 2) перебираем правила и ищем, в каком правиле встречаются эти детекторы
 * 3) если правило в активном состоянии -> выключаем реле, меняем состояние правила
 * Пример:
 * правило [_11, _100, 0]
 * сработка детектора _1
 * 1) диф.вектор = _11 & _1 = _1
 * 2) найдено правило [0]
 * 3) правило неактивно -> активируем, включаем реле _100
 * сработка детектора _10
 * 1) диф.вектор = _11 & _10 = _10
 * 2) найдено правило [0]
 * 3) правило активно -> деактивируем, выключаем реле _100
 */
void handleRules(){
	uint16_t current_det_v = getDetVector();
	uint16_t det_diff = current_det_v ^ det_v; // вектор смены состояния: 1 - была смена, 0 - не было
	if( !det_diff ){
		return;
	}
	for( uint8_t i=0; i<RULES_SIZE; i++ ){
		if( det_diff & rules[i].det){ // если в i-е правиле есть один из измененных детекторов
			if( rules[i].state){ // если i-е правило уже активно
				relay_v &= ~rules[i].sig; // выключить все реле в правиле
			} else {
				relay_v |= rules[i].sig; // включить все реле в правиле
			}
			rules[i].state = !rules[i].state; // смена состояния реле
		}
	}
	det_v = current_det_v;
	setRelays();
}

// получение вектора детекторов
uint16_t getDetVector(){
	uint16_t state = 0;
	for(uint8_t i=0; i<DET_SIZE; i++){
		if( !HAL_GPIO_ReadPin(dets[i].port, dets[i].pin) ){
			state |= 1<<i;
		} else {
			state &= ~(1<<i);
		}
	}
	return state;
}

// обработчик UART
void handleUART(void){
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

        char strv[64];
        char str[64];

        uint8_t v_collect_idx = 0;
        uint8_t v_collect = 1;
        uint8_t v_end = 0;

        // сборка сообщения
        for( uint8_t i=0; i<FIFO_BUF_SIZE; i++){
            if( v_collect ){
                str[v_collect_idx++] = data[i];
                if( v_collect_idx == FIFO_BUF_SIZE ){
                	v_collect_idx = 0;
                }

                if( data[i] == ' ' ){
                    v_collect = 0;
                } else
                if( data[i] == '\n' ){
                    v_collect = 0;
                    v_end = 1;
                }
            }

            if( !v_collect ){
                v_collect = 1;
                str[v_collect_idx-1] = '\0';
            	strncpy(strv, str+1, v_collect_idx-1);

                char uart_send_buf[128];
            	uint8_t pos;
        		int rel_n, rel_v;

            	switch( str[0] ){
            	// приём состояния реле
            	case 'S':
            		if( sscanf(strv, "%d=%d", &rel_n, &rel_v) == 2){
            			setRelay((uint8_t)rel_n, (uint8_t)rel_v);
            		}
            		break;
            	// задать правило
            	// U=[],[],[]
            	case 'U':
            	    char* ptr = strv + 1;

            	    uint8_t rule_idx = atoi(ptr);

            	    uint16_t rule_det;
            	    uint16_t rule_sig;
            	    uint8_t rule_state;

            	    // детекторы
            	    while( *ptr != '[' ) ptr++;
            	    ptr++; // первая цифра или ]
            	    rule_det = parseList(ptr);

            	    // реле
            	    while( *ptr != '[' ) ptr++;
            	    ptr++; // первая цифра или ]
            	    rule_sig = parseList(ptr);

            	    // инверсия
            	    while( *ptr != ']' ) ptr++;
            	    ptr++; ptr++;
            	    rule_state = atoi(ptr);

            	    rules[rule_idx].det = rule_det;
            	    rules[rule_idx].sig = rule_sig;
            	    rules[rule_idx].state = rule_state;

            	    saveRuleEEPROM(rule_idx);
            		break;
                // список правил
            	case 'Y':
            		pos = 0;
            		uart_send_buf[pos++] = DP_CMD_SEND;
            		uart_send_buf[pos++] = '[';
            		for(uint8_t r=0; r<RULES_SIZE; r++){
                		uart_send_buf[pos++] = '[';
                		uart_send_buf[pos++] = '[';
                		for(uint8_t i=0; i<DET_SIZE; i++){
                			if( rules[r].det & (1<<i) ){
                				pos += sprintf(uart_send_buf+pos,"%d,", i);
                			}
                		}
                		if( rules[i].det ) pos--;
                		uart_send_buf[pos++] = ']';
                		uart_send_buf[pos++] = ',';
                		uart_send_buf[pos++] = '[';

                		for(uint8_t i=0; i<REL_SIZE; i++){
                			if( rules[r].sig & (1<<i) ){
                				pos += sprintf(uart_send_buf+pos,"%d,", i);
                			}
                		}
                		if( rules[r].sig ) pos--;
                		uart_send_buf[pos++] = ']';
                		uart_send_buf[pos++] = ',';

        				pos += sprintf(uart_send_buf+pos,"%d", rules[r].state);
                		uart_send_buf[pos++] = ']';
                		uart_send_buf[pos++] = ',';
            		}
            		uart_send_buf[pos-1] = ']';
            		uart_send_buf[pos++] = '\n';
            		HAL_UART_Transmit(&huart1, (uint8_t*)uart_send_buf, pos, 200);
            		break;
            	// тестирование
            	case 'T':
            		sprintf(uart_send_buf, "OK\n");
            		HAL_UART_Transmit(&huart1, (uint8_t*)uart_send_buf, strlen(uart_send_buf), 200);
            		blinkSysLed(1,200,COLOR_GREEN);
            		break;
            	// состояние реле
            	case 'I':
            		pos = 0;
            		uart_send_buf[pos++] = DP_CMD_SEND;
            		uart_send_buf[pos++] = '[';
            		uart_send_buf[pos++] = '[';

            		uint16_t det_v = getDetVector();
            		for(uint8_t i=0; i<DET_SIZE; i++){
            			if( det_v & (1<<i) ){
            				pos += sprintf(uart_send_buf+pos,"%d,", i);
            			}
            		}
            		if( det_v ) pos--;
            		uart_send_buf[pos++] = ']';
            		uart_send_buf[pos++] = ',';
            		uart_send_buf[pos++] = '[';

            		for(uint8_t i=0; i<REL_SIZE; i++){
            			if( relay_v & (1<<i) ){
            				pos += sprintf(uart_send_buf+pos,"%d,", i);
            			}
            		}
            		if( relay_v ) pos--;
            		uart_send_buf[pos++] = ']';
            		uart_send_buf[pos++] = ']';
            		uart_send_buf[pos++] = '\n';

            		HAL_UART_Transmit(&huart1, (uint8_t*)uart_send_buf, pos, 200);
            		blinkSysLed(1,200,COLOR_GREEN);
            		break;
            	// сброс
            	case 'R':
            		sprintf(uart_send_buf, "OK\n");
            		HAL_UART_Transmit(&huart1, (uint8_t*)uart_send_buf, strlen(uart_send_buf), 200);
            		NVIC_SystemReset();
            		break;
            	// версия
            	case 'V':
            		sprintf(uart_send_buf, "%d\n", VERSION);
            		HAL_UART_Transmit(&huart1, (uint8_t*)uart_send_buf, strlen(uart_send_buf), 200);
            		break;
            	}

                v_collect_idx = 0;
                if(v_end) break;
            }
        }
	}
}

// изменение состояния n-го реле
void setRelay(uint8_t n, uint8_t v){
	if( n >= REL_SIZE ){
		return;
	}
	if( v ){
		relay_v |= 1<<n;
	} else {
		relay_v &= ~(1<<n);
	}
	//blinkSysLed(1,200,COLOR_GREEN);
	setRelays();
}

// включение реле, отмеченных битами в векторе relay_v
void setRelays(void){
	#ifdef DEBUG
	printfUART("Set relays %d\n", relay_v);
	#endif
	for(uint8_t i=0; i<REL_SIZE; i++){
		HAL_GPIO_WritePin(sigs[i].port, sigs[i].pin, !!(relay_v & 1<<i));
	}
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim){
    if (htim->Instance == htim3.Instance){
    	//led_counter--;
    	if(!led_counter){
    		HAL_TIM_Base_Stop_IT(htim);
    	}
    	toggleSysLed(led_color);
    }
}
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin){
	if( GPIO_Pin==BTNSET_Pin || GPIO_Pin==BTNSEL_Pin ){
		if( !btn_next ){
			btn_pushed_pin = GPIO_Pin;
			btn_next = HAL_GetTick() + BUTTON_TO;
	        btn_long_next = HAL_GetTick() + BUTTON_LONG_TO;
		}
		__NOP();
	} else
	/*if(GPIO_Pin==BTNSET_Pin) {
		if(!btn_delay){
			HAL_TIM_Base_Start_IT(&htim4);
			btn_delay = 1;
			btnset_pressed = 1;
		}
	} else if(GPIO_Pin==BTNSEL_Pin) {
		if(!btn_delay){
			HAL_TIM_Base_Start_IT(&htim4);
			btn_delay = 1;
			btnsel_pressed = 1;
		}
	} else*/ { // detectors interrupt
		det_ready = 1;
		//__NOP();
	}
}
/*
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  UNUSED(huart);

  uart_ready = 1;
  HAL_UART_Receive_IT(&huart1, (uint8_t *)uart_buffer, BUFF_SIZE);
}
*/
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

  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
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
     tex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
