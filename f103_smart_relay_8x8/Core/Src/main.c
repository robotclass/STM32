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
#include "uart_crc.h"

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
	uint8_t state; // reserved for old default initializers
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


//uint8_t uart_buffer[BUFF_SIZE];
//uint8_t uart_packet[5];

// SYSTEM
uint8_t system_state = STATE_IDLE;
uint16_t relay_v = 0; // last relay vector

static volatile uint8_t sampling, stableInputs, pendingEdges;
static uint8_t stableCount[DET_SIZE];
#define FILTER_MS 40U
// обслуживание
uint8_t mt_selected = 0; // текущее выбранное реле

//volatile uint8_t uart_ready = 0; // is uart interrupt triggered
//uint8_t uart_reading = 0; // is uart start reading packet

volatile uint16_t btn_pushed_pin = 0;
volatile uint16_t btn_pushed_long_pin = 0;
volatile uint32_t btn_next = 0;
volatile uint32_t btn_long_next = 0;

static uint32_t ledTick;
static uint8_t ledPulse;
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

void handleButtons(void);
//void addRule(uint8_t det, uint16_t sig);

void handleRules(void);

//uint8_t collectPacket();
void handleUART(void);

void setRelays(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* UART producer runs in the DMA/USART interrupt; the main loop takes lines
 * under a short critical section. Oversized input is discarded to newline. */
static volatile uint32_t uart_rx_overflows = 0;
static volatile uint32_t uart_rx_errors = 0;
static volatile uint8_t uart_rx_discard = 0;
static volatile uint8_t uart_rx_restart = 0;

static void uartPushByte(uint8_t value)
{
    if (uart_rx_discard) {
        if (value == '\n') uart_rx_discard = 0;
        return;
    }
    if (value==0) { fifo_count=0; uart_rx_discard=1; return; }
    if (fifo_count >= FIFO_BUF_SIZE) {
        fifo_count = 0;
        uart_rx_overflows++;
        uart_rx_discard = value != '\n';
        return;
    }
    fifo_buf[fifo_count++] = value;
}

static uint8_t uartReadLine(uint8_t *line)
{
    uint16_t length = 0;
    uint32_t interrupt_state = __get_PRIMASK();
    __disable_irq();
    while (length < fifo_count && fifo_buf[length] != '\n') length++;
    if (length == fifo_count) {
        __set_PRIMASK(interrupt_state);
        return 0;
    }
    length++;
    if (length >= FIFO_BUF_SIZE) {
        memmove(fifo_buf, fifo_buf + length, fifo_count - length);
        fifo_count -= length;
        uart_rx_overflows++;
        __set_PRIMASK(interrupt_state);
        return 0;
    }
    memcpy(line, fifo_buf, length);
    line[length] = '\0';
    memmove(fifo_buf, fifo_buf + length, fifo_count - length);
    fifo_count -= length;
    __set_PRIMASK(interrupt_state);
    return linkDecode(line,length);
}

static void uartRecoverReceive(void)
{
    if (!uart_rx_restart) return;
    HAL_UART_AbortReceive(&huart1);
    uint32_t interrupt_state = __get_PRIMASK();
    __disable_irq();
    fifo_count = 0;
    dma_count = 0;
    uart_rx_discard = 0;
    uart_rx_restart = 0;
    __set_PRIMASK(interrupt_state);
    __HAL_UART_CLEAR_OREFLAG(&huart1);
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart1, dma_buf, DMA_BUF_SIZE) != HAL_OK)
        uart_rx_restart = 1;
}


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
static void pulseGreen(void){
    ledTick=HAL_GetTick();
    ledPulse=1;
    setSysLed(COLOR_GREEN,1);
}
static void serviceLed(void){
    uint32_t elapsed=HAL_GetTick()-ledTick;
    if(system_state==STATE_MAINTENANCE){
        if(elapsed>=100){toggleSysLed(COLOR_PURPLE); ledTick=HAL_GetTick();}
    } else if(ledPulse && elapsed>=100){
        setSysLed(COLOR_GREEN,0);
        ledPulse=0;
    }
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

// Two independent banks. Legacy addresses 0..61 are never accessed.
// Page 0 commits a generation after three verified data pages.
#define BANK_A 64U
#define BANK_B 96U
#define IO_MS 20U
static uint8_t activeBank, generation, storageReady;
static int readBytes(uint8_t addr,uint8_t *buf,uint8_t len){
    for(unsigned i=0;i<3;i++){
        if(HAL_I2C_Mem_Read(&hi2c1,EEPROM_I2C_ADDRESS,addr,I2C_MEMADD_SIZE_8BIT,
                            buf,len,IO_MS)==HAL_OK) return 1;
        HAL_Delay(1);
    }
    return 0;
}
static int writePage(uint8_t addr,uint8_t *buf){
    uint8_t check[8];
    if(HAL_I2C_Mem_Write(&hi2c1,EEPROM_I2C_ADDRESS,addr,I2C_MEMADD_SIZE_8BIT,
                         buf,8,IO_MS)!=HAL_OK) return 0;
    for(unsigned i=0;i<12;i++){
        HAL_Delay(1);
        if(HAL_I2C_IsDeviceReady(&hi2c1,EEPROM_I2C_ADDRESS,1,5)==HAL_OK)
            return readBytes(addr,check,8) && !memcmp(check,buf,8);
    }
    return 0;
}
static int validBank(uint8_t *b){
    if(memcmp(b,"RLY2",4) || b[5]!=RULES_SIZE || b[7]!=crc8(b,7) ||
       b[6]!=crc8(b+8,24)) return 0;
    for(unsigned i=0;i<RULES_SIZE;i++){
        uint8_t *r=b+8+3*i;
        if(r[2]!=(uint8_t)(crc8(r,2)^i) || (!r[0])!=(!r[1])) return 0;
    }
    return 1;
}
static int loadEEPROM(void){
    uint8_t a[32],b[32];
    int ra=readBytes(BANK_A,a,32),rb=readBytes(BANK_B,b,32);
    int va=ra && validBank(a),vb=rb && validBank(b);
    storageReady=ra && rb;
    if(!va && !vb) return 0;
    uint8_t *src=vb && (!va || (uint8_t)(b[4]-a[4])<128) ? b:a;
    activeBank=src==a ? BANK_A:BANK_B;
    generation=src[4];
    for(unsigned i=0;i<RULES_SIZE;i++){
        rules[i].det=src[8+i*3];
        rules[i].sig=src[9+i*3];
    }
    return 1;
}
static int saveRules(const struct Rule *next){
    if(!storageReady) return 0;
    uint8_t addr=activeBank==BANK_A ? BANK_B:BANK_A;
    uint8_t b[32]={'R','L','Y','2',(uint8_t)(generation+1),RULES_SIZE};
    uint8_t check[32],invalid[8]={0};
    for(unsigned i=0;i<RULES_SIZE;i++){
        uint8_t *r=b+8+i*3;
        r[0]=next[i].det;
        r[1]=next[i].sig;
        r[2]=crc8(r,2)^i;
    }
    b[6]=crc8(b+8,24);
    b[7]=crc8(b,7);
    if(!writePage(addr,invalid)) return 0;
    for(unsigned i=8;i<32;i+=8)
        if(!writePage(addr+i,b+i)) return 0;
    if(!writePage(addr,b) || !readBytes(addr,check,32) || memcmp(check,b,32)) return 0;
    activeBank=addr;
    generation=b[4];
    memcpy(rules,next,sizeof rules);
    setSysLed(COLOR_RED,0);
    return 1;
}
void resetEEPROM(void){
    const struct Rule defaults[RULES_SIZE]=DEFAULT_RULES;
    if(saveRules(defaults)) NVIC_SystemReset();
    else setSysLed(COLOR_RED,1);
}
static void startWatchdog(void){
    IWDG->KR=0xCCCC;
    IWDG->KR=0x5555;
    IWDG->PR=4; // LSI / 64
    IWDG->RLR=1562;
    while(IWDG->SR) {}
    IWDG->KR=0xAAAA;
}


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
  startWatchdog();
  if(!loadEEPROM() || !storageReady) setSysLed(COLOR_RED,1);
  sampling=1;
  if(!HAL_GPIO_ReadPin(BTNSET_GPIO_Port,BTNSET_Pin)){
      system_state=STATE_MAINTENANCE;
      while(!HAL_GPIO_ReadPin(BTNSET_GPIO_Port,BTNSET_Pin)){
          serviceLed();
          IWDG->KR=0xAAAA;
      }
      btn_next=btn_pushed_pin=btn_pushed_long_pin=0;
  } else {
      // Start with outputs off, apply parity of qualified inputs once.
      HAL_Delay(FILTER_MS+2);
      handleRules();
      if(HAL_UARTEx_ReceiveToIdle_DMA(&huart1,dma_buf,DMA_BUF_SIZE)!=HAL_OK)
          uart_rx_restart=1;
  }
  /* USER CODE END 2 */
  /* USER CODE BEGIN WHILE */
  while(1){
    /* USER CODE END WHILE */
    /* USER CODE BEGIN 3 */
    serviceLed();
    if(system_state==STATE_MAINTENANCE) handleButtons();
    else {
        handleRules();
        handleUART();
    }
    IWDG->KR=0xAAAA;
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
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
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

	if( (int32_t)(HAL_GetTick()-btn_next)<0 ){
		return;
	}

	if( HAL_GPIO_ReadPin(BTNSET_GPIO_Port, BTNSET_Pin) && HAL_GPIO_ReadPin(BTNSEL_GPIO_Port, BTNSEL_Pin) ){
		btn_next = 0;
		return;
	}

	// сработка по долгому нажатию
    if( btn_pushed_long_pin && (int32_t)(HAL_GetTick()-btn_long_next)>=0 ){
		switch( btn_pushed_long_pin ){
		case BTNSET_Pin:
			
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

// SysTick samples PA7..PA0. Parity preserves the net effect of all
// qualified edges even during I2C writes or blocking serial transfers.
void sampleInputs(void){
    if(!sampling) return;
    uint32_t pins=GPIOA->IDR;
    for(unsigned i=0;i<DET_SIZE;i++){
        uint8_t bit=1U<<i;
        if((!(pins & dets[i].pin)) == !!(stableInputs & bit)) stableCount[i]=0;
        else if(++stableCount[i]>=FILTER_MS){
            stableCount[i]=0;
            stableInputs^=bit;
            pendingEdges^=bit;
        }
    }
}
static uint8_t reportedInputs;
void handleRules(void){
    uint32_t primask=__get_PRIMASK();
    __disable_irq();
    uint8_t edges=pendingEdges;
    pendingEdges=0;
    reportedInputs=stableInputs;
    __set_PRIMASK(primask);
    if(!edges) return;
    for(unsigned i=0;i<RULES_SIZE;i++){
        unsigned changed=edges & rules[i].det;
        while(changed){
            relay_v^=rules[i].sig;
            changed&=changed-1;
        }
    }
    setRelays();
}

static int parseMask(const char **cursor,uint16_t *mask){
    const char *p=*cursor;
    if(*p++!='[') return 0;
    *mask=0;
    if(*p!=']'){
        for(;;){
            if(*p<'0'||*p>'7') return 0;
            *mask|=1U<<(*p++-'0');
            if(*p!=',') break;
            p++;
        }
    }
    if(*p!=']') return 0;
    *cursor=p+1;
    return 1;
}
static int parseRule(const char *p,struct Rule *r){
    if(*p++!=',' || !parseMask(&p,&r->det) ||
       *p++!=',' || !parseMask(&p,&r->sig) || *p++!=',') return 0;
    // Legacy state field is accepted but outputs are the only source of state.
    return (*p=='0'||*p=='1') && !p[1] && ((!r->det)==(!r->sig));
}
static void sendResponse(const char *data,unsigned length){
    static uint8_t frame[384+LINK_OVERHEAD];
    if(!length||data[length-1]!='\n') return;
    unsigned n=linkEncode(frame,sizeof frame,(const uint8_t*)data,length-1);
    if(n) HAL_UART_Transmit(&huart1,frame,n,200);
}
static void processLine(char *line){
    char *end=strchr(line,'\n');
    if(!end) return;
    if(end>line && end[-1]=='\r') end--;
    *end=0;
    if(!*line) return;
    if(*line=='S'){
        uint8_t mask=0,values=0;
        const char *p=line;
        for(;;){
            if(p[0]!='S'||p[1]<'0'||p[1]>'7'||p[2]!='='||
               (p[3]!='0' && p[3]!='1')) return;
            uint8_t bit=1U<<(p[1]-'0');
            mask|=bit;
            if(p[3]=='1') values|=bit;
            else values&=~bit;
            p+=4;
            if(!*p) break;
            if(*p++!=' ') return;
        }
        relay_v=(relay_v & ~mask)|values;
        setRelays();
        return;
    }
    if(*line=='U'){
        if(line[1]!='=' || line[2]<'0' || line[2]>'7') return;
        struct Rule next[RULES_SIZE];
        memcpy(next,rules,sizeof next);
        unsigned i=line[2]-'0';
        if(!parseRule(line+3,&next[i])) return;
        if(activeBank && next[i].det==rules[i].det && next[i].sig==rules[i].sig) return;
        if(!saveRules(next)) setSysLed(COLOR_RED,1);
        return;
    }
    if(line[1]) return;
    char uart_send_buf[384];
    uint16_t pos;
    switch(line[0]){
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
            if( rules[r].det ) pos--;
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

            pos += sprintf(uart_send_buf+pos,"%d", !!rules[r].sig && ((relay_v & rules[r].sig)==rules[r].sig));
            uart_send_buf[pos++] = ']';
            uart_send_buf[pos++] = ',';
        }
        uart_send_buf[pos-1] = ']';
        uart_send_buf[pos++] = '\n';
        sendResponse(uart_send_buf, pos);
        break;
    // тестирование
    case 'T':
        sprintf(uart_send_buf, "OK\n");
        sendResponse(uart_send_buf, strlen(uart_send_buf));
        pulseGreen();
        break;
    // состояние реле
    case 'I':
        pos = 0;
        uart_send_buf[pos++] = DP_CMD_SEND;
        uart_send_buf[pos++] = '[';
        uart_send_buf[pos++] = '[';

        uint16_t det_v = reportedInputs;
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

        sendResponse(uart_send_buf, pos);
        pulseGreen();
        break;
    // сброс
    case 'R':
        sprintf(uart_send_buf, "OK\n");
        sendResponse(uart_send_buf, strlen(uart_send_buf));
        NVIC_SystemReset();
        break;
    // версия
    case 'V':
        sprintf(uart_send_buf, "%s\n", VERSION);
        sendResponse(uart_send_buf, strlen(uart_send_buf));
        break;
    }

}
void handleUART(void){
    static uint8_t data[FIFO_BUF_SIZE];
    uartRecoverReceive();
    if(uartReadLine(data)) processLine((char *)data);
}

// включение реле, отмеченных битами в векторе relay_v
void setRelays(void){
	#if UART_DEBUG_LOG
	printfUART("Set relays %d\n", relay_v);
	#endif
	for(uint8_t i=0; i<REL_SIZE; i++){
		HAL_GPIO_WritePin(sigs[i].port, sigs[i].pin, !!(relay_v & 1<<i));
	}
}


void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin){
	if( GPIO_Pin==BTNSET_Pin || GPIO_Pin==BTNSEL_Pin ){
		if( !btn_next ){
			btn_pushed_pin = GPIO_Pin;
			btn_next = HAL_GetTick() + BUTTON_TO;
	        btn_long_next = HAL_GetTick() + BUTTON_LONG_TO;
		}
    }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart != &huart1 || Size == 0 || Size > DMA_BUF_SIZE) return;
    if (Size < dma_count) {
        for (uint16_t index = dma_count; index < DMA_BUF_SIZE; index++)
            uartPushByte(dma_buf[index]);
        dma_count = 0;
    }
    for (uint16_t index = dma_count; index < Size; index++)
        uartPushByte(dma_buf[index]);
    dma_count = Size;
    /* Circular DMA stays enabled. HT/TC/IDLE advance the same cursor. */
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart1) {
        uart_rx_errors++;
        uart_rx_restart = 1;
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
  __disable_irq();
  NVIC_SystemReset();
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
