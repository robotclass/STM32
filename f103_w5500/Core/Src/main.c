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
#include "dhcp.h"
#include <stdarg.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

#include "socket.h"
//#include "dhcp.h"

#include "defines.h"
#include "uart_crc.h"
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
static _Alignas(4) uint8_t dhcp_buffer[2048];
static uint32_t resetAt;
static uint8_t resetPending,spiFault;
static Config pending;
uint8_t dma_buf[DMA_BUF_SIZE] = {0,};
uint8_t fifo_buf[FIFO_BUF_SIZE] = {0,};
volatile uint16_t fifo_count = 0;
volatile uint16_t dma_count = 0;


// разное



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



void uartHandle(void);
void buttonHandle(void);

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
    if (!value) {fifo_count=0;uart_rx_discard=1;return;}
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


static int due(uint32_t t){return (int32_t)(HAL_GetTick()-t)>=0;}
// One indicator, serviced only from the main loop. Queue startup events
// so a fast DHCP lease does not overwrite the link indication.
static uint8_t signals[6],signalCount,edges,lit,holding,resetDone;
static uint32_t ledNext,holdStart,faultNext;
static void lamp(uint8_t on){
    lit=on;
    HAL_GPIO_WritePin(LED_GPIO_Port,LED_Pin,on?GPIO_PIN_SET:GPIO_PIN_RESET);
}
void ledSignal(uint8_t pulses){
    if(signalCount<sizeof signals) signals[signalCount++]=pulses;
}
void blink(void){
    if(!holding&&!resetDone&&!edges&&!signalCount){
        lamp(1);
        edges=1;
        ledNext=HAL_GetTick()+50;
    }
}
static void ledPoll(void){
    uint32_t now=HAL_GetTick();
    if(resetDone){lamp(1);return;}
    if(holding){lamp(((now-holdStart)/80U)%2U==0);return;}
    if(!due(ledNext) && ledNext-now<=400U) return;
    if(edges){
        lamp(!lit);
        edges--;
        ledNext=now+(edges?100:400);
    }else if(signalCount){
        edges=signals[0]*2-1;
        signalCount--;
        memmove(signals,signals+1,signalCount);
        lamp(1);ledNext=now+100;
    }else if(storageError()&&(due(faultNext)||faultNext-now>3000U)){
        ledSignal(2);faultNext=now+3000;
    }
}
void resetIndicator(void){resetDone=1;lamp(1);}
void restartSoon(void){
    resetPending=1;
    resetAt=HAL_GetTick()+(resetDone?1000U:250U);
}
int sendUART(const uint8_t *data,uint16_t length){
    // Each MQTT/HTTP line becomes an independent frame. A final LF is optional.
    if(!length||length>UART_MAX_PAYLOAD||memchr(data,0,length)) return 0;
    uint8_t frame[UART_MAX_PAYLOAD+LINK_OVERHEAD];
    unsigned start=0;
    for(unsigned i=0;i<=length;i++){
        if(i<length && data[i]!='\n') continue;
        if(i>start){
            unsigned n=linkEncode(frame,sizeof frame,data+start,i-start);
            if(!n) return 0;
            uint32_t timeout=20+n*11000U/huart1.Init.BaudRate;
            if(HAL_UART_Transmit(&huart1,frame,n,timeout)!=HAL_OK) return 0;
        }
        start=i+1;
    }
    return 1;
}
static void watchdogStart(void){
    IWDG->KR=0xCCCC;
    IWDG->KR=0x5555;
    IWDG->PR=5;
    IWDG->RLR=1562;
    while(IWDG->SR){}
    IWDG->KR=0xAAAA;
}

/* USER CODE END 0 */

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
  watchdogStart();
  ledSignal(2);ledPoll();
  if(!configLoad(&config)) config=defaults; // RAM only, never auto-write defaults
  pending=config;
  const uint32_t baud[]={2400,4800,9600,19200,38400,57600,115200};
  huart1.Init.BaudRate=baud[config.baud];
  if(HAL_UART_Init(&huart1)!=HAL_OK || HAL_TIM_Base_Start_IT(&htim1)!=HAL_OK) Error_Handler();
  uart_rx_restart=1;
  uartRecoverReceive();
  if(config.flags&AUTO) networkStart();
  /* USER CODE END 2 */
  /* USER CODE BEGIN WHILE */
  while(1){
    /* USER CODE END WHILE */
    /* USER CODE BEGIN 3 */
    ledPoll();
    if(resetPending){
        if(due(resetAt)) NVIC_SystemReset();
    } else {
        buttonHandle();
        if(!resetPending) uartHandle();
        if(!resetPending) networkPoll();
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
void buttonHandle(void){
    // Require release after boot before accepting a continuous long press.
    static uint8_t armed;
    if(HAL_GPIO_ReadPin(HWRST_GPIO_Port,HWRST_Pin)){
        armed=1;
        if(holding){holding=0;lamp(0);}
    }else if(armed){
        if(!holding){
            holdStart=HAL_GetTick();
            holding=1;
            edges=signalCount=0;
            ledNext=holdStart;
            lamp(1);
        }
        if(HAL_GetTick()-holdStart>=HWRST_TO){
            armed=holding=0;
            lamp(0);
            if(factoryReset()){
                restartSoon();
            }
        }
    }
}
static void reply(const char *msg){sendUART((const uint8_t*)msg,strlen(msg));}
void uartHandle(void){
    uint8_t line[FIFO_BUF_SIZE];
    uartRecoverReceive();
    if(!uartReadLine(line)) return;
    char *end=strchr((char*)line,'\n');
    if(!end || line[0]<0xB0 || line[0]>0xEF) return;
    if(end>(char*)line+1 && end[-1]=='\r') end--;
    *end=0;
    char *arg=(char*)line+1;
    int ok=0;
    switch(line[0]){
    case UART_CMD_INIT: if(!*arg){networkStart();ok=1;} break;
    case UART_CMD_VERSION: if(!*arg) reply("22\n");return;
    case UART_CMD_SEND: ok=mqttSend(arg)>=0;break;
    case UART_CMD_PROXY: ok=httpProxyResponse(arg);break;
    case UART_CMD_EEPROM_SAVE:
    case UART_CMD_EEPROM_RESET:
        if(!*arg && (line[0]==UART_CMD_EEPROM_SAVE?configSave(&pending):factoryReset())){
            ok=1;restartSoon();
        }
        break;
    case UART_CMD_EEPROM_LOAD: ok=!*arg && configLoad(&pending);break;
    case UART_CMD_RESET:if(!*arg){ok=1;restartSoon();}break;
    default:
        if((line[0]==UART_CMD_NET_DHCP||line[0]==UART_CMD_NET_MQTT)&&*arg=='=') arg++;
        ok=configField(&pending,line[0],arg);
    }
    reply(ok?"OK\n":"ERR\n");
}

void W5500_Select(void) {
    HAL_GPIO_WritePin(WCS_GPIO_Port, WCS_Pin, GPIO_PIN_RESET);
}

void W5500_Unselect(void) {
    HAL_GPIO_WritePin(WCS_GPIO_Port, WCS_Pin, GPIO_PIN_SET);
}

void W5500_ReadBuff(uint8_t* buff, uint16_t len) {
    if(HAL_SPI_Receive(&hspi1,buff,len,30)!=HAL_OK){
        spiFault=1;memset(buff,0,len);
    }
}
void W5500_WriteBuff(uint8_t *buff,uint16_t len){
    if(HAL_SPI_Transmit(&hspi1,buff,len,30)!=HAL_OK) spiFault=1;
}
uint8_t W5500_ReadByte(void){uint8_t b;W5500_ReadBuff(&b,1);return b;}
void W5500_WriteByte(uint8_t b){W5500_WriteBuff(&b,1);}

static enum {OFF,RESET_LOW,BOOT,LINK,DHCP_WAIT,LEASE,ONLINE} phase;
static uint32_t nextStep,linkCheck,leaseStart,leaseWait;
static uint8_t leaseStep,badSamples,resetStage,healthySamples;
static uint32_t lastReset;
static wiz_NetInfo expectedNet;
static int assigned,conflict;
static void onLease(void){assigned=1;}
static void onConflict(void){conflict=1;}
static void resetChip(unsigned delay){
    mqttStop();httpStop();
    W5500_Unselect();
    HAL_GPIO_WritePin(WRST_GPIO_Port,WRST_Pin,GPIO_PIN_RESET);
    lastReset=HAL_GetTick();
    nextStep=lastReset+delay;
    badSamples=healthySamples=0;
    phase=RESET_LOW;
}
void networkStart(void){
    if(phase!=OFF) return;
    reg_wizchip_cs_cbfunc(W5500_Select,W5500_Unselect);
    reg_wizchip_spi_cbfunc(W5500_ReadByte,W5500_WriteByte);
    reg_wizchip_spiburst_cbfunc(W5500_ReadBuff,W5500_WriteBuff);
    resetChip(5);
}
static void applyAddress(void){
    wiz_NetInfo info={0};
    memcpy(info.mac,config.mac,6);
    if(config.flags&DHCP_ENABLED){
        getIPfromDHCP(info.ip);getGWfromDHCP(info.gw);getSNfromDHCP(info.sn);
        info.dhcp=NETINFO_DHCP;
    }else{
        memcpy(info.ip,config.ip,4);memcpy(info.gw,config.gateway,4);memcpy(info.sn,config.mask,4);
        info.dhcp=NETINFO_STATIC;
    }
    expectedNet=info;
    wizchip_setnetinfo(&info);
    leaseStep=0;
    phase=ONLINE;
    ledSignal(2);
}
static void stopServices(void){
    mqttStop();
    httpStop();
    close(HTTP_SOCKET);
    close(SOCKET_MQTT);
}
static void waitForLease(void){
    if(phase==ONLINE) stopServices();
    DHCP_stop();
    uint8_t zero[4]={0};
    setSIPR(zero);
    leaseStart=HAL_GetTick();
    leaseWait=retryDelay(&leaseStep);
    phase=DHCP_WAIT;
}
static void beginLease(void){
    assigned=conflict=0;
    DHCP_init(DHCP_SOCKET,dhcp_buffer);
    reg_dhcp_cbfunc(onLease,onLease,onConflict);
    phase=LEASE;
    leaseStart=HAL_GetTick();
}
// Only local SPI/register failures count. No external server is probed.
static int registersOK(void){
    uint8_t mac[6],ip[4],mask[4],gw[4];
    int priorFault=spiFault;
    spiFault=0;
    if(getVERSIONR()!=4) return 0;
    if(phase!=BOOT){
        getSHAR(mac);
        if(memcmp(mac,config.mac,6)) return 0;
    }
    if(phase==ONLINE){
        getSIPR(ip);getSUBR(mask);getGAR(gw);
        if(memcmp(ip,expectedNet.ip,4)||memcmp(mask,expectedNet.sn,4)||
           memcmp(gw,expectedNet.gw,4)) return 0;
        // Closed/connecting sockets are normal. A wrong hardware mode is not.
        if(getSn_SR(HTTP_SOCKET)!=SOCK_CLOSED &&
           (getSn_MR(HTTP_SOCKET)&15)!=Sn_MR_TCP) return 0;
        if((config.flags&MQTT_ENABLED)&&getSn_SR(SOCKET_MQTT)!=SOCK_CLOSED &&
           (getSn_MR(SOCKET_MQTT)&15)!=Sn_MR_TCP) return 0;
    }
    return !priorFault&&!spiFault;
}
static void badChipSample(void){
    healthySamples=0;
    if(badSamples<5) badSamples++;
    uint32_t gap=resetStage?300000U:60000U;
    if(badSamples==5 && HAL_GetTick()-lastReset>=gap){
        resetStage=1;
        resetChip(5);
    }
}
void networkPoll(void){
    uint32_t now=HAL_GetTick();
    if(phase==OFF) return;
    if(phase==RESET_LOW){
        if(!due(nextStep)) return;
        spiFault=0;
        HAL_GPIO_WritePin(WRST_GPIO_Port,WRST_Pin,GPIO_PIN_SET);
        phase=BOOT;
        linkCheck=now+150;
        return;
    }
    if(due(linkCheck)){
        linkCheck=now+1000U;
        if(!registersOK()){badChipSample();return;}
        if(phase==BOOT){
            uint8_t sizes[8]={2,2,2,2,2,2,2,2};
            if(wizchip_init(sizes,sizes)!=0){badChipSample();return;}
            setSHAR(config.mac);
            if(spiFault){badChipSample();return;}
            phase=LINK;
        }
        int link=wizphy_getphylink();
        if(spiFault||link<0){badChipSample();return;}
        badSamples=0;
        if(healthySamples<60 && ++healthySamples==60) resetStage=0;
        if(link!=1){
            if(phase==ONLINE) stopServices();
            if(phase!=LINK && (config.flags&DHCP_ENABLED)) DHCP_stop();
            phase=LINK;
            return;
        }
        if(phase==LINK){
            ledSignal(1);
            if(!(config.flags&DHCP_ENABLED)) applyAddress();
            else if(leaseWait && now-leaseStart<leaseWait) phase=DHCP_WAIT;
            else beginLease();
            return;
        }
    }
    if(badSamples||spiFault||phase==BOOT||phase==LINK) return;
    if(phase==DHCP_WAIT){
        if(now-leaseStart>=leaseWait) beginLease();
        return;
    }
    if(config.flags&DHCP_ENABLED){
        int status=DHCP_run();
        if(spiFault) return;
        if(assigned||status==DHCP_IP_CHANGED){
            if(phase==ONLINE) stopServices();
            assigned=0;
            leaseWait=0;
            applyAddress();
        }else if(conflict||status==DHCP_FAILED||status==DHCP_STOPPED||
                 (phase==LEASE&&now-leaseStart>=8000U)){
            // Bound each discovery round before the library retries internally.
            waitForLease();
            return;
        }
    }
    if(phase==ONLINE){
        httpPoll();
        if((config.flags&MQTT_ENABLED)&&!resetPending&&!spiFault) mqttPoll();
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM1) {
        DHCP_time_handler();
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
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  NVIC_SystemReset();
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
