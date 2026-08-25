/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define VERSION 0.1

#define ALARM_BEEP_NUMBER 10
#define DEBOUNCE_PERIOD 200
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim14;
TIM_HandleTypeDef htim16;
TIM_HandleTypeDef htim17;

/* USER CODE BEGIN PV */

long update_timer=0;
long seconds = 0;
uint8_t minutes = 0;
uint8_t hours = 0;
uint8_t alarm_minutes = 0;
uint8_t alarm_hours = 0;
uint8_t alarm = 0;
uint8_t brightness = 0;

uint8_t new_hours = 0;
uint8_t new_minutes = 0;
uint8_t new_alarm_minutes = 0;
uint8_t new_alarm_hours = 0;
uint8_t new_alarm = 0;

//volatile uint8_t sound_state = 0;
volatile uint8_t alarm_beep_sequence_active = 0;
volatile uint8_t alarm_beep_counter = 0;
volatile uint8_t alarm_sound_active = 0;

static uint8_t dp_on = 0;	// флаг секундной точки

enum display_mode {
    MODE_IDLE,
    MODE_SET_HOURS,
    MODE_SET_MINUTES,
    MODE_SET_ALARM_HOURS,
    MODE_SET_ALARM_MINUTES,
    MODE_SET_ALARM,
    MODE_SET_BRIGHTNESS,
	MODE_COUNT
};
enum display_mode mode = MODE_IDLE;

GPIO_TypeDef* LampPorts[] = {
		DIG_1_GPIO_Port,
		DIG_2_GPIO_Port,
		DIG_3_GPIO_Port,
		DIG_4_GPIO_Port
};

uint16_t LampPins[]  = {
		DIG_1_Pin,
		DIG_2_Pin,
		DIG_3_Pin,
		DIG_4_Pin
};

//*
uint8_t Digits[11][8] = {					// таблица состояний на входах регистра для зажигания той или иной цифры
//  DP A F B G C D E
	{0,1,1,1,0,1,1,1}, // 0
    {0,0,0,1,0,1,0,0}, // 1
    {0,1,0,1,1,0,1,1}, // 2
    {0,1,0,1,1,1,1,0}, // 3
    {0,0,1,1,1,1,0,0}, // 4
    {0,1,1,0,1,1,1,0}, // 5
    {0,1,1,0,1,1,1,1}, // 6
    {0,1,0,1,0,1,0,0}, // 7
    {0,1,1,1,1,1,1,1}, // 8
    {0,1,1,1,1,1,1,0}, // 9
    {0,1,1,0,1,0,0,1}  // F
};
//*/


uint8_t display_Digits[4];
uint16_t current_digit = 0;

// Флаги однократного нажатия
static volatile uint8_t btn_1_pressed = 0;
static volatile uint8_t btn_2_pressed = 0;

uint32_t debounce_timer_1 = 0;
uint32_t debounce_timer_2 = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM14_Init(void);
static void MX_TIM16_Init(void);
static void MX_TIM17_Init(void);
/* USER CODE BEGIN PFP */
void reg_write(uint8_t value);
void delay_us(uint32_t us);
void time_tick(void);
void lamps_tick(void);
void numberToDigits(int num, uint8_t digits[4]);

void beep(uint16_t time_ms);
void sound(uint8_t state);
void alarmSequence(void);
void alarmBeep(void);
HAL_StatusTypeDef TIM16_Start_OneShot_Base(uint16_t time_ms);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_TIM14_Init();
  MX_TIM16_Init();
  MX_TIM17_Init();
  /* USER CODE BEGIN 2 */

  beep(500);

  for (int d=0; d<(sizeof(LampPins)/2); d++) {
	  HAL_GPIO_WritePin(LampPorts[d], LampPins[d], SET);
  }

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  time_tick();

	  if( btn_1_pressed ){
		  btn_1_pressed = 0;
		  beep(50);

		  alarm_beep_sequence_active = 0; // принудительное отключение звонка

		  mode++;
		  if (mode==MODE_SET_HOURS) {
			  new_hours = hours;
			  new_minutes = minutes;
			  new_alarm_hours = alarm_hours;
			  new_alarm_minutes = alarm_minutes;
			  new_alarm_hours = alarm_hours;
	          new_alarm = alarm;
		  }
	      if( mode == MODE_COUNT ){
	    	  hours = new_hours;
	          seconds = ((long)new_hours*60*60)+((long)new_minutes*60) + seconds%60;
	          alarm_hours = new_alarm_hours;
	          alarm_minutes = new_alarm_minutes;
	          alarm = new_alarm;
	    	  mode = MODE_IDLE;
	    	  continue;
	      }
	    }

	  if( btn_2_pressed ){
		  btn_2_pressed = 0;
		  beep(50);

		  alarm_beep_sequence_active = 0; // принудительное отключение звонка

		  if (mode==MODE_SET_HOURS) {
	        new_hours++;
	        if (new_hours>23) new_hours=0;
	      }
	      else if (mode==MODE_SET_MINUTES) {
	        new_minutes++;
	        if (new_minutes>59) new_minutes=0;
	      }
	      if (mode==MODE_SET_ALARM_HOURS) {
	        new_alarm_hours++;
	        if (new_alarm_hours>23) new_alarm_hours=0;
	      }
	      else if (mode==MODE_SET_ALARM_MINUTES) {
	        new_alarm_minutes++;
	        if (new_alarm_minutes>59) new_alarm_minutes=0;
	      }
	      else if (mode==MODE_SET_ALARM) {
	        new_alarm = !new_alarm;
	      }
	      else if (mode==MODE_SET_BRIGHTNESS) {
	        brightness++;
	        if (brightness>9) brightness=0;
	      }
	  }

	  lamps_tick();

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
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL2;
  RCC_OscInitStruct.PLL.PREDIV = RCC_PREDIV_DIV1;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM14 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM14_Init(void)
{

  /* USER CODE BEGIN TIM14_Init 0 */

  /* USER CODE END TIM14_Init 0 */

  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM14_Init 1 */

  /* USER CODE END TIM14_Init 1 */
  htim14.Instance = TIM14;
  htim14.Init.Prescaler = 45-1;
  htim14.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim14.Init.Period = 400-1;
  htim14.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim14.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim14) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim14) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 200-1;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim14, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM14_Init 2 */

  /* USER CODE END TIM14_Init 2 */
  HAL_TIM_MspPostInit(&htim14);

}

/**
  * @brief TIM16 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM16_Init(void)
{

  /* USER CODE BEGIN TIM16_Init 0 */

  /* USER CODE END TIM16_Init 0 */

  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM16_Init 1 */

  /* USER CODE END TIM16_Init 1 */
  htim16.Instance = TIM16;
  htim16.Init.Prescaler = 8000-1;
  htim16.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim16.Init.Period = 100-1;
  htim16.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim16.Init.RepetitionCounter = 0;
  htim16.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim16) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_OC_Init(&htim16) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_TIMING;
  sConfigOC.Pulse = 50-1;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_OC_ConfigChannel(&htim16, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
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
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim16, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM16_Init 2 */

  /* USER CODE END TIM16_Init 2 */

}

/**
  * @brief TIM17 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM17_Init(void)
{

  /* USER CODE BEGIN TIM17_Init 0 */

  /* USER CODE END TIM17_Init 0 */

  /* USER CODE BEGIN TIM17_Init 1 */

  /* USER CODE END TIM17_Init 1 */
  htim17.Instance = TIM17;
  htim17.Init.Prescaler = 8-1;
  htim17.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim17.Init.Period = 65535;
  htim17.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim17.Init.RepetitionCounter = 0;
  htim17.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim17) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_OnePulse_Init(&htim17, TIM_OPMODE_SINGLE) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM17_Init 2 */

  /* USER CODE END TIM17_Init 2 */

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
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, REG_LATCH_Pin|REG_CLK_Pin|DIG_4_Pin|DIG_3_Pin
                          |DIG_2_Pin|REG_DATA_Pin|DIG_1_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : REG_LATCH_Pin REG_CLK_Pin DIG_4_Pin DIG_3_Pin
                           DIG_2_Pin REG_DATA_Pin DIG_1_Pin */
  GPIO_InitStruct.Pin = REG_LATCH_Pin|REG_CLK_Pin|DIG_4_Pin|DIG_3_Pin
                          |DIG_2_Pin|REG_DATA_Pin|DIG_1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : BTN_1_Pin BTN_2_Pin */
  GPIO_InitStruct.Pin = BTN_1_Pin|BTN_2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI2_3_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI2_3_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

void time_tick(void){
	if (HAL_GetTick() - update_timer >= 1000) {
		update_timer = HAL_GetTick();     // сброс таймера
		seconds++;

		dp_on = !dp_on; // флаг секундной точки

		minutes = (long)(seconds%3600)/60;
		hours = seconds/3600;
		if (seconds>=86400) seconds=0;

		numberToDigits(hours*100+minutes, display_Digits);

		if( alarm && hours == alarm_hours && minutes == alarm_minutes && seconds % 60 == 0 ){
			alarmSequence();
		}
	}
}

void reg_write(uint8_t value){
	HAL_GPIO_WritePin(REG_LATCH_GPIO_Port, REG_LATCH_Pin, RESET);

	for (int j = sizeof(Digits[value]); j >= 0 ; j--) {
		//выбираем, мигать двоеточием или отображаем сегмент как предусмотрено
		if ((dp_on)&&(j==0)){
			HAL_GPIO_WritePin(REG_DATA_GPIO_Port, REG_DATA_Pin, SET);
		} else HAL_GPIO_WritePin(REG_DATA_GPIO_Port, REG_DATA_Pin, Digits[value][j]);

		delay_us(5);
		HAL_GPIO_WritePin(REG_CLK_GPIO_Port, REG_CLK_Pin, SET);
		delay_us(5);
		HAL_GPIO_WritePin(REG_CLK_GPIO_Port, REG_CLK_Pin, RESET);
	}

	HAL_GPIO_WritePin(REG_LATCH_GPIO_Port, REG_LATCH_Pin, SET);
}

void delay_us(uint32_t us) {
    if (us == 0) return;
    if (us > 0xFFFF) us = 0xFFFF; // Максимум ~65 мс при 1 мкс/тик

    TIM17->CNT = 0;
    TIM17->ARR = us - 1; // ARR = N-1 для N тиков
    TIM17->SR = 0;       // Сбросить флаги
    TIM17->CR1 |= TIM_CR1_CEN; // Запустить таймер

    while (!(TIM17->SR & TIM_SR_UIF)); // Ждать флаг обновления
    TIM17->CR1 &= ~TIM_CR1_CEN;        // Остановить таймер
}

void numberToDigits(int num, uint8_t digits[4]) {
    digits[0] = num / 1000;           // тысячи
    digits[1] = (num % 1000) / 100;   // сотни
    digits[2] = (num % 100) / 10;     // десятки
    digits[3] = num % 10;             // единицы
}

void functionToDigits(int num, uint8_t digits[4]) {
    digits[0] = 10;    // символ F
    digits[1] = num;   // номер функции
}

//Переключаем индикаторы
void lamps_tick(void){
  for (int d=0; d<(sizeof(LampPins)/2); d++) HAL_GPIO_WritePin(LampPorts[d], LampPins[d], SET);
  switch (mode){

    // Работают все 4 индикатора (0..3)
    case MODE_IDLE:
        reg_write(display_Digits[current_digit]);
        HAL_GPIO_WritePin(LampPorts[current_digit], LampPins[current_digit], RESET);

        break;

    case MODE_SET_HOURS:
    	numberToDigits(new_hours*100, display_Digits);
    	if ((current_digit==0)||(current_digit==1)) {
    		reg_write(display_Digits[current_digit]);
    		HAL_GPIO_WritePin(LampPorts[current_digit], LampPins[current_digit], RESET);
    	}

    	break;

    case MODE_SET_MINUTES:
    	numberToDigits(new_minutes, display_Digits);
    	if ((current_digit==2)||(current_digit==3)) {
    		reg_write(display_Digits[current_digit]);
    		HAL_GPIO_WritePin(LampPorts[current_digit], LampPins[current_digit], RESET);
    	}

    	break;

    case MODE_SET_ALARM_HOURS:
    	numberToDigits(new_alarm_hours*100, display_Digits);
    	if ((current_digit==0)||(current_digit==1)) {
    		reg_write(display_Digits[current_digit]);
        	HAL_GPIO_WritePin(LampPorts[current_digit], LampPins[current_digit], RESET);
    	}

    	break;

    case MODE_SET_ALARM_MINUTES:
    	numberToDigits(new_alarm_minutes, display_Digits);
    	if ((current_digit==2)||(current_digit==3)) {
    		reg_write(display_Digits[current_digit]);
    		HAL_GPIO_WritePin(LampPorts[current_digit], LampPins[current_digit], RESET);
    	}

    	break;

    case MODE_SET_ALARM:
    	numberToDigits(new_alarm, display_Digits);
    	functionToDigits(1, display_Digits);

    	reg_write(display_Digits[current_digit]);
    	HAL_GPIO_WritePin(LampPorts[current_digit], LampPins[current_digit], RESET);

    	break;

    case MODE_SET_BRIGHTNESS:
    	numberToDigits(brightness+1, display_Digits);
    	functionToDigits(2, display_Digits);

    	reg_write(display_Digits[current_digit]);
    	HAL_GPIO_WritePin(LampPorts[current_digit], LampPins[current_digit], RESET);

    	break;

    /*default:
    	mode = MODE_IDLE;
    	break;*/
  }
  delay_us(brightness*50);
  current_digit++;                        // выбираем для включения следующий индикатор
  if (current_digit>3) current_digit=0;   // сбрасываем счетчик при переполнении
  HAL_GPIO_WritePin(LampPorts[current_digit], LampPins[current_digit], SET);
}

void beep(uint16_t time_ms){
	sound(1);
	TIM16_Start_OneShot_Base(time_ms);
}

void sound(uint8_t state){
    if(state) {
        __HAL_TIM_SET_COMPARE(&htim14, TIM_CHANNEL_1, 200-1);  // 50% скважность
        HAL_TIM_PWM_Start(&htim14, TIM_CHANNEL_1);
    } else {
        HAL_TIM_PWM_Stop(&htim14, TIM_CHANNEL_1);
    }
}

void alarmSequence(void){
    if( alarm_beep_sequence_active ){
        return;
    }

    alarm_beep_sequence_active = 1;
    alarm_beep_counter = 0;

    alarmBeep();
}

void alarmBeep(void){
    alarm_sound_active = 1;
    sound(1);

    TIM16_Start_OneShot_Base(500);
}

HAL_StatusTypeDef TIM16_Start_OneShot_Base(uint16_t time_ms) {
    if (time_ms < 10 || time_ms > 500)
        return HAL_ERROR;

    HAL_TIM_Base_Stop_IT(&htim16);
    __HAL_TIM_SET_AUTORELOAD(&htim16, time_ms - 1);
    __HAL_TIM_SET_COUNTER(&htim16, 0);

    return HAL_TIM_Base_Start_IT(&htim16);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if(htim->Instance == TIM16) {
    	HAL_TIM_Base_Stop_IT(&htim16);
    	if( alarm_beep_sequence_active ){
    		if( alarm_sound_active ){
				sound(0);
				alarm_sound_active = 0;
				alarm_beep_counter++;

				if (alarm_beep_counter < 5) {
					//HAL_TIM_Base_Stop_IT(&htim16);
					__HAL_TIM_SET_AUTORELOAD(&htim16, 500 - 1);  // 500 мс пауза
					__HAL_TIM_SET_COUNTER(&htim16, 0);
					HAL_TIM_Base_Start_IT(&htim16);
					// ВНИМАНИЕ: В этом случае колбэк будет вызван снова через 500 мс
					// Нужно различать: звук закончился или пауза закончилась
				} else {
					// Все 5 отсчетов выполнены
					alarm_beep_sequence_active = 0;
				}
    		} else {
    			alarmBeep();
    		}
    	} else {
    		sound(0);
    	}
    }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin){
	if(GPIO_Pin==BTN_1_Pin) {
		if(( HAL_GetTick() > debounce_timer_1 + DEBOUNCE_PERIOD) && ( !btn_1_pressed)){
			btn_1_pressed = 1;
			debounce_timer_1 = HAL_GetTick();
		}
	} else if(GPIO_Pin==BTN_2_Pin) {
		if(( HAL_GetTick() > debounce_timer_2 + DEBOUNCE_PERIOD) && ( !btn_2_pressed)){
			btn_2_pressed = 1;
			debounce_timer_2 = HAL_GetTick();
		}
	} else{
		__NOP();
	}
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
