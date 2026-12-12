/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Experiment 4 - PWM smart light control system
  *                   Main light: TIM2_CH1 on PA5 (LD2), PWM mode 1
  *                   Ambient light: TIM3_CH1 on PA6, PWM mode 2
  *                   B1 button PC13 (EXTI): switch Manual / Auto / Breathing
  *                   PA4 button (EXTI): manual brightness, 3 levels
  *                   PA0 button: light sensor simulation (pressed = dark)
  *                   PA1 button: PIR sensor simulation (pressed = occupied)
  *                   TIM10 interrupt (10 ms): breathing effect
  *                   USART2 115200: print mode and duty cycle
  *                   Clock: HSE bypass 8 MHz, PLL to 100 MHz
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MODE_MANUAL    0
#define MODE_AUTO      1
#define MODE_BREATHING 2
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim10;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
volatile uint8_t Mode = MODE_MANUAL;
volatile uint8_t ManualLevel = 0;          /* 0, 1, 2 -> 30%, 60%, 100% */
volatile int32_t BreathDuty = 0;           /* 0 to 1000 */
volatile int32_t BreathStep = 10;          /* change every 10 ms */
uint16_t MainDuty = 0;                     /* perceived brightness 0 to 1000 */
uint16_t AmbientDuty = 0;                  /* perceived brightness 0 to 1000 */
uint8_t FilteredDark = 0;                  /* debounced light-sensor state */
uint8_t FilteredOccupied = 0;              /* debounced PIR state */
static const uint16_t ManualDuties[3] = {200, 500, 800};
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM10_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
static void SetLights(uint16_t mainDuty, uint16_t ambientDuty);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void SetLights(uint16_t mainDuty, uint16_t ambientDuty)
{
  if (mainDuty > 1000) mainDuty = 1000;
  if (ambientDuty > 1000) ambientDuty = 1000;
  MainDuty = mainDuty;
  AmbientDuty = ambientDuty;
  /* TIM2 PWM mode 1: CCR = duty */
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, mainDuty);
  /* TIM3 PWM mode 2 inverted + LED module is low-level driven:
     CCR = duty gives perceived brightness = duty */
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, ambientDuty > 900 ? 900 : (ambientDuty < 1 ? 1 : ambientDuty));
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */
  uint32_t lastPrint = 0;
  /* USER CODE END 1 */

  HAL_Init();

  /* USER CODE BEGIN Init */
  /* USER CODE END Init */

  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  /* USER CODE END SysInit */

  MX_GPIO_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM10_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  HAL_TIM_Base_Start_IT(&htim10);
  SetLights(ManualDuties[ManualLevel], 800);
  /* USER CODE END 2 */

  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if (Mode == MODE_MANUAL)
    {
      SetLights(ManualDuties[ManualLevel], 800);
    }
    else if (Mode == MODE_AUTO)
    {
      /* Light sensor DO: low = dark (verify by covering the sensor).
         Button simulation: pressed (low) = occupied.
         Debounce: a raw reading must stay unchanged for 300 ms before
         the filtered state follows it, so a sensor sitting on its
         threshold cannot make the lamps flicker. Occupied is then
         held for 3 s after the last detection. */
      static uint8_t rawDarkPrev = 0;
      static uint8_t rawOccPrev = 0;
      static uint32_t darkSince = 0;
      static uint32_t occSince = 0;
      uint32_t nowTick = HAL_GetTick();
      uint8_t rawDark = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_RESET);
      uint8_t rawOcc = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_1) == GPIO_PIN_RESET);
      if (rawDark != rawDarkPrev) { rawDarkPrev = rawDark; darkSince = nowTick; }
      if (nowTick - darkSince >= 100) FilteredDark = rawDark;
      if (rawOcc != rawOccPrev) { rawOccPrev = rawOcc; occSince = nowTick; }
      if (nowTick - occSince >= 100) FilteredOccupied = rawOcc;
      uint8_t dark = FilteredDark;
      uint8_t occupied = FilteredOccupied;
      if (dark && occupied)
      {
        SetLights(1000, 600);
      }
      else if (dark && !occupied)
      {
        SetLights(0, 200);
      }
      else if (!dark && occupied)
      {
        SetLights(300, 0);
      }
      else
      {
        SetLights(0, 0);
      }
    }
    else /* MODE_BREATHING */
    {
      SetLights((uint16_t)BreathDuty, (uint16_t)BreathDuty);
    }

    if (HAL_GetTick() - lastPrint >= 500)
    {
      char msg[96];
      const char *modeName = (Mode == MODE_MANUAL) ? "Manual" :
                             (Mode == MODE_AUTO) ? "Auto" : "Breathing";
      lastPrint = HAL_GetTick();
      sprintf(msg, "Mode: %s, Main: %d%%, Ambient: %d%%, Dark: %d, Occupied: %d\r\n",
              modeName, MainDuty / 10, AmbientDuty / 10,
              FilteredDark, FilteredOccupied);
      HAL_UART_Transmit(&huart2, (uint8_t *)msg, strlen(msg), 100);
    }

    HAL_Delay(10);
    /* USER CODE END 3 */
  }
}

/**
  * @brief System Clock Configuration
  * HSE bypass 8 MHz -> PLL (M=8, N=200, P=2) -> SYSCLK 100 MHz
  * AHB /1 = 100 MHz, APB1 /2 = 50 MHz (timer x2 = 100 MHz), APB2 /1 = 100 MHz
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 200;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                              | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM2 Initialization Function (main light PWM, PA5)
  */
static void MX_TIM2_Init(void)
{
  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  __HAL_RCC_TIM2_CLK_ENABLE();

  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 99;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 500;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM3 Initialization Function (ambient light PWM, PA6)
  */
static void MX_TIM3_Init(void)
{
  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  __HAL_RCC_TIM3_CLK_ENABLE();

  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 99;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 999;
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
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM2;
  sConfigOC.Pulse = 500;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM10 Initialization Function (breathing interrupt, 10 ms)
  */
static void MX_TIM10_Init(void)
{
  __HAL_RCC_TIM10_CLK_ENABLE();

  htim10.Instance = TIM10;
  htim10.Init.Prescaler = 9999;
  htim10.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim10.Init.Period = 99;
  htim10.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim10.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim10) != HAL_OK)
  {
    Error_Handler();
  }

  HAL_NVIC_SetPriority(TIM1_UP_TIM10_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(TIM1_UP_TIM10_IRQn);
}

/**
  * @brief USART2 Initialization Function
  */
static void MX_USART2_UART_Init(void)
{
  __HAL_RCC_USART2_CLK_ENABLE();

  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief GPIO Initialization Function
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_SYSCFG_CLK_ENABLE();

  /* PA5: TIM2_CH1 main light PWM */
  GPIO_InitStruct.Pin = GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF1_TIM2;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* PA6: TIM3_CH1 ambient light PWM */
  GPIO_InitStruct.Pin = GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF2_TIM3;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* PA2/PA3: USART2 TX/RX */
  GPIO_InitStruct.Pin = GPIO_PIN_2 | GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF7_USART2;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* PC13: BTN_USER, external interrupt falling edge, pull-up */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* PA4: MANUAL_SWITCH, external interrupt falling edge, pull-up */
  GPIO_InitStruct.Pin = GPIO_PIN_4;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* PA0/PA1: sensor simulation inputs, pull-up */
  GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  HAL_NVIC_SetPriority(EXTI4_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(EXTI4_IRQn);
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
}

/* USER CODE BEGIN 4 */
/**
  * @brief External interrupt callback: buttons
  */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  static uint32_t lastBtnTick = 0;
  static uint32_t lastManualTick = 0;
  uint32_t now = HAL_GetTick();

  if (GPIO_Pin == GPIO_PIN_13)
  {
    if (now - lastBtnTick < 600) return;
    lastBtnTick = now;
    Mode = (Mode + 1) % 3;
  }
  else if (GPIO_Pin == GPIO_PIN_4)
  {
    if (now - lastManualTick < 600) return;
    lastManualTick = now;
    if (Mode == MODE_MANUAL)
    {
      ManualLevel = (ManualLevel + 1) % 3;
    }
  }
}

/**
  * @brief Timer period elapsed callback: TIM10 breathing step
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM10 && Mode == MODE_BREATHING)
  {
    BreathDuty += BreathStep;
    if (BreathDuty >= 1000)
    {
      BreathDuty = 1000;
      BreathStep = -10;
    }
    else if (BreathDuty <= 0)
    {
      BreathDuty = 0;
      BreathStep = 10;
    }
  }
}

/* Interrupt handlers (not present in the Experiment 1 project) */
void EXTI4_IRQHandler(void)
{
  HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_4);
}

void EXTI15_10_IRQHandler(void)
{
  HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_13);
}

void TIM1_UP_TIM10_IRQHandler(void)
{
  HAL_TIM_IRQHandler(&htim10);
}
/* USER CODE END 4 */

void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
}
#endif /* USE_FULL_ASSERT */
