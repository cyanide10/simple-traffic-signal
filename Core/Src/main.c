/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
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
#include <stdio.h>
#include "app_config.h"
#include "traffic.h"
#include "ssd1306.h"
#include "ssd1306_fonts.h"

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

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim4;

/* USER CODE BEGIN PV */
static tf_t tf; /* the traffic controller */
static tf_btn_t ped_btn; /* PED button debouncer */
static tf_vfilt_t vfilt; /* HC-SR04 yes/no filter */
static volatile uint32_t g_ticks = 0; /* +1 every 10 ms (TIM2) */
static volatile uint8_t g_vehicle = 0; /* 1 = car waiting */
static volatile uint32_t g_last_cm = 999; /* last distance, for OLED */
static volatile uint8_t g_wet = 0; /* 1 = humid: wet-road timing */
/* DHT11 */
static int8_t g_temp_c = 0; /* last good temperature (C) */
static uint8_t g_rh = 0; /* last good humidity (%) */
static uint8_t g_dht_ok = 0; /* 1 = readings are fresh */
static uint8_t g_dht_fail = 0; /* failed reads in a row */
static uint32_t next_sonar, next_oled, next_dht; /* schedule (ms) */


/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM4_Init(void);
/* USER CODE BEGIN PFP */
static void delay_us(uint32_t us);
static uint32_t sonar_read_cm(void);
static uint8_t dht11_read(int8_t *temp_c, uint8_t *rh);
static void dht11_update(void);
static void apply_outputs(void);
static void oled_splash(void);
static void oled_draw(void);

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
  MX_I2C1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM4_Init();
  /* USER CODE BEGIN 2 */
	/* DWT cycle counter -> microsecond timing for the HC-SR04 */
CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
DWT->CYCCNT = 0;
DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
tf_init(&tf);
HAL_Delay(100); /* let the OLED power up */
ssd1306_Init();
oled_splash();
HAL_Delay(1500);
next_sonar = HAL_GetTick();
next_oled = HAL_GetTick();
next_dht = HAL_GetTick(); /* DHT11 is ready: >1 s since power-up */
HAL_GPIO_WritePin(DHT_DATA_GPIO_Port, DHT_DATA_Pin, GPIO_PIN_SET); /* release line */
HAL_TIM_Base_Start_IT(&htim2); /* LAST: start the 10 ms control loop */


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
		uint32_t now = HAL_GetTick();
uint32_t cm;
/* HC-SR04: one reading every SONAR_PERIOD_MS */
if ((int32_t)(now - next_sonar) >= 0) {
next_sonar += SONAR_PERIOD_MS;
cm = sonar_read_cm();
g_last_cm = cm;
g_vehicle = tf_vehicle_filter(&vfilt, cm);
}
/* DHT11: one reading every DHT_PERIOD_MS */
if ((int32_t)(now - next_dht) >= 0) {
next_dht += DHT_PERIOD_MS;
dht11_update();
}
/* OLED refresh */
if ((int32_t)(now - next_oled) >= 0) {
next_oled += OLED_PERIOD_MS;
oled_draw();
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
  hi2c1.Init.ClockSpeed = 400000;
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
  htim1.Init.Prescaler = 71;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 399;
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
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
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
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 7199;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 99;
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
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 71;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 0;
  if (HAL_TIM_IC_ConfigChannel(&htim4, &sConfigIC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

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
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LED_HEART_GPIO_Port, LED_HEART_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, SONAR_TRIG_Pin|PED_RED_Pin|PED_WALK_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, SIDE_R_Pin|SIDE_Y_Pin|SIDE_G_Pin|MAIN_R_Pin
                          |MAIN_Y_Pin|MAIN_G_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(DHT_DATA_GPIO_Port, DHT_DATA_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : LED_HEART_Pin */
  GPIO_InitStruct.Pin = LED_HEART_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_HEART_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : PED_BTN_Pin RAIL_BTN_Pin */
  GPIO_InitStruct.Pin = PED_BTN_Pin|RAIL_BTN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : SONAR_TRIG_Pin PED_RED_Pin PED_WALK_Pin */
  GPIO_InitStruct.Pin = SONAR_TRIG_Pin|PED_RED_Pin|PED_WALK_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : SIDE_R_Pin SIDE_Y_Pin SIDE_G_Pin MAIN_R_Pin
                           MAIN_Y_Pin MAIN_G_Pin */
  GPIO_InitStruct.Pin = SIDE_R_Pin|SIDE_Y_Pin|SIDE_G_Pin|MAIN_R_Pin
                          |MAIN_Y_Pin|MAIN_G_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : EMERG_BTN_Pin */
  GPIO_InitStruct.Pin = EMERG_BTN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(EMERG_BTN_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : DHT_DATA_Pin */
  GPIO_InitStruct.Pin = DHT_DATA_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(DHT_DATA_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/* busy-wait using the DWT cycle counter (72 cycles = 1 us) */
static void delay_us(uint32_t us)
{
uint32_t start = DWT->CYCCNT;
uint32_t cycles = us * (SystemCoreClock / 1000000u);
while ((DWT->CYCCNT - start) < cycles) { }
}
/* trigger the HC-SR04 and time its ECHO pulse; returns cm, 999 = no echo */
static uint32_t sonar_read_cm(void)
{
const uint32_t cyc_per_us = SystemCoreClock / 1000000u; /* 72 */
const uint32_t timeout = 30000u * cyc_per_us; /* 30 ms */
uint32_t t0, start;
HAL_GPIO_WritePin(SONAR_TRIG_GPIO_Port, SONAR_TRIG_Pin, GPIO_PIN_RESET);
delay_us(2);
HAL_GPIO_WritePin(SONAR_TRIG_GPIO_Port, SONAR_TRIG_Pin, GPIO_PIN_SET);
delay_us(10); /* 10 us pulse */
HAL_GPIO_WritePin(SONAR_TRIG_GPIO_Port, SONAR_TRIG_Pin, GPIO_PIN_RESET);
t0 = DWT->CYCCNT; /* wait for HIGH */
while (HAL_GPIO_ReadPin(SONAR_ECHO_GPIO_Port, SONAR_ECHO_Pin) == GPIO_PIN_RESET)
if ((DWT->CYCCNT - t0) > timeout) return 999u;
start = DWT->CYCCNT; /* time the HIGH */
while (HAL_GPIO_ReadPin(SONAR_ECHO_GPIO_Port, SONAR_ECHO_Pin) == GPIO_PIN_SET)
if ((DWT->CYCCNT - start) > timeout) return 999u;
return ((DWT->CYCCNT - start) / cyc_per_us) / 58u; /* us -> cm */
}
/* ------------------------------------------------------------------
* DHT11 on PB9 (open-drain output: write 0 = pull LOW, write 1 = release,
* read the pin to see the line). Protocol:
* MCU: LOW >= 18 ms, then release
* sensor: LOW 80 us, HIGH 80 us, then 40 bits:
* each bit = LOW 50 us + HIGH 26-28 us (0) or 70 us (1)
* bytes: RH int, RH dec, T int, T dec, checksum
* ------------------------------------------------------------------ */
static uint8_t dht_wait(GPIO_PinState level, uint32_t timeout_us)
{
uint32_t t0 = DWT->CYCCNT;
uint32_t max = timeout_us * (SystemCoreClock / 1000000u);
while (HAL_GPIO_ReadPin(DHT_DATA_GPIO_Port, DHT_DATA_Pin) != level)
if ((DWT->CYCCNT - t0) > max) return 0u; /* timed out */
return 1u;
}
static uint8_t dht11_read(int8_t *temp_c, uint8_t *rh)
{
const uint32_t cyc_40us = 40u * (SystemCoreClock / 1000000u);
uint8_t d[5] = {0u, 0u, 0u, 0u, 0u};
uint8_t ok = 1u;
uint32_t i, t0;
/* start signal */
HAL_GPIO_WritePin(DHT_DATA_GPIO_Port, DHT_DATA_Pin, GPIO_PIN_RESET);
HAL_Delay(20);
__disable_irq(); /* next ~5 ms are timing-critical (TIM2 tick just runs late) */
HAL_GPIO_WritePin(DHT_DATA_GPIO_Port, DHT_DATA_Pin, GPIO_PIN_SET);
/* sensor response: LOW 80 us, HIGH 80 us, LOW = first bit starts */
ok = dht_wait(GPIO_PIN_RESET, 100u) && dht_wait(GPIO_PIN_SET, 100u)
&& dht_wait(GPIO_PIN_RESET, 100u);
for (i = 0u; ok && i < 40u; i++) {
if (!dht_wait(GPIO_PIN_SET, 80u)) { ok = 0u; break; } /* end of 50 us LOW */
t0 = DWT->CYCCNT;
if (!dht_wait(GPIO_PIN_RESET, 100u)) { ok = 0u; break; } /* end of HIGH */
d[i / 8u] = (uint8_t)(d[i / 8u] << 1);
if ((DWT->CYCCNT - t0) > cyc_40us) d[i / 8u] |= 1u; /* long HIGH = 1 */
}
__enable_irq();
if (!ok) return 0u;
if ((uint8_t)(d[0] + d[1] + d[2] + d[3]) != d[4]) return 0u; /* checksum */
if (d[0] > 100u) return 0u; /* sanity */
*rh = d[0];
*temp_c = (int8_t)(d[2] & 0x7Fu);
if (d[3] & 0x80u) *temp_c = (int8_t)(-*temp_c); /* below 0 C (newer DHT11s) */
return 1u;
}
/* read the DHT11, keep the last good values, decide wet-road timing */
static void dht11_update(void)
{
int8_t t;
uint8_t h;
if (dht11_read(&t, &h)) {
g_temp_c = t; g_rh = h;
g_dht_ok = 1u; g_dht_fail = 0u;
} else if (g_dht_fail < 255u && ++g_dht_fail >= 3u) {
g_dht_ok = 0u; /* 3 bad reads in a row: show "--" */
}
if (!WET_MODE_ENABLE || !g_dht_ok) g_wet = 0u; /* no data: normal timing */
else if (!g_wet && g_rh >= WET_RH_ON) g_wet = 1u;
else if ( g_wet && g_rh <= WET_RH_OFF) g_wet = 0u;
}
/* lamps -> pins */
#define PIN(port, pin, on) HAL_GPIO_WritePin(port, pin, (on) ? GPIO_PIN_SET : GPIO_PIN_RESET)
static void apply_outputs(void)
{
const tf_out_t *o = &tf.out;
PIN(MAIN_R_GPIO_Port, MAIN_R_Pin, o->main_r);
PIN(MAIN_Y_GPIO_Port, MAIN_Y_Pin, o->main_y);
PIN(MAIN_G_GPIO_Port, MAIN_G_Pin, o->main_g);
PIN(SIDE_R_GPIO_Port, SIDE_R_Pin, o->side_r);
PIN(SIDE_Y_GPIO_Port, SIDE_Y_Pin, o->side_y);
PIN(SIDE_G_GPIO_Port, SIDE_G_Pin, o->side_g);
PIN(PED_RED_GPIO_Port, PED_RED_Pin, o->ped_red);
PIN(PED_WALK_GPIO_Port, PED_WALK_Pin, o->ped_walk);
}
/* TIM2 interrupt, every 10 ms: button -> state machine -> lamps */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
if (htim->Instance == TIM2) {
tf_in_t in;
g_ticks++;
in.ped_press = tf_button_pressed(&ped_btn,
HAL_GPIO_ReadPin(PED_BTN_GPIO_Port, PED_BTN_Pin) == GPIO_PIN_RESET);
in.vehicle = g_vehicle;
in.wet = g_wet;
tf_step(&tf, &in);
apply_outputs();
if ((g_ticks % 50u) == 0u) /* 1 Hz heartbeat */
HAL_GPIO_TogglePin(LED_HEART_GPIO_Port, LED_HEART_Pin);
}
}
static void oled_splash(void)
{
ssd1306_Fill(Black);
ssd1306_SetCursor(0, 0);
ssd1306_WriteString("SMART TRAFFIC", Font_7x10, White);
ssd1306_SetCursor(0, 14);
ssd1306_WriteString("SIGNAL CONTROL", Font_7x10, White);
ssd1306_SetCursor(0, 32);
ssd1306_WriteString("Layer 0 + DHT11", Font_6x8, White);
ssd1306_SetCursor(0, 48);
ssd1306_WriteString("Starting...", Font_6x8, White);
ssd1306_UpdateScreen();
}
static void oled_draw(void)
{
tf_t s;
char buf[22];
uint32_t left;
__disable_irq(); /* consistent copy of the state */
s = tf;
__enable_irq();
ssd1306_Fill(Black);
ssd1306_SetCursor(0, 0); /* phase */
ssd1306_WriteString((char *)tf_state_name(s.state), Font_7x10, White);
ssd1306_SetCursor(0, 13); /* countdown */
left = tf_seconds_left(&s);
if (left > 0u) snprintf(buf, sizeof buf, "%2lus", (unsigned long)left);
else snprintf(buf, sizeof buf, "--");
ssd1306_WriteString(buf, Font_11x18, White);
ssd1306_SetCursor(0, 34); /* requests */
snprintf(buf, sizeof buf, "Car:%s Ped:%s",
g_vehicle ? "YES" : "no ", s.ped_req ? "REQ" : "- ");
ssd1306_WriteString(buf, Font_6x8, White);
ssd1306_SetCursor(0, 44); /* distance */
if (g_last_cm >= 999u) snprintf(buf, sizeof buf, "Dist: ---");
else snprintf(buf, sizeof buf, "Dist:%3lucm", (unsigned long)g_last_cm);
ssd1306_WriteString(buf, Font_6x8, White);
ssd1306_SetCursor(0, 54); /* DHT11 */
if (g_dht_ok) snprintf(buf, sizeof buf, "T:%dC H:%u%% %s",
(int)g_temp_c, (unsigned)g_rh, g_wet ? "WET" : "");
else snprintf(buf, sizeof buf, "T:-- H:--");
ssd1306_WriteString(buf, Font_6x8, White);
ssd1306_UpdateScreen();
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
