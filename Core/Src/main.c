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
#include <string.h>
#include <math.h>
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

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
#define HTU21D_ADDR        (0x40 << 1)
#define HTU21D_CMD_TRIG_T  0xE3
#define HTU21D_CMD_TRIG_RH 0xE5
#define HTU21D_CMD_RESET   0xFE

#define L3G4200D_ADDR1     (0x68 << 1)
#define L3G4200D_ADDR2     (0x69 << 1)
#define L3G4200D_WHO_AM_I  0x0F
#define L3G4200D_CTRL1     0x20
#define L3G4200D_CTRL4     0x23
#define L3G4200D_OUT_X_L   0x28

/* PWM : full scale gyro ±500 dps (CTRL4 = 0x10), ARR = 999 */
#define GYRO_MAX_DPS  500.0f
#define PWM_PERIOD    999UL

uint16_t gyro_addr = 0;
uint32_t last_print = 0;

float temperature_c = 0.0f;
float humidity_rh = 0.0f;
int16_t gyro_x_raw = 0;
int16_t gyro_y_raw = 0;
int16_t gyro_z_raw = 0;
float gyro_x_dps = 0.0f;
float gyro_y_dps = 0.0f;
float gyro_z_dps = 0.0f;

char uart_buf[160];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
/* USER CODE BEGIN PFP */
static HAL_StatusTypeDef HTU21D_Reset(void);
static HAL_StatusTypeDef HTU21D_ReadTemperature(float *temp_c);
static HAL_StatusTypeDef HTU21D_ReadHumidity(float *rh);
static HAL_StatusTypeDef L3G4200D_Detect(uint16_t *found_addr);
static HAL_StatusTypeDef L3G4200D_Init(uint16_t addr);
static HAL_StatusTypeDef L3G4200D_ReadXYZ(uint16_t addr, int16_t *gx, int16_t *gy, int16_t *gz);
static void UART_SendLine(const char *s);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static void UART_SendLine(const char *s)
{
    HAL_UART_Transmit(&huart2, (uint8_t*)s, strlen(s), HAL_MAX_DELAY);
}

/* Convertit une valeur gyro (dps) en duty cycle PWM (0..PWM_PERIOD).
   Utilise la valeur absolue : LED s'allume dans les deux sens de rotation. */
static uint32_t gyro_to_duty(float dps)
{
    float abs_dps = fabsf(dps);
    if (abs_dps >= GYRO_MAX_DPS)
        return PWM_PERIOD;
    return (uint32_t)(abs_dps / GYRO_MAX_DPS * (float)PWM_PERIOD);
}

static HAL_StatusTypeDef HTU21D_Reset(void)
{
    uint8_t cmd = HTU21D_CMD_RESET;
    HAL_StatusTypeDef st = HAL_I2C_Master_Transmit(&hi2c1, HTU21D_ADDR, &cmd, 1, 100);
    HAL_Delay(20);
    return st;
}

static HAL_StatusTypeDef HTU21D_ReadTemperature(float *temp_c)
{
    uint8_t rx[3];
    uint16_t raw;

    if (HAL_I2C_Mem_Read(&hi2c1, HTU21D_ADDR, 0xE3,
                         I2C_MEMADD_SIZE_8BIT, rx, 3, 100) != HAL_OK)
        return HAL_ERROR;

    raw = ((uint16_t)rx[0] << 8) | rx[1];
    raw &= 0xFFFC;

    *temp_c = -46.85f + 175.72f * raw / 65536.0f;

    return HAL_OK;
}

static HAL_StatusTypeDef HTU21D_ReadHumidity(float *rh)
{
    uint8_t rx[3];
    uint16_t raw;

    if (HAL_I2C_Mem_Read(&hi2c1, HTU21D_ADDR, 0xE5,
                         I2C_MEMADD_SIZE_8BIT, rx, 3, 100) != HAL_OK)
        return HAL_ERROR;

    raw = ((uint16_t)rx[0] << 8) | rx[1];
    raw &= 0xFFFC;

    *rh = -6.0f + 125.0f * raw / 65536.0f;

    if (*rh < 0) *rh = 0;
    if (*rh > 100) *rh = 100;

    return HAL_OK;
}

static HAL_StatusTypeDef L3G4200D_Detect(uint16_t *found_addr)
{
    uint8_t who = 0;

    if (HAL_I2C_Mem_Read(&hi2c1, L3G4200D_ADDR1, L3G4200D_WHO_AM_I,
                         I2C_MEMADD_SIZE_8BIT, &who, 1, 100) == HAL_OK)
    {
        if (who == 0xD3)
        {
            *found_addr = L3G4200D_ADDR1;
            return HAL_OK;
        }
    }

    if (HAL_I2C_Mem_Read(&hi2c1, L3G4200D_ADDR2, L3G4200D_WHO_AM_I,
                         I2C_MEMADD_SIZE_8BIT, &who, 1, 100) == HAL_OK)
    {
        if (who == 0xD3)
        {
            *found_addr = L3G4200D_ADDR2;
            return HAL_OK;
        }
    }

    return HAL_ERROR;
}

static HAL_StatusTypeDef L3G4200D_Init(uint16_t addr)
{
    uint8_t ctrl1 = 0x0F;
    uint8_t ctrl4 = 0x10;
    if (HAL_I2C_Mem_Write(&hi2c1, addr, L3G4200D_CTRL1,
                          I2C_MEMADD_SIZE_8BIT, &ctrl1, 1, 100) != HAL_OK)
        return HAL_ERROR;

    if (HAL_I2C_Mem_Write(&hi2c1, addr, L3G4200D_CTRL4,
                          I2C_MEMADD_SIZE_8BIT, &ctrl4, 1, 100) != HAL_OK)
        return HAL_ERROR;

    HAL_Delay(10);
    return HAL_OK;
}

static HAL_StatusTypeDef L3G4200D_ReadXYZ(uint16_t addr, int16_t *gx, int16_t *gy, int16_t *gz)
{
    uint8_t rx[6];
    uint8_t reg = L3G4200D_OUT_X_L | 0x80;

    if (HAL_I2C_Mem_Read(&hi2c1, addr, reg, I2C_MEMADD_SIZE_8BIT, rx, 6, 100) != HAL_OK)
        return HAL_ERROR;

    *gx = (int16_t)((rx[1] << 8) | rx[0]);
    *gy = (int16_t)((rx[3] << 8) | rx[2]);
    *gz = (int16_t)((rx[5] << 8) | rx[4]);

    return HAL_OK;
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
  MX_USART2_UART_Init();
  MX_I2C1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  HAL_Delay(100);

    UART_SendLine("\r\n--- Demarrage STM32L432KC capteurs I2C + UART ---\r\n");

    if (HTU21D_Reset() == HAL_OK)
        UART_SendLine("HTU21D OK\r\n");
    else
        UART_SendLine("ERREUR HTU21D\r\n");

    if (L3G4200D_Detect(&gyro_addr) == HAL_OK)
    {
        UART_SendLine("PmodGYRO detecte\r\n");

        if (L3G4200D_Init(gyro_addr) == HAL_OK)
            UART_SendLine("PmodGYRO initialise\r\n");
        else
            UART_SendLine("ERREUR init PmodGYRO\r\n");
    }
    else
    {
        UART_SendLine("PmodGYRO non detecte\r\n");
    }

    /* Demarrage PWM LEDs :
       PA8  = TIM1_CH1 → LED GX
       PA0  = TIM2_CH1 → LED GY
       PA1  = TIM2_CH2 → LED GZ */
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
    while (1)
      {

          if (HAL_GetTick() - last_print >= 500)
          {
              last_print = HAL_GetTick();

              if (HTU21D_ReadTemperature(&temperature_c) != HAL_OK)
                  temperature_c = -999.0f;

              if (HTU21D_ReadHumidity(&humidity_rh) != HAL_OK)
                  humidity_rh = -1.0f;

              if (gyro_addr != 0 && L3G4200D_ReadXYZ(gyro_addr, &gyro_x_raw, &gyro_y_raw, &gyro_z_raw) == HAL_OK)
              {
                  gyro_x_dps = gyro_x_raw * 0.0175f;
                  gyro_y_dps = gyro_y_raw * 0.0175f;
                  gyro_z_dps = gyro_z_raw * 0.0175f;
              }
              else
              {
                  gyro_x_raw = gyro_y_raw = gyro_z_raw = 0;
                  gyro_x_dps = gyro_y_dps = gyro_z_dps = 0.0f;
              }

              /* Mise a jour intensite LEDs via PWM */
              __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, gyro_to_duty(gyro_x_dps));
              __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, gyro_to_duty(gyro_y_dps));
              __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, gyro_to_duty(gyro_z_dps));

              snprintf(uart_buf, sizeof(uart_buf), // @suppress("Float formatting support")
                       "T=%.2f C | RH=%.2f %% | GX=%d (%.2f dps) | GY=%d (%.2f dps) | GZ=%d (%.2f dps)\r\n",
                       temperature_c, humidity_rh,
                       gyro_x_raw, gyro_x_dps,
                       gyro_y_raw, gyro_y_dps,
                       gyro_z_raw, gyro_z_dps);

              UART_SendLine(uart_buf);
          }

          HAL_Delay(10);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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

  /** Configure the main internal regulator output voltage
  */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure LSE Drive Capability
  */
  HAL_PWR_EnableBkUpAccess();
  __HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_LOW);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSE|RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.LSEState = RCC_LSE_ON;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = 0;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 16;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Enable MSI Auto calibration
  */
  HAL_RCCEx_EnableMSIPLLMode();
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
  hi2c1.Init.Timing = 0x00B07CB4;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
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

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 999;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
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
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter = 0;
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

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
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
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : LD3_Pin */
  GPIO_InitStruct.Pin = LD3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD3_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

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
