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
#include "debug_uart.h"
#include "junction.h"

#include <stdbool.h>
#include <stdint.h>

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define LEFT_ENCODER_COUNTS_PER_REV   42.7f
#define RIGHT_ENCODER_COUNTS_PER_REV  40.2f

#define ENCODER_TARGET_RPM            120.0f
#define ENCODER_PID_KP                0.020f
#define ENCODER_PID_KI                0.010f
#define ENCODER_PID_KD                0.000f
#define ENCODER_PID_LIMIT              35.0f

#define CONTROL_PERIOD_MS              10U
#define ENCODER_SAMPLE_PERIOD_MS      100U
#define TELEMETRY_PERIOD_MS           100U

#define BASE_DUTY                     85.0f
#define MAX_DUTY                     100.0f
#define CORRECTION_LIMIT               15.0f
#define SENSOR_ACTIVE_LOW              0U

/* 90-degree turn: outside wheel forward, inside wheel in reverse. Too much
 * reverse spins the robot before it reaches the new line. */
#define TURN_DUTY                     85.0f
#define TURN_REVERSE_DUTY             80.0f

/* Keep driving this long through a mixed sensor pattern before stopping. */
#define MIXED_PATTERN_HOLD_MS         200U

/* Stable line-following PID values. */
#define LINE_KP                         3.0f
#define LINE_KI                         0.04f
#define LINE_KD                         1.27f
#define LINE_PID_INTEGRAL_LIMIT        10.0f
#define LINE_D_FILTER                   0.08f

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

UART_HandleTypeDef hlpuart1;
UART_HandleTypeDef huart1;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

/* USER CODE BEGIN PV */

static volatile uint32_t left_encoder_count = 0U;
static volatile uint32_t right_encoder_count = 0U;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_LPUART1_UART_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static float clamp_float(float value, float minimum, float maximum);
static void read_ir_sensors(uint8_t sensors[8]);
static bool calculate_line_position(const uint8_t sensors[8], float *position);
static float encoder_pid_update(float target, float feedback, float *integral,
                                float *previous_error, uint32_t *last_ms);
static void set_motor_duty(float left, float right);
static void swing_turn(bool turning_left);
static bool any_black(const uint8_t sensors[8]);
static void set_wheel_direction(GPIO_TypeDef *forward_port, uint16_t forward_pin,
                                GPIO_TypeDef *reverse_port, uint16_t reverse_pin,
                                float duty);
static void telemetry_task(const uint8_t sensors[8], junction_state_t junction,
                           bool line_valid,
                           float position, float error, float left_feedback,
                           float right_feedback, float left_duty,
                           float right_duty, uint32_t left_count,
                           uint32_t right_count);
/* USER CODE BEGIN PFP */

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
  MX_LPUART1_UART_Init();
  MX_USART1_UART_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */

  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
  set_motor_duty(0.0f, 0.0f);
  debug_uart_printf("Line follower with encoder PID starting.\r\n");
  debug_uart_printf("S1=left, S8=right; black-active=%u\r\n",
                    SENSOR_ACTIVE_LOW ? 1U : 0U);

  /* USER CODE END 2 */

  /* Initialize USER push-button, will be used to trigger an interrupt each time it's pressed.*/
  BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

    static uint32_t last_control_ms = 0U;
    static uint32_t last_telemetry_ms = 0U;
    static uint32_t last_encoder_ms = 0U;
    static uint32_t previous_left_count = 0U;
    static uint32_t previous_right_count = 0U;
    static uint32_t left_pid_ms = 0U;
    static uint32_t right_pid_ms = 0U;
    static float left_integral = 0.0f;
    static float right_integral = 0.0f;
    static float left_previous_error = 0.0f;
    static float right_previous_error = 0.0f;
    static float line_integral = 0.0f;
    static float previous_line_error = 0.0f;
    static float line_derivative_filtered = 0.0f;
    static bool previous_line_error_valid = false;
    static float line_position = 3.5f;
    static float line_error = 0.0f;
    static float left_feedback = 0.0f;
    static float right_feedback = 0.0f;
    static float left_encoder_correction = 0.0f;
    static float right_encoder_correction = 0.0f;
    static float left_duty = 0.0f;
    static float right_duty = 0.0f;
    /* Start stopped: motors stay off until a line is under the sensors. */
    static junction_t junction = {.state = JUNCTION_STOPPED};
    static uint32_t last_drive_ms = 0U;
    uint8_t sensors[8] = {0U};
    uint32_t now = HAL_GetTick();

    if ((uint32_t)(now - last_control_ms) >= CONTROL_PERIOD_MS) {
      last_control_ms = now;
      read_ir_sensors(sensors);

      bool line_valid = calculate_line_position(sensors, &line_position);

      junction = junction_step(junction, sensors, now,
                               (left_encoder_count + right_encoder_count) / 2U);

      if ((junction.state == JUNCTION_CROSSING) ||
          (junction.state == JUNCTION_TURN_LEFT) ||
          (junction.state == JUNCTION_TURN_RIGHT)) {
        if (junction.state == JUNCTION_CROSSING) {
          /* Straight on, keeping the last encoder trim for each wheel. */
          left_duty = clamp_float(BASE_DUTY + left_encoder_correction,
                                  0.0f, MAX_DUTY);
          right_duty = clamp_float(BASE_DUTY + right_encoder_correction,
                                   0.0f, MAX_DUTY);
          set_motor_duty(left_duty, right_duty);
        } else {
          bool turning_left = junction.state == JUNCTION_TURN_LEFT;
          /* Only corner turns have a minimum turn; line recovery does not. */
          bool corner = junction.turn_min_counts > 0U;
          float inside_duty = corner ? -TURN_REVERSE_DUTY : 0.0f;
          left_duty = turning_left ? inside_duty : TURN_DUTY;
          right_duty = turning_left ? TURN_DUTY : inside_duty;
          if (corner) {
            set_motor_duty(left_duty, right_duty);
          } else {
            swing_turn(turning_left);
          }
        }
        last_drive_ms = now;

        /* Line PID and speed sampling restart cleanly after the junction. */
        line_error = 0.0f;
        line_integral = 0.0f;
        line_derivative_filtered = 0.0f;
        previous_line_error_valid = false;
        previous_left_count = left_encoder_count;
        previous_right_count = right_encoder_count;
        last_encoder_ms = now;
      } else if (!line_valid && (junction.state == JUNCTION_FOLLOW) &&
                 any_black(sensors) &&
                 ((uint32_t)(now - last_drive_ms) < MIXED_PATTERN_HOLD_MS)) {
        /* Part of a bar seen at an angle: keep the last drive for a moment so
         * the robot does not freeze on it. */
        previous_line_error_valid = false;
      } else if (!line_valid || (junction.state == JUNCTION_STOPPED)) {
        /* Lost or ambiguous line: stop instead of driving blindly. */
        line_error = 0.0f;
        left_duty = 0.0f;
        right_duty = 0.0f;
        left_encoder_correction = 0.0f;
        right_encoder_correction = 0.0f;
        left_integral = 0.0f;
        right_integral = 0.0f;
        line_integral = 0.0f;
        line_derivative_filtered = 0.0f;
        previous_line_error_valid = false;
        set_motor_duty(0.0f, 0.0f);
      } else {
        last_drive_ms = now;
        line_error = line_position - 3.5f;

        const float line_dt = (float)CONTROL_PERIOD_MS / 1000.0f;
        float line_derivative = 0.0f;

        line_integral = clamp_float(line_integral + line_error * line_dt,
                                    -LINE_PID_INTEGRAL_LIMIT,
                                    LINE_PID_INTEGRAL_LIMIT);

        if (previous_line_error_valid) {
          line_derivative = (line_error - previous_line_error) / line_dt;
        }
        line_derivative_filtered += LINE_D_FILTER *
            (line_derivative - line_derivative_filtered);

        float steering = clamp_float(
            (LINE_KP * line_error) +
            (LINE_KI * line_integral) +
            (LINE_KD * line_derivative_filtered),
            -CORRECTION_LIMIT, CORRECTION_LIMIT);

        previous_line_error = line_error;
        previous_line_error_valid = true;

        /* This is the proven Lab 12 motor steering direction. */
        float left_target = clamp_float(BASE_DUTY + steering,
                                        0.0f, MAX_DUTY);
        float right_target = clamp_float(BASE_DUTY - steering,
                                         0.0f, MAX_DUTY);

        uint32_t encoder_elapsed_ms = now - last_encoder_ms;
        if (encoder_elapsed_ms >= ENCODER_SAMPLE_PERIOD_MS) {
          uint32_t current_left_count = left_encoder_count;
          uint32_t current_right_count = right_encoder_count;
          uint32_t left_delta = current_left_count - previous_left_count;
          uint32_t right_delta = current_right_count - previous_right_count;

          previous_left_count = current_left_count;
          previous_right_count = current_right_count;
          last_encoder_ms = now;

          left_feedback = ((float)left_delta * 60000.0f) /
                          (LEFT_ENCODER_COUNTS_PER_REV *
                           (float)encoder_elapsed_ms);
          right_feedback = ((float)right_delta * 60000.0f) /
                           (RIGHT_ENCODER_COUNTS_PER_REV *
                            (float)encoder_elapsed_ms);

          /* Encoder targets follow the IR-adjusted wheel duties. */
          left_encoder_correction = encoder_pid_update(
              ENCODER_TARGET_RPM * left_target / BASE_DUTY,
              left_feedback, &left_integral, &left_previous_error,
              &left_pid_ms);
          right_encoder_correction = encoder_pid_update(
              ENCODER_TARGET_RPM * right_target / BASE_DUTY,
              right_feedback, &right_integral, &right_previous_error,
              &right_pid_ms);
        }

        left_duty = clamp_float(left_target + left_encoder_correction,
                                0.0f, MAX_DUTY);
        right_duty = clamp_float(right_target + right_encoder_correction,
                                 0.0f, MAX_DUTY);
        set_motor_duty(left_duty, right_duty);

        if ((uint32_t)(now - last_telemetry_ms) >= TELEMETRY_PERIOD_MS) {
          last_telemetry_ms = now;
          telemetry_task(sensors, junction.state, true, line_position, line_error,
                         left_feedback, right_feedback, left_duty, right_duty,
                         left_encoder_count, right_encoder_count);
        }
      }

      /* Not reported above: stopped, or handling a junction. */
      if ((!line_valid || (junction.state != JUNCTION_FOLLOW)) &&
          (uint32_t)(now - last_telemetry_ms) >= TELEMETRY_PERIOD_MS) {
        last_telemetry_ms = now;
        telemetry_task(sensors, junction.state, line_valid, line_position, line_error,
                       left_feedback, right_feedback, left_duty, right_duty,
                       left_encoder_count, right_encoder_count);
      }
    }

    debug_uart_task();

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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief LPUART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_LPUART1_UART_Init(void)
{

  /* USER CODE BEGIN LPUART1_Init 0 */

  /* USER CODE END LPUART1_Init 0 */

  /* USER CODE BEGIN LPUART1_Init 1 */

  /* USER CODE END LPUART1_Init 1 */
  hlpuart1.Instance = LPUART1;
  hlpuart1.Init.BaudRate = 115200;
  hlpuart1.Init.WordLength = UART_WORDLENGTH_8B;
  hlpuart1.Init.StopBits = UART_STOPBITS_1;
  hlpuart1.Init.Parity = UART_PARITY_NONE;
  hlpuart1.Init.Mode = UART_MODE_TX_RX;
  hlpuart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  hlpuart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  hlpuart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  hlpuart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&hlpuart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&hlpuart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&hlpuart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&hlpuart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN LPUART1_Init 2 */

  /* USER CODE END LPUART1_Init 2 */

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
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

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
  htim2.Init.Prescaler = 169;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 99;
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
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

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

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 169;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 99;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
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
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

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
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, MOT_IN3_Pin|MOT_IN4_Pin|MOT_IN2_Pin|MOT_IN1_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : MOT_IN3_Pin MOT_IN4_Pin MOT_IN2_Pin MOT_IN1_Pin */
  GPIO_InitStruct.Pin = MOT_IN3_Pin|MOT_IN4_Pin|MOT_IN2_Pin|MOT_IN1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PA4 */
  GPIO_InitStruct.Pin = GPIO_PIN_4;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PB0 */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  HAL_NVIC_SetPriority(EXTI0_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(EXTI0_IRQn);
  HAL_NVIC_SetPriority(EXTI4_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(EXTI4_IRQn);

  /*Configure GPIO pin : IR_S7_Pin */
  GPIO_InitStruct.Pin = IR_S7_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(IR_S7_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : IR_S5_Pin IR_S6_Pin IR_S1_Pin */
  GPIO_InitStruct.Pin = IR_S5_Pin|IR_S6_Pin|IR_S1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : IR_S2_Pin IR_S4_Pin IR_S3_Pin IR_S8_Pin */
  GPIO_InitStruct.Pin = IR_S2_Pin|IR_S4_Pin|IR_S3_Pin|IR_S8_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == GPIO_PIN_4) {
    left_encoder_count++;
  } else if (GPIO_Pin == GPIO_PIN_0) {
    right_encoder_count++;
  }
}

static float clamp_float(float value, float minimum, float maximum)
{
  if (value < minimum) return minimum;
  if (value > maximum) return maximum;
  return value;
}

static void read_ir_sensors(uint8_t sensors[8])
{
  GPIO_PinState raw[8] = {
    HAL_GPIO_ReadPin(IR_S1_GPIO_Port, IR_S1_Pin),
    HAL_GPIO_ReadPin(IR_S2_GPIO_Port, IR_S2_Pin),
    HAL_GPIO_ReadPin(IR_S3_GPIO_Port, IR_S3_Pin),
    HAL_GPIO_ReadPin(IR_S4_GPIO_Port, IR_S4_Pin),
    HAL_GPIO_ReadPin(IR_S5_GPIO_Port, IR_S5_Pin),
    HAL_GPIO_ReadPin(IR_S6_GPIO_Port, IR_S6_Pin),
    HAL_GPIO_ReadPin(IR_S7_GPIO_Port, IR_S7_Pin),
    HAL_GPIO_ReadPin(IR_S8_GPIO_Port, IR_S8_Pin)
  };

  for (uint8_t i = 0U; i < 8U; i++) {
    sensors[i] = SENSOR_ACTIVE_LOW ?
      (raw[i] == GPIO_PIN_RESET) : (raw[i] == GPIO_PIN_SET);
  }
}

static bool calculate_line_position(const uint8_t sensors[8], float *position)
{
  uint8_t count = 0U;
  uint8_t groups = 0U;
  uint16_t sum = 0U;

  for (uint8_t i = 0U; i < 8U; i++) {
    if (sensors[i] == 0U) continue;
    count++;
    sum += i;
    if ((i == 0U) || (sensors[i - 1U] == 0U)) groups++;
  }

  if ((count == 0U) || (count > 5U) || (groups != 1U)) return false;
  *position = (float)sum / (float)count;
  return true;
}

static float encoder_pid_update(float target, float feedback, float *integral,
                                float *previous_error, uint32_t *last_ms)
{
  uint32_t now = HAL_GetTick();
  float dt = (now == *last_ms) ? 0.01f :
             (float)(now - *last_ms) / 1000.0f;

  *last_ms = now;
  if ((dt <= 0.0f) || (dt > 0.2f)) dt = 0.01f;

  float error = target - feedback;
  *integral = clamp_float(*integral + error * dt, -1000.0f, 1000.0f);
  float derivative = (error - *previous_error) / dt;
  *previous_error = error;

  return clamp_float((ENCODER_PID_KP * error) +
                     (ENCODER_PID_KI * *integral) +
                     (ENCODER_PID_KD * derivative),
                     -ENCODER_PID_LIMIT, ENCODER_PID_LIMIT);
}

/* Signed duty: positive is forward, negative is reverse, zero coasts. */
static void set_motor_duty(float left, float right)
{
  left = clamp_float(left, -MAX_DUTY, MAX_DUTY);
  right = clamp_float(right, -MAX_DUTY, MAX_DUTY);

  float left_pwm = (left < 0.0f) ? -left : left;
  float right_pwm = (right < 0.0f) ? -right : right;

  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, (uint32_t)(left_pwm + 0.5f));
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, (uint32_t)(right_pwm + 0.5f));

  /* IN1/IN2 = left motor (PWM PA7), IN3/IN4 = right motor (PWM PB10). */
  set_wheel_direction(MOT_IN1_GPIO_Port, MOT_IN1_Pin,
                      MOT_IN2_GPIO_Port, MOT_IN2_Pin, left);
  set_wheel_direction(MOT_IN3_GPIO_Port, MOT_IN3_Pin,
                      MOT_IN4_GPIO_Port, MOT_IN4_Pin, right);
}

/* Line recovery: brake the inside wheel and drive the outside one. Full PWM
 * with both IN pins high is the brake state of the H-bridge. */
static void swing_turn(bool turning_left)
{
  if (turning_left) {
    set_motor_duty(0.0f, TURN_DUTY);
    HAL_GPIO_WritePin(MOT_IN1_GPIO_Port, MOT_IN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MOT_IN2_GPIO_Port, MOT_IN2_Pin, GPIO_PIN_SET);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, (uint32_t)MAX_DUTY);
  } else {
    set_motor_duty(TURN_DUTY, 0.0f);
    HAL_GPIO_WritePin(MOT_IN3_GPIO_Port, MOT_IN3_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MOT_IN4_GPIO_Port, MOT_IN4_Pin, GPIO_PIN_SET);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, (uint32_t)MAX_DUTY);
  }
}

static bool any_black(const uint8_t sensors[8])
{
  for (uint8_t i = 0U; i < 8U; i++) {
    if (sensors[i] != 0U) return true;
  }
  return false;
}

static void set_wheel_direction(GPIO_TypeDef *forward_port, uint16_t forward_pin,
                                GPIO_TypeDef *reverse_port, uint16_t reverse_pin,
                                float duty)
{
  HAL_GPIO_WritePin(forward_port, forward_pin,
                    (duty > 0.0f) ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(reverse_port, reverse_pin,
                    (duty < 0.0f) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void telemetry_task(const uint8_t sensors[8], junction_state_t junction,
                           bool line_valid,
                           float position, float error, float left_feedback,
                           float right_feedback, float left_duty,
                           float right_duty, uint32_t left_count,
                           uint32_t right_count)
{
  /* F=follow, C=crossing, L/R=turning, S=stopped. */
  static const char state_letters[] = "FCLRS";

  debug_uart_printf(
      "S:%u%u%u%u%u%u%u%u %c%c p%.1f e%.1f L%.0f R%.0f | "
      "EA%.0f EB%.0f CL%lu CR%lu\r\n",
      sensors[0], sensors[1], sensors[2], sensors[3], sensors[4], sensors[5],
      sensors[6], sensors[7], state_letters[junction],
      line_valid ? 'V' : 'X', position, error,
      left_duty, right_duty, left_feedback, right_feedback,
      (unsigned long)left_count, (unsigned long)right_count);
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
