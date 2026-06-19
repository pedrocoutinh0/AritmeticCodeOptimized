/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
 python3 python/send_file_uart.py \
  --port /dev/tty.usbmodem142403 \
  --baud 115200 \
  --in texto.txt \
  --out texto.comb \
  --max-bytes 8192 \
  --chunk 1024 \
  --timeout 10.0 \
  --repeat 100 \
  --verbose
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
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "arith_encoder.h"
#include "benchmark_input.h"
#include "config.h"
#include "uart_protocol.h"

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
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
typedef enum {
  APP_STATE_IDLE = 0,
  APP_STATE_RECEIVING_INPUT
} app_state_t;

typedef struct {
  uint32_t total_us;
  uint32_t start_us;
  uint32_t process_us;
  uint32_t finish_us;
  uint32_t io_flush_us;
  uint32_t process_calls;
  uint32_t start_calls;
  uint32_t finish_calls;
} app_profile_t;

static uart_protocol_t g_protocol;
static arith_ctx_t g_arith;
static app_state_t g_state = APP_STATE_IDLE;
static app_profile_t g_profile;

static uint32_t g_expected_input_size = 0u;
static uint32_t g_received_input_size = 0u;
static uint32_t g_total_compressed_size = 0u;
static bool g_encoder_started = false;

static uint8_t g_output_staging[APP_UART_TX_PAYLOAD_MAX];
static uint16_t g_output_staging_len = 0u;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
static bool app_send_frame(uint8_t cmd, const uint8_t *payload, uint16_t len);
static void app_send_ack(uint8_t cmd);
static void app_send_nack(uint8_t error_code);
static void app_send_error(uint8_t error_code);
static void app_reset_session(void);
static bool app_flush_output_staging(void);
static arith_status_t app_output_emit(uint8_t byte, void *user);
static void app_handle_frame(const uart_frame_t *frame);
static uint32_t app_time_now_us(void);
static void app_profile_reset(void);
static void app_profile_emit(void);
static arith_status_t app_output_discard(uint8_t byte, void *user);
static int app_run_flash_benchmark(uint32_t run_index);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

#if APP_DEBUG_PRINTF
int __io_putchar(int ch) {
  uint8_t byte = (uint8_t)ch;
  if (HAL_UART_Transmit(&huart2, &byte, 1u, APP_UART_TX_TIMEOUT_MS) != HAL_OK) {
    return -1;
  }
  return ch;
}
#endif

static uint32_t app_time_now_us(void) {
  uint32_t tick_before;
  uint32_t tick_after;
  uint32_t systick_val;
  uint32_t reload;
  uint32_t elapsed_in_tick_us;

  reload = SysTick->LOAD + 1u;
  do {
    tick_before = HAL_GetTick();
    systick_val = SysTick->VAL;
    tick_after = HAL_GetTick();
  } while (tick_before != tick_after);

  elapsed_in_tick_us = ((reload - systick_val) * 1000u) / reload;
  return (tick_before * 1000u) + elapsed_in_tick_us;
}

static void app_profile_reset(void) {
  (void)memset(&g_profile, 0, sizeof(g_profile));
}

static void app_profile_emit(void) {
  uint8_t payload[20];

  payload[0] = (uint8_t)(g_profile.total_us & 0xFFu);
  payload[1] = (uint8_t)((g_profile.total_us >> 8u) & 0xFFu);
  payload[2] = (uint8_t)((g_profile.total_us >> 16u) & 0xFFu);
  payload[3] = (uint8_t)((g_profile.total_us >> 24u) & 0xFFu);

  payload[4] = (uint8_t)(g_profile.start_us & 0xFFu);
  payload[5] = (uint8_t)((g_profile.start_us >> 8u) & 0xFFu);
  payload[6] = (uint8_t)((g_profile.start_us >> 16u) & 0xFFu);
  payload[7] = (uint8_t)((g_profile.start_us >> 24u) & 0xFFu);

  payload[8] = (uint8_t)(g_profile.process_us & 0xFFu);
  payload[9] = (uint8_t)((g_profile.process_us >> 8u) & 0xFFu);
  payload[10] = (uint8_t)((g_profile.process_us >> 16u) & 0xFFu);
  payload[11] = (uint8_t)((g_profile.process_us >> 24u) & 0xFFu);

  payload[12] = (uint8_t)(g_profile.finish_us & 0xFFu);
  payload[13] = (uint8_t)((g_profile.finish_us >> 8u) & 0xFFu);
  payload[14] = (uint8_t)((g_profile.finish_us >> 16u) & 0xFFu);
  payload[15] = (uint8_t)((g_profile.finish_us >> 24u) & 0xFFu);

  payload[16] = (uint8_t)(g_profile.process_calls & 0xFFu);
  payload[17] = (uint8_t)((g_profile.process_calls >> 8u) & 0xFFu);
  payload[18] = (uint8_t)((g_profile.process_calls >> 16u) & 0xFFu);
  payload[19] = (uint8_t)((g_profile.process_calls >> 24u) & 0xFFu);

  (void)app_send_frame(CMD_PROFILE_DATA, payload, (uint16_t)sizeof(payload));
}

static bool app_send_frame(uint8_t cmd, const uint8_t *payload, uint16_t len) {
  uint8_t tx_buffer[APP_UART_FRAME_OVERHEAD + APP_UART_TX_PAYLOAD_MAX];
  uint16_t frame_size = uart_protocol_build_frame(cmd, payload, len, tx_buffer, (uint16_t)sizeof(tx_buffer));

  if (frame_size == 0u) {
    return false;
  }

  return HAL_UART_Transmit(&huart2, tx_buffer, frame_size, APP_UART_TX_TIMEOUT_MS) == HAL_OK;
}

static void app_send_ack(uint8_t cmd) {
  uint8_t payload[1];
  payload[0] = cmd;
  (void)app_send_frame(CMD_ACK, payload, 1u);
}

static void app_send_nack(uint8_t error_code) {
  uint8_t payload[1];
  payload[0] = error_code;
  (void)app_send_frame(CMD_NACK, payload, 1u);
}

static void app_send_error(uint8_t error_code) {
  uint8_t payload[1];
  payload[0] = error_code;
  (void)app_send_frame(CMD_ERROR, payload, 1u);
}

static void app_reset_session(void) {
  g_state = APP_STATE_IDLE;
  g_expected_input_size = 0u;
  g_received_input_size = 0u;
  g_total_compressed_size = 0u;
  g_encoder_started = false;
  g_output_staging_len = 0u;
  arith_init(&g_arith);
}

static bool app_flush_output_staging(void) {
  if (g_output_staging_len == 0u) {
    return true;
  }
  if (!app_send_frame(CMD_COMPRESSED_DATA, g_output_staging, g_output_staging_len)) {
    return false;
  }
  g_output_staging_len = 0u;
  return true;
}

static arith_status_t app_output_emit(uint8_t byte, void *user) {
  uint32_t t0;
  uint32_t dt;
  (void)user;
  g_output_staging[g_output_staging_len] = byte;
  g_output_staging_len++;
  g_total_compressed_size++;

  if (g_output_staging_len >= APP_UART_TX_PAYLOAD_MAX) {
    t0 = app_time_now_us();
    if (!app_flush_output_staging()) {
      return ARITH_STATUS_OUTPUT_ERROR;
    }
    dt = app_time_now_us() - t0;
    g_profile.io_flush_us += dt;
  }

  return ARITH_STATUS_OK;
}

static arith_status_t app_output_discard(uint8_t byte, void *user) {
  (void)byte;
  (void)user;
  g_total_compressed_size++;
  return ARITH_STATUS_OK;
}

static int app_run_flash_benchmark(uint32_t run_index) {
  uint32_t i;

  if (g_benchmark_input_len > APP_MAX_INPUT_BYTES) {
#if APP_DEBUG_PRINTF
    printf("[DBG] run %lu: ERRO input %lu > max %u\r\n",
           (unsigned long)run_index,
           (unsigned long)g_benchmark_input_len,
           (unsigned)APP_MAX_INPUT_BYTES);
#endif
    return -1;
  }

#if APP_DEBUG_PRINTF
  printf("[DBG] run %lu: inicio compressao (%lu bytes da flash)\r\n",
         (unsigned long)run_index,
         (unsigned long)g_benchmark_input_len);
#endif

  app_reset_session();
  g_total_compressed_size = 0u;

  if (arith_start(&g_arith, app_output_discard, 0) != ARITH_STATUS_OK) {
#if APP_DEBUG_PRINTF
    printf("[DBG] run %lu: ERRO arith_start\r\n", (unsigned long)run_index);
#endif
    return -1;
  }

  for (i = 0u; i < g_benchmark_input_len; i++) {
    if (arith_process_byte(&g_arith, g_benchmark_input[i]) != ARITH_STATUS_OK) {
#if APP_DEBUG_PRINTF
      printf("[DBG] run %lu: ERRO arith_process_byte i=%lu byte=0x%02X\r\n",
             (unsigned long)run_index,
             (unsigned long)i,
             (unsigned)g_benchmark_input[i]);
#endif
      app_reset_session();
      return -1;
    }
  }

  if (arith_finish(&g_arith) != ARITH_STATUS_OK) {
#if APP_DEBUG_PRINTF
    printf("[DBG] run %lu: ERRO arith_finish\r\n", (unsigned long)run_index);
#endif
    app_reset_session();
    return -1;
  }

#if APP_DEBUG_PRINTF
  {
    uint32_t ratio_percent = 0u;
    if (g_benchmark_input_len > 0u) {
      ratio_percent = (g_total_compressed_size * 100u) / g_benchmark_input_len;
    }
    printf("[DBG] run %lu: OK in=%lu out=%lu ratio=%lu%%\r\n",
           (unsigned long)run_index,
           (unsigned long)g_benchmark_input_len,
           (unsigned long)g_total_compressed_size,
           (unsigned long)ratio_percent);
  }
#endif

  app_reset_session();
  return 0;
}

static void app_handle_frame(const uart_frame_t *frame) {
  uint16_t i;

  if (frame == 0) {
    return;
  }

  switch (frame->cmd) {
  case CMD_START:
  {
    uint32_t t0;
    uint32_t dt;
    if (frame->len != 4u) {
      app_send_nack(ERR_BAD_STATE);
      return;
    }

    g_expected_input_size = (uint32_t)frame->payload[0]
        | ((uint32_t)frame->payload[1] << 8u)
        | ((uint32_t)frame->payload[2] << 16u)
        | ((uint32_t)frame->payload[3] << 24u);

    if (g_expected_input_size > APP_MAX_INPUT_BYTES) {
      app_send_nack(ERR_OVERSIZE);
      app_reset_session();
      return;
    }

    app_reset_session();
    app_profile_reset();
    g_expected_input_size = (uint32_t)frame->payload[0]
        | ((uint32_t)frame->payload[1] << 8u)
        | ((uint32_t)frame->payload[2] << 16u)
        | ((uint32_t)frame->payload[3] << 24u);
    t0 = app_time_now_us();
    if (arith_start(&g_arith, app_output_emit, 0) != ARITH_STATUS_OK) {
      app_send_error(ERR_ENCODER);
      app_reset_session();
      return;
    }
    dt = app_time_now_us() - t0;
    g_profile.start_us += dt;
    g_profile.total_us += dt;
    g_profile.start_calls++;
    g_encoder_started = true;
    g_state = APP_STATE_RECEIVING_INPUT;
    app_send_ack(CMD_START);
  }
    break;

  case CMD_DATA:
    if (g_state != APP_STATE_RECEIVING_INPUT) {
      app_send_nack(ERR_BAD_STATE);
      return;
    }
    if (frame->len == 0u) {
      app_send_nack(ERR_BAD_STATE);
      return;
    }
    if ((g_received_input_size + frame->len) > g_expected_input_size) {
      app_send_nack(ERR_OVERSIZE);
      app_reset_session();
      return;
    }

    for (i = 0u; i < frame->len; i++) {
      uint32_t t0;
      uint32_t dt;
      uint32_t io_before;
      uint32_t io_after;
      uint32_t pure_algo_dt;
      if (!g_encoder_started) {
        app_send_error(ERR_ENCODER);
        app_reset_session();
        return;
      }
      io_before = g_profile.io_flush_us;
      t0 = app_time_now_us();
      if (arith_process_byte(&g_arith, frame->payload[i]) != ARITH_STATUS_OK) {
        app_send_error(ERR_ENCODER);
        app_reset_session();
        return;
      }
      dt = app_time_now_us() - t0;
      io_after = g_profile.io_flush_us;
      pure_algo_dt = (io_after > io_before && (io_after - io_before) <= dt) ? (dt - (io_after - io_before)) : dt;
      g_profile.process_us += pure_algo_dt;
      g_profile.total_us += pure_algo_dt;
      g_profile.process_calls++;
      g_received_input_size++;
    }

    app_send_ack(CMD_DATA);
    break;

  case CMD_END_INPUT:
  case CMD_RUN:
    if (g_state != APP_STATE_RECEIVING_INPUT) {
      app_send_nack(ERR_BAD_STATE);
      return;
    }

    if (g_received_input_size != g_expected_input_size) {
      app_send_nack(ERR_BAD_STATE);
      app_reset_session();
      return;
    }

    {
      uint32_t t0;
      uint32_t dt;
      uint32_t io_before;
      uint32_t io_after;
      uint32_t pure_algo_dt;
      io_before = g_profile.io_flush_us;
      t0 = app_time_now_us();
      if (!g_encoder_started || (arith_finish(&g_arith) != ARITH_STATUS_OK)) {
        app_send_error(ERR_ENCODER);
        app_reset_session();
        return;
      }
      dt = app_time_now_us() - t0;
      io_after = g_profile.io_flush_us;
      pure_algo_dt = (io_after > io_before && (io_after - io_before) <= dt) ? (dt - (io_after - io_before)) : dt;
      g_profile.finish_us += pure_algo_dt;
      g_profile.total_us += pure_algo_dt;
      g_profile.finish_calls++;
    }

    if (!app_flush_output_staging()) {
      app_send_error(ERR_ENCODER);
      app_reset_session();
      return;
    }

    app_profile_emit();

    {
      uint8_t payload[4];
      payload[0] = (uint8_t)(g_total_compressed_size & 0xFFu);
      payload[1] = (uint8_t)((g_total_compressed_size >> 8u) & 0xFFu);
      payload[2] = (uint8_t)((g_total_compressed_size >> 16u) & 0xFFu);
      payload[3] = (uint8_t)((g_total_compressed_size >> 24u) & 0xFFu);
      (void)app_send_frame(CMD_END_OUTPUT, payload, 4u);
    }

    app_reset_session();
    break;

  default:
    app_send_nack(ERR_BAD_STATE);
    break;
  }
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
  /* USER CODE BEGIN 2 */
#if !APP_BENCHMARK_FROM_FLASH
  uart_protocol_init(&g_protocol);
#endif
  arith_init(&g_arith);
  app_reset_session();

#if APP_DEBUG_PRINTF
  printf("\r\n[DBG] boot: APP_BENCHMARK_FROM_FLASH=%u pause_ms=%u\r\n",
         (unsigned)APP_BENCHMARK_FROM_FLASH,
         (unsigned)APP_BENCHMARK_FLASH_PAUSE_MS);
#endif

#if APP_BENCHMARK_FROM_FLASH
  {
    uint32_t run_index = 0u;
#if APP_DEBUG_PRINTF
    printf("[DBG] modo flash: input embutido %lu bytes\r\n",
           (unsigned long)g_benchmark_input_len);
#endif
    while (1) {
      run_index++;
      (void)app_run_flash_benchmark(run_index);
#if APP_DEBUG_PRINTF
      printf("[DBG] pausa %u ms\r\n", (unsigned)APP_BENCHMARK_FLASH_PAUSE_MS);
#endif
      HAL_Delay(APP_BENCHMARK_FLASH_PAUSE_MS);
    }
  }
#else
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint8_t rx_byte = 0u;
    uart_frame_t frame;

    if (HAL_UART_Receive(&huart2, &rx_byte, 1u, APP_UART_RX_TIMEOUT_MS) == HAL_OK) {
      if (uart_protocol_process_byte(&g_protocol, rx_byte, &frame)) {
        app_handle_frame(&frame);
      } else if (g_protocol.error_code != 0u) {
        app_send_nack(g_protocol.error_code);
        g_protocol.error_code = 0u;
      }
    }
  }
  /* USER CODE END 3 */
#endif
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL12;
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
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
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
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();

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
