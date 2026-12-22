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
#include "dma.h"
#include "spi.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "imu.h"
#include "imu_calib.h"
#include "mahony.h"
#include "log_usb.h"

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

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/**
  * @brief  Configures the DWT block for counting CPU cycles.
  */
static void dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk; /* Enable the DWT block     */
    DWT->CYCCNT       = 0;                          /* Reset the cycle counter  */
    DWT->CTRL        |= DWT_CTRL_CYCCNTENA_Msk;     /* Enable the cycle counter */
}

/* IRQHandler Callbacks -----------------------*/
/**
  * @brief  Handles GPIO external interrupt callbacks.
  * @param  GPIO_Pin  Pin that triggered the interrupt
  */
void HAL_GPIO_EXTI_Callback(const uint16_t GPIO_Pin)
{
    /* EXTI line 0 (pin PB0) - sensor INT2 data-ready interrupt */
    if (GPIO_Pin == IMU_EXTI_Pin) {
        imu_drdy_irq();
    }
}

/**
  * @brief  Handles the SPI TX/RX complete interrupt callbacks.
  * @param  hspi  Pointer to the SPI handle structure
  */
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    /* SPI1 DMA transfer complete interrupt */
    if (hspi->Instance == SPI1) {
        imu_dma_cplt_irq();
    }
}

/**
  * @brief  Handles the SPI error interrupt callbacks.
  * @param  hspi  Pointer to the SPI handle structure
  */
void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
    /* SPI1 error interrupt */
    if (hspi->Instance == SPI1) {
        imu_dma_error_irq(hspi->ErrorCode);
    }
}


// todo: these variables are temporary for debug purposes
volatile imu_status_t status;
volatile uint32_t imu_data_ready_counter = 0;

volatile imu_raw_data_t debug_raw_data;
volatile imu_data_t debug_data;
volatile uint32_t debug_new_samples;

static imu_calib_t calib;
static imu_calib_status_t calib_status;

static mahony_t debug_mahony;
static mahony_status_t mahony_status;
static float roll;
static float pitch;

static usb_pfd_log_t pfd_log;

static float gx;
static float gy;
static float gz;
static float ax;
static float ay;
static float az;

// todo: temp debug logs
static imu_logs_t logs;
static uint32_t drdy_counter      = 0;
static uint32_t overrun_counter   = 0;
static uint32_t dma_cplt_counter  = 0;
static uint32_t dma_error_counter = 0;
volatile uint32_t invalid_dt_counter = 0;

uint32_t next_tick;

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
  dwt_init();
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_SPI1_Init();
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 2 */
    HAL_Delay(50);
    status = imu_init();
    if (status == IMU_OK) {
        HAL_GPIO_WritePin(LED_BLUE_GPIO_Port, LED_BLUE_Pin, GPIO_PIN_RESET);
        HAL_Delay(1000);
        HAL_GPIO_WritePin(LED_BLUE_GPIO_Port, LED_BLUE_Pin, GPIO_PIN_SET);
    }

    // sensor start
    status = imu_start();

    HAL_Delay(500);

    do {
        HAL_Delay(500);
        HAL_GPIO_WritePin(LED_BLUE_GPIO_Port, LED_BLUE_Pin, GPIO_PIN_RESET);
        calib_status = imu_calibrate_startup(&calib);
        HAL_GPIO_WritePin(LED_BLUE_GPIO_Port, LED_BLUE_Pin, GPIO_PIN_SET);
    } while (calib_status != CALIB_OK);

    mahony_status = mahony_init(&debug_mahony);

    next_tick = DWT->CYCCNT;
    uint32_t pfd_tick = HAL_GetTick();
    uint32_t log_tick = HAL_GetTick();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1) {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

      if ((int32_t)(DWT->CYCCNT - next_tick) >= 0) {
          next_tick += SystemCoreClock / 1000u;

          imu_raw_data_t raw;
          imu_data_t    data;

          if (imu_get_raw_data(&raw) && imu_get_data(&raw, &data, &calib)) {
              debug_data = data;
          }

          if (!debug_data.dt_valid) {
              invalid_dt_counter++;
          }

          float dt = data.dt;
          gx = data.gyro_dps[0];
          gy = data.gyro_dps[1];
          gz = data.gyro_dps[2];
          ax = data.accel_g[0];
          ay = data.accel_g[1];
          az = data.accel_g[2];

          mahony_status = mahony_update(&debug_mahony, &data);
          if (mahony_status == MAHONY_OK) {
              mahony_get_roll_pitch(&debug_mahony, &roll, &pitch);
              pfd_log.roll = roll;
              pfd_log.pitch = pitch;

              usb_mahony_log_t log;

              log.dt = dt;
              log.gyro_dps[0] = gx;
              log.gyro_dps[1] = gy;
              log.gyro_dps[2] = gz;
              log.accel_g[0] = ax;
              log.accel_g[1] = ay;
              log.accel_g[2] = az;
              log.roll = roll;
              log.pitch = pitch;

              usb_mahony_log_push(&log);
          }
      }

      if (HAL_GetTick() - pfd_tick >= 20u) {
          pfd_tick = HAL_GetTick();
          usb_pfd_log_push(&pfd_log);
      }

      usb_mahony_log_flush();
      usb_pfd_log_flush();

      if (HAL_GetTick() - log_tick >= 1000) {
          imu_get_logs(&logs);
          drdy_counter = logs.drdy_count;
          overrun_counter = logs.overrun_count;
          dma_cplt_counter = logs.dma_cplt_count;
          dma_error_counter = logs.dma_error_count;
      }

      if (status != IMU_OK) {
          HAL_GPIO_WritePin(LED_BLUE_GPIO_Port, LED_BLUE_Pin, GPIO_PIN_SET);

          for (int i = 0; i < (int) status; i++) {
              HAL_GPIO_WritePin(LED_BLUE_GPIO_Port, LED_BLUE_Pin, GPIO_PIN_RESET);
              HAL_Delay(150);
              HAL_GPIO_WritePin(LED_BLUE_GPIO_Port, LED_BLUE_Pin, GPIO_PIN_SET);
              HAL_Delay(150);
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 192;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }

  /** Enables the Clock Security System
  */
  HAL_RCC_EnableCSS();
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
    while (1) {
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
