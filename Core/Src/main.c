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
#include "cmsis_os.h"
#include "dma.h"
#include "i2c.h"
#include "spi.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "mpu6050.h"
#include "bmp5.h"       
#include "bmp5_hal.h"   
#include "sys_def.h"      
#include "task_sensor.h"  
#include "task_tx.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
#define ACCEL_SENSITIVITY 16384.0f // 对应 ±2g
#define GYRO_SENSITIVITY  16.4f    // 对应 ±2000 dps (GYRO_CONFIG = 0x18)

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
// 全局状态池
volatile System_Health_t sys_health = {0};
volatile MultiModal_State_t sensor_data_pool = {0};

/* --- 跨任务全局变量 --- */
uint16_t imu_addr1 = 0; 
uint16_t imu_addr2 = 0;
uint16_t imu_addr3 = 0;

int16_t ax, ay, az, gx, gy, gz;
float AccX_g, AccY_g, AccZ_g, GyroX_dps, GyroY_dps, GyroZ_dps;

int16_t ax2, ay2, az2, gx2, gy2, gz2;
float AccX_g2, AccY_g2, AccZ_g2, GyroX_dps2, GyroY_dps2, GyroZ_dps2;

int16_t ax3, ay3, az3, gx3, gy3, gz3;
float AccX_g3, AccY_g3, AccZ_g3, GyroX_dps3, GyroY_dps3, GyroZ_dps3;

// BMP580 片选硬件配置
Bmp5_Hal_Config_t cs1 = { .hspi = &hspi1, .cs_port = GPIOC, .cs_pin = SPI1_CS1_Pin };
Bmp5_Hal_Config_t cs2 = { .hspi = &hspi1, .cs_port = GPIOC, .cs_pin = SPI1_CS2_Pin };
Bmp5_Hal_Config_t cs3 = { .hspi = &hspi1, .cs_port = GPIOB, .cs_pin = SPI1_CS3_Pin };
Bmp5_Hal_Config_t cs4 = { .hspi = &hspi1, .cs_port = GPIOB, .cs_pin = SPI1_CS4_Pin };
Bmp5_Hal_Config_t cs5 = { .hspi = &hspi1, .cs_port = GPIOF, .cs_pin = SPI1_CS5_Pin };
Bmp5_Hal_Config_t cs6 = { .hspi = &hspi1, .cs_port = GPIOF, .cs_pin = SPI1_CS6_Pin };
Bmp5_Hal_Config_t cs7 = { .hspi = &hspi1, .cs_port = GPIOF, .cs_pin = SPI1_CS7_Pin };
Bmp5_Hal_Config_t cs8 = { .hspi = &hspi1, .cs_port = GPIOF, .cs_pin = SPI1_CS8_Pin };
Bmp5_Hal_Config_t cs9  = { .hspi = &hspi2, .cs_port = GPIOD, .cs_pin = SPI2_CS9_Pin };
Bmp5_Hal_Config_t cs10 = { .hspi = &hspi2, .cs_port = GPIOD, .cs_pin = SPI2_CS10_Pin };
Bmp5_Hal_Config_t cs11 = { .hspi = &hspi2, .cs_port = GPIOD, .cs_pin = SPI2_CS11_Pin };
Bmp5_Hal_Config_t cs12 = { .hspi = &hspi2, .cs_port = GPIOD, .cs_pin = SPI2_CS12_Pin };

// 推拉力计底层缓冲区
uint8_t rx2_byte;           
char rx2_buffer[64];        
uint8_t rx2_idx = 0;        
float isr_current_force = 0.0f;
volatile uint8_t isr_force_updated = 0;

// ==========================================
// 全局变量
// ==========================================
// BMP580 设备句柄
struct bmp5_dev dev_s1, dev_s2, dev_s3, dev_s4;
struct bmp5_dev dev_s5, dev_s6, dev_s7, dev_s8;
struct bmp5_dev dev_s9, dev_s10, dev_s11, dev_s12;

// BMP580 配置结构体
struct bmp5_osr_odr_press_config osr_cfg_s1, osr_cfg_s2, osr_cfg_s3, osr_cfg_s4;
struct bmp5_osr_odr_press_config osr_cfg_s5, osr_cfg_s6, osr_cfg_s7, osr_cfg_s8;
struct bmp5_osr_odr_press_config osr_cfg_s9, osr_cfg_s10, osr_cfg_s11, osr_cfg_s12;

// BMP580 数据结构体
struct bmp5_sensor_data data_s1, data_s2, data_s3, data_s4;
struct bmp5_sensor_data data_s5, data_s6, data_s7, data_s8;
struct bmp5_sensor_data data_s9, data_s10, data_s11, data_s12;
// ==========================================

extern SPI_HandleTypeDef hspi1;
extern SPI_HandleTypeDef hspi2;
extern I2C_HandleTypeDef hi2c1;
extern I2C_HandleTypeDef hi2c2;
extern I2C_HandleTypeDef hi2c3;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void MX_FREERTOS_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static int8_t set_config(struct bmp5_osr_odr_press_config *osr_odr_press_cfg, struct bmp5_dev *dev) 
{
    int8_t rslt;
    rslt = bmp5_set_power_mode(BMP5_POWERMODE_STANDBY, dev);
    rslt = bmp5_get_osr_odr_press_config(osr_odr_press_cfg, dev);
    
    osr_odr_press_cfg->odr = BMP5_ODR_240_HZ;
    osr_odr_press_cfg->press_en = BMP5_ENABLE;
    osr_odr_press_cfg->osr_t = BMP5_OVERSAMPLING_1X;
    osr_odr_press_cfg->osr_p = BMP5_OVERSAMPLING_4X;
    rslt = bmp5_set_osr_odr_press_config(osr_odr_press_cfg, dev);
    
    struct bmp5_int_source_select int_source;
    int_source.drdy_en = BMP5_ENABLE;       
    int_source.fifo_full_en = BMP5_DISABLE;
    int_source.fifo_thres_en = BMP5_DISABLE;
    int_source.oor_press_en = BMP5_DISABLE;
    rslt = bmp5_int_source_select(&int_source, dev);
    
    rslt = bmp5_set_power_mode(BMP5_POWERMODE_NORMAL, dev);
    return rslt;
}

uint16_t Smart_MPU6050_Init(I2C_HandleTypeDef *hi2c, uint8_t finger_id)
{
    uint8_t chip_id = 0;
    uint16_t target_addr = 0;
    printf("\r\n--- Sniffing Finger %d MPU6050 ---\r\n", finger_id);
    if (HAL_I2C_Mem_Read(hi2c, 0xD0, 0x75, 1, &chip_id, 1, 100) == HAL_OK && (chip_id == 0x68 || chip_id == 0x69)) {
        target_addr = 0xD0;
    } 
    else if (HAL_I2C_Mem_Read(hi2c, 0xD2, 0x75, 1, &chip_id, 1, 100) == HAL_OK && (chip_id == 0x68 || chip_id == 0x69)) {
        target_addr = 0xD2;
    } 
    else { return 0; }
    
    if (MPU6050_Init(hi2c, target_addr) == HAL_OK) { return target_addr; } 
    else { return 0; }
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
  MX_I2C1_Init();
  MX_I2C2_Init();
  MX_I2C3_Init();
  MX_SPI1_Init();
  MX_SPI2_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  // 1. 初始化推拉力计异步中断接收
  HAL_UART_Receive_IT(&huart2, &rx2_byte, 1);

  // 2. 初始化 BMP580 硬件层绑定
  struct bmp5_dev* dev_ptrs[12] = {&dev_s1, &dev_s2, &dev_s3, &dev_s4, &dev_s5, &dev_s6, &dev_s7, &dev_s8, &dev_s9, &dev_s10, &dev_s11, &dev_s12};
  Bmp5_Hal_Config_t* cs_ptrs[12] = {&cs1, &cs2, &cs3, &cs4, &cs5, &cs6, &cs7, &cs8, &cs9, &cs10, &cs11, &cs12};
  
  for(int i=0; i<12; i++) {
      dev_ptrs[i]->read = bmp5_spi_read_hal;
      dev_ptrs[i]->write = bmp5_spi_write_hal;
      dev_ptrs[i]->delay_us = bmp5_delay_us_hal;
      dev_ptrs[i]->intf = BMP5_SPI_INTF;
      dev_ptrs[i]->intf_ptr = cs_ptrs[i];
  }

  // 3. 硬件级复位与参数写入
  uint8_t soft_reset_cmd = 0xB6;
  for(int i=0; i<12; i++) { bmp5_spi_write_hal(0x7E, &soft_reset_cmd, 1, cs_ptrs[i]); }
  HAL_Delay(10); 
  
  set_config(&osr_cfg_s1, &dev_s1); set_config(&osr_cfg_s2, &dev_s2); set_config(&osr_cfg_s3, &dev_s3); set_config(&osr_cfg_s4, &dev_s4);
  set_config(&osr_cfg_s5, &dev_s5); set_config(&osr_cfg_s6, &dev_s6); set_config(&osr_cfg_s7, &dev_s7); set_config(&osr_cfg_s8, &dev_s8);
  set_config(&osr_cfg_s9, &dev_s9); set_config(&osr_cfg_s10, &dev_s10); set_config(&osr_cfg_s11, &dev_s11); set_config(&osr_cfg_s12, &dev_s12);
  
  // 4. MPU6050 智能嗅探
  imu_addr1 = Smart_MPU6050_Init(&hi2c1, 1);
  imu_addr2 = Smart_MPU6050_Init(&hi2c2, 2);
  imu_addr3 = Smart_MPU6050_Init(&hi2c3, 3);
  
  /* USER CODE END 2 */

  /* CMSIS 要先初始化内核再创建队列和任务；队列必须先于两个应用任务建立。 */
  osKernelInitialize();
  SampleQueue_Init();
  SensorTask_Init();
  TxTask_Init();
  MX_FREERTOS_Init();

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */
  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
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
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 168;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
int fputc(int ch, FILE *f) {
    HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, 0xFFFF);
    return ch;
}
// 导入task_tx.c里定义的任务句柄
extern osThreadId_t TxTaskHandle;

// 当 UART 的 DMA 发送彻底完成时，HAL 库会自动跳进这个函数
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        // 如果是 UART1 发送完成，给 TxTask 发送一个唤醒信号
        // 注意：因为这是在中断 (ISR) 里，所以必须用 RTOS 提供的安全 API，或者确保不会引发上下文错误。
        // osThreadFlagsSet 是支持在中断中调用的。
        if (TxTaskHandle != NULL) {
            osThreadFlagsSet(TxTaskHandle, UART_TX_DONE_FLAG);
        }
    }
}

/* UART/DMA 出错时唤醒发送任务，由发送任务中止卡住的传输并记录错误。 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if ((huart->Instance == USART1) && (TxTaskHandle != NULL)) {
        osThreadFlagsSet(TxTaskHandle, UART_TX_ERROR_FLAG);
    }
}

//推拉力计异步中断接收回调
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        if (rx2_idx < 63) { rx2_buffer[rx2_idx++] = rx2_byte; } 
        else { rx2_idx = 0; }

        if (rx2_idx >= 7)
        {
            if (rx2_buffer[3] == '.') 
            {
                rx2_buffer[7] = '\0';             
                isr_current_force = atof(rx2_buffer); 
                isr_force_updated = 1;                
                rx2_idx = 0; 
            }
            else 
            {
                for (int i = 0; i < rx2_idx - 1; i++) {
                    rx2_buffer[i] = rx2_buffer[i + 1];
                }
                rx2_idx--; 
            }
        }
        HAL_UART_Receive_IT(&huart2, &rx2_byte, 1);
    }
}
/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM4 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM4) {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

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
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
