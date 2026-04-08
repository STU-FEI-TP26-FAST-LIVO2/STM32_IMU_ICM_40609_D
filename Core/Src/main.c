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
#include "C6DOFIMU24_Registers.h"
#include "IMU.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
//
//typedef struct
//{
//	float x;                        /**< X axis. */
//	float y;                        /**< Y axis. */
//	float z;                        /**< Z axis. */
//
//} c6dofimu24_axes_t;
//
///**
// * @brief 6DOF IMU 24 Click data structure.
// * @details Data object definition of 6DOF IMU 24 Click driver.
// */
//typedef struct
//{
//	c6dofimu24_axes_t gyro;         /**< Gyro data. */
//	c6dofimu24_axes_t accel;        /**< Accel data. */
//	float temperature;              /**< Temperature data. */
//
//} c6dofimu24_data_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
//#define C6DOFIMU24_DEVICE_ADDRESS					(0x69<<1)
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

uint8_t Buffer[100] = {0};
uint8_t Space[] = " - ";
uint8_t StartMSG[] = "Starting I2C Scanning: \r\n";
uint8_t EndMSG[] = "Done! \r\n\r\n";
c6dofimu24_data_t imu_data;

//float gyro_sens;
//float accel_sens;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_I2C1_Init(void);
///* USER CODE BEGIN PFP */
//HAL_StatusTypeDef c6dofimu24_reset()
//{
//	// Reset device
//	uint8_t data_write = C6DOFIMU24_DEVICE_CONFIG_SOFT_RESET;
//	HAL_StatusTypeDef status = HAL_I2C_Mem_Write
//					(&hi2c1,
//					C6DOFIMU24_DEVICE_ADDRESS,
//					C6DOFIMU24_REG0_DEVICE_CONFIG,
//					1,
//					&data_write,
//					1,
//					100);
//
//	if(status != HAL_OK)
//		return status;
//
//	HAL_Delay(100);
//
//	uint8_t data_read = 0;
//	status = HAL_I2C_Mem_Read
//					(&hi2c1,
//					C6DOFIMU24_DEVICE_ADDRESS,
//					C6DOFIMU24_REG0_INT_STATUS,
//					1,
//					&data_read,
//					1,
//					100);
//
//	if(status != HAL_OK)
//		return status;
//
//	if(data_read & C6DOFIMU24_INT_STATUS_RESET_DONE)
//		return HAL_OK;
//
//	return HAL_ERROR;
//}
//
//HAL_StatusTypeDef c6dofimu24_ping()
//{
//    uint8_t who_am_i = 0;
//
//    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(
//                                &hi2c1,
//                                C6DOFIMU24_DEVICE_ADDRESS,
//                                C6DOFIMU24_REG0_WHO_AM_I,
//                                1,
//                                &who_am_i,
//                                1,
//                                100);
//
//    if (status != HAL_OK)
//        return status;
//
//    if (who_am_i == C6DOFIMU24_WHO_AM_I)
//        return HAL_OK;
//
//    return HAL_ERROR;
//}
//
//HAL_StatusTypeDef c6dofimu24_clear_data_ready()
//{
//    uint8_t status = 0;
//
//    return HAL_I2C_Mem_Read(
//                &hi2c1,
//                C6DOFIMU24_DEVICE_ADDRESS,
//                C6DOFIMU24_REG0_INT_STATUS,
//                1,
//                &status,
//                1,
//                100);
//}
//
//HAL_StatusTypeDef c6dofimu24_set_gyro_fs_odr(uint8_t fs_sel, uint8_t odr)
//{
//    uint8_t reg_data = 0;
//
//    if ((fs_sel > C6DOFIMU24_GYRO_FS_SEL_2000DPS) || (odr > C6DOFIMU24_GYRO_ODR_32000HZ))
//        return HAL_ERROR;
//
//    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(
//                                &hi2c1,
//                                C6DOFIMU24_DEVICE_ADDRESS,
//                                C6DOFIMU24_REG0_GYRO_CONFIG0,
//                                1,
//                                &reg_data,
//                                1,
//                                100);
//
//    if (status != HAL_OK)
//        return status;
//
//    reg_data &= ~(C6DOFIMU24_GYRO_CONFIG0_FS_SEL_MASK | C6DOFIMU24_GYRO_CONFIG0_ODR_MASK);
//    reg_data |= (((C6DOFIMU24_GYRO_FS_SEL_2000DPS - fs_sel) << 5) & C6DOFIMU24_GYRO_CONFIG0_FS_SEL_MASK);
//
//    if (odr < C6DOFIMU24_GYRO_ODR_500HZ)
//    {
//        reg_data |= ((C6DOFIMU24_GYRO_CONFIG0_ODR_12_5HZ - odr) & C6DOFIMU24_GYRO_CONFIG0_ODR_MASK);
//    }
//    else if (odr > C6DOFIMU24_GYRO_ODR_500HZ)
//    {
//        reg_data |= ((C6DOFIMU24_GYRO_CONFIG0_ODR_12_5HZ - odr + 1) & C6DOFIMU24_GYRO_CONFIG0_ODR_MASK);
//    }
//    else
//    {
//        reg_data |= C6DOFIMU24_GYRO_CONFIG0_ODR_500HZ;
//    }
//
//    status = HAL_I2C_Mem_Write(
//                &hi2c1,
//                C6DOFIMU24_DEVICE_ADDRESS,
//                C6DOFIMU24_REG0_GYRO_CONFIG0,
//                1,
//                &reg_data,
//                1,
//                100);
//
//    if (status != HAL_OK)
//        return status;
//
//    gyro_sens = (float)C6DOFIMU24_GYRO_DATA_RES / (C6DOFIMU24_GYRO_MIN_DPS * (1 << fs_sel));
//
//    return HAL_OK;
//}
//
//HAL_StatusTypeDef c6dofimu24_set_accel_fs_odr(uint8_t fs_sel, uint8_t odr)
//{
//    uint8_t reg_data = 0;
//
//    if ((fs_sel > C6DOFIMU24_ACCEL_FS_SEL_32G) || (odr > C6DOFIMU24_ACCEL_ODR_32000HZ))
//        return HAL_ERROR;
//
//    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(
//                                &hi2c1,
//                                C6DOFIMU24_DEVICE_ADDRESS,
//                                C6DOFIMU24_REG0_ACCEL_CONFIG0,
//                                1,
//                                &reg_data,
//                                1,
//                                100);
//
//    if (status != HAL_OK)
//        return status;
//
//    reg_data &= ~(C6DOFIMU24_ACCEL_CONFIG0_FS_SEL_MASK | C6DOFIMU24_ACCEL_CONFIG0_ODR_MASK);
//    reg_data |= (((C6DOFIMU24_ACCEL_FS_SEL_32G - fs_sel) << 5) & C6DOFIMU24_ACCEL_CONFIG0_FS_SEL_MASK);
//
//    if (odr < C6DOFIMU24_ACCEL_ODR_500HZ)
//    {
//        reg_data |= ((C6DOFIMU24_ACCEL_CONFIG0_ODR_1_5625HZ - odr) & C6DOFIMU24_GYRO_CONFIG0_ODR_MASK);
//    }
//    else if (odr > C6DOFIMU24_ACCEL_ODR_500HZ)
//    {
//        reg_data |= ((C6DOFIMU24_ACCEL_CONFIG0_ODR_1_5625HZ - odr + 1) & C6DOFIMU24_GYRO_CONFIG0_ODR_MASK);
//    }
//    else
//    {
//        reg_data |= C6DOFIMU24_ACCEL_CONFIG0_ODR_500HZ;
//    }
//
//    status = HAL_I2C_Mem_Write(
//                &hi2c1,
//                C6DOFIMU24_DEVICE_ADDRESS,
//                C6DOFIMU24_REG0_ACCEL_CONFIG0,
//                1,
//                &reg_data,
//                1,
//                100);
//
//    if (status != HAL_OK)
//        return status;
//
//    accel_sens = (float)C6DOFIMU24_ACCEL_DATA_RES / (C6DOFIMU24_ACCEL_MIN_G << fs_sel);
//
//    return HAL_OK;
//}
//
//HAL_StatusTypeDef c6dofimu24_read_gyro(c6dofimu24_axes_t *gyro)
//{
//    uint8_t data_buf[6] = {0};
//
//    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(
//                                &hi2c1,
//                                C6DOFIMU24_DEVICE_ADDRESS,
//                                C6DOFIMU24_REG0_GYRO_DATA_X1,
//                                1,
//                                data_buf,
//                                6,
//                                100);
//
//    if (status != HAL_OK)
//        return status;
//
//    int16_t raw_data;
//
//    raw_data = ((int16_t)data_buf[0] << 8) | data_buf[1];
//    gyro->x = (float)raw_data / gyro_sens;
//
//    raw_data = ((int16_t)data_buf[2] << 8) | data_buf[3];
//    gyro->y = (float)raw_data / gyro_sens;
//
//    raw_data = ((int16_t)data_buf[4] << 8) | data_buf[5];
//    gyro->z = (float)raw_data / gyro_sens;
//
//    return HAL_OK;
//}
//
//HAL_StatusTypeDef c6dofimu24_read_accel(c6dofimu24_axes_t *accel)
//{
//    uint8_t data_buf[6] = {0};
//
//    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(
//                                &hi2c1,
//                                C6DOFIMU24_DEVICE_ADDRESS,
//                                C6DOFIMU24_REG0_ACCEL_DATA_X1,
//                                1,
//                                data_buf,
//                                6,
//                                100);
//
//    if (status != HAL_OK)
//        return status;
//
//    int16_t raw_data;
//
//    raw_data = ((int16_t)data_buf[0] << 8) | data_buf[1];
//    accel->x = (float)raw_data / accel_sens;
//
//    raw_data = ((int16_t)data_buf[2] << 8) | data_buf[3];
//    accel->y = (float)raw_data / accel_sens;
//
//    raw_data = ((int16_t)data_buf[4] << 8) | data_buf[5];
//    accel->z = (float)raw_data / accel_sens;
//
//    return HAL_OK;
//}
//
//HAL_StatusTypeDef c6dofimu24_read_temperature(float *temperature)
//{
//    uint8_t data_buf[2] = {0};
//
//    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(
//                                &hi2c1,
//                                C6DOFIMU24_DEVICE_ADDRESS,
//                                C6DOFIMU24_REG0_TEMP_DATA1,
//                                1,
//                                data_buf,
//                                2,
//                                100);
//
//    if (status != HAL_OK)
//        return status;
//
//    int16_t raw_data = ((int16_t)data_buf[0] << 8) | data_buf[1];
//    *temperature = ((float)raw_data / C6DOFIMU24_TEMP_RES) + C6DOFIMU24_TEMP_OFFSET;
//
//    return HAL_OK;
//}
//
//HAL_StatusTypeDef c6dofimu24_read_data(c6dofimu24_data_t *data_out)
//{
//    uint8_t data_buf[14] = {0};
//
//    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(
//                                &hi2c1,
//                                C6DOFIMU24_DEVICE_ADDRESS,
//                                C6DOFIMU24_REG0_TEMP_DATA1,
//                                1,
//                                data_buf,
//                                14,
//                                100);
//
//    if (status != HAL_OK)
//        return status;
//
//    int16_t raw_data;
//
//    raw_data = ((int16_t)data_buf[0] << 8) | data_buf[1];
//    data_out->temperature = ((float)raw_data / C6DOFIMU24_TEMP_RES) + C6DOFIMU24_TEMP_OFFSET;
//
//    raw_data = ((int16_t)data_buf[2] << 8) | data_buf[3];
//    data_out->accel.x = (float)raw_data / accel_sens;
//
//    raw_data = ((int16_t)data_buf[4] << 8) | data_buf[5];
//    data_out->accel.y = (float)raw_data / accel_sens;
//
//    raw_data = ((int16_t)data_buf[6] << 8) | data_buf[7];
//    data_out->accel.z = (float)raw_data / accel_sens;
//
//    raw_data = ((int16_t)data_buf[8] << 8) | data_buf[9];
//    data_out->gyro.x = (float)raw_data / gyro_sens;
//
//    raw_data = ((int16_t)data_buf[10] << 8) | data_buf[11];
//    data_out->gyro.y = (float)raw_data / gyro_sens;
//
//    raw_data = ((int16_t)data_buf[12] << 8) | data_buf[13];
//    data_out->gyro.z = (float)raw_data / gyro_sens;
//
//    return HAL_OK;
//}
//
//HAL_StatusTypeDef c6dofimu24_default_cfg()
//{
//    HAL_StatusTypeDef status;
//    uint8_t reg_data = 0;
//
//    // Reset device and check communication
//    status = c6dofimu24_reset();
//    if (status != HAL_OK)
//        return status;
//
//    HAL_Delay(100);
//
//    status = c6dofimu24_ping();
//    if (status != HAL_OK)
//        return status;
//
//    // Configure interrupt (INT1)
//    status = HAL_I2C_Mem_Read(
//                &hi2c1,
//                C6DOFIMU24_DEVICE_ADDRESS,
//                C6DOFIMU24_REG0_INT_CONFIG,
//                1,
//                &reg_data,
//                1,
//                100);
//    if (status != HAL_OK)
//        return status;
//
//    reg_data &= ~(C6DOFIMU24_INT_CONFIG_INT1_MODE_MASK |
//                  C6DOFIMU24_INT_CONFIG_INT1_DRV_MASK |
//                  C6DOFIMU24_INT_CONFIG_INT1_POL_MASK);
//
//    // config interrupt 1 in Latch mode, Push-pull, Active low
//    reg_data |= (C6DOFIMU24_INT_CONFIG_INT1_MODE_LATCH |
//                 C6DOFIMU24_INT_CONFIG_INT1_DRV_PP |
//                 C6DOFIMU24_INT_CONFIG_INT1_POL_LOW);
//
//    status = HAL_I2C_Mem_Write(
//                &hi2c1,
//                C6DOFIMU24_DEVICE_ADDRESS,
//                C6DOFIMU24_REG0_INT_CONFIG,
//                1,
//                &reg_data,
//                1,
//                100);
//    if (status != HAL_OK)
//        return status;
//
//    // INT_CONFIG1
//    status = HAL_I2C_Mem_Read(
//                &hi2c1,
//                C6DOFIMU24_DEVICE_ADDRESS,
//                C6DOFIMU24_REG0_INT_CONFIG1,
//                1,
//                &reg_data,
//                1,
//                100);
//    if (status != HAL_OK)
//        return status;
//
//    reg_data &= ~C6DOFIMU24_INT_CONFIG1_ASYNC_RESET_MASK;
//    reg_data |= C6DOFIMU24_INT_CONFIG1_ASYNC_RESET_DIS;
//
//    status = HAL_I2C_Mem_Write(
//                &hi2c1,
//                C6DOFIMU24_DEVICE_ADDRESS,
//                C6DOFIMU24_REG0_INT_CONFIG1,
//                1,
//                &reg_data,
//                1,
//                100);
//    if (status != HAL_OK)
//        return status;
//
//    // Enable data ready interrupt
//    uint8_t int_src = C6DOFIMU24_INT_SOURCE0_UI_DRDY_INT1_EN;
//    status = HAL_I2C_Mem_Write(
//                &hi2c1,
//                C6DOFIMU24_DEVICE_ADDRESS,
//                C6DOFIMU24_REG0_INT_SOURCE0,
//                1,
//                &int_src,
//                1,
//                100);
//    if (status != HAL_OK)
//        return status;
//
//    // Configure gyro and accel (reuse your functions)
//    status = c6dofimu24_set_gyro_fs_odr(
//                C6DOFIMU24_GYRO_FS_SEL_2000DPS,
//                C6DOFIMU24_GYRO_ODR_12_5HZ);
//    if (status != HAL_OK)
//        return status;
//
//    status = c6dofimu24_set_accel_fs_odr(
//                C6DOFIMU24_ACCEL_FS_SEL_4G,
//                C6DOFIMU24_ACCEL_ODR_12_5HZ);
//    if (status != HAL_OK)
//        return status;
//
//    // Power management (enable gyro + accel LN mode)
//    status = HAL_I2C_Mem_Read(
//                &hi2c1,
//                C6DOFIMU24_DEVICE_ADDRESS,
//                C6DOFIMU24_REG0_PWR_MGMT0,
//                1,
//                &reg_data,
//                1,
//                100);
//    if (status != HAL_OK)
//        return status;
//
//    reg_data &= ~(C6DOFIMU24_PWR_MGMT0_GYRO_MODE_MASK |
//                  C6DOFIMU24_PWR_MGMT0_ACCEL_MODE_MASK);
//
//    reg_data |= (C6DOFIMU24_PWR_MGMT0_GYRO_MODE_LN |
//                 C6DOFIMU24_PWR_MGMT0_ACCEL_MODE_LN);
//
//    status = HAL_I2C_Mem_Write(
//                &hi2c1,
//                C6DOFIMU24_DEVICE_ADDRESS,
//                C6DOFIMU24_REG0_PWR_MGMT0,
//                1,
//                &reg_data,
//                1,
//                100);
//    if (status != HAL_OK)
//        return status;
//
//    HAL_Delay(100);
//
//    return HAL_OK;
//}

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
    uint8_t i = 0, ret;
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
  /* USER CODE BEGIN 2 */

  HAL_Delay(1000);

  /*-[ I2C Bus Scanning ]-*/
  HAL_UART_Transmit(&huart2, StartMSG, sizeof(StartMSG), 10000);
  for(i=0x67; i<128; i++)
  {
	  ret = HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(i<<1), 3, 5);
//	  if (ret != HAL_OK) /* No ACK Received At That Address */
//	  {
//		  HAL_UART_Transmit(&huart2, Space, sizeof(Space), 10000);
//	  }
//	  else if(ret == HAL_OK)
//	  {
//
//
//	  }
	  sprintf(Buffer, "0x%X - response: %d\n\0", i, ret);
	  HAL_UART_Transmit(&huart2, Buffer, strlen(Buffer), 10000);
  }
  HAL_UART_Transmit(&huart2, EndMSG, sizeof(EndMSG), 10000);
  /*--[ Scanning Done ]--*/

  uint8_t reg_WHOAMI = 0x75;
  uint8_t reg_CONFIG = 0x14;
  uint8_t dev_DATA = 0;

  ret = HAL_I2C_Mem_Read(&hi2c1, (0x69<<1), reg_WHOAMI, 1, &dev_DATA, 1, 100);

  sprintf(Buffer, "\nReading returned %d, data from register is 0x%X\n\0", ret, dev_DATA);
  HAL_UART_Transmit(&huart2, Buffer, strlen(Buffer), 10000);

  HAL_StatusTypeDef status = c6dofimu24_default_cfg();

  sprintf(Buffer, "Configuring IMU returned %d\n\0", status);
  HAL_UART_Transmit(&huart2, Buffer, strlen(Buffer), 10000);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  ret = HAL_I2C_Mem_Read(&hi2c1, (0x69<<1), reg_CONFIG, 1, &dev_DATA, 1, 100);
	  sprintf(Buffer, "\nReading config returned %d, data from register is 0x%X\n\0", ret, dev_DATA);
	  HAL_UART_Transmit(&huart2, Buffer, strlen(Buffer), 10000);
	  c6dofimu24_read_data(&imu_data);
	  c6dofimu24_clear_data_ready(); // else it stays pulled low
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_I2C1;
  PeriphClkInit.I2c1ClockSelection = RCC_I2C1CLKSOURCE_HSI;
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
  hi2c1.Init.Timing = 0x00201D2B;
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
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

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
