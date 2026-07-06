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
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define BQ76942_ADDR  0x10

#define DM_VCELL_MODE       0x9304 // Vcell mode

// CONFIG_UPDATE mode
#define CMD_SET_CFGUPDATE   0x0090
#define CMD_EXIT_CFGUPDATE  0x0092
#define BATT_STATUS_REG     0x12
#define BATT_CFGUPDATE      0x0001


// Protection
#define DM_ENABLED_PROT_A      0x9261
#define DM_ENABLED_PROT_B      0x9262
#define DM_ENABLED_PROT_C      0x9263

// FET control
#define CMD_FET_ENABLE      0x0022
#define CMD_ALL_FETS_ON        0x0096

#define DM_BALANCING_CONFIGURATION   0x9335 // Cell balancing
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
volatile uint16_t cell1, cell2, cell3, cell4, cell5, cell6;
volatile uint16_t stack_voltage_raw;
volatile int16_t current_raw;
volatile int16_t int_temp_raw;

volatile HAL_StatusTypeDef i2c_status;
volatile uint32_t i2c_error;
volatile HAL_StatusTypeDef bq_ready;

//volatile uint8_t found_addr = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_TIM2_Init(void);
static void MX_I2C1_Init(void);
/* USER CODE BEGIN PFP */
// Direct command read functions
uint8_t BQ_ReadU8(uint8_t reg);
uint16_t BQ_ReadU16(uint8_t reg);
int16_t BQ_ReadI16(uint8_t reg);

// Data Memory read/write functions
void BQ_WriteDataMemoryU8(uint16_t addr, uint8_t value);
uint8_t BQ_ReadDataMemoryU8(uint16_t addr);
void BQ_WriteDataMemoryU16(uint16_t addr, uint16_t value);
uint16_t BQ_ReadDataMemoryU16(uint16_t addr);

// BQ76942 configuration functions
void BQ_SetVcellMode(uint8_t cell_count);
void BQ_DisableCellBalancing(void);
void BQ_DisableProtections(void);
void BQ_EnableFETs(void);

// Subcommand / command helper functions
void BQ_WriteSubcommand(uint16_t subcmd);
uint8_t BQ_Checksum(uint16_t addr, uint8_t *data, uint8_t len);
uint8_t BQ_WaitCfgUpdate(uint8_t enter);


// Debug / UART helper functions
void UART_Print(char *msg);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* ============================================================
 * Direct Command Read Functions
 * ============================================================ */
uint8_t BQ_ReadU8(uint8_t reg)
{
    uint8_t data = 0;

    HAL_I2C_Mem_Read(&hi2c1, BQ76942_ADDR,
                     reg,
                     I2C_MEMADD_SIZE_8BIT,
                     &data,
                     1,
                     100);

    return data;
}
// Read 16-bit
uint16_t BQ_ReadU16(uint8_t reg)
{
    uint8_t data[2] = {0};

    i2c_status = HAL_I2C_Mem_Read(
        &hi2c1,
		BQ76942_ADDR,
        reg,
        I2C_MEMADD_SIZE_8BIT,
        data,
        2,
        100
    );

    i2c_error = HAL_I2C_GetError(&hi2c1);

    if (i2c_status != HAL_OK)
    {
        return 0xFFFF;
    }

    return data[0] | (data[1] << 8);
}
// Read signed 16-bit
int16_t BQ_ReadI16(uint8_t reg)
{
    return (int16_t)BQ_ReadU16(reg);
}
/* ============================================================
 * Data Memory Read / Write Functions
 * ============================================================ */
void BQ_WriteDataMemoryU8(uint16_t addr, uint8_t value)
{
    uint8_t addr_buf[2];
    uint8_t data_buf[1];
    uint8_t chk_len[2];

    addr_buf[0] = addr & 0xFF;
    addr_buf[1] = addr >> 8;

    data_buf[0] = value;

    chk_len[0] = BQ_Checksum(addr, data_buf, 1);
    chk_len[1] = 1 + 4;   // data 1 byte + addr 2 + checksum/len 2 = 5

    HAL_I2C_Mem_Write(&hi2c1, BQ76942_ADDR,
                      0x3E, I2C_MEMADD_SIZE_8BIT,
                      addr_buf, 2, 100);
    HAL_Delay(2);

    HAL_I2C_Mem_Write(&hi2c1, BQ76942_ADDR,
                      0x40, I2C_MEMADD_SIZE_8BIT,
                      data_buf, 1, 100);
    HAL_Delay(2);

    HAL_I2C_Mem_Write(&hi2c1, BQ76942_ADDR,
                      0x60, I2C_MEMADD_SIZE_8BIT,
                      chk_len, 2, 100);
    HAL_Delay(10);
}

uint8_t BQ_ReadDataMemoryU8(uint16_t addr)
{
    uint8_t addr_buf[2];
    uint8_t data = 0;

    addr_buf[0] = addr & 0xFF;
    addr_buf[1] = addr >> 8;

    HAL_I2C_Mem_Write(&hi2c1, BQ76942_ADDR,
                      0x3E, I2C_MEMADD_SIZE_8BIT,
                      addr_buf, 2, 100);

    HAL_Delay(10);

    HAL_I2C_Mem_Read(&hi2c1, BQ76942_ADDR,
                     0x40, I2C_MEMADD_SIZE_8BIT,
                     &data, 1, 100);

    return data;
}

void BQ_WriteDataMemoryU16(uint16_t addr, uint16_t value)
{
    uint8_t addr_buf[2];
    uint8_t data_buf[2];
    uint8_t chk_len[2];

    addr_buf[0] = (uint8_t)(addr & 0xFF);
    addr_buf[1] = (uint8_t)(addr >> 8);

    data_buf[0] = (uint8_t)(value & 0xFF);
    data_buf[1] = (uint8_t)(value >> 8);

    chk_len[0] = BQ_Checksum(addr, data_buf, 2);
    chk_len[1] = 2 + 4;   // data length + 0x3E/0x3F + 0x60/0x61 = 6

    HAL_I2C_Mem_Write(&hi2c1, BQ76942_ADDR,
                      0x3E, I2C_MEMADD_SIZE_8BIT,
                      addr_buf, 2, 100);

    HAL_Delay(2);

    HAL_I2C_Mem_Write(&hi2c1, BQ76942_ADDR,
                      0x40, I2C_MEMADD_SIZE_8BIT,
                      data_buf, 2, 100);

    HAL_Delay(2);

    HAL_I2C_Mem_Write(&hi2c1, BQ76942_ADDR,
                      0x60, I2C_MEMADD_SIZE_8BIT,
                      chk_len, 2, 100);

    HAL_Delay(10);
}

uint16_t BQ_ReadDataMemoryU16(uint16_t addr)
{
    uint8_t addr_buf[2];
    uint8_t data_buf[2];

    addr_buf[0] = addr & 0xFF;
    addr_buf[1] = addr >> 8;

    HAL_I2C_Mem_Write(&hi2c1, BQ76942_ADDR,
                      0x3E, I2C_MEMADD_SIZE_8BIT,
                      addr_buf, 2, 100);

    HAL_Delay(10);

    HAL_I2C_Mem_Read(&hi2c1, BQ76942_ADDR,
                     0x40, I2C_MEMADD_SIZE_8BIT,
                     data_buf, 2, 100);

    return data_buf[0] | (data_buf[1] << 8);
}
/* ============================================================
 * BQ76942 Configuration Functions
 * ============================================================ */

void BQ_DisableProtections(void)
{
    char buf[120];

    BQ_WriteSubcommand(CMD_SET_CFGUPDATE);
    if (!BQ_WaitCfgUpdate(1))
    {
        UART_Print("CFGUPDATE enter failed\r\n");
        return;
    }

    // Disable all primary protections for debugging
    BQ_WriteDataMemoryU8(DM_ENABLED_PROT_A, 0x00);
    BQ_WriteDataMemoryU8(DM_ENABLED_PROT_B, 0x00);
    BQ_WriteDataMemoryU8(DM_ENABLED_PROT_C, 0x00);

    uint8_t pa = BQ_ReadDataMemoryU8(DM_ENABLED_PROT_A);
    uint8_t pb = BQ_ReadDataMemoryU8(DM_ENABLED_PROT_B);
    uint8_t pc = BQ_ReadDataMemoryU8(DM_ENABLED_PROT_C);

    sprintf(buf, "Protection RB PA=0x%02X PB=0x%02X PC=0x%02X\r\n", pa, pb, pc);
    UART_Print(buf);

    BQ_WriteSubcommand(CMD_EXIT_CFGUPDATE);
    if (!BQ_WaitCfgUpdate(0))
    {
        UART_Print("CFGUPDATE exit failed\r\n");
        return;
    }
}

// Vcell Mode setting - Tech. Ref. Manu. 13.3.2.19
void BQ_SetVcellMode(uint8_t cell_count)
{
    uint16_t mode;
    char buf[120];

    if (cell_count == 4)
    {
        mode = 0x000F;   // Cell1~Cell4 enabled
    }
    else if (cell_count == 6)
    {
        mode = 0x003F;   // Cell1~Cell6 enabled
    }
    else
    {
        UART_Print("Invalid cell count\r\n");
        return;
    }

    BQ_WriteSubcommand(CMD_SET_CFGUPDATE);

    if (!BQ_WaitCfgUpdate(1))
    {
        UART_Print("CFGUPDATE enter failed\r\n");
        return;
    }

    // Set Vcell Mode
    BQ_WriteDataMemoryU16(DM_VCELL_MODE, mode);

    uint16_t rb = BQ_ReadDataMemoryU16(DM_VCELL_MODE);

    sprintf(buf, "VcellMode set=0x%04X readback=0x%04X\r\n", mode, rb);
    UART_Print(buf);

    BQ_WriteSubcommand(CMD_EXIT_CFGUPDATE);

    if (!BQ_WaitCfgUpdate(0))
    {
        UART_Print("CFGUPDATE exit failed\r\n");
        return;
    }
}

void BQ_DisableCellBalancing(void)
{
    char buf[120];

    BQ_WriteSubcommand(CMD_SET_CFGUPDATE);
    if (!BQ_WaitCfgUpdate(1))
    {
        UART_Print("CFGUPDATE enter failed\r\n");
        return;
    }

    BQ_WriteDataMemoryU8(DM_BALANCING_CONFIGURATION, 0x10); // Disable host-controlled cell balancing
    HAL_Delay(50);

    uint8_t rb = BQ_ReadDataMemoryU8(DM_BALANCING_CONFIGURATION);

    sprintf(buf, "CellBalancingConfig=0x%02X\r\n", rb);
    UART_Print(buf);

    BQ_WriteSubcommand(CMD_EXIT_CFGUPDATE);
    if (!BQ_WaitCfgUpdate(0))
    {
        UART_Print("CFGUPDATE exit failed\r\n");
        return;
    }
}
/* ============================================================
 * FET Control Functions
 * ============================================================ */
void BQ_EnableFETs(void)
{
    BQ_WriteSubcommand(CMD_FET_ENABLE);
    HAL_Delay(100);

    BQ_WriteSubcommand(CMD_ALL_FETS_ON);
    HAL_Delay(100);
}

/* ============================================================
 * Subcommand / Command Helper Functions
 * ============================================================ */
void BQ_WriteSubcommand(uint16_t subcmd)
{
    uint8_t data[2] = {
        (uint8_t)(subcmd & 0xFF),
        (uint8_t)(subcmd >> 8)
    };

    HAL_I2C_Mem_Write(&hi2c1, BQ76942_ADDR,
                      0x3E,
                      I2C_MEMADD_SIZE_8BIT,
                      data, 2, 100);
}

uint8_t BQ_Checksum(uint16_t addr, uint8_t *data, uint8_t len)
{
    uint16_t sum = 0;

    sum += (addr & 0xFF);
    sum += (addr >> 8);

    for(uint8_t i=0;i<len;i++)
        sum += data[i];

    return (uint8_t)(0xFF - (sum & 0xFF));
}

// CONFIG_UPDATE Mode - Tech. Ref. Manu. 7.6
uint8_t BQ_WaitCfgUpdate(uint8_t enter)
{
    for (int i = 0; i < 50; i++)
    {
        uint16_t batt = BQ_ReadU16(BATT_STATUS_REG); // Battery Status

        if (enter)
        {
            if (batt & BATT_CFGUPDATE) return 1; // CONFIG_UPDATE mode
        }
        else
        {
            if ((batt & BATT_CFGUPDATE) == 0) return 1;
        }

        HAL_Delay(20);
    }

    return 0;
}

/* ============================================================
 * Debug / UART Helper Functions
 * ============================================================ */
void UART_Print(char *msg)
{
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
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
  MX_USART1_UART_Init();
  MX_TIM2_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */

  //  found_addr = 0;
  //  for (uint8_t addr = 1; addr < 128; addr++)
  //  {
  //      if (HAL_I2C_IsDeviceReady(&hi2c1, addr << 1, 1, 10) == HAL_OK)
  //      {
  //          found_addr = addr;
  //          break;
  //      }
  //  }


  // Set ARM_SW pin HIGH
  HAL_GPIO_WritePin(ARM_SW_GPIO_Port, ARM_SW_Pin, GPIO_PIN_SET);
  HAL_Delay(300);

  // Vcell Mode settings - BQ Tech. Ref. Manu. 13.3.2.19
  BQ_SetVcellMode(4);        // using 4-cell mode
  BQ_DisableCellBalancing(); // Disable cell balancing
  BQ_DisableProtections(); // Disable Protections A, B, C
  BQ_EnableFETs();

  bq_ready = HAL_I2C_IsDeviceReady(&hi2c1, BQ76942_ADDR, 3, 100);


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

//	// UART Test
//	HAL_UART_Transmit(&huart1, (uint8_t*)"UART OK\r\n", 9, 100);
//	HAL_Delay(1000);
	HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
//
	cell1 = BQ_ReadU16(0x14);
	HAL_Delay(5);

	cell2 = BQ_ReadU16(0x16);
	HAL_Delay(5);

	cell3 = BQ_ReadU16(0x18);
	HAL_Delay(5);

	cell4 = BQ_ReadU16(0x1A);
	HAL_Delay(5);

	cell5 = BQ_ReadU16(0x1C);
	HAL_Delay(5);

	cell6 = BQ_ReadU16(0x1E);

	stack_voltage_raw = BQ_ReadU16(0x34);
	current_raw = BQ_ReadI16(0x3A);

	int_temp_raw = BQ_ReadI16(0x68);
	float temp_C = (int_temp_raw * 0.1f) - 273.15f;

	uint8_t ss = BQ_ReadU8(0x03); // Safety Status A Register

	uint16_t control_status = BQ_ReadU16(0x00); // Control Status
	uint16_t battery_status = BQ_ReadU16(0x12);
	uint16_t fet_status     = BQ_ReadU16(0x7F);

	// UART 출력용 문자열 버퍼
	char buf[160];

//	sprintf(buf,
//	 "c1=%u c2=%u c3=%u c4=%u stack=%u cur=%d batt=0x%04X fet=0x%04X\r\n",
//	 cell1, cell2, cell3, cell4, stack_voltage_raw, current_raw,
//	 battery_status, fet_status);
	sprintf(buf,
	    "CTRL=0x%04X BATT=0x%04X FET=0x%04X "
	    "c1=%u c2=%u c3=%u c4=%u c5=%u c6=%u "
	    "cur=%d SS=0x%02X\r\n",
	    control_status,
	    battery_status,
	    fet_status,
	    cell1,
	    cell2,
	    cell3,
	    cell4,
	    cell5,
	    cell6,
	    current_raw,
	    ss);
	UART_Print(buf);

	HAL_Delay(1000);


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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSIDiv = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV1;
  RCC_OscInitStruct.PLL.PLLN = 8;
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
                              |RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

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
  hi2c1.Init.Timing = 0x10B17DB5;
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
  htim2.Init.Prescaler = 63999;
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
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(ARM_SW_GPIO_Port, ARM_SW_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : LED_Pin */
  GPIO_InitStruct.Pin = LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : ARM_SW_Pin */
  GPIO_InitStruct.Pin = ARM_SW_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(ARM_SW_GPIO_Port, &GPIO_InitStruct);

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
