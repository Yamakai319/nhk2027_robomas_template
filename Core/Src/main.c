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
#define CAN_ID_MACRO_kaetekudasai 0x7FEU // example CAN ID macro for testing
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
FDCAN_HandleTypeDef hfdcan1;
FDCAN_HandleTypeDef hfdcan3;

TIM_HandleTypeDef htim6;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
FDCAN_TxHeaderTypeDef TxHeader;
volatile uint32_t can_tx_error_count = 0;
volatile uint32_t can_rx_error_count = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_FDCAN1_Init(void);
static void MX_TIM6_Init(void);
static void MX_FDCAN3_Init(void);
/* USER CODE BEGIN PFP */
uint32_t fdcan_dlc_to_bytes(uint32_t dlc);
HAL_StatusTypeDef bytes_to_fdcan_dlc(uint32_t byte_len, uint32_t *dlc);
void interboard_comms_CAN_filter_init(FDCAN_FilterTypeDef *Hfdcan_Filter_Settings);
void interboard_comms_CAN_txheader_init(FDCAN_TxHeaderTypeDef *Htxheader);
HAL_StatusTypeDef interboard_comms_CAN_RxTxSettings_init(FDCAN_TxHeaderTypeDef *Htxheader);

HAL_StatusTypeDef CAN_SEND(uint32_t CANID, uint32_t byte_len, const uint8_t *txdata, FDCAN_HandleTypeDef *hfdcan, const FDCAN_TxHeaderTypeDef *htxheader);
void u8_to_float(const uint8_t *req, float *des, uint32_t float_len);
void u8_to_int(const uint8_t *req, int32_t *des, uint32_t int_len);
void float_to_u8(const float *req, uint8_t *des, uint32_t float_len);
void int_to_u8(const int32_t *req, uint8_t *des, uint32_t int_len);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo1ITs)
{
  if ((hfdcan->Instance == FDCAN1) && (RESET != (RxFifo1ITs & FDCAN_IT_RX_FIFO1_NEW_MESSAGE)))
  {
    /* Retrieve all pending Rx messages from RX FIFO1 */
    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO1) > 0U)
    {
      uint8_t RxData[64] = {0};
      FDCAN_RxHeaderTypeDef RxHeader = {0};
      if (HAL_OK != HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO1, &RxHeader, RxData))
      {
        printf("fdcan_getrxmessage is error\r\n");
        can_rx_error_count++;
        Error_Handler();
      }

      uint32_t byte_len = fdcan_dlc_to_bytes(RxHeader.DataLength);
      (void)byte_len; // suppress unused variable warning until used

      // データ長0 RxData Payloadが空なリモートフレーム
      if (RxHeader.RxFrameType == FDCAN_REMOTE_FRAME)
      {
        /* Remote frame handling (RxData payload is empty for remote frames) */
        switch (RxHeader.Identifier)
        {
          case CAN_ID_MACRO_kaetekudasai: // change this value for testing. Recommend to use an ID with privateDefined macro
            /* code for remote frame */
            break;
          default:
            break;
        }
      }
      else /* FDCAN_DATA_FRAME */ // 通常のデータフレーム
      {
        switch (RxHeader.Identifier)
        {
          case CAN_ID_MACRO_kaetekudasai: // change this value for testing. Recommend to use an ID with privateDefined macro
            /* code for data frame (valid payload bytes: byte_len) */
            break;
          default:
            // printf("unknown CAN ID received: 0x%03lX\r\n", RxHeader.Identifier); // printf should not be used within ISR Callback
            break;
        }
      }
    }
  }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (&htim6 == htim) // 1000Hz
  {
  }
}

int _write(int file, char *ptr, int len)
{
  HAL_UART_Transmit(&huart2, (uint8_t*)ptr, len, 10);
  return len;
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  setbuf(stdout, NULL);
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
  MX_FDCAN1_Init();
  MX_TIM6_Init();
  MX_FDCAN3_Init();
  /* USER CODE BEGIN 2 */
  if (HAL_OK != interboard_comms_CAN_RxTxSettings_init(&TxHeader)) Error_Handler();
  // タイマー割り込みを有効化する前に割り込みフラグをクリアする。
  __HAL_TIM_CLEAR_IT(&htim6, TIM_IT_UPDATE);
  if (HAL_OK != HAL_TIM_Base_Start_IT(&htim6)) Error_Handler();
  /* USER CODE END 2 */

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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV1;
  RCC_OscInitStruct.PLL.PLLN = 10;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief FDCAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_FDCAN1_Init(void)
{

  /* USER CODE BEGIN FDCAN1_Init 0 */

  /* USER CODE END FDCAN1_Init 0 */

  /* USER CODE BEGIN FDCAN1_Init 1 */

  /* USER CODE END FDCAN1_Init 1 */
  hfdcan1.Instance = FDCAN1;
  hfdcan1.Init.ClockDivider = FDCAN_CLOCK_DIV1;
  hfdcan1.Init.FrameFormat = FDCAN_FRAME_FD_BRS;
  hfdcan1.Init.Mode = FDCAN_MODE_NORMAL;
  hfdcan1.Init.AutoRetransmission = DISABLE;
  hfdcan1.Init.TransmitPause = DISABLE;
  hfdcan1.Init.ProtocolException = DISABLE;
  hfdcan1.Init.NominalPrescaler = 4;
  hfdcan1.Init.NominalSyncJumpWidth = 1;
  hfdcan1.Init.NominalTimeSeg1 = 15;
  hfdcan1.Init.NominalTimeSeg2 = 4;
  hfdcan1.Init.DataPrescaler = 2;
  hfdcan1.Init.DataSyncJumpWidth = 1;
  hfdcan1.Init.DataTimeSeg1 = 15;
  hfdcan1.Init.DataTimeSeg2 = 4;
  hfdcan1.Init.StdFiltersNbr = 1;
  hfdcan1.Init.ExtFiltersNbr = 0;
  hfdcan1.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN FDCAN1_Init 2 */

  /* USER CODE END FDCAN1_Init 2 */

}

/**
  * @brief FDCAN3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_FDCAN3_Init(void)
{

  /* USER CODE BEGIN FDCAN3_Init 0 */

  /* USER CODE END FDCAN3_Init 0 */

  /* USER CODE BEGIN FDCAN3_Init 1 */

  /* USER CODE END FDCAN3_Init 1 */
  hfdcan3.Instance = FDCAN3;
  hfdcan3.Init.ClockDivider = FDCAN_CLOCK_DIV1;
  hfdcan3.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
  hfdcan3.Init.Mode = FDCAN_MODE_NORMAL;
  hfdcan3.Init.AutoRetransmission = DISABLE;
  hfdcan3.Init.TransmitPause = DISABLE;
  hfdcan3.Init.ProtocolException = DISABLE;
  hfdcan3.Init.NominalPrescaler = 4;
  hfdcan3.Init.NominalSyncJumpWidth = 1;
  hfdcan3.Init.NominalTimeSeg1 = 15;
  hfdcan3.Init.NominalTimeSeg2 = 4;
  hfdcan3.Init.DataPrescaler = 2;
  hfdcan3.Init.DataSyncJumpWidth = 1;
  hfdcan3.Init.DataTimeSeg1 = 15;
  hfdcan3.Init.DataTimeSeg2 = 4;
  hfdcan3.Init.StdFiltersNbr = 1;
  hfdcan3.Init.ExtFiltersNbr = 0;
  hfdcan3.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  if (HAL_FDCAN_Init(&hfdcan3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN FDCAN3_Init 2 */

  /* USER CODE END FDCAN3_Init 2 */

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 79;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 999;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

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
  huart2.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart2, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart2, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart2) != HAL_OK)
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
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(Board_LED_GPIO_Port, Board_LED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : Board_LED_Pin */
  GPIO_InitStruct.Pin = Board_LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(Board_LED_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
uint32_t fdcan_dlc_to_bytes(uint32_t dlc)
{
  switch (dlc)
  {
    case FDCAN_DLC_BYTES_0:  return 0U;
    case FDCAN_DLC_BYTES_1:  return 1U;
    case FDCAN_DLC_BYTES_2:  return 2U;
    case FDCAN_DLC_BYTES_3:  return 3U;
    case FDCAN_DLC_BYTES_4:  return 4U;
    case FDCAN_DLC_BYTES_5:  return 5U;
    case FDCAN_DLC_BYTES_6:  return 6U;
    case FDCAN_DLC_BYTES_7:  return 7U;
    case FDCAN_DLC_BYTES_8:  return 8U;
    case FDCAN_DLC_BYTES_12: return 12U;
    case FDCAN_DLC_BYTES_16: return 16U;
    case FDCAN_DLC_BYTES_20: return 20U;
    case FDCAN_DLC_BYTES_24: return 24U;
    case FDCAN_DLC_BYTES_32: return 32U;
    case FDCAN_DLC_BYTES_48: return 48U;
    case FDCAN_DLC_BYTES_64: return 64U;
    default:                 return 0U;
  }
}

HAL_StatusTypeDef bytes_to_fdcan_dlc(uint32_t byte_len, uint32_t *dlc)
{
  if (dlc == NULL)
  {
    return HAL_ERROR;
  }

  switch (byte_len)
  {
    case 0U:  *dlc = FDCAN_DLC_BYTES_0;  return HAL_OK;
    case 1U:  *dlc = FDCAN_DLC_BYTES_1;  return HAL_OK;
    case 2U:  *dlc = FDCAN_DLC_BYTES_2;  return HAL_OK;
    case 3U:  *dlc = FDCAN_DLC_BYTES_3;  return HAL_OK;
    case 4U:  *dlc = FDCAN_DLC_BYTES_4;  return HAL_OK;
    case 5U:  *dlc = FDCAN_DLC_BYTES_5;  return HAL_OK;
    case 6U:  *dlc = FDCAN_DLC_BYTES_6;  return HAL_OK;
    case 7U:  *dlc = FDCAN_DLC_BYTES_7;  return HAL_OK;
    case 8U:  *dlc = FDCAN_DLC_BYTES_8;  return HAL_OK;
    case 12U: *dlc = FDCAN_DLC_BYTES_12; return HAL_OK;
    case 16U: *dlc = FDCAN_DLC_BYTES_16; return HAL_OK;
    case 20U: *dlc = FDCAN_DLC_BYTES_20; return HAL_OK;
    case 24U: *dlc = FDCAN_DLC_BYTES_24; return HAL_OK;
    case 32U: *dlc = FDCAN_DLC_BYTES_32; return HAL_OK;
    case 48U: *dlc = FDCAN_DLC_BYTES_48; return HAL_OK;
    case 64U: *dlc = FDCAN_DLC_BYTES_64; return HAL_OK;
    default:  return HAL_ERROR; // Unsupported CAN FD payload byte length
  }
}

void interboard_comms_CAN_filter_init(FDCAN_FilterTypeDef *Hfdcan_Filter_Settings)
{
  Hfdcan_Filter_Settings->IdType = FDCAN_STANDARD_ID;
  Hfdcan_Filter_Settings->FilterIndex = 0;
  Hfdcan_Filter_Settings->FilterType = FDCAN_FILTER_RANGE;
  Hfdcan_Filter_Settings->FilterConfig = FDCAN_FILTER_TO_RXFIFO1;
  // NOTE: Currently accepts all Standard IDs (0x000 - 0x7FF) for testing.
  // Narrow FilterID1 / FilterID2 on actual robots to reduce unnecessary RX interrupt load.
  Hfdcan_Filter_Settings->FilterID1 = 0x000U;
  Hfdcan_Filter_Settings->FilterID2 = 0x7FFU;
}

void interboard_comms_CAN_txheader_init(FDCAN_TxHeaderTypeDef *Htxheader)
{
  Htxheader->Identifier = 0x00U;
  Htxheader->IdType = FDCAN_STANDARD_ID;
  Htxheader->TxFrameType = FDCAN_DATA_FRAME;
  Htxheader->DataLength = FDCAN_DLC_BYTES_8;
  Htxheader->ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  Htxheader->FDFormat = FDCAN_FD_CAN;
  Htxheader->BitRateSwitch = FDCAN_BRS_ON;
  Htxheader->TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  Htxheader->MessageMarker = 0U;
}

HAL_StatusTypeDef interboard_comms_CAN_RxTxSettings_init(FDCAN_TxHeaderTypeDef *Htxheader)
{
  FDCAN_FilterTypeDef FDCAN_Filter_settings = {0};
  interboard_comms_CAN_filter_init(&FDCAN_Filter_settings);
  interboard_comms_CAN_txheader_init(Htxheader);
  if (HAL_OK != HAL_FDCAN_ConfigFilter(&hfdcan1, &FDCAN_Filter_settings))
  {
    printf("fdcan_configfilter is error\r\n");
    return HAL_ERROR;
  }
  // CANIDフィルター 範囲外のものは受信しないようにする。リモートフレームはフィルタ通過させコールバック内で判別する。
  if (HAL_OK != HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE))
  {
    printf("fdcan_configglobalfilter is error\r\n");
    return HAL_ERROR;
  }
  if (HAL_OK != HAL_FDCAN_Start(&hfdcan1))
  {
    printf("fdcan_start is error\r\n");
    return HAL_ERROR;
  }
  if (HAL_OK != HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO1_NEW_MESSAGE, 0))
  {
    printf("fdcan_activatenotification is error\r\n");
    return HAL_ERROR;
  }

  return HAL_OK;
}

// CAN_SEND(0x7FEU, 8U, TxData, &hfdcan1, &TxHeader); // example usage (byte_len: 0..8, 12, 16, 20, 24, 32, 48, 64)
HAL_StatusTypeDef CAN_SEND(uint32_t CANID, uint32_t byte_len, const uint8_t *txdata, FDCAN_HandleTypeDef *hfdcan, const FDCAN_TxHeaderTypeDef *htxheader)
{
  if ((hfdcan == NULL) || (htxheader == NULL) || ((byte_len > 0U) && (txdata == NULL)))
  {
    printf("addmessage error\r\n");
    can_tx_error_count++;
    return HAL_ERROR;
  }

  uint32_t dlc = 0U;
  if (HAL_OK != bytes_to_fdcan_dlc(byte_len, &dlc))
  {
    can_tx_error_count++;
    return HAL_ERROR;
  }

  /* Copy TxHeader locally so CAN_SEND is safe to call from both main loop and ISRs */
  FDCAN_TxHeaderTypeDef local_txheader = *htxheader;
  local_txheader.DataLength = dlc;
  local_txheader.Identifier = CANID;

  uint8_t dummy = 0U;
  const uint8_t *payload = (byte_len > 0U) ? txdata : &dummy;

  if (HAL_OK != HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &local_txheader, payload))
  {
    can_tx_error_count++;
    return HAL_ERROR;
  }
  return HAL_OK;
}

/* Big-Endian byte array (float_len * 4 bytes) -> float array (float_len elements) */
void u8_to_float(const uint8_t *req, float *des, uint32_t float_len)
{
  if ((req == NULL) || (des == NULL))
  {
    return;
  }
  for (uint32_t i = 0U; i < float_len; i++)
  {
    uint32_t u32 = (((uint32_t)req[i * 4U]      << 24) |
                    ((uint32_t)req[i * 4U + 1U] << 16) |
                    ((uint32_t)req[i * 4U + 2U] <<  8) |
                    ((uint32_t)req[i * 4U + 3U]));
    memcpy(&des[i], &u32, sizeof(float));
  }
}

/* Big-Endian byte array (int_len * 4 bytes) -> int32_t array (int_len elements) */
void u8_to_int(const uint8_t *req, int32_t *des, uint32_t int_len)
{
  if ((req == NULL) || (des == NULL))
  {
    return;
  }
  for (uint32_t i = 0U; i < int_len; i++)
  {
    uint32_t u32 = (((uint32_t)req[i * 4U]      << 24) |
                    ((uint32_t)req[i * 4U + 1U] << 16) |
                    ((uint32_t)req[i * 4U + 2U] <<  8) |
                    ((uint32_t)req[i * 4U + 3U]));
    int32_t val = 0;
    memcpy(&val, &u32, sizeof(int32_t));
    des[i] = val;
  }
}

/* float array (float_len elements) -> Big-Endian byte array (float_len * 4 bytes) */
void float_to_u8(const float *req, uint8_t *des, uint32_t float_len)
{
  if ((req == NULL) || (des == NULL))
  {
    return;
  }
  for (uint32_t i = 0U; i < float_len; i++)
  {
    uint32_t val = 0U;
    memcpy(&val, &req[i], sizeof(uint32_t));
    des[i * 4U     ] = (uint8_t)((val >> 24) & 0xFFU);
    des[i * 4U + 1U] = (uint8_t)((val >> 16) & 0xFFU);
    des[i * 4U + 2U] = (uint8_t)((val >>  8) & 0xFFU);
    des[i * 4U + 3U] = (uint8_t)( val        & 0xFFU);
  }
}

/* int32_t array (int_len elements) -> Big-Endian byte array (int_len * 4 bytes) */
void int_to_u8(const int32_t *req, uint8_t *des, uint32_t int_len)
{
  if ((req == NULL) || (des == NULL))
  {
    return;
  }
  for (uint32_t i = 0U; i < int_len; i++)
  {
    uint32_t val = (uint32_t)req[i];
    des[i * 4U     ] = (uint8_t)((val >> 24) & 0xFFU);
    des[i * 4U + 1U] = (uint8_t)((val >> 16) & 0xFFU);
    des[i * 4U + 2U] = (uint8_t)((val >>  8) & 0xFFU);
    des[i * 4U + 3U] = (uint8_t)( val        & 0xFFU);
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
