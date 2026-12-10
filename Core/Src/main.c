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
#include <memory.h>
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum { //制御モード
  MOTOR_CONTROL_DISABLED, //出力停止
  MOTOR_CONTROL_CURRENT,  //電流制御
  MOTOR_CONTROL_SPEED,    //速度制御
  MOTOR_CONTROL_POSITION, //位置制御
} MotorControlMode;

/* One controller owns both its gains and its runtime state. */
typedef struct {
  float kp;
  float ki;
  float kd;
  float integral;
  float previous_error;
  float derivative_filtered;
  float output_limit;
} PidController;

typedef struct {
  volatile uint16_t encoder_raw;          /* 0..8191, written by CAN ISR */
  volatile int16_t speed_rpm;             /* written by CAN ISR */
  volatile int16_t current_raw;           /* written by CAN ISR */
  volatile uint32_t last_feedback_ms;     /* written by CAN ISR */
  volatile uint8_t received;

  uint16_t encoder_raw_previous;          /* for multi-turn position update */
  int32_t position_count;                 /* multi-turn encoder count */
} MotorFeedback;

typedef struct {
  volatile float position_count;
  volatile int16_t speed_rpm;
  volatile int16_t current;
} MotorTarget;

typedef struct { //モーターを個別制御するための構造体
  uint16_t can_id;                        /* fixed configuration */
  MotorControlMode mode;
  int16_t speed_limit_rpm; //速度上限
  int16_t current_limit;   //電流値上限

  MotorFeedback feedback;
  MotorTarget target;
  PidController position_pid;
  PidController speed_pid;

  int16_t current_command;                /* final command sent to the ESC */
} Motor;

typedef float float32_t;
typedef uint16_t float16_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define CAN_ID_MACRO_kaetekudasai 0x7FEU // example CAN ID macro for testing
#define MAIN_CANID 0xFE
#define responce_CANID    0x211
#define robomas_target 0x212
#define motor_target 0x311
#define MOTOR_POWER_LOST_CANID 0x520     //モーターの電源がきれたことをcanで送信する時のid

#define MOTOR_TIMEOUT_MS 500U
#define HOMING_SPEED_RPM 500
#define CONTROL_PERIOD_S 0.001f
#define MOTOR_CURRENT_LIMIT 16384   //電流値上限
#define MOTOR_SPEED_LIMIT_RPM 5200  //速度上限
#define ENCODER_COUNTS_PER_REV 8192

enum
{
  TARGET_ANGLE,
  TARGET_ANGULAR_VELOCITY,
  K_P,
  K_D,
  Torque
};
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
FDCAN_TxHeaderTypeDef TxHeader_motor;

volatile uint32_t can_tx_error_count = 0;
volatile uint32_t can_rx_error_count = 0;

volatile uint8_t homing_done_201 = 0;   
volatile uint8_t homing_done_202 = 0;   

Motor motors[4]; // PID制御対象のモーター(ID 0x201~0x204想定)
uint8_t TxData200[8] = {0}; // ID 1-4 (0x200で送信)用
uint8_t TxData1FF[8] = {0}; // ID 5-8 (0x1FFで送信)用

volatile float robomas_target_angle = 0.0;
volatile float target_angle_202 = 0.0f;       
volatile float target_angle_201 = 0.0f; 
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


void motor_CAN_filter_init(FDCAN_FilterTypeDef *Hfdcan_Filter_Settings);
void motor_CAN_txheader_init(FDCAN_TxHeaderTypeDef *Htxheader);
HAL_StatusTypeDef motor_CAN_RxTxSettings_init(FDCAN_TxHeaderTypeDef *Htxheader);

void update_total_angle(Motor *m);
void motor_set_home(Motor *motor);
void pid_reset(PidController *pid);
float pid_step(PidController *pid, float target, float feedback);
void motor_control_update(Motor *motor, MotorControlMode active_mode);
int16_t clamp_i16(int32_t value, int16_t limit);

//操作関数
void motor_disable(Motor *motor);
void motor_set_current(Motor *motor, int16_t target_current);
void motor_set_speed_rpm(Motor *motor, int16_t target_speed_rpm);
void motor_set_position_deg(Motor *motor, float target_position_deg);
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
      float rxdata_f[5];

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
          case 0x230:  // 角度目標(度数)を受信
            // int32_tが2個必要なので8バイト
            if (byte_len != 8U) break; // int32_tが2個必要なので8バイト

            int32_t rxdata_i[2];
            u8_to_int(RxData, rxdata_i, 2U);   
            target_angle_202 = (float)rxdata_i[0] * 8192.0f / 360.0f * 36.0f;  // 前半
            target_angle_201 = (float)rxdata_i[1] * 8192.0f / 360.0f * 36.0f;  // 後半
          break;
          case motor_target:
            if (byte_len < 16U || byte_len % 4U != 0U) break; // rxdata_f[3]を読むためには最低16バイト必要

            u8_to_float(RxData,rxdata_f,byte_len / 4U);
            robomas_target_angle  = rxdata_f[3]*8192.0 / 360.0 * 180.0 /M_PI*36;
          break;
          default:
            // printf("unknown CAN ID received: 0x%03lX\r\n", RxHeader.Identifier); // printf should not be used within ISR Callback
            break;
        }
      }
    }
  }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {

  uint32_t now = HAL_GetTick();

  for (int h = 0; h < 2; h++) {  
    if (motors[h].feedback.received) {
      if (1199U > (now - motors[h].feedback.last_feedback_ms) &&
          (now - motors[h].feedback.last_feedback_ms) > MOTOR_TIMEOUT_MS) {
        // 電源断が続いている間、0.5から1.2秒の間は毎回送信
        int32_t power_status = 1;     
        uint8_t pwr_data[8] = {0};
        int_to_u8(&power_status, pwr_data, 1);

        FDCAN_TxHeaderTypeDef TxHeader_pwr = TxHeader;  
        CAN_SEND(MOTOR_POWER_LOST_CANID, 8U, pwr_data, &hfdcan1, &TxHeader_pwr);
      }
    }
  }

  // モーター0が一度でも通信できていて、かつ最後の通信から1200ms以上経過したら電源が切れたと判断
  if (motors[0].feedback.received && (now - motors[0].feedback.last_feedback_ms) > 1200U) {
    NVIC_SystemReset(); // マイコン自身を強制的に再起動（初期化）する
  }

  if (htim == &htim6) {
    int send200_flag = 0;
    int send1FF_flag = 0;
    static int init_flag_201 = 0;
    static int init_flag_202 = 0;
    
    /*初期状態でリミットスイッチを押しているか判定*/
    if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_1) == GPIO_PIN_SET &&
        init_flag_201 == 0 && motors[0].feedback.received)
    {
      motor_set_home(&motors[0]);
      homing_done_201 = 1;
      init_flag_201 = 1;
    }
    if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_0) == GPIO_PIN_RESET &&
        init_flag_202 == 0 && motors[1].feedback.received)
  {
    motor_set_home(&motors[1]);
    homing_done_202 = 1;
    init_flag_202 = 1;
  }
   
    for (int h = 0; h < 4; h++) {

      uint8_t need_homing  = 0;
      uint8_t homing_ready = 1;   // ホーミング不要なモーターは常に「完了扱い」

      if (motors[h].can_id == 0x201) {
        need_homing  = 1;
        homing_ready = homing_done_201;
      } else if (motors[h].can_id == 0x202) {
        need_homing  = 1;
        homing_ready = homing_done_202;
      }

      MotorControlMode active_mode = motors[h].mode;
      if (need_homing && !homing_ready) {
        active_mode = MOTOR_CONTROL_SPEED;
        motors[h].target.speed_rpm = HOMING_SPEED_RPM;
      } else if (motors[h].mode == MOTOR_CONTROL_POSITION) {
        if (motors[h].can_id == 0x201) {
          motors[h].target.position_count = target_angle_201;
          if (motors[h].target.position_count > 0.0f) {
            motors[h].target.position_count = 0.0f;
          }
        } else if (motors[h].can_id == 0x202) {
          motors[h].target.position_count = target_angle_202;
        }
      }

      update_total_angle(&motors[h]);
      motor_control_update(&motors[h], active_mode);

      // 送信データの作成
      if (motors[h].can_id >= 0x201 && motors[h].can_id <= 0x204) {
        int idx = (motors[h].can_id - 0x201) * 2;
        TxData200[idx] = (motors[h].current_command >> 8) & 0xFF;
        TxData200[idx + 1] = motors[h].current_command & 0xFF;
        send200_flag = 1;
      } else if (motors[h].can_id >= 0x205 && motors[h].can_id <= 0x208) {
        int idx = (motors[h].can_id - 0x205) * 2;
        TxData1FF[idx] = (motors[h].current_command >> 8) & 0xFF;
        TxData1FF[idx + 1] = motors[h].current_command & 0xFF;
        send1FF_flag = 1;
      }

    }

    if (send200_flag) {
      TxHeader_motor.Identifier = 0x200;
      TxHeader_motor.DataLength = FDCAN_DLC_BYTES_8; // 念のため
      if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan3, &TxHeader_motor, TxData200) != HAL_OK) {
          // Error Handling
      }
    }

    if (send1FF_flag) {
      TxHeader_motor.Identifier = 0x1FF;
      if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan3, &TxHeader_motor, TxData1FF) != HAL_OK) {
          // Error Handling
      }
    }

    static int send_counter = 0;
    send_counter++;
    if(send_counter >= 10){
      send_counter = 0;
      float robomas_angle = motors[0].feedback.position_count /
                             (float)ENCODER_COUNTS_PER_REV * 2.0f * M_PI;
      float motor_angle[1] = {robomas_angle};

      uint8_t tx_angle[4];
      float_to_u8(motor_angle,tx_angle,1);

      FDCAN_TxHeaderTypeDef TxHeader_angle = TxHeader;
      CAN_SEND(responce_CANID, 4U, tx_angle, &hfdcan1, &TxHeader_angle);

    }
  }
}

int _write(int file, char *ptr, int len)
{
  HAL_UART_Transmit(&huart2, (uint8_t*)ptr, len, 10);
  return len;
}

// void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
//   if((kokoichi_Pin==GPIO_Pin)){
//     if(motor_state==0){
//       motor_state=1;
//       Elapsed_time=HAL_GetTick();
//     }else {
//       init_pin = 1;
//     }
    
//   }
// }

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == GPIO_PIN_0) //0x202用リミットスイッチ
  {
    motor_set_home(&motors[1]);

    // ホーミング完了フラグは最初の1回だけ
    if (!homing_done_202)
    {
      homing_done_202 = 1;
    }
  }
  else if (GPIO_Pin == GPIO_PIN_1) //0x201用リミットスイッチ
  {

    // ホーミング完了フラグは最初の1回だけ
    if (!homing_done_201)
    {
      motor_set_home(&motors[0]);
      homing_done_201 = 1;
    }
  }
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs) { //FDCAN3の受信割り込み

  uint8_t RxData[8] = {0};
  FDCAN_RxHeaderTypeDef RxHeader;

  if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET) {
    if (HAL_OK != HAL_FDCAN_GetRxMessage(&hfdcan3, FDCAN_RX_FIFO0, &RxHeader, RxData)) {
      printf("fdcan_getrxmessage_motor is error\r\n");
      Error_Handler();
    }
    
    if (FDCAN_STANDARD_ID == RxHeader.IdType){
      // モーター情報の更新 (Input 2のロジックを採用)
      for (int i = 0; i < 4; i++) {
        if (RxHeader.Identifier == motors[i].can_id) {
          motors[i].feedback.encoder_raw = (uint16_t)((RxData[0] << 8) | RxData[1]);
          motors[i].feedback.speed_rpm = (int16_t)((RxData[2] << 8) | RxData[3]);
          motors[i].feedback.current_raw = (int16_t)((RxData[4] << 8) | RxData[5]);
          motors[i].feedback.received = 1U;
          motors[i].feedback.last_feedback_ms = HAL_GetTick();
        }
      }
    }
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
  for (int i = 0; i < 4; i++) {
    motors[i].can_id = 0x201 + i;
    motors[i].mode = MOTOR_CONTROL_POSITION;
    motors[i].speed_limit_rpm = MOTOR_SPEED_LIMIT_RPM;
    motors[i].current_limit = MOTOR_CURRENT_LIMIT;
    motors[i].position_pid = (PidController){.kp = 1.2f, .output_limit = MOTOR_SPEED_LIMIT_RPM};
    motors[i].speed_pid = (PidController){.kp = 5.0f, .ki = 1.0f, .kd = 0.0f,
                                           .output_limit = MOTOR_CURRENT_LIMIT};
  }

  //FDCANの初期化・通信開始
  if (HAL_OK != interboard_comms_CAN_RxTxSettings_init(&TxHeader)) Error_Handler();

  __HAL_RCC_CLEAR_RESET_FLAGS();
  if (HAL_OK != motor_CAN_RxTxSettings_init(&TxHeader_motor)) Error_Handler();

  printf("start!\r\n");
  printf("Waiting for motor data to set HOME position...\r\n");

  // --- 1. まずモーターからの通信が来るのを待つ ---
  // これがないと、初期位置(last_raw_ecd)が0のまま計算が始まり、
  // 起動直後に巨大な角度変化として誤検知されて暴走する。
  while (1) {
    int ready_count = 0;
    for (int i = 0; i < 4; i++) {
      if (motors[i].feedback.received) {
        ready_count++;
      }
    }
    // とりあえず1個でも通信できたら次へ（全モーター繋いでいるなら == 4 にする）
    if (ready_count >= 1) {
      HAL_Delay(100); // データ安定待ち
      break;
    }
    HAL_Delay(10);
  }

  printf("Motor data received. Setting current position as ZERO.\r\n");

  for (int i = 0; i < 4; i++) {
    motor_set_home(&motors[i]);
  }

  /* 0x203 を定トルク（電流指令）でテスト */
  //motors[2].mode = MOTOR_CONTROL_SPEED;
  //motors[2].target.speed_rpm = -600;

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

void motor_CAN_filter_init(FDCAN_FilterTypeDef *Hfdcan_Filter_Settings)
{
  Hfdcan_Filter_Settings->IdType = FDCAN_STANDARD_ID;
  Hfdcan_Filter_Settings->FilterIndex = 0;
  Hfdcan_Filter_Settings->FilterType = FDCAN_FILTER_RANGE;
  Hfdcan_Filter_Settings->FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  Hfdcan_Filter_Settings->FilterID1 = 0x200;
  Hfdcan_Filter_Settings->FilterID2 = 0x410;
}

void motor_CAN_txheader_init(FDCAN_TxHeaderTypeDef *Htxheader)
{
  Htxheader->Identifier = 0x200;
  Htxheader->IdType = FDCAN_STANDARD_ID;
  Htxheader->TxFrameType = FDCAN_DATA_FRAME;
  Htxheader->DataLength = FDCAN_DLC_BYTES_8;
  Htxheader->ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  Htxheader->FDFormat = FDCAN_CLASSIC_CAN;
  Htxheader->BitRateSwitch = FDCAN_BRS_OFF;
  Htxheader->TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  Htxheader->MessageMarker = 0;
}

HAL_StatusTypeDef motor_CAN_RxTxSettings_init(FDCAN_TxHeaderTypeDef *Htxheader)
{
  FDCAN_FilterTypeDef FDCAN_Filter_settings = {0};
  motor_CAN_filter_init(&FDCAN_Filter_settings);
  motor_CAN_txheader_init(Htxheader);
  if (HAL_OK != HAL_FDCAN_ConfigFilter(&hfdcan3, &FDCAN_Filter_settings))
  {
    printf("fdcan_configfilter is error\r\n");
    return HAL_ERROR;
  }
  if (HAL_OK != HAL_FDCAN_ConfigGlobalFilter(&hfdcan3, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE))
  {
    printf("fdcan_configglobalfilter is error\r\n");
    return HAL_ERROR;
  }
  if (HAL_OK != HAL_FDCAN_Start(&hfdcan3))
  {
    printf("fdcan_start is error\r\n");
    return HAL_ERROR;
  }
  if (HAL_OK != HAL_FDCAN_ActivateNotification(&hfdcan3, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0))
  {
    printf("fdcan_activatenotification is error\r\n");
    return HAL_ERROR;
  }

  return HAL_OK;
}

void update_total_angle(Motor *m) {
    int16_t diff = (int16_t)(m->feedback.encoder_raw - m->feedback.encoder_raw_previous);
    if (diff > (ENCODER_COUNTS_PER_REV / 2)) {
        diff -= ENCODER_COUNTS_PER_REV;
    }
    if (diff < -(ENCODER_COUNTS_PER_REV / 2)) {
        diff += ENCODER_COUNTS_PER_REV;
    }
    m->feedback.position_count += diff;
    m->feedback.encoder_raw_previous = m->feedback.encoder_raw;
}

void pid_reset(PidController *pid)
{
  pid->integral = 0.0f;
  pid->previous_error = 0.0f;
  pid->derivative_filtered = 0.0f;
}

float pid_step(PidController *pid, float target, float feedback)
{
  const float error = target - feedback;
  const float derivative = (error - pid->previous_error) / CONTROL_PERIOD_S;
  float output;

  pid->integral += error * CONTROL_PERIOD_S;
  if (pid->ki != 0.0f) {
    const float integral_limit = pid->output_limit / fabsf(pid->ki);
    if (pid->integral > integral_limit) pid->integral = integral_limit;
    if (pid->integral < -integral_limit) pid->integral = -integral_limit;
  }
  pid->derivative_filtered += (derivative - pid->derivative_filtered) / 8.0f;
  output = pid->kp * error + pid->ki * pid->integral + pid->kd * pid->derivative_filtered;

  if (output > pid->output_limit) output = pid->output_limit;
  if (output < -pid->output_limit) output = -pid->output_limit;
  pid->previous_error = error;
  return output;
}

int16_t clamp_i16(int32_t value, int16_t limit)
{
  if (value > limit) return limit;
  if (value < -limit) return (int16_t)-limit;
  return (int16_t)value;
}

void motor_set_home(Motor *motor)
{
  motor->feedback.encoder_raw_previous = motor->feedback.encoder_raw;
  motor->feedback.position_count = 0;
  motor->target.position_count = 0.0f;
  pid_reset(&motor->position_pid);
  pid_reset(&motor->speed_pid);
}

void motor_control_update(Motor *motor, MotorControlMode active_mode)
{
  float speed_target;

  switch (active_mode) {
    case MOTOR_CONTROL_CURRENT:
      motor->current_command = clamp_i16(motor->target.current, motor->current_limit);
      break;
    case MOTOR_CONTROL_SPEED:
      motor->current_command = clamp_i16((int32_t)pid_step(&motor->speed_pid,
          (float)motor->target.speed_rpm, (float)motor->feedback.speed_rpm), motor->current_limit);
      break;
    case MOTOR_CONTROL_POSITION:
      speed_target = pid_step(&motor->position_pid, motor->target.position_count,
                              (float)motor->feedback.position_count);
      motor->target.speed_rpm = clamp_i16((int32_t)speed_target, motor->speed_limit_rpm);
      motor->current_command = clamp_i16((int32_t)pid_step(&motor->speed_pid,
          (float)motor->target.speed_rpm, (float)motor->feedback.speed_rpm), motor->current_limit);
      break;
    case MOTOR_CONTROL_DISABLED:
    default:
      motor->current_command = 0;
      break;
  }
}

//操作関数
void motor_disable(Motor *motor){
  motor->mode = MOTOR_CONTROL_DISABLED;
  motor->target.current = 0;
  motor->current_command = 0;
  pid_reset(&motor->position_pid);
  pid_reset(&motor->speed_pid);
}

void motor_set_current(Motor *motor, int16_t target_current){
  motor->target.current = clamp_i16(target_current, motor->current_limit);
  motor->mode = MOTOR_CONTROL_CURRENT;
}

void motor_set_speed_rpm(Motor *motor, int16_t target_speed_rpm){
  motor->target.speed_rpm = clamp_i16(target_speed_rpm, motor->speed_limit_rpm);
  pid_reset(&motor->speed_pid);
  motor->mode = MOTOR_CONTROL_SPEED;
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
