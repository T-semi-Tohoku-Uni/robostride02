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
FDCAN_HandleTypeDef hfdcan1;
FDCAN_HandleTypeDef hfdcan3;

TIM_HandleTypeDef htim6;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
volatile int32_t found_motor_id = -1;
volatile uint8_t scan_done = 0u;
volatile uint8_t run_test = 1U;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_FDCAN1_Init(void);
static void MX_TIM6_Init(void);
static void MX_FDCAN3_Init(void);
/* USER CODE BEGIN PFP */
int _write(int file, char *ptr, int len);
static int rs_command(uint32_t type, uint32_t host, uint32_t motor, uint8_t data[8], FDCAN_TxHeaderTypeDef tx);
static FDCAN_TxHeaderTypeDef can_setting(void);
static int rs_exchange(uint32_t identifier, uint32_t host, uint32_t motor, uint8_t data[8], FDCAN_TxHeaderTypeDef tx);
static void scan_robostide(uint32_t host_id, FDCAN_TxHeaderTypeDef tx_header);
static void initlize_robostride(uint32_t host_id, FDCAN_TxHeaderTypeDef tx_header);
static uint16_t rs02_encode(float value, float min, float max);
static void rs02_put_u16_be(uint8_t *data, uint16_t value);
static int rs02_mit_command(uint32_t host, uint32_t motor, float angle_rad, float speed_rad_s, float kp, float kd, float torque_nm, FDCAN_TxHeaderTypeDef tx);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
int _write(int file, char *ptr, int len)
{
  (void)file;
  HAL_UART_Transmit(&huart2, (uint8_t*)ptr, (uint16_t)len, HAL_MAX_DELAY);
  return len;

}

static int rs_command(uint32_t type, uint32_t host, uint32_t motor, uint8_t data[8], FDCAN_TxHeaderTypeDef tx)
{
    const uint32_t identifier = (type << 24) | (host << 8) | motor;
    return rs_exchange(identifier, host, motor, data, tx);
}

static int rs_exchange(uint32_t identifier, uint32_t host, uint32_t motor, uint8_t data[8], FDCAN_TxHeaderTypeDef tx) {
    // 0x00	0	ID取得。モーター番号とMCU固有番号を問い合わせる
    // 0x01	1	運動制御（MIT風）。位置・速度・`Kp`・`Kd`・トルクを指令する
    // 0x02	2	状態フィードバック。モーターが角度・速度・トルク・温度・故障状態を返す
    // 0x03	3	有効化。モーターを指令に応じて動ける状態にする
    // 0x04	4	停止／故障クリア。データの先頭バイトで使い分ける
    // 0x06	6	機械原点の設定。現在位置をゼロとして設定する
    // 0x07	7	モーターのCAN ID変更
    // 0x11	17	パラメーター読み出し。たとえば電圧 VBUS や速度ゲインを読む
    // 0x12	18	パラメーター書き込み。たとえばモード・目標速度・電流上限を設定する
    // 0x15	21	故障の詳細通知。故障や警告のビットを返す
    tx.Identifier = identifier;
    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan3, &tx, data) != HAL_OK) {
        return 0;
    }

    const uint32_t expected = (2U << 24) | (motor << 8) | host;
    const uint32_t start = HAL_GetTick();

    while (HAL_GetTick() - start < 100U) {
        if (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan3, FDCAN_RX_FIFO0) == 0U) {
            continue;
        }

        FDCAN_RxHeaderTypeDef rx = {0};
        uint8_t rx_data[64] = {0};

        if (HAL_FDCAN_GetRxMessage(&hfdcan3, FDCAN_RX_FIFO0, &rx, rx_data) != HAL_OK) {
            return 0;
        }

        if (rx.IdType == FDCAN_EXTENDED_ID && rx.DataLength == FDCAN_DLC_BYTES_8 && (rx.Identifier & 0x1F00FFFFU) == expected) {
            return (rx.Identifier & 0x003F0000U) == 0U;
        }
    }
    return 0;
}

static uint16_t rs02_encode(float value, float min, float max)
{
    if (value < min) value = min;
    if (value > max) value = max;

    return (uint16_t)((value - min) * 65535.0f / (max - min) + 0.5f);
}

static void rs02_put_u16_be(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)(value >> 8);
    data[1] = (uint8_t)value;
}

static FDCAN_TxHeaderTypeDef can_setting(void) {
  // 送信id
  // 0〜7	8ビット	宛先。STM32 からモーターへ送るときは、モーターの CAN ID 
  // 8〜15	8ビット	追加情報の下位8ビット。ID取得要求では、ホスト ID
  // 16〜23	8ビット	追加情報の上位8ビット。ID取得要求では 0 。通信タイプによって用途が変わる。
  // 24〜28	5ビット	通信タイプ。0 は ID取得、3 はモーター有効化、4 は停止。

  // 返信id
  // ビット	値	意味
  //  28〜24	0	通信タイプ 0（ID取得の返信）
  //  15〜8	0x05	返信したモーターの CAN ID
  // 7〜0	0xFE	ID取得の返信で使われる固定値

  FDCAN_FilterTypeDef filter = {0};
  filter.IdType = FDCAN_EXTENDED_ID;
  filter.FilterIndex = 0u;
  filter.FilterType = FDCAN_FILTER_MASK;          // FILTERIDで設定した値に
  filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;  // FIFO0に
  filter.FilterID1 = 0U;
  filter.FilterID2 = 0U;
  

  if (HAL_FDCAN_ConfigFilter(&hfdcan3, &filter) != HAL_OK || HAL_FDCAN_ConfigGlobalFilter(&hfdcan3, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK || HAL_FDCAN_Start(&hfdcan3) != HAL_OK) {
    Error_Handler();
  }

  FDCAN_TxHeaderTypeDef tx_header = {0};
  tx_header.IdType = FDCAN_EXTENDED_ID;
  tx_header.TxFrameType = FDCAN_DATA_FRAME;
  tx_header.DataLength = FDCAN_DLC_BYTES_8;
  tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  tx_header.BitRateSwitch = FDCAN_BRS_OFF;            // 転送速度を変えない
  tx_header.FDFormat = FDCAN_CLASSIC_CAN;
  tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;  // fifoにデータを保存しない
  return tx_header;
}

static void scan_robostide(uint32_t host_id, FDCAN_TxHeaderTypeDef tx_header) {
    uint8_t tx_data[8] = {0};
    for (uint32_t candidate_id = 0U; candidate_id <= 127U; candidate_id++) {

      tx_header.Identifier = (host_id << 8) | candidate_id;
    
      if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan3, &tx_header, tx_data) != HAL_OK) {
        Error_Handler();
      }

      const uint32_t expected_reply = (candidate_id << 8) | 0xFEU;  // 受信すると予想されるID
      const uint32_t start_tick = HAL_GetTick();

      while ((HAL_GetTick() - start_tick) < 20U) {

        if (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan3, FDCAN_RX_FIFO0) == 0u) {  //受信データがあるか確認
          continue;
        }

        FDCAN_RxHeaderTypeDef rx_header = {0};
        uint8_t rx_data[64] = {0};

        if (HAL_FDCAN_GetRxMessage(&hfdcan3, FDCAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK) {
          Error_Handler();
        }

        if (rx_header.Identifier == expected_reply && rx_header.DataLength == FDCAN_DLC_BYTES_8) {
          found_motor_id = (int32_t)candidate_id;
          break;
        }
      }

      if (found_motor_id >= 0) {
        break;
      }
  }

  if (found_motor_id >= 0) {
    printf("canidが見つかりました。%dです。\n", (int)found_motor_id);
  } 
  else {
    printf("canidは見つかりませんでした。\n");
  }
  fflush(stdout);
}

static int rs02_mit_command(uint32_t host, uint32_t motor, float angle_rad, float speed_rad_s, float kp, float kd, float torque_nm, FDCAN_TxHeaderTypeDef tx)
{
    uint8_t data[8];

    rs02_put_u16_be(&data[0], rs02_encode(angle_rad, -12.566371f, 12.566371f));
    rs02_put_u16_be(&data[2], rs02_encode(speed_rad_s, -44.0f, 44.0f));
    rs02_put_u16_be(&data[4], rs02_encode(kp, 0.0f, 500.0f));
    rs02_put_u16_be(&data[6], rs02_encode(kd, 0.0f, 5.0f));

    const uint16_t torque = rs02_encode(torque_nm, -17.0f, 17.0f);

    const uint32_t identifier = (0x01U << 24) | ((uint32_t)torque << 8) | motor;
    return rs_exchange(identifier, host, motor, data, tx);
}

static void initlize_robostride(uint32_t host_id, FDCAN_TxHeaderTypeDef tx_header) {
  if (found_motor_id >= 0) {
    const uint32_t motor = (uint32_t)found_motor_id;

    // デバッガで run_test を 1 にするまで待つ
    while (run_test == 0U) {
        HAL_Delay(10U);
    }
    run_test = 0U;

    // | `type` |       指令        |                           送信データ8バイトの中身                      |
    // |   ---  |       ---         |                                    ---                                 |
    // | `0x00` | ID取得            | `00 00 00 00 00 00 00 00`。問い合わせ先のIDは、CAN IDのビット0〜7に |
    // | `0x01` | 運動制御（MIT風）  | `[0〜1]` 目標角度、`[2〜3]` 目標速度、`[4〜5]` `Kp`、`[6〜7]` `Kd`。それぞれ16ビットで**上位バイトから**送る。トルクはCAN ID側 |
    // | `0x02` | 状態フィードバック | モーターからSTM32へ返るタイプ |
    // | `0x03` | 有効化            |  00 00 00 00 00 00 00 00 |
    // | `0x04` | 停止／故障クリア   | 通常停止は 00 00 00 00 00 00 00 00。停止と故障クリアは 01 00 00 00 00 00 00 00。 |
    // | `0x06` | 機械原点を設定     | `[0] = 01`。現在位置を原点として設定する指令。 |
    // | `0x07` | モーターIDを変更   | 新IDは **CAN IDのビット16〜23** に入れる。 |
    // | `0x11` | パラメーターを読む | `[0〜1]` にパラメーター番号を**下位バイトから**入れ、`[2〜7]` は `00`。 |
    // | `0x12` | パラメーターを書く | `[0〜1]` にパラメーター番号を**下位バイトから**入れ、`[2〜3]` は `00`。値は `[4〜7]` に入れる。`uint8_t` なら `[4]` に入れる。 |
    // | `0x15` | 故障の詳細通知     | モーターからSTM32へ返るタイプ。 |

    uint8_t stop[8]       = {0};
    uint8_t speed_mode[8] = {0x05, 0x70, 0, 0, 2, 0, 0, 0};
    uint8_t speed_zero[8] = {0x0A, 0x70, 0, 0, 0, 0, 0, 0};
    uint8_t limit_1a[8]   = {0x18, 0x70, 0, 0, 0, 0, 0x80, 0x3F};
    uint8_t speed_slow[8] = {0x0A, 0x70, 0, 0, 0, 0, 0x00, 0x3F};  // 0と1で0x700Aで速度指令を書き込む 4から7でfloatで速度を指定,3F000000で0.5
    uint8_t enable[8]     = {0};
    uint8_t mit_mode[8] = {0x05, 0x70, 0, 0, 0, 0, 0, 0}; 

    int ok = rs_command(0x04U, host_id, motor, stop, tx_header) &&
             rs_command(0x12U, host_id, motor, speed_mode, tx_header) &&
             rs_command(0x12U, host_id, motor, speed_zero, tx_header) &&
             rs_command(0x12U, host_id, motor, limit_1a, tx_header) &&
             rs_command(0x03U, host_id, motor, enable, tx_header) &&
             rs_command(0x12U, host_id, motor, speed_slow, tx_header);  // 速度を0.5に指定

    if (ok) {
        HAL_Delay(3500U);
        rs_command(0x12U, host_id, motor, speed_zero, tx_header);       // 速度は0
    }

    const int speed_ok = ok;
    const int speed_stopped = rs_command(0x04U, host_id, motor, stop, tx_header);
    printf("Speed reply OK: %d, Stop reply OK: %d\r\n", speed_ok, speed_stopped);

    if (!speed_ok || !speed_stopped) {
      fflush(stdout);
      return;
    }

    ok = rs_command(0x12U, host_id, motor, mit_mode, tx_header) && rs_command(0x03U, host_id, motor, enable, tx_header);

    if (ok) {
      const uint32_t started = HAL_GetTick();

      while (HAL_GetTick() - started < 1000U) {
        // Kp=0で位置合わせをせず、Kdで0.5 rad/sへ近づける。
        ok = rs02_mit_command(host_id, motor, 0.0f, 0.5f, 0.0f, 0.4f, 0.0f, tx_header);
        if (!ok) {
            break;
        }
        HAL_Delay(10U);
      }
    }


    int stopped = rs_command(0x04U, host_id, motor, stop, tx_header);
    printf("Motion reply OK: %d, Stop reply OK: %d\r\n", ok, stopped);
    fflush(stdout);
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
  MX_FDCAN1_Init();
  MX_TIM6_Init();
  MX_FDCAN3_Init();
  /* USER CODE BEGIN 2 */
  const uint32_t host_id = 0xFDU;
  const FDCAN_TxHeaderTypeDef tx_header = can_setting();
  scan_robostide(host_id, tx_header);
  initlize_robostride(host_id, tx_header);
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
  hfdcan1.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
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
  hfdcan1.Init.ExtFiltersNbr = 1;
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
  hfdcan3.Init.DataPrescaler = 1;
  hfdcan3.Init.DataSyncJumpWidth = 1;
  hfdcan3.Init.DataTimeSeg1 = 15;
  hfdcan3.Init.DataTimeSeg2 = 4;
  hfdcan3.Init.StdFiltersNbr = 1;
  hfdcan3.Init.ExtFiltersNbr = 1;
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
