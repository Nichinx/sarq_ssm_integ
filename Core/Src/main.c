/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include <string.h>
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
CAN_HandleTypeDef hcan1;
SPI_HandleTypeDef hspi2;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */
#define RX_BUF_SIZE 256
uint8_t rxBuffer[RX_BUF_SIZE]; // Full message buffer
uint8_t rxIndex = 0;
uint8_t dataReady = 0;

#define CAN_BUF_SIZE 512
char canBuffer[CAN_BUF_SIZE];

#define MAX_NODES 40
#define POLL_WINDOW_MS 350UL
#define EXPECTED_NODES   30
#define PER_NODE_MS      200
#define MAX_POLL_MS      300000   // 5 minutes

typedef struct {
	int16_t x;
	int16_t y;
	int16_t z;
	uint32_t node_id;
	uint8_t valid;
} AccelData;

AccelData accel1_nodes[MAX_NODES];
AccelData accel2_nodes[MAX_NODES];
uint8_t accel1_count = 0;
uint8_t accel2_count = 0;

uint8_t poll_in_progress = 0;
uint32_t poll_start_ms = 0;
uint32_t poll_window_ms = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_CAN1_Init(void);
static void MX_SPI2_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

CAN_TxHeaderTypeDef TxHeader;
CAN_RxHeaderTypeDef RxHeader;

uint8_t txData[8];	//Max size of data field is 8 bytes, 8*8=64.
uint8_t rxData[8];	//Max size of data field is 8 bytes, 8*8=64.
uint32_t TxMailbox;

void canSend(uint8_t command, uint32_t transmit_id) {
    char debug_msg[128];

    TxHeader.ExtId = transmit_id;
    TxHeader.IDE = CAN_ID_EXT;
    TxHeader.RTR = CAN_RTR_DATA;
    TxHeader.DLC = 1;
    TxHeader.TransmitGlobalTime = DISABLE;

    txData[0] = command;

//    sprintf(debug_msg, "📤 Sending CMD %d to ID 0x%08lX\r\n", command, transmit_id);
//    HAL_UART_Transmit(&huart3, (uint8_t *)debug_msg, strlen(debug_msg), HAL_MAX_DELAY);

    while (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0) {
    }

    if (HAL_CAN_AddTxMessage(&hcan1, &TxHeader, txData, &TxMailbox) == HAL_OK) {
//        HAL_UART_Transmit(&huart3, (uint8_t *)"✅ TX OK\r\n", 11, HAL_MAX_DELAY);
    } else {
//        HAL_UART_Transmit(&huart3, (uint8_t *)"❌ TX Failed\r\n", 15, HAL_MAX_DELAY);
    }
}

static inline int16_t combine_bytes(uint8_t low, uint8_t high) {
    return (int16_t)((uint16_t)high << 8 | (uint16_t)low);
}

static uint8_t node_exists(AccelData *arr, uint8_t count, uint32_t node_id) {
    for (uint8_t i = 0; i < count; ++i) {
        if (arr[i].valid && arr[i].node_id == node_id) return 1;
    }
    return 0;
}

void interpret_frame_nonblocking(const CAN_RxHeaderTypeDef *hdr, const uint8_t *rx) {
    if (hdr->IDE != CAN_ID_EXT || hdr->DLC < 7) {
        return;
    }

    uint8_t cmd = rx[0];
    int16_t x = combine_bytes(rx[1], rx[2]);
    int16_t y = combine_bytes(rx[3], rx[4]);
    int16_t z = combine_bytes(rx[5], rx[6]);
    uint32_t node_id = hdr->ExtId;

    if (cmd == 11) {
        if (accel1_count < MAX_NODES && !node_exists(accel1_nodes, accel1_count, node_id)) {
            accel1_nodes[accel1_count].x = x;
            accel1_nodes[accel1_count].y = y;
            accel1_nodes[accel1_count].z = z;
            accel1_nodes[accel1_count].node_id = node_id;
            accel1_nodes[accel1_count].valid = 1;
            ++accel1_count;
        }
    } else if (cmd == 12) {
        if (accel2_count < MAX_NODES && !node_exists(accel2_nodes, accel2_count, node_id)) {
            accel2_nodes[accel2_count].x = x;
            accel2_nodes[accel2_count].y = y;
            accel2_nodes[accel2_count].z = z;
            accel2_nodes[accel2_count].node_id = node_id;
            accel2_nodes[accel2_count].valid = 1;
            ++accel2_count;
        }
    } else {
        // other commands: ignore or extend logic
    }
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan) {
    // Drain all available messages in FIFO0
    while (HAL_CAN_GetRxFifoFillLevel(&hcan1, CAN_RX_FIFO0) > 0) {
        if (HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &RxHeader, rxData) == HAL_OK) {
            interpret_frame_nonblocking(&RxHeader, rxData);
        } else {
            // if message retrieval failed, just break to avoid busy loop
            break;
        }
    }
}

void print_poll_summary_and_clear(void) {
    char linebuf[256];

    for (uint8_t i = 0; i < accel1_count; ++i) {
        if (accel1_nodes[i].valid) {
            snprintf(linebuf, sizeof(linebuf),
                     "Calib Accel1 - %lu | %d, %d, %d\r\n",
                     accel1_nodes[i].node_id,
                     accel1_nodes[i].x, accel1_nodes[i].y, accel1_nodes[i].z);
            HAL_UART_Transmit(&huart3, (uint8_t *)linebuf, strlen(linebuf), HAL_MAX_DELAY);
        }
    }
    for (uint8_t i = 0; i < accel2_count; ++i) {
        if (accel2_nodes[i].valid) {
            snprintf(linebuf, sizeof(linebuf),
                     "Calib Accel2 - %lu | %d, %d, %d\r\n",
                     accel2_nodes[i].node_id,
                     accel2_nodes[i].x, accel2_nodes[i].y, accel2_nodes[i].z);
            HAL_UART_Transmit(&huart3, (uint8_t *)linebuf, strlen(linebuf), HAL_MAX_DELAY);
        }
    }

    snprintf(linebuf, sizeof(linebuf), "TOTALS -> Accel1: %u nodes, Accel2: %u nodes\r\n",
             (unsigned)accel1_count, (unsigned)accel2_count);
    HAL_UART_Transmit(&huart3, (uint8_t *)linebuf, strlen(linebuf), HAL_MAX_DELAY);

    // Clear arrays
    for (uint8_t i = 0; i < accel1_count; ++i) accel1_nodes[i].valid = 0;
    for (uint8_t i = 0; i < accel2_count; ++i) accel2_nodes[i].valid = 0;
    accel1_count = 0;
    accel2_count = 0;

    poll_in_progress = 0;
}

void start_poll_window(void) {
    poll_in_progress = 1;
    poll_start_ms = HAL_GetTick();
    poll_window_ms = EXPECTED_NODES * PER_NODE_MS;
    if (poll_window_ms > MAX_POLL_MS) {
        poll_window_ms = MAX_POLL_MS;
    }
}

void print_poll_summary(void) {
    char buf[256];

    HAL_UART_Transmit(&huart3, (uint8_t *)"Accel1 Data:\r\n", 14, HAL_MAX_DELAY);
    for (int i = 0; i < accel1_count; i++) {
        snprintf(buf, sizeof(buf),
                 "ID=%lu | x=%d, y=%d, z=%d\r\n",
                 accel1_nodes[i].node_id,
                 accel1_nodes[i].x,
                 accel1_nodes[i].y,
                 accel1_nodes[i].z);
        HAL_UART_Transmit(&huart3, (uint8_t *)buf, strlen(buf), HAL_MAX_DELAY);
    }

    HAL_UART_Transmit(&huart3, (uint8_t *)"Accel2 Data:\r\n", 14, HAL_MAX_DELAY);
    for (int i = 0; i < accel2_count; i++) {
        snprintf(buf, sizeof(buf),
                 "ID=%lu | x=%d, y=%d, z=%d\r\n",
                 accel2_nodes[i].node_id,
                 accel2_nodes[i].x,
                 accel2_nodes[i].y,
                 accel2_nodes[i].z);
        HAL_UART_Transmit(&huart3, (uint8_t *)buf, strlen(buf), HAL_MAX_DELAY);
    }

    snprintf(buf, sizeof(buf),
             "TOTALS -> Accel1: %d nodes, Accel2: %d nodes\r\n<<<",
             accel1_count, accel2_count);
    HAL_UART_Transmit(&huart3, (uint8_t *)buf, strlen(buf), HAL_MAX_DELAY);
}


void reset_poll_accumulators(void) {
    accel1_count = 0;
    accel2_count = 0;

    for (int i = 0; i < MAX_NODES; i++) {
        accel1_nodes[i].valid = 0;
        accel2_nodes[i].valid = 0;
    }
}


void poll_manager(void) {
    if (!poll_in_progress) return;

    uint32_t elapsed = HAL_GetTick() - poll_start_ms;

    if (accel1_count >= EXPECTED_NODES && accel2_count >= EXPECTED_NODES) {
        poll_in_progress = 0;
        print_poll_summary();
        reset_poll_accumulators();
        return;
    }

    if (elapsed >= poll_window_ms) {
        poll_in_progress = 0;
        print_poll_summary();
        reset_poll_accumulators();
    }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
    if (huart->Instance == USART3) {
        // ensure buffer termination (Size is number of bytes received)
        if (Size >= RX_BUF_SIZE) Size = RX_BUF_SIZE - 1;
        rxBuffer[Size] = '\0';

        for (int i = 0; i < Size; i++) {
            if (rxBuffer[i] == '\r' || rxBuffer[i] == '\n') {
                rxBuffer[i] = '\0';
                break;
            }
        }

        if (strstr((char *)rxBuffer, "CMD") != NULL) {
            canSend(11, 0x00000001);
            canSend(12, 0x00000001);

            start_poll_window();
        }
        else if (strcmp((char *)rxBuffer, "HELLO") == 0) {
            char msg[] = "HI FROM STM32\n<<<";
            HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);
        }
        else if (strcmp((char *)rxBuffer, "HEP HEP") == 0) {
            char msg[] = "HOORAY!\n<<<";
            HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);
        }
        else {
            char msg[128];
            snprintf(msg, sizeof(msg), "STM32 Received: %s\n<<<", rxBuffer);
            HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);
        }

        HAL_UARTEx_ReceiveToIdle_IT(&huart3, rxBuffer, sizeof(rxBuffer));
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
  MX_CAN1_Init();
  MX_SPI2_Init();
  MX_USART3_UART_Init();
  MX_USART2_UART_Init();

  /* USER CODE BEGIN 2 */
  char *hello = "STM32 Ready\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t *)hello, strlen(hello), HAL_MAX_DELAY); // To ESP32
  HAL_UARTEx_ReceiveToIdle_IT(&huart3, rxBuffer, sizeof(rxBuffer));  // start idle-line reception

  HAL_CAN_Start(&hcan1);
  if(HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
  {
	  Error_Handler();
  }

  /* USER CODE END 2 */

   while (1) {
	   poll_manager();
   }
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
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_MSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }

  /** Enable MSI Auto calibration
  */
  HAL_RCCEx_EnableMSIPLLMode();
}

/**
  * @brief CAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 20;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_2TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = DISABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = DISABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */
  CAN_FilterTypeDef canfilterconfig;

  canfilterconfig.FilterActivation = CAN_FILTER_ENABLE;
  canfilterconfig.FilterBank = 0;
  canfilterconfig.FilterFIFOAssignment = CAN_FILTER_FIFO0;
  canfilterconfig.FilterIdHigh = 0x8000 >> 0;	//the most significant bit of ExtID (in 32-bit mode)
  canfilterconfig.FilterIdLow = 0x0001 << 3;	//the least significant bit of ExtID (in 32-bit mode)
  canfilterconfig.FilterMaskIdHigh = 0x1000 >> 0;	//all bits are 0 (don't care) therefore all identifiers are accepted
  canfilterconfig.FilterMaskIdLow = 0x0000 << 0;	//all bits are 0 (don't care) therefore all identifiers are accepted
  canfilterconfig.FilterMode = CAN_FILTERMODE_IDMASK;
  canfilterconfig.FilterScale = CAN_FILTERSCALE_32BIT;

  HAL_CAN_ConfigFilter(&hcan1,&canfilterconfig);
  /* USER CODE END CAN1_Init 2 */

}

/**
  * @brief SPI2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI2_Init(void)
{

  /* USER CODE BEGIN SPI2_Init 0 */

  /* USER CODE END SPI2_Init 0 */

  /* USER CODE BEGIN SPI2_Init 1 */

  /* USER CODE END SPI2_Init 1 */
  /* SPI2 parameter configuration*/
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES;
  hspi2.Init.DataSize = SPI_DATASIZE_4BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi2.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 7;
  hspi2.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi2.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI2_Init 2 */

  /* USER CODE END SPI2_Init 2 */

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
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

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
  HAL_GPIO_WritePin(SPI2_SDCS_GPIO_Port, SPI2_SDCS_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, CAN1_STB_Pin|CAN1_SHDN_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : SPI2_SDCS_Pin */
  GPIO_InitStruct.Pin = SPI2_SDCS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(SPI2_SDCS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : CAN1_STB_Pin CAN1_SHDN_Pin */
  GPIO_InitStruct.Pin = CAN1_STB_Pin|CAN1_SHDN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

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
