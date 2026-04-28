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
#include "can.h"
#include "tim.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* C机按照协议固定发送 0x201 标准帧 */
#define C_NODE_CAN_STD_ID                 0x201U
/* 测速窗口固定为 100ms，对应协议中的 sample_window_ms */
#define SPEED_SAMPLE_WINDOW_MS            100U
/* 每转对应的脉冲数，需要按实际测速传感器参数修改 */
#define SPEED_SENSOR_PULSES_PER_REV       20U
/* 连续多个测速窗口没有脉冲时，置位“测速超时”状态 */
#define SPEED_TIMEOUT_WINDOWS             5U

/* speed_state.bit0：转速数据有效 */
#define SPEED_STATE_VALID                 (1U << 0)
/* speed_state.bit1：当前检测到电机在转动 */
#define SPEED_STATE_ROTATING              (1U << 1)
/* speed_state.bit2：测速超时 */
#define SPEED_STATE_TIMEOUT               (1U << 2)
/* speed_state.bit3：传感器异常，当前版本暂未使用 */
#define SPEED_STATE_SENSOR_ERROR          (1U << 3)

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* 在 PA0 外部中断中累计的脉冲总数，供 100ms 周期任务读取 */
static volatile uint32_t g_pulse_accumulator = 0U;
/* 标记当前是否有一帧新的测速数据等待发送 */
static volatile uint8_t g_speed_frame_pending = 0U;
/* 按协议格式缓存待发送的 0x201 数据区 */
static volatile uint8_t g_speed_frame_data[8] = {0U};

/* 周期发送计数器，对应协议中的 alive_cnt */
static uint8_t g_alive_cnt = 0U;
/* 连续无脉冲窗口计数，用于生成测速超时标志 */
static uint8_t g_zero_pulse_windows = 0U;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
/* 完成 C机业务初始化：过滤器、CAN 启动、TIM3 启动 */
static void NodeC_Init(void);
/* 配置 CAN 过滤器，当前版本 C机 不接收业务帧 */
static void NodeC_CAN_FilterInit(void);
/* 主循环中的业务处理入口，这里只负责发送待发报文 */
static void NodeC_Process(void);
/* 将本周期采集到的脉冲数打包成 0x201 测速反馈帧 */
static void NodeC_BuildSpeedFeedbackFrame(uint32_t pulse_count);
/* 发送缓存中的 0x201 报文 */
static void NodeC_SendPendingFrame(void);
/* 按测速窗口和每转脉冲数把脉冲数换算成 rpm */
static uint16_t NodeC_ConvertPulseToRpm(uint32_t pulse_count);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/**
  * @brief  初始化 C机 的运行逻辑
  * @note   这里在 CubeMX 外设初始化完成后，继续完成过滤器配置、
  *         启动 CAN 外设，以及启动 TIM3 的 100ms 周期中断
  * @retval None
  */
static void NodeC_Init(void)
{
  NodeC_CAN_FilterInit();

  if (HAL_CAN_Start(&hcan) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_TIM_Base_Start_IT(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief  配置 C机 的 CAN 过滤器
  * @note   当前协议中 C机 只负责发送 0x201，不处理业务接收。
  *         这里把过滤器设成只匹配 0x7FF，等价于业务上“基本不接收”
  * @retval None
  */
static void NodeC_CAN_FilterInit(void)
{
  CAN_FilterTypeDef can_filter = {0};

  can_filter.FilterBank = 0;
  can_filter.FilterMode = CAN_FILTERMODE_IDMASK;
  can_filter.FilterScale = CAN_FILTERSCALE_32BIT;
  can_filter.FilterIdHigh = (0x7FFU << 5);
  can_filter.FilterIdLow = 0U;
  can_filter.FilterMaskIdHigh = (0x7FFU << 5);
  can_filter.FilterMaskIdLow = 0U;
  can_filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
  can_filter.FilterActivation = ENABLE;
  can_filter.SlaveStartFilterBank = 14;

  if (HAL_CAN_ConfigFilter(&hcan, &can_filter) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief  C机 主循环处理函数
  * @note   当前只在主循环中检查是否存在待发送测速帧，
  *         如果有，则尝试写入 CAN 发送邮箱
  * @retval None
  */
static void NodeC_Process(void)
{
  if (g_speed_frame_pending != 0U)
  {
    NodeC_SendPendingFrame();
  }
}

/**
  * @brief  根据采样窗口内的脉冲数构建 0x201 测速反馈帧
  * @param  pulse_count: 当前 100ms 窗口内统计到的脉冲数
  * @note   会同时更新 rpm、speed_state、pulse_count、alive_cnt 等字段
  * @retval None
  */
static void NodeC_BuildSpeedFeedbackFrame(uint32_t pulse_count)
{
  uint16_t rpm = NodeC_ConvertPulseToRpm(pulse_count);
  uint8_t speed_state = SPEED_STATE_VALID;

  if (pulse_count > 0U)
  {
    g_zero_pulse_windows = 0U;
    speed_state |= SPEED_STATE_ROTATING;
  }
  else
  {
    if (g_zero_pulse_windows < 0xFFU)
    {
      g_zero_pulse_windows++;
    }

    if (g_zero_pulse_windows >= SPEED_TIMEOUT_WINDOWS)
    {
      speed_state |= SPEED_STATE_TIMEOUT;
    }
  }

  g_speed_frame_data[0] = (uint8_t)(rpm & 0xFFU);
  g_speed_frame_data[1] = (uint8_t)((rpm >> 8) & 0xFFU);
  g_speed_frame_data[2] = speed_state;
  g_speed_frame_data[3] = SPEED_SAMPLE_WINDOW_MS;
  g_speed_frame_data[4] = (pulse_count > 0xFFU) ? 0xFFU : (uint8_t)pulse_count;
  g_speed_frame_data[5] = 0U;
  g_speed_frame_data[6] = 0U;
  g_speed_frame_data[7] = g_alive_cnt++;
  g_speed_frame_pending = 1U;
}

/**
  * @brief  发送待发送的 0x201 报文
  * @note   如果当前没有空闲发送邮箱，则本次先不发，留到下一轮主循环继续尝试
  * @retval None
  */
static void NodeC_SendPendingFrame(void)
{
  CAN_TxHeaderTypeDef tx_header = {0};
  uint32_t tx_mailbox = 0U;
  uint8_t tx_data[8];

  if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan) == 0U)
  {
    return;
  }

  __disable_irq();
  memcpy(tx_data, (const void *)g_speed_frame_data, sizeof(tx_data));
  g_speed_frame_pending = 0U;
  __enable_irq();

  tx_header.StdId = C_NODE_CAN_STD_ID;
  tx_header.ExtId = 0U;
  tx_header.IDE = CAN_ID_STD;
  tx_header.RTR = CAN_RTR_DATA;
  tx_header.DLC = 8U;
  tx_header.TransmitGlobalTime = DISABLE;

  if (HAL_CAN_AddTxMessage(&hcan, &tx_header, tx_data, &tx_mailbox) != HAL_OK)
  {
    __disable_irq();
    memcpy((void *)g_speed_frame_data, tx_data, sizeof(tx_data));
    g_speed_frame_pending = 1U;
    __enable_irq();
  }
}

/**
  * @brief  将采样窗口内的脉冲数换算成转速 rpm
  * @param  pulse_count: 100ms 窗口内的脉冲数
  * @retval uint16_t: 计算得到的转速，单位 rpm
  */
static uint16_t NodeC_ConvertPulseToRpm(uint32_t pulse_count)
{
  uint32_t rpm;

  rpm = pulse_count * (60000U / SPEED_SAMPLE_WINDOW_MS);
  rpm /= SPEED_SENSOR_PULSES_PER_REV;

  if (rpm > 0xFFFFU)
  {
    rpm = 0xFFFFU;
  }

  return (uint16_t)rpm;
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
  MX_CAN_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */
  NodeC_Init();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    NodeC_Process();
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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
/**
  * @brief  外部中断回调函数
  * @param  GPIO_Pin: 触发中断的引脚
  * @note   PA0 每检测到一个上升沿，就累计一个测速脉冲
  * @retval None
  */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == GPIO_PIN_0)
  {
    g_pulse_accumulator++;
  }
}

/**
  * @brief  定时器周期回调函数
  * @param  htim: 触发回调的定时器句柄
  * @note   TIM3 每 100ms 进入一次这里，读取并清零脉冲计数，
  *         然后生成一帧新的测速反馈报文
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  uint32_t pulse_snapshot;

  if (htim->Instance != TIM3)
  {
    return;
  }

  pulse_snapshot = g_pulse_accumulator;
  g_pulse_accumulator = 0U;
  NodeC_BuildSpeedFeedbackFrame(pulse_snapshot);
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
