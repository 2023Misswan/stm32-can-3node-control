#include "node_a_app.h"
#include "can.h"
#include "tim.h"
#include "gpio.h"
#include <string.h>

/**
  * @brief  B 机发给 A 机的命令帧 ID。
  */
#define NODE_A_CAN_RX_STD_ID                  0x101U

/**
  * @brief  A 机发给 B 机的状态帧 ID。
  */
#define NODE_A_CAN_TX_STD_ID                  0x181U

/**
  * @brief  本协议固定使用 8 字节数据区。
  */
#define NODE_A_CAN_DLC                        8U

/**
  * @brief  TIM3 重配置后的 100ms 周期计数值。
  */
#define NODE_A_TIM3_PERIOD_100MS              999U

/**
  * @brief  TIM4 重配置为 1us 计时基准时使用的预分频值。
  */
#define NODE_A_TIM4_PRESCALER_1US             71U

/**
  * @brief  TIM4 最大计数周期，用于微秒延时。
  */
#define NODE_A_TIM4_PERIOD_MAX                65535U

/**
  * @brief  停止档对应的 PWM 占空比。
  */
#define NODE_A_GEAR_STOP_DUTY                 0U

/**
  * @brief  低速档对应的 PWM 占空比。
  */
#define NODE_A_GEAR_LOW_DUTY                  80U

/**
  * @brief  中速档对应的 PWM 占空比。
  */
#define NODE_A_GEAR_MID_DUTY                  90U

/**
  * @brief  高速档对应的 PWM 占空比。
  */
#define NODE_A_GEAR_HIGH_DUTY                 95U

/**
  * @brief  DS18B20 跳过 ROM 指令，单总线上只有一个传感器时使用。
  */
#define NODE_A_DS18B20_CMD_SKIP_ROM           0xCCU

/**
  * @brief  DS18B20 启动温度转换指令。
  */
#define NODE_A_DS18B20_CMD_CONVERT_T          0x44U

/**
  * @brief  DS18B20 读取暂存器指令。
  */
#define NODE_A_DS18B20_CMD_READ_SCRATCHPAD    0xBEU

/**
  * @brief  DS18B20 12bit 分辨率最大转换时间约 750ms，这里等待 8 个 100ms 周期。
  */
#define NODE_A_DS18B20_CONVERSION_TICKS       8U

/**
  * @brief  motor_state.bit0：电机已使能。
  */
#define NODE_A_MOTOR_STATE_ENABLED            (1U << 0)

/**
  * @brief  motor_state.bit1：电机正在运行。
  */
#define NODE_A_MOTOR_STATE_RUNNING            (1U << 1)

/**
  * @brief  motor_state.bit2：当前命令执行成功。
  */
#define NODE_A_MOTOR_STATE_CMD_SUCCESS        (1U << 2)

/**
  * @brief  motor_state.bit3：当前命令非法。
  */
#define NODE_A_MOTOR_STATE_CMD_INVALID        (1U << 3)

/**
  * @brief  temp_state.bit0：温度数据有效。
  */
#define NODE_A_TEMP_STATE_VALID               (1U << 0)

/**
  * @brief  temp_state.bit1：DS18B20 未响应。
  */
#define NODE_A_TEMP_STATE_NO_RESPONSE         (1U << 1)

/**
  * @brief  temp_state.bit2：DS18B20 CRC 校验错误。
  */
#define NODE_A_TEMP_STATE_CRC_ERROR           (1U << 2)

/**
  * @brief  control_flags.bit0：允许电机输出。
  */
#define NODE_A_CONTROL_FLAG_OUTPUT_ENABLE     (1U << 0)

/**
  * @brief  control_flags.bit1：急停。
  */
#define NODE_A_CONTROL_FLAG_ESTOP             (1U << 1)

/**
  * @brief  A 机接收到的控制命令结构体。
  */
typedef struct
{
  /** @brief 目标档位，0=停止，1=低速，2=中速，3=高速。 */
  uint8_t target_gear;
  /** @brief 控制模式，0=按档位预设 PWM，1=直接按 target_duty 控制。 */
  uint8_t control_mode;
  /** @brief 目标占空比，control_mode=1 时有效。 */
  uint8_t target_duty;
  /** @brief 命令序号，由 B 机每次发送时递增。 */
  uint8_t cmd_seq;
  /** @brief 控制标志位，包含输出使能和急停。 */
  uint8_t control_flags;
} NodeA_CommandTypeDef;

/**
  * @brief  A 机对外上报的状态结构体。
  */
typedef struct
{
  /** @brief 温度值，单位 0.1 摄氏度，例如 253 表示 25.3 摄氏度。 */
  int16_t temperature_deci_c;
  /** @brief 当前实际档位。 */
  uint8_t actual_gear;
  /** @brief 当前实际 PWM 占空比。 */
  uint8_t actual_duty;
  /** @brief 电机状态位。 */
  uint8_t motor_state;
  /** @brief 温度传感器状态位。 */
  uint8_t temp_state;
  /** @brief 最近一次已处理命令的序号回显。 */
  uint8_t ack_cmd_seq;
  /** @brief 周期计数器，每发送一次状态帧加 1。 */
  uint8_t alive_cnt;
} NodeA_StatusTypeDef;

/** @brief 保存最近一次收到的控制命令。 */
static NodeA_CommandTypeDef g_node_a_last_command = {0};

/** @brief 保存当前要上报给 B 机的状态。 */
static NodeA_StatusTypeDef g_node_a_status = {0};

/** @brief 标记当前是否有一帧状态数据需要发送。 */
static volatile uint8_t g_node_a_status_send_pending = 0U;

/** @brief 标记当前是否需要执行一次温度读取流程。 */
static volatile uint8_t g_node_a_temperature_service_due = 0U;

/** @brief 标记 DS18B20 是否已经启动了一次温度转换。 */
static uint8_t g_node_a_temperature_conversion_active = 0U;

/** @brief 记录 DS18B20 温度转换已经等待了多少个 100ms 周期。 */
static uint8_t g_node_a_temperature_conversion_ticks = 0U;

static void NodeA_ReconfigureTimers(void);
static void NodeA_CANFilterInit(void);
static void NodeA_RequestStatusSend(void);
static void NodeA_SendPendingStatus(void);
static void NodeA_BuildStatusPayload(uint8_t payload[8]);
static void NodeA_HandleReceivedCommand(void);
static void NodeA_ApplyCommand(const CAN_RxHeaderTypeDef *rx_header, const uint8_t rx_data[8]);
static void NodeA_ApplyMotorOutput(uint8_t driver_enabled, uint8_t duty_percent);
static void NodeA_SetMotorDirectionForward(void);
static void NodeA_SetMotorStop(void);
static void NodeA_SetPwmDutyPercent(uint8_t duty_percent);
static uint8_t NodeA_MapGearToDuty(uint8_t gear);
static void NodeA_StartTemperatureConversion(void);
static void NodeA_ServiceTemperature(void);
static HAL_StatusTypeDef NodeA_DS18B20_ReadTemperature(int16_t *temperature_deci_c);
static void NodeA_DS18B20_WriteByte(uint8_t data);
static uint8_t NodeA_DS18B20_ReadByte(void);
static uint8_t NodeA_DS18B20_Reset(void);
static void NodeA_DS18B20_WriteBit(uint8_t bit_value);
static uint8_t NodeA_DS18B20_ReadBit(void);
static uint8_t NodeA_DS18B20_Crc8(const uint8_t *data, uint8_t length);
static void NodeA_DelayUs(uint16_t delay_us);

/**
  * @brief  初始化 A 机应用层逻辑。
  */
void NodeA_AppInit(void)
{
  memset(&g_node_a_last_command, 0, sizeof(g_node_a_last_command));
  memset(&g_node_a_status, 0, sizeof(g_node_a_status));

  NodeA_ReconfigureTimers();
  NodeA_CANFilterInit();

  if (HAL_CAN_Start(&hcan) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_CAN_ActivateNotification(&hcan, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_TIM_Base_Start(&htim4) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_TIM_Base_Start_IT(&htim3) != HAL_OK)
  {
    Error_Handler();
  }

  NodeA_SetMotorStop();
  NodeA_SetPwmDutyPercent(0U);
  NodeA_StartTemperatureConversion();
  NodeA_RequestStatusSend();
}

/**
  * @brief  A 机主循环处理函数。
  */
void NodeA_Process(void)
{
  if (g_node_a_temperature_service_due != 0U)
  {
    g_node_a_temperature_service_due = 0U;
    NodeA_ServiceTemperature();
  }

  if (g_node_a_status_send_pending != 0U)
  {
    NodeA_SendPendingStatus();
  }
}

/**
  * @brief  在用户代码中重新设置 TIM3 和 TIM4 参数。
  */
static void NodeA_ReconfigureTimers(void)
{
  htim3.Init.Period = NODE_A_TIM3_PERIOD_100MS;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }

  htim4.Init.Prescaler = NODE_A_TIM4_PRESCALER_1US;
  htim4.Init.Period = NODE_A_TIM4_PERIOD_MAX;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief  配置 A 机 CAN 过滤器，只接收 B 机下发的 0x101 命令帧。
  */
static void NodeA_CANFilterInit(void)
{
  CAN_FilterTypeDef can_filter = {0};

  can_filter.FilterBank = 0U;
  can_filter.FilterMode = CAN_FILTERMODE_IDMASK;
  can_filter.FilterScale = CAN_FILTERSCALE_32BIT;
  can_filter.FilterIdHigh = (NODE_A_CAN_RX_STD_ID << 5);
  can_filter.FilterIdLow = 0U;
  can_filter.FilterMaskIdHigh = (0x7FFU << 5);
  can_filter.FilterMaskIdLow = 0U;
  can_filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
  can_filter.FilterActivation = ENABLE;
  can_filter.SlaveStartFilterBank = 14U;

  if (HAL_CAN_ConfigFilter(&hcan, &can_filter) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief  请求发送一帧新的状态报文。
  */
static void NodeA_RequestStatusSend(void)
{
  g_node_a_status_send_pending = 1U;
}

/**
  * @brief  发送待发送的 0x181 状态帧。
  */
static void NodeA_SendPendingStatus(void)
{
  CAN_TxHeaderTypeDef tx_header = {0};
  uint32_t tx_mailbox = 0U;
  uint8_t tx_data[NODE_A_CAN_DLC] = {0};

  if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan) == 0U)
  {
    return;
  }

  NodeA_BuildStatusPayload(tx_data);

  tx_header.StdId = NODE_A_CAN_TX_STD_ID;
  tx_header.ExtId = 0U;
  tx_header.IDE = CAN_ID_STD;
  tx_header.RTR = CAN_RTR_DATA;
  tx_header.DLC = NODE_A_CAN_DLC;
  tx_header.TransmitGlobalTime = DISABLE;

  if (HAL_CAN_AddTxMessage(&hcan, &tx_header, tx_data, &tx_mailbox) == HAL_OK)
  {
    g_node_a_status_send_pending = 0U;
    g_node_a_status.alive_cnt++;
  }
}

/**
  * @brief  按协议格式组装 0x181 状态帧数据区。
  */
static void NodeA_BuildStatusPayload(uint8_t payload[8])
{
  payload[0] = (uint8_t)(g_node_a_status.temperature_deci_c & 0xFF);
  payload[1] = (uint8_t)((g_node_a_status.temperature_deci_c >> 8) & 0xFF);
  payload[2] = g_node_a_status.actual_gear;
  payload[3] = g_node_a_status.actual_duty;
  payload[4] = g_node_a_status.motor_state;
  payload[5] = g_node_a_status.temp_state;
  payload[6] = g_node_a_status.ack_cmd_seq;
  payload[7] = g_node_a_status.alive_cnt;
}

/**
  * @brief  从 CAN FIFO0 中读取并处理命令帧。
  */
static void NodeA_HandleReceivedCommand(void)
{
  CAN_RxHeaderTypeDef rx_header = {0};
  uint8_t rx_data[NODE_A_CAN_DLC] = {0};

  if (HAL_CAN_GetRxMessage(&hcan, CAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK)
  {
    return;
  }

  NodeA_ApplyCommand(&rx_header, rx_data);
}

/**
  * @brief  解析并执行 B 机下发的 0x101 命令。
  */
static void NodeA_ApplyCommand(const CAN_RxHeaderTypeDef *rx_header, const uint8_t rx_data[8])
{
  uint8_t command_valid = 1U;
  uint8_t driver_enabled = 0U;
  uint8_t output_duty = 0U;

  if ((rx_header->IDE != CAN_ID_STD) ||
      (rx_header->RTR != CAN_RTR_DATA) ||
      (rx_header->StdId != NODE_A_CAN_RX_STD_ID) ||
      (rx_header->DLC != NODE_A_CAN_DLC))
  {
    return;
  }

  g_node_a_last_command.target_gear = rx_data[0];
  g_node_a_last_command.control_mode = rx_data[1];
  g_node_a_last_command.target_duty = rx_data[2];
  g_node_a_last_command.cmd_seq = rx_data[3];
  g_node_a_last_command.control_flags = rx_data[4];

  g_node_a_status.motor_state &= (uint8_t)~(NODE_A_MOTOR_STATE_CMD_SUCCESS | NODE_A_MOTOR_STATE_CMD_INVALID);

  if (g_node_a_last_command.target_gear > 3U)
  {
    command_valid = 0U;
  }

  if (g_node_a_last_command.control_mode > 1U)
  {
    command_valid = 0U;
  }

  if ((g_node_a_last_command.control_mode == 1U) && (g_node_a_last_command.target_duty > 100U))
  {
    command_valid = 0U;
  }

  if (command_valid != 0U)
  {
    if (g_node_a_last_command.control_mode == 0U)
    {
      output_duty = NodeA_MapGearToDuty(g_node_a_last_command.target_gear);
    }
    else
    {
      output_duty = g_node_a_last_command.target_duty;
    }

    driver_enabled = (uint8_t)((g_node_a_last_command.control_flags & NODE_A_CONTROL_FLAG_OUTPUT_ENABLE) != 0U);

    if ((g_node_a_last_command.control_flags & NODE_A_CONTROL_FLAG_ESTOP) != 0U)
    {
      driver_enabled = 0U;
      output_duty = 0U;
    }

    if (g_node_a_last_command.target_gear == 0U)
    {
      output_duty = 0U;
    }

    NodeA_ApplyMotorOutput(driver_enabled, output_duty);

    if (driver_enabled != 0U)
    {
      g_node_a_status.actual_gear = g_node_a_last_command.target_gear;
      g_node_a_status.actual_duty = output_duty;
    }
    else
    {
      g_node_a_status.actual_gear = 0U;
      g_node_a_status.actual_duty = 0U;
    }

    g_node_a_status.ack_cmd_seq = g_node_a_last_command.cmd_seq;
    g_node_a_status.motor_state |= NODE_A_MOTOR_STATE_CMD_SUCCESS;
  }
  else
  {
    NodeA_ApplyMotorOutput(0U, 0U);
    g_node_a_status.actual_gear = 0U;
    g_node_a_status.actual_duty = 0U;
    g_node_a_status.motor_state |= NODE_A_MOTOR_STATE_CMD_INVALID;
  }

  NodeA_RequestStatusSend();
}

/**
  * @brief  根据当前命令控制电机驱动输出。
  */
static void NodeA_ApplyMotorOutput(uint8_t driver_enabled, uint8_t duty_percent)
{
  g_node_a_status.motor_state &= (uint8_t)~(NODE_A_MOTOR_STATE_ENABLED | NODE_A_MOTOR_STATE_RUNNING);

  if (driver_enabled != 0U)
  {
    g_node_a_status.motor_state |= NODE_A_MOTOR_STATE_ENABLED;
  }

  if ((driver_enabled != 0U) && (duty_percent > 0U))
  {
    NodeA_SetMotorDirectionForward();
    NodeA_SetPwmDutyPercent(duty_percent);
    g_node_a_status.motor_state |= NODE_A_MOTOR_STATE_RUNNING;
  }
  else
  {
    NodeA_SetMotorStop();
    NodeA_SetPwmDutyPercent(0U);
  }
}

/**
  * @brief  设置电机为单方向正转。
  */
static void NodeA_SetMotorDirectionForward(void)
{
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
}

/**
  * @brief  停止电机驱动输出。
  */
static void NodeA_SetMotorStop(void)
{
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
}

/**
  * @brief  设置 TIM2_CH1 的 PWM 占空比。
  */
static void NodeA_SetPwmDutyPercent(uint8_t duty_percent)
{
  uint32_t compare_value;
  uint32_t period_ticks;

  period_ticks = htim2.Init.Period + 1U;
  compare_value = ((uint32_t)duty_percent * period_ticks) / 100U;

  if (compare_value > htim2.Init.Period)
  {
    compare_value = htim2.Init.Period;
  }

  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, compare_value);
}

/**
  * @brief  将档位映射为推荐的 PWM 占空比。
  */
static uint8_t NodeA_MapGearToDuty(uint8_t gear)
{
  switch (gear)
  {
    case 1U:
      return NODE_A_GEAR_LOW_DUTY;

    case 2U:
      return NODE_A_GEAR_MID_DUTY;

    case 3U:
      return NODE_A_GEAR_HIGH_DUTY;

    default:
      return NODE_A_GEAR_STOP_DUTY;
  }
}

/**
  * @brief  启动一次 DS18B20 温度转换。
  */
static void NodeA_StartTemperatureConversion(void)
{
  if (NodeA_DS18B20_Reset() == 0U)
  {
    g_node_a_status.temp_state &= (uint8_t)~NODE_A_TEMP_STATE_VALID;
    g_node_a_status.temp_state &= (uint8_t)~NODE_A_TEMP_STATE_CRC_ERROR;
    g_node_a_status.temp_state |= NODE_A_TEMP_STATE_NO_RESPONSE;
    g_node_a_temperature_conversion_active = 1U;
    g_node_a_temperature_conversion_ticks = 0U;
    return;
  }

  NodeA_DS18B20_WriteByte(NODE_A_DS18B20_CMD_SKIP_ROM);
  NodeA_DS18B20_WriteByte(NODE_A_DS18B20_CMD_CONVERT_T);

  g_node_a_status.temp_state &= (uint8_t)~NODE_A_TEMP_STATE_NO_RESPONSE;
  g_node_a_temperature_conversion_active = 1U;
  g_node_a_temperature_conversion_ticks = 0U;
}

/**
  * @brief  执行一次 DS18B20 温度读取，并启动下一轮转换。
  */
static void NodeA_ServiceTemperature(void)
{
  int16_t temperature_deci_c = 0;

  if (NodeA_DS18B20_ReadTemperature(&temperature_deci_c) == HAL_OK)
  {
    g_node_a_status.temperature_deci_c = temperature_deci_c;
  }

  NodeA_StartTemperatureConversion();
}

/**
  * @brief  读取 DS18B20 温度值，并换算为 0.1 摄氏度。
  */
static HAL_StatusTypeDef NodeA_DS18B20_ReadTemperature(int16_t *temperature_deci_c)
{
  uint8_t scratchpad[9];
  uint8_t index;
  int16_t raw_temperature;
  int32_t deci_celsius;

  if (NodeA_DS18B20_Reset() == 0U)
  {
    g_node_a_status.temp_state &= (uint8_t)~NODE_A_TEMP_STATE_VALID;
    g_node_a_status.temp_state &= (uint8_t)~NODE_A_TEMP_STATE_CRC_ERROR;
    g_node_a_status.temp_state |= NODE_A_TEMP_STATE_NO_RESPONSE;
    return HAL_ERROR;
  }

  NodeA_DS18B20_WriteByte(NODE_A_DS18B20_CMD_SKIP_ROM);
  NodeA_DS18B20_WriteByte(NODE_A_DS18B20_CMD_READ_SCRATCHPAD);

  for (index = 0U; index < 9U; index++)
  {
    scratchpad[index] = NodeA_DS18B20_ReadByte();
  }

  if (NodeA_DS18B20_Crc8(scratchpad, 8U) != scratchpad[8])
  {
    g_node_a_status.temp_state &= (uint8_t)~NODE_A_TEMP_STATE_VALID;
    g_node_a_status.temp_state &= (uint8_t)~NODE_A_TEMP_STATE_NO_RESPONSE;
    g_node_a_status.temp_state |= NODE_A_TEMP_STATE_CRC_ERROR;
    return HAL_ERROR;
  }

  raw_temperature = (int16_t)(((uint16_t)scratchpad[1] << 8) | scratchpad[0]);
  deci_celsius = ((int32_t)raw_temperature * 10) / 16;
  *temperature_deci_c = (int16_t)deci_celsius;

  g_node_a_status.temp_state |= NODE_A_TEMP_STATE_VALID;
  g_node_a_status.temp_state &= (uint8_t)~(NODE_A_TEMP_STATE_NO_RESPONSE | NODE_A_TEMP_STATE_CRC_ERROR);
  return HAL_OK;
}

/**
  * @brief  向 DS18B20 写入 1 个字节。
  */
static void NodeA_DS18B20_WriteByte(uint8_t data)
{
  uint8_t bit_index;

  for (bit_index = 0U; bit_index < 8U; bit_index++)
  {
    NodeA_DS18B20_WriteBit(data & 0x01U);
    data >>= 1;
  }
}

/**
  * @brief  从 DS18B20 读取 1 个字节。
  */
static uint8_t NodeA_DS18B20_ReadByte(void)
{
  uint8_t bit_index;
  uint8_t data = 0U;

  for (bit_index = 0U; bit_index < 8U; bit_index++)
  {
    data >>= 1;

    if (NodeA_DS18B20_ReadBit() != 0U)
    {
      data |= 0x80U;
    }
  }

  return data;
}

/**
  * @brief  产生 DS18B20 复位脉冲，并检测存在脉冲。
  */
static uint8_t NodeA_DS18B20_Reset(void)
{
  uint8_t presence_detected;

  __disable_irq();
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);
  NodeA_DelayUs(5U);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);
  NodeA_DelayUs(480U);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);
  NodeA_DelayUs(70U);
  presence_detected = (uint8_t)(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_1) == GPIO_PIN_RESET);
  NodeA_DelayUs(410U);
  __enable_irq();

  return presence_detected;
}

/**
  * @brief  向 DS18B20 写入 1 位数据。
  */
static void NodeA_DS18B20_WriteBit(uint8_t bit_value)
{
  __disable_irq();
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);

  if (bit_value != 0U)
  {
    NodeA_DelayUs(6U);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);
    NodeA_DelayUs(64U);
  }
  else
  {
    NodeA_DelayUs(60U);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);
    NodeA_DelayUs(10U);
  }

  __enable_irq();
}

/**
  * @brief  从 DS18B20 读取 1 位数据。
  */
static uint8_t NodeA_DS18B20_ReadBit(void)
{
  uint8_t bit_value;

  __disable_irq();
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);
  NodeA_DelayUs(6U);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);
  NodeA_DelayUs(9U);
  bit_value = (uint8_t)(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_1) == GPIO_PIN_SET);
  NodeA_DelayUs(55U);
  __enable_irq();

  return bit_value;
}

/**
  * @brief  计算 DS18B20 scratchpad 的 CRC8。
  */
static uint8_t NodeA_DS18B20_Crc8(const uint8_t *data, uint8_t length)
{
  uint8_t byte_index;
  uint8_t bit_index;
  uint8_t crc = 0U;

  for (byte_index = 0U; byte_index < length; byte_index++)
  {
    crc ^= data[byte_index];

    for (bit_index = 0U; bit_index < 8U; bit_index++)
    {
      if ((crc & 0x01U) != 0U)
      {
        crc = (crc >> 1) ^ 0x8CU;
      }
      else
      {
        crc >>= 1;
      }
    }
  }

  return crc;
}

/**
  * @brief  微秒级延时函数。
  */
static void NodeA_DelayUs(uint16_t delay_us)
{
  __HAL_TIM_SET_COUNTER(&htim4, 0U);

  while (__HAL_TIM_GET_COUNTER(&htim4) < delay_us)
  {
  }
}

/**
  * @brief  CAN FIFO0 接收回调函数。
  */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan_ptr)
{
  if (hcan_ptr->Instance == CAN1)
  {
    NodeA_HandleReceivedCommand();
  }
}

/**
  * @brief  TIM3 周期中断回调函数。
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim_ptr)
{
  if (htim_ptr->Instance == TIM3)
  {
    NodeA_RequestStatusSend();

    if (g_node_a_temperature_conversion_active != 0U)
    {
      g_node_a_temperature_conversion_ticks++;

      if (g_node_a_temperature_conversion_ticks >= NODE_A_DS18B20_CONVERSION_TICKS)
      {
        g_node_a_temperature_conversion_active = 0U;
        g_node_a_temperature_service_due = 1U;
      }
    }
  }
}
