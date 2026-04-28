#include "node_b_app.h"
#include "../Inc/main.h"
#include "../Inc/can.h"
#include "../../Hardware/OLED.h"
#include <stdio.h>
#include <string.h>

/* CAN ID for the gear command sent from node B to node A. */
#define NODE_B_CAN_ID_CMD_GEAR_SET          0x101U
/* CAN ID for node A status and temperature feedback. */
#define NODE_B_CAN_ID_A_STATUS_TEMP         0x181U
/* CAN ID for node C speed feedback. */
#define NODE_B_CAN_ID_C_SPEED_FEEDBACK      0x201U

/* OLED refresh period in milliseconds. */
#define NODE_B_OLED_REFRESH_MS              100U
/* Software debounce time for the buttons. */
#define NODE_B_KEY_DEBOUNCE_MS              30U
/* Timeout for waiting for node A command acknowledgment. */
#define NODE_B_ACK_TIMEOUT_MS               100U
/* Offline timeout for node A. */
#define NODE_B_A_OFFLINE_TIMEOUT_MS         500U
/* Offline timeout for node C. */
#define NODE_B_C_OFFLINE_TIMEOUT_MS         500U
/* The command may be resent up to three times. */
#define NODE_B_MAX_RETRY_COUNT              3U

/* The protocol uses preset gear mode by default. */
#define NODE_B_CONTROL_MODE_PRESET          0U
/* Duty is unused in preset gear mode, so fill 0xFF. */
#define NODE_B_TARGET_DUTY_UNUSED           0xFFU
/* bit0 = 1 means motor output is enabled. */
#define NODE_B_CONTROL_FLAG_ENABLE          0x01U

/* Cached status values received from node A. */
typedef struct
{
    int16_t temperatureDeciC;
    uint8_t actualGear;
    uint8_t actualDuty;
    uint8_t motorState;
    uint8_t tempState;
    uint8_t ackCmdSeq;
    uint8_t aliveCnt;
    uint32_t lastUpdateTick;
} NodeB_AStatus_t;

/* Cached speed values received from node C. */
typedef struct
{
    uint16_t rpm;
    uint8_t speedState;
    uint8_t sampleWindowMs;
    uint8_t pulseCount;
    uint8_t filterLevel;
    uint8_t aliveCnt;
    uint32_t lastUpdateTick;
} NodeB_CStatus_t;

/* Context for the current command waiting for acknowledgment. */
typedef struct
{
    uint8_t targetGear;
    uint8_t controlMode;
    uint8_t targetDuty;
    uint8_t cmdSeq;
    uint8_t controlFlags;
    uint8_t retryCount;
    uint8_t waitingAck;
    uint8_t cmdLost;
    uint32_t lastSendTick;
} NodeB_CommandState_t;

/* Node A cache used by OLED rendering and timeout checks. */
static NodeB_AStatus_t g_nodeAStatus;
/* Node C cache used by OLED rendering and timeout checks. */
static NodeB_CStatus_t g_nodeCStatus;
/* Current command state used for resend and ack matching. */
static NodeB_CommandState_t g_commandState;
/* Last key event timestamp used for debounce. */
static uint32_t g_lastKeyTick;
/* Last OLED refresh timestamp. */
static uint32_t g_lastOledRefreshTick;
/* Cache the last rendered 4 OLED text lines to avoid repeated redraws. */
static char g_oledLineCache[4][17];

static void NodeB_ConfigCanFilter(void);
static void NodeB_InitDisplay(void);
static void NodeB_HandleKeyPress(uint8_t targetGear);
static void NodeB_ProcessRetry(void);
static void NodeB_UpdateDisplay(void);
static void NodeB_WriteLineIfChanged(uint8_t line, const char *text);
static void NodeB_UpdateCommState(void);
static void NodeB_ProcessCanFrame(const CAN_RxHeaderTypeDef *rxHeader, const uint8_t *rxData);
static void NodeB_HandleAStatusFrame(const uint8_t *rxData);
static void NodeB_HandleCSpeedFrame(const uint8_t *rxData);
static HAL_StatusTypeDef NodeB_SendCurrentCommand(void);
static uint8_t NodeB_IsNodeAOnline(void);
static uint8_t NodeB_IsNodeCOnline(void);
static uint8_t NodeB_AbsoluteDigit(int16_t value);

/* Initialize filters, CAN reception, and the OLED startup screen. */
void NodeB_AppInit(void)
{
    memset(&g_nodeAStatus, 0, sizeof(g_nodeAStatus));
    memset(&g_nodeCStatus, 0, sizeof(g_nodeCStatus));
    memset(&g_commandState, 0, sizeof(g_commandState));
    memset(g_oledLineCache, 0, sizeof(g_oledLineCache));

    NodeB_ConfigCanFilter();

    if (HAL_CAN_Start(&hcan) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_CAN_ActivateNotification(&hcan, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
    {
        Error_Handler();
    }

    NodeB_InitDisplay();
}

/* Handle retries, offline detection, and periodic OLED refresh. */
void NodeB_Process(void)
{
    NodeB_ProcessRetry();
    NodeB_UpdateCommState();

    if ((HAL_GetTick() - g_lastOledRefreshTick) >= NODE_B_OLED_REFRESH_MS)
    {
        g_lastOledRefreshTick = HAL_GetTick();
        NodeB_UpdateDisplay();
    }
}

/* Map button interrupts to target gears with a simple debounce window. */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    uint32_t currentTick = HAL_GetTick();

    if ((currentTick - g_lastKeyTick) < NODE_B_KEY_DEBOUNCE_MS)
    {
        return;
    }

    g_lastKeyTick = currentTick;

    switch (GPIO_Pin)
    {
        case GPIO_PIN_0:
            NodeB_HandleKeyPress(1U);
            break;

        case GPIO_PIN_1:
            NodeB_HandleKeyPress(2U);
            break;

        case GPIO_PIN_2:
            NodeB_HandleKeyPress(3U);
            break;

        case GPIO_PIN_3:
            NodeB_HandleKeyPress(0U);
            break;

        default:
            break;
    }
}

/* Read one frame from CAN FIFO0 and dispatch it by standard ID. */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcanHandle)
{
    CAN_RxHeaderTypeDef rxHeader;
    uint8_t rxData[8];

    if ((hcanHandle == NULL) || (hcanHandle->Instance != CAN1))
    {
        return;
    }

    if (HAL_CAN_GetRxMessage(hcanHandle, CAN_RX_FIFO0, &rxHeader, rxData) != HAL_OK)
    {
        return;
    }

    NodeB_ProcessCanFrame(&rxHeader, rxData);
}

/* Show a short startup page so OLED bring-up is easy to verify. */
static void NodeB_InitDisplay(void)
{
    OLED_Init();
    OLED_Clear();
    OLED_ShowString(1U, 1U, "CAN NODE B");
    OLED_ShowString(2U, 1U, "INIT...");
    HAL_Delay(200U);
    OLED_Clear();
}

/* Update one 16-character OLED line only when its content really changes. */
static void NodeB_WriteLineIfChanged(uint8_t line, const char *text)
{
    char paddedLine[17];
    size_t textLength;

    if ((line < 1U) || (line > 4U) || (text == NULL))
    {
        return;
    }

    memset(paddedLine, ' ', 16U);
    paddedLine[16] = '\0';

    textLength = strlen(text);
    if (textLength > 16U)
    {
        textLength = 16U;
    }

    memcpy(paddedLine, text, textLength);

    if (strcmp(g_oledLineCache[line - 1U], paddedLine) != 0)
    {
        strcpy(g_oledLineCache[line - 1U], paddedLine);
        OLED_ShowString(line, 1U, paddedLine);
    }
}

/* Configure two exact filters so node B only accepts 0x181 and 0x201. */
static void NodeB_ConfigCanFilter(void)
{
    CAN_FilterTypeDef canFilter;

    memset(&canFilter, 0, sizeof(canFilter));
    canFilter.FilterBank = 0U;
    canFilter.FilterMode = CAN_FILTERMODE_IDMASK;
    canFilter.FilterScale = CAN_FILTERSCALE_32BIT;
    canFilter.FilterIdHigh = (uint16_t)(NODE_B_CAN_ID_A_STATUS_TEMP << 5);
    canFilter.FilterIdLow = 0x0000U;
    canFilter.FilterMaskIdHigh = (uint16_t)(0x7FFU << 5);
    canFilter.FilterMaskIdLow = 0x0000U;
    canFilter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    canFilter.FilterActivation = ENABLE;
    canFilter.SlaveStartFilterBank = 14U;

    if (HAL_CAN_ConfigFilter(&hcan, &canFilter) != HAL_OK)
    {
        Error_Handler();
    }

    memset(&canFilter, 0, sizeof(canFilter));
    canFilter.FilterBank = 1U;
    canFilter.FilterMode = CAN_FILTERMODE_IDMASK;
    canFilter.FilterScale = CAN_FILTERSCALE_32BIT;
    canFilter.FilterIdHigh = (uint16_t)(NODE_B_CAN_ID_C_SPEED_FEEDBACK << 5);
    canFilter.FilterIdLow = 0x0000U;
    canFilter.FilterMaskIdHigh = (uint16_t)(0x7FFU << 5);
    canFilter.FilterMaskIdLow = 0x0000U;
    canFilter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    canFilter.FilterActivation = ENABLE;
    canFilter.SlaveStartFilterBank = 14U;

    if (HAL_CAN_ConfigFilter(&hcan, &canFilter) != HAL_OK)
    {
        Error_Handler();
    }
}

/* Build a new gear command, assign a new sequence, and send it immediately. */
static void NodeB_HandleKeyPress(uint8_t targetGear)
{
    g_commandState.targetGear = targetGear;
    g_commandState.controlMode = NODE_B_CONTROL_MODE_PRESET;
    g_commandState.targetDuty = NODE_B_TARGET_DUTY_UNUSED;
    g_commandState.controlFlags = NODE_B_CONTROL_FLAG_ENABLE;
    g_commandState.cmdSeq++;
    g_commandState.retryCount = 0U;
    g_commandState.waitingAck = 1U;
    g_commandState.cmdLost = 0U;
    g_commandState.lastSendTick = HAL_GetTick();

    (void)NodeB_SendCurrentCommand();
}

/* Send the currently cached 0x101 command frame. */
static HAL_StatusTypeDef NodeB_SendCurrentCommand(void)
{
    CAN_TxHeaderTypeDef txHeader;
    uint8_t txData[8];
    uint32_t txMailbox;

    txHeader.StdId = NODE_B_CAN_ID_CMD_GEAR_SET;
    txHeader.ExtId = 0U;
    txHeader.IDE = CAN_ID_STD;
    txHeader.RTR = CAN_RTR_DATA;
    txHeader.DLC = 8U;
    txHeader.TransmitGlobalTime = DISABLE;

    txData[0] = g_commandState.targetGear;
    txData[1] = g_commandState.controlMode;
    txData[2] = g_commandState.targetDuty;
    txData[3] = g_commandState.cmdSeq;
    txData[4] = g_commandState.controlFlags;
    txData[5] = 0U;
    txData[6] = 0U;
    txData[7] = 0U;

    return HAL_CAN_AddTxMessage(&hcan, &txHeader, txData, &txMailbox);
}

/* Resend the last command if node A has not echoed the sequence in time. */
static void NodeB_ProcessRetry(void)
{
    uint32_t currentTick;

    if (g_commandState.waitingAck == 0U)
    {
        return;
    }

    currentTick = HAL_GetTick();
    if ((currentTick - g_commandState.lastSendTick) < NODE_B_ACK_TIMEOUT_MS)
    {
        return;
    }

    if (g_commandState.retryCount < NODE_B_MAX_RETRY_COUNT)
    {
        g_commandState.retryCount++;
        g_commandState.lastSendTick = currentTick;
        (void)NodeB_SendCurrentCommand();
    }
    else
    {
        g_commandState.waitingAck = 0U;
        g_commandState.cmdLost = 1U;
    }
}

/* Keep online-state helpers grouped with the main loop logic. */
static void NodeB_UpdateCommState(void)
{
    (void)NodeB_IsNodeAOnline();
    (void)NodeB_IsNodeCOnline();
}

/* Dispatch a valid 8-byte standard data frame to the right parser. */
static void NodeB_ProcessCanFrame(const CAN_RxHeaderTypeDef *rxHeader, const uint8_t *rxData)
{
    if ((rxHeader == NULL) || (rxData == NULL))
    {
        return;
    }

    if ((rxHeader->IDE != CAN_ID_STD) || (rxHeader->RTR != CAN_RTR_DATA) || (rxHeader->DLC != 8U))
    {
        return;
    }

    switch (rxHeader->StdId)
    {
        case NODE_B_CAN_ID_A_STATUS_TEMP:
            NodeB_HandleAStatusFrame(rxData);
            break;

        case NODE_B_CAN_ID_C_SPEED_FEEDBACK:
            NodeB_HandleCSpeedFrame(rxData);
            break;

        default:
            break;
    }
}

/* Parse the node A status frame and clear the wait flag when seq matches. */
static void NodeB_HandleAStatusFrame(const uint8_t *rxData)
{
    g_nodeAStatus.temperatureDeciC = (int16_t)((uint16_t)rxData[0] | ((uint16_t)rxData[1] << 8));
    g_nodeAStatus.actualGear = rxData[2];
    g_nodeAStatus.actualDuty = rxData[3];
    g_nodeAStatus.motorState = rxData[4];
    g_nodeAStatus.tempState = rxData[5];
    g_nodeAStatus.ackCmdSeq = rxData[6];
    g_nodeAStatus.aliveCnt = rxData[7];
    g_nodeAStatus.lastUpdateTick = HAL_GetTick();

    if ((g_commandState.waitingAck != 0U) && (g_nodeAStatus.ackCmdSeq == g_commandState.cmdSeq))
    {
        g_commandState.waitingAck = 0U;
        g_commandState.cmdLost = 0U;
    }
}

/* Parse the node C speed feedback frame. */
static void NodeB_HandleCSpeedFrame(const uint8_t *rxData)
{
    g_nodeCStatus.rpm = (uint16_t)((uint16_t)rxData[0] | ((uint16_t)rxData[1] << 8));
    g_nodeCStatus.speedState = rxData[2];
    g_nodeCStatus.sampleWindowMs = rxData[3];
    g_nodeCStatus.pulseCount = rxData[4];
    g_nodeCStatus.filterLevel = rxData[5];
    g_nodeCStatus.aliveCnt = rxData[7];
    g_nodeCStatus.lastUpdateTick = HAL_GetTick();
}

/* Return 1 while node A has reported within the configured timeout. */
static uint8_t NodeB_IsNodeAOnline(void)
{
    return (g_nodeAStatus.lastUpdateTick != 0U) &&
           ((HAL_GetTick() - g_nodeAStatus.lastUpdateTick) <= NODE_B_A_OFFLINE_TIMEOUT_MS);
}

/* Return 1 while node C has reported within the configured timeout. */
static uint8_t NodeB_IsNodeCOnline(void)
{
    return (g_nodeCStatus.lastUpdateTick != 0U) &&
           ((HAL_GetTick() - g_nodeCStatus.lastUpdateTick) <= NODE_B_C_OFFLINE_TIMEOUT_MS);
}

/* Extract the absolute tenths digit from a signed 0.1-unit temperature. */
static uint8_t NodeB_AbsoluteDigit(int16_t value)
{
    int16_t digit = (int16_t)(value % 10);

    if (digit < 0)
    {
        digit = (int16_t)(-digit);
    }

    return (uint8_t)digit;
}

/* Refresh the 4-line OLED page with temp, rpm, gear, and link status. */
static void NodeB_UpdateDisplay(void)
{
    char line1[17];
    char line2[17];
    char line3[17];
    char line4[17];
    int16_t integerPart;
    uint8_t decimalPart;

    memset(line1, 0, sizeof(line1));
    memset(line2, 0, sizeof(line2));
    memset(line3, 0, sizeof(line3));
    memset(line4, 0, sizeof(line4));

    if ((g_nodeAStatus.tempState & 0x01U) != 0U)
    {
        integerPart = (int16_t)(g_nodeAStatus.temperatureDeciC / 10);
        decimalPart = NodeB_AbsoluteDigit(g_nodeAStatus.temperatureDeciC);
        (void)snprintf(line1, sizeof(line1), "TMP:%+d.%uC", integerPart, decimalPart);
    }
    else
    {
        (void)snprintf(line1, sizeof(line1), "TMP:---.-C");
    }

    if ((g_nodeCStatus.speedState & 0x01U) != 0U)
    {
        (void)snprintf(line2, sizeof(line2), "RPM:%5u", g_nodeCStatus.rpm);
    }
    else
    {
        (void)snprintf(line2, sizeof(line2), "RPM:-----");
    }

    (void)snprintf(
        line3,
        sizeof(line3),
        "TG:%1u AG:%1u D:%03u",
        g_commandState.targetGear,
        g_nodeAStatus.actualGear,
        g_nodeAStatus.actualDuty);

    if (g_commandState.cmdLost != 0U)
    {
        (void)snprintf(line4, sizeof(line4), "CMD LOST");
    }
    else if (g_commandState.waitingAck != 0U)
    {
        (void)snprintf(line4, sizeof(line4), "WAIT ACK R:%1u", g_commandState.retryCount);
    }
    else
    {
        (void)snprintf(
            line4,
            sizeof(line4),
            "A:%s C:%s",
            NodeB_IsNodeAOnline() ? "ON" : "OFF",
            NodeB_IsNodeCOnline() ? "ON" : "OFF");
    }

    NodeB_WriteLineIfChanged(1U, line1);
    NodeB_WriteLineIfChanged(2U, line2);
    NodeB_WriteLineIfChanged(3U, line3);
    NodeB_WriteLineIfChanged(4U, line4);
}
