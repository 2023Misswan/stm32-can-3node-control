#ifndef __NODE_A_APP_H
#define __NODE_A_APP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/**
  * @brief  初始化 A 机应用层逻辑。
  * @note   需要在 MX_GPIO_Init、MX_CAN_Init、MX_TIM2_Init、MX_TIM3_Init、MX_TIM4_Init 之后调用。
  */
void NodeA_AppInit(void);

/**
  * @brief  A 机主循环处理函数。
  * @note   需要在 while(1) 中持续调用，用于发送待发送状态帧和处理温度采样调度。
  */
void NodeA_Process(void);

#ifdef __cplusplus
}
#endif

#endif /* __NODE_A_APP_H */
