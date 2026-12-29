#ifndef DRV_FDCAN_H
#define DRV_FDCAN_H

#include "stm32h7xx_hal.h"
#include "fdcan.h"


extern bool init_finished;
/*-----------------Private function declarations 按需求注释，可能并不会用到这么多空间---------------*/

// 电机共享区
extern uint8_t FDCAN1_0x1fe_Tx_Data[8];
extern uint8_t FDCAN1_0x1ff_Tx_Data[8];
extern uint8_t FDCAN1_0x200_Tx_Data[8];
extern uint8_t FDCAN1_0x2fe_Tx_Data[8];
extern uint8_t FDCAN1_0x2ff_Tx_Data[8];
extern uint8_t FDCAN1_0x3fe_Tx_Data[8];
extern uint8_t FDCAN1_0x4fe_Tx_Data[8];

// 电机共享区
extern uint8_t FDCAN2_0x1fe_Tx_Data[8];
extern uint8_t FDCAN2_0x1ff_Tx_Data[8];
extern uint8_t FDCAN2_0x200_Tx_Data[8];
extern uint8_t FDCAN2_0x2fe_Tx_Data[8];
extern uint8_t FDCAN2_0x2ff_Tx_Data[8];
extern uint8_t FDCAN2_0x3fe_Tx_Data[8];
extern uint8_t FDCAN2_0x4fe_Tx_Data[8];

// 电机共享区
extern uint8_t FDCAN3_0x1fe_Tx_Data[8];
extern uint8_t FDCAN3_0x1ff_Tx_Data[8];
extern uint8_t FDCAN3_0x200_Tx_Data[8];
extern uint8_t FDCAN3_0x2fe_Tx_Data[8];
extern uint8_t FDCAN3_0x2ff_Tx_Data[8];
extern uint8_t FDCAN3_0x3fe_Tx_Data[8];
extern uint8_t FDCAN3_0x4fe_Tx_Data[8];
/* function prototypes -------------------------------------------------------*/

/**
 * @brief CAN接收的信息结构体
 *
 */
struct Struct_FDCAN_Rx_Buffer
{
    FDCAN_RxHeaderTypeDef Header;
    uint8_t Data[8];
};

/**
 * @brief CAN通信接收回调函数数据类型
 *
 */
typedef void (*FDCAN_Call_Back)(Struct_FDCAN_Rx_Buffer *);

/**
 * @brief CAN通信处理结构体
 *
 */
struct Struct_FDCAN_Manage_Object
{
    FDCAN_HandleTypeDef *FDCAN_Handler;
    Struct_FDCAN_Rx_Buffer Rx_Buffer;
    FDCAN_Call_Back Callback_Function;
};

extern Struct_FDCAN_Manage_Object FDCAN1_Manage_Object ;
extern Struct_FDCAN_Manage_Object FDCAN2_Manage_Object ;
extern Struct_FDCAN_Manage_Object FDCAN3_Manage_Object ;

void FDCAN_Init(FDCAN_HandleTypeDef *hfdcan, FDCAN_Call_Back Callback_Function);
HAL_StatusTypeDef FDCAN_Send_Data(FDCAN_HandleTypeDef *hfdcan, uint16_t ID, uint8_t *Data, uint8_t Length);
void RTOS_1ms_FDCAN_Motor_Callback();

#endif // DRV_FDCAN_H
