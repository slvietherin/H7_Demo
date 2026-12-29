#include "drv_fdcan.h"
#include "stm32h7xx_hal_fdcan.h"

bool init_finished = false;

Struct_FDCAN_Manage_Object FDCAN1_Manage_Object = {0};
Struct_FDCAN_Manage_Object FDCAN2_Manage_Object = {0};
Struct_FDCAN_Manage_Object FDCAN3_Manage_Object = {0};

// 超级电容专属
uint8_t CAN_Supercap_Tx_Data[8];

/*-----------------Private function declarations 按需求注释--------------*/
// 电机共享区
uint8_t FDCAN1_0x1fe_Tx_Data[8] = {0};
uint8_t FDCAN1_0x1ff_Tx_Data[8] = {0};
uint8_t FDCAN1_0x200_Tx_Data[8] = {0};
uint8_t FDCAN1_0x2fe_Tx_Data[8] = {0};
uint8_t FDCAN1_0x2ff_Tx_Data[8] = {0};
uint8_t FDCAN1_0x3fe_Tx_Data[8] = {0};
uint8_t FDCAN1_0x4fe_Tx_Data[8] = {0};

// 电机共享区
uint8_t FDCAN2_0x1fe_Tx_Data[8] = {0};
uint8_t FDCAN2_0x1ff_Tx_Data[8] = {0};
uint8_t FDCAN2_0x200_Tx_Data[8] = {0};
uint8_t FDCAN2_0x2fe_Tx_Data[8] = {0};
uint8_t FDCAN2_0x2ff_Tx_Data[8] = {0};
uint8_t FDCAN2_0x3fe_Tx_Data[8] = {0};
uint8_t FDCAN2_0x4fe_Tx_Data[8] = {0};

// 电机共享区
uint8_t FDCAN3_0x1fe_Tx_Data[8] = {0};
uint8_t FDCAN3_0x1ff_Tx_Data[8] = {0};
uint8_t FDCAN3_0x200_Tx_Data[8] = {0};
uint8_t FDCAN3_0x2fe_Tx_Data[8] = {0};
uint8_t FDCAN3_0x2ff_Tx_Data[8] = {0};
uint8_t FDCAN3_0x3fe_Tx_Data[8] = {0};
uint8_t FDCAN3_0x4fe_Tx_Data[8] = {0};
/* function prototypes -------------------------------------------------------*/

void FDCAN_Init(FDCAN_HandleTypeDef *hfdcan,
                FDCAN_Call_Back Callback_Function) {

  // 初始化滤波器,0x000-0x200接收到的报文都进入FIFO0
  FDCAN_FilterTypeDef FDCAN_FilterConfig1;

  FDCAN_FilterConfig1.IdType = FDCAN_STANDARD_ID;
  FDCAN_FilterConfig1.FilterIndex = 0;
  FDCAN_FilterConfig1.FilterType = FDCAN_FILTER_RANGE;
  FDCAN_FilterConfig1.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  FDCAN_FilterConfig1.FilterID1 = 0x000;
  FDCAN_FilterConfig1.FilterID2 = 0x2FD;

  HAL_FDCAN_ConfigFilter(hfdcan, &FDCAN_FilterConfig1);

  // 0x201-0x7FF接收到的报文都进入FIFO1
  FDCAN_FilterTypeDef FDCAN_FilterConfig2;

  FDCAN_FilterConfig2.IdType = FDCAN_STANDARD_ID;
  FDCAN_FilterConfig2.FilterIndex = 1;
  FDCAN_FilterConfig2.FilterType = FDCAN_FILTER_RANGE;
  FDCAN_FilterConfig2.FilterConfig = FDCAN_FILTER_TO_RXFIFO1;
  FDCAN_FilterConfig2.FilterID1 = 0x2FE;
  FDCAN_FilterConfig2.FilterID2 = 0x7FF;

  HAL_FDCAN_ConfigFilter(hfdcan, &FDCAN_FilterConfig2);

  if (hfdcan->Instance == FDCAN1) {
    FDCAN1_Manage_Object.FDCAN_Handler = hfdcan;
    FDCAN1_Manage_Object.Callback_Function = Callback_Function;
  } else if (hfdcan->Instance == FDCAN2) {
    FDCAN2_Manage_Object.FDCAN_Handler = hfdcan;
    FDCAN2_Manage_Object.Callback_Function = Callback_Function;
  } else if (hfdcan->Instance == FDCAN3) {
    FDCAN3_Manage_Object.FDCAN_Handler = hfdcan;
    FDCAN3_Manage_Object.Callback_Function = Callback_Function;
  }

  HAL_FDCAN_ConfigGlobalFilter(hfdcan, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT,
                               FDCAN_REJECT);

  HAL_FDCAN_ActivateNotification(hfdcan,
                                 FDCAN_IT_RX_FIFO0_NEW_MESSAGE |
                                     FDCAN_IT_RX_FIFO1_NEW_MESSAGE |
                                     FDCAN_IT_BUS_OFF,
                                 0);

  HAL_FDCAN_Start(hfdcan);
}

HAL_StatusTypeDef FDCAN_Send_Data(FDCAN_HandleTypeDef *hfdcan, uint16_t ID,
                                  uint8_t *Data, uint8_t Length) {
  FDCAN_TxHeaderTypeDef TxHeader;

  TxHeader.Identifier = ID;
  TxHeader.IdType = FDCAN_STANDARD_ID;
  TxHeader.TxFrameType = FDCAN_DATA_FRAME;
  TxHeader.DataLength = Length;
  TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  TxHeader.BitRateSwitch = FDCAN_BRS_OFF;
  TxHeader.FDFormat = FDCAN_CLASSIC_CAN;
  TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  TxHeader.MessageMarker = 0x00;

  return (HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxHeader, Data));
}

/**
 * @brief CAN的TIM定时器中断发送回调函数
 *
 */
void RTOS_1ms_FDCAN_Motor_Callback() {
  // DJI电机专属

  // 底盘电机 (ID 0x201~0x204)
  FDCAN_Send_Data(&hfdcan2, 0x200, FDCAN2_0x200_Tx_Data, 8);
  FDCAN_Send_Data(&hfdcan2, 0x1ff, FDCAN2_0x1ff_Tx_Data, 8);
  FDCAN_Send_Data(&hfdcan1, 0x200, FDCAN1_0x200_Tx_Data, 8);
  FDCAN_Send_Data(&hfdcan1, 0x1ff, FDCAN1_0x1ff_Tx_Data, 8);
  // 云台小Yaw GM6020电机 (ID 0x205~0x208)
  FDCAN_Send_Data(&hfdcan1, 0x1fe, FDCAN1_0x1fe_Tx_Data, 8);
  //FDCAN_Send_Data(&hfdcan3, 0x2fe, FDCAN3_0x2fe_Tx_Data, 8);
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan,
                               uint32_t RxFifo0ITs) {
  if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET) {
    if (hfdcan->Instance == FDCAN1) {

      HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0,
                             &FDCAN1_Manage_Object.Rx_Buffer.Header,
                             FDCAN1_Manage_Object.Rx_Buffer.Data);
      // 读完后，再判断是否处理
      if (init_finished == false)
        return;

      // 正常回调
      if (FDCAN1_Manage_Object.Callback_Function != nullptr) {
        FDCAN1_Manage_Object.Callback_Function(&FDCAN1_Manage_Object.Rx_Buffer);
      }
    }
    if (hfdcan->Instance == FDCAN2) {
      HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0,
                             &FDCAN2_Manage_Object.Rx_Buffer.Header,
                             FDCAN2_Manage_Object.Rx_Buffer.Data);
      // 读完后，再判断是否处理
      if (init_finished == false)
        return;

      // 正常回调
      if (FDCAN2_Manage_Object.Callback_Function != nullptr) {
        FDCAN2_Manage_Object.Callback_Function(&FDCAN2_Manage_Object.Rx_Buffer);
      }
    }
    if (hfdcan->Instance == FDCAN3) {
      HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0,
                             &FDCAN3_Manage_Object.Rx_Buffer.Header,
                             FDCAN3_Manage_Object.Rx_Buffer.Data);
      // 读完后，再判断是否处理
      if (init_finished == false)
        return;

      // 正常回调
      if (FDCAN3_Manage_Object.Callback_Function != nullptr) {
        FDCAN3_Manage_Object.Callback_Function(&FDCAN3_Manage_Object.Rx_Buffer);
      }
    }
  }
}

void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan,
                               uint32_t RxFifo1ITs) {
  if ((RxFifo1ITs & FDCAN_IT_RX_FIFO1_NEW_MESSAGE) != RESET) {
    if (hfdcan == &hfdcan1) {
      HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO1,
                             &FDCAN1_Manage_Object.Rx_Buffer.Header,
                             FDCAN1_Manage_Object.Rx_Buffer.Data);
      // 读完后，再判断是否处理
      if (init_finished == false)
        return;
      // 正常回调
      if (FDCAN1_Manage_Object.Callback_Function != nullptr) {
        FDCAN1_Manage_Object.Callback_Function(&FDCAN1_Manage_Object.Rx_Buffer);
      }
    }
    if (hfdcan == &hfdcan2) {
      HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO1,
                             &FDCAN2_Manage_Object.Rx_Buffer.Header,
                             FDCAN2_Manage_Object.Rx_Buffer.Data);
      // 读完后，再判断是否处理
      if (init_finished == false)
        return;
      // 正常回调
      if (FDCAN2_Manage_Object.Callback_Function != nullptr) {
        FDCAN2_Manage_Object.Callback_Function(&FDCAN2_Manage_Object.Rx_Buffer);
      }
    }
    if (hfdcan == &hfdcan3) {
      HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO1,
                             &FDCAN3_Manage_Object.Rx_Buffer.Header,
                             FDCAN3_Manage_Object.Rx_Buffer.Data);
      // 读完后，再判断是否处理
      if (init_finished == false)
        return;
      // 正常回调
      if (FDCAN3_Manage_Object.Callback_Function != nullptr) {
        FDCAN3_Manage_Object.Callback_Function(&FDCAN3_Manage_Object.Rx_Buffer);
      }
    }
  }
}

/**
 * @breaf 用于总线错误关闭后的恢复
 *
 */
void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan,
                                   uint32_t ErrorStatusITs) {
  // 1. 判断是否发生了 Bus-off
  if ((ErrorStatusITs & FDCAN_IT_BUS_OFF) != 0) {
    // 2. 停止外设（这会清除所有的错误计数器和状态位）
    HAL_FDCAN_Stop(hfdcan);

    if (HAL_FDCAN_Start(hfdcan) == HAL_OK) {
      // 4. 重启后必须重新开启接收中断和错误中断
      HAL_FDCAN_ActivateNotification(hfdcan,
                                     FDCAN_IT_RX_FIFO0_NEW_MESSAGE |
                                         FDCAN_IT_RX_FIFO1_NEW_MESSAGE |
                                         FDCAN_IT_BUS_OFF,
                                     0);
    }
  }
}
