
#include "callback_task.h"

#include "drv_uart.h"
#include "rbt_class.h"
#include <cstdint>

/**--- 无敌·哨兵！！！ ---**/

CLASS_ROBOT robot;

uint32_t flag = 0;

/**
 * @brief CAN1回调函数
 *
 * @param CAN_RxMessage CAN1收到的消息
 */
void Device_FDCAN1_Callback(Struct_FDCAN_Rx_Buffer *FDCAN_RxMessage) {
  switch (FDCAN_RxMessage->Header.Identifier & 0x7FF) {


  case (0x01): {
  robot.Chassis.Joint_Left.CAN_RxCpltCallback(FDCAN_RxMessage->Data);

  break;
  }
  case (0x02): {
  robot.Chassis.Joint_Right.CAN_RxCpltCallback(FDCAN_RxMessage->Data);

  break;
  }

  case (0x206): {
  robot.Chassis.Motor_Wheel[5].CAN_RxCpltCallback(FDCAN_RxMessage->Data);

  break;
  }

  case (0x205): {
  robot.Gimbal.Motor_Small_Yaw.CAN_RxCpltCallback(FDCAN_RxMessage->Data);
  break;
  }

  case(0x15): {

    robot.Gimbal.Motor_Pitch.CAN_RxCpltCallback(FDCAN_RxMessage->Data);
    break;

  }

  }
}

/**
 * @brief CAN2回调函数
 *
 * @param CAN_RxMessage CAN2收到的消息
 */
void Device_FDCAN2_Callback(Struct_FDCAN_Rx_Buffer *FDCAN_RxMessage) {
  switch (FDCAN_RxMessage->Header.Identifier & 0x7FF) {
  case (0x66): {
    robot.Chassis.Chassis_IMU.CAN_RxCpltCallback(FDCAN_RxMessage->Data);
    break;
  }
  case (0x77): {

    break;
  }

  case (0x201): {
  robot.Chassis.Motor_Wheel[0].CAN_RxCpltCallback(FDCAN_RxMessage->Data);

  break;
  }
  case (0x202): {
  robot.Chassis.Motor_Wheel[1].CAN_RxCpltCallback(FDCAN_RxMessage->Data);
  break;
  }
  case (0x203): {
  robot.Chassis.Motor_Wheel[2].CAN_RxCpltCallback(FDCAN_RxMessage->Data);

  break;
  }
  case (0x204): {
  robot.Chassis.Motor_Wheel[3].CAN_RxCpltCallback(FDCAN_RxMessage->Data);

  break;
  }

  case (0x205): {
  robot.Chassis.Motor_Wheel[4].CAN_RxCpltCallback(FDCAN_RxMessage->Data);

  break;
  }


  }
}

/**
 * @brief CAN3回调函数
 *
 * @param FDCAN_RxMessage CAN3收到的消息
 */
void Device_FDCAN3_Callback(Struct_FDCAN_Rx_Buffer *FDCAN_RxMessage) {
  switch (FDCAN_RxMessage->Header.Identifier & 0x7FF) {
    case (0x31): {
      robot.Gimbal.Motor_Big_Yaw.CAN_RxCpltCallback(FDCAN_RxMessage->Data);
      break;
    }
    case (0x55): {
      robot.Gimbal.IMU_Big_Yaw.CAN_RxCpltCallback(FDCAN_RxMessage->Data);
      break;
    }
    case (0x66): {
      robot.Gimbal.IMU_Pitch.CAN_RxCpltCallback(FDCAN_RxMessage->Data);
      break;
    }

  }
}

/**
 * @brief UART1遥控器回调函数
 *
 * @param Buffer UART1收到的消息
 * @param Length 长度
 */
void DR16_UART5_Callback(uint8_t *Buffer, uint16_t Length) {
  robot.DR16.UART_RxCpltCallback(Buffer, Length);
}

void USART1_RX_Callback(uint8_t *Buffer, uint16_t Length) {
  // robot.Referee.UART_RxCpltCallback(Buffer, Length);

  uint8_t rx_buffer[8];
  float temp;

  memcpy(rx_buffer, UART1_Manage_Object.Rx_Buffer, 8);
  memcpy(&temp, rx_buffer + 4, 4);
  if (rx_buffer[0] == 0xAA && rx_buffer[1] == 0xFF && rx_buffer[2] == 0x00) {
    switch (rx_buffer[3]) {
    case (0x10): {
      robot.Gimbal.Motor_Big_Yaw.PID_Angle.Set_K_P(temp);
      break;
    }
    case (0x11): {
      robot.Gimbal.Motor_Big_Yaw.PID_Angle.Set_K_I(temp);
      break;
    }
    case (0x12): {
      robot.Gimbal.Motor_Big_Yaw.PID_Angle.Set_K_D(temp);
      break;
    }
		case (0x13):{
			robot.Gimbal.Motor_Big_Yaw.PID_Angle.Set_K_FF(temp);
			break;
		}
    case (0x14): {
      robot.Gimbal.Motor_Big_Yaw.PID_Angle.Set_K_F(temp);
      break;
    }
		case (0x15): {
			robot.Gimbal.Motor_Big_Yaw.Set_K_D(temp);
			break;
    }
		case (0x16):
		{
			if(temp != 0.0f)
			{
			robot.Gimbal.Motor_Big_Yaw.CAN_Send_Save_Zero();
			}
			break;
		}
  }
}
}

void VOFA_UART6_Callback(uint8_t *Buffer, uint16_t Length) {
  // robot.Vofa_SerialPlot.UART_RxCpltCallback(Buffer,Length);
}

void Board_IMU_SPI_Callback(uint16_t Length) {}

void TIM6_Robot_1ms_Callback() {
  robot_1ms_cycle_flag = true;

  // 1ms_检测
  static uint8_t cnt_100ms = 0;
  static uint16_t cnt_500ms = 0;
  static uint16_t cnt_1000ms = 0;

  cnt_100ms++;
  cnt_500ms++;
  cnt_1000ms++;

  if (cnt_100ms == 100) {
    robot_100ms_cycle_flag = true;
    cnt_100ms = 0;
  }
  if (cnt_500ms == 500) {
    robot_500ms_cycle_flag = true;
    cnt_500ms = 0;
  }
  if (cnt_1000ms == 1000) {
    robot_1000ms_cycle_flag = true;
    cnt_1000ms = 0;
  }
}
