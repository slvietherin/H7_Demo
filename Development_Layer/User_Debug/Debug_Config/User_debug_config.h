#ifndef C_BOARD_USER_DEBUG_CONFIG_H
#define C_BOARD_USER_DEBUG_CONFIG_H

#include "stm32h7xx_hal.h"

/* 是否部署裁判系统 */
#define Referee_System_Deploy 1

/*底盘电机滤波类型 1为卡尔曼滤波，2为傅里叶滤波 */
#define Base_Motor_Filter_Type Kalman

/**电机开关**/
#define Motor_Base_Switch 1
#define Motor_Gimbal_Switch 1
#define Motor_Booster_Switch 1
#define Motor_All_Switch 1

/**双yaw前向角or偏差角**/
#define Big_Yaw_Forward_Offset 0
#define Small_Yaw_Forward_Offset 0

/**云台pitch偏差角**/
#define Pitch_To_Zero_Offset 0

#endif // C_BOARD_USER_DEBUG_CONFIG_H
