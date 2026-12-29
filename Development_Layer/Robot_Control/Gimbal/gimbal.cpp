

#include "gimbal.h"
#include "User_debug_config.h"
#include "motor_dji.h"
#include <cmath>

/**
 * @brief 云台初始化
 * 大Yaw: 达妙4310 MIT, FDCAN3, Rx=0x31, Tx=0x03
 * Pitch: GM6020, FDCAN3, Rx=0x02, Tx=0x02
 * 小Yaw: GM6020, FDCAN3, ID=0x20B
 */
void Class_Gimbal::Init() {

    // Omega 角速度滤波初始化 (SPI2)
  Gyro_Motor_Omega.Init(&hspi2, 0.001f, 1.0f, 0.0283f);

  // 大Yaw电机
  Motor_Big_Yaw.Init(&hfdcan3, 0x31, 0x03, The_Yaw,
                     Motor_DM_Control_Method_NORMAL_MIT, 12.5f, 30.0f, 10.0f,
                     10.261194f);
  Motor_Big_Yaw.PID_Angle.Init(10.0f, 0.0f, 0.0015f, 0.0f, 0.0f, 0.0f, 10.0f,
                               0.001f);
  Motor_Big_Yaw.PID_Omega.Init(0.0f, 0.5f, 0.0f, 0.1f, 0.0f, 5.0f, 10.0f,
                               0.001f);
  Motor_Big_Yaw.Set_K_D(1.7f);

  // 大Yaw IMU初始化并绑定
  IMU_Big_Yaw.Init(&hfdcan3, IMU_Status_ENABLE, DM_IMU_Control_CAN, 0x05, 0x55);
  Motor_Big_Yaw.Bind_IMU(&IMU_Big_Yaw);

  // Pitch电机  记得改MIT
  // Motor_Pitch.Init(&hfdcan1,0x15,0x05,Motor_DM_Control_Method_NORMAL_MIT,
  //   12.5f,30.0f,10.0f,10.261194f);

  Motor_Pitch.Init(&hfdcan1, 0x15, 0x05, The_Pitch,
                     Motor_DM_Control_Method_NORMAL_ANGLE_OMEGA, 3.1415926f, 30.0f, 10.0f,
                     10.261194f);

  Motor_Pitch.PID_Angle.Init(12.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 5.0f,
                               0.001f);
  Motor_Pitch.PID_Omega.Init(0.0f, 28.0f, 0.0f, 0.3f, 0.0f, 6.0f, 10.0f,
                               0.001f);
  Motor_Pitch.Set_K_D(1.7f);

  // Pitch IMU初始化并绑定
  IMU_Pitch.Init(&hfdcan3, IMU_Status_ENABLE, DM_IMU_Control_CAN, 0x06, 0x66);
  Motor_Pitch.Bind_IMU(&IMU_Pitch);

  // 小Yaw电机
//  Motor_Small_Yaw.Init(
//      &hfdcan1, Motor_DJI_ID_0x205, Motor_DJI_Control_Method_ANGLE, 0,
//      Motor_DJI_GM6020_Driver_Version_DEFAULT,
//      Motor_DJI_Power_Limit_Status_DISABLE, 25000.0f, 16384.0f);
//  Motor_Small_Yaw.PID_Angle.Init(12.0f, 0.001f, 0.3f, 0.0f, 0.0f, 1.0f, 3.2f,
//                                 0.001f);
//  Motor_Small_Yaw.PID_Omega.Init(0.2f, 4.8f, 0.0f, 0.0f, 0.0f, 15.0f, 20.0f,
//                                 0.001f);

  // Motor_Small_Yaw.Init(
  //     &hfdcan1, Motor_DJI_ID_0x205, &Gyro_Motor_Omega,Motor_DJI_Control_Method_OMEGA, 0,
  //     Motor_DJI_GM6020_Driver_Version_DEFAULT,
  //     Motor_DJI_Power_Limit_Status_DISABLE, 25000.0f, 16384.0f);

  Motor_Small_Yaw.Init(
      &hfdcan1,
      Motor_DJI_ID_0x205,
      &Gyro_Motor_Omega,
      Motor_DJI_Control_Method_ANGLE,
      0,
      Motor_DJI_GM6020_Driver_Version_2023,
      Motor_DJI_Power_Limit_Status_DISABLE,
      25000.0f,
      16384.0f);


  Motor_Small_Yaw.PID_Angle.Init(15.0f, 0.0f, 0.2f, 0.0f, 0.0f, 1.0f, 6.0f,
                                 0.001f);
  Motor_Small_Yaw.PID_Omega.Init(1.35f, 45.0f, 0.0f, 0.0f, 0.0f, 16.0f, 24.0f,
                                 0.001f);

  Target_Big_Yaw_Angle = 0.0f;
  Target_Small_Yaw_Angle = 0.0f;
  Target_Pitch_Angle = 0.0f;

  // Motor_Big_Yaw.CAN_Send_Save_Zero();
}

/**
 * @brief 更新小Yaw限位状态
 */
void Class_Gimbal::Update_Small_Yaw_State() {

  if (Now_Delta_Yaw_Angle == Max_Small_Yaw_Angle) {
    Small_Yaw_State = Small_Yaw_State_Left_At_Limit;
  }
  else if (Now_Delta_Yaw_Angle == Min_Small_Yaw_Angle) {
    Small_Yaw_State = Small_Yaw_State_Right_At_Limit;
  }
  else if (Now_Delta_Yaw_Angle>= Max_Small_Yaw_Angle - 0.2f && Now_Delta_Yaw_Angle < Max_Small_Yaw_Angle) {
    Small_Yaw_State = Small_Yaw_State_Left_Near_Limit;
  }
  else if (Now_Delta_Yaw_Angle <= Min_Small_Yaw_Angle + 0.2f && Now_Delta_Yaw_Angle > Min_Small_Yaw_Angle) {
      Small_Yaw_State = Small_Yaw_State_Right_Near_Limit;
  }
  else {
    Small_Yaw_State = Small_Yaw_State_Normal;
  }
}

/**
 * @brief 锁敌模式: 小Yaw追目标, 大Yaw在限位时协助
 */
void Class_Gimbal::_Target_Lock_Mode_Control()
{
  bool at_limit_and_exceed = false;

  switch(Small_Yaw_State)
  {
    case (Small_Yaw_State_Normal):
      Target_Big_Yaw_Angle = Now_Big_Yaw_Angle;
      break;

    case (Small_Yaw_State_Left_Near_Limit):
      if(Target_Small_Yaw_Angle > Now_Max_Small_Yaw_Angle) {
        Target_Big_Yaw_Angle = Now_Big_Yaw_Angle + (Target_Small_Yaw_Angle - Now_Max_Small_Yaw_Angle);
      }
      else {
        Target_Big_Yaw_Angle = Now_Big_Yaw_Angle;
      }
      break;

    case (Small_Yaw_State_Right_Near_Limit):
      if(Target_Small_Yaw_Angle < Now_Min_Small_Yaw_Angle) {
        Target_Big_Yaw_Angle = Now_Big_Yaw_Angle + (Target_Small_Yaw_Angle - Now_Min_Small_Yaw_Angle);
      }
      else {
        Target_Big_Yaw_Angle = Now_Big_Yaw_Angle;
      }
      break;

    case (Small_Yaw_State_Left_At_Limit):
      if(Target_Small_Yaw_Angle > Now_Max_Small_Yaw_Angle) {
        Target_Big_Yaw_Angle = Target_Small_Yaw_Angle;
        at_limit_and_exceed = true;
      }
      else {
        Target_Big_Yaw_Angle = Now_Big_Yaw_Angle;
      }
      break;

    case (Small_Yaw_State_Right_At_Limit):
      if(Target_Small_Yaw_Angle < Now_Min_Small_Yaw_Angle) {
        Target_Big_Yaw_Angle = Target_Small_Yaw_Angle;
        at_limit_and_exceed = true;
      }
      else {
        Target_Big_Yaw_Angle = Now_Big_Yaw_Angle;
      }
      break;
  }

  _Motor_Nearest_Transposition();

  if (at_limit_and_exceed) {
    Target_Delta_Yaw_Angle = 0.0f;
  }
  else {
    Target_Delta_Yaw_Angle = Target_Small_Yaw_Angle - Target_Big_Yaw_Angle;
  }
}

/**
 * @brief 巡逻扫描: 大Yaw匀速旋转, 小Yaw三角波扫描
 */
void Class_Gimbal::_Patrol_Scan_Mode_Control(float dt) {
  Target_Big_Yaw_Angle += Patrol_Big_Yaw_Omega * dt;

  Patrol_Scan_Timer += dt;
  float period = 1.0f / Patrol_Small_Yaw_Frequency;
  if (Patrol_Scan_Timer >= period) {
    Patrol_Scan_Timer -= period;
  }

  float phase = fmodf(Patrol_Scan_Timer * Patrol_Small_Yaw_Frequency, 1.0f);
  float triangle =
      (phase < 0.5f) ? (4.0f * phase - 1.0f) : (3.0f - 4.0f * phase);
  Target_Small_Yaw_Angle =
      Target_Big_Yaw_Angle + Patrol_Small_Yaw_Amplitude * triangle;
}

/**
 * @brief 简单扫描: 大Yaw不动, 小Yaw三角波扫描
 */
void Class_Gimbal::_Simple_Scan_Mode_Control(float dt) {
  Target_Big_Yaw_Angle = Now_Big_Yaw_Angle;

  Patrol_Scan_Timer += dt;
  float period = 1.0f / Patrol_Small_Yaw_Frequency;
  if (Patrol_Scan_Timer >= period) {
    Patrol_Scan_Timer -= period;
  }

  float phase = fmodf(Patrol_Scan_Timer * Patrol_Small_Yaw_Frequency, 1.0f);
  float triangle =
      (phase < 0.5f) ? (4.0f * phase - 1.0f) : (3.0f - 4.0f * phase);
  Target_Small_Yaw_Angle =
      Now_Big_Yaw_Angle + Patrol_Small_Yaw_Amplitude * triangle;
}

// /**
//  * @brief 工作模式控制入口
//  */
// void Class_Gimbal::Work_Mode_Control(float dt) {
//   Update_Small_Yaw_State();

//   switch (Gimbal_Work_Mode) {
//   case Gimbal_Mode_TARGET_LOCK:
//     _Target_Lock_Mode_Control();
//     break;
//   case Gimbal_Mode_PATROL_SCAN:
//     _Patrol_Scan_Mode_Control(dt);
//     break;
//   case Gimbal_Mode_Simple_SCAN:
//     _Simple_Scan_Mode_Control(dt);
//     break;
//   case Gimbal_Mode_DISABLE:
//   default:
//     break;
//   }
// }


void Class_Gimbal::_Motor_Nearest_Transposition()
{
    // 大Yaw就近转位
    float tmp_delta_angle;
    tmp_delta_angle = fmodf(Target_Big_Yaw_Angle - Now_Big_Yaw_Angle, 2.0f * PI);
    if (tmp_delta_angle > PI)
    {
        tmp_delta_angle -= 2.0f * PI;
    }
    else if (tmp_delta_angle < -PI)
    {
        tmp_delta_angle += 2.0f * PI;
    }
    Target_Big_Yaw_Angle = Now_Big_Yaw_Angle + tmp_delta_angle;

    // Pitch就近转位
    Math_Constrain(&Target_Pitch_Angle, Min_Pitch_Angle, Max_Pitch_Angle);
}

/**
 * @brief 角度解算
 */
void Class_Gimbal::Self_Resolution() {
  Now_Big_Yaw_Angle = Motor_Big_Yaw.Get_Now_Angle();
  Now_Delta_Yaw_Angle = Motor_Small_Yaw.Get_Now_Angle();
  Now_Small_Yaw_Angle = Now_Delta_Yaw_Angle + Now_Big_Yaw_Angle;
  Now_Pitch_Angle = Motor_Pitch.Get_Now_Angle();
  Now_Max_Small_Yaw_Angle = Now_Big_Yaw_Angle + Max_Small_Yaw_Angle;
  Now_Min_Small_Yaw_Angle = Now_Big_Yaw_Angle + Min_Small_Yaw_Angle;
}

/**
 * @brief 输出到电机
 */
void Class_Gimbal::Output_To_Motor() {

  // switch (Gimbal_Work_Mode) {
  // case (Gimbal_Mode_DISABLE):
  // {
  //   Motor_Big_Yaw.PID_Angle.Set_Integral_Error(0.0f);
  //   Motor_Big_Yaw.PID_Omega.Set_Integral_Error(0.0f);
  //   Motor_Small_Yaw.PID_Angle.Set_Integral_Error(0.0f);
  //   Motor_Small_Yaw.PID_Omega.Set_Integral_Error(0.0f);
  //   Motor_Pitch.PID_Angle.Set_Integral_Error(0.0f);
  //   Motor_Pitch.PID_Omega.Set_Integral_Error(0.0f);
  //
  //   break;
  // }
  // case (Gimbal_Mode_TARGET_LOCK):
  // case (Gimbal_Mode_PATROL_SCAN):
  // case (Gimbal_Mode_Simple_SCAN):
  // {
  //   // 这里只负责值得传递，不负责模式控制以及限位。
  //   Motor_Big_Yaw.Set_Target_Angle(Target_Big_Yaw_Angle);
  //   Motor_Small_Yaw.Set_Target_Angle(Target_Delta_Yaw_Angle);
  //   Motor_Pitch.Set_Target_Angle(Target_Pitch_Angle);
  //
  //   Motor_Big_Yaw.RTOS_1ms_Calculate_Callback();
  //   Motor_Small_Yaw.RTOS_Calculate_Callback();
  //   Motor_Pitch.RTOS_1ms_Calculate_Callback();
  //   break;
  // }
  // }
	//调试
	  // Motor_Big_Yaw.RTOS_1ms_Calculate_Callback();
   //  Motor_Small_Yaw.RTOS_Calculate_Callback();
   //  Motor_Pitch.RTOS_1ms_Calculate_Callback();

  // 可以转动
  // Motor_Small_Yaw.Set_Target_Current(3000);
  // Motor_Small_Yaw.RTOS_Calculate_Callback();

  //
  Motor_Small_Yaw.Set_Target_Angle(Target_Delta_Yaw_Angle);
  Motor_Small_Yaw.RTOS_Calculate_Callback();

  // Motor_Pitch.Set_Target_Angle(Target_Pitch_Angle);
  // Motor_Pitch.Set_Control_Omega(5.0f);



  // Motor_Pitch.Set_Control_Angle(Target_Pitch_Angle);
  // Motor_Pitch.Set_Control_Omega(5.0f);
  // Motor_Pitch.RTOS_Send_Callback();

  Motor_Pitch.Set_Target_Angle(Target_Pitch_Angle);
  Motor_Pitch.RTOS_1ms_Calculate_Callback();

}

/**
 * @brief 100ms存活回调
 */
void Class_Gimbal::RTOS_100ms_Alive_Callback() {

 Motor_Big_Yaw.RTOS_100ms_Alive_Callback();
 Motor_Small_Yaw.RTOS_100ms_Alive_Callback();
 Motor_Pitch.RTOS_100ms_Alive_Callback();

 if (Motor_Pitch.Get_Status() == Motor_DM_Status_DISABLE ||
     Motor_Big_Yaw.Get_Status() == Motor_DM_Status_DISABLE ||
     Motor_Small_Yaw.Get_Status() == Motor_DJI_Status_DISABLE) {
   Gimbal_Work_Mode = Gimbal_Mode_DISABLE;
   return;
 }

 if (Motor_Pitch.Get_Status() == Motor_DM_Status_ENABLE &&
     Motor_Big_Yaw.Get_Status() == Motor_DM_Status_ENABLE &&
     Motor_Small_Yaw.Get_Status() == Motor_DJI_Status_ENABLE)
{
   if (Gimbal_Work_Mode == Gimbal_Mode_DISABLE) {
     // 恢复时同步目标为当前角度, 防止突跳
     Target_Big_Yaw_Angle = Now_Big_Yaw_Angle;
     Target_Small_Yaw_Angle = Now_Small_Yaw_Angle;
     // Target_Pitch_Angle = Now_Pitch_Angle;  // 保持为0，不跟随当前姿态
     Target_Delta_Yaw_Angle = Now_Delta_Yaw_Angle;
     Gimbal_Work_Mode = Gimbal_Mode_TARGET_LOCK;
   }
 }
}

/**
 * @brief 1ms计算回调: 解算 -> 模式控制 -> 输出 -> 电机PID
 */
void Class_Gimbal::RTOS_1ms_Calculate_Callback()
{
  // Omega 角速度采样和滤波
 Gyro_Motor_Omega.RTOS_IMU_1ms_Sampling_Task();
 Gyro_Motor_Omega.Filter_Calculate();

  Self_Resolution();
  Output_To_Motor();
}

