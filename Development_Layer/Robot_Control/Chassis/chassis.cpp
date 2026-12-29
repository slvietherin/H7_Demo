

#include "chassis.h"
#include "motor_dji.h"
#include "motor_dm.h"

/**
 * @brief 电机编号
 * 1 4
 * 2 3
 *
 */

/**
 * @brief 底盘初始化
 *
 * @param __Chassis_Control_Type 底盘控制方式, 默认全向轮方式
 * @param __Speed 底盘速度限制最大值
 */
void Class_Chassis::Init(Class_DR16* dr16) {
  // 底盘IMU初始化
  Chassis_IMU.Init(&hfdcan2, IMU_Status_ENABLE, DM_IMU_Control_CAN, 0x06, 0x66);

  // PID初始化

  // 底盘速度xPID, 输出加速度
  PID_Velocity_X.Init(0.5f, 0.0f, 0.001f, 1.0f, 0.0f, 0.0f, 4.0f, 0.001f);

  // 底盘速度yPID, 输出加速度
  PID_Velocity_Y.Init(0.5f, 0.0f, 0.001f, 1.0f, 0.0f, 0.0f, 4.0f, 0.001f);

  PID_Omega.Init(0.5f, 0.0f, 0.001f, 1.0f, 0.0f, 0.0f, 10.0f, 0.001f );

  // 舵向电机初始化

  // 轮向电机初始化

  // 电机初始化
  Motor_Wheel[0].Init(&hfdcan2, Motor_DJI_ID_0x201,
                      Motor_DJI_Control_Method_OMEGA, 3591.0f / 187.0f,
                      Motor_DJI_Power_Limit_Status_ENABLE, 16384);

  // 电机初始化
  Motor_Wheel[1].Init(&hfdcan2, Motor_DJI_ID_0x202,
                      Motor_DJI_Control_Method_OMEGA, 3591.0f / 187.0f,
                      Motor_DJI_Power_Limit_Status_ENABLE, 16384);

  // 电机初始化
  Motor_Wheel[2].Init(&hfdcan2, Motor_DJI_ID_0x203,
                      Motor_DJI_Control_Method_OMEGA, 3591.0f / 187.0f,
                      Motor_DJI_Power_Limit_Status_ENABLE, 16384);

  // 电机初始化
  Motor_Wheel[3].Init(&hfdcan2, Motor_DJI_ID_0x204,
                      Motor_DJI_Control_Method_OMEGA, 3591.0f / 187.0f,
                      Motor_DJI_Power_Limit_Status_ENABLE, 16384);

  // 电机初始化
  Motor_Wheel[4].Init(&hfdcan2, Motor_DJI_ID_0x205,
                      Motor_DJI_Control_Method_OMEGA, 3591.0f / 187.0f,
                      Motor_DJI_Power_Limit_Status_ENABLE, 16384);

  // 电机初始化
  Motor_Wheel[5].Init(&hfdcan1, Motor_DJI_ID_0x206,
                      Motor_DJI_Control_Method_OMEGA, 3591.0f / 187.0f,
                      Motor_DJI_Power_Limit_Status_ENABLE, 16384);

  //pid参数初始化
  Motor_Wheel[0].PID_Omega.Init(0.9f, 0.0f, 0.0f, 0.0f, 0.0f, 10000, 16384,0.001f);

  Motor_Wheel[1].PID_Omega.Init(0.9f, 0.0f, 0.0f, 0.0f, 0.0f, 10000, 16384,0.001f);

  Motor_Wheel[2].PID_Omega.Init(0.9f, 0.0f, 0.0f, 0.0f, 0.0f, 10000, 16384,0.001f);

  Motor_Wheel[3].PID_Omega.Init(0.9f, 0.0f, 0.0f, 0.0f, 0.0f, 10000, 16384,0.001f);

  Motor_Wheel[4].PID_Omega.Init(0.9f, 0.0f, 0.0f, 0.0f, 0.0f, 10000, 16384,0.001f);

  Motor_Wheel[5].PID_Omega.Init(0.9f, 0.0f, 0.0f, 0.0f, 0.0f, 10000, 16384,0.001f);


  // Joint_Left.Set_Control_Angle(0.0f);
  // Joint_Left.Set_Control_Omega(5.0f);

  // Joint_Left.Set_Control_Omega(0);
  // Joint_Left.Set_Control_Angle(Joint_Left.Get_Now_Angle());

  // Joint_Left电机初始化
  Joint_Left.Init(&hfdcan1,0x01,0x01,Motor_DM_Control_Method_NORMAL_ANGLE_OMEGA,12.5f,30.0f,10,10.26119);


  // Joint_Right.Set_Control_Angle(0.0f);
  // Joint_Right.Set_Control_Omega(-5.0f);

  // Joint_Right.Set_Control_Omega(0);
  // Joint_Right.Set_Control_Angle(Joint_Right.Get_Now_Angle());

  // Joint_Right电机初始化
  Joint_Right.Init(&hfdcan1,0x02,0x02,Motor_DM_Control_Method_NORMAL_ANGLE_OMEGA,30.0f,30.0f,10,10.26119);

  this->dr16 = dr16;

  // 初始化控制模式
  Chassis_Control_Type = Chassis_Control_Type_DISABLE;

  // 设置电机方向系数
  wheel_dir[0] = 1.0f;   // 0
  wheel_dir[1] = -1.0f;   // 1
  wheel_dir[2] = 1.0f;    // 2
  wheel_dir[3] = -1.0f;    // 3
  wheel_dir[4] = -0.7f;    // 4
  wheel_dir[5] = 0.7f;    // 5

  // 设置旋转方向系数
  Omega_Dir[0] = 1.0f;
  Omega_Dir[1] = -1.0f;
  Omega_Dir[2] = 1.0f;
  Omega_Dir[3] = -1.0f;

}

/**
 * @brief TIM定时器中断定期检测电机是否存活
 *
 */
void Class_Chassis::RTOS_100ms_Alive_Callback() {
  // 优先获取状态,并更新电机模块连接状态
  for (int i = 0; i < 6; i++) {
    Motor_Wheel[i].RTOS_100ms_Alive_Callback();
  }

  if(dr16->Get_Status() != DR16_Status_ENABLE)
  {
    this->Set_Chassis_Control_Type(Chassis_Control_Type_DISABLE);
    return;
  }

  // 判断状态是否合法（必加）
  for (int i = 0; i < 6; i++) {
    if (Motor_Wheel[i].Get_Status() != Motor_DJI_Status_ENABLE) {
      this->Set_Chassis_Control_Type(Chassis_Control_Type_DISABLE);
      return;
    }
  }
  // this->Set_Chassis_Control_Type(Chassis_Control_Type_Normal);
  Set_Chassis_Control_Type(Chassis_Control_Type_WHEEL_LEG);


  // ===== 零点校准（只执行一次） =====
  if (!Zero_Calibrated)
  {
    Left_Zero  = Joint_Left.Get_Now_Angle();
    Right_Zero = Joint_Right.Get_Now_Angle();
    Zero_Calibrated = true;
  }


  Joint_Left.RTOS_100ms_Alive_Callback();
  Joint_Right.RTOS_100ms_Alive_Callback();

}

/**
 * @brief RTOS底盘任务关键计算
 *
 */
void Class_Chassis::RTOS_Loop_Calculate_Callback() {

  //获取底盘状态
  Self_Resolution();

}

void Class_Chassis::RTOS_1ms_Calculate_Callback() {

  // Base_Remote_Control();

  Kinematics_Inverse_Resolution();

  Output_To_Dynamics();

  Output_To_Motor();

}

/**
 * @brief 遥控器底盘控制
 *
 */
void Class_Chassis::Base_Remote_Control() {

  Target_Angle = (dr16->Get_Right_Y()) * 5.0f; // 映射范围

  Joint_Left.Set_Control_Angle(Target_Angle);
  Joint_Left.Set_Control_Omega(5.0f);

  Joint_Right.Set_Control_Angle(-Target_Angle);
  Joint_Right.Set_Control_Omega(-5.0f);

  Joint_Left.RTOS_Send_Callback();
  Joint_Right.RTOS_Send_Callback();

}
/**
 * @brief 自身解算，含运动学正解
 *
 */
void Class_Chassis::Self_Resolution() {
  // 根据电机编码器与陀螺仪计算速度和角度

  Now_Velocity_X = 0.0f;
  Now_Velocity_Y = 0.0f;
  Now_Omega = 0.0f;

  // 轮速计的计算方式
  for (int i = 0; i < 6; i++) {
    // 读取电机实际角速度，并应用方向系数
    float omega = Motor_Wheel[i].Get_Now_Omega() * wheel_dir[i];

    // 累加平动速度（假设前4个轮子参与全向移动）
    if (i < 4) {
      Now_Velocity_X += (omega * Cos_Wheel_To_X[i] * Wheel_Radius) / 2.0f;
      Now_Velocity_Y += (omega * Sin_Wheel_To_X[i] * Wheel_Radius) / 2.0f;
      Now_Omega += omega * Wheel_Radius / Chassis_Radius / 4.0f;
    }
    // 4、5号电机仅贡献Y方向
    // else {
    //   Now_Velocity_Y += omega * Wheel_Radius;  // 或根据实际系数调整
    // }
  }


  // 使用陀螺仪Z轴角速度代替轮速计解算的角速度，防止打滑导致的航向漂移
  //Now_Omega = Chassis_IMU.Get_Omega_Z();

  // 角度解算
  volatile float pitch = Chassis_IMU.Get_Angle_Pitch();
  volatile float roll = Chassis_IMU.Get_Angle_Roll();
  volatile float yaw = Chassis_IMU.Get_Angle_Yaw();

  if (isnan(pitch) == true || isnan(roll) == true || isnan(yaw) == true) {
    Angle_Pitch = 0.0f;
    Angle_Roll = 0.0f;
    Angle_Yaw = 0.0f;
  } else {
    Angle_Pitch = pitch;
    Angle_Roll = roll;
    Angle_Yaw = yaw;
  }

  // Slope_Direction_X = arm_sin_f32(pitch) * arm_cos_f32(roll);
  // Slope_Direction_Y = -arm_sin_f32(roll);
  // Slope_Direction_Z = arm_cos_f32(pitch) * arm_cos_f32(roll);

  // 计算功率值
  Now_Motor_Power = 0.0f;
  for (int i = 0; i < 4; i++) {
    Now_Motor_Power += Motor_Wheel[i].Get_Now_Power();
  }


  Now_Left_Angle = Joint_Left.Get_Now_Angle() - Left_Zero;
  Now_Left_Omega = Joint_Left.Get_Now_Omega();
  Now_Right_Angle = Joint_Right.Get_Now_Angle() - Right_Zero;
  Now_Right_Omega = Joint_Right.Get_Now_Omega();

}

/**
 * @brief 运动学逆解算
 *
 */
void Class_Chassis::Kinematics_Inverse_Resolution() {

  float target_velocity_x = PID_Velocity_X.Get_Out();
  float target_velocity_y = PID_Velocity_Y.Get_Out();
  float target_omega = PID_Omega.Get_Out();

  // 解算到每个轮组的具体角速度
  for (uint8_t i = 0; i < 4; ++i) {
    Target_Wheel_Omega[i] =
        (target_velocity_x * Cos_Wheel_To_X[i] +
         target_velocity_y * Sin_Wheel_To_X[i] +
         target_omega * Chassis_Radius * Omega_Dir[i]) / Wheel_Radius;
  }

  // 4、5号电机：仅 Y 方向（保持不变）
  const float k_y_to_omega = -1.0f / Wheel_Radius;
  Target_Wheel_Omega[4] =  -target_velocity_x * k_y_to_omega * wheel_dir[4] * 0.85f;
  Target_Wheel_Omega[5] = target_velocity_x * k_y_to_omega * wheel_dir[5] * 0.85f;

  // Target_Wheel_Omega[4] =  -Target_Track_Omega * k_y_to_omega * wheel_dir[4];

  // 应用电机方向系数（保持原有 wheel_dir）
  for (int i = 0; i < 6; i++) {
    Target_Wheel_Omega[i] *= wheel_dir[i];
  }

}

/**
 * @brief 输出到动力学状态
 *
 */
void Class_Chassis::Output_To_Dynamics() {
  switch (Chassis_Control_Type) {
  case (Chassis_Control_Type_DISABLE): {
    // 底盘失能
    for (int i = 0; i < 4; i++) {
      PID_Velocity_X.Set_Integral_Error(0.0f);
      PID_Velocity_Y.Set_Integral_Error(0.0f);
      PID_Omega.Set_Integral_Error(0.0f);
    }

    break;
  }
  case (Chassis_Control_Type_ONLY_WHEEL): {

    PID_Velocity_X.Set_Target(Target_Velocity_X);
    PID_Velocity_X.Set_Now(Now_Velocity_X);
    PID_Velocity_X.PID_Process();

    PID_Velocity_Y.Set_Target(Target_Velocity_Y);
    PID_Velocity_Y.Set_Now(Now_Velocity_Y);
    PID_Velocity_Y.PID_Process();

    PID_Omega.Set_Target(Target_Omega);
    PID_Omega.Set_Now(Now_Omega);
    PID_Omega.PID_Process();

    break;

  }

  case (Chassis_Control_Type_WHEEL_LEG): {

    PID_Velocity_X.Set_Target(Target_Velocity_X);
    PID_Velocity_X.Set_Now(Now_Velocity_X);
    PID_Velocity_X.PID_Process();

    PID_Velocity_Y.Set_Target(Target_Velocity_Y);
    PID_Velocity_Y.Set_Now(Now_Velocity_Y);
    PID_Velocity_Y.PID_Process();

    PID_Omega.Set_Target(Target_Omega);
    PID_Omega.Set_Now(Now_Omega);
    PID_Omega.PID_Process();

    break;

  }

  case (Chassis_Control_Type_Normal): {

  PID_Velocity_X.Set_Target(Target_Velocity_X);
  PID_Velocity_X.Set_Now(Now_Velocity_X);
  PID_Velocity_X.PID_Process();

  PID_Velocity_Y.Set_Target(Target_Velocity_Y);
  PID_Velocity_Y.Set_Now(Now_Velocity_Y);
  PID_Velocity_Y.PID_Process();

  PID_Omega.Set_Target(Target_Omega);
  PID_Omega.Set_Now(Now_Omega);
  PID_Omega.PID_Process();

  break;

  }

  default:
    {break;}
}
}



/**
 * @brief 输出到电机
 *
 */
void Class_Chassis::Output_To_Motor() {
  switch (Chassis_Control_Type) {
  case (Chassis_Control_Type_DISABLE): {
    // 底盘失能
    for (int i = 0; i < 6; i++) {
      Motor_Wheel[i].Set_Control_Method(Motor_DJI_Control_Method_OMEGA);
    }
    for (int i = 0; i < 6; i++) {
      Motor_Wheel[i].Set_Target_Omega(0.0f);
    }
    for (int i = 0; i < 6; i++) {
      Motor_Wheel[i].RTOS_Calculate_Callback();
    }

    // Joint_Left.Set_Control_Angle(12.4f);
    // Joint_Left.Set_Control_Omega(2.0f);
    //
    // Joint_Right.Set_Control_Angle(15.0f);
    // Joint_Right.Set_Control_Omega(5.0f);

    // Joint_Right.Set_Control_Omega(0);
    // Joint_Right.Set_Control_Angle(Joint_Right.Get_Now_Angle());

    break;
  }
  case (Chassis_Control_Type_ONLY_WHEEL): {
    // 全向轮模型
    for (int i = 0; i < 4; i++) {
      Motor_Wheel[i].Set_Control_Method(Motor_DJI_Control_Method_OMEGA);
    }

    for (int i = 0; i < 4; i++) {
      Motor_Wheel[i].Set_Target_Omega(Target_Wheel_Omega[i]);
    }
    for (int i = 0; i < 4; i++) {
      Motor_Wheel[i].RTOS_Calculate_Callback();
    }

    for (int i = 4; i < 6; i++) {
      Motor_Wheel[i].Set_Control_Method(Motor_DJI_Control_Method_OMEGA);
    }

    for (int i = 4; i < 6; i++) {
      Motor_Wheel[i].Set_Target_Omega(0.0f);
    }
    for (int i = 4; i < 6; i++) {
      Motor_Wheel[i].RTOS_Calculate_Callback();
    }

    // Joint_Left.Set_Control_Angle(12.4f);
    // Joint_Left.Set_Control_Omega(2.0f);
    //
    // Joint_Right.Set_Control_Angle(15.0f);
    // Joint_Right.Set_Control_Omega(5.0f);

    // Joint_Right.Set_Control_Omega(0);
    // Joint_Right.Set_Control_Angle(Joint_Right.Get_Now_Angle());


    // 功率管理
    // Chassis_Power_Manage.Control(Power_Limit_Max, 60, Motor_Wheel, 4);

    //  for(uint8_t i=0; i<4; i++)
    //  {
    //      Motor_Wheel[i].RTOS_Power_Limit_After_Calculate_Callback();
    //  }

    break;
  }

  case (Chassis_Control_Type_WHEEL_LEG):
  {


    for (int i = 0; i < 4; i++) {
      Motor_Wheel[i].Set_Control_Method(Motor_DJI_Control_Method_OMEGA);
    }

    for (int i = 0; i < 4; i++) {
      Motor_Wheel[i].Set_Target_Omega(Target_Wheel_Omega[i]);
    }
    for (int i = 0; i < 4; i++) {
      Motor_Wheel[i].RTOS_Calculate_Callback();
    }

    for (int i = 4; i < 6; i++) {
      Motor_Wheel[i].Set_Control_Method(Motor_DJI_Control_Method_OMEGA);
    }

    for (int i = 4; i < 6; i++) {
      Motor_Wheel[i].Set_Target_Omega(0.0f);
    }
    for (int i = 4; i < 6; i++) {
      Motor_Wheel[i].RTOS_Calculate_Callback();
    }



    break;
  }

  case (Chassis_Control_Type_Normal):
  {

    for (int i = 0; i < 4; i++) {
      Motor_Wheel[i].Set_Control_Method(Motor_DJI_Control_Method_OMEGA);
    }

    for (int i = 0; i < 4; i++) {
      Motor_Wheel[i].Set_Target_Omega(Target_Wheel_Omega[i]);
    }
    for (int i = 0; i < 4; i++) {
      Motor_Wheel[i].RTOS_Calculate_Callback();
    }

    for (int i = 4; i < 6; i++) {
      Motor_Wheel[i].Set_Control_Method(Motor_DJI_Control_Method_OMEGA);
    }

    Motor_Wheel[4].Set_Target_Omega(5.0f);
    Motor_Wheel[5].Set_Target_Omega(-5.0f);

    // for (int i = 4; i < 6; i++) {
    //   Motor_Wheel[i].Set_Target_Omega(Target_Wheel_Omega[i]);
    // }

    for (int i = 4; i < 6; i++) {
      Motor_Wheel[i].RTOS_Calculate_Callback();
    }

    break;
  }

  }

  // Joint_Left.RTOS_Send_Callback();
  // Joint_Right.RTOS_Send_Callback();

}
