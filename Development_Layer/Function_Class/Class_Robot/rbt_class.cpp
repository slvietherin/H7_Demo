

#include "rbt_class.h"
#include "arm_math.h"
#include "dr16.h"
#include "drv_math.h"
#include "imu.h"
#include "usart.h"

bool robot_1ms_cycle_flag = false;
bool robot_100ms_cycle_flag = false;
bool robot_500ms_cycle_flag = false;

bool robot_1000ms_cycle_flag = false;

/**
 * @brief 长按左键有限自动机
 *
 */
void Class_FSM_Press_Hold::RTOS_1ms_Calculate_Callback() {
  Status[Now_Status_Serial].Count_Time++;

  // 自己接着编写状态转移函数
  switch (Now_Status_Serial) {
  case (FSM_Press_Hold_Status_STOP): {
    // 停机状态

    if (Robot->DR16.Get_Mouse_Left_Key() ==
        DR16_Key_Status_TRIG_FREE_TO_PRESSED) {
      // 停机->按下状态
      Set_Status(FSM_Press_Hold_Status_PRESSED);
    }

    break;
  }
  case (FSM_Press_Hold_Status_FREE): {
    // 放开状态

    if (Robot->DR16.Get_Mouse_Left_Key() ==
        DR16_Key_Status_TRIG_FREE_TO_PRESSED) {
      // 松开->按下状态
      Set_Status(FSM_Press_Hold_Status_PRESSED);
    }

    break;
  }
  case (FSM_Press_Hold_Status_PRESSED): {
    // 按下状态

    if (Robot->DR16.Get_Mouse_Left_Key() ==
        DR16_Key_Status_TRIG_PRESSED_TO_FREE) {
      // 短时间长按->单点状态

      Set_Status(FSM_Press_Hold_Status_CLICK);
    }
    if (Status[Now_Status_Serial].Count_Time >= Hold_Time_Threshold) {
      // 长时间按下->长按状态
      Set_Status(FSM_Press_Hold_Status_HOLD);
    }

    break;
  }
  case (FSM_Press_Hold_Status_CLICK): {
    // 单点状态

    Set_Status(FSM_Press_Hold_Status_FREE);

    break;
  }
  case (FSM_Press_Hold_Status_HOLD): {
    // 长按状态
    Hold_Time_Threshold = Default_Hold_Time_Threshold;

    if (Robot->DR16.Get_Mouse_Left_Key() == DR16_Key_Status_FREE) {
      Set_Status(FSM_Press_Hold_Status_FREE);
    }

    break;
  }
  }
}

/**
 * @brief 热量自检测逻辑
 *
 */
void Class_FSM_Heat_Detector::RTOS_1ms_Calculate_Callback() {
  Status[Now_Status_Serial].Count_Time++;

  // 自己接着编写状态转移函数
  switch (Now_Status_Serial) {
  case (FSM_Heat_Detector_Status_CLOSE): {
    // 停机状态

    if ((Robot->Booster.Motor_Friction_Left.Get_Status() ==
             Motor_DJI_Status_ENABLE &&
         Robot->Booster.Motor_Friction_Right.Get_Status() ==
             Motor_DJI_Status_ENABLE) &&
        (Robot->Booster.Motor_Friction_Left.Get_Target_Omega() > 0.0f &&
         Robot->Booster.Motor_Friction_Right.Get_Target_Omega() < 0.0f) &&
        (Robot->Booster.Motor_Friction_Left.Get_Now_Filter_Omega() >=
             Robot->Booster.Motor_Friction_Left.Get_Target_Omega() * 0.99f &&
         Robot->Booster.Motor_Friction_Right.Get_Now_Filter_Omega() <=
             Robot->Booster.Motor_Friction_Right.Get_Target_Omega() * 0.99f)) {
      // 摩擦轮达到了目标速度且电机存活->开机状态
      Set_Status(FSM_Heat_Detector_Status_OPEN);
    }

    break;
  }
  case (FSM_Heat_Detector_Status_OPEN): {
    // 开机状态

    float now_current = Robot->Booster.Motor_Friction_Left.Get_Now_Current() -
                        Robot->Booster.Motor_Friction_Right.Get_Now_Current();
    Current_Queue_Sum += now_current;
    Current_Queue.Push(now_current);

    // 计算窗口内电流和
    if (Current_Queue.Get_Length() > Max_Queue_Size) {
      Current_Queue_Sum -= Current_Queue.Get_Front();
      Current_Queue.Pop();
    }

    // 如果超过了判定阈值则认为是打出子弹
    if (Current_Queue_Sum > Current_Queue_Sum_Threshold) {
      Current_Queue.Clear();
      Current_Queue_Sum = 0.0f;
      Now_Heat += 10.0f;
      Total_Ammo_Num++;
    }

    // 计算冷却
    // Now_Heat -= (float) (Robot->Referee.Get_Self_Booster_Heat_CD()) * 0.001f;
    if (Now_Heat < 0.0f) {
      Now_Heat = 0.0f;
    }

    if ((Robot->Booster.Motor_Friction_Left.Get_Status() ==
             Motor_DJI_Status_DISABLE &&
         Robot->Booster.Motor_Friction_Right.Get_Status() ==
             Motor_DJI_Status_DISABLE) ||
        (Robot->Booster.Motor_Friction_Left.Get_Target_Omega() == 0.0f &&
         Robot->Booster.Motor_Friction_Right.Get_Target_Omega() == 0.0f)) {
      // 电机掉线->关机状态

      Current_Queue.Clear();
      Current_Queue_Sum = 0.0f;
      Now_Heat = 0.0f;

      Set_Status(FSM_Heat_Detector_Status_CLOSE);
    }

    break;
  }
  }
}

/**
 * @brief 控制交互端初始化
 *
 */
void CLASS_ROBOT::Init() {
  // 未按过状态, 松开状态, 按下状态, 长按状态
  Referee.Init(&huart1);

  FSM_DR16_Left_Mouse_Press_Hold.Robot = this;
  FSM_DR16_Left_Mouse_Press_Hold.Init(4, FSM_Press_Hold_Status_STOP);

  // 热量自检测逻辑初始化
  FSM_Heat_Detector.Robot = this;
  FSM_Heat_Detector.Init(2, FSM_Heat_Detector_Status_CLOSE);

  // 底盘跟随PID初始化, 纯P控制
  PID_Chassis_Follow.Init(5.0f, 0.0f, 0.0f, 0.0f, 1.0f,4.0f * PI, 4.0f * PI);

  // 底盘超级电容功率控制PID初始化
  PID_Supercap_Chassis_Power.Init(0.10f, 1.5f, 0.0f, 0.0f, 120.0f, 120.0f, 0.1f,
                                  0.0f, 0.0f, 0.0f, 45.0f);

  // 底盘裁判系统功率控制PID初始化
  PID_Referee_Chassis_Power.Init(0.05f, 1.5f, 0.0f, 0.0f, 120.0f, 120.0f, 0.1f,
                                 0.0f, 0.0f, 0.0f, 45.0f);

  // 底盘斜坡函数初始化
  Slope_Speed_X.Init(4.0f / 1000.0f, 5.0f / 1000.0f);
  Slope_Speed_Y.Init(4.0f / 1000.0f, 5.0f / 1000.0f);
  Slope_Omega.Init( PI / 1000.0f, PI / 1000.0f);
  Slope_Leg_Left_Angle.Init(0.0010f, 0.0015f);
  Slope_Leg_Right_Angle.Init(0.0010f, 0.0015f);

  // 遥控器初始化
  DR16.Init(&huart5);

  Debug.Init(&huart1);

  Chassis.Init(&this->DR16);

  // 云台初始化
  Gimbal.Init();

  // 发射机构初始化
  Booster.Init();
}

/**
 * @brief systick定时器中断定期检测模块是否存活
 *
 */
void CLASS_ROBOT::RTOS_1000ms_Alive_PeriodElapsedCallback() {}

/**
 * @brief 500ms周期处理函数
 */
void CLASS_ROBOT::ROTS_500ms_Alive_PeriodElapsedCallback() {}

/**
 * @brief systick定时器中断定期检测模块是否存活
 *
 */
void CLASS_ROBOT::RTOS_100ms_Alive_PeriodElapsedCallback() {

  DR16.RTOS_100ms_Alive_Callback();
  Chassis.RTOS_100ms_Alive_Callback();
  Gimbal.RTOS_100ms_Alive_Callback();
  Booster.RTOS_100ms_Alive_Callback();
}


/**
 * @brief 计算函数
 *
 */
void CLASS_ROBOT::RTOS_1ms_Calculate_Callback() {
  // 一键调头定时器
  // Timer_Turn_About.TIM_1ms_Calculate_PeriodElapsedCallback();
  // // 视觉切换目标定时器
  // Timer_Switch_Target.TIM_1ms_Calculate_PeriodElapsedCallback();
  // // 能量机关切换回装甲板定时器
  // Timer_Rune_To_Armor.TIM_1ms_Calculate_PeriodElapsedCallback();
  // 长按左键有限自动机
  // FSM_DR16_Left_Mouse_Press_Hold.RTOS_1ms_Calculate_Callback();

  // 遥控器处理上升沿下降沿
  DR16.RTOS_1ms_Calculate_Callback();

  Booster.RTOS_1ms_Calculate_Callback();

  // Chassis.RTOS_1ms_Calculate_Callback();
  //
  // Gimbal.RTOS_1ms_Calculate_Callback();

  Gimbal_Control();

  Chassis_Control();

  Chassis.RTOS_1ms_Calculate_Callback();

  Gimbal.RTOS_1ms_Calculate_Callback();

  // Joint_Control();

  Booster_Control();

  Status_Control();

}

void CLASS_ROBOT::RTOS_1ms_Conmunicate_Callback() {
  // IMU数据采样任务
  Chassis.Chassis_IMU.RTOS_1ms_IMU_Quest_Callback();

  // 云台IMU数据请求 (大Yaw和Pitch上的达妙IMU)
  Gimbal.Motor_Big_Yaw.Motor_Absolute_Angle->RTOS_1ms_IMU_Quest_Callback();
  Gimbal.Motor_Pitch.Motor_Absolute_Angle->RTOS_1ms_IMU_Quest_Callback();

  // DJI电机共享帧发送 (底盘 + 小Yaw GM6020)
  RTOS_1ms_FDCAN_Motor_Callback();

  // 会堵塞发送
  // Chassis.Joint_Left.RTOS_Send_Callback();
  // Chassis.Joint_Right.RTOS_Send_Callback();
  //
  // Chassis.Joint_Left.Data_Process();
  // Chassis.Joint_Right.Data_Process();

  /*这里是调试集，比赛时注释掉*/

  //    Debug.Plot(8,Chassis.Get_Target_Wheel_Omega(0),Chassis.Get_Target_Wheel_Omega(1),Chassis.Get_Target_Wheel_Omega(2),Chassis.Get_Target_Wheel_Omega(3)
  //    ,Chassis.Motor_Wheel[0].Get_Now_Omega(),Chassis.Motor_Wheel[1].Get_Now_Omega(),Chassis.Motor_Wheel[2].Get_Now_Omega(),Chassis.Motor_Wheel[3].Get_Now_Omega());
  //  Debug.Plot(4,Chassis.Motor_Wheel[0].Get_Target_Current(),Chassis.Motor_Wheel[1].Get_Target_Current(),Chassis.Motor_Wheel[2].Get_Target_Current(),Chassis.Motor_Wheel[3].Get_Target_Current()
  //   ,Chassis.Motor_Wheel[0].after_filter_target_current,Chassis.Motor_Wheel[1].after_filter_target_current,Chassis.Motor_Wheel[2].after_filter_target_current,Chassis.Motor_Wheel[3].after_filter_target_current);
  //  Debug.Plot(6, Chassis.Get_Target_Velocity_X(),
  //             Chassis.Get_Target_Velocity_Y(), Chassis.Get_Target_Omega(),
  //             Chassis.Get_Now_Velocity_X(), Chassis.Get_Now_Velocity_Y(),
  //             Chassis.Get_Now_Omega());
  Debug.Plot(6, Gimbal.Motor_Big_Yaw.Get_Target_Angle(),
             Gimbal.Motor_Big_Yaw.Get_Now_Angle(),
             Gimbal.Motor_Big_Yaw.Get_Control_Torque(),
             Gimbal.Motor_Big_Yaw.Get_Control_Omega(),
             Gimbal.Motor_Big_Yaw.Get_Now_Omega(),
             Gimbal.Motor_Big_Yaw.Get_Real_Angle());
}


/**
 * @brief 底盘控制逻辑，周期 1ms
 *
 */
void CLASS_ROBOT::Chassis_Control() {
  // 获取云台和底盘坐标系相对夹角
  float gimbal_chassis_angle = -(Gimbal.Motor_Big_Yaw.Get_Real_Angle() +
                                 Chassis.Get_Now_Omega() * 0.0015f);
  gimbal_chassis_angle = fmodf(gimbal_chassis_angle, 2 * PI);

  Chassis.Set_Target_Velocity_X(
      arm_cos_f32(gimbal_chassis_angle) * Gimbal.Target_Velocity_X -
      arm_sin_f32(gimbal_chassis_angle) * Gimbal.Target_Velocity_Y);
  Chassis.Set_Target_Velocity_Y(
      arm_sin_f32(gimbal_chassis_angle) * Gimbal.Target_Velocity_X +
      arm_cos_f32(gimbal_chassis_angle) * Gimbal.Target_Velocity_Y
      );



  float  tmp_planning_chassis_omega = Slope_Omega.Get_Out();
    
  if (Chassis_Gyroscope_Mode_Status == Robot_Gyroscope_Type_CLOCKWISE) {
    Slope_Omega.Set_Target(6.0f);
    Chassis.Set_Target_Omega(Slope_Omega.Get_Out());
  } else if (Chassis_Gyroscope_Mode_Status == Robot_Gyroscope_Type_COUNTERCLOCKWISE) 
  {
    // Slope_Omega.Set_Target(-6.0f);
    // Chassis.Set_Target_Omega(Slope_Omega.Get_Out());
    Chassis.Set_Target_Omega(0.0f);
  }
  // else
  // {
  //   PID_Chassis_Follow.Set_Target(0.0f);
  //   PID_Chassis_Follow.Set_Now(
  //   Math_Modulus_Normalization(gimbal_chassis_angle, 2 * PI));
  //   PID_Chassis_Follow.PID_Process();
  //   Chassis.Set_Target_Omega(PID_Chassis_Follow.Get_Out());
  // }

  else
  {
    float omega_cmd = 4.0f * DR16.Get_Right_X();   // 右摇杆控制旋转

    if (fabs(omega_cmd) > 0.05f)    // 死区
    {
      Chassis.Set_Target_Omega(omega_cmd);
    }
    else
    {
      // 小输入时保持云台跟随
      PID_Chassis_Follow.Set_Target(0.0f);
      PID_Chassis_Follow.Set_Now(
          Math_Modulus_Normalization(gimbal_chassis_angle, 2 * PI));
      PID_Chassis_Follow.PID_Process();

      Chassis.Set_Target_Omega(PID_Chassis_Follow.Get_Out());
    }
  }


  Slope_Omega.Set_Now_Real(Chassis.Get_Now_Omega());
  Slope_Omega.RTOS_1ms_Calculate_Callback();

  // 关节电机控制回调
  float expect_leg_angle = DR16.Get_Yaw() ;  //小一点

  // if(Chassis.Get_Chassis_Control_Type() == Chassis_Control_Type_NORMAL)
  // {
  //   Chassis.Joint_Left.Set_Control_Angle(target_angle);
  //   Chassis.Joint_Left.Set_Control_Omega(2.0f);
  //
  //   Chassis.Joint_Right.Set_Control_Angle(-target_angle);
  //   Chassis.Joint_Right.Set_Control_Omega(-2.0f);
  //
  //   Chassis.Joint_Left.RTOS_Send_Callback();
  //   Chassis.Joint_Right.RTOS_Send_Callback();
  // }

  /* 获取当前角度 */
  float leg_l_now = Chassis.Joint_Left.Get_Now_Angle();
  float leg_r_now = Chassis.Joint_Right.Get_Now_Angle();

  /* 设置当前值 */
  Slope_Leg_Left_Angle.Set_Now_Real(leg_l_now);
  Slope_Leg_Right_Angle.Set_Now_Real(leg_r_now);

  /* 设置目标 */
  Slope_Leg_Left_Angle.Set_Target(expect_leg_angle);
  Slope_Leg_Right_Angle.Set_Target(-expect_leg_angle);

  /* 斜坡计算 */
  Slope_Leg_Left_Angle.RTOS_1ms_Calculate_Callback();
  Slope_Leg_Right_Angle.RTOS_1ms_Calculate_Callback();

  /* 获取规划后的角度 */
  float planning_left_angle = Slope_Leg_Left_Angle.Get_Out();
  float planning_right_angle = Slope_Leg_Right_Angle.Get_Out();

  /* 发送给电机 */
  // Chassis.Joint_Left.Set_Control_Angle(planning_left_angle);
  // Chassis.Joint_Left.Set_Control_Omega(2.0f);
  //
  // Chassis.Joint_Right.Set_Control_Angle(planning_right_angle);
  // Chassis.Joint_Right.Set_Control_Omega(-2.0f);
  //
  // Chassis.Joint_Left.RTOS_Send_Callback();
  // Chassis.Joint_Right.RTOS_Send_Callback();


  Enum_Chassis_Control_Type mode = Chassis.Get_Chassis_Control_Type();

  if(mode == Chassis_Control_Type_WHEEL_LEG ||
     mode == Chassis_Control_Type_Normal)
  {
    // 允许关节控制

    Chassis.Joint_Left.Set_Control_Angle(planning_left_angle);
    Chassis.Joint_Left.Set_Control_Omega(2.0f);

    Chassis.Joint_Right.Set_Control_Angle(planning_right_angle);
    Chassis.Joint_Right.Set_Control_Omega(-2.0f);
  }
  else
  {
    // 关节强制回零

    Chassis.Joint_Left.Set_Control_Angle(0.0f);
    Chassis.Joint_Left.Set_Control_Omega(2.0f);

    Chassis.Joint_Right.Set_Control_Angle(0.0f);
    Chassis.Joint_Right.Set_Control_Omega(-2.0f);
  }

  Chassis.Joint_Left.RTOS_Send_Callback();
  Chassis.Joint_Right.RTOS_Send_Callback();


}



void CLASS_ROBOT::Joint_Control()
{

}


/**
 * @brief 云台控制逻辑
 *
 */
void CLASS_ROBOT::Gimbal_Control() {
  // 双Yaw代码
	// Gimbal.Target_Big_Yaw_Angle -= 0.01f*this->DR16.Get_Right_X();
 //  Gimbal.Motor_Big_Yaw.Set_Target_Angle(Gimbal.Target_Big_Yaw_Angle );

  // 步兵代码
  Gimbal.Target_Pitch_Angle += 0.01f * this->DR16.Get_Right_Y();

  Gimbal.Target_Delta_Yaw_Angle -= 0.01f * this->DR16.Get_Right_X();



  Gimbal.Target_Velocity_X = 8.0f * this->DR16.Get_Left_Y();
  Gimbal.Target_Velocity_Y = -8.0f * this->DR16.Get_Left_X();

  // 设置云台速度前馈
  Gimbal.Motor_Big_Yaw.Set_Control_FeedForward_Omega(-Chassis.Get_Now_Omega() *
                                                     K_Gyro_Omega);
}

/**
 * @brief 发射机构控制逻辑
 *
 */
void CLASS_ROBOT::Booster_Control() {}

/**
 * @brief 整车状态控制,内容为临时搭建
 *
 */
void CLASS_ROBOT::Status_Control() {

  switch (DR16.Get_Left_Switch()) {
  // 这里非底盘小陀螺就是底盘跟随
  // case (DR16_Switch_Status_MIDDLE): {
  //   Chassis_Gyroscope_Mode_Status = Robot_Gyroscope_Type_DISABLE;
  //   break;
  // }

  case (DR16_Switch_Status_MIDDLE):
  {
    Chassis_Gyroscope_Mode_Status = Robot_Gyroscope_Type_DISABLE;
    Chassis.Set_Chassis_Control_Type(Chassis_Control_Type_Normal);
    break;
  }
  case (DR16_Switch_Status_UP): {
    Chassis_Gyroscope_Mode_Status = Robot_Gyroscope_Type_DISABLE;
    Chassis.Set_Chassis_Control_Type(Chassis_Control_Type_ONLY_WHEEL);
    break;
  }
  // case (DR16_Switch_Status_DOWN): {
  //   Chassis_Gyroscope_Mode_Status = Robot_Gyroscope_Type_CLOCKWISE;
  //   break;
  // }
  case (DR16_Switch_Status_DOWN):
  {
    Chassis_Gyroscope_Mode_Status = Robot_Gyroscope_Type_DISABLE;
    Chassis.Set_Chassis_Control_Type(Chassis_Control_Type_WHEEL_LEG);
    break;
  }
  case (DR16_Switch_Status_TRIG_MIDDLE_DOWN): {
    Chassis_Gyroscope_Mode_Status = Robot_Gyroscope_Type_DISABLE;
    break;
  }
  case (DR16_Switch_Status_TRIG_MIDDLE_UP): {
    Chassis_Gyroscope_Mode_Status = Robot_Gyroscope_Type_DISABLE;
    break;
  }
  case (DR16_Switch_Status_TRIG_DOWN_MIDDLE): {
    Chassis_Gyroscope_Mode_Status = Robot_Gyroscope_Type_DISABLE;
    break;
  }
  case (DR16_Switch_Status_TRIG_UP_MIDDLE): {
    Chassis_Gyroscope_Mode_Status = Robot_Gyroscope_Type_DISABLE;
    break;
  }
  }
}

/**
 * @brief 可以配合排查无线程的Hardfault，MSP堆栈容易检查一些
 */
void CLASS_ROBOT::Main_Loop_Things() {

  // 机器人控制
//  Gimbal.RTOS_Loop_Calculate_Callback();
  Chassis.RTOS_Loop_Calculate_Callback();


  // 1ms周期判断
  if (robot_1ms_cycle_flag) {
    // 标志位复位
    robot_1ms_cycle_flag = 0;
    // 1ms周期处理函数
    RTOS_1ms_Conmunicate_Callback();
    RTOS_1ms_Calculate_Callback();
  }
  // 100ms周期判断
  if (robot_100ms_cycle_flag) {
    robot_100ms_cycle_flag = 0;
    RTOS_100ms_Alive_PeriodElapsedCallback();
  }
  // 500ms周期判断
  if (robot_500ms_cycle_flag) {
    robot_500ms_cycle_flag = 0;
    ROTS_500ms_Alive_PeriodElapsedCallback();
  }
  // 1000ms周期判断
  if (robot_1000ms_cycle_flag) {
    robot_1000ms_cycle_flag = 0;
    RTOS_1000ms_Alive_PeriodElapsedCallback();
  }
}
