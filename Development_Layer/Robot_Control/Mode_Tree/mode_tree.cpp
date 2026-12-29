#include "mode_tree.h"

Sentry_Mode_FSM::Sentry_Mode_FSM() {
  // Default values before Init
  Auto_Mode = Full_Automatic_Mode;
  Current_Posture_Mode = Defense_Posture_Mode;
  Target_Posture_Mode = Defense_Posture_Mode;
  // Initialize attributes to safe defaults
  if (Auto_Mode == Full_Automatic_Mode) {
    Current_Attributes.Blood_Volume = 400.0f;
    Current_Attributes.Shooting_Heat_Limit = 260.0f;
    Current_Attributes.Shooting_Cooling_Rate = 30.0f;
    Current_Attributes.Chassis_Power_Limit = 100.0f;
    Current_Attributes.Enable_Projectile_Number = 300;
  } else {
    Current_Attributes.Blood_Volume = 200.0f;
    Current_Attributes.Shooting_Heat_Limit = 100.0f;
    Current_Attributes.Shooting_Cooling_Rate = 10.0f;
    Current_Attributes.Chassis_Power_Limit = 60.0f;
    Current_Attributes.Enable_Projectile_Number = 300;
  }
}

bool Sentry_Mode_FSM::Is_Transition_Valid(
    Enum_Robot_Posture_Mode target_posture) {
  // 可以在这里添加具体的转移限制
  switch (target_posture) {
  case Defense_Posture_Mode:
    switch (Auto_Mode) {
    case Full_Automatic_Mode:

      return true;
    case Half_Automatic_Mode:

      return true;
    }
    break;

  case Attack_Posture_Mode:

    switch (Auto_Mode) {
    case Full_Automatic_Mode:

      return true;
    case Half_Automatic_Mode:

      return true;
    }
    break;
  case Moving_Posture_Mode:

    switch (Auto_Mode) {
    case Full_Automatic_Mode:

      return true;
    case Half_Automatic_Mode:

      return true;
    }

    break;
  }
	return false;
}

void Sentry_Mode_FSM::Update_Attributes_Based_On_Posture() {
  // Determine base attributes based on Posture
  switch (Current_Posture_Mode) {
  case Defense_Posture_Mode:

    break;

  case Attack_Posture_Mode:

    break;

  case Moving_Posture_Mode:

    break;
  }
}

/**
 *
 *  @brief RTOS 5ms周期用于判断是否需要向裁判系统发送姿态转换请求
 */
void Sentry_Mode_FSM::RTOS_5ms_Judge_Transition_CallBack() {
  if (Target_Posture_Mode == Current_Posture_Mode) {
    return;
  } else {
    bool is_valid = Is_Transition_Valid(Target_Posture_Mode);
    if (is_valid) {
      Current_Posture_Mode = Target_Posture_Mode;
      Update_Attributes_Based_On_Posture();
    } else {
    }
  }
}
