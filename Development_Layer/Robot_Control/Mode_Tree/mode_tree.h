

#ifndef C_BOARD_MODE_TREE_H
#define C_BOARD_MODE_TREE_H

// Operation mode set before burning
enum Enum_Robot_Auto_Mode {
  Full_Automatic_Mode = 0,
  Half_Automatic_Mode,
};

enum Enum_Robot_Posture_Mode {
  Defense_Posture_Mode = 0,
  Attack_Posture_Mode,
  Moving_Posture_Mode,
};

/**
 * @brief 哨兵机器人属性
 */
struct Robot_Attributes {
  float Blood_Volume;
  float Shooting_Heat_Limit;
  float Shooting_Cooling_Rate;
  float Chassis_Power_Limit;
  float Enable_Projectile_Number;
};

class Sentry_Mode_FSM {
public:
  // 构造函数
  Sentry_Mode_FSM();

  Robot_Attributes Current_Attributes;

  Enum_Robot_Auto_Mode Auto_Mode;

  Enum_Robot_Posture_Mode Current_Posture_Mode;

  Enum_Robot_Posture_Mode Target_Posture_Mode;

  void RTOS_5ms_Judge_Transition_CallBack();

private:

  // 根据姿态更新属性
  void Update_Attributes_Based_On_Posture();

  // 检查状态转移合法性 (可根据需求扩展)
  bool Is_Transition_Valid(Enum_Robot_Posture_Mode target_posture);

};


#endif // C_BOARD_MODE_TREE_H
