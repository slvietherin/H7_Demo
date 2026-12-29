

#ifndef C_BOARD_IMU_H
#define C_BOARD_IMU_H

#include "drv_spi.h"
#include "drv_fdcan.h"
#include "drv_math.h"
#include "BMI088_Reg.h"
#include "filter.h"
#include "PID.h"


enum Enum_IMU_Ststus
{
     IMU_Status_DISABLE = 0,
     IMU_Status_ENABLE ,
};

enum Enum_IMU_Type
{
     C_Board_IMU_Type = 0,
     DM_IMU_Type ,
};

enum Enum_IMU_Conmunicate_Method
{
     DM_IMU_Control_RS485 = 0,
     DM_IMU_Control_USB,
     DM_IMU_Control_CAN,
     C_Board_IMU_Control_SPI,
};


/**
 * @brief 姿态传感器经过处理的数据, 加速度
 *
 */
struct Struct_IMU_Data_Accelerate
{
     float Accelerate_X;
     float Accelerate_Y;
     float Accelerate_Z;
     float Temperature;
};

/**
 * @brief 姿态传感器经过处理的数据, 角速度
 *
 */
struct Struct_IMU_Data_Gyro
{
     float Omega_X;
     float Omega_Y;
     float Omega_Z;
};

/**
 * @brief 姿态传感器经过处理的数据, 角度
 *
 */
struct Struct_IMU_Data_Euler_Angle
{
     float Angle_Roll;
     float Angle_Pitch;
     float Angle_Yaw;
};

/**
 * @brief 姿态传感器经过处理的数据, 四元数
 *
 */
struct Struct_IMU_Data_Quaternion
{
     float Q_w;
     float Q_x;
     float Q_y;
     float Q_z;
};

enum Reg_Id
{
     REBOOT_IMU=0,
     ACCEL_DATA,
     GYRO_DATA,
     EULER_DATA,
     QUAT_DATA,
     SET_ZERO,
     ACCEL_CALI,
     GYRO_CALI,
     MAG_CALI,
     CHANGE_COM,
     SET_DELAY,
     CHANGE_ACTIVE,
     SET_BAUD,
     SET_CAN_ID,
     SET_MST_ID,
     DATA_OUTPUT_SELECTION,
     SAVE_PARAM=254,
     RESTORE_SETTING=255
};

enum Baudrate_Set
{
     CAN_BAUD_1M=0,
     CAN_BAUD_500K,
     CAN_BAUD_400K,
     CAN_BAUD_250K,
     CAN_BAUD_200K,
     CAN_BAUD_100K,
     CAN_BAUD_50K,
     CAN_BAUD_25K
};


class Class_DM_IMU
{

public:

     void Init(FDCAN_HandleTypeDef *hfdcan, Enum_IMU_Ststus __Now_IMU_Status, Enum_IMU_Conmunicate_Method __IMU_Method ,uint8_t _CAN_ID,uint8_t _Mst_ID);

     void DM_IMU_RequestData (FDCAN_HandleTypeDef *hfdcan , uint8_t REG_ID ,uint8_t AC , uint32_t *Data);

          // 多圈相关变量
     float Total_Angle_Yaw = 0.0f;

     float Pre_Angle_Yaw = 0.0f;

     int32_t Yaw_Round_Count = 0;

     bool Is_First_Loop = true;

     inline Enum_IMU_Ststus Get_Status();

     inline float Get_Accelerate_X();

     inline float Get_Accelerate_Y();

     inline float Get_Accelerate_Z();

     inline float Get_Accelerate_Temperature();

     inline float Get_Omega_X();

     inline float Get_Omega_Y();

     inline float Get_Omega_Z();

     inline float Get_Angle_Roll();

     inline float Get_Angle_Pitch();

     inline float Get_Angle_Yaw();

     inline float Get_Total_Angle_Yaw();

     inline float Get_Q_0();

     inline float Get_Q_1();

     inline float Get_Q_2();

     inline float Get_Q_3();

     inline void Set_Reg_ID(Reg_Id ID);

     inline void Set_CAN_ID(uint8_t _CAN_ID);

     inline void Set_MST_ID(uint8_t _MST_ID);

     void RTOS_1ms_IMU_Quest_Callback();

     void RTOS_100ms_IMU_Alive_Callback();

     void CAN_RxCpltCallback(uint8_t *Rx_Data);
private:

     //变量
     // 绑定的CAN
     Struct_FDCAN_Manage_Object *FDCAN_Manage_Object;
     //使能
     Enum_IMU_Ststus Now_IMU_Ststus;
    //通信方式
     Enum_IMU_Conmunicate_Method DM_IMU_Control_Method;
    //四元数
     Struct_IMU_Data_Quaternion Quaternion = {0};
    //加速度计
     Struct_IMU_Data_Accelerate Accelerate = {0};
    //加速度计
     Struct_IMU_Data_Gyro Gyro = {0};
     //欧拉角
     Struct_IMU_Data_Euler_Angle Euler_Angle = {0};


     uint8_t Can_IMU_Original_Data[8] = {0};
     //达妙IMU
     const float ACCEL_CAN_MAX = 58.8f;
     const float ACCEL_CAN_MIN = -58.8f;
     const float GYRO_CAN_MAX	= 34.88f;
     const float GYRO_CAN_MIN	= -34.88f;
     const float PITCH_CAN_MAX = 90.0f;
     const float PITCH_CAN_MIN = -90.0f;
     const float ROLL_CAN_MAX	= 180.0f;
     const float ROLL_CAN_MIN	= -180.0f;
     const float YAW_CAN_MAX = 180.0f;
     const float  YAW_CAN_MIN = -180.0f;
     const float TEMP_MIN = 0.0f;
     const float TEMP_MAX = 60.0f;
     const float Quaternion_MIN = -1.0f;
     const float Quaternion_MAX = 1.0f;

     //寄存器id
     Reg_Id IMU_REG_ID;
     //波特率
     Baudrate_Set IMU_BAUD;
     //接收标志
     uint32_t Flag = 0;
     //上次接收标志
     uint32_t Pre_Flag = 0;
     //可以更改IMU的can总线ID
     uint8_t CAN_ID = 0x00;
     uint8_t MST_ID = 0x00;

     const uint8_t CMD_READ = 0;

     const uint8_t CMD_WRITE = 1;
     //方法
     void Data_Process();

     void DM_IMU_UpdateQuaternion(uint8_t* pData);

     void DM_IMU_UpdateGyro(uint8_t* pData);

     void DM_IMU_UpdateEuler(uint8_t* pData);

     void DM_IMU_UpdataAccel(uint8_t* pData);
};

//板载陀螺仪
class Class_Board_IMU
{
public:

     void Init(SPI_HandleTypeDef *hspi);

     void BMI088_Config_Init();

     void SPI_TxRxCallback();

     Class_PID BMI088_Temp;

     inline Enum_IMU_Ststus Get_Status();

     inline float Get_Accelerate_X();

     inline float Get_Accelerate_Y();

     inline float Get_Accelerate_Z();

     inline float Get_Accelerate_Temperature();

     inline float Get_Omega_X();

     inline float Get_Omega_Y();

     inline float Get_Omega_Z();

     inline float Get_Angle_Roll();

     inline float Get_Angle_Pitch();

     inline float Get_Angle_Yaw();

     inline float Get_Q_0();

     inline float Get_Q_1();

     inline float Get_Q_2();

     inline float Get_Q_3();

     inline float Get_Filter_Omega_X();

     inline float Get_Filter_Omega_Y();

     inline float Get_Filter_Omega_Z();

     inline float Get_Filter_Accelerate_X();

     inline float Get_Filter_Accelerate_Y();

     inline float Get_Filter_Accelerate_Z();

     inline float Get_Filter_Temperature();

     //榨干IMU输出频率
     void RTOS_IMU_1ms_Sampling_Task();

     void RTOS_IMU_1ms_MEKF_Task();

     void Data_Process();

private:
     //绑定的的SPI
     Struct_SPI_Manage_Object *SPI_Manage_Object;

     //使能
     Enum_IMU_Ststus Now_IMU_Ststus;

     Struct_IMU_Data_Accelerate Accelerate = {0};
     //滤波后加速度计
     Struct_IMU_Data_Accelerate Filter_Accelerate = {0};

     Struct_IMU_Data_Gyro Gyro = {0};
     //滤波后陀螺仪
     Struct_IMU_Data_Gyro Filter_Gyro = {0};
     //欧拉角
     Struct_IMU_Data_Euler_Angle Euler_Angle = {0};
     //四元数
     Struct_IMU_Data_Quaternion Quaternion = {0};

     uint32_t Flag = 0;

     uint32_t Pre_Flag = 0;

     uint8_t ACC[8],GYRO[7],TEMP[4];
     //换取陀螺仪数据打表
     uint8_t BMI088_Read_Gyro_Data[8] = {GYRO_RATE_X_LSB_ADDR | BMI088_SPI_READ_CODE,0x55,0x55,0x55,0x55,0x55,0x55};
     //换取加速度计数据打表、
     uint8_t BMI088_Read_ACC_Data[8] = {ACC_X_LSB_ADDR | BMI088_SPI_READ_CODE ,0x55,0x55,0x55,0x55,0x55,0x55,0x55};
     //换取温度数据打表
     uint8_t BMI088_Read_Temperature_Data[4] = {TEMP_MSB_ADDR | BMI088_SPI_READ_CODE,0x55,0x55,0x55};

     //方法

     void WriteDataToAcc(uint8_t addr, uint8_t data);

     void WriteDataToGyro(uint8_t addr, uint8_t data);

};


/**
 * @brief 获取WIT姿态传感器状态
 *
 * @return Enum_WIT_Status WIT姿态传感器状态
 */
inline Enum_IMU_Ststus Class_DM_IMU::Get_Status()
{
     return (Now_IMU_Ststus);
}

/**
 * @brief 获取加速度x
 *
 * @return float 加速度x
 */
inline float Class_DM_IMU::Get_Accelerate_X()
{
     return (Accelerate.Accelerate_X);
}

/**
 * @brief 获取加速度y
 *
 * @return float 加速度y
 */
inline float Class_DM_IMU::Get_Accelerate_Y()
{
     return (Accelerate.Accelerate_Y);
}

/**
 * @brief 获取加速度z
 *
 * @return float 加速度z
 */
inline float Class_DM_IMU::Get_Accelerate_Z()
{
     return (Accelerate.Accelerate_Z);
}

/**
 *
 * @return float IMU温度
 */
inline float Class_DM_IMU::Get_Accelerate_Temperature()
{
     return (Accelerate.Temperature);
}
/**
 * @brief 获取角速度x
 *
 * @return float 角速度x
 */
inline float Class_DM_IMU::Get_Omega_X()
{
     return (Gyro.Omega_X);
}

/**
 * @brief 获取角速度y
 *
 * @return float 角速度y
 */
inline float Class_DM_IMU::Get_Omega_Y()
{
     return (Gyro.Omega_Y);
}

/**
 * @brief 获取角速度z
 *
 * @return float 角速度z
 */
inline float Class_DM_IMU::Get_Omega_Z()
{
     return (Gyro.Omega_Z);
}

/**
 * @brief 获取滚转角
 *
 * @return float 滚转角
 */
inline float Class_DM_IMU::Get_Angle_Roll()
{
     return (Euler_Angle.Angle_Roll);
}

/**
 * @brief 获取俯仰角
 *
 * @return float 俯仰角
 */
inline float Class_DM_IMU::Get_Angle_Pitch()
{
     return (Euler_Angle.Angle_Pitch);
}

/**
 * @brief 获取航向角
 *
 * @return float 航向角
 */
inline float Class_DM_IMU::Get_Angle_Yaw()
{
     return (Euler_Angle.Angle_Yaw);
}


/**
 * @brief 获取四元数0
 *
 * @return float 四元数0
 */
inline float Class_DM_IMU::Get_Q_0()
{
     return (Quaternion.Q_w);
}

/**
 * @brief 获取四元数1
 *
 * @return float 四元数1
 */
inline float Class_DM_IMU::Get_Q_1()
{
     return (Quaternion.Q_x);
}

/**
 * @brief 获取四元数2
 *
 * @return float 四元数2
 */
inline float Class_DM_IMU::Get_Q_2()
{
     return (Quaternion.Q_y);
}

inline float Class_DM_IMU::Get_Q_3()
{
     return (Quaternion.Q_z);
}

/**
 * @brief 切换需要获取的imu数据
 * 
 * @param ID 
 */
inline void Class_DM_IMU::Set_Reg_ID(Reg_Id ID)
{
     IMU_REG_ID = ID;
}

inline void Class_DM_IMU::Set_CAN_ID(uint8_t _CAN_ID)
{
     this->CAN_ID = _CAN_ID;
}

inline void Class_DM_IMU::Set_MST_ID(uint8_t _MST_ID)
{
     this->MST_ID = _MST_ID;
}

/**
 * @brief 获取WIT姿态传感器状态
 *
 * @return Enum_WIT_Status WIT姿态传感器状态
 */
inline Enum_IMU_Ststus Class_Board_IMU::Get_Status()
{
     return (Now_IMU_Ststus);
}

/**
 * @brief 获取加速度x
 *
 * @return float 加速度x
 */
inline float Class_Board_IMU::Get_Accelerate_X()
{
     return (Accelerate.Accelerate_X);
}

/**
 * @brief 获取加速度y
 *
 * @return float 加速度y
 */
inline float Class_Board_IMU::Get_Accelerate_Y()
{
     return (Accelerate.Accelerate_Y);
}

/**
 * @brief 获取加速度z
 *
 * @return float 加速度z
 */
inline float Class_Board_IMU::Get_Accelerate_Z()
{
     return (Accelerate.Accelerate_Z);
}

/**
 *
 * @return float IMU温度
 */
inline float Class_Board_IMU::Get_Accelerate_Temperature()
{
     return (Accelerate.Temperature);
}
/**
 * @brief 获取角速度x
 *
 * @return float 角速度x
 */
inline float Class_Board_IMU::Get_Omega_X()
{
     return (Gyro.Omega_X);
}

/**
 * @brief 获取角速度y
 *
 * @return float 角速度y
 */
inline float Class_Board_IMU::Get_Omega_Y()
{
     return (Gyro.Omega_Y);
}

/**
 * @brief 获取角速度z
 *
 * @return float 角速度z
 */
inline float Class_Board_IMU::Get_Omega_Z()
{
     return (Gyro.Omega_Z);
}

/**
 * @brief 获取滚转角
 *
 * @return float 滚转角
 */
inline float Class_Board_IMU::Get_Angle_Roll()
{
     return (Euler_Angle.Angle_Roll);
}

/**
 * @brief 获取俯仰角
 *
 * @return float 俯仰角
 */
inline float Class_Board_IMU::Get_Angle_Pitch()
{
     return (Euler_Angle.Angle_Pitch);
}

/**
 * @brief 获取航向角
 *
 * @return float 航向角
 */
inline float Class_Board_IMU::Get_Angle_Yaw()
{
     return (Euler_Angle.Angle_Yaw);
}

/**
 * @brief 获取四元数0
 *
 * @return float 四元数0
 */
inline float Class_Board_IMU::Get_Q_0()
{
     return (Quaternion.Q_w);
}

/**
 * @brief 获取四元数1
 *
 * @return float 四元数1
 */
inline float Class_Board_IMU::Get_Q_1()
{
     return (Quaternion.Q_x);
}

/**
 * @brief 获取四元数2
 *
 * @return float 四元数2
 */
inline float Class_Board_IMU::Get_Q_2()
{
     return (Quaternion.Q_y);
}

/**
 * @brief 获取四元数3
 *
 * @return float 四元数3
 */
inline float Class_Board_IMU::Get_Q_3()
{
     return (Quaternion.Q_z);
}


inline float Class_Board_IMU::Get_Filter_Omega_X()
{
     return (Filter_Gyro.Omega_X);
}

inline float Class_Board_IMU::Get_Filter_Omega_Y()
{
     return (Filter_Gyro.Omega_Y);
}

inline float Class_Board_IMU::Get_Filter_Omega_Z()
{
     return (Filter_Gyro.Omega_Z);
}

inline float Class_Board_IMU::Get_Filter_Accelerate_X()
{
     return (Filter_Accelerate.Accelerate_X);
}

inline float Class_Board_IMU::Get_Filter_Accelerate_Y()
{
     return (Filter_Accelerate.Accelerate_Y);
}

inline float Class_Board_IMU::Get_Filter_Accelerate_Z()
{
     return (Filter_Accelerate.Accelerate_Z);
}


#endif //C_BOARD_IMU_H

