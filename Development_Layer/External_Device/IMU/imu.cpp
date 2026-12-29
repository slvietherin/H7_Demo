

#include "imu.h"
#include "drv_tim.h"

void Class_DM_IMU::Init(FDCAN_HandleTypeDef *hfdcan,
                        Enum_IMU_Ststus __Now_IMU_Status,
                        Enum_IMU_Conmunicate_Method __IMU_Method,
                        uint8_t _CAN_ID, uint8_t _Mst_ID) {
  if (hfdcan->Instance == FDCAN1) {
    FDCAN_Manage_Object = &FDCAN1_Manage_Object;
  } else if (hfdcan->Instance == FDCAN2) {
    FDCAN_Manage_Object = &FDCAN2_Manage_Object;
  } else if (hfdcan->Instance == FDCAN3) {
    FDCAN_Manage_Object = &FDCAN3_Manage_Object;
  }
  Now_IMU_Ststus = __Now_IMU_Status;
  DM_IMU_Control_Method = __IMU_Method;

  // 默认欧拉角
  Set_Reg_ID(EULER_DATA);
  Set_CAN_ID(_CAN_ID);
  Set_MST_ID(_Mst_ID);

  // 初始化多圈变量
  Is_First_Loop = true;
  Yaw_Round_Count = 0;
  Total_Angle_Yaw = 0.0f;
  Pre_Angle_Yaw = 0.0f;
}

void Class_DM_IMU::DM_IMU_RequestData(FDCAN_HandleTypeDef *hfdcan,
                                      uint8_t REG_ID, uint8_t AC,
                                      uint32_t *Data) {
  FDCAN_TxHeaderTypeDef Txheader;
  uint8_t buf[8] = {0xCC, REG_ID, AC, 0xDD, 0, 0, 0, 0};
  memcpy(buf + 4, Data, 4);

  // 配置发送头
  Txheader.DataLength = 8;
  Txheader.IdType = FDCAN_STANDARD_ID;
  Txheader.TxFrameType = FDCAN_DATA_FRAME;
  Txheader.Identifier = this->CAN_ID;
  Txheader.FDFormat = FDCAN_CLASSIC_CAN;
  Txheader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  Txheader.BitRateSwitch = FDCAN_BRS_OFF;
  Txheader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;

  Txheader.MessageMarker = 0x00;

  // 发送CAN报文
  HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &Txheader, buf);
}

void Class_DM_IMU::RTOS_1ms_IMU_Quest_Callback() {
  DM_IMU_RequestData(FDCAN_Manage_Object->FDCAN_Handler, IMU_REG_ID, CMD_READ,
                     0);
}

void Class_DM_IMU::DM_IMU_UpdataAccel(uint8_t *pData) {
  uint16_t accel[3];

  accel[0] = pData[3] << 8 | pData[2];
  accel[1] = pData[5] << 8 | pData[4];
  accel[2] = pData[7] << 8 | pData[6];

  Accelerate.Temperature = (float)pData[1];
  Accelerate.Accelerate_X =
      uint_to_float(accel[0], ACCEL_CAN_MIN, ACCEL_CAN_MAX, 16);
  Accelerate.Accelerate_Y =
      uint_to_float(accel[1], ACCEL_CAN_MIN, ACCEL_CAN_MAX, 16);
  Accelerate.Accelerate_Z =
      uint_to_float(accel[2], ACCEL_CAN_MIN, ACCEL_CAN_MAX, 16);
}

void Class_DM_IMU::DM_IMU_UpdateGyro(uint8_t *pData) {
  uint16_t gyro[3];

  gyro[0] = pData[3] << 8 | pData[2];
  gyro[1] = pData[5] << 8 | pData[4];
  gyro[2] = pData[7] << 8 | pData[6];

  Gyro.Omega_X = uint_to_float(gyro[0], GYRO_CAN_MIN, GYRO_CAN_MAX, 16);
  Gyro.Omega_Y = uint_to_float(gyro[1], GYRO_CAN_MIN, GYRO_CAN_MAX, 16);
  Gyro.Omega_Z = uint_to_float(gyro[2], GYRO_CAN_MIN, GYRO_CAN_MAX, 16);
}

void Class_DM_IMU::DM_IMU_UpdateEuler(uint8_t *pData) {
  int euler[3];

  euler[0] = pData[3] << 8 | pData[2];
  euler[1] = pData[5] << 8 | pData[4];
  euler[2] = pData[7] << 8 | pData[6];

  Euler_Angle.Angle_Pitch =
      uint_to_float(euler[0], PITCH_CAN_MIN, PITCH_CAN_MAX, 16);
  // 这里获取的是单圈角度 [-PI, PI]
  float now_yaw = uint_to_float(euler[1], YAW_CAN_MIN, YAW_CAN_MAX, 16);

  // 多圈解算逻辑
  if (Is_First_Loop) {
    Pre_Angle_Yaw = now_yaw;
    Is_First_Loop = false;
    Yaw_Round_Count = 0;
  }

  Euler_Angle.Angle_Yaw = now_yaw;

  // 过零点检测
  if (now_yaw - Pre_Angle_Yaw < -180.0f) {
    // 从PI跳变到-PI，正转一圈
    Yaw_Round_Count++;
  } else if (now_yaw - Pre_Angle_Yaw > 180.0f) {
    // 从-PI跳变到PI，反转一圈
    Yaw_Round_Count--;
  }
  Pre_Angle_Yaw = now_yaw;

  // 计算连续的总角度
  Total_Angle_Yaw = now_yaw + (float)Yaw_Round_Count * 360.0f;

  Euler_Angle.Angle_Roll =
      uint_to_float(euler[2], ROLL_CAN_MIN, ROLL_CAN_MAX, 16);
}

void Class_DM_IMU::DM_IMU_UpdateQuaternion(uint8_t *pData) {

  int w = pData[1] << 6 | ((pData[2] & 0xF8) >> 2);
  int x = (pData[2] & 0x03) << 12 | (pData[3] << 4) | ((pData[4] & 0xF0) >> 4);
  int y = (pData[4] & 0x0F) << 10 | (pData[5] << 2) | (pData[6] & 0xC0) >> 6;
  int z = (pData[6] & 0x3F) << 8 | pData[7];

  Quaternion.Q_w = uint_to_float(w, Quaternion_MIN, Quaternion_MAX, 14);
  Quaternion.Q_x = uint_to_float(x, Quaternion_MIN, Quaternion_MAX, 14);
  Quaternion.Q_y = uint_to_float(y, Quaternion_MIN, Quaternion_MAX, 14);
  Quaternion.Q_z = uint_to_float(z, Quaternion_MIN, Quaternion_MAX, 14);
}

void Class_DM_IMU::Data_Process() {
  memcpy(Can_IMU_Original_Data, FDCAN_Manage_Object->Rx_Buffer.Data, 8);

  if (Can_IMU_Original_Data[0] == 1) {
    DM_IMU_UpdataAccel(Can_IMU_Original_Data);
  } else if (Can_IMU_Original_Data[0] == 2) {
    DM_IMU_UpdateGyro(Can_IMU_Original_Data);
  } else if (Can_IMU_Original_Data[0] == 3) {
    DM_IMU_UpdateEuler(Can_IMU_Original_Data);
  } else if (Can_IMU_Original_Data[0] == 4) {
    DM_IMU_UpdateQuaternion(Can_IMU_Original_Data);
  }
}

void Class_DM_IMU::CAN_RxCpltCallback(uint8_t *Rx_Data) {
  Flag += 1;

  Data_Process();
}

void Class_DM_IMU::RTOS_100ms_IMU_Alive_Callback() {
  // 判断该时间段内是否接收过电机数据
  if (Flag == Pre_Flag) {
    // 电机断开连接
    Now_IMU_Ststus = IMU_Status_DISABLE;
  } else {
    // 电机保持连接
    Now_IMU_Ststus = IMU_Status_ENABLE;
  }
  Pre_Flag = Flag;
}

void Class_Board_IMU::BMI088_Config_Init() {
  // 加速度计初始化
  // 先软重启，清空所有寄存器
  WriteDataToAcc(ACC_SOFTRESET_ADDR, ACC_SOFTRESET_VAL);
  HAL_Delay(50);
  // 打开加速度计电源
  WriteDataToAcc(ACC_PWR_CTRL_ADDR, ACC_PWR_CTRL_ON);
  // 加速度计变成正常模式
  WriteDataToAcc(ACC_PWR_CONF_ADDR, ACC_PWR_CONF_ACT);

  // 陀螺仪初始化
  // 先软重启，清空所有寄存器
  WriteDataToGyro(GYRO_SOFTRESET_ADDR, GYRO_SOFTRESET_VAL);
  HAL_Delay(50);
  // 陀螺仪变成正常模式
  WriteDataToGyro(GYRO_LPM1_ADDR, GYRO_LPM1_NOR);

  // 加速度计配置写入
  // 写入范围，+-3g的测量范围
  WriteDataToAcc(ACC_RANGE_ADDR, ACC_RANGE_6G);
  // 写入配置，正常带宽，1600hz输出频率
  WriteDataToAcc(ACC_CONF_ADDR, (ACC_CONF_RESERVED << 7) |
                                    (ACC_CONF_BWP_NORM << 6) |
                                    (ACC_CONF_ODR_1600_Hz));
  // 陀螺仪配置写入
  // 写入范围，+-2000°/s的测量范围
  WriteDataToGyro(GYRO_RANGE_ADDR, GYRO_RANGE_2000_DEG_S);
  // 写入带宽，2000Hz输出频率，532Hz滤波器带宽
  WriteDataToGyro(GYRO_BANDWIDTH_ADDR, GYRO_ODR_2000Hz_BANDWIDTH_532Hz);
}

void Class_Board_IMU::Init(SPI_HandleTypeDef *hspi) {
  if (hspi->Instance == SPI1) {
    SPI_Manage_Object = &SPI1_Manage_Object;
  } else if (hspi->Instance == SPI2) {
    SPI_Manage_Object = &SPI2_Manage_Object;
  } else if (hspi->Instance == SPI3) {
    SPI_Manage_Object = &SPI3_Manage_Object;
  }

  BMI088_Config_Init();

  BMI088_Temp.Init(1000.0f, 0.1f, 150.0f, 0, 2000, 20000);
  BMI088_Temp.Set_Target(32);
}

void Class_Board_IMU::WriteDataToAcc(uint8_t addr, uint8_t data) {
  HAL_GPIO_WritePin(BMI088_ACC_GPIOx, BMI088_ACC_GPIOp, GPIO_PIN_RESET);
  uint8_t pTxData = (addr & BMI088_SPI_WRITE_CODE);
  HAL_SPI_Transmit(SPI_Manage_Object->SPI_Handler, &pTxData, 1, 1000);
  while (HAL_SPI_GetState(SPI_Manage_Object->SPI_Handler) ==
         HAL_SPI_STATE_BUSY_TX)
    ;
  pTxData = data;
  HAL_SPI_Transmit(SPI_Manage_Object->SPI_Handler, &pTxData, 1, 1000);
  while (HAL_SPI_GetState(SPI_Manage_Object->SPI_Handler) ==
         HAL_SPI_STATE_BUSY_TX)
    ;
  HAL_Delay(1);
  HAL_GPIO_WritePin(BMI088_ACC_GPIOx, BMI088_ACC_GPIOp, GPIO_PIN_SET);
}

void Class_Board_IMU::WriteDataToGyro(uint8_t addr, uint8_t data) {
  HAL_GPIO_WritePin(BMI088_GYRO_GPIOx, BMI088_GYRO_GPIOp, GPIO_PIN_RESET);
  uint8_t pTxData = (addr & BMI088_SPI_WRITE_CODE);
  HAL_SPI_Transmit(SPI_Manage_Object->SPI_Handler, &pTxData, 1, 1000);
  while (HAL_SPI_GetState(SPI_Manage_Object->SPI_Handler) ==
         HAL_SPI_STATE_BUSY_TX)
    ;
  pTxData = data;
  HAL_SPI_Transmit(SPI_Manage_Object->SPI_Handler, &pTxData, 1, 1000);
  while (HAL_SPI_GetState(SPI_Manage_Object->SPI_Handler) ==
         HAL_SPI_STATE_BUSY_TX)
    ;
  HAL_Delay(1);
  HAL_GPIO_WritePin(BMI088_GYRO_GPIOx, BMI088_GYRO_GPIOp, GPIO_PIN_SET);
}

/**
 * @brief 放在发送传输完成中断里的
 */
void Class_Board_IMU::SPI_TxRxCallback() { Flag += 1; }

void Class_Board_IMU::Data_Process() {
  // 陀螺仪数据处理

  volatile int16_t gyro[3];
  gyro[0] = ((int16_t)GYRO[2] << 8) + (int16_t)GYRO[1];
  gyro[1] = ((int16_t)GYRO[4] << 8) + (int16_t)GYRO[3];
  gyro[2] = ((int16_t)GYRO[6] << 8) + (int16_t)GYRO[5];
  Gyro.Omega_X = (float)gyro[0] * BMI088_GYRO_2000_SEN;
  Gyro.Omega_Y = (float)gyro[1] * BMI088_GYRO_2000_SEN;
  Gyro.Omega_Z = (float)gyro[2] * BMI088_GYRO_2000_SEN;

  // 加速度计数据处理

  volatile int16_t acc[3];
  acc[0] = ((int16_t)ACC[3] << 8) + (int16_t)ACC[2];
  acc[1] = ((int16_t)ACC[5] << 8) + (int16_t)ACC[4];
  acc[2] = ((int16_t)ACC[7] << 8) + (int16_t)ACC[6];
  Accelerate.Accelerate_X = (float)acc[0] * BMI088_ACCEL_6G_SEN;
  Accelerate.Accelerate_Y = (float)acc[1] * BMI088_ACCEL_6G_SEN;
  Accelerate.Accelerate_Z = (float)acc[2] * BMI088_ACCEL_6G_SEN;

  // 温度数据处理

  uint16_t temp_uint11 = (TEMP[2] << 3) + (TEMP[3] >> 5);
  int16_t temp_int11;
  if (temp_uint11 > 1023) {
    temp_int11 = (int16_t)temp_uint11 - 2048;
  } else {
    temp_int11 = (int16_t)temp_uint11;
  }
  Accelerate.Temperature = (float)(temp_int11 * TEMP_UNIT + TEMP_BIAS);
}

void Class_Board_IMU::RTOS_IMU_1ms_Sampling_Task() {
  // 获取陀螺仪数据
  SPI_Send_Receive_Data(SPI_Manage_Object->SPI_Handler, BMI088_GYRO_GPIOx,
                        BMI088_GYRO_GPIOp, BMI088_Read_Gyro_Data, GYRO,
                        GYRO_XYZ_LEN + 1);
  HAL_GPIO_WritePin(SPI_Manage_Object->Now_GPIOx,
                    SPI_Manage_Object->Now_GPIO_Pin, GPIO_PIN_SET);
  // 获取加速度计数据
  SPI_Send_Receive_Data(SPI_Manage_Object->SPI_Handler, BMI088_ACC_GPIOx,
                        BMI088_ACC_GPIOp, BMI088_Read_ACC_Data, ACC,
                        ACC_XYZ_LEN + 2);
  HAL_GPIO_WritePin(SPI_Manage_Object->Now_GPIOx,
                    SPI_Manage_Object->Now_GPIO_Pin, GPIO_PIN_SET);
  // 获取温度
  SPI_Send_Receive_Data(SPI_Manage_Object->SPI_Handler, BMI088_ACC_GPIOx,
                        BMI088_ACC_GPIOp, BMI088_Read_Temperature_Data, TEMP,
                        TEMP_LEN + 2);
  HAL_GPIO_WritePin(SPI_Manage_Object->Now_GPIOx,
                    SPI_Manage_Object->Now_GPIO_Pin, GPIO_PIN_SET);

  // 数据解算
  Data_Process();
}
