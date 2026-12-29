

#include "omega.h"


void Class_Omega::Init(SPI_HandleTypeDef *hspi, float Process_Noise, float Measure_Noise, float Estimate_Error)
{
    Class_Board_IMU::Init(hspi);

    Kalman_Filter_X.Init(Process_Noise, Measure_Noise, Estimate_Error);
    Kalman_Filter_Y.Init(Process_Noise, Measure_Noise, Estimate_Error);
    Kalman_Filter_Z.Init(Process_Noise, Measure_Noise, Estimate_Error);
}


void Class_Omega::Filter_Calculate()
{
    Kalman_Filter_X.Set_Measurement(Get_Omega_X());
    Kalman_Filter_Y.Set_Measurement(Get_Omega_Y());
    Kalman_Filter_Z.Set_Measurement(Get_Omega_Z());

    // 使用自适应卡尔曼滤波，优化静止时滤波效果
    // Min_Q=0.001（静止时强滤波）, Max_Q=0.2（运动时适度响应）, Lag_Comp=1.1
    Kalman_Filter_X.Filter_Calculate_Adaptive_Low_Lag(0.001f, 0.5f, 1.1f);
    Kalman_Filter_Y.Filter_Calculate_Adaptive_Low_Lag(0.001f, 0.5f, 1.1f);
    Kalman_Filter_Z.Filter_Calculate_Adaptive_Low_Lag(0.001f, 0.5f, 1.1f);
}
