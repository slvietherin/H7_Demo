

#ifndef C_BOARD_OMEGA_H
#define C_BOARD_OMEGA_H

#include "imu.h"
#include "filter.h"


class Class_Omega : public Class_Board_IMU
{
public:
    void Init(SPI_HandleTypeDef *hspi, float Process_Noise = 0.1f, float Measure_Noise = 1.0f, float Estimate_Error = 1.0f);

    virtual inline float Get_Filter_Omega_X();

    virtual inline float Get_Filter_Omega_Y();

    virtual inline float Get_Filter_Omega_Z();

    void Filter_Calculate();
    
    // 卡尔曼滤波器参数访问函数
    inline float Get_Kalman_Estimate_Error()
    {
        return Kalman_Filter_X.Get_Estimate_Error();
    }
    
    inline float Get_Kalman_Process_Noise()
    {
        return Kalman_Filter_X.Get_Process_Noise();
    }
    
    inline float Get_Kalman_Measure_Noise()
    {
        return Kalman_Filter_X.Get_Measure_Noise();
    }
    
    inline float Get_Kalman_Gain()
    {
        return Kalman_Filter_X.Get_Kalman_Gain();
    }
    
    inline float Get_Kalman_Innovation()
    {
        return Kalman_Filter_X.Get_Innovation();
    }

    Class_Filter_Kalman Kalman_Filter_X;
    Class_Filter_Kalman Kalman_Filter_Y;
    Class_Filter_Kalman Kalman_Filter_Z;

private:

};


inline float Class_Omega::Get_Filter_Omega_X()
{
    return Kalman_Filter_X.Get_Out();
}

inline float Class_Omega::Get_Filter_Omega_Y()
{
    return Kalman_Filter_Y.Get_Out();
}

inline float Class_Omega::Get_Filter_Omega_Z()
{
    return Kalman_Filter_Z.Get_Out();
}


#endif
