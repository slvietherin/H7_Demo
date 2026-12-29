

#ifndef C_BOARD_CLASS_TIMER_H
#define C_BOARD_CLASS_TIMER_H


#include "stm32h7xx_hal.h"



class User_Timer
{
    public:

    User_Timer();
    // 记录时间点
    inline void record_timepoint(uint32_t *ptick, uint32_t *pval);

    // 计算周期（单位：s）
    inline float calc_cycle(uint32_t t1, uint32_t v1, uint32_t t2, uint32_t v2);

    void Get_Dt_Result();

    float dt;  // 滤波周期

    private:
    //上次的时间记录
    uint32_t last_tick,last_val;
    //时间补偿量
    const uint32_t compensation_time = 500U;
};




inline void User_Timer::record_timepoint(uint32_t *ptick, uint32_t *pval)
{
    __disable_irq();
    *ptick = HAL_GetTick();
    *pval = SysTick->VAL;
    __enable_irq();
}

// 计算周期（单位：s）
inline float User_Timer::calc_cycle(uint32_t t1, uint32_t v1, uint32_t t2, uint32_t v2)
{
    uint64_t total = (v2 <= v1) ?
        ((uint64_t)(t2 - t1) * 550000UL + (v1 - v2)) :
        ((uint64_t)(t2 - t1 - 1) * 550000UL + (v1 + 550000UL - v2));
    return (float)(total + this->compensation_time) / 550000000UL;
}


#endif //C_BOARD_CLASS_TIMER_H
