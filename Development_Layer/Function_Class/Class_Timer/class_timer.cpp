

#include "class_timer.h"

User_Timer::User_Timer()
{
    last_tick = 0;
    last_val = 0;
    dt = 0.0f;
}

/**
 * 全部计算
 */
void User_Timer::Get_Dt_Result()
{
    uint32_t now_tick , now_val;
    this->record_timepoint(&now_tick,&now_val);
    this->calc_cycle(last_tick , last_val ,now_tick ,now_val);
    //更新上一次的记录点
    this->last_val = now_val;
    this->last_tick = now_tick;
}

