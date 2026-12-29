

#include "dr16.h"

/**
 * @brief 遥控器DR16初始化
 *
 * @param huart 指定的UART或者usart
 */
void Class_DR16::Init(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        UART_Manage_Object = &UART1_Manage_Object;
    }
    else if (huart->Instance == USART2)
    {
        UART_Manage_Object = &UART2_Manage_Object;
    }
    else if (huart->Instance == USART3)
    {
        UART_Manage_Object = &UART3_Manage_Object;
    }
    else if (huart->Instance == UART4)
    {
        UART_Manage_Object = &UART4_Manage_Object;
    }
    else if (huart->Instance == UART5)
    {
        UART_Manage_Object = &UART5_Manage_Object;
    }
    else if (huart->Instance == USART6)
    {
        UART_Manage_Object = &UART6_Manage_Object;
    }

}

/**
 * @brief UART通信接收回调函数
 *
 * @param Rx_Data 接收的数据
 * @param Length  长度
 */
void Class_DR16::UART_RxCpltCallback(uint8_t *Rx_Data, uint16_t Length)
{
    // 滑动窗口, 判断遥控器DR16是否在线
    Flag += 1;
    // 数据处理过程
    Original_Data_Process();
}

/**
 * @brief TIM定时器中断定期检测遥控器DR16是否存活
 *
 */
void Class_DR16::RTOS_100ms_Alive_Callback()
{
    // 判断该时间段内是否接收过遥控器DR16数据
    if (Flag == Pre_Flag)
    {
        // 遥控器DR16断开连接
        DR16_Status = DR16_Status_DISABLE;

        UART_Reinit(UART_Manage_Object->UART_Handler);
    }
    else
    {
        // 遥控器DR16保持连接
        DR16_Status = DR16_Status_ENABLE;
    }
    Pre_Flag = Flag;
}


void Class_DR16::Original_Data_Process()
{
    memcpy((void*)DR16_Original_Data, UART_Manage_Object->Rx_Buffer, 18);

    Now_UART_RX_Data.Channel_0 = ((uint16_t)DR16_Original_Data[0] | ((uint16_t)DR16_Original_Data[1] << 8)) & 0x07FF;
    Now_UART_RX_Data.Channel_1 = (((uint16_t)DR16_Original_Data[1] >> 3) | ((uint16_t)DR16_Original_Data[2] << 5)) & 0x07FF;
    Now_UART_RX_Data.Channel_2= (((uint16_t)DR16_Original_Data[2] >> 6) | ((uint16_t)DR16_Original_Data[3] << 2) | ((uint16_t)DR16_Original_Data[4] << 10)) & 0x07FF;
    Now_UART_RX_Data.Channel_3 = (((uint16_t)DR16_Original_Data[4] >> 1) | ((uint16_t)DR16_Original_Data[5] << 7)) & 0x07FF;



    Now_UART_RX_Data.Switch_2 = (DR16_Original_Data[5] >> 4) & 0x03;
    Now_UART_RX_Data.Switch_1 = (DR16_Original_Data[5]) & 0x03;

    Now_UART_RX_Data.Mouse_X = (int16_t)((uint16_t)DR16_Original_Data[6] | ((uint16_t)DR16_Original_Data[7] << 8));
    Now_UART_RX_Data.Mouse_Y = (int16_t)((uint16_t)DR16_Original_Data[8] | ((uint16_t)DR16_Original_Data[9] << 8));
    Now_UART_RX_Data.Mouse_Z = (int16_t)((uint16_t)DR16_Original_Data[10] | ((uint16_t)DR16_Original_Data[11] << 8));

    Now_UART_RX_Data.Mouse_Left_Key = DR16_Original_Data[12];
    Now_UART_RX_Data.Mouse_Right_Key = DR16_Original_Data[13];
    Now_UART_RX_Data.Keyboard_Key = (uint16_t)((uint16_t)DR16_Original_Data[14] | ((uint16_t)DR16_Original_Data[15] << 8));

    Now_UART_RX_Data.Channel_Yaw = ((uint16_t)DR16_Original_Data[16] | ((uint16_t)DR16_Original_Data[17] << 8)) & 0x07FF;
}
/**
 * @brief RTOS计算函数
 *
 */
void Class_DR16::RTOS_1ms_Calculate_Callback()
{
    if (this->Get_Status() == DR16_Status_ENABLE)
    {
        Struct_DR16_UART_Data local_now;
        __disable_irq();
        local_now = Now_UART_RX_Data;
        __enable_irq();

        // 摇杆信息
        Data.Right_X = (local_now.Channel_0 - Rocker_Offset) / Rocker_Num;
        Data.Right_Y = (local_now.Channel_1 - Rocker_Offset) / Rocker_Num;
        Data.Left_X = (local_now.Channel_2 - Rocker_Offset) / Rocker_Num;
        Data.Left_Y = (local_now.Channel_3 - Rocker_Offset) / Rocker_Num;

        // 鼠标信息
        Data.Mouse_X = local_now.Mouse_X / 32768.0f;
        Data.Mouse_Y = local_now.Mouse_Y / 32768.0f;
        Data.Mouse_Z = local_now.Mouse_Z / 32768.0f;

        // 左前轮信息
        Data.Yaw = (local_now.Channel_Yaw - Rocker_Offset) / Rocker_Num;

        //队里遥控器特殊处理
        if (Data.Yaw > 1) {Data.Yaw = 1;};
        if (Data.Yaw < -1) {Data.Yaw = -1;}

        // 判断拨码触发
        _Judge_Switch(&Data.Left_Switch, local_now.Switch_2, Pre_UART_Rx_Data.Switch_2);
        _Judge_Switch(&Data.Right_Switch, local_now.Switch_1, Pre_UART_Rx_Data.Switch_1);

        // 判断鼠标触发
        _Judge_Key(&Data.Mouse_Left_Key, local_now.Mouse_Left_Key, Pre_UART_Rx_Data.Mouse_Left_Key);
        _Judge_Key(&Data.Mouse_Right_Key, local_now.Mouse_Right_Key, Pre_UART_Rx_Data.Mouse_Right_Key);

        // 判断键盘触发
        for (int i = 0; i < 16; i++)
        {
            _Judge_Key(&Data.Keyboard_Key[i], ((local_now.Keyboard_Key) >> i) & 0x1, ((Pre_UART_Rx_Data.Keyboard_Key) >> i) & 0x1);
        }

        Pre_UART_Rx_Data = local_now;
    }
    else
    {
        memset(&Data,0,sizeof(Struct_DR16_Data));
    }
}


/**
 * @brief 判断拨动开关状态
 *
 */
void Class_DR16::_Judge_Switch(Enum_DR16_Switch_Status *Switch, uint8_t Status, uint8_t Pre_Status)
{
    // 带触发的判断
    switch (Pre_Status)
    {
    case (DR16_SWITCH_UP):
    {
        switch (Status)
        {
        case (DR16_SWITCH_UP):
        {
            *Switch = DR16_Switch_Status_UP;

            break;
        }
        case (DR16_SWITCH_DOWN):
        {
            *Switch = DR16_Switch_Status_TRIG_MIDDLE_DOWN;

            break;
        }
        case (DR16_SWITCH_MIDDLE):
        {
            *Switch = DR16_Switch_Status_TRIG_UP_MIDDLE;

            break;
        }
        default: break;
        }

        break;
    }
    case (DR16_SWITCH_DOWN):
    {
        switch (Status)
        {
        case (DR16_SWITCH_UP):
        {
            *Switch = DR16_Switch_Status_TRIG_MIDDLE_UP;

            break;
        }
        case (DR16_SWITCH_DOWN):
        {
            *Switch = DR16_Switch_Status_DOWN;

            break;
        }
        case (DR16_SWITCH_MIDDLE):
        {
            *Switch = DR16_Switch_Status_TRIG_DOWN_MIDDLE;

            break;
        }
        }

        break;
    }
    case (DR16_SWITCH_MIDDLE):
    {
        switch (Status)
        {
        case (DR16_SWITCH_UP):
        {
            *Switch = DR16_Switch_Status_TRIG_MIDDLE_UP;

            break;
        }
        case (DR16_SWITCH_DOWN):
        {
            *Switch = DR16_Switch_Status_TRIG_MIDDLE_DOWN;

            break;
        }
        case (DR16_SWITCH_MIDDLE):
        {
            *Switch = DR16_Switch_Status_MIDDLE;

            break;
        }
        }

        break;
    }
    }
}

/**
 * @brief 判断按键状态
 *
 */
void Class_DR16::_Judge_Key(Enum_DR16_Key_Status *Key, uint8_t Status, uint8_t Pre_Status)
{
    // 带触发的判断
    switch (Pre_Status)
    {
    case (DR16_KEY_FREE):
    {
        switch (Status)
        {
        case (DR16_KEY_FREE):
        {
            *Key = DR16_Key_Status_FREE;

            break;
        }
        case (DR16_KEY_PRESSED):
        {
            *Key = DR16_Key_Status_TRIG_FREE_TO_PRESSED;

            break;
        }
        }

        break;
    }
    case (DR16_KEY_PRESSED):
    {
        switch (Status)
        {
        case (DR16_KEY_FREE):
        {
            *Key = DR16_Key_Status_TRIG_PRESSED_TO_FREE;

            break;
        }
        case (DR16_KEY_PRESSED):
        {
            *Key = DR16_Key_Status_PRESSED;

            break;
        }
        default: break;
        }

        break;
    }
    }
}
