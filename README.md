# Slvie

## 26赛季麦腿demo


## 功能概览

- **底盘：** 麦克纳姆轮速度解算和电机控制，并包含轮腿关节电机接口、模式选择及功率管理相关模块。
- **云台：** Yaw、Pitch的电机和 IMU 抽象；包含角度/速度控制、限位状态及扫描模式相关实现。
- **发射机构：** 拨弹盘和摩擦轮控制、热量限速与卡弹状态机相关实现。
- **输入与通信：** DR16 遥控器接收、FDCAN 电机/IMU通信、UART 及 USB CDC 调试接口；裁判系统驱动代码也包含在仓库中。
- **控制基础设施：** PID、LQR、滤波器、有限状态机、斜坡规划、定时器、采样队列和调试绘图工具.



## 架构

```text
Core / STM32CubeMX + STM32 HAL
              │
              ▼
Task 集成层：初始化、外设回调路由、主循环
              │
              ▼
CLASS_ROBOT：输入处理、模式管理、整车控制协调
       ┌──────┼────────┐
       ▼      ▼        ▼
    Chassis  Gimbal   Booster
       └──────┼────────┘
              ▼
  外部设备抽象：DR16、DJI/DM 电机、IMU、裁判系统等
              │
              ▼
  BSP：FDCAN、UART、TIM、SPI、ADC、USB、GPIO 等
              │
              ▼
       STM32H723 硬件
```

### 目录职责

| 路径 | 职责 |
| --- | --- |
| `Core/`、`USB_DEVICE/`、`Drivers/`、`Middlewares/` | CubeMX 生成的 MCU 初始化、HAL/CMSIS、USB 与第三方组件 |
| `Development_Layer/BSP_Driver/` | 对 HAL 外设的项目级封装，例如 FDCAN、UART、TIM、SPI、ADC 和 USB |
| `Development_Layer/External_Device/` | 遥控器、电机、IMU、裁判系统、电源管理等外部设备协议与驱动 |
| `Development_Layer/Function_Class/` | 机器人对象、FSM、采样队列、斜坡和定时器等公共组件 |
| `Development_Layer/Robot_Control/` | 底盘、云台、发射机构、控制器和滤波器 |
| `Development_Layer/Task/` | 启动初始化、硬件回调分发和主循环入口 |
| `Development_Layer/User_Debug/` | 串口与 USB CDC 调试/绘图工具 |
| `cmake/`、`CMakeLists.txt`、`CMakePresets.json` | CMake 交叉编译配置；`MDK-ARM/` 中另有 Keil 工程文件 |
| `H7_Board.ioc` | STM32CubeMX 外设、时钟和引脚配置 |

