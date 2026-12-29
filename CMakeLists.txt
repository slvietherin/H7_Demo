cmake_minimum_required(VERSION 3.22)

# Setup compiler standards
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Cross-compilation setting (compiler paths are provided by CLion STM32 Toolchain)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

# Set the project name
set(CMAKE_PROJECT_NAME H7_Demo)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# 声明为嵌入式裸机交叉编译（防止 CMake 当成 Windows 程序并生成 .exe）
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

# 可选：同时指定输出后缀为 .elf
set(CMAKE_EXECUTABLE_SUFFIX ".elf")

# Core project settings (must call project() only once)
project(${CMAKE_PROJECT_NAME} C CXX ASM)




# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()
message(STATUS "Build type: ${CMAKE_BUILD_TYPE}")

if("${CMAKE_BUILD_TYPE}" STREQUAL "Release")
    add_compile_options(-Ofast)
elseif("${CMAKE_BUILD_TYPE}" STREQUAL "RelWithDebInfo")
    add_compile_options(-Ofast -g)
elseif("${CMAKE_BUILD_TYPE}" STREQUAL "MinSizeRel")
    add_compile_options(-Os)
else()
    add_compile_options(-Ofast -g)
endif()

# ========== STM32H7 (Cortex-M7) 硬件浮点配置 ==========
add_compile_definitions(
        ARM_MATH_CM7          # M7内核
        __ARM_FP=14           # 标识FPv5-D16浮点单元
        STM32H723xx
        __PROGRAM_START       # Suppress CMSIS default startup to fix local type error in cmsis_gcc.h
)

add_compile_options(
        -mcpu=cortex-m7
        -mfpu=fpv5-d16
        -mfloat-abi=hard
        -mthumb
)

add_link_options(
        -mcpu=cortex-m7
        -mthumb
        -mfloat-abi=hard
        -mfpu=fpv5-d16
        -T ${CMAKE_CURRENT_SOURCE_DIR}/STM32H723XG_FLASH.ld
        -Wl,-Map=H7_Demo.map,--gc-sections
)


# 用户源文件收集
file(GLOB_RECURSE SOURCES_USERS
        "${CMAKE_CURRENT_SOURCE_DIR}/Development_Layer/*.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/Development_Layer/*.c"
        "${CMAKE_CURRENT_SOURCE_DIR}/Development_Layer/*.h"
        "${CMAKE_CURRENT_SOURCE_DIR}/Development_Layer/*.hpp"
)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME}
        ${SOURCES_USERS}
)

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)


set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES SUFFIX ".elf")



# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
        # Add user defined library search paths
)

# Add DSP library search path
link_directories(${CMAKE_CURRENT_SOURCE_DIR}/Drivers/CMSIS/DSP/Lib/GCC)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
        Development_Layer/Function_Class/Class_Robot
        Development_Layer/Function_Class/Class_Sampling
        Development_Layer/Function_Class/Class_FSM
        Development_Layer/Function_Class/Class_Slope
        Development_Layer/Function_Class/Class_Timer
        Development_Layer/BSP_Driver/DC_Source
        Development_Layer/BSP_Driver/FDCAN
        Development_Layer/BSP_Driver/UART
        Development_Layer/BSP_Driver/Math
        Development_Layer/BSP_Driver/ADC
        Development_Layer/BSP_Driver/SPI
        Development_Layer/BSP_Driver/TIM
        Development_Layer/BSP_Driver/LED_and_BUZZER
        Development_Layer/External_Device/DR16
        Development_Layer/External_Device/Motor/Motor_DJI
        Development_Layer/External_Device/Motor/Motor_DM
        Development_Layer/External_Device/IMU
        Development_Layer/External_Device/Power_Manage
        Development_Layer/External_Device/Fire_Manage
        Development_Layer/External_Device/Referee
        Development_Layer/External_Device/Omega
        Development_Layer/Robot_Control/Booster
        Development_Layer/Robot_Control/Chassis
        Development_Layer/Robot_Control/Controller
        Development_Layer/Robot_Control/Filter
        Development_Layer/Robot_Control/Gimbal
        Development_Layer/Robot_Control/Mode_Tree
        Development_Layer/Task/CallBack_Task
        Development_Layer/Task/RTOS_Task
        Development_Layer/User_Debug/Debug_Config
        Development_Layer/User_Debug/USB_CDC_Debug
        Development_Layer/User_Debug/Serial_Debug
        Development_Layer/BSP_Driver/USB
        Development_Layer/External_Device/PC_Driver
)

# Force Drivers/CMSIS/DSP/Include to be first to override Middlewares version
target_include_directories(${CMAKE_PROJECT_NAME} BEFORE PRIVATE
        Drivers/CMSIS/DSP/Include
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
        # Add user defined symbols
)

target_link_options(${CMAKE_PROJECT_NAME} PRIVATE -u _printf_float)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
        stm32cubemx
        ${CMAKE_CURRENT_SOURCE_DIR}/Drivers/CMSIS/DSP/Lib/GCC/libarm_cortexM7lfdp_math.a
)
