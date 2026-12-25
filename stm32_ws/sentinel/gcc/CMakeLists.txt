cmake_minimum_required(VERSION 3.22)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Release")
endif()

set(CMAKE_PROJECT_NAME sentinel_fw)
include("${CMAKE_CURRENT_LIST_DIR}/toolchain.cmake")

set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)
enable_language(C CXX ASM)
project(${CMAKE_PROJECT_NAME})

set(SENT      "${CMAKE_CURRENT_LIST_DIR}/..")
set(WS        "${SENT}/..")
set(DSP_INC   "${WS}/legacy/ThirdParty/CMSIS-DSP/Include")
set(DSP_PRIV  "${WS}/legacy/ThirdParty/CMSIS-DSP/PrivateInclude")
set(DSP_SRC   "${WS}/legacy/ThirdParty/CMSIS-DSP/Source/MatrixFunctions")
set(FREERTOS  "${SENT}/Middlewares/Third_Party/FreeRTOS/Source")

add_executable(${CMAKE_PROJECT_NAME})

# 源文件清单以 Keil 工程为准（gcc/sources.cmake 由 .uvprojx 抽取）；
# 另补 GCC 专有的启动/系统调用/FreeRTOS 移植/CMSIS-DSP。
include("${CMAKE_CURRENT_LIST_DIR}/sources.cmake")

target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${SENTINEL_C_SOURCES}
    ${CMAKE_CURRENT_LIST_DIR}/port/port.c
    ${DSP_SRC}/arm_mat_add_f32.c
    ${DSP_SRC}/arm_mat_sub_f32.c
    ${DSP_SRC}/arm_mat_mult_f32.c
    ${DSP_SRC}/arm_mat_trans_f32.c
    ${DSP_SRC}/arm_mat_inverse_f32.c
    ${DSP_SRC}/arm_mat_init_f32.c
    ${CMAKE_CURRENT_LIST_DIR}/startup_stm32h723xx.s
    ${CMAKE_CURRENT_LIST_DIR}/syscalls.c
    ${CMAKE_CURRENT_LIST_DIR}/sysmem.c
)

target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${SENT}/Core/Inc
    ${SENT}/Drivers/STM32H7xx_HAL_Driver/Inc
    ${SENT}/Drivers/STM32H7xx_HAL_Driver/Inc/Legacy
    ${SENT}/Drivers/CMSIS/Device/ST/STM32H7xx/Include
    ${SENT}/Drivers/CMSIS/Include
    ${SENT}/Drivers/CMSIS/RTOS2/Include
    ${FREERTOS}/include
    ${FREERTOS}/CMSIS_RTOS_V2
    ${CMAKE_CURRENT_LIST_DIR}/port
    ${SENT}/User/APP
    ${SENT}/User/APP_Support
    ${SENT}/User/APP_Support/common
    ${SENT}/User/APP_Support/mode
    ${SENT}/User/APP_Support/gimbal
    ${SENT}/User/APP_Support/chassis
    ${SENT}/User/APP_Support/shoot
    ${SENT}/User/APP_Support/power_control
    ${SENT}/User/BSP
    ${SENT}/User/Devices
    ${SENT}/User/Algorithm
    ${SENT}/User/Algorithm/Include
    ${SENT}/User/Communication/core
    ${SENT}/User/Communication/channel/gimbal
    ${SENT}/User/Communication/channel/camera
    ${SENT}/User/Communication/channel/time_sync
    ${SENT}/User/Communication/example/device
    ${SENT}/User/Communication/example/shared
    ${SENT}/User/Communication/legacy
    ${SENT}/USB_DEVICE/App
    ${SENT}/USB_DEVICE/Target
    ${SENT}/Middlewares/ST/STM32_USB_Device_Library/Core/Inc
    ${SENT}/Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc
    ${DSP_INC}
    ${DSP_PRIV}
)

target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    STM32H723xx
    USE_HAL_DRIVER
    ARM_MATH_CM7
    ARM_MATH_MATRIX_CHECK
    ARM_MATH_ROUNDING
)
