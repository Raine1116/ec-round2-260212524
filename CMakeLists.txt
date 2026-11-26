cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
# 任务书 2.2 要求 C17（CMAKE_C_STANDARD 17）：GCC 对 C17 支持完整，
# 而 Keil 默认配置对 C17/C23 的高阶特性支持有限，这也是本考核强制用 CMake 的原因之一。
set(CMAKE_C_STANDARD 17)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME MIN)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    Core/Src/app_joint.c
    Core/Src/app_profile.c
    Core/Src/app_motion.c    # 关节标定表 + 角度/脉宽映射（T1 / T3）
    Core/Src/mpu6050.c      # MPU6050/MPU6500 兼容驱动（T4）
    Core/Src/protocol.c     # 上位机协议 V1.0 编解码（T5a / T5b 共用）
    Core/Src/app_reporter.c # 状态上报调度：40Hz 定长帧、缓冲满丢最旧、不阻塞（T5a）
    Core/Src/bsp_usb_cdc.c  # USB CDC 发送接口（USB 使能前是占位实现）
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    Core/Inc
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
    m          # Newlib 的数学库：atan2f 在里面
)
