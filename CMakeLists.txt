cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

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

# Setup compiler settings
# 任务书 2.2 要求 C17（CMAKE_C_STANDARD 17）：GCC 对 C17 支持完整，
# 而 Keil 默认配置对 C17/C23 的高阶特性支持有限，这也是本考核强制用 CMake 的原因之一。
# 注意：这三行必须写在 project() 之后 —— 写在前面会让 CMake 在
# 探测编译器时就用上 -std=gnu17，干净目录配置会直接失败
# （报 "requires the language dialect C17 ... GNU does not support this"）。
set(CMAKE_C_STANDARD 17)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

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
# A1 运动学逆解是纯数学模块（sqrtf / acosf / atan2f），Debug 预设的 -Og 会把这段
# 浮点代码展开得很大。它对时序不敏感（只在开机自检和后续上位机目标角时调用，不在
# 200Hz 插补中断里），所以单独用 -Os 压体积，避免 Debug 预设顶到 64KB 上限。
set_source_files_properties(Core/Src/app_kinematics.c PROPERTIES COMPILE_OPTIONS "-Os")

target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    Core/Src/app_joint.c      # 关节标定表 + 角度/脉宽映射（T1 / T3）
    Core/Src/app_profile.c    # 速度曲线：阶跃 / 梯形 / S 曲线（T2）
    Core/Src/app_motion.c     # 四轴联动插补：共用归一化进度，同起同停（T2）
    Core/Src/mpu6050.c        # MPU6050/MPU6500 兼容驱动 + 重力向量投影法（T4）
    Core/Src/protocol.c       # 上位机协议 V1.0 编解码（T5a / T5b 共用）
    Core/Src/app_reporter.c   # 状态上报调度：40Hz 定长帧、缓冲满丢最旧、不阻塞（T5a）
    Core/Src/bsp_usb_cdc.c    # USB CDC 收发（发送暂存区 + 接收环形缓冲）（T5a）
    Core/Src/app_link.c       # 链路层：收帧 / 命令分发 / 超时判定（T5a）
    Core/Src/app_kinematics.c # 运动学逆解：可达性 / 奇异 / 关节越限判定（A1）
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

# 任务书 2.2：Release 用 -O2，Debug 用 -Og。
# CubeMX 生成的 cmake/gcc-arm-none-eabi.cmake 按规定不能手改（它给的是 -O0 -g3 / -Os），
# 所以在这里按构建类型追加最优化选项 —— GCC 后者覆盖前者，正好达到任务书要求。
# 副作用：Debug 从 -O0 换到 -Og 后体积明显变小，64KB 的 Flash 余量更从容。
target_compile_options(${CMAKE_PROJECT_NAME} PRIVATE
    $<$<CONFIG:Debug>:-Og>
    $<$<CONFIG:Release>:-O2>
)

# 任务书 2.2：打开 -Wall -Wextra，并鼓励处理到零警告
target_compile_options(${CMAKE_PROJECT_NAME} PRIVATE
    $<$<COMPILE_LANGUAGE:C>:-Wall>
    $<$<COMPILE_LANGUAGE:C>:-Wextra>
)

# ST 自动生成的外设/USB 文件里有若干未使用参数（ST 官方代码风格），
# 这里只对这几个文件关掉这一类警告，保证整个工程构建输出零警告，
# 同时不放弃对自己写的代码做 -Wall -Wextra 检查。
set_source_files_properties(
    USB_DEVICE/App/usbd_cdc_if.c
    USB_DEVICE/Target/usbd_conf.c
    PROPERTIES COMPILE_OPTIONS "-Wno-unused-parameter"
)
