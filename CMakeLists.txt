cmake_minimum_required(VERSION 3.16)

# 工具链文件：若未通过预设/命令行指定，默认使用本项目的 ARM GCC 交叉编译工具链
if(NOT CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE "${CMAKE_CURRENT_SOURCE_DIR}/cmake/arm-none-eabi-toolchain.cmake")
endif()

project(AHUAML_RocketSystem
        VERSION 3.0.0
        DESCRIPTION "AHUAML 火箭飞控固件（STM32F103C8T6，STM32F10x 标准外设库）"
        LANGUAGES C ASM)

set(FIRMWARE_NAME firmware)

# SPL 外设库源文件：全部参与编译，未用到的段在链接期由 --gc-sections 回收
#（与 Keil 工程「全编译、链接期裁剪」的做法一致）
file(GLOB LIB_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/Library/*.c")

# 说明：CMSIS 1.30 的 core_cm3.c 不参与编译。它内部的 __STREXB/__STREXH 用
# ARMCC 风格的硬编码寄存器内联汇编（strexb r0,r0,[r1]），GCC 汇编器会拒绝
# （"registers may not be the same"）；而工程里没有任何代码调用 core_cm3.c 的
# 函数（链接测试已证实），故移除是安全的。头文件 core_cm3.h 仍经 stm32f10x.h
# 正常包含，不受影响。
# User/syscalls.c 提供裸机系统调用桩（详见该文件头注释），替代会刷
# "not implemented" 警告的 --specs=nosys.specs。
add_executable(${FIRMWARE_NAME}
        User/main.c
        User/syscalls.c
        User/stm32f10x_it.c
        Start/system_stm32f10x.c
        Start/startup_stm32f10x_md.s
        ${LIB_SOURCES}
)

# 固件输出文件名：firmware.elf（OpenOCD/objcopy 等嵌入式工具的通用约定）
set_target_properties(${FIRMWARE_NAME} PROPERTIES SUFFIX ".elf")

# 器件选择：STM32F103C8T6 属中等容量（STM32F10X_MD）；启用标准外设库
#（Keil 工程只在 uvprojx 里定义了 USE_STDPERIPH_DRIVER，这里按 SPL 头文件的
#  Tip 建议把器件宏也显式交给编译器，避免依赖 IDE 的隐式定义）
target_compile_definitions(${FIRMWARE_NAME} PRIVATE
        STM32F10X_MD
        USE_STDPERIPH_DRIVER
)

# 头文件路径（与 Keil 的 .\Start;.\User;.\Library 一致）
target_include_directories(${FIRMWARE_NAME} PRIVATE
        Start
        User
        Library
)

# 数学库：main.c 用到 atan2/sqrt/sinf/cosf/sqrtf（MPU6050 校准 + 姿态解算）。
# GCC 的数学函数在 libm 里，需显式链接（Keil 的 C 库默认已含）。
target_link_libraries(${FIRMWARE_NAME} PRIVATE m)

# 通用编译选项（同样作用于 ASM 启动文件）
target_compile_options(${FIRMWARE_NAME} PRIVATE
        -mcpu=cortex-m3
        -mthumb
        -Wall
        -Wextra
        -ffunction-sections
        -fdata-sections
)

# 按构建类型的优化选项
target_compile_options(${FIRMWARE_NAME} PRIVATE
        $<$<CONFIG:Debug>:-Og>
        $<$<CONFIG:Debug>:-g3>
        $<$<CONFIG:Release>:-Os>
        $<$<CONFIG:Release>:-g>
)

# 链接选项：链接脚本 + 垃圾段回收 + map 文件 + newlib-nano 精简版
# 注：main.c 用 sprintf("%.2f") 在 OLED 上显示浮点数（加速度/高度等），
#     newlib-nano 默认不含浮点 printf，必须 -u _printf_float 把它拉进来，
#     否则 %.2f 会输出错误。固件实测约 36.5KB（text+data），仍远小于 64KB Flash。
#
# ⚠ 链接命令必须带 -mcpu/-mthumb（与编译选项一致），否则启动即 HardFault：
#   本工具链的 newlib 按 multilib 分发——顶层 lib\gcc\...\14.2.1\libg_nano.a
#   是 ARM 模式版本，Thumb 版在 thumb\v7-m\nofp\ 子目录里。链接驱动按 -m 标志
#   选 multilib：链接命令缺 -mthumb 时会选中顶层 ARM 库，且 ld 因 ELF 不记录
#   ISA 模式而误以为整个镜像是 ARM 模式，不给 Thumb→ARM 调用生成跳板，
#   运行时 Cortex-M 把 ARM 指令当 Thumb 解码，在 main() 之前的
#   __libc_init_array 里立即 HardFault（实测 CFSR=0x00008200 总线错误）。
target_link_options(${FIRMWARE_NAME} PRIVATE
        -mcpu=cortex-m3
        -mthumb
        -T${CMAKE_CURRENT_SOURCE_DIR}/STM32F103C8T6.ld
        -Wl,--gc-sections
        -Wl,-Map=${CMAKE_BINARY_DIR}/${FIRMWARE_NAME}.map
        -Wl,--no-warn-rwx-segments
        -Wl,-u,_printf_float
        --specs=nano.specs
)

# 构建完成后：生成 .hex / .bin，并打印固件体积
add_custom_command(TARGET ${FIRMWARE_NAME} POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O ihex
                "$<TARGET_FILE:${FIRMWARE_NAME}>"
                "$<TARGET_FILE_DIR:${FIRMWARE_NAME}>/${FIRMWARE_NAME}.hex"
        COMMAND ${CMAKE_OBJCOPY} -O binary
                "$<TARGET_FILE:${FIRMWARE_NAME}>"
                "$<TARGET_FILE_DIR:${FIRMWARE_NAME}>/${FIRMWARE_NAME}.bin"
        COMMAND ${ARM_SIZE_TOOL} "$<TARGET_FILE:${FIRMWARE_NAME}>"
        VERBATIM
)
