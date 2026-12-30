# CMake 工具链文件：ARM GCC（arm-none-eabi）交叉编译 STM32F1（Cortex-M3）
#
# 查找顺序：常见安装目录 -> 系统 PATH。
# 若找不到编译器，请先按 README.md 安装 ARM GCC 工具链，
# 并确认其 bin 目录已加入 PATH，然后重新运行 CMake。

set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR cortex-m3)
set(CMAKE_CROSSCOMPILING TRUE)

# 交叉编译时不要尝试“运行”编译测试程序（PC 上跑不了 MCU 程序）
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

# 常见的 ARM GCC 安装位置
# ⚠ 版本警示：15.x / 16.x 工具链捆绑的 newlib 以 ARM 模式编译，
#   Cortex-M（Thumb）代码调用任何 C 库函数都会链接失败
#   （"Unknown destination type (ARM/Thumb)"，已实测）。请用 14.2 / 13.x / 12.x。
set(_ARM_CANDIDATES
        "C:/Program Files (x86)/Arm GNU Toolchain arm-none-eabi/14.2 rel1/bin"
        "C:/Program Files/Arm/GnuArmEmbeddedToolchain/bin"
        "C:/Program Files (x86)/Arm/GnuArmEmbeddedToolchain/bin"
        "$ENV{LOCALAPPDATA}/Arm/GnuArmEmbeddedToolchain/bin"
)

find_program(ARM_NONE_EABI_GCC
        NAMES arm-none-eabi-gcc
        HINTS ${_ARM_CANDIDATES}
)
if(NOT ARM_NONE_EABI_GCC)
    message(FATAL_ERROR
            "未找到 arm-none-eabi-gcc！\n"
            "请先安装 ARM GCC 工具链（见 README.md 或运行 scripts/setup-toolchain.ps1），\n"
            "并确认其 bin 目录已加入 PATH，然后重新运行 CMake。"
    )
endif()

find_program(ARM_OBJCOPY_TOOL NAMES arm-none-eabi-objcopy HINTS ${_ARM_CANDIDATES})
find_program(ARM_SIZE_TOOL    NAMES arm-none-eabi-size   HINTS ${_ARM_CANDIDATES})
find_program(ARM_GDB_TOOL     NAMES arm-none-eabi-gdb    HINTS ${_ARM_CANDIDATES})

if(NOT ARM_OBJCOPY_TOOL OR NOT ARM_SIZE_TOOL OR NOT ARM_GDB_TOOL)
    message(FATAL_ERROR "ARM 工具链不完整（缺少 objcopy/size/gdb），请安装完整工具链。")
endif()

set(CMAKE_C_COMPILER   ${ARM_NONE_EABI_GCC})
set(CMAKE_ASM_COMPILER ${ARM_NONE_EABI_GCC})   # 启动文件 .s 也交给 GCC 驱动处理
set(CMAKE_OBJCOPY      ${ARM_OBJCOPY_TOOL})    # CMake 约定变量
set(ARM_SIZE_TOOL      ${ARM_SIZE_TOOL})
set(ARM_GDB_TOOL       ${ARM_GDB_TOOL})
