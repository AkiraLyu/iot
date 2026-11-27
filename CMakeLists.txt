# 智能路灯边缘控制器 CMake 构建脚本（兼容树莓派 Debian 及桌面 Linux 发行版）
cmake_minimum_required(VERSION 3.16)

project(iot
    VERSION 1.0.0
    DESCRIPTION "Smart Streetlight Edge Controller for Embedded Linux"
    LANGUAGES C CXX
)

# 导出 compile_commands.json 供 clangd / IDE 索引使用
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# 核心业务层严格遵循无 GNU 扩展的 ISO C11 标准
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

# OpenCV 4/5 桥接层启用标准 ISO C++17
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(IOT_BUILD_TESTS "Build unit and integration tests" ON)

# 公共严格告警编译选项（将所有警告视为编译错误）
set(IOT_COMMON_WARNINGS
    -Wall
    -Wextra
    -Wpedantic
    -Werror
    -Wshadow
    -Wformat=2
    -Wundef
    -fno-common
)

# C 语言专属函数原型严格检查选项
set(IOT_C_WARNINGS
    ${IOT_COMMON_WARNINGS}
    -Wstrict-prototypes
    -Wmissing-prototypes
)

find_package(Threads REQUIRED)
find_package(OpenCV REQUIRED)

# 仅按需链接最小必要的 OpenCV 子模块，减少嵌入式目标体积与启动加载开销
set(IOT_OPENCV_LIBS
    opencv_core
    opencv_imgproc
    opencv_videoio
    opencv_imgcodecs
)
# OpenCV 5 将轮廓计算与外接框独立至 opencv_geometry 模块，按目标存在性自适应追加
if(TARGET opencv_geometry)
    list(APPEND IOT_OPENCV_LIBS opencv_geometry)
endif()

find_path(CJSON_INCLUDE_DIR
    NAMES cjson/cJSON.h cJSON.h
)
find_library(CJSON_LIBRARY
    NAMES cjson
)
if(NOT CJSON_INCLUDE_DIR OR NOT CJSON_LIBRARY)
    message(FATAL_ERROR "cJSON library and headers are required but were not found.")
endif()

find_library(MATH_LIBRARY m)

# 纯 C11 核心静态库：包含上下文同步、调光编码、JSON 原子存储、日志、串口通信与遥测统计
add_library(iot_core STATIC
    src/app_context.c
    src/coder.c
    src/json_parser.c
    src/log.c
    src/serial_port.c
    src/telemetry.c
)
target_include_directories(iot_core
    PUBLIC
        ${PROJECT_SOURCE_DIR}/include
    PRIVATE
        ${CJSON_INCLUDE_DIR}
)
target_compile_options(iot_core PRIVATE ${IOT_C_WARNINGS})
target_link_libraries(iot_core
    PUBLIC
        Threads::Threads
    PRIVATE
        ${CJSON_LIBRARY}
        $<$<BOOL:${MATH_LIBRARY}>:${MATH_LIBRARY}>
)

# OpenCV 视觉检测静态库：将 C++ 依赖完全封装在单一编译单元内
add_library(iot_vision STATIC
    src/camera.cpp
)
target_include_directories(iot_vision
    PUBLIC
        ${PROJECT_SOURCE_DIR}/include
)
target_include_directories(iot_vision SYSTEM
    PRIVATE
        ${OpenCV_INCLUDE_DIRS}
)
target_compile_options(iot_vision PRIVATE ${IOT_COMMON_WARNINGS})
target_link_libraries(iot_vision
    PUBLIC
        iot_core
    PRIVATE
        ${IOT_OPENCV_LIBS}
)

# 边缘控制器主守护进程可执行文件
add_executable(iot
    src/main.c
)
target_compile_options(iot PRIVATE ${IOT_C_WARNINGS})
target_link_libraries(iot PRIVATE iot_core iot_vision)

# 单元与集成测试套件（通过 CTest 统一管理）
if(IOT_BUILD_TESTS)
    enable_testing()

    add_executable(test_coder test/test_coder.c)
    target_compile_options(test_coder PRIVATE ${IOT_C_WARNINGS})
    target_link_libraries(test_coder PRIVATE iot_core $<$<BOOL:${MATH_LIBRARY}>:${MATH_LIBRARY}>)
    add_test(NAME test_coder COMMAND test_coder)

    add_executable(test_json test/test_json.c)
    target_compile_options(test_json PRIVATE ${IOT_C_WARNINGS})
    target_link_libraries(test_json PRIVATE iot_core)
    add_test(NAME test_json COMMAND test_json)

    add_executable(test_system test/test_system.c)
    target_compile_options(test_system PRIVATE ${IOT_C_WARNINGS})
    target_link_libraries(test_system PRIVATE iot_core)
    add_test(NAME test_system COMMAND test_system)

    add_executable(test_camera test/test_camera.cpp)
    target_compile_options(test_camera PRIVATE ${IOT_COMMON_WARNINGS})
    target_link_libraries(test_camera PRIVATE iot_vision iot_core)
    add_test(NAME test_camera COMMAND test_camera ${PROJECT_SOURCE_DIR}/test/road.jpg)
endif()
