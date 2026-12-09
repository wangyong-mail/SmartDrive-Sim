cmake_minimum_required(VERSION 3.16)
project(SmartDrive_Sim LANGUAGES CXX)

# 可选：构建 Qt6 Widgets 图形界面（默认关闭，保证核心零第三方依赖、可独立编译）
option(ENABLE_QT_GUI "Build the Qt6 Widgets graphical interface" OFF)
# 可选：构建环境模块（Road/Lane/Scenario）的测试可执行程序（默认关闭）
option(ENABLE_ENV_TESTS "Build the environment module tests (tests_env)" OFF)
# 可选：构建 MOBIL 自测（tests/mobil_selftest.cpp，原先只能用 g++ 手工编译）
option(ENABLE_MOBIL_TEST "Build the MOBIL self test (tests/mobil_selftest.cpp)" OFF)
# 可选：构建 IDM 跟驰自测（tests/idm_selftest.cpp）
option(ENABLE_IDM_TEST "Build the IDM self test (tests/idm_selftest.cpp)" OFF)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if (MSVC)
    # /utf-8：源码与执行字符集均为 UTF-8，避免中文注释被按 GBK 误解析(C4819)
    add_compile_options(/W4 /permissive- /utf-8)
else ()
    add_compile_options(-Wall -Wextra -finput-charset=UTF-8 -fexec-charset=UTF-8)
endif ()

# ---- 核心静态库：仿真内核（src 下除控制台入口 main.cpp 外的全部实现）----
file(GLOB CORE_SOURCES CONFIGURE_DEPENDS "${CMAKE_SOURCE_DIR}/src/*.cpp")
list(REMOVE_ITEM CORE_SOURCES "${CMAKE_SOURCE_DIR}/src/main.cpp")

add_library(smartdrive_core STATIC ${CORE_SOURCES})
target_include_directories(smartdrive_core PUBLIC "${CMAKE_SOURCE_DIR}/include")

# ---- 控制台可执行程序（默认产物，零依赖）----
add_executable(SmartDriveSim src/main.cpp)
target_link_libraries(SmartDriveSim PRIVATE smartdrive_core)
# 让 Visual Studio 调试时工作目录为项目根，data/ 始终输出到项目内
set_target_properties(SmartDriveSim PROPERTIES
    VS_DEBUGGER_WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}")

# ---- 可选 Qt6 图形界面 ----
if (ENABLE_QT_GUI)
    find_package(Qt6 COMPONENTS Widgets REQUIRED)
    add_subdirectory(gui)
endif ()

# ---- 可选：环境模块测试（tests_env/）----
# 原先靠作者本机的 bash 脚本编译（脚本已移出仓库），改为标准 CMake 目标，任何机器都能跑：
#   cmake -S . -B build -DENABLE_ENV_TESTS=ON
#   cmake --build build --config Release
#   build\Release\env_tests_module.exe / env_tests_behavior.exe
if (ENABLE_ENV_TESTS)
    add_executable(env_tests_module tests_env/test_env_module.cpp)
    target_link_libraries(env_tests_module PRIVATE smartdrive_core)

    add_executable(env_tests_behavior tests_env/test_scenario_behavior.cpp)
    target_link_libraries(env_tests_behavior PRIVATE smartdrive_core)
endif ()

# ---- 可选：MOBIL 自测（tests/mobil_selftest.cpp）----
# 原先只能手工 g++ 编译，纳入 CMake 后本地与 CI 都能统一构建并跑
if (ENABLE_MOBIL_TEST)
    add_executable(mobil_selftest tests/mobil_selftest.cpp)
    target_link_libraries(mobil_selftest PRIVATE smartdrive_core)
endif ()

# ---- 可选：IDM 自测（tests/idm_selftest.cpp）----
# 公式边界 + 三种跟驰场景 + 驾驶风格对比 + 整链路仿真
if (ENABLE_IDM_TEST)
    add_executable(idm_selftest tests/idm_selftest.cpp)
    target_link_libraries(idm_selftest PRIVATE smartdrive_core)
endif ()
