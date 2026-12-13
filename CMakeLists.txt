cmake_minimum_required(VERSION 3.16)
project(SmartDrive_Sim LANGUAGES CXX)

# 可选：构建 Qt6 Widgets 图形界面（默认关闭，保证核心零第三方依赖、可独立编译）
option(ENABLE_QT_GUI "Build the Qt6 Widgets graphical interface" OFF)
# 可选：构建环境模块（Road/Lane/Scenario）的测试可执行程序（默认关闭）
option(ENABLE_ENV_TESTS "Build the environment module tests (tests_env)" OFF)
# 可选：构建 MOBIL 自测（tests/mobil_selftest.cpp，原先只能用 g++ 手工编译）
option(ENABLE_MOBIL_TEST "Build the MOBIL self test (tests/mobil_selftest.cpp)" OFF)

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

# ---- 单元测试（零第三方依赖，assert 风格）----
enable_testing()
add_executable(smartdrive_tests tests/test_main.cpp)
target_link_libraries(smartdrive_tests PRIVATE smartdrive_core)
add_test(NAME smartdrive_tests COMMAND smartdrive_tests)

# 每次测试在构建目录重新生成轨迹。
add_executable(smartdrive_csvcheck tests/validate_csv.cpp)
add_executable(smartdrive_audit tests/audit_trajectory.cpp)
function(trajectory_case name)
    set(csv "${CMAKE_CURRENT_BINARY_DIR}/${name}.csv")
    add_test(NAME generate_${name} COMMAND SmartDriveSim ${ARGN} --out "${csv}")
    set_tests_properties(generate_${name} PROPERTIES FIXTURES_SETUP ${name} ENVIRONMENT "SMARTDRIVE_NO_PAUSE=1")
    add_test(NAME ${name}_csv COMMAND smartdrive_csvcheck "${csv}")
    add_test(NAME ${name}_audit COMMAND smartdrive_audit "${csv}")
    set_tests_properties(${name}_csv ${name}_audit PROPERTIES FIXTURES_REQUIRED ${name})
endfunction()
trajectory_case(smartdrive)
trajectory_case(dense --scenario dense --arrival-interval 2)
trajectory_case(congested --scenario dense --arrival-interval 0.5)
trajectory_case(multi --multi-agent --scenario dense --arrival-interval 2)

add_test(NAME reject_short COMMAND SmartDriveSim --duration 0.1 --out invalid.csv)
add_test(NAME reject_directory COMMAND SmartDriveSim --out .)
add_test(NAME reject_number COMMAND SmartDriveSim --duration nan --out invalid-number.csv)
set_tests_properties(reject_short reject_directory reject_number PROPERTIES WILL_FAIL TRUE ENVIRONMENT "SMARTDRIVE_NO_PAUSE=1")

# 反例由版本库提供，校验器应返回数据错误，不能因文件缺失而误判成功。
foreach(sample jump overlap)
    configure_file("tests/${sample}.csv" "${sample}.csv" COPYONLY)
    foreach(checker smartdrive_csvcheck smartdrive_audit)
        add_test(NAME reject_${sample}_${checker} COMMAND ${checker} "${CMAKE_CURRENT_BINARY_DIR}/${sample}.csv")
        set_tests_properties(reject_${sample}_${checker} PROPERTIES WILL_FAIL TRUE)
    endforeach()
endforeach()

# ---- 长时程集成回归：5 个场景 + 到达事件各跑 120 s，逐帧检查系统级不变量 ----
add_executable(smartdrive_integration tests/integration_long_run.cpp)
target_link_libraries(smartdrive_integration PRIVATE smartdrive_core)
add_test(NAME smartdrive_integration COMMAND smartdrive_integration)

# ---- 可选 Qt6 图形界面 ----
if (ENABLE_QT_GUI)
    find_package(Qt6 COMPONENTS Widgets REQUIRED)
    add_subdirectory(gui)
    add_test(NAME gui_session COMMAND SmartDriveSimQt --selftest)
    set_tests_properties(gui_session PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=offscreen" TIMEOUT 60)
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

    # 纳入 ctest：验证“一键运行全部测试”的验收项，不必逐个敲 exe
    add_test(NAME env_tests_module COMMAND env_tests_module)
    add_test(NAME env_tests_behavior COMMAND env_tests_behavior)
endif ()

# ---- 可选：MOBIL 自测（tests/mobil_selftest.cpp）----
# 原先只能手工 g++ 编译，纳入 CMake 后本地与 CI 都能统一构建并跑
if (ENABLE_MOBIL_TEST)
    add_executable(mobil_selftest tests/mobil_selftest.cpp)
    target_link_libraries(mobil_selftest PRIVATE smartdrive_core)
    add_test(NAME mobil_selftest COMMAND mobil_selftest)
endif ()
