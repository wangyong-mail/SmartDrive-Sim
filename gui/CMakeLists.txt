# Qt6 Widgets 图形界面可执行程序（仅在 ENABLE_QT_GUI=ON 时纳入）
# 打开 Qt 的 MOC / RCC / UIC 自动化处理
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)
set(CMAKE_AUTOUIC ON)

set(GUI_SOURCES
    Art.qrc
    main.cpp
    MainWindow.cpp
    RoadView.cpp
    ControlPanel.cpp
    Theme.cpp)

add_executable(SmartDriveSimQt ${GUI_SOURCES})
target_link_libraries(SmartDriveSimQt PRIVATE smartdrive_core Qt6::Widgets)
set_target_properties(SmartDriveSimQt PROPERTIES
    VS_DEBUGGER_WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}")

# Windows 下 GUI 程序不额外弹出控制台黑窗
set_target_properties(SmartDriveSimQt PROPERTIES WIN32_EXECUTABLE ON)
