# SmartDrive-Sim 智能汽车行为决策仿真系统

[![CI](https://github.com/wangyong-mail/SmartDrive-Sim/actions/workflows/ci.yml/badge.svg)](https://github.com/wangyong-mail/SmartDrive-Sim/actions/workflows/ci.yml)
[![Release](https://github.com/wangyong-mail/SmartDrive-Sim/actions/workflows/release.yml/badge.svg)](https://github.com/wangyong-mail/SmartDrive-Sim/actions/workflows/release.yml)

> 数据结构与算法综合实验 · 综合型题目 19：**智能体行为模拟——智能汽车**
> 设计单一智能车的行为决策规则与道路环境，实现**跟驰（IDM）**与**换道（MOBIL）**行为的模拟。

> 欢迎借鉴修改，唯一需要的是多多少少声明一下来源。谢谢！
## 一、项目简介

本项目用 **C++17** 从零实现一个微观交通仿真：在多车道直道上，唯一的智能车（ego）根据周围车辆，自主完成**跟驰**（保持安全间距、加减速）与**换道**（安全间隙 + 激励判断），并通过控制台输出运行状态、导出完整轨迹 CSV。

- 纵向跟驰模型：**IDM（Intelligent Driver Model）**
- 换道模型：骨架内置间隙接受基线，目标升级为 **MOBIL**
- 渲染：内核通过抽象 `IView` 接口输出；先有 `ConsoleView`，图形界面采用 **Qt6 Widgets**（独立可选目标）
- 仿真内核零第三方依赖，仅用标准库（STL）；Qt 界面仅在显式开启时才需要 Qt，Visual Studio / MinGW 均可编译

## 二、目录结构

```
SmartDrive-Sim/
├── include/          # 内核头文件（接口契约）
├── src/              # 内核实现 + 控制台入口 main.cpp
├── gui/              # Qt6 图形界面（MainWindow/RoadView/ControlPanel）
├── tests/            # 单元测试
├── data/             # 轨迹 CSV 输出
├── docs/             # 文档（Git流程/环境/架构/分工/CMake/建议记录/任务书/参考资料）
├── CMakeLists.txt
└── README.md
```

## 三、快速开始

### 控制台版本（默认，零依赖）

```powershell
# 1. 克隆
git clone https://github.com/wangyong-mail/SmartDrive-Sim.git
cd SmartDrive-Sim

# 2. 生成并编译（VS2022）
cmake -S . -B build -G "Visual Studio 17 2022" -A x64
cmake --build build --config Release

# 3. 运行（在项目根目录执行，CSV 输出到 data/）
.\build\Release\SmartDriveSim.exe
```

### 命令行参数（报告出图用）

```powershell
.\build\Release\SmartDriveSim.exe --help

# 默认：强制换道场景 + 120 s + 每 6 s 一辆到达车
.\build\Release\SmartDriveSim.exe

# 高密度数据（报告画速度/间距/加速度曲线、换道对比用）
.\build\Release\SmartDriveSim.exe --scenario dense --arrival-interval 2 --out build\traj_dense.csv
```

| 参数 | 说明 | 默认 |
|---|---|---|
| `--scenario <名称\|序号>` | `dense` 连续超车 / `free` 自由流 / `follow` 跟驰 / `forced` 强制换道 / `abort` 初始间隙不足，或 `0..4` | `forced` |
| `--duration <秒>` | 仿真时长 | `120` |
| `--arrival-interval <秒>` | 车辆到达间隔，`0` 表示关闭到达事件 | `6` |
| `--out <路径>` | 轨迹 CSV 输出路径 | `data/trajectory.csv` |


### Qt 图形界面版本（可选）

```powershell
# 需先安装 Qt6（见 docs/01），通过 CMAKE_PREFIX_PATH 指向 Qt 套件并开启开关
cmake -S . -B build-qt -G "Visual Studio 17 2022" -A x64 `
      -DENABLE_QT_GUI=ON `
      -DCMAKE_PREFIX_PATH="D:\Qt\6.8.3\msvc2022_64"
cmake --build build-qt --config Release
.\build-qt\gui\Release\SmartDriveSimQt.exe
```

界面布局：左侧为运行控制、IDM/MOBIL 调参框、车辆实时数据表与结果统计，右侧主区域用 `QPainter` 绘制车道与车辆（智能车 ego 高亮）。

## 四、文档导航（新人必读，按顺序）

1. [Git 协作标准流程](docs/00_Git协作标准流程.md)
2. [开发环境搭建](docs/01_开发环境搭建.md)
3. [系统架构与接口契约](docs/02_架构与接口契约.md)
4. [分工与排期](docs/03_分工与排期.md)
5. [CMake 构建说明](docs/04_CMake构建说明.md)
6. [建议与变更记录](docs/05_建议与变更记录.md)
7. 个人任务书：`docs/tasks/` 下按角色查阅
8. [参考资料](docs/参考资料.md)
