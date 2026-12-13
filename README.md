# SmartDrive-Sim 智能汽车行为决策仿真系统

[![CI](https://github.com/wangyong-mail/SmartDrive-Sim/actions/workflows/ci.yml/badge.svg)](https://github.com/wangyong-mail/SmartDrive-Sim/actions/workflows/ci.yml)
[![Release](https://github.com/wangyong-mail/SmartDrive-Sim/actions/workflows/release.yml/badge.svg)](https://github.com/wangyong-mail/SmartDrive-Sim/actions/workflows/release.yml)

> 数据结构与算法综合实验 · 综合型题目 19：**智能体行为模拟——智能汽车**
> 设计单一智能车的行为决策规则与道路环境，实现**跟驰（IDM）**与**换道（MOBIL）**行为的模拟。

## 一、项目简介

本项目用 **C++17** 从零实现一个微观交通仿真：在多车道直道上，主车（ego）根据周围车辆，自主完成**跟驰**（保持安全间距、加减速）与**换道**（安全间隙 + 激励判断），并通过控制台输出运行状态、导出完整轨迹 CSV。

- 纵向跟驰模型：**IDM（Intelligent Driver Model）**
- 换道模型：**MOBIL** 比较左右相邻车道的换道收益，`SafetyChecker` 检查前后车间距、接近速度和制动需求。默认只有主车主动换道，背景车按 IDM 跟驰。
- 渲染：内核通过抽象 `IView` 接口输出；先有 `ConsoleView`，图形界面采用 **Qt6 Widgets**（独立可选目标）
- 仿真内核零第三方依赖，仅用标准库（STL）；Qt 界面仅在显式开启时才需要 Qt，Visual Studio / MinGW 均可编译

## 二、目录结构

```
SmartDrive-Sim/
├── include/          # 内核头文件（接口契约）
├── src/              # 内核实现 + 控制台入口 main.cpp
├── gui/              # Qt6 图形界面（MainWindow/RoadView/ControlPanel）
├── tests/            # 单元测试、长时间仿真与轨迹校验
├── data/             # 轨迹 CSV 输出
├── docs/             # 文档（Git流程/环境/架构/分工/CMake/建议记录/任务书/参考资料）
├── CMakeLists.txt
└── README.md
```

## 三、快速开始

### 控制台版本（默认，零依赖）

```powershell
# 1. 克隆
git clone --branch feat/core https://github.com/wangyong-mail/SmartDrive-Sim.git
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
| `--multi-agent` | 允许背景车主动换道 | 关闭 |
| `--duration <秒>` | 至少 0.2 秒，按完整仿真步向下取整 | `120` |
| `--arrival-interval <秒>` | 车辆到达间隔，`0` 表示关闭到达事件 | `6` |
| `--out <路径>` | 轨迹 CSV 输出路径 | `data/trajectory.csv` |


### Qt 图形界面版本（可选）

```powershell
# 需先安装 Qt6（见 docs/01），将下方占位符替换为与编译器匹配的 Qt 套件目录
cmake -S . -B build-qt -G "Visual Studio 17 2022" -A x64 `
      -DENABLE_QT_GUI=ON `
      -DCMAKE_PREFIX_PATH="<Qt6 套件目录>"
cmake --build build-qt --config Release
.\build-qt\gui\Release\SmartDriveSimQt.exe
```

界面布局：左侧为运行控制、IDM/MOBIL 调参框、车辆实时数据表与结果统计，右侧主区域用 `QPainter` 绘制车道与车辆（智能车 ego 高亮）。

### 在连续超车场景中观察换道

1. 选择**连续超车**，先用 1 倍速观察。初始 28 辆车分布在三条车道上。界面每 2 秒轮换车道请求补车，入口间距不足的车辆会排队等待。命令行的到达间隔单独由 `--arrival-interval` 控制。
2. 观察左右后视镜。每侧显示相邻车道 120 米内最近的后车。相对速度为正表示后车正在接近，红色提示该侧后车的安全条件未满足。主车在左道遇到快速逼近的后车时，若右侧安全且自身收益损失较小，会更倾向于向右让行。
3. 将鼠标停在主车状态上查看换道收益、阈值或限制原因。主车连续两步选中同一方向才开始换道。换道期间同时考虑两条车道的跟驰约束。若目标车道变得不安全且原车道允许返回，主车会中止换道。

### 回放与轨迹核对

- **刷新与步长**。界面默认 2 倍速，可选 1、2、4、6 倍速。画面约每 16 毫秒刷新一次，在相邻仿真状态间插值。单步、历史记录和 CSV 均以 0.2 秒为一步。
- **回放与导出**。拖动时间轴查看历史帧，点击“回到当前”返回实时状态。重置或切换场景会清空历史，请先点击“导出 CSV”保存轨迹。
- **解读 CSV**。首帧对应第 1 步（0.2 秒）。`gap` 表示当前车道的前车净距，包含换道占位，-1 表示没有前车。换道时，界面显示的限制跟驰车辆可能来自另一条车道。`y` 是相对 0 号车道中心的横向位移，单位为米。

### 运行回归测试

在项目根目录执行以下命令，启用道路环境测试和 MOBIL 自测，并运行已注册的 CTest 用例。

```powershell
cmake -S . -B build -DENABLE_ENV_TESTS=ON -DENABLE_MOBIL_TEST=ON
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
```

## 四、文档导航（新人必读，按顺序）

1. [Git 协作标准流程](docs/00_Git协作标准流程.md)
2. [开发环境搭建](docs/01_开发环境搭建.md)
3. [系统架构与接口契约](docs/02_架构与接口契约.md)
4. [分工与排期](docs/03_分工与排期.md)
5. [CMake 构建说明](docs/04_CMake构建说明.md)
6. [建议与变更记录](docs/05_建议与变更记录.md)
7. 个人任务书：`docs/tasks/` 下按角色查阅
8. [参考资料](docs/参考资料.md)
