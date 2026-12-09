#pragma once
#include <QMainWindow>
#include <memory>
#include "Simulation.h"

class RoadView;
class ControlPanel;
class QTimer;
class QLabel;

// 主窗口：顶部状态栏 + 左侧控制面板（可滚动）+ 右侧道路视图
// QTimer 逐帧驱动 Simulation::step；场景切换在界面层重建初始车队
class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    explicit MainWindow(QWidget* parent = nullptr);

    // 自检模式（--selftest）：不起手点按钮也自动开跑，
    // 让 CI 的 offscreen 冒烟能真正走一遍"定时器 → 步进 → 重绘"（#019）
    void autoStartForSelftest();

private slots:
    void tick();
    void toggleRun();
    void start();
    void pause();
    void stepOnce();
    void reset();
    void rebuildScenario(int index);

private:
    std::unique_ptr<Simulation> sim_;
    ControlPanel* panel_ = nullptr;
    RoadView* view_ = nullptr;
    QTimer* timer_ = nullptr;
    QLabel* chip_ = nullptr;
    QLabel* clock_ = nullptr;

    double simTime_ = 0.0;
    int stepIndex_ = 0;
    int scenario_ = 0;
    bool running_ = false;

    void rebuildSimulation();
    void buildScenario();
    void refillTraffic();          // 长时演示补车（#014 GUI 侧）
    void updateClock();
    void setChipState(bool running);

    double lastRefillTime_ = -1.0;  // 上次补车时刻，-1 表示还没补过
};
