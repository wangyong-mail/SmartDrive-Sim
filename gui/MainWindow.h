#pragma once
#include <QMainWindow>
#include <QElapsedTimer>
#include <optional>
#include <memory>
#include <deque>
class QSaveFile;
class QSlider;
class QPushButton;
#include "Simulation.h"

class RoadView;
class ControlPanel;
class QTimer;
class QLabel;

// 主窗口：顶部状态栏 + 左侧控制面板（可滚动）+ 右侧道路视图
// 固定步长计算轨迹，显示帧按实际经过时间插值。
class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    explicit MainWindow(QWidget* parent = nullptr);

    // 自检模式（--selftest）：不起手点按钮也自动开跑，
    // 让 CI 的 offscreen 冒烟能真正走一遍"定时器 → 步进 → 重绘"（#019）
    void autoStartForSelftest();
    bool verifySession();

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

    QElapsedTimer playback_;
    QElapsedTimer tableClock_;
    qint64 lastFrameNs_ = 0;
    double rate_ = 2;
    double phase_ = 0;
    std::optional<Simulation> next_;
    std::optional<Simulation> display_;
    void prepareStep();
    void animate();
    void advance(double seconds);
    double simTime_ = 0.0;
    int stepIndex_ = 0;
    int scenario_ = 0;
    bool running_ = false;

    QSlider* timeline_ = nullptr;
    QPushButton* export_ = nullptr;
    std::deque<Simulation> history_;
    void preview(int step);
    void exportCsv();
    bool saveCsv(QSaveFile& file) const;
    void rebuildSimulation();
    void buildScenario();
    void updateClock();
    void setChipState(bool running);

    bool finished_ = false;
};
