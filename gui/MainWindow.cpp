#include "MainWindow.h"
#include <QFrame>
#include <QHBoxLayout>
#include <QKeySequence>
#include <QLabel>
#include <QScrollArea>
#include <QShortcut>
#include <QStyle>
#include <QTimer>
#include <QVBoxLayout>
#include <QScreen>
#include <algorithm>
#include <cmath>
#include "ControlPanel.h"
#include "RoadView.h"
#include "Scenario.h"
#include "Theme.h"

MainWindow::MainWindow(QWidget* parent) : QMainWindow(parent) {
    setWindowTitle("SmartDrive-Sim · 智能汽车行为决策仿真");
    setMinimumSize(1120, 720);

    // 按屏幕可用区域自适应，避免窗口被任务栏/缩放裁掉
    if (const QScreen* scr = screen()) {
        const QRect avail = scr->availableGeometry();
        resize(std::min(1480, avail.width() - 48),
               std::min(940, avail.height() - 48));
    } else {
        resize(1480, 940);
    }

    auto* root = new QWidget;
    root->setObjectName("root");
    auto* outer = new QVBoxLayout(root);
    outer->setContentsMargins(0, 0, 0, 0);
    outer->setSpacing(0);

    // ---------- 顶部标题栏 ----------
    auto* header = new QFrame;
    header->setObjectName("header");
    header->setFixedHeight(76);
    auto* hlay = new QHBoxLayout(header);
    hlay->setContentsMargins(24, 12, 24, 12);
    hlay->setSpacing(18);

    auto* titleBox = new QVBoxLayout;
    titleBox->setSpacing(3);
    auto* title = new QLabel("SmartDrive-Sim");
    title->setObjectName("appTitle");
    auto* subtitle =
        new QLabel("智能汽车跟驰与换道仿真 · IDM + MOBIL · 3 车道 × 800 m");
    subtitle->setObjectName("appSub");
    titleBox->addWidget(title);
    titleBox->addWidget(subtitle);
    hlay->addLayout(titleBox);
    hlay->addStretch(1);

    chip_ = new QLabel("已暂停");
    chip_->setObjectName("chip");
    chip_->setProperty("state", "paused");
    chip_->setAlignment(Qt::AlignCenter);
    hlay->addWidget(chip_, 0, Qt::AlignVCenter);

    auto* clockBox = new QVBoxLayout;
    clockBox->setSpacing(0);
    auto* clockCaption = new QLabel("仿真时间");
    clockCaption->setObjectName("clockUnit");
    clockCaption->setAlignment(Qt::AlignRight);
    clock_ = new QLabel("0.0 s");
    clock_->setObjectName("clock");
    clock_->setAlignment(Qt::AlignRight);
    clockBox->addWidget(clockCaption);
    clockBox->addWidget(clock_);
    hlay->addLayout(clockBox);

    outer->addWidget(header);

    // ---------- 主体 ----------
    auto* body = new QWidget;
    auto* blay = new QHBoxLayout(body);
    blay->setContentsMargins(16, 14, 16, 16);
    blay->setSpacing(14);

    panel_ = new ControlPanel;
    // 默认演示场景取「连续超车」（Scenario 列表最后一项），打开即是密集车流的观感
    scenario_ = Scenario::count() - 1;
    panel_->setScenarioIndex(scenario_);
    auto* panelScroll = new QScrollArea;
    panelScroll->setWidget(panel_);
    panelScroll->setWidgetResizable(true);
    panelScroll->setFrameShape(QFrame::NoFrame);
    panelScroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    panelScroll->setFixedWidth(446);
    blay->addWidget(panelScroll);

    view_ = new RoadView;

    auto* viewCard = new QFrame;
    viewCard->setObjectName("card");
    auto* vlay = new QVBoxLayout(viewCard);
    vlay->setContentsMargins(16, 12, 16, 12);
    vlay->setSpacing(6);

    auto* vhead = new QHBoxLayout;
    vhead->setSpacing(10);
    auto* vtitle = new QLabel("道路视图");
    vtitle->setObjectName("viewTitle");
    auto* vhint = new QLabel("2.5D 透视 · 后视视角 · 雷达环与路径箭头叠加");
    vhint->setObjectName("viewHint");
    vhead->addWidget(vtitle);
    vhead->addStretch(1);
    vhead->addWidget(vhint);
    vlay->addLayout(vhead);
    vlay->addWidget(view_, 1);

    blay->addWidget(viewCard, 1);
    outer->addWidget(body, 1);

    setCentralWidget(root);

    // ---------- 定时器与信号 ----------
    timer_ = new QTimer(this);
    timer_->setInterval(33);  // 约 30 帧/秒，肉眼平滑
    connect(timer_, &QTimer::timeout, this, &MainWindow::tick);

    connect(panel_, &ControlPanel::startRequested, this, &MainWindow::start);
    connect(panel_, &ControlPanel::pauseRequested, this, &MainWindow::pause);
    connect(panel_, &ControlPanel::stepRequested, this,
            &MainWindow::stepOnce);
    connect(panel_, &ControlPanel::resetRequested, this, &MainWindow::reset);
    connect(panel_, &ControlPanel::scenarioChanged, this,
            &MainWindow::rebuildScenario);

    // 快捷键：空格 开始/暂停，Ctrl+→ 单步，Ctrl+R 重置
    auto* keySpace = new QShortcut(QKeySequence(Qt::Key_Space), this);
    connect(keySpace, &QShortcut::activated, this, &MainWindow::toggleRun);
    auto* keyStep = new QShortcut(QKeySequence(Qt::CTRL | Qt::Key_Right), this);
    connect(keyStep, &QShortcut::activated, this, &MainWindow::stepOnce);
    auto* keyReset = new QShortcut(QKeySequence(Qt::CTRL | Qt::Key_R), this);
    connect(keyReset, &QShortcut::activated, this, &MainWindow::reset);

    rebuildSimulation();
}

void MainWindow::rebuildSimulation() {
    sim_ = std::make_unique<Simulation>(800.0, 3, 3.5);
    buildScenario();
    panel_->bind(sim_.get());
    view_->setRoad(&sim_->road);
    simTime_ = 0.0;
    stepIndex_ = 0;
    lastRefillTime_ = -1.0;   // 新场景重新计补车节流
    view_->setPaused(!running_);
    view_->update();
    panel_->refresh(0.0);
    updateClock();
}

// 场景构造：统一由内核 Scenario 工厂生成（场景布局由道路环境组维护），
// 界面只负责把下拉框序号翻译成 ScenarioKind。
// 旧实现在这里硬编码了三套场景（与内核定义重复），已移除以保证一份布局两处使用。
void MainWindow::buildScenario() {
    sim_->seedScenarioOf(Scenario::byIndex(scenario_));
}

void MainWindow::tick() {
    if (sim_ == nullptr) return;
    simTime_ += sim_->dt;
    sim_->step(simTime_);
    ++stepIndex_;
    refillTraffic();     // #014：场景跑空后自动补车，长时演示不再变空路
    view_->update();
    panel_->refresh(simTime_);
    updateClock();
}

// ---------------------------------------------------------------------------
// #014 GUI 侧：场景跑空后自动补车
//
// 内核场景只描述"初始布局"：16 辆车铺在 800 m 路段上，约 65 s 全部驶出，
// 之后界面就只剩一条空路，录屏和报告出图后段没有内容。
// 内核侧的闭环（Scenario::refill）还在道路环境组手里，界面先做一份等效的轻量补车：
//   * 在途社会车少于 kLiveFloor 时，隔 kRefillInterval 秒补 1 辆，避免一次冒出一排；
//   * 补在 ego 前方 150~220 m（投影里刚进远景，不会凭空出现在画面中央），
//     车速 12~14 m/s 比 ego 慢，保证补进来的车一定会被追上并超越；
//   * 车道以 ego 所在车道为基准按 {0,+1,-1} 轮换，保证左右都有车可绕；
//   * 同车道前后各留 kSpawnClearance 净空才放车，不制造重叠；
//   * ego 自己驶出路段时（内核会连 ego 一起回收）就地重放当前场景，
//     仿真时钟继续走，画面不会停在一辆车上。
// ---------------------------------------------------------------------------
namespace {
constexpr int    kLiveFloor      = 9;     // 在途社会车少于该值开始补
constexpr double kRefillInterval = 1.2;   // 补车最小间隔（秒）
constexpr double kSpawnAheadMin  = 150.0; // 补车最近距离（ego 车头前方）
constexpr double kSpawnAheadMax  = 220.0; // 补车最远距离
constexpr double kSpawnClearance = 12.0;  // 同车道前后净空
constexpr double kEndWrapMargin  = 90.0;  // ego 距末端不足该值即重放
}  // namespace

void MainWindow::refillTraffic() {
    if (sim_ == nullptr) return;
    Road& road = sim_->road;
    const Vehicle* ego = road.ego();

    // ego 已驶出路段（或不在了）：重放当前场景的初始布局，时钟不清零
    if (ego == nullptr || ego->x > road.length - kEndWrapMargin) {
        sim_->seedScenarioOf(Scenario::byIndex(scenario_));
        lastRefillTime_ = simTime_;
        return;
    }

    if (lastRefillTime_ >= 0.0 && simTime_ - lastRefillTime_ < kRefillInterval)
        return;

    int live = 0;
    for (const auto& kv : road.vehicles)
        if (!kv.second.isEgo) ++live;
    if (live >= kLiveFloor) return;

    static const int kLaneOffset[3] = {0, 1, -1};
    const int laneCount = road.laneCount();
    for (int offset : kLaneOffset) {
        const int lane = ego->lane + offset;
        if (lane < 0 || lane >= laneCount) continue;

        // 补车点：在前方 150~220 m 之间错开，避免每次都落在同一处
        const double span = kSpawnAheadMax - kSpawnAheadMin;
        const double ahead = kSpawnAheadMin + std::fmod(simTime_ * 37.0, span);
        const double x = ego->x + ahead;
        if (x > road.length - 20.0) continue;   // 前方放不下，换下一档车道

        const Vehicle* lead = road.leaderInLane(lane, x);
        if (lead != nullptr && lead->rearX() - x < kSpawnClearance) continue;
        const Vehicle* follow = road.followerInLane(lane, x);
        if (follow != nullptr && x - follow->x < kSpawnClearance) continue;

        const double v = 12.0 + std::fmod(simTime_ * 13.0, 2.0);   // 12~14 m/s
        road.addVehicle(lane, x, v, v);
        lastRefillTime_ = simTime_;
        return;
    }
}

void MainWindow::start() {
    if (running_) return;
    running_ = true;
    timer_->start();
    view_->setPaused(false);
    panel_->setRunning(true);
    setChipState(true);
}

void MainWindow::autoStartForSelftest() { start(); }

void MainWindow::pause() {
    if (!running_ && !timer_->isActive()) {
        setChipState(false);
        return;
    }
    running_ = false;
    timer_->stop();
    view_->setPaused(true);
    panel_->setRunning(false);
    setChipState(false);
}

void MainWindow::toggleRun() { running_ ? pause() : start(); }

void MainWindow::stepOnce() {
    if (running_) pause();
    tick();
}

void MainWindow::reset() {
    pause();
    rebuildSimulation();
}

void MainWindow::rebuildScenario(int index) {
    if (index == scenario_) return;
    scenario_ = index;
    pause();
    rebuildSimulation();
}

void MainWindow::updateClock() {
    clock_->setText(QString::number(simTime_, 'f', 1) + " s");
}

void MainWindow::setChipState(bool running) {
    chip_->setText(running ? QStringLiteral("运行中")
                           : QStringLiteral("已暂停"));
    chip_->setProperty("state", running ? "running" : "paused");
    chip_->style()->unpolish(chip_);
    chip_->style()->polish(chip_);
}