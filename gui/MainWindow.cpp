#include "MainWindow.h"
#include "ConsoleView.h"
#include <QFileDialog>
#include <QFileInfo>
#include <QMessageBox>
#include <QPushButton>
#include <QSaveFile>
#include <QTemporaryDir>
#include <QSignalBlocker>
#include <QSlider>
#include <QComboBox>
#include <sstream>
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
        resize(std::min(1600, avail.width() - 48),
               std::min(900, avail.height() - 48));
    } else {
        resize(1600, 900);
    }

    auto* root = new QWidget;
    root->setObjectName("root");
    auto* outer = new QVBoxLayout(root);
    outer->setContentsMargins(16, 14, 0, 0);
    outer->setSpacing(14);

    // ---------- 顶部标题栏 ----------
    auto* header = new theme::GlassPanel;
    header->setFixedHeight(62);
    auto* hlay = new QHBoxLayout(header);
    hlay->setContentsMargins(24, 0, 24, 0);
    hlay->setSpacing(18);
    auto* title = new QLabel("SmartDrive-Sim");
    title->setObjectName("appTitle");
    hlay->addWidget(title);
    auto* subtitle = new QLabel("智能汽车跟驰与换道仿真    /    IDM + MOBIL    /    3 车道 × 800 m");
    subtitle->setObjectName("appSub");
    hlay->addWidget(subtitle, 0, Qt::AlignVCenter);
    hlay->addStretch(1);
    chip_ = new QLabel("●  已暂停");
    chip_->setObjectName("chip");
    hlay->addWidget(chip_);
    auto* clockCaption = new QLabel("仿真时间");
    clockCaption->setObjectName("clockUnit");
    hlay->addWidget(clockCaption, 0, Qt::AlignVCenter);
    clock_ = new QLabel("0.0 s");
    clock_->setObjectName("clock");
    clock_->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    clock_->setMinimumWidth(70);
    hlay->addWidget(clock_);
    auto* top = new QHBoxLayout;
    top->addWidget(header);
    top->addSpacing(16);
    top->setSpacing(0);
    outer->addLayout(top);

    auto* body = new QWidget;
    auto* blay = new QHBoxLayout(body);
    blay->setContentsMargins(0, 0, 0, 0);
    blay->setSpacing(0);

    panel_ = new ControlPanel;
    // 默认演示场景取「连续超车」（Scenario 列表最后一项），打开即是密集车流的观感
    scenario_ = Scenario::count() - 1;
    panel_->setScenarioIndex(scenario_);
    auto* panelScroll = new QScrollArea;
    panelScroll->setWidget(panel_);
    panelScroll->setWidgetResizable(true);
    panelScroll->setFrameShape(QFrame::NoFrame);
    panelScroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    panelScroll->setFixedWidth(430);
    panelScroll->viewport()->setAutoFillBackground(false);
    panel_->setAutoFillBackground(false);
    blay->addWidget(panelScroll);

    view_ = new RoadView;

    auto* right = new QVBoxLayout;
    right->addWidget(view_, 1);
    auto* bar = new QHBoxLayout;
    timeline_ = new QSlider(Qt::Horizontal);
    timeline_->setToolTip("拖动查看历史帧，移至最右端返回实时状态");
    export_ = new QPushButton("导出 CSV");
    auto* live = new QPushButton("回到当前");
    bar->addWidget(new QLabel("轨迹回放"));
    bar->addWidget(timeline_, 1);
    bar->addWidget(live);
    bar->addWidget(export_);
    bar->setContentsMargins(16, 0, 16, 10);
    right->addLayout(bar);
    blay->addLayout(right, 1);
    connect(timeline_, &QSlider::sliderPressed, this, &MainWindow::pause);
    connect(timeline_, &QSlider::valueChanged, this, &MainWindow::preview);
    connect(live, &QPushButton::clicked, this, [this] { timeline_->setValue(stepIndex_); });
    connect(export_, &QPushButton::clicked, this, &MainWindow::exportCsv);
    outer->addWidget(body, 1);

    setCentralWidget(root);

    // ---------- 定时器与信号 ----------
    timer_ = new QTimer(this);
    timer_->setTimerType(Qt::PreciseTimer);
    timer_->setInterval(16);
    auto* speed = new QComboBox;
    speed->addItems({"1×", "2×", "4×", "6×"});
    speed->setToolTip("播放速度（不改变仿真步长）");
    bar->insertWidget(2, speed);
    connect(speed, &QComboBox::currentIndexChanged, this, [this](int index) {
        constexpr int rates[] = {1, 2, 4, 6};
        if (running_) animate();
        rate_ = rates[index];
    });
    speed->setCurrentIndex(1);
    connect(timer_, &QTimer::timeout, this, &MainWindow::animate);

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
    phase_ = 0;
    next_.reset();
    display_ = *sim_;
    view_->setSimulation(&*display_);
    simTime_ = 0.0;
    stepIndex_ = 0;
    history_.clear();
    history_.push_back(*sim_);
    const QSignalBlocker block(timeline_);
    timeline_->setRange(0, 0);
    panel_->setEnabled(true);
    export_->setEnabled(false);
    finished_ = false;
    chip_->setToolTip({});
    setChipState(false);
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

void MainWindow::prepareStep() {
    if (next_) return;
    next_ = *sim_;
    // 从入口轮流放车，沿用内核排队规则。自由流只补两侧，保留主车的开阔路段。
    const auto kind = Scenario::byIndex(scenario_);
    const int interval = kind == ScenarioKind::DenseOvertaking ? 2 : 4;
    const int period = qRound(interval / sim_->dt);
    if (stepIndex_ > 0 && stepIndex_ % period == 0) {
        const int n = stepIndex_ / period - 1;
        next_->scheduleArrival(simTime_, kind == ScenarioKind::FreeFlow ? 2 * (n % 2) : n % 3);
    }
    next_->step(simTime_);
}

void MainWindow::animate() {
    if (!running_) return;
    const auto now = playback_.nsecsElapsed();
    // 拖动窗口或系统挂起后限制追帧次数，避免一次回调占满事件循环。
    const double elapsed = std::min(0.1, (now - lastFrameNs_) * 1e-9);
    lastFrameNs_ = now;
    advance(elapsed * rate_);
}

void MainWindow::advance(double seconds) {
    if (finished_ || timeline_->value() != stepIndex_) return;
    phase_ += seconds;
    while (phase_ + 1e-9 >= sim_->dt) {
        const double remainder = std::max(0.0, phase_ - sim_->dt);
        tick();
        if (finished_) return;
        phase_ = remainder;
    }
    if (phase_ <= 1e-9) return;
    prepareStep();
    // 仅更新绘图副本，导出、回放与决策始终使用完整的物理步。
    const double fraction = phase_ / sim_->dt;
    for (auto& entry : display_->road.vehicles) {
        auto& car = entry.second;
        const auto* a = sim_->road.get(car.id);
        const auto* b = next_->road.get(car.id);
        if (!b || b->x < a->x) continue;  // 不跨离场与重新入场插值
        car.x = a->x + fraction * (b->x - a->x);
        car.y = a->y + fraction * (b->y - a->y);
        car.v = a->v + fraction * (b->v - a->v);
        car.a = a->a + fraction * (b->a - a->a);
    }
    display_->road.rebuildLaneIndex();
    view_->update();
}

void MainWindow::tick() {
    if (!sim_ || finished_ || timeline_->value() != stepIndex_) return;
    prepareStep();
    // 播放途中修改的参数用于下一次计算。
    next_->idmParams = sim_->idmParams;
    next_->mobilParams = sim_->mobilParams;
    *sim_ = std::move(*next_);
    next_.reset();
    phase_ = 0;
    *display_ = *sim_;
    simTime_ = ++stepIndex_ * sim_->dt;
    history_.push_back(*sim_);
    const QSignalBlocker block(timeline_);
    timeline_->setMaximum(stepIndex_);
    timeline_->setValue(stepIndex_);
    export_->setEnabled(true);
    view_->update();
    if (!running_ || !tableClock_.isValid() || tableClock_.elapsed() >= 120) {
        panel_->refresh(simTime_);
        tableClock_.start();
    }
    updateClock();
    const Vehicle* ego = sim_->road.ego();
    if (!sim_->collision.empty() || !ego || ego->x >= sim_->road.length) {
        finished_ = true;
        pause();
        chip_->setText(sim_->collision.empty() ? QStringLiteral("已到终点") : QStringLiteral("占道冲突"));
        chip_->setToolTip(QString::fromStdString(sim_->collision));
    }
}

void MainWindow::preview(int step) {
    pause();
    const bool live = step == stepIndex_;
    auto* frame = live ? sim_.get() : &history_.at(step);
    panel_->bind(frame);
    panel_->setEnabled(live);
    panel_->refresh(step * frame->dt);
    view_->setSimulation(live ? &*display_ : frame);
    clock_->setText(QString::number(step * frame->dt, 'f', 1) + " s");
    if (!live) chip_->setText("回放中");
    else if (finished_) chip_->setText(sim_->collision.empty() ? "已到终点" : "占道冲突");
    else setChipState(false);
}

void MainWindow::exportCsv() {
    pause();
    const auto path = QFileDialog::getSaveFileName(this, "导出本次完整轨迹", "trajectory.csv", "CSV (*.csv)");
    if (path.isEmpty()) return;
    QSaveFile file(path);
    if (!saveCsv(file)) QMessageBox::warning(this, "导出失败", file.errorString());
}

bool MainWindow::saveCsv(QSaveFile& file) const {
    bool ok = file.open(QIODevice::WriteOnly);
    for (int step = 1; ok && step <= stepIndex_; ++step) {
        const auto& frame = history_.at(step);
        std::ostringstream out;
        ConsoleView::writeFrame(out, frame.road, step * frame.dt, step, step == 1);
        const auto bytes = QByteArray::fromStdString(out.str());
        ok = file.write(bytes) == bytes.size();
    }
    return ok && file.commit();
}

void MainWindow::start() {
    if (running_ || finished_ || timeline_->value() != stepIndex_) return;
    running_ = true;
    playback_.start();
    lastFrameNs_ = 0;
    timer_->start();
    view_->setPaused(false);
    panel_->setRunning(true);
    setChipState(true);
}

void MainWindow::autoStartForSelftest() { start(); }

bool MainWindow::verifySession() {
    if (!stepIndex_) return false;
    pause();
    for (int index = 0; index < Scenario::count(); ++index) {
        panel_->setScenarioIndex(index);
        rebuildScenario(index);
        if (!sim_->road.ego()) return false;
        double previous = sim_->road.ego()->x;
        while (!finished_ && stepIndex_ < 600) {
            const double oldY = sim_->road.ego()->y;
            const int step = stepIndex_;
            advance(sim_->dt / 2);
            if (!display_->road.ego() || stepIndex_ != step || sim_->road.ego()->x != previous)
                return false;
            const Vehicle middle = *display_->road.ego();
            advance(sim_->dt / 2);
            const auto* ego = sim_->road.ego();
            if (!ego || stepIndex_ != step + 1 || ego->x < previous || !sim_->collision.empty())
                return false;
            if (std::abs(middle.x - (previous + ego->x) / 2) > 1e-8 ||
                std::abs(middle.y - (oldY + ego->y) / 2) > 1e-8) return false;
            previous = ego->x;
        }
        if (!finished_ || previous < sim_->road.length) return false;
        const int end = stepIndex_;
        stepOnce();
        if (stepIndex_ != end) return false;
        timeline_->setValue(end / 2);
        if (panel_->isEnabled() || clock_->text() == QString::number(simTime_, 'f', 1) + " s") return false;
        timeline_->setValue(end);
        if (!panel_->isEnabled() || sim_->road.ego()->x != previous) return false;
    }
    QTemporaryDir dir;
    if (!dir.isValid()) return false;
    QSaveFile file(dir.filePath("trajectory.csv"));
    return saveCsv(file) && QFileInfo(file.fileName()).size() > 100;
}

void MainWindow::pause() {
    if (!running_) return;
    running_ = false;
    timer_->stop();
    panel_->refresh(simTime_);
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
    chip_->setText(running ? QStringLiteral("●  运行中")
                           : QStringLiteral("●  已暂停"));
    chip_->setProperty("state", running ? "running" : "paused");
    chip_->style()->unpolish(chip_);
    chip_->style()->polish(chip_);
}