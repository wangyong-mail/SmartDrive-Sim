#include "ControlPanel.h"
#include "SafetyChecker.h"
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QEvent>
#include <QFont>
#include <QFrame>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QListView>
#include <QPainter>
#include <QPainterPath>
#include <QStyleOptionSlider>
#include <QVariantAnimation>
#include <QPushButton>
#include <QScreen>
#include <QSignalBlocker>
#include <QSlider>
#include <QTableWidget>
#include <QTableWidgetItem>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>
#include "Scenario.h"
#include "Theme.h"

namespace {

class MotionButton final : public QPushButton {
public:
    enum Action { Play, Pause, Step, Reset, Default };

    MotionButton(const QString& text, Action action) : QPushButton(text), action_(action) {
        setCursor(Qt::PointingHandCursor);
        setFixedHeight(action == Default ? 30 : 50);
        setMinimumWidth(action == Default ? 82 : 76);
        connect(&motion_, &QVariantAnimation::valueChanged, this, [this](const QVariant& value) {
            scale_ = value.toSizeF();
            update();
        });
        connect(this, &QPushButton::pressed, this, [this] {
            animate(80, {{1, QSizeF(1.035, .82)}});
        });
        connect(this, &QPushButton::released, this, [this] {
            animate(330, {{.12, QSizeF(1.035, .82)}, {.38, QSizeF(.94, 1.12)},
                          {.62, QSizeF(1.025, .96)}, {.82, QSizeF(.99, 1.02)}, {1, QSizeF(1, 1)}});
        });
    }

protected:
    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing);
        const bool primary = (action_ == Play || action_ == Pause) && isEnabled();
        const bool hover = underMouse() && isEnabled();
        p.translate(width() * .5, height() * .5);
        p.scale(scale_.width(), scale_.height());
        const QRectF pill(-width() * .5 + 4, -height() * .5 + 5, width() - 8, height() - 10);
        const double r = pill.height() / 2;
        if (primary) {
            p.setPen(Qt::NoPen);
            QLinearGradient fill(0, -r, 0, r);
            fill.setColorAt(0, hover ? QColor("#42ACFF") : QColor("#2694FF"));
            fill.setColorAt(1, QColor("#096AE0"));
            p.setBrush(fill);
            p.drawRoundedRect(pill, r, r);
        } else if (action_ != Default) {
            theme::drawGlassCard(p, pill, r);
        }
        if (hasFocus() || hover) {
            p.setPen(QPen(primary ? Qt::white : theme::kAccent, 1.3));
            p.setBrush(Qt::NoBrush);
            p.drawRoundedRect(pill, r, r);
        }
        const QColor ink = primary ? Qt::white : isEnabled() ? theme::kText : QColor("#6897BF");
        p.setPen(ink);
        QFont label = font();
        label.setBold(action_ != Default);
        p.setFont(label);
        if (action_ == Default) {
            p.drawText(pill, Qt::AlignCenter, text());
            return;
        }
        p.drawText(pill.adjusted(20, 0, 0, 0), Qt::AlignCenter, text());
        p.translate(-19, 0);
        p.setBrush(ink);
        p.setPen(Qt::NoPen);
        if (action_ == Pause) {
            for (int x : {-5, 2}) p.drawRoundedRect(QRectF(x, -6, 3, 12), 1.5, 1.5);
        } else if (action_ == Reset) {
            p.drawPolygon(QPolygonF{{-8,-7}, {-8,-1}, {-2,-1}});
            p.setPen(QPen(ink, 1.7, Qt::SolidLine, Qt::RoundCap));
            p.drawArc(QRectF(-6, -6, 12, 12), -135 * 16, 275 * 16);
        } else {
            p.drawPolygon(QPolygonF{{-5,-7}, {5,0}, {-5,7}});
            if (action_ == Step) p.drawRect(QRectF(6, -6, 2, 12));
        }
    }

private:
    void animate(int duration, QVariantAnimation::KeyValues frames) {
        motion_.stop();
        frames.prepend({0, scale_});
        motion_.setKeyValues(frames);
        motion_.setDuration(duration);
        motion_.start();
    }

    Action action_;
    QSizeF scale_{1, 1};
    QVariantAnimation motion_;
};

class ParameterSlider final : public QSlider {
public:
    ParameterSlider() : QSlider(Qt::Horizontal) {
        focus_.setDuration(180);
        focus_.setStartValue(0.);
        focus_.setEndValue(1.);
        focus_.setEasingCurve(QEasingCurve::OutCubic);
        connect(&focus_, &QVariantAnimation::valueChanged, this, [this] { update(); });
        connect(this, &QSlider::sliderPressed, this, [this] {
            focus_.setDirection(QAbstractAnimation::Forward);
            focus_.start();
        });
        connect(this, &QSlider::sliderReleased, this, [this] {
            focus_.setDirection(QAbstractAnimation::Backward);
            focus_.start();
        });
    }

protected:
    void paintEvent(QPaintEvent* event) override {
        const double t = focus_.currentValue().toDouble();
        if (t > 0) {
            QStyleOptionSlider option;
            initStyleOption(&option);
            const auto handle = style()->subControlRect(QStyle::CC_Slider, &option,
                                                         QStyle::SC_SliderHandle, this);
            QPainter p(this);
            p.setRenderHint(QPainter::Antialiasing);
            p.setPen(Qt::NoPen);
            p.setBrush(QColor(31, 142, 255, qRound(72 * t)));
            p.drawEllipse(QPointF(handle.center()), 9 + 3 * t, 9 + 3 * t);
        }
        QSlider::paintEvent(event);
    }

private:
    QVariantAnimation focus_;
};

class ScenarioBox final : public QComboBox {
public:
    ScenarioBox() {
        setView(new QListView);
        setFixedSize(142, 34);
        setCursor(Qt::PointingHandCursor);
        view()->window()->installEventFilter(this);
        reveal_.setStartValue(0.0);
        reveal_.setEndValue(1.0);
        reveal_.setDuration(240);
        reveal_.setEasingCurve(QEasingCurve::OutCubic);
        connect(&reveal_, &QVariantAnimation::valueChanged, this, [this](const QVariant& value) {
            progress_ = value.toDouble();
            update();
            QWidget* popup = view()->window();
            if (popup->isVisible()) {
                popup->setMask(menuShape(popup->width()));
            } else if (closing_) {
                closing_->setMask(menuShape(closing_->width()));
                if (progress_ == 0) closing_->hide();
            }
        });
    }

protected:
    void paintEvent(QPaintEvent* event) override {
        QComboBox::paintEvent(event);
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing);
        p.translate(width() - 20, height() / 2);
        p.rotate(180 * progress_);
        p.setPen(QPen(theme::kText, 1.8, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        p.drawPolyline(QPolygonF{{-5,-2}, {0,3}, {5,-2}});
    }

    void showPopup() override {
        if (closing_) closing_->hide();
        QComboBox::showPopup();
        QWidget* popup = view()->window();
        if (!popup->isVisible()) return;
        const QPoint below = mapToGlobal(QPoint(0, height() + 5));
        if (below.y() + popup->height() <= screen()->availableGeometry().bottom())
            popup->move(below);
        popup->setMask(menuShape(popup->width()));
        reveal_.setDirection(QAbstractAnimation::Forward);
        reveal_.start();
    }

    bool eventFilter(QObject* obj, QEvent* event) override {
        // 原生列表负责选择、Esc 和焦点。关闭时只收起快照，立即释放鼠标。
        if (event->type() == QEvent::Hide && obj == view()->window()) {
            if (progress_ == 0) {
                reveal_.stop();
                return QComboBox::eventFilter(obj, event);
            }
            QWidget* popup = view()->window();
            popup->clearMask();
            if (!closing_) {
                closing_ = new QLabel(window());
                closing_->setAttribute(Qt::WA_TransparentForMouseEvents);
                closing_->setAlignment(Qt::AlignLeft | Qt::AlignTop);
            }
            closing_->setPixmap(popup->grab());
            closing_->move(window()->mapFromGlobal(popup->pos()));
            closing_->setFixedSize(popup->size());
            closing_->setMask(menuShape(popup->width()));
            closing_->show();
            closing_->raise();
            reveal_.setDirection(QAbstractAnimation::Backward);
            reveal_.start();
        }
        return QComboBox::eventFilter(obj, event);
    }

private:
    QRegion menuShape(int width) const {
        const int height = std::max(1, qRound(view()->window()->height() * progress_));
        QPainterPath outline;
        outline.addRoundedRect(0, 0, width, height, 14, 14);
        return QRegion(outline.toFillPolygon().toPolygon());
    }
    QLabel* closing_ = nullptr;
    QVariantAnimation reveal_;
    double progress_ = 0;
};


// 卡片：标题行（可放右侧小按钮）+ 内容区
QFrame* makeCard(const QString& title, QVBoxLayout*& bodyOut,
                 QWidget* headerExtra = nullptr) {
    auto* card = new theme::GlassPanel;
    card->setObjectName("card");

    auto* outer = new QVBoxLayout(card);
    outer->setContentsMargins(18, 13, 18, 15);
    outer->setSpacing(8);

    auto* head = new QHBoxLayout;
    head->setContentsMargins(0, 0, 0, 0);
    head->setSpacing(8);
    auto* titleLabel = new QLabel(title);
    titleLabel->setObjectName("cardTitle");
    head->addWidget(titleLabel);
    head->addStretch(1);
    if (headerExtra != nullptr) head->addWidget(headerExtra);
    outer->addLayout(head);

    bodyOut = outer;
    return card;
}

QFrame* makeKpiTile(const QString& caption, const QString& unit, QLabel*& value) {
    auto* tile = new QFrame;
    auto* layout = new QVBoxLayout(tile);
    layout->setContentsMargins(0, 0, 0, 0);
    auto* row = new QHBoxLayout;
    value = new QLabel("—");
    value->setObjectName("kpiValue");
    row->addWidget(value, 0, Qt::AlignBaseline);
    row->addWidget(new QLabel(unit), 0, Qt::AlignBaseline);
    row->addStretch();
    layout->addLayout(row);
    auto* label = new QLabel(caption);
    label->setObjectName("kpiCaption");
    layout->addWidget(label);
    return tile;
}

// 状态机标签 → 中文短标签
QString stateText(LaneChangeState s) {
    switch (s) {
        case LaneChangeState::Keep:      return QStringLiteral("保持");
        case LaneChangeState::Changing:  return QStringLiteral("换道中");
        case LaneChangeState::WantLeft:  return QStringLiteral("想左");
        case LaneChangeState::WantRight: return QStringLiteral("想右");
        case LaneChangeState::Abort:     return QStringLiteral("中止");
    }
    return QStringLiteral("—");
}

}  // namespace

ControlPanel::ControlPanel(QWidget* parent) : QWidget(parent) {
    setMinimumWidth(400);

    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(0, 0, 0, 16);
    root->setSpacing(14);

    auto* sceneBox = new QWidget;
    auto* sceneRow = new QHBoxLayout(sceneBox);
    sceneRow->setContentsMargins(0, 0, 0, 0);
    sceneRow->setSpacing(12);
    sceneRow->addWidget(new QLabel("场景"));
    scenario_ = new ScenarioBox;
    // 场景列表来自 Scenario 工厂（内核），界面不再自己罗列/维护场景名
    for (int i = 0; i < Scenario::count(); ++i)
        scenario_->addItem(QString::fromUtf8(Scenario::name(Scenario::byIndex(i))));
    sceneRow->addWidget(scenario_);
    QVBoxLayout* runBody = nullptr;
    auto* runCard = makeCard("运行控制", runBody, sceneBox);
    runCard->setMinimumHeight(129);
    auto* btnRow = new QHBoxLayout;
    btnRow->setSpacing(4);
    btnStart_ = new MotionButton("开始", MotionButton::Play);
    btnPause_ = new MotionButton("暂停", MotionButton::Pause);
    QPushButton* btnStep = new MotionButton("单步", MotionButton::Step);
    QPushButton* btnReset = new MotionButton("重置", MotionButton::Reset);
    for (auto* button : {btnStart_, btnPause_, btnStep, btnReset})
        btnRow->addWidget(button, 1);
    btnStart_->setToolTip("启动仿真（空格）");
    btnPause_->setToolTip("暂停仿真（空格）");
    btnStep->setToolTip("单步推进一个时间步（Ctrl+→）");
    btnReset->setToolTip("回到初始状态并清空计时（Ctrl+R）");
    runBody->addLayout(btnRow);

    root->addWidget(runCard);

    auto* kpiCard = new theme::GlassPanel;
    auto* metrics = new QHBoxLayout(kpiCard);
    metrics->setContentsMargins(23, 20, 20, 20);
    metrics->setSpacing(20);
    auto addDivider = [metrics]() {
        auto* line = new QFrame;
        line->setObjectName("kpiDivider");
        line->setFixedSize(1, 51);
        metrics->addWidget(line);
    };
    metrics->addWidget(makeKpiTile("在途车辆", "辆", lblCount_), 3);
    addDivider();
    metrics->addWidget(makeKpiTile("平均速度", "m/s", lblAvgV_), 5);
    addDivider();
    metrics->addWidget(makeKpiTile("换道次数", "次", lblLC_), 3);
    root->addWidget(kpiCard);

    auto* btnDefault = new MotionButton("恢复默认", MotionButton::Default);
    QVBoxLayout* prmBody = nullptr;
    auto* prmCard = makeCard("IDM / MOBIL 参数", prmBody, btnDefault);

    auto* prmGrid = new QGridLayout;
    prmGrid->setHorizontalSpacing(10);
    prmGrid->setVerticalSpacing(6);
    prmGrid->setColumnStretch(1, 1);
    int r = 0;
    addParamRow(prmGrid, r++, pT_, "T (s)",
                "IDM：期望车头时距，越大跟车越远（秒）", 0.5, 5.0, 0.1, 1, 1.5);
    addParamRow(prmGrid, r++, pA_, "a (m/s²)",
                "IDM：起步与加速能力上限（m/s²）", 0.5, 5.0, 0.1, 1, 1.5);
    addParamRow(prmGrid, r++, pB_, "b (m/s²)",
                "IDM：常规制动强度，越大跟车越激进（m/s²）", 0.5, 8.0, 0.1, 1,
                2.0);
    addParamRow(prmGrid, r++, pS0_, "s0 (m)",
                "IDM：完全停下时与前车保留的最小距离（米）", 0.5, 8.0, 0.1,
                1, 2.0);
    addParamRow(prmGrid, r++, pPolite_, "礼貌系数 p",
                "MOBIL：0 = 完全自私，越大越照顾目标车道后车", 0.0, 1.0, 0.05,
                2, 0.3);
    addParamRow(prmGrid, r++, pAth_, "Δa_th (m/s²)",
                "MOBIL：换道收益必须超过该阈值才执行（m/s²）", 0.0, 2.0, 0.05,
                2, 0.2);
    addParamRow(prmGrid, r++, pBSafe_, "b_safe (m/s²)",
                "MOBIL：不允许让目标车道后车的减速度超过此值（m/s²）", 0.5,
                10.0, 0.1, 1, 4.0);
    prmBody->addLayout(prmGrid);
    root->addWidget(prmCard);

    // ---------- 车辆实时数据 ----------
    QVBoxLayout* tblBody = nullptr;
    auto* tblCard = makeCard("车辆实时数据", tblBody);

    table_ = new QTableWidget(0, 6);
    table_->setHorizontalHeaderLabels(
        {"ID", "车道", "x(m)", "v(m/s)", "间距(m)", "状态"});
    table_->verticalHeader()->setVisible(false);
    table_->verticalHeader()->setDefaultSectionSize(28);
    table_->setShowGrid(false);
    table_->setAlternatingRowColors(true);
    table_->setSelectionBehavior(QAbstractItemView::SelectRows);
    table_->setSelectionMode(QAbstractItemView::SingleSelection);
    table_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    table_->setVerticalScrollMode(QAbstractItemView::ScrollPerPixel);
    table_->setFocusPolicy(Qt::NoFocus);

    QHeaderView* hh = table_->horizontalHeader();
    hh->setSectionResizeMode(QHeaderView::Fixed);
    hh->setSectionResizeMode(5, QHeaderView::Stretch);
    hh->setHighlightSections(false);
    hh->setMinimumSectionSize(34);
    // 数值持续变化时不重新测量整张表。
    const int widths[] = {38, 42, 60, 61, 65};
    for (int col = 0; col < 5; ++col) hh->resizeSection(col, widths[col]);
    table_->setMinimumHeight(146);
    table_->setToolTip("蓝点表示本车（ID 0）");
    tblBody->addWidget(table_);
    root->addWidget(tblCard, 1);

    // ---------- 信号 ----------
    connect(btnStart_, &QPushButton::clicked, this,
            &ControlPanel::startRequested);
    connect(btnPause_, &QPushButton::clicked, this,
            &ControlPanel::pauseRequested);
    connect(btnStep, &QPushButton::clicked, this,
            &ControlPanel::stepRequested);
    connect(btnReset, &QPushButton::clicked, this,
            &ControlPanel::resetRequested);
    connect(btnDefault, &QPushButton::clicked, this,
            &ControlPanel::restoreDefaults);
    connect(scenario_, qOverload<int>(&QComboBox::currentIndexChanged), this,
            &ControlPanel::scenarioChanged);

    setRunning(false);
}

void ControlPanel::addParamRow(QGridLayout* grid, int row, ParamRow& rowRef,
                               const QString& text, const QString& tip,
                               double min, double max, double step,
                               int decimals, double value) {
    auto* label = new QLabel(text);
    label->setObjectName("fieldLabel");
    label->setToolTip(tip);

    auto* slider = new ParameterSlider;
    slider->setRange(static_cast<int>(std::lround(min * 100.0)),
                     static_cast<int>(std::lround(max * 100.0)));
    slider->setSingleStep(static_cast<int>(std::lround(step * 100.0)));
    slider->setPageStep(static_cast<int>(std::lround(step * 100.0)) * 5);
    slider->setValue(static_cast<int>(std::lround(value * 100.0)));
    slider->setToolTip(tip);
    slider->setCursor(Qt::SizeHorCursor);

    auto* spin = new QDoubleSpinBox;
    spin->setRange(min, max);
    spin->setSingleStep(step);
    spin->setDecimals(decimals);
    spin->setValue(value);
    spin->setAlignment(Qt::AlignCenter);
    spin->setFixedWidth(64);
    spin->setButtonSymbols(QAbstractSpinBox::NoButtons);  // 箭头隐藏，靠滑杆拖

    grid->addWidget(label, row, 0);
    grid->addWidget(slider, row, 1);
    grid->addWidget(spin, row, 2);

    rowRef.slider = slider;
    rowRef.spin = spin;
    rowRef.defaultValue = value;

    connect(slider, &QSlider::valueChanged, this,
            [this, spin](int v) {
                const QSignalBlocker block(spin);
                spin->setValue(v / 100.0);
                applyParams();
            });
    connect(spin, qOverload<double>(&QDoubleSpinBox::valueChanged), this,
            [this, slider](double v) {
                const QSignalBlocker block(slider);
                slider->setValue(static_cast<int>(std::lround(v * 100.0)));
                applyParams();
            });
}

void ControlPanel::bind(Simulation* sim) {
    sim_ = sim;

    if (sim_ == nullptr) return;

    struct Pair {
        ParamRow* row;
        double value;
    };
    const Pair pairs[] = {
        {&pT_, sim_->idmParams.T},
        {&pA_, sim_->idmParams.a},
        {&pB_, sim_->idmParams.b},
        {&pS0_, sim_->idmParams.s0},
        {&pPolite_, sim_->mobilParams.politeness},
        {&pAth_, sim_->mobilParams.deltaAth},
        {&pBSafe_, sim_->mobilParams.bSafe},
    };
    for (const Pair& p : pairs) {
        const QSignalBlocker b1(p.row->slider);
        const QSignalBlocker b2(p.row->spin);
        p.row->spin->setValue(p.value);
        p.row->slider->setValue(static_cast<int>(std::lround(p.value * 100.0)));
    }
}

void ControlPanel::applyParams() {
    if (sim_ == nullptr) return;
    sim_->idmParams.T = pT_.spin->value();
    sim_->idmParams.a = pA_.spin->value();
    sim_->idmParams.b = pB_.spin->value();
    sim_->idmParams.s0 = pS0_.spin->value();
    sim_->mobilParams.politeness = pPolite_.spin->value();
    sim_->mobilParams.deltaAth = pAth_.spin->value();
    sim_->mobilParams.bSafe = pBSafe_.spin->value();
}

void ControlPanel::restoreDefaults() {
    for (ParamRow* row : {&pT_, &pA_, &pB_, &pS0_, &pPolite_, &pAth_,
                          &pBSafe_}) {
        const QSignalBlocker b1(row->slider);
        const QSignalBlocker b2(row->spin);
        row->spin->setValue(row->defaultValue);
        row->slider->setValue(
            static_cast<int>(std::lround(row->defaultValue * 100.0)));
    }
    applyParams();
}

int ControlPanel::scenarioIndex() const { return scenario_->currentIndex(); }

// 由主窗口设定默认场景：只改显示，不触发 scenarioChanged（避免重建两次仿真）
void ControlPanel::setScenarioIndex(int index) {
    if (scenario_ == nullptr || index < 0 || index >= scenario_->count()) return;
    const QSignalBlocker blocker(scenario_);
    scenario_->setCurrentIndex(index);
}

void ControlPanel::setRunning(bool running) {
    btnStart_->setEnabled(!running);
    btnPause_->setEnabled(running);
}

void ControlPanel::refresh(double) {
    if (sim_ == nullptr) return;

    // 收集并按 id 排序，保证表格行稳定
    std::vector<int> ids;
    ids.reserve(sim_->road.vehicles.size());
    for (const auto& kv : sim_->road.vehicles) ids.push_back(kv.first);
    std::sort(ids.begin(), ids.end());

    table_->setRowCount(static_cast<int>(ids.size()));
    double speedSum = 0.0;
    int r = 0;
    for (int id : ids) {
        const Vehicle& v = sim_->road.vehicles.at(id);
        const Vehicle* lead = SafetyChecker::following(sim_->road, v, sim_->idmParams, sim_->dt).leader;
        const double gap = lead ? lead->rearX() - v.x : -1.0;
        speedSum += v.v;

        const bool isEgo = v.isEgo;
        auto set = [&](int col, const QString& text,
                       const QColor& color = QColor()) {
            auto* item = table_->item(r, col);
            if (!item) {
                item = new QTableWidgetItem;
                item->setTextAlignment(Qt::AlignCenter);
                table_->setItem(r, col, item);
            }
            if (item->text() != text) item->setText(text);
            item->setForeground(color.isValid() ? QBrush(color) : QBrush());
            if (item->font().bold() != isEgo) {
                QFont font = item->font();
                font.setBold(isEgo);
                item->setFont(font);
            }
            item->setBackground(isEgo ? QBrush(theme::kAccentSoft) : QBrush());
        };

        set(0, isEgo ? QStringLiteral("● 0") : QString::number(v.id),
            isEgo ? theme::kAccent : theme::kText);
        set(1, QString::number(v.lane));
        set(2, QString::number(v.x, 'f', 1));
        set(3, QString::number(v.v, 'f', 2));
        set(4, lead ? QString::number(gap, 'f', 1) : QStringLiteral("—"));
        set(5, stateText(v.lcState),
            v.lcState == LaneChangeState::Changing ? theme::kWarn
            : v.lcState == LaneChangeState::Abort  ? theme::kDanger
                                                   : theme::kTextDim);
        if (isEgo) {
            QString reason;
            if (v.lcState == LaneChangeState::Abort)
                reason = QStringLiteral("目标车道风险升高，正在返回原车道");
            else if (v.crossing())
                reason = QStringLiteral("两条车道共同约束，目标车道 %1，进度 %2%")
                             .arg(v.targetLane).arg(qRound(100 * v.lcProgress));
            else if (v.lcCooldown > 0)
                reason = QStringLiteral("冷却剩余 %1 s").arg(v.lcCooldown, 0, 'f', 1);
            else {
                const auto choice = MOBIL::evaluate(sim_->road, v, sim_->idmParams, sim_->mobilParams);
                reason = !choice.safeLanes ? QStringLiteral("当前无满足间距和制动要求的相邻车道")
                    : QStringLiteral("当前最佳收益 %1 m/s²，阈值 %2 m/s²，%3")
                          .arg(choice.gain, 0, 'f', 3).arg(sim_->mobilParams.deltaAth)
                          .arg(choice.target < 0 ? QStringLiteral("保持车道")
                                                 : QStringLiteral("候选车道 %1").arg(choice.target));
            }
            table_->item(r, 5)->setToolTip(reason);
        } else table_->item(r, 5)->setToolTip({});
        if (lead) {
            const double closing = v.v - lead->v;
            const QString ttc = closing > 0 ? QString::number(gap / closing, 'f', 2) + " s" : "∞";
            table_->item(r, 4)->setToolTip(QStringLiteral("约束车辆 #%1 · TTC %2").arg(lead->id).arg(ttc));
        } else table_->item(r, 4)->setToolTip({});
        ++r;
    }

    const int n = static_cast<int>(ids.size());
    lblCount_->setText(QString::number(n));
    lblLC_->setText(QString::number(sim_->completedChanges));
    lblAvgV_->setText(QString::number(n > 0 ? speedSum / n : 0.0, 'f', 2));
}