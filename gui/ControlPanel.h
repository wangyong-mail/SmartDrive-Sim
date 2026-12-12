#pragma once
#include <QWidget>
#include <unordered_map>
#include <vector>
#include "Simulation.h"

class QTableWidget;
class QDoubleSpinBox;
class QSlider;
class QLabel;
class QComboBox;
class QPushButton;
class QGridLayout;

// 左侧控制面板：
// 运行控制 → 运行指标 → 参数调节（滑杆+数值联动）→ 车辆实时数据
class ControlPanel : public QWidget {
    Q_OBJECT
public:
    explicit ControlPanel(QWidget* parent = nullptr);

    void bind(Simulation* sim);       // 绑定仿真对象并以其参数初始化控件
    void refresh(double simTime);     // 每个仿真步刷新表格与指标
    void setRunning(bool running);    // 更新开始/暂停按钮状态
    int scenarioIndex() const;        // 当前选择的场景编号
    void setScenarioIndex(int index); // 由外部（主窗口）设定默认场景，不触发信号

signals:
    void startRequested();
    void pauseRequested();
    void stepRequested();
    void resetRequested();
    void scenarioChanged(int index);

private slots:
    void applyParams();
    void restoreDefaults();

private:
    // 一个参数 = 一条滑杆 + 一个数值框，双向联动
    struct ParamRow {
        QSlider* slider = nullptr;
        QDoubleSpinBox* spin = nullptr;
        double defaultValue = 0.0;
    };

    void addParamRow(QGridLayout* grid, int row, ParamRow& rowRef,
                     const QString& text, const QString& tip, double min,
                     double max, double step, int decimals, double value);

    Simulation* sim_ = nullptr;

    QComboBox* scenario_ = nullptr;
    QTableWidget* table_ = nullptr;
    QPushButton* btnStart_ = nullptr;
    QPushButton* btnPause_ = nullptr;

    ParamRow pT_;
    ParamRow pA_;
    ParamRow pB_;
    ParamRow pS0_;
    ParamRow pPolite_;
    ParamRow pAth_;
    ParamRow pBSafe_;

    QLabel* lblCount_ = nullptr;
    QLabel* lblLC_ = nullptr;
    QLabel* lblAvgV_ = nullptr;

    long laneChanges_ = 0;
    std::unordered_map<int, bool> prevChanging_;
};