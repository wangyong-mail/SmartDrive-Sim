#pragma once
#include <QElapsedTimer>
#include <QWidget>
#include "Road.h"

class QPainter;

// 道路 2.5D 透视视图：白蓝浅色智能座舱风格
// 单点透视：天空远山 → 路肩沥青 → 车道线 → 车辆（远→近）→ HUD/概览卡
class RoadView : public QWidget {
    Q_OBJECT
public:
    explicit RoadView(QWidget* parent = nullptr);

    void setRoad(const Road* road);      // 绑定要显示的道路（不持有所有权）
    void setViewLength(double meters);   // 一屏显示的纵向世界长度（米）
    void setPaused(bool paused);         // 暂停时同步刹车灯状态

protected:
    void paintEvent(QPaintEvent* event) override;

private:
    const Road* road_ = nullptr;
    double viewLength_ = 180.0;  // 可视窗口长度（米）
    bool paused_ = true;

    QElapsedTimer frameClock_;
    double brakeLight_ = 0.0;

    // ego 累计行驶里程（按实际 x 积分），驱动路面滚动
    double traveled_ = 0.0;
    double lastEgoX_ = 0.0;
    bool hasEgoX_ = false;
};