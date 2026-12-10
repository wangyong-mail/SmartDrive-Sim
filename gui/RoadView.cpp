#include "RoadView.h"
#include <QFont>
#include <QLinearGradient>
#include <QPainter>
#include <QPainterPath>
#include <QPen>
#include <QPointF>
#include <QPolygonF>
#include <QRadialGradient>
#include <algorithm>
#include <cmath>
#include <vector>
#include "Theme.h"

namespace {

QFont uiFont(int pixelSize, bool bold = false) {
    QFont f;
    f.setPixelSize(pixelSize);
    f.setBold(bold);
    return f;
}

QString stateText(LaneChangeState s) {
    switch (s) {
        case LaneChangeState::Keep:      return QStringLiteral("车道保持");
        case LaneChangeState::Changing:  return QStringLiteral("换道执行中");
        case LaneChangeState::WantLeft:  return QStringLiteral("拟向左换道");
        case LaneChangeState::WantRight: return QStringLiteral("拟向右换道");
        case LaneChangeState::Abort:     return QStringLiteral("换道中止");
    }
    return QStringLiteral("—");
}

// 车距颜色只用于界面显示，在红、橙、绿三个距离点之间连续过渡。
QColor followingGapColor(double meters) {
    constexpr double redDistance = 8.0;
    constexpr double orangeDistance = 20.0;
    constexpr double greenDistance = 45.0;
    const QColor red("#FF5757");
    const QColor orange("#FF9D32");
    const QColor green("#36CE89");
    const bool close = meters < orangeDistance;
    const QColor& from = close ? red : orange;
    const QColor& to = close ? orange : green;
    const double start = close ? redDistance : orangeDistance;
    const double end = close ? orangeDistance : greenDistance;
    const double ratio = std::clamp((meters - start) / (end - start), 0.0, 1.0);
    return QColor::fromRgbF(from.redF() + ratio * (to.redF() - from.redF()),
                           from.greenF() + ratio * (to.greenF() - from.greenF()),
                           from.blueF() + ratio * (to.blueF() - from.blueF()));
}

// 同一辆车在主画面和俯视图使用同一组车漆和车身比例。
struct CarStyle {
    QColor paint;
    double roofInset;
    double roofHeight;
    double cabinEnd;
    double rearAspect;
    bool boxTruck = false;
};

const CarStyle& carStyle(int id, bool ego) {
    static const CarStyle coupe{QColor("#DDA41E"), 23, 18, 74, 0.62};
    static const CarStyle traffic[] = {
        {QColor("#D9E1E9"), 22, 17, 70, 0.64},  // 轿车
        {QColor("#B9CEE0"), 0, 0, 0, 1.24, true}, // 厢式卡车
        {QColor("#769487"), 14, 9, 82, 0.83},   // SUV
        {QColor("#B85B57"), 20, 13, 89, 0.69},  // 两厢车
        {QColor("#859AB5"), 8, 5, 92, 0.98},    // 厢式面包车
    };
    return ego ? coupe : traffic[id % 5];
}

void drawTruckRear(QPainter& p, const QColor& color) {
    QLinearGradient panel(0, 0, 100, 0);
    panel.setColorAt(0.0, color.darker(125));
    panel.setColorAt(0.2, color.lighter(110));
    panel.setColorAt(1.0, color.darker(106));
    p.setPen(QPen(color.darker(157), 1.6));
    p.setBrush(panel);
    p.drawRoundedRect(QRectF(6, 3, 88, 76), 3, 3);
    p.drawRect(QRectF(11, 8, 78, 65));
    p.drawLine(QPointF(50, 8), QPointF(50, 73));
    p.drawLine(QPointF(44, 20), QPointF(44, 63));
    p.drawLine(QPointF(56, 20), QPointF(56, 63));
    p.setPen(Qt::NoPen);
    p.setBrush(QColor("#232C38"));
    p.drawRoundedRect(QRectF(7, 81, 86, 10), 2, 2);
    p.setBrush(QColor("#E84843"));
    p.drawRoundedRect(QRectF(9, 78, 14, 5), 1, 1);
    p.drawRoundedRect(QRectF(77, 78, 14, 5), 1, 1);
    p.setBrush(QColor("#E8EDF3"));
    p.drawRect(QRectF(41, 83, 18, 5));
}

void drawTruckTop(QPainter& p, const QColor& color) {
    p.setPen(Qt::NoPen);
    p.setBrush(color.darker(125));
    p.drawRoundedRect(QRectF(10, 2, 80, 35), 15, 7);
    p.setBrush(QColor("#263646"));
    p.drawRoundedRect(QRectF(18, 14, 64, 7), 9, 2);
    p.setBrush(color.lighter(117));
    p.setPen(QPen(color.darker(135), 4.0));
    p.drawRoundedRect(QRectF(5, 27, 90, 71), 6, 3);
    p.setPen(QPen(QColor("#EF655B"), 5.0));
    p.drawLine(QPointF(9, 94), QPointF(24, 94));
    p.drawLine(QPointF(76, 94), QPointF(91, 94));
}

// 车尾采用归一化坐标。收窄车顶、展开后肩，尾厢和保险杠各有独立的受光面。
void drawRearCar(QPainter& p, const QRectF& bounds, int id, bool ego, bool changing) {
    const CarStyle& style = carStyle(id, ego);
    const double roof = style.roofInset;
    const double top = style.roofHeight;
    p.save();
    p.translate(bounds.topLeft());
    p.scale(bounds.width() / 100.0, bounds.height() / 100.0);
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(14, 24, 39, 83));
    p.drawEllipse(QRectF(-5, 88, 110, 16));
    p.setBrush(QColor("#151C26"));
    p.drawRoundedRect(QRectF(8, 73, 15, 25), 4, 4);
    p.drawRoundedRect(QRectF(77, 73, 15, 25), 4, 4);
    if (style.boxTruck) {
        drawTruckRear(p, style.paint);
        p.restore();
        return;
    }
    p.drawRoundedRect(QRectF(3, top + 23, 12, 7), 3, 3);
    p.drawRoundedRect(QRectF(85, top + 23, 12, 7), 3, 3);

    QPainterPath body;
    body.moveTo(14, 91);
    body.cubicTo(5, 86, 6, 52, 13, 43);
    body.lineTo(roof, top + 5);
    body.quadTo(roof + 4, top, 50, top);
    body.quadTo(96 - roof, top, 100 - roof, top + 5);
    body.lineTo(87, 43);
    body.cubicTo(94, 52, 95, 86, 86, 91);
    body.closeSubpath();
    QLinearGradient finish(0, top, 0, 92);
    finish.setColorAt(0.0, style.paint.lighter(168));
    finish.setColorAt(0.46, style.paint.lighter(126));
    finish.setColorAt(0.52, style.paint);
    finish.setColorAt(0.77, style.paint.darker(130));
    finish.setColorAt(1.0, style.paint.darker(185));
    p.setBrush(finish);
    p.setPen(QPen(changing ? theme::kWarn : style.paint.darker(190), 1.0));
    p.drawPath(body);

    QPainterPath window;
    window.moveTo(roof + 4, top + 7);
    window.quadTo(50, top + 4, 96 - roof, top + 7);
    window.lineTo(82, 44);
    window.quadTo(50, 47, 18, 44);
    window.closeSubpath();
    QLinearGradient glass(0, top + 6, 0, 46);
    glass.setColorAt(0.0, QColor("#41536A"));
    glass.setColorAt(0.36, QColor("#283646"));
    glass.setColorAt(1.0, QColor("#111A26"));
    p.setPen(QPen(QColor("#17222F"), 1.2));
    p.setBrush(glass);
    p.drawPath(window);
    p.setPen(QPen(QColor(221, 240, 255, 104), 1.2));
    p.drawLine(QPointF(roof + 7, top + 9), QPointF(93 - roof, top + 9));
    p.setPen(QPen(style.paint.lighter(165), 0.9));
    p.drawLine(QPointF(15, 50), QPointF(85, 50));

    p.setPen(Qt::NoPen);
    p.setBrush(style.paint.darker(150));
    p.drawRoundedRect(QRectF(34, 60, 32, 13), 3, 3);
    if (bounds.width() >= 42) {
        p.setBrush(QColor("#CFDAE5"));
        p.drawRoundedRect(QRectF(39, 63, 22, 6), 1, 1);
        p.setBrush(QColor("#EC5A56"));
        p.drawRoundedRect(QRectF(40, 43, 20, 2), 1, 1);
    }

    p.setBrush(QColor("#1B232E"));
    p.drawRoundedRect(QRectF(12, 82, 76, 11), 3, 3);
    for (int side = 0; side < 2; ++side) {
        p.save();
        if (side == 1) {
            p.translate(100, 0);
            p.scale(-1, 1);
        }
        QPainterPath lamp;
        lamp.moveTo(9, 54);
        lamp.lineTo(31, 55);
        lamp.quadTo(29, 61, 24, 63);
        lamp.lineTo(11, 61);
        lamp.closeSubpath();
        p.setBrush(QColor("#90252A"));
        p.drawPath(lamp);
        p.setPen(QPen(QColor("#FF655E"), 2.2));
        p.drawLine(QPointF(11, 56), QPointF(28, 57));
        if (bounds.width() >= 55) {
            p.setPen(QPen(QColor("#8793A0"), 1.4));
            p.setBrush(QColor("#0F141B"));
            p.drawRoundedRect(QRectF(19, 86, 9, 5), 2, 2);
        }
        p.restore();
    }
    p.restore();
}

// 俯视图车头向上，前后风挡与车顶分开绘制。
void drawTopCar(QPainter& p, const QRectF& bounds, int id, bool ego) {
    const CarStyle& style = carStyle(id, ego);
    const double roof = style.roofInset;
    const double rear = style.cabinEnd;
    p.save();
    p.translate(bounds.topLeft());
    p.scale(bounds.width() / 100.0, bounds.height() / 100.0);
    if (style.boxTruck) {
        drawTruckTop(p, style.paint);
        p.restore();
        return;
    }
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(12, 20, 31, 165));
    p.drawRoundedRect(QRectF(1, 11, 98, 84), 18, 11);

    QPainterPath body;
    body.moveTo(50, 1);
    body.cubicTo(79, 1, 93, style.roofHeight * 0.28, 96, 20);
    body.lineTo(94, 83);
    body.quadTo(92, 98, 74, 99);
    body.lineTo(26, 99);
    body.quadTo(8, 98, 6, 83);
    body.lineTo(4, 20);
    body.cubicTo(7, style.roofHeight * 0.28, 21, 1, 50, 1);
    body.closeSubpath();
    QLinearGradient paint(0, 0, 100, 0);
    paint.setColorAt(0.0, style.paint.darker(155));
    paint.setColorAt(0.5, style.paint.lighter(147));
    paint.setColorAt(1.0, style.paint.darker(145));
    p.setPen(QPen(ego ? QColor("#ECF7FF") : style.paint.darker(180), ego ? 3.5 : 2.5));
    p.setBrush(paint);
    p.drawPath(body);

    p.setPen(Qt::NoPen);
    p.setBrush(QColor("#202C3A"));
    p.drawPolygon(QPolygonF{QPointF(13, 28), QPointF(87, 28),
                            QPointF(100 - roof, 45), QPointF(roof, 45)});
    p.drawPolygon(QPolygonF{QPointF(roof, rear - 11), QPointF(100 - roof, rear - 11),
                            QPointF(85, rear), QPointF(15, rear)});
    p.setBrush(QColor("#263646"));
    p.drawPolygon(QPolygonF{QPointF(11, 31), QPointF(roof - 3, 45),
                            QPointF(roof - 3, rear - 11), QPointF(12, rear)});
    p.drawPolygon(QPolygonF{QPointF(89, 31), QPointF(103 - roof, 45),
                            QPointF(103 - roof, rear - 11), QPointF(88, rear)});
    p.setPen(QPen(QColor("#F0F5FF"), 3.0));
    p.drawLine(QPointF(12, 13), QPointF(27, 8));
    p.drawLine(QPointF(73, 8), QPointF(88, 13));
    p.setPen(QPen(QColor("#FF645D"), 4.0));
    p.drawLine(QPointF(10, 91), QPointF(28, 95));
    p.drawLine(QPointF(72, 95), QPointF(90, 91));
    p.restore();
}

// 检测框：四角 L 形括标（HUD 风格，比整圈矩形更精致）
void drawCornerBrackets(QPainter& p, const QRectF& b, const QColor& col,
                        double arm) {
    QPen pen(col);
    pen.setWidthF(1.6);
    pen.setCapStyle(Qt::RoundCap);
    p.setPen(pen);
    p.setBrush(Qt::NoBrush);
    const QPointF corners[4] = {b.topLeft(), b.topRight(),
                                b.bottomLeft(), b.bottomRight()};
    const int sx[4] = {1, -1, 1, -1};
    const int sy[4] = {1, 1, -1, -1};
    for (int i = 0; i < 4; ++i) {
        const QPointF c = corners[i];
        p.drawLine(c, QPointF(c.x() + sx[i] * arm, c.y()));
        p.drawLine(c, QPointF(c.x(), c.y() + sy[i] * arm));
    }
}

// 单点透视投影：d 为相对相机的纵向深度（米），w 为相对道路中心的横向偏移（米）
// camW 为相机横向位置（跟随 ego 换道），所有世界横向坐标减去 camW 后再投影
struct Proj {
    double cx = 0.0;
    double horizonY = 0.0;
    double K = 0.0;
    double horizontalK = 0.0;
    double camW = 0.0;
    double yOf(double d) const { return horizonY + K / d; }
    double scale(double d) const { return horizontalK / d; }
    double xOf(double d, double w) const { return cx + (w - camW) * scale(d); }
};

// 换道时的平滑横向车道索引（0..n-1，可为小数）
double lateralLane(const Vehicle& v) {
    double lat = static_cast<double>(v.lane);
    if (v.lcState == LaneChangeState::Changing) {
        const double t = std::clamp(v.lcProgress, 0.0, 1.0);
        const double eased = t * t * (3.0 - 2.0 * t);
        lat += static_cast<double>(v.targetLane - v.lane) * eased;
    }
    return lat;
}

}  // namespace

RoadView::RoadView(QWidget* parent) : QWidget(parent) {
    setMinimumSize(560, 360);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    setAttribute(Qt::WA_OpaquePaintEvent, false);
}

void RoadView::setRoad(const Road* road) {
    road_ = road;
    update();
}

void RoadView::setViewLength(double meters) {
    viewLength_ = meters;
    update();
}

void RoadView::setPaused(bool paused) {
    paused_ = paused;
    update();
}

void RoadView::paintEvent(QPaintEvent*) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing, true);
    p.setRenderHint(QPainter::TextAntialiasing, true);

    const int W = width(), H = height();

    // 动画时钟：仅在未暂停时累计，暂停时刷新基准避免恢复后跳变
    if (!clockStarted_) {
        animClock_.start();
        lastNanos_ = 0;
        clockStarted_ = true;
    }
    const qint64 nowNanos = animClock_.nsecsElapsed();
    if (!paused_) {
        animTime_ += (nowNanos - lastNanos_) / 1.0e9;
    }
    lastNanos_ = nowNanos;

    if (road_ == nullptr || road_->lanes.empty()) {
        p.fillRect(rect(), theme::kBg);
        p.setPen(theme::kTextDim);
        p.setFont(uiFont(13));
        p.drawText(rect(), Qt::AlignCenter, QStringLiteral("等待仿真数据…"));
        return;
    }

    const int laneCount = static_cast<int>(road_->lanes.size());
    const double roadLength = road_->length;
    const double laneWidth = 3.5;
    const double halfRoad = laneCount * laneWidth / 2.0;

    const Vehicle* ego = road_->get(0);
    const Vehicle* lead = ego ? road_->leaderInLane(ego->lane, ego->x, ego->id) : nullptr;
    const double gapMeters = lead ? lead->rearX() - ego->x : 0.0;
    const QString gap = lead ? QStringLiteral("%1 m").arg(gapMeters, 0, 'f', 1)
                             : QStringLiteral("—");
    const QColor gapColor = followingGapColor(gapMeters);
    const QColor gapTextColor = lead ? gapColor.darker(165) : theme::kTextDim;

    // 累计 ego 实际行驶里程，用于路面滚动相位
    if (ego) {
        if (hasEgoX_ && ego->x > lastEgoX_) {
            traveled_ += ego->x - lastEgoX_;
        }
        lastEgoX_ = ego->x;
        hasEgoX_ = true;
    }

    // ---------- 投影参数：相机在 ego 车尾后方 ----------
    Proj pr;
    pr.cx = W / 2.0;
    pr.horizonY = H * 0.30;
    const double nearD = 3.0;
    const double farD = 230.0;
    pr.K = (H * 0.96 - pr.horizonY) * nearD;
    constexpr double egoRearDepth = 4.4;
    constexpr double egoWidthFraction = 0.30;
    const double egoWidthMeters = ego ? ego->width : 1.8;
    pr.horizontalK = W * egoWidthFraction * egoRearDepth / egoWidthMeters;
    const double camX = ego ? ego->rearX() - egoRearDepth : 0.0;

    // 相机横向跟随 ego，换道时本车保持水平居中。
    const double egoWorldW = ego
        ? (lateralLane(*ego) - (laneCount - 1) / 2.0) * laneWidth
        : 0.0;
    pr.camW = egoWorldW;

    // ---------- 天空 ----------
    QLinearGradient sky(0, 0, 0, pr.horizonY + 10);
    sky.setColorAt(0.0, QColor("#CFE2FA"));
    sky.setColorAt(0.7, QColor("#EAF2FE"));
    sky.setColorAt(1.0, QColor("#F6FAFF"));
    p.fillRect(QRectF(0, 0, W, pr.horizonY + 10), sky);

    // 远山（两层固定形状）
    auto ridge = [&](double baseY, double amp, const QColor& col, int seed) {
        QPolygonF poly;
        poly << QPointF(-20, baseY);
        const int peaks = 7;
        for (int i = 0; i <= peaks; ++i) {
            const double x = W * static_cast<double>(i) / peaks;
            const double h = amp * (0.45 + 0.55 * std::sin(seed * 12.9 + i * 2.1));
            poly << QPointF(x, baseY - h);
        }
        poly << QPointF(W + 20, baseY) << QPointF(W + 20, baseY + 30)
             << QPointF(-20, baseY + 30);
        p.setPen(Qt::NoPen);
        p.setBrush(col);
        p.drawPolygon(poly);
    };
    ridge(pr.horizonY + 6, H * 0.075, QColor(180, 202, 230, 150), 1);
    ridge(pr.horizonY + 14, H * 0.05, QColor(198, 216, 238, 170), 4);

    // ---------- 地面 ----------
    QLinearGradient ground(0, pr.horizonY, 0, H);
    ground.setColorAt(0.0, QColor("#E6EEF9"));
    ground.setColorAt(1.0, QColor("#D2DEEC"));
    p.fillRect(QRectF(0, pr.horizonY, W, H - pr.horizonY), ground);

    // ---------- 路肩（比路面略宽的暗带）----------
    QPolygonF shoulder;
    const double shoulderW = halfRoad + 0.75;
    shoulder << QPointF(pr.xOf(nearD, -shoulderW), pr.yOf(nearD))
             << QPointF(pr.xOf(farD, -shoulderW), pr.yOf(farD))
             << QPointF(pr.xOf(farD, shoulderW), pr.yOf(farD))
             << QPointF(pr.xOf(nearD, shoulderW), pr.yOf(nearD));
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(108, 126, 150));
    p.drawPolygon(shoulder);

    // ---------- 沥青路面 ----------
    QPolygonF road;
    road << QPointF(pr.xOf(nearD, -halfRoad), pr.yOf(nearD))
         << QPointF(pr.xOf(farD, -halfRoad), pr.yOf(farD))
         << QPointF(pr.xOf(farD, halfRoad), pr.yOf(farD))
         << QPointF(pr.xOf(nearD, halfRoad), pr.yOf(nearD));
    QLinearGradient asphalt(0, pr.yOf(nearD), 0, pr.yOf(farD));
    asphalt.setColorAt(0.0, QColor("#63738A"));
    asphalt.setColorAt(0.55, QColor("#8497AE"));
    asphalt.setColorAt(1.0, QColor("#B7C5D6"));
    p.setBrush(asphalt);
    p.setPen(Qt::NoPen);
    p.drawPolygon(road);

    // 车道虚线：按世界坐标固定在地面上，再换算成相对相机的深度，
    // 相机前进时虚线从远处滚向 ego（近大远小）
    const double dashSpacing = 9.0;
    p.setPen(Qt::NoPen);
    for (int k = 1; k < laneCount; ++k) {
        // 虚线位于车道分界处（两车道中心的中点），ego 在车道中央、左右各一条
        const double w = (static_cast<double>(k) - laneCount / 2.0) * laneWidth;
        const double firstWx = std::floor(camX / dashSpacing) * dashSpacing;
        for (double wx = firstWx; wx < camX + farD; wx += dashSpacing) {
            const double d = wx - camX;
            if (d < nearD) continue;
            const double d2 = std::min(d + 3.0, farD);
            const double half = 0.10;   // 固定世界宽度，透视自然近宽远窄
            QPolygonF dash;
            dash << QPointF(pr.xOf(d, w - half), pr.yOf(d))
                 << QPointF(pr.xOf(d2, w - half), pr.yOf(d2))
                 << QPointF(pr.xOf(d2, w + half), pr.yOf(d2))
                 << QPointF(pr.xOf(d, w + half), pr.yOf(d));
            const int alpha = static_cast<int>(std::clamp(
                235.0 * std::sqrt(nearD / d), 95.0, 235.0));
            p.setBrush(QColor(255, 255, 255, alpha));
            p.drawPolygon(dash);
        }
    }

    // 道路边线
    for (double edge : {-halfRoad, halfRoad}) {
        QPen edgePen(QColor(255, 255, 255, 230));
        edgePen.setWidthF(2.0);
        edgePen.setCapStyle(Qt::RoundCap);
        p.setPen(edgePen);
        p.drawLine(QPointF(pr.xOf(nearD, edge), pr.yOf(nearD)),
                   QPointF(pr.xOf(farD, edge), pr.yOf(farD)));
    }

    // 远处雾化，融入天际
    QLinearGradient haze(0, pr.horizonY, 0, pr.horizonY + H * 0.18);
    haze.setColorAt(0.0, QColor(246, 250, 255, 130));
    haze.setColorAt(1.0, QColor(246, 250, 255, 0));
    p.fillRect(QRectF(0, pr.horizonY, W, H * 0.18), haze);

    // ---------- 路面滚动：柔和周期明暗纹理，随里程平滑滚向 ego ----------
    // 用纵向渐变 + 余弦软脉冲替代硬边光带，避免出现一条条残影
    {
        QPainterPath roadClip;
        roadClip.addPolygon(road);
        p.save();
        p.setClipPath(roadClip, Qt::IntersectClip);

        const double period = 14.0;
        const double pi = 3.14159265358979323846;
        const double yTop = pr.yOf(farD);
        const double yBot = pr.yOf(nearD);
        QLinearGradient smooth(0, yBot, 0, yTop);
        const int stopCount = 48;
        for (int i = 0; i <= stopCount; ++i) {
            const double y = yBot + (yTop - yBot) * i / stopCount;
            const double d = pr.K / (y - pr.horizonY);
            const double phase = std::fmod((d + traveled_) / period, 1.0);
            const double q = 0.5 + 0.5 * std::cos(2.0 * pi * phase);
            const double bell = q * q;                 // 软脉冲，边缘无硬切
            const double fade = std::clamp(nearD / d, 0.0, 1.0);
            const int alpha = static_cast<int>(46.0 * bell * fade);
            smooth.setColorAt(static_cast<double>(i) / stopCount,
                              QColor(255, 255, 255, alpha));
        }
        p.fillRect(QRectF(0, yTop, W, yBot - yTop + 1.0), smooth);
        p.restore();
    }

    // ---------- 车辆（远→近，painter 算法）----------
    struct Item {
        const Vehicle* v;
        double d;
    };
    std::vector<Item> items;
    items.reserve(road_->vehicles.size());
    for (const auto& kv : road_->vehicles) {
        if (kv.second.id == 0) continue;
        const double d = kv.second.rearX() - camX;
        if (d >= nearD && d <= farD) items.push_back({&kv.second, d});
    }
    std::sort(items.begin(), items.end(),
              [](const Item& a, const Item& b) { return a.d > b.d; });

    for (const Item& it : items) {
        const Vehicle& v = *it.v;
        const double lat = lateralLane(v);
        const double w = (lat - (laneCount - 1) / 2.0) * laneWidth;
        const QPointF c(pr.xOf(it.d, w), pr.yOf(it.d));

        const double spriteW = v.width * pr.scale(it.d);
        const double spriteH = spriteW * carStyle(v.id, false).rearAspect;
        const QRectF body(c.x() - spriteW / 2.0, c.y() - spriteH * 0.98,
                          spriteW, spriteH);
        const bool changing = (v.lcState == LaneChangeState::Changing);

        if (&v == lead) {
            const double margin = std::clamp(spriteW * 0.10, 1.0, 8.0);
            const QRectF box = body.adjusted(-margin, -margin, margin, margin);
            drawCornerBrackets(p, box, gapColor,
                               std::clamp(spriteW * 0.22, 2.0, 12.0));
        }

        drawRearCar(p, body, v.id, false, changing);

        if (&v == lead && spriteW > 48.0) {
            p.setFont(uiFont(10, true));
            p.setPen(theme::kTextDim);
            p.drawText(QRectF(c.x() - 30.0, body.bottom() + 2.0, 60.0, 14.0),
                       Qt::AlignCenter, QString::number(v.id));
        }
    }

    // 本车和周围车辆都以车尾接地点定位，使用相同的透视比例。
    const double egoW = egoWidthMeters * pr.scale(egoRearDepth);
    const double egoH = egoW * carStyle(0, true).rearAspect;
    const QPointF egoPt(pr.xOf(egoRearDepth, egoWorldW),
                        pr.yOf(egoRearDepth) - egoH * 0.48);
    const QRectF egoBody(egoPt.x() - egoW / 2.0, egoPt.y() - egoH / 2.0,
                         egoW, egoH);
    const double egoSpeed = ego ? ego->v : 0.0;

    // ---- 速度线：向车尾两侧掠过的短亮线，强调 ego 正在前进 ----
    if (!paused_ && egoSpeed > 4.0) {
        QPen streak;
        streak.setCapStyle(Qt::RoundCap);
        for (int side : {-1, 1}) {
            for (int i = 0; i < 3; ++i) {
                const double phase =
                    std::fmod(animTime_ * 1.55 + i / 3.0, 1.0);
                const double yy = egoPt.y() + 30.0 + phase * 215.0;
                const double xx =
                    egoPt.x() + side * (egoW * 0.78 + phase * egoW * 1.75);
                const double len = 12.0 + phase * 26.0;
                const int alpha = static_cast<int>((1.0 - phase) * 95);
                streak.setColor(QColor(110, 155, 225, alpha));
                streak.setWidthF(2.0 + phase * 1.6);
                p.setPen(streak);
                p.drawLine(QPointF(xx, yy),
                           QPointF(xx + side * len * 0.35, yy + len));
            }
        }
    }

    // ---- 刹车辉光：减速时车尾泛起红光 ----
    const bool braking = ego && ego->a < -0.12;
    if (braking) {
        QRadialGradient brakeGlow(egoPt, egoW * 1.25);
        brakeGlow.setColorAt(0.0, QColor(235, 60, 70, 85));
        brakeGlow.setColorAt(0.55, QColor(235, 60, 70, 25));
        brakeGlow.setColorAt(1.0, QColor(235, 60, 70, 0));
        p.setPen(Qt::NoPen);
        p.setBrush(brakeGlow);
        p.drawEllipse(egoPt, egoW * 1.25, egoW * 1.25);
    }

    // ---- 悬挂起伏：仅极轻微上下平移，无任何横向/缩放动作 ----
    const double bobFreq = 3.2 + egoSpeed * 0.14;
    const double bobY = std::sin(animTime_ * bobFreq) * 1.2;

    p.save();
    p.translate(0.0, bobY);

    // 径向辉光
    QRadialGradient glow(egoPt, egoW * 1.5);
    glow.setColorAt(0.0, QColor(47, 124, 246, 70));
    glow.setColorAt(0.6, QColor(47, 124, 246, 18));
    glow.setColorAt(1.0, QColor(47, 124, 246, 0));
    p.setPen(Qt::NoPen);
    p.setBrush(glow);
    p.drawEllipse(egoPt, egoW * 1.5, egoW * 1.5);

    // 雷达环（脉冲呼吸 + 透视压扁）
    for (int k = 0; k < 2; ++k) {
        const double wave = std::sin(animTime_ * 2.3 + k * 1.5);
        const double rx = egoW * (0.75 + 0.55 * k) * (1.0 + 0.045 * wave);
        const double ry = rx * 0.36;
        const int alpha = static_cast<int>(
            std::clamp(95.0 - 22.0 * k + 24.0 * wave, 40.0, 130.0));
        QPen ring(QColor(47, 124, 246, alpha));
        ring.setWidthF(1.5);
        p.setPen(ring);
        p.setBrush(QColor(47, 124, 246, 10));
        p.drawEllipse(egoPt, rx, ry);
    }

    if (ego) {
        drawRearCar(p, egoBody, 0, true,
                    ego->lcState == LaneChangeState::Changing);
        // EGO 徽标
        p.setFont(uiFont(10, true));
        const QString tag = QStringLiteral("EGO");
        const double bw = p.fontMetrics().horizontalAdvance(tag) + 16.0;
        const QRectF badge(egoPt.x() - bw / 2.0, egoBody.top() - 22.0, bw, 17.0);
        p.setPen(Qt::NoPen);
        p.setBrush(theme::kAccent);
        p.drawRoundedRect(badge, 8.0, 8.0);
        p.setPen(QColor("#FFFFFF"));
        p.drawText(badge, Qt::AlignCenter, tag);
    } else {
        p.setPen(theme::kDanger);
        p.setFont(uiFont(13, true));
        p.drawText(QRectF(egoPt.x() - 120, egoPt.y() - 14, 240, 24),
                   Qt::AlignCenter, QStringLiteral("ego 已驶出道路"));
    }

    p.restore();

    // ---------- 顶部仪表：车速、车距和换道状态 ----------
    if (ego) {
        const QRectF dash(W / 2.0 - 142.0, 12.0, 284.0, 80.0);
        p.setPen(QPen(QColor(255, 255, 255, 235), 1.0));
        p.setBrush(QColor(246, 250, 255, 230));
        p.drawRoundedRect(dash, 15.0, 15.0);

        const double center = dash.center().x();
        const QRectF left(dash.left() + 8.0, dash.top(), 78.0, 80.0);
        const QRectF right(dash.right() - 86.0, dash.top(), 78.0, 80.0);
        p.setFont(uiFont(11));
        p.setPen(theme::kTextDim);
        p.drawText(left.translated(0, 15).adjusted(0, 0, 0, -60),
                   Qt::AlignCenter, QStringLiteral("前车间距"));
        p.drawText(right.translated(0, 15).adjusted(0, 0, 0, -60),
                   Qt::AlignCenter, QStringLiteral("换道状态"));
        p.drawText(QRectF(center - 45, dash.top() + 56, 90, 16),
                   Qt::AlignCenter, QStringLiteral("km/h"));

        p.setFont(uiFont(14, true));
        p.setPen(gapTextColor);
        p.drawText(left.translated(0, 37).adjusted(0, 0, 0, -56), Qt::AlignCenter, gap);
        p.setPen(ego->lcState == LaneChangeState::Changing ? theme::kWarn : theme::kText);
        p.drawText(right.translated(0, 37).adjusted(0, 0, 0, -56),
                   Qt::AlignCenter, stateText(ego->lcState));
        p.setFont(uiFont(39, true));
        p.setPen(theme::kText);
        p.drawText(QRectF(center - 48, dash.top() + 5, 96, 51), Qt::AlignCenter,
                   QString::number(ego->v * 3.6, 'f', 0));
    }

    // ---------- 右上角：智能车周围的实时俯视图 ----------
    if (ego) {
        constexpr double ahead = 60.0;
        constexpr double behind = 20.0;
        const QRectF card(W - 190.0, 98.0, 174.0, 242.0);
        p.setPen(QPen(theme::kStroke, 1.0));
        p.setBrush(QColor(246, 250, 255, 244));
        p.drawRoundedRect(card, 14.0, 14.0);

        p.setFont(uiFont(13, true));
        p.setPen(theme::kText);
        p.drawText(card.adjusted(12, 7, -12, -216), Qt::AlignVCenter,
                   QStringLiteral("实时俯视图"));
        p.setFont(uiFont(10));
        p.setPen(theme::kTextDim);
        p.drawText(card.adjusted(12, 7, -12, -216),
                   Qt::AlignRight | Qt::AlignVCenter, QStringLiteral("↑ 行驶方向"));

        const QRectF map = card.adjusted(12, 36, -12, -26);
        QPainterPath mapClip;
        mapClip.addRoundedRect(map, 8.0, 8.0);
        p.save();
        p.setClipPath(mapClip);
        p.fillRect(map, QColor("#334862"));

        const double lanePixels = map.width() / laneCount;
        const double pixelsPerMeter = map.height() / (ahead + behind);
        const auto mapY = [&](double x) {
            return map.top() + (ego->x + ahead - x) * pixelsPerMeter;
        };
        const double roadTop = std::max(map.top(), mapY(roadLength));
        const double roadBottom = std::min(map.bottom(), mapY(0.0));
        p.fillRect(QRectF(map.left(), roadTop, map.width(), roadBottom - roadTop),
                   QColor("#465D79"));
        p.setPen(QPen(QColor(225, 237, 250, 145), 1.0, Qt::DashLine));
        for (int lane = 1; lane < laneCount; ++lane) {
            const double x = map.left() + lane * lanePixels;
            p.drawLine(QPointF(x, roadTop + 4.0), QPointF(x, roadBottom - 4.0));
        }

        const auto mapX = [&](const Vehicle& vehicle) {
            return map.left() + (lateralLane(vehicle) + 0.5) * lanePixels;
        };
        if (lead && gapMeters > 0.0) {
            const QPointF start(mapX(*ego), mapY(ego->x));
            const QPointF end(mapX(*lead), mapY(lead->rearX()));
            p.setPen(QPen(gapColor, 1.3));
            p.drawLine(start, end);
            p.drawLine(start + QPointF(-5, 0), start + QPointF(5, 0));
            if (end.y() >= map.top())
                p.drawLine(end + QPointF(-5, 0), end + QPointF(5, 0));
        }

        const auto drawCar = [&](const Vehicle& vehicle, bool highlighted) {
            if (vehicle.x < ego->x - behind || vehicle.rearX() > ego->x + ahead)
                return;
            const double carHeight = vehicle.length * pixelsPerMeter;
            const double carWidth = vehicle.width * pixelsPerMeter * 1.8;
            const QRectF body(mapX(vehicle) - carWidth / 2.0, mapY(vehicle.x),
                              carWidth, carHeight);
            drawTopCar(p, body, vehicle.id, highlighted);
            if (&vehicle == lead)
                drawCornerBrackets(p, body.adjusted(-2, -2, 2, 2), gapColor, 3.0);
        };
        for (const auto& entry : road_->vehicles) {
            if (entry.second.id != ego->id)
                drawCar(entry.second, false);
        }
        drawCar(*ego, true);
        p.restore();

        p.setPen(theme::kTextDim);
        p.drawText(card.adjusted(12, 218, -12, -4), Qt::AlignVCenter,
                   QStringLiteral("前 60 m · 后 20 m"));
        p.setFont(uiFont(11, true));
        p.setPen(gapTextColor);
        p.drawText(card.adjusted(12, 218, -12, -4), Qt::AlignRight | Qt::AlignVCenter, gap);
    }

    // ---------- 底部浮动：全路段概览卡 ----------
    const QRectF miniCard(16.0, H - 66.0, W - 32.0, 52.0);
    p.setPen(QPen(theme::kStroke, 1.0));
    p.setBrush(QColor(255, 255, 255, 238));
    p.drawRoundedRect(miniCard, 12.0, 12.0);

    const double trackY = miniCard.bottom() - 14.0;
    const double x0 = miniCard.left() + 18.0;
    const double x1 = miniCard.right() - 18.0;
    const double trackW = x1 - x0;

    p.setPen(Qt::NoPen);
    p.setBrush(QColor(214, 224, 238));
    p.drawRoundedRect(QRectF(x0, trackY - 3.0, trackW, 6.0), 3.0, 3.0);

    // 视窗高亮
    const double viewLen = std::min(viewLength_, roadLength);
    double viewStart = ego ? ego->x - viewLen * 0.32 : 0.0;
    viewStart = std::clamp(viewStart, 0.0, std::max(0.0, roadLength - viewLen));
    const double vx0 = x0 + std::clamp(viewStart / roadLength, 0.0, 1.0) * trackW;
    const double vx1 =
        x0 + std::clamp((viewStart + viewLen) / roadLength, 0.0, 1.0) * trackW;
    p.setBrush(QColor(47, 124, 246, 60));
    p.drawRoundedRect(QRectF(vx0, trackY - 6.0, std::max(10.0, vx1 - vx0), 12.0),
                      5.0, 5.0);

    for (const auto& kv : road_->vehicles) {
        const Vehicle& v = kv.second;
        const double t = std::clamp(v.x / roadLength, 0.0, 1.0);
        const QPointF d(x0 + t * trackW, trackY);
        if (v.id == 0) {
            p.setPen(QPen(QColor(47, 124, 246, 120), 1.2));
            p.setBrush(Qt::NoBrush);
            p.drawEllipse(d, 7.0, 7.0);
            p.setPen(Qt::NoPen);
            p.setBrush(theme::kAccent);
            p.drawEllipse(d, 3.8, 3.8);
        } else {
            p.setPen(Qt::NoPen);
            p.setBrush(QColor(150, 166, 188));
            p.drawEllipse(d, 2.3, 2.3);
        }
    }

    p.setFont(uiFont(10));
    p.setPen(theme::kTextDim);
    p.drawText(QPointF(x0, miniCard.top() + 16.0),
               QStringLiteral("全路段 0–%1 m").arg(roadLength, 0, 'f', 0));
    const QString info = QStringLiteral("视窗 %1 m · 起点 %2 m")
                             .arg(viewLen, 0, 'f', 0)
                             .arg(viewStart, 0, 'f', 0);
    p.drawText(QPointF(x1 - p.fontMetrics().horizontalAdvance(info),
                       miniCard.top() + 16.0),
               info);

    // ---------- 暂停遮罩 ----------
    if (paused_) {
        p.fillRect(rect(), QColor(234, 241, 249, 150));

        const QString t1 = QStringLiteral("已暂停");
        const QString t2 = QStringLiteral("按空格或点击「开始」继续仿真");
        p.setFont(uiFont(15, true));
        const int w1 = p.fontMetrics().horizontalAdvance(t1);
        p.setFont(uiFont(11));
        const int w2 = p.fontMetrics().horizontalAdvance(t2);
        const double pw = std::max(w1, w2) + 56.0;
        const QRectF pill(W / 2.0 - pw / 2.0, H * 0.42, pw, 62.0);

        p.setPen(QPen(theme::kStroke, 1.0));
        p.setBrush(QColor(255, 255, 255, 245));
        p.drawRoundedRect(pill, 14.0, 14.0);

        p.setFont(uiFont(15, true));
        p.setPen(theme::kText);
        p.drawText(QRectF(pill.left(), pill.top() + 9.0, pill.width(), 22.0),
                   Qt::AlignCenter, t1);
        p.setFont(uiFont(11));
        p.setPen(theme::kTextDim);
        p.drawText(QRectF(pill.left(), pill.top() + 33.0, pill.width(), 18.0),
                   Qt::AlignCenter, t2);
    }
}
