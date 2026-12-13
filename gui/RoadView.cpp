#include "RoadView.h"
#include "SafetyChecker.h"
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

using theme::drawGlassCard;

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
struct CarArt {
    QPixmap rear;
    QPixmap top;
    double aspect;

    explicit CarArt(const QString& name)
        : rear(":/assets/" + name + ".png"), top(":/assets/" + name + "-top.png"),
          aspect(double(rear.height()) / rear.width()) {}
};

const CarArt& carArt(int id) {
    static const CarArt ego("ego");
    static const CarArt traffic[] = {CarArt("sedan"), CarArt("truck"), CarArt("suv"),
                                     CarArt("hatch"), CarArt("van")};
    return id == 0 ? ego : traffic[id % 5];
}

void drawRearCar(QPainter& p, const QRectF& body, const Vehicle& car, double brake = 0) {
    p.save();
    const double w = body.width();
    p.translate(body.center().x(), body.bottom());
    p.scale(w, w * .16);
    QRadialGradient shadow(0, 0, .59);
    shadow.setColorAt(0, QColor(3, 38, 89, 180));
    shadow.setColorAt(.63, QColor(6, 43, 94, 104));
    shadow.setColorAt(1, Qt::transparent);
    p.fillRect(QRectF(-.6, -.6, 1.2, 1.2), shadow);
    p.restore();
    const QPixmap& rear = carArt(car.id).rear;
    p.drawPixmap(body, rear, rear.rect());
    if (brake > .01) {
        const double y = body.top() + .51 * body.height();
        for (double side : {-1., 1.}) {
            QRadialGradient glow(body.center().x() + side * w * .33, y, w * .13);
            glow.setColorAt(0, QColor(255, 32, 56, int(215 * brake)));
            glow.setColorAt(1, Qt::transparent);
            p.fillRect(body, glow);
        }
    }
    if (car.lcState == LaneChangeState::Changing && std::fmod(car.lcProgress * 4, 1.) < .6) {
        const double side = car.targetLane < car.lane ? -1 : 1;
        p.setPen(Qt::NoPen);
        p.setBrush(QColor("#FFAE18"));
        p.drawEllipse(body.center() + QPointF(side * w * .37, 0), .033 * w, .019 * w);
    }
}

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

// 后视图按车头净距缩放。并排车辆从后车变成前车后，保持提示直至其车尾通过。
void drawMirror(QPainter& p, QRectF card, const Simulation& sim, const Vehicle& ego, int side) {
    const int lane = ego.lane + side;
    const auto& road = sim.road;
    const auto rear = SafetyChecker::rearTraffic(road, ego, lane, sim.idmParams, sim.mobilParams.bSafe);
    const auto* front = road.leaderInLane(lane, ego.x, ego.id);
    const bool alongside = (front && front->rearX() <= ego.x) || (rear.car && rear.gap <= 0);
    const bool visible = rear.car && rear.gap <= 120;
    const bool danger = alongside || (visible && rear.blocksEntry);
    const QColor ink = danger ? theme::kDanger : theme::kText;
    p.save();
    drawGlassCard(p, card, 15);
    p.setFont(uiFont(13, true));
    p.setPen(theme::kText);
    p.drawText(card.adjusted(10, 4, -10, -card.height()+25), Qt::AlignVCenter,
               side < 0 ? QStringLiteral("左后") : QStringLiteral("右后"));
    QString status;
    if (!road.validLane(lane)) status = "道路边界";
    else if (alongside) status = "并排 · 勿并线";
    else if (!visible) status = "120 m 内无车";
    else if (danger && rear.closing > 0)
        status = ego.lcState == LaneChangeState::Keep ? "后车逼近 · 暂缓" : "后车逼近";
    else if (danger) status = "后距不足";
    else status = rear.closing > 0.1 ? "后车接近" : "后车跟随";
    p.setPen(ink);
    p.setFont(uiFont(12, danger));
    p.drawText(card.adjusted(10, 4, -10, -card.height()+25), Qt::AlignRight | Qt::AlignVCenter, status);
    const QRectF mirror = card.adjusted(8, 28, -8, -24);
    QPainterPath clip;
    clip.addRoundedRect(mirror, 7, 7);
    p.save();
    p.setClipPath(clip);
    QLinearGradient sky(mirror.topLeft(), mirror.bottomLeft());
    sky.setColorAt(0, QColor("#96CCEF"));
    sky.setColorAt(.30, QColor("#E5F2FA"));
    sky.setColorAt(.31, QColor("#68849A"));
    sky.setColorAt(1, QColor("#354F66"));
    p.fillRect(mirror, sky);
    const double cx = mirror.center().x(), h = mirror.height();
    p.setPen(QPen(QColor(255,255,255,190), 1.5));
    for (int d : {-1,1})
        p.drawLine(QPointF(cx+d*5, mirror.top()+h*.31), QPointF(cx+d*mirror.width()*.46, mirror.bottom()));
    if (visible && !alongside) {
        const double size = h * (.20 + 1.1 / (1 + rear.gap / 16));
        const double y = mirror.top() + h*.32 + size*.23;
        p.setPen(Qt::NoPen);
        p.setBrush(QColor("#142E47"));
        p.drawRoundedRect(QRectF(cx-size*.36, y-size*.26, size*.72, size*.43), 3, 3);
        p.setBrush(danger ? QColor("#FF996C") : QColor("#DDEAF5"));
        p.drawRoundedRect(QRectF(cx-size*.5, y, size, size*.32), 3, 3);
        p.setBrush(Qt::white);
        for (int d : {-1,1}) p.drawEllipse(QPointF(cx+d*size*.33,y+size*.12),size*.09,size*.055);
    }
    p.restore();
    p.setFont(uiFont(12, true));
    p.setPen(ink);
    QString detail = "—";
    if (alongside) detail = "侧方有车";
    else if (visible)
        detail = QStringLiteral("%1 m   %2%3 km/h").arg(rear.gap,0,'f',1)
                     .arg(rear.closing > 0 ? "+" : "").arg(rear.closing*3.6,0,'f',1);
    p.drawText(card.adjusted(5, card.height()-24, -5, 0), Qt::AlignCenter, detail);
    p.restore();
}


}  // namespace

RoadView::RoadView(QWidget* parent) : QWidget(parent) {
    setMinimumSize(560, 360);
    setAttribute(Qt::WA_OpaquePaintEvent);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);

}

void RoadView::setSimulation(const Simulation* sim) {
    sim_ = sim;
    road_ = &sim->road;
    brakeLight_ = 0.0;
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
    p.setRenderHints(QPainter::Antialiasing | QPainter::SmoothPixmapTransform);
    p.setRenderHint(QPainter::TextAntialiasing, true);

    const int W = width(), H = height();

    if (!frameClock_.isValid())
        frameClock_.start();
    const double elapsed = std::clamp(frameClock_.restart() / 1000.0, 0.0, 0.1);

    if (road_ == nullptr || road_->lanes.empty()) {
        p.fillRect(rect(), theme::kBg);
        p.setPen(theme::kTextDim);
        p.setFont(uiFont(13));
        p.drawText(rect(), Qt::AlignCenter, QStringLiteral("等待仿真数据…"));
        return;
    }

    const int laneCount = static_cast<int>(road_->lanes.size());
    const double roadLength = road_->length;
    const double laneWidth = road_->lanes.front().width;
    const double halfRoad = laneCount * laneWidth / 2.0;

    const Vehicle* ego = road_->ego();
    const Vehicle* lead = ego ? SafetyChecker::following(*road_, *ego, sim_->idmParams, sim_->dt).leader : nullptr;
    const double gapMeters = lead ? lead->rearX() - ego->x : 0.0;
    const QString gap = lead ? QStringLiteral("%1 m").arg(gapMeters, 0, 'f', 1)
                             : QStringLiteral("—");
    const QColor gapColor = followingGapColor(gapMeters);
    const QColor gapTextColor = lead ? gapColor.darker(170) : theme::kTextDim;

    // 累计 ego 实际行驶里程，用于路面滚动相位
    const double traveled = ego ? ego->x : 0;

    // ---------- 投影参数：相机在 ego 车尾后方 ----------
    Proj pr;
    pr.cx = W / 2.0;
    pr.horizonY = H * 0.32;
    const double nearD = 3.6;
    const double farD = 230.0;
    pr.K = (H * 1.005 - pr.horizonY) * nearD;
    constexpr double egoRearDepth = 5.4;
    constexpr double egoWidthFraction = 0.25;
    const double egoWidthMeters = ego ? ego->width : 1.8;
    pr.horizontalK = std::min(W * egoWidthFraction, H * .39) * egoRearDepth / egoWidthMeters;
    const double camX = ego ? ego->rearX() - egoRearDepth : 0.0;

    // 相机横向跟随 ego，换道时本车保持水平居中。
    const double egoWorldW = ego
        ? ego->y - (laneCount - 1) * laneWidth / 2.0
        : 0.0;
    pr.camW = egoWorldW;

    // 天空和山景不随车辆移动，只在尺寸或屏幕缩放变化时重新采样。
    const QSize skySize(W, qCeil(pr.horizonY) + 1);
    const double scale = devicePixelRatioF();
    if (sky_.size() != skySize * scale || sky_.devicePixelRatio() != scale) {
        sky_ = QPixmap(skySize * scale);
        sky_.setDevicePixelRatio(scale);
        sky_.fill(theme::kBg);
        QPainter background(&sky_);
        background.setRenderHint(QPainter::SmoothPixmapTransform);
        const QPixmap sky(":/assets/sky.png"), mountains(":/assets/mountains.png");
        background.drawPixmap(QRectF(0, 0, W, H), sky, sky.rect());
        background.drawPixmap(QRectF(0, H * .19, W, pr.horizonY - H * .19 + 1), mountains, mountains.rect());
    }
    p.drawPixmap(0, 0, sky_);

    // ---------- 地面 ----------
    QLinearGradient ground(0, pr.horizonY, 0, H);
    ground.setColorAt(0.0, QColor("#E9F6FF"));
    ground.setColorAt(1.0, QColor("#4394D7"));
    p.fillRect(QRectF(0, pr.horizonY, W, H - pr.horizonY), ground);

    // ---------- 路肩（比路面略宽的暗带）----------
    QPolygonF shoulder;
    const double shoulderW = halfRoad + 0.75;
    shoulder << QPointF(pr.xOf(nearD, -shoulderW), pr.yOf(nearD))
             << QPointF(pr.xOf(farD, -shoulderW), pr.yOf(farD))
             << QPointF(pr.xOf(farD, shoulderW), pr.yOf(farD))
             << QPointF(pr.xOf(nearD, shoulderW), pr.yOf(nearD));
    p.setPen(Qt::NoPen);
    p.setBrush(QColor("#8CC1EA"));
    p.drawPolygon(shoulder);

    // ---------- 沥青路面 ----------
    QPolygonF road;
    road << QPointF(pr.xOf(nearD, -halfRoad), pr.yOf(nearD))
         << QPointF(pr.xOf(farD, -halfRoad), pr.yOf(farD))
         << QPointF(pr.xOf(farD, halfRoad), pr.yOf(farD))
         << QPointF(pr.xOf(nearD, halfRoad), pr.yOf(nearD));
    QLinearGradient asphalt(0, pr.yOf(nearD), 0, pr.yOf(farD));
    asphalt.setColorAt(0.0, QColor("#427EB7"));
    asphalt.setColorAt(0.55, QColor("#69A5D7"));
    asphalt.setColorAt(1.0, QColor("#B6DBF8"));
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
            const double d = std::max(nearD, wx - camX);
            const double d2 = std::min(wx - camX + 4.5, farD);
            if (d2 <= d) continue;
            const double half = 0.065;   // 固定世界宽度，透视自然近宽远窄
            QPolygonF dash;
            dash << QPointF(pr.xOf(d, w - half), pr.yOf(d))
                 << QPointF(pr.xOf(d2, w - half), pr.yOf(d2))
                 << QPointF(pr.xOf(d2, w + half), pr.yOf(d2))
                 << QPointF(pr.xOf(d, w + half), pr.yOf(d));
            const int alpha = static_cast<int>(std::clamp(
                310.0 * std::sqrt(nearD / d), 195.0, 255.0));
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

    for (double side : {-1., 1.}) {
        const double w = side * (halfRoad + .86);
        const auto railPoint = [&](double d, double h) {
            return QPointF(pr.xOf(d, w), pr.yOf(d) - h * pr.K / d);
        };
        p.setPen(Qt::NoPen);
        p.setBrush(QColor("#65A4D8"));
        for (double d = 4 - std::fmod(camX, 4.); d < farD; d += 4) {
            if (d < nearD) continue;
            const double supportWidth = .12 * pr.scale(d);
            p.drawRect(QRectF(railPoint(d, .23), QSizeF(supportWidth, .23 * pr.K / d)));
        }
        p.drawPolygon(QPolygonF{railPoint(nearD, .16), railPoint(nearD, .25),
                                railPoint(farD, .25), railPoint(farD, .16)});
        p.setBrush(Qt::white);
        p.drawPolygon(QPolygonF{railPoint(nearD, .23), railPoint(nearD, .26),
                                railPoint(farD, .26), railPoint(farD, .23)});
    }

    // 路边反光桩沿道路等距布置，作为观察前后距离的固定参照。
    constexpr double postSpacing = 10.0;
    const double firstPost = std::ceil(std::max(0.0, camX + nearD) / postSpacing)
                           * postSpacing;
    const double lastPost = std::min(roadLength, camX + farD);
    p.setPen(Qt::NoPen);
    for (double position = firstPost; position <= lastPost; position += postSpacing) {
        const double depth = position - camX;
        const double postHeight = 0.40 * pr.K / depth;
        const double postWidth = 0.11 * pr.scale(depth);
        const double groundY = pr.yOf(depth);
        for (double side : {-1.0, 1.0}) {
            const double x = pr.xOf(depth, side * (halfRoad + 0.53));
            const QRectF post(x - postWidth / 2.0, groundY - postHeight,
                              postWidth, postHeight);
            p.setBrush(QColor("#FFFFFF"));
            p.drawRoundedRect(post, postWidth * 0.24, postWidth * 0.24);
            p.setBrush(QColor("#526980"));
            p.drawRect(QRectF(post.left(), post.top() + postHeight * 0.22,
                              postWidth, postHeight * 0.22));
        }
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
            const double phase = std::fmod((d + traveled) / period, 1.0);
            const double q = 0.5 + 0.5 * std::cos(2.0 * pi * phase);
            const double bell = q * q;                 // 软脉冲，边缘无硬切
            const double fade = std::clamp(nearD / d, 0.0, 1.0);
            const int alpha = static_cast<int>(20.0 * bell * fade);
            smooth.setColorAt(static_cast<double>(i) / stopCount,
                              QColor(255, 255, 255, alpha));
        }
        p.fillRect(QRectF(0, yTop, W, yBot - yTop + 1.0), smooth);
        p.restore();
    }

    // 左侧道路柔和过渡到控制面板的蓝白背景。
    QLinearGradient edgeFade(0, 0, std::min(105., W * .09), 0);
    edgeFade.setColorAt(0, QColor(218, 240, 255, 215));
    edgeFade.setColorAt(1, QColor(218, 240, 255, 0));
    p.fillRect(QRectF(0, H * .24, W * .09, H * .76), edgeFade);

    const double mapWidth = std::clamp(W * .196, 170., 230.);
    const double hudHeight = std::min(104., H * .13);
    const double hudWidth = std::min(338., W - 2 * mapWidth - 56.);
    const QRectF dash((W - hudWidth) / 2, 18, hudWidth, hudHeight);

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
        const double w = v.y - (laneCount - 1) * laneWidth / 2.0;
        const QPointF c(pr.xOf(it.d, w), pr.yOf(it.d));

        const double spriteW = v.width * pr.scale(it.d);
        const double spriteH = spriteW * carArt(v.id).aspect;
        const QRectF body(c.x() - spriteW / 2.0, c.y() - spriteH * 0.98,
                          spriteW, spriteH);

        if (&v == lead) {
            const double margin = std::clamp(spriteW * 0.10, 1.0, 8.0);
            const QRectF box = body.adjusted(-margin, -margin, margin, margin);
            drawCornerBrackets(p, box, gapColor,
                               std::clamp(spriteW * 0.22, 2.0, 12.0));
        }

        drawRearCar(p, body, v);

        if (&v == lead) {
            p.setFont(uiFont(H >= 750 ? 22 : 17, true));
            const double labelWidth = p.fontMetrics().horizontalAdvance(gap) + 34.0;
            const double labelHeight = H >= 750 ? 44 : 35;
            const QRectF label(std::clamp(c.x() - labelWidth / 2, 8., W - labelWidth - 8.),
                               std::max(dash.bottom() + 9, body.top() - labelHeight - 18),
                               labelWidth, labelHeight);
            drawGlassCard(p, label, 15.0);
            p.setPen(gapTextColor);
            p.drawText(label, Qt::AlignCenter, gap);
        }
    }

    // 本车和周围车辆都以车尾接地点定位，使用相同的透视比例。
    const double egoW = egoWidthMeters * pr.scale(egoRearDepth);
    const double egoH = egoW * carArt(0).aspect;
    const QPointF egoPt(pr.xOf(egoRearDepth, egoWorldW),
                        pr.yOf(egoRearDepth) - egoH * 0.48);
    const QRectF egoBody(egoPt.x() - egoW / 2.0, egoPt.y() - egoH / 2.0,
                         egoW, egoH);
    // 刹车灯随减速度渐亮，场景暂停时直接显示当前车辆状态。
    const double targetBrake = ego ? std::clamp(-ego->a / 2.5, 0.0, 1.0) : 0.0;
    brakeLight_ = paused_ ? targetBrake
                          : brakeLight_ + (targetBrake - brakeLight_) * (1.0 - std::exp(-elapsed / 0.13));

    if (ego) {
        drawRearCar(p, egoBody, *ego, brakeLight_);
    } else {
        p.setPen(theme::kDanger);
        p.setFont(uiFont(13, true));
        p.drawText(QRectF(egoPt.x() - 120, egoPt.y() - 14, 240, 24),
                   Qt::AlignCenter, QStringLiteral("ego 已驶出道路"));
    }

    if (ego) {
        const double mirrorHeight = std::clamp(H * .17, 91., 124.);
        drawMirror(p, QRectF(20, 18, mapWidth, mirrorHeight), *sim_, *ego, -1);
        drawMirror(p, QRectF(20, 26 + mirrorHeight, mapWidth, mirrorHeight), *sim_, *ego, 1);
        drawGlassCard(p, dash, 28);
        const double mid = dash.center().y();
        p.setPen(QPen(QColor("#88B9E5"), 1));
        p.drawLine(QPointF(pr.cx, mid - 21), QPointF(pr.cx, mid + 21));
        p.setPen(theme::kText);
        p.setFont(uiFont(hudWidth < 300 ? 36 : 51, true));
        p.drawText(dash.adjusted(6, 0, -hudWidth / 2 - 54, 0), Qt::AlignCenter,
                   QString::number(ego->v * 3.6, 'f', 0));
        p.setFont(uiFont(14, true));
        p.drawText(QPointF(pr.cx - 54, mid + 16), QStringLiteral("km/h"));
        p.setFont(uiFont(13, true));
        p.drawText(dash.adjusted(hudWidth / 2 + 4, 0, -hudWidth / 2 + 48, 0),
                   Qt::AlignCenter, QStringLiteral("道 %1").arg(ego->lane));
        p.setFont(uiFont(hudWidth < 300 ? 13 : 18, true));
        p.setPen(ego->lcState == LaneChangeState::Changing ? theme::kWarn : theme::kText);
        p.drawText(dash.adjusted(hudWidth / 2 + 45, 0, -9, 0), Qt::AlignCenter, stateText(ego->lcState));

        const double ahead = std::clamp(std::max(ego->v * 5, gapMeters + 10), 60.0, 150.0);
        const double behind = std::max(55.0, ahead / 3);
        const QRectF card(W - mapWidth - 20, 18, mapWidth, std::min(H * .435, 356.));
        drawGlassCard(p, card, 25);
        const QRectF heading = card.adjusted(15, 0, -15, 42 - card.height());
        p.setFont(uiFont(14, true));
        p.setPen(theme::kText);
        p.drawText(heading, Qt::AlignVCenter, QStringLiteral("实时俯视图"));
        p.setFont(uiFont(12));
        p.setPen(theme::kTextDim);
        p.drawText(heading, Qt::AlignRight | Qt::AlignVCenter, QStringLiteral("↑ 行驶方向"));
        const QRectF map = card.adjusted(14, 43, -14, -37);
        QPainterPath mapClip;
        mapClip.addRoundedRect(map, 8.0, 8.0);
        p.save();
        p.setClipPath(mapClip);
        p.fillRect(map, QColor("#AECFF0"));

        const double lanePixels = map.width() / laneCount;
        const double pixelsPerMeter = map.height() / (ahead + behind);
        const auto mapY = [&](double x) {
            return map.top() + (ego->x + ahead - x) * pixelsPerMeter;
        };
        const double roadTop = std::max(map.top(), mapY(roadLength));
        const double roadBottom = std::min(map.bottom(), mapY(0.0));
        p.fillRect(QRectF(map.left(), roadTop, map.width(), roadBottom - roadTop),
                   QColor("#7EB9EA"));
        p.setPen(QPen(Qt::white, 1.5, Qt::DashLine));
        for (int lane = 1; lane < laneCount; ++lane) {
            const double x = map.left() + lane * lanePixels;
            p.drawLine(QPointF(x, roadTop + 4.0), QPointF(x, roadBottom - 4.0));
        }

        const auto mapX = [&](const Vehicle& vehicle) {
            return map.left() + (vehicle.y / laneWidth + 0.5) * lanePixels;
        };
        if (lead && gapMeters > 0.0) {
            const QPointF start(mapX(*ego), mapY(ego->x));
            const QPointF end(mapX(*lead), mapY(lead->rearX()));
            p.setPen(QPen(gapTextColor, 2));
            p.drawLine(start, end);
            p.drawLine(start + QPointF(-5, 0), start + QPointF(5, 0));
            if (end.y() >= map.top())
                p.drawLine(end + QPointF(-5, 0), end + QPointF(5, 0));
        }

        const auto drawCar = [&](const Vehicle& vehicle) {
            if (vehicle.x < ego->x - behind || vehicle.rearX() > ego->x + ahead)
                return;
            // 图标放大以便辨认，车距仍按车头和前车尾部的实际坐标计算。
            const double carHeight = std::max(8.0, vehicle.length * pixelsPerMeter * 1.5);
            const double carWidth = carHeight * .62;
            const QRectF body(mapX(vehicle) - carWidth / 2.0, mapY(vehicle.x) - carHeight / 6,
                              carWidth, carHeight);
            const auto& art = carArt(vehicle.id).top;
            p.setPen(Qt::NoPen);
            p.setBrush(QColor(17, 69, 127, 70));
            p.drawRoundedRect(body.translated(0, 1.5), 4, 4);
            p.drawPixmap(body, art, art.rect());
            if (&vehicle == lead)
                drawCornerBrackets(p, body.adjusted(-2, -2, 2, 2), gapColor, 3.0);
        };
        for (const auto& entry : road_->vehicles) {
            if (entry.second.id != ego->id)
                drawCar(entry.second);
        }
        drawCar(*ego);
        p.restore();

        const QRectF footer = card.adjusted(10, card.height() - 37, -10, 0);
        p.setFont(uiFont(12));
        p.setPen(theme::kTextDim);
        const bool gapOnMap = lead && gapMeters > 12 && gapMeters < ahead && mapWidth >= 200
                            && ego->lcState == LaneChangeState::Keep && lead->lcState == LaneChangeState::Keep;
        p.drawText(footer, gapOnMap ? Qt::AlignCenter : Qt::AlignVCenter,
                   QStringLiteral("前%1 后%2 m").arg(qRound(ahead)).arg(qRound(behind)));
        p.setFont(uiFont(13, true));
        p.setPen(gapTextColor);
        if (gapOnMap) {
            const double centerY = mapY(ego->x + gapMeters / 2);
            const double x = mapX(*ego) > map.center().x() + 5 ? mapX(*ego) - 77 : mapX(*ego) + 6;
            const QRectF badge(x, centerY - 13, 71, 26);
            p.setPen(Qt::NoPen);
            p.setBrush(QColor(255, 255, 255, 227));
            p.drawRoundedRect(badge, 13, 13);
            p.setPen(gapTextColor);
            p.drawText(badge, Qt::AlignCenter, gap);
        } else {
            p.drawText(footer, Qt::AlignRight | Qt::AlignVCenter, gap);
        }
    }

    const QRectF miniCard(30., H - 91., W - 60., 66.);
    drawGlassCard(p, miniCard, 22.0);

    const double trackY = miniCard.bottom() - 18.0;
    const double x0 = miniCard.left() + 18.0;
    const double x1 = miniCard.right() - 18.0;
    const double trackW = x1 - x0;

    p.setPen(Qt::NoPen);
    p.setBrush(QColor(149, 193, 230));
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
            p.setBrush(QColor(34, 99, 170));
            p.drawEllipse(d, 2.3, 2.3);
        }
    }

    p.setFont(uiFont(14));
    p.setPen(theme::kTextDim);
    p.drawText(QPointF(x0, miniCard.top() + 26.0),
               QStringLiteral("全路段 0–%1 m").arg(roadLength, 0, 'f', 0));
    QString info = QStringLiteral("相对速度为正表示后车接近");
    if (ego) {
        const auto* rear = road_->followerInLane(ego->lane, ego->x, ego->id);
        if (rear && ego->rearX() - rear->x <= 120) {
            const double closing = (rear->v - ego->v) * 3.6;
            info = QStringLiteral("同道后车 %1 m   %2%3 km/h").arg(ego->rearX()-rear->x,0,'f',1)
                       .arg(closing > 0 ? "+" : "").arg(closing,0,'f',1);
            if (closing > 7.2) p.setPen(theme::kWarn);
        }
    }
    p.drawText(QPointF(x1 - p.fontMetrics().horizontalAdvance(info),
                       miniCard.top() + 26.0),
               info);
}
