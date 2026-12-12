#include "Theme.h"
#include <QPainter>
#include <QPainterPath>

namespace theme {

void drawGlassCard(QPainter& p, const QRectF& r, double radius) {
    p.save();
    p.setPen(Qt::NoPen);
    for (int i = 6; i > 0; --i) {
        p.setBrush(QColor(17, 82, 154, 7));
        p.drawRoundedRect(r.adjusted(-i, 1 - i, i, i + 2), radius + i, radius + i);
    }
    QLinearGradient tint(r.topLeft(), r.bottomRight());
    tint.setColorAt(0, QColor(249, 253, 255, 226));
    tint.setColorAt(1, QColor(211, 236, 255, 222));
    p.setBrush(tint);
    p.setPen(QPen(QColor(255, 255, 255, 235), 1.4));
    p.drawRoundedRect(r, radius, radius);
    p.setBrush(Qt::NoBrush);
    p.setPen(QPen(QColor(255, 255, 255, 105), 3));
    p.drawRoundedRect(r.adjusted(2, 2, -2, -2), radius - 2, radius - 2);
    p.restore();
}

void GlassPanel::paintEvent(QPaintEvent*) {
    // 背景固定，按窗口坐标取预模糊增色层，滚动时玻璃内外保持对齐。
    static const QPixmap frost(":/assets/frost.png");
    QPainter p(this);
    p.setRenderHints(QPainter::Antialiasing | QPainter::SmoothPixmapTransform);
    const QRectF panel = QRectF(rect()).adjusted(1, 1, -1, -1);
    QPainterPath shape;
    shape.addRoundedRect(panel, 23, 23);
    p.setClipPath(shape);
    const QRectF backdrop(-mapTo(window(), QPoint()), window()->size());
    p.drawPixmap(backdrop, frost, frost.rect());
    p.fillRect(panel, QColor(255, 255, 255, 100));
    // 在圆角边缘偏移背景采样，模拟玻璃折射。
    p.save();
    p.setBrush(Qt::NoBrush);
    for (int i = 1; i <= 5; ++i) {
        p.setPen(QPen(QColor(51, 130, 201, 5 + i * 3), 2));
        p.drawRoundedRect(panel.adjusted(i, i, -i, -i), 23 - i, 23 - i);
    }
    QPainterPath inner;
    inner.addRoundedRect(panel.adjusted(4, 4, -4, -4), 19, 19);
    p.setClipPath(shape.subtracted(inner));
    p.setOpacity(.38);
    p.drawPixmap(backdrop.translated(0, 19), frost, frost.rect());
    p.restore();
    p.setClipping(false);
    p.setPen(QPen(QColor(255, 255, 255, 155), 3));
    p.drawRoundedRect(panel.adjusted(2, 2, -2, -2), 21, 21);
    p.setPen(QPen(Qt::white, 1.4));
    p.drawPath(shape);
}

QString styleSheet() {
    return QStringLiteral(R"(
QWidget { color: #0b2c54; font: 14px "Microsoft YaHei UI"; }
QWidget#root { border-image: url(:/assets/sky.png) 0 0 0 0 stretch stretch; }
QScrollArea, QScrollArea > QWidget, QScrollArea > QWidget > QWidget,
QLabel, QTableWidget, QHeaderView, QHeaderView::section { background: transparent; border: none; }
#appTitle { font: bold 22px "Segoe UI"; }
#appSub, #clockUnit, #kpiCaption { color: #285680; }
#appSub, #clockUnit { border-left: 1px solid #89bdec; padding-left: 19px; }
#chip { color: #27649d; font-weight: bold; }
#chip[state="running"] { color: #007453; }
#clock { font: bold 20px "Segoe UI"; }
#cardTitle { font: bold 17px "Microsoft YaHei UI"; }
#kpiValue { font: bold 26px "Segoe UI"; }
#kpiDivider { background: #93bce4; }
QComboBox { background: rgba(255,255,255,140); border: 1px solid white; border-radius: 16px; padding: 0 15px; }
QComboBox:hover, QComboBox:focus { border-color: #52a9fc; }
QComboBox::drop-down { border: none; width: 27px; }
QComboBox::down-arrow { image: none; }
QComboBox QAbstractItemView { background: #eef9ff; border: 2px solid white; border-radius: 14px; padding: 4px; outline: 0; }
QComboBox QAbstractItemView::item { height: 36px; padding-left: 8px; border-radius: 9px; }
QComboBox QAbstractItemView::item:selected { color: white; background: #1077e4; }
QSlider::groove:horizontal { height: 5px; background: rgba(32,120,198,50); border-radius: 2px; }
QSlider::sub-page:horizontal { background: #288bee; border-radius: 2px; }
QSlider::handle:horizontal { width: 16px; margin: -7px 0; background: white; border: 1px solid #8dc7ff; border-radius: 9px; }
QSlider::handle:horizontal:hover, QSlider::handle:horizontal:pressed { background: #ecf8ff; border: 2px solid #228aff; }
QDoubleSpinBox { background: rgba(255,255,255,135); border: 1px solid white; border-radius: 9px; min-height: 23px; }
QDoubleSpinBox:focus, QDoubleSpinBox:hover { background: white; border-color: #389eff; }
QTableWidget { font-size: 13px; alternate-background-color: rgba(255,255,255,44); }
QTableWidget::item:selected { color: white; background: #398fec; }
QHeaderView::section { color: #245687; height: 26px; font-size: 13px; }
QScrollBar:vertical { background: transparent; width: 8px; }
QScrollBar::handle:vertical { background: rgba(39,128,210,95); border-radius: 4px; min-height: 24px; }
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height: 0; }
QScrollBar::add-page:vertical, QScrollBar::sub-page:vertical { background: transparent; }
QToolTip { background: #f2faff; border: 1px solid white; padding: 5px; }
)");
}

}  // namespace theme
