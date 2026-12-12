#pragma once
#include <QColor>
#include <QFrame>
#include <QString>

namespace theme {

inline const QColor kBg{"#E3F4FF"};
inline const QColor kCard{"#FFFFFF"};
inline const QColor kText{"#0B2C54"};
inline const QColor kTextDim{"#285680"};
inline const QColor kAccent{"#1077E4"};
inline const QColor kAccentSoft{255, 255, 255, 180};
inline const QColor kWarn{"#AC5405"};
inline const QColor kDanger{"#C13048"};

QString styleSheet();
void drawGlassCard(QPainter& painter, const QRectF& rect, double radius);

class GlassPanel : public QFrame {
protected:
    void paintEvent(QPaintEvent*) override;
};

}  // namespace theme
