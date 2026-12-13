#include "IDM.h"
#include <algorithm>
#include <cmath>
#include <limits>

double IDM::rawAcceleration(const Vehicle& ego, const Vehicle* leader, const IDMParams& p) {
    const double v0 = ego.desiredSpeed > 0 ? ego.desiredSpeed : p.v0;
    const double free = p.a * (1 - std::pow(ego.v / v0, p.delta));
    if (!leader) return free;
    const double gap = leader->rearX() - ego.x;
    if (gap <= 0) return -std::numeric_limits<double>::infinity();
    const double closing = ego.v - leader->v;
    const double dynamicGap = ego.v * (p.T + closing / (2 * std::sqrt(p.a * p.b)));
    const double ratio = (p.s0 + std::max(0.0, dynamicGap)) / gap;
    return free - p.a * ratio * ratio;
}

double IDM::acceleration(const Vehicle& ego, const Vehicle* leader, const IDMParams& p) {
    return std::max(-std::abs(p.bMax), rawAcceleration(ego, leader, p));
}
