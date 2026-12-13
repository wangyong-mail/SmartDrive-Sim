#pragma once
#include "IDM.h"
#include "Road.h"

namespace SafetyChecker {
constexpr double changeTime = 2.0;
struct RearTraffic {
    const Vehicle* car = nullptr;
    double gap = 0;
    double closing = 0;
    bool blocksEntry = false;
};
RearTraffic rearTraffic(const Road& road, const Vehicle& ego, int lane, const IDMParams& p, double bSafe);
bool canEnter(const Road& road, const Vehicle& ego, int lane, const IDMParams& p, double bSafe);
double entrySpeed(const Vehicle* leader, double gap, double desired, const IDMParams& p);
struct Constraint {
    const Vehicle* leader;
    double acceleration;
};
Constraint following(const Road& road, const Vehicle& car, const IDMParams& p, double dt);
}
