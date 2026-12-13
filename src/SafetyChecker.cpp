#include "SafetyChecker.h"
#include <algorithm>
#include <cmath>

namespace SafetyChecker {
namespace {
// 同时检查匀速接近两秒的余量，以及双方以同一最大减速度制动时的停车距离差。
bool safePair(const Vehicle& rear, const Vehicle& front, const IDMParams& p, double limit) {
    const double gap = front.rearX() - rear.x;
    const double closing = std::max(0.0, rear.v - front.v);
    return gap >= p.s0 + closing * changeTime &&
           2 * std::abs(p.bMax) * (gap - p.s0) >= closing * (rear.v + front.v) &&
           IDM::rawAcceleration(rear, &front, p) >= -limit;
}
}

RearTraffic rearTraffic(const Road& road, const Vehicle& ego, int lane, const IDMParams& p, double bSafe) {
    if (!road.validLane(lane)) return {};
    // 同位置也属于并排车辆，不能让严格小于的后车查询漏掉它。
    const auto& index = road.lanes[lane].vehiclesByX;
    const auto at = index.find(ego.x);
    const auto* rear = at != index.end() && at->second != ego.id
        ? road.get(at->second) : road.followerInLane(lane, ego.x, ego.id);
    if (!rear) return {};
    return {rear, ego.rearX() - rear->x, rear->v - ego.v,
            !safePair(*rear, ego, p, std::min(bSafe, std::abs(p.bMax)))};
}

bool canEnter(const Road& road, const Vehicle& ego, int lane, const IDMParams& p, double bSafe) {
    if (!road.validLane(lane)) return false;
    const auto* front = road.leaderInLane(lane, ego.x, ego.id);
    return (!front || safePair(ego, *front, p, std::min(bSafe, std::abs(p.bMax)))) &&
           !rearTraffic(road, ego, lane, p, bSafe).blocksEntry;
}

double entrySpeed(const Vehicle* leader, double gap, double desired, const IDMParams& p) {
    if (!leader) return desired;
    if (gap < p.s0) return -1;
    return std::min({desired, leader->v, (gap - p.s0) / p.T});
}

// 半隐式积分：预留前车本步最大制动后双方停车所需的空间。
double acceleration(const Vehicle& car, const Vehicle* front, const IDMParams& p, double dt) {
    const double a = IDM::acceleration(car, front, p);
    if (!front) return a;
    const double b = std::abs(p.bMax);
    const double vf = std::max(0.0, front->v - b * dt);
    const double available = front->rearX() - car.x - p.s0 + vf * dt;
    const double cap = std::sqrt(std::max(0.0, vf*vf + 2*b*available + b*b*dt*dt)) - b*dt;
    return std::clamp((std::max(0.0, cap) - car.v) / dt, -b, a);
}

Constraint following(const Road& road, const Vehicle& car, const IDMParams& p, double dt) {
    auto constraint = [&](int lane) {
        const auto* leader = road.leaderInLane(lane, car.x, car.id);
        return Constraint{leader, acceleration(car, leader, p, dt)};
    };
    auto current = constraint(car.lane);
    if (!car.crossing()) return current;
    auto target = constraint(car.targetLane);
    if (target.acceleration == current.acceleration &&
        IDM::rawAcceleration(car, target.leader, p) < IDM::rawAcceleration(car, current.leader, p))
        return target;
    return target.acceleration < current.acceleration ? target : current;
}
}
