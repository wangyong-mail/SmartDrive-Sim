#include "Simulation.h"
#include "SafetyChecker.h"
#include <stdexcept>
#include <algorithm>
#include <cmath>

namespace {
// 换道完成后的冷却时长（秒）：冷却期内 MOBIL 不再决策换道，防止两车道间来回抖动
constexpr double kLaneChangeCooldown = 3.0;
// 同车道的到达请求同质，按车道累计等待数量，避免每帧重复出入堆。
constexpr double kArrivalRetryDelay = 1.0;
}  // namespace

Simulation::Simulation(double roadLen, int laneCount, double laneWidth)
    : road(roadLen, laneCount, laneWidth), entrances_(road.lanes.size()) {}

void Simulation::scheduleArrival(double t, int lane) {
    if (!std::isfinite(t) || t < 0 || !road.validLane(lane)) { ++blockedArrivals_; return; }
    events.push(Event{t, 0, lane});
}

void Simulation::seedScenario() {
    // 默认演示即"主动换道"场景；联调"放弃换道"时把下一行换成 seedLaneChangeAbort()
    seedLaneChangeTrigger();
}

// 场景A 主动换道（固定参数，车长按默认 4.5）
// 场景布局定义集中在 Scenario 模块（环境组维护），此处仅作转发。
void Simulation::seedLaneChangeTrigger() {
    seedScenarioOf(ScenarioKind::ForcedLaneChange);
}

// 场景B 放弃换道：两侧后车都在快速逼近，间隙不安全
void Simulation::seedLaneChangeAbort() {
    seedScenarioOf(ScenarioKind::AbortLaneChange);
}

// 按场景类型一键生成：自由流 / 跟驰 / 强制换道 / 放弃换道
void Simulation::seedScenarioOf(ScenarioKind kind) {
    events = {};
    entrances_.assign(road.lanes.size(), {});
    waiting = completedChanges = admitted = delayed = blockedArrivals_ = 0;
    collision.clear();
    mixedTraffic_ = kind == ScenarioKind::DenseOvertaking;
    Scenario::seed(road, kind);
}

void Simulation::admitArrivals(double t) {
    while (!events.empty() && events.top().time <= t + 1e-9) {
        const int lane = events.top().lane;
        events.pop();
        auto& entry = entrances_[lane];
        if (entry.count++ > 0) ++delayed;
        ++waiting;
    }
    for (int lane = 0; lane < road.laneCount(); ++lane) {
        auto& entry = entrances_[lane];
        if (entry.count == 0 || t + 1e-9 < entry.retryAt) continue;
        const Vehicle* head = road.leaderInLane(lane, -1.0);
        const double speed = SafetyChecker::entrySpeed(head, head ? head->rearX() : 0, 20, idmParams);
        if (speed >= 0) {
            // 入口仍按车流限速，驶入后才按各车期望速度加速。
            constexpr double cruise[] = {30, 22, 27, 18, 29, 24, 15};
            const double desired = mixedTraffic_ ? cruise[admitted % 7] : 24;
            road.addVehicle(lane, 0, std::min(speed, desired), desired);
            --entry.count;
            --waiting;
            ++admitted;
        } else if (entry.retryAt == 0) {
            ++delayed;
        }
        entry.retryAt = entry.count ? t + kArrivalRetryDelay : 0;
    }
}

void Simulation::decide(Vehicle& v) {
    if (v.crossing()) {
        // 仍占用两车道，只有原车道可安全返回时才撤销。
        if (v.lcState == LaneChangeState::Changing &&
            !SafetyChecker::canEnter(road, v, v.targetLane, idmParams, mobilParams.bSafe) &&
            SafetyChecker::canEnter(road, v, v.lane, idmParams, mobilParams.bSafe))
            v.lcState = LaneChangeState::Abort;
        return;
    }
    if (!v.isEgo && !multiAgent) return;
    const int target = MOBIL::decide(road, v, idmParams, mobilParams);
    if (target < 0) {
        v.targetLane = v.lane;
        v.lcState = LaneChangeState::Keep;
    } else if (v.lcState != LaneChangeState::Keep && v.targetLane == target) {
        // 连续两帧同一意图才执行。立即占位，后续车辆也能看到本次决策。
        v.lcState = LaneChangeState::Changing;
        road.lanes[target].insertUnique(v.x, v.id);
    } else {
        v.targetLane = target;
        v.lcState = target < v.lane ? LaneChangeState::WantLeft : LaneChangeState::WantRight;
    }
}

bool Simulation::checkOverlap() {
    // 积分后仍按旧顺序比较，避免高速穿越后重新排序掩盖碰撞。
    for (const auto& lane : road.lanes) {
        const Vehicle* rear = nullptr;
        for (const auto& item : lane.vehiclesByX) {
            const auto* front = road.get(item.second);
            if (rear && front->rearX() < rear->x - 1e-9) {
                collision = "lane=" + std::to_string(lane.index) + " rear=" + std::to_string(rear->id)
                          + " front=" + std::to_string(front->id)
                          + " gap=" + std::to_string(front->rearX() - rear->x);
                return true;
            }
            rear = front;
        }
    }
    return false;
}

void Simulation::step(double t) {
    if (!collision.empty()) return;
    if (!(dt > 0 && std::isfinite(dt))) throw std::invalid_argument("invalid dt");
    admitArrivals(t);
    if (checkOverlap()) return;
    std::vector<int> ids;
    ids.reserve(road.vehicles.size());
    for (const auto& kv : road.vehicles) ids.push_back(kv.first);
    std::sort(ids.begin(), ids.end());
    for (int id : ids) decide(*road.get(id));

    for (auto& pair : road.vehicles) {
        Vehicle& v = pair.second;
        v.a = SafetyChecker::following(road, v, idmParams, dt).acceleration;
    }
    for (auto& pair : road.vehicles) {
        Vehicle& v = pair.second;
        v.v = std::max(0.0, v.v + v.a * dt);
        v.x += v.v * dt;
        v.lcCooldown = std::max(0.0, v.lcCooldown - dt);
        if (!v.crossing()) continue;
        const bool returning = v.lcState == LaneChangeState::Abort;
        v.lcProgress += (returning ? -dt : dt) / SafetyChecker::changeTime;
        if (returning ? v.lcProgress <= 1e-9 : v.lcProgress >= 1 - 1e-9) {
            if (!returning) {
                v.lane = v.targetLane;
                ++completedChanges;
            }
            v.targetLane = v.lane;
            v.lcState = LaneChangeState::Keep;
            v.lcProgress = 0;
            v.lcCooldown = kLaneChangeCooldown;
        }
        v.y = v.lateralLane() * road.lanes[v.lane].width;
    }
    const bool failed = checkOverlap();
    road.rebuildLaneIndex();
    if (!failed) road.recycleOutOfBounds();
}

void Simulation::run(IView& view, double duration) {
    if (!(dt > 0 && std::isfinite(dt) && duration >= dt && duration / dt <= 2147483646))
        throw std::invalid_argument("invalid duration or dt");
    const int steps = static_cast<int>(duration / dt + 1e-9);
    for (int s = 0; s < steps && collision.empty(); ++s) {
        step(s * dt);
        view.render(road, (s + 1) * dt, s + 1);
    }
}
