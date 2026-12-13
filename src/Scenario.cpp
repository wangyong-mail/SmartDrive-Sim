#include "Scenario.h"
#include "SafetyChecker.h"

#include <algorithm>
#include <array>
#include <vector>

namespace {

// 一辆车的初始状态描述
struct CarSpec {
    int lane;
    double x;            // 车头位置（米）
    double v;            // 初速度（米/秒）
    double desiredSpeed; // 期望速度 v0（米/秒）
};

// ---------------------------------------------------------------------------
// 连续超车：各车道的慢车和快车错开布置，主车按实际收益选择空隙。首辆为主车。
// ---------------------------------------------------------------------------
constexpr std::array<CarSpec, 28> kDenseOvertaking = {{
    {1,  53.0, 19.0, 27.0},
    {1, 111.0, 11.0, 11.0},
    {0, 150.0, 22.0, 22.0},
    {0, 226.0, 15.0, 15.0},
    {0, 299.0, 19.0, 19.0},
    {0, 380.0, 10.0, 10.0},
    {0, 448.0, 13.0, 13.0},
    {0, 533.0, 10.0, 10.0},
    {0, 605.0, 15.0, 15.0},
    {0, 710.0, 15.0, 15.0},
    {1, 192.0, 19.0, 19.0},
    {1, 289.0, 11.0, 11.0},
    {1, 371.0, 17.0, 17.0},
    {1, 478.0, 17.0, 17.0},
    {1, 549.0, 21.0, 21.0},
    {1, 663.0, 15.0, 15.0},
    {1, 764.0, 19.0, 19.0},
    {2, 115.0, 14.0, 14.0},
    {2, 178.0, 18.0, 18.0},
    {2, 253.0, 21.0, 21.0},
    {2, 325.0, 20.0, 20.0},
    {2, 397.0, 13.0, 13.0},
    {2, 482.0, 12.0, 12.0},
    {2, 551.0, 17.0, 17.0},
    {2, 661.0, 15.0, 15.0},
    {2, 729.0, 11.0, 11.0},
    {0,   5.0, 30.0, 30.0},   // 左后快车，先于主车通过超车空隙
    {2,   1.0, 28.0, 28.0},   // 右后快车，前方慢车限制其速度
}};

// ---------------------------------------------------------------------------
// 自由流：中间车道保持开阔，两侧车流速度不同，便于观察相对运动。
constexpr std::array<CarSpec, 9> kFreeFlow = {{
    {1,  10.0, 22.0, 25.0},
    {0,  54.0, 20.0, 20.0},
    {0, 198.0, 18.0, 18.0},
    {0, 348.0, 23.0, 23.0},
    {0, 580.0, 19.0, 19.0},
    {2,  95.0, 17.0, 17.0},
    {2, 226.0, 21.0, 21.0},
    {2, 415.0, 19.0, 19.0},
    {2, 665.0, 24.0, 24.0},
}};

// ---------------------------------------------------------------------------
// 跟驰：前车逐渐降至巡航速度，邻道车队保持跟驰条件。
constexpr std::array<CarSpec, 11> kCarFollowing = {{
    {1,  10.0, 14.0, 14.0},
    {1,  70.0, 15.0, 12.0},
    {0,  30.0, 12.0, 12.0},
    {2,  30.0, 12.0, 12.0},
    {2, 154.0, 14.0, 14.0},
    {0, 190.0, 15.0, 15.0},
    {0, 343.0, 13.0, 13.0},
    {2, 325.0, 16.0, 16.0},
    {0, 510.0, 16.0, 16.0},
    {2, 548.0, 14.0, 14.0},
    {1, 420.0, 16.0, 16.0},
}};

// ---------------------------------------------------------------------------
// 强制换道：先受慢车压制，左前车加速拉开空隙，超车后再次遇到前方车流。
// ---------------------------------------------------------------------------
constexpr std::array<CarSpec, 12> kForcedLaneChange = {{
    {1,  10.0, 20.0, 25.0},
    {1,  50.0, 12.0, 14.0},
    {0,  40.0, 12.0, 25.0},
    {2,  30.0, 16.0, 16.0},
    {0, 285.0, 14.0, 14.0},
    {2, 162.0, 17.0, 17.0},
    {1, 212.0, 20.0, 20.0},
    {2, 358.0, 14.0, 14.0},
    {0, 462.0, 15.0, 15.0},
    {1, 507.0, 22.0, 22.0},
    {2, 614.0, 19.0, 19.0},
    {0, 680.0, 16.0, 16.0},
}};

// ---------------------------------------------------------------------------
// 初始间隙不足：两侧后车净距均为 0.5 m，快慢不同的邻车随后改变可用空隙。
// ---------------------------------------------------------------------------
constexpr std::array<CarSpec, 12> kAbortLaneChange = {{
    {1,  30.0, 20.0, 25.0},
    {1,  80.0, 18.0, 20.0},
    {0,  25.0, 18.0, 24.0},
    {0, 182.0, 16.0, 16.0},
    {2,  25.0, 18.0, 17.0},
    {2, 124.0, 15.0, 15.0},
    {1, 268.0, 14.0, 14.0},
    {2, 303.0, 19.0, 19.0},
    {0, 378.0, 17.0, 17.0},
    {1, 475.0, 18.0, 18.0},
    {2, 544.0, 15.0, 15.0},
    {0, 609.0, 19.0, 19.0},
}};

// ---------------------------------------------------------------------------
// 场景布局表：seed 与 refill 共用同一份定义，
// 保证"补回队列的车"与"初始布局的车"同源、同车道、同期望速度。
// ---------------------------------------------------------------------------
struct SceneLayout {
    const CarSpec* cars;
    std::size_t count;
};

SceneLayout layoutOf(ScenarioKind kind) {
    switch (kind) {
        case ScenarioKind::FreeFlow:         return {kFreeFlow.data(), kFreeFlow.size()};
        case ScenarioKind::CarFollowing:     return {kCarFollowing.data(), kCarFollowing.size()};
        case ScenarioKind::ForcedLaneChange: return {kForcedLaneChange.data(), kForcedLaneChange.size()};
        case ScenarioKind::AbortLaneChange:  return {kAbortLaneChange.data(), kAbortLaneChange.size()};
        case ScenarioKind::DenseOvertaking:  return {kDenseOvertaking.data(), kDenseOvertaking.size()};
    }
    return {nullptr, 0};
}

// ---------------------------------------------------------------------------
// 循环补给（缺陷 #014）的参数
// ---------------------------------------------------------------------------

// 补车位置：排在道路入口之后。取 10 m 而非 0 m，是为了避开"到达事件"的入口区
// （Simulation 的入口占用判据是 x < 6.5 m）——否则补进来的车会把到达事件挡住，
// 到达事件被顺延甚至放弃；同时与到达事件保持 >= 4 m 的同车道间距（CSV 校验规则 9）。
constexpr double kRefillEntryX = 10.0;

// 补车速度上限：与到达事件一致（20 m/s）。超过期望速度只会造成入队即急刹。
constexpr double kRefillEntryV = 20.0;

// 兜底新车的入口位置与速度：与到达事件同口径（x=0 插入后积分一步 -> x≈4.0、v≈20），
// 这样新 id 的首帧正好落在轨迹审计 A5 要求的 x∈[0.5,6.0]、v∈[10,21] 区间内。
constexpr double kFallbackEntryX = 4.0;
constexpr double kFallbackEntryV = 20.0;

// 同车道入口净空：要求该车道队尾（最靠近起点的车）已驶过 kRefillEntryX + 10 m，
// 保证补进来的车与队尾间距 > 4 m（CSV 校验规则 9），且追车间距为正，入队后不必急刹。
constexpr double kRefillTailGap = 10.0;

// 补车后的换道冷却：避免刚回队就换道，与上一次换道间隔过近
// （CSV 校验规则 8 要求同一辆车两次换道间隔 >= 3 s）。
constexpr double kRefillCooldown = 3.0;

// 道路上至少保留的车辆数：低于该值说明场景快跑空了，需要补车。
// 取 3 与 Issue #014 建议的默认值一致：留 3 辆车在场，既不空场也不至于太挤。
constexpr std::size_t kRefillMinVehicles = 3;

// 本车道最靠近起点的车辆（队尾，x 最小者）；本车道无车时返回 nullptr。
// 直接读车辆表而不是车道索引：补给发生在时间步末尾，索引尚未按新位置重建。
const Vehicle* laneQueueTail(const Road& road, int lane) {
    const Vehicle* tail = nullptr;
    for (const auto& kv : road.vehicles) {
        const Vehicle& v = kv.second;
        if (v.lane != lane && !(v.crossing() && v.targetLane == lane)) continue;
        if (tail == nullptr || v.x < tail->x) tail = &v;
    }
    return tail;
}

// 入队速度：不高于自己的期望速度，也不高于队尾速度（避免入队即急刹）

}  // namespace

namespace Scenario {

const char* name(ScenarioKind kind) {
    switch (kind) {
        case ScenarioKind::FreeFlow:         return "自由流";
        case ScenarioKind::CarFollowing:     return "跟驰";
        case ScenarioKind::ForcedLaneChange: return "强制换道";
        case ScenarioKind::AbortLaneChange:  return "初始间隙不足";
        case ScenarioKind::DenseOvertaking:  return "连续超车";
    }
    return "未知";
}

int count() { return 5; }

ScenarioKind byIndex(int index) {
    switch (index) {
        case 0:  return ScenarioKind::FreeFlow;
        case 1:  return ScenarioKind::CarFollowing;
        case 2:  return ScenarioKind::ForcedLaneChange;
        case 3:  return ScenarioKind::AbortLaneChange;
        case 4:  return ScenarioKind::DenseOvertaking;
        default: return ScenarioKind::FreeFlow;
    }
}

int seed(Road& road, ScenarioKind kind) {
    const SceneLayout layout = layoutOf(kind);

    road.clear();
    int egoId = -1;
    for (std::size_t i = 0; i < layout.count; ++i) {
        const CarSpec& s = layout.cars[i];
        const int id = road.addVehicle(s.lane, s.x, s.v, s.desiredSpeed);
        if (id < 0) return -1;          // 车道越界等异常
        if (egoId < 0) egoId = id;      // 第一辆车即 ego
    }
    if (egoId >= 0) road.setEgo(egoId);

    // 循环补给（#014）：车辆驶出道路被回收后，把离场的车重新排到队首，
    // 使场景在长时程仿真中不会跑空。Road 只提供时机与离场队列，补什么车由本模块决定，
    // 因此 Simulation 的推进逻辑无需改动（组长亦可另行调用 refill 达到同样效果）。
    road.setRefillHook([kind](Road& r) { Scenario::refill(r, kind, kRefillMinVehicles); });

    return egoId;
}

int refill(Road& road, ScenarioKind kind, std::size_t minVehicles) {
    const SceneLayout layout = layoutOf(kind);
    int added = 0;

    // ---- 门槛：道路上的车还够，就一个都不补 ----
    // 这是"场景闭环"与"不干扰既有行为"之间的分界线：
    //   * 场景车陆续驶出、道路快跑空了 -> 车辆数不足 -> 补车，场景不再跑空（#014 验收项）；
    //   * 道路上还有别的车在跑（例如到达事件持续注入车流）-> 车辆数充足 -> 一个都不补，
    //     跟驰 / 换道的时序与改动前完全一致，不会因为"多出来的车"扰动既有行为。
    const bool enough = road.vehicles.size() >= minVehicles;

    // ---- 1) 离场的车辆重新排到队首（沿用原 id、原车道、原期望速度）----
    //    沿用原 id 有两个好处：
    //      a) 渲染层"id 0 即 ego"的约定保持成立；
    //      b) 同一 id 的轨迹在离场处自然断开（中间至少空一步），
    //         轨迹审计 A2 会跳过这段位置突变，不会判为积分不一致。
    std::vector<Road::PendingVehicle> pending = road.takeRefillable();
    std::vector<Road::PendingVehicle> deferred;
    std::vector<bool> laneFilled(road.laneCount(), false);  // 本轮每个车道只补 1 辆
    for (const Road::PendingVehicle& pv : pending) {
        // 只回补"场景自身的车辆"（seed 时分配的 id < 场景规模）。
        // 到达事件（Simulation 侧）放进来的车辆按原样驶离 —— 它们不是场景的一部分，
        // 若也回补，外来车流会在长时程仿真里越积越多。
        // 这些车直接丢弃（不放回待补队列），否则队列会被到达车占满。
        if (pv.id >= static_cast<int>(layout.count)) continue;
        if (!road.validLane(pv.lane)) continue;   // 车道没了（场景被切换），丢弃
        // 本轮该车道已补过一辆：再补就会在同一个位置重叠，等下一轮
        if (enough || laneFilled[pv.lane]) {
            deferred.push_back(pv);
            continue;
        }
        // 队尾还没走远：入口被占，本轮不排，等下一轮（保持车距，不硬塞进车流）
        const Vehicle* tail = laneQueueTail(road, pv.lane);
        if (tail != nullptr && tail->x < kRefillEntryX + kRefillTailGap) {
            deferred.push_back(pv);
            continue;
        }
        const double speed = SafetyChecker::entrySpeed(tail, tail ? tail->rearX() - kRefillEntryX : 0,
                                                       std::min(pv.desiredSpeed, kRefillEntryV), IDMParams{});
        if (speed < 0) {
            deferred.push_back(pv);
            continue;
        }
        const int id = road.addVehicleWithId(pv.id, pv.lane, kRefillEntryX, speed,
                                             pv.desiredSpeed);
        if (id < 0) {
            deferred.push_back(pv);
            continue;
        }
        // 回队的车从头开始：换道状态复位 + 一个冷却，避免与上一次换道间隔过近
        if (Vehicle* veh = road.get(id)) {
            veh->lcState = LaneChangeState::Keep;
            veh->lcProgress = 0.0;
            veh->lcCooldown = kRefillCooldown;
        }
        if (pv.isEgo) road.setEgo(id);   // 恢复 ego 标记
        laneFilled[pv.lane] = true;
        ++added;
    }
    road.returnRefillable(deferred);

    // ---- 2) 兜底：待补队列已空、但道路车辆数仍不足时，补一辆新车 ----
    //    场景里若有车被外部直接删掉（不经过回收流程），队列就空了，
    //    此时用一辆中性新车维持"道路不空场"。
    if (road.vehicles.size() >= minVehicles) return added;
    if (!road.pendingVehicles().empty()) return added;

    for (int lane = 0; lane < road.laneCount(); ++lane) {
        if (road.vehicles.size() >= minVehicles) break;
        if (laneQueueTail(road, lane) != nullptr) continue;   // 该车道还有车，不塞
        const double desired = (layout.count > 1) ? layout.cars[1].desiredSpeed : 20.0;
        // 新 id 的首帧必须落在到达事件的合规区间内（轨迹审计 A5：x∈[0.5,6.0]、v∈[10,21]），
        // 因此兜底新车与到达事件同口径：x=4.0、v=20.0。
        if (road.addVehicle(lane, kFallbackEntryX, kFallbackEntryV, desired) >= 0) ++added;
    }
    return added;
}

}  // namespace Scenario
