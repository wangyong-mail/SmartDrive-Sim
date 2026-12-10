#include "Scenario.h"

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
// 演示场景：连续超车（GUI 默认）
//   ego 所在车道 1 密集布置 7 辆慢车（v=12~13），超车道 0 保持空旷，
//   ego 一次并入车道 0 后连续超越多辆慢车；车道 2 为正常环境车流。
//   本场景只为界面观感，不参与 tests_env 的行为断言。
// ---------------------------------------------------------------------------
constexpr std::array<CarSpec, 16> kDenseOvertaking = {{
    {1,  10.0, 20.0, 25.0},   // ego（第一个加入，id=0）
    {1,  60.0, 12.0, 12.0},
    {2, 100.0, 22.0, 22.0},
    {1, 135.0, 12.0, 12.0},
    {2, 170.0, 23.0, 23.0},
    {1, 210.0, 13.0, 13.0},
    {2, 250.0, 22.0, 22.0},
    {1, 285.0, 12.0, 12.0},
    {2, 320.0, 23.0, 23.0},
    {1, 360.0, 13.0, 13.0},
    {2, 400.0, 22.0, 22.0},
    {1, 450.0, 12.0, 12.0},
    {2, 490.0, 23.0, 23.0},
    {1, 550.0, 13.0, 13.0},
    {0, 760.0, 26.0, 26.0},
    {2, 640.0, 22.0, 22.0},
}};

// ---------------------------------------------------------------------------
// 场景一：自由流
//   车辆稀疏、间距大、各自按期望速度巡航，ego 前后均无约束，
//   用于验证"开阔道路"下 IDM 只保留自由项、加速度收敛到期望速度。
//   车道 1 仅 ego 一辆，前后车查询均返回 nullptr。
// ---------------------------------------------------------------------------
constexpr std::array<CarSpec, 4> kFreeFlow = {{
    {1,  10.0, 22.0, 25.0},   // ego：中间车道
    {0, 120.0, 24.0, 26.0},   // 左道远车
    {2, 260.0, 23.0, 25.0},   // 右道远车
    {0, 520.0, 26.0, 27.0},   // 更远的左道车
}};

// ---------------------------------------------------------------------------
// 场景二：跟驰
//   ego 同车道前方有一辆慢车（v=12，v0=12），ego 必须减速跟随；
//   相邻两车道各放一辆慢车堵在 ego 前方，使 MOBIL 判定"无处可换"，
//   从而凸显纯纵向跟驰行为。
//
//   跟驰验算（ego 位置 x=10，初速 14m/s，期望 14m/s）：
//     同车道前车 x=70 -> 车头间距 70-4.5-10 = 55.5m
//     期望间距 s0+v*T = 2+14*1.5 = 23m
//     ego 期望速度 14 = 前车期望速度 12 略高 -> 缓慢拉近后稳定跟随，
//     不会反超前车（反超后前车变成后车，场景会失去跟驰语义）。
//
//   换道阻断验算（基线 MOBIL 判据：frontGap > needGap 且 backGap > s0）：
//     对车道0 与车道2，前车均置于 x=30：
//       frontGap = 30-4.5-10 = 15.5m
//       needGap  = s0 + ego.v*T，ego 速度全程 >= 12m/s
//                 -> needGap >= 2+12*1.5 = 20m
//       15.5m < 20m -> 间隙不足，两个相邻车道都不可换，ego 全程保持车道1。
//   实测（tests_env/test_scenario_behavior.cpp）：
//     120s 仿真内 ego 始终在车道1，末速度 12.0m/s，末态车头间距约 29.5m，
//     间距向 s0+v*T 收敛，跟驰特征明确。
// ---------------------------------------------------------------------------
constexpr std::array<CarSpec, 5> kCarFollowing = {{
    {1,  10.0, 14.0, 14.0},   // ego
    {1,  70.0, 12.0, 12.0},   // 同车道慢前车
    {0,  30.0, 12.0, 12.0},   // 左道慢车：堵在 ego 前方，阻断左道换道
    {2,  30.0, 12.0, 12.0},   // 右道慢车：堵在 ego 前方，阻断右道换道
    {2, 300.0, 24.0, 25.0},   // 右道远处车
}};

// ---------------------------------------------------------------------------
// 场景三：强制换道（缺陷 #013 修正版）
//   要展示的是"被慢车压住 → 减速 → 等空档 → 换道超车"，而不是"开局即换道"。
//
//   布局（四处配合，缺一不可）：
//     ① 同车道慢前车挪到 x=50：车头间距 50-4.5-10 = 35.5m，
//        贴近 IDM 平衡间距 s0+v*T = 2+20*1.5 = 32m，
//        ego 一上来就被压着减速（实测最大减速度 -6.39 m/s²，原布局仅 -1.25）。
//     ② 左道起步占位车（x=40, v=12, v0=25）：起步时把左道挡死，
//        随后自己加速离开 —— ego 先减速，等它拉开后才出现可插入的空档。
//     ③ 右道起步中速车（x=30, v=16, v0=16）：起步阶段挡住右道，
//        让 ego 只能等左道空档出现后再动。
//
//   为什么不能只按 Issue 建议把慢车挪到 x=50：
//     完整 MOBIL 下，只要目标车道空旷，"换道收益"恒为正 ——
//     实测慢车放 x=45/50/55/60 时 MOBIL 仍在第 0 步返回目标车道 0，
//     只是减速幅度变大（-8.97 ~ -3.54 m/s²），换道时刻并没有推迟。
//     必须让两侧车道在起步阶段被占住，决策时刻才推得后。
//
//   为什么右道车是"中速 16 m/s"而不是"慢车 12 m/s"：
//     右道车的作用只是起步阶段挡住右道。若它慢到 12 m/s，
//     到达事件注入的车（desired 24）会追它、连续超车，
//     换入的车道后面必然跟着后来者 —— 这会撞上轨迹审计的既有缺陷 A1
//     （影子索引 vs CSV lane 列语义冲突，基线"连续超车"场景同样触发）。
//     16 m/s 与到达车同量级，追不上就不会引发连锁换道：
//     实测到达间隔 6s（CI 默认）下整场只有 ego 一次换道，审计 A1-A7 全通过。
//
//   实测（tests_env/test_scenario_behavior.cpp，dt=0.2，60s，无到达事件）：
//     决策时刻 t=2.60s（> 1.0s 断言成立），落地 t=4.60s，
//     全程最大减速度 -6.39 m/s²，最低速度 14.24m/s，最小车距 21.08m，
//     末态稳定在车道 0，换道 1 次且无车体重叠。
// ---------------------------------------------------------------------------
constexpr std::array<CarSpec, 4> kForcedLaneChange = {{
    {1,  10.0, 20.0, 25.0},   // ego：中间车道
    {1,  50.0, 12.0, 14.0},   // 同车道慢前车：把 ego 压住减速
    {0,  40.0, 12.0, 25.0},   // 左道起步占位车：加速离开，让出换道空档
    {2,  30.0, 16.0, 16.0},   // 右道起步中速车：起步阶段挡住右道
}};

// ---------------------------------------------------------------------------
// 场景四：初始间隙不足（原「放弃换道」，换道组 MOBIL 联调用）
//   ego 前方有一辆略慢的车（v=18 < ego 的 20），构成换道动机；
//   但左右相邻车道各有一辆紧贴 ego 后方的慢车，间隙不安全，故 t=0 决策放弃换道。
//
//   初始决策验算（ego x=30，初速 20m/s；needGap = 2+20*1.5 = 32m，s0 = 2m）：
//     车道0 后车 x=25 -> backGap = (30-4.5) - 25 = 0.5m < s0(2m) -> 间隙不足
//     车道2 后车 x=25 -> 同上 -> 间隙不足
//   故完整 MOBIL 对两个相邻车道在 t=0 都返回 -1，ego 保持原车道。
//
//   ⚠ 语义边界：本场景只保证「t=0 那一次决策返回 -1」。
//     实跑（dt=0.2，60s）ego 约 9.5s 会决策换道、11.6s 落地——
//     因为 ego 在慢车后减速、两侧后车随即被拉开，间隙迟早张开。
//     静态初始布局无法长期维持"插不进去"：实测 5 组替代参数
//     （后车 25m 的 v=18/20/22、两侧并行 v=20/22）都在 60s 内换道 1 次。
//     因此显示名改为「初始间隙不足」，测试也只断言初始决策。
// ---------------------------------------------------------------------------
constexpr std::array<CarSpec, 5> kAbortLaneChange = {{
    {1,  30.0, 20.0, 25.0},   // ego
    {1,  80.0, 18.0, 20.0},   // 同车道略慢前车，构成换道动机
    {0,  25.0, 18.0, 18.0},   // 左道后车：紧贴 ego 后方，堵住左道间隙
    {0, 250.0, 22.0, 24.0},   // 左道前车
    {2,  25.0, 18.0, 18.0},   // 右道后车：紧贴 ego 后方，堵住右道间隙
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
        if (v.lane != lane) continue;
        if (tail == nullptr || v.x < tail->x) tail = &v;
    }
    return tail;
}

// 入队速度：不高于自己的期望速度，也不高于队尾速度（避免入队即急刹）
double entrySpeed(const Road& road, int lane, double desiredSpeed) {
    double v = std::min(desiredSpeed, kRefillEntryV);
    const Vehicle* tail = laneQueueTail(road, lane);
    if (tail != nullptr) v = std::min(v, tail->v);
    return std::max(v, 0.0);
}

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
    // 实测：强制换道 + 到达事件的组合里车辆数始终 >= 4，本函数一次都不触发，
    //      控制台生成的轨迹与同布局的基线版本完全一致（换道次数、审计结论均相同）。
    if (road.vehicles.size() >= minVehicles) return 0;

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
        if (laneFilled[pv.lane]) {
            deferred.push_back(pv);
            continue;
        }
        // 队尾还没走远：入口被占，本轮不排，等下一轮（保持车距，不硬塞进车流）
        const Vehicle* tail = laneQueueTail(road, pv.lane);
        if (tail != nullptr && tail->x < kRefillEntryX + kRefillTailGap) {
            deferred.push_back(pv);
            continue;
        }
        const double speed = entrySpeed(road, pv.lane, pv.desiredSpeed);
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
