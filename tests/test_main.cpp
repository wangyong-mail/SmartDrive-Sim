// SmartDrive-Sim 内核单元测试
// 设计：零第三方依赖，assert 风格 + 计数宏，失败时打印 文件:行号 与表达式，便于定位。
// 运行：ctest --test-dir build -C Release --output-on-failure
//       或直接执行 build/Release/smartdrive_tests.exe
//
// 覆盖范围（与 tests_env / mobil_selftest 分工）：
//   * 本文件：IDM 公式、两套驾驶风格参数对比、MOBIL 两条准则的决策结果、Road 增删与 ego 标记、
//             场景工厂、到达事件、换道影子索引与冷却、多场景仿真的整体不变量
//   * tests_env：Lane / Road / Scenario 的模块级细节（75 + 12 项）
//   * tests/mobil_selftest：MOBIL 四组参数扫描场景
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include "Road.h"
#include "IDM.h"
#include "MOBIL.h"
#include "Scenario.h"
#include "Simulation.h"

// ---------------- 极简测试框架 ----------------
static int g_pass = 0;
static int g_fail = 0;

// 布尔断言：条件不成立时输出表达式原文
#define CHECK(cond)                                                           \
    do {                                                                      \
        if (cond) {                                                           \
            ++g_pass;                                                         \
        } else {                                                              \
            ++g_fail;                                                         \
            std::printf("[FAIL] %s:%d  %s\n", __FILE__, __LINE__, #cond);     \
        }                                                                     \
    } while (0)

// 浮点断言：|actual - expect| <= eps，失败时打印两个数值，方便看差多少
#define CHECK_NEAR(actual, expect, eps)                                       \
    do {                                                                      \
        const double _a = (actual);                                           \
        const double _e = (expect);                                           \
        if (std::fabs(_a - _e) <= (eps)) {                                    \
            ++g_pass;                                                         \
        } else {                                                              \
            ++g_fail;                                                         \
            std::printf("[FAIL] %s:%d  |%.6f - %.6f| > %.6f\n", __FILE__,     \
                        __LINE__, _a, _e, static_cast<double>(eps));          \
        }                                                                     \
    } while (0)

// ---------------- 用例 1：IDM 开阔道路 ----------------
// 没有前车时只保留自由项：静止车以最大加速度起步，达到期望速度后不再加速。
static void testIdmFreeRoad() {
    IDMParams p;

    Vehicle stopped(0, 0, 0.0, 0.0, 30.0);   // v=0, v0=30
    CHECK_NEAR(IDM::acceleration(stopped, nullptr, p), p.a, 1e-9);

    Vehicle cruise(1, 0, 0.0, 30.0, 30.0);   // v=v0
    CHECK_NEAR(IDM::acceleration(cruise, nullptr, p), 0.0, 1e-9);
}

// ---------------- 用例 2：IDM 遇到慢前车必须减速 ----------------
// 间距 15.5 m、自车比前车快 10 m/s，制动项占主导，加速度必须为负。
static void testIdmBrakesForSlowLeader() {
    IDMParams p;
    Vehicle ego(0, 0, 10.0, 20.0, 25.0);
    Vehicle leader(1, 0, 30.0, 10.0, 15.0);
    CHECK(IDM::acceleration(ego, &leader, p) < 0.0);
}

// ---------------- 用例 3：跟驰收敛、不碰撞、无负速度 ----------------
// 单车道跑 60 s：自车从 20 m/s 追 15 m/s 的前车，
// 期望全程不追尾、速度收敛到前车车速、间距稳定在动态平衡值附近。
static void testFollowingConverges() {
    Simulation sim(3000.0, 1, 3.5);
    const int egoId = sim.road.addVehicle(0, 10.0, 20.0, 30.0);
    sim.road.addVehicle(0, 120.0, 15.0, 15.0);

    double minGap = 1e9;
    bool negativeSpeed = false;
    for (int s = 0; s < 300; ++s) {          // 300 步 × 0.2 s = 60 s
        sim.step(s * sim.dt);
        for (const auto& kv : sim.road.vehicles) {
            const Vehicle& v = kv.second;
            if (v.v < 0.0) negativeSpeed = true;
            const Vehicle* lead = sim.road.leader(v);
            if (lead != nullptr) {
                minGap = std::min(minGap, lead->rearX() - v.x);
            }
        }
    }

    CHECK(!negativeSpeed);                   // 速度不允许积分为负
    CHECK(minGap > 0.0);                     // 全程不追尾

    const Vehicle* ego = sim.road.get(egoId);
    CHECK(ego != nullptr);
    if (ego != nullptr) {
        CHECK_NEAR(ego->v, 15.0, 1.5);       // 收敛到前车车速
        const Vehicle* lead = sim.road.leader(*ego);
        CHECK(lead != nullptr);
        if (lead != nullptr) {
            const double gap = lead->rearX() - ego->x;
            CHECK(gap > 15.0 && gap < 45.0); // 稳定在 s0 + v·T 附近（实测约 25.3 m）
        }
    }
}

// ---------------- 用例 3b：两套驾驶风格参数对比 ----------------
// issue #24 给的场景是 30 m 间距。实测 30 m 时激进版最小加速度约 -7.39 m/s²，
// 还没触及 bMax=12，两车差异主要来自 T/s0，不能验证“bMax 越大刹车越狠”。
// 因此分两组跑：
//   1) 30 m：验证 issue 原始场景下“保守跟得更远”；
//   2) 24 m：让两套 bMax 都真正生效，验证“保守刹车更轻（最小加速度更高）”。
struct IdmStyleRun {
    double minAccel = 1e9;
    double minGap = 1e9;
    bool consistent = true;
    bool negativeSpeed = false;
};

static IdmStyleRun runIdmStyle(const IDMParams& params, double initialGap) {
    Simulation sim(3000.0, 1, 3.5);
    sim.idmParams = params;
    const double egoX = 10.0;
    const int egoId = sim.road.addVehicle(0, egoX, 20.0, 30.0);
    sim.road.addVehicle(0, egoX + initialGap + 4.5, 12.0, 12.0);

    IdmStyleRun r;
    for (int s = 0; s < 300; ++s) {          // 300 步 × 0.2 s = 60 s
        sim.step(s * sim.dt);
        if (!sim.road.verifyIndexConsistency()) r.consistent = false;

        for (const auto& kv : sim.road.vehicles) {
            if (kv.second.v < 0.0) r.negativeSpeed = true;
        }

        const Vehicle* ego = sim.road.get(egoId);
        if (ego == nullptr) break;
        r.minAccel = std::min(r.minAccel, ego->a);

        const Vehicle* lead = sim.road.leader(*ego);
        if (lead != nullptr) {
            r.minGap = std::min(r.minGap, lead->rearX() - ego->x);
        }
    }
    return r;
}

static void testIdmDrivingStyles() {
    const IdmStyleRun cons30 = runIdmStyle(idmConservative(), 30.0);
    const IdmStyleRun aggr30 = runIdmStyle(idmAggressive(), 30.0);
    CHECK(cons30.consistent && aggr30.consistent);
    CHECK(!cons30.negativeSpeed && !aggr30.negativeSpeed);
    CHECK(cons30.minGap > aggr30.minGap);    // 保守跟得更远
    CHECK(cons30.minGap > 0.0 && aggr30.minGap > 0.0);
    // 30m 下有符号 minA 受 bMax 截断影响：保守 -8.000、激进 -7.395。
    // 这里比较制动幅值，证明保守刹车更重；有符号“保守更轻”放到 24m。
    CHECK(std::abs(cons30.minAccel) > std::abs(aggr30.minAccel));

    const IdmStyleRun cons24 = runIdmStyle(idmConservative(), 24.0);
    const IdmStyleRun aggr24 = runIdmStyle(idmAggressive(), 24.0);
    CHECK(cons24.consistent && aggr24.consistent);
    CHECK(!cons24.negativeSpeed && !aggr24.negativeSpeed);
    CHECK(cons24.minAccel > aggr24.minAccel);   // 保守刹车更轻
    CHECK(cons24.minGap > aggr24.minGap);       // 保守跟得更远
    CHECK_NEAR(cons24.minAccel, -idmConservative().bMax, 1e-9);  // 两套 bMax 都生效
    CHECK_NEAR(aggr24.minAccel, -idmAggressive().bMax, 1e-9);

    std::printf("  [style 30m: gap + brake mag] cons minA=%.3f gap=%.3f | aggr minA=%.3f gap=%.3f\n",
                cons30.minAccel, cons30.minGap, aggr30.minAccel, aggr30.minGap);
    std::printf("  [style 24m: bMax binds] cons minA=%.3f gap=%.3f | aggr minA=%.3f gap=%.3f\n",
                cons24.minAccel, cons24.minGap, aggr24.minAccel, aggr24.minGap);
}

// ---------------- 用例 3c：紧急制动上限必须由 bMax 参数化 ----------------
// 重叠/极小间距走兜底分支，返回值应恰好是 -|bMax|，而不是写死的 -12。
static void testIdmBrakingCapParameter() {
    Vehicle ego(0, 0, 0.0, 20.0, 30.0);
    Vehicle leader(1, 0, 0.0, 12.0, 12.0);   // 车尾 -4.5，与 ego 重叠

    IDMParams p;
    p.bMax = 7.5;
    CHECK_NEAR(IDM::acceleration(ego, &leader, p), -7.5, 1e-9);

    p.bMax = -7.5;                            // 负值按幅值处理，不能变成加速
    CHECK_NEAR(IDM::acceleration(ego, &leader, p), -7.5, 1e-9);

    IDMParams slow;
    slow.bMax = 3.0;
    Vehicle fast(2, 0, 0.0, 60.0, 30.0);      // 自由流超速，同样受 bMax 约束
    CHECK_NEAR(IDM::acceleration(fast, nullptr, slow), -3.0, 1e-9);
}

// ---------------- 用例 4：MOBIL 目标车道空 -> 应该换道 ----------------
// 本车道有慢前车、左车道无车，激励准则成立，按“先左后右”应返回 0 号车道。
static void testMobilChangesWhenSafe() {
    Road road(500.0, 3, 3.5);
    const int egoId = road.addVehicle(1, 50.0, 20.0, 25.0);
    road.addVehicle(1, 100.0, 10.0, 14.0);

    const int target = MOBIL::decide(road, *road.get(egoId), IDMParams{}, MOBILParams{});
    CHECK(target == 0);
}

// ---------------- 用例 5：MOBIL 两侧都不安全 -> 放弃换道 ----------------
// 左右车道后车都贴到几何下限以内，任何一侧都不满足间隙约束，必须返回 -1。
static void testMobilRejectsUnsafe() {
    Road road(500.0, 3, 3.5);
    const int egoId = road.addVehicle(1, 50.0, 20.0, 25.0);
    road.addVehicle(1, 100.0, 10.0, 14.0);
    road.addVehicle(0, 44.0, 30.0, 30.0);    // 左后车 1.5 m 内贴身
    road.addVehicle(2, 44.0, 30.0, 30.0);    // 右后车同样贴身

    const int target = MOBIL::decide(road, *road.get(egoId), IDMParams{}, MOBILParams{});
    CHECK(target == -1);
}

// ---------------- 用例 6：MOBIL 安全准则 bSafe ----------------
// 左右车道各有一辆位于 25.5 m 后方、35 m/s 逼近的后车：只看几何间隙会误判为安全，
// 但按安全准则，自车切入后该后车的预测减速度约 -98 m/s²，远低于 -bSafe(-4)，
// 因此必须返回 -1。（基线版本曾把这条写成 XFAIL，MOBIL 完整实现合并后已转正。）
static void testMobilRejectsBsafeViolation() {
    Road road(500.0, 3, 3.5);
    const int egoId = road.addVehicle(1, 50.0, 20.0, 25.0);
    road.addVehicle(1, 100.0, 10.0, 14.0);
    road.addVehicle(0, 20.0, 35.0, 35.0);
    road.addVehicle(2, 20.0, 35.0, 35.0);

    const int target = MOBIL::decide(road, *road.get(egoId), IDMParams{}, MOBILParams{});
    CHECK(target == -1);
}

// ---------------- 用例 7：换道冷却期内不再决策 ----------------
// 冷却期内 MOBIL 必须直接返回 -1，避免两车道来回抖动；冷却结束后重新参与决策。
static void testMobilCooldownBlocksDecision() {
    Road road(500.0, 3, 3.5);
    const int egoId = road.addVehicle(1, 50.0, 20.0, 25.0);
    road.addVehicle(1, 100.0, 10.0, 14.0);
    road.addVehicle(0, 100.0, 5.0, 8.0);     // 左道也有慢车，正常情况下有换道动机

    Vehicle ego = *road.get(egoId);
    ego.lcCooldown = 1.0;                    // 人为置为冷却中
    CHECK(MOBIL::decide(road, ego, IDMParams{}, MOBILParams{}) == -1);

    ego.lcCooldown = 0.0;                    // 冷却结束后应能正常评估（不再被冷却拦截）
    CHECK(MOBIL::decide(road, ego, IDMParams{}, MOBILParams{}) == 2);
}

// ---------------- 用例 8：Road 增删后前后车查询正确 ----------------
// 三辆车 10/50/90 m，删掉中间车后，第一辆车的前车应直接变成第三辆。
static void testRoadIndexAfterRemove() {
    Road road(500.0, 2, 3.5);
    road.addVehicle(0, 10.0, 10.0, 20.0);
    const int b = road.addVehicle(0, 50.0, 10.0, 20.0);
    const int c = road.addVehicle(0, 90.0, 10.0, 20.0);
    CHECK(road.vehicles.size() == 3u);

    Vehicle* leadOfFirst = road.leaderInLane(0, 10.0);
    CHECK(leadOfFirst != nullptr && leadOfFirst->id == b);
    Vehicle* followOfLast = road.followerInLane(0, 90.0);
    CHECK(followOfLast != nullptr && followOfLast->id == b);

    road.removeVehicle(b);
    CHECK(road.vehicles.size() == 2u);
    CHECK(road.get(b) == nullptr);

    leadOfFirst = road.leaderInLane(0, 10.0);
    CHECK(leadOfFirst != nullptr && leadOfFirst->id == c);
    CHECK(road.followerInLane(0, 90.0) != nullptr);

    CHECK(road.leaderInLane(0, 90.0) == nullptr);     // 最前车无前车
    CHECK(road.followerInLane(0, 10.0) == nullptr);   // 最后车无后车
    CHECK(road.verifyIndexConsistency());             // 删除后两份索引仍一一对应
}

// ---------------- 用例 9：车道越界与 ego 标记 ----------------
static void testRoadBoundsAndEgo() {
    Road road(500.0, 3, 3.5);
    CHECK(road.addVehicle(-1, 0.0, 10.0, 20.0) == -1);   // 越界拒绝，且不崩溃
    CHECK(road.addVehicle(3, 0.0, 10.0, 20.0) == -1);
    CHECK(road.vehicles.empty());

    const int id = road.addVehicle(1, 50.0, 10.0, 20.0);
    road.setEgo(id);
    CHECK(road.ego() != nullptr && road.ego()->id == id);
    CHECK(road.ego()->isEgo);

    road.removeVehicle(id);
    CHECK(road.ego() == nullptr);                        // 回收后 ego 标记必须清掉
}

// ---------------- 用例 10：场景工厂 ----------------
// 五个场景都能一键生成、清空上一次布局、标记 ego，且索引自洽。
static void testScenarioFactory() {
    CHECK(Scenario::count() == 5);

    Road road(800.0, 3, 3.5);
    for (int i = 0; i < Scenario::count(); ++i) {
        const ScenarioKind kind = Scenario::byIndex(i);
        const int egoId = Scenario::seed(road, kind);
        CHECK(egoId >= 0);
        CHECK(road.ego() != nullptr && road.ego()->id == egoId);
        CHECK(!road.vehicles.empty());
        CHECK(road.verifyIndexConsistency());
        CHECK(Scenario::name(kind) != nullptr && Scenario::name(kind)[0] != '\0');
    }

    // 重复 seed 必须清空上一次布局：id 从 0 重新开始，nextId 等于车辆数
    const int ego2 = Scenario::seed(road, ScenarioKind::CarFollowing);
    CHECK(ego2 == 0);
    CHECK(road.nextId == static_cast<int>(road.vehicles.size()));
}

// ---------------- 用例 11：到达事件 ----------------
// step 第①步必须真正消费事件堆：到期车辆从起点驶入，同一时刻同车道多车不丢车。
static void testArrivalEvents() {
    Simulation sim(2000.0, 3, 3.5);
    CHECK(sim.road.vehicles.empty());

    sim.scheduleArrival(0.2, 2);
    sim.step(0.2);
    CHECK(sim.road.vehicles.size() == 1u);
    const Vehicle* arrived = sim.road.leaderInLane(2, -1.0);
    CHECK(arrived != nullptr && arrived->lane == 2 && arrived->x > 0.0);

    // 同一时刻两辆车驶入不同车道
    sim.scheduleArrival(0.4, 0);
    sim.scheduleArrival(0.4, 1);
    sim.step(0.4);
    CHECK(sim.road.vehicles.size() == 3u);

    // 同一时刻同一车道两辆车：入口区（x < 车长 + s0）被占时必须顺延，不能叠在一起
    //  —— #012 修复后的契约：第二辆顺延 1 s 再驶入，两车不重叠
    sim.scheduleArrival(0.6, 1);
    sim.scheduleArrival(0.6, 1);
    sim.step(0.6);
    CHECK(sim.road.vehicles.size() == 3u);      // 入口仍被 0.4 s 那辆占着，两辆都顺延
    CHECK(sim.road.lanes[1].size() == 1u);

    // 顺延 1.0 s 重试（0.6 + 1.0 = 1.6）：入口空了，第一辆驶入
    for (int i = 1; i <= 5; ++i) sim.step(0.6 + i * 0.2);
    CHECK(sim.road.vehicles.size() == 4u);
    CHECK(sim.road.lanes[1].size() == 2u);

    // 第二辆再顺延一次（1.6 + 1.0 = 2.6）后才驶入
    for (int i = 1; i <= 5; ++i) sim.step(1.6 + i * 0.2);
    CHECK(sim.road.vehicles.size() == 5u);
    CHECK(sim.road.lanes[1].size() == 3u);
    CHECK(sim.road.verifyIndexConsistency());

    // 车道内相邻两车：前车车尾必须在自己车头之前（间距 > 0，即无物理重叠）
    for (const auto& kv : sim.road.lanes) {
        const auto& byX = kv.vehiclesByX;
        for (auto it = byX.begin(); it != byX.end(); ++it) {
            auto next = std::next(it);
            if (next == byX.end()) break;
            const Vehicle* follower = sim.road.get(it->second);
            const Vehicle* leader = sim.road.get(next->second);
            CHECK(follower != nullptr && leader != nullptr);
            if (follower != nullptr && leader != nullptr) {
                CHECK(leader->rearX() > follower->x);
            }
        }
    }
}

// ---------------- 用例 12：换道过程中的影子索引与落地 ----------------
// 换道 2 秒过渡期内，车辆应同时挂在原车道与目标车道；
// 邻居查询传 excludeId 时不能查到自己；落地后原车道条目必须摘除。
static void testShadowIndexDuringLaneChange() {
    Simulation sim(3000.0, 3, 3.5);
    sim.seedLaneChangeTrigger();
    const int egoId = sim.road.egoId();
    CHECK(egoId >= 0);
    if (egoId < 0) return;
    const int oldLane = sim.road.get(egoId)->lane;

    bool sawChanging = false;
    bool sawLanded = false;
    for (int s = 0; s < 200 && !sawLanded; ++s) {
        sim.step(s * sim.dt);
        const Vehicle* ego = sim.road.get(egoId);
        if (ego == nullptr) break;

        if (ego->lcState == LaneChangeState::Changing && !sawChanging) {
            sawChanging = true;
            CHECK(ego->targetLane != oldLane);
            CHECK(sim.road.lanes[ego->targetLane].contains(egoId));   // 目标车道影子条目
            CHECK(sim.road.lanes[oldLane].contains(egoId));           // 原车道条目仍在
            const Vehicle* lead = sim.road.leaderInLane(ego->targetLane, ego->x, egoId);
            const Vehicle* follow = sim.road.followerInLane(ego->targetLane, ego->x, egoId);
            CHECK(lead == nullptr || lead->id != egoId);              // 不能查到自己
            CHECK(follow == nullptr || follow->id != egoId);
        }

        if (sawChanging && ego->lcState == LaneChangeState::Keep && ego->lane != oldLane) {
            sawLanded = true;
            CHECK(!sim.road.lanes[oldLane].contains(egoId));          // 原车道条目已摘除
            CHECK(ego->lcCooldown > 0.0);                             // 落地即进入冷却
        }
    }
    CHECK(sawChanging);
    CHECK(sawLanded);
}

// ---------------- 用例 13：五套场景的仿真整体不变量 ----------------
// 每个场景跑 30 s：索引自洽（verifyIndexConsistency）、速度非负、同车道不追尾。
// 早期版本手写遍历 map 比对，影子索引上线后会误判；改用环境组提供的自检接口，
// 一车挂两条车道的约定由 Road 内部负责。
static void testSimulationInvariants() {
    const ScenarioKind kinds[] = {ScenarioKind::FreeFlow, ScenarioKind::CarFollowing,
                                  ScenarioKind::ForcedLaneChange,
                                  ScenarioKind::AbortLaneChange,
                                  ScenarioKind::DenseOvertaking};

    for (ScenarioKind kind : kinds) {
        Simulation sim(1200.0, 3, 3.5);
        sim.seedScenarioOf(kind);

        bool consistent = true;
        bool negativeSpeed = false;
        bool overlap = false;
        std::string reason;

        for (int s = 0; s < 150; ++s) {          // 150 步 × 0.2 s = 30 s
            sim.step(s * sim.dt);
            if (!sim.road.verifyIndexConsistency(&reason)) consistent = false;

            for (const auto& kv : sim.road.vehicles) {
                const Vehicle& v = kv.second;
                if (v.v < 0.0) negativeSpeed = true;
                const Vehicle* lead = sim.road.leader(v);
                if (lead != nullptr && lead->rearX() - v.x <= 0.0) overlap = true;
            }
        }

        if (!consistent) {
            std::printf("  [%s] %s\n", Scenario::name(kind), reason.c_str());
        }
        CHECK(consistent);
        CHECK(!negativeSpeed);
        CHECK(!overlap);
    }
}

static void testSafety() {
    const IDMParams p;
    Vehicle car(0, 0, 0, 20, 25), escaping(1, 0, 24.5, 45, 45);
    CHECK(IDM::acceleration(car, &escaping, p) > 0);

    // 评审反例：目标前车几乎静止，后车受益不能抵消自车风险。
    Simulation review(3000, 3, 3.5);
    Road& r = review.road;
    r.setEgo(r.addVehicle(1, 300, 28.108, 33));
    r.addVehicle(1, 321.179, 12.508, 12.508);
    const int slow = r.addVehicle(0, 327.089, 1.356, 1.356);
    r.addVehicle(0, 248.349, 22.673, 22.673);
    CHECK(IDM::rawAcceleration(*r.ego(), r.get(slow), p) < -p.bMax);
    CHECK(MOBIL::decide(r, *r.ego(), p, {}) == 2);
    Simulation blocked = review;
    blocked.road.addVehicle(2, 300, 20, 25);
    CHECK(MOBIL::decide(blocked.road, *blocked.road.ego(), p, {}) == -1);
    for (int i = 0; i < 15; ++i) review.step(i * review.dt);
    CHECK(review.collision.empty());
    CHECK(r.ego() && r.ego()->lane == 2 && review.completedChanges == 1);

    Road equal(500, 2, 3.5);
    equal.setEgo(equal.addVehicle(1, 10, 18, 30));
    equal.addVehicle(1, 35, 18, 20);
    CHECK(MOBIL::decide(equal, *equal.ego(), p, {}) == 0);
    equal.addVehicle(0, 10, 20, 25);
    CHECK(MOBIL::decide(equal, *equal.ego(), p, {}) == -1);

    Simulation sim(800, 2, 3.5);
    auto& road = sim.road;
    road.setEgo(road.addVehicle(1, 10, 20, 25));
    road.addVehicle(1, 30, 30, 30);
    road.addVehicle(0, 44, 0, 10);
    auto& ego = *road.ego();
    ego.lcState = LaneChangeState::Changing;
    ego.targetLane = 0;
    ego.lcProgress = 0.4;
    road.rebuildLaneIndex();
    sim.step(0);
    CHECK(ego.lcState == LaneChangeState::Abort);
    CHECK(ego.a < -4);
    CHECK(ego.y > 0 && ego.y < 3.5);
    CHECK(road.lanes[0].contains(ego.id));
    for (int i = 1; i <= 3; ++i) sim.step(i * sim.dt);
    CHECK(ego.lane == 1 && ego.lcState == LaneChangeState::Keep);
    CHECK_NEAR(ego.y, 3.5, 1e-9);
    CHECK(!road.lanes[0].contains(ego.id));
    CHECK(sim.collision.empty() && sim.completedChanges == 0);

    // 目标车道后车加速时，只有原车道仍可用才允许返回。
    Simulation closing(800, 2, 3.5);
    auto& lanes = closing.road;
    lanes.setEgo(lanes.addVehicle(1, 100, 18, 25));
    const int rearId = lanes.addVehicle(0, 67, 17, 30);
    auto& changing = *lanes.ego();
    changing.targetLane = 0;
    changing.lcProgress = 0.3;
    changing.lcState = LaneChangeState::Changing;
    lanes.rebuildLaneIndex();
    closing.step(0);
    CHECK(changing.lcState == LaneChangeState::Changing);
    lanes.get(rearId)->v = 27;
    closing.step(0.2);
    CHECK(changing.lcState == LaneChangeState::Abort);
    for (int i = 2; i <= 6; ++i) closing.step(i * closing.dt);
    CHECK(closing.collision.empty() && changing.lane == 1 && !changing.crossing());

    Road passing(800, 2, 3.5);
    passing.setEgo(passing.addVehicle(0, 100, 20, 25));
    passing.addVehicle(0, 57, 28, 30);
    CHECK(MOBIL::decide(passing, *passing.ego(), {}, {}) == 1);
    passing.addVehicle(1, 99, 22, 25);
    CHECK(MOBIL::decide(passing, *passing.ego(), {}, {}) == -1);

    Simulation queue(800, 3, 3.5);
    queue.seedScenarioOf(ScenarioKind::DenseOvertaking);
    for (int i = 0; i < 239; ++i) queue.scheduleArrival((i + 1) * 0.5, i % 3);
    for (int i = 0; i < 600; ++i) queue.step(i * queue.dt);
    CHECK(queue.collision.empty());
    CHECK(queue.admitted > 0 && queue.waiting > 0 && queue.delayed > 0);
    CHECK(queue.admitted + queue.waiting == 239 && queue.blockedArrivals() == 0);
    CHECK(queue.events.empty());

    Simulation overlap(800, 1, 3.5);
    overlap.road.addVehicle(0, 0, 0, 10);
    overlap.road.addVehicle(0, 4.4, 0, 10);
    overlap.step(0);
    CHECK(!overlap.collision.empty());
}

// 验证首次驶过 800 m 的实际交互，不把回收车辆或变道次数当成超车。
static void testDenseOvertaking() {
    Simulation sim(800, 3, 3.5);
    sim.seedScenarioOf(ScenarioKind::DenseOvertaking);
    const int original = sim.road.nextId;
    for (const auto& lane : sim.road.lanes) CHECK(lane.size() >= 5);
    const auto& road = sim.road;
    const auto* fast = road.followerInLane(0, road.ego()->x, road.egoId());
    CHECK(fast && fast->v > road.ego()->v + 8);
    if (!fast) return;
    const int fastId = fast->id;
    Road clear = road;
    clear.removeVehicle(fastId);
    CHECK(MOBIL::decide(clear, *clear.ego(), {}, {}) == 0);
    CHECK(MOBIL::decide(road, *road.ego(), {}, {}) == -1);
    bool cleared = false, merged = false;
    std::vector<bool> ahead(original), passed(original);
    for (int id = 1; id < original; ++id)
        ahead[id] = road.get(id)->x > road.ego()->x;
    bool left = false, right = false, finished = false;
    for (int i = 0; i < 300; ++i) {
        if (i && i % 10 == 0) sim.scheduleArrival(i * sim.dt, (i / 10 - 1) % 3);
        sim.step(i * sim.dt);
        const auto* ego = sim.road.ego();
        if (!ego || !sim.collision.empty()) break;
        const auto* passing = road.get(fastId);
        if (passing && passing->rearX() > ego->x) cleared = true;
        if (!cleared) CHECK(ego->lane == 1 && !ego->crossing());
        if (!merged && ego->crossing()) {
            CHECK(cleared && ego->targetLane == 0);
            merged = true;
        }
        left |= ego->lane == 0;
        right |= ego->lane == 2;
        for (int id = 1; id < original; ++id) {
            const auto* car = sim.road.get(id);
            if (ahead[id] && car && ego->rearX() > car->x) passed[id] = true;
        }
        if (ego->x >= sim.road.length) {
            finished = true;
            break;
        }
    }
    CHECK(finished && sim.collision.empty());
    CHECK(cleared && merged);
    CHECK(left && right && sim.completedChanges >= 4);
    CHECK(std::count(passed.begin(), passed.end(), true) >= 6);
}

int main() {
    testDenseOvertaking();
    testSafety();
    std::printf("SmartDrive-Sim unit tests\n");
    testIdmFreeRoad();
    testIdmBrakesForSlowLeader();
    testFollowingConverges();
    testIdmDrivingStyles();
    testIdmBrakingCapParameter();
    testMobilChangesWhenSafe();
    testMobilRejectsUnsafe();
    testMobilRejectsBsafeViolation();
    testMobilCooldownBlocksDecision();
    testRoadIndexAfterRemove();
    testRoadBoundsAndEgo();
    testScenarioFactory();
    testArrivalEvents();
    testShadowIndexDuringLaneChange();
    testSimulationInvariants();

    std::printf("=== %d passed, %d failed ===\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}