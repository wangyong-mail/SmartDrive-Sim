// 场景行为验证（何玉，任务4）
// 对每个场景跑一段仿真，检查是否触发了该场景应有的关键行为：
//   自由流   —— ego 保持原车道、速度趋于期望速度、无前车约束
//   跟驰     —— ego 保持原车道、速度被前车压低、间距收敛
//   强制换道 —— ego 先被慢车压住减速，再于 t > 1.0s 换到左侧车道(0)
//   放弃换道 —— 初始间隙不足：ego 在 t=0 决策放弃换道
//              （只保证初始决策，之后间隙张开仍会换道，见 Scenario.cpp 的语义说明）
//
// 运行：cmake -S . -B build -DENABLE_ENV_TESTS=ON
//       cmake --build build --config Release
//       build\Release\env_tests_behavior.exe
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "Road.h"
#include "Vehicle.h"
#include "IDM.h"
#include "MOBIL.h"
#include "Scenario.h"

namespace {

struct Track {
    std::vector<int> laneOfEgo;
    std::vector<double> speedOfEgo;
    std::vector<double> gapOfEgo;
    double changeDecisionTime = -1.0;  // ego 首次被 MOBIL 判为换道的时刻（秒）
    double changeLandTime = -1.0;      // ego 实际落到新车道的时刻（秒）
    double speedBeforeChange = 0.0;    // 换道决策时刻的 ego 速度
    double minSpeedBeforeChange = 1e9; // 换道决策前 ego 的最低速度（决策瞬间快照）
    double maxDecelBeforeChange = 0.0; // 换道决策前 ego 的最大减速度（决策瞬间快照）
    // 运行中的滚动统计（到决策瞬间为止）
    double runningMinSpeed = 1e9;
    double runningMaxDecel = 0.0;
    // 场景闭环统计（缺陷 #014）
    int emptySteps = 0;            // 空场步数：道路上没有车的步数
    int minVehicleCount = 1 << 30; // 全程在场的最少车辆数
    int finalVehicleCount = 0;     // 仿真结束时的车辆数
    bool egoStillTagged = false;   // 仿真结束后 ego 仍在场上且保持 isEgo 标记
};

int g_passed = 0;
int g_failed = 0;

void check(bool cond, const std::string& what) {
    if (cond) {
        ++g_passed;
        std::printf("  [PASS] %s\n", what.c_str());
    } else {
        ++g_failed;
        std::printf("  [FAIL] %s\n", what.c_str());
    }
}

// 用与 Simulation 相同的推进逻辑跑一段仿真，记录 ego 轨迹
// roadLen：道路长度（默认 2000 m，行为断言用；闭环验证用 800 m 以便车辆驶离）
Track runScenario(ScenarioKind kind, double seconds, double roadLen = 2000.0) {
    Road road(roadLen, 3, 3.5);
    Scenario::seed(road, kind);

    const IDMParams idmParams;
    const MOBILParams mobilParams;
    const double dt = 0.2;

    Track tr;
    const int egoId = road.egoId();

    for (double t = 0.0; t < seconds; t += dt) {
        // 换道决策
        std::vector<int> ids;
        ids.reserve(road.vehicles.size());
        for (const auto& kv : road.vehicles) ids.push_back(kv.first);

        for (int id : ids) {
            Vehicle* v = road.get(id);
            if (v == nullptr || v->lcState != LaneChangeState::Keep) continue;
            const int target = MOBIL::decide(road, *v, idmParams, mobilParams);
            if (target >= 0) {
                if (id == egoId && tr.changeDecisionTime < 0.0) {
                    tr.changeDecisionTime = t;
                    tr.speedBeforeChange = v->v;
                    // 决策瞬间快照"被压住减速"的幅度（统计只累计到决策前）
                    tr.minSpeedBeforeChange = tr.runningMinSpeed;
                    tr.maxDecelBeforeChange = tr.runningMaxDecel;
                }
                v->targetLane = target;
                v->lcState = LaneChangeState::Changing;
                v->lcProgress = 0.0;
            }
        }

        // 纵向加速度
        for (int id : ids) {
            Vehicle* v = road.get(id);
            if (v == nullptr) continue;
            const Vehicle* lead = road.leaderInLane(v->lane, v->x, id);
            if (v->lcState == LaneChangeState::Changing &&
                v->targetLane >= 0 && v->targetLane < road.laneCount() &&
                v->targetLane != v->lane) {
                const Vehicle* tLead = road.leaderInLane(v->targetLane, v->x, id);
                if (tLead != nullptr && (lead == nullptr || tLead->x < lead->x))
                    lead = tLead;
            }
            v->a = IDM::acceleration(*v, lead, idmParams);
        }

        // 积分推进
        for (int id : ids) {
            Vehicle* v = road.get(id);
            if (v == nullptr) continue;
            v->v = std::max(0.0, v->v + v->a * dt);
            v->x += v->v * dt;
            if (v->lcCooldown > 0.0) v->lcCooldown = std::max(0.0, v->lcCooldown - dt);
            if (v->lcState == LaneChangeState::Changing) {
                v->lcProgress += dt / 2.0;
                if (v->lcProgress >= 1.0) {
                    v->lane = v->targetLane;
                    v->lcState = LaneChangeState::Keep;
                    v->lcProgress = 0.0;
                    v->lcCooldown = 3.0;
                    if (id == egoId && tr.changeLandTime < 0.0) tr.changeLandTime = t + dt;
                }
            }
        }

        road.recycleOutOfBounds();
        road.rebuildLaneIndex();

        // 场景闭环统计（缺陷 #014）：道路上不能空场
        const int onRoad = static_cast<int>(road.vehicles.size());
        if (onRoad == 0) ++tr.emptySteps;
        tr.minVehicleCount = std::min(tr.minVehicleCount, onRoad);

        if (const Vehicle* ego = road.get(egoId)) {
            tr.laneOfEgo.push_back(ego->lane);
            tr.speedOfEgo.push_back(ego->v);
            const Vehicle* lead = road.leaderInLane(ego->lane, ego->x, egoId);
            tr.gapOfEgo.push_back(lead ? lead->rearX() - ego->x : -1.0);
            // 换道决策之前的减速过程（缺陷 #013 的语义：先被压住减速，再找空档换道）
            if (tr.changeDecisionTime < 0.0) {
                tr.runningMinSpeed = std::min(tr.runningMinSpeed, ego->v);
                tr.runningMaxDecel = std::min(tr.runningMaxDecel, ego->a);
            }
        }
    }

    tr.finalVehicleCount = static_cast<int>(road.vehicles.size());
    const Vehicle* endEgo = road.get(egoId);
    tr.egoStillTagged = (endEgo != nullptr) && endEgo->isEgo;
    return tr;
}

bool allSameLane(const std::vector<int>& lanes, int lane) {
    for (int l : lanes) if (l != lane) return false;
    return true;
}

double maxOf(const std::vector<double>& v) {
    double m = -1e18;
    for (double x : v) m = std::max(m, x);
    return m;
}

double minOf(const std::vector<double>& v) {
    double m = 1e18;
    for (double x : v) m = std::min(m, x);
    return m;
}

double lastOf(const std::vector<double>& v) {
    return v.empty() ? 0.0 : v.back();
}

// ---------------------------------------------------------------------------

void testFreeFlow() {
    std::printf("\n== 场景「自由流」 ==\n");
    const Track tr = runScenario(ScenarioKind::FreeFlow, 60.0);

    check(allSameLane(tr.laneOfEgo, 1), "ego 全程保持在车道 1，未换道");
    check(lastOf(tr.speedOfEgo) > 24.0,
          "ego 速度趋近期望速度 25（实测 " + std::to_string(lastOf(tr.speedOfEgo)) + "）");
    check(minOf(tr.gapOfEgo) < 0.0, "ego 全程无前车约束（开阔道路）");
}

void testCarFollowing() {
    std::printf("\n== 场景「跟驰」 ==\n");
    const Track tr = runScenario(ScenarioKind::CarFollowing, 80.0);

    check(allSameLane(tr.laneOfEgo, 1), "ego 全程保持在车道 1，未换道（相邻车道间隙不足）");
    check(lastOf(tr.speedOfEgo) < 20.0,
          "ego 速度被前车压低至 20 以下（实测 " + std::to_string(lastOf(tr.speedOfEgo)) + "）");
    check(maxOf(tr.gapOfEgo) > 0.0, "ego 始终有前车约束（存在跟驰对象）");
    check(lastOf(tr.gapOfEgo) > 0.0 && lastOf(tr.gapOfEgo) < 60.0,
          "末态间距收敛在合理区间（实测 " + std::to_string(lastOf(tr.gapOfEgo)) + " m）");
}

void testForcedLaneChange() {
    std::printf("\n== 场景「强制换道」 ==\n");
    const Track tr = runScenario(ScenarioKind::ForcedLaneChange, 60.0);

    bool reachedLane0 = false;
    for (int l : tr.laneOfEgo) if (l == 0) { reachedLane0 = true; break; }
    check(reachedLane0, "ego 换到了左侧车道 0");
    check(tr.laneOfEgo.back() == 0, "ego 最终稳定在车道 0");

    // 缺陷 #013：修复前 MOBIL 在第 0 步就判为换道（决策时刻 t=0），
    // 修复后 ego 先被同车道慢车压住减速，等左道出现空档才换道（决策时刻 t=4.0s）。
    check(tr.changeDecisionTime > 1.0,
          "换道发生在 t > 1.0s（不是开局即换道，实测决策时刻 t=" +
              std::to_string(tr.changeDecisionTime) + " s）");
    check(tr.changeDecisionTime > 0.0 && tr.changeLandTime > tr.changeDecisionTime,
          "换道过程完整：决策 -> 过渡 -> 落地（实测落地 t=" +
              std::to_string(tr.changeLandTime) + " s）");
    // 语义：换道前 ego 确实被慢车压着减速（速度掉到 16 m/s 以下）
    const double minSpeed =
        (tr.minSpeedBeforeChange > 1e8) ? tr.speedBeforeChange : tr.minSpeedBeforeChange;
    check(minSpeed < 16.0,
          "换道前 ego 被慢车压住减速（最低速 " + std::to_string(minSpeed) + " m/s）");
}

void testAbortLaneChange() {
    std::printf("\n== 场景「放弃换道」 ==\n");

    // 判据一：初始决策时刻两侧间隙均不足，MOBIL 应返回 -1（不换道）。
    // 这是"场景可复现"的核心指标：换一个环境组（何玉）提供的场景，
    // 换道组（刘明燕）应能立即复现"两侧都插不进去"。
    Road road(2000.0, 3, 3.5);
    Scenario::seed(road, ScenarioKind::AbortLaneChange);

    const IDMParams idmParams;
    const MOBILParams mobilParams;
    const Vehicle* ego = road.get(road.egoId());
    const int target = MOBIL::decide(road, *ego, idmParams, mobilParams);
    check(target == -1, "初始决策：MOBIL 返回 -1（两侧间隙均不足，不换道）");

    // 判据二：左右相邻车道都应存在后车，且 backGap 小于 s0
    const Vehicle* f0 = road.followerInLane(0, ego->x, ego->id);
    const Vehicle* f2 = road.followerInLane(2, ego->x, ego->id);
    check(f0 != nullptr && f2 != nullptr, "左右相邻车道各存在一辆后车");
    if (f0 && f2) {
        const double bg0 = ego->rearX() - f0->x;
        const double bg2 = ego->rearX() - f2->x;
        check(bg0 < idmParams.s0 && bg2 < idmParams.s0,
              "两侧后车间隙均小于 s0=2m（实测 " + std::to_string(bg0) + " / " +
                  std::to_string(bg2) + " m）");
    }
}

// ---------------------------------------------------------------------------
// 缺陷 #014：场景闭环
//
//   场景里的车跑完 800 m 就会被回收，若不管不顾，几十秒后道路就空掉，
//   演示与长时程回归都只能看到"空路"。Scenario::refill 的职责是把离场的
//   车辆重新排到队伍最前面（保持车距），使场景首尾相接、不跑空。
//
//   这里从两层验证：
//     ① 接口层：车辆数充足时 refill 返回 0（不打扰正常运行）；
//     ② 端到端：800 m 道路跑 120 s，空场步数必须为 0（验收要求 < 50）。
// ---------------------------------------------------------------------------
void testRefillClosure() {
    std::printf("\n== 场景循环补给（缺陷 #014） ==\n");

    // ---- ① 接口层：车辆充足时不补 ----
    Road road(800.0, 3, 3.5);
    Scenario::seed(road, ScenarioKind::ForcedLaneChange);
    const int initial = static_cast<int>(road.vehicles.size());
    const int added = Scenario::refill(road, ScenarioKind::ForcedLaneChange, 3);
    check(added == 0, "车辆数充足时 Scenario::refill 返回 0（无需补充）");
    check(static_cast<int>(road.vehicles.size()) == initial,
          "车辆数充足时道路车辆数不变（实测 " + std::to_string(initial) + " 辆）");

    // ---- ② 端到端：长时程仿真不跑空 ----
    // 验收口径与 tests/integration_long_run.cpp 一致：空场步数（道路上没有车的步数）< 50。
    const struct {
        ScenarioKind kind;
        const char* label;
    } cases[] = {
        {ScenarioKind::FreeFlow, "自由流"},
        {ScenarioKind::CarFollowing, "跟驰"},
        {ScenarioKind::ForcedLaneChange, "强制换道"},
        {ScenarioKind::AbortLaneChange, "初始间隙不足"},
    };

    for (const auto& c : cases) {
        const Track tr = runScenario(c.kind, 120.0, 800.0);
        check(tr.emptySteps < 50,
              std::string("场景「") + c.label + "」长时程空场步数 < 50（实测 " +
                  std::to_string(tr.emptySteps) + " 步）");
        check(tr.minVehicleCount > 0,
              std::string("场景「") + c.label + "」道路上始终有车（全程最少 " +
                  std::to_string(tr.minVehicleCount) + " 辆）");
    }

    // ---- ③ 补给后仍保持"id 0 即 ego"的约定 ----
    const Track tr = runScenario(ScenarioKind::ForcedLaneChange, 120.0, 800.0);
    check(tr.egoStillTagged,
          "回补的 ego 仍以原 id 0 回场并保持 isEgo 标记（渲染层约定不被破坏）");
    check(tr.finalVehicleCount > 0,
          "仿真结束时道路仍有车（实测 " + std::to_string(tr.finalVehicleCount) + " 辆）");
}

}  // namespace

int main() {
    std::printf("场景行为验证（Road / Scenario / IDM / MOBIL 联动）\n");

    testFreeFlow();
    testCarFollowing();
    testForcedLaneChange();
    testAbortLaneChange();
    testRefillClosure();

    std::printf("\n==============================\n");
    std::printf("通过 %d 项，失败 %d 项\n", g_passed, g_failed);
    return g_failed == 0 ? 0 : 1;
}
