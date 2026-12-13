// =====================================================================
//  MOBIL 换道模型自测（任务3 / 刘明燕）
//  用途：不依赖界面，直接验证两条准则与仿真级行为。
//  编译（在项目根目录，MinGW / Linux）：
//      g++ -std=c++17 -Iinclude src/IDM.cpp src/MOBIL.cpp src/Road.cpp
//          src/Vehicle.cpp src/Simulation.cpp tests/mobil_selftest.cpp -o mobil_selftest
//  注意：本文件不在 CMake 的编译目标里，不会被主工程自动构建。
// =====================================================================
#include <cstdio>
#include <cmath>
#include <vector>
#include <string>

#include "Road.h"
#include "Vehicle.h"
#include "IDM.h"
#include "MOBIL.h"
#include "Simulation.h"

namespace {

void banner(const char* title) {
    std::printf("\n========== %s ==========\n", title);
}

// 把参与 MOBIL 判定的六个加速度全部打印出来，便于逐项对照公式
void dumpAccelerations(const Road& road, const Vehicle& ego, int target,
                       const IDMParams& idm, const MOBILParams& mp) {
    const Vehicle* oldLead   = road.leaderInLane(ego.lane, ego.x);
    const Vehicle* oldFollow = road.followerInLane(ego.lane, ego.x);
    const Vehicle* newLead   = road.leaderInLane(target, ego.x);
    const Vehicle* newFollow = road.followerInLane(target, ego.x);

    const double aEgo       = IDM::acceleration(ego, oldLead, idm);
    const double aEgoNew    = IDM::acceleration(ego, newLead, idm);
    const double aNew       = (newFollow != nullptr) ? IDM::acceleration(*newFollow, newLead, idm) : 0.0;
    const double aNewAfter  = (newFollow != nullptr) ? IDM::acceleration(*newFollow, &ego, idm) : 0.0;
    const double aOld       = (oldFollow != nullptr) ? IDM::acceleration(*oldFollow, &ego, idm) : 0.0;
    const double aOldAfter  = (oldFollow != nullptr) ? IDM::acceleration(*oldFollow, oldLead, idm) : 0.0;

    std::printf("  target lane = %d\n", target);
    std::printf("  frontGap = %8.2f m , backGap = %8.2f m\n",
                (newLead != nullptr) ? newLead->rearX() - ego.x : -1.0,
                (newFollow != nullptr) ? ego.rearX() - newFollow->x : -1.0);
    std::printf("  a_ego      (now ) = %7.3f\n", aEgo);
    std::printf("  a'_ego     (new ) = %7.3f\n", aEgoNew);
    std::printf("  a_new      (now ) = %7.3f\n", aNew);
    std::printf("  a'_new     (new ) = %7.3f   -> safety: %s (limit -bSafe = %.2f)\n",
                aNewAfter, (aNewAfter >= -mp.bSafe) ? "PASS" : "FAIL", mp.bSafe);
    std::printf("  a_old      (now ) = %7.3f\n", aOld);
    std::printf("  a'_old     (new ) = %7.3f\n", aOldAfter);

    const double ownGain     = aEgoNew - aEgo;
    const double newEffect   = aNewAfter - aNew;
    const double oldEffect   = aOldAfter - aOld;
    const double incentive   = ownGain + mp.politeness * (newEffect + oldEffect);
    std::printf("  incentive = %.3f  (own %.3f + p %.2f * [%.3f + %.3f]) vs deltaAth %.2f -> %s\n\n",
                incentive, ownGain, mp.politeness, newEffect, oldEffect, mp.deltaAth,
                (incentive > mp.deltaAth) ? "PASS" : "FAIL");
}

// 按“当前状态”再跑一遍判定，返回 decide 的结果
int judge(const Road& road, const Vehicle& ego, const IDMParams& idm, const MOBILParams& mp) {
    return MOBIL::decide(road, ego, idm, mp);
}

// 逐车道检查同一车道内相邻车辆是否发生纵向重叠
int checkOverlap(const Road& road, double t) {
    int bad = 0;
    for (const Lane& L : road.lanes) {
        const Vehicle* prev = nullptr;
        for (const auto& kv : L.vehiclesByX) {
            const Vehicle* cur = road.get(kv.second);
            if (prev != nullptr && cur != nullptr) {
                const double gap = cur->rearX() - prev->x;
                if (gap < -1e-9) {
                    std::printf("  !!! OVERLAP t=%.1f lane=%d  veh %d behind veh %d, gap=%.2f\n",
                                t, L.index, prev->id, cur->id, gap);
                    ++bad;
                }
            }
            prev = cur;
        }
    }
    return bad;
}

// ---------------- 场景 1：安全可换（左侧空、慢前车） ----------------
int scenarioOne() {
    banner("Scenario 1: both safe, empty right lane -> expect RIGHT (2)");
    Road road(400.0, 3, 3.5);
    const int egoId = road.addVehicle(1, 10.0, 20.0, 25.0);   // 智能车
    road.addVehicle(1, 60.0, 12.0, 14.0);                     // 同车道慢前车
    road.addVehicle(0, 40.0, 22.0, 24.0);                     // 左道前车（较远）

    const Vehicle& ego = *road.get(egoId);
    IDMParams idm;
    MOBILParams mp;

    dumpAccelerations(road, ego, 2, idm, mp);
    dumpAccelerations(road, ego, 0, idm, mp);
    const int target = judge(road, ego, idm, mp);
    std::printf("  decide() = %d   %s\n", target, (target == 2) ? "[OK]" : "[MISMATCH]");
    return (target == 2) ? 0 : 1;
}

// ---------------- 场景 2：安全准则否决（两侧后车都贴太近） ----------------
int scenarioTwo() {
    banner("Scenario 2: target-lane follower too close -> expect NO CHANGE (-1)");
    Road road(600.0, 3, 3.5);
    const int egoId = road.addVehicle(1, 30.0, 20.0, 25.0);
    road.addVehicle(1, 70.0, 12.0, 14.0);      // 慢前车
    road.addVehicle(0, 15.0, 28.0, 30.0);      // 左道后车：快且贴得近
    road.addVehicle(0, 250.0, 22.0, 24.0);     // 左道前车（远，几何无碍）
    road.addVehicle(2, 5.0, 25.0, 28.0);       // 右道后车：同样不友好

    const Vehicle& ego = *road.get(egoId);
    IDMParams idm;
    MOBILParams mp;

    dumpAccelerations(road, ego, 0, idm, mp);  // 左道：几何过、安全不过
    const int target = judge(road, ego, idm, mp);
    std::printf("  decide() = %d   %s\n", target, (target == -1) ? "[OK]" : "[MISMATCH]");
    return (target == -1) ? 0 : 1;
}

// ---------------- 场景 3：礼貌系数 p 的影响 ----------------
int scenarioThree() {
    banner("Scenario 3: politeness sweep (same road, different p) -> more p, more conservative");
    Road road(400.0, 3, 3.5);
    const int egoId = road.addVehicle(1, 30.0, 20.0, 25.0);
    road.addVehicle(1, 90.0, 12.0, 14.0);      // 慢前车
    road.addVehicle(0, 200.0, 24.0, 26.0);     // 左道前车（远，是理想车道）
    road.addVehicle(0, 5.0, 20.0, 24.0);       // 左道后车：与 ego 同速，会被轻微影响
    road.addVehicle(2, 45.0, 6.0, 12.0);       // 右道堵死（几何不过），排除干扰

    const Vehicle& ego = *road.get(egoId);
    IDMParams idm;

    const double ps[] = {0.0, 0.3, 0.6, 0.8, 1.0};
    int mismatches = 0;
    int expectedChanges = 0;
    std::printf("  p      decide\n");
    for (double p : ps) {
        MOBILParams mp;
        mp.politeness = p;
        const int t = judge(road, ego, idm, mp);
        std::printf("  %.1f    %d\n", p, t);
        if (p <= 0.6 && t != 0) ++mismatches;
        if (p >= 0.8 && t != -1) ++mismatches;
        if (t == 0) ++expectedChanges;
    }
    std::printf("  -> changes at small p: %d of 5 %s\n", expectedChanges,
                (mismatches == 0) ? "[OK]" : "[MISMATCH]");
    return (mismatches == 0) ? 0 : 1;
}

// ---------------- 场景 4：仿真级 -- 内置场景跑 60 秒 ----------------
int scenarioFour() {
    banner("Scenario 4: full simulation (seedScenario, 60 s) -- trace + overlap check");
    Simulation sim(1000.0, 3, 3.5);
    sim.seedScenario();

    const double dt = sim.dt;
    int overlapCount = 0;
    int laneChanges = 0;
    int lastLane = -1;
    std::string lastState;
    double lastV = 0.0;

    for (int step = 0; step < 300; ++step) {
        const double t = step * dt;
        sim.step(t);
        if (!sim.collision.empty()) return 1;

        const Vehicle* ego = sim.road.get(0);
        if (ego == nullptr) break;

        const std::string tag = ego->stateTag();
        lastV = ego->v;
        const bool changed = (ego->lane != lastLane || tag != lastState);
        if (changed) {
            if (lastLane >= 0 && ego->lane != lastLane) ++laneChanges;
            lastLane = ego->lane;
            lastState = tag;
        }
        if (changed || step % 10 == 0) {
            const Vehicle* lead = sim.road.leaderInLane(ego->lane, ego->x);
            std::printf("  t=%5.1f  lane=%d  state=%-9s x=%7.2f  v=%5.2f  gap=%6.1f\n",
                        t, ego->lane, tag.c_str(), ego->x, ego->v,
                        (lead != nullptr) ? lead->rearX() - ego->x : -1.0);
        }
        overlapCount += checkOverlap(sim.road, t);
    }
    const Vehicle* finalEgo = sim.road.get(0);
    const double finalV = (finalEgo != nullptr) ? finalEgo->v : lastV;
    std::printf("  lane changes of ego = %d , overlap events = %d , last v = %.2f %s\n",
                laneChanges, overlapCount, finalV,
                (laneChanges >= 1 && overlapCount == 0 && finalV > 20.0) ? "[OK]" : "[FAIL]");
    return (laneChanges >= 1 && overlapCount == 0 && finalV > 20.0) ? 0 : 1;
}

}  // namespace

int main() {
    std::printf("MOBIL self-test\n");
    int failed = 0;
    failed += scenarioOne();
    failed += scenarioTwo();
    failed += scenarioThree();
    failed += scenarioFour();
    std::printf("\n===== summary: %s (failed groups = %d) =====\n",
                (failed == 0) ? "ALL PASS" : "SOME FAILED", failed);
    return failed;
}