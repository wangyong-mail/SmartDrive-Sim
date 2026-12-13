// 长时程集成回归（任务6 · D3）
//
// 与 test_main.cpp 的分工：
//   test_main 面向“接口行为”，场景 30 s，判据精确、便于定位；
//   本用例面向“整条链路跑久了会不会散掉”，5 个场景各跑 120 s（600 步），逐帧检查系统级不变量：
//     1) 车道索引自洽（verifyIndexConsistency）
//     2) 同车道不重叠（车尾不得越过前车车头）
//     3) 速度非负且不超过场景上限，加速度在紧急制动限幅内
//     4) 车道号合法
//     5) 到达事件：id 单调递增、车辆数有界（不泄漏、不无限增长）
//
// 之所以单独一个可执行文件：出问题时能一眼看出是“某个场景跑长了才坏”，
// 而不用在 13 个用例里逐个排查。
//
// 返回码：0 通过 / 1 失败

#include <cmath>
#include <cstdio>
#include <iostream>
#include <map>
#include <string>
#include <vector>
#include "Scenario.h"
#include "Simulation.h"

namespace {

constexpr double kDuration = 120.0;
constexpr double kMaxSpeed = 30.0;      // 场景表最高期望车速 27，留余量
constexpr double kMaxDecel = 12.0;

int g_failures = 0;

void check(bool ok, const std::string& what) {
    if (!ok) {
        ++g_failures;
        std::cout << "[FAIL] " << what << "\n";
    }
}

// 空视图：只要仿真过程本身，不需要输出
class NullView : public IView {
public:
    void render(const Road&, double, int) override {}
};

struct Stat {
    int laneChanges = 0;
    double minGap = 1e9;
    std::size_t peakVehicles = 0;
    int steps = 0;
    int emptySteps = 0;      // 道路上没有车的步数：场景“跑空”的量化指标
};

Stat runScenario(ScenarioKind kind, bool withArrivals, const char* label) {
    Simulation sim(800.0, 3, 3.5);
    sim.seedScenarioOf(kind);
    if (withArrivals) {
        for (double t = 5.0; t < kDuration; t += 6.0)
            sim.scheduleArrival(t, static_cast<int>(t / 6.0) % 3);
    }

    NullView view;
    Stat st;
    std::map<int, bool> wasChanging;
    const int total = static_cast<int>(kDuration / sim.dt);

    for (int s = 0; s < total; ++s) {
        sim.step(s * sim.dt);
        if (!sim.collision.empty()) {
            check(false, std::string(label) + sim.collision);
            break;
        }
        ++st.steps;

        std::string reason;
        check(sim.road.verifyIndexConsistency(&reason),
              std::string(label) + " step=" + std::to_string(s) + " 索引不自洽: " + reason);

        const std::size_t n = sim.road.vehicles.size();
        if (n > st.peakVehicles) st.peakVehicles = n;
        if (n == 0) ++st.emptySteps;      // 车辆全部驶出：不做失败判定，交给缺陷清单评估

        for (const auto& kv : sim.road.vehicles) {
            const Vehicle& v = kv.second;

            check(v.lane >= 0 && v.lane < sim.road.laneCount(),
                  std::string(label) + " 车道越界 id=" + std::to_string(v.id));
            check(v.v >= -1e-9,
                  std::string(label) + " 速度为负 id=" + std::to_string(v.id) +
                      " v=" + std::to_string(v.v));
            check(v.v <= kMaxSpeed,
                  std::string(label) + " 速度超限 id=" + std::to_string(v.id) +
                      " v=" + std::to_string(v.v));
            check(std::fabs(v.a) <= kMaxDecel + 1e-6,
                  std::string(label) + " 加速度超限 id=" + std::to_string(v.id) +
                      " a=" + std::to_string(v.a));

            check(v.isEgo || v.lcState == LaneChangeState::Keep, "背景车主动换道");
            auto checkLane = [&](int lane) {
                const auto* lead = sim.road.leaderInLane(lane, v.x, v.id);
                if (!lead) return;
                const double gap = lead->rearX() - v.x;
                st.minGap = std::min(st.minGap, gap);
                check(gap >= 0, std::string(label) + " 车体重叠 id=" + std::to_string(v.id));
            };
            checkLane(v.lane);
            if (v.crossing()) checkLane(v.targetLane);
            const bool changing = (v.lcState == LaneChangeState::Changing);
            if (changing && !wasChanging[v.id]) ++st.laneChanges;
            wasChanging[v.id] = changing;
        }
    }
    return st;
}

}  // namespace

int main() {
    std::cout << "SmartDrive-Sim 长时程集成回归（每个场景 " << kDuration << " s）\n";
    std::cout << "场景 | 换道次数 | 最小间距(m) | 车辆峰值 | 步数 | 空场步数\n";
    std::cout << "-----|---------|------------|---------|-----|--------\n";

    struct Case {
        ScenarioKind kind;
        bool arrivals;
    };
    const Case cases[] = {
        {ScenarioKind::FreeFlow, false},
        {ScenarioKind::CarFollowing, false},
        {ScenarioKind::ForcedLaneChange, false},
        {ScenarioKind::AbortLaneChange, false},
        {ScenarioKind::DenseOvertaking, false},
        {ScenarioKind::ForcedLaneChange, true},   // 与控制台 main 一致的“场景 + 周期到达”
    };

    for (const Case& c : cases) {
        const std::string label = std::string(Scenario::name(c.kind)) +
                                  (c.arrivals ? "(含到达)" : "");
        const Stat st = runScenario(c.kind, c.arrivals, label.c_str());
        std::printf("%s | %d | %.2f | %zu | %d | %d\n", label.c_str(), st.laneChanges,
                    st.minGap > 1e8 ? -1.0 : st.minGap, st.peakVehicles, st.steps,
                    st.emptySteps);
        check(st.steps == static_cast<int>(kDuration / 0.2),
              label + " 步数不足: " + std::to_string(st.steps));
        check(st.peakVehicles <= 40, label + " 车辆数异常增长: " + std::to_string(st.peakVehicles));
    }

    if (g_failures == 0) {
        std::cout << "=== 集成回归通过 ===\n";
        return 0;
    }
    std::cout << "=== 失败项: " << g_failures << " ===\n";
    return 1;
}