// =====================================================================
//  IDM 跟驰模型自测（任务2 / 任俊霖）
//  用途：不依赖界面，直接验证公式边界、三种典型跟驰场景、驾驶风格
//        参数与整链路仿真行为。
//  构建（在项目根目录）：
//      cmake -S . -B build -DENABLE_IDM_TEST=ON
//      cmake --build build --config Release
//      build\Release\idm_selftest.exe
//  覆盖：
//      0) 公式边界：自由项、接触/极小间距限幅、bMax 可调、前车更快不过度制动
//      1) 静止前车：间距收敛到 s0，不碰撞、不出负速度
//      2) 匀速前车：间距收敛到 s0 + v*T，速度跟随前车
//      3) 前车急刹：不碰撞、不出现负速度、减速度不超过 bMax
//      4) 驾驶风格：保守/普通/激进三套 T/b/v0 参数的终态间距对比
//      5) 整链路：CarFollowing 场景 120 s 仿真，无重叠、无负速度
// =====================================================================
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

#include "IDM.h"
#include "Road.h"
#include "Scenario.h"
#include "Simulation.h"
#include "Vehicle.h"

namespace {

constexpr double kDt = 0.02;        // 细步长，排除 0.2 s 积分离散误差对模型的干扰
constexpr double kEps = 1e-9;

int gFailed = 0;

bool expect(bool ok, const char* what) {
    std::printf("  [%s] %s\n", ok ? "PASS" : "FAIL", what);
    if (!ok) ++gFailed;
    return ok;
}

bool nearly(double actual, double expected, double tol = 1e-9) {
    return std::fabs(actual - expected) <= tol;
}

void banner(const char* title) {
    std::printf("\n========== %s ==========\n", title);
}

// 一次跟驰仿真的统计量
struct Metrics {
    double minGap = 1e9;      // 全程最小净间距（m）
    double minV = 1e9;        // 全程最小速度（m/s）
    double maxDecel = 0.0;    // 最负的加速度（m/s^2）
    double finalGap = 0.0;    // 末态净间距（m）
    double finalV = 0.0;      // 末态速度（m/s）
    double settleTime = -1.0; // 速度进入并保持在目标 ±0.5 m/s 的时刻（s）
};

// 用固定步长直接积分 IDM（与 Simulation::step 相同的运动学更新，只是步长更细）。
// leaderDecel != 0 时前车按该减速度减速直到停车；duration 内 ego 跟随。
Metrics runFollow(Vehicle ego, Vehicle leader, const IDMParams& p, double leaderDecel,
                  double duration, double targetSpeed) {
    Metrics m;
    bool settled = false;

    for (double t = 0.0; t < duration; t += kDt) {
        const double a = IDM::acceleration(ego, &leader, p);
        m.maxDecel = std::min(m.maxDecel, a);

        // 与 Simulation::step 一致：速度钳到非负，再积分位置
        ego.v = std::max(0.0, ego.v + a * kDt);
        ego.x += ego.v * kDt;

        leader.v = std::max(0.0, leader.v + leaderDecel * kDt);
        leader.x += leader.v * kDt;

        const double gap = leader.rearX() - ego.x;
        m.minGap = std::min(m.minGap, gap);
        m.minV = std::min(m.minV, ego.v);

        // 收敛时刻：速度进入 ±0.5 m/s 后不再跳出（0.6 的回滞避免抖动误判）
        if (t > 5.0) {
            const double err = std::fabs(ego.v - targetSpeed);
            if (!settled && err < 0.5) {
                settled = true;
                m.settleTime = t;
            } else if (settled && err > 0.6) {
                settled = false;
                m.settleTime = -1.0;
            }
        }
    }

    m.finalGap = leader.rearX() - ego.x;
    m.finalV = ego.v;
    return m;
}

// 构造跟随工况：ego 车头在 x=0，前车放在 ego 前方 gap 米处（净间距）。
void place(Vehicle& ego, Vehicle& leader, double gap, double egoV, double leaderV) {
    ego.x = 0.0;
    ego.v = egoV;
    leader.x = gap + leader.length;   // leader.rearX() - ego.x == gap
    leader.v = leaderV;
}

// ---------------- 0) 公式边界 -------------------------------------------------
int checkFormulaBoundaries() {
    banner("0) formula boundaries");

    Vehicle ego;
    ego.x = 0.0;
    ego.v = 0.0;
    ego.desiredSpeed = 20.0;

    IDMParams p;

    // 开阔道路、静止起步：a = a_max
    expect(nearly(IDM::acceleration(ego, nullptr, p), p.a), "open road at v=0 -> a_max");

    // 开阔道路、达到期望速度：自由项抵消，a = 0
    ego.v = ego.desiredSpeed;
    expect(nearly(IDM::acceleration(ego, nullptr, p), 0.0),
           "open road at v=v0 -> a=0");

    // 已达到/超过期望速度：只保留自由项，且不超过制动上限
    ego.v = 25.0;
    const double over = IDM::acceleration(ego, nullptr, p);
    expect(over < 0.0 && over >= -p.bMax, "over desired speed -> mild deceleration within bMax");

    // 已接触（gap <= 0）：直接紧急制动
    Vehicle leader;
    ego.v = 10.0;
    leader.x = ego.x + leader.length;   // rearX == ego.x -> gap = 0
    leader.v = 0.0;
    expect(nearly(IDM::acceleration(ego, &leader, p), -p.bMax),
           "gap=0 -> emergency braking at -bMax");

    // 极小间距：平方项本应发散，必须限幅在 bMax，而不是 -160 这类非物理值
    leader.x = ego.x + leader.length + 0.001;
    expect(nearly(IDM::acceleration(ego, &leader, p), -p.bMax),
           "1 mm gap -> clamped to -bMax (no -160 blow-up)");

    // bMax 可由参数覆盖（例如保守风格 8 m/s^2）
    IDMParams soft = p;
    soft.bMax = 5.0;
    expect(nearly(IDM::acceleration(ego, &leader, soft), -5.0),
           "bMax param is respected (5.0)");

    // 静止且间距恰为 s0：s* = s0，a = 0（停车保持平衡点）
    Vehicle parkedEgo;
    parkedEgo.x = 0.0;
    parkedEgo.v = 0.0;
    parkedEgo.desiredSpeed = 20.0;
    Vehicle parkedLead;
    parkedLead.x = parkedEgo.x + p.s0 + parkedLead.length;
    parkedLead.v = 0.0;
    expect(nearly(IDM::acceleration(parkedEgo, &parkedLead, p), 0.0),
           "standstill at gap=s0 -> a=0");

    // 前车明显更快：动态间距项为负，钳零后不应产生额外制动
    Vehicle fastEgo;
    fastEgo.x = 0.0;
    fastEgo.v = 33.0;
    fastEgo.desiredSpeed = 33.0;
    Vehicle fastLead;
    fastLead.x = fastEgo.x + fastLead.length + 20.0;   // gap = 20 m
    fastLead.v = 50.0;
    const double aFast = IDM::acceleration(fastEgo, &fastLead, p);
    expect(aFast > -1.0, "much faster leader -> no spurious hard braking (s* clamp)");

    // 同速同间距 vs 正在贴近：后者应给出更小的加速度（更多制动）
    Vehicle closeEgo = fastEgo;
    closeEgo.v = 20.0;
    closeEgo.desiredSpeed = 20.0;
    Vehicle sameLead;
    sameLead.x = closeEgo.x + sameLead.length + 30.0;
    sameLead.v = 20.0;
    Vehicle closingLead = sameLead;
    closingLead.v = 10.0;
    const double aSame = IDM::acceleration(closeEgo, &sameLead, p);
    const double aClosing = IDM::acceleration(closeEgo, &closingLead, p);
    expect(aClosing < aSame, "closing leader -> more braking than same-speed leader");

    return 0;
}

// ---------------- 1) 静止前车 -------------------------------------------------
int scenarioStationaryLeader() {
    banner("1) stationary leader: gap -> s0, no collision, no negative speed");

    const IDMParams p = IDM::preset(IDMStyle::Normal);
    Vehicle ego;
    ego.desiredSpeed = 25.0;
    Vehicle leader;      // 静止前车
    place(ego, leader, 40.0, 20.0, 0.0);

    const Metrics m = runFollow(ego, leader, p, 0.0, 60.0, 0.0);
    std::printf("  minGap=%6.3f m  finalGap=%6.3f m  minV=%5.2f  finalV=%5.2f  maxDecel=%7.3f\n",
                m.minGap, m.finalGap, m.minV, m.finalV, m.maxDecel);

    expect(m.minGap >= -kEps, "no collision / overlap");
    expect(m.minV >= -kEps, "no negative speed");
    expect(m.finalV < 0.2, "comes to a stop behind stationary leader");
    expect(m.finalGap >= p.s0 - 0.5 && m.finalGap <= p.s0 + 1.5,
           "final gap converges to s0 (2.0 m)");
    expect(m.maxDecel >= -p.bMax - kEps, "deceleration never exceeds bMax");
    return 0;
}

// ---------------- 2) 匀速前车 -------------------------------------------------
int scenarioConstantLeader() {
    banner("2) constant-speed leader: gap -> s0 + v*T, speed follows");

    const IDMParams p = IDM::preset(IDMStyle::Normal);
    const double leaderV = 15.0;
    Vehicle ego;
    ego.desiredSpeed = 25.0;
    Vehicle leader;
    place(ego, leader, 40.0, 25.0, leaderV);

    const Metrics m = runFollow(ego, leader, p, 0.0, 80.0, leaderV);
    // 稳定跟随时 v = leaderV、dv = 0，由 a = 0 反解：
    //     (s*/s)^2 = 1 - (v/v0)^delta
    //     s = (s0 + v*T) / sqrt(1 - (v/v0)^delta)
    // 当 v0 >> v 时退化为任务书里的 s0 + v*T。
    const double freeTerm = std::pow(leaderV / ego.desiredSpeed, p.delta);
    const double expectedGap = (p.s0 + leaderV * p.T) / std::sqrt(std::max(1e-9, 1.0 - freeTerm));
    std::printf("  minGap=%6.3f m  finalGap=%6.3f m (expect %.2f)  finalV=%5.2f (expect %.1f)  maxDecel=%7.3f\n",
                m.minGap, m.finalGap, expectedGap, m.finalV, leaderV, m.maxDecel);

    expect(m.minGap >= -kEps, "no collision / overlap");
    expect(m.minV >= -kEps, "no negative speed");
    expect(std::fabs(m.finalV - leaderV) < 0.5, "speed converges to leader speed");
    expect(std::fabs(m.finalGap - expectedGap) < 1.0,
           "final gap converges to (s0 + v*T)/sqrt(1-(v/v0)^delta)");
    expect(m.maxDecel >= -p.bMax - kEps, "deceleration never exceeds bMax");
    return 0;
}

// ---------------- 3) 前车急刹 -------------------------------------------------
int scenarioHardBrakingLeader() {
    banner("3) hard-braking leader (-6 m/s^2): no collision, no negative speed");

    const IDMParams p = IDM::preset(IDMStyle::Normal);
    Vehicle ego;
    ego.desiredSpeed = 25.0;
    Vehicle leader;
    place(ego, leader, 35.0, 20.0, 20.0);

    const Metrics m = runFollow(ego, leader, p, -6.0, 40.0, 0.0);
    std::printf("  minGap=%6.3f m  finalGap=%6.3f m  minV=%5.2f  finalV=%5.2f  maxDecel=%7.3f\n",
                m.minGap, m.finalGap, m.minV, m.finalV, m.maxDecel);

    expect(m.minGap >= -kEps, "no collision / overlap");
    expect(m.minV >= -kEps, "no negative speed");
    expect(m.finalV < 0.2, "ego also stops after leader stops");
    expect(m.finalGap > 0.0, "keeps a positive gap after both stop");
    expect(m.maxDecel >= -p.bMax - kEps, "deceleration never exceeds bMax");
    return 0;
}

// ---------------- 4) 驾驶风格对比 --------------------------------------------
int compareStyles() {
    banner("4) driving styles: Conservative / Normal / Aggressive (same leader)");

    const IDMStyle styles[] = {IDMStyle::Conservative, IDMStyle::Normal, IDMStyle::Aggressive};
    const double leaderV = 15.0;
    double finalGaps[3] = {0.0, 0.0, 0.0};

    std::printf("  %-13s %5s %5s %6s | %8s %8s %8s %8s %9s\n",
                "style", "T", "b", "v0", "minGap", "finalGap", "finalV", "maxDecel", "settle[s]");

    for (int i = 0; i < 3; ++i) {
        const IDMParams p = IDM::preset(styles[i]);
        Vehicle ego;
        ego.desiredSpeed = p.v0;
        Vehicle leader;
        place(ego, leader, 50.0, p.v0, leaderV);

        const Metrics m = runFollow(ego, leader, p, 0.0, 120.0, leaderV);
        finalGaps[i] = m.finalGap;
        std::printf("  %-13s %5.2f %5.2f %6.2f | %8.2f %8.2f %8.2f %8.2f %9.1f\n",
                    IDM::styleName(styles[i]), p.T, p.b, p.v0,
                    m.minGap, m.finalGap, m.finalV, m.maxDecel, m.settleTime);

        char label[96];
        std::snprintf(label, sizeof(label), "%s: no collision and speed follows leader",
                      IDM::styleName(styles[i]));
        expect(m.minGap >= -kEps && std::fabs(m.finalV - leaderV) < 0.6, label);
    }

    // 时距越小，平衡间距越小：保守 > 普通 > 激进
    expect(finalGaps[0] > finalGaps[1] && finalGaps[1] > finalGaps[2],
           "final gap ordering: Conservative > Normal > Aggressive");

    // 三套预设确实在 T / b / v0 上拉开差异（任务书要求）
    const IDMParams c = IDM::preset(IDMStyle::Conservative);
    const IDMParams n = IDM::preset(IDMStyle::Normal);
    const IDMParams a = IDM::preset(IDMStyle::Aggressive);
    expect(c.T > n.T && n.T > a.T, "preset time headway: Conservative > Normal > Aggressive");
    expect(c.b < n.b && n.b < a.b, "preset comfortable decel: Conservative < Normal < Aggressive");
    expect(c.v0 < n.v0 && n.v0 < a.v0, "preset desired speed: Conservative < Normal < Aggressive");
    return 0;
}

// ---------------- 5) 整链路仿真 ----------------------------------------------
int checkSimulation() {
    banner("5) full simulation: CarFollowing scenario, 120 s @ dt=0.2");

    Simulation sim(3000.0, 3, 3.5);   // 道路足够长，保证 120 s 内 ego 不会被回收
    sim.seedScenarioOf(ScenarioKind::CarFollowing);

    int overlapEvents = 0;
    int negativeSpeedEvents = 0;
    int accelOutOfRange = 0;
    double minGap = 1e9;

    const int steps = static_cast<int>(120.0 / sim.dt);
    for (int step = 0; step < steps; ++step) {
        const double t = step * sim.dt;
        sim.step(t);

        // 逐车道检查相邻车辆纵向重叠
        for (const Lane& lane : sim.road.lanes) {
            const Vehicle* prev = nullptr;
            for (const auto& kv : lane.vehiclesByX) {
                const Vehicle* cur = sim.road.get(kv.second);
                if (prev != nullptr && cur != nullptr) {
                    const double gap = cur->rearX() - prev->x;
                    minGap = std::min(minGap, gap);
                    if (gap < -1e-9) ++overlapEvents;
                }
                prev = cur;
            }
        }

        for (const auto& kv : sim.road.vehicles) {
            const Vehicle& v = kv.second;
            if (v.v < -1e-9) ++negativeSpeedEvents;
            if (v.a < -sim.idmParams.bMax - 1e-9 || v.a > sim.idmParams.a + 1e-9) {
                ++accelOutOfRange;
            }
        }
    }

    const Vehicle* ego = sim.road.ego();
    const double egoV = ego ? ego->v : -1.0;
    const Vehicle* lead = ego ? sim.road.leaderInLane(ego->lane, ego->x, ego->id) : nullptr;
    const double egoGap = (ego && lead) ? lead->rearX() - ego->x : -1.0;

    std::printf("  ego: finalV=%.2f m/s  finalGap=%.2f m  minGap=%.2f m  overlaps=%d  negV=%d  aOutOfRange=%d\n",
                egoV, egoGap, minGap, overlapEvents, negativeSpeedEvents, accelOutOfRange);

    expect(overlapEvents == 0, "no overlap in 120 s simulation");
    expect(negativeSpeedEvents == 0, "no negative speed in 120 s simulation");
    expect(accelOutOfRange == 0, "all accelerations within [-bMax, a]");
    expect(ego != nullptr && std::fabs(egoV - 12.0) < 0.5, "ego settles at leader speed 12 m/s");
    expect(egoGap > 20.0 && egoGap < 40.0, "ego gap in the documented 20-40 m range");
    return 0;
}

}  // namespace

int main() {
    std::printf("IDM self-test (task 2)\n");

    checkFormulaBoundaries();
    scenarioStationaryLeader();
    scenarioConstantLeader();
    scenarioHardBrakingLeader();
    compareStyles();
    checkSimulation();

    std::printf("\n===== summary: %s (failed checks = %d) =====\n",
                (gFailed == 0) ? "ALL PASS" : "SOME FAILED", gFailed);
    return (gFailed == 0) ? 0 : 1;
}
