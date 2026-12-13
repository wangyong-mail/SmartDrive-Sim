#include "MOBIL.h"
#include "SafetyChecker.h"

MOBIL::Choice MOBIL::evaluate(const Road& road, const Vehicle& ego,
                              const IDMParams& idm, const MOBILParams& mp) {
    Choice best;
    if (ego.lcCooldown > 0 || ego.crossing()) return best;

    // 只比较可执行的加速度收益。准入检查另用未限幅的制动需求。
    auto gain = [&](const Vehicle* car, const Vehicle* before, const Vehicle* after) {
        if (!car) return 0.0;
        return IDM::acceleration(*car, after, idm) - IDM::acceleration(*car, before, idm);
    };
    const auto* oldLead = road.leaderInLane(ego.lane, ego.x, ego.id);
    const auto* oldRear = road.followerInLane(ego.lane, ego.x, ego.id);
    const double oldEffect = gain(oldRear, &ego, oldLead);
    for (int lane : {ego.lane - 1, ego.lane + 1}) {
        if (!SafetyChecker::canEnter(road, ego, lane, idm, mp.bSafe)) continue;
        const auto* front = road.leaderInLane(lane, ego.x, ego.id);
        const auto* rear = road.followerInLane(lane, ego.x, ego.id);
        const double ownGain = gain(&ego, oldLead, front);
        double score = ownGain + mp.politeness * (oldEffect + gain(rear, front, &ego));
        // 左道后车在 6 秒内追近时，若右移不会迫使主车或后车急减速，增加让行收益。
        if (ego.isEgo && ego.lane == 0 && oldRear && oldRear->v > ego.v + 2 &&
            ego.rearX() - oldRear->x < 6 * (oldRear->v - ego.v) && ownGain >= -0.25)
            score += mp.politeness * (oldRear->v - ego.v) / 2.0;
        ++best.safeLanes;
        if (best.safeLanes == 1 || score > best.gain) {
            best.gain = score;
            best.target = score > mp.deltaAth ? lane : -1;
        }
    }
    return best;
}
