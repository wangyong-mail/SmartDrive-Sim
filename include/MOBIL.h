#pragma once
#include "Road.h"
#include "IDM.h"

// MOBIL 换道模型的三个可调参数（Kesting / Treiber 2007）
struct MOBILParams {
    double politeness = 0.3;   // 礼貌系数 p：0=完全自私，只看自己；越大越顾及后车
    double deltaAth = 0.2;     // 激励阈值（米/秒^2）：收益必须超过它，才值得换一次道
    double bSafe = 4.0;        // 安全减速度上限（米/秒^2）：不允许把后车逼出更大的刹车
};

// 换道模型：决定“该不该换、换到哪条车道”。
// 返回目标车道号；不换道返回 -1。
// 比较所有安全候选车道，收益相同时优先左侧。
class MOBIL {
public:
    struct Choice {
        int target = -1;
        int safeLanes = 0;
        double gain = 0;
    };
    static Choice evaluate(const Road& road, const Vehicle& ego,
                           const IDMParams& idm, const MOBILParams& mp);
    static int decide(const Road& road, const Vehicle& ego,
                      const IDMParams& idm, const MOBILParams& mp) {
        return evaluate(road, ego, idm, mp).target;
    }
};