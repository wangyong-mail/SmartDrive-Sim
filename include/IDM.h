#pragma once
#include "Vehicle.h"

struct IDMParams {
    double v0 = 33.3;    // 默认期望速度（实际优先取 Vehicle.desiredSpeed）
    double s0 = 2.0;     // 静止最小间距（米）
    double T = 1.5;      // 期望车头时距（秒）
    double a = 1.5;      // 最大加速度（米/秒^2）
    double b = 2.0;      // 舒适减速度（米/秒^2）
    double delta = 4.0;  // 加速度指数
    double bMax = 12.0;  // 紧急制动减速度上限（米/秒^2，取正值；仿真稳定性保护）
};

// 驾驶风格预设：保守型跟得更远、紧急制动上限更低；激进型跟得更近、允许更强制动。
// 两套预设只改参数，不改 IDM 公式，便于在场景/测试里直接切换。
inline IDMParams idmConservative() {
    IDMParams p;
    p.T = 1.8;      // 更长车头时距
    p.s0 = 2.5;     // 更大静止间距
    p.a = 1.2;      // 起步更柔和
    p.b = 1.8;      // 舒适减速度更低
    p.bMax = 8.0;   // 紧急制动上限更低，限制极端情况下的减速度幅值
    return p;
}

inline IDMParams idmAggressive() {
    IDMParams p;
    p.T = 1.2;      // 更短车头时距
    p.s0 = 1.5;     // 更小静止间距
    p.a = 2.0;      // 起步更猛
    p.b = 2.2;      // 舒适减速度更高
    p.bMax = 12.0;  // 允许更强的紧急制动
    return p;
}

// 智能驾驶员模型（跟驰）
class IDM {
public:
    static double rawAcceleration(const Vehicle& ego, const Vehicle* leader, const IDMParams& p);
    static double acceleration(const Vehicle& ego, const Vehicle* leader, const IDMParams& p);
};
