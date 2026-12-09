#include "IDM.h"

#include <algorithm>
#include <cmath>

namespace {

// 输入参数的兜底下限：正常参数不会触发，只为避免除零/负值把公式带偏。
constexpr double kMinPositive = 1e-6;

}  // namespace

IDMParams IDM::preset(IDMStyle style) {
    // 三套风格都保留同一套公式与 delta=4，只在时距/减速度/期望速度上拉开差异：
    //   Conservative：跟得远、减速早、开得慢，适合雨雪/新手模式；
    //   Normal      ：仓库默认参数，日常跟驰；
    //   Aggressive  ：跟得近、允许更大的减速度、期望速度高，通行效率优先。
    IDMParams p;
    switch (style) {
        case IDMStyle::Conservative:
            p.v0 = 16.0;
            p.s0 = 2.5;
            p.T = 2.0;
            p.a = 1.2;
            p.b = 1.5;
            p.delta = 4.0;
            p.bMax = 8.0;
            break;
        case IDMStyle::Aggressive:
            p.v0 = 33.3;
            p.s0 = 1.5;
            p.T = 1.0;
            p.a = 2.0;
            p.b = 3.0;
            p.delta = 4.0;
            p.bMax = 12.0;
            break;
        case IDMStyle::Normal:
        default:
            p.v0 = 25.0;
            p.s0 = 2.0;
            p.T = 1.5;
            p.a = 1.5;
            p.b = 2.0;
            p.delta = 4.0;
            p.bMax = 12.0;
            break;
    }
    return p;
}

const char* IDM::styleName(IDMStyle style) {
    switch (style) {
        case IDMStyle::Conservative: return "Conservative";
        case IDMStyle::Aggressive:   return "Aggressive";
        case IDMStyle::Normal:       return "Normal";
    }
    return "Normal";
}

double IDM::acceleration(const Vehicle& ego, const Vehicle* leader, const IDMParams& p) {
    // ---- 0) 参数兜底：保证 v0、a、b 为正 -------------------------------------
    const double v0 = std::max(ego.desiredSpeed > 0.0 ? ego.desiredSpeed : p.v0, kMinPositive);
    const double aMax = std::max(p.a, kMinPositive);
    const double bComfort = std::max(p.b, kMinPositive);
    const double bMax = std::max(p.bMax, bComfort);   // 紧急上限不应小于舒适减速度
    const double delta = std::max(p.delta, kMinPositive);

    const double v = std::max(ego.v, 0.0);            // 速度不参与负值计算（积分侧也会钳到 0）

    // ---- 1) 自由项 (v/v0)^delta ---------------------------------------------
    const double freeTerm = std::pow(v / v0, delta);

    // 开阔道路：没有前车，只剩自由项 a = a_max * [1 - (v/v0)^delta]
    if (leader == nullptr) {
        return std::max(-bMax, std::min(aMax, aMax * (1.0 - freeTerm)));
    }

    // ---- 2) 实际净间距 s = 前车车尾 - 自车车头 ------------------------------
    // 注意：Vehicle.x 是车头位置，leader.rearX() 是前车车尾，二者之差即保险杠间净距。
    const double gap = leader->rearX() - ego.x;
    if (gap <= 0.0) return -bMax;                     // 已接触/重叠：按紧急制动处理

    // ---- 3) 期望动态间距 s* -------------------------------------------------
    // s* = s0 + v*T + v*dv/(2*sqrt(a*b))，动态项钳到非负：
    // 前车更快（dv<0）时不应把期望间距压到小于 s0，更不能为负。
    const double dv = v - std::max(leader->v, 0.0);
    const double dynamicGap = v * p.T + (v * dv) / (2.0 * std::sqrt(aMax * bComfort));
    const double sStar = std::max(0.0, p.s0 + std::max(0.0, dynamicGap));

    // ---- 4) 制动项 (s*/s)^2 与 IDM 主公式 -----------------------------------
    const double brakeTerm = (sStar / gap) * (sStar / gap);
    const double acc = aMax * (1.0 - freeTerm - brakeTerm);

    // 整体限幅到 [-bMax, aMax]：极小间距时保持物理可解释的紧急制动，
    // 而不是让平方项发散出 -160 m/s² 这种非物理值。
    return std::max(-bMax, std::min(aMax, acc));
}
