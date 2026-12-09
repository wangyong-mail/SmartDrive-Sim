#pragma once
#include "Vehicle.h"

// IDM（Intelligent Driver Model）跟驰参数。
//
// 加速度公式（Treiber et al., 2000）：
//     a = a_max * [ 1 - (v/v0)^delta - (s*/s)^2 ]
// 期望动态间距：
//     s* = s0 + v*T + v*dv / (2*sqrt(a*b))
// 其中：
//     v        自车速度（m/s）
//     v0       期望速度（m/s）；Vehicle.desiredSpeed > 0 时优先使用后者
//     dv       v - v_leader（m/s），前车更快时为负
//     s        实际净间距 = leader.rearX() - ego.x（m）
//     s0       静止最小间距（m）
//     T        期望车头时距（s）
//     a        最大加速度（m/s^2）
//     b        舒适减速度（m/s^2）
//     delta    加速度指数（通常取 4）
//
// 相对教材公式的唯一加固：动态间距项 v*T + v*dv/(2*sqrt(a*b)) 钳到非负，
// 避免前车明显更快时 s* 变成负数、平方后反而产生巨大且错误的制动力。
struct IDMParams {
    double v0 = 33.3;    // 默认期望速度（实际优先取 Vehicle.desiredSpeed）
    double s0 = 2.0;     // 静止最小间距（米）
    double T = 1.5;      // 期望车头时距（秒）
    double a = 1.5;      // 最大加速度（米/秒^2）
    double b = 2.0;      // 舒适减速度（米/秒^2）
    double delta = 4.0;  // 加速度指数
    double bMax = 12.0;  // 紧急制动上限（米/秒^2），>= b；防止极小间距算出 -160 这类非物理值
};

// 驾驶风格预设（任务书要求至少 2 套）：只调整参数，公式与接口不变。
// 三套预设的 T / b / v0 / s0 / bMax 各不相同，便于在测试与报告中对比跟驰行为。
enum class IDMStyle {
    Conservative,  // 保守：大时距、早减速、较低期望速度
    Normal,        // 普通：仓库默认参数
    Aggressive     // 激进：小时距、晚减速、较高期望速度
};

// 智能驾驶员模型（跟驰）
class IDM {
public:
    // 返回指定风格的参数预设（按值返回，调用方可继续微调）。
    static IDMParams preset(IDMStyle style);

    // 风格名称（用于日志 / 报告）。
    static const char* styleName(IDMStyle style);

    // 由自车与前车状态计算纵向加速度（米/秒^2）。
    // leader == nullptr 表示开阔道路，只保留自由项；结果保证在 [-bMax, a] 内。
    static double acceleration(const Vehicle& ego, const Vehicle* leader, const IDMParams& p);
};
