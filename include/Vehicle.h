#pragma once
#include <string>
#include "Types.h"

// 智能汽车 / 周围车辆：单一智能车与环境车辆共用该类
class Vehicle {
public:
    int id = -1;
    int lane = 0;                 // 当前所在车道编号
    double x = 0.0;               // 车头纵向位置（米），车辆沿 +x 方向行驶
    double y = 0.0;               // 相对第 0 车道中心的横向位置（米）
    double v = 0.0;               // 速度（米/秒）
    double a = 0.0;               // 加速度（米/秒^2）
    double length = 4.5;          // 车长（米）
    double width = 1.8;           // 车宽（米）
    double desiredSpeed = 20.0;   // 期望速度 v0（米/秒）

    LaneChangeState lcState = LaneChangeState::Keep;
    int targetLane = 0;
    double lcProgress = 0.0;      // 换道进度 0..1
    double lcCooldown = 0.0;      // 换道冷却剩余时间（秒）；>0 时 MOBIL 不允许再次决策换道
    bool isEgo = false;           // 是否为智能车（ego）：场景生成时由 addVehicle 后标记

    Vehicle() = default;
    Vehicle(int id_, int lane_, double x_, double v_, double v0_);

    bool crossing() const {
        return lcState == LaneChangeState::Changing || lcState == LaneChangeState::Abort;
    }
    double lateralLane() const;
    double rearX() const { return x - length; }   // 车尾位置
    std::string stateTag() const;                 // 状态机文字标签
};
