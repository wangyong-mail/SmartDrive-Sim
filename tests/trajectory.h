#pragma once
#include <cmath>
#include <sstream>
#include <string>
#include <vector>

namespace trajectory {
constexpr const char* kHeader =
    "time,step,id,lane,x,v,a,gap,lcState,targetLane,desiredSpeed,lcProgress,y";

// 状态机的合法取值（与 Types.h 的 LaneChangeState 一致）
inline bool isKnownState(const std::string& s) {
    return s == "Keep" || s == "WantLeft" || s == "WantRight" || s == "Changing" ||
           s == "Abort";
}

struct Row {
    int line = 0;
    double time = 0.0;
    int step = 0;
    int id = -1;
    int lane = -1;
    double x = 0.0;
    double v = 0.0;
    double a = 0.0;
    double gap = 0.0;
    std::string state;
    // #016 追加的 4 列
    int targetLane = -1;
    double desiredSpeed = 0.0;
    double lcProgress = 0.0;
    double y = 0.0;
};

inline bool toDouble(const std::string& s, double& out) {
    try {
        std::size_t used = 0;
        out = std::stod(s, &used);
        return used == s.size();
    } catch (...) {
        return false;
    }
}

inline bool toInt(const std::string& s, int& out) {
    try {
        std::size_t used = 0;
        out = std::stoi(s, &used);
        return used == s.size();
    } catch (...) {
        return false;
    }
}

inline std::vector<std::string> split(const std::string& line) {
    std::vector<std::string> parts;
    std::string cell;
    std::istringstream ss(line);
    while (std::getline(ss, cell, ',')) parts.push_back(cell);
    return parts;
}

inline bool finiteAll(const Row& r) {
    return std::isfinite(r.time) && std::isfinite(r.x) && std::isfinite(r.v) &&
           std::isfinite(r.a) && std::isfinite(r.gap) && std::isfinite(r.desiredSpeed) &&
           std::isfinite(r.lcProgress) && std::isfinite(r.y);
}


inline bool parseRow(const std::string& line, Row& r) {
    const auto f = split(line);
    if (f.size() != 13 || line.back() == ',') return false;
    r.state = f[8];
    return isKnownState(r.state) && toDouble(f[0], r.time) && toInt(f[1], r.step) && toInt(f[2], r.id) &&
                        toInt(f[3], r.lane) && toDouble(f[4], r.x) && toDouble(f[5], r.v) &&
                        toDouble(f[6], r.a) && toDouble(f[7], r.gap) &&
                        toInt(f[9], r.targetLane) && toDouble(f[10], r.desiredSpeed) &&
                        toDouble(f[11], r.lcProgress) && toDouble(f[12], r.y) &&
        finiteAll(r) && r.step >= 0 && r.id >= 0 && r.lane >= 0 && r.lane <= 2 &&
        r.targetLane >= 0 && r.targetLane <= 2 && r.desiredSpeed > 0 &&
        r.lcProgress >= 0 && r.lcProgress <= 1;
}

inline bool crossing(const Row& r) {
    return r.state == "Changing" || r.state == "Abort";
}
}  // namespace trajectory
