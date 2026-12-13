#pragma once
#include <queue>
#include <vector>
#include "Road.h"
#include "IDM.h"
#include "MOBIL.h"
#include "IView.h"
#include "Scenario.h"

struct Event {
    double time = 0.0;
    int type = 0;     // 0=车辆到达
    int lane = 0;
    bool operator>(const Event& o) const { return time > o.time; }
};

class Simulation {
public:
    Road road;
    IDMParams idmParams;
    MOBILParams mobilParams;
    bool multiAgent = false;
    int completedChanges = 0;
    int admitted = 0;
    int delayed = 0;
    int waiting = 0;
    std::string collision;
    double dt = 0.2;  // 仿真步长（秒）
    std::priority_queue<Event, std::vector<Event>, std::greater<Event>> events;

    Simulation(double roadLen, int laneCount, double laneWidth);

    void seedScenario();                 // 初始演示场景（默认即场景A，便于联调切换）
    void seedLaneChangeTrigger();        // 场景A 主动换道：1 号道 → 0 号道
    void seedLaneChangeAbort();          // 场景B 放弃换道：两侧都插不进去
    // 按场景类型一键生成（自由流 / 跟驰 / 强制换道 / 放弃换道）
    void seedScenarioOf(ScenarioKind kind);
    void scheduleArrival(double t, int lane);
    void step(double t);                 // 推进一个时间步
    void run(IView& view, double duration);

    // 非法车道请求；拥堵时保留在入口队列。
    int blockedArrivals() const { return blockedArrivals_; }

private:
    void admitArrivals(double t);
    void decide(Vehicle& v);
    bool checkOverlap();
    bool mixedTraffic_ = false;
    struct Entrance {
        int count = 0;
        double retryAt = 0;
    };
    std::vector<Entrance> entrances_;
    int blockedArrivals_ = 0;
};
