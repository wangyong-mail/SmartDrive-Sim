// 轨迹独立审计（任务6 · D3 集成回归）
//
// 设计原则：**不链接 smartdrive_core**，只用 CSV 里的数按物理关系反算。
// 单元测试只能证明“我调用的接口行为符合预期”，而审计证明“整条链路跑出来的数自洽”，
// 两者互补：内核改了公式但测试没同步时，审计会先报警。
//
// 覆盖的独立关系（全部来自定义，不来自实现）：
//   A1 gap         = 前车车尾 - 自车车头（同一步、同车道、紧邻）
//   A2 位置积分     x_k = x_{k-1} + v_k * dt
//     速度积分     v_k = v_{k-1} + a_k * dt（最低为 0）
//   A3 加速度限幅   |a| <= 12 m/s^2（IDM 紧急制动下限）
//   A4 速度非负且不超过场景设定的最高期望车速
//   A5 到达事件     新 id 首次出现时位于起点附近、速度与首步位移一致、id 单调递增
//   A6 换道时序     含落地帧共 10 步（2 s / dt），落地后车道立即变更，随后冷却 >= 3 s
//   A7 时刻对齐     time = step * dt
//
// 用法：smartdrive_audit [csv 路径]（缺省 data/trajectory.csv）
// 返回码：0 通过 / 1 有不一致 / 2 文件不存在或表头错误

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "trajectory.h"
#include <set>
using namespace trajectory;
namespace {

constexpr double kDt = 0.2;            // 仿真步长
constexpr double kVehicleLength = 4.5; // 车长（Scenario/Vehicle 默认值）
constexpr double kMaxDecel = 12.0;     // IDM 紧急制动下限
constexpr double kMaxSpeed = 30.0;     // 场景表里最高期望车速 27，留余量
constexpr int kChangeSteps = 10;       // 换道过渡 2 s / 0.2 s
constexpr double kCooldown = 3.0;      // 换道落地冷却

// 数值容差：CSV 只保留 3 位小数，单个数误差 5e-4，组合后放到 3e-3
constexpr double kTol = 3e-3;

int g_errors = 0;
std::vector<std::string> g_report;
const std::size_t kMaxReport = 40;

void fail(const std::string& msg) {
    ++g_errors;
    if (g_report.size() < kMaxReport) g_report.push_back(msg);
}

std::string fmt(double v) {
    std::ostringstream o;
    o << std::fixed << std::setprecision(3) << v;
    return o.str();
}

}  // namespace

int main(int argc, char** argv) {
    const std::string path = (argc > 1) ? argv[1] : "data/trajectory.csv";
    std::ifstream in(path);
    if (!in) {
        std::cout << "ERROR: 打不开 " << path << "（先运行 SmartDriveSim 生成）\n";
        return 2;
    }

    std::string line;
    if (!std::getline(in, line)) {
        std::cout << "ERROR: 文件为空\n";
        return 2;
    }
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line != kHeader) {
        std::cout << "表头不符: " << line << "\n";
        return 2;
    }

    std::vector<Row> rows;
    std::map<int, std::vector<std::size_t>> byStep;   // step -> 行下标
    std::map<int, std::vector<std::size_t>> byId;     // id -> 行下标（按文件顺序，即时间顺序）
    int lineNo = 1;

    while (std::getline(in, line)) {
        ++lineNo;
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty()) continue;
        Row r;
        if (!parseRow(line, r)) {
            fail("行 " + std::to_string(lineNo) + " 字段数或格式不对: " + line);
            continue;
        }
        if (!rows.empty() && r.step < rows.back().step) fail("A7 step decreases");
        r.line = lineNo;
        const std::size_t idx = rows.size();
        rows.push_back(r);
        byStep[r.step].push_back(idx);
        byId[r.id].push_back(idx);
    }

    if (rows.empty()) {
        std::cout << "ERROR: 没有数据行\n";
        return 2;
    }

    // ---- A3 / A4 / A7 / gap 值域：逐行标量检查 ----
    if (in.bad()) fail("CSV read failed");
    for (const Row& r : rows) {
        if (std::fabs(r.time - r.step * kDt) > 1e-6)
            fail("A7 行 " + std::to_string(r.line) + " time 与 step 不对齐: time=" +
                 fmt(r.time) + " step=" + std::to_string(r.step));
        if (std::fabs(r.a) > kMaxDecel + 1e-6)
            fail("A3 行 " + std::to_string(r.line) + " 加速度越界: a=" + fmt(r.a));
        if (r.v < -1e-9)
            fail("A4 行 " + std::to_string(r.line) + " 速度为负: v=" + fmt(r.v));
        if (r.v > kMaxSpeed)
            fail("A4 行 " + std::to_string(r.line) + " 速度超过场景上限: v=" + fmt(r.v));
        if (r.gap < 0 && r.gap != -1)
            fail("gap 值非法: " + fmt(r.gap) + "（行 " + std::to_string(r.line) + "）");
        if (r.lane < 0 || r.lane > 2)
            fail("车道号越界: " + std::to_string(r.lane) + "（行 " + std::to_string(r.line) + "）");
    }

    // ---- A1：gap 必须等于“前车车尾 - 自车车头” ----
    for (const auto& kv : byStep) {
        std::map<int, std::vector<std::size_t>> perLane;   // lane -> 行下标
        std::set<int> seen;
        for (auto i : kv.second) {
            const auto& row = rows[i];
            if (!seen.insert(row.id).second) fail("A1 duplicate vehicle");
            perLane[row.lane].push_back(i);
            if (crossing(row)) perLane[row.targetLane].push_back(i);
        }

        for (auto& lk : perLane) {
            std::vector<std::size_t>& idx = lk.second;
            std::sort(idx.begin(), idx.end(),
                      [&](std::size_t a, std::size_t b) { return rows[a].x < rows[b].x; });
            for (std::size_t i = 0; i < idx.size(); ++i) {
                const Row& r = rows[idx[i]];
                if (i + 1 < idx.size() && rows[idx[i + 1]].x - r.x < kVehicleLength - 1e-9)
                    fail("A1 overlap line=" + std::to_string(r.line));
                if (r.lane != lk.first) continue;  // 影子参与排序，gap 只按原车道复算
                if (i + 1 == idx.size()) {
                    // 车道内最后一辆车（最靠前）不应有前车
                    if (std::fabs(r.gap + 1.0) > 1e-9)
                        fail("A1 step=" + std::to_string(r.step) + " 车道 " +
                             std::to_string(r.lane) + " 最前车 id=" + std::to_string(r.id) +
                             " 却记录了 gap=" + fmt(r.gap));
                    continue;
                }
                const Row& lead = rows[idx[i + 1]];
                const double expect = lead.x - kVehicleLength - r.x;
                if (std::fabs(r.gap - expect) > kTol)
                    fail("A1 step=" + std::to_string(r.step) + " id=" + std::to_string(r.id) +
                         " gap 与位置差矛盾: csv=" + fmt(r.gap) + " 复算=" + fmt(expect));
            }
        }
    }

    // ---- A2：位置/速度积分一致性（同 id 相邻两行）----
    for (const auto& kv : byId) {
        const std::vector<std::size_t>& idx = kv.second;
        for (std::size_t i = 1; i < idx.size(); ++i) {
            const Row& prev = rows[idx[i - 1]];
            const Row& cur = rows[idx[i]];
            if (cur.step - prev.step != 1) continue;   // 中间被回收过，跳过

            const double expectDx = cur.v * kDt;
            if (std::fabs((cur.x - prev.x) - expectDx) > kTol)
                fail("A2 id=" + std::to_string(cur.id) + " step=" + std::to_string(cur.step) +
                     " 位移与速度不符: 实测=" + fmt(cur.x - prev.x) +
                     " 复算=" + fmt(expectDx));

            const double expectDv = std::max(0.0, prev.v + cur.a * kDt) - prev.v;
            if (std::fabs((cur.v - prev.v) - expectDv) > kTol)
                fail("A2 id=" + std::to_string(cur.id) + " step=" + std::to_string(cur.step) +
                     " 速度变化与加速度不符: 实测=" + fmt(cur.v - prev.v) +
                     " 复算=" + fmt(expectDv));
        }
    }

    // A5 同一帧的 CSV 行没有固定顺序。
    int arrivalCount = 0, maxId = -1;
    std::set<int> known;
    for (const auto& frame : byStep) {
        int frameMax = maxId;
        for (auto i : frame.second) {
            const auto& r = rows[i];
            if (!known.insert(r.id).second) continue;
            frameMax = std::max(frameMax, r.id);
            if (frame.first == byStep.begin()->first) continue;
            ++arrivalCount;
            if (r.id <= maxId || r.v > 21 || std::abs(r.x - r.v * kDt) > kTol)
                fail("A5 invalid entry line=" + std::to_string(r.line));
        }
        maxId = frameMax;
    }

    // A6 最后一步已进入 Keep。允许中止和末尾截断。
    int episodes = 0, incomplete = 0;
    for (const auto& kv : byId) {
        const Row* prev = nullptr;
        double nextAllowed = 0;
        for (auto i : kv.second) {
            const auto& r = rows[i];
            auto bad = [&] { fail("A6 invalid transition line=" + std::to_string(r.line)); };
            if (prev && r.step <= prev->step) bad();
            if (prev && r.step - prev->step > 1) { prev = nullptr; nextAllowed = 0; }
            const int delta = r.targetLane - r.lane;
            const double u = r.lcProgress;
            if ((r.state == "Keep" ? delta != 0 : std::abs(delta) != 1) ||
                (r.state == "WantLeft" && delta != -1) || (r.state == "WantRight" && delta != 1) ||
                (!crossing(r) && u != 0) || (crossing(r) && (u <= 0 || u >= 1))) bad();
            const double y = 3.5 * (r.lane + delta*u*u*u*(10 + u*(6*u-15)));
            if (std::abs(y - r.y) > kTol) bad();
            if (prev && crossing(*prev)) {
                if (crossing(r)) {
                    const double du = (r.state == "Abort" ? -1.0 : 1.0) / kChangeSteps;
                    if (r.lane != prev->lane || r.targetLane != prev->targetLane ||
                        std::abs(u - prev->lcProgress - du) > kTol ||
                        (prev->state == "Abort" && r.state != "Abort")) bad();
                } else {
                    const bool landed = r.lane == prev->targetLane;
                    const double expected = landed ? 1.0 - 1.0/kChangeSteps : 1.0/kChangeSteps;
                    if (r.state != "Keep" || (landed && prev->state == "Abort") ||
                        (!landed && r.lane != prev->lane) || std::abs(prev->lcProgress - expected) > kTol) bad();
                    nextAllowed = r.time + kCooldown;
                }
            } else {
                if (prev && prev->lane != r.lane) bad();
                if (crossing(r)) {
                    ++episodes;
                    if (r.time < nextAllowed - 1e-6 || r.state != "Changing" ||
                        std::abs(u - 1.0/kChangeSteps) > kTol || !prev ||
                        (prev->state != "WantLeft" && prev->state != "WantRight") ||
                        prev->targetLane != r.targetLane) bad();
                }
            }
            prev = &r;
        }
        if (prev && crossing(*prev)) ++incomplete;
    }
    const auto steps = byStep.size();
    std::cout << "rows=" << rows.size() << " steps=" << steps
              << " vehicles=" << byId.size() << " arrivals=" << arrivalCount
              << " laneChanges=" << episodes;
    if (incomplete) std::cout << "(" << incomplete << " 段中途回收)";
    std::cout << "\n";
    for (const std::string& m : g_report) std::cout << "[FAIL] " << m << "\n";
    if (g_errors == 0) {
        std::cout << "审计通过：A1-A7 全部自洽\n";
        return 0;
    }
    std::cout << "审计发现 " << g_errors << " 项不一致";
    if (static_cast<std::size_t>(g_errors) > g_report.size())
        std::cout << "（仅显示前 " << g_report.size() << " 条）";
    std::cout << "\n";
    return 1;
}