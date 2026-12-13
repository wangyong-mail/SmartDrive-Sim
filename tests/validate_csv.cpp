// 轨迹 CSV 校验器（任务6）
// 只用标准库，逐行检查仿真输出是否自洽；发现问题打印 行号 + 原因，便于定位。
//
// 返回码：0 = 全部通过；1 = 发现数据错误；2 = 文件打不开
// 用法：smartdrive_csvcheck data/trajectory.csv
#include <cmath>
#include <fstream>
#include <iostream>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "trajectory.h"
#include <algorithm>
using namespace trajectory;
namespace {
constexpr int kMaxErrors = 20;
int g_errors = 0;

void report(int lineNo, const std::string& msg) {
    ++g_errors;
    if (g_errors <= kMaxErrors) {
        std::cout << "[ERROR] line " << lineNo << ": " << msg << "\n";
    }
}

}  // namespace

int main(int argc, char** argv) {
    const std::string path = (argc > 1) ? argv[1] : "data/trajectory.csv";
    std::ifstream in(path);
    if (!in.is_open()) {
        std::cout << "[ERROR] cannot open " << path << " (run SmartDriveSim first)\n";
        return 2;
    }

    std::string line;
    if (!std::getline(in, line)) {
        std::cout << "[ERROR] empty file\n";
        return 1;
    }
    if (line.size() >= 3 && line.compare(0, 3, "\xEF\xBB\xBF") == 0) line.erase(0, 3);  // 去 BOM
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line != kHeader) {
        std::cout << "[ERROR] bad header: " << line << "\n";
        return 1;
    }

    int lineNo = 1;
    int rows = 0;
    int prevStep = -1;
    double prevTime = -1.0;
    std::map<int, int> lastTarget;
    std::map<int, int> lastLane;                 // id -> 上一条记录的 lane
    std::map<int, std::string> lastState;        // id -> 上一条记录的状态
    std::map<int, double> lastChange;            // id -> 上一次换道落地时刻（冷却校验）
    std::set<std::pair<int, int>> seenStepId;    // (step, id) 去重
    std::map<std::pair<int, int>, std::vector<Row>> laneRows;  // (step, lane) -> 该步该车道所有车

    while (std::getline(in, line)) {
        ++lineNo;
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty()) continue;

        Row r;
        if (!parseRow(line, r)) {
            report(lineNo, "invalid trajectory row");
            continue;
        }
        ++rows;
        if (r.v < 0.0) report(lineNo, "negative speed " + std::to_string(r.v));
        if (std::fabs(r.a) > 100.0) report(lineNo, "unreasonable acceleration " + std::to_string(r.a));
        // 规则 3：id 与 lane 合法
        if (r.id < 0) report(lineNo, "invalid id " + std::to_string(r.id));
        if (r.lane < 0 || r.lane > 2) report(lineNo, "lane out of range " + std::to_string(r.lane));
        // 规则 4：gap 只能是正间距或 -1（表示无前车）
        if (r.gap < 0 && r.gap != -1) report(lineNo, "negative gap");
        // 规则 5：time 与 step 不得回退
        if (r.time < prevTime - 1e-9) report(lineNo, "time decreases");
        if (r.step < prevStep) report(lineNo, "step decreases");
        prevTime = r.time;
        prevStep = r.step;
        // 规则 6：同一步内同一辆车只能出现一次
        if (!seenStepId.insert({r.step, r.id}).second) {
            report(lineNo, "duplicate row for id " + std::to_string(r.id) +
                               " at step " + std::to_string(r.step));
        }
        if ((r.state == "Keep" && r.targetLane != r.lane) ||
            (r.state != "Keep" && std::abs(r.targetLane - r.lane) != 1))
            report(lineNo, "invalid target lane");
        auto it = lastLane.find(r.id);
        if (it != lastLane.end() && it->second != r.lane) {
            if (lastState[r.id] != "Changing" || lastTarget[r.id] != r.lane || std::abs(it->second - r.lane) != 1) {
                report(lineNo, "lane changed without Changing state (id " +
                                   std::to_string(r.id) + ")");
            }
            // 规则 8：换道落地后冷却 3 s，同一辆车两次换道不得过于密集
            auto ct = lastChange.find(r.id);
            if (ct != lastChange.end() && r.time - ct->second < 3.0 - 1e-6) {
                report(lineNo, "lane change within cooldown (id " + std::to_string(r.id) + ")");
            }
            lastChange[r.id] = r.time;
        }
        lastTarget[r.id] = r.targetLane;
        if (crossing(r)) laneRows[{r.step, r.targetLane}].push_back(r);
        lastLane[r.id] = r.lane;
        lastState[r.id] = r.state;

        laneRows[{r.step, r.lane}].push_back(r);
    }

    // 规则 9：同一步同一车道内车体不许重叠（车长 4.5 m）
    for (auto& kv : laneRows) {
        std::vector<Row>& v = kv.second;
        std::sort(v.begin(), v.end(), [](const Row& a, const Row& b) { return a.x < b.x; });
        for (std::size_t i = 1; i < v.size(); ++i) {
            if (v[i].x - v[i - 1].x < 4.5 - 1e-9) {
                report(lineNo, "vehicles overlap at step " + std::to_string(kv.first.first) +
                                   " lane " + std::to_string(kv.first.second));
                break;
            }
        }
    }

    if (!rows || in.bad()) report(lineNo, "missing or unreadable rows");
    std::cout << "rows=" << rows << " lastStep=" << prevStep << " errors=" << g_errors << "\n";
    if (g_errors == 0) std::cout << "CSV OK\n";
    return g_errors == 0 ? 0 : 1;
}