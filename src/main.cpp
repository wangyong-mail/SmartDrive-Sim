#include <cstdlib>
#include <cmath>
#include <stdexcept>
#include <filesystem>
#include <iostream>
#include <string>
#include "Simulation.h"
#include "ConsoleView.h"

#ifdef _WIN32
#include <windows.h>
#endif

namespace {

// 双击运行时 Windows 会为本进程单独开一个控制台（控制台里只有它自己），
// 仿真只要几十毫秒就跑完，窗口会一闪而过，看起来像"没运行"。
// 这里只在"独占控制台"的情况下暂停等回车；在终端里运行（控制台里还有父进程）
// 或设置了环境变量 SMARTDRIVE_NO_PAUSE 时不暂停，避免卡住脚本与 CI。
void pauseIfOwnConsole() {
#ifdef _WIN32
    wchar_t flag[2] = {0, 0};
    if (GetEnvironmentVariableW(L"SMARTDRIVE_NO_PAUSE", flag, 2) > 0) return;
    DWORD pids[2] = {0, 0};
    const DWORD count = GetConsoleProcessList(pids, 2);
    if (count == 1) {
        std::cout << "\n按回车键退出..." << std::flush;
        std::cin.get();
    }
#endif
}

// 场景别名：命令行里用 ASCII 短名，避免中文参数在 Windows 控制台的编码问题
bool parseScenario(const std::string& s, ScenarioKind& out) {
    if (s == "dense" || s == "overtake") { out = ScenarioKind::DenseOvertaking; return true; }
    if (s == "free") { out = ScenarioKind::FreeFlow; return true; }
    if (s == "follow") { out = ScenarioKind::CarFollowing; return true; }
    if (s == "forced") { out = ScenarioKind::ForcedLaneChange; return true; }
    if (s == "abort") { out = ScenarioKind::AbortLaneChange; return true; }
    // 也接受序号 0..count-1（与 Scenario::byIndex 一致）
    char* end = nullptr;
    const long idx = std::strtol(s.c_str(), &end, 10);
    if (end != s.c_str() && *end == '\0' && idx >= 0 && idx < Scenario::count()) {
        out = Scenario::byIndex(static_cast<int>(idx));
        return true;
    }
    return false;
}

double number(const std::string& value) {
    std::size_t used = 0;
    const double n = std::stod(value, &used);
    if (used != value.size() || !std::isfinite(n)) throw std::invalid_argument(value);
    return n;
}

void printUsage(const char* exe) {
    std::cout << "用法: " << exe << " [选项]\n"
              << "  --scenario <名称|序号>   场景：dense/free/follow/forced/abort 或 0..4\n"
              << "                           （默认 forced，与旧行为一致）\n"
              << "  --duration <秒>          仿真时长（默认 120）\n"
              << "  --arrival-interval <秒>  到达事件间隔（默认 6；0 表示关闭到达事件）\n"
              << "  --out <路径>             轨迹 CSV 输出路径（默认 data/trajectory.csv）\n"
              << "  --multi-agent            允许背景车主动换道（默认仅主车）\n"
              << "  --help                   显示本说明\n"
              << "\n示例：报告出图用的高密度数据\n"
              << "  " << exe << " --scenario dense --arrival-interval 2 --duration 120\n";
}

}  // namespace

int main(int argc, char** argv) try {
    bool multiAgent = false;
#ifdef _WIN32
    SetConsoleOutputCP(CP_UTF8);   // 控制台按 UTF-8 输出，避免中文乱码
#endif

    // ---- 命令行参数（默认值与旧行为完全一致）----
    ScenarioKind kind = ScenarioKind::ForcedLaneChange;
    double duration = 120.0;
    double arrivalInterval = 6.0;
    std::string outPath = "data/trajectory.csv";

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto nextValue = [&](const char* name) -> std::string {
            if (i + 1 >= argc) {
                std::cerr << "参数 " << name << " 缺少取值\n";
                std::exit(2);
            }
            return argv[++i];
        };
        if (arg == "--help" || arg == "-h") {
            printUsage(argv[0]);
            return 0;
        } else if (arg == "--multi-agent") {
            multiAgent = true;
        } else if (arg == "--scenario") {
            const std::string v = nextValue("--scenario");
            if (!parseScenario(v, kind)) {
                std::cerr << "未知场景: " << v << "（可用 dense/free/follow/forced/abort 或 0..4）\n";
                return 2;
            }
        } else if (arg == "--duration") {
            duration = number(nextValue("--duration"));
        } else if (arg == "--arrival-interval") {
            arrivalInterval = number(nextValue("--arrival-interval"));
        } else if (arg == "--out") {
            outPath = nextValue("--out");
        } else {
            std::cerr << "未知参数: " << arg << "\n";
            printUsage(argv[0]);
            return 2;
        }
    }
    Simulation sim(800.0, 3, 3.5);
    sim.multiAgent = multiAgent;
    if (duration < sim.dt || duration / sim.dt > 2147483646 || arrivalInterval < 0 ||
        (arrivalInterval > 0 && duration / arrivalInterval > 1000000) || outPath.empty()) {
        std::cerr << "时长至少 0.2 s，到达间隔须非负，最多预排 100 万次到达，输出路径不能为空。\n";
        return 2;
    }

    std::cout << "SmartDrive-Sim: 智能汽车跟驰与换道仿真\n";
    std::cout << "场景=" << Scenario::name(kind) << "  时长=" << duration
              << "s  到达间隔=" << (arrivalInterval > 0.0 ? std::to_string(arrivalInterval) + "s"
                                                          : std::string("关闭"))
              << "\n";

    // 保证输出目录存在（无论从哪个工作目录运行）
    const std::filesystem::path csvPath(outPath);
    if (csvPath.has_parent_path()) std::filesystem::create_directories(csvPath.parent_path());

    sim.seedScenarioOf(kind);

    // 到达事件演示：周期从道路起点驶入车辆，验证 step 第①步的「到达事件」（最小时间堆）
    // 与入口占用时的顺延重试（#012）。间隔越小车流越密，报告出图用 --arrival-interval 2。
    if (arrivalInterval > 0.0) {
        int arrivalIdx = 0;
        for (double t = arrivalInterval; t < duration; t += arrivalInterval) {
            sim.scheduleArrival(t, arrivalIdx % 3);
            ++arrivalIdx;
        }
    }

    ConsoleView view(outPath);
    sim.run(view, duration);
    view.close();
    if (!sim.collision.empty()) {
        std::cerr << "碰撞或占道冲突，仿真终止 " << sim.collision << "\n";
        return 1;
    }
    std::cout << "完成换道=" << sim.completedChanges << " 进入=" << sim.admitted
              << " 延迟=" << sim.delayed << " 等待=" << sim.waiting << " 拒绝=" << sim.blockedArrivals()
              << " 待处理=" << sim.events.size() << "\n";

    const std::filesystem::path csv = std::filesystem::absolute(csvPath);
    std::cout << "仿真完成，轨迹已写入 " << csv.u8string() << "\n";
    pauseIfOwnConsole();
    return 0;
} catch (const std::exception& error) {
    std::cerr << "参数或轨迹输出失败 " << error.what() << "\n";
    return 2;
}
