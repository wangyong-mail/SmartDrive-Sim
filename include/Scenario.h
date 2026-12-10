#pragma once
#include <cstddef>
#include "Road.h"

// 场景定义：任务书要求三类可一键生成的场景。
//   自由流   —— 稀疏车辆，互不干扰，ego 自由巡航
//   跟驰     —— 同车道慢前车 + 相邻车道被慢车占住，ego 只能减速跟随
//   强制换道 —— ego 先被慢车压住减速，再在空档出现的相邻车道完成超车
//
// 场景分两类用途：
//   A. 语义场景（测试 / 控制台用）：FreeFlow / CarFollowing / ForcedLaneChange / AbortLaneChange
//      参数经 tests_env 的行为断言校验，改参数会破坏测试，慎动。
//   B. 演示场景（GUI 默认）：DenseOvertaking（连续超车）
//      只为界面观感：ego 所在车道密集慢车、超车道空旷，一次并入后连续超越。
//      不参与行为断言，可自由调参。
//
// 命名说明（重要）：原「放弃换道」AbortLaneChange 在完整 MOBIL 下只保证 t=0 决策返回 -1；
// 之后 ego 在慢车后减速、两侧间隙必然张开，约 9.5 s 会真实换道（11.6 s 落地）。
// 静态初始布局无法长期维持"插不进去"，因此显示名改为「初始间隙不足」，
// 避免答辩时场景名与画面对不上；枚举名保留 AbortLaneChange，不影响既有测试与分支。
//
// 场景只描述"初始布局"（谁在第几道、多快、多远），
// 属于本模块（道路环境）的职责范围；仿真推进逻辑在 Simulation 中。
// 唯一的例外是「循环补给」：seed 之后本模块在道路上注册一个补给回调，
// 车辆驶出道路被回收时把离场的车重新排到队首，使场景在长时程仿真中不跑空（#014）。
enum class ScenarioKind {
    FreeFlow,         // 语义：自由流
    CarFollowing,     // 语义：跟驰
    ForcedLaneChange, // 语义：强制换道
    AbortLaneChange,  // 语义：初始间隙不足（原「放弃换道」，仅 t=0 决策有效）
    DenseOvertaking   // 演示：连续超车（GUI 默认，不参与行为断言）
};

namespace Scenario {

// 场景名称（供 CLI / GUI 显示）
const char* name(ScenarioKind kind);

// 场景数量与按序号取场景（序号从 0 开始，便于命令行参数选择）
int count();
ScenarioKind byIndex(int index);

// 在给定道路上生成场景：
//   1) 清空道路现有车辆与索引（可重复调用，实现"一键重置"）
//   2) 按场景定义放置车辆，返回 ego（智能车）的 id；失败返回 -1
//
// 说明：ego 固定为第一个加入的车（id 0），与渲染层"id==0 即 ego"的约定一致，
//      同时在 Vehicle::isEgo 上打标记，便于渲染层按语义取用。
//
// 循环补给（#014）：seed 成功后本模块会在道路上注册一个补给回调，
//      车辆驶出道路被回收时，回调把离场的车重新排到道路队首（入口），
//      使场景在长时程仿真中不会跑空。回调只做"补车"，不改动仿真推进逻辑，
//      因此 Simulation 侧无需改动（组长亦可另行调用 refill 达到同样效果）。
int seed(Road& road, ScenarioKind kind);

// 场景补充（缺陷 #014）：把离场的车辆重新排到道路队首（入口），补足车辆数。
//   minVehicles：期望的最低车辆数；道路上的车辆已达该数时返回 0（无需补充）。
// 返回本次补充的车辆数（0 表示无需补充）。
//
// 说明：
//   * 补充出的车辆沿用离场车辆的 id、车道与期望速度。
//     沿用原 id 才能保持渲染层"id 0 即 ego"的约定；
//     也让同一 id 的轨迹在离场处自然断开（中间至少空过一步），
//     轨迹审计 A2 会跳过这段位置突变，不会判为积分不一致。
//   * 只补充"场景自身的车辆"（seed 时分配的 id < 场景规模）；
//     到达事件注入的车按原样驶离，不参与循环 —— 否则外来车流会越积越多。
//   * 补充以"车辆数低于 minVehicles"为门槛：道路上车还够时一个都不补，
//     不干扰既有的跟驰 / 换道时序；道路快跑空了才补，使场景首尾相接不跑空。
int refill(Road& road, ScenarioKind kind, std::size_t minVehicles = 3);

}  // namespace Scenario
