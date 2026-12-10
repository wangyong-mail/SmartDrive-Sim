#include "Road.h"

#include <algorithm>
#include <sstream>

Road::Road(double len, int laneCount, double laneWidth) : length(len) {
    lanes.reserve(laneCount > 0 ? laneCount : 0);
    for (int i = 0; i < laneCount; ++i) lanes.emplace_back(i, laneWidth);
}

int Road::addVehicle(int lane, double x, double v, double desiredSpeed) {
    // 车道越界保护：越界时直接拒绝，避免 lanes[lane] 越界访问
    if (!validLane(lane)) return -1;

    int id = nextId++;
    Vehicle veh(id, lane, x, v, desiredSpeed);
    vehicles.emplace(id, veh);
    lanes[lane].insertUnique(x, id);
    return id;
}

void Road::removeVehicle(int id) {
    auto it = vehicles.find(id);
    if (it == vehicles.end()) return;
    const Vehicle& v = it->second;

    // 按 id 精确摘除：车辆在时间步内积分前进，位置已漂移，
    // 按位置反查会失配并残留悬空 id，故以 id 为准。
    lanes[v.lane].eraseById(id);

    // 换道中的车在目标车道还挂有影子索引，必须一并清除，否则留下指向已删车辆的悬空 id
    if (v.lcState == LaneChangeState::Changing &&
        v.targetLane >= 0 &&
        v.targetLane < laneCount() &&
        v.targetLane != v.lane) {
        lanes[v.targetLane].eraseById(id);
    }
    vehicles.erase(it);

    // ego 被回收后清除标记，避免 ego() 指向已不存在的车辆
    if (egoId_ == id) egoId_ = -1;
}

Vehicle* Road::get(int id) {
    auto it = vehicles.find(id);
    return it == vehicles.end() ? nullptr : &it->second;
}

const Vehicle* Road::get(int id) const {
    auto it = vehicles.find(id);
    return it == vehicles.end() ? nullptr : &it->second;
}

void Road::setEgo(int id) {
    // 先清掉旧标记，保证全场景至多一辆 ego
    if (egoId_ >= 0 && egoId_ != id) {
        if (Vehicle* old = get(egoId_)) old->isEgo = false;
    }
    egoId_ = id;
    if (Vehicle* v = get(id)) v->isEgo = true;
}

Vehicle* Road::ego() {
    return egoId_ >= 0 ? get(egoId_) : nullptr;
}

const Vehicle* Road::ego() const {
    return egoId_ >= 0 ? get(egoId_) : nullptr;
}

// 找同车道中位于 x 前方的最近一辆车（x 更大的即为前车）。
// upper_bound(x) 返回第一个 key > x 的条目，即前车。
// excludeId 用于跳过"自己挂在该车道的影子条目"。
Vehicle* Road::leaderInLane(int lane, double x, int excludeId) {
    if (!validLane(lane)) return nullptr;
    auto it = lanes[lane].vehiclesByX.upper_bound(x);
    while (it != lanes[lane].vehiclesByX.end() && it->second == excludeId)
        ++it;   // 跳过自己的影子条目
    if (it == lanes[lane].vehiclesByX.end()) return nullptr;
    return get(it->second);
}

// 找同车道中位于 x 后方的最近一辆车（x 更小的即为后车）。
// lower_bound(x) 指向第一个 key >= x 的条目，回退一步即为后车。
// 回退过程中若撞到 excludeId（自己的影子条目）需继续回退，
// 注意：回退到 begin() 之前必须停下，否则会越过容器头部。
Vehicle* Road::followerInLane(int lane, double x, int excludeId) {
    if (!validLane(lane)) return nullptr;
    auto it = lanes[lane].vehiclesByX.lower_bound(x);
    if (it == lanes[lane].vehiclesByX.begin()) return nullptr;
    --it;
    while (it->second == excludeId) {
        if (it == lanes[lane].vehiclesByX.begin()) return nullptr;
        --it;
    }
    return get(it->second);
}

const Vehicle* Road::leaderInLane(int lane, double x, int excludeId) const {
    if (!validLane(lane)) return nullptr;
    auto it = lanes[lane].vehiclesByX.upper_bound(x);
    while (it != lanes[lane].vehiclesByX.end() && it->second == excludeId)
        ++it;
    if (it == lanes[lane].vehiclesByX.end()) return nullptr;
    return get(it->second);
}

const Vehicle* Road::followerInLane(int lane, double x, int excludeId) const {
    if (!validLane(lane)) return nullptr;
    auto it = lanes[lane].vehiclesByX.lower_bound(x);
    if (it == lanes[lane].vehiclesByX.begin()) return nullptr;
    --it;
    while (it->second == excludeId) {
        if (it == lanes[lane].vehiclesByX.begin()) return nullptr;
        --it;
    }
    return get(it->second);
}

Vehicle* Road::leader(const Vehicle& ego) {
    return leaderInLane(ego.lane, ego.x, ego.id);
}

Vehicle* Road::follower(const Vehicle& ego) {
    return followerInLane(ego.lane, ego.x, ego.id);
}

void Road::rebuildLaneIndex() {
    for (Lane& L : lanes) L.clear();

    for (auto& kv : vehicles) {
        Vehicle& v = kv.second;
        lanes[v.lane].insertUnique(v.x, v.id);

        // 影子索引：换道执行期间同时挂到目标车道，
        // 目标车道后车算 IDM 时就能看见正在插入的车并提前减速，保证过渡 2 秒不重叠。
        if (v.lcState == LaneChangeState::Changing &&
            v.targetLane >= 0 &&
            v.targetLane < laneCount() &&
            v.targetLane != v.lane) {
            lanes[v.targetLane].insertUnique(v.x, v.id);
        }
    }
}

void Road::clear() {
    vehicles.clear();
    for (Lane& L : lanes) L.clear();
    nextId = 0;
    egoId_ = -1;
    // 待补队列与场景绑定：换场景时旧的离场车辆不该补进新场景
    pending_.clear();
    refillHook_ = nullptr;
}

int Road::recycleOutOfBounds() {
    // 回收轮次自增：离场车辆记下当轮编号，补给时保证"离场后至少空过一步"
    // 才重新入队，否则同一 id 的相邻两行轨迹会出现位置突变（轨迹审计 A2 会判为积分不一致）。
    ++recycleEpoch_;

    // 收集待回收的 id，避免遍历中修改容器
    std::vector<int> gone;
    gone.reserve(vehicles.size());
    for (const auto& kv : vehicles) {
        // 回收口径与基线一致：车尾越过道路末端即回收。
        // 换道中的车同样回收 —— removeVehicle 会连同目标车道上的影子条目一并摘除，
        // 不会留下悬空 id。若让它滞留路面（等换道完成再回收），驶出道路的车会
        // 继续挡着后车，改变车流行为（例如到达事件车被迫提前换道）。
        if (kv.second.rearX() > length) gone.push_back(kv.first);
    }

    for (int id : gone) {
        // 离场车辆暂存：场景模块可把它们重新排到队伍最前面（闭环补给，#014）
        const Vehicle& v = vehicles.find(id)->second;
        PendingVehicle pv;
        pv.id = v.id;
        pv.lane = v.lane;
        pv.desiredSpeed = v.desiredSpeed;
        pv.isEgo = v.isEgo;
        pv.exitedEpoch = recycleEpoch_;
        pending_.push_back(pv);
        removeVehicle(id);
    }

    // 补给回调：Road 只提供时机与离场队列，补什么车由场景模块决定
    if (refillHook_) refillHook_(*this);

    return static_cast<int>(gone.size());
}

std::vector<Road::PendingVehicle> Road::takeRefillable() {
    // 只取"离场后至少空过一步"的车辆：重新入队时与该车上一条轨迹之间
    // 至少间隔一帧，轨迹审计 A2 才会跳过位置突变的那一段。
    std::vector<PendingVehicle> out;
    std::vector<PendingVehicle> rest;
    out.reserve(pending_.size());
    rest.reserve(pending_.size());
    for (const PendingVehicle& pv : pending_) {
        if (pv.exitedEpoch < recycleEpoch_) out.push_back(pv);
        else rest.push_back(pv);
    }
    pending_.swap(rest);
    return out;
}

void Road::returnRefillable(const std::vector<PendingVehicle>& back) {
    // 归还的车辆比尚未取出的更早离场，插到队首以保持"先离场先入队"的次序
    pending_.insert(pending_.begin(), back.begin(), back.end());
}

int Road::addVehicleWithId(int id, int lane, double x, double v, double desiredSpeed) {
    // 车道越界 / id 非法 / id 已被占用时一律拒绝，避免出现重复 id 破坏两份索引的一致性
    if (!validLane(lane)) return -1;
    if (id < 0) return -1;
    if (vehicles.find(id) != vehicles.end()) return -1;
    if (id >= nextId) nextId = id + 1;

    Vehicle veh(id, lane, x, v, desiredSpeed);
    vehicles.emplace(id, veh);
    lanes[lane].insertUnique(x, id);
    return id;
}

bool Road::verifyIndexConsistency(std::string* reason) const {
    auto fail = [&](const std::string& msg) {
        if (reason) *reason = msg;
        return false;
    };

    // 1) 车辆表中的每一辆车都必须在车道索引里出现，且车道号正确
    for (const auto& kv : vehicles) {
        const Vehicle& v = kv.second;
        if (!validLane(v.lane)) {
            std::ostringstream oss;
            oss << "车辆 " << v.id << " 的车道号 " << v.lane << " 越界";
            return fail(oss.str());
        }
        if (!lanes[v.lane].contains(v.id)) {
            std::ostringstream oss;
            oss << "车辆 " << v.id << " 在车道 " << v.lane << " 的索引中缺失";
            return fail(oss.str());
        }
    }

    // 2) 车道索引中的每个 id 都必须指向真实存在的车辆，且不能重复
    for (const Lane& L : lanes) {
        std::unordered_map<int, int> seen;   // id -> 出现次数
        for (const auto& kv : L.vehiclesByX) {
            const int id = kv.second;
            if (get(id) == nullptr) {
                std::ostringstream oss;
                oss << "车道 " << L.index << " 索引中存在悬空 id " << id;
                return fail(oss.str());
            }
            ++seen[id];
            if (seen[id] > 1) {
                std::ostringstream oss;
                oss << "车辆 " << id << " 在车道 " << L.index << " 的索引中重复";
                return fail(oss.str());
            }
        }
        // 3) 反向索引与红黑树必须一致
        for (const auto& kv : L.vehiclesByX) {
            if (!L.contains(kv.second)) {
                std::ostringstream oss;
                oss << "车辆 " << kv.second << " 的反向索引缺失";
                return fail(oss.str());
            }
        }
    }

    // 4) 换道中的车应在目标车道另有影子条目
    for (const auto& kv : vehicles) {
        const Vehicle& v = kv.second;
        if (v.lcState == LaneChangeState::Changing &&
            v.targetLane >= 0 && v.targetLane < laneCount() &&
            v.targetLane != v.lane) {
            if (!lanes[v.targetLane].contains(v.id)) {
                std::ostringstream oss;
                oss << "换道中车辆 " << v.id << " 缺少目标车道 " << v.targetLane << " 的影子条目";
                return fail(oss.str());
            }
        }
    }

    return true;
}
