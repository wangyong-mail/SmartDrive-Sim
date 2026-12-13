#pragma once

// 换道决策有限状态机
enum class LaneChangeState {
    Keep,       // 车道保持
    WantLeft,   // 拟向左换道
    WantRight,  // 拟向右换道
    Changing,   // 换道执行中
    Abort       // 中止换道
};
