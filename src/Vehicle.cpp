#include "Vehicle.h"

Vehicle::Vehicle(int id_, int lane_, double x_, double v_, double v0_)
    : id(id_), lane(lane_), x(x_), v(v_), desiredSpeed(v0_), targetLane(lane_) {}

double Vehicle::lateralLane() const {
    const double u = lcProgress;
    return lane + (targetLane - lane) * u*u*u * (10 + u * (6*u - 15));
}

std::string Vehicle::stateTag() const {
    switch (lcState) {
        case LaneChangeState::Keep:      return "Keep";
        case LaneChangeState::WantLeft:  return "WantLeft";
        case LaneChangeState::WantRight: return "WantRight";
        case LaneChangeState::Changing:  return "Changing";
        case LaneChangeState::Abort:     return "Abort";
    }
    return "Unknown";
}
