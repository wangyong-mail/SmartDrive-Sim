#include "ConsoleView.h"
#include <iomanip>
#include <iostream>

ConsoleView::ConsoleView(const std::string& csvPath) {
    csv_.exceptions(std::ios::failbit | std::ios::badbit);
    csv_.open(csvPath);
}

void ConsoleView::render(const Road& road, double time, int step) {
    writeFrame(csv_, road, time, step, !headerWritten_);
    headerWritten_ = true;
    if (step % 25 == 0) {
        std::cout << "t=" << std::fixed << std::setprecision(1) << time
             << "s  vehicles=" << road.vehicles.size() << "\n";
    }
}

void ConsoleView::writeFrame(std::ostream& out, const Road& road, double time, int step, bool header) {
    if (header)
        out << "time,step,id,lane,x,v,a,gap,lcState,targetLane,desiredSpeed,lcProgress,y\n";
    for (const auto& kv : road.vehicles) {
        const Vehicle& v = kv.second;
        const Vehicle* lead = road.leaderInLane(v.lane, v.x, v.id);
        double gap = lead ? (lead->rearX() - v.x) : -1.0;
        out << std::fixed << std::setprecision(3)
            << time << "," << step << "," << v.id << "," << v.lane << ","
            << v.x << "," << v.v << "," << v.a << "," << gap << ","
            << v.stateTag() << "," << v.targetLane << "," << v.desiredSpeed << ","
            << v.lcProgress << "," << v.y << "\n";
    }
}

void ConsoleView::close() {
    if (csv_.is_open()) csv_.close();
}
