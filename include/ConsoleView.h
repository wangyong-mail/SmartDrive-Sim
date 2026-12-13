#pragma once
#include <fstream>
#include <string>
#include "IView.h"

class ConsoleView : public IView {
public:
    explicit ConsoleView(const std::string& csvPath);
    void render(const Road& road, double time, int step) override;
    void close();
    static void writeFrame(std::ostream& out, const Road& road, double time, int step, bool header);
private:
    std::ofstream csv_;
    bool headerWritten_ = false;
};
