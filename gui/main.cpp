#include <QApplication>
#include <QPalette>
#include <QStyleFactory>
#include <QTimer>
#include <cstring>
#include "MainWindow.h"
#include "Theme.h"

namespace {

// 命令行开关：--selftest 走"启动即自检"路径（#019）
//   CI 在 QT_QPA_PLATFORM=offscreen 下运行：窗口照常构造、自动开跑、首帧渲染，
//   1.5 s 后检查全部场景终点、回放与轨迹导出。
//   构造失败、崩溃或异常都会得到非 0，流水线直接红。
bool hasFlag(int argc, char* argv[], const char* flag) {
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], flag) == 0) return true;
    }
    return false;
}

}  // namespace

int main(int argc, char* argv[]) {
    QApplication app(argc, argv);
    app.setApplicationName("SmartDrive-Sim");

    // Fusion 风格 + 浅色调色板：各控件在 Win 上表现一致
    app.setStyle(QStyleFactory::create("Fusion"));
    QPalette pal;
    pal.setColor(QPalette::Window, theme::kBg);
    pal.setColor(QPalette::Base, theme::kCard);
    pal.setColor(QPalette::AlternateBase, QColor(0xF6, 0xF9, 0xFE));
    pal.setColor(QPalette::Text, theme::kText);
    pal.setColor(QPalette::WindowText, theme::kText);
    pal.setColor(QPalette::ButtonText, theme::kText);
    pal.setColor(QPalette::ToolTipBase, theme::kCard);
    pal.setColor(QPalette::ToolTipText, theme::kText);
    pal.setColor(QPalette::Highlight, theme::kAccent);
    pal.setColor(QPalette::HighlightedText, QColor("#FFFFFF"));
    app.setPalette(pal);

    app.setStyleSheet(theme::styleSheet());

    const bool selftest = hasFlag(argc, argv, "--selftest");

    MainWindow window;
    window.show();

    if (selftest) {
        window.autoStartForSelftest();
        QTimer::singleShot(1500, &app, [&app, &window]() {
            app.exit(window.verifySession() ? 0 : 1);
        });
    }

    return app.exec();
}
