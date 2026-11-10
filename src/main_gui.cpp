/* lc402_gui 入口。界面本身不是实时进程，只负责触控布局和共享内存指令。
   LC402_TOUCH_UI 下按屏幕可用区域最大化，避开 XFCE 面板和标题栏。 */
#include "MainWindow.h"

#include <QApplication>
#include <QFont>
#include <QGuiApplication>
#include <QScreen>
#include <QStyleFactory>

int main(int argc, char **argv)
{
#if defined(LC402_TOUCH_UI)
    QApplication::setAttribute(Qt::AA_SynthesizeMouseForUnhandledTouchEvents, true);
#endif
    QApplication app(argc, argv);
#if defined(LC402_TOUCH_UI)
    // Prefer a style that paints large controls clearly on MIPI panels.
    if (QStyleFactory::keys().contains(QStringLiteral("Fusion"))) {
        app.setStyle(QStyleFactory::create(QStringLiteral("Fusion")));
    }
    QFont appFont = app.font();
    if (appFont.pointSize() > 0 && appFont.pointSize() < 12) {
        appFont.setPointSize(12);
        app.setFont(appFont);
    }
#endif
    MainWindow window;
#if defined(LC402_TOUCH_UI)
    // Fit the XFCE available area (panel + title bar), not the raw 800x1280 panel.
    if (QScreen *screen = QGuiApplication::primaryScreen()) {
        window.setGeometry(screen->availableGeometry());
    }
    window.showMaximized();
#else
    window.resize(1280, 920);
    window.show();
#endif
    return app.exec();
}
