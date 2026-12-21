#include "MonoWorkspace.hpp"
int main(int argc, char **argv) {
    QApplication app(argc, argv);
    Workspace w;
    w.show();
    if (app.arguments().contains("--smoke-test"))
        QTimer::singleShot(500, &app, &QApplication::quit);
    return app.exec();
}
