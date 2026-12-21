#include "MainWindow.hpp"
int main(int argc, char **argv) {
    QApplication app(argc, argv);
    studio::MainWindow w;
    int i = app.arguments().indexOf("--project");
    if (i > 0 && i + 1 < app.arguments().size())
        w.mono->guard([&] { w.mono->open(fs::u8path(app.arguments().at(i + 1).toStdString())); });
    w.show();
    if (app.arguments().contains("--smoke-test"))
        QTimer::singleShot(500, &app, &QApplication::quit);
    return app.exec();
}
