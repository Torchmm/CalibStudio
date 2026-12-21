#include "MainWindow.hpp"
#include "TargetEditor.hpp"
int main(int argc, char **argv) {
    QApplication app(argc, argv);
    auto args = app.arguments();
    if (args.value(1) == "--print-target") {
        if (args.size() != 4)
            return 2;
        try {
            auto data = J::parse(bytes(fs::u8path(args[2].toStdString())));
            studio::TargetEditor::writePDF(studio::Target::parse(data), args[3]);
            return 0;
        } catch (const std::exception &e) {
            qCritical("%s", e.what());
            return 2;
        }
    }
    studio::MainWindow w;
    int i = app.arguments().indexOf("--project");
    if (i > 0 && i + 1 < app.arguments().size())
        w.mono->guard([&] { w.mono->open(fs::u8path(app.arguments().at(i + 1).toStdString())); });
    w.show();
    if (app.arguments().contains("--smoke-test"))
        QTimer::singleShot(500, &app, &QApplication::quit);
    return app.exec();
}
