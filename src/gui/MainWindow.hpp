#pragma once
#include "MonoWorkspace.hpp"
namespace studio {
class MainWindow final : public QMainWindow {
  public:
    MainWindow();
    ~MainWindow() override;
    Workspace *mono;
    void importData(QStringList paths = {});

  private:
    QButtonGroup *navigation;
    QStackedWidget *pages;
    QWidget *lvi;
    QButtonGroup *subnav;
    QSplitter *columns, *vertical;
    QListWidget *list;
    QLineEdit *search;
    QPlainTextEdit *details, *diagnostics, *issues;
    QLabel *empty, *state;
    QPushButton *load, *profiles, *create, *dropZone, *rigBtn, *timingBtn, *lagBtn, *viBtn, *lcBtn, *liBtn,
        *jointBtn, *planeBtn, *cloudBtn;
    Canvas *canvas;
    QTabWidget *evidence;
    QList<QPushButton *> metrics;
    void selectPage(int);
    void refresh();
    void browse();
    void preview();
    void showProfiles();
    void dragEnterEvent(QDragEnterEvent *) override;
    void dropEvent(QDropEvent *) override;
};
} // namespace studio
