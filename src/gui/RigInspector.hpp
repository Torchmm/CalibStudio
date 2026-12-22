#pragma once
#include "MonoWorkspace.hpp"
namespace studio {
class RigInspector final : public QDialog {
  public:
    explicit RigInspector(QWidget *parent);
    void focusPair(QString, QString, QString);
    void openRun(const QString &directory);

  private:
    QTableWidget *table;
    QLabel *status;
    QPlainTextEdit *issues;
    QPushButton *compute, *pair, *graph;
    QCheckBox *reuse;
    QComboBox *camera[2];
    Canvas *canvas[2];
    QPlainTextEdit *pose[2];
    J data;
    QString folder, manifest;
    void display();
    void preview(int side);
    void process(bool dry);
};
} // namespace studio
