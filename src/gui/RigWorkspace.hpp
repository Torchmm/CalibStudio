#pragma once
#include "MonoWorkspace.hpp"
namespace studio {
class RigWorkspace final : public QDialog {
  public:
    RigWorkspace(QWidget *parent, const QString &folder);
    void save(const QString &directory);

  private:
    fs::path root;
    J rig, result;
    bool review;
    int side = 0;
    std::shared_ptr<Job> job;
    QPushButton *solve, *swap, *output;
    QDoubleSpinBox *baseline;
    QLabel *direction, *stats, *image, *notice;
    QTableWidget *rows;
    QPlainTextEdit *matrix;
    Canvas *canvas;
    void run();
    void updateDirection();
    void preview();
};
} // namespace studio
