#pragma once
#include <QtWidgets>
#include "target/TargetRegistry.hpp"
namespace studio {
class TargetEditor final : public QDialog {
  public:
    explicit TargetEditor(QWidget *parent, const QString &photo = {});
    Target specification() const;
    void load(const Target &target);
    static void writePDF(const Target &target, const QString &file);

  private:
    QLineEdit *id, *source;
    QComboBox *kind, *dictionary;
    QSpinBox *cols, *rows, *first;
    QDoubleSpinBox *feature, *measured, *border, *marker, *gap, *thickness, *offset;
    QCheckBox *numbers;
    QGraphicsScene *scene;
    QGraphicsView *view;
    QLabel *status, *hint;
    QString current;
    bool loading = false;
    void updateType();
    void render();
    void display(const cv::Mat &image);
    void detectPhoto();
};
} // namespace studio
