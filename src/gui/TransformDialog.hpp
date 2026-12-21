#pragma once
#include <QtWidgets>
namespace studio {
class TransformDialog final : public QDialog {
  public:
    explicit TransformDialog(QWidget *parent);

  private:
    QPlainTextEdit *input, *result;
    QComboBox *reference;
    QLabel *state;
    QPushButton *save, *copy;
    void evaluate();
};
} // namespace studio
