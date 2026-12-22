#pragma once
#include "MonoWorkspace.hpp"
namespace studio {
class RigScene final : public QDialog {
  public:
    RigScene(QWidget *parent, const J &solution);

  private:
    J bundle;
    QComboBox *reference, *from, *to;
    QLabel *summary;
    QPlainTextEdit *matrix;
    class Viewport;
    Viewport *scene;
    QPushButton *copy, *save;
    void refresh();
};
} // namespace studio
