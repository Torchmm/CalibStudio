#pragma once
#include "MonoWorkspace.hpp"
#include "validation/RigChecks.hpp"
namespace studio {
class StereoCheck : public QDialog {
  public:
    StereoCheck(QWidget *, fs::path, const J &, const J &);

  private:
    fs::path root;
    J snapshot, bundle;
    QComboBox *first, *second, *frames;
    QDoubleSpinBox *measure;
    QLabel *stats, *details;
    QCheckBox *guides;
    QPushButton *run, *save;
    Canvas *canvas;
    RigCheck check;
    std::shared_ptr<Job> job;
    void start();
    void preview();
    void clear();
    void showCheck();
};
} // namespace studio
