#pragma once
#include "MonoWorkspace.hpp"
namespace studio {
class ViReviewer final : public QDialog {
  public:
    ViReviewer(QWidget *, const J &);
    void compareWith(const J &);
    const J &report() const { return current; }

  private:
    const J &a;
    J b, current, series;
    QComboBox *camera, *segment, *signal;
    QDoubleSpinBox *fields[7];
    QWidget *plot;
    QLabel *stats, *snapshot, *delta;
    void updateTrial();
    void refreshPlot();
};
} // namespace studio
