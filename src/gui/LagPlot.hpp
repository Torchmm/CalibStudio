#pragma once
#include "MonoWorkspace.hpp"
#include "time/Diagnostics.hpp"
namespace studio {
class LagPlot final : public QDialog {
  public:
    explicit LagPlot(QWidget *, std::shared_ptr<const Channels> channels = {}, int index = -1);
    ~LagPlot() override;
    void analyze(QString);
    static QByteArray example();
    const J &report() const { return data; }

  private:
    J data;
    std::shared_ptr<Job> job;
    QDoubleSpinBox *delta;
    QLabel *summary, *status, *cursor;
    QComboBox *peaks, *axis;
    QPushButton *apply, *save, *open, *stop;
    QWidget *plot;
    void run(QString file, std::shared_ptr<const Channels> c = {}, int index = -1);
    void display(J);
    void updateCursor();
};
} // namespace studio
