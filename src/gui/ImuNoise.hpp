#pragma once
#include "MonoWorkspace.hpp"
#include "time/Diagnostics.hpp"
namespace studio {
class ImuNoise final : public QDialog {
  public:
    ImuNoise(QWidget *, std::shared_ptr<const Channels>, size_t index);
    ~ImuNoise() override;
    void load(const J &profile);
    const J &report() const { return result; }

  private:
    std::shared_ptr<const Channels> data;
    size_t index;
    std::shared_ptr<Job> job;
    QSpinBox *begin, *end;
    QPushButton *run, *save, *open;
    QTableWidget *axes;
    QLabel *status, *summary;
    QWidget *chart;
    J result;
    void fit();
    void display(J);
    void clear();
};
} // namespace studio
