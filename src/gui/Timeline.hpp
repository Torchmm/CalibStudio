#pragma once
#include "MonoWorkspace.hpp"
#include "time/Diagnostics.hpp"
namespace studio {
class Timeline final : public QDialog {
  public:
    explicit Timeline(QWidget *parent);
    ~Timeline() override;
    void analyze(J config, QString base);

  private:
    std::shared_ptr<Channels> data;
    std::shared_ptr<Job> job;
    QPushButton *open, *save, *jump, *cancel, *noise, *lag;
    QLabel *summary, *status, *alerts;
    QComboBox *select;
    QTableView *rows;
    QWidget *plot;
    void run(J, QString, QString);
    void display();
};
} // namespace studio
