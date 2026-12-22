#pragma once
#include "MonoWorkspace.hpp"
namespace studio {
class ViWorkspace final : public QDialog {
  public:
    explicit ViWorkspace(QWidget *);
    ~ViWorkspace() override;
    void open(QString path);
    void saveTo(QString dest);
    bool busy() const { return bool(token); }
    const J &report() const { return result; }

  private:
    J result, config, views;
    QString base;
    std::shared_ptr<Job> token;
    QTableWidget *cameras, *steps;
    QLabel *summary, *status, *detail;
    QPushButton *solve, *load, *save, *cancel, *review;
    QDoubleSpinBox *offset;
    QCheckBox *fixed;
    QSpinBox *step;
    void run();
    void display();
    void inspect();
    void refresh();
};
} // namespace studio
