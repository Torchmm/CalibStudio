#pragma once
#include "MonoWorkspace.hpp"
namespace studio {
class LiWorkspace final : public QDialog {
  public:
    explicit LiWorkspace(QWidget *);
    ~LiWorkspace() override;
    bool busy() const { return bool(token); }
    const J &report() const { return doc; }
    void open(QString);
    void solveTo(QString);
    void compare(QString);

  private:
    class Plot;
    Plot *cloud, *trace;
    QComboBox *channel, *color, *direction;
    QSlider *slider;
    QLabel *summary, *detail, *status;
    QPushButton *load, *solve, *cancel, *other;
    J doc, cfg;
    fs::path base;
    std::shared_ptr<Job> token;
    void refresh();
    void display();
    void inspect();
};
} // namespace studio
