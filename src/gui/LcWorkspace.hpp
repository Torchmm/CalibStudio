#pragma once
#include "MonoWorkspace.hpp"
namespace studio {
class LcWorkspace final : public QDialog {
  public:
    explicit LcWorkspace(QWidget *);
    ~LcWorkspace() override;
    void open(QString);
    void solveTo(QString);
    bool busy() const { return bool(token); }
    const J &report() const { return doc; }

  private:
    J doc, input;
    fs::path dir, base;
    std::shared_ptr<Job> token;
    QPushButton *load, *run, *cancel;
    QComboBox *direction;
    Canvas *canvas;
    QTableWidget *poses;
    QLabel *summary, *details, *matrix, *status;
    void inspect();
    void refresh();
    void display();
};
} // namespace studio
