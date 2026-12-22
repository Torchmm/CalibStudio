#pragma once
#include "MonoWorkspace.hpp"
#include "lc/BoardExtractor.hpp"
namespace studio {
class PlaneSelector final : public QDialog {
  public:
    explicit PlaneSelector(QWidget *);
    ~PlaneSelector() override;
    void open(QString);
    const J &report() const { return doc; }
    bool busy() const { return bool(token); }

  private:
    J doc;
    fs::path base;
    ScanInput scan;
    std::shared_ptr<Job> token;
    QListWidget *poses;
    QComboBox *choices, *axis;
    Canvas *photo, *cloud;
    QLabel *metrics, *status;
    QPushButton *load, *save, *confirm, *reset, *cancel;
    double pixels = 1;
    void run(J, int);
    void populate(int);
    void inspect();
    void render();
    void refresh();
    void updateSelection(bool, QRect = {});
};
} // namespace studio
