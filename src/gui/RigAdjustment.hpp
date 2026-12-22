#pragma once
#include "MonoWorkspace.hpp"
#include "rig/RigBundle.hpp"
namespace studio {
class RigAdjustment final : public QDialog {
  public:
    RigAdjustment(QWidget *, const QString &folder, string reference, rig::Options);
    void restore(const QString &directory);
    void save(const QString &directory);

  private:
    fs::path root;
    string ref;
    rig::Options selection;
    J snapshot, result, priors = J::object();
    std::shared_ptr<Job> job;
    QPushButton *run, *output, *load, *validate, *scene;
    QLabel *status;
    QTableWidget *table, *modes;
    QPlainTextEdit *poses;
    void start();
    void display();
};
} // namespace studio
