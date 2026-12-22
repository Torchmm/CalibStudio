#pragma once
#include "MonoWorkspace.hpp"
namespace studio {
class BagImport final : public QDialog {
  public:
    explicit BagImport(QWidget *);
    ~BagImport() override;
    void scan(QStringList paths);
    void convert(QString path);

  private:
    QTemporaryDir temp;
    QProcess *proc;
    QTableWidget *table;
    QProgressBar *progress;
    QLabel *status;
    QPushButton *cancel, *single, *directory, *output, *verify, *mapping;
    QStringList inputs;
    QString destination, mode;
    QByteArray errors;
    J topics, options = J::object();
    std::shared_ptr<Job> job;
    void lock(bool);
    void start(QString action);
    void readback(QString path);
    void showTopics();
    void stop();
    void reject() override;
};
} // namespace studio
