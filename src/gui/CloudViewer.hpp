#pragma once
#include "MonoWorkspace.hpp"
#include "streams/PcdReader.hpp"
namespace studio {
class CloudViewer final : public QDialog {
  public:
    explicit CloudViewer(QWidget *);
    ~CloudViewer() override;
    void read(QString file, QString directory);

  private:
    class View;
    View *view;
    QPushButton *open, *cancel;
    QComboBox *scans, *blocks, *color;
    QLabel *status, *count, *point;
    std::shared_ptr<Job> job;
    fs::path root;
    std::shared_ptr<const J> report;
    void refresh(QString file = {}, QString directory = {});
    void describe();
};
} // namespace studio
