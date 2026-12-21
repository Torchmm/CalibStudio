#pragma once
#include "streams/ImageSource.hpp"
#include <QtWidgets>
#include <QFutureWatcher>

namespace studio {
struct ImportBatch {
    mono::J data;
    mono::Request input;
    QString error;
};
void extractVideo(mono::J &catalog, const QString &root, mono::Job &job);
class ImportWizard final : public QDialog {
  public:
    ImportWizard(QWidget *parent, const QStringList &paths = {}, mono::BoardSpec board = {});
    ~ImportWizard() override;
    mono::J catalog;
    mono::Request input;
    void addPaths(const QStringList &paths);
    void reject() override;

  private:
    QStackedWidget *pages;
    QListWidget *sources;
    QTableWidget *mapping, *details;
    QLabel *notice, *title, *sample, *receipt;
    QPushButton *back, *next, *cancel;
    QComboBox *active, *motion;
    QSpinBox *cols, *rows;
    QDoubleSpinBox *mm;
    QLineEdit *session;
    QFutureWatcher<ImportBatch> watcher;
    std::shared_ptr<mono::Job> token;
    std::unique_ptr<QTemporaryDir> staging;
    std::vector<std::vector<int>> groups;
    bool indexing = false;
    void change(int page);
    void render();
    void samples(int row);
    void map();
    void confirm();
    void start(bool publish);
    void finish();
    void dragEnterEvent(QDragEnterEvent *) override;
    void dropEvent(QDropEvent *) override;
};
QStringList localSources(const QMimeData *);
QString describeSize(const mono::J &file);
} // namespace studio
