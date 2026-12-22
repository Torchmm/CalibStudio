#pragma once
#include "MonoWorkspace.hpp"
namespace studio {
class AcquisitionWizard;
class CaptureDock final : public QDialog {
  public:
    explicit CaptureDock(QWidget *);
    void load(QString path);
    void start(QString destination = {});
    bool busy() const { return proc->state() != QProcess::NotRunning; }
    void reject() override;

  private:
    AcquisitionWizard *wizard;
    J spec;
    QProcess *proc;
    QByteArray pending, errors;
    QTemporaryFile staged;
    QLineEdit *session, *clock, *channelId;
    QComboBox *task, *source, *available;
    QTableWidget *table;
    QLabel *display, *status, *detail;
    QPlainTextEdit *properties;
    QMap<QString, QImage> previews;
    QMap<QString, QString> readings;
    QMap<QString, QDoubleSpinBox *> controls;
    QPushButton *preview, *record, *pause, *stop;
    QWidget *setup;
    bool paused = false, discovery = false;
    QString dest;
    void refresh();
    void render();
    void showSelected();
    void detect();
    void add();
    void dispatch(const J &);
    void launch(QStringList args);
};
} // namespace studio
