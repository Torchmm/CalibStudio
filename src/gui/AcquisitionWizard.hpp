#pragma once
#include "MonoWorkspace.hpp"
#include "capture/Coach.hpp"
namespace studio {
class AcquisitionWizard : public QWidget {
    QComboBox *layoutMode;
    QCheckBox *automatic;
    QPushButton *choose, *keep;
    QLabel *state, *advice, *coverage;
    std::shared_ptr<capture::Coach> guide;
    QMap<QString, int> frames, segment;
    J target, latest;
    QString current;
    bool running = false, fitting = false, recording = false;
    void display(const J &);

  public:
    explicit AcquisitionWizard(QWidget *);
    std::function<void(QByteArray)> command;
    void apply(J &) const;
    void begin(J &, bool);
    void configure(const J &);
    void selected(QString);
    void observe(const J &);
    void active(bool);
};
} // namespace studio
