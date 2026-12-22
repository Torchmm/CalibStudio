#pragma once
#include "MonoWorkspace.hpp"
#include "rig/RigInitializer.hpp"
namespace studio {
class RigGraph final : public QDialog {
  public:
    RigGraph(QWidget *, const QString &folder);

  private:
    fs::path root;
    J snapshot, graph;
    rig::Options options;
    bool review;
    QComboBox *reference;
    QLabel *stats, *warning;
    QGraphicsView *view;
    QTableWidget *edges, *nodes;
    QPushButton *toggle, *undo;
    vector<rig::Options> history;
    void editObservations();
    void inspectFrames();
    QPlainTextEdit *info;
    void refresh();
    void inspect();
    void draw();
    void resizeEvent(QResizeEvent *) override;
};
} // namespace studio
