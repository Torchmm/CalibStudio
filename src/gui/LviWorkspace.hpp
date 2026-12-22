#pragma once
#include "MonoWorkspace.hpp"
namespace studio {
class LviWorkspace final : public QDialog {
  public:
    explicit LviWorkspace(QWidget *);
    ~LviWorkspace() override;
    void configure(QString);
    void reopen(QString result, QString config);
    void solveTo(QString);
    void packageTo(QString, QString evidence = {});
    bool busy() const { return bool(token); }
    const J &review() const;
    const J &report() const { return *doc; }

  private:
    class Panel;
    Panel *p;
    std::shared_ptr<Job> token;
    std::shared_ptr<const J> doc;
    QString source;
    void refresh();
    void loadReport();
    void segmentChanged();
    void cameraChanged();
    void project();
};
} // namespace studio
