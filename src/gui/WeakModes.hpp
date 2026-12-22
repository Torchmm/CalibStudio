#pragma once
#include "core/Types.hpp"
#include <QDialog>
namespace studio {
class WeakModes final : public QDialog {
  public:
    WeakModes(const mono::J &diagnostic, const mono::J &resampling, QWidget *parent);
};
} // namespace studio
