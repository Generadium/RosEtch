#pragma once
#include <memory>
#include <rviz_common/panel.hpp>

class QComboBox;
class QLabel;
class QPushButton;
namespace rosetch_rviz {
class NavigationClient;
class ControlPanel : public rviz_common::Panel {
  Q_OBJECT
public:
  explicit ControlPanel(QWidget *parent = nullptr);
  void onInitialize() override;

private:
  std::shared_ptr<NavigationClient> runtime_;
  QComboBox *maps_;
  QLabel *status_;
  QPushButton *start_, *stop_, *reset_;
  void refresh();
  void refreshMaps();
};
} // namespace rosetch_rviz
