#pragma once
#include <memory>
#include <rviz_common/panel.hpp>

class QComboBox;
class QLabel;
class QPushButton;
class QLineEdit;
class QSpinBox;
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
  QLineEdit *host_;
  QLineEdit *username_;
  QLineEdit *password_;
  QSpinBox *port_;
  QPushButton *connect_;
  void refresh();
  void refreshMaps();
};
} // namespace rosetch_rviz
