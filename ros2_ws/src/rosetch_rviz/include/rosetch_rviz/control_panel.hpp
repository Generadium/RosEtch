#pragma once
#include <memory>
#include <rviz_common/panel.hpp>
class QLineEdit;
class QSpinBox;
class QComboBox;
class QPushButton;
class QLabel;
class QPlainTextEdit;
namespace rosetch_rviz {
class NavigationClient;
class ControlPanel : public rviz_common::Panel {
  Q_OBJECT
public:
  explicit ControlPanel(QWidget *parent=nullptr);
  void onInitialize() override;
private:
  std::shared_ptr<NavigationClient> runtime_;
  QLineEdit *host_,*username_,*password_;
  QSpinBox *port_;
  QComboBox *maps_;
  QPushButton *connect_button_,*start_,*stop_,*reset_;
  QLabel *status_,*connection_;
  QPlainTextEdit *diagnostic_;
  void refresh();
  void rebuildMaps();
};
}
