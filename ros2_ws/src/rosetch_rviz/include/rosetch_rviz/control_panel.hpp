#pragma once
#include "rosetch_rviz/runtime.hpp"
#include <rviz_common/panel.hpp>
#include <QLineEdit>
#include <QSpinBox>
#include <QComboBox>
#include <QPushButton>
#include <QLabel>
namespace rosetch_rviz {
class ControlPanel : public rviz_common::Panel {
  Q_OBJECT
public:
  explicit ControlPanel(QWidget *parent = nullptr);
private:
  std::shared_ptr<Runtime> runtime_;
  QLineEdit *host_, *username_, *password_;
  QSpinBox *port_;
  QComboBox *maps_;
  QPushButton *connect_, *start_, *stop_, *reset_;
  QLabel *status_;
  void refresh();
  void connectRobot();
};
}
