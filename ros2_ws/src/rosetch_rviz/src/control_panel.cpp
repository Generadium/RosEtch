#include "rosetch_rviz/control_panel.hpp"
#include <QFormLayout>
#include <QHBoxLayout>
#include <QVBoxLayout>
#include <QSignalBlocker>
#include <pluginlib/class_list_macros.hpp>
namespace rosetch_rviz {
ControlPanel::ControlPanel(QWidget *parent) : rviz_common::Panel(parent), runtime_(Runtime::acquire()) {
  auto *layout = new QVBoxLayout(this);
  auto *form = new QFormLayout;
  host_ = new QLineEdit(runtime_->config.host); host_->setObjectName("piHost");
  username_ = new QLineEdit(runtime_->config.username); username_->setObjectName("sshUsername");
  port_ = new QSpinBox; port_->setObjectName("sshPort"); port_->setRange(1, 65535); port_->setValue(runtime_->config.ssh_port);
  password_ = new QLineEdit; password_->setObjectName("sshPassword"); password_->setEchoMode(QLineEdit::Password);
  form->addRow("Pi IP or hostname", host_); form->addRow("Username", username_); form->addRow("SSH port", port_); form->addRow("Password", password_);
  layout->addLayout(form);
  connect_ = new QPushButton("Connect to Pi"); connect_->setObjectName("connectToPi"); layout->addWidget(connect_);
  auto *map_form = new QFormLayout;
  maps_ = new QComboBox; maps_->setObjectName("savedMap"); map_form->addRow("Saved map", maps_); layout->addLayout(map_form);
  auto *buttons = new QHBoxLayout;
  start_ = new QPushButton("Start"); stop_ = new QPushButton("Stop"); reset_ = new QPushButton("Reset");
  start_->setObjectName("startRoute"); stop_->setObjectName("stopRoute"); reset_->setObjectName("resetRoute");
  start_->setStyleSheet("QPushButton { background-color: #78bf80; color: #101010; }");
  stop_->setStyleSheet("QPushButton { background-color: #d77979; color: #101010; }");
  reset_->setStyleSheet("QPushButton { background-color: #b4b4b4; color: #101010; }");
  for (auto *button : {start_, stop_, reset_}) buttons->addWidget(button);
  layout->addLayout(buttons);
  status_ = new QLabel; status_->setObjectName("navigationStatus"); status_->setWordWrap(true); status_->setTextFormat(Qt::PlainText); layout->addWidget(status_); layout->addStretch();
  connect(connect_, &QPushButton::clicked, this, &ControlPanel::connectRobot);
  connect(maps_, QOverload<int>::of(&QComboBox::activated), this, [this](int i) { if (i > 0) runtime_->selectMap(i - 1); refresh(); });
  connect(start_, &QPushButton::clicked, this, [this] { if (runtime_->navigation) runtime_->navigation->start(); });
  connect(stop_, &QPushButton::clicked, this, [this] { if (runtime_->navigation) runtime_->navigation->stop(); });
  connect(reset_, &QPushButton::clicked, this, [this] { if (runtime_->navigation) runtime_->navigation->reset(); });
  connect(runtime_.get(), &Runtime::changed, this, &ControlPanel::refresh);
  refresh();
}
void ControlPanel::connectRobot() {
  if (!runtime_->canConnect()) return;
  const auto host = host_->text().trimmed(), user = username_->text().trimmed();
  QString text = password_->text();
  if (host.isEmpty() || user.isEmpty() || text.isEmpty() || host.contains(QChar(0)) || user.contains(QChar(0)) || text.contains(QChar(0))) {
    status_->setText("Enter a nonempty host, username, and password");
    volatile ushort *data = reinterpret_cast<volatile ushort *>(text.data());
    for (int i = 0; i < text.size(); ++i) data[i] = 0;
    return;
  }
  QByteArray password = text.toUtf8();
  password_->clear();
  volatile ushort *data = reinterpret_cast<volatile ushort *>(text.data());
  for (int i = 0; i < text.size(); ++i) data[i] = 0;
  text.clear();
  runtime_->connectRobot(host, user, port_->value(), std::move(password));
}
void ControlPanel::refresh() {
  const auto *connection = runtime_->connection.get(); const auto *navigation = runtime_->navigation.get();
  const bool selected = navigation && navigation->startupRequested();
  connect_->setEnabled(runtime_->canConnect());
  for (auto *field : {host_, username_, password_}) field->setEnabled(runtime_->canConnect());
  port_->setEnabled(runtime_->canConnect());
  maps_->setEnabled(!runtime_->stopping() && connection && connection->reachable && !connection->busy && !selected);
  {
    QSignalBlocker block(maps_);
    bool matches = connection && maps_->count() == connection->maps.size() + 1;
    if (matches) for (int i = 0; i < connection->maps.size(); ++i) if (maps_->itemData(i + 1).toString() != connection->maps[i].yaml) matches = false;
    if (!matches) { maps_->clear(); maps_->addItem("Select a map"); if (connection) for (const auto &map : connection->maps) maps_->addItem(map.name, map.yaml); }
    if (selected) maps_->setCurrentIndex(maps_->findData(runtime_->route.selected_yaml));
    else maps_->setCurrentIndex(0);
  }
  for (auto *button : {start_, stop_, reset_}) button->setEnabled(!runtime_->stopping() && selected);
  status_->setText(runtime_->status());
}
}
PLUGINLIB_EXPORT_CLASS(rosetch_rviz::ControlPanel, rviz_common::Panel)
