#include "rosetch_rviz/control_panel.hpp"
#include "rosetch_rviz/navigation_client.hpp"
#include <QComboBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QSignalBlocker>
#include <QVBoxLayout>
#include <QFormLayout>
#include <QLineEdit>
#include <QSpinBox>
#include <pluginlib/class_list_macros.hpp>

namespace rosetch_rviz {
ControlPanel::ControlPanel(QWidget *parent) : rviz_common::Panel(parent) {
  auto *layout = new QVBoxLayout(this);
  auto *connection_form = new QFormLayout;

  host_ = new QLineEdit(this);
  host_->setPlaceholderText("192.168.1.42");

  username_ = new QLineEdit(this);
  username_->setPlaceholderText("ubuntu");

  port_ = new QSpinBox(this);
  port_->setRange(1, 65535);
  port_->setValue(22);

  password_ = new QLineEdit(this);
  password_->setEchoMode(QLineEdit::Password);

  connection_form->addRow("Pi IP or hostname", host_);
  connection_form->addRow("Username", username_);
  connection_form->addRow("SSH port", port_);
  connection_form->addRow("Password", password_);

  layout->addLayout(connection_form);

  connect_ = new QPushButton("Connect to Pi", this);
  layout->addWidget(connect_);

  auto *connection_help = new QLabel(
    "Connecting starts the robot container and finds saved maps.",
    this);
  connection_help->setWordWrap(true);
  layout->addWidget(connection_help);
  layout->addWidget(new QLabel("Saved map", this));
  maps_ = new QComboBox(this);
  maps_->addItem("Connecting…");
  maps_->setEnabled(false);
  layout->addWidget(maps_);
  auto *buttons = new QHBoxLayout;
  start_ = new QPushButton("Start", this);
  stop_ = new QPushButton("Stop", this);
  reset_ = new QPushButton("Reset", this);
  start_->setStyleSheet(
      "QPushButton:enabled { background: #27823b; color: white; }");
  stop_->setStyleSheet(
      "QPushButton:enabled { background: #b52d2d; color: white; }");
  reset_->setStyleSheet(
      "QPushButton:enabled { background: #666; color: white; }");
  for (auto *button : {start_, stop_, reset_}) {
    button->setEnabled(false);
    buttons->addWidget(button);
  }
  layout->addLayout(buttons);
  status_ = new QLabel("Initializing RosEtch…", this);
  status_->setWordWrap(true);
  status_->setTextFormat(Qt::PlainText);
  layout->addWidget(status_);
  auto *help = new QLabel(
      "Select a map, set 2D Pose Estimate, then select Draw Route and drag "
      "with the left button. Stop waits for Nav2 cancellation.",
      this);
  help->setWordWrap(true);
  layout->addWidget(help);
  layout->addStretch();
}
void ControlPanel::onInitialize() {
  try {
    runtime_ = NavigationClient::acquire();
  } catch (const std::exception &e) {
    status_->setText(QString::fromUtf8(e.what()));
    return;
  }
  const auto &deployment = runtime_->deployment();
  const int separator = deployment.host.indexOf('@');
  if (separator >= 0) {
    username_->setText(deployment.host.left(separator));
    host_->setText(deployment.host.mid(separator + 1));
  } else {
    host_->setText(deployment.host);
  }
  port_->setValue(deployment.port);
  connect(connect_, &QPushButton::clicked, this, [this] {
    const QString host = host_->text().trimmed();
    const QString username = username_->text().trimmed();
    QString password = password_->text();
    if (host.isEmpty() || username.isEmpty() || password.isEmpty()) {
      status_->setText("Enter the Pi's host, username, and password.");
      return;
    }
    password_->clear();
    runtime_->connectToRobot(host, port_->value(), username, password);
    password.fill(QChar(0));
    refresh();
  });
  connect(runtime_.get(), &NavigationClient::changed, this,
          &ControlPanel::refresh);
  connect(runtime_.get(), &NavigationClient::mapsChanged, this,
          &ControlPanel::refreshMaps);
  connect(maps_, QOverload<int>::of(&QComboBox::activated), this,
          [this](int index) {
            runtime_->selectMap(index - 1);
            refresh();
          });
  connect(start_, &QPushButton::clicked, runtime_.get(),
          &NavigationClient::start);
  connect(stop_, &QPushButton::clicked, runtime_.get(),
          &NavigationClient::stop);
  connect(reset_, &QPushButton::clicked, runtime_.get(),
          &NavigationClient::reset);
  refreshMaps();
  refresh();
}
void ControlPanel::refreshMaps() {
  QSignalBlocker block(maps_);
  maps_->clear();
  maps_->addItem("Select a map…");
  int selected = 0;
  for (const auto &map : runtime_->maps()) {
    maps_->addItem(map.name);
    if (map.name.toStdString() == runtime_->model().selected_map)
      selected = maps_->count() - 1;
  }
  maps_->setCurrentIndex(selected);
  refresh();
}
void ControlPanel::refresh() {
  const auto &model = runtime_->model();
  connect_->setEnabled(runtime_->canConnect());
  maps_->setEnabled(model.selected_map.empty() && maps_->count() > 1);
  const bool map_selected = !model.selected_map.empty();
  start_->setEnabled(map_selected);
  stop_->setEnabled(map_selected);
  reset_->setEnabled(map_selected);
  status_->setText(runtime_->status());
}
} // namespace rosetch_rviz
PLUGINLIB_EXPORT_CLASS(rosetch_rviz::ControlPanel, rviz_common::Panel)
