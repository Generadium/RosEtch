#include "rosetch_rviz/control_panel.hpp"
#include "rosetch_rviz/navigation_client.hpp"
#include <QComboBox>
#include <QFormLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSpinBox>
#include <QToolButton>
#include <QVBoxLayout>
#include <pluginlib/class_list_macros.hpp>

namespace rosetch_rviz {
ControlPanel::ControlPanel(QWidget *parent) : rviz_common::Panel(parent) {
  auto *layout=new QVBoxLayout(this);
  auto *form=new QFormLayout;
  host_=new QLineEdit; host_->setObjectName("pi_host");
  username_=new QLineEdit; username_->setObjectName("pi_user");
  port_=new QSpinBox; port_->setObjectName("pi_port"); port_->setRange(1,65535); port_->setValue(22);
  password_=new QLineEdit; password_->setObjectName("pi_password"); password_->setEchoMode(QLineEdit::Password);
  form->addRow("Pi IP or hostname",host_); form->addRow("Username",username_);
  form->addRow("SSH port",port_); form->addRow("Password",password_);
  layout->addLayout(form);
  connect_button_=new QPushButton("Connect to Pi"); connect_button_->setObjectName("connect");
  connect_button_->setEnabled(false); layout->addWidget(connect_button_);
  connection_=new QLabel; connection_->setWordWrap(true); connection_->setTextFormat(Qt::PlainText);
  layout->addWidget(connection_);
  layout->addWidget(new QLabel("Saved map"));
  maps_=new QComboBox; maps_->setObjectName("maps"); maps_->addItem("Connect to discover maps");
  maps_->setEnabled(false); layout->addWidget(maps_);
  auto *buttons=new QHBoxLayout;
  start_=new QPushButton("Start"); stop_=new QPushButton("Stop"); reset_=new QPushButton("Reset");
  start_->setObjectName("start"); stop_->setObjectName("stop"); reset_->setObjectName("reset");
  start_->setStyleSheet("QPushButton:enabled { background-color: #21783b; color: white; }");
  stop_->setStyleSheet("QPushButton:enabled { background-color: #b52a31; color: white; }");
  reset_->setStyleSheet("QPushButton:enabled { background-color: #656565; color: white; }");
  for (auto *button:{start_,stop_,reset_}) {button->setEnabled(false); buttons->addWidget(button);}
  layout->addLayout(buttons);
  status_=new QLabel("Loading RosEtch"); status_->setObjectName("status");
  status_->setWordWrap(true); status_->setTextFormat(Qt::PlainText); layout->addWidget(status_);
  auto *instructions=new QLabel("Select a map, use 2D Pose Estimate, then select Draw Route and drag with the left button. Reset clears a resolved route.");
  instructions->setWordWrap(true); layout->addWidget(instructions);
  auto *details=new QToolButton; details->setText("Map verification details"); details->setCheckable(true);
  layout->addWidget(details);
  diagnostic_=new QPlainTextEdit; diagnostic_->setReadOnly(true); diagnostic_->setVisible(false);
  diagnostic_->setMaximumHeight(260); layout->addWidget(diagnostic_);
  connect(details,&QToolButton::toggled,diagnostic_,&QWidget::setVisible);
  layout->addStretch();
}
void ControlPanel::onInitialize() {
  try {runtime_=NavigationClient::acquire();}
  catch (const std::exception &error) {status_->setText(QString::fromUtf8(error.what())); return;}
  const auto &configuration=runtime_->settings();
  const auto parts=configuration.endpoint.split('@');
  host_->setText(parts.back());
  if (parts.size()>1) username_->setText(parts.front());
  port_->setValue(configuration.ssh_port);
  connect(connect_button_,&QPushButton::clicked,this,[this] {
    Credentials credentials;
    credentials.host=host_->text().trimmed(); credentials.user=username_->text().trimmed();
    credentials.port=port_->value(); credentials.password=password_->text();
    if (credentials.host.isEmpty() || credentials.user.isEmpty() || credentials.password.isEmpty()) {
      status_->setText("Enter a host, username and password"); return;
    }
    password_->clear();
    runtime_->connectToRobot(std::move(credentials)); refresh();
  });
  connect(maps_,QOverload<int>::of(&QComboBox::activated),this,[this](int index) {
    if (index>0) runtime_->selectMap(maps_->itemData(index).toInt());
  });
  connect(start_,&QPushButton::clicked,runtime_.get(),&NavigationClient::start);
  connect(stop_,&QPushButton::clicked,runtime_.get(),&NavigationClient::stop);
  connect(reset_,&QPushButton::clicked,runtime_.get(),&NavigationClient::reset);
  connect(runtime_.get(),&NavigationClient::changed,this,&ControlPanel::refresh);
  connect(runtime_.get(),&NavigationClient::mapsChanged,this,&ControlPanel::rebuildMaps);
  rebuildMaps();
}
void ControlPanel::rebuildMaps() {
  QSignalBlocker guard(maps_); maps_->clear(); maps_->addItem("Select a saved map");
  int selected=0,index=0;
  for (const auto &map:runtime_->maps()) {
    maps_->addItem(map.name,index++);
    if (map.name==runtime_->selectedMap()) selected=maps_->count()-1;
  }
  maps_->setCurrentIndex(selected); refresh();
}
void ControlPanel::refresh() {
  if (!runtime_) return;
  connect_button_->setEnabled(runtime_->canConnect());
  maps_->setEnabled(runtime_->canSelect() && !runtime_->maps().empty());
  if (runtime_->selected()) {
    const QSignalBlocker block(maps_);
    const int index=maps_->findText(runtime_->selectedMap()); if (index>=0) maps_->setCurrentIndex(index);
  }
  for (auto *button:{start_,stop_,reset_}) button->setEnabled(runtime_->selected());
  connection_->setText(runtime_->connectionStatus()); status_->setText(runtime_->status());
  const QString detail=runtime_->diagnostic();
  if (diagnostic_->toPlainText()!=detail) diagnostic_->setPlainText(detail);
}
}
PLUGINLIB_EXPORT_CLASS(rosetch_rviz::ControlPanel,rviz_common::Panel)
