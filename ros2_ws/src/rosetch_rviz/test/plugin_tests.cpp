#include <gtest/gtest.h>
#include "rosetch_rviz/runtime.hpp"
#include <QApplication>
#include <QLineEdit>
#include <QSpinBox>
#include <QPushButton>
#include <QComboBox>
#include <QLabel>
#include <QTemporaryFile>
#include <pluginlib/class_loader.hpp>
#include <rviz_common/panel.hpp>
#include <rviz_common/tool.hpp>
using namespace rosetch_rviz;
namespace {
class PluginTest : public ::testing::Test {
protected:
  static void SetUpTestSuite() {
    static int argc=1; static char name[]="plugin_tests"; static char *argv[]={name,nullptr};
    qputenv("QT_QPA_PLATFORM","offscreen");
    if(!QApplication::instance())new QApplication(argc,argv);
    qputenv("ROS_DOMAIN_ID","230");
    rclcpp::init(argc,argv);
  }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
};
}
TEST_F(PluginTest, ExportsLoadAndShareOneRuntimeAndEnforceButtonRules) {
  QTemporaryFile config; ASSERT_TRUE(config.open()); config.write(R"({"ros_domain_id":230,"ssh_endpoint":"operator@pi.test"})"); config.flush(); qputenv("ROSETCH_CONFIG",config.fileName().toUtf8());
  pluginlib::ClassLoader<rviz_common::Panel> panels("rviz_common","rviz_common::Panel");
  pluginlib::ClassLoader<rviz_common::Tool> tools("rviz_common","rviz_common::Tool");
  auto panel=panels.createSharedInstance("rosetch_rviz/ControlPanel");
  auto second_panel=panels.createSharedInstance("rosetch_rviz/ControlPanel");
  auto tool=tools.createSharedInstance("rosetch_rviz/DrawingTool");
  auto runtime=Runtime::acquire(); ASSERT_TRUE(runtime->initialization_error.isEmpty()) << runtime->initialization_error.toStdString();
  EXPECT_EQ(runtime.get(),Runtime::acquire().get()); EXPECT_EQ(runtime.use_count(),3);
  auto *host=panel->findChild<QLineEdit *>("piHost"); auto *user=panel->findChild<QLineEdit *>("sshUsername");
  auto *password=panel->findChild<QLineEdit *>("sshPassword"); auto *port=panel->findChild<QSpinBox *>("sshPort");
  ASSERT_NE(host,nullptr); ASSERT_NE(user,nullptr); ASSERT_NE(password,nullptr); ASSERT_NE(port,nullptr);
  EXPECT_EQ(host->text(),"pi.test"); EXPECT_EQ(user->text(),"operator"); EXPECT_EQ(port->value(),22);
  EXPECT_TRUE(password->text().isEmpty()); EXPECT_EQ(password->echoMode(),QLineEdit::Password);
  auto *connect=panel->findChild<QPushButton *>("connectToPi"); ASSERT_NE(connect,nullptr); EXPECT_TRUE(connect->isEnabled());
  user->setText(" "); password->setText("test"); connect->click(); EXPECT_FALSE(runtime->connection->busy);
  password->clear();
  for(auto *widget : {panel.get(),second_panel.get()}) for (auto name : {"startRoute","stopRoute","resetRoute"}) EXPECT_FALSE(widget->findChild<QPushButton *>(name)->isEnabled());
  ASSERT_TRUE(runtime->navigation->selectMap("/maps/plugin-test.yaml"));
  runtime->navigation->startupFinished(false);
  for(auto *widget : {panel.get(),second_panel.get()}) for (auto name : {"startRoute","stopRoute","resetRoute"}) {
    auto *button=widget->findChild<QPushButton *>(name); ASSERT_TRUE(button->isEnabled()); button->click();
  }
  EXPECT_EQ(runtime->route.execution.state,RouteState::Empty); EXPECT_FALSE(runtime->route.ready);
  EXPECT_EQ(panel->findChild<QLabel *>("navigationStatus")->text(),"ERROR: Map failed to load");
  EXPECT_FALSE(connect->isEnabled());
}
TEST_F(PluginTest, InvalidConfigurationPreventsConnection) {
  qputenv("ROSETCH_CONFIG","/nonexistent/rosetch-config.json");
  pluginlib::ClassLoader<rviz_common::Panel> panels("rviz_common","rviz_common::Panel");
  auto panel=panels.createSharedInstance("rosetch_rviz/ControlPanel");
  EXPECT_FALSE(panel->findChild<QPushButton *>("connectToPi")->isEnabled());
  EXPECT_TRUE(panel->findChild<QLabel *>("navigationStatus")->text().startsWith("Initialization error:"));
}
TEST_F(PluginTest, ShutdownDuringMapSelectionPreventsStartup) {
  QTemporaryFile config;
  ASSERT_TRUE(config.open());
  config.write(R"({"ros_domain_id":230})");
  config.flush();
  qputenv("ROSETCH_CONFIG", config.fileName().toUtf8());
  auto runtime = Runtime::acquire();
  ASSERT_TRUE(runtime->initialization_error.isEmpty());
  runtime->connection->reachable = true;
  runtime->connection->maps.push_back({"test", "/maps/test.yaml"});
  bool shutdown_requested = false;
  QObject::connect(runtime->navigation.get(), &NavigationClient::changed, runtime.get(), [&] {
    if (shutdown_requested || !runtime->navigation->startupRequested()) return;
    shutdown_requested = true;
    // Simulate ROS shutdown interrupting selection before SSH startup is queued.
    std::thread signal_thread([runtime] { runtime->shutdown(); });
    signal_thread.join();
  });
  runtime->selectMap(0);
  EXPECT_TRUE(shutdown_requested);
  EXPECT_FALSE(runtime->connection->busy);
  EXPECT_EQ(runtime->status(), "Shutting down");
}
TEST_F(PluginTest, ShutdownRejectsFurtherSshOperations) {
  RobotConnection startup(Config{});
  startup.reachable = true;
  ASSERT_TRUE(startup.shutdown());
  startup.start("/maps/test.yaml", "post-shutdown-session");
  EXPECT_FALSE(startup.busy);
  EXPECT_EQ(startup.status, "Connect to Pi");

  RobotConnection reconnect(Config{});
  ASSERT_TRUE(reconnect.shutdown());
  reconnect.connectRobot("127.0.0.1", "test", 1, QByteArray("test-password"));
  EXPECT_FALSE(reconnect.busy);
  EXPECT_EQ(reconnect.status, "Connect to Pi");
}
TEST_F(PluginTest, StartupNotificationShutdownCleansAdmittedSession) {
  RobotConnection connection(Config{});
  connection.reachable = true;
  bool notified = false, cleanup_confirmed = true;
  QObject::connect(&connection, &RobotConnection::changed, &connection, [&] {
    if (notified) return;
    notified = true;
    cleanup_confirmed = connection.shutdown();
  });
  connection.start("/maps/test.yaml", "admitted-session");
  EXPECT_TRUE(notified);
  // With no SSH connection, cleanup of an admitted session must fail, rather
  // than report success because startup had not yet reached the worker queue.
  EXPECT_FALSE(cleanup_confirmed);
  EXPECT_FALSE(connection.shutdown());
}
TEST_F(PluginTest, ShutdownDisablesMapAndRouteControls) {
  QTemporaryFile config; ASSERT_TRUE(config.open()); config.write(R"({"ros_domain_id":230})"); config.flush(); qputenv("ROSETCH_CONFIG",config.fileName().toUtf8());
  pluginlib::ClassLoader<rviz_common::Panel> panels("rviz_common","rviz_common::Panel");
  auto panel=panels.createSharedInstance("rosetch_rviz/ControlPanel");
  auto runtime=Runtime::acquire(); ASSERT_TRUE(runtime->initialization_error.isEmpty());
  ASSERT_TRUE(runtime->navigation->selectMap("/maps/plugin-test.yaml"));
  for (auto name : {"startRoute","stopRoute","resetRoute"}) EXPECT_TRUE(panel->findChild<QPushButton *>(name)->isEnabled());
  runtime->shutdown();
  for (auto name : {"connectToPi","startRoute","stopRoute","resetRoute"}) EXPECT_FALSE(panel->findChild<QPushButton *>(name)->isEnabled());
  EXPECT_FALSE(panel->findChild<QComboBox *>("savedMap")->isEnabled());
  EXPECT_EQ(panel->findChild<QLabel *>("navigationStatus")->text(),"Shutting down");
}
TEST_F(PluginTest, RosPreShutdownSynchronizesWithAnotherShutdownRequest) {
  QTemporaryFile config; ASSERT_TRUE(config.open()); config.write(R"({"ros_domain_id":230})"); config.flush(); qputenv("ROSETCH_CONFIG",config.fileName().toUtf8());
  auto runtime=Runtime::acquire(); ASSERT_TRUE(runtime->initialization_error.isEmpty());
  std::thread other([runtime] { runtime->shutdown(); });
  rclcpp::shutdown();
  other.join();
  EXPECT_FALSE(runtime->canConnect()); EXPECT_EQ(runtime->status(),"Shutting down");
  runtime->shutdown();
}
