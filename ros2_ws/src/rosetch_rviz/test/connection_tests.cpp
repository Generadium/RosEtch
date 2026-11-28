#include "rosetch_rviz/robot_connection.hpp"
#include "fake_ssh_worker.hpp"
#include <QCoreApplication>
#include <QElapsedTimer>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QTemporaryDir>
#include <QThread>
#include <functional>
#include <gtest/gtest.h>

namespace rosetch_rviz {
namespace {
QCoreApplication *application() {
  static int argc = 1;
  static char name[] = "connection_tests";
  static char *argv[] = {name, nullptr};
  static QCoreApplication app(argc, argv);
  return &app;
}
bool waitFor(const std::function<bool()> &predicate) {
  QElapsedTimer timer;
  timer.start();
  while (!predicate() && timer.elapsed() < 3000) {
    application()->processEvents();
    QThread::msleep(1);
  }
  return predicate();
}
void write(const QString &path, const QByteArray &contents) {
  QFile file(path);
  ASSERT_TRUE(file.open(QIODevice::WriteOnly));
  ASSERT_EQ(file.write(contents), contents.size());
}
class ConnectionTest : public testing::Test {
protected:
  QTemporaryDir temporary;
  QByteArray old_path, old_config, old_domain;
  void SetUp() override {
    application();
    old_path = qgetenv("PATH");
    old_config = qgetenv("ROSETCH_CONFIG");
    old_domain = qgetenv("ROS_DOMAIN_ID");
    qputenv("PATH", temporary.path().toUtf8() + ":" + old_path);
    qputenv("ROSETCH_CONFIG", (temporary.path() + "/deployment.json").toUtf8());
    qputenv("ROS_DOMAIN_ID", "7");
    qputenv("ROSETCH_TEST_LOG",
            (temporary.path() + "/commands.jsonl").toUtf8());
    write(temporary.path() + "/deployment.json",
          R"({"ssh_endpoint":"ubuntu@robot", "ros_domain_id":7, "remote_environment":{"HOST":"robot_test","MASTER":"master_test","DEPTH_CAMERA_TYPE":"ascamera","MACHINE_TYPE":"MentorPi_Mecanum"}})");
    write(temporary.path() + "/ssh", R"PY(#!/usr/bin/python3
import json, os, sys
with open(os.environ['ROSETCH_TEST_LOG'], 'a') as stream:
    stream.write(json.dumps(sys.argv[1:]) + '\n')
command = sys.argv[-1]
if 'python3 -c' in command:
    print('ROSETCH_MAPS=[{"name":"room","yaml_path":"/maps/room.yaml"}]')
if os.environ.get('ROSETCH_TEST_SSH_FAIL'):
    print('mock SSH failure', file=sys.stderr)
    sys.exit(255)
)PY");
    ASSERT_TRUE(QFile::setPermissions(temporary.path() + "/ssh",
                                      QFile::ReadOwner | QFile::WriteOwner |
                                          QFile::ExeOwner));
  }
  void TearDown() override {
    qputenv("PATH", old_path);
    qputenv("ROSETCH_CONFIG", old_config);
    qputenv("ROS_DOMAIN_ID", old_domain);
    qunsetenv("ROSETCH_TEST_SSH_FAIL");
    qunsetenv("ROSETCH_TEST_AUTH_FAIL");
    qunsetenv("ROSETCH_TEST_CLEANUP_FAIL");
    qunsetenv("ROSETCH_TEST_LOG");
  }
};
TEST_F(ConnectionTest, ConfigurationRequiresMatchingDomainAndSafeEndpoint) {
  auto config = Deployment::load();
  EXPECT_EQ(config.host, "ubuntu@robot");
  EXPECT_EQ(config.container, "MentorPi");
  qputenv("ROS_DOMAIN_ID", "8");
  EXPECT_THROW(Deployment::load(), std::runtime_error);
  qputenv("ROS_DOMAIN_ID", "7");
  write(temporary.path() + "/deployment.json",
        R"({"ssh_endpoint":"-oProxyCommand=bad", "ros_domain_id":7})");
  EXPECT_THROW(Deployment::load(), std::runtime_error);
}
TEST_F(ConnectionTest, MissingOrMalformedConfigurationFailsBeforeSSH) {
  qunsetenv("ROSETCH_CONFIG");
  EXPECT_THROW(Deployment::load(), std::runtime_error);
  qputenv("ROSETCH_CONFIG", (temporary.path() + "/deployment.json").toUtf8());
  write(temporary.path() + "/deployment.json", "{");
  EXPECT_THROW(Deployment::load(), std::runtime_error);
}
TEST_F(ConnectionTest, AmclUpdateServiceDefaultsToPoseNamespaceAndCanBeOverridden) {
  write(temporary.path() + "/deployment.json",
        R"({"ros_domain_id":7,"amcl_pose_topic":"/robot/amcl_pose"})");
  EXPECT_EQ(Deployment::load().amcl_update_service, "/robot/request_nomotion_update");
  write(temporary.path() + "/deployment.json",
        R"({"ros_domain_id":7,"amcl_pose_topic":"/robot/amcl_pose","amcl_update_service":"/custom/update"})");
  EXPECT_EQ(Deployment::load().amcl_update_service, "/custom/update");
  write(temporary.path() + "/deployment.json",
        R"({"ros_domain_id":7,"amcl_update_service":"relative/update"})");
  EXPECT_THROW(Deployment::load(), std::runtime_error);
}
TEST_F(ConnectionTest,
       StartsContainerThenDiscoversAndLaunchesDetachedUsingSelectedBasename) {
  RobotConnection connection(Deployment::load(), nullptr, new FakeSshWorker);
  bool discovered = false, started = false, launch_ok = false;
  QObject::connect(&connection, &RobotConnection::mapsChanged,
                   [&] { discovered = !connection.maps().empty(); });
  QObject::connect(&connection, &RobotConnection::startupFinished,
                   [&](bool ok) {
                     started = true;
                     launch_ok = ok;
                   });
  connection.connectToRobot("robot", 22, "ubuntu", "test");
  ASSERT_TRUE(waitFor([&] { return discovered; }));
  ASSERT_EQ(connection.maps().size(), 1U);
  EXPECT_EQ(connection.maps()[0].name, "room");
  connection.startNavigation(connection.maps()[0]);
  ASSERT_TRUE(waitFor([&] { return started; }));
  EXPECT_TRUE(launch_ok);
  QFile file(temporary.path() + "/commands.jsonl");
  ASSERT_TRUE(file.open(QIODevice::ReadOnly));
  auto lines = file.readAll().trimmed().split('\n');
  ASSERT_EQ(lines.size(), 3);
  auto container = QJsonDocument::fromJson(lines[0]).array().last().toString();
  EXPECT_TRUE(container.contains("inspect --format"));
  EXPECT_TRUE(container.contains("'docker' start 'MentorPi'"));
  auto discovery = QJsonDocument::fromJson(lines[1]).array().last().toString();
  EXPECT_TRUE(discovery.contains("source"));
  EXPECT_TRUE(discovery.contains("need_compile=False"));
  EXPECT_TRUE(discovery.contains("python3 -c"));
  auto launch = QJsonDocument::fromJson(lines[2]).array().last().toString();
  EXPECT_TRUE(launch.contains("'docker' 'exec' -d --env 'ROSETCH_SESSION_ID="));
  EXPECT_TRUE(launch.contains("export HOST="));
  EXPECT_TRUE(launch.contains("robot_test"));
  EXPECT_TRUE(launch.contains("export MASTER="));
  EXPECT_TRUE(launch.contains("master_test"));
  EXPECT_TRUE(launch.contains("export DEPTH_CAMERA_TYPE="));
  EXPECT_TRUE(launch.contains("ascamera"));
  EXPECT_TRUE(launch.contains("export MACHINE_TYPE="));
  EXPECT_TRUE(launch.contains("MentorPi_Mecanum"));
  EXPECT_TRUE(launch.contains("map:=room"));
  EXPECT_TRUE(
      launch.contains("exec ros2 launch navigation navigation.launch.py"));
  EXPECT_FALSE(launch.contains("use_teb"));
  EXPECT_FALSE(launch.contains("load_map"));
  EXPECT_TRUE(connection.shutdownNavigation());
  EXPECT_TRUE(connection.shutdownNavigation());
  file.close();
  ASSERT_TRUE(file.open(QIODevice::ReadOnly));
  lines = file.readAll().trimmed().split('\n');
  ASSERT_EQ(lines.size(), 4);
  const auto cleanup = QJsonDocument::fromJson(lines.back()).array().last().toString();
  const auto session = QRegularExpression(
      "[0-9a-f]{8}-(?:[0-9a-f]{4}-){3}[0-9a-f]{12}").match(launch).captured();
  EXPECT_FALSE(session.isEmpty());
  EXPECT_TRUE(cleanup.contains(session));
  EXPECT_TRUE(cleanup.contains("ROSETCH_STOPPED="));
  EXPECT_FALSE(cleanup.contains(" -d "));
  EXPECT_FALSE(cleanup.contains("pkill"));
  EXPECT_FALSE(cleanup.contains("docker stop"));
}
TEST_F(ConnectionTest, DestructionCleansUpAQueuedStartBeforeDisconnecting) {
  {
    RobotConnection connection(Deployment::load(), nullptr, new FakeSshWorker);
    connection.connectToRobot("robot", 22, "ubuntu", "test");
    ASSERT_TRUE(waitFor([&] { return !connection.maps().empty(); }));
    connection.startNavigation(connection.maps().front());
    // Do not process the startup completion on the GUI thread before closing.
  }
  QFile file(temporary.path() + "/commands.jsonl");
  ASSERT_TRUE(file.open(QIODevice::ReadOnly));
  const auto lines = file.readAll().trimmed().split('\n');
  ASSERT_EQ(lines.size(), 4);
  EXPECT_TRUE(QJsonDocument::fromJson(lines[2]).array().last().toString().contains("map:=room"));
  EXPECT_TRUE(QJsonDocument::fromJson(lines[3]).array().last().toString().contains("ROSETCH_STOPPED="));
}
TEST_F(ConnectionTest, ClosingWithoutStartingNavigationDoesNotStopOtherProcesses) {
  {
    RobotConnection connection(Deployment::load(), nullptr, new FakeSshWorker);
    connection.connectToRobot("robot", 22, "ubuntu", "test");
    ASSERT_TRUE(waitFor([&] { return !connection.maps().empty(); }));
  }
  QFile file(temporary.path() + "/commands.jsonl");
  ASSERT_TRUE(file.open(QIODevice::ReadOnly));
  const auto contents = file.readAll();
  EXPECT_EQ(contents.trimmed().split('\n').size(), 2);
  EXPECT_FALSE(contents.contains("ROSETCH_STOPPED="));
}
TEST_F(ConnectionTest, FailedCleanupIsReportedAndNotRepeatedDuringDestruction) {
  RobotConnection connection(Deployment::load(), nullptr, new FakeSshWorker);
  connection.connectToRobot("robot", 22, "ubuntu", "test");
  ASSERT_TRUE(waitFor([&] { return !connection.maps().empty(); }));
  connection.startNavigation(connection.maps().front());
  qputenv("ROSETCH_TEST_CLEANUP_FAIL", "1");
  EXPECT_FALSE(connection.shutdownNavigation());
  EXPECT_FALSE(connection.shutdownNavigation());
  QFile file(temporary.path() + "/commands.jsonl");
  ASSERT_TRUE(file.open(QIODevice::ReadOnly));
  EXPECT_EQ(file.readAll().trimmed().split('\n').size(), 4);
}
TEST_F(ConnectionTest, SSHFailurePreventsDiscoveryAndReportsFailure) {
  qputenv("ROSETCH_TEST_SSH_FAIL", "1");
  RobotConnection connection(Deployment::load(), nullptr, new FakeSshWorker);
  QString status;
  QObject::connect(&connection, &RobotConnection::statusChanged,
                   [&](const QString &s) { status = s; });
  connection.connectToRobot("robot", 22, "ubuntu", "test");
  ASSERT_TRUE(
      waitFor([&] { return status.startsWith("SSH operation failed:"); }));
  EXPECT_TRUE(connection.maps().empty());
}
TEST_F(ConnectionTest, AuthenticationFailureDoesNotRunRemoteCommands) {
  qputenv("ROSETCH_TEST_AUTH_FAIL", "1");
  RobotConnection connection(Deployment::load(), nullptr, new FakeSshWorker);
  QString status;
  QObject::connect(&connection, &RobotConnection::statusChanged,
                   [&](const QString &s) { status = s; });
  EXPECT_FALSE(QFile::exists(temporary.path() + "/commands.jsonl"));
  connection.connectToRobot("robot", 22, "ubuntu", "wrong");
  ASSERT_TRUE(waitFor([&] { return status.contains("authentication failed"); }));
  EXPECT_FALSE(QFile::exists(temporary.path() + "/commands.jsonl"));
  EXPECT_TRUE(connection.maps().empty());
}
TEST_F(ConnectionTest, UnreachableHostReportsFailure) {
  RobotConnection connection(Deployment::load());
  QString status;
  QObject::connect(&connection, &RobotConnection::statusChanged,
                   [&](const QString &s) { status = s; });
  connection.connectToRobot("127.0.0.1", 1, "ubuntu", "unused");
  ASSERT_TRUE(waitFor([&] { return status.startsWith("SSH connection failed:"); }));
  EXPECT_TRUE(connection.maps().empty());
}
TEST_F(ConnectionTest, ShellQuotePreservesMetacharactersAsLiteralData) {
  EXPECT_EQ(RobotConnection::quote("a'b $HOME;$(x)"), "'a'\"'\"'b $HOME;$(x)'");
}
} // namespace
} // namespace rosetch_rviz
