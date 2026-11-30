#include "rosetch_rviz/robot_connection.hpp"
#include "fake_transport.hpp"
#include <QCoreApplication>
#include <QElapsedTimer>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QProcess>
#include <QTemporaryDir>
#include <gtest/gtest.h>
#include <functional>

using namespace rosetch_rviz;
namespace {
QCoreApplication &application() {
  static int argc=1; static char name[]="remote_tests"; static char *argv[]={name,nullptr};
  static QCoreApplication app(argc,argv); return app;
}
bool pump(const std::function<bool()> &condition) {
  QElapsedTimer timer; timer.start();
  while (!condition() && timer.elapsed()<3000) {application().processEvents(); QThread::msleep(1);}
  return condition();
}
void write(const QString &file,const QByteArray &contents) {
  QFile output(file); ASSERT_TRUE(output.open(QIODevice::WriteOnly)); ASSERT_EQ(output.write(contents),contents.size());
}
Credentials login() {
  Credentials c; c.host=" pi "; c.user=" operator "; c.password="test-only"; c.port=2222; return c;
}
class Remote : public testing::Test {
protected:
  QTemporaryDir temporary;
  QByteArray old_domain;
  QString config;
  std::shared_ptr<TransportTrace> trace=std::make_shared<TransportTrace>();
  void SetUp() override {
    application(); old_domain=qgetenv("ROS_DOMAIN_ID"); qputenv("ROS_DOMAIN_ID","0");
    config=temporary.filePath("deployment.json"); write(config,"{}");
  }
  void TearDown() override {
    if (old_domain.isNull()) qunsetenv("ROS_DOMAIN_ID"); else qputenv("ROS_DOMAIN_ID",old_domain);
  }
  Deployment settings() {return Deployment::load(config);}
};
TEST_F(Remote, DefaultsAndOptionalAmclServiceNamespace) {
  auto d=settings(); EXPECT_TRUE(d.endpoint.isEmpty()); EXPECT_EQ(d.ssh_port,22); EXPECT_EQ(d.domain,0);
  EXPECT_EQ(d.container,"MentorPi"); EXPECT_EQ(d.setup.size(),2); EXPECT_FALSE(d.compiled);
  write(config,R"({"amcl_pose_topic":"/robot/amcl_pose","ssh_identity_file":"/ignored/key","stop_in_container":17,"future_setting":true})");
  d=settings(); EXPECT_EQ(d.update_service,"/robot/request_nomotion_update"); EXPECT_EQ(d.identity_file,"/ignored/key");
}
TEST_F(Remote, ConfigurationRejectsIncorrectTypesAndRanges) {
  const std::vector<QByteArray> invalid{
    "[]","{",R"({"need_compile":1})",R"({"ssh_port":0})",R"({"ssh_port":65536})",
    R"({"ssh_port":22.2})",R"({"ros_domain_id":233})",R"({"ros_domain_id":1})",
    R"({"container_exec":[]})",R"({"container_control":[1]})",R"({"setup_files":[""]})",
    R"({"ssh_endpoint":""})",R"({"map_topic":"map"})",R"({"map_frame":""})",
    R"({"lifecycle_services":["/a","/b"]})",R"({"lifecycle_services":["/a","b","/c"]})",
    R"({"remote_environment":{"PATH":"/tmp"}})",R"({"remote_environment":{"HOST":true}})",
    R"({"remote_environment":[]})",R"({"ssh_identity_file":false})"};
  for (const auto &json:invalid) {write(config,json); EXPECT_THROW(settings(),std::runtime_error)<<json.constData();}
  write(config,"{}"); qputenv("ROS_DOMAIN_ID","invalid"); EXPECT_THROW(settings(),std::runtime_error);
  qunsetenv("ROS_DOMAIN_ID"); EXPECT_EQ(settings().domain,0);
}
TEST_F(Remote, AuthenticationThenContainerThenDiscoveryIsAsynchronous) {
  RobotConnection robot(settings(),new FakeTransport(trace));
  robot.connectToRobot(login()); EXPECT_FALSE(robot.idle());
  ASSERT_TRUE(pump([&]{return !robot.maps().empty();}));
  EXPECT_TRUE(robot.connected()); EXPECT_TRUE(robot.idle());
  const auto commands=trace->recorded(); ASSERT_EQ(commands.size(),2);
  EXPECT_TRUE(commands[0].contains("inspect --format")); EXPECT_TRUE(commands[1].contains("ROSETCH_MAPS="));
  {const std::lock_guard<std::mutex> lock(trace->mutex);
    EXPECT_EQ(trace->host,"pi"); EXPECT_EQ(trace->user,"operator"); EXPECT_EQ(trace->port,2222);}
  robot.connectToRobot(login()); EXPECT_TRUE(robot.maps().empty());
  ASSERT_TRUE(pump([&]{return !robot.maps().empty();}));
}
TEST_F(Remote, AuthenticationAndCommandFailureKeepMapsEmptyAndPermitReconnect) {
  trace->auth_ok=false;
  RobotConnection robot(settings(),new FakeTransport(trace)); robot.connectToRobot(login());
  ASSERT_TRUE(pump([&]{return robot.idle();})); EXPECT_TRUE(trace->recorded().empty()); EXPECT_FALSE(robot.connected());
  trace->auth_ok=true; trace->fail_operation=1; robot.connectToRobot(login());
  ASSERT_TRUE(pump([&]{return robot.idle();})); EXPECT_TRUE(robot.maps().empty()); EXPECT_FALSE(robot.connected());
}
TEST_F(Remote, BlankCredentialsAndInvalidPortNeverAuthenticate) {
  RobotConnection robot(settings(),new FakeTransport(trace));
  for (int field=0;field<4;++field) {
    auto c=login();
    if (field==0) c.host=" ";
    if (field==1) c.user=" ";
    if (field==2) c.password.clear();
    if (field==3) c.port=0;
    robot.connectToRobot(std::move(c)); EXPECT_TRUE(robot.idle());
  }
  EXPECT_TRUE(trace->recorded().empty());
}
TEST_F(Remote, LaunchTagsSetupShellAndCleanupWaitsBehindQueuedLaunchOnce) {
  {
    RobotConnection robot(settings(),new FakeTransport(trace)); robot.connectToRobot(login());
    ASSERT_TRUE(pump([&]{return !robot.maps().empty();}));
    ASSERT_TRUE(robot.launch(robot.maps().front()));
    EXPECT_FALSE(robot.launch(robot.maps().front()));
    EXPECT_TRUE(robot.stopSession()); EXPECT_TRUE(robot.stopSession());
  }
  const auto commands=trace->recorded(); ASSERT_EQ(commands.size(),4);
  EXPECT_TRUE(commands[2].contains(" -d --env 'ROSETCH_SESSION_ID="));
  EXPECT_TRUE(commands[2].contains("'map:=lab'")); EXPECT_TRUE(commands[2].contains("</dev/null >/tmp/rosetch_navigation.log 2>&1"));
  EXPECT_FALSE(commands[2].contains("use_teb")); EXPECT_TRUE(commands[3].contains("ROSETCH_STOPPED="));
  EXPECT_FALSE(commands[3].contains("docker stop"));
}
TEST_F(Remote, IncompleteOrPrefixedCleanupConfirmationAndNonzeroExitFail) {
  for (int mode=1;mode<=3;++mode) {
    auto record=std::make_shared<TransportTrace>(); record->cleanup_reply=mode;
    RobotConnection robot(settings(),new FakeTransport(record)); robot.connectToRobot(login());
    ASSERT_TRUE(pump([&]{return !robot.maps().empty();})); ASSERT_TRUE(robot.launch(robot.maps().front()));
    EXPECT_FALSE(robot.stopSession()); EXPECT_FALSE(robot.stopSession()); EXPECT_EQ(record->command_count,4);
  }
}
TEST_F(Remote, WithoutNavigationShutdownDoesNotRunAStopCommand) {
  {RobotConnection robot(settings(),new FakeTransport(trace)); robot.connectToRobot(login());
    ASSERT_TRUE(pump([&]{return !robot.maps().empty();}));}
  EXPECT_EQ(trace->recorded().size(),2);
}
TEST_F(Remote, RealSshWorkerReportsConnectionRefusalWithoutHangingGui) {
  RobotConnection robot(settings()); auto c=login(); c.host="127.0.0.1"; c.port=1;
  robot.connectToRobot(std::move(c)); ASSERT_TRUE(pump([&]{return robot.idle();}));
  EXPECT_FALSE(robot.connected()); EXPECT_TRUE(robot.detail().contains("SSH connection failed"));
}
TEST_F(Remote, ShellArgumentsAreQuotedAsLiteralData) {
  const QString literal="lab' $HOME;$(touch /tmp/never)";
  EXPECT_EQ(RobotConnection::shellQuote(literal),"'lab'\"'\"' $HOME;$(touch /tmp/never)'");
  QProcess shell;
  shell.start("/bin/bash",{"-c","printf '%s' "+RobotConnection::shellQuote(literal)});
  ASSERT_TRUE(shell.waitForFinished(3000));
  EXPECT_EQ(QString::fromUtf8(shell.readAllStandardOutput()),literal);
}
TEST_F(Remote, ActualInspectShellStartsOnlyStoppedContainerAndChecksFailures) {
  const QString script=temporary.filePath("docker mock.py"),state=temporary.filePath("state"),log=temporary.filePath("calls");
  write(script,R"PY(import pathlib, sys
state, log, mode = sys.argv[1:4]
verb = sys.argv[4]
with open(log, 'a') as stream: stream.write(verb + '\n')
if mode in ('missing', 'denied') or (mode == 'start_failed' and verb == 'start'):
    print(mode, file=sys.stderr); sys.exit(1)
if verb == 'inspect':
    print('unknown' if mode == 'unknown' else pathlib.Path(state).read_text())
elif verb == 'start' and mode != 'stays_stopped':
    pathlib.Path(state).write_text('true')
)PY");
  for (const QString mode:{"running","stopped","missing","denied","unknown","start_failed","stays_stopped"}) {
    write(state,mode=="running"?"true":"false"); write(log,{});
    auto d=settings(); d.control=QStringList{"python3",script,state,log,mode};
    RobotConnection robot(d,new FakeTransport(trace)); QProcess shell;
    shell.start("/bin/bash",{"-c",robot.inspectCommand()}); ASSERT_TRUE(shell.waitForFinished(3000));
    EXPECT_EQ(shell.exitCode()==0,mode=="running" || mode=="stopped")<<mode.toStdString();
    QFile calls(log); ASSERT_TRUE(calls.open(QIODevice::ReadOnly)); const auto actual=calls.readAll();
    if (mode=="running") {EXPECT_EQ(actual,"inspect\ninspect\n");}
    if (mode=="stopped") {EXPECT_EQ(actual,"inspect\nstart\ninspect\n");}
  }
}
}
