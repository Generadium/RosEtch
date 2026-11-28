#include "rosetch_rviz/robot_connection.hpp"
#include "rosetch_rviz/ssh_worker.hpp"

#include <QFile>
#include <QDebug>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonParseError>
#include <QRegularExpression>
#include <QUuid>
#include <stdexcept>
#include <utility>

namespace rosetch_rviz {
namespace {
QStringList strings(const QJsonValue &v, const QStringList &fallback) {
  if (v.isUndefined())
    return fallback;
  if (!v.isArray() || v.toArray().isEmpty())
    throw std::runtime_error(
        "Expected a nonempty string array in deployment configuration.");
  QStringList values;
  for (const auto &item : v.toArray()) {
    if (!item.isString() || item.toString().isEmpty())
      throw std::runtime_error("Invalid deployment string array.");
    values.append(item.toString());
  }
  return values;
}
QString string(const QJsonObject &o, const char *key, const QString &fallback) {
  if (!o.contains(key))
    return fallback;
  if (!o[key].isString() || o[key].toString().isEmpty())
    throw std::runtime_error("Invalid deployment string.");
  return o[key].toString();
}
bool boolean(const QJsonObject &o, const char *key, bool fallback) {
  if (!o.contains(key))
    return fallback;
  if (!o[key].isBool())
    throw std::runtime_error(
        "Expected a JSON boolean in deployment configuration.");
  return o[key].toBool();
}
int integer(const QJsonObject &o, const char *key, int fallback) {
  if (!o.contains(key))
    return fallback;
  if (!o[key].isDouble() || o[key].toDouble() != o[key].toInt(-1))
    throw std::runtime_error(
        "Expected a JSON integer in deployment configuration.");
  return o[key].toInt();
}
} // namespace

Deployment Deployment::load() {
  const QString path = qEnvironmentVariable("ROSETCH_CONFIG");
  if (path.isEmpty())
    throw std::runtime_error("Set ROSETCH_CONFIG to your workstation "
                             "deployment JSON file, then reload RViz.");
  QFile file(path);
  if (!file.open(QIODevice::ReadOnly))
    throw std::runtime_error("Cannot open ROSETCH_CONFIG.");
  QJsonParseError error;
  const auto doc = QJsonDocument::fromJson(file.readAll(), &error);
  if (error.error != QJsonParseError::NoError || !doc.isObject())
    throw std::runtime_error("Invalid deployment JSON.");
  const auto o = doc.object();
  Deployment d;
  d.host = string(o, "ssh_endpoint", "");
  // Endpoint is an SSH target, never an SSH option or an arbitrary shell
  // command.
  if (!d.host.isEmpty() && !QRegularExpression("^(?:[A-Za-z0-9_.-]+@)?[A-Za-z0-9][A-Za-z0-9_.:-]*$")
           .match(d.host)
           .hasMatch())
    throw std::runtime_error(
        "Set a valid ssh_endpoint (user@host or SSH config alias).");
  d.port = integer(o, "ssh_port", 22);
  d.identity_file = o.value("ssh_identity_file").toString();
  d.container_exec = strings(o.value("container_exec"), d.container_exec);
  d.container_control = strings(o.value("container_control"), d.container_control);
  d.container = string(o, "container", d.container);
  d.setup_files = strings(o.value("setup_files"), d.setup_files);
  d.need_compile = boolean(o, "need_compile", false);
  d.ros_domain = integer(o, "ros_domain_id", 0);
  if (o.contains("remote_environment")) {
    if (!o["remote_environment"].isObject())
      throw std::runtime_error("remote_environment must be an object.");
    d.remote_environment = o["remote_environment"].toObject();
    const QStringList allowed{"HOST", "MASTER", "DEPTH_CAMERA_TYPE", "MACHINE_TYPE", "ROS_LOCALHOST_ONLY",
                              "ROS_DISCOVERY_SERVER",
                              "RMW_IMPLEMENTATION",
                              "CYCLONEDDS_URI",
                              "FASTRTPS_DEFAULT_PROFILES_FILE",
                              "ROS_AUTOMATIC_DISCOVERY_RANGE",
                              "ROS_STATIC_PEERS"};
    for (auto it = d.remote_environment.begin();
         it != d.remote_environment.end(); ++it)
      if (!allowed.contains(it.key()) || !it.value().isString())
        throw std::runtime_error("remote_environment must contain supported "
                                 "setting names and string values.");
  }
  bool domain_ok = true;
  const auto domain_env = qEnvironmentVariable("ROS_DOMAIN_ID", "0");
  const int domain = domain_env.toInt(&domain_ok);
  if (!domain_ok || domain != d.ros_domain || d.ros_domain < 0 ||
      d.ros_domain > 232 || d.port < 1 || d.port > 65535)
    throw std::runtime_error("Check ssh_port and ROS_DOMAIN_ID; the "
                             "workstation and deployment domains must match.");
  d.map_frame = string(o, "map_frame", d.map_frame);
  d.base_frame = string(o, "base_frame", d.base_frame);
  d.map_topic = string(o, "map_topic", d.map_topic);
  d.marker_topic = string(o, "marker_topic", d.marker_topic);
  d.amcl_topic = string(o, "amcl_pose_topic", d.amcl_topic);
  d.initial_pose_topic = string(o, "initial_pose_topic", d.initial_pose_topic);
  d.amcl_update_service = string(
      o, "amcl_update_service",
      d.amcl_topic.left(d.amcl_topic.lastIndexOf('/')) + "/request_nomotion_update");
  d.action = string(o, "navigation_action", d.action);
  d.map_parameters = string(o, "map_parameters_service", d.map_parameters);
  d.lifecycle_services =
      strings(o.value("lifecycle_services"), d.lifecycle_services);
  if (d.lifecycle_services.size() != 3)
    throw std::runtime_error(
        "lifecycle_services must list BT Navigator, AMCL, then map server.");
  d.tf_topic = string(o, "tf_topic", d.tf_topic);
  d.tf_static_topic = string(o, "tf_static_topic", d.tf_static_topic);
  QStringList names{d.map_topic,          d.marker_topic,   d.amcl_topic,
                    d.initial_pose_topic, d.action,         d.map_parameters,
                    d.tf_topic,           d.tf_static_topic, d.amcl_update_service};
  names.append(d.lifecycle_services);
  for (const auto &name : names)
    if (!name.startsWith('/'))
      throw std::runtime_error(
          "ROS interface names must be fully resolved absolute names.");
  return d;
}

RobotConnection::RobotConnection(Deployment deployment, QObject *parent, SshWorker *worker)
    : QObject(parent), deployment_(std::move(deployment)), worker_(worker ? worker : new SshWorker) {
  worker_->moveToThread(&thread_);
  connect(&thread_, &QThread::finished, worker_, &QObject::deleteLater);
  connect(worker_, &SshWorker::authenticated, this, [this](bool ok, const QString &message) {
    connected_ = ok;
    busy_ = false;
    Q_EMIT statusChanged(message);
    if (ok) initialize();
  });
  connect(worker_, &SshWorker::completed, this, &RobotConnection::finished);
  thread_.start();
}
RobotConnection::~RobotConnection() {
  shutdownNavigation();
  thread_.requestInterruption();
  thread_.quit();
  thread_.wait();
}
void RobotConnection::connectToRobot(const QString &host, int port, const QString &username,
                                     const QString &password) {
  if (busy_ || shutting_down_) return;
  if (host.trimmed().isEmpty() || username.trimmed().isEmpty() || port < 1 || port > 65535) {
    Q_EMIT statusChanged("Enter a valid host, username and port."); return;
  }
  busy_ = true;
  connected_ = false;
  maps_.clear();
  Q_EMIT mapsChanged();
  Q_EMIT statusChanged("Connecting to robot…");
  QMetaObject::invokeMethod(worker_, [worker = worker_, host, port, username, password] {
    worker->connectToHost(host, port, username, password);
  }, Qt::QueuedConnection);
}
QString RobotConnection::quote(const QString &value) {
  QString escaped = value;
  escaped.replace("'", "'\"'\"'");
  return "'" + escaped + "'";
}
QString RobotConnection::environment() const {
  QString result = "set -e; ";
  for (const auto &setup : deployment_.setup_files)
    result += "source " + quote(setup) + "; ";
  for (auto it = deployment_.remote_environment.begin();
       it != deployment_.remote_environment.end(); ++it)
    result += "export " + it.key() + "=" + quote(it.value().toString()) + "; ";
  result += "export ROS_DOMAIN_ID=" + QString::number(deployment_.ros_domain) +
            " need_compile=" + (deployment_.need_compile ? "True" : "False") +
            "; ";
  return result;
}
QString RobotConnection::containerCommand(const QString &script,
                                          bool detached,
                                          const QString &session) const {
  QStringList command;
  for (const auto &part : deployment_.container_exec)
    command.append(quote(part));
  if (detached)
    command.append("-d");
  if (!session.isEmpty()) {
    command.append("--env");
    command.append(quote("ROSETCH_SESSION_ID=" + session));
  }
  command.append(quote(deployment_.container));
  command.append("bash -lc " + quote(script));
  return command.join(' ');
}
void RobotConnection::run(Operation operation, const QString &command) {
  if (busy_ || !connected_ || shutting_down_) return;
  operation_ = operation;
  busy_ = true;
  QMetaObject::invokeMethod(worker_, [worker = worker_, command] { worker->execute(command); }, Qt::QueuedConnection);
}
void RobotConnection::initialize() {
 
  QStringList control;
  for (const auto &part : deployment_.container_control)
    control.append(quote(part));

  const QString docker = control.join(' ');
  const QString container = quote(deployment_.container);

  // Inspect first so an already-running container is left alone.
  // A missing container or a Docker permission error stops the sequence.
  const QString command =
      "set -e; "
      "state=$(" + docker +
      " inspect --format '{{.State.Running}}' " + container + "); "
      "if [ \"$state\" = false ]; then "
      + docker + " start " + container + " >/dev/null; "
      "elif [ \"$state\" != true ]; then "
      "echo 'Unexpected container state' >&2; exit 1; "
      "fi; "
      "state=$(" + docker +
      " inspect --format '{{.State.Running}}' " + container + "); "
      "if [ \"$state\" != true ]; then "
      "echo 'Container is not running after startup' >&2; exit 1; "
      "fi";

  run(Operation::StartContainer, command);
  Q_EMIT statusChanged("Checking and starting the robot container…");
}

void RobotConnection::discover() {
  // Runs in memory in the EXISTING container. Uses the launch file's directory
  // rule.
  const QString script = R"PY(import json, os, pathlib
import yaml
if os.environ.get('need_compile') == 'True':
    from ament_index_python.packages import get_package_share_directory
    directory = pathlib.Path(get_package_share_directory('slam')) / 'maps'
else:
    directory = pathlib.Path('/home/ubuntu/ros2_ws/src/slam/maps')
if not directory.is_dir():
    raise RuntimeError('Robot map directory does not exist: ' + str(directory))
maps = []
for path in sorted(directory.glob('*.yaml')):
    try:
        data = yaml.safe_load(path.read_text())
        if not isinstance(data, dict) or data.get('mode') != 'trinary':
            continue
        image = path.parent / data['image']
        if image.suffix.lower() != '.pgm' or not image.is_file():
            continue
        with image.open('rb') as stream:
            if stream.read(2) not in (b'P5', b'P2'):
                continue
        maps.append({'name': path.stem, 'yaml_path': str(path.absolute())})
    except (OSError, ValueError, TypeError, KeyError, yaml.YAMLError):
        continue
print('ROSETCH_MAPS=' + json.dumps(maps))
)PY";
  run(Operation::Discover,
      containerCommand(environment() + "python3 -c " + quote(script)));
  Q_EMIT statusChanged("Robot reachable. Discovering saved trinary maps…");
}
void RobotConnection::startNavigation(const SavedMap &map) {
  if (busy_ || !connected_ || shutting_down_ || navigation_requested_)
    return;
  // Tag the process from creation, including its setup shell, so closing RViz
  // immediately after selection cannot miss a launch that is still starting.
  navigation_session_ = QUuid::createUuid().toString(QUuid::WithoutBraces);
  navigation_requested_ = true;
  const QString script = environment() +
                         "exec ros2 launch navigation navigation.launch.py " +
                         quote("map:=" + map.name) +
                         " </dev/null >/tmp/rosetch_navigation.log 2>&1";
  run(Operation::Start, containerCommand(script, true, navigation_session_));
  Q_EMIT statusChanged(
      "Navigation startup requested. Waiting for ROS readiness…");
}
bool RobotConnection::shutdownNavigation() {
  shutting_down_ = true;
  if (!navigation_requested_ || cleanup_attempted_)
    return cleanup_succeeded_;
  cleanup_attempted_ = true;
  cleanup_succeeded_ = false;
  // Execute in the existing container without setting the launch's tag on the
  // cleanup process. Match the exact inherited tag, never a generic ROS name.
  const QString script = R"CLEANUP(import os, pathlib, signal, sys, time
session = sys.argv[1]
if not session or any(c not in '0123456789abcdef-' for c in session):
    raise RuntimeError('Invalid RosEtch session ID')
tag = ('ROSETCH_SESSION_ID=' + session).encode()
def owned():
    result = []
    for entry in pathlib.Path('/proc').iterdir():
        if not entry.name.isdigit() or int(entry.name) == os.getpid():
            continue
        try:
            if tag in (entry / 'environ').read_bytes().split(b'\0'):
                result.append(int(entry.name))
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue
    return result
for sig, timeout in ((signal.SIGINT, 6), (signal.SIGTERM, 2), (signal.SIGKILL, 1)):
    deadline = time.monotonic() + timeout
    signaled = set()
    while True:
        remaining = owned()
        if not remaining:
            print('ROSETCH_STOPPED=' + session)
            sys.exit(0)
        for pid in remaining:
            if pid in signaled:
                continue
            try:
                # Recheck identity before signaling a process found in /proc.
                if tag in pathlib.Path('/proc', str(pid), 'environ').read_bytes().split(b'\0'):
                    os.kill(pid, sig)
                    signaled.add(pid)
            except (FileNotFoundError, ProcessLookupError):
                continue
        if time.monotonic() >= deadline:
            break
        time.sleep(0.05)
raise RuntimeError('RosEtch session did not stop: ' + str(owned()))
)CLEANUP";
  const QString command = containerCommand(
      "python3 -c " + quote(script) + " " + quote(navigation_session_));
  int result = -1;
  QByteArray output, errors;
  if (thread_.isRunning()) {
    const auto reply = connect(
        worker_, &SshWorker::completed, worker_,
        [&](int code, const QByteArray &out, const QByteArray &err) {
          result = code;
          output = out;
          errors = err;
        }, Qt::DirectConnection);
    // This queues behind an in-flight startup, and completes before SSH is
    // disconnected. It does not depend on the GUI event loop during shutdown.
    QMetaObject::invokeMethod(worker_, [worker = worker_, command] {
      worker->execute(command);
    }, Qt::BlockingQueuedConnection);
    disconnect(reply);
  }
  cleanup_succeeded_ = result == 0 &&
      output.split('\n').contains(("ROSETCH_STOPPED=" + navigation_session_).toUtf8());
  if (!cleanup_succeeded_)
    qWarning() << "RosEtch could not confirm navigation shutdown for session"
               << navigation_session_ << errors;
  return cleanup_succeeded_;
}
void RobotConnection::finished(int code, const QByteArray &output, const QByteArray &errors) {
  if (shutting_down_)
    return;
  busy_ = false;
  if (code != 0) {
    if (code < 0) connected_ = false;
    const QString detail = errors.isEmpty() ? QString("remote command exited with code %1").arg(code)
                                            : QString::fromUtf8(errors).left(600);
    Q_EMIT statusChanged("SSH operation failed: " + detail);
    if (operation_ == Operation::Start)
      Q_EMIT startupFinished(false);
    return;
  }
  if (operation_ == Operation::Start) {
    Q_EMIT startupFinished(true);
    return;
  }
  if (operation_ == Operation::StartContainer) {
    discover();
    return;
  }
  bool parsed = false;
  for (const auto &line : output.split('\n')) {
    if (!line.startsWith("ROSETCH_MAPS="))
      continue;
    QJsonParseError error;
    const auto doc = QJsonDocument::fromJson(line.mid(13), &error);
    if (error.error != QJsonParseError::NoError || !doc.isArray())
      continue;
    parsed = true;
    for (const auto &entry : doc.array()) {
      const auto object = entry.toObject();
      auto name = object.value("name").toString(),
           path = object.value("yaml_path").toString();
      if (!name.isEmpty() && !name.contains('/') && !name.contains(QChar(0)) &&
          path.startsWith('/'))
        maps_.push_back({name, path});
    }
  }
  Q_EMIT mapsChanged();
  Q_EMIT statusChanged(!parsed         ? "Map discovery returned invalid data."
                       : maps_.empty() ? "No supported saved maps found."
                                       : "Robot reachable. Select a map.");
}
} // namespace rosetch_rviz
