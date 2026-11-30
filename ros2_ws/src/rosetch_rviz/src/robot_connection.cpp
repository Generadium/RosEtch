#include "rosetch_rviz/robot_connection.hpp"
#include <QDebug>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonParseError>
#include <QUuid>
#include <cmath>
#include <stdexcept>

namespace rosetch_rviz {
namespace {
void invalid(const QString &key) { throw std::runtime_error(("Invalid deployment setting: "+key).toStdString()); }
QString readString(const QJsonObject &object,const char *key,QString fallback) {
  if (!object.contains(key)) return fallback;
  const auto value=object.value(key);
  if (!value.isString() || value.toString().isEmpty() || value.toString().contains(QChar(0))) invalid(key);
  return value.toString();
}
int readInteger(const QJsonObject &object,const char *key,int fallback,int minimum,int maximum) {
  if (!object.contains(key)) return fallback;
  const auto value=object.value(key);
  const double number=value.toDouble(-1);
  if (!value.isDouble() || !std::isfinite(number) || number!=std::floor(number) ||
      number<minimum || number>maximum) invalid(key);
  return static_cast<int>(number);
}
QStringList readList(const QJsonObject &object,const char *key,const QStringList &fallback) {
  if (!object.contains(key)) return fallback;
  const auto value=object.value(key);
  if (!value.isArray() || value.toArray().isEmpty()) invalid(key);
  QStringList result;
  for (const auto &entry:value.toArray()) {
    if (!entry.isString() || entry.toString().isEmpty() || entry.toString().contains(QChar(0))) invalid(key);
    result.push_back(entry.toString());
  }
  return result;
}
QString commandWords(const QStringList &parts) {
  QStringList quoted;
  for (const auto &part:parts) quoted.push_back(RobotConnection::shellQuote(part));
  return quoted.join(' ');
}
const char *discoverySource=R"DISCOVER(import json
import os
from pathlib import Path
import yaml

def saved_maps():
    if os.environ['need_compile'] == 'True':
        from ament_index_python.packages import get_package_share_directory
        folder = Path(get_package_share_directory('slam'), 'maps')
    else:
        folder = Path('/home/ubuntu/ros2_ws/src/slam/maps')
    if not folder.is_dir():
        raise FileNotFoundError('Missing robot map directory: ' + str(folder))
    for filename in sorted(folder.glob('*.yaml')):
        try:
            document = yaml.safe_load(filename.read_text())
            if not isinstance(document, dict) or document.get('mode') != 'trinary':
                continue
            picture = filename.parent / document['image']
            if picture.suffix.lower() != '.pgm' or not picture.is_file():
                continue
            with picture.open('rb') as pgm:
                signature = pgm.read(2)
            if signature in (b'P2', b'P5'):
                yield {'name': filename.stem, 'yaml': str(filename.absolute())}
        except (OSError, ValueError, TypeError, KeyError, yaml.YAMLError):
            pass

print('ROSETCH_MAPS=' + json.dumps(list(saved_maps())))
)DISCOVER";
const char *stopSource=R"STOP(import os
import signal
import sys
import time
import uuid

session = str(uuid.UUID(sys.argv[1]))
if session != sys.argv[1]:
    raise ValueError('Session must be a canonical UUID')
entry = ('ROSETCH_SESSION_ID=' + session).encode()

def belongs(pid):
    try:
        with open('/proc/' + str(pid) + '/environ', 'rb') as environment:
            return entry in environment.read().split(b'\x00')
    except (FileNotFoundError, ProcessLookupError, PermissionError):
        return False

def members():
    return [int(item.name) for item in os.scandir('/proc')
            if item.name.isdecimal() and int(item.name) != os.getpid()
            and belongs(int(item.name))]

for duration, sig in ((6, signal.SIGINT), (2, signal.SIGTERM), (1, signal.SIGKILL)):
    end = time.monotonic() + duration
    sent = set()
    while True:
        current = members()
        if not current:
            print('ROSETCH_STOPPED=' + session, flush=True)
            sys.exit(0)
        for pid in current:
            if pid not in sent and belongs(pid):
                try:
                    os.kill(pid, sig)
                    sent.add(pid)
                except ProcessLookupError:
                    pass
        if time.monotonic() >= end:
            break
        time.sleep(0.05)
if members():
    raise RuntimeError('Owned processes remain for session ' + session)
print('ROSETCH_STOPPED=' + session, flush=True)
)STOP";
}
Deployment Deployment::load(const QString &requested_path) {
  const QString path=requested_path.isEmpty()?qEnvironmentVariable("ROSETCH_CONFIG"):requested_path;
  if (path.isEmpty()) throw std::runtime_error("Set ROSETCH_CONFIG to the deployment JSON before opening RViz");
  QFile input(path);
  if (!input.open(QIODevice::ReadOnly)) throw std::runtime_error("Cannot read ROSETCH_CONFIG");
  QJsonParseError error;
  const auto document=QJsonDocument::fromJson(input.readAll(),&error);
  if (error.error!=QJsonParseError::NoError || !document.isObject()) invalid("JSON document");
  const auto object=document.object();
  Deployment d;
  d.endpoint=readString(object,"ssh_endpoint",d.endpoint);
  d.identity_file=readString(object,"ssh_identity_file",d.identity_file);
  d.ssh_port=readInteger(object,"ssh_port",22,1,65535);
  d.domain=readInteger(object,"ros_domain_id",0,0,232);
  bool parsed=false;
  const int local=qEnvironmentVariable("ROS_DOMAIN_ID","0").toInt(&parsed);
  if (!parsed || local!=d.domain) throw std::runtime_error("Deployment ros_domain_id must match workstation ROS_DOMAIN_ID (unset means 0)");
  d.control=readList(object,"container_control",d.control);
  d.exec=readList(object,"container_exec",d.exec);
  d.container=readString(object,"container",d.container);
  d.setup=readList(object,"setup_files",d.setup);
  if (object.contains("need_compile")) {
    if (!object["need_compile"].isBool()) invalid("need_compile");
    d.compiled=object["need_compile"].toBool();
  }
  if (object.contains("remote_environment")) {
    if (!object["remote_environment"].isObject()) invalid("remote_environment");
    d.environment=object["remote_environment"].toObject();
    const QStringList permitted{"HOST","MASTER","DEPTH_CAMERA_TYPE","MACHINE_TYPE","ROS_LOCALHOST_ONLY",
      "ROS_DISCOVERY_SERVER","RMW_IMPLEMENTATION","CYCLONEDDS_URI","FASTRTPS_DEFAULT_PROFILES_FILE",
      "ROS_AUTOMATIC_DISCOVERY_RANGE","ROS_STATIC_PEERS"};
    for (auto it=d.environment.begin();it!=d.environment.end();++it)
      if (!permitted.contains(it.key()) || !it.value().isString() || it.value().toString().contains(QChar(0))) invalid("remote_environment."+it.key());
  }
  d.map_frame=readString(object,"map_frame",d.map_frame);
  d.base_frame=readString(object,"base_frame",d.base_frame);
  auto absolute=[&](const char *key,QString fallback) {
    const auto name=readString(object,key,fallback);
    if (!name.startsWith('/')) invalid(key);
    return name;
  };
  d.map_topic=absolute("map_topic",d.map_topic);
  d.route_topic=absolute("marker_topic",d.route_topic);
  d.amcl_topic=absolute("amcl_pose_topic",d.amcl_topic);
  d.initial_topic=absolute("initial_pose_topic",d.initial_topic);
  d.update_service=absolute("amcl_update_service",d.amcl_topic.left(d.amcl_topic.lastIndexOf('/'))+"/request_nomotion_update");
  d.action=absolute("navigation_action",d.action);
  d.parameters=absolute("map_parameters_service",d.parameters);
  d.tf_topic=absolute("tf_topic",d.tf_topic);
  d.static_tf_topic=absolute("tf_static_topic",d.static_tf_topic);
  d.lifecycle=readList(object,"lifecycle_services",d.lifecycle);
  if (d.lifecycle.size()!=3) invalid("lifecycle_services: expected BT Navigator, AMCL, map server");
  for (const auto &name:d.lifecycle) if (!name.startsWith('/')) invalid("lifecycle_services");
  return d;
}
RobotConnection::RobotConnection(Deployment settings,SshWorker *transport)
  : settings_(std::move(settings)),transport_(transport?transport:new SshWorker) {
  transport_->moveToThread(&thread_);
  connect(&thread_,&QThread::finished,transport_,&QObject::deleteLater);
  connect(transport_,&SshWorker::authenticationFinished,this,[this](bool success,QString message) {
    if (closing_) return;
    authenticated_=success; operation_=Operation::Idle; detail_=std::move(message);
    if (success) send(Operation::Inspect,inspectCommand());
    Q_EMIT changed();
  });
  connect(transport_,&SshWorker::commandFinished,this,&RobotConnection::complete);
  thread_.start();
}
RobotConnection::~RobotConnection() {
  stopSession(); thread_.requestInterruption(); thread_.quit(); thread_.wait();
}
bool RobotConnection::idle() const { return !closing_ && operation_==Operation::Idle; }
void RobotConnection::connectToRobot(Credentials credentials) {
  if (!idle() || !session_.isEmpty()) return;
  credentials.host=credentials.host.trimmed(); credentials.user=credentials.user.trimmed();
  if (credentials.host.isEmpty() || credentials.user.isEmpty() || credentials.password.isEmpty() ||
      credentials.port<1 || credentials.port>65535) {
    detail_="Enter a nonempty host, username and password, and a port from 1 to 65535";
    Q_EMIT changed(); return;
  }
  authenticated_=false; maps_.clear(); Q_EMIT mapsChanged();
  operation_=Operation::Authentication; detail_="Connecting to Pi"; Q_EMIT changed();
  QMetaObject::invokeMethod(transport_,[worker=transport_,login=std::move(credentials)]() mutable {
    worker->authenticate(std::move(login));
  },Qt::QueuedConnection);
}
QString RobotConnection::shellQuote(QString value) {
  value.replace("'","'\"'\"'"); return "'"+value+"'";
}
QString RobotConnection::setupShell() const {
  QStringList statements{"set -e"};
  for (const auto &file:settings_.setup) statements.push_back("source "+shellQuote(file));
  for (auto it=settings_.environment.begin();it!=settings_.environment.end();++it)
    statements.push_back("export "+it.key()+"="+shellQuote(it.value().toString()));
  statements.push_back("export ROS_DOMAIN_ID="+QString::number(settings_.domain));
  statements.push_back(QString("export need_compile=")+(settings_.compiled?"True":"False"));
  return statements.join("; ")+"; ";
}
QString RobotConnection::inside(const QString &shell,bool detach,const QString &session) const {
  QString command=commandWords(settings_.exec);
  if (detach) command+=" -d";
  if (!session.isEmpty()) command+=" --env "+shellQuote("ROSETCH_SESSION_ID="+session);
  return command+" "+shellQuote(settings_.container)+" bash -lc "+shellQuote(shell);
}
QString RobotConnection::inspectCommand() const {
  const QString docker=commandWords(settings_.control),name=shellQuote(settings_.container);
  const QString inspect=docker+" inspect --format '{{.State.Running}}' "+name;
  return "set -e\nstate=$("+inspect+")\ncase \"$state\" in\n"
    "true) ;;\nfalse) "+docker+" start "+name+" >/dev/null ;;\n"
    "*) echo 'Unexpected container state' >&2; exit 1 ;;\nesac\n"
    "[ \"$("+inspect+")\" = true ] || { echo 'Container failed to start' >&2; exit 1; }";
}
QString RobotConnection::discoveryCommand() const {
  return inside(setupShell()+"python3 -c "+shellQuote(QString::fromUtf8(discoverySource)));
}
QString RobotConnection::launchCommand(const SavedMap &map,const QString &session) const {
  return inside(setupShell()+"exec ros2 launch /home/ubuntu/ros2_ws/src/navigation/launch/include/bringup.launch.py " +
shellQuote("map:=" + map.yaml)+" </dev/null >/tmp/rosetch_navigation.log 2>&1",true,session);
}
QString RobotConnection::stopCommand(const QString &session) const {
  return inside("python3 -c "+shellQuote(QString::fromUtf8(stopSource))+" "+shellQuote(session));
}
void RobotConnection::send(Operation op,const QString &command) {
  operation_=op;
  const auto id=++serial_;
  QMetaObject::invokeMethod(transport_,[worker=transport_,id,command] {worker->execute(id,command);},Qt::QueuedConnection);
}
bool RobotConnection::launch(const SavedMap &map) {
  {
    const std::lock_guard<std::mutex> lock(cleanup_mutex_);
    if (!idle() || !authenticated_ || !session_.isEmpty()) return false;
    session_=QUuid::createUuid().toString(QUuid::WithoutBraces);
    detail_="Navigation launch requested";
    send(Operation::Launch,launchCommand(map,session_));
  }
  Q_EMIT changed(); return true;
}
void RobotConnection::complete(quint64 id,int status,const QByteArray &output,const QByteArray &error) {
  if (closing_ || id!=serial_) return;
  const auto finished=operation_; operation_=Operation::Idle;
  if (status!=0) {
    if (status<0) authenticated_=false;
    detail_=QString("Remote operation failed (%1): ").arg(status)+QString::fromUtf8(error).left(1000);
    if (finished==Operation::Launch) Q_EMIT launchFinished(false);
  } else if (finished==Operation::Inspect) {
    detail_="Container running; discovering saved maps";
    send(Operation::Discover,discoveryCommand());
  } else if (finished==Operation::Launch) {
    detail_="Detached launch dispatched; checking ROS map and action readiness";
    Q_EMIT launchFinished(true);
  } else if (finished==Operation::Discover) {
    bool found=false;
    for (const auto &line:output.split('\n')) {
      if (!line.startsWith("ROSETCH_MAPS=")) continue;
      QJsonParseError error;
      const auto doc=QJsonDocument::fromJson(line.mid(13),&error);
      if (error.error!=QJsonParseError::NoError || !doc.isArray()) continue;
      found=true;
      for (const auto &entry:doc.array()) {
        const auto item=entry.toObject();
        const QString name=item["name"].toString(),yaml=item["yaml"].toString();
        if (!name.isEmpty() && !name.contains('/') && !name.contains(QChar(0)) && yaml.startsWith('/'))
          maps_.push_back({name,yaml});
      }
      break;
    }
    detail_=!found?"Invalid map-discovery response":maps_.empty()?"No supported saved maps found":"Select a saved map";
    Q_EMIT mapsChanged();
  }
  Q_EMIT changed();
}
bool RobotConnection::stopSession() {
  closing_=true;
  // ROS signal handling and Qt window closure can request cleanup concurrently.
  // Keep the worker alive until its one matching confirmation has been checked.
  const std::lock_guard<std::mutex> lock(cleanup_mutex_);
  if (stop_attempted_ || session_.isEmpty()) return stop_success_;
  stop_attempted_=true; stop_success_=false;
  qInfo().noquote()<<"Stopping RosEtch session"<<session_;
  const quint64 id=++serial_;
  int code=-1; QByteArray output,error;
  const auto listener=connect(transport_,&SshWorker::commandFinished,transport_,
    [&](quint64 request,int status,QByteArray out,QByteArray err) {
      if (request==id) {code=status; output=std::move(out); error=std::move(err);}
    },Qt::DirectConnection);
  if (thread_.isRunning()) {
    const QString command=stopCommand(session_);
    QMetaObject::invokeMethod(transport_,[worker=transport_,id,command] {worker->execute(id,command,20000);},
      Qt::BlockingQueuedConnection);
  }
  disconnect(listener);
  const auto lines=output.split('\n');
  for (int i=0;i+1<lines.size();++i)
    if (code==0 && lines[i]==("ROSETCH_STOPPED="+session_).toUtf8()) stop_success_=true;
  if (stop_success_) qInfo().noquote()<<"RosEtch cleanup confirmed for session"<<session_;
  else qWarning().noquote()<<"RosEtch cleanup failed for session"<<session_<<"exit status"<<code<<error;
  return stop_success_;
}
}
