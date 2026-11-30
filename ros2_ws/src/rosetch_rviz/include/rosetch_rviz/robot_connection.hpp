#pragma once
#include "rosetch_rviz/ssh_worker.hpp"
#include <QJsonObject>
#include <QThread>
#include <QStringList>
#include <atomic>
#include <mutex>
#include <vector>

namespace rosetch_rviz {
struct Deployment {
  QString endpoint;
  int ssh_port{22},domain{0};
  QString identity_file;
  QStringList control{"docker"},exec{"docker","exec"};
  QString container{"MentorPi"};
  QStringList setup{"/opt/ros/humble/setup.bash","/home/ubuntu/ros2_ws/install/setup.bash"};
  bool compiled{false};
  QJsonObject environment;
  QString map_frame{"map"},base_frame{"base_footprint"};
  QString map_topic{"/map"},route_topic{"/rosetch/route"};
  QString amcl_topic{"/amcl_pose"},initial_topic{"/initialpose"};
  QString update_service{"/request_nomotion_update"};
  QString action{"/navigate_through_poses"},parameters{"/map_server/get_parameters"};
  QStringList lifecycle{"/bt_navigator/get_state","/amcl/get_state","/map_server/get_state"};
  QString tf_topic{"/tf"},static_tf_topic{"/tf_static"};
  static Deployment load(const QString &path={});
};
struct SavedMap { QString name,yaml; };

class RobotConnection : public QObject {
  Q_OBJECT
public:
  explicit RobotConnection(Deployment settings,SshWorker *transport=nullptr);
  ~RobotConnection() override;
  bool idle() const;
  bool connected() const { return authenticated_; }
  const std::vector<SavedMap> &maps() const { return maps_; }
  const QString &detail() const { return detail_; }
  const QString &sessionId() const { return session_; }
  void connectToRobot(Credentials credentials);
  bool launch(const SavedMap &map);
  bool stopSession();
  static QString shellQuote(QString value);
  QString inspectCommand() const;
  QString discoveryCommand() const;
  QString launchCommand(const SavedMap &map,const QString &session) const;
  QString stopCommand(const QString &session) const;
Q_SIGNALS:
  void changed();
  void mapsChanged();
  void launchFinished(bool success);
private:
  enum class Operation { Idle,Authentication,Inspect,Discover,Launch };
  Deployment settings_;
  SshWorker *transport_;
  QThread thread_;
  Operation operation_{Operation::Idle};
  std::atomic<quint64> serial_{0};
  std::atomic<bool> closing_{false};
  std::mutex cleanup_mutex_;
  bool authenticated_{false},stop_attempted_{false},stop_success_{true};
  QString session_,detail_{"Enter connection details, then select Connect to Pi"};
  std::vector<SavedMap> maps_;
  QString setupShell() const;
  QString inside(const QString &shell,bool detach=false,const QString &session={}) const;
  void send(Operation operation,const QString &command);
  void complete(quint64 request,int status,const QByteArray &output,const QByteArray &error);
};
}
