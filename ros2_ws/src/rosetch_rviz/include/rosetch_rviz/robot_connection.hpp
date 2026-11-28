#pragma once

#include <QJsonObject>
#include <QObject>
#include <QThread>
#include <QStringList>
#include <vector>

namespace rosetch_rviz {
class SshWorker;
struct SavedMap {
  QString name;
  QString yaml_path;
};

// Workstation configuration only. No commands or files are installed on the
// robot.
struct Deployment {
  QString host;
  int port{22};
  QString identity_file;
  QStringList container_exec{"docker", "exec"};
  QStringList container_control{"docker"};
  QString container{"MentorPi"};
  QStringList setup_files{"/opt/ros/humble/setup.bash",
                          "/home/ubuntu/ros2_ws/install/setup.bash"};
  bool need_compile{false};
  QJsonObject remote_environment;
  int ros_domain{0};
  QString map_frame{"map"}, base_frame{"base_footprint"};
  QString map_topic{"/map"}, marker_topic{"/rosetch/route"};
  QString amcl_topic{"/amcl_pose"}, initial_pose_topic{"/initialpose"};
  QString amcl_update_service{"/request_nomotion_update"};
  QString action{"/navigate_through_poses"};
  QString map_parameters{"/map_server/get_parameters"};
  QStringList lifecycle_services{"/bt_navigator/get_state", "/amcl/get_state",
                                 "/map_server/get_state"};
  QString tf_topic{"/tf"}, tf_static_topic{"/tf_static"};
  static Deployment load();
};

class RobotConnection : public QObject {
  Q_OBJECT
public:
  explicit RobotConnection(Deployment deployment, QObject *parent = nullptr, SshWorker *worker = nullptr);
  ~RobotConnection() override;
  void connectToRobot(const QString &host, int port, const QString &username,
                      const QString &password);
  bool busy() const { return busy_; }
  bool connected() const { return connected_; }
  void startNavigation(const SavedMap &map);
  bool shutdownNavigation();
  const std::vector<SavedMap> &maps() const { return maps_; }
  static QString quote(const QString &value);
Q_SIGNALS:
  void mapsChanged();
  void statusChanged(QString status);
  void startupFinished(bool success);

private:
  enum class Operation { StartContainer, Discover, Start };
  Deployment deployment_;
  QThread thread_;
  SshWorker *worker_;
  bool busy_{false};
  bool connected_{false};
  bool shutting_down_{false}, navigation_requested_{false},
      cleanup_attempted_{false}, cleanup_succeeded_{true};
  QString navigation_session_;
  std::vector<SavedMap> maps_;
  Operation operation_{Operation::StartContainer};
  QString environment() const;
  QString containerCommand(const QString &script, bool detached = false,
                           const QString &session = {}) const;
  void run(Operation operation, const QString &command);
  void initialize();
  void finished(int code, const QByteArray &output, const QByteArray &errors);
  void discover();
};
} // namespace rosetch_rviz
