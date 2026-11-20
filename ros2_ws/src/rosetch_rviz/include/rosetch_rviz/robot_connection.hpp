#pragma once

#include <QJsonObject>
#include <QObject>
#include <QProcess>
#include <QStringList>
#include <QTimer>
#include <vector>

namespace rosetch_rviz {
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
  QString container{"MentorPi"};
  QStringList setup_files{"/opt/ros/humble/setup.bash",
                          "/home/ubuntu/ros2_ws/install/setup.bash"};
  bool need_compile{false};
  bool stop_in_container{false};
  QJsonObject remote_environment;
  int ros_domain{0};
  QString map_frame{"map"}, base_frame{"base_footprint"};
  QString map_topic{"/map"}, marker_topic{"/rosetch/route"};
  QString amcl_topic{"/amcl_pose"}, initial_pose_topic{"/initialpose"};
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
  explicit RobotConnection(Deployment deployment, QObject *parent = nullptr);
  void initialize();
  void startNavigation(const SavedMap &map);
  const std::vector<SavedMap> &maps() const { return maps_; }
  static QString quote(const QString &value);
Q_SIGNALS:
  void mapsChanged();
  void statusChanged(QString status);
  void startupFinished(bool success);

private:
  enum class Operation { Stop, Discover, Start };
  Deployment deployment_;
  QProcess *process_{nullptr};
  QTimer timeout_;
  std::vector<SavedMap> maps_;
  Operation operation_{Operation::Stop};
  bool timed_out_{false};
  QString environment() const;
  QString containerCommand(const QString &script, bool detached = false) const;
  void run(Operation operation, const QString &command);
  void finished(int code, QProcess::ExitStatus status);
  void discover();
};
} // namespace rosetch_rviz
