#pragma once
#include <QJsonObject>
#include <QString>
#include <QStringList>
#include <QMap>

namespace rosetch_rviz {
struct Config {
  QString host = "mentorpi", username = "ubuntu", identity_file;
  int ssh_port = 22, ros_domain_id = 0;
  QStringList container_control{"docker"};
  QStringList container_exec{"docker", "exec", "-u", "ubuntu"};
  QString container = "MentorPi";
  QStringList setup_files{"/opt/ros/humble/setup.bash", "/home/ubuntu/ros2_ws/.typerc", "/home/ubuntu/ros2_ws/install/setup.bash"};
  bool need_compile = false;
  QMap<QString, QString> remote_environment{{"HOST", "/"}, {"MASTER", "/"}};
  QString map_frame = "map", base_frame = "base_footprint";
  QString map_topic = "/map", marker_topic = "/rosetch/route";
  QString amcl_pose_topic = "/amcl_pose", initial_pose_topic = "/initialpose";
  QString amcl_update_service = "/request_nomotion_update";
  QString navigation_action = "/navigate_through_poses";
  QString map_parameters_service = "/map_server/get_parameters";
  QStringList lifecycle_services{"/bt_navigator/get_state", "/amcl/get_state", "/map_server/get_state"};
  QString tf_topic = "/tf", tf_static_topic = "/tf_static";
  static Config load();
  static Config parse(const QByteArray &json, int workstation_domain);
};
void eraseSecret(QByteArray &secret);
}  // namespace rosetch_rviz
