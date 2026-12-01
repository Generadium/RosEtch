#include "rosetch_rviz/config.hpp"
#include <QFile>
#include <QJsonDocument>
#include <QJsonArray>
#include <QJsonParseError>
#include <cmath>
#include <stdexcept>

namespace rosetch_rviz {
namespace {
[[noreturn]] void invalid(const QString &key) { throw std::runtime_error(("Invalid configuration: " + key).toStdString()); }
QString stringValue(const QJsonValue &v, const QString &key) {
  if (!v.isString() || v.toString().trimmed().isEmpty() || v.toString().contains(QChar(0))) invalid(key);
  return v.toString();
}
QStringList arrayValue(const QJsonValue &v, const QString &key) {
  if (!v.isArray() || v.toArray().isEmpty()) invalid(key);
  QStringList result;
  for (const auto &entry : v.toArray()) result << stringValue(entry, key);
  return result;
}
int integerValue(const QJsonValue &v, const QString &key, int low, int high) {
  const auto n = v.toDouble(-1);
  if (!v.isDouble() || !std::isfinite(n) || n != std::floor(n) || n < low || n > high) invalid(key);
  return static_cast<int>(n);
}
}
Config Config::load() {
  const auto path = qgetenv("ROSETCH_CONFIG");
  if (path.isEmpty()) throw std::runtime_error("ROSETCH_CONFIG is required");
  QFile file(QString::fromLocal8Bit(path));
  if (!file.open(QIODevice::ReadOnly)) throw std::runtime_error("Cannot read ROSETCH_CONFIG");
  const auto domain = qgetenv("ROS_DOMAIN_ID");
  bool ok = true;
  int value = domain.isEmpty() ? 0 : domain.toInt(&ok);
  if (!ok || value < 0 || value > 232) invalid("workstation ROS_DOMAIN_ID");
  return parse(file.readAll(), value);
}
Config Config::parse(const QByteArray &json, int workstation_domain) {
  QJsonParseError error;
  const auto doc = QJsonDocument::fromJson(json, &error);
  if (error.error != QJsonParseError::NoError || !doc.isObject()) invalid("JSON object required");
  const auto obj = doc.object();
  Config c;
  if (obj.contains("ssh_endpoint")) {
    const auto endpoint = stringValue(obj["ssh_endpoint"], "ssh_endpoint").trimmed();
    if (endpoint.count('@') > 1 || endpoint.startsWith('-')) invalid("ssh_endpoint");
    const int at = endpoint.indexOf('@');
    c.username = at < 0 ? QString() : endpoint.left(at);
    c.host = at < 0 ? endpoint : endpoint.mid(at + 1);
    if (c.host.trimmed().isEmpty() || (at >= 0 && c.username.trimmed().isEmpty()) || c.host.startsWith('-')) invalid("ssh_endpoint");
  }
  if (obj.contains("ssh_port")) c.ssh_port = integerValue(obj["ssh_port"], "ssh_port", 1, 65535);
  if (obj.contains("ros_domain_id")) c.ros_domain_id = integerValue(obj["ros_domain_id"], "ros_domain_id", 0, 232);
  if (c.ros_domain_id != workstation_domain) invalid("ros_domain_id differs from workstation ROS_DOMAIN_ID");
  for (auto pair : {std::make_pair("container_control", &c.container_control), {"container_exec", &c.container_exec}, {"setup_files", &c.setup_files}, {"lifecycle_services", &c.lifecycle_services}}) {
    if (obj.contains(pair.first)) *pair.second = arrayValue(obj[pair.first], pair.first);
  }
  if (c.lifecycle_services.size() != 3) invalid("lifecycle_services: expected BT Navigator, AMCL, map server");
  if (obj.contains("need_compile")) {
    if (!obj["need_compile"].isBool()) invalid("need_compile");
    c.need_compile = obj["need_compile"].toBool();
  }
  for (auto pair : {std::make_pair("container", &c.container), {"map_frame", &c.map_frame}, {"base_frame", &c.base_frame},
      {"map_topic", &c.map_topic}, {"marker_topic", &c.marker_topic}, {"amcl_pose_topic", &c.amcl_pose_topic},
      {"initial_pose_topic", &c.initial_pose_topic}, {"amcl_update_service", &c.amcl_update_service},
      {"navigation_action", &c.navigation_action}, {"map_parameters_service", &c.map_parameters_service},
      {"tf_topic", &c.tf_topic}, {"tf_static_topic", &c.tf_static_topic}, {"ssh_identity_file", &c.identity_file}}) {
    if (obj.contains(pair.first)) *pair.second = stringValue(obj[pair.first], pair.first);
  }
  for (const auto &name : QStringList{c.map_topic, c.marker_topic, c.amcl_pose_topic, c.initial_pose_topic,
      c.amcl_update_service, c.navigation_action, c.map_parameters_service, c.tf_topic, c.tf_static_topic} + c.lifecycle_services) {
    if (!name.startsWith('/')) invalid("ROS interface names must be absolute: " + name);
  }
  if (obj.contains("remote_environment")) {
    if (!obj["remote_environment"].isObject()) invalid("remote_environment");
    const QStringList allowed{"HOST", "MASTER", "DEPTH_CAMERA_TYPE", "MACHINE_TYPE", "ROS_LOCALHOST_ONLY", "ROS_DISCOVERY_SERVER", "RMW_IMPLEMENTATION", "CYCLONEDDS_URI", "FASTRTPS_DEFAULT_PROFILES_FILE", "ROS_AUTOMATIC_DISCOVERY_RANGE", "ROS_STATIC_PEERS"};
    c.remote_environment.clear();
    const auto env = obj["remote_environment"].toObject();
    for (auto it = env.begin(); it != env.end(); ++it) {
      if (!allowed.contains(it.key())) invalid("remote_environment: " + it.key());
      c.remote_environment[it.key()] = stringValue(it.value(), it.key());
    }
  }
  return c;
}
void eraseSecret(QByteArray &secret) {
  volatile char *p = secret.data();
  for (int i = 0; i < secret.size(); ++i) p[i] = 0;
  secret.clear();
}
}  // namespace rosetch_rviz
