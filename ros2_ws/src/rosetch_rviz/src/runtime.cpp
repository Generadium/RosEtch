#include "rosetch_rviz/runtime.hpp"
#include <QCoreApplication>
#include <QUuid>
namespace rosetch_rviz {
std::shared_ptr<Runtime> Runtime::acquire() {
  static std::weak_ptr<Runtime> shared;
  static std::mutex mutex;
  std::lock_guard<std::mutex> lock(mutex);
  auto runtime = shared.lock();
  if (!runtime) { runtime = std::shared_ptr<Runtime>(new Runtime); shared = runtime; runtime->installShutdownHooks(); }
  return runtime;
}
Runtime::Runtime() {
  try {
    config = Config::load();
    connection = std::make_unique<RobotConnection>(config);
    navigation = std::make_unique<NavigationClient>(config, route);
    connect(connection.get(), &RobotConnection::changed, this, &Runtime::changed);
    connect(navigation.get(), &NavigationClient::changed, this, &Runtime::changed);
    connect(&route, &RouteModel::changed, this, &Runtime::changed);
    connect(connection.get(), &RobotConnection::startupFinished, navigation.get(), &NavigationClient::startupFinished);
    connect(connection.get(), &RobotConnection::navigationCheckRequested, navigation.get(), &NavigationClient::checkPreviousNavigation);
    connect(navigation.get(), &NavigationClient::previousNavigationChecked, connection.get(), &RobotConnection::completeConnection);
    connect(navigation.get(), &NavigationClient::cleanupRequested, connection.get(), &RobotConnection::cleanupAsync);
  } catch (const std::exception &error) { initialization_error = QString("Initialization error: %1").arg(error.what()); navigation.reset(); connection.reset(); }
}
void Runtime::installShutdownHooks() {
  const std::weak_ptr<Runtime> weak = shared_from_this();
  if (QCoreApplication::instance()) connect(QCoreApplication::instance(), &QCoreApplication::aboutToQuit, this, [weak] { if (auto runtime = weak.lock()) runtime->shutdown(); }, Qt::DirectConnection);
  if (navigation) {
    shutdown_guard_ = std::make_shared<ShutdownGuard>();
    shutdown_guard_->runtime = this;
    // A signal callback must not take the last shared reference and destroy GUI-owned
    // objects on ROS's signal thread. The guard synchronizes access with destruction.
    shutdown_hook_ = navigation->node()->get_node_base_interface()->get_context()->add_pre_shutdown_callback([guard = shutdown_guard_] {
      std::lock_guard<std::mutex> lock(guard->mutex);
      if (guard->runtime) guard->runtime->shutdown();
    });
  }
}
Runtime::~Runtime() {
  if (shutdown_guard_) { std::lock_guard<std::mutex> lock(shutdown_guard_->mutex); shutdown_guard_->runtime = nullptr; }
  shutdown();
  if (shutdown_hook_ && navigation) navigation->node()->get_node_base_interface()->get_context()->remove_pre_shutdown_callback(*shutdown_hook_);
  navigation.reset(); connection.reset();
}
bool Runtime::canConnect() const { return !stopping_ && initialization_error.isEmpty() && connection && navigation && !connection->busy && !navigation->startupRequested() && !route.execution.unresolved(); }
void Runtime::connectRobot(const QString &host, const QString &user, int port, QByteArray password) {
  if (!canConnect()) { eraseSecret(password); return; }
  connection->connectRobot(host.trimmed(), user.trimmed(), port, std::move(password));
}
void Runtime::selectMap(int index) {
  if (stopping_ || !connection || !navigation || connection->busy || !connection->reachable || index < 0 || index >= connection->maps.size()) return;
  if (!navigation->selectMap(connection->maps[index].yaml)) return;
  // Selection emits signals; shutdown may have completed before it returns.
  if (stopping_) return;
  session_ = QUuid::createUuid().toString(QUuid::WithoutBraces);
  connection->start(route.selected_yaml, session_);
  emit changed();
}
QString Runtime::status() const {
  if (stopping_) return "Shutting down";
  if (!initialization_error.isEmpty()) return initialization_error;
  if (navigation->startupRequested() || (connection->reachable && !connection->maps.isEmpty())) return navigation->status();
  return connection->status;
}
void Runtime::shutdown() {
  std::lock_guard<std::mutex> lock(shutdown_mutex_);
  if (shutdown_done_) return;
  stopping_ = true;
  if (navigation) navigation->shutdown();
  else route.shutdown();
  emit changed();
  if (connection) connection->shutdown();
  shutdown_done_ = true;
}
}
