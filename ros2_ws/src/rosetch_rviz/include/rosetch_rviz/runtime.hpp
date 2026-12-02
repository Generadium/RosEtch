#pragma once
#include "rosetch_rviz/navigation_client.hpp"
#include "rosetch_rviz/robot_connection.hpp"
#include <memory>
#include <atomic>
namespace rosetch_rviz {
class Runtime : public QObject, public std::enable_shared_from_this<Runtime> {
  Q_OBJECT
public:
  static std::shared_ptr<Runtime> acquire();
  ~Runtime() override;
  Config config;
  QString initialization_error;
  RouteModel route;
  std::unique_ptr<RobotConnection> connection;
  std::unique_ptr<NavigationClient> navigation;
  bool canConnect() const;
  bool stopping() const { return stopping_.load(); }
  void connectRobot(const QString &host, const QString &user, int port, QByteArray password);
  void selectMap(int index);
  QString status() const;
  void shutdown();
signals:
  void changed();
private:
  struct ShutdownGuard { std::mutex mutex; Runtime *runtime = nullptr; };
  Runtime();
  void installShutdownHooks();
  std::mutex shutdown_mutex_;
  bool shutdown_done_ = false;
  std::atomic<bool> stopping_{false};
  QString session_;
  std::shared_ptr<ShutdownGuard> shutdown_guard_;
  std::optional<rclcpp::PreShutdownCallbackHandle> shutdown_hook_;
};
}
