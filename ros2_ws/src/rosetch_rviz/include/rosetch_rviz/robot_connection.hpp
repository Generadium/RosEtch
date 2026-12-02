#pragma once
#include "rosetch_rviz/ssh_worker.hpp"
#include <QThread>
#include <mutex>
namespace rosetch_rviz {
class RobotConnection : public QObject {
  Q_OBJECT
public:
  explicit RobotConnection(const Config &config);
  ~RobotConnection() override;
  bool busy = false, reachable = false;
  QVector<SavedMap> maps;
  QString status = "Connect to Pi";
  void connectRobot(QString host, QString username, int port, QByteArray password);
  void completeConnection(bool interfaces_clear);
  void start(const QString &yaml, const QString &session);
  void cleanupAsync();
  bool shutdown();
signals:
  void changed();
  void startupFinished(bool success);
  void navigationCheckRequested(bool recovered_session);
private:
  QThread thread_;
  SshWorker *worker_;
  // Orders worker requests before cleanup, or rejects them after shutdown.
  std::mutex shutdown_mutex_;
  bool shutdown_done_ = false, shutdown_result_ = false;
};
}
