#include "rosetch_rviz/robot_connection.hpp"
#include <QMetaObject>
namespace rosetch_rviz {
RobotConnection::RobotConnection(const Config &c) : worker_(new SshWorker(c)) {
  worker_->moveToThread(&thread_);
  connect(&thread_, &QThread::finished, worker_, &QObject::deleteLater);
  thread_.start();
}
RobotConnection::~RobotConnection() { shutdown(); thread_.quit(); thread_.wait(); }
void RobotConnection::connectRobot(QString host, QString username, int port, QByteArray password) {
  if (busy) { eraseSecret(password); return; }
  busy = true; reachable = false; maps.clear(); status = "Connecting to Pi"; emit changed();
  QMetaObject::invokeMethod(worker_, [this, host, username, port, password = std::move(password)]() mutable {
    QVector<SavedMap> found; QString error;
    try { worker_->connectRobot(host, username, port, password); found = worker_->discover(); }
    catch (const std::exception &e) { error = QString::fromUtf8(e.what()); }
    eraseSecret(password);
    QMetaObject::invokeMethod(this, [this, found, error] {
      busy = false; reachable = error.isEmpty(); maps = found;
      status = error.isEmpty() ? (found.isEmpty() ? "No supported saved maps found" : "Robot reachable; select a saved map") : "ERROR: " + error;
      emit changed();
    }, Qt::QueuedConnection);
  }, Qt::QueuedConnection);
}
void RobotConnection::start(const QString &yaml, const QString &session) {
  if (busy || !reachable) { emit startupFinished(false); return; }
  busy = true; status = "Starting navigation"; emit changed();
  QMetaObject::invokeMethod(worker_, [this, yaml, session] {
    QString error;
    try { worker_->start(yaml, session); }
    catch (const std::exception &e) { error = QString::fromUtf8(e.what()); worker_->cleanup(); }
    QMetaObject::invokeMethod(this, [this, error] {
      busy = false;
      if (!error.isEmpty()) { reachable = false; status = "ERROR: " + error; }
      else status = "Navigation startup requested";
      emit startupFinished(error.isEmpty()); emit changed();
    }, Qt::QueuedConnection);
  }, Qt::QueuedConnection);
}
void RobotConnection::cleanupAsync() { QMetaObject::invokeMethod(worker_, [this] { worker_->cleanup(); }, Qt::QueuedConnection); }
bool RobotConnection::shutdown() {
  std::lock_guard<std::mutex> guard(shutdown_mutex_);
  if (shutdown_done_) return shutdown_result_;
  if (QThread::currentThread() == &thread_) shutdown_result_ = worker_->cleanup();
  else QMetaObject::invokeMethod(worker_, [this] { shutdown_result_ = worker_->cleanup(); }, Qt::BlockingQueuedConnection);
  shutdown_done_ = true;
  return shutdown_result_;
}
}
