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
  std::unique_lock<std::mutex> guard(shutdown_mutex_);
  if (shutdown_done_ || busy) { eraseSecret(password); return; }
  busy = true; reachable = false; maps.clear(); status = "Connecting to Pi";
  QMetaObject::invokeMethod(worker_, [this, host, username, port, password = std::move(password)]() mutable {
    QVector<SavedMap> found; QString error; bool recovered = false;
    try { worker_->connectRobot(host, username, port, password); recovered = worker_->recoveredSession(); found = worker_->discover(); }
    catch (const std::exception &e) { error = QString::fromUtf8(e.what()); }
    eraseSecret(password);
    QMetaObject::invokeMethod(this, [this, found, error, recovered] {
      std::unique_lock<std::mutex> guard(shutdown_mutex_);
      if (shutdown_done_) return;
      busy = error.isEmpty(); reachable = false; maps = found;
      status = error.isEmpty() ? "Checking previous navigation interfaces" : "ERROR: " + error;
      guard.unlock();
      if (error.isEmpty()) emit navigationCheckRequested(recovered);
      emit changed();
    }, Qt::QueuedConnection);
  }, Qt::QueuedConnection);
  guard.unlock();
  emit changed();
}
void RobotConnection::completeConnection(bool interfaces_clear) {
  std::unique_lock<std::mutex> guard(shutdown_mutex_);
  if (shutdown_done_) return;
  busy = false; reachable = interfaces_clear;
  if (!interfaces_clear) { maps.clear(); status = "Previous navigation interface is running. Reboot the robot and restart RosEtch."; }
  else status = maps.isEmpty() ? "No supported saved maps found" : "Robot reachable; select a saved map";
  guard.unlock();
  emit changed();
}
void RobotConnection::start(const QString &yaml, const QString &session) {
  std::unique_lock<std::mutex> guard(shutdown_mutex_);
  if (shutdown_done_) return;
  if (busy || !reachable) { guard.unlock(); emit startupFinished(false); return; }
  busy = true; status = "Starting navigation";
  QMetaObject::invokeMethod(worker_, [this, yaml, session] {
    QString error;
    try { worker_->start(yaml, session); }
    catch (const std::exception &e) { error = QString::fromUtf8(e.what()); worker_->cleanup(); }
    QMetaObject::invokeMethod(this, [this, error] {
      std::unique_lock<std::mutex> guard(shutdown_mutex_);
      if (shutdown_done_) return;
      busy = false;
      if (!error.isEmpty()) { reachable = false; status = "ERROR: " + error; }
      else status = "Navigation startup requested";
      guard.unlock();
      emit startupFinished(error.isEmpty()); emit changed();
    }, Qt::QueuedConnection);
  }, Qt::QueuedConnection);
  // Queue startup while holding the cleanup lock, then notify the GUI without
  // the lock: a direct signal handler may itself request shutdown.
  guard.unlock();
  emit changed();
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
