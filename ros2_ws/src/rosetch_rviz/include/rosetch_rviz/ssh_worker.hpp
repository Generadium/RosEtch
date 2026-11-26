#pragma once
#include <QObject>
#include <QByteArray>
#include <QString>
#include <libssh/libssh.h>

namespace rosetch_rviz {
class SshWorker : public QObject {
  Q_OBJECT
public:
  ~SshWorker() override;
  virtual void connectToHost(QString host, int port, QString username, QString password);
  virtual void execute(QString command);
Q_SIGNALS:
  void authenticated(bool success, QString message);
  void completed(int code, QByteArray output, QByteArray errors);
private:
  ssh_session session_{nullptr};
  void disconnectSession();
};
}
