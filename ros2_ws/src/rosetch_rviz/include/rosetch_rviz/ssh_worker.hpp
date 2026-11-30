#pragma once
#include <QObject>
#include <QByteArray>
#include <QString>
#include <libssh/libssh.h>

namespace rosetch_rviz {
struct Credentials {
  QString host,user,password;
  int port{22};
  Credentials()=default;
  Credentials(const Credentials &)=default;
  Credentials(Credentials &&)=default;
  ~Credentials() { password.fill(QChar(0)); }
};

// Each instance, its libssh session, and all channels belong to one QThread.
class SshWorker : public QObject {
  Q_OBJECT
public:
  ~SshWorker() override;
  virtual void authenticate(Credentials credentials);
  virtual void execute(quint64 request,const QString &command,int limit_ms=15000);
Q_SIGNALS:
  void authenticationFinished(bool success,QString detail);
  void commandFinished(quint64 request,int status,QByteArray output,QByteArray error);
private:
  ssh_session session_{nullptr};
  void close();
};
}
