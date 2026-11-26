#include "rosetch_rviz/ssh_worker.hpp"
#include <QElapsedTimer>
#include <QThread>

namespace rosetch_rviz {
SshWorker::~SshWorker() { disconnectSession(); }
void SshWorker::disconnectSession() {
  if (session_) {
    ssh_disconnect(session_);
    ssh_free(session_);
    session_ = nullptr;
  }
}
void SshWorker::connectToHost(QString host, int port, QString username,
                              QString password) {
  disconnectSession();
  session_ = ssh_new();
  QByteArray secret = password.toUtf8();
  password.fill(QChar(0));
  auto fail = [this, &secret](const QString &message) {
    secret.fill('\0');
    disconnectSession();
    Q_EMIT authenticated(false, message);
  };
  if (!session_) { fail("Could not create SSH session."); return; }
  auto hostBytes = host.toUtf8();
  auto userBytes = username.toUtf8();
  unsigned int sshPort = static_cast<unsigned int>(port);
  long timeout = 5;
  if (ssh_options_set(session_, SSH_OPTIONS_HOST, hostBytes.constData()) != SSH_OK ||
      ssh_options_set(session_, SSH_OPTIONS_USER, userBytes.constData()) != SSH_OK ||
      ssh_options_set(session_, SSH_OPTIONS_PORT, &sshPort) != SSH_OK ||
      ssh_options_set(session_, SSH_OPTIONS_TIMEOUT, &timeout) != SSH_OK ||
      ssh_connect(session_) != SSH_OK) {
    const QString error = QString::fromUtf8(ssh_get_error(session_));
    fail("SSH connection failed: " + error); return;
  }
  const auto known = ssh_session_is_known_server(session_);
  if (known != SSH_KNOWN_HOSTS_OK) {
    fail(known == SSH_KNOWN_HOSTS_CHANGED || known == SSH_KNOWN_HOSTS_OTHER
         ? "SSH host key changed; verify the Pi's identity before reconnecting."
         : "SSH host key is not trusted; verify and accept it using ssh in a terminal first.");
    return;
  }
  const int result = ssh_userauth_password(session_, nullptr, secret.constData());
  secret.fill('\0');
  if (result != SSH_AUTH_SUCCESS) {
    fail("SSH password authentication failed: " + QString::fromUtf8(ssh_get_error(session_)));
    return;
  }
  Q_EMIT authenticated(true, "SSH authenticated.");
}
void SshWorker::execute(QString command) {
  if (!session_ || !ssh_is_connected(session_)) {
    Q_EMIT completed(-1, {}, "SSH session disconnected."); return;
  }
  ssh_channel channel = ssh_channel_new(session_);
  if (!channel) { Q_EMIT completed(-1, {}, "Cannot create SSH channel."); return; }
  auto commandBytes = command.toUtf8();
  if (ssh_channel_open_session(channel) != SSH_OK ||
      ssh_channel_request_exec(channel, commandBytes.constData()) != SSH_OK) {
    QByteArray error = ssh_get_error(session_);
    ssh_channel_free(channel);
    Q_EMIT completed(-1, {}, error); return;
  }
  QByteArray out, err;
  QElapsedTimer elapsed; elapsed.start();
  bool failed = false;
  while (elapsed.elapsed() < 15000 && !QThread::currentThread()->isInterruptionRequested()) {
    bool readData = false;
    for (int stream = 0; stream < 2; ++stream) {
      char buffer[4096];
      int n;
      do {
        n = ssh_channel_read_nonblocking(channel, buffer, sizeof(buffer), stream);
        if (n > 0) {
          readData = true;
          auto &target = stream ? err : out;
          if (target.size() + n > 4 * 1024 * 1024) { failed = true; break; }
          target.append(buffer, n);
        } else if (n == SSH_ERROR) { failed = true; }
      } while (n > 0);
    }
    if (failed || ssh_channel_is_eof(channel)) break;
    if (!readData) QThread::msleep(10);
  }
  int code = -1;
  if (failed) err = "SSH channel read failed or output exceeded limit.";
  else if (!ssh_channel_is_eof(channel)) err = "SSH operation timed out or was cancelled.";
  else code = ssh_channel_get_exit_status(channel);
  ssh_channel_close(channel);
  ssh_channel_free(channel);
  if (code < 0) disconnectSession();
  Q_EMIT completed(code, out, err);
}
}
