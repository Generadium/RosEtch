#include "rosetch_rviz/ssh_worker.hpp"
#include <QElapsedTimer>
#include <QThread>

namespace rosetch_rviz {
SshWorker::~SshWorker() { close(); }
void SshWorker::close() {
  if (!session_) return;
  ssh_disconnect(session_); ssh_free(session_); session_=nullptr;
}
void SshWorker::authenticate(Credentials credentials) {
  close();
  QByteArray password=credentials.password.toUtf8();
  credentials.password.fill(QChar(0));
  struct Erase { QByteArray &bytes; ~Erase(){bytes.fill('\0');} } erase{password};
  auto fail=[&](const QString &reason) { close(); Q_EMIT authenticationFinished(false,reason); };
  session_=ssh_new();
  if (!session_) { fail("Cannot allocate an SSH session"); return; }
  const auto host=credentials.host.toUtf8(),user=credentials.user.toUtf8();
  unsigned port=static_cast<unsigned>(credentials.port);
  long seconds=5;
  if (ssh_options_set(session_,SSH_OPTIONS_HOST,host.constData())!=SSH_OK ||
      ssh_options_set(session_,SSH_OPTIONS_PORT,&port)!=SSH_OK ||
      ssh_options_set(session_,SSH_OPTIONS_USER,user.constData())!=SSH_OK ||
      ssh_options_set(session_,SSH_OPTIONS_TIMEOUT,&seconds)!=SSH_OK || ssh_connect(session_)!=SSH_OK) {
    fail("SSH connection failed: "+QString::fromUtf8(ssh_get_error(session_))); return;
  }
  const auto trust=ssh_session_is_known_server(session_);
  if (trust!=SSH_KNOWN_HOSTS_OK) {
    fail(trust==SSH_KNOWN_HOSTS_CHANGED || trust==SSH_KNOWN_HOSTS_OTHER
      ? "SSH host key changed. Verify the Pi's identity using OpenSSH."
      : "SSH host key is not trusted. Verify and accept it using OpenSSH first.");
    return;
  }
  if (ssh_userauth_password(session_,nullptr,password.constData())!=SSH_AUTH_SUCCESS) {
    fail("SSH password authentication failed: "+QString::fromUtf8(ssh_get_error(session_))); return;
  }
  Q_EMIT authenticationFinished(true,"SSH authenticated");
}
void SshWorker::execute(quint64 request,const QString &command,int limit_ms) {
  if (!session_ || !ssh_is_connected(session_)) {
    Q_EMIT commandFinished(request,-1,{},"SSH connection is unavailable"); return;
  }
  auto channel=ssh_channel_new(session_);
  if (!channel) { Q_EMIT commandFinished(request,-1,{},"Cannot allocate an SSH channel"); return; }
  const QByteArray encoded=command.toUtf8();
  QByteArray output,errors;
  int status=-1;
  QElapsedTimer elapsed; elapsed.start();
  if (ssh_channel_open_session(channel)!=SSH_OK ||
      ssh_channel_request_exec(channel,encoded.constData())!=SSH_OK) {
    errors=ssh_get_error(session_);
  } else {
    bool broken=false;
    while (!broken && elapsed.elapsed()<limit_ms &&
           !QThread::currentThread()->isInterruptionRequested()) {
      for (int stream=0;stream!=2;++stream) {
        char bytes[8192];
        const int count=ssh_channel_read_timeout(channel,bytes,sizeof(bytes),stream,25);
        if (count==SSH_ERROR) { errors="SSH channel read failed"; broken=true; break; }
        if (count>0) (stream?errors:output).append(bytes,count);
        if (output.size()+errors.size()>4*1024*1024) {
          errors="Remote output exceeded four MiB"; broken=true; break;
        }
      }
      if (ssh_channel_is_eof(channel)) {
        if (!broken) status=ssh_channel_get_exit_status(channel);
        break;
      }
    }
    if (status<0 && errors.isEmpty()) errors="SSH command timed out or connection was lost";
  }
  ssh_channel_close(channel); ssh_channel_free(channel);
  if (status<0) close();
  Q_EMIT commandFinished(request,status,output,errors);
}
}
