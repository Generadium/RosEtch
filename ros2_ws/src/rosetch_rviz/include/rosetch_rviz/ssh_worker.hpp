#pragma once
#include "rosetch_rviz/remote_commands.hpp"
#include "rosetch_rviz/session_journal.hpp"
#include <QObject>
#include <libssh/libssh.h>
#include <optional>
namespace rosetch_rviz {
struct RemoteResult { int exit_code = -1; QByteArray output, error; };
class SshWorker : public QObject {
public:
  explicit SshWorker(Config config) : config_(std::move(config)) {}
  ~SshWorker() override;
  void connectRobot(const QString &host, const QString &username, int port, QByteArray &password);
  RemoteResult command(const QString &command, int timeout_seconds = 15);
  QVector<SavedMap> discover();
  void start(const QString &yaml, const QString &session);
  bool cleanup();
  bool connected() const;
  bool recoveredSession() const { return recovered_session_; }
private:
  Config config_;
  ssh_session session_ = nullptr;
  QString navigation_session_;
  std::optional<bool> cleanup_result_;
  std::unique_ptr<SessionJournal> journal_;
  bool recovered_session_ = false;
  void disconnect();
};
}
