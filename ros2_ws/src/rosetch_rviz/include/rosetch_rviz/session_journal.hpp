#pragma once
#include "rosetch_rviz/config.hpp"
#include <QLockFile>
#include <functional>
#include <memory>
#include <optional>

namespace rosetch_rviz {
// Workstation-only ownership record. All methods run on the SSH worker thread.
class SessionJournal {
public:
  SessionJournal(const QString &server_key, const Config &config, QString directory = {});
  QString session() const { return session_; }
  // Persist before sending the detached launch; confirm only after it succeeds.
  void begin(const QString &session);
  void launchConfirmed();
  bool cleanup(const std::function<bool(const QString &)> &stop);
private:
  QString path_, session_, phase_;
  QJsonObject identity_;
  std::unique_ptr<QLockFile> lock_;
  std::optional<bool> cleanup_result_;
  void save(const QString &session, const QString &phase);
  void removeConfirmed();
};
}
