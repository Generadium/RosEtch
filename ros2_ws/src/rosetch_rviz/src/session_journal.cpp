#include "rosetch_rviz/session_journal.hpp"
#include <QCryptographicHash>
#include <QDir>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QSaveFile>
#include <QStandardPaths>
#include <QUuid>
#include <stdexcept>

namespace rosetch_rviz {
namespace {
void fail(const QString &message) { throw std::runtime_error(message.toStdString()); }
bool validUuid(const QString &value) {
  const QUuid uuid(value);
  return !uuid.isNull() && value == uuid.toString(QUuid::WithoutBraces);
}
}
SessionJournal::SessionJournal(const QString &server_key, const Config &config, QString directory) {
  if (server_key.isEmpty()) fail("Cannot identify the verified SSH server");
  if (directory.isEmpty()) directory = QStandardPaths::writableLocation(QStandardPaths::GenericDataLocation) + "/rosetch/sessions";
  if (!QDir().mkpath(directory) || !QFile::setPermissions(directory, QFile::ReadOwner | QFile::WriteOwner | QFile::ExeOwner))
    fail("Cannot create private RosEtch session directory");
  const QJsonObject target{{"server_key", server_key}, {"container", config.container}};
  const auto key = QCryptographicHash::hash(QJsonDocument(target).toJson(QJsonDocument::Compact), QCryptographicHash::Sha256).toHex();
  path_ = QDir(directory).filePath(QString::fromLatin1(key) + ".json");
  lock_ = std::make_unique<QLockFile>(path_ + ".lock");
  // Never evict a living owner merely because its session is old.
  lock_->setStaleLockTime(0);
  if (!lock_->tryLock(0)) fail("Another RosEtch client owns this robot/container, or its ownership lock cannot be acquired. Close that client before reconnecting.");
  identity_ = target;
  identity_["container_control"] = QJsonArray::fromStringList(config.container_control);
  identity_["container_exec"] = QJsonArray::fromStringList(config.container_exec);
  if (!QFile::exists(path_)) return;
  QFile file(path_);
  if (!file.open(QIODevice::ReadOnly)) fail("Cannot read RosEtch session record; map selection is blocked");
  QJsonParseError error;
  const auto document = QJsonDocument::fromJson(file.readAll(), &error);
  const auto record = document.object();
  auto phase = record["phase"].toString();
  const auto session = record["session"].toString();
  const bool legacy = record["version"] == QJsonValue(1);
  if (error.error != QJsonParseError::NoError || !document.isObject() || (!legacy && record["version"] != QJsonValue(2)) ||
      record["identity"] != QJsonValue(identity_) || !validUuid(session) ||
      !(phase == "running" || (!legacy && phase == "launching") || phase == "cleanup_started" || phase == "cleanup_failed" || phase == "cleanup_confirmed"))
    fail("Invalid or incompatible RosEtch session record. Restore the original container execution settings; otherwise reboot the robot and archive the record before reconnecting.");
  // Version 1 recorded "running" before sending the detached launch. Neither
  // that phase nor an old cleanup confirmation proves that launch has settled.
  if (legacy && phase == "running") phase = "launching";
  if (legacy && phase == "cleanup_confirmed") phase = "cleanup_failed";
  session_ = session; phase_ = phase;
}
void SessionJournal::save(const QString &session, const QString &phase) {
  QSaveFile file(path_);
  file.setDirectWriteFallback(false);
  const QJsonObject record{{"version", 2}, {"identity", identity_}, {"session", session}, {"phase", phase}};
  const auto bytes = QJsonDocument(record).toJson(QJsonDocument::Compact);
  if (!file.open(QIODevice::WriteOnly) || !file.setPermissions(QFile::ReadOwner | QFile::WriteOwner) ||
      file.write(bytes) != bytes.size() || !file.commit()) fail("Cannot atomically save RosEtch session ownership; operation blocked");
  session_ = session; phase_ = phase;
}
void SessionJournal::begin(const QString &session) {
  if (!validUuid(session)) fail("Invalid RosEtch session UUID");
  if (!session_.isEmpty() && phase_ != "cleanup_confirmed") fail("Previous session cleanup is unconfirmed. Reboot the robot and restart RosEtch.");
  save(session, "launching"); cleanup_result_.reset();
}
void SessionJournal::launchConfirmed() {
  if (session_.isEmpty() || phase_ != "launching" || cleanup_result_)
    fail("No pending RosEtch launch to confirm");
  save(session_, "running");
}
void SessionJournal::removeConfirmed() {
  if (QFile::exists(path_) && !QFile::remove(path_)) fail("Cleanup was confirmed but its workstation record cannot be removed; operation blocked");
}
bool SessionJournal::cleanup(const std::function<bool(const QString &)> &stop) {
  if (session_.isEmpty()) return true;
  if (cleanup_result_) return *cleanup_result_;
  cleanup_result_ = false;
  if (phase_ == "cleanup_started" || phase_ == "cleanup_failed") return false;
  if (phase_ == "cleanup_confirmed") { removeConfirmed(); cleanup_result_ = true; return true; }
  const bool launch_confirmed = phase_ == "running";
  // Persist the attempt before signalling. A crash here must not cause a retry.
  save(session_, "cleanup_started");
  bool confirmed = false;
  try {
    // Always attempt to stop existing tagged processes. An empty scan cannot
    // rule out a detached exec that is still pending outside the container.
    const bool stopped = stop(session_);
    confirmed = stopped && launch_confirmed;
  } catch (...) { save(session_, "cleanup_failed"); throw; }
  save(session_, confirmed ? "cleanup_confirmed" : "cleanup_failed");
  if (confirmed) removeConfirmed();
  cleanup_result_ = confirmed;
  return confirmed;
}
}
