#include "rosetch_rviz/ssh_worker.hpp"
#include <QThread>
#include <chrono>
#include <iostream>
#include <stdexcept>
namespace rosetch_rviz {
namespace {
using Clock = std::chrono::steady_clock;
void waitStep(Clock::time_point deadline) {
  if (Clock::now() >= deadline) throw std::runtime_error("SSH operation timed out");
  QThread::msleep(5);
}
QString serverKey(ssh_session session) {
  ssh_key key = nullptr;
  if (ssh_get_server_publickey(session, &key) != SSH_OK) throw std::runtime_error("Cannot read verified SSH host key");
  unsigned char *hash = nullptr; size_t length = 0;
  const int result = ssh_get_publickey_hash(key, SSH_PUBLICKEY_HASH_SHA256, &hash, &length);
  ssh_key_free(key);
  if (result != SSH_OK) { ssh_clean_pubkey_hash(&hash); throw std::runtime_error("Cannot fingerprint verified SSH host key"); }
  const auto fingerprint = QString::fromLatin1(QByteArray(reinterpret_cast<char *>(hash), static_cast<int>(length)).toHex());
  ssh_clean_pubkey_hash(&hash);
  return fingerprint;
}
}
SshWorker::~SshWorker() { disconnect(); }
void SshWorker::disconnect() { if (session_) { ssh_disconnect(session_); ssh_free(session_); session_ = nullptr; } }
bool SshWorker::connected() const { return session_ && ssh_is_connected(session_); }
void SshWorker::connectRobot(const QString &host, const QString &username, int port, QByteArray &password) {
  struct Wipe { QByteArray &value; ~Wipe() { eraseSecret(value); } } wipe{password};
  if (journal_ && !journal_->session().isEmpty() && !cleanup_result_.value_or(false))
    throw std::runtime_error("Previous session cleanup is unconfirmed. Reboot the robot and restart RosEtch.");
  journal_.reset(); navigation_session_.clear(); cleanup_result_.reset(); recovered_session_ = false;
  disconnect();
  session_ = ssh_new();
  if (!session_) throw std::runtime_error("Cannot allocate SSH session");
  long timeout = 5;
  const auto h = host.toUtf8(), u = username.toUtf8();
  if (ssh_options_set(session_, SSH_OPTIONS_HOST, h.constData()) != SSH_OK ||
      ssh_options_set(session_, SSH_OPTIONS_USER, u.constData()) != SSH_OK ||
      ssh_options_set(session_, SSH_OPTIONS_PORT, &port) != SSH_OK ||
      ssh_options_set(session_, SSH_OPTIONS_TIMEOUT, &timeout) != SSH_OK) {
    disconnect(); throw std::runtime_error("Cannot configure SSH session");
  }
  if (ssh_connect(session_) != SSH_OK) { const std::string error = ssh_get_error(session_); disconnect(); throw std::runtime_error("SSH connection failed: " + error); }
  if (ssh_session_is_known_server(session_) != SSH_KNOWN_HOSTS_OK) {
    disconnect(); throw std::runtime_error("SSH host key is unknown or changed. Verify the Pi's key with OpenSSH first.");
  }
  ssh_set_blocking(session_, 0);
  const auto deadline = Clock::now() + std::chrono::seconds(5);
  int rc;
  try {
    do { rc = ssh_userauth_password(session_, nullptr, password.constData()); if (rc == SSH_AUTH_AGAIN) waitStep(deadline); } while (rc == SSH_AUTH_AGAIN);
    if (rc != SSH_AUTH_SUCCESS) throw std::runtime_error("SSH password authentication failed");
  } catch (...) { disconnect(); throw; }
  eraseSecret(password);
  // Authentication and host-key trust precede any ownership or recovery action.
  journal_ = std::make_unique<SessionJournal>(serverKey(session_), config_);
  const auto inspect = command(commandWords(config_.container_control + QStringList{"inspect", "--format", "{{.State.Running}}", config_.container}));
  if (inspect.exit_code != 0) throw std::runtime_error("Container inspection failed: " + inspect.error.toStdString());
  if (inspect.output.trimmed() == "false") {
    const auto start = command(commandWords(config_.container_control + QStringList{"start", config_.container}));
    if (start.exit_code != 0) throw std::runtime_error("Container startup failed: " + start.error.toStdString());
    const auto verify = command(commandWords(config_.container_control + QStringList{"inspect", "--format", "{{.State.Running}}", config_.container}));
    if (verify.exit_code != 0 || verify.output.trimmed() != "true") throw std::runtime_error("Container did not enter running state");
  } else if (inspect.output.trimmed() != "true") throw std::runtime_error("Unexpected container state");
  if (!journal_->session().isEmpty()) {
    navigation_session_ = journal_->session(); recovered_session_ = true;
    if (!cleanup()) throw std::runtime_error("Previous RosEtch session cleanup is unconfirmed and will not be retried. Reboot the robot; after verifying it is stopped, archive its workstation session record before reconnecting.");
  }
}
RemoteResult SshWorker::command(const QString &text, int timeout_seconds) {
  if (!connected()) throw std::runtime_error("SSH is disconnected");
  const auto deadline = Clock::now() + std::chrono::seconds(timeout_seconds);
  ssh_channel channel = ssh_channel_new(session_);
  if (!channel) throw std::runtime_error("Cannot allocate SSH channel");
  struct Guard { ssh_channel value; ~Guard() { ssh_channel_free(value); } } guard{channel};
  auto retry = [&](auto operation) {
    int rc;
    do { rc = operation(); if (rc == SSH_AGAIN) waitStep(deadline); } while (rc == SSH_AGAIN);
    if (rc != SSH_OK) throw std::runtime_error("SSH channel failed: " + std::string(ssh_get_error(session_)));
  };
  retry([&] { return ssh_channel_open_session(channel); });
  const auto bytes = text.toUtf8();
  retry([&] { return ssh_channel_request_exec(channel, bytes.constData()); });
  retry([&] { return ssh_channel_send_eof(channel); });
  RemoteResult result;
  char buffer[16384];
  while (true) {
    bool read_any = false;
    for (int stream = 0; stream < 2; ++stream) {
      int n;
      do {
        n = ssh_channel_read_nonblocking(channel, buffer, sizeof(buffer), stream);
        if (n == SSH_ERROR) throw std::runtime_error("SSH channel read failed");
        if (n > 0) {
          read_any = true;
          (stream == 0 ? result.output : result.error).append(buffer, n);
          if (result.output.size() + result.error.size() > 4 * 1024 * 1024) throw std::runtime_error("Remote output exceeds 4 MiB");
        }
        if (Clock::now() >= deadline) throw std::runtime_error("Remote command timed out");
      } while (n > 0);
    }
    if (ssh_channel_is_eof(channel) && !read_any) break;
    waitStep(deadline);
  }
  while ((result.exit_code = ssh_channel_get_exit_status(channel)) == -1) {
    if (!ssh_is_connected(session_)) throw std::runtime_error("SSH connection lost before exit status");
    ssh_event event = ssh_event_new();
    if (event) { ssh_event_add_session(event, session_); ssh_event_dopoll(event, 0); ssh_event_free(event); }
    waitStep(deadline);
  }
  return result;
}
QVector<SavedMap> SshWorker::discover() {
  const auto result = command(discoveryCommand(config_));
  if (result.exit_code != 0) throw std::runtime_error("Map discovery failed: " + result.error.toStdString());
  return parseMaps(result.output);
}
void SshWorker::start(const QString &yaml, const QString &session) {
  navigation_session_ = session; cleanup_result_.reset();
  if (!journal_) throw std::runtime_error("No authenticated session ownership; navigation startup blocked");
  journal_->begin(session);
  const auto result = command(startupCommand(config_, yaml, session));
  if (result.exit_code != 0) throw std::runtime_error("Navigation startup failed: " + result.error.toStdString());
  journal_->launchConfirmed();
}
bool SshWorker::cleanup() {
  if (navigation_session_.isEmpty()) return true;
  if (cleanup_result_) return *cleanup_result_;
  cleanup_result_ = false;
  try {
    if (journal_ && journal_->session() == navigation_session_) {
      cleanup_result_ = journal_->cleanup([this](const QString &session) {
        std::cerr << "RosEtch cleanup starts for session " << session.toStdString() << std::endl;
        const auto result = command(cleanupCommand(config_, session), 15);
        return cleanupConfirmed(result.exit_code, result.output, session);
      });
    }
  } catch (const std::exception &error) { std::cerr << "RosEtch cleanup: " << error.what() << std::endl; }
  std::cerr << "RosEtch cleanup " << (*cleanup_result_ ? "confirmed" : "failed") << " for session " << navigation_session_.toStdString() << std::endl;
  return *cleanup_result_;
}
}
