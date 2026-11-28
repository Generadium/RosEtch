#pragma once
#include "rosetch_rviz/ssh_worker.hpp"
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QRegularExpression>

class FakeSshWorker : public rosetch_rviz::SshWorker {
public:
  void connectToHost(QString, int, QString, QString) override {
    if (qEnvironmentVariableIsSet("ROSETCH_TEST_AUTH_FAIL"))
      Q_EMIT authenticated(false, "SSH password authentication failed.");
    else
      Q_EMIT authenticated(true, "SSH authenticated.");
  }
  void execute(QString command) override {
    const auto log = qgetenv("ROSETCH_TEST_LOG");
    if (!log.isEmpty()) {
      QFile file(QString::fromUtf8(log));
      if (file.open(QIODevice::Append)) {
        QJsonArray args; args.append(command);
        file.write(QJsonDocument(args).toJson(QJsonDocument::Compact) + '\n');
      }
    }
    if (qEnvironmentVariableIsSet("ROSETCH_TEST_SSH_FAIL")) {
      Q_EMIT completed(1, {}, "mock SSH failure"); return;
    }
    QByteArray output;
    if (command.contains("ROSETCH_STOPPED=")) {
      if (qEnvironmentVariableIsSet("ROSETCH_TEST_CLEANUP_FAIL")) {
        Q_EMIT completed(1, {}, "mock cleanup failure");
        return;
      }
      const auto match = QRegularExpression(
          "[0-9a-f]{8}-(?:[0-9a-f]{4}-){3}[0-9a-f]{12}").match(command);
      output = "ROSETCH_STOPPED=" + match.captured().toUtf8() + '\n';
    } else if (command.contains("python3 -c"))
      output = "ROSETCH_MAPS=[{\"name\":\"room\",\"yaml_path\":\"/maps/room.yaml\"}]\n";
    Q_EMIT completed(0, output, {});
  }
};
