#pragma once
#include "rosetch_rviz/ssh_worker.hpp"
#include <QRegularExpression>
#include <QThread>
#include <atomic>
#include <memory>
#include <mutex>
#include <vector>

struct TransportTrace {
  std::mutex mutex;
  std::vector<QString> commands;
  QString host,user;
  int port{0};
  std::atomic<bool> auth_ok{true};
  std::atomic<int> fail_operation{0},cleanup_reply{0},cleanup_delay_ms{0};
  std::atomic<int> command_count{0};
  QStringList recorded() {
    const std::lock_guard<std::mutex> lock(mutex);
    QStringList result; for (const auto &c:commands) result.push_back(c); return result;
  }
};
class FakeTransport : public rosetch_rviz::SshWorker {
  std::shared_ptr<TransportTrace> trace_;
public:
  explicit FakeTransport(std::shared_ptr<TransportTrace> trace) : trace_(std::move(trace)) {}
  void authenticate(rosetch_rviz::Credentials credentials) override {
    {
      const std::lock_guard<std::mutex> lock(trace_->mutex);
      trace_->host=credentials.host; trace_->user=credentials.user; trace_->port=credentials.port;
    }
    Q_EMIT authenticationFinished(trace_->auth_ok,trace_->auth_ok?"SSH authenticated":"Authentication rejected");
  }
  void execute(quint64 id,const QString &command,int =15000) override {
    {
      const std::lock_guard<std::mutex> lock(trace_->mutex); trace_->commands.push_back(command);
    }
    const int number=++trace_->command_count;
    if (trace_->fail_operation==number) {Q_EMIT commandFinished(id,-1,{},"Simulated transport loss"); return;}
    QByteArray output;
    if (command.contains("ROSETCH_STOPPED=")) {
      QThread::msleep(trace_->cleanup_delay_ms);
      const QString uuid=QRegularExpression("[0-9a-f]{8}-(?:[0-9a-f]{4}-){3}[0-9a-f]{12}").match(command).captured();
      output="ROSETCH_STOPPED="+uuid.toUtf8();
      if (trace_->cleanup_reply!=1) output+='\n';
      if (trace_->cleanup_reply==2) output.prepend("wrong-prefix");
      if (trace_->cleanup_reply==3) {Q_EMIT commandFinished(id,1,output,"Failed cleanup"); return;}
    } else if (command.contains("ROSETCH_MAPS=")) {
      output="ROSETCH_MAPS=[{\"name\":\"lab\",\"yaml\":\"/home/ubuntu/ros2_ws/src/slam/maps/lab.yaml\"}]\n";
    }
    Q_EMIT commandFinished(id,0,output,{});
  }
};
