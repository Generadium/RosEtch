#include "rosetch_rviz/remote_commands.hpp"
#include <QDir>
#include <QJsonDocument>
#include <QJsonArray>
#include <stdexcept>
namespace rosetch_rviz {
QString shellQuote(const QString &value) { QString s = value; s.replace("'", "'\"'\"'"); return "'" + s + "'"; }
QString commandWords(const QStringList &words) {
  QStringList quoted;
  for (const auto &word : words) quoted << shellQuote(word);
  return quoted.join(' ');
}
QString environmentShell(const Config &c, const QString &body) {
  QString script = "set -e\n";
  for (const auto &file : c.setup_files) script += "source " + shellQuote(file) + "\n";
  script += "export ROS_DOMAIN_ID=" + shellQuote(QString::number(c.ros_domain_id)) + "\n";
  script += "export need_compile=" + shellQuote(c.need_compile ? "True" : "False") + "\n";
  for (auto it = c.remote_environment.begin(); it != c.remote_environment.end(); ++it) script += "export " + it.key() + "=" + shellQuote(it.value()) + "\n";
  return script + body;
}
QString containerCommand(const Config &c, const QString &body, const QStringList &options) {
  return commandWords(c.container_exec + options + QStringList{c.container, "bash", "--noprofile", "--norc", "-c", body});
}
QString discoveryProgram() { return QString::fromUtf8(R"PY(
import json, os, pathlib, yaml
if os.environ.get('need_compile') == 'True':
    from ament_index_python.packages import get_package_share_directory
    directory = pathlib.Path(get_package_share_directory('slam')) / 'maps'
else:
    directory = pathlib.Path('/home/ubuntu/ros2_ws/src/slam/maps')
maps = []
for candidate in sorted(directory.glob('*.yaml')):
    try:
        data = yaml.safe_load(candidate.read_text())
        if not isinstance(data, dict) or data.get('mode') != 'trinary':
            continue
        image = data.get('image')
        if not isinstance(image, str) or not image:
            continue
        image = candidate.parent / image
        if image.suffix.lower() != '.pgm' or not image.is_file():
            continue
        with image.open('rb') as stream:
            if stream.read(2) not in (b'P2', b'P5'):
                continue
        maps.append({'name': candidate.stem, 'yaml': os.path.abspath(str(candidate))})
    except (OSError, ValueError, yaml.YAMLError):
        continue
print('ROSETCH_MAPS=' + json.dumps(maps), flush=True)
)PY"); }
QString cleanupProgram() { return QString::fromUtf8(R"PY(
import os, pathlib, signal, sys, time
session = sys.argv[1]
tag = ('ROSETCH_SESSION_ID=' + session).encode()
def owned(pid):
    try:
        return tag in (pathlib.Path('/proc') / str(pid) / 'environ').read_bytes().split(b'\0')
    except (FileNotFoundError, ProcessLookupError, PermissionError):
        return False
def targets():
    result = []
    for path in pathlib.Path('/proc').iterdir():
        if path.name.isdigit() and int(path.name) != os.getpid() and owned(int(path.name)):
            result.append(int(path.name))
    return result
for sig, seconds in ((signal.SIGINT, 6), (signal.SIGTERM, 2), (signal.SIGKILL, 1)):
    deadline = time.monotonic() + seconds
    signalled = set()
    while True:
        pids = targets()
        if not pids:
            print('ROSETCH_STOPPED=' + session, flush=True)
            sys.exit(0)
        for pid in pids:
            try:
                if pid not in signalled and owned(pid):
                    os.kill(pid, sig)
                    signalled.add(pid)
            except ProcessLookupError:
                pass
        if time.monotonic() >= deadline:
            break
        time.sleep(min(0.05, max(0, deadline - time.monotonic())))
if targets():
    sys.exit(1)
print('ROSETCH_STOPPED=' + session, flush=True)
)PY"); }
QString discoveryCommand(const Config &c) { return containerCommand(c, environmentShell(c, "exec python3 -c " + shellQuote(discoveryProgram()))); }
QString startupCommand(const Config &c, const QString &yaml, const QString &session) {
  const auto launch = "exec ros2 launch /home/ubuntu/ros2_ws/src/navigation/launch/include/bringup.launch.py " + shellQuote("map:=" + yaml);
  return containerCommand(c, "exec </dev/null > /tmp/rosetch_navigation.log 2>&1\n" + environmentShell(c, launch), {"--detach", "--env", "ROSETCH_SESSION_ID=" + session});
}
QString cleanupCommand(const Config &c, const QString &session) {
  return containerCommand(c, "exec python3 -c " + shellQuote(cleanupProgram()) + " " + shellQuote(session));
}
QVector<SavedMap> parseMaps(const QByteArray &output) {
  for (const auto &line : output.split('\n')) {
    if (!line.startsWith("ROSETCH_MAPS=")) continue;
    QJsonParseError error;
    const auto doc = QJsonDocument::fromJson(line.mid(13), &error);
    if (error.error != QJsonParseError::NoError || !doc.isArray()) throw std::runtime_error("Malformed map discovery response");
    QVector<SavedMap> result;
    for (const auto &entry : doc.array()) {
      if (!entry.isObject()) continue;
      const auto obj = entry.toObject();
      if (!obj["name"].isString() || !obj["yaml"].isString()) continue;
      const auto name = obj["name"].toString(), yaml = obj["yaml"].toString();
      if (name.trimmed().isEmpty() || !QDir::isAbsolutePath(yaml) || yaml.contains(QChar(0)) || name.contains(QChar(0))) continue;
      result.push_back({name, yaml});
    }
    return result;
  }
  throw std::runtime_error("No ROSETCH_MAPS response from robot");
}
bool cleanupConfirmed(int code, const QByteArray &output, const QString &session) {
  if (code != 0) return false;
  const auto token = ("ROSETCH_STOPPED=" + session).toUtf8();
  const auto lines = output.split('\n');
  for (int i = 0; i + 1 < lines.size(); ++i) if (lines[i] == token) return true;
  return false;
}
}
