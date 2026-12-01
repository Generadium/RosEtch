#pragma once
#include "rosetch_rviz/config.hpp"
#include <QVector>
namespace rosetch_rviz {
struct SavedMap { QString name, yaml; };
QString shellQuote(const QString &value);
QString commandWords(const QStringList &words);
QString environmentShell(const Config &config, const QString &body);
QString containerCommand(const Config &config, const QString &body, const QStringList &options = {});
QString discoveryProgram();
QString cleanupProgram();
QString discoveryCommand(const Config &config);
QString startupCommand(const Config &config, const QString &yaml, const QString &session);
QString cleanupCommand(const Config &config, const QString &session);
QVector<SavedMap> parseMaps(const QByteArray &output);
bool cleanupConfirmed(int exit_code, const QByteArray &output, const QString &session);
}
