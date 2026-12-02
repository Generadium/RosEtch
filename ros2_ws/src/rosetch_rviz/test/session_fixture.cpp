#include "rosetch_rviz/session_journal.hpp"
#include <QCoreApplication>
#include <cstdlib>
#include <iostream>
using namespace rosetch_rviz;
int main(int argc, char **argv) {
  QCoreApplication application(argc, argv);
  if (argc != 4) return 2;
  SessionJournal journal("verified-test-server", Config{}, QString::fromLocal8Bit(argv[1]));
  journal.begin(QString::fromLocal8Bit(argv[2]));
  const QString mode = QString::fromLocal8Bit(argv[3]);
  if (mode != "launching") journal.launchConfirmed();
  if (mode == "cleanup_crash") journal.cleanup([](const QString &) { std::_Exit(0); return false; });
  if (mode == "hold") { std::cout << "ready" << std::endl; std::cin.get(); return 0; }
  // Leave the lock file as well as the record, as a real crash would.
  std::_Exit(0);
}
