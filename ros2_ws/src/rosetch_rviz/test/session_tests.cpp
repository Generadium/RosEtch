#include <gtest/gtest.h>
#include "rosetch_rviz/session_journal.hpp"
#include <QCoreApplication>
#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonDocument>
#include <QProcess>
#include <QTemporaryDir>
#include <QUuid>
using namespace rosetch_rviz;
namespace {
QString uuid() { return QUuid::createUuid().toString(QUuid::WithoutBraces); }
QString fixture() { return QCoreApplication::applicationDirPath() + "/session_fixture"; }
void beginRunning(SessionJournal &journal, const QString &id) {
  journal.begin(id);
  journal.launchConfirmed();
}
class SessionTest : public ::testing::Test {
protected:
  QTemporaryDir directory;
  static void SetUpTestSuite() {
    static int argc=1; static char name[]="session_tests"; static char *argv[]={name,nullptr};
    if (!QCoreApplication::instance()) new QCoreApplication(argc,argv);
  }
  void crash(const QString &id, const QString &mode="running") {
    QProcess child; child.start(fixture(), {directory.path(),id,mode});
    ASSERT_TRUE(child.waitForFinished(5000)) << child.errorString().toStdString();
    ASSERT_EQ(child.exitCode(),0) << child.readAllStandardError().toStdString();
  }
  QString recordPath() {
    const auto files=QDir(directory.path()).entryList({"*.json"},QDir::Files);
    EXPECT_EQ(files.size(),1); return files.isEmpty() ? QString() : QDir(directory.path()).filePath(files[0]);
  }
};
}
TEST_F(SessionTest, RecoversCrashedOwnerAndSignalsOnlyRecordedUuidOnce) {
  const auto id=uuid(); crash(id);
  {
    SessionJournal recovered("verified-test-server",Config{},directory.path());
    ASSERT_EQ(recovered.session(),id);
    int calls=0;
    auto stop=[&](const QString &session) { ++calls; EXPECT_EQ(session,id); return true; };
    EXPECT_TRUE(recovered.cleanup(stop)); EXPECT_TRUE(recovered.cleanup(stop)); EXPECT_EQ(calls,1);
    EXPECT_TRUE(QDir(directory.path()).entryList({"*.json"},QDir::Files).isEmpty());
  }
  SessionJournal next("verified-test-server",Config{},directory.path());
  EXPECT_TRUE(next.session().isEmpty());
}
TEST_F(SessionTest, LivingClientCannotBeTakenOverEvenWithAnOldLock) {
  QProcess child; child.start(fixture(), {directory.path(),uuid(),"hold"});
  ASSERT_TRUE(child.waitForReadyRead(5000)); ASSERT_EQ(child.readLine(),"ready\n");
  const auto locks=QDir(directory.path()).entryList({"*.lock"},QDir::Files); ASSERT_EQ(locks.size(),1);
  QFile lock(QDir(directory.path()).filePath(locks[0])); ASSERT_TRUE(lock.open(QIODevice::ReadWrite));
  ASSERT_TRUE(lock.setFileTime(QDateTime::currentDateTimeUtc().addSecs(-3600),QFileDevice::FileModificationTime)); lock.close();
  EXPECT_THROW(SessionJournal("verified-test-server",Config{},directory.path()),std::runtime_error);
  child.write("\n"); ASSERT_TRUE(child.waitForFinished(5000)); EXPECT_EQ(child.exitCode(),0);
}
TEST_F(SessionTest, FailedCleanupRemainsBlockedAcrossRestarts) {
  const auto id=uuid(); int calls=0;
  {
    SessionJournal owner("verified-test-server",Config{},directory.path()); beginRunning(owner,id);
    EXPECT_FALSE(owner.cleanup([&](const QString &session) { ++calls; EXPECT_EQ(session,id); return false; }));
    EXPECT_FALSE(owner.cleanup([&](const QString &) { ++calls; return true; }));
  }
  SessionJournal recovered("verified-test-server",Config{},directory.path());
  EXPECT_FALSE(recovered.cleanup([&](const QString &) { ++calls; return true; }));
  EXPECT_EQ(calls,1); EXPECT_EQ(recovered.session(),id);
  EXPECT_THROW(recovered.begin(uuid()),std::runtime_error);
}
TEST_F(SessionTest, InterruptedCleanupIsNotRetriedAfterCrash) {
  const auto id=uuid(); crash(id,"cleanup_crash");
  SessionJournal recovered("verified-test-server",Config{},directory.path());
  int calls=0; EXPECT_FALSE(recovered.cleanup([&](const QString &) { ++calls; return true; }));
  EXPECT_EQ(calls,0); EXPECT_EQ(recovered.session(),id); EXPECT_THROW(recovered.begin(uuid()),std::runtime_error);
}
TEST_F(SessionTest, CleanupExceptionPersistsFailureAndPreventsRetry) {
  {
    SessionJournal owner("verified-test-server",Config{},directory.path()); beginRunning(owner,uuid());
    EXPECT_THROW(owner.cleanup([](const QString &) -> bool { throw std::runtime_error("lost SSH"); }),std::runtime_error);
  }
  SessionJournal recovered("verified-test-server",Config{},directory.path());
  EXPECT_FALSE(recovered.cleanup([](const QString &) { ADD_FAILURE(); return true; }));
}
TEST_F(SessionTest, OtherVerifiedRobotsAndContainersHaveIndependentOwnership) {
  const auto first=uuid(), second=uuid(), third=uuid();
  SessionJournal a("verified-test-server",Config{},directory.path()); beginRunning(a,first);
  SessionJournal b("another-server",Config{},directory.path()); beginRunning(b,second);
  Config other; other.container="another-container";
  SessionJournal c("verified-test-server",other,directory.path()); beginRunning(c,third);
  EXPECT_TRUE(b.cleanup([&](const QString &id) { EXPECT_EQ(id,second); return true; }));
  EXPECT_EQ(a.session(),first); EXPECT_EQ(c.session(),third);
}
TEST_F(SessionTest, ChangedExecutionIdentityCannotRecoverOrEvadeActiveLock) {
  Config changed; changed.container_exec=QStringList{"docker","exec","-u","root"};
  {
    SessionJournal owner("verified-test-server",Config{},directory.path()); beginRunning(owner,uuid());
    EXPECT_THROW(SessionJournal("verified-test-server",changed,directory.path()),std::runtime_error);
  }
  EXPECT_THROW(SessionJournal("verified-test-server",changed,directory.path()),std::runtime_error);
}
TEST_F(SessionTest, MalformedRecordBlocksRecovery) {
  { SessionJournal owner("verified-test-server",Config{},directory.path()); beginRunning(owner,uuid()); }
  QFile file(recordPath()); ASSERT_TRUE(file.open(QIODevice::WriteOnly|QIODevice::Truncate)); file.write("{broken"); file.close();
  EXPECT_THROW(SessionJournal("verified-test-server",Config{},directory.path()),std::runtime_error);
}
TEST_F(SessionTest, RecordsArePrivateAndInvalidUuidsCannotBeLaunched) {
  SessionJournal owner("verified-test-server",Config{},directory.path());
  EXPECT_THROW(owner.begin("not-a-uuid"),std::runtime_error); EXPECT_TRUE(owner.session().isEmpty());
  owner.begin(uuid());
  const auto permissions=QFileInfo(recordPath()).permissions();
  EXPECT_FALSE(permissions & (QFile::ReadGroup|QFile::WriteGroup|QFile::ReadOther|QFile::WriteOther));
  EXPECT_THROW(owner.begin(uuid()),std::runtime_error);
  owner.launchConfirmed();
  EXPECT_TRUE(owner.cleanup([](const QString &) { return true; }));
  const auto next=uuid(); EXPECT_NO_THROW(owner.begin(next)); EXPECT_EQ(owner.session(),next);
}
TEST_F(SessionTest, ConfirmedOutcomeCanBeRetiredWithoutSignallingAgain) {
  { SessionJournal owner("verified-test-server",Config{},directory.path()); beginRunning(owner,uuid()); }
  QFile file(recordPath()); ASSERT_TRUE(file.open(QIODevice::ReadOnly));
  auto record=QJsonDocument::fromJson(file.readAll()).object(); file.close(); record["phase"]="cleanup_confirmed";
  ASSERT_TRUE(file.open(QIODevice::WriteOnly|QIODevice::Truncate)); file.write(QJsonDocument(record).toJson()); file.close();
  SessionJournal recovered("verified-test-server",Config{},directory.path());
  EXPECT_TRUE(recovered.cleanup([](const QString &) { ADD_FAILURE(); return false; }));
  EXPECT_FALSE(QFile::exists(file.fileName()));
}
TEST_F(SessionTest, StartupRecordWriteFailureDoesNotAdmitASession) {
  const auto root=directory.path()+"/records", parked=directory.path()+"/parked";
  SessionJournal owner("verified-test-server",Config{},root);
  ASSERT_TRUE(QDir().rename(root,parked));
  QFile blocker(root); ASSERT_TRUE(blocker.open(QIODevice::WriteOnly)); blocker.close();
  EXPECT_THROW(owner.begin(uuid()),std::runtime_error); EXPECT_TRUE(owner.session().isEmpty());
  EXPECT_TRUE(owner.cleanup([](const QString &) { ADD_FAILURE(); return false; }));
  EXPECT_TRUE(QFile::remove(root)); EXPECT_TRUE(QDir().rename(parked,root));
}
TEST_F(SessionTest, AttemptMustBePersistedBeforeAnyRemoteSignal) {
  const auto root=directory.path()+"/records", parked=directory.path()+"/parked", id=uuid();
  {
    SessionJournal owner("verified-test-server",Config{},root); beginRunning(owner,id);
    ASSERT_TRUE(QDir().rename(root,parked));
    QFile blocker(root); ASSERT_TRUE(blocker.open(QIODevice::WriteOnly)); blocker.close();
    EXPECT_THROW(owner.cleanup([](const QString &) { ADD_FAILURE(); return true; }),std::runtime_error);
    EXPECT_TRUE(QFile::remove(root)); EXPECT_TRUE(QDir().rename(parked,root));
  }
  // No command was issued, so the next owner may make the first real attempt.
  SessionJournal recovered("verified-test-server",Config{},root);
  EXPECT_TRUE(recovered.cleanup([&](const QString &session) { EXPECT_EQ(session,id); return true; }));
}
TEST_F(SessionTest, EmptyProcessScanCannotConfirmAnUnacknowledgedLaunch) {
  const auto id=uuid(); int calls=0;
  {
    SessionJournal owner("verified-test-server",Config{},directory.path()); owner.begin(id);
    auto empty_scan=[&](const QString &session) { ++calls; EXPECT_EQ(session,id); return true; };
    EXPECT_FALSE(owner.cleanup(empty_scan));
    EXPECT_FALSE(owner.cleanup(empty_scan));
    EXPECT_THROW(owner.launchConfirmed(),std::runtime_error);
    EXPECT_TRUE(QFile::exists(recordPath()));
  }
  SessionJournal recovered("verified-test-server",Config{},directory.path());
  EXPECT_EQ(recovered.session(),id);
  EXPECT_FALSE(recovered.cleanup([&](const QString &) { ++calls; return true; }));
  EXPECT_EQ(calls,1);
  EXPECT_THROW(recovered.begin(uuid()),std::runtime_error);
}
TEST_F(SessionTest, CrashDuringDetachedLaunchKeepsOwnershipAcrossRecovery) {
  const auto id=uuid(); crash(id,"launching");
  SessionJournal recovered("verified-test-server",Config{},directory.path());
  EXPECT_EQ(recovered.session(),id);
  int calls=0;
  EXPECT_FALSE(recovered.cleanup([&](const QString &session) { ++calls; EXPECT_EQ(session,id); return true; }));
  EXPECT_EQ(calls,1);
  EXPECT_TRUE(QFile::exists(recordPath()));
  EXPECT_THROW(recovered.begin(uuid()),std::runtime_error);
}
TEST_F(SessionTest, FailedAcknowledgementWriteCannotRetireLaunchOwnership) {
  const auto root=directory.path()+"/records", parked=directory.path()+"/parked", id=uuid();
  {
    SessionJournal owner("verified-test-server",Config{},root); owner.begin(id);
    ASSERT_TRUE(QDir().rename(root,parked));
    QFile blocker(root); ASSERT_TRUE(blocker.open(QIODevice::WriteOnly)); blocker.close();
    EXPECT_THROW(owner.launchConfirmed(),std::runtime_error);
    EXPECT_TRUE(QFile::remove(root)); EXPECT_TRUE(QDir().rename(parked,root));
    EXPECT_FALSE(owner.cleanup([](const QString &) { return true; }));
  }
  SessionJournal recovered("verified-test-server",Config{},root);
  EXPECT_EQ(recovered.session(),id);
  EXPECT_FALSE(recovered.cleanup([](const QString &) { ADD_FAILURE(); return true; }));
}
TEST_F(SessionTest, LegacyRecordsCannotProveThatDetachedLaunchSettled) {
  for (const auto &phase : {"running","cleanup_confirmed"}) {
    SCOPED_TRACE(phase);
    const auto root=directory.path()+"/"+phase, id=uuid();
    { SessionJournal owner("verified-test-server",Config{},root); beginRunning(owner,id); }
    const auto records=QDir(root).entryList({"*.json"},QDir::Files); ASSERT_EQ(records.size(),1);
    QFile file(QDir(root).filePath(records[0])); ASSERT_TRUE(file.open(QIODevice::ReadOnly));
    auto record=QJsonDocument::fromJson(file.readAll()).object(); file.close();
    record["version"]=1; record["phase"]=phase;
    ASSERT_TRUE(file.open(QIODevice::WriteOnly|QIODevice::Truncate)); file.write(QJsonDocument(record).toJson()); file.close();
    SessionJournal recovered("verified-test-server",Config{},root);
    EXPECT_FALSE(recovered.cleanup([](const QString &) { return true; }));
    EXPECT_TRUE(QFile::exists(file.fileName()));
    EXPECT_THROW(recovered.begin(uuid()),std::runtime_error);
  }
}
