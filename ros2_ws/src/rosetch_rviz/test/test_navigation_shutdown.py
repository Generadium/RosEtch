"""Run the production cleanup program against local, tagged process fixtures."""
import json
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import time
import unittest
import uuid

SOURCE = Path(sys.argv.pop(1)).read_text()
PROGRAM = SOURCE.split('R"CLEANUP(', 1)[1].split(')CLEANUP"', 1)[0]

TREE = """
import json, os, subprocess, sys, time
child = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(120)'],
                         start_new_session=True, stdout=subprocess.DEVNULL,
                         stderr=subprocess.DEVNULL)
print(json.dumps([os.getpid(), child.pid]), flush=True)
try:
    time.sleep(120)
finally:
    child.terminate()
    child.wait()
"""
IGNORE_SIGNALS = """
import os, json, signal, time
signal.signal(signal.SIGINT, signal.SIG_IGN)
signal.signal(signal.SIGTERM, signal.SIG_IGN)
print(json.dumps([os.getpid()]), flush=True)
time.sleep(120)
"""


class ShutdownTest(unittest.TestCase):
    def spawn(self, session, program=TREE):
        env = dict(os.environ, ROSETCH_SESSION_ID=session)
        process = subprocess.Popen(
            [sys.executable, '-c', program], env=env, text=True,
            start_new_session=True, stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL)
        self.addCleanup(self.stop_process, process)
        readable, _, _ = select.select([process.stdout], [], [], 3)
        self.assertTrue(readable, 'Fixture did not start')
        pids = json.loads(process.stdout.readline())
        for pid in pids:
            self.addCleanup(self.stop_tagged_pid, pid, session)
        return process, pids

    @staticmethod
    def stop_process(process):
        if process.poll() is None:
            process.kill()
        process.wait(timeout=3)
        process.stdout.close()

    @staticmethod
    def stop_tagged_pid(pid, session):
        try:
            tag = ('ROSETCH_SESSION_ID=' + session).encode()
            if tag in Path('/proc', str(pid), 'environ').read_bytes().split(b'\0'):
                os.kill(pid, signal.SIGKILL)
        except (FileNotFoundError, ProcessLookupError):
            pass

    @staticmethod
    def alive(pid):
        try:
            stat = Path('/proc', str(pid), 'stat').read_text()
            return stat.rsplit(')', 1)[1].split()[0] != 'Z'
        except FileNotFoundError:
            return False

    def cleanup(self, session):
        return subprocess.run([sys.executable, '-c', PROGRAM, session],
                              capture_output=True, text=True, timeout=13)

    def test_stops_owned_tree_and_preserves_another_session(self):
        session = str(uuid.uuid4())
        owned, owned_pids = self.spawn(session)
        unrelated, unrelated_pids = self.spawn(str(uuid.uuid4()))
        result = self.cleanup(session)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('ROSETCH_STOPPED=' + session, result.stdout)
        owned.wait(timeout=3)
        self.assertTrue(all(not self.alive(pid) for pid in owned_pids))
        self.assertIsNone(unrelated.poll())
        self.assertTrue(all(self.alive(pid) for pid in unrelated_pids))

    def test_cleanup_is_idempotent(self):
        session = str(uuid.uuid4())
        process, _ = self.spawn(session)
        self.assertEqual(self.cleanup(session).returncode, 0)
        process.wait(timeout=3)
        self.assertEqual(self.cleanup(session).returncode, 0)

    def test_ignored_signals_escalate_to_kill(self):
        session = str(uuid.uuid4())
        process, _ = self.spawn(session, IGNORE_SIGNALS)
        started = time.monotonic()
        result = self.cleanup(session)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertGreaterEqual(time.monotonic() - started, 8)
        self.assertEqual(process.wait(timeout=3), -signal.SIGKILL)

    def test_invalid_session_does_not_signal_any_process(self):
        process, _ = self.spawn(str(uuid.uuid4()))
        for session in ('', 'not-a-session'):
            self.assertNotEqual(self.cleanup(session).returncode, 0)
            self.assertIsNone(process.poll())


if __name__ == '__main__':
    unittest.main()
