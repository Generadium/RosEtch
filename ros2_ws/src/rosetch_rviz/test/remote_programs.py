"""Execute the new in-memory discovery and cleanup programs on local fixtures."""
import contextlib
import io
import json
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import tempfile
import types
import unittest
from unittest import mock
import uuid

source = Path(sys.argv.pop(1)).read_text()
discovery = source.split('R"DISCOVER(', 1)[1].split(')DISCOVER"', 1)[0]
stop = source.split('R"STOP(', 1)[1].split(')STOP"', 1)[0]


class Discovery(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.maps = Path(directory.name, 'maps')
        self.maps.mkdir()

    def discover(self, compiled=False):
        program = discovery.replace('/home/ubuntu/ros2_ws/src/slam/maps', str(self.maps))
        packages = types.ModuleType('ament_index_python.packages')
        packages.get_package_share_directory = lambda name: str(self.maps.parent)
        modules = {'ament_index_python': types.ModuleType('ament_index_python'),
                   'ament_index_python.packages': packages}
        output = io.StringIO()
        with mock.patch.dict(os.environ, need_compile=str(compiled)), mock.patch.dict(sys.modules, modules), contextlib.redirect_stdout(output):
            exec(compile(program, '<discovery>', 'exec'), {})
        return json.loads(output.getvalue().split('ROSETCH_MAPS=', 1)[1])

    def save(self, name, image, mode='trinary', signature=b'P5'):
        Path(self.maps, name + '.yaml').write_text(json.dumps({'mode': mode, 'image': image}))
        Path(self.maps, image).write_bytes(signature)

    def test_sorted_names_and_both_package_directory_modes(self):
        self.save('z', 'different.PgM', signature=b'P2')
        self.save('a', 'a.PGM')
        for compiled in (True, False):
            result = self.discover(compiled)
            self.assertEqual([item['name'] for item in result], ['a', 'z'])
            self.assertEqual(result[1]['yaml'], str(self.maps / 'z.yaml'))

    def test_only_mapping_trinary_existing_pgm_with_signature_is_listed(self):
        self.save('raw', 'raw.pgm', mode='raw')
        self.save('png', 'png.png')
        self.save('broken', 'broken.pgm', signature=b'P9')
        (self.maps / 'list.yaml').write_text('[1, 2, 3]')
        (self.maps / 'invalid.yaml').write_text('a: [')
        self.save('absent', 'absent.pgm')
        (self.maps / 'absent.pgm').unlink()
        self.assertEqual(self.discover(), [])

    def test_basenames_keep_unicode_and_shell_metacharacters(self):
        self.save('部屋', 'room.pgm')
        self.save('floor;$(literal)', 'floor.pgm')
        self.assertEqual([item['name'] for item in self.discover()], ['floor;$(literal)', '部屋'])


class Cleanup(unittest.TestCase):
    def spawn(self, session, ignore=False):
        program = """
import json, os, signal, subprocess, sys, time
if sys.argv[1] == 'ignore':
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    print(json.dumps([os.getpid()]), flush=True)
    time.sleep(120)
else:
    child = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(120)'],
                             start_new_session=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    print(json.dumps([os.getpid(), child.pid]), flush=True)
    try:
        time.sleep(120)
    finally:
        child.terminate()
        child.wait()
"""
        process = subprocess.Popen([sys.executable, '-c', program, 'ignore' if ignore else 'normal'],
                                   env=dict(os.environ, ROSETCH_SESSION_ID=session), text=True,
                                   start_new_session=True, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
        self.addCleanup(self.reap, process)
        self.assertTrue(select.select([process.stdout], [], [], 3)[0])
        pids = json.loads(process.stdout.readline())
        for pid in pids:
            self.addCleanup(self.kill_owned, pid, session)
        return process, pids

    @staticmethod
    def reap(process):
        if process.poll() is None:
            process.kill()
        process.wait(timeout=3)
        process.stdout.close()

    @staticmethod
    def kill_owned(pid, session):
        try:
            entry = ('ROSETCH_SESSION_ID=' + session).encode()
            if entry in Path('/proc', str(pid), 'environ').read_bytes().split(b'\0'):
                os.kill(pid, signal.SIGKILL)
        except (ProcessLookupError, FileNotFoundError):
            pass

    def run_stop(self, session):
        return subprocess.run([sys.executable, '-c', stop, session], text=True,
                              capture_output=True, timeout=13)

    def test_exact_session_tree_only_and_idempotent(self):
        session = str(uuid.uuid4())
        owned, _ = self.spawn(session)
        other, _ = self.spawn(session + '-other')
        result = self.run_stop(session)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stdout, 'ROSETCH_STOPPED=' + session + '\n')
        owned.wait(timeout=3)
        self.assertIsNone(other.poll())
        self.assertEqual(self.run_stop(session).returncode, 0)

    def test_signal_escalation_handles_unresponsive_owned_process(self):
        session = str(uuid.uuid4())
        owned, _ = self.spawn(session, ignore=True)
        result = self.run_stop(session)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(owned.wait(timeout=3), -signal.SIGKILL)

    def test_invalid_session_cannot_signal_processes(self):
        other, _ = self.spawn(str(uuid.uuid4()))
        for bad in ('', 'invalid', '----'):
            self.assertNotEqual(self.run_stop(bad).returncode, 0)
        self.assertIsNone(other.poll())


if __name__ == '__main__':
    unittest.main()
