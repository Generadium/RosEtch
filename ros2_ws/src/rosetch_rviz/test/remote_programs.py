"""Execute the actual embedded helpers against isolated temporary fixtures."""
import json
import os
import pathlib
import shlex
import signal
import subprocess
import sys
import tempfile
import time
import unittest

FIXTURE = sys.argv.pop(1)


def program(mode):
    return subprocess.check_output([FIXTURE, mode], text=True)


class RemotePrograms(unittest.TestCase):
    def test_map_filter_and_sorted_names(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            (root / 'maps').mkdir()
            maps = root / 'maps'
            for name, image, mode in [('z last', 'tiny.PGM', 'trinary'),
                                       ('a first', 'good.pgm', 'trinary'),
                                       ('wrong mode', 'good.pgm', 'scale'),
                                       ('bad signature', 'bad.pgm', 'trinary'),
                                       ('missing', 'missing.pgm', 'trinary'),
                                       ('extension', 'good.png', 'trinary')]:
                (maps / (name + '.yaml')).write_text(json.dumps({'image': image, 'mode': mode}))
            (maps / 'broken.yaml').write_text('[broken')
            (maps / 'list.yaml').write_text('[]')
            (maps / 'tiny.PGM').write_bytes(b'P5')  # Specification requires only the signature.
            (maps / 'good.pgm').write_bytes(b'P2\n1 1\n255\n0\n')
            (maps / 'bad.pgm').write_bytes(b'XX')
            (maps / 'good.png').write_bytes(b'P5')
            (root / 'ament_index_python').mkdir()
            (root / 'ament_index_python/__init__.py').write_text('')
            (root / 'ament_index_python/packages.py').write_text(
                'def get_package_share_directory(name):\n    assert name == "slam"\n    return ' + repr(str(root)) + '\n')
            env = dict(os.environ, need_compile='True', PYTHONPATH=str(root))
            out = subprocess.check_output([sys.executable, '-c', program('discovery')], env=env, text=True)
            entries = json.loads(out.removeprefix('ROSETCH_MAPS='))
            self.assertEqual([e['name'] for e in entries], ['a first', 'z last'])
            self.assertTrue(all(pathlib.Path(e['yaml']).is_absolute() for e in entries))

    def test_startup_preserves_single_map_argument_and_session(self):
        words = shlex.split(program('startup'))
        self.assertEqual(words[:5], ['docker', 'exec', '-u', 'ubuntu', '--detach'])
        self.assertIn('ROSETCH_SESSION_ID=test-session', words)
        shell = words[-1]
        launch = shlex.split(shell.split('exec ros2 launch ', 1)[1])
        self.assertEqual(launch[-1], "map:=/maps/lab 'west'; $(false).yaml")
        self.assertIn('exec </dev/null > /tmp/rosetch_navigation.log 2>&1', shell)
        self.assertLess(shell.index('setup.bash'), shell.index('.typerc'))
        self.assertNotIn('use_teb:=', shell)

    def test_cleanup_exact_ownership_and_confirmation(self):
        session = 'rosetch-test-' + str(os.getpid())
        children = []
        try:
            for tag in [session, session + '-other']:
                children.append(subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(60)'],
                                                  env=dict(os.environ, ROSETCH_SESSION_ID=tag),
                                                  stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))
            out = subprocess.check_output([sys.executable, '-c', program('cleanup'), session], text=True, timeout=12)
            self.assertEqual(out, 'ROSETCH_STOPPED=' + session + '\n')
            children[0].wait(timeout=2)
            self.assertIsNone(children[1].poll())
        finally:
            for child in children:
                if child.poll() is None:
                    child.kill()
                child.wait()

    def test_cleanup_escalates_ignored_signals_within_deadline(self):
        session = 'rosetch-stubborn-' + str(os.getpid())
        child = subprocess.Popen(
            [sys.executable, '-c',
             'import signal,time; signal.signal(signal.SIGINT, signal.SIG_IGN); '
             'signal.signal(signal.SIGTERM, signal.SIG_IGN); print("ready", flush=True); time.sleep(60)'],
            env=dict(os.environ, ROSETCH_SESSION_ID=session), stdout=subprocess.PIPE, text=True)
        try:
            self.assertEqual(child.stdout.readline().strip(), 'ready')
            started = time.monotonic()
            out = subprocess.check_output([sys.executable, '-c', program('cleanup'), session], text=True, timeout=12)
            elapsed = time.monotonic() - started
            self.assertEqual(out, 'ROSETCH_STOPPED=' + session + '\n')
            self.assertGreaterEqual(elapsed, 8)
            self.assertLess(elapsed, 12)
            self.assertEqual(child.wait(timeout=2), -signal.SIGKILL)
        finally:
            if child.poll() is None:
                child.kill()
            child.wait()
            child.stdout.close()


if __name__ == '__main__':
    unittest.main()
