"""Exercise the actual in-memory robot discovery program without a robot."""
import contextlib
import io
import json
import os
from pathlib import Path
import sys
import tempfile
import types
import unittest
from unittest.mock import patch

SOURCE = Path(sys.argv.pop(1)).read_text()
PROGRAM = SOURCE.split('R"PY(', 1)[1].split(')PY"', 1)[0]


class DiscoveryTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.directory = Path(self.temporary.name) / 'maps'
        self.directory.mkdir()

    def saved(self, name='room', mode='trinary', image='room.pgm'):
        (self.directory / f'{name}.yaml').write_text(
            f'mode: {mode}\nimage: {image}\nresolution: 0.05\norigin: [0, 0, 0]\n')
        (self.directory / image).write_bytes(b'P5\n2 2\n255\n\xff\xff\xff\xff')

    def discover(self, compiled=False):
        program = PROGRAM.replace('/home/ubuntu/ros2_ws/src/slam/maps', str(self.directory))
        package = types.ModuleType('ament_index_python.packages')
        package.get_package_share_directory = lambda name: str(self.directory.parent)
        stream = io.StringIO()
        with patch.dict(os.environ, {'need_compile': str(compiled)}), patch.dict(
                sys.modules, {'ament_index_python': types.ModuleType('ament_index_python'),
                              'ament_index_python.packages': package}), contextlib.redirect_stdout(stream):
            exec(compile(program, '<robot map discovery>', 'exec'), {})
        return json.loads(stream.getvalue().strip().removeprefix('ROSETCH_MAPS='))

    def test_directory_rules_and_image_field(self):
        self.saved(image='different_name.pgm')
        for compiled in (False, True):
            maps = self.discover(compiled)
            self.assertEqual([m['name'] for m in maps], ['room'])
            self.assertEqual(maps[0]['yaml_path'], str(self.directory / 'room.yaml'))

    def test_rejects_other_modes_and_missing_mode(self):
        self.saved(mode='scale')
        self.saved('raw', 'raw', 'raw.pgm')
        (self.directory / 'missing.yaml').write_text('image: room.pgm\n')
        self.assertEqual(self.discover(), [])

    def test_requires_pgm_referenced_by_yaml(self):
        self.saved(image='wrong.png')
        (self.directory / 'room.pgm').write_bytes(b'P5\n')
        self.assertEqual(self.discover(), [])

    def test_missing_image_and_malformed_yaml_are_ignored(self):
        self.saved()
        (self.directory / 'room.pgm').unlink()
        (self.directory / 'broken.yaml').write_text('image: [\n')
        self.assertEqual(self.discover(), [])

    def test_rejects_invalid_pgm(self):
        self.saved('other', image='other.pgm')
        (self.directory / 'other.pgm').write_text('not a pgm')
        self.assertEqual(self.discover(), [])

    def test_preserves_map_basenames_with_spaces_unicode_and_shell_characters(self):
        self.saved('kitchen floor;$(literal)')
        self.saved('部屋', image='another.pgm')
        self.assertEqual([m['name'] for m in self.discover()],
                         ['kitchen floor;$(literal)', '部屋'])

    def test_maps_are_sorted_and_basename_is_not_image_name(self):
        self.saved('z', image='z.pgm')
        self.saved('a', image='another.pgm')
        self.assertEqual([m['name'] for m in self.discover()], ['a', 'z'])


if __name__ == '__main__':
    unittest.main()
