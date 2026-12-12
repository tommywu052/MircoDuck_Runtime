import os
from pathlib import Path
import shlex
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools/radxa_media'))
from helper_command import helper_command
from prepare_voice_models import prepare


class ProvisioningTests(unittest.TestCase):
    def test_local_helpers_use_checkout_and_same_interpreter(self):
        with patch.dict(os.environ, {'RADXA_LOCAL': '1'}, clear=True):
            command = shlex.split(helper_command('board_camera_stream.py'))
        self.assertEqual(command[0], sys.executable)
        self.assertTrue(Path(command[2]).is_file())

    def test_remote_helpers_allow_paths_with_spaces(self):
        with patch.dict(os.environ, {'DUCK_MEDIA_DIR': '/opt/duck with spaces',
                                     'DUCK_REMOTE_PYTHON': '/opt/duck venv/bin/python'}, clear=True):
            command = shlex.split(helper_command('board_voice_agent.py'))
        self.assertEqual(command, ['/opt/duck venv/bin/python', '-u', '/opt/duck with spaces/board_voice_agent.py'])

    def test_unknown_helper_is_rejected(self):
        with self.assertRaises(ValueError):
            helper_command('../unexpected.py')

    def test_corrupt_existing_wake_model_is_not_accepted_or_downloaded(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'hey_jarvis_v0.1.onnx'
            path.write_bytes(b'not a model')
            with patch('prepare_voice_models.urlopen') as request:
                with self.assertRaises(ValueError):
                    prepare(Path(directory))
            request.assert_not_called()


if __name__ == '__main__':
    unittest.main()
