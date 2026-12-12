"""Resolve helper commands for this checkout or an explicitly configured SSH target."""
import os
from pathlib import Path, PurePosixPath
import shlex
import sys


def helper_command(name):
    if name not in {'board_camera_stream.py', 'board_voice_agent.py'}:
        raise ValueError('Unknown board helper')
    local = os.environ.get('RADXA_LOCAL') == '1'
    directory = os.environ.get('DUCK_MEDIA_DIR') or (
        str(Path(__file__).resolve().parent) if local else '/opt/microduck-runtime/tools/radxa_media')
    python = sys.executable if local else os.environ.get(
        'DUCK_REMOTE_PYTHON', '/opt/microduck-runtime/.venv/bin/python')
    path = Path(directory) / name if local else PurePosixPath(directory) / name
    return shlex.join([python, '-u', str(path)])
