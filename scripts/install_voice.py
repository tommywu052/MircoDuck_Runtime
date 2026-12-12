"""Install the ONNX voice stack explicitly, without the unused TFLite runtime."""
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]


def main():
    subprocess.run([sys.executable, '-m', 'pip', 'install', '-r',
                    str(ROOT / 'requirements-voice.txt')], check=True)
    # All ONNX-mode dependencies are declared in requirements-voice.txt. The
    # upstream wheel unconditionally requires Linux TFLite even for ONNX mode.
    subprocess.run([sys.executable, '-m', 'pip', 'install', '--no-deps',
                    'openwakeword==0.6.0'], check=True)
    subprocess.run([sys.executable, '-c',
                    'from openwakeword.model import Model; from openwakeword.vad import VAD; '
                    'import openai, scipy, onnxruntime, cv2; print("ONNX voice imports passed")'], check=True)


if __name__ == '__main__':
    main()
