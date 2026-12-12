"""Print a loadable C API shared library path from the installed Python wheel."""
from pathlib import Path
import ctypes
import onnxruntime


def find_library():
    root = Path(onnxruntime.__file__).parent
    files = sorted(root.rglob('libonnxruntime.so*'))
    files += sorted(root.rglob('onnxruntime.dll'))
    files += sorted(root.rglob('libonnxruntime*.dylib'))
    for path in files:
        try:
            getattr(ctypes.CDLL(str(path)), 'OrtGetApiBase')
        except (OSError, AttributeError):
            continue
        return path.resolve()
    raise RuntimeError('Wheel has no loadable ONNX Runtime C API library; install an official target-architecture build')


if __name__ == '__main__':
    print(find_library())
