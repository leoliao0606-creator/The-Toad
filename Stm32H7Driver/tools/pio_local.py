"""Use PlatformIO installed in this project's .tools/python directory."""
import os
import hashlib
from pathlib import Path
import runpy
import sys
import tempfile
import subprocess

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root / '.tools' / 'python'))
os.environ['PYTHONPATH'] = str(root / '.tools' / 'python')
if os.name == 'nt':
    # STM32 variant names are long; GCC cannot open them below a long OneDrive
    # prefix on Windows. Use a unique, short temporary compiler/framework cache.
    tag = hashlib.sha256(str(root).encode()).hexdigest()[:8]
    core_dir = Path(tempfile.gettempdir()) / f'foc753-{tag}'
else:
    core_dir = root / '.tools' / 'platformio'
os.environ.setdefault('PLATFORMIO_CORE_DIR', str(core_dir))
drive = None
try:
    if os.name == 'nt':
        # GCC also counts unnormalized relative ../ chains inside SimpleFOC's
        # headers. Give only this build a free drive alias to the project.
        for letter in 'ZYXWVUTSRQPONMLKJIHG':
            candidate = letter + ':'
            if not os.path.exists(candidate + '\\'):
                result = subprocess.run(['subst', candidate, str(root)], capture_output=True)
                if result.returncode == 0:
                    drive = candidate
                    break
        if drive is None:
            raise RuntimeError('No free temporary drive alias available for the Windows build.')
        os.chdir(drive + '\\')
    else:
        os.chdir(root)
    runpy.run_module('platformio', run_name='__main__')
finally:
    os.chdir(root)
    if drive:
        subprocess.run(['subst', drive, '/D'], check=False, capture_output=True)

