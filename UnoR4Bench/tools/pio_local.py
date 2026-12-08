"""Run PlatformIO for this project using the PlatformIO already installed next to it.

Usage: python tools/pio_local.py run [--target upload] [--upload-port COM3]
Uses ../Stm32H7Driver/.tools/python (or ./.tools/python) and a short cache
directory in %TEMP%, plus a temporary drive-letter alias: the project sits under
a long OneDrive path that overflows Windows' path limit inside library headers.
"""
import hashlib
import os
from pathlib import Path
import runpy
import subprocess
import sys
import tempfile

BACKSLASH = chr(92)
root = Path(__file__).resolve().parents[1]
for candidate in (root / '.tools' / 'python', root.parent / 'Stm32H7Driver' / '.tools' / 'python'):
    if (candidate / 'platformio' / '__main__.py').exists():
        sys.path.insert(0, str(candidate))
        os.environ['PYTHONPATH'] = str(candidate)
        break
else:
    sys.exit('PlatformIO not found: run Stm32H7Driver' + BACKSLASH + 'build.ps1 once or pip install platformio')
tag = hashlib.sha256(str(root).encode()).hexdigest()[:8]
os.environ.setdefault('PLATFORMIO_CORE_DIR', str(Path(tempfile.gettempdir()) / f'r4bench-{tag}'))
drive = None
try:
    if os.name == 'nt':
        for letter in 'ZYXWVUTSRQPONMLKJIHG':
            if not os.path.exists(letter + ':' + BACKSLASH):
                if subprocess.run(['subst', letter + ':', str(root)], capture_output=True).returncode == 0:
                    drive = letter + ':'
                    break
        if drive is None:
            raise RuntimeError('No free drive letter for the temporary alias')
        os.chdir(drive + BACKSLASH)
    else:
        os.chdir(root)
    runpy.run_module('platformio', run_name='__main__')
finally:
    os.chdir(root)
    if drive:
        subprocess.run(['subst', drive, '/D'], check=False, capture_output=True)
