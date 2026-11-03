"""Refresh firmware hashes and source/binary/log archive without build caches."""
import hashlib
from pathlib import Path
import zipfile

root = Path(__file__).resolve().parents[1]
hashes = []
for name in ('firmware.bin', 'firmware.elf'):
    path = root / 'dist' / name
    hashes.append('{}  {}'.format(hashlib.sha256(path.read_bytes()).hexdigest(), name))
(root / 'dist' / 'SHA256SUMS.txt').write_text('\n'.join(hashes) + '\n')
destination = root.parent / (root.name + '.zip')
temporary = destination.with_suffix('.zip.tmp')
excluded = {'.pio', '.tools', '__pycache__', '.git'}
with zipfile.ZipFile(temporary, 'w', zipfile.ZIP_DEFLATED) as archive:
    for path in sorted(root.rglob('*')):
        relative = path.relative_to(root)
        if not path.is_file() or any(part in excluded for part in relative.parts):
            continue
        if relative.name in ('build-output.log', 'flash-output.log', 'upload-config-check.log'):
            continue
        archive.write(path, root.name + '/' + relative.as_posix())
with zipfile.ZipFile(temporary) as archive:
    if archive.testzip() is not None:
        raise RuntimeError('Archive CRC verification failed')
    if archive.read(root.name + '/dist/firmware.bin') != (root / 'dist' / 'firmware.bin').read_bytes():
        raise RuntimeError('Packaged firmware differs from dist')
temporary.replace(destination)
print('Release archive verified:', destination)
