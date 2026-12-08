"""Stream SHA-256 verification without loading model files into RAM."""
import hashlib
import json
from pathlib import Path


def main():
    manifest=json.loads(Path('manifest.json').read_text())
    for name,expected in sorted(manifest['files'].items()):
        value=hashlib.sha256()
        with open(name,'rb') as file:
            for block in iter(lambda:file.read(1024*1024),b''):
                value.update(block)
        if value.hexdigest()!=expected:
            raise ValueError('Bundle hash mismatch: '+name)
    print('All bundle hashes OK')


if __name__=='__main__':main()
