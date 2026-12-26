#!/usr/bin/env python3
"""Restore pinned original M60 SDK binaries, verifying manifest hashes before use."""
import hashlib
import json
from pathlib import Path
import urllib.request

PROJECT = Path(__file__).resolve().parents[2]


def main():
    destination = PROJECT / 'vendor/xtsdk_py'
    manifest = json.loads((destination / 'sources.json').read_text(encoding='utf-8'))
    for item in manifest['files']:
        if not item['path'].startswith('lib/win32/'):
            continue
        target = destination / item['path']
        if target.is_file():
            if hashlib.sha256(target.read_bytes()).hexdigest() != item['sha256']:
                raise ValueError(f'Existing SDK file has an unexpected hash: {target}')
            print('Verified existing ' + target.name, flush=True)
            continue
        target.parent.mkdir(parents=True, exist_ok=True)
        temporary = target.with_suffix(target.suffix + '.download')
        print('Downloading ' + target.name, flush=True)
        digest = hashlib.sha256()
        size = 0
        with urllib.request.urlopen(item['url'], timeout=60) as source, temporary.open('wb') as output:
            while chunk := source.read(1024 * 1024):
                digest.update(chunk)
                output.write(chunk)
                size += len(chunk)
        if size != item['bytes'] or digest.hexdigest() != item['sha256']:
            raise ValueError(f'Download does not match pinned SDK manifest: {target.name}')
        temporary.replace(target)
        print('Verified ' + target.name, flush=True)


if __name__ == '__main__':
    main()
