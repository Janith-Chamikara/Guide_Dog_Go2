#!/usr/bin/python3 -I
"""Download a Gazebo Fuel model or world (our own code, stdlib only).

usage: fuel_get.py <owner> <models|worlds> <name> <dest_dir> [version]
       fuel_get.py --batch LIST DEST_ROOT
         LIST lines: owner|models|name|version|dirname  (# comments allowed);
         each goes to DEST_ROOT/dirname (skipped if it already has model.config)

Writes <dest_dir>/meta.json (Fuel metadata incl. licence) and extracts the
zip into <dest_dir> (must not exist or be empty). Rejects unsafe zip paths.
"""
import io
import json
import os
import sys
import urllib.parse
import urllib.request
import zipfile

BASE = 'https://fuel.gazebosim.org/1.0'


def get(url, timeout=120, tries=4):
    import time
    for k in range(tries):
        try:
            req = urllib.request.Request(url, headers={'User-Agent': 'sim-eval-fetch/1.0'})
            with urllib.request.urlopen(req, timeout=timeout) as r:
                return r.read()
        except Exception as e:
            if k == tries - 1:
                raise
            print(f'retry {k + 1} {url}: {e}', file=sys.stderr)
            time.sleep(3 * (k + 1))


def main():
    if sys.argv[1] == '--batch':
        root = sys.argv[3]
        for ln in open(sys.argv[2]):
            ln = ln.strip()
            if not ln or ln.startswith('#'):
                continue
            owner, kind, name, version, dirname = [t.strip() for t in ln.split('|')]
            if os.sep in dirname or dirname in ('', '.', '..'):
                sys.exit(f'bad dirname {dirname!r}')
            dest = os.path.join(root, dirname)
            if os.path.exists(os.path.join(dest, 'model.config')):
                continue
            fetch(owner, kind, name, dest, version)
        return
    owner, kind, name, dest = sys.argv[1:5]
    version = sys.argv[5] if len(sys.argv) > 5 else None
    fetch(owner, kind, name, dest, version)


def fetch(owner, kind, name, dest, version=None):
    q = lambda s: urllib.parse.quote(s, safe='')
    meta = json.loads(get(f'{BASE}/{q(owner)}/{kind}/{q(name)}'))
    if version is None:
        version = str(meta.get('version', 'tip'))
    if os.path.exists(dest) and os.listdir(dest):
        sys.exit(f'{dest} exists and is not empty')
    os.makedirs(dest, exist_ok=True)
    data = get(f'{BASE}/{q(owner)}/{kind}/{q(name)}/{version}/{q(name)}.zip', timeout=600)
    root = os.path.realpath(dest)
    with zipfile.ZipFile(io.BytesIO(data)) as z:
        for m in z.infolist():
            p = os.path.realpath(os.path.join(root, m.filename))
            if not (p == root or p.startswith(root + os.sep)):
                sys.exit(f'unsafe path in zip: {m.filename}')
            if (m.external_attr >> 16) & 0o170000 == 0o120000:
                sys.exit(f'symlink in zip: {m.filename}')
        z.extractall(root)
    meta['_downloaded_version'] = version
    with open(os.path.join(root, 'fuel_meta.json'), 'w') as f:
        json.dump(meta, f, indent=1)
    print(f"{owner}/{name} v{version} {len(data)} B licence={meta.get('license_name')}")


if __name__ == '__main__':
    main()
