#!/usr/bin/env python3
"""Download a Roboflow Universe dataset version as an Ultralytics YOLO (TXT + data.yaml) zip.

The API key is read from $ROBOFLOW_API_KEY or from a key file
(default ~/.config/roboflow/api_key, one line, chmod 600); it is never printed.
Free Roboflow accounts can export public Universe datasets.

Each dataset lands in its own new folder ``<out_root>/<workspace>__<project>__v<N>/``
(zip kept as ``export.zip`` next to the extracted files).

Example::

    python3 scripts/dataset/download_roboflow.py --out-root <HDD>/datasets/disaster_416/sources/roboflow \
        rescue-robot-datasets/fallen-person-uhif8-0zrzv kalcetines/fallen-person-kxook-dv100:1
"""
from __future__ import annotations

import argparse
import json
import os
import shutil
import sys
import urllib.error
import urllib.parse
import urllib.request
import zipfile
from typing import Optional, Tuple

API = 'https://api.roboflow.com'


def read_key(key_file: str) -> str:
    key = os.environ.get('ROBOFLOW_API_KEY', '').strip()
    if not key and os.path.isfile(key_file):
        with open(key_file) as fh:
            key = fh.read().strip()
    if not key:
        raise SystemExit(f'No API key: set ROBOFLOW_API_KEY or write it to {key_file}')
    return key


def get_json(url: str) -> dict:
    req = urllib.request.Request(url, headers={'User-Agent': 'dataset-downloader'})
    try:
        with urllib.request.urlopen(req, timeout=120) as r:
            return json.load(r)
    except urllib.error.HTTPError as e:
        safe = url.split('api_key=')[0]
        raise SystemExit(f'HTTP {e.code} for {safe}...: {e.read()[:300]!r}')


def parse_spec(spec: str) -> Tuple[str, str, Optional[int]]:
    ref, _, ver = spec.partition(':')
    ws, _, proj = ref.strip('/').partition('/')
    if not ws or not proj:
        raise SystemExit(f'bad dataset spec {spec!r}; use workspace/project[:version]')
    return ws, proj, (int(ver) if ver else None)


def safe_extract(zf: zipfile.ZipFile, dest: str) -> None:
    root = os.path.realpath(dest)
    for m in zf.infolist():
        target = os.path.realpath(os.path.join(dest, m.filename))
        if not (target == root or target.startswith(root + os.sep)):
            raise SystemExit(f'unsafe path in zip: {m.filename}')
    zf.extractall(dest)


def download(ws: str, proj: str, version: Optional[int], fmt: str, key: str, out_root: str) -> str:
    q = urllib.parse.urlencode({'api_key': key})
    info = get_json(f'{API}/{ws}/{proj}?{q}')
    versions = info.get('versions') or []
    nums = sorted(int(str(v.get('id', '')).rsplit('/', 1)[-1]) for v in versions if v.get('id'))
    if version is None:
        if not nums:
            raise SystemExit(f'{ws}/{proj}: no versions listed')
        version = nums[-1]
    print(f'{ws}/{proj}: versions {nums} -> using v{version}')
    for v in versions:
        if str(v.get('id', '')).endswith(f'/{version}'):
            print(f"  images={v.get('images')} splits={v.get('splits')} "
                  f"preprocessing={json.dumps(v.get('preprocessing'))} "
                  f"augmentation={json.dumps(v.get('augmentation'))}")
    classes = (info.get('project') or {}).get('classes')
    if classes:
        print(f'  classes: {classes}')
    lic = (info.get('project') or {}).get('license')
    if lic:
        print(f'  license: {lic}')

    exp = get_json(f'{API}/{ws}/{proj}/{version}/{fmt}?{q}')
    link = (exp.get('export') or {}).get('link')
    if not link:
        raise SystemExit(f'{ws}/{proj} v{version}: export not ready or not allowed: {json.dumps(exp)[:300]}')

    dest = os.path.join(out_root, f'{ws}__{proj}__v{version}')
    if os.path.exists(dest):
        raise SystemExit(f'{dest} already exists; remove it to re-download')
    os.makedirs(dest)
    zpath = os.path.join(dest, 'export.zip')
    with urllib.request.urlopen(link, timeout=600) as r, open(zpath, 'wb') as fh:
        shutil.copyfileobj(r, fh, 1 << 20)
    with zipfile.ZipFile(zpath) as zf:
        safe_extract(zf, dest)
    with open(os.path.join(dest, 'roboflow_info.json'), 'w') as fh:
        json.dump({'workspace': ws, 'project': proj, 'version': version, 'format': fmt,
                   'project_info': info.get('project'), 'versions': versions}, fh, indent=2)
    print(f'  -> {dest}')
    return dest


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('datasets', nargs='+', help='workspace/project[:version] (latest version if omitted)')
    p.add_argument('--out-root', required=True)
    p.add_argument('--format', default='yolov8', help='Roboflow export format (Ultralytics TXT + data.yaml)')
    p.add_argument('--key-file', default=os.path.expanduser('~/.config/roboflow/api_key'))
    args = p.parse_args(argv)
    key = read_key(args.key_file)
    os.makedirs(args.out_root, exist_ok=True)
    for spec in args.datasets:
        download(*parse_spec(spec), args.format, key, args.out_root)
    return 0


if __name__ == '__main__':
    sys.exit(main())
