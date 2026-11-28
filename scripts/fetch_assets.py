"""Downloads the simulation's third-party assets (assets/manifest.yaml) into data/assets/.

Poly Haven texture sets go to ``textures/<id>/{diffuse,roughness,normal,metallic}.<ext>`` (the
names world.py looks for), HDRIs to ``hdri/<id>.hdr``, models to ``models/<id>/`` as USD with their
textures. Every file is checked against Poly Haven's MD5; files already there and matching are
kept. Python because it reads Poly Haven's JSON API.

    python3 scripts/fetch_assets.py [--root data/assets]
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
import urllib.parse
import urllib.request
from pathlib import Path
from xml.etree import ElementTree

import yaml

API = 'https://api.polyhaven.com/files/'
#: Poly Haven's texture map names, and the names world.py reads.
TEXTURE_MAPS = {'Diffuse': 'diffuse', 'Rough': 'roughness', 'nor_gl': 'normal', 'Metal': 'metallic'}
USER_AGENT = 'sighthound-asset-fetch'
#: A SimReady folder's parts the simulator does not load.
SIMREADY_SKIP = frozenset({'source_assets', '.thumbs', '.simready'})


def get(url: str) -> bytes:
    """Return a URL's body."""
    request = urllib.request.Request(url, headers={'User-Agent': USER_AGENT})
    with urllib.request.urlopen(request, timeout=120) as response:
        return response.read()


def fetch(url: str, md5: str, dest: Path) -> None:
    """Download url to dest unless dest already matches md5.

    Raises:
        ValueError: If the download does not match its checksum.
    """
    if dest.is_file() and hashlib.md5(dest.read_bytes()).hexdigest() == md5:
        return
    data = get(url)
    if hashlib.md5(data).hexdigest() != md5:
        raise ValueError(f'{url} does not match its checksum')
    dest.parent.mkdir(parents=True, exist_ok=True)
    dest.write_bytes(data)


def textures(ids: list[str], resolution: str, root: Path) -> None:
    for asset in ids:
        files = json.loads(get(API + asset))
        for source, name in TEXTURE_MAPS.items():
            if source not in files:
                continue
            formats = files[source][resolution]
            ext = 'jpg' if 'jpg' in formats else 'png'
            entry = formats[ext]
            fetch(entry['url'], entry['md5'], root / 'textures' / asset / f'{name}.{ext}')
        print(f'texture {asset}')


def hdris(ids: list[str], resolution: str, root: Path) -> None:
    for asset in ids:
        entry = json.loads(get(API + asset))['hdri'][resolution]['hdr']
        fetch(entry['url'], entry['md5'], root / 'hdri' / f'{asset}.hdr')
        print(f'hdri {asset}')


def models(ids: list[str], resolution: str, root: Path) -> None:
    for asset in ids:
        files = json.loads(get(API + asset))
        if 'usd' not in files:
            print(f'model {asset}: no USD on Poly Haven, skipped', file=sys.stderr)
            continue
        entry = files['usd'][resolution]['usd']
        folder = root / 'models' / asset
        fetch(entry['url'], entry['md5'], folder / f'{asset}.usdc')
        for rel, include in entry.get('include', {}).items():
            fetch(include['url'], include['md5'], folder / rel)
        print(f'model {asset}')


def isaac_files(asset_root: str, files: list[str], root: Path) -> None:
    """Download Isaac Sim's own assets (no checksums published) unless already there."""
    for rel in files:
        dest = root / 'isaac' / rel
        if not dest.is_file():
            dest.parent.mkdir(parents=True, exist_ok=True)
            dest.write_bytes(get(f'{asset_root}/{rel}'))
        print(f'isaac {rel}')


def simready_folders(bucket: str, prefix: str, folders: list[str], root: Path) -> None:
    """Download whole SimReady asset folders (a USD with its payloads/ and textures beside it).

    Args:
        bucket: The S3 bucket's URL.
        prefix: The SimReady collection's key prefix in it.
        folders: Asset folders below the prefix.
        root: data/assets; files land in ``simready/<folder>/``.

    Raises:
        RuntimeError: If a folder lists no files or more than one page of them.
    """
    ns = {'s3': 'http://s3.amazonaws.com/doc/2006-03-01/'}
    for folder in folders:
        listing = ElementTree.fromstring(
            get(f'{bucket}/?list-type=2&prefix={urllib.parse.quote(f"{prefix}/{folder}/")}')
        )
        keys = [k.text for k in listing.findall('s3:Contents/s3:Key', ns) if k.text]
        if not keys or listing.findtext('s3:IsTruncated', default='false', namespaces=ns) == 'true':
            raise RuntimeError(
                f'SimReady folder {folder}: {len(keys)} files listed, expected 1 to 1000'
            )
        for key in keys:
            rel = key[len(f'{prefix}/{folder}/') :]
            # The authoring sources and thumbnails: hundreds of MB the simulator never reads.
            if rel.split('/')[0] in SIMREADY_SKIP:
                continue
            dest = root / 'simready' / folder / rel
            if not dest.is_file():
                dest.parent.mkdir(parents=True, exist_ok=True)
                dest.write_bytes(get(f'{bucket}/{urllib.parse.quote(key)}'))
        print(f'simready {folder}: {len(keys)} files')


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--root', default='data/assets')
    parser.add_argument('--manifest', default='assets/manifest.yaml')
    args = parser.parse_args()
    root = Path(args.root)
    everything = yaml.safe_load(Path(args.manifest).read_text())
    manifest = everything['polyhaven']
    textures(manifest['textures']['ids'], manifest['textures']['resolution'], root)
    hdris(manifest['hdris']['ids'], manifest['hdris']['resolution'], root)
    models(manifest['models']['ids'], manifest['models']['resolution'], root)
    isaac_files(everything['isaac']['asset_root'], everything['isaac']['files'], root)
    simready = everything['simready']
    simready_folders(simready['bucket'], simready['prefix'], simready['folders'], root)


if __name__ == '__main__':
    main()
