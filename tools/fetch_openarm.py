"""Fetch only the pinned, digest-checked inputs for the optional OpenArm audit."""

from __future__ import annotations

import argparse
import hashlib
import json
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

REVISION = "1717c4fa8948cb8156fb1eea48307f5634a269e2"
ROOT = f"https://raw.githubusercontent.com/enactic/openarm_description/{REVISION}/"


def download(directory: Path):
    manifest = json.loads(Path(__file__).with_name("openarm_files.json").read_text())

    def fetch(item):
        path, sha = item
        dest = directory / ("stl" if path.endswith(".stl") else "") / Path(path).name
        dest.parent.mkdir(exist_ok=True, parents=True)
        if dest.exists():
            data = dest.read_bytes()
        else:
            with urllib.request.urlopen(ROOT + path, timeout=30) as source:
                data = source.read()
        if hashlib.sha256(data).hexdigest() != sha:
            raise ValueError(f"Unexpected digest for {path}")
        if not dest.exists():
            dest.write_bytes(data)
        return dest.name

    with ThreadPoolExecutor(max_workers=4) as pool:
        for name in pool.map(fetch, manifest.items()):
            print("Verified", name)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    download(parser.parse_args().directory)
