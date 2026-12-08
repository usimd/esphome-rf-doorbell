#!/usr/bin/env python3
"""Download and unpack a Microchip device family pack (DFP) for XC8.

Usage: fetch_dfp.py <pack name> <version|latest> <dest dir>

Prints the path to pass as `make DFP=...` (the pack's xc8 directory) and, on
GitHub Actions, writes `path` and `version` to $GITHUB_OUTPUT.
"""
import io
import os
import re
import sys
import urllib.request
import zipfile

REPO = "https://packs.download.microchip.com/"


def fetch(url: str) -> bytes:
    req = urllib.request.Request(url, headers={"User-Agent": "esphome-rf-doorbell-ci"})
    with urllib.request.urlopen(req, timeout=120) as r:
        return r.read()


def latest(name: str) -> str:
    index = fetch(REPO + "index.idx").decode()
    versions = []
    for tag in re.findall(r"<pdsc\b[^>]*>", index):
        if re.search(rf'\bname="{re.escape(name)}"', tag):
            v = re.search(r'\bversion="([\d.]+)"', tag)
            if v:
                versions.append(v.group(1))
    if not versions:
        sys.exit(f"{name} not found in {REPO}index.idx")
    return max(versions, key=lambda v: tuple(int(p) for p in v.split(".")))


def main() -> None:
    name, version, dest = sys.argv[1:4]
    if version == "latest":
        version = latest(name)
    url = f"{REPO}Microchip.{name}.{version}.atpack"
    print(f"Downloading {url}", file=sys.stderr)
    root = os.path.join(dest, name, version)
    zipfile.ZipFile(io.BytesIO(fetch(url))).extractall(root)
    path = os.path.join(root, "xc8")
    if not os.path.isdir(path):
        sys.exit(f"{url} has no xc8 directory")
    print(path)
    out = os.environ.get("GITHUB_OUTPUT")
    if out:
        with open(out, "a") as f:
            f.write(f"path={path}\nversion={version}\n")


if __name__ == "__main__":
    main()
