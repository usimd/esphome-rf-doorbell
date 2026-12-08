#!/usr/bin/env python3
"""Check a release tag against CHANGELOG.md and doorbell.yaml, print its notes.

Usage: release_notes.py <tag>   (e.g. v0.1.0)
"""
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def main() -> None:
    tag = sys.argv[1]
    m = re.fullmatch(r"v(\d+\.\d+\.\d+(?:-[0-9A-Za-z.]+)?)", tag)
    if not m:
        sys.exit(f"tag {tag!r} is not vMAJOR.MINOR.PATCH[-pre]")
    version = m.group(1)

    yaml = (ROOT / "esphome/doorbell.yaml").read_text()
    pv = re.search(r"^\s+project:\s*\n(?:\s+\w+:.*\n)*?\s+version:\s*\"?([^\s\"]+)", yaml, re.M)
    if not pv or pv.group(1) != version:
        sys.exit(f"esphome/doorbell.yaml project version is {pv and pv.group(1)!r}, tag is {version!r}")

    changelog = (ROOT / "CHANGELOG.md").read_text()
    sec = re.search(rf"^## \[{re.escape(version)}\][^\n]*\n(.*?)(?=^## \[|^\[[^\]]+\]:|\Z)", changelog, re.M | re.S)
    if not sec or not sec.group(1).strip():
        sys.exit(f"CHANGELOG.md has no entry for [{version}]")
    print(sec.group(1).strip())


if __name__ == "__main__":
    main()
