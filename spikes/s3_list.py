#!/usr/bin/env python3
"""List NVIDIA's public Isaac Sim asset bucket (spike c, part 1).

The asset root Isaac Sim 6.0 uses by default is a public S3 bucket that allows
ListBucket, so the arena can enumerate and mirror exactly the assets a scenario
needs instead of streaming them on every run.

    python3 spikes/s3_list.py Isaac/Props/            # sub-folders + files
    python3 spikes/s3_list.py Isaac/Environments/Simple_Warehouse/ --files
"""
from __future__ import annotations

import argparse
import sys
import urllib.parse
import urllib.request
import xml.etree.ElementTree as ET

BUCKET = "https://omniverse-content-production.s3-us-west-2.amazonaws.com"
ROOT_PREFIX = "Assets/Isaac/6.0/"
NS = {"s3": "http://s3.amazonaws.com/doc/2006-03-01/"}


def list_prefix(prefix: str) -> tuple[list[str], list[tuple[str, int]]]:
    """Return (sub-prefixes, [(key, size)]) directly under ROOT_PREFIX + prefix."""
    folders: list[str] = []
    files: list[tuple[str, int]] = []
    token = None
    while True:
        query = {"list-type": "2", "prefix": ROOT_PREFIX + prefix, "delimiter": "/"}
        if token:
            query["continuation-token"] = token
        url = f"{BUCKET}/?{urllib.parse.urlencode(query)}"
        with urllib.request.urlopen(url, timeout=30) as resp:
            tree = ET.fromstring(resp.read())
        folders += [p.text[len(ROOT_PREFIX):] for p in tree.findall("s3:CommonPrefixes/s3:Prefix", NS)]
        files += [
            (c.find("s3:Key", NS).text[len(ROOT_PREFIX):], int(c.find("s3:Size", NS).text))
            for c in tree.findall("s3:Contents", NS)
        ]
        if tree.findtext("s3:IsTruncated", namespaces=NS) != "true":
            return folders, files
        token = tree.findtext("s3:NextContinuationToken", namespaces=NS)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("prefixes", nargs="+", help="prefixes relative to the 6.0 asset root, ending in /")
    parser.add_argument("--files", action="store_true", help="also list files (USD only unless --all)")
    parser.add_argument("--all", action="store_true", help="with --files: every file, not just .usd*")
    args = parser.parse_args()
    for prefix in args.prefixes:
        folders, files = list_prefix(prefix)
        print(f"## {prefix}  ({len(folders)} folders, {len(files)} files)")
        for folder in folders:
            print(f"  {folder.removeprefix(prefix)}")
        if args.files:
            for key, size in files:
                if args.all or ".usd" in key:
                    print(f"  {key.removeprefix(prefix):60s} {size / 1e6:8.2f} MB")
    return 0


if __name__ == "__main__":
    sys.exit(main())
