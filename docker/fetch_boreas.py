#!/usr/bin/env python3
"""Download the radar scans and radar poses of one Boreas sequence (public S3 bucket, no account)."""
import argparse
import os
import re
import urllib.parse
import urllib.request
from concurrent.futures import ThreadPoolExecutor

BUCKET = "https://boreas.s3.amazonaws.com/"


def get(url, attempts=4):
    """Download a URL, retrying on slow or broken connections."""
    for attempt in range(attempts):
        try:
            with urllib.request.urlopen(url, timeout=60) as r:
                return r.read()
        except OSError:
            if attempt == attempts - 1:
                raise


def list_keys(prefix):
    keys, token = [], None
    while True:
        query = {"list-type": "2", "prefix": prefix, "delimiter": "/"}  # no sub-folders (radar/cart/...)
        if token:
            query["continuation-token"] = token
        text = get(BUCKET + "?" + urllib.parse.urlencode(query)).decode()
        keys += re.findall(r"<Key>([^<]+)</Key>", text)
        found = re.search(r"<NextContinuationToken>([^<]+)<", text)
        if not found:
            return keys
        token = found.group(1)


def fetch(item):
    key, path = item
    if os.path.exists(path):
        return
    data = get(BUCKET + urllib.parse.quote(key))
    with open(path + ".part", "wb") as f:
        f.write(data)
    os.replace(path + ".part", path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sequence")
    parser.add_argument("out_dir")
    args = parser.parse_args()
    for sub in ("radar", "applanix"):
        os.makedirs(os.path.join(args.out_dir, sub), exist_ok=True)
    keys = [k for k in list_keys(args.sequence + "/radar/") if k.endswith(".png")]
    keys.append(args.sequence + "/applanix/radar_poses.csv")
    items = [(k, os.path.join(args.out_dir, *k.split("/")[1:])) for k in keys]
    with ThreadPoolExecutor(8) as pool:
        list(pool.map(fetch, items))
    print("[fetch] %d files of %s" % (len(items), args.sequence))


if __name__ == "__main__":
    main()
