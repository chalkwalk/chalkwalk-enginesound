#!/usr/bin/env python3
"""Fetch reference recordings named by references/*.json sidecars (DESIGN §11).

Only licences in ALLOWED are fetched. Each download is converted to a 48 kHz
mono WAV next to its sidecar. Reference audio is git-ignored; sidecars are
committed. Nothing here is ever bundled into a build.
"""
import json
import os
import subprocess
import sys
import tempfile
import urllib.request

ALLOWED = {"CC0", "CC-BY-3.0", "CC-BY-4.0"}
HERE = os.path.dirname(os.path.abspath(__file__))
REFS = os.path.join(HERE, "..", "references")


def main():
    for name in sorted(os.listdir(REFS)):
        if not name.endswith(".json"):
            continue
        side = json.load(open(os.path.join(REFS, name)))
        stem = name[:-5]
        out = os.path.join(REFS, stem + ".wav")
        if os.path.exists(out):
            print(f"have  {stem}")
            continue
        if side.get("licence") not in ALLOWED:
            print(f"skip  {stem}: licence {side.get('licence')!r} not in {sorted(ALLOWED)}")
            continue
        url = side["url"]
        print(f"fetch {stem} <- {url}")
        req = urllib.request.Request(url, headers={"User-Agent": "engine-sound-reference-fetch/0.1"})
        with tempfile.TemporaryDirectory() as d:
            raw = os.path.join(d, "raw")
            with urllib.request.urlopen(req, timeout=60) as r, open(raw, "wb") as fh:
                fh.write(r.read())
            subprocess.run(["ffmpeg", "-loglevel", "error", "-y", "-i", raw, "-ac", "1", "-ar", "48000",
                            "-c:a", "pcm_s16le", out], check=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
