#!/usr/bin/env python3
"""Copy a save slot and give the copy an older game version: v017_old_slot.py DIR SLOT NEW_ID VERSION"""
import json
import sys
import zlib
from pathlib import Path

root, slot, new, version = Path(sys.argv[1]), *sys.argv[2:]
raw = zlib.decompress((root / f"{slot}.zip").read_bytes())
current = (Path(__file__).resolve().parents[2] / "VERSION").read_text().encode()
if len(current) != len(version):
    raise SystemExit("The versions need the same length")
(root / f"{new}.zip").write_bytes(zlib.compress(raw.replace(current, version.encode()), 1))
meta = json.loads((root / f"{slot}.meta.json").read_text())
meta["display_name"] = "Old " + meta["display_name"]
(root / f"{new}.meta.json").write_text(json.dumps(meta))
