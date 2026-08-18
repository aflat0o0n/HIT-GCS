"""
Cleanup script v3 - removes "Access blocked" tiles by content matching.

The blocked/error image OSM sends back is the EXACT SAME image file
every time, no matter which map coordinate was requested. Real map
tiles are nearly always different from each other (different area =
different picture). So: any tile file whose exact content is repeated
across many different coordinates is likely the blocked placeholder.

IMPORTANT (v3): "repeated content" ALONE is not enough to condemn a
tile. Open sea, empty desert and unmapped land really are the same
picture tile after tile - this cache holds 100 identical blank tiles
that are perfectly good map data, and v2 of this script deleted them.

The thing that separates them is SIZE. A flat colour compresses to
around a hundred bytes; a blocked notice has text and artwork in it and
runs to several kilobytes. So only sizeable tiles are judged on
repetition. Known blocked images are matched by hash outright.

RUN THIS, then run download_tiles.py again.
"""

import os
import hashlib
import collections

TILES_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "map_tiles")
DUPLICATE_THRESHOLD = 5   # sizeable tiles repeated this often are suspect
MIN_SUSPECT_BYTES = 1000  # below this, repetition is normal (blank terrain)

# Verified blocked images, removed on sight however few there are.
KNOWN_BAD = {
    "c069a15b2cc2d6b6f527ad09eb93c61a":
        "OpenStreetMap 'Access blocked' (bulk-download policy)",
}

hash_to_paths = collections.defaultdict(list)
hash_to_size = {}

for root, dirs, files in os.walk(TILES_DIR):
    for fname in files:
        path = os.path.join(root, fname)
        try:
            with open(path, "rb") as f:
                data = f.read()
        except OSError:
            continue
        h = hashlib.md5(data).hexdigest()
        hash_to_paths[h].append(path)
        hash_to_size[h] = len(data)

removed = 0
kept_blank = 0
for h, paths in hash_to_paths.items():
    size = hash_to_size[h]
    if h in KNOWN_BAD:
        reason = KNOWN_BAD[h]
    elif size >= MIN_SUSPECT_BYTES and len(paths) >= DUPLICATE_THRESHOLD:
        reason = f"{len(paths)} identical {size}-byte tiles - likely a placeholder"
    else:
        if len(paths) >= DUPLICATE_THRESHOLD:
            # repeated, but small enough to be genuine blank terrain
            kept_blank += len(paths)
        continue
    print(f"Removing {len(paths)} tiles (hash {h[:10]}...): {reason}")
    for p in paths:
        os.remove(p)
        removed += 1

print(f"\nTotal removed: {removed}")
if kept_blank:
    print(f"Kept {kept_blank} repeated but small tiles - genuine blank terrain, "
          f"not placeholders")
print("Now run: python download_tiles.py")
print("(it will only re-fetch the tiles that were just removed)")
