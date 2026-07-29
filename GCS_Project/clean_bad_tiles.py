"""
Cleanup script v2 - removes "Access blocked" tiles by content matching.

The blocked/error image OSM sends back is the EXACT SAME image file
every time, no matter which map coordinate was requested. Real map
tiles are always different from each other (different area = different
picture). So: any tile file whose exact content is repeated across many
different coordinates is almost certainly the blocked placeholder, not
a real tile - this script finds and removes those.

RUN THIS, then run download_tiles.py again.
"""

import os
import hashlib
import collections

TILES_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "map_tiles")
DUPLICATE_THRESHOLD = 5   # a real tile should never be identical to 5+ other tiles

hash_to_paths = collections.defaultdict(list)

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

removed = 0
for h, paths in hash_to_paths.items():
    if len(paths) >= DUPLICATE_THRESHOLD:
        print(f"Found {len(paths)} identical tiles (hash {h[:10]}...) - removing, likely a blocked placeholder")
        for p in paths:
            os.remove(p)
            removed += 1

print(f"\nTotal removed: {removed}")
print("Now run: python download_tiles.py")
print("(it will only re-fetch the tiles that were just removed)")
