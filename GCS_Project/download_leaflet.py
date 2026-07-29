"""
Leaflet Library Downloader - HIT GCS
======================================
Downloads Leaflet.js and Leaflet.css ONCE so the map never depends on
internet again - not even to load the mapping library itself (only
the map TILES were offline before; this makes the library offline too).

RUN THIS ONCE (needs internet):
    python download_leaflet.py

Saves into:  leaflet/leaflet.js
             leaflet/leaflet.css
"""

import os
import urllib.request

LEAFLET_JS_URL = "https://unpkg.com/leaflet@1.9.4/dist/leaflet.js"
LEAFLET_CSS_URL = "https://unpkg.com/leaflet@1.9.4/dist/leaflet.css"

OUTPUT_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "leaflet")


def download(url, out_path):
    req = urllib.request.Request(url, headers={"User-Agent": "HIT-GCS-OfflineMap/1.0"})
    with urllib.request.urlopen(req, timeout=15) as resp:
        data = resp.read()
    with open(out_path, "wb") as f:
        f.write(data)
    print(f"  Saved {out_path}  ({len(data)/1024:.0f} KB)")


def main():
    os.makedirs(OUTPUT_DIR, exist_ok=True)
    print("Downloading Leaflet library files...")
    try:
        download(LEAFLET_JS_URL, os.path.join(OUTPUT_DIR, "leaflet.js"))
        download(LEAFLET_CSS_URL, os.path.join(OUTPUT_DIR, "leaflet.css"))
        print("\nDone. The map will now work fully offline, including the")
        print("mapping library itself - not just the tiles.")
    except Exception as e:
        print(f"\nFailed: {e}")
        print("Check your internet connection and run this script again.")


if __name__ == "__main__":
    main()
