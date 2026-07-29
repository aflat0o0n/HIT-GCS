"""
Offline Map Tile Downloader - HIT GCS
======================================
Downloads STREET and SATELLITE map tiles for the Taxila / Rawalpindi
area (Pakistan) so the GCS map works WITHOUT internet in the field.

SETUP (one time):
  1. Sign up free at https://cloud.maptiler.com
  2. Copy your API key from the dashboard (Account -> API Keys)
  3. Paste it into MAPTILER_API_KEY below
  4. Run:  python download_tiles.py

Tiles are saved into:
  map_tiles/street/<zoom>/<x>/<y>.png
  map_tiles/satellite/<zoom>/<x>/<y>.jpg

Safe to stop with Ctrl+C and re-run later - it SKIPS tiles already
downloaded, so it automatically resumes on slow/unstable internet.
"""

import os
import math
import time
import urllib.request
import urllib.error

# ---------------------------------------------------------------------------
# CONFIG - covers Taxila + Rawalpindi area. Edit if you need a different area.
# ---------------------------------------------------------------------------
MIN_LAT, MAX_LAT = 33.55, 33.80     # latitude range
MIN_LON, MAX_LON = 72.75, 73.15     # longitude range

MIN_ZOOM = 12   # wide area view (must match value used in the app)
MAX_ZOOM = 16   # street-level detail (higher = far more tiles/time/space)

# Get a free API key at https://cloud.maptiler.com (Account -> API Keys)
MAPTILER_API_KEY = "uH9JsnUvohtqQczY3jsG"

# Two map styles: street (roads/labels) and satellite (aerial imagery).
# Each entry: (url_template, file_extension)
TILE_SETS = {
    "street": (
        "https://api.maptiler.com/maps/streets-v2/256/{z}/{x}/{y}.png?key=" + MAPTILER_API_KEY,
        "png",
    ),
    "satellite": (
        "https://api.maptiler.com/tiles/satellite-v2/{z}/{x}/{y}.jpg?key=" + MAPTILER_API_KEY,
        "jpg",
    ),
}

OUTPUT_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "map_tiles")
DELAY_SECONDS = 0.15   # MapTiler is a trusted API-key service, no need to be extra cautious


def deg2num(lat_deg, lon_deg, zoom):
    """Convert lat/lon to OSM/slippy-map tile x,y numbers at a given zoom level."""
    lat_rad = math.radians(lat_deg)
    n = 2.0 ** zoom
    xtile = int((lon_deg + 180.0) / 360.0 * n)
    ytile = int((1.0 - math.asinh(math.tan(lat_rad)) / math.pi) / 2.0 * n)
    return xtile, ytile


def tiles_for_zoom(zoom):
    x_min, y_max = deg2num(MIN_LAT, MIN_LON, zoom)
    x_max, y_min = deg2num(MAX_LAT, MAX_LON, zoom)
    x_min, x_max = min(x_min, x_max), max(x_min, x_max)
    y_min, y_max = min(y_min, y_max), max(y_min, y_max)
    return [(zoom, x, y) for x in range(x_min, x_max + 1) for y in range(y_min, y_max + 1)]


def download_set(set_name, url_template, extension, all_tiles):
    print(f"\n=== Downloading '{set_name}' tiles ===")
    downloaded = 0
    skipped = 0
    failed = 0
    total = len(all_tiles)

    for i, (z, x, y) in enumerate(all_tiles):
        out_path = os.path.join(OUTPUT_DIR, set_name, str(z), str(x), f"{y}.{extension}")
        if os.path.exists(out_path) and os.path.getsize(out_path) > 0:
            skipped += 1
            continue

        os.makedirs(os.path.dirname(out_path), exist_ok=True)
        url = url_template.format(z=z, x=x, y=y)
        req = urllib.request.Request(url, headers={"User-Agent": "HIT-GCS-OfflineMap/1.0"})

        try:
            with urllib.request.urlopen(req, timeout=10) as resp:
                data = resp.read()
            # MapTiler is a trusted, API-key-gated service: if the request
            # succeeded, trust the content and save it (no guessing needed).
            with open(out_path, "wb") as f:
                f.write(data)
            downloaded += 1
        except (urllib.error.URLError, TimeoutError, OSError) as e:
            failed += 1
            print(f"  Failed {z}/{x}/{y}: {e}")

        if (i + 1) % 50 == 0 or (i + 1) == total:
            print(f"[{set_name}] Progress: {i+1}/{total}  (downloaded {downloaded}, skipped {skipped}, failed {failed})")

        time.sleep(DELAY_SECONDS)

    print(f"'{set_name}' done. Downloaded: {downloaded}   Already had: {skipped}   Failed: {failed}")
    return failed


def main():
    if MAPTILER_API_KEY == "PASTE_YOUR_KEY_HERE" or not MAPTILER_API_KEY.strip():
        print("ERROR: You need a free MapTiler API key first.")
        print("1. Sign up free at https://cloud.maptiler.com")
        print("2. Copy your API key from the dashboard")
        print("3. Paste it into MAPTILER_API_KEY at the top of this file")
        return

    all_tiles = []
    for z in range(MIN_ZOOM, MAX_ZOOM + 1):
        all_tiles.extend(tiles_for_zoom(z))

    total_per_set = len(all_tiles)
    total = total_per_set * len(TILE_SETS)
    est_mb = total * 15 / 1024

    print(f"Area: lat {MIN_LAT}-{MAX_LAT}, lon {MIN_LON}-{MAX_LON}")
    print(f"Zoom levels: {MIN_ZOOM} to {MAX_ZOOM}")
    print(f"Tile sets: {', '.join(TILE_SETS.keys())}")
    print(f"Tiles per set: {total_per_set}   Total tiles: {total}  (~{est_mb:.0f} MB estimated)")
    answer = input("Continue downloading? (y/n): ").strip().lower()
    if answer != "y":
        print("Cancelled.")
        return

    total_failed = 0
    for set_name, (url_template, extension) in TILE_SETS.items():
        total_failed += download_set(set_name, url_template, extension, all_tiles)

    print("\nAll done.")
    if total_failed:
        print(f"{total_failed} tiles failed across all sets. Just run this script again -")
        print("it will only retry the missing ones.")


if __name__ == "__main__":
    main()
