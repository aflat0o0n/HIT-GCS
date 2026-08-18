# Configuration

[← Documentation home](../Home.md) · [Reference](../Home.md#reference)

Most of the desktop GUI's behaviour is set at runtime (the Connect dialog, the camera
dialog, the map toggle). A few things are configured through a JSON file, environment
variables, or constants in the source.

---

## `gcs_config.json`

The backend / packaging variant reads an optional `gcs_config.json` next to the code.
Copy the example and edit it:

```bash
cp GCS/gcs_config.example.json GCS/gcs_config.json
```

[`GCS/gcs_config.example.json`](../../GCS/gcs_config.example.json):

```jsonc
{
    "drone_connection": "tcp:127.0.0.1:5760",  // or "COM7", "/dev/ttyUSB0",
                                               //    "udp:127.0.0.1:14550"
    "drone_baud": 57600,

    // 0.0.0.0 = reachable from a phone / other PC / Mission Planner
    // 127.0.0.1 = local only
    "backend_host": "0.0.0.0",
    "backend_port": 8000
}
```

| Key | Meaning |
| --- | --- |
| `drone_connection` | Default MAVLink connection string. |
| `drone_baud` | Default serial baud rate. |
| `backend_host` | Host the FastAPI service binds to. |
| `backend_port` | Preferred port (a free one nearby is chosen if busy). |

Connection-string examples (from the example file): serial `/dev/ttyUSB0` or `COM7`;
SITL `tcp:127.0.0.1:5760`; Mission Planner forward on the same PC
`udp:127.0.0.1:14550`; from another PC `udp:0.0.0.0:14550`.

> `gcs_config.json` is git-ignored — operators create their own from the example.

[`GCS_launcher.py`](../../GCS/GCS_launcher.py) reads a few extra keys when used:
`gcs_port` (the seat the backend attaches to) and `mp_port` (a spare seat for Mission
Planner).

---

## Environment variables

| Variable | Used by | Effect |
| --- | --- | --- |
| `GCS_CONNECTION` | Backend service | Default connection string. |
| `GCS_BAUD` | Backend service | Default serial baud. |
| `GCS_AUTOCONNECT` | Backend service | `1` = connect and self-heal on startup. |
| `HIT_GCS_BACKEND_DIR` | Frontend | Override the location of the `GCS/` backend folder (see [`backend_link.py`](../../GCS_Project/backend_link.py)). |

Explicit function arguments override the environment, which overrides
`gcs_config.json`, which overrides the built-in defaults.

---

## Frontend constants

A few behaviours are compile-time constants near the top of
[`gcs_frontend_pyqt6.py`](../../GCS_Project/gcs_frontend_pyqt6.py):

| Constant | Default | Meaning |
| --- | --- | --- |
| `ACTIVE_TILE_SOURCE` | MapTiler | Tile provider. Do **not** switch to OSM for area downloads — it blocks the IP. |
| `TILE_API_KEY` | MapTiler key | Required by the default provider. |
| `TILE_REJECT_MD5` / `TILE_REJECT_REPEATS` / `TILE_REPEAT_MIN_BYTES` | — / `12` / `1000` | Detection of "Access blocked" images served as HTTP 200. |
| `TILE_FETCH_TIMEOUT` | `3` | Seconds before a live tile fetch gives up. |
| `TILE_OFFLINE_AFTER_FAILURES` / `TILE_OFFLINE_BACKOFF_SECONDS` | `6` / `20` | When to stop retrying tiles, and for how long. |
| `AREA_DOWNLOAD_MAX_TILES` | `20000` | Largest area the SAVE control will download. |
| `AREA_DOWNLOAD_CONCURRENCY` / `AREA_DOWNLOAD_BATCH_PAUSE` | `8` / `0.1` | Parallel tiles per batch, and the pause between batches. |
| `TILE_MIN_ZOOM` / `TILE_MAX_ZOOM` | `3` / `18` | Map zoom range. |
| `MAP_CENTER_LAT` / `MAP_CENTER_LON` | `33.675` / `72.95` | Default map centre (Taxila). |
| `LOCAL_TILE_PORT` | `8765` | Port of the local tile server. |
| `MIN_SATS_FOR_ARM` / `MAX_HDOP_FOR_ARM` / `MIN_BATTERY_FOR_ARM` | `6` / `2.0` / `20` | Pre-arm safety thresholds. |
| `DEFAULT_TAKEOFF_ALT_M` | `"10"` | Default takeoff altitude. |

See [Maps & offline tiles](../user-guide/maps-and-offline-tiles.md) and
[Flight control](../user-guide/flight-control.md).

---

Related: [Backend guide](../backend.md) · [REST API](rest-api.md)
