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
| `AUTO_TILE_DOWNLOAD` | `True` | Auto-download offline map tiles on first run. |
| `AUTO_TILE_SOURCE` | OpenStreetMap + Esri | Tile provider. |
| `AUTO_TILE_API_KEY` | `""` | Key for a keyed provider (e.g. MapTiler). |
| `AUTO_TILE_RETRIES` / `AUTO_TILE_RETRY_SECONDS` | `2` / `120` | Retry policy for field connectivity. |
| `TILE_MIN_ZOOM` / `TILE_MAX_ZOOM` | `12` / `16` | Map zoom range. |
| `MAP_CENTER_LAT` / `MAP_CENTER_LON` | `33.675` / `72.95` | Default map centre (Taxila). |
| `COVERAGE_MIN/MAX_LAT/LON` | 33.55–33.80 / 72.75–73.15 | Offline coverage box. |
| `LOCAL_TILE_PORT` | `8765` | Port of the local tile server. |
| `MIN_SATS_FOR_ARM` / `MAX_HDOP_FOR_ARM` / `MIN_BATTERY_FOR_ARM` | `6` / `2.0` / `20` | Pre-arm safety thresholds. |
| `DEFAULT_TAKEOFF_ALT_M` | `"10"` | Default takeoff altitude. |

See [Maps & offline tiles](../user-guide/maps-and-offline-tiles.md) and
[Flight control](../user-guide/flight-control.md).

---

Related: [Backend guide](../backend.md) · [REST API](rest-api.md)
