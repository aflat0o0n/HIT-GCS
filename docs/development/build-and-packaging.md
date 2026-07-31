# Build & packaging

[← Documentation home](../Home.md) · [Development](../Home.md#development)

The app can be frozen into a standalone executable with
[PyInstaller](https://pyinstaller.org/), so operators run it without a Python install.
The build uses the **FastAPI / in-process** variant (entry point
[`GCS/main.py`](../../GCS/main.py)), driven by
[`GCS/gcs.spec`](../../GCS/gcs.spec).

> For everyday development you don't need to package anything — just
> `python run.py` (see [Getting started](../getting-started.md)).

---

## Prerequisites

Build on the **same OS** you are targeting (PyInstaller does not cross-compile).

```bash
pip install PyQt6 fastapi uvicorn pymavlink pyserial requests \
    websocket-client websockets pyinstaller
```

---

## Build

### Linux

[`GCS/build_linux.sh`](../../GCS/build_linux.sh):

```bash
cd GCS
bash build_linux.sh
# → dist/GCS/GCS
```

### Windows

[`GCS/build_windows.bat`](../../GCS/build_windows.bat):

```bat
cd GCS
build_windows.bat
REM → dist\GCS\GCS.exe
```

Both scripts first do a smoke test (`python -c "import main"`) and then run
`pyinstaller gcs.spec --noconfirm`.

---

## What the spec does

[`gcs.spec`](../../GCS/gcs.spec) builds a **one-folder** bundle whose entry point is
`main.py`, which starts the FastAPI backend in-process and shows the PyQt6 GUI. Notable
parts:

- **Hidden imports** — uvicorn and pymavlink pull protocol / dialect modules in
  dynamically, so `collect_submodules("uvicorn")` and
  `collect_submodules("pymavlink.dialects")` (plus `websockets` / `websocket`) are added
  so PyInstaller doesn't miss them.
- **Data files** — reference config and any bundled UI assets are copied to the bundle
  root so `Path(__file__).parent` lookups resolve when frozen.
- **`console=False`** — no console window on Windows for the GUI.
- **UPX** compression is enabled.

---

## Why in-process, not a subprocess

When frozen, `sys.executable` becomes the packaged app rather than a Python
interpreter, so spawning `uvicorn` as a child process fails. The packaging variant
therefore starts the backend on a **daemon thread inside the GUI process**
([`backend_inprocess.py`](../../GCS/backend_inprocess.py)) — one process, nothing to
spawn. See the [Backend guide](../backend.md).

---

## Distributing offline maps

The map tiles under `GCS_Project/map_tiles/` make the map work with no internet. If you
package the desktop variant, include the tile directory (and the `leaflet/` assets) so
the field build is fully offline. See
[Maps & offline tiles](../user-guide/maps-and-offline-tiles.md).

---

Related: [Testing with SITL](testing-with-sitl.md) · [Backend guide](../backend.md)
