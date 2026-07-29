"""
backend_link.py - makes the GCS backend engine importable from this frontend.

The backend lives in the sibling folder "GCS". This module puts it on
sys.path so `from mavlink_bridge import Bridge` resolves, and fails loudly
with a fixable message if the folder was moved or renamed.

Import this BEFORE importing any backend module (mavlink_thread.py does):

    import backend_link            # noqa: F401  (side effect: sys.path)
    from mavlink_bridge import Bridge
"""

import os
import sys

# Sibling-folder candidates that contain mavlink_bridge.py.
_CANDIDATES = ("GCS", "HIL_GCS_v1.2", "HIL_GCS")

_HERE = os.path.dirname(os.path.abspath(__file__))
_PARENT = os.path.dirname(_HERE)


def _locate() -> str:
    override = os.environ.get("HIT_GCS_BACKEND_DIR")
    if override:
        if os.path.isfile(os.path.join(override, "mavlink_bridge.py")):
            return override
        raise RuntimeError(
            f"HIT_GCS_BACKEND_DIR is set to '{override}' but there is no "
            "mavlink_bridge.py there.")
    for name in _CANDIDATES:
        path = os.path.join(_PARENT, name)
        if os.path.isfile(os.path.join(path, "mavlink_bridge.py")):
            return path
    raise RuntimeError(
        "Cannot find the GCS backend. Expected a sibling folder with "
        f"mavlink_bridge.py next to:\n  {_HERE}\n"
        f"Looked for: {', '.join(_CANDIDATES)}\n"
        "Set HIT_GCS_BACKEND_DIR to the backend folder to override.")


BACKEND_DIR = _locate()

if BACKEND_DIR not in sys.path:
    sys.path.insert(0, BACKEND_DIR)
