#!/usr/bin/env python
"""
run.py - single-file launcher for the HIT Ground Control Station.

Runs the whole app in ONE process: the PyQt6 GUI plus the MAVLink engine
(GCS/mavlink_bridge.py), which the GUI imports and drives in-process. There
is no separate backend server, no web page, nothing else to start.

    python run.py

After the window opens, press Connect in the app to link to your drone /
Mission Planner SITL (Type = Network TCP 127.0.0.1:5762 for SITL beside MP,
or UDP 0.0.0.0:14550 for an MP forward, or Serial COMx for a real radio).
"""

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
FRONTEND = os.path.join(HERE, "GCS_Project")

# Make the frontend (and, through backend_link, the GCS engine) importable.
sys.path.insert(0, FRONTEND)

import gcs_frontend_pyqt6  # noqa: E402  (path set above)

if __name__ == "__main__":
    gcs_frontend_pyqt6.main()
