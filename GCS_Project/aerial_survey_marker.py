"""
aerial_survey_marker.py - "Aerial Survey" target dialog for the HIT GCS.

Wired to a single icon button in the GCS header (see
gcs_frontend_pyqt6.open_aerial_survey_dialog) - deliberately NOT a tab or a
demo screen. The operator can:

  1. Pull current values from live telemetry (aircraft attitude/position
     from MAVLink, gimbal attitude from the MT11 pod thread), or
  2. Load a text/JSON file produced by an external logging tool, or
  3. Type the values in by hand,

then hit "Calculate & Place Marker" to run the same geolocation math as
aerial_survey.py (compute_geolocation) and drop a marker at the resulting
lat/lon on the Data map.

aerial_survey.py's GeoInputs takes TWO separate altitude values (matching
its current geometry, which uses AGL for the ground intersection and MSL
only for reference/traceability):
  - altitude_msl : aircraft's absolute altitude above sea level (m)
  - agl          : aircraft's height above the ground directly below it (m)
Live telemetry maps drone_alt_amsl -> altitude_msl and drone_alt -> agl
(the GCS's own "relative altitude" reading - the same flat-terrain
assumption the geometry itself already makes).

File formats accepted by parse_attitude_file():
  - JSON object, e.g.:
        {"lat": 33.6845, "lon": 73.0478, "alt_msl": 1300, "agl": 1250,
         "roll": 2.35, "pitch": -3.10, "yaw": 87.65,
         "cam_roll": 0, "cam_pitch": -25, "cam_yaw": 10}
  - Plain text, one "key: value" or "key = value" pair per line, e.g.:
        lat: 33.6845
        lon: 73.0478
        alt_msl: 1300
        agl: 1250
        roll: 2.35
        pitch: -3.10
        yaw: 87.65
        gimbal_roll: 0
        gimbal_pitch: -25
        gimbal_yaw: 10

Key names are matched case-insensitively against a set of common aliases
(see _KEY_ALIASES below) so "heading"/"yaw", "gimbal_pitch"/"cam_pitch"/
"camera_pitch", "alt_msl"/"altitude_msl"/"amsl", "agl"/"height_agl"/
"alt_rel" etc. all resolve to the same field. A bare "alt"/"altitude" with
no msl/agl qualifier is treated as alt_msl for backward compatibility with
older single-altitude logs. If the real logging module's format differs,
adjust _KEY_ALIASES and parse_attitude_file() - both are self-contained
below.
"""

from __future__ import annotations

import json
import time
import dataclasses

from PyQt6.QtWidgets import (
    QDialog, QVBoxLayout, QHBoxLayout, QGridLayout, QGroupBox,
    QLineEdit, QPushButton, QLabel, QPlainTextEdit, QFileDialog,
    QMessageBox,
)
from PyQt6.QtCore import Qt

from aerial_survey import GeoInputs, compute_geolocation


# ---------------------------------------------------------------------------
# Flexible text/JSON attitude-file parsing
# ---------------------------------------------------------------------------

_KEY_ALIASES = {
    "lat": "lat", "latitude": "lat",
    "lon": "lon", "lng": "lon", "long": "lon", "longitude": "lon",
    # Bare "alt"/"altitude" (no msl/agl qualifier): treated as MSL for
    # backward compatibility with older single-altitude logs.
    "alt": "alt_msl", "altitude": "alt_msl",
    "alt_msl": "alt_msl", "altitude_msl": "alt_msl",
    "amsl": "alt_msl", "alt_amsl": "alt_msl", "altamsl": "alt_msl",
    "msl_altitude": "alt_msl",
    "agl": "agl", "alt_agl": "agl", "altitude_agl": "agl",
    "height_agl": "agl", "relative_altitude": "agl",
    "alt_rel": "agl", "rel_alt": "agl", "relative_alt": "agl",
    "roll": "roll", "aircraft_roll": "roll", "ac_roll": "roll",
    "pitch": "pitch", "aircraft_pitch": "pitch", "ac_pitch": "pitch",
    "yaw": "yaw", "heading": "yaw", "aircraft_yaw": "yaw", "ac_yaw": "yaw",
    "cam_roll": "cam_roll", "gimbal_roll": "cam_roll", "camera_roll": "cam_roll",
    "cam_pitch": "cam_pitch", "gimbal_pitch": "cam_pitch", "camera_pitch": "cam_pitch",
    "cam_yaw": "cam_yaw", "gimbal_yaw": "cam_yaw", "camera_yaw": "cam_yaw",
}


def _normalize_key(raw_key: str) -> str | None:
    key = raw_key.strip().lower().replace(" ", "_").replace("-", "_")
    return _KEY_ALIASES.get(key)


# GeoInputs' own field for "altitude" isn't standardized across versions of
# aerial_survey.py that may exist in the field (some call it "altitude",
# others "alt" or "alt_m") - resolved against the *actual* imported class at
# call time, so this dialog keeps working even if that module's field names
# don't match what was assumed when this dialog was written.
_GEO_FIELD_ALIASES = {
    "lat": ["lat", "latitude"],
    "lon": ["lon", "longitude", "lng"],
    "alt_msl": ["altitude_msl", "alt_msl", "msl_altitude", "altitude", "alt", "alt_amsl"],
    "agl": ["agl", "height_agl", "alt_agl", "altitude_agl", "relative_altitude"],
    "roll": ["roll", "aircraft_roll", "ac_roll"],
    "pitch": ["pitch", "aircraft_pitch", "ac_pitch"],
    "yaw": ["yaw", "heading", "aircraft_yaw", "ac_yaw"],
    "cam_roll": ["cam_roll", "gimbal_roll", "camera_roll"],
    "cam_pitch": ["cam_pitch", "gimbal_pitch", "camera_pitch"],
    "cam_yaw": ["cam_yaw", "gimbal_yaw", "camera_yaw"],
}


def build_geo_inputs(parsed: dict) -> GeoInputs:
    """Construct a GeoInputs from {lat, lon, alt_msl, agl, roll, pitch,
    yaw, cam_roll, cam_pitch, cam_yaw} floats, mapping each to whatever
    the locally-installed aerial_survey.py actually calls that field
    (e.g. 'altitude_msl' vs 'alt_msl'). If that GeoInputs only has a
    single generic altitude field with no msl/agl split, alt_msl is
    used for it and a clear TypeError is raised naming the mismatch -
    AGL is never silently dropped."""
    try:
        actual_fields = set(dataclasses.fields(GeoInputs))
        actual_names = {f.name for f in actual_fields}
    except TypeError:
        actual_names = set()

    kwargs = {}
    for canonical, value in parsed.items():
        candidates = _GEO_FIELD_ALIASES.get(canonical, [canonical])
        target = next((c for c in candidates if c in actual_names), None)
        if target is None:
            # Best-effort fallback: try the canonical name itself so the
            # error (if any) names the field this dialog actually meant.
            target = canonical
        if target in kwargs:
            continue  # e.g. an older single-altitude GeoInputs: keep alt_msl's value
        kwargs[target] = value

    try:
        return GeoInputs(**kwargs)
    except TypeError as exc:
        names = ", ".join(sorted(actual_names)) or "(could not introspect)"
        raise TypeError(
            f"{exc}\n\nThis GeoInputs expects fields: {names}") from exc


def parse_attitude_file(path: str) -> dict:
    """Return whatever subset of {lat, lon, alt_msl, agl, roll, pitch, yaw,
    cam_roll, cam_pitch, cam_yaw} the file provides, as floats.
    Raises ValueError with a clear message on unparsable content."""
    with open(path, "r", encoding="utf-8") as f:
        raw = f.read()

    raw_stripped = raw.strip()
    if not raw_stripped:
        raise ValueError("File is empty.")

    # Try JSON first.
    if raw_stripped[0] in "{[":
        try:
            data = json.loads(raw_stripped)
        except json.JSONDecodeError as exc:
            raise ValueError(f"Looked like JSON but failed to parse: {exc}")
        if isinstance(data, list):
            data = data[-1] if data else {}
        if not isinstance(data, dict):
            raise ValueError("JSON content must be an object (or a list of objects).")
        out = {}
        for k, v in data.items():
            norm = _normalize_key(str(k))
            if norm is not None:
                try:
                    out[norm] = float(v)
                except (TypeError, ValueError):
                    pass
        if not out:
            raise ValueError("JSON did not contain any recognized lat/lon/roll/pitch/yaw keys.")
        return out

    # Otherwise, "key: value" / "key = value" lines.
    out = {}
    for line_no, line in enumerate(raw.splitlines(), start=1):
        line = line.strip()
        if not line or line.startswith("#") or line.startswith("//"):
            continue
        if ":" in line:
            k, _, v = line.partition(":")
        elif "=" in line:
            k, _, v = line.partition("=")
        else:
            continue
        norm = _normalize_key(k)
        if norm is None:
            continue
        v = v.strip()
        # tolerate trailing units like "1250 m" or "87.65 deg"
        v = v.split()[0] if v.split() else v
        try:
            out[norm] = float(v)
        except ValueError:
            raise ValueError(f"Line {line_no}: could not parse a number from '{v}'.")

    if not out:
        raise ValueError(
            "No recognized fields found. Expected 'key: value' lines "
            "(lat, lon, alt_msl, agl, roll, pitch, yaw, cam_roll, cam_pitch, "
            "cam_yaw) or a JSON object.")
    return out


# ---------------------------------------------------------------------------
# Dialog
# ---------------------------------------------------------------------------

FIELD_ORDER_AC = ["lat", "lon", "alt_msl", "agl", "roll", "pitch", "yaw"]
FIELD_ORDER_CAM = ["cam_roll", "cam_pitch", "cam_yaw"]

FIELD_LABELS = {
    "lat": "Latitude (deg)",
    "lon": "Longitude (deg)",
    "alt_msl": "Altitude MSL (m)",
    "agl": "Height AGL (m)",
    "roll": "Roll (deg)",
    "pitch": "Pitch (deg)",
    "yaw": "Yaw / Heading (deg)",
    "cam_roll": "Gimbal Roll (deg)",
    "cam_pitch": "Gimbal Pitch (deg)",
    "cam_yaw": "Gimbal Yaw (deg)",
}


class AerialSurveyDialog(QDialog):
    """Non-modal: the operator can keep flying while this stays open and
    re-issue "Calculate & Place Marker" as new attitude data comes in.

    Deliberately compact (two fields per row, small margins) and clamped
    to the available screen on open, so it can never land larger than -
    or partly off - the operator's display."""

    def __init__(self, main_app, parent=None):
        super().__init__(parent or main_app)
        self.main_app = main_app
        self.setWindowTitle("Aerial Survey - Ground Target")
        self.setWindowIcon(self.main_app.windowIcon())
        self.setFixedWidth(360)

        self.fields: dict[str, QLineEdit] = {}

        layout = QVBoxLayout(self)
        layout.setContentsMargins(10, 8, 10, 8)
        layout.setSpacing(6)

        intro = QLabel(
            "Enter attitude manually, pull live telemetry, or load a file - "
            "then place the computed ground target on the map.")
        intro.setWordWrap(True)
        intro.setStyleSheet("color: #9A938C; font-size: 10px;")
        layout.addWidget(intro)

        source_row = QHBoxLayout()
        source_row.setSpacing(6)
        live_btn = QPushButton("Use Live Telemetry")
        live_btn.clicked.connect(self._fill_from_live_telemetry)
        file_btn = QPushButton("Load From File...")
        file_btn.clicked.connect(self._fill_from_file)
        source_row.addWidget(live_btn)
        source_row.addWidget(file_btn)
        layout.addLayout(source_row)

        ac_group = QGroupBox("Aircraft")
        self._add_compact_grid(ac_group, FIELD_ORDER_AC)
        layout.addWidget(ac_group)

        cam_group = QGroupBox("Gimbal / Camera")
        self._add_compact_grid(cam_group, FIELD_ORDER_CAM)
        layout.addWidget(cam_group)

        self.result_box = QPlainTextEdit()
        self.result_box.setReadOnly(True)
        self.result_box.setFixedHeight(100)
        self.result_box.setPlaceholderText("Computed target will appear here.")
        self.result_box.setStyleSheet("font-family: Consolas, monospace; font-size: 10px;")
        layout.addWidget(self.result_box)

        btn_row = QHBoxLayout()
        btn_row.setSpacing(6)
        calc_btn = QPushButton("Calculate && Place Marker")
        calc_btn.setDefault(True)
        calc_btn.clicked.connect(self._on_calculate)
        clear_btn = QPushButton("Clear Marker")
        clear_btn.clicked.connect(self._on_clear_marker)
        close_btn = QPushButton("Close")
        close_btn.clicked.connect(self.close)
        btn_row.addWidget(calc_btn)
        btn_row.addWidget(clear_btn)
        btn_row.addStretch()
        btn_row.addWidget(close_btn)
        layout.addLayout(btn_row)

        self._defaults_filled = False

    def _add_compact_grid(self, group: QGroupBox, keys: list[str]):
        """Two label+field pairs per row instead of one per row - roughly
        halves the vertical space a QFormLayout would take."""
        grid = QGridLayout(group)
        grid.setContentsMargins(8, 6, 8, 6)
        grid.setHorizontalSpacing(6)
        grid.setVerticalSpacing(4)
        for idx, key in enumerate(keys):
            row, col = divmod(idx, 2)
            label = QLabel(FIELD_LABELS[key])
            label.setStyleSheet("font-size: 10px;")
            edit = QLineEdit()
            edit.setPlaceholderText("0.0")
            edit.setFixedWidth(78)
            if key == "agl":
                edit.setToolTip(
                    "Height above the ground directly below the aircraft. "
                    "'Use Live Telemetry' fills this from the GCS's relative-"
                    "altitude reading (above home/launch) - the same flat-"
                    "terrain assumption the geometry itself makes.")
            self.fields[key] = edit
            grid.addWidget(label, row, col * 2)
            grid.addWidget(edit, row, col * 2 + 1)

    def showEvent(self, event):
        super().showEvent(event)
        self._clamp_to_screen()

    def _clamp_to_screen(self):
        """Never let the window open taller than, or partly off, the
        available screen - shrinks and re-centers it instead."""
        screen = self.screen() or self.main_app.screen()
        if screen is None:
            return
        avail = screen.availableGeometry()
        max_h = max(200, avail.height() - 60)
        self.setMaximumHeight(max_h)
        if self.height() > max_h:
            self.resize(self.width(), max_h)
        x = avail.center().x() - self.width() // 2
        y = avail.center().y() - self.height() // 2
        self.move(max(avail.left(), x), max(avail.top(), y))

    # ----- filling fields ------------------------------------------------

    def refresh_live_defaults(self):
        """Called every time the dialog is (re)opened. Only fills fields
        that are still blank, so it never clobbers a value the operator
        already typed or loaded from a file mid-session."""
        self._fill_from_live_telemetry(only_if_blank=True)

    def _fill_from_live_telemetry(self, only_if_blank: bool = False):
        app = self.main_app
        values = {}
        if app.drone_lat is not None:
            values["lat"] = app.drone_lat
        if app.drone_lon is not None:
            values["lon"] = app.drone_lon
        if app.drone_alt_amsl is not None:
            values["alt_msl"] = app.drone_alt_amsl
        if app.drone_alt is not None:
            values["agl"] = app.drone_alt
        if app.drone_roll is not None:
            values["roll"] = app.drone_roll
        if app.drone_pitch is not None:
            values["pitch"] = app.drone_pitch
        if app.drone_heading is not None:
            values["yaw"] = app.drone_heading

        pod_sample = getattr(app, "_last_pod_sample", None) or {}
        for src_key, dst_key in (("roll", "cam_roll"), ("pitch", "cam_pitch"), ("yaw", "cam_yaw")):
            v = pod_sample.get(src_key)
            if isinstance(v, (int, float)):
                values[dst_key] = v

        if not values and not only_if_blank:
            QMessageBox.information(
                self, "No live telemetry",
                "No live aircraft/gimbal telemetry is available yet - "
                "connect to the vehicle and/or the gimbal first.")
            return

        self._apply_values(values, only_if_blank=only_if_blank)

    def _fill_from_file(self):
        path, _ = QFileDialog.getOpenFileName(
            self, "Load attitude file", "",
            "Text/JSON files (*.txt *.json *.log);;All files (*)")
        if not path:
            return
        try:
            values = parse_attitude_file(path)
        except (ValueError, OSError) as exc:
            QMessageBox.warning(self, "Could not load file", str(exc))
            return
        self._apply_values(values, only_if_blank=False)

    def _apply_values(self, values: dict, only_if_blank: bool):
        for key, val in values.items():
            edit = self.fields.get(key)
            if edit is None:
                continue
            if only_if_blank and edit.text().strip():
                continue
            edit.setText(f"{val:.6f}".rstrip("0").rstrip("."))

    # ----- calculation -----------------------------------------------------

    def _read_inputs(self) -> GeoInputs | None:
        parsed = {}
        for key in FIELD_ORDER_AC + FIELD_ORDER_CAM:
            text = self.fields[key].text().strip()
            if not text:
                QMessageBox.warning(
                    self, "Missing value",
                    f"'{FIELD_LABELS[key]}' is empty. Fill it in, pull live "
                    "telemetry, or load it from a file.")
                self.fields[key].setFocus()
                return None
            try:
                parsed[key] = float(text)
            except ValueError:
                QMessageBox.warning(
                    self, "Invalid value",
                    f"'{FIELD_LABELS[key]}' must be a number, got '{text}'.")
                self.fields[key].setFocus()
                return None

        return self._build_inputs_or_warn(parsed)

    def _build_inputs_or_warn(self, parsed: dict) -> GeoInputs | None:
        try:
            return build_geo_inputs(parsed)
        except TypeError as exc:
            QMessageBox.critical(
                self, "aerial_survey.py mismatch",
                "The installed aerial_survey.py's GeoInputs doesn't match "
                f"what this dialog expects:\n\n{exc}")
            return None

    def _on_calculate(self):
        inputs = self._read_inputs()
        if inputs is None:
            return

        result = compute_geolocation(inputs)

        lines = [
            f"Target Lat/Lon    : {result.target_lat:.7f}, {result.target_lon:.7f}",
            f"Slant Range       : {result.slant_range:.1f} m",
            f"Ground Range      : {result.ground_range:.1f} m",
            f"Azimuth           : {result.azimuth_deg:.1f} deg",
            f"Depression        : {result.depression_deg:.1f} deg",
            f"Off-Nadir Angle   : {result.off_nadir_angle:.1f} deg",
            f"Vertical Drop     : {result.vertical_drop:.1f} m",
        ]
        if not result.valid_intersection:
            lines.append("")
            lines.append(
                "WARNING: line of sight never reaches the ground - "
                "marker NOT placed (check roll/pitch/yaw values).")
            self.result_box.setPlainText("\n".join(lines))
            return

        self.result_box.setPlainText("\n".join(lines))

        popup_html = self._build_popup_html(inputs, result)
        self.main_app.add_aerial_survey_marker(
            result.target_lat, result.target_lon, popup_html)

    def _on_clear_marker(self):
        self.main_app.clear_aerial_survey_marker()

    @staticmethod
    def _build_popup_html(inputs: GeoInputs, result) -> str:
        rows = [
            ("Target", f"{result.target_lat:.7f}, {result.target_lon:.7f}"),
            ("Slant range", f"{result.slant_range:.1f} m"),
            ("Ground range", f"{result.ground_range:.1f} m"),
            ("Azimuth", f"{result.azimuth_deg:.1f} deg"),
            ("Aircraft R/P/Y", f"{inputs.roll:.1f} / {inputs.pitch:.1f} / {inputs.yaw:.1f} deg"),
            ("Gimbal R/P/Y",
             f"{inputs.cam_roll:.1f} / {inputs.cam_pitch:.1f} / {inputs.cam_yaw:.1f} deg"),
            ("Updated", time.strftime("%H:%M:%S")),
        ]
        body = "".join(
            f'<div style="display:flex;justify-content:space-between;gap:14px;'
            f'padding:2px 0;"><span style="color:#9A938C;">{label}</span>'
            f'<span style="color:#F0EDE8;font-weight:600;">{value}</span></div>'
            for label, value in rows
        )
        return (
            '<div style="min-width:220px;font-family:sans-serif;font-size:12px;">'
            '<b style="color:#D4B02E;">Aerial Survey Target</b>'
            f'<div style="margin-top:4px;">{body}</div></div>'
        )
