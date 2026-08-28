#!/usr/bin/env python3
"""
pod_panel.py — narrow icon dock for the MT11 features.

    from pod_panel import PodSideDock
    self.pod_dock = PodSideDock(self.pod_features, self.camera_view,
                                panel=PANEL, text=TEXT, gold=HIT_GOLD,
                                red=HIT_RED)
    self.pod_dock.reposition()          # also from CameraView's resize

Why the icons are painted, not typed
------------------------------------
Unicode symbol glyphs are a gamble: the font that has them on the
development machine is not the font Qt picks on the operator's, and a
missing glyph renders as a tofu box on a flight-critical control. These
are drawn with QPainter, so they render identically everywhere and scale
with the button instead of with the font.

Every control is icon-only with its meaning in the tooltip, which is what
lets the dock sit at ~150 px instead of 250. Two exceptions keep text:
the palette combo, because the swatch needs a name beside it, and the
source combos, because "zoom" and "thermal" have no honest icon.

Wide-angle is deliberately absent from the source combo: 0x11 will not
accept it, so offering it would be a control that always fails. The WIDE
lamp lights when the pod reports the wide sensor is live.

Recording is a toggle with no separate start and stop, so its icon
follows 0x0A rather than a local flag - otherwise the UI drifts out of
step after any change made from the app or an RC channel.
"""

from __future__ import annotations

import time

from PyQt6.QtCore import QPointF, QRectF, QSize, Qt, pyqtSlot
from PyQt6.QtGui import (QColor, QIcon, QImage, QLinearGradient, QPainter,
                         QPainterPath, QPen, QPixmap, QPolygonF)
from PyQt6.QtWidgets import (QComboBox, QDoubleSpinBox, QFrame, QGridLayout,
                             QHBoxLayout, QLabel, QPushButton, QScrollArea,
                             QSizePolicy, QVBoxLayout, QWidget)

from mt11_protocol import Source, WIDE_HANDOVER, THERMAL_W, THERMAL_H
from pod_features import SOURCE_CHOICES, SUB_CHOICES, PALETTE_CHOICES

ICON = 18


def _icon(name: str, colour: str = "#e6e6e6", size: int = ICON) -> QIcon:
    """One control icon, drawn rather than typed. See the module docstring."""
    pm = QPixmap(size, size)
    pm.fill(Qt.GlobalColor.transparent)
    p = QPainter(pm)
    p.setRenderHint(QPainter.RenderHint.Antialiasing, True)
    c = QColor(colour)
    pen = QPen(c, 1.6)
    pen.setCapStyle(Qt.PenCapStyle.RoundCap)
    pen.setJoinStyle(Qt.PenJoinStyle.RoundJoin)
    p.setPen(pen)
    p.setBrush(Qt.BrushStyle.NoBrush)
    s = size
    m = s * 0.5

    if name == "photo":                       # camera body + lens
        p.drawRoundedRect(QRectF(s * .12, s * .3, s * .76, s * .5), 2, 2)
        p.drawRect(QRectF(s * .34, s * .18, s * .3, s * .14))
        p.drawEllipse(QPointF(m, s * .56), s * .16, s * .16)
    elif name == "record":                     # filled dot
        p.setBrush(c)
        p.drawEllipse(QPointF(m, m), s * .28, s * .28)
    elif name == "stop":                       # filled square
        p.setBrush(c)
        p.drawRoundedRect(QRectF(s * .26, s * .26, s * .48, s * .48), 2, 2)
    elif name == "wide":                       # outward arrows
        for sx, sy in ((-1, -1), (1, 1)):
            x0, y0 = m + sx * s * .1, m + sy * s * .1
            x1, y1 = m + sx * s * .34, m + sy * s * .34
            p.drawLine(QPointF(x0, y0), QPointF(x1, y1))
            p.drawLine(QPointF(x1, y1), QPointF(x1 - sx * s * .16, y1))
            p.drawLine(QPointF(x1, y1), QPointF(x1, y1 - sy * s * .16))
    elif name == "link":                       # two interlocking rings
        p.drawEllipse(QPointF(s * .38, m), s * .2, s * .2)
        p.drawEllipse(QPointF(s * .62, m), s * .2, s * .2)
    elif name == "near":                       # small mountain
        p.drawPolyline(QPolygonF([QPointF(s * .16, s * .7),
                                  QPointF(s * .4, s * .38),
                                  QPointF(s * .62, s * .7)]))
        p.drawLine(QPointF(s * .12, s * .7), QPointF(s * .88, s * .7))
    elif name == "far":                        # distant peaks
        p.drawPolyline(QPolygonF([QPointF(s * .1, s * .68),
                                  QPointF(s * .3, s * .34),
                                  QPointF(s * .5, s * .68)]))
        p.drawPolyline(QPolygonF([QPointF(s * .44, s * .68),
                                  QPointF(s * .66, s * .28),
                                  QPointF(s * .9, s * .68)]))
    elif name == "auto":                       # focus brackets + dot
        for sx, sy in ((-1, -1), (1, -1), (-1, 1), (1, 1)):
            x, y = m + sx * s * .34, m + sy * s * .34
            p.drawLine(QPointF(x, y), QPointF(x - sx * s * .14, y))
            p.drawLine(QPointF(x, y), QPointF(x, y - sy * s * .14))
        p.setBrush(c)
        p.drawEllipse(QPointF(m, m), s * .08, s * .08)
    elif name == "laser":                      # crosshair + beam
        p.drawEllipse(QPointF(m, m), s * .22, s * .22)
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            p.drawLine(QPointF(m + dx * s * .28, m + dy * s * .28),
                       QPointF(m + dx * s * .44, m + dy * s * .44))
    elif name == "temp":                       # thermometer
        p.drawLine(QPointF(m, s * .2), QPointF(m, s * .6))
        p.setBrush(c)
        p.drawEllipse(QPointF(m, s * .7), s * .14, s * .14)
    elif name == "frame":                      # rectangle + corners
        p.drawRect(QRectF(s * .2, s * .24, s * .6, s * .52))
        p.setBrush(c)
        p.drawEllipse(QPointF(s * .34, s * .4), s * .06, s * .06)
        p.drawEllipse(QPointF(s * .66, s * .6), s * .06, s * .06)
    elif name == "shutter":                    # circular arrow (NUC)
        path = QPainterPath()
        path.arcMoveTo(QRectF(s * .22, s * .22, s * .56, s * .56), 60)
        path.arcTo(QRectF(s * .22, s * .22, s * .56, s * .56), 60, 280)
        p.drawPath(path)
        p.setBrush(c)
        p.drawPolygon(QPolygonF([QPointF(s * .62, s * .14),
                                 QPointF(s * .86, s * .28),
                                 QPointF(s * .6, s * .38)]))
    elif name == "apply":                      # tick
        p.drawPolyline(QPolygonF([QPointF(s * .2, s * .52),
                                  QPointF(s * .42, s * .72),
                                  QPointF(s * .8, s * .28)]))
    elif name in ("left", "right"):            # dock tab chevron
        d = -1 if name == "left" else 1
        p.drawPolyline(QPolygonF([QPointF(m + d * s * .12, s * .24),
                                  QPointF(m - d * s * .12, m),
                                  QPointF(m + d * s * .12, s * .76)]))
    p.end()
    return QIcon(pm)


# Colour ramps for the 0x1B palettes, cold left to hot right. These are
# APPROXIMATIONS drawn to be recognisable at a glance, not the pod's exact
# LUTs - the SDK publishes palette names and indices only.
PALETTE_RAMPS = {
    0:  [(0.0, "#000000"), (1.0, "#ffffff")],
    2:  [(0.0, "#1a0d05"), (0.5, "#8a4a1c"), (1.0, "#ffd9a0")],
    3:  [(0.0, "#00003c"), (0.25, "#5a0c7a"), (0.5, "#b52a5a"),
         (0.75, "#f07800"), (1.0, "#ffffc8")],
    4:  [(0.0, "#000060"), (0.25, "#0090ff"), (0.5, "#00c040"),
         (0.75, "#ffe000"), (1.0, "#ff0000")],
    5:  [(0.0, "#000000"), (0.5, "#0a4a1e"), (1.0, "#7cff7c")],
    6:  [(0.0, "#1a0040"), (0.35, "#4b0a8c"), (0.6, "#0090c8"),
         (0.8, "#00d0a0"), (1.0, "#ffe870")],
    7:  [(0.0, "#000000"), (0.7, "#6e6e6e"), (0.85, "#c81414"),
         (1.0, "#ff5a00")],
    8:  [(0.0, "#05140a"), (0.4, "#1e5a28"), (0.7, "#8ab43c"),
         (1.0, "#f0f0a0")],
    9:  [(0.0, "#000078"), (0.3, "#0064ff"), (0.5, "#00c8c8"),
         (0.7, "#ff00c8"), (1.0, "#ffffff")],
    10: [(0.0, "#ffffff"), (1.0, "#000000")],
    11: [(0.0, "#000000"), (0.55, "#787878"), (0.75, "#ffd200"),
         (1.0, "#ffffff")],
}


def palette_lut(value: int) -> list:
    """256 packed-ARGB entries, for use as a QImage colour table."""
    stops = sorted(PALETTE_RAMPS.get(value, [(0.0, "#000000"),
                                             (1.0, "#ffffff")]))
    table = []
    for i in range(256):
        t = i / 255.0
        lo, hi = stops[0], stops[-1]
        for a, b in zip(stops, stops[1:]):
            if a[0] <= t <= b[0]:
                lo, hi = a, b
                break
        f = (t - lo[0]) / ((hi[0] - lo[0]) or 1.0)
        c0, c1 = QColor(lo[1]), QColor(hi[1])
        table.append(QColor(
            int(c0.red() + (c1.red() - c0.red()) * f),
            int(c0.green() + (c1.green() - c0.green()) * f),
            int(c0.blue() + (c1.blue() - c0.blue()) * f)).rgb())
    return table


def palette_preview(value: int, source, w: int = 40, h: int = 22):
    """The live scene in one palette, or None.

    HONEST LIMIT: the pod colourises the thermal stream itself, so the
    frame is already tinted by the active palette. This re-maps its
    luminance - faithful when the live palette is greyscale (White Hot /
    Black Hot), indicative otherwise.
    """
    if source is None or source.isNull():
        return None
    small = source.scaled(w, h, Qt.AspectRatioMode.IgnoreAspectRatio,
                          Qt.TransformationMode.SmoothTransformation)
    idx = small.convertToFormat(QImage.Format.Format_Grayscale8) \
               .convertToFormat(QImage.Format.Format_Indexed8)
    idx.setColorTable(palette_lut(value))
    return QPixmap.fromImage(idx.convertToFormat(QImage.Format.Format_RGB32))


def palette_swatch(value: int, w: int = 40, h: int = 12) -> QPixmap:
    pm = QPixmap(w, h)
    pm.fill(Qt.GlobalColor.transparent)
    grad = QLinearGradient(0, 0, w, 0)
    for pos, col in PALETTE_RAMPS.get(value, [(0.0, "#000"), (1.0, "#fff")]):
        grad.setColorAt(pos, QColor(col))
    p = QPainter(pm)
    p.fillRect(0, 0, w, h, grad)
    p.setPen(QColor("#5a5a5a"))
    p.drawRect(0, 0, w - 1, h - 1)
    p.end()
    return pm


class PodFeaturePanel(QWidget):
    """Capture, zoom, focus, sources, ranging and thermal - icon driven."""

    BTN = 30
    # Which half of a stitched dual view carries thermal. Not documented;
    # see _thermal_region.
    THERMAL_HALF = "right"

    def __init__(self, features, parent=None, panel="#202225",
                 text="#e6e6e6", gold="#d4a24c", red="#c0392b"):
        super().__init__(parent)
        self.f = features
        self._panel, self._text, self._gold, self._red = \
            panel, text, gold, red
        self._gain_is_high = True
        self._frame = None            # last THERMAL picture, not any frame
        self._frame_at = 0.0
        self._main_raw = None         # live main_stream source from 0x10
        self._thermal_seen = False

        root = QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(5)
        for block in (self._status_block(), self._capture_block(),
                      self._zoom_block(), self._focus_block(),
                      self._source_block(), self._thermal_block()):
            root.addWidget(block)
            root.addWidget(self._divider())
        root.addStretch(1)

        self.setStyleSheet(
            f"QWidget {{ color:{text}; font-size:10px;"
            f" background:transparent; }}"
            f"QPushButton {{ background:{panel}; border:1px solid #4a4a4a;"
            f" border-radius:3px; padding:2px; }}"
            f"QPushButton:hover {{ border-color:{gold}; }}"
            f"QPushButton:disabled {{ border-color:#333; }}"
            f"QComboBox, QDoubleSpinBox {{ background:#191b1d; color:{text};"
            f" border:1px solid #4a4a4a; border-radius:3px; padding:2px;"
            f" font-size:10px; }}")

        self.f.state.connect(self.on_state)
        self.on_state({})

    # ------------------------------------------------------------ helpers

    def _divider(self) -> QFrame:
        line = QFrame()
        line.setFrameShape(QFrame.Shape.HLine)
        line.setFixedHeight(1)
        line.setStyleSheet("background:rgba(200,200,200,60); border:none;")
        return line

    def _cap(self, txt: str) -> QLabel:
        lab = QLabel(txt)
        lab.setStyleSheet(f"color:{self._gold}; font-size:9px;"
                          f" font-weight:600; letter-spacing:1px;")
        return lab

    def _ibtn(self, icon: str, slot, tip: str) -> QPushButton:
        """Icon-only button. The label lives in the tooltip, which is what
        keeps the dock narrow."""
        b = QPushButton()
        b.setIcon(_icon(icon, self._text))
        b.setIconSize(QSize(ICON, ICON))
        b.setFixedSize(self.BTN, self.BTN - 4)
        b.setToolTip(tip)
        b.setCursor(Qt.CursorShape.PointingHandCursor)
        b.clicked.connect(slot)
        return b

    def _section(self, title):
        w = QWidget()
        v = QVBoxLayout(w)
        v.setContentsMargins(0, 0, 0, 0)
        v.setSpacing(3)
        v.addWidget(self._cap(title))
        return w, v

    @staticmethod
    def _row(*widgets) -> QHBoxLayout:
        row = QHBoxLayout()
        row.setSpacing(3)
        for wdg in widgets:
            row.addWidget(wdg)
        row.addStretch(1)
        return row

    # ------------------------------------------------------------- blocks

    def _status_block(self) -> QWidget:
        w = QWidget()
        g = QGridLayout(w)
        g.setContentsMargins(0, 0, 0, 0)
        g.setSpacing(2)
        self.lbl_zoom = QLabel("--")
        self.lbl_zoom.setStyleSheet(
            f"color:{self._gold}; font-size:15px; font-weight:bold;")
        self.lbl_lens = QLabel("--")
        self.lbl_lens.setStyleSheet("color:#c8c8c8; font-size:9px;")
        self.lbl_src = QLabel("--")
        self.lbl_src.setStyleSheet("color:#c8c8c8; font-size:9px;")
        self.lbl_src.setWordWrap(True)
        # A lamp, not a word: the one thing worth reading at a glance is
        # whether the pod says the wide sensor is live.
        self.lbl_wide = QLabel("WIDE")
        self.lbl_wide.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.lbl_wide.setFixedHeight(15)
        g.addWidget(self.lbl_zoom, 0, 0)
        g.addWidget(self.lbl_wide, 0, 1)
        g.addWidget(self.lbl_lens, 1, 0, 1, 2)
        g.addWidget(self.lbl_src, 2, 0, 1, 2)
        g.setColumnStretch(0, 1)
        return w

    def _capture_block(self) -> QWidget:
        w, v = self._section("CAPTURE")
        self.btn_photo = self._ibtn(
            "photo", self.f.photo,
            "Take a photo (0x0C func 0). No ACK - the pod confirms with an "
            "unsolicited 0x0B, or not at all.")
        self.btn_rec = self._ibtn(
            "record", self.f.toggle_record,
            "Start recording (0x0C func 2). This is a TOGGLE; the icon "
            "follows the pod's own 0x0A record status.")
        self.lbl_card = QLabel("")
        self.lbl_card.setStyleSheet("color:#c8c8c8; font-size:9px;")
        v.addLayout(self._row(self.btn_photo, self.btn_rec, self.lbl_card))
        return w

    def _zoom_block(self) -> QWidget:
        w, v = self._section("ZOOM")
        self.spin_zoom = QDoubleSpinBox()
        self.spin_zoom.setRange(1.0, 30.9)
        self.spin_zoom.setSingleStep(0.5)
        self.spin_zoom.setDecimals(1)
        self.spin_zoom.setSuffix("x")
        self.spin_zoom.setFixedWidth(58)
        self.spin_zoom.setToolTip("Absolute zoom level")
        set_btn = self._ibtn(
            "apply", lambda: self.f.set_zoom(self.spin_zoom.value()),
            "Set absolute zoom (0x0F). Its ACK is a status byte, not the "
            "resulting level - the readout comes from 0x18.")
        v.addLayout(self._row(self.spin_zoom, set_btn))

        wide_btn = self._ibtn(
            "wide", self.f.go_wide,
            "Go wide: clears standard zoom, then sets absolute 1.0x. The "
            "two are independent and multiply together, so absolute 1.0x "
            "alone does not guarantee a wide view.")
        self.btn_link = self._ibtn(
            "link", self.f.toggle_zoom_linkage,
            "Zoom linkage (0x0C func 10): ties the thermal digital zoom to "
            "the visible zoom so both views frame the same scene.")
        v.addLayout(self._row(wide_btn, self.btn_link))
        return w

    def _focus_block(self) -> QWidget:
        w, v = self._section("FOCUS")
        near = QPushButton()
        far = QPushButton()
        for b, ic, tip in ((near, "near", "Focus nearer - held while pressed"),
                           (far, "far", "Focus farther - held while pressed")):
            b.setIcon(_icon(ic, self._text))
            b.setIconSize(QSize(ICON, ICON))
            b.setFixedSize(self.BTN, self.BTN - 4)
            b.setToolTip(tip + " (0x06 is a DIRECTION; release sends stop)")
            b.setCursor(Qt.CursorShape.PointingHandCursor)
        near.pressed.connect(lambda: self.f.focus(-1))
        far.pressed.connect(lambda: self.f.focus(+1))
        for b in (near, far):
            b.released.connect(lambda: self.f.focus(0))
        auto = self._ibtn(
            "auto", lambda: self.f.focus_at(960, 540, 1920, 1080),
            "Auto focus at frame centre (0x04). In stitched dual view the "
            "pod's x range is half the stream width.")
        v.addLayout(self._row(near, far, auto))
        return w

    def _source_block(self) -> QWidget:
        w, v = self._section("SOURCE")
        self.combo_main = self._combo(SOURCE_CHOICES, "Main stream source")
        self.combo_sub = self._combo(SUB_CHOICES, "Sub stream source")
        apply_btn = self._ibtn(
            "apply", self._apply_sources,
            "Apply video sources (0x11). Wide-angle is absent by design: "
            "the protocol's send enum does not accept it - use Go wide.")
        v.addWidget(self.combo_main)
        row = QHBoxLayout()
        row.setSpacing(3)
        row.addWidget(self.combo_sub, 1)
        row.addWidget(apply_btn)
        v.addLayout(row)
        return w

    def _combo(self, choices, tip) -> QComboBox:
        c = QComboBox()
        for label, value in choices:
            c.addItem(label, int(value))
        c.setToolTip(tip)
        c.setSizeAdjustPolicy(
            QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        c.setMinimumContentsLength(5)
        c.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Fixed)
        return c

    def _thermal_block(self) -> QWidget:
        w, v = self._section("THERMAL")
        self.combo_pal = QComboBox()
        for label, value in PALETTE_CHOICES:
            self.combo_pal.addItem(QIcon(palette_swatch(int(value))),
                                   label, int(value))
        self.combo_pal.setIconSize(QSize(40, 12))
        self.combo_pal.setToolTip(
            "Thermal palette (0x1B). Swatches are approximations of the "
            "pod's ramps, not exact LUTs.")
        self.combo_pal.setSizeAdjustPolicy(
            QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        self.combo_pal.setMinimumContentsLength(4)
        self.combo_pal.setSizePolicy(QSizePolicy.Policy.Ignored,
                                     QSizePolicy.Policy.Fixed)
        self.combo_pal.activated.connect(
            lambda _i: self.f.set_palette(self.combo_pal.currentData()))
        v.addWidget(self.combo_pal)

        # Live palette from 0x1A, not from the combo: if a write silently
        # fails, or someone changes it from the app, the bar and the combo
        # visibly disagree.
        self.bar_pal = QLabel()
        self.bar_pal.setFixedHeight(12)
        self.bar_pal.setScaledContents(True)
        self.bar_pal.setToolTip("Palette the pod is reporting")
        v.addWidget(self.bar_pal)

        self.lbl_pal_note = QLabel("")
        self.lbl_pal_note.setWordWrap(True)
        self.lbl_pal_note.setStyleSheet("color:#9a9a9a; font-size:8px;")
        self.lbl_pal_note.setToolTip(
            "Swatches re-map the live thermal picture. They can only "
            "update while the main stream is carrying thermal.")
        v.addWidget(self.lbl_pal_note)

        self.btn_gain = QPushButton("G?")
        self.btn_gain.setFixedSize(self.BTN, self.BTN - 4)
        self.btn_gain.setCursor(Qt.CursorShape.PointingHandCursor)
        self.btn_gain.clicked.connect(self._toggle_gain)
        shutter = self._ibtn(
            "shutter", self.f.thermal_shutter,
            "Thermal shutter / NUC (0x4F). The picture freezes briefly and "
            "the shutter clicks - that is normal.")
        v.addLayout(self._row(self.btn_gain, shutter))

        centre = self._ibtn(
            "temp", lambda: self.f.temp_point_norm(0.5, 0.5),
            f"Centre-point temperature (0x12), in the {THERMAL_W}x"
            f"{THERMAL_H} thermal frame")
        frame = self._ibtn(
            "frame", self.f.temp_full_frame,
            "Whole-frame min/max temperature (0x13)")
        stop = self._ibtn(
            "stop", self.f.temp_box_off,
            "Stop measuring. Continuous box measurement streams at 5 Hz "
            "until explicitly turned off.")
        laser = self._ibtn(
            "laser", self.f.read_laser,
            "Read laser target coordinates (0x17). Needs FC firmware "
            "4.6.0+ over the SIYI protocol.")
        v.addLayout(self._row(centre, frame, stop, laser))

        self.lbl_temp = QLabel("")
        self.lbl_laser = QLabel("")
        for lab in (self.lbl_temp, self.lbl_laser):
            lab.setWordWrap(True)
            lab.setStyleSheet("color:#d8d8d8; font-size:9px;")
            v.addWidget(lab)
        return w

    # ------------------------------------------------------- live previews

    def _thermal_region(self, qimg):
        """The THERMAL part of a frame, or None if this frame has none.

        The palette previews are meaningless over visible light, so the
        frame is only used when 0x10 says the main stream is actually
        carrying thermal:

          THERMAL         the whole frame is thermal
          ZOOM_THERMAL    stitched dual view - one half is thermal
          WIDE_THERMAL    likewise

        anything else is zoom or wide, and is ignored rather than
        recoloured into a convincing-looking lie.
        """
        main = self._main_raw
        if main == int(Source.THERMAL):
            return qimg
        if main in (int(Source.ZOOM_THERMAL), int(Source.WIDE_THERMAL)):
            # Which half carries thermal is not documented; the SDK only
            # says the pod halves the auto-focus x range in dual view. The
            # right half is the assumption - flip THERMAL_HALF if your pod
            # stitches the other way round.
            w, h = qimg.width(), qimg.height()
            x = w // 2 if self.THERMAL_HALF == "right" else 0
            return qimg.copy(x, 0, w // 2, h)
        return None

    def set_preview_frame(self, qimg) -> None:
        """Feed the live video frame; call from the GCS frame slot.

        Only thermal frames are kept. When the main stream is showing zoom
        or wide the last thermal picture stays on the swatches rather than
        being replaced by a recoloured visible-light image, which would
        look plausible and be wrong.

        Throttled: re-mapping eleven images per video frame would be
        brutal, and a thumbnail refreshed every couple of seconds is
        plenty for choosing a look.
        """
        if qimg is None or qimg.isNull():
            return
        region = self._thermal_region(qimg)
        if region is None:
            self._update_preview_note()
            return
        self.set_thermal_frame(region)

    def set_thermal_frame(self, qimg) -> None:
        """Feed a picture known to be thermal.

        Separate from set_preview_frame so the sub-stream can be wired
        straight in later - main thermal / sub zoom, or a second capture
        on .25:8554/video2 - without this class having to guess.
        """
        if qimg is None or qimg.isNull():
            return
        self._frame = qimg
        self._thermal_seen = True
        now = time.monotonic()
        if now - self._frame_at < 2.0:
            return
        self._frame_at = now
        for i in range(self.combo_pal.count()):
            pm = palette_preview(self.combo_pal.itemData(i), qimg)
            if pm is not None:
                self.combo_pal.setItemIcon(i, QIcon(pm))
        self.combo_pal.setIconSize(QSize(40, 22))
        self._refresh_bar()
        self._update_preview_note()

    def _update_preview_note(self) -> None:
        """Say plainly when the swatches are not the live thermal view."""
        if self._frame is not None:
            live = self._main_raw in (int(Source.THERMAL),
                                      int(Source.ZOOM_THERMAL),
                                      int(Source.WIDE_THERMAL))
            self.lbl_pal_note.setText("" if live else "last thermal frame")
        else:
            self.lbl_pal_note.setText("no thermal on this stream")

    def _refresh_bar(self) -> None:
        i = self.combo_pal.currentIndex()
        if i < 0:
            return
        value = self.combo_pal.itemData(i)
        live = palette_preview(value, self._frame, 150, 26)
        if live is not None:
            self.bar_pal.setFixedHeight(26)
            self.bar_pal.setPixmap(live)
        else:
            self.bar_pal.setFixedHeight(12)
            self.bar_pal.setPixmap(palette_swatch(value, 150, 12))

    # -------------------------------------------------------------- events

    def _toggle_gain(self) -> None:
        self.f.set_gain(not self._gain_is_high)

    def _apply_sources(self) -> None:
        self.f.set_sources(self.combo_main.currentData(),
                           self.combo_sub.currentData())

    @pyqtSlot(dict)
    def on_state(self, st: dict) -> None:
        zoom = st.get("zoom")
        wide = bool(st.get("sources", {}).get("wide_active"))
        self.lbl_zoom.setText("--" if zoom is None else f"{zoom:.1f}x")
        if zoom is None:
            self.lbl_lens.setText("no reply")
        else:
            self.lbl_lens.setText(
                "wide sensor live" if wide else
                f"zoom sensor (wide below {WIDE_HANDOVER:g}x)")
        self.lbl_wide.setStyleSheet(
            f"color:{'#1a1a1a' if wide else '#6a6a6a'};"
            f" background:{self._gold if wide else 'transparent'};"
            f" border:1px solid {self._gold if wide else '#4a4a4a'};"
            f" border-radius:3px; font-size:8px; font-weight:bold;")
        self.lbl_wide.setToolTip(
            "The pod reports the wide-angle sensor is live - the only "
            "positive confirmation available" if wide else
            "The pod is not reporting the wide-angle sensor")

        src = st.get("sources") or {}
        if src:
            self.lbl_src.setText(f"{src.get('main','?')} / "
                                 f"{src.get('sub','?')}")
            if src.get("main_raw") != self._main_raw:
                self._main_raw = src.get("main_raw")
                self._update_preview_note()

        cam = st.get("camera") or {}
        rec = cam.get("record")
        recording = rec == "recording"
        no_card = rec == "NO TF CARD"
        self.btn_rec.setIcon(_icon("stop" if recording else "record",
                                   self._red if recording else self._text))
        self.btn_rec.setToolTip("Stop recording" if recording
                                else "Start recording (0x0C func 2 toggles)")
        self.lbl_card.setText("no card" if no_card else "")
        self.lbl_card.setStyleSheet(
            f"color:{self._red}; font-size:9px;" if no_card
            else "color:#c8c8c8; font-size:9px;")
        self.btn_photo.setEnabled(not no_card)
        self.btn_rec.setEnabled(not no_card)

        linked = cam.get("zoom_linkage")
        if linked is not None:
            self.btn_link.setIcon(
                _icon("link", self._gold if linked else "#6a6a6a"))
            self.btn_link.setToolTip(
                f"Zoom linkage is {'ON' if linked else 'off'} - ties the "
                f"thermal digital zoom to the visible zoom (0x0C func 10)")

        laser = st.get("laser")
        if laser:
            self.lbl_laser.setText(f"{laser[1]:.5f}, {laser[0]:.5f}")
        tp = st.get("temp_point")
        if tp is not None:
            self.lbl_temp.setText(f"{tp:.1f} C")
        tb = st.get("temp_box")
        if tb:
            self.lbl_temp.setText(f"{tb['min']:.0f} / {tb['max']:.0f} C")

        pal = st.get("palette")
        if pal:
            i = self.combo_pal.findText(pal)
            if i >= 0:
                if i != self.combo_pal.currentIndex():
                    self.combo_pal.setCurrentIndex(i)
                self._refresh_bar()
        gain = st.get("gain")
        if gain:
            self._gain_is_high = gain.startswith("High")
            self.btn_gain.setText("HI" if self._gain_is_high else "LO")
            self.btn_gain.setToolTip(
                f"Thermal gain: {gain}. Gain sets the measurable RANGE - "
                f"high tops out at +150 C, so a hotter target reads nothing "
                f"until you switch to low.")


class PodSideDock(QWidget):
    """Collapsible right-edge dock. Collapsed by default, translucent open."""

    MAX_W = 172
    MIN_W = 150
    TAB_W = 18
    MARGIN = 6
    ALPHA = 150
    # Kept clear at the bottom-right for the round gimbal pad (104 px plus
    # its own margin) and the camera control strip below it. A full-height
    # dock sat on top of both, which is exactly the controls an operator
    # reaches for while the dock is open.
    RESERVE_BOTTOM = 130
    # Never taller than this fraction of the video, however much content
    # there is: a band that reaches the top and bottom edges reads as a
    # sidebar rather than an overlay, and hides more picture than it needs.
    MAX_FRACTION = 0.74
    MIN_H = 150

    def __init__(self, features, parent=None, panel="#202225",
                 text="#e6e6e6", gold="#d4a24c", red="#c0392b",
                 alpha: int | None = None):
        super().__init__(parent)
        self._open = False
        self._gold = gold
        self._alpha = self.ALPHA if alpha is None else max(60, min(255, alpha))
        self.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)
        # No WA_TranslucentBackground: this is a child widget, so Qt paints
        # the video underneath first and an rgba background composites over
        # it. That attribute is for top-level windows and would punch a hole.

        self.tab = QPushButton(self)
        self.tab.setIcon(_icon("left", gold, 14))
        self.tab.setIconSize(QSize(14, 14))
        self.tab.setFixedWidth(self.TAB_W)
        self.tab.setToolTip("Pod controls")
        self.tab.setCursor(Qt.CursorShape.PointingHandCursor)
        self.tab.clicked.connect(self.toggle)
        self.tab.setStyleSheet(
            f"QPushButton {{ background:rgba(24,26,28,{self._alpha});"
            f" border:1px solid #4a4a4a; border-right:none;"
            f" border-top-left-radius:4px; border-bottom-left-radius:4px; }}"
            f"QPushButton:hover {{ background:rgba(40,43,46,245); }}")

        self.body = QFrame(self)
        self._style_body()

        self.scroll = QScrollArea(self.body)
        self.scroll.setWidgetResizable(True)
        self.scroll.setFrameShape(QFrame.Shape.NoFrame)
        self.scroll.setHorizontalScrollBarPolicy(
            Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self.scroll.setStyleSheet(
            "QScrollArea { background:transparent; border:none; }"
            "QScrollBar:vertical { background:transparent; width:6px; }"
            "QScrollBar::handle:vertical { background:#4a4a4a;"
            " border-radius:3px; min-height:20px; }"
            "QScrollBar::add-line, QScrollBar::sub-line { height:0; }"
            "QScrollBar::add-page, QScrollBar::sub-page"
            " { background:transparent; }")

        self.content = PodFeaturePanel(features, panel=panel, text=text,
                                       gold=gold, red=red)
        # Controls stay near-opaque even though the dock is see-through: a
        # translucent combo over moving video is unreadable, and the
        # transparency is for situational awareness, not for hiding buttons.
        self.content.setStyleSheet(
            self.content.styleSheet() +
            "QPushButton { background:rgba(32,34,37,225); }"
            "QComboBox, QDoubleSpinBox { background:rgba(20,22,24,235); }")
        self.scroll.setWidget(self.content)

        bl = QVBoxLayout(self.body)
        bl.setContentsMargins(6, 6, 3, 6)
        bl.addWidget(self.scroll)
        self.body.hide()

        lay = QHBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(0)
        lay.addWidget(self.tab, 0, Qt.AlignmentFlag.AlignVCenter)
        lay.addWidget(self.body, 1)

    def _style_body(self) -> None:
        self.body.setStyleSheet(
            f"QFrame {{ background:rgba(20,22,24,{self._alpha});"
            f" border-left:1px solid rgba(160,160,160,120); }}")

    def set_alpha(self, alpha: int) -> None:
        self._alpha = max(60, min(255, alpha))
        self._style_body()

    def set_preview_frame(self, qimg) -> None:
        """Forward the live frame. Skipped while collapsed: re-mapping
        thumbnails nobody can see is wasted work."""
        if self._open:
            self.content.set_preview_frame(qimg)

    def toggle(self) -> None:
        self._open = not self._open
        self.body.setVisible(self._open)
        self.tab.setIcon(_icon("right" if self._open else "left",
                               self._gold, 14))
        self.reposition()

    def _band(self, ph: int) -> tuple[int, int]:
        """The vertical strip the dock may occupy: from the top margin down
        to whatever is reserved for the gimbal pad and control strip."""
        top = self.MARGIN
        bottom = max(top + self.MIN_H, ph - self.RESERVE_BOTTOM)
        return top, bottom

    def reposition(self) -> None:
        """Pin to the right edge, centred in the free band above the gimbal
        pad. Call from the parent's resizeEvent."""
        p = self.parentWidget()
        if p is None:
            return
        ph, pw = p.height(), p.width()
        top, bottom = self._band(ph)
        band = max(self.MIN_H, bottom - top)

        if self._open:
            body_w = max(self.MIN_W, min(self.MAX_W, int(pw * 0.30)))
            w = self.TAB_W + body_w
            # Only as tall as the content actually needs. Asking the panel
            # rather than filling the band keeps the dock a floating card
            # instead of a sidebar, and the scroll area still handles the
            # case where the content does not fit.
            wanted = self.content.sizeHint().height() + 16
            h = max(self.MIN_H,
                    min(wanted, band, int(ph * self.MAX_FRACTION)))
            # A band that stops mid-row looks broken, and the sliced row is
            # not obviously scrollable. Only round DOWN to a whole row, so
            # the dock never grows past the space it was given.
            if h < wanted:
                h -= (h - self.MIN_H) % 28
            self.tab.setFixedHeight(min(80, h))
        else:
            w, h = self.TAB_W, min(80, band)
            self.tab.setFixedHeight(h)

        y = top + max(0, (band - h) // 2)
        y = max(self.MARGIN, min(y, ph - h - self.MARGIN))
        self.setGeometry(max(0, pw - w), y, w, h)
        self.raise_()