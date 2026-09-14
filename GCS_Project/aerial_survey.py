"""
Aerial Survey — Fixed Camera Under Aircraft
Python port of the geolocation math from the original Dart/Flutter app.

Note: This file ports only the computational core (Vec3 math, body/camera
rotation, and computeGeolocation). The original Dart file also contains a
full Flutter UI (map view, camera view, custom painters, timers, buttons).
There is no 1:1 Python equivalent of Flutter widgets — if you need a UI on
top of this logic, it should be rebuilt in a Python UI framework (e.g.
Tkinter, PyQt, or a web UI with Streamlit/Flask), using this module as the
backend.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List

Mat3 = List[List[float]]

EARTH_RADIUS = 6378137.0  # meters


# ---------------------------------------------------------------------------
# Vector math
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class Vec3:
    x: float
    y: float
    z: float

    @property
    def length(self) -> float:
        return math.sqrt(self.x * self.x + self.y * self.y + self.z * self.z)

    @property
    def normalized(self) -> "Vec3":
        l = self.length
        if l == 0:
            return self
        return Vec3(self.x / l, self.y / l, self.z / l)


def mat_vec(m: Mat3, v: Vec3) -> Vec3:
    return Vec3(
        m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
        m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
        m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z,
    )


def d2r(d: float) -> float:
    return d * math.pi / 180.0


def r2d(r: float) -> float:
    return r * 180.0 / math.pi


def dcm_body_to_local(roll_deg: float, pitch_deg: float, yaw_deg: float) -> Mat3:
    r, p, y = d2r(roll_deg), d2r(pitch_deg), d2r(yaw_deg)
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)

    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


# Nominal camera-to-body alignment (identity — camera axes == body axes)
K_CAM_TO_BODY_NOMINAL: Mat3 = [
    [1, 0, 0],
    [0, 1, 0],
    [0, 0, 1],
]


# ---------------------------------------------------------------------------
# Geolocation model
# ---------------------------------------------------------------------------

@dataclass
class GeoInputs:
    lat: float
    lon: float
    altitude_msl: float   # Aircraft's absolute altitude above sea level (m)
    agl: float            # Aircraft's height above the ground directly below it (m)
    roll: float
    pitch: float
    yaw: float
    cam_roll: float
    cam_pitch: float
    cam_yaw: float


@dataclass
class GeoResult:
    target_lat: float
    target_lon: float
    ground_elevation_msl: float   # Derived: altitude_msl - agl
    azimuth_deg: float
    depression_deg: float
    off_nadir_angle: float
    slant_range: float
    ground_range: float
    vertical_drop: float
    north_offset: float
    east_offset: float
    valid_intersection: bool


def compute_geolocation(i: GeoInputs) -> GeoResult:
    """
    The camera's look direction is defined purely by its own roll/pitch/yaw,
    starting from straight-down (nadir) boresight — no lens calibration or
    per-pixel ray math involved. Camera is treated as collocated with the
    aircraft (no lever arm).

    Height used for the ground-intersection geometry comes from AGL (height
    above the ground directly below the aircraft), assuming flat terrain
    under the target as well. altitude_msl is used only to derive the
    ground elevation for reference/traceability; it does not otherwise
    affect the geometry.
    """
    d_cam = Vec3(0, 0, 1)

    cam_rot = dcm_body_to_local(i.cam_roll, i.cam_pitch, i.cam_yaw)
    after_cam = mat_vec(cam_rot, d_cam)
    d_body = mat_vec(K_CAM_TO_BODY_NOMINAL, after_cam)

    body_to_local = dcm_body_to_local(i.roll, i.pitch, i.yaw)
    d_local = mat_vec(body_to_local, d_body)

    ground_elevation_msl = i.altitude_msl - i.agl
    h = i.agl

    lat = i.lat
    lon = i.lon
    north = 0.0
    east = 0.0
    valid_intersection = True

    if d_local.z <= 1e-9:
        valid_intersection = False
    else:
        t = h / d_local.z
        north = t * d_local.x
        east = t * d_local.y
        lat = i.lat + r2d(north / EARTH_RADIUS)
        lon = i.lon + r2d(east / (EARTH_RADIUS * math.cos(d2r(i.lat))))

    ground_range = math.sqrt(north * north + east * east)
    slant_range = math.sqrt(ground_range * ground_range + h * h)
    azimuth = (r2d(math.atan2(east, north)) + 360) % 360
    depression = r2d(math.atan2(h, ground_range))
    off_nadir_angle = r2d(math.atan2(ground_range, h))

    return GeoResult(
        target_lat=lat,
        target_lon=lon,
        ground_elevation_msl=ground_elevation_msl,
        azimuth_deg=azimuth,
        depression_deg=depression,
        off_nadir_angle=off_nadir_angle,
        slant_range=slant_range,
        ground_range=ground_range,
        vertical_drop=h,
        north_offset=north,
        east_offset=east,
        valid_intersection=valid_intersection,
    )


def destination(lat: float, lon: float, bearing_deg: float, meters: float) -> tuple[float, float]:
    """Great-circle destination point given a start point, bearing, and distance."""
    br = d2r(bearing_deg)
    lat1 = d2r(lat)
    lon1 = d2r(lon)
    delta = meters / EARTH_RADIUS

    lat2 = math.asin(
        math.sin(lat1) * math.cos(delta) + math.cos(lat1) * math.sin(delta) * math.cos(br)
    )
    lon2 = lon1 + math.atan2(
        math.sin(br) * math.sin(delta) * math.cos(lat1),
        math.cos(delta) - math.sin(lat1) * math.sin(lat2),
    )

    return r2d(lat2), r2d(lon2)


# ---------------------------------------------------------------------------
# CLI (mirrors the default values from the Flutter app's text fields)
# ---------------------------------------------------------------------------

def main() -> None:
    inputs = GeoInputs(
        lat=33.684545,
        lon=73.047821,
        altitude_msl=1300.0,
        agl=1250.0,
        roll=2.35,
        pitch=-3.10,
        yaw=87.65,
        cam_roll=0.00,
        cam_pitch=0.00,
        cam_yaw=0.00,
    )

    result = compute_geolocation(inputs)

    print("Aerial Survey - Fixed Camera Under Aircraft")
    print("-" * 44)
    print(f"Target Lat/Lon      : {result.target_lat:.6f}, {result.target_lon:.6f}")
    print(f"Ground Elevation MSL: {result.ground_elevation_msl:.2f} m")
    print(f"Azimuth             : {result.azimuth_deg:.2f} deg")
    print(f"Depression          : {result.depression_deg:.2f} deg")
    print(f"Off-Nadir Angle     : {result.off_nadir_angle:.2f} deg")
    print(f"Slant Range         : {result.slant_range:.2f} m")
    print(f"Ground Range        : {result.ground_range:.2f} m")
    print(f"Vertical Drop       : {result.vertical_drop:.2f} m")
    print(f"North/East Offset   : {result.north_offset:.2f} m, {result.east_offset:.2f} m")
    print(f"Valid Intersection  : {result.valid_intersection}")


if __name__ == "__main__":
    main()
