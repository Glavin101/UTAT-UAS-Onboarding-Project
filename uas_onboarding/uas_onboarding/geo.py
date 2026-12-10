"""Convert between global (lat/lon/alt) and PX4 local NED coordinates.

PX4 only accepts *local* NED position setpoints in offboard mode, so to fly
to a GPS coordinate we project it into the local frame whose origin
(ref_lat, ref_lon, ref_alt) PX4 publishes in VehicleLocalPosition.

This is the same azimuthal equidistant projection PX4 uses internally
(src/lib/geo/geo.cpp, MapProjection::project / reproject).
"""

import math

EARTH_RADIUS_M = 6371000.0
_EPS = 1e-12


class LocalProjection:
    """Projection anchored at the local-frame origin published by PX4."""

    def __init__(self, ref_lat_deg: float, ref_lon_deg: float, ref_alt_m: float):
        self.ref_lat = math.radians(ref_lat_deg)
        self.ref_lon = math.radians(ref_lon_deg)
        self.ref_alt = ref_alt_m
        self._sin_ref_lat = math.sin(self.ref_lat)
        self._cos_ref_lat = math.cos(self.ref_lat)

    def to_local(self, lat_deg: float, lon_deg: float, alt_amsl_m: float):
        """Global (deg, deg, m AMSL) -> local NED (north, east, down) in metres."""
        lat = math.radians(lat_deg)
        lon = math.radians(lon_deg)
        sin_lat, cos_lat = math.sin(lat), math.cos(lat)
        cos_d_lon = math.cos(lon - self.ref_lon)

        arg = self._sin_ref_lat * sin_lat + self._cos_ref_lat * cos_lat * cos_d_lon
        c = math.acos(max(-1.0, min(1.0, arg)))
        k = 1.0 if abs(c) < _EPS else c / math.sin(c)

        north = k * (self._cos_ref_lat * sin_lat
                     - self._sin_ref_lat * cos_lat * cos_d_lon) * EARTH_RADIUS_M
        east = k * cos_lat * math.sin(lon - self.ref_lon) * EARTH_RADIUS_M
        down = -(alt_amsl_m - self.ref_alt)
        return north, east, down

    def to_global(self, north: float, east: float, down: float):
        """Local NED (m) -> global (lat deg, lon deg, alt m AMSL)."""
        x = north / EARTH_RADIUS_M
        y = east / EARTH_RADIUS_M
        c = math.hypot(x, y)
        if c > _EPS:
            sin_c, cos_c = math.sin(c), math.cos(c)
            lat = math.asin(cos_c * self._sin_ref_lat + x * sin_c * self._cos_ref_lat / c)
            lon = self.ref_lon + math.atan2(
                y * sin_c,
                c * self._cos_ref_lat * cos_c - x * self._sin_ref_lat * sin_c)
        else:
            lat, lon = self.ref_lat, self.ref_lon
        return math.degrees(lat), math.degrees(lon), self.ref_alt - down
