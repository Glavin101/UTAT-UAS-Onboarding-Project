"""Flight-pattern generators.

Every function returns a list of local NED waypoints (north, east, down) in
metres. "down" is negative when the drone is above the origin, so a height
of 5 m is down = -5.
"""

import math

# Hard-coded ("preprogrammed") square: absolute local coordinates around the
# take-off point (the local origin). Units: metres north, metres east.
PREPROGRAMMED_SQUARE_NE = [
    (5.0, 0.0),
    (5.0, 5.0),
    (0.0, 5.0),
    (0.0, 0.0),
]


def preprogrammed_square(height_m: float):
    """The fixed square above, flown at `height_m` above the origin."""
    return [(n, e, -height_m) for n, e in PREPROGRAMMED_SQUARE_NE]


def square_from(start_n: float, start_e: float, down: float, side_m: float):
    """Square generated at runtime, starting and ending at the current position.

    Goes north, then east, then south, then back west to the start.
    """
    corners = [(side_m, 0.0), (side_m, side_m), (0.0, side_m), (0.0, 0.0)]
    return [(start_n + dn, start_e + de, down) for dn, de in corners]


def star(center_n: float, center_e: float, down: float, radius_m: float, points: int = 5):
    """A {points/2} star polygon (a pentagram for 5 points), drawn in one stroke.

    Starts at the tip pointing north, visits every second vertex, closes the
    shape, then returns to the centre.
    """
    if points < 5 or points % 2 == 0:
        raise ValueError("star needs an odd number of points >= 5")
    step = 2  # skip one vertex each time -> star instead of polygon
    wps = []
    for i in range(points + 1):  # +1 closes the shape
        k = (i * step) % points
        theta = 2.0 * math.pi * k / points  # 0 rad = north, clockwise towards east
        wps.append((center_n + radius_m * math.cos(theta),
                    center_e + radius_m * math.sin(theta),
                    down))
    wps.append((center_n, center_e, down))
    return wps


def circle(center_n: float, center_e: float, down: float, radius_m: float, segments: int = 24):
    """Circle approximated by `segments` waypoints, starting/ending at the north point,
    then back to the centre."""
    if segments < 3:
        raise ValueError("circle needs at least 3 segments")
    wps = []
    for i in range(segments + 1):
        theta = 2.0 * math.pi * i / segments
        wps.append((center_n + radius_m * math.cos(theta),
                    center_e + radius_m * math.sin(theta),
                    down))
    wps.append((center_n, center_e, down))
    return wps
