import math

import pytest

from uas_onboarding import patterns
from uas_onboarding.geo import LocalProjection

HOME = (47.397742, 8.545594, 488.0)  # PX4 SITL default home


def test_origin_maps_to_zero():
    p = LocalProjection(*HOME)
    n, e, d = p.to_local(*HOME)
    assert abs(n) < 1e-6 and abs(e) < 1e-6 and abs(d) < 1e-9


def test_one_millidegree_north_is_about_111m():
    p = LocalProjection(*HOME)
    n, e, _ = p.to_local(HOME[0] + 0.001, HOME[1], HOME[2])
    assert n == pytest.approx(111.19, abs=0.05)
    assert abs(e) < 1e-6


def test_round_trip():
    p = LocalProjection(*HOME)
    for n, e, d in [(10, 0, -5), (0, 10, -5), (-37.5, 81.2, -12), (250, -300, 0)]:
        lat, lon, alt = p.to_global(n, e, d)
        n2, e2, d2 = p.to_local(lat, lon, alt)
        assert (n2, e2, d2) == pytest.approx((n, e, d), abs=1e-6)


def test_default_global_square_is_about_10m():
    p = LocalProjection(*HOME)
    n, e, _ = p.to_local(47.397832, 8.545727, HOME[2])
    assert n == pytest.approx(10.0, abs=0.1)
    assert e == pytest.approx(10.0, abs=0.1)


def test_preprogrammed_square():
    wps = patterns.preprogrammed_square(5.0)
    assert len(wps) == 4
    assert all(d == -5.0 for _, _, d in wps)
    assert wps[-1][:2] == (0.0, 0.0)


def test_runtime_square_returns_to_start_with_equal_sides():
    wps = patterns.square_from(3.0, -2.0, -6.0, 4.0)
    pts = [(3.0, -2.0)] + [(n, e) for n, e, _ in wps]
    sides = [math.dist(a, b) for a, b in zip(pts, pts[1:])]
    assert sides == pytest.approx([4.0] * 4)
    assert pts[-1] == pts[0]


def test_star_vertices_on_circle_and_closed():
    wps = patterns.star(0.0, 0.0, -5.0, 4.0)
    assert len(wps) == 7  # 5 vertices + close + centre
    for n, e, _ in wps[:-1]:
        assert math.hypot(n, e) == pytest.approx(4.0)
    assert wps[0][:2] == pytest.approx(wps[5][:2])
    assert wps[-1][:2] == (0.0, 0.0)
    # pentagram edges are longer than pentagon edges
    edge = math.dist(wps[0][:2], wps[1][:2])
    assert edge == pytest.approx(2 * 4.0 * math.sin(math.radians(72)))


def test_circle():
    wps = patterns.circle(1.0, 1.0, -5.0, 3.0, segments=12)
    assert len(wps) == 14
    for n, e, _ in wps[:-1]:
        assert math.hypot(n - 1.0, e - 1.0) == pytest.approx(3.0)
