import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "mission"))
from geo import enu_to_geodetic, geodetic_to_enu, horizontal_distance_m  # noqa: E402
from inspection_plan import (A320, AIRCRAFT_LAT, AIRCRAFT_LON, INSPECTION_POINTS,  # noqa: E402
                             body_to_enu, build_waypoints, check_plan)


def test_enu_roundtrip():
    for e, n, u in [(0, 0, 0), (18.8, -17.9, 12), (-500, 1200, 50)]:
        lat, lon, alt = enu_to_geodetic(e, n, u, AIRCRAFT_LAT, AIRCRAFT_LON, 400)
        e2, n2, u2 = geodetic_to_enu(lat, lon, alt, AIRCRAFT_LAT, AIRCRAFT_LON, 400)
        assert max(abs(e - e2), abs(n - n2), abs(u - u2)) < 1e-6


def test_one_degree_latitude():
    # 1 deg of latitude at ~47 deg N is ~111.2 km
    d = horizontal_distance_m(47.0, 8.0, 48.0, 8.0)
    assert 111_000 < d < 111_400


def test_body_to_enu_heading():
    assert body_to_enu(10, 0, 0) == (0.0, 10.0)                     # nose north
    e, n = body_to_enu(10, 0, 90)                                   # nose east
    assert math.isclose(e, 10) and abs(n) < 1e-9
    e, n = body_to_enu(0, 5, 0)                                     # right wing east
    assert math.isclose(e, 5) and abs(n) < 1e-9


def test_waypoint_order_and_geometry():
    wps = build_waypoints()
    assert [w.name for w in wps] == ["Nose", "Left Wing", "Right Wing", "Tail", "Nose"]
    nose, lw, rw, tail = wps[:4]
    assert nose.north > 18 and abs(nose.east) < 1e-6
    assert math.isclose(rw.east - lw.east, A320["wingspan"], abs_tol=1e-6)
    assert tail.north < -15
    # GPS waypoint really is at the planned metres from the aircraft
    d = horizontal_distance_m(AIRCRAFT_LAT, AIRCRAFT_LON, nose.lat, nose.lon)
    assert math.isclose(d, A320["length"] / 2, abs_tol=0.01)


def test_plan_is_safe():
    assert check_plan()
    for p in INSPECTION_POINTS:
        assert p.hover_agl - p.z >= 4.0
