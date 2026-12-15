"""A320 inspection plan: aircraft geometry, inspection points and conversion of
those points into GPS waypoints.

Single source of truth used by the Gazebo model generator, the missions,
the planner and the plots.

Aircraft body frame used here:  x = forward (towards nose), y = right wing,
z = up from the ground, origin = mid-fuselage on the ground.
"""
from dataclasses import dataclass
import math

from .geo import enu_to_geodetic

# ---------------------------------------------------------------------------
# Airbus A320-200 main dimensions (Airbus "A320 Aircraft Characteristics -
# Airport and Maintenance Planning", section 2-1): overall length 37.57 m,
# wingspan 35.80 m (with sharklets), overall height 11.76 m, fuselage
# diameter 3.95 m.
# ---------------------------------------------------------------------------
A320 = dict(
    length=37.57,
    wingspan=35.80,
    height=11.76,
    fuselage_diameter=3.95,
    fuselage_axis_z=3.30,         # height of fuselage centre line above ground
    wing_root_x=2.0,              # leading edge position at the root
    wing_tip_x=-6.5,              # wing tip position (25 deg sweep)
    wing_z=2.6,
    htail_span=12.45,
    engine_y=5.75,
)

# Default GPS reference of the aircraft (mid-fuselage on the ground). This is
# the <spherical_coordinates> origin of worlds/a320_inspection.sdf, i.e. where
# the aircraft is parked in Gazebo. On a real apron, survey these with RTK GPS.
AIRCRAFT_LAT = 47.397971057728974
AIRCRAFT_LON = 8.546163739800146
AIRCRAFT_HEADING_DEG = 0.0        # nose direction, degrees clockwise from north

TRANSIT_AGL_M = 20.0              # safe transit altitude (fin is 11.76 m)
MIN_CLEARANCE_M = 4.0             # min vertical clearance camera <-> surface


@dataclass
class InspectionPoint:
    name: str
    fwd: float        # feature position in aircraft body frame [m]
    right: float
    z: float          # feature height above ground [m]
    hover_agl: float  # UAV hover altitude above ground at this point [m]


# Order matches the reference MATLAB animation (Step 15 - UAV Camera Inspection):
# Nose -> Left Wing -> Right Wing -> Tail -> back to Nose.
_half_len = A320["length"] / 2.0
_half_span = A320["wingspan"] / 2.0
INSPECTION_POINTS = [
    InspectionPoint("Nose",       _half_len,         0.0,        A320["fuselage_axis_z"], 10.0),
    InspectionPoint("Left Wing",  A320["wing_tip_x"], -_half_span, A320["wing_z"],          9.0),
    InspectionPoint("Right Wing", A320["wing_tip_x"],  _half_span, A320["wing_z"],          9.0),
    InspectionPoint("Tail",      -_half_len + 1.5,   0.0,        A320["height"],         18.0),
    InspectionPoint("Nose",       _half_len,         0.0,        A320["fuselage_axis_z"], 10.0),
]


def body_to_enu(fwd, right, heading_deg):
    """Aircraft body (forward, right) -> local (east, north)."""
    h = math.radians(heading_deg)
    east = fwd * math.sin(h) + right * math.cos(h)
    north = fwd * math.cos(h) - right * math.sin(h)
    return east, north


@dataclass
class GpsWaypoint:
    name: str
    lat: float
    lon: float
    hover_agl: float
    east: float
    north: float
    feature_z: float


def build_waypoints(ref_lat=AIRCRAFT_LAT, ref_lon=AIRCRAFT_LON,
                    heading_deg=AIRCRAFT_HEADING_DEG, points=None):
    """Convert the inspection points into GPS waypoints (lat/lon + AGL)."""
    points = points or INSPECTION_POINTS
    wps = []
    for p in points:
        e, n = body_to_enu(p.fwd, p.right, heading_deg)
        lat, lon, _ = enu_to_geodetic(e, n, 0.0, ref_lat, ref_lon, 0.0)
        wps.append(GpsWaypoint(p.name, lat, lon, p.hover_agl, e, n, p.z))
    return wps


def check_plan(points=None, transit_agl=TRANSIT_AGL_M):
    """Pre-flight sanity checks; raises ValueError on an unsafe plan."""
    points = points or INSPECTION_POINTS
    if transit_agl < A320["height"] + MIN_CLEARANCE_M:
        raise ValueError(f"transit altitude {transit_agl} m does not clear the "
                         f"{A320['height']} m fin by {MIN_CLEARANCE_M} m")
    for p in points:
        if p.hover_agl - p.z < MIN_CLEARANCE_M:
            raise ValueError(f"{p.name}: hover {p.hover_agl} m is only "
                             f"{p.hover_agl - p.z:.1f} m above the surface")
        if p.hover_agl > transit_agl:
            raise ValueError(f"{p.name}: hover altitude above transit altitude")
    return True


# ---------------------------------------------------------------------------
# RRT* + PD mission: view-points are lower/closer than the simple GPS mission,
# so the planner has to route around the airframe. Each must keep at least the
# planning margin (3 m required separation + 0.5 m error budget) from every
# surface; checked in tests.
# ---------------------------------------------------------------------------
PAD_EN = (0.0, -35.0)            # take-off / landing pad (ENU, from aircraft datum)
PAD_HOVER_AGL = 3.0              # hover height above the pad before/after the route
RRT_VIEW_AGL = {"Nose": 9.0, "Left Wing": 9.0, "Right Wing": 9.0, "Tail": 16.5}


def viewpoints_enu(heading_deg=AIRCRAFT_HEADING_DEG, points=None, view_agl=None):
    """[(name, np.array([E, N, U]))] of the inspection view-points."""
    import numpy as np
    points = points or INSPECTION_POINTS
    view_agl = view_agl or RRT_VIEW_AGL
    out = []
    for p in points:
        e, n = body_to_enu(p.fwd, p.right, heading_deg)
        out.append((p.name, np.array([e, n, view_agl.get(p.name, p.hover_agl)])))
    return out
