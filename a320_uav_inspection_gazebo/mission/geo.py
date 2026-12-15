"""WGS-84 geodesy helpers: convert between GPS (lat, lon, alt) and a local
East-North-Up (ENU) frame in metres.

Exact ECEF-based conversion (no flat-earth approximation), so it is valid for
any distance; no third-party dependencies.
"""
import math

# WGS-84 ellipsoid
_A = 6378137.0                  # semi-major axis [m]
_F = 1.0 / 298.257223563        # flattening
_E2 = _F * (2.0 - _F)           # first eccentricity squared


def geodetic_to_ecef(lat_deg, lon_deg, alt_m):
    lat, lon = math.radians(lat_deg), math.radians(lon_deg)
    sl, cl = math.sin(lat), math.cos(lat)
    n = _A / math.sqrt(1.0 - _E2 * sl * sl)
    x = (n + alt_m) * cl * math.cos(lon)
    y = (n + alt_m) * cl * math.sin(lon)
    z = (n * (1.0 - _E2) + alt_m) * sl
    return x, y, z


def ecef_to_geodetic(x, y, z):
    lon = math.atan2(y, x)
    p = math.hypot(x, y)
    lat = math.atan2(z, p * (1.0 - _E2))
    for _ in range(10):  # converges to < 1 mm in 2-3 iterations
        sl = math.sin(lat)
        n = _A / math.sqrt(1.0 - _E2 * sl * sl)
        alt = p / math.cos(lat) - n
        lat = math.atan2(z, p * (1.0 - _E2 * n / (n + alt)))
    sl = math.sin(lat)
    n = _A / math.sqrt(1.0 - _E2 * sl * sl)
    alt = p / math.cos(lat) - n
    return math.degrees(lat), math.degrees(lon), alt


def _enu_basis(lat0_deg, lon0_deg):
    lat, lon = math.radians(lat0_deg), math.radians(lon0_deg)
    sl, cl, so, co = math.sin(lat), math.cos(lat), math.sin(lon), math.cos(lon)
    east = (-so, co, 0.0)
    north = (-sl * co, -sl * so, cl)
    up = (cl * co, cl * so, sl)
    return east, north, up


def enu_to_geodetic(e, n, u, lat0, lon0, alt0):
    """Local ENU offset [m] from reference (lat0, lon0, alt0) -> (lat, lon, alt)."""
    x0, y0, z0 = geodetic_to_ecef(lat0, lon0, alt0)
    E, N, U = _enu_basis(lat0, lon0)
    x = x0 + e * E[0] + n * N[0] + u * U[0]
    y = y0 + e * E[1] + n * N[1] + u * U[1]
    z = z0 + e * E[2] + n * N[2] + u * U[2]
    return ecef_to_geodetic(x, y, z)


def geodetic_to_enu(lat, lon, alt, lat0, lon0, alt0):
    """(lat, lon, alt) -> local ENU offset [m] from reference point."""
    x, y, z = geodetic_to_ecef(lat, lon, alt)
    x0, y0, z0 = geodetic_to_ecef(lat0, lon0, alt0)
    dx, dy, dz = x - x0, y - y0, z - z0
    E, N, U = _enu_basis(lat0, lon0)
    return (dx * E[0] + dy * E[1] + dz * E[2],
            dx * N[0] + dy * N[1] + dz * N[2],
            dx * U[0] + dy * U[1] + dz * U[2])


def horizontal_distance_m(lat1, lon1, lat2, lon2):
    e, n, _ = geodetic_to_enu(lat2, lon2, 0.0, lat1, lon1, 0.0)
    return math.hypot(e, n)
