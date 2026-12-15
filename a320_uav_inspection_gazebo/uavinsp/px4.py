"""MAVSDK import shim.

The classic MAVSDK-Python API (``System().connect()``) is published as
``mavsdk-grpc`` (import ``mavsdk_grpc``) and, up to 3.x, as ``mavsdk``.
MAVSDK-Python 4.x reused the ``mavsdk`` name for a different API.
"""
import warnings

try:
    from mavsdk_grpc import System  # noqa: F401
    from mavsdk_grpc.offboard import Attitude, OffboardError  # noqa: F401
except ImportError:
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", FutureWarning)
        from mavsdk import System  # noqa: F401
        from mavsdk.offboard import Attitude, OffboardError  # noqa: F401
