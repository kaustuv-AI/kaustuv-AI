#!/usr/bin/env python3
"""GPS waypoint navigation for UAV camera inspection of an A320 (PX4 + Gazebo).

Flight plan (same order as the MATLAB "Step 15 - UAV Camera Inspection"):
    take-off -> Nose -> Left Wing -> Right Wing -> Tail -> Nose -> RTL & land

At every inspection point the UAV:
    1. flies at the safe TRANSIT altitude (clears the 11.76 m fin) to the GPS
       coordinate above the point,
    2. descends to the INSPECTION altitude, yaws to the aircraft heading,
    3. hovers (dwell), and the nadir camera takes a photo,
    4. climbs back to transit altitude.

All navigation targets are GPS coordinates (lat, lon, AMSL altitude) computed
from the aircraft's GPS position + heading (mission/inspection_plan.py), sent
with MAVLink (MAV_CMD_DO_REPOSITION through MAVSDK action.goto_location).
Arrival is verified from the vehicle's own GPS/EKF global position.

Usage (PX4 SITL + Gazebo already running):
    python3 gps_inspection_mission.py [--connect udp://:14540] [--out results]
"""
import argparse
import asyncio
import csv
import json
import math
import os
import sys
import time

try:                                   # MAVSDK gRPC API (2.x / 3.x)
    import mavsdk_grpc as _mavsdk      # new package name for the same API
except ImportError:
    import mavsdk as _mavsdk
System = _mavsdk.System

from geo import geodetic_to_enu, horizontal_distance_m
from inspection_plan import (AIRCRAFT_HEADING_DEG, AIRCRAFT_LAT, AIRCRAFT_LON,
                             TRANSIT_AGL_M, build_waypoints, check_plan)


class Telemetry:
    """Keeps the latest GPS position and logs the flown track to CSV."""

    def __init__(self, drone, csv_path):
        self.drone = drone
        self.pos = None
        self.heading = float("nan")
        self.phase = "init"
        self.csv_path = csv_path
        self.t0 = time.time()

    async def run(self):
        await self.drone.telemetry.set_rate_position(10.0)
        asyncio.ensure_future(self._heading())
        with open(self.csv_path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t_s", "lat", "lon", "abs_alt_m", "rel_alt_m", "heading_deg", "phase"])
            last = 0.0
            async for p in self.drone.telemetry.position():
                self.pos = p
                now = time.time() - self.t0
                if now - last >= 0.2:          # log at 5 Hz
                    last = now
                    w.writerow([f"{now:.2f}", f"{p.latitude_deg:.8f}", f"{p.longitude_deg:.8f}",
                                f"{p.absolute_altitude_m:.3f}", f"{p.relative_altitude_m:.3f}",
                                f"{self.heading:.1f}", self.phase])
                    f.flush()

    async def _heading(self):
        async for h in self.drone.telemetry.heading():
            self.heading = h.heading_deg


async def wait_until(tel, lat, lon, abs_alt, tol_h, tol_v, timeout, settle_s=1.0):
    """Wait until the GPS position is inside the tolerance for settle_s seconds."""
    t_end = time.time() + timeout
    inside_since = None
    while time.time() < t_end:
        p = tel.pos
        if p is not None:
            dh = horizontal_distance_m(p.latitude_deg, p.longitude_deg, lat, lon)
            dv = abs(p.absolute_altitude_m - abs_alt)
            if dh <= tol_h and dv <= tol_v:
                inside_since = inside_since or time.time()
                if time.time() - inside_since >= settle_s:
                    return dh, dv
            else:
                inside_since = None
        await asyncio.sleep(0.1)
    raise TimeoutError(f"did not reach ({lat:.7f}, {lon:.7f}, {abs_alt:.1f} m) in {timeout}s")


async def goto(drone, tel, lat, lon, abs_alt, yaw, args, settle_s=1.0):
    await drone.action.goto_location(lat, lon, abs_alt, yaw)
    return await wait_until(tel, lat, lon, abs_alt, args.tol_h, args.tol_v,
                            args.leg_timeout, settle_s)


async def run(args):
    os.makedirs(args.out, exist_ok=True)
    img_dir = os.path.join(args.out, "images")

    # ---- plan ------------------------------------------------------------
    check_plan(transit_agl=args.transit)
    wps = build_waypoints(args.lat, args.lon, args.heading)
    print("\nInspection plan (aircraft GPS %.7f, %.7f, heading %.1f deg):"
          % (args.lat, args.lon, args.heading))
    print(f"  {'#':>2} {'point':<11} {'latitude':>12} {'longitude':>12} {'E[m]':>7} {'N[m]':>7} {'AGL[m]':>6}")
    for i, w in enumerate(wps, 1):
        print(f"  {i:>2} {w.name:<11} {w.lat:12.7f} {w.lon:12.7f} {w.east:7.2f} {w.north:7.2f} {w.hover_agl:6.1f}")

    camera = None
    if not args.no_camera:
        try:
            from camera_capture import GzCamera
            camera = GzCamera(args.camera_topic)
            print(f"\nCamera: {camera.topic}")
        except Exception as e:  # noqa: BLE001 - camera is optional
            print(f"\n[WARN] camera disabled: {e}")

    # ---- connect -----------------------------------------------------------
    drone = System()
    await drone.connect(system_address=args.connect)
    print("\nWaiting for vehicle ...")
    async for s in drone.core.connection_state():
        if s.is_connected:
            print("  connected")
            break
    print("Waiting for GPS fix / home position ...")
    async for h in drone.telemetry.health():
        if h.is_global_position_ok and h.is_home_position_ok:
            print("  global position OK")
            break
    async for home in drone.telemetry.home():
        break
    ground_amsl = home.absolute_altitude_m
    print(f"  home: {home.latitude_deg:.7f}, {home.longitude_deg:.7f}, {ground_amsl:.2f} m AMSL")

    tel = Telemetry(drone, os.path.join(args.out, "flight_log.csv"))
    tel_task = asyncio.ensure_future(tel.run())

    await drone.param.set_param_float("MPC_XY_CRUISE", args.speed)
    await drone.action.set_takeoff_altitude(args.transit)
    await drone.action.set_return_to_launch_altitude(args.transit)

    results = []
    transit_amsl = ground_amsl + args.transit
    try:
        # ---- take-off ------------------------------------------------------
        tel.phase = "takeoff"
        print("\nArming + take-off to %.0f m" % args.transit)
        await drone.action.arm()
        await drone.action.takeoff()
        while tel.pos is None or tel.pos.relative_altitude_m < args.transit - 1.0:
            await asyncio.sleep(0.2)
        await asyncio.sleep(2)

        # ---- inspection loop ---------------------------------------------------
        for i, w in enumerate(wps, 1):
            hover_amsl = ground_amsl + w.hover_agl
            tel.phase = f"transit_{i}"
            print(f"\n[{i}/{len(wps)}] {w.name}: transit at {args.transit:.0f} m AGL")
            await goto(drone, tel, w.lat, w.lon, transit_amsl, args.heading, args)

            tel.phase = f"descend_{i}"
            print(f"      descend to {w.hover_agl:.0f} m AGL")
            await goto(drone, tel, w.lat, w.lon, hover_amsl, args.heading, args,
                       settle_s=args.dwell)

            tel.phase = f"inspect_{i}"
            p = tel.pos
            dh = horizontal_distance_m(p.latitude_deg, p.longitude_deg, w.lat, w.lon)
            dv = p.absolute_altitude_m - hover_amsl
            e, n, _ = geodetic_to_enu(p.latitude_deg, p.longitude_deg, 0, args.lat, args.lon, 0)
            img = ""
            if camera:
                try:
                    img = camera.capture(os.path.join(
                        img_dir, f"{i:02d}_{w.name.lower().replace(' ', '_')}.png"))
                except Exception as ex:  # noqa: BLE001
                    print(f"      [WARN] photo failed: {ex}")
            print(f"      GPS error: horizontal {dh:.2f} m, vertical {dv:+.2f} m"
                  + (f", photo {os.path.basename(img)}" if img else ""))
            results.append(dict(index=i, name=w.name, target_lat=w.lat, target_lon=w.lon,
                                target_agl=w.hover_agl, lat=p.latitude_deg, lon=p.longitude_deg,
                                agl=p.absolute_altitude_m - ground_amsl, east=e, north=n,
                                target_east=w.east, target_north=w.north,
                                horiz_err_m=dh, vert_err_m=dv, image=img))

            tel.phase = f"climb_{i}"
            await goto(drone, tel, w.lat, w.lon, transit_amsl, args.heading, args)

        # ---- return ----------------------------------------------------------
        tel.phase = "rtl"
        print("\nReturn to launch ...")
        await drone.action.return_to_launch()
    except Exception as e:
        print(f"\n[FAILSAFE] {e!r} -> return to launch")
        tel.phase = "failsafe_rtl"
        await drone.action.return_to_launch()
        raise
    finally:
        async for in_air in drone.telemetry.in_air():
            if not in_air:
                break
        print("Landed.")
        await asyncio.sleep(1)
        tel_task.cancel()
        _write_results(args, results, ground_amsl)


def _write_results(args, results, ground_amsl):
    if not results:
        return
    path = os.path.join(args.out, "inspection_results.csv")
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(results[0].keys()))
        w.writeheader()
        w.writerows(results)
    errs = [r["horiz_err_m"] for r in results]
    summary = dict(
        aircraft=dict(lat=args.lat, lon=args.lon, heading_deg=args.heading),
        ground_amsl_m=ground_amsl, transit_agl_m=args.transit,
        points=len(results),
        horiz_err_mean_m=sum(errs) / len(errs),
        horiz_err_max_m=max(errs),
        horiz_err_rms_m=math.sqrt(sum(e * e for e in errs) / len(errs)),
        photos=sum(1 for r in results if r["image"]))
    with open(os.path.join(args.out, "summary.json"), "w") as f:
        json.dump(summary, f, indent=2)
    print(f"\nResults: {path}")
    print(json.dumps(summary, indent=2))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--connect", default="udp://:14540", help="MAVLink address of PX4")
    ap.add_argument("--lat", type=float, default=AIRCRAFT_LAT, help="aircraft reference latitude")
    ap.add_argument("--lon", type=float, default=AIRCRAFT_LON, help="aircraft reference longitude")
    ap.add_argument("--heading", type=float, default=AIRCRAFT_HEADING_DEG, help="aircraft nose heading [deg]")
    ap.add_argument("--transit", type=float, default=TRANSIT_AGL_M, help="transit altitude AGL [m]")
    ap.add_argument("--speed", type=float, default=4.0, help="cruise speed [m/s]")
    ap.add_argument("--dwell", type=float, default=3.0, help="hover time at each point [s]")
    ap.add_argument("--tol-h", type=float, default=1.0, help="horizontal arrival tolerance [m]")
    ap.add_argument("--tol-v", type=float, default=0.8, help="vertical arrival tolerance [m]")
    ap.add_argument("--leg-timeout", type=float, default=90.0, help="max time per leg [s]")
    ap.add_argument("--camera-topic", default=None, help="gz image topic (auto-detect)")
    ap.add_argument("--no-camera", action="store_true", help="do not take photos")
    ap.add_argument("--out", default="results", help="output folder")
    args = ap.parse_args()
    asyncio.run(run(args))


if __name__ == "__main__":
    sys.exit(main())
