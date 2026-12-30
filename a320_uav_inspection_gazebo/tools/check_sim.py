#!/usr/bin/env python3
"""Diagnose the GPS-denied simulation while it is running (second terminal).

    python3 tools/check_sim.py                 # all checks
    python3 tools/check_sim.py --bridge-log results_gps_denied/sim_bridge.txt

Checks: computer / graphics, simulation speed, drone model in Gazebo, nadir
camera images (blank = rendering problem), vision bridge log, PX4 position.
Prints OK / WARN / FAIL with the fix for each problem.
"""
import argparse
import os
import re
import shutil
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
RES = {"OK": 0, "WARN": 0, "FAIL": 0}


def say(level, msg, fix=None):
    RES[level] += 1
    col = {"OK": "\033[32m", "WARN": "\033[33m", "FAIL": "\033[31m"}[level]
    print(f"{col}[{level:4s}]\033[0m {msg}")
    if fix:
        for line in fix.strip().splitlines():
            print(f"        -> {line}")


def run(cmd, timeout=15):
    try:
        return subprocess.run(cmd, shell=True, capture_output=True, text=True, timeout=timeout).stdout
    except subprocess.TimeoutExpired:
        return ""


def check_machine():
    wsl = "microsoft" in open("/proc/version").read().lower()
    print(f"computer: {'WSL2 (Windows)' if wsl else 'Linux'};  project: {ROOT}")
    if ROOT.startswith("/mnt/"):
        say("WARN", "project is on the Windows drive (/mnt/...): file access is 5-10x slower",
            "copy it into Linux:  cp -r \"$PWD\" ~/a320_uav_inspection_gazebo && cd ~/a320_uav_inspection_gazebo")
    gl = run("glxinfo -B 2>/dev/null")
    if not gl:
        say("WARN", "glxinfo not found, cannot check the graphics driver", "sudo apt install -y mesa-utils")
    else:
        rend = re.search(r"OpenGL renderer string: (.*)", gl)
        ver = re.search(r"OpenGL core profile version string: (\S+)", gl) or \
            re.search(r"OpenGL version string: (\S+)", gl)
        rend = rend.group(1) if rend else "?"
        print(f"OpenGL renderer: {rend}  (version {ver.group(1) if ver else '?'})")
        if "llvmpipe" in rend.lower() or "softpipe" in rend.lower():
            say("WARN", "software rendering (CPU): the simulation will run slowly (real-time factor < 0.5)",
                "WSL2: update WSL in Windows PowerShell:  wsl --update   and install the latest Windows GPU driver\n"
                "then in Ubuntu:  sudo add-apt-repository -y ppa:kisak/kisak-mesa && sudo apt update && sudo apt -y upgrade\n"
                "laptop with Intel + NVIDIA:  export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA")
        elif "d3d12" in rend.lower():
            say("OK", "GPU rendering through WSL2 (D3D12)")
            if ver and float(re.match(r"\d+\.\d+", ver.group(1)).group(0)) < 3.3:
                say("FAIL", "OpenGL < 3.3: Gazebo cameras need 3.3+",
                    "sudo add-apt-repository -y ppa:kisak/kisak-mesa && sudo apt update && sudo apt -y upgrade")
        else:
            say("OK", "GPU rendering")
    for k in ("LIBGL_ALWAYS_SOFTWARE", "MESA_D3D12_DEFAULT_ADAPTER_NAME", "GALLIUM_DRIVER"):
        if os.environ.get(k):
            print(f"  {k}={os.environ[k]}")


def check_gazebo():
    if not shutil.which("gz"):
        say("FAIL", "'gz' command not found: Gazebo Harmonic is not installed / not on PATH")
        return False
    topics = run("gz topic -l")
    if "/world/a320_inspection/clock" not in topics:
        say("FAIL", "Gazebo world a320_inspection is not running",
            "start it first:  NAV=vision PX4_DIR=~/PX4-Autopilot ./scripts/run_sim.sh")
        return False
    say("OK", "Gazebo world a320_inspection is running")
    st = run("gz topic -e -t /stats -n 1", timeout=20)
    m = re.search(r"real_time_factor:\s*([\d.eE+-]+)", st)
    if m:
        rtf = float(m.group(1))
        lvl = "OK" if rtf > 0.7 else ("WARN" if rtf > 0.2 else "FAIL")
        say(lvl, f"simulation speed: {rtf:.2f} x real time",
            None if lvl == "OK" else
            "slow but still correct: PX4 runs in lock-step with Gazebo, the mission just takes longer.\n"
            "Speed up: HEADLESS=1 (no Gazebo window), close other programs, GPU rendering (see above).")
    if "/inspection_drone/vio_truth" not in topics:
        say("FAIL", "drone model not in Gazebo (no /inspection_drone/vio_truth): PX4 has not spawned it yet",
            "wait for PX4 to start; check the PX4 output for errors (model x500_inspect_vio not found?\n"
            "-> GZ_SIM_RESOURCE_PATH must contain the project's models/ folder: use scripts/run_sim.sh)")
        return True
    say("OK", "drone model is in Gazebo (odometry topic present)")
    return True


def check_camera():
    try:
        import numpy as np
        from PIL import Image
        from uavinsp.camera_capture import GzCamera
    except Exception as e:  # noqa: BLE001
        say("FAIL", f"cannot import the Gazebo Python bindings / Pillow: {e}",
            "sudo apt install python3-gz-transport13 python3-gz-msgs10   (or use the same python as the bridge)")
        return
    out = os.path.join(ROOT, "results_gps_denied", "camera_check.png")
    try:
        cam = GzCamera("/inspection_camera")
        t0 = time.time()
        cam.capture(out, timeout=60)
        dt_ = time.time() - t0
    except Exception as e:  # noqa: BLE001
        say("FAIL", f"no image from the nadir camera /inspection_camera: {e}",
            "the camera sensor does not render: graphics driver problem (see the OpenGL check above).\n"
            "Work-around that always renders (slower):  export LIBGL_ALWAYS_SOFTWARE=1  then restart with HEADLESS=1")
        return
    a = np.asarray(Image.open(out).convert("L"), float)
    print(f"nadir camera frame saved: {out}  (mean {a.mean():.0f}, contrast {a.std():.1f}, {dt_:.1f} s for 2 frames)")
    if a.std() >= 3:
        say("OK", "nadir camera renders (open the saved frame to look at it)")
        return
    # A plain image is expected while the drone stands on the pad: the camera is
    # 17 cm above the pad marker and sees one colour. Ask the chase camera, which
    # looks at the whole scene, whether rendering works at all.
    out2 = os.path.join(ROOT, "results_gps_denied", "camera_check_chase.png")
    b = None
    try:
        GzCamera("/chase_camera").capture(out2, timeout=60)
        b = np.asarray(Image.open(out2).convert("L"), float)
        print(f"chase camera frame saved: {out2}  (mean {b.mean():.0f}, contrast {b.std():.1f})")
    except Exception as e:  # noqa: BLE001
        print(f"chase camera: no image ({e})")
    if b is not None and b.std() >= 3 and a.mean() > 8:
        say("OK", "cameras render. The nadir image is plain because the drone stands on the pad and the camera\n"
                  "       sees only the pad marker from 17 cm - normal; ArUco hits start after take-off")
        return
    say("FAIL", f"camera images are {'black' if a.mean() <= 8 else 'blank'}: the camera sensors do not render on this PC",
        "1) software rendering, which always works (slower):\n"
        "     SOFTGL=1 ./scripts/run_gps_denied.sh\n"
        "   (or: export LIBGL_ALWAYS_SOFTWARE=1 before scripts/run_sim.sh)\n"
        "2) or fix the GPU driver (OpenGL check above) and keep the Gazebo window\n"
        "3) navigation only (no YOLO photos):  FIX=sim  uses simulated marker fixes without the camera")


def check_bridge(log):
    if not log or not os.path.exists(log):
        cands = [p for p in ("/tmp/vision_bridge.out", os.path.join(ROOT, "results_gps_denied", "sim_bridge.txt"))
                 if os.path.exists(p)]
        log = cands[0] if cands else None
    if not log:
        say("WARN", "vision bridge log not found (give --bridge-log PATH)")
        return
    lines = open(log, errors="replace").read().splitlines()
    print(f"bridge log {log}:")
    for ln in lines[-4:]:
        print("   ", ln)
    txt = "\n".join(lines)
    if "Traceback" in txt or "Error" in txt:
        say("FAIL", "the vision bridge crashed - see the error above",
            "most often a missing package in this python:  pip install -r requirements.txt")
    elif "waiting for the first ArUco fix" in txt and "sent" not in txt:
        say("FAIL", "the bridge sends nothing: it waits for a marker fix and has no start pose",
            "start it with a start pose (scripts/run_sim.sh does):  --start-pose 0,-35,90")
    elif re.search(r"sent \d+", txt):
        say("OK", "the vision bridge is sending odometry to PX4")


def check_px4():
    try:
        from mavsdk import System
    except Exception:  # noqa: BLE001
        say("WARN", "mavsdk not importable here, skipping the PX4 check")
        return

    async def go():
        d = System()
        await d.connect(system_address="udp://:14540")
        async for s in d.core.connection_state():
            if s.is_connected:
                break
        async for h in d.telemetry.health():
            return h

    import asyncio
    try:
        h = asyncio.run(asyncio.wait_for(go(), 20))
    except Exception:  # noqa: BLE001
        say("WARN", "PX4 did not answer on udp 14540 within 20 s (is it running? is a mission connected?)")
        return
    if h.is_local_position_ok:
        say("OK", "PX4 has a local position (EKF2 fuses the vision data) -> ready for the mission")
    else:
        say("FAIL", "PX4 has no local position yet: EKF2 gets no / bad vision data",
            "check the bridge (above). 'Preflight Fail: ekf2 missing data' right after start-up is normal\n"
            "and disappears after a few seconds; if it stays, PX4 / Gazebo are not exchanging sensor data:\n"
            "restart everything (pkill -x px4; pkill -f 'gz sim') and start only with scripts/run_sim.sh")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bridge-log", default=None)
    ap.add_argument("--no-px4", action="store_true")
    a = ap.parse_args()
    print("=== AeroInspect simulation check ===")
    check_machine()
    if check_gazebo():
        check_camera()
    check_bridge(a.bridge_log)
    if not a.no_px4:
        check_px4()
    print(f"=== {RES['OK']} OK, {RES['WARN']} warnings, {RES['FAIL']} failures ===")
    sys.exit(1 if RES["FAIL"] else 0)


if __name__ == "__main__":
    main()
