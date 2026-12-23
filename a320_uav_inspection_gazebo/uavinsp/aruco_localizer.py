"""Absolute pose of the drone in the aircraft frame from surveyed ArUco markers.

Runs on the companion computer on the nadir camera images (the same camera
that photographs the skin). Each marker's four corners are known in the
aircraft frame, so one solvePnP over all visible corners gives the camera pose,
and the camera mount gives the body pose. Used by nav/vision_bridge.py to
remove VIO drift (FiducialCorrector) - no GNSS involved.
"""
import math

import cv2
import numpy as np

from .camera_model import CameraModel

ARUCO_DICT = cv2.aruco.DICT_4X4_50

# camera (OpenCV: x right, y down, z optical) axes expressed in body FLU for the
# nadir camera: image right = body right (-y), image down = body backward (-x),
# optical axis = body down (-z)
R_BODY_CAM = np.array([[0.0, -1.0, 0.0],
                       [-1.0, 0.0, 0.0],
                       [0.0, 0.0, -1.0]])


def marker_image(marker_id, px=600, border_cells=1):
    """Printable marker (black code + white quiet zone) as a BGR image."""
    d = cv2.aruco.getPredefinedDictionary(ARUCO_DICT)
    cells = 6 + 2 * border_cells                  # 4x4 code + 1 black border + white quiet zone
    code_px = int(px * 6 / cells)
    m = cv2.aruco.generateImageMarker(d, marker_id, code_px)
    out = np.full((px, px), 255, np.uint8)
    o = (px - code_px) // 2
    out[o:o + code_px, o:o + code_px] = m
    return cv2.cvtColor(out, cv2.COLOR_GRAY2BGR), code_px / px


def marker_corners_world(f, code_frac=1.0):
    """Corners (TL, TR, BR, BL as printed) of the black code square in the
    aircraft frame. The printed marker's top edge points to +yaw direction
    (yaw 0 = north) when lying face up on the floor."""
    s = f.size * code_frac / 2.0
    local = np.array([[-s, s], [s, s], [s, -s], [-s, -s]])      # x east, y north (top = north)
    c, sn = math.cos(math.radians(f.yaw_deg)), math.sin(math.radians(f.yaw_deg))
    R = np.array([[c, -sn], [sn, c]])
    xy = local @ R.T + np.array([f.e, f.n])
    return np.column_stack([xy, np.full(4, f.u)])


class ArucoLocalizer:
    def __init__(self, camera: CameraModel, fiducials, code_frac=0.75, min_markers=1, corner_offset_px=0.0):
        """corner_offset_px: detected corners of a small, blurred marker sit ~1 px
        inside the true edge (~1.4 px in the Gazebo renders); this pushes
        them back out. Calibrate for a real camera (0 with a sharp image)."""
        self.cam = camera
        self.map = {f.id: f for f in fiducials}
        self.code_frac = code_frac
        self.min_markers = min_markers
        self.corner_offset_px = corner_offset_px
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_APRILTAG
        self.det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(ARUCO_DICT), params)

    def locate(self, image_bgr, roll_pitch=None):
        """Returns dict(p_enu, R_enu_flu, yaw, ids, reproj_px) or None.

        roll_pitch: (roll, pitch) [rad, FLU] from the autopilot IMU. With a
        single small marker the PnP tilt is poorly observable and couples into
        position (~0.4 m at 9 m); the IMU tilt is accurate to ~0.2 deg, so we
        keep only the PnP yaw and solve the position linearly."""
        gray = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2GRAY) if image_bgr.ndim == 3 else image_bgr
        corners, ids, _ = self.det.detectMarkers(gray)
        if ids is None:
            return None
        obj, img, used = [], [], []
        for c, i in zip(corners, ids.flatten()):
            f = self.map.get(int(i))
            if f is None:
                continue
            obj.append(marker_corners_world(f, self.code_frac))
            cc = c.reshape(4, 2).astype(np.float64)
            if self.corner_offset_px:
                d = cc - cc.mean(axis=0)
                cc = cc + d / np.linalg.norm(d, axis=1, keepdims=True) * self.corner_offset_px * math.sqrt(2)
            img.append(cc)
            used.append(int(i))
        if len(used) < self.min_markers:
            return None
        obj = np.concatenate(obj).astype(np.float64)
        img = np.concatenate(img).astype(np.float64)
        dist = np.array(self.cam.dist, float)
        # Solve in a frame centred on the markers: IPPE assumes the plane z = 0,
        # and the markers lie a few mm - cm above the datum (tape, pad height).
        centre = obj.mean(axis=0)
        obj_l = obj - centre
        flag = cv2.SOLVEPNP_IPPE if len(used) == 1 else cv2.SOLVEPNP_ITERATIVE
        n, rvecs, tvecs, _ = cv2.solvePnPGeneric(obj_l, img, self.cam.K, dist, flags=flag)
        best = None
        for rv, tv in zip(rvecs[:n], tvecs[:n]):        # IPPE: 2 candidates (planar ambiguity)
            rv, tv = cv2.solvePnPRefineLM(obj_l, img, self.cam.K, dist, rv, tv)
            R_cw, _ = cv2.Rodrigues(rv)
            p_cam = (-R_cw.T @ tv).ravel() + centre
            if p_cam[2] < obj[:, 2].max() + 0.2:          # mirrored (below-floor) solution
                continue
            pr, _ = cv2.projectPoints(obj_l, rv, tv, self.cam.K, dist)
            e = float(np.mean(np.sum((pr.reshape(-1, 2) - img) ** 2, axis=1)))
            if best is None or e < best[0]:
                best = (e, R_cw, p_cam)
        if best is None:
            return None
        _, R_cw, p_cam = best
        R_wc = R_cw.T
        rvec, _ = cv2.Rodrigues(R_cw)
        tvec = (-R_cw @ p_cam).reshape(3, 1)
        R_wb = R_wc @ R_BODY_CAM.T
        if roll_pitch is not None:
            from .camera_model import body_to_world
            yaw = math.atan2(R_wb[1, 0], R_wb[0, 0])
            R_wb = body_to_world(roll_pitch[0], roll_pitch[1], yaw)
            R_wc = R_wb @ R_BODY_CAM
            p_cam = _position_from_rays(obj, img, self.cam, R_wc)
            R_cw = R_wc.T
            rvec, _ = cv2.Rodrigues(R_cw)
            tvec = (-R_cw @ p_cam).reshape(3, 1)
        p_body = p_cam - R_wb @ np.asarray(self.cam.mount, float)
        proj, _ = cv2.projectPoints(obj, rvec, tvec, self.cam.K, dist)
        err = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img) ** 2, axis=1))))
        return dict(p_enu=p_body, R_enu_flu=R_wb, yaw=math.atan2(R_wb[1, 0], R_wb[0, 0]),
                    ids=used, reproj_px=err)


def _position_from_rays(obj, img, cam, R_wc):
    """Camera centre p minimising sum |(X_i - p) x d_i|^2 for known orientation."""
    uv = cam.undistort(img)
    A, b = np.zeros((3, 3)), np.zeros(3)
    Kinv = np.linalg.inv(cam.K)
    for X, (u, v) in zip(obj, uv):
        d = R_wc @ (Kinv @ np.array([u, v, 1.0]))
        d /= np.linalg.norm(d)
        P = np.eye(3) - np.outer(d, d)
        A += P
        b += P @ X
    return np.linalg.solve(A, b)


def render_floor_view(camera: CameraModel, p_enu, R_enu_flu, fiducials, code_frac=0.75,
                      floor_grey=110, noise=3.0, seed=0):
    """Synthetic nadir image of markers lying on the floor (for tests / demos)."""
    rng = np.random.default_rng(seed)
    img = np.full((camera.height, camera.width, 3), floor_grey, np.uint8)
    R_wc = np.asarray(R_enu_flu) @ R_BODY_CAM
    p_cam = np.asarray(p_enu, float) + np.asarray(R_enu_flu) @ np.asarray(camera.mount, float)
    R_cw = R_wc.T
    rvec, _ = cv2.Rodrigues(R_cw)
    tvec = -R_cw @ p_cam
    for f in fiducials:
        tex, frac = marker_image(f.id, 400)
        full = marker_corners_world(f, 1.0)              # whole printed sheet
        if np.any((full - p_cam) @ R_wc[:, 2] <= 0.2):
            continue
        uv, _ = cv2.projectPoints(full, rvec, tvec, camera.K, np.zeros(5))
        src = np.float32([[0, 0], [400, 0], [400, 400], [0, 400]])
        H = cv2.getPerspectiveTransform(src, uv.reshape(4, 2).astype(np.float32))
        warped = cv2.warpPerspective(tex, H, (camera.width, camera.height))
        mask = cv2.warpPerspective(np.full((400, 400), 255, np.uint8), H, (camera.width, camera.height))
        img[mask > 0] = warped[mask > 0]
    img = (img.astype(np.float32) + rng.normal(0, noise, img.shape)).clip(0, 255).astype(np.uint8)
    return img
