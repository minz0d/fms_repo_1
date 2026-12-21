from pathlib import Path
import cv2, numpy as np, json

ROOT = Path(__file__).resolve().parent
WIDTH, HEIGHT, CAMERA_X_M = 640, 480, 0.035


class GroundProjection:
    """Homography on undistorted pixels, from calibrated optical-to-base extrinsics."""

    def __init__(self, intrinsic, optical_to_base, distortion, size, calibration_id):
        self.k = np.asarray(intrinsic, float).reshape(3, 3)
        self.mount = np.asarray(optical_to_base, float).reshape(4, 4)
        self.distortion = np.asarray(distortion, float)
        self.size = tuple(size)
        self.id = str(calibration_id)
        if (
            not np.isfinite(self.k).all()
            or not np.isfinite(self.mount).all()
            or self.mount[2, 3] <= 0
            or min(self.size) <= 0
            or not self.id
        ):
            raise ValueError("Invalid camera calibration")
        base_to_optical = np.linalg.inv(self.mount)
        self.ground_to_image = self.k @ base_to_optical[:3, [0, 1, 3]]
        self.image_to_ground = np.linalg.inv(self.ground_to_image)

    def project(self, pixels):
        p = np.asarray(pixels, float).reshape(-1, 2)
        if not len(p):
            return p, np.zeros(0, bool)
        if np.any(self.distortion):
            p = cv2.undistortPoints(
                p.reshape(-1, 1, 2), self.k, self.distortion, P=self.k
            ).reshape(-1, 2)
        ground = np.column_stack((p, np.ones(len(p)))) @ self.image_to_ground.T
        keep = ground[:, 2] > 1e-8
        coords = np.full((len(ground), 2), np.nan)
        coords[keep] = ground[keep, :2] / ground[keep, 2, None]
        keep &= (
            (coords[:, 0] >= 0.018)
            & (coords[:, 0] <= 0.65)
            & (np.abs(coords[:, 1]) <= 0.48)
        )
        return coords[keep], keep

    def pixels(self, xy):
        if np.any(self.distortion):
            transform = np.linalg.inv(self.mount)
            xyz = np.column_stack((xy, np.zeros(len(xy))))
            rotation = cv2.Rodrigues(transform[:3, :3])[0]
            image = cv2.projectPoints(
                xyz, rotation, transform[:3, 3], self.k, self.distortion
            )[0]
            return image.reshape(-1, 2)
        p = np.column_stack((xy, np.ones(len(xy)))) @ self.ground_to_image.T
        return p[:, :2] / np.maximum(p[:, 2, None], 1e-8)


def axle_projection(profile_path: Path):
    profile = json.loads(profile_path.read_text())
    if (profile["pixel_frame"]["width"], profile["pixel_frame"]["height"]) != (
        WIDTH,
        HEIGHT,
    ) or not np.isfinite(profile["distortion"]).all():
        raise ValueError("Unexpected calibration")
    pose = np.eye(4)
    pose[:3, :3] = [
        profile["ground_forward_in_optical_axes"],
        -np.asarray(profile["ground_right_in_optical_axes"]),
        -np.asarray(profile["ground_down_in_optical_axes"]),
    ]
    pose[0, 3] = CAMERA_X_M
    pose[2, 3] = profile["effective_camera_height_cm"] / 100
    return GroundProjection(
        profile["intrinsic"],
        pose,
        profile["distortion"],
        (WIDTH, HEIGHT),
        "checkerboard_20261211_axle",
    )


class Projector:
    def __init__(self):
        self.g = axon = axle_projection(
            ROOT / "assets/ground_projection_checkerboard.json"
        )
        self.r = axon.mount[:3, :3]
        self.t = axon.mount[:3, 3]
        self.k = axon.k
        self.dist = axon.distortion
        self.size = axon.size
        self.horizon = round(self.pixel(500, 0)[1])

    def pixel(self, x, y):
        return self.g.pixels(np.array([[x, y]]))[0]

    def xy(self, u, v):
        p = cv2.undistortPoints(np.array([[[u, v]]], float), self.k, self.dist).ravel()
        ray = self.r @ np.r_[p, 1.0]
        if ray[2] >= -0.005:
            return None
        xy = (self.t - self.t[2] / ray[2] * ray)[:2]
        return xy.tolist() if 0 < xy[0] < 3 else None
