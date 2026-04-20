"""Pixel -> 3D back-projection + TF transform to the planning frame.

Pure-math helpers so the describe_scene tool stays thin.
"""

from __future__ import annotations

from typing import Optional, Tuple

import numpy as np
from geometry_msgs.msg import Point, PointStamped
from sensor_msgs.msg import CameraInfo
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer


def intrinsics(info: CameraInfo) -> Tuple[float, float, float, float]:
    """Return (fx, fy, cx, cy) from a CameraInfo message."""
    k = info.k  # row-major 3x3
    return float(k[0]), float(k[4]), float(k[2]), float(k[5])


def sample_depth_m(depth_img: np.ndarray, u: int, v: int,
                   window: int = 5) -> Optional[float]:
    """Sample depth at (u, v) using a small median window.

    `depth_img` may be MONO16 (millimetres) or float32 (metres). The
    return value is metres, or None if no valid depth is available in
    the window.
    """
    h, w = depth_img.shape[:2]
    if not (0 <= u < w and 0 <= v < h):
        return None

    r = window // 2
    u0, u1 = max(0, u - r), min(w, u + r + 1)
    v0, v1 = max(0, v - r), min(h, v + r + 1)
    patch = depth_img[v0:v1, u0:u1].astype(np.float32)

    if depth_img.dtype == np.uint16:
        patch = patch * 1e-3  # mm -> m

    valid = patch[(patch > 0.05) & (patch < 5.0)]
    if valid.size == 0:
        return None
    return float(np.median(valid))


def pixel_to_camera(u: float, v: float, z_m: float,
                    fx: float, fy: float, cx: float, cy: float) -> Tuple[float, float, float]:
    """Back-project a pixel + depth into the camera optical frame."""
    x = (u - cx) * z_m / fx
    y = (v - cy) * z_m / fy
    return x, y, z_m


def transform_to_frame(tf_buffer: Buffer, source_frame: str, target_frame: str,
                       xyz: Tuple[float, float, float],
                       stamp) -> Optional[Tuple[float, float, float]]:
    """Transform an xyz point from source_frame to target_frame. Returns None on failure."""
    try:
        tf = tf_buffer.lookup_transform(
            target_frame, source_frame, stamp,
            rclpy_duration(0.5),
        )
    except Exception:
        return None

    ps = PointStamped()
    ps.header.stamp = stamp
    ps.header.frame_id = source_frame
    ps.point.x, ps.point.y, ps.point.z = xyz
    out = do_transform_point(ps, tf)
    return (out.point.x, out.point.y, out.point.z)


def rclpy_duration(seconds: float):
    from rclpy.duration import Duration
    return Duration(seconds=seconds)
