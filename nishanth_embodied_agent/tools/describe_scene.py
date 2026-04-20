"""describe_scene tool.

Pipeline:
  1. Grab the most recent synchronised RGB + depth + camera_info.
  2. Encode RGB as JPEG base64; send to Claude vision with a strict
     "return JSON" prompt.
  3. Parse the JSON list of detections.
  4. For each detection, back-project the centre pixel via depth +
     intrinsics to get the 3D point in the camera optical frame.
  5. Transform to the planning frame (base_link) via tf2.
  6. Return a flat list the LLM planner can consume directly.
"""

from __future__ import annotations

import base64
import json
import os
import re
from dataclasses import dataclass
from typing import Dict, List, Optional

import cv2
import numpy as np
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener

import anthropic

from ..vision.backproject import (
    intrinsics, pixel_to_camera, sample_depth_m, transform_to_frame,
)


VLM_PROMPT = """\
You are the perception module of a robotics agent. The image shows the
tabletop workspace of a UR3e collaborative robot seen from an overhead
RealSense camera.

Return a JSON array (and nothing else) describing every distinct
graspable object you see on the workspace surface. For each object:

  {
    "label": "short descriptive name, e.g. red_block, blue_cup, yellow_ball",
    "u": int,   // centre pixel column (0..image_width-1)
    "v": int,   // centre pixel row    (0..image_height-1)
    "notes": "one short phrase, colour + shape"
  }

Constraints:
- Omit the robot arm, the gripper, the table itself, walls, and any
  human.
- If the scene is empty, return [].
- Output MUST be valid JSON. No markdown, no preamble.
"""


@dataclass
class PerceptionConfig:
    rgb_topic: str = "/realsense/image"
    depth_topic: str = "/realsense/depth_image"
    camera_info_topic: str = "/realsense/camera_info"
    camera_frame: str = "camera_depth_optical_frame"
    planning_frame: str = "base_link"
    vlm_model: str = "claude-sonnet-4-6"


class DescribeSceneToolbox:
    def __init__(self, node: Node, config: PerceptionConfig,
                 api_key: Optional[str] = None):
        self.node = node
        self.cfg = config
        self.bridge = CvBridge()
        api_key = api_key or os.environ.get("ANTHROPIC_API_KEY")
        if not api_key:
            raise RuntimeError("ANTHROPIC_API_KEY not set")
        self.client = anthropic.Anthropic(api_key=api_key)

        self._rgb: Optional[Image] = None
        self._depth: Optional[Image] = None
        self._info: Optional[CameraInfo] = None

        node.create_subscription(Image, config.rgb_topic, self._on_rgb, 10)
        node.create_subscription(Image, config.depth_topic, self._on_depth, 10)
        node.create_subscription(CameraInfo, config.camera_info_topic, self._on_info, 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, node)

    # --------------------------------------------------------- subs

    def _on_rgb(self, msg: Image):
        self._rgb = msg

    def _on_depth(self, msg: Image):
        self._depth = msg

    def _on_info(self, msg: CameraInfo):
        self._info = msg

    # --------------------------------------------------------- public API

    def describe_scene(self, query: str = "") -> Dict:
        if self._rgb is None or self._depth is None or self._info is None:
            missing = [
                name for name, v in (
                    (self.cfg.rgb_topic,         self._rgb),
                    (self.cfg.depth_topic,       self._depth),
                    (self.cfg.camera_info_topic, self._info),
                ) if v is None
            ]
            return {"success": False, "error": f"no message yet on {missing}"}

        try:
            rgb = self.bridge.imgmsg_to_cv2(self._rgb, desired_encoding="bgr8")
            depth = self.bridge.imgmsg_to_cv2(self._depth, desired_encoding="passthrough")
        except Exception as e:
            return {"success": False, "error": f"cv_bridge: {e}"}

        detections = self._call_vlm(rgb, query)
        if detections is None:
            return {"success": False, "error": "VLM returned no parsable JSON"}

        fx, fy, cx, cy = intrinsics(self._info)
        objects = []
        for det in detections:
            u = int(det.get("u", -1))
            v = int(det.get("v", -1))
            z_m = sample_depth_m(depth, u, v)
            if z_m is None:
                objects.append({**det, "xyz_base_link": None,
                                "reason_skipped": "no valid depth at centre"})
                continue
            x_c, y_c, z_c = pixel_to_camera(u, v, z_m, fx, fy, cx, cy)
            world = transform_to_frame(
                self.tf_buffer, self.cfg.camera_frame,
                self.cfg.planning_frame, (x_c, y_c, z_c), self._rgb.header.stamp,
            )
            if world is None:
                objects.append({**det, "xyz_base_link": None,
                                "reason_skipped": "TF lookup failed"})
                continue
            objects.append({
                "label":        det.get("label", "object"),
                "notes":        det.get("notes", ""),
                "pixel":        [u, v],
                "xyz_camera":   [round(x_c, 4), round(y_c, 4), round(z_c, 4)],
                "xyz_base_link": [round(world[0], 4), round(world[1], 4), round(world[2], 4)],
            })

        return {"success": True, "count": len(objects), "objects": objects}

    # --------------------------------------------------------- VLM

    def _call_vlm(self, bgr: np.ndarray, query: str) -> Optional[List[Dict]]:
        ok, buf = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 80])
        if not ok:
            return None
        b64 = base64.standard_b64encode(buf.tobytes()).decode()

        prompt = VLM_PROMPT
        if query:
            prompt += f"\n\nHint from planner: {query}"

        try:
            resp = self.client.messages.create(
                model=self.cfg.vlm_model,
                max_tokens=1024,
                messages=[{
                    "role": "user",
                    "content": [
                        {"type": "image", "source": {
                            "type": "base64",
                            "media_type": "image/jpeg",
                            "data": b64,
                        }},
                        {"type": "text", "text": prompt},
                    ],
                }],
            )
        except Exception as e:
            self.node.get_logger().error(f"[vlm] API error: {e}")
            return None

        text = "".join(b.text for b in resp.content if b.type == "text").strip()
        # Strip accidental ```json fences.
        m = re.search(r"\[.*\]", text, re.DOTALL)
        if not m:
            self.node.get_logger().warning(f"[vlm] no JSON array in: {text[:200]}")
            return None
        try:
            return json.loads(m.group(0))
        except json.JSONDecodeError:
            self.node.get_logger().warning(f"[vlm] bad JSON: {m.group(0)[:200]}")
            return None
