"""Tiny CLI that publishes a natural-language command to /agent/command
and prints the transcript coming back on /agent/transcript.

Usage:
    ros2 run nishanth_embodied_agent agent_cli "pick up the red block"
"""

from __future__ import annotations

import json
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class AgentCLI(Node):
    def __init__(self, command: str):
        super().__init__("embodied_agent_cli")
        self._pub = self.create_publisher(String, "/agent/command", 10)
        self.create_subscription(String, "/agent/transcript", self._on_line, 10)
        self._command = command
        self._done = threading.Event()
        self._last_activity = time.time()

        self._send_deadline = time.time() + 10.0
        self.create_timer(0.2, self._send_once)
        self.create_timer(1.0, self._idle_check)

    def _send_once(self):
        if getattr(self, "_sent", False):
            return
        if self._pub.get_subscription_count() < 1:
            if time.time() > self._send_deadline:
                print("[cli] no subscriber on /agent/command after 10s; "
                      "is the agent node running?", file=sys.stderr)
                self._done.set()
            return
        msg = String(data=self._command)
        self._pub.publish(msg)
        self._sent = True
        print(f"[cli] sent: {self._command}")

    def _on_line(self, msg: String):
        self._last_activity = time.time()
        try:
            ev = json.loads(msg.data)
        except json.JSONDecodeError:
            print(msg.data)
            return

        kind, payload = ev.get("kind"), ev.get("payload")
        if kind == "text":
            print(f"\n[assistant] {payload}")
        elif kind == "tool_use":
            print(f"[tool] {payload['name']}({payload['input']})")
        elif kind == "tool_result":
            res = payload["result"]
            if isinstance(res, dict):
                short = {k: v for k, v in res.items() if k != "steps"}
            else:
                short = res
            print(f"[result] {payload['name']} -> {short}")
        elif kind == "final":
            print(f"\n=== FINAL ===\n{payload}\n")
            self._done.set()
        elif kind == "error":
            print(f"[error] {payload}", file=sys.stderr)
            self._done.set()

    def _idle_check(self):
        # If we've sent and nothing has come back for a while, exit.
        if getattr(self, "_sent", False) and time.time() - self._last_activity > 60:
            print("[cli] idle timeout; exiting")
            self._done.set()


def main():
    if len(sys.argv) < 2:
        print("usage: agent_cli <command>", file=sys.stderr)
        sys.exit(1)
    command = " ".join(sys.argv[1:])

    rclpy.init()
    node = AgentCLI(command)
    try:
        while rclpy.ok() and not node._done.is_set():
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
