"""Anthropic tool schemas for the embodied agent.

Each schema is passed verbatim to the Claude API. The dispatcher in
`llm_client.py` matches the returned tool name to a callback registered
by the ROS 2 agent node.
"""

TOOL_SCHEMAS = [
    {
        "name": "describe_scene",
        "description": (
            "Capture the current RGB-D frame from the RealSense camera, run a "
            "vision-language model over it, and return a list of detected "
            "objects with their 3D positions in the base_link frame. Call this "
            "first before planning any motion."
        ),
        "input_schema": {
            "type": "object",
            "properties": {
                "query": {
                    "type": "string",
                    "description": (
                        "Optional hint about what to look for (e.g. "
                        "'red block and blue cup'). The VLM still reports "
                        "everything it sees; the query just focuses attention."
                    ),
                }
            },
            "required": [],
        },
    },
    {
        "name": "move_to",
        "description": (
            "Move the end-effector to a target pose in the base_link frame. "
            "Uses MoveIt 2 OMPL planning. Returns success/failure and the "
            "final joint state."
        ),
        "input_schema": {
            "type": "object",
            "properties": {
                "x": {"type": "number", "description": "Target x in metres."},
                "y": {"type": "number", "description": "Target y in metres."},
                "z": {"type": "number", "description": "Target z in metres."},
                "orientation": {
                    "type": "string",
                    "enum": ["top_down", "front"],
                    "description": (
                        "End-effector orientation preset. 'top_down' points the "
                        "gripper -Z (grip from above); 'front' points +X "
                        "(grip horizontally)."
                    ),
                    "default": "top_down",
                },
            },
            "required": ["x", "y", "z"],
        },
    },
    {
        "name": "pick",
        "description": (
            "Compound grasp: approach above the object, descend, close the "
            "gripper, retreat. Uses the 3D pose returned by describe_scene."
        ),
        "input_schema": {
            "type": "object",
            "properties": {
                "x": {"type": "number", "description": "Object x in base_link (m)."},
                "y": {"type": "number", "description": "Object y in base_link (m)."},
                "z": {"type": "number", "description": "Object top-surface z in base_link (m)."},
                "label": {
                    "type": "string",
                    "description": "Human-readable label for logs (e.g. 'red_block').",
                },
            },
            "required": ["x", "y", "z"],
        },
    },
    {
        "name": "place",
        "description": (
            "Compound place: approach above the target pose, descend, open the "
            "gripper, retreat. Assumes an object is currently grasped."
        ),
        "input_schema": {
            "type": "object",
            "properties": {
                "x": {"type": "number", "description": "Target x in base_link (m)."},
                "y": {"type": "number", "description": "Target y in base_link (m)."},
                "z": {"type": "number", "description": "Surface z in base_link (m)."},
                "label": {
                    "type": "string",
                    "description": "Human-readable label for logs (e.g. 'next_to_cup').",
                },
            },
            "required": ["x", "y", "z"],
        },
    },
    {
        "name": "open_gripper",
        "description": "Fully open the Robotiq 2F-140 gripper.",
        "input_schema": {"type": "object", "properties": {}, "required": []},
    },
    {
        "name": "close_gripper",
        "description": "Close the Robotiq 2F-140 gripper to the configured grasp width.",
        "input_schema": {"type": "object", "properties": {}, "required": []},
    },
    {
        "name": "check_safety",
        "description": (
            "Return the current safety state: whether a protective stop is "
            "active and the current proximity-based speed scale (0..1)."
        ),
        "input_schema": {"type": "object", "properties": {}, "required": []},
    },
    {
        "name": "home",
        "description": "Move the arm to the named 'home' joint configuration.",
        "input_schema": {"type": "object", "properties": {}, "required": []},
    },
]
