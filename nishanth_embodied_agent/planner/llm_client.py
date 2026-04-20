"""Claude tool-use loop.

The ROS 2 node instantiates `LLMPlanner` with a registry of tool callbacks
(`name` -> `fn(**kwargs) -> dict`). `run(user_command)` drives the
conversation until the model stops calling tools, and yields
`(kind, payload)` events so the caller can log reasoning, tool calls,
and tool results as they happen.
"""

from __future__ import annotations

import json
import os
from typing import Callable, Dict, Iterator, Tuple

import anthropic

from .system_prompt import SYSTEM_PROMPT
from .tool_schemas import TOOL_SCHEMAS


ToolCallback = Callable[..., Dict]
EventKind = str  # "text" | "tool_use" | "tool_result" | "final" | "error"


class LLMPlanner:
    def __init__(
        self,
        tool_registry: Dict[str, ToolCallback],
        model: str = "claude-sonnet-4-6",
        max_iterations: int = 12,
        api_key: str | None = None,
    ):
        api_key = api_key or os.environ.get("ANTHROPIC_API_KEY")
        if not api_key:
            raise RuntimeError(
                "ANTHROPIC_API_KEY not set. Export it or pass api_key=."
            )
        self.client = anthropic.Anthropic(api_key=api_key)
        self.model = model
        self.max_iterations = max_iterations
        self.tool_registry = tool_registry

        # Sanity-check that every advertised tool has a callback.
        advertised = {t["name"] for t in TOOL_SCHEMAS}
        missing = advertised - set(tool_registry.keys())
        if missing:
            raise ValueError(
                f"Tool registry missing callbacks for: {sorted(missing)}"
            )

    def run(self, user_command: str) -> Iterator[Tuple[EventKind, object]]:
        """Drive the tool-use loop. Yields events as they happen."""
        messages = [{"role": "user", "content": user_command}]

        for iteration in range(self.max_iterations):
            try:
                response = self.client.messages.create(
                    model=self.model,
                    max_tokens=1024,
                    system=SYSTEM_PROMPT,
                    tools=TOOL_SCHEMAS,
                    messages=messages,
                )
            except anthropic.APIError as e:
                yield ("error", f"Anthropic API error: {e}")
                return

            # Stream out any text deltas from this turn.
            for block in response.content:
                if block.type == "text" and block.text.strip():
                    yield ("text", block.text.strip())

            # End of turn -> no more tools to call.
            if response.stop_reason == "end_turn":
                final_text = "\n".join(
                    b.text for b in response.content if b.type == "text"
                ).strip()
                yield ("final", final_text or "(done)")
                return

            if response.stop_reason != "tool_use":
                yield ("error", f"Unexpected stop_reason: {response.stop_reason}")
                return

            # Append the assistant turn (required before sending tool_result).
            messages.append({"role": "assistant", "content": response.content})

            tool_results = []
            for block in response.content:
                if block.type != "tool_use":
                    continue
                name = block.name
                args = block.input or {}
                yield ("tool_use", {"name": name, "input": args, "id": block.id})

                callback = self.tool_registry.get(name)
                if callback is None:
                    result = {"error": f"no callback for tool {name!r}"}
                else:
                    try:
                        result = callback(**args)
                    except Exception as e:
                        result = {"error": f"{type(e).__name__}: {e}"}

                yield ("tool_result", {"name": name, "result": result})
                tool_results.append({
                    "type": "tool_result",
                    "tool_use_id": block.id,
                    "content": json.dumps(result, default=str),
                })

            messages.append({"role": "user", "content": tool_results})

        yield ("error", f"max_iterations ({self.max_iterations}) exceeded")
