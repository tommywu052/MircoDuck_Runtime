"""Astra-backed, NaVILA-style high-level action adapter for the Isaac MicroDuck harness.

Each Inference Hub call receives fresh RGB history and returns one bounded
mid-level navigation action. The adapter validates it and dispatches existing
MicroDuck route skills; it never writes joint targets or bypasses the RL controller.
"""
from __future__ import annotations

import base64
import json
import math
import re
import time
import urllib.request
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any


CONTRACT_VERSION = "microduck.navila-action.v1"
ADAPTER_VERSION = "astra-relative-action-v2"
MAX_FORWARD_CM = 80.0
MAX_TURN_DEG = 90.0
MAX_DECISIONS = 15  # route_skills currently accepts at most 16 ordered skills.
MAX_HISTORY = 8
MAX_VISION_HISTORY = 4


@dataclass(frozen=True)
class Action:
    kind: str
    value: float | None = None
    unit: str | None = None

    def as_skill(self) -> dict[str, Any] | None:
        if self.kind == "forward":
            return {"skill": "walk_cm", "cm": self.value}
        if self.kind == "turn":
            return {"skill": "turn_deg", "deg": self.value}
        if self.kind == "sit":
            return {"skill": "sit"}
        return None


def parse_action(reply: dict[str, Any]) -> tuple[Action, str]:
    """Accept strict JSON actions or the short language actions used by NaVILA."""
    if not isinstance(reply, dict):
        raise ValueError("NaVILA endpoint response must be an object")
    raw = reply.get("action")
    if isinstance(raw, dict):
        if set(raw) == {"type", "distance_m"} and raw["type"] == "move_forward":
            value = raw["distance_m"]
            if type(value) not in (int, float) or not math.isfinite(value):
                raise ValueError("distance_m must be finite")
            action = Action("forward", float(value) * 100.0, "cm")
            text = f"move forward {value:g} m"
        elif set(raw) == {"type", "angle_deg"} and raw["type"] in ("turn_left", "turn_right"):
            value = raw["angle_deg"]
            if type(value) not in (int, float) or not math.isfinite(value):
                raise ValueError("angle_deg must be finite")
            action = Action("turn", abs(float(value)) * (1 if raw["type"] == "turn_left" else -1), "deg")
            text = f"{raw['type'].replace('_', ' ')} {value:g} degrees"
        elif set(raw) == {"type"} and raw["type"] in ("stop", "observe", "sit"):
            action = Action(raw["type"])
            text = raw["type"]
        else:
            raise ValueError("Action object does not match the v1 contract")
    elif isinstance(raw, str):
        text = raw.strip()
        normalized = re.sub(r"\s+", " ", text.casefold()).strip(" .,!\n\t")
        normalized = re.sub(r"^.*?next action is\s*", "", normalized)
        move = re.search(r"(?:move|moving|walk|walking) forward ([0-9]+(?:\.[0-9]+)?)\s*(cm|centimeters?|m|meters?)", normalized)
        turn = re.search(r"turn (left|right) ([0-9]+(?:\.[0-9]+)?)\s*(?:degrees?|degree|deg|°)", normalized)
        if move:
            amount = float(move[1])
            action = Action("forward", amount if move[2].startswith("c") else amount * 100, "cm")
        elif turn:
            amount = float(turn[2]) * (1 if turn[1] == "left" else -1)
            action = Action("turn", amount, "deg")
        elif normalized in ("stop", "stop here", "stop in front of the goal", "stop at the destination"):
            action = Action("stop")
        elif normalized in ("observe", "look around", "reobserve"):
            action = Action("observe")
        elif normalized in ("sit", "sit down"):
            action = Action("sit")
        else:
            raise ValueError("Unrecognized NaVILA language action")
    else:
        raise ValueError("Response must contain action as an object or language string")

    if action.kind == "forward" and not 1.0 <= float(action.value) <= MAX_FORWARD_CM:
        raise ValueError(f"Forward distance must be between 1 and {MAX_FORWARD_CM:g} cm")
    if action.kind == "turn" and (not 1.0 <= abs(float(action.value)) <= MAX_TURN_DEG):
        raise ValueError(f"Turn magnitude must be between 1 and {MAX_TURN_DEG:g} degrees")
    return action, text


class AstraHubPlanner:
    """Use the selected Astra model through the harness's existing Inference Hub client."""
    def __init__(self, client: Any):
        self.client = client
        self.model = str(client._settings.model)
        if "astra" not in self.model.casefold():
            raise RuntimeError(f"Select GPT-6.2 Astra for NaVILA-style VLA mode; selected model is {self.model}")

    async def decide(self, task: str, frame_id: int, image_path: Path, pose: dict[str, Any],
                     history: list[dict[str, Any]], vision_history: list[tuple[int, Path]]) -> dict[str, Any]:
        images = [{"frame_id": fid, "image_jpeg": base64.b64encode(path.read_bytes()).decode("ascii")}
                  for fid, path in vision_history[-MAX_VISION_HISTORY:]]
        contract = {"move_forward": {"type": "move_forward", "distance_m": [0.01, MAX_FORWARD_CM / 100]},
                    "turn_left": {"type": "turn_left", "angle_deg": [1, MAX_TURN_DEG]},
                    "turn_right": {"type": "turn_right", "angle_deg": [1, MAX_TURN_DEG]},
                    "observe": {"type": "observe"}, "stop": {"type": "stop"},
                    "sit": {"type": "sit"}}
        content: list[dict[str, Any]] = [{"type": "text", "text": json.dumps({
            "contract": CONTRACT_VERSION,
            "task": task,
            "frame_id": frame_id,
            "pose": {k: pose.get(k) for k in ("t", "x", "y", "yaw", "height", "tilt", "down")},
            "recent_actions": history[-MAX_HISTORY:],
            "allowed_action_shapes": contract,
            "instructions": "Act as a visual-language navigation policy. Use the task, ordered RGB history, measured pose and prior actions. Return exactly one JSON object with an action field matching one allowed shape. Each call returns one mid-level navigation action, not joint commands. Use observe to request another view. If the task requires sitting, use sit as the final action after all route segments. Use stop only when the task does not require sitting. If the measured robot has fallen, recover and continue the remaining route from measured pose; never output joint recovery commands. Do not include prose or claim success outside the action."
        }, ensure_ascii=False)}]
        content.extend({"type": "image_url", "image_url": {"url": "data:image/jpeg;base64," + frame["image_jpeg"]}}
                       for frame in images)
        response = await self.client._acall_once(
            [{"role": "user", "content": content}],
            max_tokens=256,
        )
        text = "\n".join(part.text for part in response.parts if hasattr(part, "text")).strip()
        if text.startswith("```"):
            text = re.sub(r"^```(?:json)?\s*|\s*```$", "", text, flags=re.I).strip()
        try:
            result = json.loads(text)
        except json.JSONDecodeError as exc:
            raise ValueError("Astra response did not satisfy the one-action JSON contract") from exc
        if not isinstance(result, dict):
            raise ValueError("Astra response must be a JSON object")
        result.setdefault("model", self.model)
        return result


class OfficialNavilaPlanner:
    """Call the locally served official NaVILA checkpoint over HTTP."""
    def __init__(self, endpoint: str = "http://127.0.0.1:19602"):
        self.endpoint = endpoint.rstrip("/")
        self.model = "a8cheng/navila-llama3-8b-8f"

    async def decide(self, task: str, frame_id: int, image_path: Path, pose: dict[str, Any],
                     history: list[dict[str, Any]], vision_history: list[tuple[int, Path]]) -> dict[str, Any]:
        images = [base64.b64encode(path.read_bytes()).decode("ascii")
                  for _, path in vision_history[-8:]]
        payload = json.dumps({"task": task, "images": images}).encode("utf-8")
        request = urllib.request.Request(
            self.endpoint + "/v1/action", data=payload,
            headers={"Content-Type": "application/json"}, method="POST")
        try:
            with urllib.request.urlopen(request, timeout=180) as response:
                result = json.loads(response.read().decode("utf-8"))
        except urllib.error.HTTPError as exc:
            detail=exc.read().decode("utf-8",errors="replace")
            raise RuntimeError(f"Official NaVILA inference failed: {detail}") from exc
        if not isinstance(result, dict) or not result.get("action"):
            raise ValueError("Official NaVILA service returned no action")
        result.setdefault("model", self.model)
        return result


async def run(robot: Any, task: str, record: Any, episode: Path, planner: Any | None = None,
              goal_profile: dict[str, Any] | None = None) -> dict[str, Any]:
    """Observe → infer one action → validate → execute existing skill → repeat."""
    if planner is None:
        raise RuntimeError("AstraHubPlanner must be constructed with the active MissionClient")
    history: list[dict[str, Any]] = []
    vision_history: list[tuple[int, Path]] = []
    decisions: list[dict[str, Any]] = []
    walk_checkpoint_recorded = False
    heading_corrections = 0
    started = time.perf_counter()

    for index in range(1, MAX_DECISIONS + 1):
        pose_before = await robot.pose()
        if pose_before.get("down") or pose_before.get("fallen") or pose_before.get("tilt", 0) > 20:
            record("navila_fall_recovery_start", index=index,
                   pose={k: pose_before.get(k) for k in ("t", "x", "y", "yaw", "height", "tilt", "down")})
            recovery = await robot.recover(after_roll=True)
            pose_before = await robot.pose()
            if not recovery.get("ok") or pose_before.get("down") or pose_before.get("fallen") or pose_before.get("tilt", 99) > 20:
                raise RuntimeError("MicroDuck recovery failed; NaVILA route cannot safely continue")
            recovered = dict(index=index, pose={k: pose_before.get(k) for k in ("t", "x", "y", "yaw", "height", "tilt", "down")})
            record("navila_fall_recovery_complete", **recovered)
            history.append(dict(result="recovered_from_measured_pose", **recovered))
        capture = await robot.use("vision.observe", {"view": "current"})
        receipt = capture["receipt"]
        if not receipt.get("ok") or not receipt.get("image_path") or not receipt.get("frame_id"):
            raise RuntimeError("Fresh simulator RGB observation unavailable")
        frame_id = receipt["frame_id"]
        image_path = Path(receipt["image_path"])
        vision_history.append((frame_id,image_path))
        call_started = time.perf_counter()
        reply = await planner.decide(task, frame_id, image_path, capture["pose"], history, vision_history)
        latency_s = time.perf_counter() - call_started
        action, raw_text = parse_action(reply)
        if action.kind == "stop" and re.search(r"\bsit(?:\s+down)?\b", task.casefold()):
            record("navila_terminal_stop_mapped_to_sit", model_action=raw_text,
                   reason="The task requires a final sit posture; the locomotion VLA action set only has stop.")
            action = Action("sit")
        item = dict(index=index, frame_id=frame_id, sim_time=capture["pose"].get("t"),
                    action=asdict(action), raw_action=raw_text,
                    inference_latency_s=round(latency_s, 4), model=reply.get("model"))
        record("navila_decision", **item)
        if action.kind == "observe":
            item["result"] = "reobserve"
            history.append(item)
            decisions.append(item)
            continue
        if action.kind == "sit" and goal_profile:
            # Require a measured standing hold before the posture transition.
            pose=await robot.hold(.8)
            target_yaw=goal_profile["endpoint"]["yaw_deg"]
            heading_error=(target_yaw-pose["yaw"]+180)%360-180
            if abs(heading_error)>1.5:
                if heading_corrections>=3:
                    raise RuntimeError("Could not align final heading before the required sit action")
                correction=max(-10.,min(10.,heading_error))
                correction_skill={"skill":"turn_deg","deg":correction}
                await robot.run_skills([correction_skill],
                    goal_group=f"navila-heading-correction-{heading_corrections+1}",
                    checkpoint_walk=False,relative_origin=True)
                heading_corrections+=1
                record("navila_heading_correction",target_deg=target_yaw,error_deg=heading_error,
                       correction_deg=correction,pose_before={k:pose.get(k) for k in ("t","x","y","yaw")})
                history.append(dict(result="heading_corrected_before_sit",target_deg=target_yaw,
                                     error_deg=heading_error,correction_deg=correction))
                continue
        if action.kind == "stop":
            pose_after = await robot.hold(.8)
            if pose_after.get("down") or pose_after.get("speed_mps", 1) > .025 or pose_after.get("angular_speed_dps", 999) > 12:
                raise RuntimeError("NaVILA stop did not reach a stable standing hold")
            item.update(result="model_stop", pose_after={k: pose_after.get(k) for k in ("t", "x", "y", "yaw", "height", "tilt", "down")})
            record("navila_stop_verified", **item)
            decisions.append(item)
            return dict(disposition="model_stopped", model_claimed_success=False,
                        decisions=len(decisions), elapsed_wall_s=round(time.perf_counter()-started, 4),
                        final_pose=item["pose_after"], decisions_log=decisions)

        skill = action.as_skill()
        # Each VLA action is relative to the latest measured body pose. The route
        # skill converts that one action into a measured world-frame waypoint and
        # replans from the actual pose if its execution is interrupted by a fall.
        checkpoint_walk = not walk_checkpoint_recorded and action.kind == "forward"
        outcome = await robot.run_skills([skill], goal_group=f"navila-{index}",
                                         checkpoint_walk=checkpoint_walk, relative_origin=True)
        walk_checkpoint_recorded = walk_checkpoint_recorded or checkpoint_walk
        pose_after = outcome.get("pose") or await robot.pose()
        if pose_after.get("down") or pose_after.get("fallen"):
            raise RuntimeError("MicroDuck skill reported a fall; terminating VLA loop for harness recovery")
        item.update(result="executed", pose_after={k: pose_after.get(k) for k in ("t", "x", "y", "yaw", "height", "tilt", "down")})
        record("navila_action_executed", **item)
        history.append(item)
        decisions.append(item)
        if action.kind == "sit":
            seated = (not pose_after.get("down") and pose_after.get("tilt", 99) < 20
                      and .045 < pose_after.get("height", 1) <= .085)
            if not seated:
                raise RuntimeError("MicroDuck sit skill did not reach a stable seated posture")
            item["result"] = "seated"
            record("navila_sit_verified", **item)
            return dict(disposition="model_sit", model_claimed_success=False,
                        decisions=len(decisions), elapsed_wall_s=round(time.perf_counter()-started, 4),
                        final_pose=item["pose_after"], decisions_log=decisions)

    raise RuntimeError(f"NaVILA decision budget exhausted ({MAX_DECISIONS}) without a stop action")
