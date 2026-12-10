"""MCP tools for direct LLM control of the MuJoCo nematode."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import random
import re
import threading
import time
import uuid
from contextlib import contextmanager
from datetime import datetime, timezone
from typing import Callable, Iterator

import mujoco
import mujoco.viewer
import numpy as np
from mcp.server import MCPServer
from mcp.server.mcpserver.exceptions import ToolError
from pydantic import BaseModel

from build_model import HERE, JOINT_COUNT, MODULE_COUNT, build_model_file


ACTION_INTERVAL_S = 0.05
RESET_SETTLE_TIME_S = 0.5
PROGRESS_REFERENCE = "robot_subtree_com"
FOOD_FIELD_SIGMA_M = 0.6
PHOTOTAXIS_INITIAL_INTENSITY_RANGE = (0.05, 0.15)
PHOTOTAXIS_START_XY_JITTER_M = 0.15
PHOTOTAXIS_ACTION_BUDGET = 200
CONTROL_MIN_RAD = -0.523598776
CONTROL_MAX_RAD = 0.523598776
RECORDINGS_DIR = HERE / "recordings"
RECORDING_ID_PATTERN = re.compile(r"\d{8}T\d{6}Z-[0-9a-f]{8}")
# The only accepted historical model is identical in dynamics and sensor behavior;
# it differs solely by the fixed scene light removed for clearer phototaxis playback.
REPLAY_COMPATIBLE_VISUAL_ONLY_MODEL_HASHES = {
    "7548226117910c69efafaaf8f9d93a4bb0edaa27d14f269bba2b52e8950beb8e",
}


class NematodeObservation(BaseModel):
    """Numeric MuJoCo state exposed to the agent."""

    simulation_time_s: float
    root_position_m: list[float]
    root_heading_yaw_rad: float
    root_linear_velocity_m_s: list[float]
    root_angular_velocity_rad_s: list[float]
    joint_positions_rad: list[float]
    joint_velocities_rad_s: list[float]
    module_ground_contacts: list[bool]
    forward_progress_m: float
    lateral_displacement_m: float
    task_direction_world_xy: list[float]


class RecordingSummary(BaseModel):
    recording_id: str
    created_at_utc: str
    underbody: str
    action_count: int
    path: str


class ReplayResult(BaseModel):
    recording_id: str
    actions_replayed: int
    simulated_duration_s: float
    final_observation: NematodeObservation


class NematodeSimulation:
    """A single serialized MuJoCo state, advanced only by explicit actions."""

    def __init__(
        self,
        underbody: str = "wheels",
        *,
        record_on_start: bool = True,
        task_name: str = "forward",
        random_seed: int | None = None,
    ) -> None:
        model_path = build_model_file(underbody)
        self._model_sha256 = hashlib.sha256(model_path.read_bytes()).hexdigest()
        self.model = mujoco.MjModel.from_xml_path(str(model_path))
        self.data = mujoco.MjData(self.model)
        self.underbody = underbody
        self.task_name = task_name
        self._rng = random.Random(random_seed)
        self._food_source_world_xy: tuple[float, float] | None = None
        self._max_action_count = (
            PHOTOTAXIS_ACTION_BUDGET if task_name == "phototaxis" else None
        )
        self._state_lock = threading.RLock()
        self._operation_lock = threading.RLock()
        self._viewer = None
        self._record_file = None
        self.recording_id = ""
        self._root_body_id = self._required_id(mujoco.mjtObj.mjOBJ_BODY, "link_00")
        root_joint_id = self._required_id(mujoco.mjtObj.mjOBJ_JOINT, "root")
        self._root_qpos_address = int(self.model.jnt_qposadr[root_joint_id])
        self._ground_geom_id = self._required_id(mujoco.mjtObj.mjOBJ_GEOM, "floor")
        self._light_sensor_site_id = self._required_id(
            mujoco.mjtObj.mjOBJ_SITE, "light_sensor_head"
        )
        self._food_light_id = self._required_id(mujoco.mjtObj.mjOBJ_LIGHT, "food_light")
        self._food_marker_geom_id = self._required_id(
            mujoco.mjtObj.mjOBJ_GEOM, "food_source_marker"
        )
        self._joint_qpos_addresses: list[int] = []
        self._joint_dof_addresses: list[int] = []
        self._actuator_ids: list[int] = []

        for index in range(1, JOINT_COUNT + 1):
            joint_id = self._required_id(mujoco.mjtObj.mjOBJ_JOINT, f"joint_{index:02d}")
            actuator_id = self._required_id(
                mujoco.mjtObj.mjOBJ_ACTUATOR, f"servo_{index:02d}"
            )
            self._joint_qpos_addresses.append(int(self.model.jnt_qposadr[joint_id]))
            self._joint_dof_addresses.append(int(self.model.jnt_dofadr[joint_id]))
            self._actuator_ids.append(actuator_id)

        self._geom_modules = self._make_geom_module_map()
        self._action_count = 0
        self._set_food_source_visibility(self.task_name == "phototaxis")
        self._reset_state_locked()
        if record_on_start:
            with self._locked():
                self._begin_recording_locked(self._observe_locked())

    def _required_id(self, object_type: mujoco.mjtObj, name: str) -> int:
        object_id = mujoco.mj_name2id(self.model, object_type, name)
        if object_id < 0:
            raise RuntimeError(f"Required MuJoCo object {name!r} was not found")
        return object_id

    def _set_food_source_visibility(self, visible: bool) -> None:
        self.model.light_active[self._food_light_id] = int(visible)
        self.model.geom_rgba[self._food_marker_geom_id, 3] = 1.0 if visible else 0.0

    def _make_geom_module_map(self) -> dict[int, int]:
        geom_modules: dict[int, int] = {}
        patterns = (
            (re.compile(r"contact_wheel_(\d+)_(?:left|right)$"), lambda value: value),
            (re.compile(r"proxy_Housing(\d+)$"), lambda value: value),
            (re.compile(r"proxy_NoseCap$"), lambda _value: 0),
            (re.compile(r"proxy_TailCap$"), lambda _value: JOINT_COUNT),
        )
        for geom_id in range(self.model.ngeom):
            name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_GEOM, geom_id) or ""
            for pattern, module_index_for in patterns:
                match = pattern.fullmatch(name)
                if match:
                    module_index = module_index_for(int(match.group(1)) if match.groups() else 0)
                    if 0 <= module_index < MODULE_COUNT:
                        geom_modules[geom_id] = module_index
                    break
        return geom_modules

    @contextmanager
    def _locked(self, *, sync_viewer_after: bool = False) -> Iterator[None]:
        with self._state_lock:
            if self._viewer is None:
                yield
            else:
                with self._viewer.lock():
                    yield
                if sync_viewer_after and self._viewer.is_running():
                    self._viewer.sync()

    def attach_viewer(self) -> None:
        """Open the passive viewer; state changes are synchronized on tool calls."""
        with self._state_lock:
            if self._viewer is None:
                self._viewer = mujoco.viewer.launch_passive(self.model, self.data)
                self._viewer.sync()

    def close_viewer(self) -> None:
        with self._state_lock:
            if self._viewer is not None:
                self._viewer.close()
                self._viewer = None

    def viewer_is_running(self) -> bool:
        with self._state_lock:
            return self._viewer is not None and self._viewer.is_running()

    def close(self) -> None:
        self.close_viewer()
        with self._state_lock:
            if self._record_file is not None:
                self._record_file.close()
                self._record_file = None

    def reset(self) -> NematodeObservation:
        with self._operation_lock:
            with self._locked(sync_viewer_after=True):
                self._reset_state_locked()
                observation = self._observe_locked()
                self._begin_recording_locked(observation)
                return observation

    def observe(self) -> NematodeObservation:
        with self._operation_lock:
            with self._locked():
                return self._observe_locked()

    def observe_with_light_sensor(self) -> tuple[NematodeObservation, float]:
        """Read proprioception and the head sensor from one consistent state."""
        with self._operation_lock:
            with self._locked():
                return self._observe_locked(), self._light_sensor_intensity_locked()

    def light_sensor_intensity(self) -> float:
        """Return normalized scalar food-field intensity at the head sensor."""
        with self._operation_lock:
            with self._locked():
                return self._light_sensor_intensity_locked()

    def act(self, joint_targets_rad: list[float]) -> NematodeObservation:
        if len(joint_targets_rad) != JOINT_COUNT:
            raise ToolError(
                f"Expected exactly {JOINT_COUNT} joint targets, got {len(joint_targets_rad)}."
            )
        for index, target in enumerate(joint_targets_rad, start=1):
            if not math.isfinite(target):
                raise ToolError(f"Joint {index} target must be finite.")
            if target < CONTROL_MIN_RAD or target > CONTROL_MAX_RAD:
                raise ToolError(
                    f"Joint {index} target {target} rad is outside "
                    f"[{CONTROL_MIN_RAD}, {CONTROL_MAX_RAD}] rad."
                )

        steps = round(ACTION_INTERVAL_S / self.model.opt.timestep)
        if not math.isclose(
            steps * self.model.opt.timestep,
            ACTION_INTERVAL_S,
            rel_tol=0.0,
            abs_tol=1e-12,
        ):
            raise RuntimeError("The fixed action interval must be an integer number of MuJoCo steps")

        with self._operation_lock:
            if (
                self._max_action_count is not None
                and self._action_count >= self._max_action_count
            ):
                raise ToolError(
                    f"The phototaxis episode is limited to {self._max_action_count} act calls. "
                    "Call reset to start a new randomized episode."
                )
            return self._advance_action(joint_targets_rad, steps, record=True)

    @staticmethod
    def list_recordings() -> list[RecordingSummary]:
        RECORDINGS_DIR.mkdir(parents=True, exist_ok=True)
        summaries: list[RecordingSummary] = []
        for path in sorted(RECORDINGS_DIR.glob("*.jsonl"), reverse=True):
            try:
                with path.open("r", encoding="utf-8") as recording_file:
                    header = json.loads(next(recording_file))
                    action_count = sum(
                        1
                        for line in recording_file
                        if line.strip() and json.loads(line).get("record_type") == "action"
                    )
                if header.get("record_type") != "episode":
                    continue
                summaries.append(
                    RecordingSummary(
                        recording_id=header["recording_id"],
                        created_at_utc=header["created_at_utc"],
                        underbody=header["underbody"],
                        action_count=action_count,
                        path=str(path.relative_to(HERE)),
                    )
                )
            except (OSError, ValueError, KeyError, StopIteration, AttributeError):
                continue
        return summaries

    def replay_recording(
        self,
        recording_id: str,
        realtime: bool = True,
        frame_callback: Callable[[mujoco.MjModel, mujoco.MjData], None] | None = None,
    ) -> ReplayResult:
        if not RECORDING_ID_PATTERN.fullmatch(recording_id):
            raise ToolError("Invalid recording_id. Call list_recordings to see valid IDs.")
        path = RECORDINGS_DIR / f"{recording_id}.jsonl"
        if not path.is_file():
            raise ToolError(f"Recording {recording_id!r} was not found.")
        with self._operation_lock:
            if self._record_file is not None and not self._record_file.closed:
                self._record_file.flush()
            try:
                with path.open("r", encoding="utf-8") as recording_file:
                    records = [json.loads(line) for line in recording_file if line.strip()]
            except (OSError, json.JSONDecodeError) as error:
                raise ToolError(f"Could not read recording {recording_id!r}: {error}") from error
            if not records or records[0].get("record_type") != "episode":
                raise ToolError(f"Recording {recording_id!r} has no valid episode header.")
            header = records[0]
            if (
                header.get("schema_version") != 2
                or header.get("progress_reference") != PROGRESS_REFERENCE
                or not math.isclose(
                    float(header.get("reset_settle_time_s", -1.0)),
                    RESET_SETTLE_TIME_S,
                    rel_tol=0.0,
                    abs_tol=1e-12,
                )
            ):
                raise ToolError(
                    "Recording uses older reset or progress semantics and cannot be replayed "
                    "with the current simulation."
                )
            if header.get("underbody") != self.underbody:
                raise ToolError(
                    f"Recording uses underbody {header.get('underbody')!r}; "
                    f"the current HTS20L model uses {self.underbody!r}."
                )
            recording_model_hash = header.get("model_sha256")
            if (
                recording_model_hash != self._model_sha256
                and recording_model_hash not in REPLAY_COMPATIBLE_VISUAL_ONLY_MODEL_HASHES
            ):
                raise ToolError("Recording model differs from the loaded model; replay was stopped.")
            if not math.isclose(
                float(header.get("action_interval_s", -1.0)),
                ACTION_INTERVAL_S,
                rel_tol=0.0,
                abs_tol=1e-12,
            ):
                raise ToolError("Recording action interval differs from the current simulation.")
            actions = [record for record in records[1:] if record.get("record_type") == "action"]
            for index, record in enumerate(actions, start=1):
                try:
                    targets = record["joint_targets_rad"]
                    self._validate_action(targets)
                except (KeyError, TypeError, ValueError) as error:
                    raise ToolError(f"Recording action {index} is invalid: {error}") from error

            with self._locked():
                if self._record_file is not None:
                    self._record_file.close()
                    self._record_file = None
            with self._locked(sync_viewer_after=True):
                self._reset_state_locked()
                initial_time = float(self.data.time)
                if frame_callback is not None:
                    frame_callback(self.model, self.data)
            final_observation = self.observe()
            for record in actions:
                final_observation = self._advance_action(
                    record["joint_targets_rad"],
                    round(ACTION_INTERVAL_S / self.model.opt.timestep),
                    record=False,
                    frame_callback=frame_callback,
                )
                if realtime:
                    time.sleep(ACTION_INTERVAL_S)
            return ReplayResult(
                recording_id=recording_id,
                actions_replayed=len(actions),
                simulated_duration_s=float(final_observation.simulation_time_s - initial_time),
                final_observation=final_observation,
            )

    def _validate_action(self, joint_targets_rad: list[float]) -> None:
        if len(joint_targets_rad) != JOINT_COUNT:
            raise ValueError(f"expected exactly {JOINT_COUNT} joint targets")
        for index, target in enumerate(joint_targets_rad, start=1):
            if not math.isfinite(target):
                raise ValueError(f"joint {index} target must be finite")
            if target < CONTROL_MIN_RAD or target > CONTROL_MAX_RAD:
                raise ValueError(
                    f"joint {index} target is outside [{CONTROL_MIN_RAD}, {CONTROL_MAX_RAD}] rad"
                )

    def _reset_state_locked(self) -> None:
        mujoco.mj_resetData(self.model, self.data)
        if self.task_name == "phototaxis":
            address = self._root_qpos_address
            yaw = self._rng.uniform(-math.pi, math.pi)
            jitter = PHOTOTAXIS_START_XY_JITTER_M
            self.data.qpos[address] = self._rng.uniform(-jitter, jitter)
            self.data.qpos[address + 1] = self._rng.uniform(-jitter, jitter)
            self.data.qpos[address + 3 : address + 7] = [
                math.cos(yaw / 2.0),
                0.0,
                0.0,
                math.sin(yaw / 2.0),
            ]
        mujoco.mj_forward(self.model, self.data)
        self._settle_state_locked()
        if self.task_name == "phototaxis":
            self._randomize_food_source_locked()

    def _randomize_food_source_locked(self) -> None:
        sensor_xy = self.data.site_xpos[self._light_sensor_site_id, :2]
        minimum_intensity, maximum_intensity = PHOTOTAXIS_INITIAL_INTENSITY_RANGE
        initial_intensity = self._rng.uniform(minimum_intensity, maximum_intensity)
        distance = FOOD_FIELD_SIGMA_M * math.sqrt(-2.0 * math.log(initial_intensity))
        bearing = self._rng.uniform(-math.pi, math.pi)
        source_x = float(sensor_xy[0]) + distance * math.cos(bearing)
        source_y = float(sensor_xy[1]) + distance * math.sin(bearing)
        self._food_source_world_xy = (source_x, source_y)

        self.model.geom_pos[self._food_marker_geom_id] = [source_x, source_y, 0.035]
        self.model.light_pos[self._food_light_id] = [source_x, source_y, 0.55]
        mujoco.mj_forward(self.model, self.data)

    def _settle_state_locked(self) -> None:
        """Let the model fall onto its wheels before establishing an episode baseline."""
        self.data.ctrl[:] = 0.0
        settle_steps = round(RESET_SETTLE_TIME_S / self.model.opt.timestep)
        for _ in range(settle_steps):
            mujoco.mj_step(self.model, self.data)

        # Warm-up time is initialization, not part of the agent's episode clock.
        self.data.time = 0.0
        mujoco.mj_forward(self.model, self.data)
        self._initial_com_position = self.data.subtree_com[self._root_body_id].copy()

    def _advance_action(
        self,
        joint_targets_rad: list[float],
        steps: int,
        *,
        record: bool,
        frame_callback: Callable[[mujoco.MjModel, mujoco.MjData], None] | None = None,
    ) -> NematodeObservation:
        with self._locked(sync_viewer_after=True):
            for actuator_id, target in zip(self._actuator_ids, joint_targets_rad, strict=True):
                self.data.ctrl[actuator_id] = target
            for _ in range(steps):
                mujoco.mj_step(self.model, self.data)
                if frame_callback is not None:
                    frame_callback(self.model, self.data)
            observation = self._observe_locked()
            if record:
                light_intensity = (
                    self._light_sensor_intensity_locked()
                    if self.task_name == "phototaxis"
                    else None
                )
                action_record: dict[str, object] = {
                    "record_type": "action",
                    "action_index": self._action_count,
                    "joint_targets_rad": list(joint_targets_rad),
                    "observation": self._record_observation(observation, light_intensity),
                }
                if light_intensity is not None:
                    action_record["head_light_intensity"] = light_intensity
                self._write_record_locked(action_record)
                self._action_count += 1
            return observation

    def _begin_recording_locked(self, initial_observation: NematodeObservation) -> None:
        if self._record_file is not None:
            self._record_file.close()
        RECORDINGS_DIR.mkdir(parents=True, exist_ok=True)
        created_at = datetime.now(timezone.utc)
        self.recording_id = created_at.strftime("%Y%m%dT%H%M%SZ") + f"-{uuid.uuid4().hex[:8]}"
        self._record_file = (RECORDINGS_DIR / f"{self.recording_id}.jsonl").open(
            "w", encoding="utf-8", newline="\n"
        )
        self._action_count = 0
        episode_record: dict[str, object] = {
            "record_type": "episode",
            "schema_version": 2,
            "recording_id": self.recording_id,
            "created_at_utc": created_at.isoformat(),
            "underbody": self.underbody,
            "model_sha256": self._model_sha256,
            "reset_settle_time_s": RESET_SETTLE_TIME_S,
            "progress_reference": PROGRESS_REFERENCE,
            "timestep_s": float(self.model.opt.timestep),
            "action_interval_s": ACTION_INTERVAL_S,
            "joint_order": "head_to_tail",
            "initial_observation": self._record_observation(
                initial_observation,
                self._light_sensor_intensity_locked()
                if self.task_name == "phototaxis"
                else None,
            ),
        }
        if self.task_name == "phototaxis":
            episode_record["task"] = self.task_name
            episode_record["food_field"] = {
                "gaussian_sigma_m": FOOD_FIELD_SIGMA_M,
                "peak_intensity": 1.0,
                "initial_intensity_range": list(PHOTOTAXIS_INITIAL_INTENSITY_RANGE),
                "max_act_calls": PHOTOTAXIS_ACTION_BUDGET,
            }
            episode_record["initial_head_light_intensity"] = self._light_sensor_intensity_locked()
        self._write_record_locked(episode_record)

    def _record_observation(
        self,
        observation: NematodeObservation,
        light_intensity: float | None,
    ) -> dict[str, object]:
        if self.task_name != "phototaxis":
            return observation.model_dump(mode="json")
        return {
            "simulation_time_s": observation.simulation_time_s,
            "joint_positions_rad": observation.joint_positions_rad,
            "joint_velocities_rad_s": observation.joint_velocities_rad_s,
            "head_light_intensity": light_intensity,
        }

    def _write_record_locked(self, record: dict[str, object]) -> None:
        if self._record_file is None:
            return
        self._record_file.write(json.dumps(record, separators=(",", ":"), allow_nan=False) + "\n")
        self._record_file.flush()

    def _observe_locked(self) -> NematodeObservation:
        position = self.data.xpos[self._root_body_id]
        com_position = self.data.subtree_com[self._root_body_id]
        quaternion = self.data.xquat[self._root_body_id]  # MuJoCo order: w, x, y, z.
        w, x, y, z = (float(value) for value in quaternion)
        yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))

        spatial_velocity = np.zeros(6, dtype=float)
        mujoco.mj_objectVelocity(
            self.model,
            self.data,
            mujoco.mjtObj.mjOBJ_BODY,
            self._root_body_id,
            spatial_velocity,
            0,
        )

        contacts = [False] * MODULE_COUNT
        for contact_index in range(self.data.ncon):
            contact = self.data.contact[contact_index]
            if contact.geom1 == self._ground_geom_id:
                module_geom_id = contact.geom2
            elif contact.geom2 == self._ground_geom_id:
                module_geom_id = contact.geom1
            else:
                continue
            module_index = self._geom_modules.get(module_geom_id)
            if module_index is not None:
                contacts[module_index] = True

        joint_positions = [
            float(self.data.qpos[address]) for address in self._joint_qpos_addresses
        ]
        joint_velocities = [
            float(self.data.qvel[address]) for address in self._joint_dof_addresses
        ]
        return NematodeObservation(
            simulation_time_s=float(self.data.time),
            root_position_m=[float(value) for value in position],
            root_heading_yaw_rad=yaw,
            root_linear_velocity_m_s=[float(value) for value in spatial_velocity[3:6]],
            root_angular_velocity_rad_s=[float(value) for value in spatial_velocity[0:3]],
            joint_positions_rad=joint_positions,
            joint_velocities_rad_s=joint_velocities,
            module_ground_contacts=contacts,
            forward_progress_m=float(com_position[0] - self._initial_com_position[0]),
            lateral_displacement_m=float(com_position[1] - self._initial_com_position[1]),
            task_direction_world_xy=[1.0, 0.0],
        )

    def _light_sensor_intensity_locked(self) -> float:
        if self._food_source_world_xy is None:
            raise RuntimeError("The phototaxis food source has not been initialized")
        sensor_xy = self.data.site_xpos[self._light_sensor_site_id, :2]
        dx = float(sensor_xy[0]) - self._food_source_world_xy[0]
        dy = float(sensor_xy[1]) - self._food_source_world_xy[1]
        sigma = FOOD_FIELD_SIGMA_M
        return math.exp(-0.5 * (dx * dx + dy * dy) / (sigma * sigma))


mcp = MCPServer(
    "nematode-mujoco",
    instructions=(
        "Control the one-axis nematode-inspired robot in MuJoCo. The task is to move forward along world +X. "
        "Use reset, observe, and act. Each act command directly sets all ten joint target angles "
        "in radians for 50 ms of simulated time. The world is frozen between tool calls, including "
        "while you reason. Joint order is head to tail; targets must be between "
        "-0.5236 and +0.5236 radians. Forward progress and lateral displacement measure the "
        "whole robot's center-of-mass displacement. "
        "Successful actions are saved automatically."
    ),
)
_simulation: NematodeSimulation | None = None


def _get_simulation() -> NematodeSimulation:
    global _simulation
    if _simulation is None:
        _simulation = NematodeSimulation()
    return _simulation


@mcp.tool()
def reset() -> NematodeObservation:
    """Reset the nematode and return its initial numeric state."""
    return _get_simulation().reset()


@mcp.tool()
def observe() -> NematodeObservation:
    """Read the numeric state without advancing MuJoCo simulation time."""
    return _get_simulation().observe()


@mcp.tool()
def act(joint_targets_rad: list[float]) -> NematodeObservation:
    """Set ten head-to-tail joint targets and advance exactly 50 ms of simulation."""
    return _get_simulation().act(joint_targets_rad)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--viewer",
        action="store_true",
        help="open the MuJoCo viewer while the MCP server waits for agent actions",
    )
    args = parser.parse_args()

    global _simulation
    _simulation = NematodeSimulation()
    try:
        if args.viewer:
            _simulation.attach_viewer()
        mcp.run()
    finally:
        _simulation.close()


if __name__ == "__main__":
    main()
