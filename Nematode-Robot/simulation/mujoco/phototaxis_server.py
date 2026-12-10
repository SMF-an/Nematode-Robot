"""MCP tools for a scalar-sensor phototaxis experiment in MuJoCo."""

from __future__ import annotations

import argparse

from mcp.server import MCPServer
from pydantic import BaseModel

from agent_server import NematodeSimulation, PHOTOTAXIS_ACTION_BUDGET
from build_model import JOINT_COUNT


class PhototaxisObservation(BaseModel):
    """Agent-visible state: joint proprioception and one head light reading."""

    simulation_time_s: float
    joint_positions_rad: list[float]
    joint_velocities_rad_s: list[float]
    head_light_intensity: float


mcp = MCPServer(
    "nematode-phototaxis",
    instructions=(
        "Control the MuJoCo nematode in a phototaxis task. Each reset randomizes the starting "
        "position, heading, and the bearing and distance to a fixed-for-this-episode food source. "
        "Its initial intensity is between 0.05 and 0.15. The source creates a spatially "
        "varying scalar light/food signal sensed only at the head. The agent receives no world "
        "coordinates, source location, direction, distance, or gradient. Use reset, observe, and act; "
        f"each act sets exactly {JOINT_COUNT} head-to-tail joint targets in radians for 50 ms. "
        "Targets must be between -0.5236 and +0.5236 radians. Compare successive scalar readings "
        "to infer whether actions improve the signal, and seek readings near 1.0. The world is frozen "
        f"between tool calls. Each randomized episode permits at most {PHOTOTAXIS_ACTION_BUDGET} act "
        "calls; reset starts a new episode. Successful actions are recorded automatically."
    ),
)
_simulation: NematodeSimulation | None = None


def _get_simulation() -> NematodeSimulation:
    global _simulation
    if _simulation is None:
        _simulation = NematodeSimulation(task_name="phototaxis")
    return _simulation


def _agent_observation(simulation: NematodeSimulation) -> PhototaxisObservation:
    observation, light_intensity = simulation.observe_with_light_sensor()
    return PhototaxisObservation(
        simulation_time_s=observation.simulation_time_s,
        joint_positions_rad=observation.joint_positions_rad,
        joint_velocities_rad_s=observation.joint_velocities_rad_s,
        head_light_intensity=light_intensity,
    )


@mcp.tool()
def reset() -> PhototaxisObservation:
    """Reset the nematode and return its joint state and head light reading."""
    simulation = _get_simulation()
    simulation.reset()
    return _agent_observation(simulation)


@mcp.tool()
def observe() -> PhototaxisObservation:
    """Read the head light sensor and joint state without advancing simulation time."""
    return _agent_observation(_get_simulation())


@mcp.tool()
def act(joint_targets_rad: list[float]) -> PhototaxisObservation:
    """Set ten joint targets, advance 50 ms, and stop after the episode action budget."""
    simulation = _get_simulation()
    simulation.act(joint_targets_rad)
    return _agent_observation(simulation)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--seed",
        type=int,
        default=None,
        help="optional private seed for repeatable episode randomization",
    )
    parser.add_argument(
        "--viewer",
        action="store_true",
        help="open the MuJoCo viewer while the MCP server waits for agent actions",
    )
    args = parser.parse_args()

    global _simulation
    _simulation = NematodeSimulation(task_name="phototaxis", random_seed=args.seed)
    try:
        if args.viewer:
            _simulation.attach_viewer()
        mcp.run()
    finally:
        _simulation.close()


if __name__ == "__main__":
    main()
