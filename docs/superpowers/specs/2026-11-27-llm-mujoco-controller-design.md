# LLM-in-the-loop MuJoCo controller design

## Goal

Let a Codex-like agent control the existing one-dimensional nematode directly in MuJoCo. The agent observes structured numeric state and supplies all ten joint targets. No scripted sinusoidal gait or gait-parameter layer participates in this control path. The initial task is to move in the fixed world `+X` direction.

## Interaction model

Expose the simulation as a local MCP server so an agent can call tools during its reasoning loop. The server owns one MuJoCo model and state. Simulation time advances only inside an explicit action call; while the agent is reasoning between calls, no MuJoCo steps occur and the simulated state remains frozen.

Tools:

- `reset`: restore the initial pose, zero simulation time and record the initial root position for progress measurements.
- `observe`: return a structured snapshot without advancing simulation.
- `act`: accept exactly ten target joint angles in radians, validate each against the existing actuator range `[-0.8, 0.8]`, set all ten position controls directly, advance exactly 50 ms of simulated time (25 steps at the current 2 ms timestep), then return the resulting observation. The targets remain constant during those steps. There is no gait generator, smoothing, or target interpolation.

Invalid actions (wrong length, non-finite values, or values outside the actuator range) return an error and do not advance simulation.

## Observation schema

The JSON observation contains:

- simulation time;
- root position, yaw/heading, linear velocity, and angular velocity;
- ten joint positions and ten joint velocities, ordered from tail to head to match the existing actuator order;
- per-module ground-contact flags;
- forward progress along world `+X` relative to the reset position and lateral displacement along world `Y`.

The first version reports MuJoCo state directly, without sensor noise or camera images. The fixed task direction is `+X`; the agent prompt/tool description states this objective.

## Runtime and files

Add an isolated agent-control module under `Nematode-Robot/simulation/mujoco/` that builds on the existing `build_model_file` and actuator definitions. It must not change the behavior of the existing sinusoidal `run.py`. Provide a viewer option so the user can watch the frozen/stepped episode; headless operation should remain possible. Add only the MCP dependency needed for the local server and document how to register and launch it with an agent.

## Scope boundaries

This first experiment does not implement policy training, camera perception, observation noise, reward optimization, multi-agent episodes, or real-servo deployment. It validates the direct numeric observation-to-ten-angle-action loop in simulation.

## Acceptance criteria

1. The MCP server exposes `reset`, `observe`, and `act` with the behavior above.
2. `observe` and idle time do not advance MuJoCo simulation time.
3. Each valid `act` advances exactly 50 ms and applies the ten requested targets directly for that interval.
4. Invalid actions do not alter simulation time or control state.
5. The observation includes the specified state and +X progress fields with stable tail-to-head joint ordering.
6. Existing manual sinusoidal simulation remains available and unchanged.
7. The README explains setup, agent registration, tool schemas, fixed action interval, and the forward-motion task.
