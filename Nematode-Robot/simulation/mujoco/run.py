"""Run an interactive sinusoidal gait on the one-axis nematode-inspired robot."""

from __future__ import annotations

import argparse
import math
import time

import mujoco
import mujoco.viewer

from build_model import JOINT_COUNT, build_model_file


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--amplitude-deg", type=float, default=22.0, help="joint wave amplitude")
    parser.add_argument("--frequency", type=float, default=0.5, help="gait frequency in Hz")
    parser.add_argument("--phase-lag-deg", type=float, default=35.0, help="phase change per joint")
    args = parser.parse_args()

    model_path = build_model_file()
    model = mujoco.MjModel.from_xml_path(str(model_path))
    data = mujoco.MjData(model)
    amplitude = math.radians(args.amplitude_deg)
    phase_lag = math.radians(args.phase_lag_deg)
    steps_per_frame = max(1, round(1 / (60 * model.opt.timestep)))

    with mujoco.viewer.launch_passive(model, data) as viewer:
        while viewer.is_running():
            frame_start = time.perf_counter()
            for _ in range(steps_per_frame):
                phase = 2 * math.pi * args.frequency * data.time
                for index in range(JOINT_COUNT):
                    data.ctrl[index] = amplitude * math.sin(phase - index * phase_lag)
                mujoco.mj_step(model, data)
            viewer.sync()
            remaining = steps_per_frame * model.opt.timestep - (time.perf_counter() - frame_start)
            if remaining > 0:
                time.sleep(remaining)


if __name__ == "__main__":
    main()
