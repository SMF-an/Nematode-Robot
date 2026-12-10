"""Run non-learning phototaxis baselines on repeatable randomized episodes."""

from __future__ import annotations

import argparse
import json
import math
import random
import statistics

from agent_server import (
    PHOTOTAXIS_ACTION_BUDGET,
    NematodeSimulation,
)
from evaluate_phototaxis import summarize_recording
from build_model import JOINT_COUNT


GAIT_AMPLITUDE_RAD = 0.35
GAIT_FREQUENCY_HZ = 0.5
GAIT_PHASE_LAG_RAD = 0.7
RANDOM_BIAS_HOLD_CALLS = 10
RANDOM_BIAS_RANGE_RAD = 0.25


def _fixed_wave_targets(simulation_time_s: float) -> list[float]:
    phase = 2.0 * math.pi * GAIT_FREQUENCY_HZ * simulation_time_s
    return [
        GAIT_AMPLITUDE_RAD
        * math.sin(phase - index * GAIT_PHASE_LAG_RAD)
        for index in range(JOINT_COUNT)
    ]


def _run_baseline(
    policy: str,
    *,
    seed: int,
    episodes: int,
    action_calls: int,
) -> dict[str, object]:
    if policy not in ("fixed-wave", "random-steering"):
        raise ValueError(f"Unsupported baseline policy: {policy}")

    simulation = NematodeSimulation(
        task_name="phototaxis", random_seed=seed, record_on_start=False
    )
    policy_rng = random.Random(seed ^ 0x5EED5EED)
    recording_ids: list[str] = []
    try:
        # Match the Harness workflow: server startup creates an initial episode,
        # then the agent calls reset before its first scored trial.
        simulation.reset()
        for episode_index in range(episodes):
            recording_id = simulation.recording_id
            recording_ids.append(recording_id)
            random_bias = 0.0
            wave_direction = 1.0

            for call_index in range(action_calls):
                if policy == "random-steering" and call_index % RANDOM_BIAS_HOLD_CALLS == 0:
                    random_bias = policy_rng.uniform(
                        -RANDOM_BIAS_RANGE_RAD, RANDOM_BIAS_RANGE_RAD
                    )
                    wave_direction = policy_rng.choice((-1.0, 1.0))

                wave_targets = _fixed_wave_targets(float(simulation.data.time))
                if policy == "random-steering":
                    targets = [
                        max(-0.523598776, min(0.523598776, wave_direction * target + random_bias))
                        for target in wave_targets
                    ]
                else:
                    targets = wave_targets
                simulation.act(targets)

            if episode_index + 1 < episodes:
                simulation.reset()
    finally:
        simulation.close()

    summaries = [summarize_recording(recording_id) for recording_id in recording_ids]
    success_count = sum(bool(summary["success"]) for summary in summaries)
    success_times = [
        float(summary["time_to_first_success_s"])
        for summary in summaries
        if summary["time_to_first_success_s"] is not None
    ]
    return {
        "policy": policy,
        "seed": seed,
        "success_count": success_count,
        "success_rate": success_count / len(summaries),
        "median_time_to_success_s": statistics.median(success_times) if success_times else None,
        "episodes": summaries,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, required=True, help="private reproducible episode seed")
    parser.add_argument("--episodes", type=int, default=10, help="number of randomized episodes")
    parser.add_argument(
        "--actions",
        type=int,
        default=PHOTOTAXIS_ACTION_BUDGET,
        help=f"act calls per episode (1-{PHOTOTAXIS_ACTION_BUDGET})",
    )
    args = parser.parse_args()
    if args.episodes <= 0:
        parser.error("--episodes must be positive")
    if not 1 <= args.actions <= PHOTOTAXIS_ACTION_BUDGET:
        parser.error(f"--actions must be between 1 and {PHOTOTAXIS_ACTION_BUDGET}")

    reports = [
        _run_baseline(
            policy,
            seed=args.seed,
            episodes=args.episodes,
            action_calls=args.actions,
        )
        for policy in ("fixed-wave", "random-steering")
    ]
    print(json.dumps(reports, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
