"""Summarize randomized phototaxis recordings and sustained-target success."""

from __future__ import annotations

import argparse
import json
import math
import re
import statistics
from pathlib import Path

from build_model import HERE


RECORDINGS_DIR = HERE / "recordings"
RECORDING_ID_PATTERN = re.compile(r"\d{8}T\d{6}Z-[0-9a-f]{8}")
SUCCESS_INTENSITY = 0.9
SUCCESS_DWELL_S = 1.0


def _estimated_distance(intensity: float, sigma_m: float) -> float | None:
    if intensity <= 0.0:
        return None
    return sigma_m * math.sqrt(-2.0 * math.log(min(intensity, 1.0)))


def summarize_recording(recording_id: str) -> dict[str, object]:
    if not RECORDING_ID_PATTERN.fullmatch(recording_id):
        raise ValueError(f"Invalid recording ID: {recording_id!r}")
    path = RECORDINGS_DIR / f"{recording_id}.jsonl"
    if not path.is_file():
        raise FileNotFoundError(f"Recording not found: {recording_id}")
    with path.open("r", encoding="utf-8") as recording_file:
        try:
            records = [json.loads(line) for line in recording_file if line.strip()]
        except json.JSONDecodeError as error:
            raise ValueError(f"Invalid JSONL in {path.name}: {error}") from error

    if not records or records[0].get("record_type") != "episode":
        raise ValueError(f"{recording_id} has no episode header")
    header = records[0]
    if header.get("task") != "phototaxis":
        raise ValueError(f"{recording_id} is not a phototaxis episode")

    actions = [record for record in records[1:] if record.get("record_type") == "action"]
    action_interval_s = float(header["action_interval_s"])
    required_dwell_calls = math.ceil(SUCCESS_DWELL_S / action_interval_s)
    initial_intensity = float(header["initial_head_light_intensity"])
    intensities = [float(record["head_light_intensity"]) for record in actions]
    readings = [initial_intensity, *intensities]
    peak_index = max(range(len(readings)), key=readings.__getitem__)
    peak_intensity = readings[peak_index]

    longest_streak = 0
    current_streak = 0
    first_success_call: int | None = None
    for call_number, intensity in enumerate(intensities, start=1):
        if intensity >= SUCCESS_INTENSITY:
            current_streak += 1
            longest_streak = max(longest_streak, current_streak)
            if current_streak >= required_dwell_calls and first_success_call is None:
                first_success_call = call_number
        else:
            current_streak = 0

    final_intensity = intensities[-1] if intensities else initial_intensity
    final_time_s = (
        float(actions[-1]["observation"]["simulation_time_s"]) if actions else 0.0
    )
    sigma_m = float(header["food_field"]["gaussian_sigma_m"])
    peak_call = peak_index if peak_index > 0 else 0
    return {
        "recording_id": recording_id,
        "action_calls": len(actions),
        "simulated_duration_s": final_time_s,
        "initial_intensity": initial_intensity,
        "peak_intensity": peak_intensity,
        "peak_action_call": peak_call,
        "final_intensity": final_intensity,
        "initial_estimated_sensor_source_distance_m": _estimated_distance(
            initial_intensity, sigma_m
        ),
        "peak_estimated_sensor_source_distance_m": _estimated_distance(
            peak_intensity, sigma_m
        ),
        "final_estimated_sensor_source_distance_m": _estimated_distance(
            final_intensity, sigma_m
        ),
        "success_threshold_intensity": SUCCESS_INTENSITY,
        "required_consecutive_calls": required_dwell_calls,
        "longest_consecutive_calls_above_threshold": longest_streak,
        "first_success_action_call": first_success_call,
        "time_to_first_success_s": (
            first_success_call * action_interval_s if first_success_call is not None else None
        ),
        "success": longest_streak >= required_dwell_calls,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "recording_ids",
        nargs="+",
        help="one or more recording IDs, as shown by replay.py --list",
    )
    args = parser.parse_args()

    try:
        episodes = [summarize_recording(recording_id) for recording_id in args.recording_ids]
    except (FileNotFoundError, ValueError, KeyError, TypeError) as error:
        parser.error(str(error))
    success_count = sum(bool(episode["success"]) for episode in episodes)
    successful_times = [
        float(episode["time_to_first_success_s"])
        for episode in episodes
        if episode["time_to_first_success_s"] is not None
    ]
    report: dict[str, object] = {
        "episode_count": len(episodes),
        "success_count": success_count,
        "success_rate": success_count / len(episodes),
        "median_duration_to_first_success_s": (
            statistics.median(successful_times) if successful_times else None
        ),
        "episodes": episodes,
    }
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
