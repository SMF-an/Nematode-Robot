"""List and replay locally recorded LLM-controlled nematode episodes."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import imageio.v2 as imageio
import mujoco

from agent_server import NematodeSimulation, RECORDING_ID_PATTERN
from build_model import HERE


DEFAULT_VIDEO_WIDTH = 1280
DEFAULT_VIDEO_HEIGHT = 720
DEFAULT_VIDEO_FPS = 30


def _update_replay_camera(
    simulation: NematodeSimulation,
    camera: mujoco.MjvCamera,
    data: mujoco.MjData,
) -> None:
    """Frame the robot and, for phototaxis, its randomized food source."""
    robot_position = data.subtree_com[simulation._root_body_id]
    camera.lookat[:] = robot_position
    camera.azimuth = 135
    camera.elevation = -25
    camera.distance = 1.25

    if simulation.task_name != "phototaxis" or simulation._food_source_world_xy is None:
        return

    source_x, source_y = simulation._food_source_world_xy
    source_position = (source_x, source_y, 0.035)
    camera.lookat[:] = (
        (robot_position[0] + source_position[0]) * 0.5,
        (robot_position[1] + source_position[1]) * 0.5,
        (robot_position[2] + source_position[2]) * 0.5,
    )
    separation = ((robot_position[0] - source_x) ** 2 + (robot_position[1] - source_y) ** 2) ** 0.5
    camera.elevation = -40
    camera.distance = max(2.5, separation * 2.0)


def _export_video(
    simulation: NematodeSimulation,
    recording_id: str,
    output_path: Path,
    width: int,
    height: int,
    fps: int,
) -> None:
    output_path.parent.mkdir(parents=True, exist_ok=True)
    renderer = mujoco.Renderer(simulation.model, height=height, width=width)
    camera = mujoco.MjvCamera()
    mujoco.mjv_defaultCamera(camera)
    camera.type = mujoco.mjtCamera.mjCAMERA_FREE
    frame_period_s = 1.0 / fps
    next_frame_time_s = frame_period_s
    writer = None

    def append_frame(model: mujoco.MjModel, data: mujoco.MjData) -> None:
        nonlocal next_frame_time_s, writer
        if writer is None:
            writer = imageio.get_writer(
                output_path,
                format="FFMPEG",
                mode="I",
                fps=fps,
                codec="libx264",
                quality=8,
                pixelformat="yuv420p",
                macro_block_size=None,
            )
            _update_replay_camera(simulation, camera, data)
            renderer.update_scene(data, camera=camera)
            writer.append_data(renderer.render())
            return
        if data.time + model.opt.timestep * 0.5 < next_frame_time_s:
            return
        _update_replay_camera(simulation, camera, data)
        renderer.update_scene(data, camera=camera)
        writer.append_data(renderer.render())
        next_frame_time_s += frame_period_s

    try:
        simulation.replay_recording(
            recording_id,
            realtime=False,
            frame_callback=append_frame,
        )
    finally:
        if writer is not None:
            writer.close()
        renderer.close()


def _recording_task(recording_id: str) -> str:
    if not RECORDING_ID_PATTERN.fullmatch(recording_id):
        raise ValueError("Invalid recording ID")
    path = HERE / "recordings" / f"{recording_id}.jsonl"
    with path.open("r", encoding="utf-8") as recording_file:
        header = json.loads(next(recording_file))
    task_name = str(header.get("task", "forward"))
    if task_name not in ("forward", "phototaxis"):
        raise ValueError(f"Unsupported recording task: {task_name}")
    return task_name


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording_id", nargs="?", help="episode ID shown by --list")
    parser.add_argument("--list", action="store_true", help="list saved episodes and exit")
    parser.add_argument(
        "--headless",
        action="store_true",
        help="replay without opening the MuJoCo viewer",
    )
    parser.add_argument(
        "--fast",
        action="store_true",
        help="do not wait 50 ms between recorded actions",
    )
    parser.add_argument(
        "--once",
        action="store_true",
        help="play the recording once instead of looping",
    )
    parser.add_argument(
        "--video",
        nargs="?",
        const="",
        metavar="PATH",
        help="export one replay pass as MP4 (default: recordings/<recording_id>.mp4)",
    )
    parser.add_argument(
        "--width",
        type=int,
        default=DEFAULT_VIDEO_WIDTH,
        help=f"video width in pixels (default: {DEFAULT_VIDEO_WIDTH})",
    )
    parser.add_argument(
        "--height",
        type=int,
        default=DEFAULT_VIDEO_HEIGHT,
        help=f"video height in pixels (default: {DEFAULT_VIDEO_HEIGHT})",
    )
    parser.add_argument(
        "--fps",
        type=int,
        default=DEFAULT_VIDEO_FPS,
        help=f"video frame rate (default: {DEFAULT_VIDEO_FPS})",
    )
    args = parser.parse_args()

    if args.list:
        print(
            json.dumps(
                [item.model_dump(mode="json") for item in NematodeSimulation.list_recordings()],
                ensure_ascii=False,
                indent=2,
            )
        )
        return
    if not args.recording_id:
        parser.error("provide a recording_id or use --list")
    if args.width <= 0 or args.height <= 0 or args.fps <= 0:
        parser.error("--width, --height, and --fps must all be positive")
    if args.width % 2 or args.height % 2:
        parser.error("--width and --height must be even for MP4 video encoding")

    try:
        task_name = _recording_task(args.recording_id)
    except (OSError, StopIteration, json.JSONDecodeError, ValueError) as error:
        parser.error(str(error))
    simulation = NematodeSimulation(record_on_start=False, task_name=task_name)
    try:
        if args.video is not None:
            output_path = (
                Path(args.video)
                if args.video
                else HERE / "recordings" / f"{args.recording_id}.mp4"
            )
            if output_path.suffix.lower() != ".mp4":
                parser.error("video output path must use the .mp4 extension")
            _export_video(
                simulation,
                args.recording_id,
                output_path,
                args.width,
                args.height,
                args.fps,
            )
            print(f"Saved replay video: {output_path.resolve()}")
        else:
            if not args.headless:
                simulation.attach_viewer()
            frame_callback = None
            if task_name == "phototaxis" and not args.headless:
                # replay_recording invokes callbacks while holding the viewer lock;
                # the next viewer.sync() applies these camera updates.
                frame_callback = lambda _model, data: _update_replay_camera(
                    simulation, simulation._viewer.cam, data
                )
            iteration = 0
            while True:
                result = simulation.replay_recording(
                    args.recording_id,
                    realtime=not args.fast,
                    frame_callback=frame_callback,
                )
                if args.once:
                    print(result.model_dump_json(indent=2))
                    break
                iteration += 1
                print(
                    f"Loop {iteration}: replayed {result.actions_replayed} actions; "
                    f"forward progress {result.final_observation.forward_progress_m:.3f} m"
                )
                if not args.headless and not simulation.viewer_is_running():
                    break
    finally:
        simulation.close()


if __name__ == "__main__":
    main()
