"""DeepSeek Harness MCP bridge for the ESP32-controlled Lobot nematode."""

from __future__ import annotations

import argparse
import json
import logging
import math
import sys
import threading
import time
import uuid
from datetime import datetime, timezone
from pathlib import Path
from typing import Literal

import serial
from mcp.server import MCPServer
from mcp.server.mcpserver.exceptions import ToolError
from pydantic import BaseModel


SERVO_COUNT = 10
SERVO_IDS_HEAD_TO_TAIL = list(range(10, 0, -1))
POSITION_MIN = 0
POSITION_MAX = 1000
POSITION_CENTER = 500
PC_BAUD_RATE = 115200
REMOTE_ACTION_LIMIT_RAD = 0.523598776
POSITION_UNITS_PER_RADIAN = 1000.0 / math.radians(240.0)
HEARTBEAT_INTERVAL_S = 0.5
SERIAL_TIMEOUT_S = 2.0
ESP32_BOOT_WAIT_S = 2.5
RECORDINGS_DIR = Path(__file__).resolve().parent / "recordings"

class HardwareObservation(BaseModel):
    firmware: Literal["agent"]
    servo_feedback_available: bool
    servo_ids_head_to_tail: list[int]
    servo_positions_head_to_tail: list[int] | None
    joint_positions_rad_head_to_tail: list[float] | None
    light_sensor_available: bool
    light_intensity_lux: float | None
    observation_limit: str


class ActionResult(BaseModel):
    action_index: int
    commanded_joint_targets_rad_head_to_tail: list[float]
    observation: HardwareObservation


class StopResult(BaseModel):
    stopped: bool
    message: str


def parse_int_list(value: str, name: str) -> list[int]:
    try:
        items = [int(part.strip()) for part in value.split(",")]
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"{name} must be comma-separated integers") from exc
    if len(items) != SERVO_COUNT:
        raise argparse.ArgumentTypeError(f"{name} must contain exactly {SERVO_COUNT} values")
    return items


def parse_centers(value: str) -> list[int]:
    centers = parse_int_list(value, "--centers")
    if any(not 125 <= center <= 875 for center in centers):
        raise argparse.ArgumentTypeError(
            "every center must be in 125..875 to leave room for the ±30 degree action range"
        )
    return centers


def parse_directions(value: str) -> list[int]:
    directions = parse_int_list(value, "--directions")
    if any(direction not in (-1, 1) for direction in directions):
        raise argparse.ArgumentTypeError("--directions values must be -1 or 1")
    return directions


def joint_angles_to_positions(
    joint_targets_rad_head_to_tail: list[float],
    centers_head_to_tail: list[int],
    directions_head_to_tail: list[int],
) -> list[int]:
    """Convert head-to-tail radians to servo positions in ascending ID order (ID1..ID10)."""
    if len(joint_targets_rad_head_to_tail) != SERVO_COUNT:
        raise ValueError(f"exactly {SERVO_COUNT} joint targets are required")
    if len(centers_head_to_tail) != SERVO_COUNT or len(directions_head_to_tail) != SERVO_COUNT:
        raise ValueError("centers and directions must each contain ten values")

    positions_head_to_tail: list[int] = []
    for index, angle in enumerate(joint_targets_rad_head_to_tail):
        if isinstance(angle, bool) or not isinstance(angle, (int, float)):
            raise ValueError(f"joint target {index + 1} must be a number")
        angle = float(angle)
        if not math.isfinite(angle):
            raise ValueError(f"joint target {index + 1} must be finite")
        if not -REMOTE_ACTION_LIMIT_RAD <= angle <= REMOTE_ACTION_LIMIT_RAD:
            raise ValueError(
                f"joint target {index + 1} is outside "
                f"[-{REMOTE_ACTION_LIMIT_RAD}, +{REMOTE_ACTION_LIMIT_RAD}] radians"
            )
        center = centers_head_to_tail[index]
        direction = directions_head_to_tail[index]
        target = round(center + direction * angle * POSITION_UNITS_PER_RADIAN)
        if not POSITION_MIN <= target <= POSITION_MAX:
            raise ValueError(f"joint target {index + 1} maps outside the servo range")
        positions_head_to_tail.append(target)

    return list(reversed(positions_head_to_tail))


def positions_to_joint_angles(
    positions_head_to_tail: list[int],
    centers_head_to_tail: list[int],
    directions_head_to_tail: list[int],
) -> list[float]:
    result: list[float] = []
    for position, center, direction in zip(
        positions_head_to_tail,
        centers_head_to_tail,
        directions_head_to_tail,
        strict=True,
    ):
        angle = (position - center) / direction / POSITION_UNITS_PER_RADIAN
        result.append(float(angle))
    return result


class HardwareBridge:
    """Owns the ESP32 serial port and translates MCP calls to line-protocol commands."""

    def __init__(
        self,
        port_name: str,
        centers_head_to_tail: list[int],
        directions_head_to_tail: list[int],
    ) -> None:
        self.port_name = port_name
        self.centers_head_to_tail = centers_head_to_tail
        self.directions_head_to_tail = directions_head_to_tail
        self._serial: serial.Serial | None = None
        self._io_lock = threading.RLock()
        self._record_lock = threading.Lock()
        self._heartbeat_stop = threading.Event()
        self._heartbeat_thread: threading.Thread | None = None
        self._action_count = 0
        self._recording_id = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ") + (
            f"-{uuid.uuid4().hex[:8]}"
        )
        self._event_index = 0
        self._record_file = None
        RECORDINGS_DIR.mkdir(parents=True, exist_ok=True)
        self._record_file = (RECORDINGS_DIR / f"{self._recording_id}.jsonl").open(
            "w", encoding="utf-8", newline="\n"
        )
        self._record_start_monotonic = time.monotonic()
        self._write_record({
            "record_type": "session",
            "recording_id": self._recording_id,
            "created_at_utc": datetime.now(timezone.utc).isoformat(),
            "port": self.port_name,
            "firmware": "esp32_agent",
            "servo_ids_head_to_tail": SERVO_IDS_HEAD_TO_TAIL,
            "centers_head_to_tail": self.centers_head_to_tail,
            "directions_head_to_tail": self.directions_head_to_tail,
            "pc_baud_rate": PC_BAUD_RATE,
        })

    @property
    def recording_path(self) -> Path:
        return RECORDINGS_DIR / f"{self._recording_id}.jsonl"

    def _write_record(self, event: dict[str, object]) -> None:
        with self._record_lock:
            if self._record_file is None:
                return
            self._event_index += 1
            event["event_index"] = self._event_index
            event["elapsed_s"] = round(time.monotonic() - self._record_start_monotonic, 6)
            event["timestamp_utc"] = datetime.now(timezone.utc).isoformat()
            try:
                self._record_file.write(json.dumps(event, separators=(",", ":"), allow_nan=False) + "\n")
                self._record_file.flush()
            except (OSError, TypeError, ValueError) as exc:
                logging.error("Could not write hardware recording %s: %s", self.recording_path, exc)

    def _config_command(self) -> str:
        fields = [str(value) for value in reversed(self.centers_head_to_tail)]
        return "CONFIG," + ",".join(fields)

    def _request_locked(self, command: str) -> list[str]:
        if self._serial is None or not self._serial.is_open:
            raise ToolError("ESP32 serial port is not open")
        try:
            self._serial.write((command + "\n").encode("ascii"))
            self._serial.flush()
            response = self._serial.readline()
        except (OSError, serial.SerialException) as exc:
            raise ToolError(f"Serial communication with {self.port_name} failed: {exc}") from exc
        if not response:
            raise ToolError(f"Timed out waiting for ESP32 response to {command.split(',')[0]}")
        try:
            fields = response.decode("ascii").strip().split(",")
        except UnicodeDecodeError as exc:
            raise ToolError("ESP32 returned a non-ASCII response") from exc
        if not fields or fields[0] == "ERR":
            detail = fields[1] if len(fields) > 1 else "unknown firmware error"
            raise ToolError(f"ESP32 rejected {command.split(',')[0]}: {detail}")
        return fields

    def _connect_locked(self) -> None:
        if self._serial is not None and self._serial.is_open:
            return

        port: serial.Serial | None = None
        try:
            port = serial.Serial(
                port=None,
                baudrate=PC_BAUD_RATE,
                timeout=SERIAL_TIMEOUT_S,
                write_timeout=SERIAL_TIMEOUT_S,
                dsrdtr=False,
            )
            # Set both modem-control lines before opening the port. ESP32 dev boards
            # often wire DTR/RTS to auto-reset; leaving RTS asserted can hold the chip
            # in reset and make the INFO handshake time out.
            port.dtr = False
            port.rts = False
            port.port = self.port_name
            port.open()
            time.sleep(ESP32_BOOT_WAIT_S)
            port.reset_input_buffer()
            self._serial = port

            try:
                info = self._request_locked("INFO")
            except ToolError as exc:
                raise ToolError(
                    f"Could not identify ESP32 agent firmware on {self.port_name}: {exc}. "
                    "Upload PlatformIO environment esp32_agent, then reconnect."
                ) from exc
            if info != ["READY", "AGENT", "1"]:
                raise ToolError(
                    "The selected firmware is not the agent build. "
                    "Upload PlatformIO environment esp32_agent and reconnect."
                )
            self._expect_ok_locked(self._config_command(), "CONFIG")
            self._expect_ok_locked("STOP", "STOP")
            self._serial.write(b"PING\n")
            self._serial.flush()
            self._heartbeat_stop.clear()
            self._heartbeat_thread = threading.Thread(
                target=self._heartbeat_loop,
                name="esp32-heartbeat",
                daemon=True,
            )
            self._heartbeat_thread.start()
        except Exception:
            self._serial = None
            if port is not None and port.is_open:
                port.close()
            raise

    def _expect_ok_locked(self, command: str, expected: str) -> None:
        response = self._request_locked(command)
        if len(response) < 2 or response[0] != "OK" or response[1] != expected:
            raise ToolError(f"Unexpected ESP32 response to {command}: {','.join(response)}")

    def _ensure_connected(self) -> None:
        with self._io_lock:
            try:
                self._connect_locked()
            except ToolError:
                raise
            except (OSError, serial.SerialException) as exc:
                raise ToolError(f"Could not open {self.port_name}: {exc}") from exc

    def _heartbeat_loop(self) -> None:
        while not self._heartbeat_stop.wait(HEARTBEAT_INTERVAL_S):
            with self._io_lock:
                if self._serial is None or not self._serial.is_open:
                    continue
                try:
                    self._serial.write(b"PING\n")
                    self._serial.flush()
                except (OSError, serial.SerialException) as exc:
                    logging.error("ESP32 heartbeat failed: %s", exc)
                    return

    def observe(self, *, record: bool = True) -> HardwareObservation:
        self._ensure_connected()
        with self._io_lock:
            response = self._request_locked("OBS")
            if len(response) < 2 or response[0] != "OBS":
                raise ToolError(f"Unexpected ESP32 observation response: {','.join(response)}")
            feedback_available = response[1] == "1"
            if response[1] not in ("0", "1"):
                raise ToolError("ESP32 observation has an invalid feedback flag")

            positions: list[int] | None = None
            joint_angles: list[float] | None = None
            field_index = 2
            if feedback_available:
                if len(response) < 2 + SERVO_COUNT + 1:
                    raise ToolError("ESP32 observation returned the wrong number of servo positions")
                try:
                    positions_by_id = [int(value) for value in response[2 : 2 + SERVO_COUNT]]
                except ValueError as exc:
                    raise ToolError("ESP32 observation contains an invalid servo position") from exc
                if any(not POSITION_MIN <= value <= POSITION_MAX for value in positions_by_id):
                    raise ToolError("ESP32 observation contains an out-of-range servo position")
                positions = list(reversed(positions_by_id))
                joint_angles = positions_to_joint_angles(
                    positions,
                    self.centers_head_to_tail,
                    self.directions_head_to_tail,
                )
                field_index += SERVO_COUNT

            if len(response) <= field_index or response[field_index] not in ("0", "1"):
                raise ToolError("ESP32 observation has an invalid light-sensor flag")
            light_available = response[field_index] == "1"
            field_index += 1
            light_intensity_lux: float | None = None
            if light_available:
                if len(response) != field_index + 1:
                    raise ToolError("ESP32 observation has an invalid light-sensor reading")
                try:
                    light_intensity_lux = float(response[field_index])
                except ValueError as exc:
                    raise ToolError("ESP32 observation contains an invalid lux value") from exc
                if not math.isfinite(light_intensity_lux) or light_intensity_lux < 0:
                    raise ToolError("ESP32 observation contains an out-of-range lux value")
            elif len(response) != field_index:
                raise ToolError("ESP32 observation has unexpected fields after the light-sensor flag")

            observation = HardwareObservation(
                firmware="agent",
                servo_feedback_available=feedback_available,
                servo_ids_head_to_tail=SERVO_IDS_HEAD_TO_TAIL,
                servo_positions_head_to_tail=positions,
                joint_positions_rad_head_to_tail=joint_angles,
                light_sensor_available=light_available,
                light_intensity_lux=light_intensity_lux,
                observation_limit=(
                    "BH1750 illuminance and servo position feedback only; no body pose, displacement, heading, "
                    "ground contact, or obstacle sensing is available."
                ),
            )
            if record:
                self._write_record({
                    "record_type": "observe",
                    "observation": observation.model_dump(mode="json"),
                })
            return observation

    def act(self, joint_targets_rad_head_to_tail: list[float]) -> ActionResult:
        try:
            positions_by_id = joint_angles_to_positions(
                joint_targets_rad_head_to_tail,
                self.centers_head_to_tail,
                self.directions_head_to_tail,
            )
        except (TypeError, ValueError) as exc:
            raise ToolError(str(exc)) from exc

        self._ensure_connected()
        with self._io_lock:
            command = "ACT," + ",".join(str(value) for value in positions_by_id)
            self._expect_ok_locked(command, "ACT")
            self._action_count += 1
            action_index = self._action_count
            observation = self.observe(record=False)
            result = ActionResult(
                action_index=action_index,
                commanded_joint_targets_rad_head_to_tail=[float(value) for value in joint_targets_rad_head_to_tail],
                observation=observation,
            )
            self._write_record({
                "record_type": "act",
                "action_index": action_index,
                "joint_targets_rad_head_to_tail": result.commanded_joint_targets_rad_head_to_tail,
                "servo_positions_by_id_ascending": positions_by_id,
                "observation": observation.model_dump(mode="json"),
            })
            return result

    def stop(self) -> StopResult:
        self._ensure_connected()
        with self._io_lock:
            self._expect_ok_locked("STOP", "STOP")
        self._write_record({"record_type": "stop", "source": "tool"})
        return StopResult(stopped=True, message="Servos are returning to their configured neutral positions.")

    def close(self) -> None:
        self._heartbeat_stop.set()
        heartbeat = self._heartbeat_thread
        if heartbeat is not None and heartbeat.is_alive():
            heartbeat.join(timeout=1.0)
        with self._io_lock:
            if self._serial is not None:
                if self._serial.is_open:
                    try:
                        self._expect_ok_locked("STOP", "STOP")
                        self._write_record({"record_type": "stop", "source": "server_shutdown"})
                    except Exception as exc:  # Shutdown still must release COM even if hardware is gone.
                        logging.warning("Could not send neutral command during shutdown: %s", exc)
                    self._serial.close()
                self._serial = None
        with self._record_lock:
            if self._record_file is not None:
                self._record_file.close()
                self._record_file = None


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="COM3", help="ESP32 USB serial port (default: COM3)")
    parser.add_argument(
        "--centers",
        type=parse_centers,
        default=[POSITION_CENTER] * SERVO_COUNT,
        help="ten neutral positions in head-to-tail order (default: all 500)",
    )
    parser.add_argument(
        "--directions",
        type=parse_directions,
        default=[1] * SERVO_COUNT,
        help="ten joint polarity signs in head-to-tail order (default: all 1)",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="print a sample head-to-tail-to-ID conversion without opening the serial port",
    )
    return parser


def main() -> int:
    parser = build_parser()
    args = parser.parse_args()
    if args.dry_run:
        sample_angles = [0.1 * math.sin(index * math.pi / 5) for index in range(SERVO_COUNT)]
        positions_by_id = joint_angles_to_positions(sample_angles, args.centers, args.directions)
        print("MCP joint order: head-to-tail IDs 10..1")
        print("ESP32 command: ACT," + ",".join(str(value) for value in positions_by_id))
        return 0

    logging.basicConfig(stream=sys.stderr, level=logging.INFO, format="%(levelname)s: %(message)s")
    bridge = HardwareBridge(args.port, args.centers, args.directions)
    logging.info("Recording hardware session to %s", bridge.recording_path)
    mcp = MCPServer(
        "nematode-hardware",
        instructions=(
            "Control the physical ten-segment nematode through its ESP32 and Lobot controller. "
            "This server requires the ESP32 agent firmware, not the autonomous sine-gait firmware. "
            "The agent firmware starts centered and accepts act commands while the PC heartbeat is live. "
            "Call observe to read servo positions and BH1750 illuminance in lux; act takes exactly ten head-to-tail joint targets "
            "in radians, bounded to ±0.523598776. Call stop to return to neutral. "
            "Observations include scalar light intensity in lux and servo position feedback. There are no sensors for body pose, "
            "displacement, heading, traction, ground contacts, obstacles, or falls; do not infer "
            "locomotion progress from servo angles. Use small targets and ask the human operator "
            "to confirm that the robot is supported and the motion is safe."
        ),
    )

    @mcp.tool()
    def observe() -> HardwareObservation:
        """Read measured servo positions and BH1750 illuminance; no whole-body motion is measured."""
        return bridge.observe()

    @mcp.tool()
    def act(joint_targets_rad: list[float]) -> ActionResult:
        """Command ten head-to-tail joint targets in radians for one 50 ms move."""
        return bridge.act(joint_targets_rad)

    @mcp.tool()
    def stop() -> StopResult:
        """Return all servos to their configured neutral positions."""
        return bridge.stop()

    try:
        mcp.run()
    finally:
        bridge.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
