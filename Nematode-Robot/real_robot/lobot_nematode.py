"""Stream a traveling-yaw nematode gait to a Lobot/LSC servo controller."""

from __future__ import annotations

import argparse
import math
import sys
import time
from dataclasses import dataclass

try:
    import serial
    from serial.tools import list_ports
except ImportError as exc:  # pragma: no cover - exercised on user machine
    raise SystemExit(
        "pyserial is required. Install it with: "
        "python -m pip install -r Nematode-Robot/real_robot/requirements.txt"
    ) from exc


SERVO_COUNT = 10
POSITION_MIN = 0
POSITION_MAX = 1000
POSITION_CENTER = 500
BAUD_RATE = 9600


@dataclass(frozen=True)
class Config:
    servo_ids: list[int]
    centers: list[int]
    directions: list[int]
    amplitude_deg: float
    frequency_hz: float
    phase_lag_deg: float
    update_ms: int


def parse_int_list(value: str, name: str, *, expected: int) -> list[int]:
    try:
        result = [int(part.strip()) for part in value.split(",")]
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"{name} must be comma-separated integers") from exc
    if len(result) != expected:
        raise argparse.ArgumentTypeError(f"{name} must contain exactly {expected} values")
    return result


def parse_ids(value: str) -> list[int]:
    ids = parse_int_list(value, "--ids", expected=SERVO_COUNT)
    if len(set(ids)) != SERVO_COUNT or any(not 0 <= servo_id <= 31 for servo_id in ids):
        raise argparse.ArgumentTypeError("servo IDs must be unique values from 0 to 31")
    return ids


def parse_centers(value: str) -> list[int]:
    centers = parse_int_list(value, "--centers", expected=SERVO_COUNT)
    if any(not POSITION_MIN <= center <= POSITION_MAX for center in centers):
        raise argparse.ArgumentTypeError("all center positions must be in the range 0..1000")
    return centers


def parse_directions(value: str) -> list[int]:
    directions = parse_int_list(value, "--directions", expected=SERVO_COUNT)
    if any(direction not in (-1, 1) for direction in directions):
        raise argparse.ArgumentTypeError("directions must contain only -1 or 1")
    return directions


def list_serial_ports() -> list[tuple[str, str]]:
    return [(port.device, port.description or "") for port in list_ports.comports()]


def choose_port(requested: str) -> str:
    ports = list_serial_ports()
    if requested.lower() != "auto":
        if requested.upper() not in {device.upper() for device, _ in ports}:
            available = ", ".join(device for device, _ in ports) or "none"
            raise ValueError(f"{requested} is not currently available; detected ports: {available}")
        return requested

    if len(ports) == 1:
        return ports[0][0]
    if not ports:
        raise ValueError("No serial ports found. Connect the controller USB cable and check its driver.")

    port_lines = "\n".join(f"  {device}: {description}" for device, description in ports)
    raise ValueError(
        "More than one serial port is available. Select the controller port with --port.\n"
        f"Detected ports:\n{port_lines}\n"
        "To identify it, unplug the controller USB cable, run --list-ports, reconnect it, "
        "and compare the list."
    )


def make_move_frame(servo_ids: list[int], positions: list[int], move_ms: int) -> bytes:
    """Build CMD_SERVO_MOVE (0x03), with little-endian time and positions."""
    if len(servo_ids) != len(positions) or not 1 <= len(servo_ids) <= 32:
        raise ValueError("the frame needs 1..32 servo IDs and one position per ID")
    if not 1 <= move_ms <= 65535:
        raise ValueError("move time must be in the range 1..65535 ms")
    if any(not 0 <= servo_id <= 31 for servo_id in servo_ids):
        raise ValueError("Lobot servo IDs must be in the range 0..31")
    if any(not POSITION_MIN <= position <= POSITION_MAX for position in positions):
        raise ValueError("servo positions must be in the range 0..1000")

    frame = bytearray((0x55, 0x55, len(servo_ids) * 3 + 5, 0x03, len(servo_ids)))
    frame.extend((move_ms & 0xFF, (move_ms >> 8) & 0xFF))
    for servo_id, position in zip(servo_ids, positions):
        frame.extend((servo_id, position & 0xFF, (position >> 8) & 0xFF))
    return bytes(frame)


def degree_to_position(center: int, direction: int, angle_deg: float) -> int:
    # The supplied controller manual maps 0..1000 to 0..240 degrees.
    position = round(center + direction * angle_deg * (1000.0 / 240.0))
    return max(POSITION_MIN, min(POSITION_MAX, position))


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="auto", help="serial port, such as COM3; default auto-selects only if unambiguous")
    parser.add_argument("--list-ports", action="store_true", help="list detected serial ports and exit")
    parser.add_argument("--ids", type=parse_ids, default=list(range(1, SERVO_COUNT + 1)), help="10 servo IDs in tail-to-head order")
    parser.add_argument("--centers", type=parse_centers, default=[POSITION_CENTER] * SERVO_COUNT, help="10 neutral positions, each 0..1000")
    parser.add_argument("--directions", type=parse_directions, default=[1] * SERVO_COUNT, help="10 rotation signs (+1/-1), tail-to-head")
    parser.add_argument("--amplitude-deg", type=float, default=10.0, help="joint amplitude in degrees (default: 10)")
    parser.add_argument("--frequency", type=float, default=0.5, help="wave frequency in Hz (default: 0.5)")
    parser.add_argument("--phase-lag-deg", type=float, default=35.0, help="phase lag between adjacent joints")
    parser.add_argument("--update-ms", type=int, default=50, help="command update interval in milliseconds")
    parser.add_argument("--dry-run", action="store_true", help="print a sample frame without opening the port")
    return parser


def validate_config(args: argparse.Namespace, parser: argparse.ArgumentParser) -> Config:
    if not math.isfinite(args.amplitude_deg) or not 0 < args.amplitude_deg <= 120:
        parser.error("--amplitude-deg must be greater than 0 and at most 120")
    if not math.isfinite(args.frequency) or not 0 < args.frequency <= 5:
        parser.error("--frequency must be greater than 0 and at most 5 Hz")
    if not math.isfinite(args.phase_lag_deg) or not 0 <= args.phase_lag_deg <= 180:
        parser.error("--phase-lag-deg must be between 0 and 180")
    if not 40 <= args.update_ms <= 1000:
        parser.error("--update-ms must be between 40 and 1000")
    if any(center - args.amplitude_deg * 1000 / 240 < 0 or center + args.amplitude_deg * 1000 / 240 > 1000 for center in args.centers):
        parser.error("amplitude and center positions would exceed the controller's 0..1000 position range")
    return Config(
        servo_ids=args.ids,
        centers=args.centers,
        directions=args.directions,
        amplitude_deg=args.amplitude_deg,
        frequency_hz=args.frequency,
        phase_lag_deg=args.phase_lag_deg,
        update_ms=args.update_ms,
    )


def run_gait(port_name: str, config: Config) -> None:
    print(f"Opening {port_name} at {BAUD_RATE} baud. Press Ctrl+C to stop and return to centers.")
    print("Servo order is tail-to-head; confirm IDs and direction signs before running under load.")

    with serial.Serial(port_name, BAUD_RATE, timeout=0.1, write_timeout=1) as port:
        neutral = config.centers
        port.write(make_move_frame(config.servo_ids, neutral, 500))
        time.sleep(0.6)

        started = time.monotonic()
        deadline = started
        try:
            while True:
                now = time.monotonic()
                elapsed = now - started
                positions = [
                    degree_to_position(
                        config.centers[index],
                        config.directions[index],
                        config.amplitude_deg
                        * math.sin(
                            2.0 * math.pi * config.frequency_hz * elapsed
                            - index * math.radians(config.phase_lag_deg)
                        ),
                    )
                    for index in range(SERVO_COUNT)
                ]
                port.write(make_move_frame(config.servo_ids, positions, config.update_ms))
                deadline += config.update_ms / 1000.0
                time.sleep(max(0.0, deadline - time.monotonic()))
        except KeyboardInterrupt:
            print("\nStopping gait; commanding neutral positions.")
            port.write(make_move_frame(config.servo_ids, neutral, 500))
            time.sleep(0.55)


def main() -> int:
    parser = build_parser()
    args = parser.parse_args()

    if args.list_ports:
        ports = list_serial_ports()
        if not ports:
            print("No serial ports found.")
            print("Check Windows Device Manager > Ports (COM & LPT).")
            print("If the controller appears as an unknown USB/CH341 device, install the CH341 driver from its package.")
            print("Use a USB data cable, connect to the controller's USB socket, and power the controller separately.")
            print("Then unplug/reconnect the USB cable and run --list-ports again.")
        else:
            for device, description in ports:
                print(f"{device}: {description}")
        return 0

    config = validate_config(args, parser)
    if args.dry_run:
        positions = [
            degree_to_position(center, direction, config.amplitude_deg)
            for center, direction in zip(config.centers, config.directions)
        ]
        print(f"IDs: {config.servo_ids}")
        print(f"Sample positive-wave positions: {positions}")
        print(f"Sample frame: {make_move_frame(config.servo_ids, positions, config.update_ms).hex(' ')}")
        return 0

    try:
        port_name = choose_port(args.port)
        run_gait(port_name, config)
    except (OSError, serial.SerialException, ValueError) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
