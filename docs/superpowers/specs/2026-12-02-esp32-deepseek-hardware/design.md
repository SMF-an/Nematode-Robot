# ESP32 and DeepSeek Harness Hardware Experiment Design

## Architecture

```mermaid
flowchart LR
  DSH[DeepSeek Harness] <-- stdio MCP --> MCP[PC Python hardware MCP server]
  MCP <-- "USB serial, newline protocol" --> ESP[ESP32]
  ESP <-- "Serial2, 9600 baud, Lobot protocol" --> LSC[Lobot servo controller]
  LSC <--> Servos[Servos ID 3-12]
```

The project builds two independent ESP32 firmware images. `src/main.cpp` is the autonomous sine gait image; `src/agent_main.cpp` is the agent-only image that starts centered and waits for PC commands. PlatformIO environments `esp32_gait` and `esp32_agent` use source filters so each build contains exactly one `setup()` / `loop()` entry point. The Python MCP server runs locally as a DeepSeek Harness stdio child process and serializes access to the ESP32 COM port. Agent commands use USB serial at 115200 baud; servo commands use ESP32 `Serial2` on GPIO17 TX / GPIO16 RX at 9600 baud. The controller USB must not also be connected to the PC; the ESP32 is the bridge to the controller.

The MCP action array stays compatible with MuJoCo: ten joint angles in radians, ordered head to tail, bounded to ±0.523598776 rad. ID3 is tail and ID12 is head, so the host maps head-to-tail actions onto IDs 12 down to 3. Each joint has configurable center and polarity. Position conversion follows the controller manual's 0–1000 = 0–240° mapping.

## ESP32 to PC line protocol

Each command is one ASCII line terminated by `\n`. Firmware rejects unknown commands, incomplete fields, out-of-range positions, and lines larger than its fixed receive buffer.

| PC command | Firmware behavior | Response |
| --- | --- | --- |
| `INFO` | Identify the uploaded image as the agent firmware | `READY,AGENT,1` |
| `CONFIG,c3,...,c12` | Set neutral positions for IDs 3–12 | `OK,CONFIG` or `ERR,...` |
| `ACT,p3,...,p12` | After a fresh heartbeat, send one synchronized 10-servo Lobot move with a 50 ms duration | `OK,ACT` or `ERR,...` |
| `OBS` | Query Lobot position feedback for IDs 3–12 | `OBS,1,p3,...,p12` when available; `OBS,0` on timeout |
| `PING` | Refresh the agent firmware watchdog; no response to avoid unsolicited lines | None |
| `STOP` | Move all servos to configured neutral positions over 500 ms | `OK,STOP` |

`CONFIG` and `ACT` values use ascending physical IDs (ID3 through ID12). The host accepts centers and directions in head-to-tail order and reverses centers while serializing to the board. It translates between the MCP's head-to-tail radians and servo positions. MCP calls and background heartbeat writes share one serial lock; heartbeat lines never produce replies, so they cannot be mistaken for tool responses. Firmware sends responses only for request lines. The agent image never runs the sine gait and has no runtime mode-selection command.

## PC MCP service

Add `Nematode-Robot/real_robot/hardware_agent_server.py` using the same `MCPServer` pattern as the MuJoCo agent server. It exposes:

- `observe()`: return firmware identity, feedback availability, raw servo positions, and converted head-to-tail angles. It never invents body pose or locomotion progress.
- `act(joint_targets_rad)`: validate ten finite values in the simulator's ±30° range, convert with per-servo center/polarity, send a 50 ms move, and return a fresh servo readback when available.
- `stop()`: return servos to neutral over 500 ms.

The process accepts `--port` (default COM3), ten `--centers`, and ten `--directions` values, all specified head to tail. It opens the port lazily on the first tool call, waits for an ESP32 reset/boot caused by opening the USB serial port, verifies `READY,AGENT,1`, configures neutral centers, and begins a 500 ms heartbeat. Lazy opening avoids opening the port during Harness MCP capability discovery. Shutdown sends `STOP` before closing the port. A failed handshake closes the port and returns a clear MCP tool error rather than exposing a false observation.

## Safety and failure behavior

- The gait image runs the autonomous sine wave. The agent image starts centered and accepts agent actions only after PC heartbeat; the images are selected at build/upload time.
- Agent `ACT` commands are accepted only after heartbeat and only within positions 0–1000; the PC additionally enforces the MuJoCo ±30° action limit.
- If heartbeat is missing for 3 seconds, the agent firmware moves to neutral over 500 ms and rejects new actions until another heartbeat arrives.
- MCP `stop`, MCP service shutdown, and the agent watchdog all use the same neutral transition.
- `observe` reports `feedback_available=false` if the controller does not answer its documented position-read request. In this state it returns no fake measured angles; the service explains that feedback is unavailable.
- USB serial is exclusive. Close PlatformIO Serial Monitor and any other COM3 client before starting Harness. Close Harness before uploading firmware.
- Power the servo controller from its separately rated supply; share ground between ESP32 and controller. Do not power the ten servos from the ESP32 5 V pin.
- The agent prompt states that the tool only exposes servo feedback. It cannot assess forward movement, heading, traction, obstacles, or falls without additional sensors.

## Files and responsibilities

- `Nematode-ESP32/src/main.cpp`: autonomous sine gait firmware.
- `Nematode-ESP32/src/agent_main.cpp`: agent bridge firmware, USB line parser, watchdog, and feedback query handling.
- `Nematode-ESP32/include/lobot_servo_protocol.h`: shared Lobot move and position-read packet implementation.
- `Nematode-ESP32/platformio.ini`: separate source-filtered build/upload environments.
- `Nematode-Robot/real_robot/hardware_agent_server.py`: serial transport, conversion/validation, MCP tools, heartbeat lifecycle.
- `Nematode-Robot/real_robot/README.md`: wiring, firmware selection, Harness MCP setup, calibration and first-run checklist.
- `Nematode-Robot/real_robot/requirements.txt`: Python dependencies for the MCP server.

## Validation strategy

- Review the serial command/response parser on both ends for bounded buffers, line framing, agent-image handshake, heartbeat guards, and numeric validation.
- Verify MCP conversion order with ID3 tail / ID12 head and with reversed polarity examples.
- Use a host-only dry-run option to inspect positions/frames without opening COM3.
- Hardware checkout is staged: upload and verify center/low-amplitude gait while lifted; close COM clients, upload the agent image, then verify its handshake, readback, one small target action, stop, and watchdog fallback. Increase amplitude only after verifying direction and horn clearance.
- No physical run is performed automatically by software changes; operator powers and observes the robot during hardware checkout.

## DeepSeek Harness registration

Document a local stdio MCP client entry named `nematode_hardware` using `uv run --project D:\code\python\C.elegans python D:\code\python\C.elegans\Nematode-Robot\real_robot\hardware_agent_server.py --port COM3`. The current official client accepts one `@deepseek-ai/dsh-mcp-client` entry per local stdio server; a concise example is in the README and links to the official [MCP client configuration](https://github.com/deepseek-ai/deepseek-harness/blob/master/packages/mcp/mcp-client/README.md).
