# ESP32 and DeepSeek Harness Hardware Experiment Requirements

## Problem and scope

Connect the existing ESP32 and Lobot servo controller to a local DeepSeek Harness MCP session. Provide two independent ESP32 firmware images: one for autonomous traveling sine-wave gait, and one for PC-driven joint commands similar to the MuJoCo `observe` / `act` workflow. The operator selects and flashes one image before each experiment; the firmware does not switch between these functions at runtime.

The robot has ten bus servos with IDs 3–12. ID3 is at the tail and ID12 is at the head. The Lobot controller provides servo-position readback, but the robot has no sensors for body pose, displacement, velocity, ground contact, or obstacles.

## User stories

- As an operator, I can compile and flash the autonomous sine firmware without starting the PC harness.
- As an experimenter, I can compile and flash the separate agent firmware, then start a local DeepSeek Harness session that commands the robot through the ESP32 and reads back servo positions.
- As an operator, I can stop remote control and return the servos to a neutral pose.
- As an experimenter, I can use the same head-to-tail joint ordering and radians convention as the MuJoCo `act` tool.

## Acceptance criteria

1. When PlatformIO environment `esp32_gait` is compiled and flashed, the ESP32 shall run the autonomous sine gait for IDs 3–12 without listening for PC agent commands.
2. When PlatformIO environment `esp32_agent` is compiled and flashed, the ESP32 shall start centered, identify itself as agent firmware over USB serial, and accept PC joint commands through its dedicated USB link while using a separate UART for the Lobot controller.
3. When the MCP `act` tool receives ten finite head-to-tail joint targets in `[-0.523598776, +0.523598776]` radians, the PC service shall map them to physical servo IDs 12 down to 3 and the configured per-servo direction signs, command a 50 ms move, and return the resulting servo feedback when available.
4. When the MCP `observe` tool is called, the service shall return the latest Lobot servo-position readback in head-to-tail order and identify the data as servo feedback rather than whole-robot motion feedback.
5. When the MCP `stop` tool is called, the agent firmware shall move the servos to configured neutral positions over 500 ms.
6. When the PC heartbeat has been absent for 3 seconds, the agent firmware shall stop accepting stale remote motion, move all servos to neutral over 500 ms, and reject new actions until a heartbeat is received.
7. When the local Harness service starts, its documented MCP setup shall expose the hardware tools over local stdio and open only the selected serial port (default COM3, overridable at launch); it shall reject the sine firmware build.
8. When the hardware has no body/environment sensors, the MCP instructions and README shall state that DeepSeek cannot observe locomotion progress, heading, contacts, or obstacles from servo readback alone.

## Constraints and non-goals

- The ESP32 connects to the Lobot controller using a dedicated hardware UART at 9600 baud; USB serial is reserved for the PC bridge.
- The PC MCP server runs on the same Windows computer as DeepSeek Harness and owns the ESP32 COM port while connected.
- Servo IDs are 3–12 with ID3 at the tail and ID12 at the head. Action arrays follow the simulator's head-to-tail order.
- The remote action limit matches the MuJoCo server's ±0.523598776 rad range. With the manual's 0–1000 position-to-0–240° scale and 500 neutral, this corresponds to positions near 375–625 before per-servo direction and center offsets.
- The host MCP service sends a heartbeat every 500 ms while connected; agent actions are 50 ms target moves, matching the simulator action interval.
- The sine and agent firmware are selected at build/upload time with separate PlatformIO environments; there is no runtime mode-selection command.
- Per-servo direction polarity and neutral position must be configurable because physical horn installation may differ by segment.
- The first hardware experiment is position-control only. It does not add IMU, wheel encoders, camera processing, obstacle sensing, remote internet access, learned-policy training, or automatic gait optimization.
- Real-world hardware execution remains a manual operator action; software work can prepare the control path but cannot physically validate the assembled robot.
