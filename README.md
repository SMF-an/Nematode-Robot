# 线虫机器人项目

本项目包含 10 节线虫形机器人、MuJoCo 仿真、ESP32 舵机控制，以及基于 BH1750 光照传感器的真机趋光实验。舵机 ID 为 **1–10**，ID 1 在尾部、ID 10 在头部。

## 目录

- `Nematode-Robot/nematode_model/`：机器人 MuJoCo 模型和部件网格。
- `Nematode-Robot/simulation/mujoco/`：仿真、MCP 服务、动作回放与实验评估。
- `Nematode-Robot/real_robot/`：真机 MCP 服务和电脑直连舵机脚本。
- `Nematode-ESP32/`：ESP32 舵机和传感器固件。
- `2_GY-302 光强度光照度模块 BH1750/`：BH1750 模块资料和示例。

## 环境准备

在项目根目录打开 PowerShell：

```powershell
uv sync
```

真机固件使用 PlatformIO。ESP32 上传端口默认配置为 `COM3`，可在 `Nematode-ESP32/platformio.ini` 修改。

## 运行与控制

| 用途 | 启动方式 |
|---|---|
| MuJoCo 中查看机器人运动 | `uv run python Nematode-Robot/simulation/mujoco/run.py` |
| Harness 控制仿真机器人 | MCP 脚本：`Nematode-Robot/simulation/mujoco/agent_server.py` |
| Harness 控制仿真机器人寻找光源 | MCP 脚本：`Nematode-Robot/simulation/mujoco/phototaxis_server.py` |
| ESP32 自主正弦波运动 | 在 `Nematode-ESP32` 目录运行 `pio run -e esp32_gait -t upload` |
| Harness 控制真机并读取光强 | 在 `Nematode-ESP32` 目录运行 `pio run -e esp32_agent -t upload`，然后启动下方的真机 MCP 服务 |
| 电脑直接控制舵机（绕过 ESP32） | `python Nematode-Robot/real_robot/lobot_nematode.py --list-ports`，然后指定控制器端口运行脚本 |

真机 MCP 服务从项目根目录启动：

```powershell
uv run --project . python Nematode-Robot/real_robot/hardware_agent_server.py --port COM3
```

将相应脚本注册为 DeepSeek Harness 的本地 stdio MCP server。真机服务名称建议使用 `nematode_hardware`；仿真服务分别使用 `nematode_mujoco` 和 `nematode_phototaxis`。配置中的工作目录为项目根目录，`command` 使用 `uv`，参数为 `run --project <项目根目录> python <对应脚本路径>`。若 Harness 找不到 `uv`，将 `command` 改成 `uv.exe` 的完整路径。重启 Harness 后即可使用对应的 `observe`、`act`、`stop` 等工具。

## 真机接线

舵机控制器通过 UART 接 ESP32，BH1750 通过 I²C 接 ESP32：

| 设备 | 信号 | ESP32 |
|---|---|---|
| Lobot 舵机控制器 | RX | GPIO17（ESP32 TX） |
| Lobot 舵机控制器 | TX | GPIO16（ESP32 RX） |
| BH1750 | SDA | GPIO21 |
| BH1750 | SCL | GPIO22 |
| 两个模块 | GND | 与 ESP32 共地 |
| BH1750 | VCC | 3V3 |

BH1750 的 ADD 保持低电平或悬空，默认 I²C 地址为 `0x23`。舵机和控制器使用独立、符合规格的电源；不要通过 ESP32 或 USB 给舵机供电。真机 `observe` 提供舵机位置和光照度 `light_intensity_lux`，但没有身体位移、方向或接触信息。单个光强读数不包含光源方向，需要 agent 通过改变动作并比较读数探索方向。

首次上电先抬起或支撑机器人，确认舵机中位、ID 顺序、转向和 BH1750 读数，再进行运动实验。控制器 USB 直连脚本与 ESP32 控制器 UART 不要同时连接或占用控制器。

## 实验记录与回放

仿真 MCP 每个回合自动保存到 `Nematode-Robot/simulation/mujoco/recordings/`。列出记录并回放：

```powershell
uv run python Nematode-Robot/simulation/mujoco/replay.py --list
uv run python Nematode-Robot/simulation/mujoco/replay.py <recording_id>
uv run python Nematode-Robot/simulation/mujoco/replay.py <recording_id> --video
```

趋光任务每回合随机化起点、朝向和光源位置，agent 只接收头部标量光强。评估成功定义为光强不低于 `0.9` 并连续保持 1 秒；单次高峰不算成功。批量基线和记录评估脚本位于同一目录：`phototaxis_baselines.py`、`evaluate_phototaxis.py`。

