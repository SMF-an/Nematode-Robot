# 真机控制与趋光实验

真机 agent 控制链路为 Harness → 电脑 MCP 服务 → ESP32 → Lobot 舵机控制器；BH1750 光照传感器接 ESP32，光照读数由 `observe` 返回。舵机 ID 为 1–10，ID 1 在尾部、ID 10 在头部。

## 接线

| 连接 | 接线 |
|---|---|
| ESP32 GPIO17 TX → 舵机控制器 RX | UART，9600 baud |
| ESP32 GPIO16 RX ← 舵机控制器 TX | UART，9600 baud |
| BH1750 SDA → ESP32 GPIO21 | I²C |
| BH1750 SCL → ESP32 GPIO22 | I²C |
| BH1750 VCC → ESP32 3V3 | 电源 |
| BH1750 GND、控制器 GND → ESP32 GND | 共地 |

BH1750 的 ADD 保持低电平或悬空，固件使用默认地址 `0x23`。将传感器安装在头部并朝向光源，避免被身体遮挡。舵机及控制器使用单独的合规电源，不要通过 ESP32 或 USB 给舵机供电。电脑只用 USB 连接 ESP32；不要同时用控制器 USB 连接电脑。

## 烧录与启动

关闭 Harness 和占用 COM3 的串口监视器，在 `Nematode-ESP32` 目录选择 agent 固件烧录：

```powershell
pio run -e esp32_agent -t upload
```

本地自主正弦波是另一份固件，烧录后不会接收 Harness 动作：

```powershell
pio run -e esp32_gait -t upload
```

烧录 agent 固件后，从项目根目录安装/同步 Python 环境并启动 MCP 服务：

```powershell
uv sync
uv run --project . python Nematode-Robot/real_robot/hardware_agent_server.py --port COM3
```

服务首次连接会校验 agent 固件、设置舵机中位并启动心跳；断开电脑心跳 3 秒后 ESP32 会回中位。启动日志应显示 `BH1750 ready on 0x23`。若 `observe` 返回 `light_sensor_available: false`，检查 VCC/GND、GPIO21/22、ADD 地址和接触。

## DeepSeek Harness MCP 配置

在 Harness Web/Desktop 当前 profile 中添加本地 stdio server：

```yaml
- id: mcp-nematode-hardware
  name: '@deepseek-ai/dsh-mcp-client'
  config:
    serverName: nematode_hardware
    transport: stdio
    command: uv
    args:
      - run
      - --project
      - D:\code\python\C.elegans
      - python
      - D:\code\python\C.elegans\Nematode-Robot\real_robot\hardware_agent_server.py
      - --port
      - COM3
    cwd: D:\code\python\C.elegans
    startupTimeoutMs: 30000
    toolCallTimeoutMs: 120000
```

如果 Harness 找不到 `uv`，将 `command` 换成 `uv.exe` 完整路径。重载 profile 后会出现 `mcp__nematode_hardware__observe`、`act` 和 `stop` 工具。COM3 上传或烧录期间应关闭 Harness 服务，避免串口被占用。

## 趋光实验 Prompt

先抬起或支撑机器人，确认舵机动作范围安全；确认 `observe` 返回 `light_sensor_available: true` 后再开始：

```text
请只使用 mcp__nematode_hardware__* 工具控制真机线虫，目标是找到光照更强的位置。
先调用 observe，确认 light_sensor_available 为 true，并记录 light_intensity_lux。每次 act 需要 10 个头到尾的关节角，顺序对应舵机 ID 10 到 ID 1，单位弧度，范围 [-0.5236, 0.5236]。从小幅度行波开始，每次动作后比较光照读数；用成段动作和重复读数判断趋势，避免把噪声或身体摆动造成的瞬时变化当成方向。光强上升就保留有效动作，下降或停滞就用小幅左右弯曲探测并比较。不要假设光源方向或上一回合的转向符号仍然有效。
每次只做小幅、短时调整；操作者看到关节卡住、异响、机器人跌落或光强传感器被遮挡时，立即调用 stop 并检查。结束时报告初始、峰值、最终光照度以及采取过的有效策略。光强是单个标量，不代表机器人位置或前进距离。
```

## 观测范围与校准

`observe` 返回舵机角度反馈、`light_sensor_available` 和 `light_intensity_lux`。单个 BH1750 只能测照度标量，不能直接给出光源方向；机器人没有身体位移、航向、地面接触或跌落反馈。光源方向需要通过改变动作并比较读数探索。BH1750 默认高分辨率连续模式，读数约每 120 ms 更新；舵机动作间隔为 50 ms，因此相邻动作可能读到同一轮传感器转换值。

首次实验先让机器人离开桌面并确认舵机 ID、中心位置和方向符号。命令目标角范围对应约 ±30°；如果某节舵机发热、异响、卡住或方向相反，立即停止。电脑直连舵机脚本 `lobot_nematode.py` 会绕过 ESP32，不要和 ESP32 同时连接同一个控制器。

## 动作记录

每次启动真机 MCP 服务会在 `Nematode-Robot/real_robot/recordings/` 新建一个 JSONL 文件。启动时会在终端 stderr 显示记录文件路径。文件包含会话配置、每次 `observe` 的舵机反馈与光强、每次 `act` 的目标角度和动作后观测，以及 `stop` 事件；时间戳同时包含 UTC 时间和会话内相对秒数。服务关闭时会尝试让舵机回中位并写入关闭事件。记录在本机生成，不会自动上传。
