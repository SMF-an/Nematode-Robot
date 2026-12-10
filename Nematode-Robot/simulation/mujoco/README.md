# MuJoCo 仿真实验

从项目根目录 `D:\code\python\C.elegans` 打开 PowerShell。首次使用先安装依赖：

```powershell
uv sync
```

## 本地运行

```powershell
# 打开 MuJoCo viewer 查看模型和本地步态
uv run python Nematode-Robot/simulation/mujoco/run.py

# Harness 前进控制 MCP 服务
uv run python Nematode-Robot/simulation/mujoco/agent_server.py --viewer

# Harness 盲测趋光 MCP 服务（不要加 --viewer）
uv run python Nematode-Robot/simulation/mujoco/phototaxis_server.py
```

两个 MCP 服务是独立任务。前进任务用 `nematode_mujoco`，趋光任务用 `nematode_phototaxis`。盲测时不要给 agent 开启 shell、文件读取或桌面视觉工具。

## DeepSeek Harness 配置

在 Harness Web/Desktop 当前 profile 的 MCP 配置中添加以下两个本地 stdio server。若 `uv` 不在 Harness 的 PATH 中，将 `command` 替换为 `uv.exe` 完整路径。

```yaml
- id: mcp-nematode-mujoco
  name: '@deepseek-ai/dsh-mcp-client'
  config:
    serverName: nematode_mujoco
    transport: stdio
    command: uv
    args:
      - run
      - --project
      - D:\code\python\C.elegans
      - python
      - D:\code\python\C.elegans\Nematode-Robot\simulation\mujoco\agent_server.py
      - --viewer
    cwd: D:\code\python\C.elegans
    startupTimeoutMs: 30000
    toolCallTimeoutMs: 120000
- id: mcp-nematode-phototaxis
  name: '@deepseek-ai/dsh-mcp-client'
  config:
    serverName: nematode_phototaxis
    transport: stdio
    command: uv
    args:
      - run
      - --project
      - D:\code\python\C.elegans
      - python
      - D:\code\python\C.elegans\Nematode-Robot\simulation\mujoco\phototaxis_server.py
    cwd: D:\code\python\C.elegans
    startupTimeoutMs: 30000
    toolCallTimeoutMs: 120000
```

保存并重新加载 Harness profile 后，工具名前缀分别是 `mcp__nematode_mujoco__` 和 `mcp__nematode_phototaxis__`。前进服务可以移除 `--viewer`；趋光盲测必须保持无 viewer，避免模型看到光源标记。

## 会话 Prompt

前进任务：

```text
请只使用 mcp__nematode_mujoco__* 工具控制 MuJoCo 中的线虫机器人，目标是沿世界坐标 +X 方向前进。
先调用 reset，再用 observe 检查状态。每次 act 提交 10 个头到尾的关节目标，单位弧度，范围 [-0.5236, 0.5236]；每次推进 50 ms。通过质心前进量和横向位移评价动作，逐步调整行波幅度、频率和相位差。最多调用 act 100 次，然后总结策略与位移。不要修改项目文件。
```

趋光任务：

```text
请只使用 mcp__nematode_phototaxis__* 工具寻找最强的食物信号。先调用 reset。每局起点、朝向和光源方位都会随机变化；环境观测只有头部 head_light_intensity 标量和关节状态，没有坐标或方向信息。
每次 act 提交 10 个头到尾的关节目标，单位弧度，范围 [-0.5236, 0.5236]，推进 50 ms；最多 200 次 act。主动探索不同的行波方向和弯曲偏置，并用完整步态周期或同相位读数比较光强，避免被单步波动误导。读数持续上升时保留有效动作；趋缓或下降时做小幅转向探测。光强超过 0.9 后减小修正幅度，尝试连续保持至少 20 次 act。结束时报告峰值、末值和高于 0.9 的持续时间；瞬时峰值不算成功。
```

## 记录、回放和评估

动作记录保存在 `recordings/`。列出、回放和导出视频：

```powershell
uv run python Nematode-Robot/simulation/mujoco/replay.py --list
uv run python Nematode-Robot/simulation/mujoco/replay.py <recording_id>
uv run python Nematode-Robot/simulation/mujoco/replay.py <recording_id> --video
```

趋光成功标准是光强 `>= 0.9` 连续 1 秒（20 次 act）。基线 runner 和评估器：

```powershell
uv run python Nematode-Robot/simulation/mujoco/phototaxis_baselines.py --seed 1042 --episodes 10 --actions 200
uv run python Nematode-Robot/simulation/mujoco/evaluate_phototaxis.py <recording_id> [recording_id ...]
```

记录不包含随机光源的世界坐标。趋光回放使用新随机的光源位置，只用于动作可视化，不是原场景精确重建。
