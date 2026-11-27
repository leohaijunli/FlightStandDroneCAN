# FlightStandDroneCAN

[中文详细指南](languages/python/FlightStand/examples/canbus_dronecan/README.md) · [English guide](languages/python/FlightStand/examples/canbus_dronecan/README.en.md)

在 Windows 上通过 USB-CAN（SLCAN）探测和测试一台 DroneCAN 电调（如 AM32）。可以读取电压、电流和转速，进行独立限时试转，或与 Flight Stand 3.0.x 桥接。支持的是 **DroneCAN**，不是 Cyphal。

## 快速开始

安装 [uv](https://docs.astral.sh/uv/getting-started/installation/)。从仓库根目录打开 PowerShell，先运行不访问硬件的自检：

```powershell
Set-Location .\languages\python\FlightStand\examples\canbus_dronecan
uv run .\dronecan_esc.py --self-test
```

下文命令也在脚本目录运行。`uv` 会读取脚本内的依赖声明。也可用 `.\dronecan.cmd` 代替 `uv run .\dronecan_esc.py`，其余参数不变。

**实机操作前：**拆桨、固定电机；CAN 总线上只接待测电调，完全退出占用串口的 DroneCAN GUI；确认独立断电急停及电调的命令丢失停机保护可用。不要带电手推电机。

| 目的 | 完整命令 |
| --- | --- |
| 查看参数 | `uv run .\dronecan_esc.py --help` |
| 被动探测 CAN | `uv run .\dronecan_esc.py --probe-can` |
| 只分配临时 Node ID，不解锁、不发油门 | `uv run .\dronecan_esc.py --probe-can --allocate-node-id` |
| 零油门唤醒 AM32 并测遥测 | `uv run .\dronecan_esc.py --probe-can --wake-esc` |
| 唤醒后加长遥测测量窗口（各 20 秒） | `uv run .\dronecan_esc.py --probe-can --wake-esc --probe-seconds 20` |
| 保存本机配置，不启动测试 | `uv run .\dronecan_esc.py --save-config` |

## 独立台架：先 ARM，再 SPIN

不需要启动或授权 Flight Stand，**Flight Stand 的安全限值不会生效**。下面是两次独立运行。`ARM` 和 `SPIN` 是在提示处输入的确认词，不是命令行参数；直接按回车可取消，不打开串口。

### 1. 零油门解锁检查（ARM）

```powershell
uv run .\dronecan_esc.py --bench-test --throttle-percent 0 --duration 1
```

看到 `Type ARM ...` 后，确认安全再输入 `ARM` 并回车。该测试会解锁，但全程保持零油门。等脚本正常退出，确认电机未动、汇总峰值为 `0 RPM`。如有动作或报错，停机断电，不进入下一步。

### 2. 限时试转（SPIN）

第 1 步通过后，单独运行：

```powershell
uv run .\dronecan_esc.py --bench-test --throttle-percent 5 --duration 3
```

看到 `Type SPIN ...` 后，核对本次油门和时长，确认安全再输入 `SPIN` 并回车。结束后确认电机停稳。

发出非零油门并收到随后第一条非零 RPM 遥测时，脚本会打印 `Throttle test: ... s remaining.`，约每秒更新一次。倒计时显示原窗口的剩余时间，**不会因晚起转延长试验**。`--duration` 包含缓升，不包含前面的 2 秒零油门保持。

## JSON 配置

连接默认值为 `COM28`、`1 Mbps`、`esc_index=0`、控制器 Node ID `100`、命令频率 `20 Hz`。用 `--save-config` 可在脚本旁生成 `dronecan_esc.config.json`；之后自动读取，命令行参数优先。

`bench_max_throttle`、`bench_max_duration` 是独立台架的上限，未配置时为 **5%／3 秒**。可编辑 JSON 或用 `--bench-max-throttle`、`--bench-max-duration` 覆盖本次上限；实际测试值仍须用 `--throttle-percent`、`--duration` 指定。调整上限不改变 250 ms 台架遥测保护。

## Flight Stand 3.0.x 桥接

先启动 Flight Stand 并启用 **External I/O** 授权。台架 JSON 上限不用于桥接；控制前先在 Flight Stand 配置并验证 **Safety Limits**。

| 模式 | 完整命令 |
| --- | --- |
| 只读遥测（电调已在发送遥测） | `uv run .\dronecan_esc.py` |
| 控制桥接（不发送解锁帧） | `uv run .\dronecan_esc.py --enable-control` |
| AM32 控制桥接，含解锁和额外 5% 油门上限 | `uv run .\dronecan_esc.py --enable-control --send-arming --max-throttle 5` |

已在单台 AM32 电调上验证独立试转和 Flight Stand 手动控制。启用 External I/O 授权后，Flight Stand 能注册外部板、持续读取电压，并在 `--max-throttle 5` 限制下驱动电机转动。本次未验证更高油门或自动测试。
