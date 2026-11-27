# Flight Stand 3.0.x + DroneCAN ESC（单电调）

[中文](README.md) | [English](README.en.md)

第 7 章的 Zubax 示例使用 Cyphal，不能驱动 DroneCAN 电调。本桥接使用 **1030 `RawCommand`** 发送油门，读取 **1034 `Status`** 的电压、电流和转速。它在同一台 Windows 电脑上连接 Flight Stand 和 USB-CAN 适配器。**日常操作不需要 DroneCAN GUI Tool、Yukon 或 PyCharm。**

## 1. 命令总表

在 PowerShell 中进入 `dronecan.cmd` 所在目录。从仓库根目录运行：

```powershell
Set-Location .\languages\python\FlightStand\examples\canbus_dronecan
```

两种启动方式任选一种。先看下文的硬件安全要求，再运行实机命令。只想查看参数时用 `--help`，不会访问硬件。

| 目的 | 完整 `uv run` 命令 | `.cmd` 简写 | 需要 External I/O 授权 |
| --- | --- | --- | --- |
| 查看启动参数 | `uv run .\dronecan_esc.py --help` | `.\dronecan.cmd --help` | 否 |
| 内存自检（不碰硬件） | `uv run .\dronecan_esc.py --self-test` | `.\dronecan.cmd --self-test` | 否 |
| 被动探测 5 秒 | `uv run .\dronecan_esc.py --probe-can` | `.\dronecan.cmd --probe-can` | 否 |
| 只分配临时 ID，不发油门或解锁 | `uv run .\dronecan_esc.py --probe-can --allocate-node-id` | `.\dronecan.cmd --probe-can --allocate-node-id` | 否 |
| 唤醒 AM32 主固件并测遥测 | `uv run .\dronecan_esc.py --probe-can --wake-esc` | `.\dronecan.cmd --probe-can --wake-esc` | 否 |
| 唤醒后测较长的遥测窗口（各 20 秒） | `uv run .\dronecan_esc.py --probe-can --wake-esc --probe-seconds 20` | `.\dronecan.cmd --probe-can --wake-esc --probe-seconds 20` | 否 |
| 台架零油门检查（确认词 `ARM`） | `uv run .\dronecan_esc.py --bench-test --throttle-percent 0 --duration 1` | `.\dronecan.cmd --bench-test --throttle-percent 0 --duration 1` | 否 |
| 台架 5% 试转（确认词 `SPIN`） | `uv run .\dronecan_esc.py --bench-test --throttle-percent 5 --duration 3` | `.\dronecan.cmd --bench-test --throttle-percent 5 --duration 3` | 否 |
| Flight Stand 只读桥接 | `uv run .\dronecan_esc.py` | `.\dronecan.cmd` | 是 |
| Flight Stand 控制桥接 | `uv run .\dronecan_esc.py --enable-control` | `.\dronecan.cmd --enable-control` | 是 |
| AM32 手动控制验证（含解锁和 5% 上限） | `uv run .\dronecan_esc.py --enable-control --send-arming --max-throttle 5` | `.\dronecan.cmd --enable-control --send-arming --max-throttle 5` | 是 |
| 保存连接设置和台架上限，不启动测试 | `uv run .\dronecan_esc.py --save-config` | `.\dronecan.cmd --save-config` | 否 |

不切换目录也可以。从仓库根目录运行时，使用脚本的仓库相对路径，例如：

```powershell
uv run .\languages\python\FlightStand\examples\canbus_dronecan\dronecan_esc.py --self-test
```

连接默认值：`COM28`、`1000000` bit/s、`esc_index=0`、控制器 Node ID `100`、命令频率 `20 Hz`。台架未配置时的上限为 **5%／3 秒**，配置方法见下文；Flight Stand 桥接不使用台架上限。

如果在 UNC 网络共享目录运行时 `cmd.exe` 报路径提示，可以用 `uv run .\dronecan_esc.py` 代替 `.\dronecan.cmd`。如果不用 `uv`，用 `& .\.venv\Scripts\python.exe .\dronecan_esc.py`；两种方式的参数都不变。

## 2. 使用 JSON 配置启动测试

脚本会自动加载与 `dronecan_esc.py` 同目录的 `dronecan_esc.config.json`。**文件已存在时，不需要再运行 `--save-config`，也不需要传 `--config`。** 如果文件还不存在，运行下面的命令生成；它只写文件，不打开 COM 口或启动测试：

```powershell
.\dronecan.cmd --save-config
```

没有本机覆盖时，生成的配置如下。已有文件里的数值可能不同：

```json
{
  "port": "COM28",
  "bitrate": 1000000,
  "esc_index": 0,
  "controller_node_id": 100,
  "rate_hz": 20,
  "bench_max_throttle": 5.0,
  "bench_max_duration": 3.0
}
```

`bench_max_throttle` 和 `bench_max_duration` 分别是**允许的油门百分比上限和测试窗口上限（秒）**，不是启动指令。每次台架测试仍要用 `--throttle-percent`、`--duration` 指定实际值。比如下列命令会读取 JSON 中的端口和上限，但请求的仍是 **5%、3 秒窗口**。如果超出上限，脚本会在打开串口之前报错：

```powershell
.\dronecan.cmd --bench-test --throttle-percent 5 --duration 3
```

- 命令行覆盖配置值。例如临时用 `--port COM7`，或用 `--bench-max-throttle`、`--bench-max-duration` 调整本次台架上限。要长期保存，可以编辑 JSON 中的数字，或把这两个上限选项和 `--save-config` 一起使用。
- 用 `--config` 可选择另一份文件，例如 `--config 'C:\FlightStand-DroneCAN\bench.json'`（换成实际路径）；指定的文件须存在，除非同时使用 `--save-config` 创建它。`--no-config` 忽略配置文件。
- 默认文件不存在或缺少某个字段时，用对应的内置默认值。`--help` 和 `--self-test` 不读本机配置。
- 不保存每次的实际油门、时长、运行模式或 `esc_node_id`。电调的 Node ID 可能在重新上电时改变，这和 `esc_index` 是两回事。

## 3. 安装 Python 依赖（每台电脑一次）

将本目录复制到例如 `C:\FlightStand-DroneCAN`。不需要复制整个 API 仓库。安装 [Python 3.10（Windows）](https://www.python.org/downloads/windows/)，在 PowerShell 中运行：

```powershell
Set-Location 'C:\FlightStand-DroneCAN'
py -3.10 -m venv .venv
& .\.venv\Scripts\python.exe -m pip install 'flightStand==3.0.2' 'dronecan==1.0.27' 'pyserial==3.5'
```

已经安装 [uv](https://docs.astral.sh/uv/) 的话，可以跳过创建 `.venv` 和安装依赖：脚本顶部的 PEP 723 声明会被 `uv run` 自动读取，`.\dronecan.cmd` 因此可以直接用。首次运行可能需要联网下载依赖。

## 4. 准备硬件和安全

1. **拆桨**，固定电机，按电调手册接线。总线上只保留要测试的一台电调，不要同时接入发送油门的飞控或其他控制器。准备能切断电机供电的独立急停，并确认电调有 CAN 命令丢失停机功能。
2. 安装或打开 [Flight Stand Software](https://www.tytorobotics.com/blogs/manuals-and-datasheets/software-download) **3.0.x**。只有桥接模式需要 **Setup → License** 里的 **External I/O** 授权；自检、探测和台架试转都不需要。没有授权可联系 [Tyto Robotics 支持](mailto:support@tytorobotics.com)。
3. 如果正在用 DroneCAN GUI 的 ESC Panel，先点 **Stop All**，取消 **SendArming**，确认电机停转，再完全退出 DroneCAN GUI Tool。只关闭面板不一定释放串口。插入 USB-CAN 适配器后，到 **设备管理器 → 端口（COM 和 LPT）** 查看实际端口。

## 5. 无授权：内存自检

不需要打开 Flight Stand、关闭 DroneCAN GUI 或连接电调：

```powershell
.\dronecan.cmd --self-test
```

自检在内存中模拟 Flight Stand 和电调，检查 `1030` 油门、`1100` 解锁、`1034` 遥测转换、零油门等待、切断和失去遥测后的行为，以及自动分配、配置文件和桥接启动流程。预期最后一行是 `Self-test passed. ...`。不会打开 COM 口、连接 Flight Stand 或发送实机报文；通过不代表已完成实机联调。

## 6. 无授权：验证 CAN 链路与节点 ID（不解锁）

拆桨并退出所有占用串口的工具后：

```powershell
.\dronecan.cmd --probe-can
```

不附加选项时只监听 5 秒，不连接 Flight Stand，不需要授权，也不发送油门，**不会自动分配 Node ID**。它会显示 `341` 的运行模式和健康状态，以及 `1034` 的接收频率和最长间隔。只有 `NodeStatus (341)` 表示收到了节点心跳，还不能确认电调在发 `1034`。

### 电调在 Bootloader，需要先启动主固件

加 `--wake-esc`。此时**默认自动分配临时 Node ID**，不需要再写 `--allocate-node-id`：

```powershell
.\dronecan.cmd --probe-can --wake-esc
```

- `--wake-esc` 在启动阶段只发零油门，让 AM32 退出 Bootloader；分配器会处理同一设备在主固件中再次申请 ID 的情况。
- 收到 `OPERATIONAL` 心跳后，探测读取 `TELEM_RATE`（若固件提供），并比较持续发零油门和停发 `1030` 的两个 5 秒窗口。查看 `With zero 1030`、`Without 1030`、最长接收间隔及最后状态。
- 不发送解锁或非零油门，也不写入电调参数。
- 用 `--probe-seconds 20` 可以加长每个测量窗口（5–60 秒）。

### Node ID 的三种选择

| 写法 | 行为 |
| --- | --- |
| 默认（`--bench-test`、`--wake-esc`、`--enable-control`） | 电调匿名申请时自动分配一个临时 ID（通常 `125`），不写电调参数 |
| `--allocate-node-id 124` | 固定分配 `124`（1–125，且不能等于 `--controller-node-id`） |
| `--no-allocation` | 绝不分配；总线上有匿名请求者时直接报错退出 |

分配器只在单电调台架上有意义。遇到多个请求者或总线上已有其他分配器，脚本会停止，不会抢号。电调已经使用 `124` 时不会重新分配；如果只看到已在其他 ID 上的节点，脚本也会停止，不会强制改号。断电前看到的 `124` 或 `125` 不能当作当前 ID。

`--esc-node-id` 只是**筛选已有节点**，不是分配：在已有固定 ID、但脚本无法自动确认身份时使用。

## 7. 无授权：用脚本单次试转实机

`--bench-test` 直接通过 USB-CAN 控制一台电调，不连接 Flight Stand。**Flight Stand 的台架安全限值不会生效**。拆桨、固定电机、确认独立断电急停及电调的命令丢失停机保护；完全退出 DroneCAN GUI，总线上只保留待测电调。

以下是两次独立运行。`ARM` 和 `SPIN` 是脚本的交互确认词，不是命令行参数。在确认提示处直接按回车会取消，不打开 CAN 端口。

### 第 1 步：`ARM`，零油门解锁检查

在脚本目录运行：

```powershell
uv run .\dronecan_esc.py --bench-test --throttle-percent 0 --duration 1
```

看到 `Type ARM ...` 后，确认现场安全，再输入 `ARM` 并回车。这一步会实际解锁，但全程零油门。等脚本正常结束并返回 PowerShell，核对电机未动、汇总峰值为 `0 RPM`。如果电机有动作或脚本报错，先停机断电，不进入第 2 步。

### 第 2 步：`SPIN`，限时试转

第 1 步通过后，再单独运行：

```powershell
uv run .\dronecan_esc.py --bench-test --throttle-percent 5 --duration 3
```

看到 `Type SPIN ...` 后，核对打印的油门、时长和上限，确认现场安全后再输入 `SPIN` 并回车。不要用手助转；结束后确认电机已停稳。

试转发送非零油门后，收到第一条非零 RPM 遥测时会开始打印 `Throttle test: 2.7 s remaining.` 之类的倒计时，约每秒更新一次。显示的是原 `--duration` 窗口的剩余时间，**不从起转时重新计时**；如果一直没有非零 RPM 遥测，仍会按时结束，只是不打印倒计时。单条非零 RPM 也不代表电机已持续转动。

### 调整油门和时长

| 参数 | 作用 |
| --- | --- |
| `--throttle-percent` | 本次请求的油门，`0` 到有效油门上限；是 `RawCommand` 的比例，不是转速或功率。 |
| `--duration` | 本次测试窗口，`0.1` 秒到配置上限；包含每秒最多 10 个百分点的缓升，**不包含**前面的 2 秒零油门解锁等待。 |
| `--bench-max-throttle` | 配置台架油门上限，须大于 0 且不超过 100；对应 JSON 的 `bench_max_throttle`。 |
| `--bench-max-duration` | 配置台架时长上限，须为至少 `0.1` 的有限秒数；对应 JSON 的 `bench_max_duration`。 |
| `--max-throttle` | 可额外收紧本次运行的油门上限，不能单独提高台架上限。 |

例如，只想把本次窗口延长到 5 秒、油门保持在已实测转动的 5%，可运行：

```powershell
.\dronecan.cmd --bench-test --bench-max-duration 5 --throttle-percent 5 --duration 5
```

若 JSON 已允许 5 秒，省略 `--bench-max-duration 5` 即可。若要提高油门，逻辑相同：先确认允许的上限，再显式填写本次 `--throttle-percent`。**先核对电机、电调、供电和夹具的额定范围；一次只增加一项，不要把配置上限当作推荐试验值。**

> 本次 AM32 台架上，3% 时观察到抖动，电调曾报告峰值约 `200 RPM`，但并未持续转动；5%／3 秒时观察到电机转动。这个结果不是其他电机的起转阈值。

### 启动时序与保护

1. 发现电调；匿名时自动分配临时 ID（也可用 `--no-allocation` 关闭）。
2. 发出未解锁状态和零油门，等待 `OPERATIONAL` 心跳与实时 `1034`。
3. **等 `1034` 连续稳定 2 秒**（`BENCH_SETTLE_SECONDS`）才解锁；10 秒内仍不稳定则不发解锁直接退出。
4. 零油门保持 2 秒后进入 `--duration` 窗口，向请求值缓升；到时结束并尽力发送未解锁状态和零油门。
5. 运行中若 `341` 心跳超时、模式/健康异常、`1034` 超过 250 ms 未更新、错误计数变化、零油门时报告转动，或命令循环卡顿，都会中止并尽力发送未解锁与零油门。

本次 AM32 主固件启动约 1 秒后出现过一次约 330 ms 的 `1034` 间隔。第 3 步的稳定等待用于避开这一瞬态。**调整台架油门或时长上限不会改变 250 ms 遥测保护。**

超时或 `Ctrl+C` 后会尽力发送未解锁与零油门；若电机未停，用独立急停切断电源。

## 8. 有授权：先读遥测，再开启手动控制

保持 Flight Stand 打开。**只读模式**不发送油门，也不会分配 Node ID：

```powershell
.\dronecan.cmd
```

看到 `Connected in Flight Stand Hardware` 后，在 **Hardware** 找 `DroneCAN ESC (COM28, index 0)`，并检查电压、转速等遥测。原始串口 `COM28` 即使列在 Hardware 中，也不是这块外部板，不要手动将它作为 Tyto 硬件连接。只读模式没有油门输出。

确认遥测后，在终端按 `Ctrl+C` 停止只读桥接。**保持无桨**，再启动控制模式：

```powershell
.\dronecan.cmd --enable-control
```

1. 在 **Powertrain Mappings** 选择对应的电动动力系统，把主 **ESC/Throttle** 输出映射到 `DroneCAN ESC (COM28, index 0)`；按需映射其电压、电流、转速。确认推力和扭矩仍映射到测力台传感器，并检查 **Safety Limits**。
2. 在 **Manual Control**（高级模式在 **Controls**），先关闭 **Activate**，将目标设为 **0%**，再在 **0%** 时开启 **Activate**。只有在台架和人员安全时才缓慢增加油门。
3. 控制时保持终端运行。正常结束时先回到 0%，关闭 **Activate**，确认停转后用 `Ctrl+C` 退出桥接。按厂家流程逐项确认安全切断和 CAN 掉线停机；断线时软件发不了零油门，必须由电调超时保护和独立急停兜底。

桥接没有脚本设定的运行时长上限；在通过控制保护检查时，默认传递 Flight Stand 的 `0–100%` 目标值（转换为 `RawCommand`）。在 Flight Stand 中配置并验证 **Safety Limits**。如果需要额外限制本次桥接油门，添加 `--max-throttle`（例如 `--max-throttle 5`）；它不修改 Flight Stand 安全限值。

JSON 中的 `bench_max_throttle`、`bench_max_duration` 和命令行的 `--duration` 只用于独立台架，不影响 Flight Stand 桥接。`--rate-hz` 按电调手册确认（默认 20 Hz）。

### 桥接模式与台架一致：自动分配、唤醒、稳定等待

`--enable-control` 不再需要手工分配 ID。桥接启动顺序与 `--bench-test` 相同：

1. 发现电调；匿名请求时自动分配临时 Node ID（`--no-allocation` 可关闭，`--allocate-node-id 124` 可固定）。
2. 持续发送零油门 `1030`；加 `--send-arming` 时同时发送 `1100 Disarmed`。这一步也会把仍在 Bootloader 的 AM32 唤醒到主固件，因此不必再手工指定 `--esc-node-id`。
3. 等 `1034` 连续稳定 2 秒（10 秒上限），期间不注册 Flight Stand 外部板。
4. 关闭临时分配器，再在 Flight Stand **Hardware** 中注册外部板。等待 Flight Stand API 返回期间仍发送零油门（启用 `--send-arming` 时也发送未解锁状态），以免 AM32 因指令中断退回 Bootloader。注册完成后才进入控制循环。

如果分配超时、出现第二个请求者、心跳丢失，或 `1034` 在 10 秒内没有稳定下来，桥接会报错退出，不会注册可发送油门的输出。

### 如果电调需要 SendArming（例如本次测试的 AM32）

先退出 DroneCAN GUI，在控制命令中加 `--send-arming`。不需要在 GUI 里另外解锁，也不需要关闭电调的 `REQUIRE_ARMING` 保护。此模式至少要求 10 Hz。

```powershell
.\dronecan.cmd --enable-control --send-arming --max-throttle 5
```

桥接启动时保持未解锁。持续收到 `1034`、且 Flight Stand 未触发安全切断时，先关闭 **Activate**、设为 **0%**，再在 **0%** 启用并保持 **至少 2 秒**，之后才允许非零油门。过早移动滑块需重新从关闭输出开始。安全切断、遥测过期或桥接更新中断后不会自动恢复解锁；通信可用时桥接会发送 `Disarmed` 和零油门。

已在有 External I/O 授权的 Flight Stand 上验证：单台 AM32 外部板能保持在线，电压遥测持续更新，手动油门可驱动电机。`--max-throttle 5` 限制的是桥接发出的油门指令，不是转速或功率。本次未验证更高油门或自动测试。

## 9. 换电脑时迁移什么

| 项目 | 新电脑上的操作 |
| --- | --- |
| 桥接文件 | 复制 `dronecan_esc.py`、`dronecan.cmd`、`README.md` 和 `README.en.md`。不复制旧 `.venv`；使用桥接时安装同系列 Flight Stand，并重新准备 Python 环境。 |
| 连接设置 | 可复制自己的 `dronecan_esc.config.json`，但须核对台架上限和接线。新机的 COM 号通常不同，例如可运行 `.\dronecan.cmd --port COM7 --save-config` 更新。 |
| External I/O 授权 | 在新机的 **Setup → License** 确认已激活。若原许可证不能在新机使用，请 Tyto 确认转移或重新发放；不要靠复制旧配置来迁移授权。 |
| Flight Stand 界面设置 | 在旧机记录或截图 **Powertrain Mappings、Safety Limits、输出范围与限速**。新机先跑只读，再按本机显示的外部板名称重新核对或映射，不依赖旧硬件 ID。旧测试如只需数据，可另在 **Tests → Export** 导出 CSV。 |

如果新机不能联网，在同 Python 版本、同 Windows 架构的联网电脑先下载依赖，再随同脚本复制 `wheels` 目录（Python 和 Flight Stand 安装程序也需提前准备）：

```powershell
# 联网机器（在桥接目录里）
py -3.10 -m pip download --only-binary=:all: --dest .\wheels 'flightStand==3.0.2' 'dronecan==1.0.27' 'pyserial==3.5'
# 新机器（已创建 .venv）
& .\.venv\Scripts\python.exe -m pip install --no-index --find-links .\wheels 'flightStand==3.0.2' 'dronecan==1.0.27' 'pyserial==3.5'
```

离线安装 Python 依赖并不会激活 Flight Stand；离线授权请向 Tyto 确认。

## 常见问题

- **`External I/O is not licensed`**：先激活外部 I/O；脚本在这一步不会打开 CAN 端口。自检、探测和台架试转不需要授权。
- **串口不存在或被占用（`PermissionError(13, ...)`）**：核对设备管理器，完全退出占用该端口的 DroneCAN GUI、桥接副本或串口工具。同一端口不能由两个程序同时使用。
- **`Could not init SLCAN adapter, will retry` 后继续运行**：适配器刚上电、刚被上一个程序释放或 USB 重新枚举时常见，驱动会自动重试并恢复，可忽略。若连续重试仍失败，拔插适配器、换一个 USB 口，再确认没有其他程序占用该 COM 口。
- **`A DroneCAN node is requesting an ID`**：总线上有匿名电调，但当前模式没有分配。去掉 `--no-allocation`，或用 `--allocate-node-id 124` 固定；不要在被动 `--probe-can` 上期待自动分配。
- **`Unexpected anonymous DroneCAN Node ID request`**：启动分配结束后又收到了匿名请求，可能是同一台电调重启，也可能是另一台设备。先保持输出未启用，检查电调供电和单电调 CAN 总线；不要靠填写 `--esc-node-id` 绕过保护。若提示 `Unexpected addressed DroneCAN node IDs`，则已收到报错里列出的其他节点。
- **`Requested node ... but already addressed CAN nodes are ...`**：指定的 ID 与总线上已有的节点不一致。脚本不会强制改号，改用实际 ID 或去掉筛选。
- **只有 `NodeStatus`，没有 1034**：AM32 可能还在 Bootloader。用 `--probe-can --wake-esc` 或直接 `--enable-control`（会持续发零油门唤醒）；仍不行再按厂家文档确认实际 **Node ID** 和 `esc_index`。
- **低油门只抖动不转（`1034` 只报几百 RPM）**：遥测峰值不等于持续旋转。先停机断电，检查三相线、机械卡滞及电调电机参数；不要靠增大油门或延长堵转试验来排查故障。
- **`did not stay steady for 2 s`**：电调在稳定窗口内仍有 `1034` 中断，脚本不会解锁。检查供电、CAN 终端电阻、`TELEM_RATE`，或把 `--probe-can --wake-esc --probe-seconds 20` 的输出发出来分析；不要放宽反馈保护。
- **为什么台架命令报超限**：检查 JSON 的 `bench_max_throttle`、`bench_max_duration` 和本次的 `--max-throttle`。无配置时上限为 5%／3 秒；调高上限本身不会改变本次请求值，也不会改变桥接行为。
- **已连接但不能转**：先确认处于 `--enable-control` 模式，完成关闭输出 → 设为 0% → 在 0% 时启用的流程，且没有 Flight Stand 安全切断。按电调手册核对其 `RawCommand` 频率和解锁要求；桥接不会绕过解锁或自动清除安全切断。
