# Flight Stand 3.0.x + DroneCAN ESC (single ESC)

[中文](README.md) | [English](README.en.md)

The Zubax example in chapter 7 uses Cyphal and cannot drive a DroneCAN ESC. This bridge sends throttle with **1030 `RawCommand`** and reads voltage, current, and RPM from **1034 `Status`**. It runs on one Windows PC and connects both Flight Stand and the USB-CAN adapter. **Day-to-day operation needs no DroneCAN GUI Tool, Yukon, or PyCharm.**

## 1. Command reference

Open PowerShell in the directory that contains `dronecan.cmd`. From the repository root, run:

```powershell
Set-Location .\languages\python\FlightStand\examples\canbus_dronecan
```

Choose either command for each mode. Read the hardware safety requirements below before running on hardware. Use `--help` to list the options without accessing hardware.

| Goal | Full `uv run` command | `.cmd` shortcut | External I/O license |
| --- | --- | --- | --- |
| Show startup options | `uv run .\dronecan_esc.py --help` | `.\dronecan.cmd --help` | No |
| In-memory self-test (no hardware) | `uv run .\dronecan_esc.py --self-test` | `.\dronecan.cmd --self-test` | No |
| Passive 5-second probe | `uv run .\dronecan_esc.py --probe-can` | `.\dronecan.cmd --probe-can` | No |
| Allocate a temporary ID without sending throttle or arming | `uv run .\dronecan_esc.py --probe-can --allocate-node-id` | `.\dronecan.cmd --probe-can --allocate-node-id` | No |
| Wake AM32 main firmware and measure telemetry | `uv run .\dronecan_esc.py --probe-can --wake-esc` | `.\dronecan.cmd --probe-can --wake-esc` | No |
| Wake and use longer telemetry windows (20 seconds each) | `uv run .\dronecan_esc.py --probe-can --wake-esc --probe-seconds 20` | `.\dronecan.cmd --probe-can --wake-esc --probe-seconds 20` | No |
| Bench zero-throttle check (confirm with `ARM`) | `uv run .\dronecan_esc.py --bench-test --throttle-percent 0 --duration 1` | `.\dronecan.cmd --bench-test --throttle-percent 0 --duration 1` | No |
| Bench 5% spin test (confirm with `SPIN`) | `uv run .\dronecan_esc.py --bench-test --throttle-percent 5 --duration 3` | `.\dronecan.cmd --bench-test --throttle-percent 5 --duration 3` | No |
| Flight Stand read-only bridge | `uv run .\dronecan_esc.py` | `.\dronecan.cmd` | Yes |
| Flight Stand control bridge | `uv run .\dronecan_esc.py --enable-control` | `.\dronecan.cmd --enable-control` | Yes |
| AM32 manual control check (arming and a 5% cap) | `uv run .\dronecan_esc.py --enable-control --send-arming --max-throttle 5` | `.\dronecan.cmd --enable-control --send-arming --max-throttle 5` | Yes |
| Save connection settings and bench limits without running a test | `uv run .\dronecan_esc.py --save-config` | `.\dronecan.cmd --save-config` | No |

To run without changing directories, use the repository-relative script path from the repository root, for example:

```powershell
uv run .\languages\python\FlightStand\examples\canbus_dronecan\dronecan_esc.py --self-test
```

Connection defaults: `COM28`, `1000000` bit/s, `esc_index=0`, controller Node ID `100`, and command rate `20 Hz`. The unconfigured bench ceilings are **5% and 3 seconds**; see below for configuration. These ceilings do not apply to the Flight Stand bridge.

If `cmd.exe` warns about the current directory being a UNC network share, use `uv run .\dronecan_esc.py` instead of `.\dronecan.cmd`. Without `uv`, use `& .\.venv\Scripts\python.exe .\dronecan_esc.py`. The arguments stay the same.

## 2. Run a test using the JSON settings

The script automatically loads `dronecan_esc.config.json` from the same directory as `dronecan_esc.py`. **If the file already exists, skip `--save-config` and omit `--config`.** If it does not exist, create it with the command below. This only writes the file; it does not open the COM port or start a test:

```powershell
.\dronecan.cmd --save-config
```

With no local overrides, the generated file looks like this. An existing file may contain different values:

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

`bench_max_throttle` and `bench_max_duration` are **ceilings for the throttle percentage and test window in seconds**, not commands. Supply the actual `--throttle-percent` and `--duration` for each run. For example, this loads the port and ceilings from JSON but still requests a **5% command in a 3-second window**. A request above either ceiling is rejected before the serial port opens:

```powershell
.\dronecan.cmd --bench-test --throttle-percent 5 --duration 3
```

- Command-line options override settings. Use `--port COM7` for one run, or pass `--bench-max-throttle` and `--bench-max-duration` to override the bench ceilings for that run. To keep the changes, edit the numeric values in JSON or use the two ceiling options with `--save-config`.
- Use `--config` for a different file, for example `--config 'C:\FlightStand-DroneCAN\bench.json'` (replace with your path). The explicit file must exist unless you create it with `--save-config`. `--no-config` ignores the file.
- A missing default file or field falls back to the built-in default. `--help` and `--self-test` ignore local settings.
- The file does not store requested throttle, requested duration, run mode, or `esc_node_id`. The ESC's Node ID can change across power cycles and is distinct from `esc_index`.

## 3. Install Python dependencies (once per PC)

Copy this directory to somewhere like `C:\FlightStand-DroneCAN`; you do not need the whole API repository. Install [Python 3.10 for Windows](https://www.python.org/downloads/windows/) and run in PowerShell:

```powershell
Set-Location 'C:\FlightStand-DroneCAN'
py -3.10 -m venv .venv
& .\.venv\Scripts\python.exe -m pip install 'flightStand==3.0.2' 'dronecan==1.0.27' 'pyserial==3.5'
```

If [uv](https://docs.astral.sh/uv/) is installed, skip the virtual environment and the install step: `uv run` reads the PEP 723 block at the top of the script, so `.\dronecan.cmd` works directly. The first run may need network access to fetch dependencies.

## 4. Hardware and safety

1. **Remove the propeller**, secure the motor, and wire the ESC per its manual. Keep only the ESC under test on the bus; do not connect a flight controller or another controller that sends throttle. Provide an independent emergency stop that cuts motor power, and verify the ESC's CAN command-loss stop behaviour.
2. Install or open [Flight Stand Software](https://www.tytorobotics.com/blogs/manuals-and-datasheets/software-download) **3.0.x**. Only bridge mode needs the **External I/O** license under **Setup → License**; the self-test, probe, and bench run do not. Without a license, contact [Tyto Robotics support](mailto:support@tytorobotics.com).
3. If DroneCAN GUI is running its ESC Panel, click **Stop All**, clear **SendArming**, confirm the motor is stopped, and fully exit DroneCAN GUI Tool. Closing the panel alone may not release the serial port. After plugging in the USB-CAN adapter, check the actual port under **Device Manager → Ports (COM & LPT)**.

## 5. No license: in-memory self-test

No Flight Stand, no DroneCAN GUI, no ESC required:

```powershell
.\dronecan.cmd --self-test
```

The self-test simulates Flight Stand and the ESC in memory. It checks `1030` throttle, `1100` arming, `1034` telemetry conversion, the zero-throttle hold, cutoff and telemetry-loss behaviour, plus automatic allocation, the settings file, and the bridge startup sequence. The last line should be `Self-test passed. ...`. It never opens a COM port, connects to Flight Stand, or sends frames to hardware; passing does not prove the hardware path works.

## 6. No license: verify the CAN link and Node ID (no arming)

With the propeller removed and every program that could hold the port closed:

```powershell
.\dronecan.cmd --probe-can
```

With no extra options it only listens for 5 seconds. It does not connect to Flight Stand, needs no license, sends no throttle, and **does not allocate a Node ID**. It prints the `341` mode and health plus the `1034` rate and longest gap. A `NodeStatus (341)` heartbeat alone does not prove that the ESC is sending `1034`.

### The ESC is still in the bootloader

Add `--wake-esc`. Temporary Node ID allocation is now **on by default**, so no `--allocate-node-id` is needed:

```powershell
.\dronecan.cmd --probe-can --wake-esc
```

- During startup `--wake-esc` sends zero throttle only, so AM32 leaves the bootloader; the allocator handles the same device requesting an ID again from the main firmware.
- After an `OPERATIONAL` heartbeat, the probe reads `TELEM_RATE` (when the firmware provides it) and compares a 5-second window with continuous zero throttle against a 5-second window without `1030`. Look at `With zero 1030`, `Without 1030`, the longest gap, and the final state.
- It sends no arming and no nonzero throttle, and writes no ESC parameters.
- `--probe-seconds 20` lengthens each measurement window (5–60 seconds).

### Three ways to choose the Node ID

| Form | Behaviour |
| --- | --- |
| Default (`--bench-test`, `--wake-esc`, `--enable-control`) | Allocate a temporary ID (usually `125`) when the ESC is anonymous; no ESC parameters are written |
| `--allocate-node-id 124` | Allocate `124` (1–125, and different from `--controller-node-id`) |
| `--no-allocation` | Never allocate; abort immediately if an anonymous requester is present |

The allocator only makes sense on a single-ESC bench. It stops if it sees multiple requesters or another allocator already on the bus, and never grabs an ID. An ESC already using `124` is not reallocated; if only nodes on other IDs are visible, the script stops rather than forcing a change. An ID seen before a power cycle is not evidence of the current ID.

`--esc-node-id` only **filters an existing node**; it does not allocate. Use it when the ESC has a fixed ID but the script cannot confirm its identity automatically.

## 7. No license: one supervised bench run

`--bench-test` controls one ESC directly over USB-CAN with no Flight Stand connection. **Flight Stand bench safety limits are not active.** Remove the propeller, secure the motor, verify the independent power cutoff and the ESC's command-loss stop, fully exit DroneCAN GUI, and keep only the ESC under test on the bus.

These are two separate runs. `ARM` and `SPIN` are confirmation words to type at the script prompt, not command-line arguments. Press Enter at the prompt without typing the confirmation to cancel before the CAN port opens.

### Step 1: `ARM` — zero-throttle arming check

Run from the script directory:

```powershell
uv run .\dronecan_esc.py --bench-test --throttle-percent 0 --duration 1
```

At `Type ARM ...`, confirm the bench is safe and clear, then type `ARM` and press Enter. This arms the ESC but keeps throttle at zero throughout. Wait for the script to finish normally and return to PowerShell. Verify that the motor did not move and the summary reports a peak of `0 RPM`. If the motor moves or the script reports an error, stop and disconnect power instead of proceeding to step 2.

### Step 2: `SPIN` — timed spin test

Only after step 1 passes, start a separate run:

```powershell
uv run .\dronecan_esc.py --bench-test --throttle-percent 5 --duration 3
```

At `Type SPIN ...`, check the requested throttle, duration, and printed ceilings. Type `SPIN` and press Enter only when the bench is safe and clear. Do not help the motor start by hand. Verify that it has stopped at the end of the test.

Once the test sends a nonzero throttle command, the first subsequent nonzero RPM report starts countdown messages such as `Throttle test: 2.7 s remaining.`, updated about once per second. They show the time left in the original `--duration` window; **the timer does not restart when the motor begins moving**. If no nonzero RPM is reported, the run still ends on time without a countdown. A single nonzero RPM report is not proof of sustained rotation.

### Adjust throttle and duration

| Option | Purpose |
| --- | --- |
| `--throttle-percent` | Requested throttle from `0` to the effective ceiling. This is a percentage of `RawCommand`, not of RPM or power. |
| `--duration` | Requested test window, from `0.1` seconds to the configured ceiling. Includes the ramp at up to 10 percentage points per second, but **excludes** the preceding 2-second arming hold at zero. |
| `--bench-max-throttle` | Bench throttle ceiling, greater than 0 and at most 100. Corresponds to `bench_max_throttle` in JSON. |
| `--bench-max-duration` | Bench duration ceiling, a finite number of seconds no less than `0.1`. Corresponds to `bench_max_duration` in JSON. |
| `--max-throttle` | An optional lower cap for this run. It does not raise the bench ceiling on its own. |

For example, to extend the window to 5 seconds while retaining the 5% command that spun the motor in the bench test:

```powershell
.\dronecan.cmd --bench-test --bench-max-duration 5 --throttle-percent 5 --duration 5
```

If the JSON already permits 5 seconds, omit `--bench-max-duration 5`. To request a higher throttle, check the ceiling first and then supply the actual `--throttle-percent`. **Verify the ratings of the motor, ESC, power supply, and fixture first. Increase one variable at a time, and do not treat a configured ceiling as a recommended test value.**

> On this AM32 bench, the motor vibrated at 3%, with a reported peak near `200 RPM` but no sustained rotation. It spun during the 5% / 3-second test. This does not establish a startup threshold for other motors.

### Startup sequence and protections

1. Discover the ESC; allocate a temporary ID when it is anonymous (`--no-allocation` disables this).
2. Send disarmed status and zero throttle, then wait for an `OPERATIONAL` heartbeat and live `1034`.
3. **Wait for 2 seconds of gap-free `1034`** (`BENCH_SETTLE_SECONDS`) before arming; abort without arming if it is not steady within 10 seconds.
4. Hold zero throttle for 2 seconds, then start the `--duration` window and ramp toward the requested throttle. At the deadline, end the test and make a best-effort attempt to send disarmed status and zero throttle.
5. During the run, abort and best-effort send disarmed + zero if the `341` heartbeat times out, the mode or health is unsafe, `1034` is older than 250 ms, the error count changes, the ESC reports motion at zero throttle, or the command loop stalls.

On this AM32 setup a roughly 330 ms `1034` gap was observed about a second after the main firmware started. The settle check in step 3 accommodates that startup transient. **Changing the bench throttle or duration ceiling does not change the 250 ms telemetry protection.**

After a timeout or `Ctrl+C` the script best-effort sends disarmed and zero throttle; if the motor does not stop, cut power with the independent emergency stop.

## 8. With a license: telemetry first, then manual control

Keep Flight Stand open. **Read-only mode** sends no throttle and does not allocate a Node ID:

```powershell
.\dronecan.cmd
```

After `Connected in Flight Stand Hardware`, find `DroneCAN ESC (COM28, index 0)` under **Hardware** and check voltage, RPM, and the other telemetry. The raw serial port `COM28` is not this external board even though it appears in Hardware; do not attach it manually as Tyto hardware. Read-only mode has no throttle output.

Once telemetry looks right, press `Ctrl+C` to stop the read-only bridge. **Keep the propeller off**, then start control mode:

```powershell
.\dronecan.cmd --enable-control
```

1. Under **Powertrain Mappings**, select the matching powertrain and map its main **ESC/Throttle** output to `DroneCAN ESC (COM28, index 0)`; map voltage, current, and RPM as needed. Keep thrust and torque mapped to the test stand sensors, and review **Safety Limits**.
2. In **Manual Control** (advanced mode: **Controls**), leave **Activate** off, set the target to **0%**, then enable **Activate** at **0%**. Increase throttle slowly only when the bench and people are clear.
3. Keep the terminal running while controlling. To finish, return to 0%, disable **Activate**, confirm the motor has stopped, then `Ctrl+C` the bridge. Verify safety cutoff and CAN-loss stop per the manufacturer's procedure; if the link dies the software cannot send zero throttle, so the ESC timeout and the independent emergency stop must cover it.

The bridge has no script-imposed run timer. When control interlocks permit, it passes through Flight Stand's `0–100%` targets by default, converted to `RawCommand`. Configure and verify **Safety Limits** in Flight Stand. To impose an additional cap for this run, add `--max-throttle` (for example, `--max-throttle 5`); this does not change Flight Stand's safety limits.

The JSON `bench_max_throttle` and `bench_max_duration` fields and the `--duration` option apply only to standalone tests, not to the Flight Stand bridge. Confirm `--rate-hz` against the ESC manual (default 20 Hz).

### Bridge parity: allocation, wake, and settle

`--enable-control` no longer needs a manual ID. Its startup order matches `--bench-test`:

1. Discover the ESC; allocate a temporary Node ID when it requests one (`--no-allocation` disables this, `--allocate-node-id 124` pins it).
2. Keep sending zero throttle `1030`; with `--send-arming`, also send `1100 Disarmed`. This also wakes an AM32 that is still in the bootloader, so `--esc-node-id` is no longer needed for that.
3. Wait for 2 seconds of gap-free `1034` (10-second limit) without registering a Flight Stand external board.
4. Close the temporary allocator, then register the external board under Flight Stand **Hardware**. Keep sending zero throttle (and `Disarmed` with `--send-arming`) while waiting for the Flight Stand API so an AM32 does not return to the bootloader because of a command gap. Enter the control loop only after registration.

If allocation times out, a second requester appears, the heartbeat is lost, or `1034` does not settle within 10 seconds, the bridge aborts without registering an output that could send throttle.

### If the ESC needs SendArming (for example this AM32)

Exit DroneCAN GUI first, then add `--send-arming` to the control command. You do not need to arm in the GUI, and you do not need to disable the ESC's `REQUIRE_ARMING` protection. This mode requires at least 10 Hz.

```powershell
.\dronecan.cmd --enable-control --send-arming --max-throttle 5
```

The bridge starts disarmed. While `1034` stays fresh and Flight Stand has not triggered a safety cutoff, disable **Activate**, set **0%**, then enable at **0%** and hold it for **at least 2 seconds** before any nonzero throttle is allowed. Moving the slider earlier restarts the sequence from output-off. Arming is not restored automatically after a safety cutoff, stale telemetry, or an interrupted bridge update; when communication works, the bridge sends `Disarmed` and zero throttle.

Verified on one AM32 ESC with a Flight Stand External I/O license: the external board stayed online, voltage telemetry updated, and manual throttle spun the motor. `--max-throttle 5` limits the bridge's throttle command, not RPM or power. Higher throttle and automated tests were not part of this check.

## 9. Moving to another PC

| Item | What to do on the new PC |
| --- | --- |
| Bridge files | Copy `dronecan_esc.py`, `dronecan.cmd`, `README.md`, and `README.en.md`. Do not copy the old `.venv`; install the matching Flight Stand version if you use the bridge, and recreate the Python environment. |
| Connection settings | You can copy your own `dronecan_esc.config.json`, but verify wiring and bench ceilings on the new PC. To update the COM port, for example, run `.\dronecan.cmd --port COM7 --save-config`. |
| External I/O license | Confirm it is active under **Setup → License** on the new PC. If the old key cannot be used there, ask Tyto about transferring or reissuing it; do not try to migrate a license by copying configuration. |
| Flight Stand UI settings | Record or screenshot **Powertrain Mappings, Safety Limits, output ranges, and limits** on the old PC. On the new PC, start read-only and re-check or remap against the external board name shown there; do not rely on old hardware IDs. Export old results with **Tests → Export** if you only need the data. |

For an offline PC, download the dependencies on a PC with the same Python version and Windows architecture, then copy the `wheels` directory along with the script (prepare the Python and Flight Stand installers in advance too):

```powershell
# Online PC (inside the bridge directory)
py -3.10 -m pip download --only-binary=:all: --dest .\wheels 'flightStand==3.0.2' 'dronecan==1.0.27' 'pyserial==3.5'
# New PC (with .venv already created)
& .\.venv\Scripts\python.exe -m pip install --no-index --find-links .\wheels 'flightStand==3.0.2' 'dronecan==1.0.27' 'pyserial==3.5'
```

Installing the Python dependencies offline does not activate Flight Stand; ask Tyto about offline licensing.

## FAQ

- **`External I/O is not licensed`**: activate External I/O first; the script does not open the CAN port at this point. The self-test, probe, and bench run need no license.
- **The port is missing or busy (`PermissionError(13, ...)`)**: check Device Manager and fully exit any DroneCAN GUI, second bridge, or serial tool holding the port. Two programs cannot share one port.
- **`Could not init SLCAN adapter, will retry` and then it continues**: common right after the adapter powers up, is released by a previous program, or re-enumerates over USB; the driver retries and recovers, so it is harmless. If retries keep failing, replug the adapter, try another USB port, and confirm nothing else holds the COM port.
- **`A DroneCAN node is requesting an ID`**: an anonymous ESC is on the bus but the current mode is not allocating. Drop `--no-allocation` or pin an ID with `--allocate-node-id 124`; do not expect a passive `--probe-can` to allocate.
- **`Unexpected anonymous DroneCAN Node ID request`**: an anonymous request arrived after startup allocation. The same ESC may have restarted, or another device may be on the bus. Keep the output inactive and check ESC power and the isolated CAN bus; setting `--esc-node-id` does not fix this. `Unexpected addressed DroneCAN node IDs` instead lists other identified nodes seen on the bus.
- **`Requested node ... but already addressed CAN nodes are ...`**: the requested ID does not match the nodes on the bus. The script will not force a change; use the actual ID or drop the filter.
- **Only `NodeStatus`, no `1034`**: AM32 may still be in the bootloader. Use `--probe-can --wake-esc`, or `--enable-control` directly (it keeps sending zero throttle to wake the ESC). If that fails, confirm the actual **Node ID** and `esc_index` from the manufacturer's documentation.
- **Low throttle only vibrates (`1034` reports a few hundred RPM)**: a reported peak does not establish sustained rotation. Stop and disconnect power, then check phase connections, mechanical binding, and the ESC's motor settings. Do not troubleshoot a stall by increasing throttle or running it longer.
- **`did not stay steady for 2 s`**: `1034` still had gaps inside the settle window, so the script did not arm. Check power, CAN termination, and `TELEM_RATE`, or share the output of `--probe-can --wake-esc --probe-seconds 20`; do not loosen the feedback protection.
- **Bench request is rejected as over the limit**: check `bench_max_throttle`, `bench_max_duration`, and any per-run `--max-throttle` cap. The defaults are 5% and 3 seconds without a configuration. Raising a ceiling does not change the requested run values or affect the bridge.
- **Connected but it will not spin**: confirm you are in `--enable-control` mode, complete output-off → 0% → enable-at-0%, and make sure Flight Stand has not triggered a safety cutoff. Check the ESC manual for its `RawCommand` rate and arming requirements; the bridge never bypasses arming or clears a safety cutoff.
