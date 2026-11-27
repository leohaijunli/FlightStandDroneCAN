# /// script
# requires-python = ">=3.10"
# dependencies = ["flightStand==3.0.2", "dronecan==1.0.27", "pyserial==3.5"]
# ///
"""Use one DroneCAN ESC on Windows (SLCAN) with Flight Stand 3.0.x or in a standalone bench test."""

import argparse
from contextlib import suppress
import json
import math
from pathlib import Path
import sys
import time

import dronecan
import grpc
from FlightStand import flight_stand_api_v1_pb2 as fs
from FlightStand import flight_stand_api_v1_pb2_grpc as fs_grpc


CORE_ADDRESS = "127.0.0.1:50051"
FEEDBACK_TIMEOUT = 2.5  # seconds; not a substitute for the ESC's own command-loss timeout
ARMING_FEEDBACK_TIMEOUT = 1.0  # Require fresh 1034 (not just a heartbeat) to arm.
ARMING_ZERO_HOLD = 2.0  # Seconds to hold zero input after the operator activates the output.
ARMING_MAX_UPDATE_GAP = 0.25  # Do not resume an armed output after the bridge stalls.
BENCH_FEEDBACK_TIMEOUT = 0.25  # Require live ESC telemetry throughout a standalone run.
BENCH_SETTLE_SECONDS = 2.0  # AM32 pauses 1034 once about 1 s after the app starts; wait it out before arming.
BENCH_SETTLE_LIMIT = 10.0
BENCH_MIN_DURATION = 0.1
BENCH_LIMIT_DEFAULTS = {"bench_max_throttle": 5.0, "bench_max_duration": 3.0}
RAW_FULL_SCALE = 8191
ESC = dronecan.uavcan.equipment.esc
ARMING_STATUS = dronecan.uavcan.equipment.safety.ArmingStatus
ALLOCATION = dronecan.uavcan.protocol.dynamic_node_id.Allocation
INPUTS = (fs.VOLTAGE_HV_INPUT, fs.CURRENT_HALL_CURRENT, fs.ROTATION_SPEED_FREQUENCY)


class BridgeError(RuntimeError):
    pass


CONFIG_FILENAME = "dronecan_esc.config.json"
CONFIG_KEYS = ("port", "bitrate", "esc_index", "controller_node_id", "rate_hz", *BENCH_LIMIT_DEFAULTS)


def config_path(explicit=None):
    return Path(explicit).expanduser() if explicit else Path(__file__).resolve().with_name(CONFIG_FILENAME)


def read_config(parser, explicit, ignore, *, allow_missing=False):
    """Apply connection defaults and return bench limits separately from explicit CLI values."""
    if ignore:
        return {}
    path = config_path(explicit)
    if not path.exists():
        if explicit and not allow_missing:
            parser.error(f"config file not found: {path}")
        return {}
    try:
        settings = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as error:
        parser.error(f"cannot read {path}: {error}")
    if not isinstance(settings, dict):
        parser.error(f"{path} must contain a JSON object")
    if unknown := sorted(set(settings) - set(CONFIG_KEYS)):
        parser.error(f"unknown keys in {path}: {', '.join(unknown)}")
    bench_limits = {key: settings.pop(key) for key in BENCH_LIMIT_DEFAULTS if key in settings}
    parser.set_defaults(**settings)
    return bench_limits


def write_config(args):
    path = config_path(args.config)
    settings = {key: getattr(args, key) for key in CONFIG_KEYS}
    path.write_text(json.dumps(settings, indent=2) + "\n", encoding="utf-8")
    print(f"Saved connection settings and bench limits to {path}. Command-line options still override them.")


def allocation_target(args):
    """None disables temporary allocation, 0 selects an ID automatically, and a number pins it."""
    if args.no_allocation:
        return None
    if args.allocate_node_id is not None:
        return args.allocate_node_id
    waking = args.bench_test or args.wake_esc
    bridging = not (args.probe_can or args.bench_test or args.self_test) and args.enable_control
    return 0 if waking or bridging else None


class EscMonitor:
    def __init__(self, node):
        self.status = {}  # (node ID, ESC index) -> (message, monotonic receive time, UTC ns)
        self.node_status = {}  # node ID -> (heartbeat, monotonic receive time)
        self.named_sources = set()
        self.command_sender = None
        self.allocation_sender = None
        self.last_allocation_request = -math.inf
        self.allocation_claims = {}  # first six UID bytes -> preferred node ID
        node.add_transfer_hook(self.on_transfer)
        node.add_handler(ESC.Status, self.on_status)
        node.add_handler(dronecan.uavcan.protocol.NodeStatus, self.on_node_status)
        node.add_handler(ESC.RawCommand, self.on_command)
        node.add_handler(ESC.RPMCommand, self.on_command)
        node.add_handler(ARMING_STATUS, self.on_command)
        node.add_handler(ALLOCATION, self.on_allocation)

    @property
    def allocation_requested(self):
        return self.last_allocation_request != -math.inf

    def on_transfer(self, transfer):
        if transfer.direction == "rx" and transfer.source_node_id:
            self.named_sources.add(transfer.source_node_id)

    def on_status(self, event):
        key = (event.transfer.source_node_id, int(event.message.esc_index))
        self.named_sources.add(key[0])
        self.status[key] = (event.message, time.monotonic(), time.time_ns())

    def on_node_status(self, event):
        self.named_sources.add(event.transfer.source_node_id)
        self.node_status[event.transfer.source_node_id] = (event.message, time.monotonic())

    def on_command(self, event):
        self.command_sender = event.transfer.source_node_id

    def on_allocation(self, event):
        if event.transfer.source_node_id:
            self.allocation_sender = event.transfer.source_node_id
        else:
            self.last_allocation_request = time.monotonic()
            msg = event.message
            if msg.first_part_of_unique_id:
                self.allocation_claims[msg.unique_id.to_bytes()] = int(msg.node_id)

    def find_esc(self, index, node_id, allow_heartbeat_only):
        matches = [key for key in self.status if key[1] == index and (node_id is None or key[0] == node_id)]
        if len(matches) == 1:
            return matches[0]
        if len(matches) > 1:
            raise BridgeError(f"Multiple ESCs report index {index}; connect only the test ESC.")
        if allow_heartbeat_only and node_id in self.node_status and not self.status:
            return node_id, index
        if self.allocation_requested and not self.node_status:
            raise BridgeError("A DroneCAN node is requesting an ID. Use the manufacturer's fixed Node ID setup or a single external allocator.")
        raise BridgeError(
            f"No matching DroneCAN ESC Status (1034) for index {index}. "
            f"ESCs heard (node ID, index): {sorted(self.status)}; NodeStatus from: {sorted(self.node_status)}. "
            "If your ESC does not send 1034, control requires its verified --esc-node-id."
        )

    def conflict(self, key, controller_id, *, allow_pending_allocation=False):
        if self.command_sender is not None:
            return f"Another controller is sending ESC commands or arming status (node {self.command_sender})."
        if self.allocation_sender is not None:
            return f"Another DroneCAN allocator is active (node {self.allocation_sender})."
        if controller_id in self.named_sources:
            return f"DroneCAN node ID {controller_id} is already in use; choose another --controller-node-id."
        if any(other != key for other in self.status):
            return "More than one ESC detected. This bridge requires an isolated single-ESC bus."
        if other_nodes := sorted(self.named_sources - {key[0]}):
            return f"Unexpected addressed DroneCAN node IDs {other_nodes} (selected ESC node {key[0]}). Check the single-ESC bus."
        if self.allocation_requested and not allow_pending_allocation:
            return (f"Unexpected anonymous DroneCAN Node ID request (ESC node {key[0]} may have restarted). "
                    "Check ESC power and the single-ESC bus before restarting.")
        return None

    def check_feedback(self, key, now):
        status = self.status.get(key)
        last_seen = status[1] if status else self.node_status.get(key[0], (None, -math.inf))[1]
        if now - last_seen > FEEDBACK_TIMEOUT:
            raise BridgeError(f"Lost DroneCAN feedback from ESC node {key[0]}; stopping the bridge.")
        return status


class BenchAllocator:
    """Temporary classic-CAN allocation for one ESC on an isolated bench bus."""

    def __init__(self, node, monitor, args, target, known_device=None):
        known_id, known_uid = known_device or (None, None)
        allowed_sources = {known_id} if known_device else set()
        if monitor.named_sources != allowed_sources or monitor.command_sender is not None or monitor.allocation_sender is not None:
            raise BridgeError("Cannot start a second allocator or allocate on a bus with another addressed node.")
        if known_device:
            # An addressed bootloader may lose its volatile address when it jumps to the application.
            # Reserve its existing ID only for the same 128-bit hardware UID read via GetNodeInfo.
            if not 1 <= known_id <= 125 or known_id == args.controller_node_id or len(known_uid) != 16 or not any(known_uid):
                raise BridgeError("Could not verify an identity for allocation across the firmware restart.")
            self.prefix, preferred = known_uid[:6], known_id
            if set(monitor.allocation_claims) - {self.prefix}:
                raise BridgeError("Another anonymous requester appeared; temporary allocation aborted.")
        else:
            if len(monitor.allocation_claims) != 1:
                raise BridgeError("Temporary allocation requires exactly one anonymous ESC requester.")
            self.prefix, preferred = next(iter(monitor.allocation_claims.items()))
        if len(self.prefix) != 6 or preferred > 125:
            raise BridgeError("Unsupported classic-CAN Node ID allocation request.")

        if target:
            target_id = target
        else:
            first = preferred or 125
            candidates = (*range(first, 126), *range(first - 1, 0, -1))
            target_id = next(candidate for candidate in candidates if candidate != args.controller_node_id)
        if args.esc_node_id is not None and args.esc_node_id != target_id:
            raise BridgeError(f"Dynamic allocation would use node {target_id}, not --esc-node-id {args.esc_node_id}; omit the filter or specify the allocation ID.")
        self.key = (target_id, args.esc_index)
        self.node = node
        self.monitor = monitor
        self.local_id = args.controller_node_id
        self.uid = known_uid
        self.partial = b""
        self.preferred = preferred
        self.last_part = -math.inf
        self.last_grant = -math.inf
        self.handler = node.add_handler(ALLOCATION, self.on_request)

    def on_request(self, event):
        if event.transfer.source_node_id != 0:
            return
        if conflict := self.monitor.conflict(self.key, self.local_id, allow_pending_allocation=True):
            raise BridgeError(conflict)
        if self.uid is None and self.monitor.named_sources:
            raise BridgeError("An addressed node appeared before allocation; no ID granted.")
        if self.monitor.allocation_claims.keys() != {self.prefix}:
            raise BridgeError("Another anonymous requester appeared; temporary allocation aborted.")

        now = time.monotonic()
        msg = event.message
        part = msg.unique_id.to_bytes()
        if msg.first_part_of_unique_id:
            self.partial = part
            self.preferred = int(msg.node_id)
            # AM32 may request again after passing from bootloader to application.
            self.monitor.node_status.pop(self.key[0], None)
            self.monitor.status.pop(self.key, None)
        elif (msg.node_id == self.preferred and now - self.last_part <= msg.FOLLOWUP_TIMEOUT_MS / 1000
              and (len(self.partial), len(part)) in ((6, 6), (12, 4))):
            self.partial += part
        else:
            return

        self.last_part = now
        complete = len(self.partial) == 16
        if complete and self.uid is not None and self.partial != self.uid:
            raise BridgeError("A different ESC requested the allocated ID; temporary allocation aborted.")
        reply = ALLOCATION(node_id=self.key[0] if complete else 0)
        reply.unique_id.from_bytes(self.partial)
        self.node.broadcast(reply)
        if complete:
            self.uid = self.partial
            self.partial = b""
            self.last_grant = now
            print(f"Temporarily assigned DroneCAN node ID {self.key[0]}; waiting for the ESC heartbeat.", flush=True)

    def close(self):
        self.handler.remove()


class Throttle:
    """Require an inactive zero, then Activate at zero before accepting throttle."""

    def __init__(self, cap, zero_hold=0.0):
        self.cap = cap
        self.cap_raw = int(cap * RAW_FULL_SCALE / 100)
        self.zero_hold = zero_hold
        self.saw_inactive_zero = False
        self.enabled = False
        self.activated_at = 0.0
        self.percent = 0.0
        self.last_update = None

    def update(self, target, inhibited, now):
        gap = 0.0 if self.last_update is None else max(0.0, now - self.last_update)
        dt = min(0.1, gap)
        self.last_update = now
        if self.zero_hold and gap >= ARMING_MAX_UPDATE_GAP:
            self.enabled = self.saw_inactive_zero = False
        if inhibited or target is None or not math.isfinite(target.target_value):
            self.enabled = self.saw_inactive_zero = False
        elif not target.active:
            self.enabled = False
            self.saw_inactive_zero = target.target_value == 0
        elif not self.enabled:
            self.enabled = self.saw_inactive_zero and target.target_value == 0
            self.saw_inactive_zero = False
            if self.enabled:
                self.activated_at = now

        # If the operator advances the throttle too soon, require a new zero/Activate sequence.
        if self.enabled and now - self.activated_at < self.zero_hold and target.target_value != 0:
            self.enabled = False

        if not self.enabled or target.target_value <= 0:
            self.percent = 0.0
        else:
            desired = min(target.target_value, self.cap)
            # Also honor any slower rate limit requested by Flight Stand. Stopping is immediate.
            rate = min(10.0, target.rate_limit_per_second) if target.rate_limit_per_second > 0 else 10.0
            limit = dt * rate
            self.percent += max(-limit, min(limit, desired - self.percent))
        return min(self.cap_raw, round(self.percent * RAW_FULL_SCALE / 100)), self.enabled


def broadcast_command(node, index, raw):
    node.broadcast(ESC.RawCommand(cmd=[0] * index + [raw]))


def broadcast_arming(node, armed):
    msg = ARMING_STATUS()
    msg.status = msg.STATUS_FULLY_ARMED if armed else msg.STATUS_DISARMED
    node.broadcast(msg)


def sample(signal_name, value, timestamp_ns, active=True):
    valid = math.isfinite(value)
    result = fs.Sample(signal_name=signal_name, value=value if valid else 0, active=active and valid)
    result.sample_time.FromNanoseconds(timestamp_ns)
    return result


def describe_heartbeat(msg):
    mode = {0: "OPERATIONAL", 1: "INITIALIZATION", 2: "MAINTENANCE", 3: "SOFTWARE_UPDATE", 7: "OFFLINE"}.get(msg.mode, "RESERVED")
    health = ("OK", "WARNING", "ERROR", "CRITICAL")[msg.health]
    return f"mode={mode} ({msg.mode}), health={health} ({msg.health}), uptime={msg.uptime_sec}s, vendor_status={msg.vendor_specific_status_code}"


def discover_esc(args, node, monitor):
    node.spin(timeout=3.0)
    if monitor.allocation_sender is not None:
        raise BridgeError(f"Another DroneCAN allocator is active (node {monitor.allocation_sender}).")
    target = allocation_target(args)
    if monitor.allocation_requested and not monitor.named_sources:
        if target is None:
            raise BridgeError("A DroneCAN node is requesting an ID. On an isolated single-ESC bus, remove --no-allocation or use --allocate-node-id.")
        allocator = BenchAllocator(node, monitor, args, target)
        print("One anonymous ESC found; providing temporary Node ID allocation.", flush=True)
        return allocator.key, allocator
    if target and monitor.named_sources and target not in monitor.named_sources:
        raise BridgeError(f"Requested node {target}, but already addressed CAN nodes are {sorted(monitor.named_sources)}. No ID was reassigned.")
    key = monitor.find_esc(args.esc_index, target or args.esc_node_id, allow_heartbeat_only=True)
    return key, None


def wait_for_operational(node, monitor, key, args, interval, keepalive, allocator=None):
    """Hold zero throttle until the ESC is operational and 1034 has been steady for BENCH_SETTLE_SECONDS."""
    print(f"Waiting for {BENCH_SETTLE_SECONDS:g} s of steady ESC Status (1034) before enabling control.", flush=True)
    limit = time.monotonic() + BENCH_SETTLE_LIMIT
    previous = clean_since = None
    while (now := time.monotonic()) < limit:
        if conflict := monitor.conflict(key, args.controller_node_id, allow_pending_allocation=allocator is not None):
            raise BridgeError(conflict)
        heartbeat, received = monitor.node_status.get(key[0], (None, -math.inf))
        if allocator is not None and (allocator.uid is None or allocator.partial
                                      or heartbeat is None or received < allocator.last_grant):
            # No commands until the allocated node is heard, including after the bootloader handoff.
            previous = clean_since = None
            node.spin(timeout=interval)
            continue
        if heartbeat is None or now - received > FEEDBACK_TIMEOUT:
            raise BridgeError(f"ESC node {key[0]}: heartbeat lost while waiting for steady telemetry.")
        if heartbeat.health != heartbeat.HEALTH_OK or heartbeat.mode not in (
                heartbeat.MODE_MAINTENANCE, heartbeat.MODE_INITIALIZATION, heartbeat.MODE_OPERATIONAL):
            raise BridgeError(f"ESC node {key[0]}: {describe_heartbeat(heartbeat)} while waiting for steady telemetry.")
        status = monitor.status.get(key)
        granted = allocator is None or (allocator.uid is not None and status is not None and status[1] >= allocator.last_grant)
        if heartbeat.mode == heartbeat.MODE_OPERATIONAL and granted and status is not None and now - status[1] <= BENCH_FEEDBACK_TIMEOUT:
            if previous is not None and status[1] - previous > BENCH_FEEDBACK_TIMEOUT:
                clean_since = None  # A pause ended here; the clean window starts over.
            previous = status[1]
            clean_since = status[1] if clean_since is None else clean_since
            if now - clean_since >= BENCH_SETTLE_SECONDS:
                return status
        else:
            previous = clean_since = None
        keepalive()
        node.spin(timeout=interval)
    raise BridgeError(f"ESC Status (1034) did not stay steady for {BENCH_SETTLE_SECONDS:g} s; control was not enabled.")


def read_node_info(node, node_id):
    replies = []
    node.request(dronecan.uavcan.protocol.GetNodeInfo.Request(), node_id, replies.append, timeout=1.0)
    end = time.monotonic() + 1.2
    while not replies and (remaining := end - time.monotonic()) > 0:
        node.spin(timeout=min(0.1, remaining))
    if not replies or replies[0] is None or replies[0].transfer.source_node_id != node_id:
        raise BridgeError(f"No GetNodeInfo reply from node {node_id}; cannot verify the bootloader before wake.")
    return replies[0].response


def probe_addressed_esc(args, node, monitor):
    key, allocator = discover_esc(args, node, monitor)

    def heartbeat_at(now):
        if conflict := monitor.conflict(key, args.controller_node_id, allow_pending_allocation=allocator is not None):
            raise BridgeError(conflict)
        heartbeat, received = monitor.node_status.get(key[0], (None, -math.inf))
        if now - received > FEEDBACK_TIMEOUT:
            return None
        if allocator is not None and (allocator.uid is None or received < allocator.last_grant):
            return None
        return heartbeat

    try:
        initial_heartbeat = heartbeat_at(time.monotonic())
        if allocator is not None or args.wake_esc:
            node.node_info.name = "com.tytorobotics.flightstand.probe"
            node.mode = dronecan.uavcan.protocol.NodeStatus().MODE_OPERATIONAL
            node.node_id = args.controller_node_id
        if args.wake_esc:
            if (allocator is None and allocation_target(args) is not None and initial_heartbeat is not None
                    and initial_heartbeat.mode == initial_heartbeat.MODE_MAINTENANCE):
                info = read_node_info(node, key[0])
                name = info.name.to_bytes().decode(errors="replace")
                if not name.startswith("AM32_BOOTLOADER_"):
                    raise BridgeError(f"Node {key[0]} ({name}) is not a recognized AM32 bootloader; wake cancelled.")
                allocator = BenchAllocator(node, monitor, args, allocation_target(args),
                                           known_device=(key[0], info.hardware_version.unique_id.to_bytes()))
            print("Waiting for operational firmware; sending only zero throttle during startup. No arming.", flush=True)
        else:
            print("Checking the temporary ID and listening for telemetry; no arming or throttle will be sent.", flush=True)

        deadline = time.monotonic() + 10.0
        phase = None
        arrivals = []
        command_times = []
        blocks = []
        heartbeats = []

        def observe(event):
            if phase is not None and (event.transfer.source_node_id, int(event.message.esc_index)) == key:
                arrivals.append((time.monotonic(), getattr(event.transfer, "transfer_id", None)))

        def note_heartbeat(event):
            if event.transfer.source_node_id == key[0]:
                heartbeats.append(time.monotonic())

        def block(function, *arguments, **keywords):
            started = time.monotonic()
            try:
                return function(*arguments, **keywords)
            finally:
                blocks.append((time.monotonic() - started, started))

        def summarize(label):
            count = len(arrivals)
            window = f"{args.probe_seconds:g} s"
            print(f"{label}: {count} ESC Status (1034) messages in {window}.", flush=True)
            if count < 2:
                return
            times = [stamp for stamp, _ in arrivals]
            ids = [transfer_id for _, transfer_id in arrivals]
            gaps = [later - earlier for earlier, later in zip(times, times[1:])]
            index = max(range(len(gaps)), key=gaps.__getitem__)
            span = times[-1] - times[0]
            if span <= 0:
                print("  Timestamps were too close together to measure an interval.", flush=True)
                return
            buckets = (("under 15 ms", 0.0, 0.015), ("15-60 ms", 0.015, 0.060),
                       ("60-150 ms", 0.060, 0.150), ("150 ms or more", 0.150, math.inf))
            histogram = ", ".join(f"{name}: {sum(1 for gap in gaps if low <= gap < high)}" for name, low, high in buckets)
            print(f"  {(count - 1) / span:.1f} Hz between first and last; longest gap "
                  f"{gaps[index] * 1000:.0f} ms; last seen {(time.monotonic() - times[-1]) * 1000:.0f} ms ago.", flush=True)
            print(f"  Gap histogram: {histogram}.", flush=True)
            if blocks:
                longest = max(duration for duration, _ in blocks)
                overlap = max((duration for duration, begin in blocks
                               if begin <= times[index + 1] and begin + duration >= times[index]), default=0)
                print(f"  Longest script block: {longest * 1000:.0f} ms; "
                      f"overlap with the longest gap: {overlap * 1000:.0f} ms.", flush=True)
            if None not in ids:
                skipped = sum((later - earlier - 1) % 32 for earlier, later in zip(ids, ids[1:]))
                across = (ids[index + 1] - ids[index] - 1) % 32
                print(f"  Transfer IDs: {skipped} skipped in total; {across} skipped across the longest gap "
                      f"({ids[index]} then {ids[index + 1]}).", flush=True)
                print("  Skipped IDs mean the ESC sent frames that did not arrive; zero skips mean the ESC sent none.", flush=True)
            if any(times[index] < stamp < times[index + 1] for stamp in heartbeats):
                print("  A NodeStatus (341) heartbeat arrived during the longest gap, so the ESC main loop was still running.", flush=True)

        def show_rate(event):
            if event is not None and event.response.name.to_bytes() == b"TELEM_RATE":
                from dronecan.transport import get_active_union_field
                if get_active_union_field(event.response.value) == "integer_value":
                    print(f"ESC parameter TELEM_RATE: {event.response.value.integer_value} Hz (read only).", flush=True)

        node.add_handler(ESC.Status, observe)
        node.add_handler(dronecan.uavcan.protocol.NodeStatus, note_heartbeat)
        interval = 1 / args.rate_hz if args.wake_esc else 0.1
        while True:
            now = time.monotonic()
            if now >= deadline:
                if phase != "zero":
                    break
                summarize("With zero 1030")
                max_tx_gap = max((t1 - t0 for t0, t1 in zip(command_times, command_times[1:])), default=0)
                print(f"Zero commands submitted: {len(command_times)}, longest send interval {max_tx_gap * 1000:.0f} ms.", flush=True)
                phase = "quiet"
                arrivals.clear()
                deadline = now + args.probe_seconds
                print(f"Observing for {args.probe_seconds:g} seconds without sending 1030 or arming.", flush=True)
            heartbeat = heartbeat_at(now)
            if args.wake_esc and phase != "quiet" and heartbeat is not None:
                if heartbeat.health != heartbeat.HEALTH_OK or heartbeat.mode not in (
                        heartbeat.MODE_MAINTENANCE, heartbeat.MODE_INITIALIZATION, heartbeat.MODE_OPERATIONAL):
                    raise BridgeError(f"ESC node {key[0]}: {describe_heartbeat(heartbeat)}; stopping the zero-throttle probe.")
                if phase is None and heartbeat.mode == heartbeat.MODE_OPERATIONAL:
                    phase = "zero"
                    deadline = now + args.probe_seconds
                    print(f"Operational heartbeat. Measuring for {args.probe_seconds:g} seconds with zero throttle, no arming.", flush=True)
                    # Empty Value means read, not write. This service does not request ESC Status.
                    param = dronecan.uavcan.protocol.param.GetSet.Request(name="TELEM_RATE")
                    node.request(param, key[0], show_rate, timeout=1.0)
                block(broadcast_command, node, key[1], 0)
                if phase == "zero":
                    command_times.append(time.monotonic())
            if (wait := min(interval, deadline - time.monotonic())) > 0:
                block(node.spin, timeout=wait)

        if phase == "quiet":
            summarize("Without 1030")
        if heartbeat_at(time.monotonic()) is None:
            raise BridgeError(f"No recent NodeStatus (341) received from node {key[0]}; the temporary ID was not confirmed online.")
        print(f"Confirmed DroneCAN node ID {key[0]} from its heartbeat.", flush=True)
        return key
    finally:
        if allocator is not None:
            allocator.close()


def probe_can(args):
    """Probe CAN with no arming or nonzero throttle and no Flight Stand connection."""
    addressed = args.allocate_node_id is not None or args.wake_esc
    description = " (with startup discovery)" if addressed else " for 5 seconds"
    print(f"Listening for DroneCAN on {args.port} at {args.bitrate} bit/s{description}.", flush=True)
    node = dronecan.make_node(f"slcan:{args.port}", node_id=None, bitrate=args.bitrate, auto_reopen=False,
                              catch_handler_exceptions=not addressed)
    try:
        monitor = EscMonitor(node)
        cadence = {}

        def measure_status(event):
            key = (event.transfer.source_node_id, int(event.message.esc_index))
            now = time.monotonic()
            count, first, previous, longest_gap = cadence.get(key, (0, now, now, 0.0))
            cadence[key] = (count + 1, first, now, max(longest_gap, now - previous))

        node.add_handler(ESC.Status, measure_status)
        if addressed:
            key = probe_addressed_esc(args, node, monitor)
        else:
            key = None
            node.spin(timeout=5.0)
        now = time.monotonic()
        node_ids = ", ".join(str(node_id) for node_id in sorted(monitor.node_status)) or "none"
        print(f"NodeStatus (341) heard from: {node_ids}.")
        for node_id, (msg, received) in sorted(monitor.node_status.items()):
            print(f"  Node {node_id}: {describe_heartbeat(msg)}, last seen {(now - received) * 1000:.0f} ms ago.")
        for (node_id, index), (msg, _, _) in sorted(monitor.status.items()):
            print(f"ESC Status (1034): node {node_id}, index {index}, {msg.voltage:g} V, {msg.current:g} A, {msg.rpm} RPM.")
            count, first, last, longest_gap = cadence[(node_id, index)]
            rate = f", {(count - 1) / (last - first):.1f} Hz, longest gap {longest_gap * 1000:.0f} ms" if last > first else ""
            print(f"  {count} messages{rate}; last seen {(now - last) * 1000:.0f} ms ago.")
        if monitor.command_sender is not None:
            print(f"Warning: another node ({monitor.command_sender}) sent an ESC command or arming status.")
        if not monitor.status:
            if key is not None and key in cadence:
                print(f"1034 was received earlier from node {key[0]}, index {key[1]}, but has not returned since the last ID request.")
                return
            if key is not None and not args.wake_esc:
                print("Node ID confirmed, but no ESC Status (1034) was seen. For AM32 in the bootloader, use --wake-esc to send zero throttle without arming.")
                return
            if monitor.node_status:
                raise BridgeError("CAN heartbeats received, but no ESC Status (1034) was seen.")
            if monitor.allocation_requested:
                raise BridgeError("Anonymous DroneCAN Node ID requests received, but no node has answered with a heartbeat. Check Node ID allocation.")
            raise BridgeError("No DroneCAN heartbeats or ESC Status received; check ESC power, wiring, bitrate, and node ID allocation.")
        monitor.find_esc(args.esc_index, key[0] if key else args.esc_node_id, allow_heartbeat_only=False)
        print("ESC telemetry was received on the CAN bus. Flight Stand was not contacted.")
    finally:
        node.close()


def bench_test(args):
    """Run one locally supervised, time-limited ESC test with no Flight Stand API."""
    if not sys.stdin.isatty():
        raise BridgeError("Bench test requires a local interactive terminal.")
    print(f"Standalone test on {args.port}, {args.bitrate} bit/s, ESC index {args.esc_index}.")
    print(f"Bench limits: {args.max_throttle:g}% command and {args.bench_max_duration:g} s test window.")
    if args.throttle_percent == 0:
        print(f"Zero-only check: sends arming and zero throttle, then observes for {args.duration:g} s. No nonzero throttle will be sent.")
    else:
        print(f"One run: up to {args.throttle_percent:g}% command for {args.duration:g} s, including the ramp.")
    print("Remove the propeller, secure the motor, isolate this ESC on CAN, and have a physical power cutoff ready.")
    print("Verify the ESC's CAN command-loss protection. Flight Stand safety limits are not active in this mode.")
    confirmation = "ARM" if args.throttle_percent == 0 else "SPIN"
    if input(f"Type {confirmation} only when the bench is safe and clear (Enter cancels): ").strip() != confirmation:
        print("Cancelled; no CAN port opened.")
        return

    node = dronecan.make_node(f"slcan:{args.port}", node_id=None, bitrate=args.bitrate, auto_reopen=False, catch_handler_exceptions=False)
    monitor = None
    allocator = None
    key = None
    controlling = False
    interval = 1 / args.rate_hz
    try:
        monitor = EscMonitor(node)
        key, allocator = discover_esc(args, node, monitor)

        def feedback(now):
            if conflict := monitor.conflict(key, args.controller_node_id, allow_pending_allocation=allocator is not None):
                raise BridgeError(conflict)
            status = monitor.status.get(key)
            heartbeat, received = monitor.node_status.get(key[0], (None, -math.inf))
            label = f"ESC node {key[0]}, index {key[1]}"
            if heartbeat is None:
                return None, f"{label}: no NodeStatus (341) heartbeat"
            if now - received > FEEDBACK_TIMEOUT:
                return None, (f"{label}: NodeStatus (341) heartbeat timed out (last seen {(now - received):.2f} s ago; "
                              f"limit {FEEDBACK_TIMEOUT:g} s; last {describe_heartbeat(heartbeat)})")
            if (heartbeat.health >= heartbeat.HEALTH_ERROR
                    or heartbeat.mode in (heartbeat.MODE_SOFTWARE_UPDATE, heartbeat.MODE_OFFLINE)):
                raise BridgeError(f"{label}: unsafe NodeStatus (341): {describe_heartbeat(heartbeat)}; bench test aborted.")
            if heartbeat.health != heartbeat.HEALTH_OK or heartbeat.mode != heartbeat.MODE_OPERATIONAL:
                return None, f"{label}: NodeStatus (341) not healthy/operational: {describe_heartbeat(heartbeat)}"
            if status is None:
                return None, f"{label}: no ESC Status (1034) telemetry yet"
            if now - status[1] > BENCH_FEEDBACK_TIMEOUT:
                return None, (f"{label}: ESC Status (1034) timed out (last seen {(now - status[1]) * 1000:.0f} ms ago; "
                              f"limit {BENCH_FEEDBACK_TIMEOUT * 1000:.0f} ms); NodeStatus (341) still healthy/operational")
            if not math.isfinite(status[0].voltage) or status[0].voltage <= 0:
                raise BridgeError(f"{label}: invalid ESC voltage telemetry; bench test aborted.")
            return status, None

        feedback(time.monotonic())
        node.node_info.name = "com.tytorobotics.flightstand.bench"
        node.mode = dronecan.uavcan.protocol.NodeStatus().MODE_OPERATIONAL
        node.node_id = args.controller_node_id

        def send(armed, raw):
            broadcast_arming(node, armed)
            broadcast_command(node, key[1], raw)

        print(f"ESC node {key[0]}, index {key[1]}: waiting for a heartbeat before sending disarmed + zero.", flush=True)
        start = time.monotonic()
        while True:
            now = time.monotonic()
            status, reason = feedback(now)
            if now - start >= (8.0 if allocator else 5.0):
                if allocator is not None and allocator.uid is None:
                    raise BridgeError("Dynamic Node ID allocation timed out; no arming or throttle command sent.")
                raise BridgeError(f"{reason or 'Feedback after node assignment could not be verified'} at startup; no arming or nonzero throttle sent.")
            last_heartbeat = monitor.node_status.get(key[0])
            assigned = allocator is None or (last_heartbeat is not None and last_heartbeat[1] >= allocator.last_grant and allocator.uid is not None)
            if status and assigned and controlling and (allocator is None or status[1] >= allocator.last_grant) and now - start >= 0.25:
                break
            if assigned and last_heartbeat is not None and now - last_heartbeat[1] <= FEEDBACK_TIMEOUT:
                controlling = True
                send(False, 0)
            node.spin(timeout=interval)

        status = wait_for_operational(node, monitor, key, args, interval, lambda: send(False, 0), allocator)
        if allocator:
            allocator.close()
            allocator = None
            monitor.last_allocation_request = -math.inf  # Any subsequent request now aborts, never re-arms.

        rpm_peak = 0
        current_peak = 0.0
        voltage_low = math.inf
        last_tick = time.monotonic()
        initial_errors = status[0].error_count

        def stage(seconds, percent, phase):
            nonlocal last_tick, rpm_peak, current_peak, voltage_low
            started = time.monotonic()
            end = started + seconds
            first_nonzero_at = next_countdown = None
            while (now := time.monotonic()) < end:
                if now - last_tick >= ARMING_MAX_UPDATE_GAP:
                    raise BridgeError("Command loop stalled; bench test aborted.")
                last_tick = now
                status, reason = feedback(now)
                if status is None:
                    raise BridgeError(f"{reason} during {phase}; bench test aborted.")
                msg = status[0]
                if msg.error_count != initial_errors:
                    raise BridgeError("ESC error count changed; bench test aborted.")
                if percent == 0 and msg.rpm != 0:
                    raise BridgeError("ESC reports motion at zero throttle; bench test aborted.")
                rpm_peak = max(rpm_peak, abs(msg.rpm))
                current_peak = max(current_peak, abs(msg.current))
                voltage_low = min(voltage_low, msg.voltage)
                # Ramp up at no more than 10 percentage points per second, then stop at the deadline.
                raw = int(min(percent, 10.0 * (now - started)) * RAW_FULL_SCALE / 100)
                send(True, raw)
                if raw and first_nonzero_at is None:
                    first_nonzero_at = time.monotonic()
                if (next_countdown is None and first_nonzero_at is not None
                        and status[1] > first_nonzero_at and msg.rpm != 0):
                    next_countdown = now  # Motion feedback starts the display, not the test timer.
                if next_countdown is not None and now >= next_countdown:
                    reported_at = time.monotonic()
                    if (remaining := end - reported_at) > 0:
                        display = f"{remaining:.1f}" if remaining >= 0.1 else "<0.1"
                        print(f"Throttle test: {display} s remaining.", flush=True)
                        next_countdown = reported_at + 1.0
                if (wait := min(interval, end - time.monotonic())) > 0:
                    node.spin(timeout=wait)

        print(f"1034 received ({status[0].voltage:g} V). Arming at zero for {ARMING_ZERO_HOLD:g} s. Ctrl+C to stop.", flush=True)
        stage(ARMING_ZERO_HOLD, 0, "zero-throttle arming")
        if args.throttle_percent == 0:
            print("Arming hold complete. Checking feedback at zero throttle.", flush=True)
            stage(args.duration, 0, "zero-throttle observation")
        else:
            print("Starting the timed throttle test.", flush=True)
            stage(args.duration, args.throttle_percent, "timed throttle test")
    finally:
        try:
            if allocator:
                allocator.close()
            # Best effort; a broken CAN link cannot carry a stop command.
            for _ in range(3):
                if not controlling or monitor.conflict(key, args.controller_node_id):
                    break
                with suppress(Exception):
                    send(False, 0)
                    node.spin(timeout=interval)
        finally:
            with suppress(Exception):
                node.close()
    print(f"Bench test ended. Peak reported speed: {rpm_peak} RPM; peak current: {current_peak:g} A; "
          f"lowest voltage: {voltage_low:g} V. Verify the motor has stopped.")


def run_loop(args, stub, node, monitor, key, signals, output_name):
    interval = 1 / args.rate_hz if output_name else 0.1
    rpc_timeout = 0.15
    next_tick = time.monotonic()
    throttle = Throttle(args.max_throttle, ARMING_ZERO_HOLD if args.send_arming else 0.0)
    last_status_ns = None

    while True:
        node.spin(timeout=max(0.0, next_tick - time.monotonic()))
        now = time.monotonic()
        if output_name and (conflict := monitor.conflict(key, args.controller_node_id)):
            raise BridgeError(conflict)
        status = monitor.check_feedback(key, now)
        samples = []
        if status and status[2] != last_status_ns:
            msg, _, last_status_ns = status
            values = (float(msg.voltage), float(msg.current), float(msg.rpm) * math.tau / 60)
            samples.extend(sample(signals[kind], value, last_status_ns) for kind, value in zip(INPUTS, values))

        if output_name:
            output = stub.GetOutput(fs.GetOutputRequest(name=output_name), timeout=rpc_timeout)
            core = stub.GetCore(fs.GetCoreRequest(), timeout=rpc_timeout)
            if output.closed or not output.signal_name or not core.license_feature_external_boards:
                raise BridgeError("The Flight Stand external ESC output is no longer available.")
            target = output.output_target if output.HasField("output_target") else None
            now = time.monotonic()
            status = monitor.check_feedback(key, now)
            fresh_status = status is not None and now - status[1] <= ARMING_FEEDBACK_TIMEOUT
            inhibited = core.HasField("cutoff_active") or (args.send_arming and not fresh_status)
            raw, active = throttle.update(target, inhibited, now)
            if args.send_arming:
                broadcast_arming(node, active)
            broadcast_command(node, key[1], raw)
            samples.append(sample(output.signal_name, 100 * raw / RAW_FULL_SCALE, time.time_ns(), active))

        if samples:
            stub.WriteExternalSamples(fs.WriteExternalSamplesRequest(samples=samples), timeout=rpc_timeout)
        next_tick += interval
        if next_tick < time.monotonic():
            next_tick = time.monotonic() + interval


def connect(args, stub):
    core = stub.GetCore(fs.GetCoreRequest(), timeout=2)
    if not core.license_feature_external_boards:
        raise BridgeError(
            "Flight Stand External I/O is not licensed. Activate it under Setup > License "
            "(request a key from support@tytorobotics.com). No CAN port was opened."
        )

    print(f"Listening on {args.port} at {args.bitrate} bit/s (discovery first; no throttle until the ESC is identified).", flush=True)
    node = dronecan.make_node(f"slcan:{args.port}", bitrate=args.bitrate, auto_reopen=False, catch_handler_exceptions=False)
    monitor = None
    allocator = None
    key = None
    board = None
    board_creation = None
    use_keepalive = args.enable_control or args.wake_esc
    commands_started = False
    interval = 1 / args.rate_hz
    next_keepalive = -math.inf
    try:
        monitor = EscMonitor(node)
        key, allocator = discover_esc(args, node, monitor)
        if use_keepalive and (conflict := monitor.conflict(
                key, args.controller_node_id, allow_pending_allocation=allocator is not None)):
            raise BridgeError(conflict)

        def keepalive():
            nonlocal commands_started, next_keepalive
            commands_started = True
            if args.send_arming:
                broadcast_arming(node, False)
            broadcast_command(node, key[1], 0)
            next_keepalive = time.monotonic() + interval

        if use_keepalive:
            node.node_info.name = "com.tytorobotics.flightstand.dronecan"
            node.mode = dronecan.uavcan.protocol.NodeStatus().MODE_OPERATIONAL
            node.node_id = args.controller_node_id
            wait_for_operational(node, monitor, key, args, interval, keepalive, allocator)
        else:
            monitor.check_feedback(key, time.monotonic())
        if allocator is not None:
            allocator.close()
            allocator = None
            monitor.last_allocation_request = -math.inf  # Any subsequent request now aborts, never re-arms.

        def check_registration_bus(now):
            if conflict := monitor.conflict(key, args.controller_node_id):
                raise BridgeError(conflict)
            monitor.check_feedback(key, now)

        def register(rpc, request, *, creates_board=False):
            nonlocal board_creation
            if not use_keepalive:
                return rpc(request, timeout=2)
            check_registration_bus(time.monotonic())
            pending = rpc.future(request, timeout=2)
            if creates_board:
                board_creation = pending
            # Keep servicing CAN on this thread while Flight Stand registers the board.
            # A gap in 1030 here can put an AM32 back in its bootloader.
            while not pending.done():
                now = time.monotonic()
                check_registration_bus(now)
                if now >= next_keepalive:
                    keepalive()
                node.spin(timeout=min(0.05, max(0.0, next_keepalive - time.monotonic())))
            return pending.result()

        display_name = f"DroneCAN ESC ({args.port}, index {key[1]})"
        outputs = [fs.ExternalOutput(output_type=fs.ESC, min_system_value=0, max_system_value=100)] if args.enable_control else []
        board = register(
            stub.CreateExternalBoard,
            fs.CreateExternalBoardRequest(
                external_inputs=[fs.ExternalInput(input_type=kind) for kind in INPUTS],
                external_outputs=outputs,
                identification={"displayName": display_name},
            ),
            creates_board=True,
        )
        inputs = register(stub.ListInputs, fs.ListInputsRequest()).inputs
        signals = {i.input_type: i.raw_signal_name for i in inputs if i.name.startswith(board.name + "/inputs/")}
        if not all(signals.get(kind) for kind in INPUTS):
            raise BridgeError("Could not find the new Flight Stand telemetry inputs.")

        output_name = None
        if args.enable_control:
            available = register(stub.ListOutputs, fs.ListOutputsRequest()).outputs
            output_name = next((o.name for o in available if o.name.startswith(board.name + "/outputs/") and o.output_type == fs.ESC), None)
            if not output_name:
                raise BridgeError("Could not find the new Flight Stand ESC output.")

        if use_keepalive:
            check_registration_bus(time.monotonic())
        print(f"Connected in Flight Stand Hardware: {display_name}; ESC node {key[0]}.", flush=True)
        if output_name:
            if args.max_throttle >= 100:
                print("Throttle passes through up to 100%; Flight Stand Safety Limits are the only cap. "
                      "Deactivate, set 0%, then Activate at 0%.", flush=True)
            else:
                print(f"Throttle capped at {args.max_throttle:g}% by this bridge; Flight Stand Safety Limits still apply. "
                      "Deactivate, set 0%, then Activate at 0%.", flush=True)
            if args.send_arming:
                print(f"Arming requires fresh ESC Status (1034); after Activate, hold 0% for {ARMING_ZERO_HOLD:g} seconds.", flush=True)
        else:
            print("Telemetry only. This mode never sends throttle. Ctrl+C to disconnect.", flush=True)
        run_loop(args, stub, node, monitor, key, signals, output_name)
    finally:
        if allocator is not None:
            with suppress(Exception):
                allocator.close()
        if commands_started and monitor is not None and key is not None and not monitor.conflict(key, args.controller_node_id):
            # Best effort only. For a lost bus or killed process the ESC must stop on its own timeout.
            if args.send_arming:
                with suppress(Exception):
                    broadcast_arming(node, False)
            with suppress(Exception):
                broadcast_command(node, key[1], 0)
                node.spin(timeout=0.05)
        with suppress(Exception):
            node.close()
        if board is None and board_creation is not None:
            # The server can finish creating the board even if CAN fails while we wait.
            with suppress(grpc.RpcError, grpc.FutureCancelledError, grpc.FutureTimeoutError):
                board = board_creation.result(timeout=2)
        if board is not None:
            with suppress(grpc.RpcError):
                stub.DisconnectBoard(fs.DisconnectBoardRequest(board_name=board.name), timeout=1)


def parse_args(argv=None):
    def allocated_id(value):
        try:
            node_id = int(value)
        except ValueError:
            node_id = 0
        if not 1 <= node_id <= 125:
            raise argparse.ArgumentTypeError("temporary Node ID must be 1–125")
        return node_id

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", metavar="PATH", help=f"JSON settings file (default: {CONFIG_FILENAME} next to this script)")
    parser.add_argument("--no-config", action="store_true", help="Ignore the settings file")
    parser.add_argument("--save-config", action="store_true",
                        help="Save connection settings and bench limits to the JSON file, then exit without running a test")
    parser.add_argument("--port", default="COM28", help="SLCAN serial port (default: COM28)")
    parser.add_argument("--bitrate", type=int, default=1000000, help="CAN bit rate (default: 1000000)")
    parser.add_argument("--esc-index", type=int, default=0, help="Index in the 1030 command (default: 0)")
    parser.add_argument("--esc-node-id", type=int, help="Filter by a currently addressed ESC node ID (volatile across power cycles)")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--enable-control", action="store_true", help="Register an ESC output and send 1030; default is telemetry only")
    mode.add_argument("--probe-can", action="store_true", help="Inspect ESC telemetry without Flight Stand; passive unless allocation or wake is requested")
    mode.add_argument("--self-test", action="store_true", help="Test the bridge in memory without Flight Stand or a CAN adapter")
    mode.add_argument("--bench-test", action="store_true", help="Run one time-limited motor test over CAN without Flight Stand")
    parser.add_argument("--no-allocation", action="store_true", help="Never assign a temporary Node ID automatically")
    parser.add_argument("--allocate-node-id", nargs="?", const=0, type=allocated_id, metavar="ID",
                        help="Assign a temporary ID 1–125 to one anonymous ESC; omit ID to choose automatically "
                             "(already the default for --bench-test, --wake-esc, and --enable-control)")
    parser.add_argument("--wake-esc", action="store_true", help="Send zero throttle to start AM32 main firmware without arming")
    parser.add_argument("--probe-seconds", type=float, default=5.0,
                        help="Measurement window for --probe-can with --wake-esc (5–60 seconds, default 5)")
    parser.add_argument("--send-arming", action="store_true", help="Send standard DroneCAN ArmingStatus under Flight Stand control (requires --enable-control and fresh 1034)")
    parser.add_argument("--controller-node-id", type=int, default=100, help="This bridge's own CAN node ID (default: 100)")
    parser.add_argument("--rate-hz", type=float, default=20, help="1030 command rate; check the ESC manual (default: 20)")
    parser.add_argument("--max-throttle", type=float, metavar="PERCENT",
                        help="One-run raw throttle cap (bridge default: 100; may only lower the bench limit)")
    bench = parser.add_argument_group("standalone bench options")
    bench.add_argument("--bench-max-throttle", type=float, metavar="PERCENT",
                       help="Bench throttle ceiling, greater than 0 and at most 100 percent "
                            f"(default: {BENCH_LIMIT_DEFAULTS['bench_max_throttle']:g}; can be saved)")
    bench.add_argument("--bench-max-duration", type=float, metavar="SECONDS",
                       help=f"Bench test-window ceiling in seconds (default: {BENCH_LIMIT_DEFAULTS['bench_max_duration']:g}; can be saved)")
    bench.add_argument("--throttle-percent", type=float, metavar="PERCENT",
                       help="Required for --bench-test: requested throttle within the bench limit; 0 arms at zero only")
    bench.add_argument("--duration", type=float, metavar="SECONDS",
                       help=f"Required for --bench-test: test window after the arming hold, including ramp "
                            f"({BENCH_MIN_DURATION:g} s to the configured ceiling)")

    pre = argparse.ArgumentParser(add_help=False)
    pre.add_argument("--config")
    pre.add_argument("--no-config", action="store_true")
    pre.add_argument("--self-test", action="store_true")
    pre.add_argument("--save-config", action="store_true")
    pre.add_argument("-h", "--help", action="store_true")
    known, _ = pre.parse_known_args(argv)
    # The self-test must stay hermetic, so a local settings file never applies to it.
    bench_limits = read_config(parser, known.config, known.no_config or known.self_test or known.help,
                               allow_missing=known.save_config)
    args = parser.parse_args(argv)

    if not 0 <= args.esc_index < 20 or args.bitrate <= 0:
        parser.error("ESC index must be 0–19 and bitrate must be positive")
    if not 1 <= args.controller_node_id <= 127 or (args.esc_node_id is not None and not 1 <= args.esc_node_id <= 127):
        parser.error("node IDs must be 1–127")
    if (args.enable_control or args.bench_test or args.wake_esc or args.allocate_node_id is not None) and args.esc_node_id == args.controller_node_id:
        parser.error("the ESC and bridge must have different node IDs")
    if args.send_arming and not args.enable_control:
        parser.error("--send-arming requires --enable-control")
    if args.no_allocation and args.allocate_node_id is not None:
        parser.error("--no-allocation cannot be combined with --allocate-node-id")
    if args.allocate_node_id is not None and args.self_test:
        parser.error("--allocate-node-id cannot be used with --self-test")
    if args.wake_esc and args.self_test:
        parser.error("--wake-esc cannot be used with --self-test")
    if not 5 <= args.probe_seconds <= 60:
        parser.error("--probe-seconds must be from 5 to 60")
    if args.probe_seconds != 5.0 and not args.probe_can:
        parser.error("--probe-seconds requires --probe-can")
    if args.allocate_node_id and args.allocate_node_id == args.controller_node_id:
        parser.error("the allocated ESC ID must be different from --controller-node-id")
    if args.allocate_node_id and args.esc_node_id not in (None, args.allocate_node_id):
        parser.error("--allocate-node-id ID and --esc-node-id must match when both specify an ID")
    if not 1 <= args.rate_hz <= 100:
        parser.error("--rate-hz must be 1–100 Hz")
    if (args.send_arming or args.bench_test) and args.rate_hz < 10:
        parser.error("arming modes require --rate-hz of at least 10 Hz")
    if args.max_throttle is not None and not 0 < args.max_throttle <= 100:
        parser.error("--max-throttle must be greater than 0 and at most 100 percent")
    if args.bench_test or args.save_config:
        for key, default in BENCH_LIMIT_DEFAULTS.items():
            if getattr(args, key) is None:
                setattr(args, key, bench_limits.get(key, default))
        if type(args.bench_max_throttle) not in (int, float) or not 0 < args.bench_max_throttle <= 100:
            parser.error("--bench-max-throttle (bench_max_throttle in JSON) must be a number greater than 0 and at most 100 percent")
        if (type(args.bench_max_duration) not in (int, float)
                or not BENCH_MIN_DURATION <= args.bench_max_duration <= sys.float_info.max):
            parser.error(f"--bench-max-duration (bench_max_duration in JSON) must be a finite number of at least {BENCH_MIN_DURATION:g} seconds")
    elif any(getattr(args, key) is not None for key in BENCH_LIMIT_DEFAULTS):
        parser.error("--bench-max-throttle and --bench-max-duration require --bench-test or --save-config")
    if args.save_config:
        try:
            write_config(args)
        except OSError as error:
            parser.error(f"cannot save settings: {error}")
        raise SystemExit(0)

    if args.max_throttle is None:
        args.max_throttle = 100.0  # No extra bridge restriction unless explicitly requested.
    if args.bench_test:
        args.max_throttle = min(args.max_throttle, args.bench_max_throttle)
        if args.throttle_percent is None or not 0 <= args.throttle_percent <= args.max_throttle:
            parser.error(f"--bench-test requires --throttle-percent from 0 to {args.max_throttle:g} (effective bench limit)")
        if args.duration is None or not BENCH_MIN_DURATION <= args.duration <= args.bench_max_duration:
            parser.error(f"--bench-test requires --duration from {BENCH_MIN_DURATION:g} to {args.bench_max_duration:g} seconds (bench limit)")
    elif args.throttle_percent is not None or args.duration is not None:
        parser.error("--throttle-percent and --duration require --bench-test")
    return args


def self_test_bench(check):
    from io import StringIO
    from types import SimpleNamespace
    from unittest.mock import Mock, patch

    from dronecan.transport import Transfer

    class Terminal(StringIO):
        def isatty(self):
            return True

    base_args = ["--bench-test", "--throttle-percent", "3", "--duration", "1"]
    heartbeat = dronecan.uavcan.protocol.NodeStatus
    anonymous = SimpleNamespace(source_node_id=0)
    other = SimpleNamespace(source_node_id=42)
    uid = bytes(range(16))
    zero = (False, [0])

    allocation_ok = ("dynamic ID", "specified dynamic ID")
    allocation_cases = (*allocation_ok, "allocation disabled", "allocation timeout", "multiple requesters", "another allocator")
    probes = ("passive probe", "allocate-only probe", "allocate-and-wake probe", "wake addressed probe", "previously allocated probe")
    arming_faults = {
        "telemetry loss while arming": "ESC Status (1034) timed out",
        "heartbeat loss while arming": "NodeStatus (341) heartbeat timed out",
        "maintenance while arming": "mode=MAINTENANCE",
        "health warning while arming": "health=WARNING",
    }
    for case in ("normal", "configured limits", "matching addressed ID", "different addressed ID", "cancelled", "no telemetry",
                 "zero-only", "loss of telemetry", "another controller", "interrupt", "startup telemetry pause",
                 *arming_faults, *allocation_cases, *probes):
        probe = case in probes
        dynamic = case in allocation_cases or case in ("allocate-only probe", "allocate-and-wake probe", "previously allocated probe")
        explicit = case in ("specified dynamic ID", "allocate-only probe", "allocate-and-wake probe", "previously allocated probe")
        esc = SimpleNamespace(source_node_id=125 if dynamic and not explicit else 124, transfer_id=0)
        if probe:
            args = ["--probe-can", "--allocate-node-id" if dynamic else "--esc-node-id", "124"]
            if case in ("allocate-and-wake probe", "wake addressed probe", "previously allocated probe"):
                args.append("--wake-esc")
        elif case in ("specified dynamic ID", "matching addressed ID"):
            args = base_args + ["--allocate-node-id", "124"]
        elif case == "different addressed ID":
            args = base_args + ["--allocate-node-id", "125"]
        elif dynamic:
            args = base_args + (["--no-allocation"] if case == "allocation disabled" else [])
        elif case == "zero-only":
            args = ["--bench-test", "--esc-node-id", "124", "--throttle-percent", "0", "--duration", "1"]
        elif case == "configured limits":
            args = ["--bench-test", "--esc-node-id", "124", "--bench-max-throttle", "8", "--bench-max-duration", "5",
                    "--throttle-percent", "8", "--duration", "5"]
        else:
            args = base_args + ["--esc-node-id", "124"]
        node = Mock(node_id=None, node_info=SimpleNamespace(name=""))
        sent = []
        handlers = {}
        elapsed = 0.0
        armed = False
        first_push = last_push = None
        allocated = case == "previously allocated probe"
        app = False
        heartbeat_seen = False
        parts_received = 0
        replies = []
        late_heartbeat = False

        def add_handler(kind, callback):
            callbacks = handlers.setdefault(kind, [])
            callbacks.append(callback)
            return SimpleNamespace(remove=lambda: callbacks.remove(callback))

        def deliver(kind, transfer, message=None):
            for callback in tuple(handlers.get(kind, ())):
                callback(SimpleNamespace(message=message, transfer=transfer))

        def read_request(request, node_id, callback, timeout):
            service = dronecan.get_dronecan_data_type(request)
            assert probe and node_id == esc.source_node_id
            if service == dronecan.uavcan.protocol.GetNodeInfo:
                result = service.Response(name="AM32_BOOTLOADER_L431")
                result.hardware_version.unique_id.from_bytes(uid)
            else:
                from dronecan.transport import get_active_union_field
                assert service == dronecan.uavcan.protocol.param.GetSet and request.name.to_bytes() == b"TELEM_RATE"
                assert get_active_union_field(request.value) in (None, "empty"), "probe must not write the parameter"
                result = service.Response(name="TELEM_RATE")
                result.value.integer_value = 20
            callback(SimpleNamespace(transfer=esc, response=result))

        def broadcast(message):
            nonlocal armed, first_push, last_push, allocated, app, parts_received
            dtid = dronecan.get_dronecan_data_type(message).default_dtid
            if dtid == 1 and dynamic:
                received = Transfer()
                received.from_frames(Transfer(source_node_id=100, payload=message).to_frames())
                reply = received.payload
                partial = reply.unique_id.to_bytes()
                assert partial == uid[:len(partial)]
                assert reply.node_id == (esc.source_node_id if len(partial) == 16 else 0)
                replies.append((len(partial), int(reply.node_id)))
                if case != "allocation timeout":
                    parts_received = len(partial)
                    allocated = bool(reply.node_id)
            elif dtid == 1100:
                assert not probe, "probe sent an arming status"
                if dynamic:
                    assert allocated, "arming status sent before assignment"
                armed = message.status == message.STATUS_FULLY_ARMED
            elif dtid == 1030:
                if probe:
                    assert heartbeat_seen and not any(message.cmd), "probe must send only zero throttle after a heartbeat"
                    if case == "wake addressed probe":
                        app = True
                sent.append((elapsed, armed, list(message.cmd)))
                if dynamic and allocated and not app:
                    assert not armed and list(message.cmd) == [0]
                    app = True
                    allocated = False  # The AM32 application requests its ID again.
                    parts_received = 0
                if any(message.cmd):
                    if first_push is None:
                        first_push = elapsed
                    last_push = elapsed
            else:
                raise AssertionError(f"Unexpected bench command {dtid}")

        def spin(timeout):
            nonlocal elapsed, last_push, heartbeat_seen, late_heartbeat
            elapsed += timeout
            if case == "passive probe":
                # One real spin(5 s) can deliver many messages. Include a 300 ms gap.
                end = elapsed
                deliver(heartbeat, esc, heartbeat(mode=heartbeat().MODE_OPERATIONAL))
                for offset in (0.45, 0.40, 0.10, 0.05):
                    elapsed = end - offset
                    deliver(ESC.Status, esc, ESC.Status(esc_index=0, voltage=24))
                elapsed = end
                return
            if case == "startup telemetry pause" and 3.6 <= elapsed < 3.93:
                # AM32 stops 1034 for about 330 ms roughly 1 s after the application starts.
                deliver(heartbeat, esc, heartbeat(mode=heartbeat().MODE_OPERATIONAL))
                return
            if case == "interrupt" and last_push is not None:
                last_push = None
                raise KeyboardInterrupt
            if case == "heartbeat loss while arming":
                if node.node_id is None:
                    deliver(heartbeat, esc, heartbeat(mode=heartbeat().MODE_OPERATIONAL))
                elif elapsed >= 4.0:
                    # One late heartbeat lets the settle window pass; it then expires during the arming hold.
                    if not late_heartbeat:
                        late_heartbeat = True
                        deliver(heartbeat, esc, heartbeat(mode=heartbeat().MODE_OPERATIONAL))
                    deliver(ESC.Status, esc, ESC.Status(esc_index=0, voltage=24))
                return
            if dynamic and not allocated:
                request = ALLOCATION(first_part_of_unique_id=parts_received == 0)
                request.unique_id.from_bytes(uid[parts_received:parts_received + 6])
                deliver(ALLOCATION, anonymous, request)
                if case == "multiple requesters":
                    second = ALLOCATION(first_part_of_unique_id=True)
                    second.unique_id.from_bytes(b"second")
                    deliver(ALLOCATION, anonymous, second)
                if case == "another allocator":
                    deliver(ALLOCATION, other, ALLOCATION())
                return
            if probe:
                running = app
            else:
                running = app if dynamic else node.node_id is not None and case != "no telemetry"
            maintenance = not running or (case == "maintenance while arming" and armed)
            mode = heartbeat().MODE_MAINTENANCE if maintenance else heartbeat().MODE_OPERATIONAL
            health = heartbeat().HEALTH_WARNING if case == "health warning while arming" and armed else heartbeat().HEALTH_OK
            deliver(heartbeat, esc, heartbeat(mode=mode, health=health))
            heartbeat_seen = True
            lost_telemetry = (case == "loss of telemetry" and last_push is not None) or (case == "telemetry loss while arming" and armed)
            if running and not lost_telemetry:
                esc.transfer_id = (esc.transfer_id + 1) % 32
                # A delayed start must not move the end of the test window.
                rpm = 600 if case == "configured limits" and first_push is not None and elapsed - first_push >= 1.2 else 0
                deliver(ESC.Status, esc, ESC.Status(esc_index=0, voltage=24, rpm=rpm))
            if case == "another controller" and last_push is not None:
                deliver(ARMING_STATUS, other)

        node.add_handler.side_effect = add_handler
        node.broadcast.side_effect = broadcast
        node.request.side_effect = read_request
        node.spin.side_effect = spin
        clock = SimpleNamespace(monotonic=lambda: elapsed, time_ns=lambda: round(elapsed * 1e9))
        confirmation = "\n" if case == "cancelled" else "ARM\n" if case == "zero-only" else "SPIN\n"
        with (
            patch.object(sys, "stdin", Terminal(confirmation)),
            patch.object(sys, "stdout", StringIO()) as output,
            patch.object(sys, "stderr", StringIO()) as errors,
            patch.object(sys.modules[__name__], "time", clock),
            patch.object(grpc, "insecure_channel", side_effect=AssertionError("Bench test must not use Flight Stand")) as channel,
            patch.object(dronecan, "make_node", return_value=node) as open_node,
        ):
            outcome = main(["--no-config", *args])

        pushes = [(stamp, enabled, value) for stamp, enabled, value in sent if any(value)]
        check(not channel.called, f"bench {case}: no Flight Stand connection")
        if probe:
            log = output.getvalue()
            check(outcome == 0 and node.close.called and not pushes, f"{case}: no arming or nonzero throttle")
            if case == "allocate-only probe":
                check(not sent and replies == [(6, 0), (12, 0), (16, 124)]
                      and "Confirmed DroneCAN node ID 124" in log and "no ESC Status (1034)" in log,
                      "allocation-only probe confirms the bootloader heartbeat without sending throttle")
            elif case in ("allocate-and-wake probe", "previously allocated probe"):
                grants = 1 if case == "previously allocated probe" else 2
                check(bool(sent) and elapsed - sent[-1][0] >= 5 and replies == [(6, 0), (12, 0), (16, 124)] * grants
                      and "With zero 1030:" in log and "Without 1030:" in log
                      and "Without 1030: 0 " not in log and "TELEM_RATE: 20 Hz" in log
                      and "Transfer IDs: 0 skipped in total" in log,
                      f"{case}: keeps the same hardware ID through the handoff and observes autonomous telemetry")
            elif case == "passive probe":
                check(not sent and not replies and node.node_id is None
                      and "4 messages, 7.5 Hz, longest gap 300 ms; last seen 50 ms ago" in log,
                      "passive probe reports measured rate and gaps without transmitting")
            else:
                check(not replies and bool(sent) == (case == "wake addressed probe") and "longest gap" in log,
                      f"{case}: sees telemetry without changing the ESC ID")
            continue
        if case == "cancelled":
            check(outcome == 0 and not open_node.called and not sent, "bench confirmation can cancel before opening CAN")
            continue
        if case == "allocation timeout":
            check(outcome == 1 and node.close.called and replies and not any(node_id for _, node_id in replies) and not sent,
                  "incomplete allocation times out without sending ESC commands")
            continue
        if case == "different addressed ID":
            check(outcome == 1 and node.close.called and not sent and not replies, "a different addressed node is not reassigned or commanded")
            continue
        if dynamic and case not in allocation_ok:
            check(outcome == 1 and node.close.called and not sent and not replies, f"bench {case}: no allocation, arming, or throttle sent")
            continue
        check(node.close.called and (sent[-1][1:] == zero or case == "another controller"), f"bench {case}: closes CAN with a stop when safe")
        if case in ("normal", "zero-only"):
            check("Throttle test: " not in output.getvalue(), f"bench {case}: no countdown without motion feedback")
        if case == "no telemetry":
            check(outcome == 1 and sent and all(not enabled and value == [0] for _, enabled, value in sent), "bench never arms on bootloader heartbeat alone")
        elif case == "zero-only":
            check(outcome == 0 and not pushes and any(enabled for _, enabled, _ in sent), "zero-only bench test arms but never sends nonzero throttle")
        elif case == "configured limits":
            check(outcome == 0 and bool(pushes), "bench runs with explicit limits above the defaults")
            first_push_index = next(i for i, (_, _, value) in enumerate(sent) if any(value))
            armed_at_zero = next(stamp for stamp, enabled, _ in sent if enabled)
            test_start = sent[first_push_index - 1][0]
            check(test_start - armed_at_zero >= ARMING_ZERO_HOLD
                  and all(enabled and len(value) == 1 for _, enabled, value in pushes)
                  and max(value[0] for _, _, value in pushes) == int(0.08 * RAW_FULL_SCALE)
                  and math.isclose(sent[-3][0] - test_start, 5.0, abs_tol=1e-6),
                  "configured bench limits allow 8 percent for a 5-second window, then send zero and disarm")
            countdown = [float(line.split()[2]) for line in output.getvalue().splitlines() if line.startswith("Throttle test: ")]
            check(len(countdown) == 4 and 3.6 <= countdown[0] <= 3.8
                  and all(0.85 <= earlier - later <= 1.2 for earlier, later in zip(countdown, countdown[1:])),
                  "bench countdown starts after delayed motion feedback and reports the original deadline about once per second")
        elif case == "startup telemetry pause":
            armed_at = next((stamp for stamp, enabled, _ in sent if enabled), math.inf)
            check(outcome == 0 and pushes and armed_at > 3.93,
                  "bench waits out the AM32 startup telemetry pause before arming")
        elif case in arming_faults:
            reason = errors.getvalue()
            check(outcome == 1 and not pushes and arming_faults[case] in reason and "during zero-throttle arming" in reason,
                  f"bench diagnoses {case} and stops before nonzero throttle")
        elif case in ("normal", "matching addressed ID", *allocation_ok):
            if dynamic:
                check(replies == [(6, 0), (12, 0), (16, esc.source_node_id)] * 2 and bool(sent) and sent[0][1:] == zero,
                      f"single ESC is allocated and reallocated as node {esc.source_node_id}, with no arming until operational")
            elif case == "matching addressed ID":
                check(not replies, "an already addressed ESC at the requested ID is used without reallocation")
            armed_at_zero = next((stamp for stamp, enabled, _ in sent if enabled), math.inf)
            check(outcome == 0 and pushes and all(enabled and len(value) == 1 and 0 < value[0] <= int(0.03 * RAW_FULL_SCALE) for _, enabled, value in pushes)
                  and pushes[0][0] - armed_at_zero >= ARMING_ZERO_HOLD and sent[-3][0] - pushes[0][0] <= 1.05,
                  "bench holds armed zero, limits command and time, then stops")
        elif case == "loss of telemetry":
            check(outcome == 1 and pushes and last_push is not None and 0 < sent[-3][0] - last_push <= 0.1
                  and "ESC Status (1034) timed out" in errors.getvalue(), "bench stops on stale 1034")
        elif case == "another controller":
            check(outcome == 1 and len(pushes) == 1 and sent[-1] == pushes[0], "bench stops sending on a controller conflict")
        else:
            check(outcome == 0 and len(pushes) == 1, "bench stops on Ctrl+C")


def self_test_config(check):
    from contextlib import redirect_stderr
    from io import StringIO
    from tempfile import TemporaryDirectory

    def rejected(argv, reason):
        with redirect_stderr(StringIO()) as errors:
            try:
                parse_args(argv)
            except SystemExit as error:
                return error.code == 2 and reason in errors.getvalue()
        return False

    default_run = ["--bench-test", "--throttle-percent", "5", "--duration", "3"]
    longer_run = ["--bench-test", "--throttle-percent", "8", "--duration", "5"]
    defaults = parse_args(["--no-config", *default_run])
    check((defaults.max_throttle, defaults.bench_max_duration) == (5, 3), "bench defaults are still 5 percent and 3 seconds")
    check(rejected(["--no-config", *longer_run, "--max-throttle", "100"], "0 to 5 (effective bench limit)"),
          "--max-throttle alone cannot raise the bench ceiling")
    check(rejected(["--no-config", *default_run, "--max-throttle", "4"], "0 to 4 (effective bench limit)"),
          "--max-throttle can apply a lower one-run cap")
    check(rejected(["--no-config", "--bench-test", "--throttle-percent", "5", "--duration", "4"], "to 3 seconds (bench limit)"),
          "the default duration ceiling is enforced")

    with TemporaryDirectory() as folder:
        path = Path(folder) / "settings.json"
        config = ["--config", str(path)]
        save = [*config, "--save-config", "--port", "COM7", "--bitrate", "500000", "--esc-index", "3",
                "--bench-max-throttle", "8", "--bench-max-duration", "5"]
        try:
            parse_args(save)
        except SystemExit as error:
            check(error.code == 0 and path.is_file(), "--save-config creates an explicitly named JSON file and exits")
        else:
            raise BridgeError("Self-test failed: --save-config did not exit")
        settings = json.loads(path.read_text(encoding="utf-8"))
        check(settings == {"port": "COM7", "bitrate": 500000, "esc_index": 3, "controller_node_id": 100, "rate_hz": 20,
                           "bench_max_throttle": 8, "bench_max_duration": 5}, "settings store ceilings, not a command to run")
        bench = parse_args([*config, *longer_run])
        check((bench.port, bench.bitrate, bench.esc_index, bench.max_throttle, bench.bench_max_duration) == ("COM7", 500000, 3, 8, 5),
              "bench uses connection settings and ceilings from JSON")
        overridden = parse_args([*config, *longer_run, "--port", "COM9", "--bench-max-throttle", "9", "--bench-max-duration", "6"])
        check((overridden.port, overridden.max_throttle, overridden.bench_max_duration) == ("COM9", 9, 6),
              "command-line options override JSON connection settings and ceilings")
        bridge = parse_args([*config, "--enable-control"])
        check(bridge.max_throttle == 100 and bridge.bench_max_duration is None, "bench ceilings do not affect the Flight Stand bridge")
        check(parse_args([*config, "--enable-control", "--max-throttle", "20"]).max_throttle == 20,
              "--max-throttle tightens the bridge cap")
        check(rejected([*config, "--bench-test"], "requires --throttle-percent"), "JSON does not start a test without explicit run parameters")
        check(rejected([*config, *longer_run, "--bench-max-duration", "inf"], "must be a finite number"),
              "non-finite bench duration ceilings are rejected")
        check(rejected([*config, "--save-config", "--bench-max-throttle", "101"], "at most 100 percent")
              and json.loads(path.read_text(encoding="utf-8")) == settings, "invalid ceilings cannot overwrite the JSON file")
        path.write_text(json.dumps({**settings, "bench_max_throttle": True}), encoding="utf-8")
        check(rejected([*config, *longer_run], "bench_max_throttle in JSON"), "invalid JSON value types are rejected before a bench run")


def self_test():
    """Exercise the real bridge loop with an in-memory Flight Stand and CAN node."""
    from types import SimpleNamespace
    from unittest.mock import Mock, patch

    class SimulationComplete(Exception):
        pass

    def check(condition, label):
        if not condition:
            raise BridgeError(f"Self-test failed: {label}")
        print(f"PASS: {label}")

    # This is a synthetic node/board. Never open a serial port or a real API connection here.
    args = parse_args(["--no-config", "--enable-control", "--send-arming", "--max-throttle", "5"])
    node = Mock(node_id=None, node_info=SimpleNamespace(name=""))
    stub = Mock()
    board_name = "/boards/self_test"
    output_name = f"{board_name}/outputs/1"
    core = fs.Core(license_feature_external_boards=True)
    inputs = fs.ListInputsResponse(inputs=[
        fs.Input(input_type=kind, name=f"{board_name}/inputs/{kind}", raw_signal_name=f"/signals/{kind}")
        for kind in INPUTS
    ])
    outputs = fs.ListOutputsResponse(outputs=[fs.Output(name=output_name, output_type=fs.ESC)])

    # Each step is one bridge iteration at the default 20 Hz.
    steps = []

    def phase(active, value=0, ticks=1, *, feedback=True, cutoff=False):
        steps.extend([(active, value, feedback, cutoff)] * ticks)
        return len(steps) - 1

    no_status = phase(True, 5, feedback=False)  # Bootloader heartbeat only.
    already_active = phase(True, 5)  # Fresh status alone must not arm an active output.
    phase(False)
    armed_zero = phase(True)
    too_early = phase(True, 5)
    phase(False)
    zero_hold = phase(True, ticks=43)
    limited = phase(True, 50, ticks=12)
    cut = phase(True, 50, cutoff=True)
    cut_cleared = phase(True, 50)
    phase(False)
    phase(True, ticks=43)
    phase(True, 5)
    stale = phase(True, 5, ticks=22, feedback=False)
    resumed = phase(True, 5)

    elapsed = 0.0
    clock = SimpleNamespace(monotonic=lambda: elapsed, time_ns=lambda: 1_700_000_000_000_000_000 + round(elapsed * 1e9))
    handlers = {}
    heartbeat = dronecan.uavcan.protocol.NodeStatus
    transfer = SimpleNamespace(source_node_id=125)
    anonymous = SimpleNamespace(source_node_id=0)
    uid = bytes(range(16))
    assigned_ids = []
    allocated_bytes = 0
    heartbeat_seen = app = False
    first_app_status = None
    last_throttle_at = -math.inf
    registration_started_at = None

    def add_handler(kind, callback):
        callbacks = handlers.setdefault(kind, [])
        callbacks.append(callback)
        return SimpleNamespace(remove=lambda: callbacks.remove(callback))

    def deliver(kind, message, source=transfer):
        for callback in tuple(handlers[kind]):
            callback(SimpleNamespace(transfer=source, message=message))

    def broadcast(message):
        nonlocal allocated_bytes, heartbeat_seen, app, last_throttle_at
        kind = dronecan.get_dronecan_data_type(message)
        if kind == ALLOCATION:
            prefix = message.unique_id.to_bytes()
            assert prefix == uid[:len(prefix)]
            allocated_bytes = len(prefix)
            if allocated_bytes == len(uid):
                assigned_ids.append(int(message.node_id))
            return
        assert heartbeat_seen and allocated_bytes == len(uid), "ESC command sent before the allocated node was heard"
        if not stub.GetOutput.called:
            assert message.status == 0 if kind == ARMING_STATUS else list(message.cmd) == [0]
        if kind == ESC.RawCommand:
            last_throttle_at = elapsed
            if not app:
                app = True
                allocated_bytes, heartbeat_seen = 0, False  # AM32 requests the same ID in the application.

    def spin(timeout):
        nonlocal elapsed, heartbeat_seen, first_app_status, allocated_bytes, app
        elapsed += timeout
        if app and not stub.GetOutput.called and elapsed - last_throttle_at >= 0.4:
            # Model AM32 falling back to its bootloader if startup RPCs starve 1030.
            allocated_bytes, heartbeat_seen, app = 0, False, False
        if allocated_bytes < len(uid):
            request = ALLOCATION(first_part_of_unique_id=allocated_bytes == 0)
            request.unique_id.from_bytes(uid[allocated_bytes:allocated_bytes + 6])
            deliver(ALLOCATION, request, anonymous)
            return
        mode = heartbeat().MODE_OPERATIONAL if app else heartbeat().MODE_MAINTENANCE
        deliver(heartbeat, heartbeat(mode=mode))
        heartbeat_seen = True
        if not app:
            return
        i = stub.GetOutput.call_count
        # Startup stays healthy; during control each simulated step decides.
        if not stub.GetOutput.called or (i < len(steps) and steps[i][2]):
            if first_app_status is None:
                first_app_status = elapsed
            deliver(ESC.Status, ESC.Status(esc_index=0, voltage=24, current=1.5, rpm=600))

    def create_board(request, timeout):
        nonlocal registration_started_at
        assert first_app_status is not None and elapsed - first_app_status >= BENCH_SETTLE_SECONDS
        assert len(handlers[ALLOCATION]) == 1, "temporary allocator still active at board registration"
        registration_started_at = elapsed
        return fs.Board(name=board_name)

    def slow_registration(rpc, reply):
        def start(request, timeout):
            response = reply(request, timeout)
            ready_at = elapsed + 0.6

            def result(timeout=None):
                assert elapsed >= ready_at, "registration result read without servicing CAN"
                return response

            return SimpleNamespace(done=lambda: elapsed >= ready_at, result=result)

        def blocking(request, timeout):
            nonlocal elapsed
            pending = start(request, timeout)
            elapsed += 0.6
            return pending.result()

        rpc.future.side_effect = start
        rpc.side_effect = blocking

    def get_output(request, timeout):
        i = stub.GetOutput.call_count - 1
        if i == 0:
            assert elapsed - registration_started_at >= 1.8
        if i == len(steps):
            raise SimulationComplete
        active, value, _, cutoff = steps[i]
        if cutoff:
            core.cutoff_active.SetInParent()
        else:
            core.ClearField("cutoff_active")
        return fs.Output(name=request.name, signal_name="/signals/output", output_target=fs.OutputTarget(active=active, target_value=value))

    node.add_handler.side_effect = add_handler
    node.broadcast.side_effect = broadcast
    node.spin.side_effect = spin
    slow_registration(stub.CreateExternalBoard, create_board)
    slow_registration(stub.ListInputs, lambda *_: inputs)
    slow_registration(stub.ListOutputs, lambda *_: outputs)
    stub.GetOutput.side_effect = get_output
    with (
        patch.object(grpc, "insecure_channel", side_effect=AssertionError("Self-test must not connect to Flight Stand")),
        patch.object(dronecan, "make_node", side_effect=AssertionError("Self-test must not open a CAN adapter")) as open_node,
        patch.object(sys.modules[__name__], "time", clock),
    ):
        stub.GetCore.return_value = fs.Core()
        try:
            connect(args, stub)
        except BridgeError as error:
            check("not licensed" in str(error) and not open_node.called, "unlicensed bridge stops before opening CAN")
        else:
            raise BridgeError("Self-test failed: unlicensed bridge did not stop")

        # Exercise the licensed code path with simulated responses only; the real license is not changed.
        stub.GetCore.return_value = core
        open_node.side_effect = None
        open_node.return_value = node
        with suppress(SimulationComplete):
            connect(args, stub)

    check(assigned_ids == [125, 125] and stub.CreateExternalBoard.future.call_count == 1,
          "bridge reuses the temporary ID across the AM32 handoff and waits for steady telemetry before registering")
    check(stub.ListInputs.future.called and stub.ListOutputs.future.called and stub.GetOutput.called,
          "bridge keeps the ESC awake with disarmed zero commands during slow Flight Stand registration")
    sent = []
    for call in node.broadcast.call_args_list:
        msg = call.args[0]
        type_id = dronecan.get_dronecan_data_type(msg).default_dtid
        if type_id == 1:  # Temporary Node ID allocation frames, not ESC commands.
            continue
        sent.append((type_id, int(msg.status) if type_id == 1100 else list(msg.cmd)))
    pairs = list(zip(sent[::2], sent[1::2]))
    run_pairs = pairs[-(len(steps) + 1):]  # The settle phase sends its own disarmed/zero keepalive pairs first.
    disarmed = ((1100, 0), (1030, [0]))
    check(len(run_pairs) == len(steps) + 1 and all(first[0] == 1100 and second[0] == 1030 for first, second in pairs),
          "one arming and throttle message per step, plus shutdown")
    check(run_pairs[no_status] == run_pairs[already_active] == disarmed, "heartbeat alone or previously active output cannot arm")
    check(run_pairs[armed_zero] == ((1100, 255), (1030, [0])) and run_pairs[too_early] == disarmed
          and all(command == (1030, [0]) for _, command in run_pairs[:zero_hold + 1]), "arming at zero and two-second throttle hold")
    check(run_pairs[limited] == ((1100, 255), (1030, [int(0.05 * RAW_FULL_SCALE)])), "1030 uses ESC index 0 and the 5% throttle limit")
    check(all(run_pairs[i] == disarmed for i in (cut, cut_cleared, stale, resumed)), "cutoff and stale telemetry disarm without automatic rearming")
    check(run_pairs[-1] == disarmed and node.close.called and stub.DisconnectBoard.called, "shutdown sends disarmed and zero, then disconnects")

    samples = {s.signal_name: s.value for call in stub.WriteExternalSamples.call_args_list for s in call.args[0].samples}
    check(all(math.isclose(samples.get(f"/signals/{kind}", math.nan), value, rel_tol=1e-6)
              for kind, value in zip(INPUTS, (24, 1.5, 600 * math.tau / 60))), "1034 voltage, current, and RPM-to-rad/s conversion")

    for argv, expected, label in (
        (["--bench-test", "--throttle-percent", "1", "--duration", "1"], 0, "bench test allocates a temporary ID by default"),
        (["--bench-test", "--throttle-percent", "1", "--duration", "1", "--no-allocation"], None, "--no-allocation disables allocation"),
        (["--bench-test", "--throttle-percent", "1", "--duration", "1", "--allocate-node-id", "124"], 124, "a pinned allocation ID is kept"),
        (["--probe-can"], None, "a passive probe never allocates"),
        (["--probe-can", "--wake-esc"], 0, "waking the ESC allocates a temporary ID by default"),
        (["--enable-control"], 0, "bridge control allocates a temporary ID by default"),
        ([], None, "telemetry-only bridge never allocates"),
    ):
        check(allocation_target(parse_args(["--no-config", *argv])) == expected, label)

    self_test_config(check)
    self_test_bench(check)
    print("Self-test passed. No Flight Stand connection, no COM port opened, and no CAN messages sent to hardware.")


def main(argv=None):
    args = parse_args(argv)
    try:
        if args.self_test:
            self_test()
        elif args.bench_test:
            bench_test(args)
        elif args.probe_can:
            probe_can(args)
        else:
            with grpc.insecure_channel(CORE_ADDRESS) as channel:
                connect(args, fs_grpc.FlightStandStub(channel))
    except KeyboardInterrupt:
        print("Bridge stopped.")
    except grpc.RpcError as error:
        print(f"Flight Stand API: {error.code().name}: {error.details()}. Check that Flight Stand is open.", file=sys.stderr)
        return 1
    except Exception as error:
        print(f"Bridge stopped: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
