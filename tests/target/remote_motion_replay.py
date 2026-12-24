"""Offline whole_vehicle_motion CPU0 regression: SBUS -> permission -> raw CAN2.
Usage: python tests/target/remote_motion_replay.py <debug demo.elf>
Requires unicorn and pyelftools. No physical interfaces. The real CANopen
receive and TX queues run with simulated CAN completion and a continuously
energized bus. Only the hardware, startup/profile setup and background traffic
are replaced. This cannot prove a drive accepted a stop or engaged its brake.
"""

import struct
import sys
from functools import partial
from io import BytesIO
from pathlib import Path

from canopen_emcy_replay import (
    CPU0,
    UC_HOOK_CODE,
    UC_RISCV_REG_A0,
    UC_RISCV_REG_PC,
    UC_RISCV_REG_RA,
    ELFFile,
    respond_to_lift_read,
)
from ecu_debug_layout import DwarfLayout
from unicorn.riscv_const import UC_RISCV_REG_MSTATUS

if not __debug__:
    raise SystemExit("Replay requires assertions: run without -O or PYTHONOPTIMIZE")
e = ELFFile(BytesIO(Path(sys.argv[1]).read_bytes()))
rv = CPU0(e)
cpu = rv.cpu
call = rv.call
wr = cpu.mem_write


layout = DwarfLayout(e, cpu)
sz, obj, enum = layout.sz, layout.obj, layout.enum
rd, w = layout.rd, layout.w
syms = rv.symbols
ctx, dev = layout.ctx, layout.dev
C = obj("ecu_runtime_context_t", ctx)
E = obj("vehicle_executor_runtime_t", dev)
M = obj("motion_device_state_t", E["motion"])
cmd = obj("vehicle_actuator_command_t", C["final_command"])
R = obj("remote_control_request_t", C["remote_request"])
cpu.reg_write(UC_RISCV_REG_MSTATUS, cpu.reg_read(UC_RISCV_REG_MSTATUS) | 0x6000)
hw = obj("ecu_hardware_feedback_snapshot_t", C["hardware_feedback"])
pwr = obj("power_device_snapshot_t", C["power_snapshot"])
bms = obj("power_can_bms_status_t", pwr["bms"])
ecu = obj("vehicle_executor_state_t", C["executor"])
bus = C["can2_motion_canopen"]
bs = obj("canopen_master_service_t", bus)
snap = obj("canopen_master_snapshot_t", bs["snapshot"])
sb = obj("sbus_service_t", C["sbus"])
wr(ctx, bytes(sz("ecu_runtime_context_t")))
w(C["initialized"], 1, "B")
w(syms["xCriticalNesting"], 0)
tx = []
pending = False
now = 0
inbus = True


def peripheral(cpu, pc, size, name):
    global pending
    ret = 0
    if name == "primary_tx_idle":
        ret = int(not pending)
    if name == "hpm_can_get_state":
        w(cpu.reg_read(UC_RISCV_REG_A0 + 1), enum["CAN_STATE_ERROR_ACTIVE"])
    if name == "__wrap_hpm_can_send":
        if pending:
            ret = 0xFFFFFFF0
        else:
            frame = cpu.reg_read(UC_RISCV_REG_A0 + 1)
            ident = rd(frame)
            size = rd(frame + 4, "B")
            tx.append((now, ident, bytes(cpu.mem_read(frame + 8, size))))
            pending = True
    if name == "harvest_polled_primary_tx_complete" and pending and inbus:
        service = cpu.reg_read(UC_RISCV_REG_A0)
        index = rd(service + layout.fields("canopen_master_service_t")["can_index"], "B")
        a = syms["s_canopen_pdo_tx_complete_count"] + 4 * index
        w(a, rd(a) + 1)
        pending = False
    if name == "__wrap_CO_CANsend":
        ret = 0
    cpu.reg_write(UC_RISCV_REG_A0, ret)
    cpu.reg_write(UC_RISCV_REG_PC, cpu.reg_read(UC_RISCV_REG_RA))


for name in (
    "primary_tx_idle",
    "__wrap_hpm_can_send",
    "hpm_can_get_state",
    "harvest_polled_primary_tx_complete",
    "board_delay_us",
    "__wrap_CO_CANsend",
    "warning_light_device_apply",
    "canopen_master_service_process_background",
    "commissioning_debug_scan_can2",
):
    if name in syms:
        pc = syms[name]
        cpu.hook_add(UC_HOOK_CODE, peripheral, name, pc, pc)
assert call("canopen_master_service_init", bus, 0, 1000000, 127, 1, 0)
call("sbus_service_init", C["sbus"], 100)
call("remote_sbus_mapper_init", C["remote_sbus_mapper"], 0)
call("remote_manager_init", C["remote_manager"], 0)
call("vehicle_command_executor_init", C["executor"])
call("vehicle_actuator_command_safe_default", C["final_command"])
for k in [
    "hydraulic_stopped",
    "zero_speed_confirmed",
    "can1_power_online",
    "power_ready",
    "low_voltage_ok",
    "can2_motion_online",
]:
    w(hw[k], 1, "B")
for k in ("can1_online", "bms_online", "low_voltage_ok", "power_ready"):
    w(pwr[k], 1, "B")
# Cold-start tests must not inherit the steady-D fixture's TPDOs or grants.
cold_ram = [(lo, bytes(cpu.mem_read(lo, hi - lo + 1))) for lo, hi, _ in cpu.mem_regions()]
cold_cpu = cpu.context_save()
cold_heap = rv.heap
w(M["steer_profile_setup_state"], enum["MOTION_STEER_PROFILE_COMPLETE"])
w(M["steer_profile_verified_mask"], 15, "B")
w(M["can2_motion_operational_nmt_sent_mask"], 255, "B")


def sbus(t, thr=1050, gear=1500, ch4=1500, steer=1500, flags=0, estop=1500, skew=0,
         *, lift=1500, home=1050, track=1500, raw_override=None):
    pp = [
        steer,
        lift,
        thr,
        ch4,
        gear,
        1500,
        1050,
        home,
        1500,
        1500,
        1500,
        1500,
        estop,
        track,
        1500,
        1500,
    ]
    channels = [round((x - 1500) * 1.6) + 1002 for x in pp]
    if raw_override:
        channel, value = raw_override
        channels[channel - 1] = value
    raw = sum(x << (11 * i) for i, x in enumerate(channels))
    frame = bytes([15]) + raw.to_bytes(22, "little") + bytes([flags])
    wr(sb["frame_buffer"], frame)
    w(sb["frame_position"], 24, "B")
    call("sbus_service_feed_byte_from_isr", C["sbus"], 0, t + skew)


def clock(t):
    global now
    now = t
    w(syms["xTickCount"], t)
    w(bs["callback_now_ms"], t)


def bms_set(on):
    w(pwr["bms_last_rx_ms"], now)
    w(bms["valid"], 1, "B")
    for k in ("positive_contactor_closed", "negative_contactor_closed"):
        w(bms[k], int(on), "B")
    if "publish_bms_status" in syms:
        call("publish_bms_status")


def tpdos(moving=True, status=0x1637, skip=0, steering=None):
    for n in range(1, 9):
        if n == skip:
            continue
        if n > 4 and steering is not None:
            steering(n)
            continue
        rv.inject(
            0,
            0x180 + n,
            struct.pack(
                "<ii",
                0,
                (1 if n in [1, 4] else -1) * 1000000 if n <= 4 and moving else 0,
            ),
        )
        rv.inject(0, 0x280 + n, struct.pack("<IHh", 0, status, 0))
    call("refresh_can2_feedback")


def remote(t, **kw):
    clock(t)
    bms_set(t >= 2010)
    sbus(t, **kw)
    call("ecu_task_safety_supervisor_step", t)
    call("ecu_task_remote_manager_step", t)
    call("ecu_task_safety_supervisor_step", t)
    call("ecu_task_vehicle_control_step", t)
    w(pwr["high_voltage_requested"], rd(cmd["high_voltage_enable"], "B"), "B")


def nameat(field, prefix):
    x = rd(R[field])
    return next(
        (k[len(prefix) :] for k, v in enum.items() if k.startswith(prefix) and v == x),
        str(x),
    )


def prepare():
    for t in range(10, 2010, 10):
        remote(t, ch4=1930 if 1400 <= t < 1910 else 1500)
    for t in range(2010, 2210, 10):
        remote(t, gear=1950)
    clock(2200)
    tpdos(False)


def step(
    t,
    thr=1600,
    gear=1950,
    ch4=1500,
    steer=1500,
    flags=0,
    estop=1500,
    skew=0,
    miss=False,
    hv=True,
    can=True,
    moving=True,
    active=True,
    status=0x1637,
    skip=0,
    run_remote=True,
    steering=None,
):
    clock(t)
    if t % 10 == 0 and not miss:
        sbus(t, thr, gear, ch4, steer, flags, estop, skew)
    if t % 20 == 0 and can:
        tpdos(moving, status, skip, steering)
    if t % 10 == 0 and hv is not None:
        bms_set(hv)
    call("ecu_task_safety_supervisor_step", t)
    if t % 2 == 0:
        call("ecu_task_can2_motion_step", t)
    if t % 5 == 0:
        if run_remote:
            call("ecu_task_remote_manager_step", t)
        if active:
            call("ecu_task_vehicle_control_step", t)
    if t % 10 == 0:
        w(pwr["high_voltage_requested"], rd(cmd["high_voltage_enable"], "B"), "B")


# Reuse serialised RAM after reaching steady D. No CPU/peripheral state
# from one fault may influence the next run.
prepare()
for t in range(2201, 4000):
    step(t, steer=1500 if t < 3700 else 1630)
assert nameat("arm_state", "REMOTE_ARM_") == "READY"
assert all(
    any(i == 0x200 + n and int.from_bytes(data[3:], "little") for _, i, data in tx)
    for n in range(1, 5)
), "D did not produce nonzero wheel commands"
ram = [
    (start, bytes(cpu.mem_read(start, end - start + 1)))
    for start, end, _ in cpu.mem_regions()
]
saved = cpu.context_save()
initial_pending = pending
mailbox = obj("vehicle_motion_command_mailbox_t", E["motion_mailbox"])
failures = []


def restore():
    global pending, inbus
    inbus = True
    for start, data in ram:
        wr(start, data)
    cpu.context_restore(saved)
    pending = initial_pending
    tx.clear()


def replay(case):
    restore()
    start = 4000
    if case == "torn":
        w(mailbox["publish_sequence"], 1)
    if case in ("fast_busoff", "homed", "partial_stop", "cal_write"):
        # The HPM service may already have rebuilt the controller in the
        # same pump; the count survives, can_normal is true again.
        w(snap["bus_off_count"], 1)
    if case == "current":
        w(M["drive_active_group_kind"], enum["MOTION_DRIVE_COMMAND_CURRENT"])
    if case == "homed":
        # Inject the dwell state BEFORE the stop, not during a later tick
        # when the homing state machine has already relinquished ownership.
        w(M["steer_zero_calibration_state"], enum["MOTION_STEER_ZERO_CAL_COMPLETE"])
        w(M["steer_zero_calibration_zero_written_mask"], 15, "B")
    if case == "cal_write":
        w(M["steer_zero_calibration_state"], enum["MOTION_STEER_ZERO_CAL_ABORTING"])
        w(M["steer_zero_calibration_sdo_active"], 1, "B")
        w(M["steer_zero_calibration_sdo_index"], 0x6064, "H")
        w(bs["sdo_download_active"], 1, "B")
        req = obj("canopen_master_sdo_write_request_t", bs["active_download_request"])
        w(req["index"], 0x6064, "H")
        w(req["node_id"], 5, "B")
    global inbus
    for t in range(start, start + 360):
        if case == "partial_stop":
            inbus = t >= start + 4
            if t == start + 2:
                assert any(i in range(0x201, 0x205) for _, i, _ in tx)
                call("canopen_master_service_cancel_realtime_pdo", bus)
        bad = case == "sparse_errors" and (t - start) % 30 == 0
        if bad:
            wr(sb["frame_buffer"], bytes([15]) + bytes(23))
            w(sb["frame_position"], 24, "B")
            call("sbus_service_feed_byte_from_isr", C["sbus"], 0xFF, t)
        step(
            t,
            thr=1050 if t >= 4200 else 1600,
            steer=1630 if t < 4200 else 1330,
            ch4=1650 if case == "ch4" else 1500,
            flags=8
            if case in ("failsafe", "current", "homed")
            else 4
            if case == "lost" or (case == "brief" and t < 4030)
            else 0,
            miss=bad or case == "timeout",
            estop={"low": 1050, "high": 1950}.get(case, 1500),
            active=case not in ("torn", "stale"),
            run_remote=case != "remote_stall",
            hv=None if case == "stale_bms" else case != "hv_loss",
            skew=int(case == "skew" and t == 4080),
        )
    if case in ("ch4", "skew", "sparse_errors", "brief", "healthy"):
        assert nameat("arm_state", "REMOTE_ARM_") == "READY", "spurious loss of control"
        assert any(t >= 4200 and i == 0x305 for t, i, _ in tx), (
            "missing steering response"
        )
        speed = [
            abs(struct.unpack("<Hbi", data)[2])
            for t, i, data in tx
            if t >= 4200 and i == 0x201
        ]
        assert speed and speed[-1] < speed[0], "no throttle reduction"
        return
    # A control denial must overwrite all buffered targets BEFORE the stop SYNC.
    # CW=0 disables without re-enabling or triggering a new steering position.
    zero = set()
    complete = None
    stopping = False
    for t, i, data in tx:
        if i == 0x80:
            if zero.issuperset(
                {0x201, 0x202, 0x203, 0x204, 0x305, 0x306, 0x307, 0x308}
            ):
                if complete is None:
                    complete = t
            elif stopping and complete is None:
                raise AssertionError("SYNC committed only part of a stop")
            zero.clear()
        elif i in range(0x201, 0x205) or i in range(0x305, 0x309):
            if data[:2] == bytes(2) and (i >= 0x305 or data[3:] == bytes(4)):
                stopping = True
                zero.add(i)
            else:
                assert complete is None, "old enable/target replay after stop"
                zero.discard(i)
    assert complete is not None, "no complete CAN2 disable/zero + SYNC"
    assert complete - start < (300 if case == "stale_bms" else 130), complete
    if case == "failsafe" and "can2_stop_phase" in ecu:
        assert rd(ecu["can2_stop_phase"], "B") == enum["CAN2_STOP_VERIFY"]
        assert rd(ecu["can2_stop_awaiting_nodes"], "B") == 255
    assert sum(i == 0x201 for _, i, _ in tx) < 20, "unbounded stop traffic"
    if case == "current":
        assert all(
            any(
                i == 0x500 + n and data == bytes.fromhex("0000040000")
                for _, i, data in tx
            )
            for n in range(1, 5)
        )
    if case == "homed":
        actual = rd(M["steer_zero_calibration_state"])
        assert actual == enum["MOTION_STEER_ZERO_CAL_IDLE"], (
            f"completed homing must not be rolled back: {actual}"
        )
    if case == "cal_write":
        stop = obj("can2_stop_state_t", M["stop"])
        assert "reference_uncertain" in stop and rd(stop["reference_uncertain"], "B"), (
            "unconfirmed 6064 write lost"
        )


def node8_readback():
    # No 0x288 since boot. Position freshness alone cannot prove either
    # Operation Enabled or Switch On Disabled. Supply an actual expedited
    # SDO reply through the firmware CANopenNode receive handler.
    restore()
    node = obj(
        "canopen_node_feedback_t",
        snap["node_feedback"] + 8 * sz("canopen_node_feedback_t"),
    )
    w(node["tpdo1_valid"], 0, "B")
    w(node["tpdo1_rx_count"], 0)
    clock(4000)
    assert not rv.feedback(bus, 8, "tpdo1_fresh") & 255, (
        "missing TPDO1 advertised fresh"
    )
    assert call("start_sdo_upload", bus, 8, 0x6041, 0)
    call("finish_sdo_upload", bus, 1000)
    rv.inject(0, 0x588, bytes.fromhex("4b 41 60 00 70 16 00 00"))
    call("finish_sdo_upload", bus, 1000)
    assert rv.feedback(bus, 8, "statusword") & 65535 == 0x1670
    assert not rv.feedback(bus, 8, "tpdo1_rx_count")
    assert rv.feedback(bus, 8, "statusword_from_sdo") & 255
    clock(5000)
    rv.inject(0, 0x188, bytes(8))
    assert not rv.feedback(bus, 8, "statusword_from_sdo") & 255, "expired SDO accepted"


def ackermann_speed_envelope():
    """The throttle scales the fastest wheel, not a clipped outer wheel."""
    restore()

    def request(mode, gear, throttle, steer=0):
        w(R["active_motion_mode"], enum["ECU_MOTION_MODE_" + mode])
        w(R["active_gear"], enum["ECU_GEAR_REQUEST_" + gear])
        w(R["throttle_per_mille"], throttle, "h")
        w(R["steer_per_mille"], steer, "h")
        call("command_arbiter_update", C["remote_request"], 0, 0, 4000, C["final_command"])
        wheels = struct.unpack("<4f", cpu.mem_read(cmd["target_wheel_speed_mps"], 16))
        return rd(cmd["target_speed_mps"], "f"), wheels

    # 3000 rpm, 86.6:1, 1.822124 m circumference. At full lock the
    # 2880 mm turn radius gives outer/inner path radii of 4129/2376 mm.
    for mode, sign in (("POSITIVE_ACKERMANN", 1), ("REVERSE_ACKERMANN", -1)):
        center, wheels = request(mode, "D", 1000)
        assert abs(center - sign * 1.052035) < 1e-6, (mode, center)
        assert wheels == (center,) * 4
        for steer in (-1000, 1000):
            center, wheels = request(mode, "D", 1000, steer)
            assert abs(center - sign * 0.733760) < 1e-6, (mode, steer, center)
            outside = (0, 3) if steer * sign < 0 else (1, 2)
            for i, v in enumerate(wheels):
                expected = 1.052035 if i in outside else 0.605369
                assert abs(v - sign * expected) < 1e-6, (mode, steer, wheels)
            # A 10% throttle reduction at full lock must immediately reduce
            # all four targets, even when the outer wheels were at the limit.
            _, reduced = request(mode, "D", 900, steer)
            assert all(abs(a - 0.9 * b) < 1e-6 for a, b in zip(reduced, wheels))
        assert request(mode, "R", 1000)[0] == -sign * 0.5
        assert request(mode, "P", 1000) == (0.0, (0.0,) * 4)
    for mode in ("SPIN", "CRAB"):
        assert request(mode, "D", 1000)[0] == 0.5
        assert request(mode, "R", 1000)[0] == -0.5

    auto = obj("auto_control_request_t", C["auto_request"])
    w(R["auto_control_allowed"], 1, "B")
    w(auto["valid"], 1, "B")
    w(auto["request_control"], 1, "B")
    w(auto["requested_mode"], enum["ECU_MOTION_MODE_POSITIVE_ACKERMANN"])
    w(auto["target_speed_mps"], 1.2, "f")
    call("command_arbiter_update", C["remote_request"], C["auto_request"], 0, 4000, C["final_command"])
    assert rd(cmd["target_speed_mps"], "f") == 0.5


def full_throttle_release():
    """Exercise real SBUS decoding, velocity shaping and signed CAN2 RPDO0."""
    restore()
    start, release = 6800, 10200
    for t in range(4000, release + 3400):
        step(t, thr=1950 if start <= t < release else 1050, moving=t >= start)
    for node, sign in enumerate((1, -1, -1, 1), 1):
        raw = [(t, sign * struct.unpack("<Hbi", data)[2])
               for t, i, data in tx if i == 0x200 + node]
        assert raw and all(0 <= v <= 5_000_000 for _, v in raw), node
        assert [v for t, v in raw if t < start][-1] == 0, node
        ramp = [(t, v) for t, v in raw if start <= t < release]
        assert ramp and ramp[-1][1] == 5_000_000, (node, ramp[-2:])
        assert all(a <= b for (_, a), (_, b) in zip(ramp, ramp[1:])), node
        decel = [(t, v) for t, v in raw if t >= release]
        assert decel and decel[-1][1] == 0, (node, decel[-2:])
        assert all(b <= a for (_, a), (_, b) in zip(decel, decel[1:])), node
        first_drop = next(t for t, v in decel if v < 5_000_000)
        assert first_drop - release < 60, (node, first_drop)
    print("Node4 RPDO0 ms: to full", next(t for t, v in ramp if v == 5_000_000) - start,
          "release to first drop", first_drop - release,
          "release to zero", next(t for t, v in decel if not v) - release)


def moving_shift(direct_reverse):
    """P always withdraws traction. A rejected shift cannot retain the old D."""
    restore()
    first = 1050 if direct_reverse else 1500
    for t in range(4000, 6800):
        # Keep CH3 high through the switch debounce and the entire ramp.
        step(t, gear=first, thr=1950, moving=t < 6600)
        if t >= 4100:
            assert rd(cmd["active_gear"]) == enum["ECU_GEAR_REQUEST_P"], (
                t, nameat("gear_state", "GEAR_STATE_"), rd(cmd["target_speed_mps"], "f")
            )
            assert rd(cmd["target_speed_mps"], "f") == 0
            assert not rd(cmd["brake_release"], "B")
    for node in range(1, 5):
        speeds = [abs(struct.unpack("<Hbi", d)[2]) for t, i, d in tx
                  if i == 0x200 + node and t >= 4120]
        assert speeds and speeds[0] > 0 and speeds[-1] == 0, (node, speeds[-2:])
        assert all(b <= a for a, b in zip(speeds, speeds[1:])), node

    # Neither stopping nor lowering CH3 while holding R is a P acknowledgement.
    for t in range(6800, 6990):
        step(t, gear=first, thr=1050, moving=False)
        assert rd(cmd["active_gear"]) == enum["ECU_GEAR_REQUEST_P"], t
    for t in range(6990, 7470):
        step(t, gear=1500 if t < 7160 else 1050,
             thr=1050 if t < 7320 else 1500, moving=False)
    assert rd(cmd["active_gear"]) == enum["ECU_GEAR_REQUEST_R"]
    assert rd(cmd["target_speed_mps"], "f") < 0
    # Check the opposite transition as well, then keep D selected at rest.
    for t in range(7470, 8030):
        step(t, gear=1950, thr=1500 if t < 7700 else 1050, moving=t < 7900)
        if t >= 7570:
            assert rd(cmd["active_gear"]) == enum["ECU_GEAR_REQUEST_P"], t
            assert rd(cmd["target_speed_mps"], "f") == 0


def stationary_reverse():
    """A short pass through center is not a deliberate P acknowledgement."""
    restore()
    for t in range(4000, 4630):
        # D with zero throttle, then R, a 30 ms crossing of P and back to D.
        selector = 1950 if t < 4140 or t >= 4360 else 1500 if t >= 4330 else 1050
        step(t, gear=selector, thr=1050, moving=False)
        if t >= 4240:
            assert nameat("gear_state", "GEAR_STATE_") == "SHIFT_REJECTED", t
            assert rd(cmd["active_gear"]) == enum["ECU_GEAR_REQUEST_P"], t
            assert rd(R["diagnostic"]) == enum["DIAG_REJECT_NOT_PARKED"], t
    for t in range(4630, 4950):
        step(t, gear=1500 if t < 4800 else 1950, thr=1050, moving=False)
    assert nameat("gear_state", "GEAR_STATE_") == "DRIVE_D"


def outage_while_accelerating():
    restore()
    # A new full-throttle frame, then eight missing frames (still below
    # the 100 ms deadline). The ramp must not climb on repeated samples.
    for t in range(4000, 4220):
        step(t, thr=1950, steer=1630, flags=4 if 4010 <= t < 4090 else 0)
    samples = [(t, struct.unpack("<Hbi", data)[2]) for t, i, data in tx if i == 0x201]
    before = [v for t, v in samples if t <= 4010]
    gap = [v for t, v in samples if 4010 < t < 4090]
    assert before and gap and max(gap) <= before[-1] and gap[-1] < before[-1], samples
    assert nameat("arm_state", "REMOTE_ARM_") == "READY"
    assert samples[-1][1] > gap[-1], "fresh input failed to resume"


def loss_and_return(case):
    restore()
    # Simulate restored contactors with D held. Zero feedback alone is
    # insufficient if the status word still reports Quick Stop Active.
    for t in range(4000, 4700):
        status = 0x1607 if case == "quick_stop" else 0x1670
        park = t >= (4360 if case == "expired_node" else 4200) and case != "held_D"
        step(
            t,
            thr=1050 if park and case != "hot_P" else 1600,
            gear=1500 if park else 1950,
            hv=t >= 4060,
            moving=t < 4050,
            status=status,
            skip=4 if case == "expired_node" and t >= 4120 else 0,
        )
    if case == "expired_node":
        assert rd(ecu["can2_stop_awaiting_nodes"], "B") == 8, (
            "stale drive speed released stop"
        )
    assert rd(bs["downloads_inhibited"], "B") == int(case != "restart"), (
        "incorrect re-arm decision"
    )
    if case != "restart":
        return
    # The test supplies new Operation Enabled feedback after startup, not
    # before its interlock opens. It does not model SDO acceptance.
    for t in range(4700, 5700):
        step(
            t,
            thr=1600 if t >= 5400 else 1050,
            gear=1950 if t >= 5200 else 1500,
            moving=False,
            steer=1500 if t < 5370 else 1630,
        )
    assert not any(
        i == 0x201 and any(data[3:]) for t, i, data in tx if 4010 < t < 5400
    ), "old throttle replay"
    assert any(t > 5400 and i == 0x201 and any(data[3:]) for t, i, data in tx), (
        "new D command stuck"
    )


def fixed_posture(case):
    restore()
    mode = "SPIN" if case == "spin" else "CRAB"
    track = case == "track"
    w(cmd["motion_mode"], enum["ECU_MOTION_MODE_" + mode])
    w(cmd["track_assist_requested"], int(track), "B")
    if track:
        w(cmd["active_gear"], enum["ECU_GEAR_REQUEST_P"])
        wr(cmd["target_wheel_speed_mps"], bytes(16))
    degrees = 45 if mode == "SPIN" else 90
    target = [degrees, -degrees, degrees, -degrees]
    wr(cmd["target_steer_deg"], struct.pack("<4f", *target))
    config = call("ecu_hardware_config_default")
    planner = obj("steering_transition_planner_t", M["steer_transition_planner"])

    def apply(t, arrived):
        clock(t)
        tpdos(False)
        # Perfect tracking of intermediate ramp points must not be mistaken
        # for the wheel actually reaching the required mechanical posture.
        for node, deg in enumerate(target, 5):
            feedback = (
                round(deg * 4900000 / 360)
                if arrived
                else (
                    rd(planner["output_target_counts"] + 4 * (node - 5), "i")
                    if t > 4000
                    else 0
                )
            )
            rv.inject(0, 0x180 + node, struct.pack("<ii", feedback, 0))
        call("motion_device_apply", E["motion"], bus, config, C["final_command"], t, t)
        if t == 4000:
            assert not any(cpu.mem_read(M["steer_latest_target_counts"], 16)), (
                "mode change overwrote the first planned 0-degree point with the final angle"
            )
        return rd(
            M["track_assist_steer_approximately_ready"]
            if track
            else M["presteer_target_reached"],
            "B",
        )

    for t in range(4000, 4420, 20):
        assert not apply(t, False), "trajectory point accepted as final wheel angle"
    if track:
        assert not apply(6000, True)
        clock(6320)
        call(
            "motion_device_apply",
            E["motion"],
            bus,
            config,
            C["final_command"],
            6320,
            6320,
        )
        assert not rd(M["track_assist_steer_approximately_ready"], "B"), (
            "one cached TPDO proved a full valve dwell"
        )
    for t in range(6360, 6720, 20):
        ready = apply(t, True)
    assert ready, "four verified terminal positions did not release the interlock"


def feedback_extremes():
    restore()
    for a, b in [(0x80000000, 0), (0x7FFFFFFF, 0x80000000), (0x80000000, 0x7FFFFFFF)]:
        assert call("abs_i32_delta", a, b) == 0x7FFFFFFF, (
            "large encoder error became in-tolerance"
        )
    assert call("abs_i32_delta", 0xFFFFFFFB, 7) == 12


def publication_is_not_execution():
    restore()
    for key in ("motion_result", "lift_hydraulic_result"):
        w(ecu[key], enum["ECU_DEVICE_APPLY_REJECTED"])
    call("ecu_task_vehicle_control_step", 4001)
    for key in ("motion_result", "lift_hydraulic_result"):
        assert rd(ecu[key]) == enum["ECU_DEVICE_APPLY_REJECTED"], (
            key + " reset by publisher"
        )


def track_direction():
    restore()
    mask = call("track_valve_mask")
    a = mask & -mask
    b = mask ^ a
    assert a and b and not (b & (b - 1))
    hyd = obj("lift_hydraulic_device_state_t", E["lift_hydraulic"])
    call("dio_service_init", C["dio"], 1, mask)
    w(cmd["track_assist_requested"], 1, "B")

    def authorize(requested, pending, expected):
        w(cmd["hydraulic_valve_mask"], requested)
        w(hyd["last_valve_mask"], pending)
        w(E["hydraulic_output_intent_mask"], pending)
        call("gate_track_assist_current_until_valve_open", C["final_command"])
        assert bool(rd(cmd["track_assist_active"], "B")) == expected, (
            requested,
            pending,
            expected,
        )

    for direction, other in [(a, b), (b, a)]:
        authorize(direction, direction, False)  # IO task has not written the new output
        assert call("vehicle_command_executor_flush_local_io", C["executor"], C["dio"])
        authorize(direction, direction, True)
        authorize(other, direction, False)
        authorize(direction, 0, False)
        authorize(direction, mask, False)
        authorize(0, direction, False)


def track_stale():
    restore()
    valve = call("track_valve_mask")
    valve &= -valve
    w(cmd["track_assist_requested"], 1, "B")
    w(M["track_assist_steer_approximately_ready"], 1, "B")
    w(M["track_assist_steer_ready_eval_ms"], 4001)
    w(E["track_ready_ms"], 4001)
    for now, allowed in [(4002, True), (4060, False)]:
        w(cmd["hydraulic_valve_mask"], valve)
        call(
            "gate_track_valves_until_presteer_ready",
            C["final_command"],
            4000 if allowed else now,
            now,
        )
        assert bool(rd(cmd["hydraulic_valve_mask"]) & valve) == allowed, (
            "valve used stale steering permission"
        )


def resync_requires_new_publication():
    restore()
    clock(4000)
    call("force_can2_drive_safe_stop_intent", E["motion"])
    w(M["can2_recovery_steer_sync_pending"], 1, "B")
    w(M["can2_recovery_steer_group_sequence"], 51)
    w(M["steer_active_group_sequence"], 51)
    call("finish_completed_steer_group", E["motion"], 4000)
    # CAN2 can run twice before vehicle publishes the next command. An
    # otherwise valid D snapshot from before resync is still in the mailbox.
    call("vehicle_command_executor_flush_can2_motion", C["executor"], bus, 4000)
    velocity = M["drive_latest_velocity_units"]
    assert not any(cpu.mem_read(velocity, 16)), (
        "old traction reused after steering resync"
    )
    call("ecu_task_vehicle_control_step", 4001)
    call("vehicle_command_executor_flush_can2_motion", C["executor"], bus, 4002)
    assert any(cpu.mem_read(velocity, 16)), "newly published traction still blocked"


def estop_with_return_to_park():
    restore()
    # Keep D and an open throttle throughout a good radio link after a
    # physical CH13 stop. Only a later deliberate P/neutral can release.
    for t in range(4000, 6100):
        park = t >= 5500
        step(
            t,
            thr=1050 if park else 1600,
            gear=1500 if park else 1950,
            estop=1950 if t < 4200 else 1500,
            moving=t < 4140,
            status=0x1670 if t >= 4140 else 0x1637,
        )
        if t == 5499:
            assert rd(bs["downloads_inhibited"], "B")
            assert nameat("arm_state", "REMOTE_ARM_") != "READY"
    assert nameat("arm_state", "REMOTE_ARM_") == "READY", (
        "CH13 neutral failed to re-arm"
    )
    assert not rd(bs["downloads_inhibited"], "B"), "stop failed to release after P"
    assert not any(i == 0x201 and any(data[3:]) for t, i, data in tx if t > 4120), (
        "held throttle survived CH13"
    )


def bms_status_ownership():
    restore()
    # 0x18111ef4 is the contactor owner; BMS cell broadcasts and reserved
    # life=0xf must not keep the last known closed sample alive.
    frame_addr = 0x62000
    frame = obj("ecu_can_frame_t", frame_addr)
    state = C["power_device"]
    power = obj("power_device_state_t", state)
    report = obj("power_device_snapshot_t", power["snapshot"])
    wr(frame_addr, bytes(sz("ecu_can_frame_t")))
    w(frame["extended"], 1, "B")
    w(frame["size"], 8, "B")

    def deliver(t, ident, life):
        w(frame["id"], ident)
        wr(frame["data"], bytes([life << 4, 0xC4, 0x05, 0x20, 0x4E, 100, 0, 3]))
        call("power_device_process_bms_frame", state, frame_addr, t)

    deliver(4000, 0x18111EF4, 14)
    assert rd(report["bms_last_rx_ms"]) == 4000
    deliver(4050, 0x18141EF4, 0)
    assert rd(report["bms_last_rx_ms"]) == 4000, "cell traffic refreshed HV"
    deliver(4100, 0x18111EF4, 15)
    assert rd(report["bms_last_rx_ms"]) == 4000, "invalid life renewed HV"
    deliver(4150, 0x18111EF4, 0)
    assert rd(report["bms_last_rx_ms"]) == 4150


def cold_start():
    global pending, inbus
    for lo, image in cold_ram:
        wr(lo, image)
    cpu.context_restore(cold_cpu)
    rv.heap = cold_heap
    pending, inbus = False, True
    tx.clear()
    w(hw["zero_speed_confirmed"], 0, "B")


def contactors(positive, negative):
    """Feed the actual CAN1->remote publication path, including cold-start history."""
    w(pwr["bms_last_rx_ms"], now)
    w(bms["valid"], 1, "B")
    w(bms["positive_contactor_closed"], positive, "B")
    w(bms["negative_contactor_closed"], negative, "B")
    power = obj("power_device_state_t", C["power_device"])
    wr(power["snapshot"], bytes(cpu.mem_read(C["power_snapshot"], sz("power_device_snapshot_t"))))
    call("refresh_power_feedback")


def powered_boot(silent=False, missing=0, partial=False):
    """Contactors already closed, CH13 latched: PDOs require NMT, not a drive grant."""
    cold_start()
    starts, armed, receiving = {}, set(), set()
    zeros = set()
    expected = {0x201, 0x202, 0x203, 0x204, 0x305, 0x306, 0x307, 0x308}
    complete = False
    cursor = 0

    def observe_nmt(cpu, pc, size, arg):
        # Observe the real CANopenNode call without replacing it.
        tx.append((now, 0, bytes((cpu.reg_read(UC_RISCV_REG_A0 + 1),
                                  cpu.reg_read(UC_RISCV_REG_A0 + 2)))))

    pc = syms["CO_NMT_sendCommand"]
    hook = cpu.hook_add(UC_HOOK_CODE, observe_nmt, None, pc, pc)
    try:
        for t in range(1, 2401):
            clock(t)
            if partial and t % 10 == 0:
                contactors(100 <= t < 300, False)
            if t % 20 == 0:
                for n in range(1, 9):
                    if n == missing:
                        continue
                    if n in receiving:
                        rv.inject(0, 0x180 + n, bytes(8))
                        if t % 200 == 0:
                            rv.inject(0, 0x280 + n, struct.pack("<IHh", 0, 0x1670, 0))
                    elif not silent and t % 100 == 0:
                        rv.inject(0, 0x700 + n, b"\x7f")
                call("refresh_can2_feedback")
            step(t, gear=1500, thr=1050, estop=1950 if t < 700 else 1500,
                 moving=False, can=False, hv=None if partial else True)
            for stamp, ident, data in tx[cursor:]:
                if ident == 0:
                    kind, node = data
                    assert complete and not armed and kind == 1 and 1 <= node <= 8, (stamp, data)
                    assert node not in receiving, ("restarted live node", node)
                    assert stamp - starts.get(node, -500) >= 500, ("NMT flood", starts)
                    starts[node] = stamp
                    armed.add(node)
                    zeros.clear()
                elif ident in expected:
                    assert data[:2] == bytes(2) and data[3:] == bytes(4), (stamp, ident, data)
                    zeros.add(ident)
                elif ident == 0x80:
                    if armed or zeros:
                        assert zeros == expected, ("partial disable before SYNC", stamp, zeros)
                        complete = True
                        receiving.update(armed - {missing})
                        armed.clear()
                        zeros.clear()
                else:
                    raise AssertionError(("unexpected frame", ident, data))
            cursor = len(tx)
            assert not rd(cmd["high_voltage_enable"], "B") and not rd(cmd["brake_release"], "B")
            if t == 680:
                assert len(starts) == 8, ("startup waited for motion authorization", starts)
                assert nameat("estop_state", "REMOTE_ESTOP_") == "LATCHED"
        assert rd(bs["downloads_inhibited"], "B"), "no deliberate power request"
        if missing:
            assert rd(R["power_on_block_mask"], "H") == 0x32
            assert rd(ecu["can2_stop_awaiting_nodes"], "B") == 1 << (missing - 1)
        else:
            assert nameat("arm_state", "REMOTE_ARM_") == "READY"
            assert rd(R["power_on_block_mask"], "H") == 0
            assert rd(ecu["can2_stop_awaiting_nodes"], "B") == 0
    finally:
        cpu.hook_del(hook)


def preop_after_stop():
    restore()
    # Reboot at one drive, not at the ECU. In pre-op the drive emits
    # heartbeats but does not participate in synchronous PDO traffic.
    nmt_before = rd(snap["nmt_command_count"])
    for t in range(4000, 4500):
        if t == 4020:
            clock(t)
            rv.inject(0, 0x703, b"\0")
        if t % 100 == 0 and t > 4020:
            clock(t)
            rv.inject(0, 0x703, b"\x7f")
        step(t, thr=1050, gear=1500, hv=t >= 4060, can=False, moving=False)
    assert rd(snap["nmt_command_count"]) == nmt_before + 1, (
        "pre-op cannot return status or got an NMT flood"
    )
    assert rd(bs["downloads_inhibited"], "B"), "missing feedback allowed restart"
    assert not any(i == 0x201 and any(data[3:]) for t, i, data in tx if t > 4010)


def held_steering(case, lost_at=None):
    """Return CH1 to center once. Node6 stops short, with no second stick input."""
    restore()
    arm, trigger = (struct.pack("<Hbi", word, 1, 0) for word in (0x2F, 0x3F))
    endpoint = []
    seen = 0

    def feedback(node):
        position, velocity, status, current = 0, 0, 0x1637, 0
        if node == 6:
            # Simulate a missing last position edge. The previous motion has
            # finished but its absolute endpoint is NOT the current request.
            position = -40000
            if case == "arrived" or (case == "missed" and len(endpoint) >= 2):
                position = 0
            if case == "moving":
                velocity = 120000
            if case == "creeping":
                position += (
                    now - 4000
                ) * 40  # position progresses despite a zero speed field
            if case == "settled_first" and now < 4900:
                position = 0
            if case == "early_arrival" and now < 4500:
                # Already reached the target before the next type-10 TPDO1.
                position = 0
            if case == "running":
                status |= 0x4000
            if case == "in_progress":
                status = 0x1237
            if case == "no_edge":
                status = 0x0237
            if case == "blocked":
                current = -850
            if case == "limited":
                status |= 0x0800
            if case == "following_error":
                status |= 0x2000
            if case == "old_sample" and endpoint and now > endpoint[0] + 20:
                return
            if case == "emcy" and now == 4520:
                rv.inject(0, 0x086, bytes.fromhex("90 73 20 00 00 00 00 00"))
                rv.inject(0, 0x086, bytes(8))
        rv.inject(0, 0x180 + node, struct.pack("<ii", position, velocity))
        # A type-10 status update is not simultaneous with every position.
        if now % 200 == 0 and not (case == "stale_status" and node == 6 and endpoint):
            rv.inject(0, 0x280 + node, struct.pack("<IHh", 0, status, current))

    for t in range(4000, 5400):
        reverse = case == "reverse" and t >= 4540
        step(
            t,
            steering=feedback,
            steer=1300 if reverse else 1500,
            flags=8 if case == "failsafe_during_observation" and t >= 4540 else
                  4 if t == lost_at else 0,
        )
        for stamp, ident, data in tx[seen:]:
            if ident == 0x306 and data == trigger:
                endpoint.append(stamp)
        seen = len(tx)
    assert endpoint, "no initial target at center"
    if case == "reverse":
        assert any(
            stamp > 4540
            and ident == 0x306
            and data[:2] == trigger[:2]
            and any(data[3:])
            for stamp, ident, data in tx
        )
    if case not in ("missed", "persistent", "no_edge"):
        assert len(endpoint) == 1, (case, endpoint)
        return
    assert len(endpoint) == 2, (
        "expected one bounded retry, got trigger times",
        endpoint,
    )
    assert 40 <= endpoint[1] - endpoint[0] <= 500, endpoint
    group = [(n, arm) for n in range(0x305, 0x309)] + [(0x80, b"")]
    group += [(n, trigger) for n in range(0x305, 0x309)] + [(0x80, b"")]
    frames = [(ident, data) for _, ident, data in tx]
    assert sum(frames[i : i + 10] == group for i in range(len(frames) - 9)) == 2, (
        "broken four-axis SYNC order"
    )
    assert any(
        t > endpoint[-1] and ident == 0x201 and any(data[3:]) for t, ident, data in tx
    ), "retry blocked drive lane"
    event = rd(ecu["steer_endpoint_retry_event"])
    assert event >> 8 == 1, "no retry evidence"
    assert event & 0xFF == 2, "Node6 not identified"


def nonzero_held_angle(node):
    """Keep D and CH1 unchanged. A lost endpoint is NOT a return-to-zero."""
    restore()
    last = {}
    groups = []

    def feedback(n):
        # Other nodes follow what the firmware actually sent. One stays
        # behind by 30k until it gets the same final edge a second time.
        x = last.get(n, 0)
        if n == node and x and (len(groups) < 2 or groups[-2][1] != groups[-1][1]):
            x += -30000 if x > 0 else 30000
        rv.inject(0, 0x180 + n, struct.pack("<ii", x, 0))
        if now % 200 == 0:
            rv.inject(0, 0x280 + n, struct.pack("<IHh", 0, 0x1637, 0))

    for t in range(4000, 5400):
        seen = len(tx)
        step(t, steer=1740, steering=feedback)
        for stamp, ident, data in tx[seen:]:
            if 0x305 <= ident <= 0x308 and data[:3] == bytes.fromhex("3f 00 01"):
                last[ident - 0x300] = struct.unpack("<i", data[3:])[0]
                if ident == 0x308:
                    groups.append((stamp, tuple(last[n] for n in range(5, 9))))
    assert len(groups) > 2 and all(groups[-1][1])
    assert groups[-1][1] == groups[-2][1] and groups[-2][1] != groups[-3][1], groups[
        -3:
    ]
    assert 40 <= groups[-1][0] - groups[-2][0] <= 500, groups[-3:]
    assert rd(ecu["steer_endpoint_retry_event"]) & 0xFF == 1 << (node - 5)


def held_power_during_estop():
    cold_start()
    for t in range(10, 3401, 10):
        # A gap between HIGH and CENTER is not an actual neutral gesture.
        ch4 = 1950 if t < 2300 or 2360 <= t < 2600 or t >= 2800 else (
            1650 if t < 2360 else 1500)
        remote(t, ch4=ch4, estop=1950 if t < 400 else 1500)
        if t < 2800:
            assert not rd(ecu["high_voltage_relay_latched"], "B"), (
                "held CH4 latched MOS6 without a new gesture", t)
        if t % 20 == 0:
            tpdos(False, status=0x1670)
    assert rd(ecu["high_voltage_relay_latched"], "B"), "real re-arm blocked"


def invalid_stick(channel, raw):
    restore()
    for t in range(4000, 4301, 10):
        bad = t == 4030 or t >= 4150
        remote(t, gear=1950, raw_override=(channel, raw) if bad else None)
        assert not rd(R["throttle_per_mille"], "h"), "invalid throttle became acceleration"
        assert not rd(R["steer_per_mille"], "h"), "invalid steering became full lock"
        if t == 4120:
            assert nameat("arm_state", "REMOTE_ARM_") == "READY", "one glitch tripped link"
    assert nameat("estop_state", "REMOTE_ESTOP_") == "LATCHED", "invalid stream renewed link"


def hydraulic_rearm(track):
    """The two bus owners must see the same withdrawal of adjust authority."""
    cold_start()
    for t in range(10, 11301, 10):
        clock(t)
        if t % 20 == 0:
            tpdos(False, status=0x1670)
        held = 2300 <= t < 5400 or t >= 10900
        remote(t, ch4=1950 if 1400 <= t < 1900 else 1500,
               home=1500 if t >= 2010 else 1050,
               track=1950 if track and held else 1500,
               gear=1950 if not track and held else 1500,
               estop=1950 if 2900 <= t < 3300 else 1500)
        if 3020 <= t < 10900:
            assert not rd(cmd["hydraulic_enable"], "B"), ("held pump restart", t)
            assert not rd(cmd["hydraulic_valve_mask"]), ("held valve restart", t)
            assert not rd(cmd["track_assist_requested"], "B"), ("held assist", t)
            assert not any(cpu.mem_read(cmd["target_steer_deg"], 16)), ("held presteer", t)
        if t in (2820, 11290):
            assert rd(cmd["hydraulic_enable"], "B"), ("new hydraulic request blocked", t)
            assert rd(cmd["hydraulic_valve_mask"]), ("new valve request blocked", t)
            assert bool(rd(cmd["track_assist_requested"], "B")) == track


def lift_authorization(case):
    """Real SBUS, remote, arbiter, CAN3 adapter and FIFO. Simulate drive ACKs and feedback."""
    cold_start()
    bus3 = C["can3_lift_hydraulic_canopen"]
    assert call("canopen_master_service_init", bus3, 1, 1000000, 127, 9, 0)
    b3 = obj("canopen_master_service_t", bus3)
    s3 = obj("canopen_master_snapshot_t", b3["snapshot"])
    enabled = False
    cursor = 0
    no_key = case == "no_key"
    neutral = case in ("neutral", "neutral_estop")
    estop_latched_at = None
    position = {n: -52 * 262144 for n in range(9, 13)}
    position[13] = 0
    previous = position.copy()
    # The output-off readback shifts startup by at least one SYNC. Test both
    # the old 4000 ms interruption and loss after a real first preload point.
    preload_cut = case in ("hv_before_preload", "hv_preload")
    cut = None if case == "hv_preload" else (4000 if preload_cut else 4300)
    for t in range(10, 7201 if neutral else 9011, 2):
        clock(t)
        w(b3["callback_now_ms"], t)
        if t % 20 == 0:
            tpdos(False, status=0x1670)
            for n in range(9, 14):
                velocity = (position[n] - previous[n]) * 500
                rv.inject(1, 0x180+n, struct.pack("<ii", position[n], velocity))
                previous[n] = position[n]
                status = 0x1637 if n != 13 and enabled else 0x1670
                rv.inject(1, 0x280+n, struct.pack("<IHh", 0, status, 0))
        if t % 10 == 0:
            hv_drop = (case == "hv" or preload_cut) and cut is not None and cut <= t < 4700
            hv = no_key or (t >= 1910 and not hv_drop)
            contactors(hv, hv)
            sbus(t, ch4=1950 if not no_key and 1400 <= t < 1900 else 1500,
                 home=1500 if t >= 2000 else 1050,
                 lift=1050 if 2300 <= t < 6600 or (not neutral and t >= 6900) else 1500,
                 estop=1950 if ((case == "estop" and cut <= t < 4700) or
                                (case == "neutral_estop" and t >= 6640)) else 1500)
            call("ecu_task_safety_supervisor_step", t)
            call("ecu_task_remote_manager_step", t)
            call("ecu_task_safety_supervisor_step", t)
            call("ecu_task_vehicle_control_step", t)
            if (case == "neutral_estop" and t >= 6640 and estop_latched_at is None
                    and nameat("estop_state", "REMOTE_ESTOP_") == "LATCHED"):
                estop_latched_at = t
                assert rd(cmd["lift_request"]) == 0
        if t < 2000:
            continue
        if no_key:
            assert not rd(cmd["high_voltage_enable"], "B")
            assert rd(cmd["high_voltage_feedback_ready"], "B")
        # Supply only reads actually queued by the CAN3 owner. A write ACK
        # alone is not the post-enable 6061 mode display.
        respond_to_lift_read(rv, bus3, t)
        call("vehicle_command_executor_flush_can3_lift_hydraulic", C["executor"], bus3, t)
        count = rd(b3["command_queue_count"], "B")
        if count:  # external drives acknowledge every queued setup SDO
            w(b3["command_queue_count"], 0, "B")
            w(s3["sdo_download_count"], rd(s3["sdo_download_count"]) + count)
        for _ in range(5):
            call("canopen_master_service_process_realtime_pdo", bus3, t)
        for stamp, ident, data in tx[cursor:]:
            if cut is None and 0x409 <= ident <= 0x40c:
                cut = (stamp // 10 + 1) * 10  # next vehicle command sample
            if 0x309 <= ident <= 0x30C:
                enabled = data[0] in (15, 63)
            if neutral:
                if 0x409 <= ident <= 0x40C:
                    position[ident - 0x400] = struct.unpack("<i", data)[0]
                continue
            if no_key or (cut is not None and cut + 120 <= stamp < 6900):
                assert not (0x309 <= ident <= 0x30C and any(data[:2])), (
                    "unexpected switch-on/enable/trigger", stamp, hex(ident), data.hex())
                assert not 0x409 <= ident <= 0x40C, ("old lift command replay", stamp)
        cursor = len(tx)
        if no_key and t >= 3100:
            assert nameat("arm_state", "REMOTE_ARM_") == "READY"
            return
    if neutral:
        if case == "neutral_estop":
            # CH13 already passes the common 80 ms discrete input filter.
            # Separate that delay from CAN3's response to the latched stop.
            assert estop_latched_at == 6640 + 80, estop_latched_at
        verify_neutral_stream(estop_latched_at)
        return
    assert cut is not None, "no first preload point to interrupt"
    stop_by = cut + 120
    if preload_cut:
        holds = [d for t, i, d in tx if 2300 <= t < cut and 0x409 <= i <= 0x40c]
        if case == "hv_preload":
            assert len(holds) == 4 and all(struct.unpack('<i', p)[0] == -52 * 262144 for p in holds)
        else:
            assert not holds
        assert not any(0x309 <= i <= 0x30c and d[0] == 63 for t, i, d in tx if t < 6900)
    for start, end in ([(2300, cut)] if not preload_cut else []) + [(6900, 9000)]:
        fired = {i for t, i, d in tx if start <= t < end and 0x309 <= i <= 0x30C and d[0] == 63}
        assert fired == set(range(0x309, 0x30D)), ("fresh lift blocked", start, fired)
        moved = {i for t, i, d in tx if start <= t < end and 0x409 <= i <= 0x40C
                 and struct.unpack('<i', d)[0] < -52 * 262144}
        assert moved == set(range(0x409, 0x40D)), ("moving points blocked", start, moved)
    assert {i for t, i, d in tx if cut <= t < stop_by and 0x309 <= i <= 0x30C
            and d[:2] == bytes(2)} == set(range(0x309, 0x30D)), "stop not sent to four legs"


def verify_neutral_stream(estop_latched_at):
    """Trace CH2 through the final safety mailbox to four actual CANopen queues."""
    lift = obj("lift_hydraulic_device_state_t", E["lift_hydraulic"])
    result = rd(lift["lift_neutral_result"])
    assert result == (5 if estop_latched_at else 1), ("unexpected stop reason", result)
    stops = []
    for n in range(9, 13):
        disable = [t for t, i, d in tx if t >= 6600 and i == 0x300+n and d[:2] == bytes(2)]
        assert len(disable) == 1, (n, disable)
        stops.extend(disable)
        points = [(t, struct.unpack("<i", d)[0]) for t, i, d in tx if i == 0x400+n]
        before = [p for t, p in points if t < 6600]
        after = [(t, p) for t, p in points if t >= 6600]
        assert after and after[-1][0] < disable[0]
        trace = before[-2:] + [p for _, p in after]
        steps = [a - b for a, b in zip(trace, trace[1:])]
        assert steps[0] > 0 and all(a >= b >= 0 for a, b in zip(steps, steps[1:])), steps
        assert trace[1] - trace[-1] <= 5 * 262144
        if estop_latched_at:
            assert disable[0] == estop_latched_at, ("soft stop delayed estop", disable)
        else:
            assert steps[-2:] == [0, 0] and disable[0] <= 7080, (steps, disable)
    assert len(set(stops)) == 1, stops


scenarios = {
    "illegal_throttle": partial(invalid_stick, 3, 2047),
    "illegal_steering": partial(invalid_stick, 1, 0),
    "held_power": held_power_during_estop,
    "single_pole": partial(powered_boot, partial=True),
    "single_pole_missing": partial(powered_boot, partial=True, missing=4),
    "steer_one_lost": partial(held_steering, "missed", 4540),
    "steer_loss_reverse": partial(held_steering, "reverse", 4530),
    "lift_no_key": partial(lift_authorization, "no_key"),
    "lift_estop": partial(lift_authorization, "estop"),
    "lift_hv": partial(lift_authorization, "hv"),
    "lift_hv_before_preload": partial(lift_authorization, "hv_before_preload"),
    "lift_hv_preload": partial(lift_authorization, "hv_preload"),
    "lift_neutral": partial(lift_authorization, "neutral"),
    "lift_neutral_estop": partial(lift_authorization, "neutral_estop"),
    "track_rearm": partial(hydraulic_rearm, True),
    "suspension_rearm": partial(hydraulic_rearm, False),
    **{
        "nonzero_" + str(node): partial(nonzero_held_angle, node)
        for node in range(5, 9)
    },
    **{
        "steer_" + key: partial(held_steering, key)
        for key in (
            "missed",
            "persistent",
            "arrived",
            "moving",
            "old_sample",
            "blocked",
            "limited",
            "following_error",
            "reverse",
            "in_progress",
            "no_edge",
            "creeping",
            "settled_first",
            "early_arrival",
            "running",
            "emcy",
            "stale_status",
            "failsafe_during_observation",
        )
    },
    **{
        key: partial(replay, key)
        for key in (
            "healthy",
            "ch4",
            "skew",
            "sparse_errors",
            "brief",
            "low",
            "high",
            "timeout",
            "remote_stall",
            "lost",
            "failsafe",
            "hv_loss",
            "torn",
            "stale",
            "stale_bms",
            "fast_busoff",
            "current",
            "homed",
            "partial_stop",
            "cal_write",
        )
    },
    **{
        key: partial(loss_and_return, key)
        for key in ("quick_stop", "held_D", "hot_P", "restart", "expired_node")
    },
    **{key: partial(fixed_posture, key) for key in ("spin", "crab", "track")},
    "node8": node8_readback,
    "preop": preop_after_stop,
    "powered_preop": powered_boot,
    "powered_silent": partial(powered_boot, True),
    "powered_missing": partial(powered_boot, True, 4),
    "bms_status": bms_status_ownership,
    "estop_park": estop_with_return_to_park,
    "speed_envelope": ackermann_speed_envelope,
    "full_throttle_release": full_throttle_release,
    "moving_to_park": partial(moving_shift, False),
    "direct_reverse": partial(moving_shift, True),
    "stationary_reverse": stationary_reverse,
    "intermittent": outage_while_accelerating,
    "resync": resync_requires_new_publication,
    "feedback_extremes": feedback_extremes,
    "bus_ownership": publication_is_not_execution,
    "track_direction": track_direction,
    "track_stale": track_stale,
}
selected = sys.argv[2:] or list(scenarios)
for case in selected:
    try:
        scenarios[case]()
        print(case, "PASS", flush=True)
    except AssertionError as failure:
        failures.append(case)
        print(case, "FAIL", failure, flush=True)
if failures:
    raise SystemExit("Failures: " + ", ".join(failures))
print(f"{len(selected)} scenarios passed.")
