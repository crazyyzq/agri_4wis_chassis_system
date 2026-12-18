"""Exercise whole_vehicle_motion's real CPU0 preconditions and remote FSMs.

Usage: python tests/target/remote_rearm_replay.py <debug demo.elf>
Only the simulated CAN receive path is used. No hardware or actuator output.
"""

import struct
import sys

from canopen_emcy_replay import CPU0, ELFFile
from ecu_debug_layout import DwarfLayout


def replay(elf):
    rv = CPU0(elf)
    layout = DwarfLayout(elf, rv.cpu)
    obj, rd, w, enum = layout.obj, layout.rd, layout.w, layout.enum
    rt = obj("ecu_runtime_context_t", layout.ctx)
    manager = rt["remote_manager"]
    request = rt["remote_request"]
    output = obj("remote_control_request_t", request)
    final = obj("vehicle_actuator_command_t", rt["final_command"])
    hw = obj("ecu_hardware_feedback_snapshot_t", rt["hardware_feedback"])
    power = obj("power_device_snapshot_t", rt["power_snapshot"])
    bms = obj("power_can_bms_status_t", power["bms"])
    bus = rt["can2_motion_canopen"]
    can = obj("canopen_master_service_t", bus)
    # Scratch arguments in the emulator, away from the ELF, heap and stack.
    sample, conditions = 0x60000, 0x61000
    inputs = obj("remote_input_snapshot_t", sample)
    cfg = rv.call("ecu_config_default")
    w(rv.symbols["xCriticalNesting"], 0)
    assert rv.call("canopen_master_service_init", bus, 0, 1000000, 127, 1, 0)
    rv.call("remote_manager_init", manager, 0)
    w(hw["can1_power_online"], 1, "B")
    w(inputs["sbus_valid"], 1, "B")
    for name in ("ch13_estop", "gear", "power", "steering"):
        w(inputs[name], enum["REMOTE_POS_CENTER"])
    w(inputs["throttle"], enum["REMOTE_POS_LOW"])

    def tick(ms, speeds=()):
        w(rv.symbols["xTickCount"], ms)
        w(can["callback_now_ms"], ms)
        for node, velocity in enumerate(speeds, 1):
            rv.inject(0, 0x180 + node, struct.pack("<ii", 0, velocity))
            rv.inject(0, 0x280 + node, struct.pack("<IHh", 0, 0x1637, 0))
        rv.call("refresh_can2_feedback")
        w(inputs["now_ms"], ms)
        rv.call(
            "build_remote_preconditions",
            sample,
            request,
            rt["safety_snapshot"],
            conditions,
        )
        rv.call("remote_manager_update", manager, sample, conditions, cfg)
        rv.call("remote_manager_get_request", manager, request)
        return rd(output["arm_state"]) == enum["REMOTE_ARM_READY"]

    # An initial SBUS timeout must still be recoverable before drive TPDOs exist.
    w(inputs["sbus_timeout"], 1, "B")
    tick(0)
    w(inputs["sbus_timeout"], 0, "B")
    for t in range(10, 1510, 10):
        ready = tick(t)
    assert ready, "cold start deadlocked waiting for unpowered drives"
    w(inputs["power"], enum["REMOTE_POS_HIGH"])
    for t in range(1510, 2010, 10):
        if t == 1910:
            assert not rd(output["high_voltage_enable_request"], "B"), (
                "another CAN1 device stood in for BMS"
            )
            for k in ("can1_online", "bms_online"):
                w(power[k], 1, "B")
            w(bms["valid"], 1, "B")
            w(power["bms_last_rx_ms"], t)
            rv.call("publish_bms_status")
        tick(t)
    assert not rd(output["high_voltage_enable_request"], "B"), (
        "rejected CH4 request silently re-enabled"
    )
    w(inputs["power"], enum["REMOTE_POS_CENTER"])
    tick(2010)
    w(inputs["power"], enum["REMOTE_POS_HIGH"])
    for t in range(2020, 2430, 10):
        if t % 50 == 0:
            w(power["bms_last_rx_ms"], t)
            rv.call("publish_bms_status")
        tick(t)
    assert rd(output["high_voltage_enable_request"], "B"), "first HV request blocked"
    w(inputs["power"], enum["REMOTE_POS_CENTER"])
    w(final["high_voltage_enable"], 1, "B")
    moving = (0, 0, 0, -500000)
    assert tick(2430, moving), (
        "standstill is an entry condition, not a driving condition"
    )

    # Once power has been used, a cleared HV command is not evidence of a stop.
    w(inputs["ch13_estop"], enum["REMOTE_POS_HIGH"])
    assert not tick(2440, moving)
    w(final["high_voltage_enable"], 0, "B")
    w(inputs["ch13_estop"], enum["REMOTE_POS_CENTER"])
    for t in range(2450, 3530, 10):
        assert not tick(t, moving), f"re-armed while Node4 was rolling at {t}"
    assert rd(output["estop_state"]) == enum["REMOTE_ESTOP_LATCHED"], "false standstill"
    for t in range(3530, 5130, 10):
        assert not tick(t, (0, 0, 0)), f"missing Node4 allowed re-arm at {t}"

    # One zero sample can never authorize the whole neutral qualification period.
    tick(5130, (0, 0, 0, 0))
    for t in range(5140, 5560, 10):
        assert not tick(t, (0, 0, 0)), f"stale Node4 allowed re-arm at {t}"
    # CH3 can still be in the broad LOW latch while the proportional value
    # already requests traction. Neither this nor a repeated sample may arm.
    w(inputs["throttle_per_mille"], 100, "h")
    for t in range(5560, 6000, 10):
        assert not tick(t, (0, 0, 0, 0)), "nonzero throttle allowed re-arm"
    w(inputs["throttle_per_mille"], 0, "h")
    if "sbus_sample_repeated" in inputs:
        w(inputs["sbus_sample_repeated"], 1, "B")
        for t in range(6000, 6330, 10):
            assert not tick(t, (0, 0, 0, 0)), "repeated sample allowed re-arm"
        w(inputs["sbus_sample_repeated"], 0, "B")
    for t in range(6330, 6770, 10):
        ready = tick(t, (0, 0, 0, 0))
    assert ready, "fresh all-wheel zero and neutral did not restore control"
    print("PASS: boot, HV, rolling, absent/stale Node4 and fresh four-axis re-arm")


if __name__ == "__main__":
    if not __debug__:
        raise SystemExit("Replay requires assertions: run without -O or PYTHONOPTIMIZE")
    with open(sys.argv[1], "rb") as stream:
        replay(ELFFile(stream))
