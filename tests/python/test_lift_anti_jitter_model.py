"""Executable reference models for the CAN3 lift anti-jerk contract."""

from __future__ import annotations

import pathlib


INT64_MIN = -(1 << 63)
INT64_MAX = (1 << 63) - 1
UINT32_MASK = (1 << 32) - 1
COUNTS_PER_MM = 131072 * 2


def test_lift_speed_override_keeps_remote_command_and_diagnostics_consistent(
    root: pathlib.Path,
) -> None:
    config = _read(root, "ecu/config/include/ecu_config.h")
    monitor = _read(root, "ecu/diag/src/runtime_monitor.c")
    cmake = _read(root, "ecu/apps/agri_chassis_control_cpu0/CMakeLists.txt")
    assert "#ifndef ECU_LIFT_INTERPOLATION_SPEED_MM_S" in config
    assert "#define ECU_LIFT_INTERPOLATION_SPEED_MM_S" in config
    assert "ECU_LIFT_MM_TO_COUNTS * ECU_LIFT_INTERPOLATION_SPEED_MM_S" in config
    assert "#define ECU_REMOTE_MAX_HEIGHT_RATE_MM_S   ECU_LIFT_INTERPOLATION_SPEED_MM_S" in config
    assert "#ifndef ECU_LIFT_PROFILE_VELOCITY_UNITS" in config
    assert "lift_speed_um_s=%lu" in monitor
    assert "lift_profile_velocity=%ld" in monitor
    assert 'sdk_compile_definitions("-DECU_LIFT_INTERPOLATION_SPEED_MM_S=${ECU_LIFT_SPEED_MM_S}")' in cmake
    assert 'sdk_compile_definitions("-DECU_LIFT_PROFILE_VELOCITY_UNITS=${ECU_LIFT_PROFILE_VELOCITY_RAW}")' in cmake


def test_lift_preoperational_bootstrap_does_not_require_tpdo(root: pathlib.Path) -> None:
    source = _read(root, "ecu/devices/src/lift_hydraulic_device.c")
    stopped = source.split(
        "if (state->lift_interpolation_state == LIFT_INTERPOLATION_STATE_STOPPED) {"
    )[-1].split("if (state->lift_requested_direction !=", 1)[0]
    missing = stopped.split("if (!feedback_fresh) {", 1)[1].split(
        "if (state->lift_restart_requires_neutral)", 1
    )[0]
    assert "begin_lift_interpolation_setup(" in missing
    assert "LIFT_INTERP_DIRECTION_HOLD," in missing
    assert "false, now_ms" in missing
    assert "ECU_CANOPEN_LIFT_SETUP_TIMEOUT_MS" in missing
    assert "state->lift_full_setup_required = true" in missing
    assert stopped.index("if (!feedback_fresh)") < stopped.index(
        "if (!lift_direction_allowed_by_range(state, requested_direction))"
    )


def test_lift_leveling_handoff_uses_running_tolerance(root: pathlib.Path) -> None:
    source = _read(root, "ecu/devices/src/lift_hydraulic_device.c")
    handoff = source.split(
        "static bool lift_directional_alignment_feedback_stable(", 1
    )[1].split("static void resume_lift_stream_after_leveling", 1)[0]
    assert "ECU_LIFT_RUNNING_SPREAD_WARNING_COUNTS" in handoff
    assert "ECU_LIFT_ZERO_SPEED_VELOCITY_UNITS" not in handoff


def test_lift_following_error_is_diagnostic_only(
    root: pathlib.Path,
) -> None:
    source = _read(root, "ecu/devices/src/lift_hydraulic_device.c")
    governor = source.split(
        "static int32_t lift_feedback_governed_speed_counts_per_sec", 1
    )[1].split("static void lift_progress_watchdog_rebaseline", 1)[0]
    running = source.split(
        "static bool queue_lift_interpolation_group", 1
    )[1].split("static bool queue_lift_interpolation_trigger", 1)[0]
    assert "progress_stalled" in running
    assert "delta_counts = lift_interpolation_delta_counts" in running
    assert "following_error_guarded" not in running
    assert "state->lift_governor_error_hold_counts = following_error" in governor
    assert "return ECU_LIFT_INTERPOLATION_SPEED_COUNTS_PER_SEC" in governor
    assert "ECU_LIFT_FOLLOWING_ERROR_GUARD_COUNTS" not in governor
    assert "speed_span * remaining_span" not in governor
    assert "LIFT_INTERPOLATION_STATE_STOPPING" not in governor
    assert "begin_lift_leveling(" not in running.split("static void begin_lift_leveling", 1)[0]


def test_lift_settle_observation_is_bounded_and_precedes_start(
    root: pathlib.Path,
) -> None:
    source = _read(root, "ecu/devices/src/lift_hydraulic_device.c")
    settling = source.split(
        "if (state->lift_interpolation_state ==\n            LIFT_INTERPOLATION_STATE_SETTLING)",
        1,
    )[1].split(
        "if (state->lift_interpolation_state == LIFT_INTERPOLATION_STATE_STOPPED)",
        1,
    )[0]
    assert settling.index("stop_lift_after_setup_timeout") < settling.index("lift_axes_settled(")
    assert settling.index("lift_axes_settled(") < settling.index("lift_enable_settle_until_ms")
    assert settling.index("!settled") < settling.index("SERVO_DRIVE_CONTROL_ENABLE_OPERATION")
    assert "LIFT_INTERPOLATION_STATE_RUNNING" not in settling


def test_lift_does_not_relevel_inside_running_spread_band(root: pathlib.Path) -> None:
    source = _read(root, "ecu/devices/src/lift_hydraulic_device.c")
    # The realtime request must never enter the slow leveling detour.  Spread
    # remains a diagnostic/final-arrival value, not a motion gate.
    setup = source.split("if (state->lift_interpolation_state ==\n            LIFT_INTERPOLATION_STATE_SETTLING)", 1)[1]
    setup = setup.split("if (state->lift_interpolation_state ==\n            LIFT_INTERPOLATION_STATE_STOPPED)", 1)[0]
    assert "state->lift_start_with_leveling = false;" in setup


PERIOD_MS = 20
Q30_ONE = 1 << 30


def _read(root: pathlib.Path, relative: str) -> str:
    return (root / relative).read_text(encoding="utf-8")


def _checked_i64(value: int) -> int:
    assert INT64_MIN <= value <= INT64_MAX
    return value


def _c_div(numerator: int, denominator: int) -> int:
    assert denominator > 0
    return numerator // denominator if numerator >= 0 else -((-numerator) // denominator)


def _alignment_target(origin: int, common: int, index: int, count: int) -> int:
    if index == 0:
        return origin
    if count == 0 or index >= count:
        return common
    time_q30 = _c_div(_checked_i64(index * Q30_ONE), count)
    time_squared_q30 = _c_div(
        _checked_i64(time_q30 * time_q30), Q30_ONE
    )
    smoothstep_q30 = _c_div(
        _checked_i64(
            time_squared_q30 * (3 * Q30_ONE - 2 * time_q30)
        ),
        Q30_ONE,
    )
    return origin + _c_div(
        _checked_i64((common - origin) * smoothstep_q30), Q30_ONE
    )


def _alignment_sample_count(origins: tuple[int, ...], common: int) -> int:
    distance = max(abs(common - origin) for origin in origins)
    numerator = _checked_i64(3 * distance * 1000)
    denominator = 2 * (COUNTS_PER_MM * 2) * PERIOD_MS
    return max(3, (numerator + denominator - 1) // denominator)


def test_lift_fixed_q30_alignment_is_full_range_safe_and_monotonic(
    root: pathlib.Path,
) -> None:
    del root
    origins = (
        -10000,
        -(COUNTS_PER_MM * 125),
        -(COUNTS_PER_MM * 300),
        -(COUNTS_PER_MM * 500),
    )

    for common in (min(origins), max(origins)):
        count = _alignment_sample_count(origins, common)
        trajectories = [
            [_alignment_target(origin, common, index, count)
             for index in range(count + 1)]
            for origin in origins
        ]
        for origin, trajectory in zip(origins, trajectories):
            assert trajectory[0] == origin
            assert trajectory[-1] == common
            if common < origin:
                assert all(a >= b for a, b in zip(trajectory, trajectory[1:]))
                assert all(common <= value <= origin for value in trajectory)
            else:
                assert all(a <= b for a, b in zip(trajectory, trajectory[1:]))
                assert all(origin <= value <= common for value in trajectory)

        leading_axis = origins.index(common)
        assert set(trajectories[leading_axis]) == {common}
        spreads = [max(values) - min(values) for values in zip(*trajectories)]
        assert spreads[-1] == 0
        assert all(a >= b for a, b in zip(spreads, spreads[1:]))


def _u32(value: int) -> int:
    return value & UINT32_MASK


class _SendDeadline:
    def __init__(self, last_ms: int) -> None:
        self.last_ms = _u32(last_ms)

    def submit_if_due(self, now_ms: int, accepted: bool = True) -> bool:
        now_ms = _u32(now_ms)
        if _u32(now_ms - self.last_ms) < PERIOD_MS or not accepted:
            return False
        elapsed = _u32(now_ms - self.last_ms)
        self.last_ms = (_u32(self.last_ms + PERIOD_MS)
                        if elapsed < 2 * PERIOD_MS else now_ms)
        return True


def test_lift_deadline_preserves_phase_without_replaying_missed_periods(
    root: pathlib.Path,
) -> None:
    del root
    model = _SendDeadline(0)
    polls = ((19, True), (20, True), (39, True), (47, True),
             (60, True), (66, True), (67, True), (108, False),
             (109, True), (128, True), (129, True))
    sends = [now for now, accepted in polls
             if model.submit_if_due(now, accepted)]
    assert sends == [20, 47, 60, 109, 129]
    # A stable 1 ms wake-up delay must not accumulate into FIFO starvation.
    model = _SendDeadline(0)
    for period in range(1, 1001):
        assert model.submit_if_due(period * PERIOD_MS + 1)
    assert model.last_ms == 1000 * PERIOD_MS
    assert not model.submit_if_due(1000 * PERIOD_MS + 1)


def test_lift_uneven_origins_have_no_step_reversal_or_separate_leveling(
    root: pathlib.Path,
) -> None:
    source = _read(root, "ecu/devices/src/lift_hydraulic_device.c")
    assert "distance * progress / total" in source
    assert "lift_start_with_leveling = true" not in source
    for heights in ((202, 205, 203, 215), (0, 1, 2, 0), (495, 498, 497, 496)):
        origins = tuple(-height * COUNTS_PER_MM for height in heights)
        endpoints = (490,) if min(heights) < 10 else (10,) if max(heights) > 490 else (10, 490)
        for endpoint in endpoints:
            target = -endpoint * COUNTS_PER_MM
            total = max(abs(target - origin) for origin in origins)
            previous = origins
            last_progress = 0
            for progress in list(range(0, total, 104857)) + [total]:
                points = tuple(origin + _c_div(
                    _checked_i64((target - origin) * progress), total
                ) for origin in origins)
                for origin, old, point in zip(origins, previous, points):
                    assert min(origin, target) <= point <= max(origin, target)
                    assert (point - old) * (target - origin) >= 0
                    assert abs(point - old) <= progress - last_progress + 1
                previous, last_progress = points, progress
            assert previous == (target,) * 4


def test_lift_deadline_is_uint32_wrap_safe(root: pathlib.Path) -> None:
    del root
    model = _SendDeadline(0xFFFFFFF0)
    assert not model.submit_if_due(0x00000003)
    assert model.submit_if_due(0x00000004)
    assert not model.submit_if_due(0x00000017)
    assert model.submit_if_due(0x00000018)


def _governor_hold(held: int, raw: int, release: int) -> int:
    if raw >= held:
        return raw
    return max(raw, held - release)


def test_lift_governor_peak_hold_prevents_one_cycle_speed_jump(
    root: pathlib.Path,
) -> None:
    del root
    release = COUNTS_PER_MM // 4
    raw_normal = COUNTS_PER_MM * 2
    held = COUNTS_PER_MM * 9
    history = [held]
    for _ in range(40):
        previous = held
        held = _governor_hold(held, raw_normal, release)
        assert 0 <= previous - held <= release
        history.append(held)
    assert history[1] > raw_normal
    assert history[-1] == raw_normal

    previous = held
    worse = COUNTS_PER_MM * 9
    assert _governor_hold(previous, worse, release) == worse


class _StarvationGate:
    def __init__(self) -> None:
        self.candidate_since: int | None = None
        self.not_before = 0

    def update(self, now: int, eligible: bool) -> bool:
        now = _u32(now)
        if not eligible:
            self.candidate_since = None
            return False
        if self.candidate_since is None:
            self.candidate_since = now
            return False
        if _u32(now - self.candidate_since) < 500:
            return False
        if _u32(now - self.not_before) >= (1 << 31):
            return False
        self.candidate_since = None
        self.not_before = _u32(now + 1000)
        return True


def test_lift_starvation_requires_500ms_and_immediate_cooldown(
    root: pathlib.Path,
) -> None:
    del root
    model = _StarvationGate()
    assert not model.update(1000, True)
    assert not model.update(1499, True)
    assert model.update(1500, True)
    assert not model.update(1520, True)
    assert not model.update(2020, True)
    assert not model.update(2499, True)
    assert model.update(2500, True)


def test_lift_c_source_is_bound_to_anti_jitter_reference(root: pathlib.Path) -> None:
    lift_c = _read(root, "ecu/devices/src/lift_hydraulic_device.c")
    lift_h = _read(root, "ecu/devices/include/lift_hydraulic_device.h")
    config_h = _read(root, "ecu/config/include/ecu_config.h")

    deadline = lift_c.split(
        "static void lift_stream_advance_send_deadline", 1
    )[1].split("static bool lift_positions_at_target", 1)[0]
    assert "state->last_lift_interpolation_ms = now_ms;" in deadline
    assert "scheduled_ms" not in deadline
    assert "lift_governor_error_hold_counts" in lift_h
    assert "ECU_LIFT_INTERPOLATION_SPEED_COUNTS_PER_SEC" in config_h
    assert "lift_starvation_candidate_since_ms" in lift_h
    assert "ECU_LIFT_STARVATION_CONFIRM_MS" in config_h
    assert "state->lift_recovery_not_before_ms =" in lift_c
    assert "ECU_LIFT_PREALIGN_STABLE_SAMPLES" in lift_c
    assert "ECU_LIFT_MM_TO_COUNTS * 0.1f" in config_h
    assert "lift_full_setup_required" in lift_h


def test_lift_range_reject_cannot_loop_enable_and_sdo_setup(
    root: pathlib.Path,
) -> None:
    lift_c = _read(root, "ecu/devices/src/lift_hydraulic_device.c")

    stopping = lift_c.split(
        "if (state->lift_interpolation_state ==\n"
        "            LIFT_INTERPOLATION_STATE_STOPPING)",
        1,
    )[1].split(
        "if (state->lift_interpolation_state ==\n"
        "            LIFT_INTERPOLATION_STATE_STARVATION_CLEARING)",
        1,
    )[0]
    assert "state->lift_interpolation_state = LIFT_INTERPOLATION_STATE_STOPPED" in stopping
    assert "begin_lift_interpolation_setup" not in stopping
    assert "begin_prepared_lift_enable" not in stopping

    ready = lift_c.split(
        "LIFT_INTERPOLATION_STATE_READY_TO_SWITCH_ON", 2
    )[2].split("LIFT_INTERPOLATION_STATE_SWITCHING_ON", 1)[0]
    assert "lift_direction_allowed_by_range(state, setup_direction)" in ready
    assert ready.index("lift_direction_allowed_by_range") < ready.index(
        "SERVO_DRIVE_CONTROL_SWITCH_ON"
    )

    timeout = lift_c.split(
        "static bool stop_lift_after_setup_timeout", 1
    )[1].split("\n}", 1)[0]
    assert "lift_restart_requires_neutral = true" in timeout
    assert "SERVO_DRIVE_CONTROL_DISABLE_VOLTAGE" in timeout
    assert "LIFT_INTERPOLATION_STATE_STOPPING" in timeout
    assert "LIFT_INTERPOLATION_STATE_FAULT" not in timeout


def test_canopen_emcy_observer_preserves_7390_and_fits_hardware_filters(
    root: pathlib.Path,
) -> None:
    cmake = _read(root, "ecu/apps/agri_chassis_control_cpu0/CMakeLists.txt")
    service_h = _read(root, "ecu/drivers/canopen/include/canopen_master_service.h")
    service_c = _read(root, "ecu/drivers/canopen/src/canopen_master_service.c")
    lift_h = _read(root, "ecu/devices/include/lift_hydraulic_device.h")
    lift_c = _read(root, "ecu/devices/src/lift_hydraulic_device.c")

    assert 'sdk_compile_definitions("-DCO_CONFIG_TIME=0")' in cmake
    assert 'sdk_compile_definitions("-DCO_CONFIG_LSS=0")' in cmake
    assert "CANOPEN_MASTER_RX_OBSERVER_CAPACITY (16U)" in service_c
    for token in [
        "emcy_rx_count",
        "emcy_fault_count",
        "last_emcy_fault_code",
        "last_emcy_fault_info",
        "emcy_observer_registered",
    ]:
        assert token in service_h, token

    callback = service_c.split("static void emcy_rx_callback", 2)[2].split(
        "static uint16_t find_free_canopen_rx_slot", 1
    )[0]
    assert "cob_id <= CANOPEN_MASTER_EMCY_BASE" in callback
    assert "dlc != 8U" in callback
    assert "error_code != 0U" in callback
    assert "feedback->emcy_fault_count++" in callback
    assert "last_emcy_fault_code = error_code" in callback

    register = service_c.split("static void register_bus_tpdo_observers", 1)[1].split(
        "static bool node8_tpdo1_acceptance_workaround_enabled", 1
    )[0]
    assert "emcy_rx_callback" in register
    assert "CANOPEN_MASTER_EMCY_RANGE_MASK" in register

    assert "lift_emcy_fault_count_seen" in lift_h
    refresh = lift_c.split("static bool refresh_lift_feedback", 1)[1].split(
        "static bool servo_setup_feedback_allows_ready", 1
    )[0]
    assert "feedback.emcy_fault_count" in refresh
    assert "feedback.bootup_count != state->lift_bootup_count_seen[leg]" in refresh
    assert "state->lift_emcy_fault_count_seen[leg]" in refresh
    assert "fault_mask |= (1UL << leg)" in refresh
    assert "uint32_t fault_mask = state->lift_axis_fault_mask" in refresh
    assert "feedback.tpdo1_fresh && feedback.fault_latched != 0U" in refresh

    fault_disable = lift_c.split(
        "static bool queue_lift_axis_fault_disable", 1
    )[1].split("static void reset_lift_motion_state", 1)[0]
    assert "SERVO_DRIVE_CONTROL_DISABLE_VOLTAGE" in fault_disable
    assert "LIFT_INTERPOLATION_STATE_STOPPING" in fault_disable
    assert "state->lift_restart_requires_neutral = true" in fault_disable
    assert "return all_fresh && fault_mask == 0U" in refresh
    assert refresh.index("continue;") < refresh.index("state->lift_emcy_fault_count_seen[leg]")
    setup_complete = lift_c.split("static bool lift_setup_completed", 1)[1].split(
        "static int32_t lift_interpolation_delta_counts", 1
    )[0]
    assert "state->lift_axis_fault_mask = 0U" in setup_complete
    process = lift_c.split("static bool process_lift_interpolation", 1)[1].split(
        "static bool build_pump_velocity_request", 1
    )[0]
    stopped = process.split(
        "if (state->lift_interpolation_state == LIFT_INTERPOLATION_STATE_STOPPED)",
        1,
    )[1].split(
        "if (state->lift_requested_direction != (int8_t)requested_direction",
        1,
    )[0]
    sticky_fault = stopped.split("state->lift_axis_fault_mask != 0U", 1)[1].split(
        "if (feedback_fresh)", 1
    )[0]
    assert "begin_lift_interpolation_setup" in sticky_fault
    assert "LIFT_INTERPOLATION_STATE_FAULT" not in sticky_fault
    assert stopped.index("if (state->lift_restart_requires_neutral)") < stopped.index(
        "state->lift_axis_fault_mask != 0U")
    assert "canopen->snapshot.steer_tpdo_observer_ready" in process
    assert "canopen->snapshot.emcy_observer_registered" in process
    assert "if (safe_stop_requested)" in process
    assert "state->lift_full_setup_required = true" in process
    stopping = process.split("LIFT_INTERPOLATION_STATE_STOPPING) {", 1)[1].split(
        "LIFT_INTERPOLATION_STATE_STARVATION_CLEARING", 1
    )[0]
    assert "!state->lift_full_setup_required" in stopping
    assert "state->lift_restart_requires_neutral" in stopping
    safe_fault = process.split(
        "if (state->lift_interpolation_state ==\n"
        "                LIFT_INTERPOLATION_STATE_FAULT)",
        1,
    )[1].split("return queue_lift_interpolation_trigger", 1)[0]
    assert "if (!high_voltage_feedback_ready)" in safe_fault
    assert "reset_lift_motion_state(state, now_ms)" in safe_fault
    guard = process.split("if (lift_output_in_progress(", 1)[1].split(
        "LIFT_INTERPOLATION_STATE_STARVATION_CLEARING", 1)[0]
    assert "desired_direction == LIFT_INTERP_DIRECTION_HOLD" in guard
    assert "SERVO_DRIVE_CONTROL_DISABLE_VOLTAGE" in guard
    assert guard.index("refresh_lift_feedback") < guard.index("queue_lift_axis_fault_disable")
    assert "state->lift_disable_pending = true" in guard


def test_lift_emcy_report_does_not_depend_on_verbose_logging(root: pathlib.Path) -> None:
    source = _read(root, "ecu/diag/src/runtime_monitor.c")
    assert "[ECU LIFT EMCY]" in source
    events = source.split("static void print_lift_emcy_events(", 1)[1].split(
        "void runtime_monitor_print_cpu0", 1)[0]
    assert "last_emcy_fault_code" in events
    assert "emcy_fault_count" in events and "reported" in events
    regular = source.split("[ECU HYD]", 1)[1].split("#if ECU_DEBUG_MONITOR_VERBOSE", 1)[0]
    assert "print_lift_emcy_events(snapshot)" in regular
