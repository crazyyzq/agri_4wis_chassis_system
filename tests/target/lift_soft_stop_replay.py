"""Exercise CPU0's neutral-stop and override paths without any hardware I/O."""
import struct
import sys
from random import Random
from unittest import TestCase, main

from canopen_emcy_replay import CPU0, ELFFile, Lift, replay


MM = 262144
NEUTRAL = 1
DISABLE = 0


class LiftSoftStop(TestCase):
    @classmethod
    def setUpClass(cls):
        with open(elf_path, 'rb') as stream:
            cls.rv = CPU0(ELFFile(stream))
        cls.lift = Lift(cls.rv, replay(cls.rv, 1, 10))

    def moving(self, offsets=(0, 0, 0, 0)):
        """Get real low-speed increments by executing ten normal 20 ms cycles."""
        lift = self.lift
        lift.start()
        self.pos = [-(230 + d) * MM for d in offsets]
        self.steps = [0] * 4
        for ms in range(20, 201, 20):
            lift.motion_feedback(ms, self.pos, self.steps)
            lift.tick(ms)
            target = lift.pop_point()
            self.steps = [p - old for p, old in zip(target, self.pos)]
            self.pos = target
        self.assertTrue(all(d > 0 for d in self.steps))

    def expect_result(self, code):
        lift = self.lift
        self.assertEqual(self.rv.word(lift.state + lift.offset['lift_neutral_result']), code)

    def braking(self):
        """Enter neutral with moving feedback and dispatch one braking point."""
        self.moving()
        lift = self.lift
        lift.motion_feedback(202, self.pos, self.steps)
        for ms in range(202, 220, 2):
            lift.time(ms)
            lift.tick(ms, NEUTRAL)
            self.assertFalse(lift.batches)
        lift.time(220)
        lift.tick(220, NEUTRAL)
        self.point = lift.pop_point()
        self.assertTrue(all(0 < p - v < d for p, v, d in zip(self.point, self.pos, self.steps)))

    def test_low_speed_unequal_origins_use_one_short_phase(self):
        self.moving((0, 2, -3, 1))
        self.assertGreater(len(set(self.steps)), 1)
        self.assertEqual(self.lift.check_neutral_curve(200, self.pos, self.steps, 3), 4)

    def test_trajectory_envelope_across_directions_and_remaining_travel(self):
        """Sweep the compiled integer planner, independently checking every point."""
        rng = Random(4521)
        rv = self.rv
        plan, issued, measured, result = 0x74000, 0x74100, 0x74200, 0x74300
        layout = rv.fields['lift_soft_stop_t']
        def write(address, values):
            rv.cpu.mem_write(address, struct.pack('<4i', *values))

        for _ in range(1500):
            sign = rng.choice([1, -1])
            end = (-10 if sign == 1 else -490) * MM
            room = rng.randint(1, 6 * MM)
            point = [end - sign * (room + rng.randint(0, MM)) for _ in range(4)]
            lag = rng.randint(0, 6)
            # Include steps up to the previous 25 mm/s limit. The new
            # 20 mm/s planner must reject oversized entries, not extend them.
            peak = rng.randint(20, MM // 2)
            steps = [rng.randint(peak // 2, peak) for _ in range(4)]
            origin = [p - sign * (d * lag + rng.randint(0, MM // 2)) for p, d in zip(point, steps)]
            write(plan + layout['step_counts'], [d * sign for d in steps])
            write(issued, point)
            write(measured, origin)
            valid = rv.call('lift_soft_stop_plan', plan, sign & 0xffffffff, end & 0xffffffff,
                            issued, measured, 0xfffffffc)
            # The shortest ramp has four moving points, totaling two entry steps.
            max_step = (20 * MM + 49) // 50
            fits = all(d <= max_step and (end - p) * sign >= 2 * d and (p - o) * sign + 2 * d <= 4 * MM
                       for p, o, d in zip(point, origin, steps))
            self.assertEqual(bool(valid), fits)
            if not valid:
                continue
            n = rv.word(plan + layout['intervals'])
            self.assertTrue(5 <= n <= 16)
            for j in range(n + 2):
                rv.cpu.mem_write(plan + layout['sent'], struct.pack('<I', j))
                rv.call('lift_soft_stop_next', plan, issued, result)
                target = struct.unpack('<4i', rv.cpu.mem_read(result, 16))
                delta = [(x - p) * sign for x, p in zip(target, point)]
                self.assertTrue(all(0 <= v <= old for v, old in zip(delta, steps)))
                self.assertTrue(all(0 <= (x - o) * sign <= 4 * MM and (end - x) * sign >= 0
                                    for x, o in zip(target, origin)))
                if j >= n - 1:
                    self.assertFalse(any(delta))
                point, steps = target, delta
                write(issued, point)

    def test_no_coast_when_motion_or_travel_is_not_confirmed(self):
        for event in ('stationary', 'backward', 'ahead', 'too_late', 'too_far',
                      'outside', 'near_limit', 'disabled'):
            with self.subTest(event=event):
                self.moving()
                lift = self.lift
                ms = 240 if event == 'too_late' else 202
                if event == 'stationary':
                    self.steps[1] = 0
                if event == 'backward':
                    self.steps[1] *= -1
                if event == 'ahead':
                    self.pos[2] += 1
                if event == 'too_far':
                    self.pos[3] -= 4 * MM
                if event == 'outside':
                    self.pos[0] = -495 * MM
                if event == 'near_limit':
                    self.pos = [-10 * MM - 100] * 4
                    lift.put('lift_target_position_counts', '4i', *self.pos)
                lift.motion_feedback(ms, self.pos, self.steps)
                if event == 'disabled':
                    self.rv.inject(1, 0x28b, struct.pack('<IHh', 0, 0x0040, 0))
                lift.tick(ms, NEUTRAL)
                lift.expect_group(DISABLE)

    def test_higher_priority_stop_interrupts_without_waiting_for_next_point(self):
        for event in ('safe', 'hv', 'EMCY', 'reboot', 'latch', 'repush', 'reverse'):
            with self.subTest(event=event):
                self.braking()
                lift = self.lift
                lift.time(222)
                if event == 'EMCY':
                    lift.alarm()
                if event == 'latch':
                    self.rv.inject(1, 0x28c, struct.pack('<IHh', 128, 0x5237, 0))
                if event == 'reboot':
                    self.rv.inject(1, 0x709, bytes(1))
                request = {'safe': 0, 'repush': 3, 'reverse': 2}.get(event, NEUTRAL)
                lift.tick(222, request, hv=event != 'hv')
                lift.expect_group(DISABLE)
                self.expect_result(5)
                if event in ('repush', 'reverse'):
                    for ms in range(224, 304, 2):
                        lift.time(ms)
                        lift.tick(ms, request)
                    lift.expect_group(DISABLE)
                    self.assertEqual(self.rv.word(lift.state + lift.offset['lift_interpolation_state']), 0)

    def test_no_retry_or_push_back_after_bad_feedback(self):
        for event in ('missing', 'opposite', 'overtaken', 'stationary', 'expired'):
            with self.subTest(event=event):
                self.braking()
                lift = self.lift
                ms = 440 if event == 'expired' else 240
                lift.time(ms)
                if event != 'expired':
                    if event == 'opposite':
                        self.steps[3] *= -1
                    if event == 'stationary':
                        self.steps[1] = 0
                    if event == 'overtaken':
                        self.point[0] += MM
                    lift.motion_feedback(ms, self.point, self.steps,
                                         skip=12 if event == 'missing' else None)
                lift.tick(ms, NEUTRAL)
                lift.expect_group(DISABLE)
                self.expect_result(5 if event == 'expired' else 3)

    def test_deferred_disable_cannot_be_replaced_by_another_soft_point(self):
        for block in ('idle', 'complete'):
            with self.subTest(block=block):
                self.braking()
                lift = self.lift
                setattr(lift, block, False)
                lift.motion_feedback(222, self.point, self.steps)
                lift.tick(222, 0)
                lift.time(240)
                lift.tick(240, NEUTRAL)
                self.assertFalse(lift.batches)
                setattr(lift, block, True)
                lift.time(242)
                lift.tick(242, NEUTRAL)
                lift.expect_group(DISABLE)

    def test_moving_feedback_cannot_extend_the_stop_deadline(self):
        self.braking()
        lift = self.lift
        for ms in range(240, 461, 20):
            lift.motion_feedback(ms, self.point, self.steps)
            lift.tick(ms, NEUTRAL)
            next_point = lift.pop_point()
            if ms >= 300:
                self.assertEqual(next_point, self.point)
            self.point = next_point
        # Neutral was sampled at 202, not at the prior point's 200 ms.
        lift.time(462)
        lift.tick(462, NEUTRAL)
        lift.expect_group(DISABLE)
        self.expect_result(4)

    def test_two_distinct_all_axis_standstill_reports_required(self):
        self.braking()
        lift = self.lift
        for ms in range(240, 301, 20):
            lift.motion_feedback(ms, self.point, self.steps)
            lift.tick(ms, NEUTRAL)
            self.point = lift.pop_point()
        for ms in (320, 340, 360):
            velocity = [0, 0, 0, self.steps[3] if ms == 340 else 0]
            lift.motion_feedback(ms, self.point, velocity)
            lift.tick(ms, NEUTRAL)
            self.assertEqual(lift.pop_point(), self.point)
            for now in range(ms + 2, ms + 20, 2):
                lift.time(now)
                lift.tick(now, NEUTRAL)
                self.assertFalse(lift.batches)
        lift.motion_feedback(380, self.point, [0] * 4)
        lift.tick(380, NEUTRAL)
        lift.expect_group(DISABLE)
        self.expect_result(1)


if __name__ == '__main__':
    elf_path = sys.argv.pop(1)
    main()
