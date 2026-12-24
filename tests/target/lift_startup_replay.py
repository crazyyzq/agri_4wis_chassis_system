"""Offline startup and interruption tests against CPU0 ELF. No hardware I/O."""
import struct
import sys
from unittest import TestCase, main

from canopen_emcy_replay import (CPU0, ELFFile, Lift, replay, UC_HOOK_CODE,
                                  UC_RISCV_REG_A0, UC_RISCV_REG_PC, UC_RISCV_REG_RA)


class LiftStartup(TestCase):
    @classmethod
    def setUpClass(cls):
        with open(elf_path, 'rb') as stream:
            cls.rv = CPU0(ELFFile(stream))
        cls.service = replay(cls.rv, 1, 10)
        cls.lift = Lift(cls.rv, cls.service)
        cls.nmt = []
        def accept_nmt(cpu, _address, _size, _data):
            cls.nmt.append((cpu.reg_read(UC_RISCV_REG_A0 + 1),
                            cpu.reg_read(UC_RISCV_REG_A0 + 2)))
            cpu.reg_write(UC_RISCV_REG_A0, 1)
            cpu.reg_write(UC_RISCV_REG_PC, cpu.reg_read(UC_RISCV_REG_RA))
        pc = cls.rv.symbols['canopen_master_service_request_nmt']
        cls.rv.cpu.hook_add(UC_HOOK_CODE, accept_nmt, None, pc, pc)

    def setUp(self):
        self.lift.start(10)  # RPDO switch-on; SDO setup already done.
        self.lift.put('lift_setup_deadline_ms', 'I', 1000)
        self.controls = []
        self.nmt.clear()
        self.points = []
        self.pos = [-200 * 262144] * 4
        self.service_fields = self.rv.fields['canopen_master_service_t']
        for queue in ['read', 'command']:
            for field in ['count', 'head', 'tail']:
                key = f'{queue}_queue_{field}'
                self.rv.cpu.mem_write(self.service + self.service_fields[key], bytes(1))

    def step(self, ms, *, status=0x1637, mode=7, request=3, missing=False,
             buffered=0, speed=0, disabled_currents=None, drive_status=None,
             reply=True):
        lift = self.lift
        lift.time(ms)
        if reply:
            lift.respond_to_read(ms, mode=mode, buffered=buffered, drive_status=drive_status)
        if ms % 20 == 2:
            for i, node in enumerate(lift.nodes):
                if i == 1 and missing:
                    continue
                self.rv.inject(1, 0x180 + node,
                               struct.pack('<ii', self.pos[i], speed if i == 1 else 0))
                # Type 10, not a TPDO1 on every SYNC.
                if disabled_currents is not None:
                    self.rv.inject(1, 0x280 + node, struct.pack(
                        '<IHh', 0, 0x1670, disabled_currents.get(node, 0)))
                elif ms % 200 == 2:
                    sw = status if i == 1 else 0x162f
                    self.rv.inject(1, 0x280 + node, struct.pack('<IHh', 0, sw, 0))
        lift.tick(ms, request)
        if not lift.batches:
            return
        self.assertEqual(len(lift.batches), 1)
        group = lift.batches.pop()
        base = group[0][0] - 9
        self.assertIn(base, (0x300, 0x400))
        self.assertEqual([c for c, _ in group], [base + n for n in lift.nodes])
        targets = [struct.unpack('<i', p[-4:])[0] for _, p in group]
        if base == 0x300:
            cw = group[0][1][0]
            self.assertTrue(all(p[:3] == bytes([cw, 0, 7]) for _, p in group))
            self.controls.append((ms, cw, targets))
        else:
            self.points.append((ms, targets))

    def words(self):
        return [word for _, word, _ in self.controls]

    def assert_no_setup(self):
        self.assertFalse(self.nmt, 'entered PRE-OP before confirming output shutdown')
        self.assertFalse(self.rv.cpu.mem_read(
            self.service + self.service_fields['command_queue_count'], 1)[0])
        self.assertFalse(self.controls or self.points)

    def test_hot_restart_requires_a_new_request_after_output_is_off(self):
        self.lift.start(0)
        # Captured rear-axis currents with 6041 already reporting disabled.
        for ms in range(2, 1400, 2):
            self.step(ms, disabled_currents={10: 498, 12: 692} if ms < 100 else {})
        self.assert_no_setup()
        self.step(1400, request=1, disabled_currents={})
        for ms in range(1402, 1490, 2):
            self.step(ms, disabled_currents={})
        self.assert_disabled_clear()

    def test_zero_current_alone_is_not_output_shutdown(self):
        for word in (0x7000, 0xb000):
            with self.subTest(status=hex(word)):
                self.lift.start(0)
                for ms in range(2, 180, 2):
                    self.step(ms, disabled_currents={}, drive_status={10: word} if ms < 50 else {})
                self.assert_no_setup()

    def test_no_off_ack_times_out_without_delayed_enable(self):
        self.lift.start(0)
        for ms in range(2, 1400, 2):
            self.step(ms, disabled_currents={}, reply=ms >= 1100)
        self.assert_no_setup()

    def test_neutral_cancels_the_read_only_preflight(self):
        self.lift.start(0)
        for ms in range(2, 180, 2):
            self.step(ms, disabled_currents={}, request=3 if ms < 8 else 1)
        self.assert_no_setup()

    def test_one_disabled_axis_cannot_be_dragged_by_other_three(self):
        for ms in range(2, 1900, 2):
            self.step(ms, status=0x0670)
        self.assertFalse(self.points, 'disabled Node11 received an interpolation stream')
        for ms in range(1900, 2600, 2):
            self.step(ms)
        self.assertEqual(self.words(), [7, 15, 15, 63])
        # Node11 first confirms enable at 2002 ms. Time spent disabled must
        # not count as the 300 ms of observed post-enable stability.
        self.assertGreaterEqual(self.controls[2][0], 2302)
        self.assertGreater(len(self.points), 4)

    def test_wrong_mode_has_deadline_no_motion_or_auto_restart(self):
        for ms in range(2, 5200, 2):
            self.step(ms, mode=3)
        self.assertEqual(self.words(), [7, 15, 0])
        self.assertFalse(self.points)

    def test_axis_disables_during_preload_no_start_edge(self):
        for ms in range(2, 1900, 2):
            if len(self.points) == 1:
                self.rv.inject(1, 0x28b, struct.pack('<IHh', 0, 0x0670, 0))
            self.step(ms)
        self.assertEqual(self.words(), [7, 15, 15, 0])

    def test_motion_while_preloading_does_not_trigger_old_origin(self):
        moved = False
        for ms in range(2, 1900, 2):
            if self.points and not moved:
                self.pos[1] += 262144
                moved = True
            self.step(ms)
        self.assertTrue(moved)
        self.assertEqual(self.words(), [7, 15, 15, 0])

    def test_no_buffer_ack_never_restarts_and_neutral_preempts_confirmation(self):
        for neutral in (False, True):
            with self.subTest(neutral=neutral):
                self.controls.clear()
                self.lift.start(7)
                for ms in range(2, 5750, 2):
                    if ms >= 5000:
                        self.rv.cpu.mem_write(
                            self.service + self.service_fields['read_queue_count'], bytes(1))
                    self.step(ms, request=1 if neutral and ms >= 5200 else 3)
                self.assertEqual(self.words(), [0])
                if neutral:
                    self.assertEqual(self.controls[0][0], 5200)

    def test_oscillation_does_not_reset_no_progress_watchdog(self):
        self.lift.start(7)
        for ms in range(2, 6100, 2):
            self.pos[1] = -200 * 262144 + (26214 if ms % 400 >= 200 else 0)
            self.step(ms)
        self.assertEqual(self.words(), [0])

    def test_after_trigger_missing_axis_can_never_get_motion(self):
        for ms in range(2, 2050, 2):
            self.step(ms, missing=63 in self.words())
        self.assertEqual(self.words(), [7, 15, 15, 63, 0])
        self.assertTrue(all(p == self.pos for _, p in self.points))

    def test_trigger_retry_cannot_submit_into_busy_lane(self):
        for ms in range(2, 2030, 2):
            elapsed = ms - self.controls[-1][0] if 63 in self.words() else 0
            self.lift.idle = not 12 <= elapsed < 44
            previous = len(self.points)
            self.step(ms, missing=0 < elapsed < 45)
            if not self.lift.idle:
                self.assertEqual(len(self.points), previous)
        self.assertEqual(self.words(), [7, 15, 15, 63])
        self.assertGreater(len(self.points), 4)

    def test_stable_handoff_and_fresh_trigger_feedback(self):
        for ms in range(2, 2400, 2):
            if ms == 1502:
                self.pos[1] += 13107  # Release drift of 0.05 mm before settling.
            pending = 63 in self.words()
            delay = ms - self.controls[-1][0] if pending else 0
            self.step(ms, missing=pending and delay < 50,
                      speed=2621440 if 1460 <= ms < 1660 else 0)
            if pending and delay < 50:
                self.assertTrue(all(p == self.pos for _, p in self.points))
        self.assertEqual(self.words(), [7, 15, 15, 63])
        self.assertGreaterEqual(self.controls[1][0] - self.controls[0][0], 50)
        self.assertGreaterEqual(self.controls[2][0], 1660)
        self.assertEqual(self.controls[2][2], self.controls[3][2])
        self.assertGreaterEqual(len(self.points), 4)
        first = next(t for t, p in self.points if p != self.pos)
        self.assertGreaterEqual(first - self.controls[-1][0], 70)
        self.assertTrue(all(p == self.pos for t, p in self.points if t < first))
        self.assertTrue(all(p[i] > self.pos[i] for t, p in self.points if t == first
                            for i in range(4)))

    def test_neutral_during_start_and_restart_do_not_replay_old_buffer(self):
        for ms in range(2, 500, 2):
            self.step(ms, request=1 if ms >= 400 else 3)
        self.assertEqual(self.words(), [7, 15, 0])
        self.assertFalse(self.points)
        for ms in range(500, 600, 2):
            self.step(ms, disabled_currents={})
        self.assertEqual(self.words(), [7, 15, 0], 're-enabled without SDO acknowledgement')
        self.assert_disabled_clear()
        # Only after every local write has received a simulated remote ACK.
        snap = self.service + self.service_fields['snapshot']
        addr = snap + self.rv.fields['canopen_master_snapshot_t']['sdo_download_count']
        queued = self.service + self.service_fields['command_queue_count']
        count = self.rv.cpu.mem_read(queued, 1)[0]
        self.rv.cpu.mem_write(addr, struct.pack('<I', self.rv.word(addr) + count))
        self.rv.cpu.mem_write(queued, bytes(1))
        for ms in range(600, 2600, 2):
            self.step(ms)
        self.assertEqual(self.words(), [7, 15, 0, 7, 15, 15, 63])
        self.assertEqual([n for n, _ in self.nmt], list(self.lift.nodes) * 2)
        self.assertEqual([cmd for _, cmd in self.nmt], [1] * 4 + [2] * 4)

    def assert_disabled_clear(self):
        req = 'canopen_master_sdo_write_request_t'
        f = self.rv.fields[req]
        count = self.rv.cpu.mem_read(self.service + self.service_fields['command_queue_count'], 1)[0]
        per_node = {n: [] for n in self.lift.nodes}
        base = self.service + self.service_fields['command_queue']
        for i in range(count):
            raw = self.rv.cpu.mem_read(base + i * self.rv.sizes[req], self.rv.sizes[req])
            per_node[raw[f['node_id']]].append((struct.unpack_from('<H', raw, f['index'])[0],
                                                raw[f['subindex']], raw[f['value']]))
        for node, writes in per_node.items():
            self.assertIn((0x60c4, 6, 0), writes, node)
            self.assertLess(writes.index((0x60c4, 6, 0)), writes.index((0x6040, 0, 6)))
            self.assertNotIn((0x6040, 0, 0x80), writes, 'no fault to clear')

    def test_cold_start_also_clears_before_shutdown(self):
        self.lift.start(1)
        self.lift.put('lift_setup_enable_operation', '?', True)
        self.assertTrue(self.rv.call('queue_lift_setup_sdos', self.lift.state, self.service,
                                     self.lift.config, 0))
        self.assert_disabled_clear()

    def test_empty_buffer_needs_sustained_stall_and_confirmed_empty_axes(self):
        self.lift.start(7)
        for ms in range(2, 5900, 2):
            self.step(ms)
        self.assertEqual(self.words(), [15, 63])
        self.assertGreaterEqual(self.controls[0][0], 5500)
        self.assertEqual(self.controls[1][2], self.pos)
        after = [p for t, p in self.points if t > self.controls[0][0]]
        self.assertEqual(after[:3], [self.pos] * 3)
        self.assertGreater(len(after), 3)

    def test_stuck_with_buffered_points_is_not_retriggered(self):
        self.lift.start(7)
        for ms in range(2, 6200, 2):
            self.step(ms, buffered=3)
        self.assertEqual(self.words(), [0])
        self.assertFalse(any(t > self.controls[0][0] for t, _ in self.points))

    def test_emcy_during_stall_probe_never_restarts(self):
        self.lift.start(7)
        for ms in range(2, 5750, 2):
            if ms == 5280:
                self.lift.alarm()
            self.step(ms)
        self.assertEqual(self.words(), [0])
        self.assertEqual(self.controls[0][0], 5280)


if __name__ == '__main__':
    elf_path = sys.argv.pop(1)
    main()
