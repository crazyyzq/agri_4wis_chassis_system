"""Run the actual CPU0 debug ELF offline; never opens a CAN or J-Link device.

Requires unicorn and pyelftools. Example from the repository root:
    python tests/target/canopen_emcy_replay.py tmp/cmake_cpu0/output/demo.elf

The receive test replaces the board, RTOS lock, allocator and CAN peripherals.
The lift test also models FIFO availability/completion at the submission
boundary. The actual linked FSM, PDO builders and receive path run unmodified.
"""

import argparse
import csv
import struct
from collections import Counter, deque

from elftools.elf.elffile import ELFFile
from unicorn import UC_ARCH_RISCV, UC_HOOK_CODE, UC_MODE_RISCV32, Uc
from unicorn.riscv_const import (
    UC_RISCV_REG_A0, UC_RISCV_REG_GP, UC_RISCV_REG_PC, UC_RISCV_REG_RA,
    UC_RISCV_REG_SP,
)


class CPU0:
    def __init__(self, elf):
        self.cpu = cpu = Uc(UC_ARCH_RISCV, UC_MODE_RISCV32)
        for start, size in [(0, 0x100000), (0x01080000, 0x100000),
                            (0x80000000, 0x100000), (0xE4000000, 0x10000)]:
            cpu.mem_map(start, size)
        for seg in elf.iter_segments():
            if seg['p_type'] == 'PT_LOAD' and seg['p_filesz']:
                cpu.mem_write(seg['p_vaddr'], seg.data())
        self.symbols = {s.name: s['st_value'] for s in
                        elf.get_section_by_name('.symtab').iter_symbols()}
        cpu.reg_write(UC_RISCV_REG_GP, self.symbols['__global_pointer$'])
        self.heap = 0x20000
        self.calls = Counter()
        self.fail_can_init = None
        for name in ('board_set_can_termination', 'board_init_can_clock',
                     'board_init_can', 'can_init', 'can_deinit', 'calloc',
                     'canopen_master_lock', 'canopen_master_unlock', 'iprintf',
                     'can_read_received_message'):
            pc = self.symbols[name]
            cpu.hook_add(UC_HOOK_CODE, self.peripheral, name, pc, pc)
        self.fields = {}
        self.sizes = {}
        for cu in elf.get_dwarf_info().iter_CUs():
            for die in cu.iter_DIEs():
                if die.tag != 'DW_TAG_typedef' or 'DW_AT_name' not in die.attributes:
                    continue
                name = die.attributes['DW_AT_name'].value.decode()
                if name not in ('canopen_node_feedback_t', 'CO_t', 'CO_SDOclient_t',
                                'canopen_master_service_t', 'canopen_master_snapshot_t',
                                'vehicle_actuator_command_t', 'remote_control_request_t',
                                'lift_hydraulic_device_state_t', 'lift_soft_stop_t',
                                'canopen_master_sdo_read_request_t',
                                'canopen_master_sdo_write_request_t',
                                'canopen_master_pdo_request_t',
                                'canopen_master_pdo_group_descriptor_t') or name in self.fields:
                    continue
                obj = die.get_DIE_from_attribute('DW_AT_type')
                self.sizes[name] = obj.attributes['DW_AT_byte_size'].value
                self.fields[name] = {
                    m.attributes['DW_AT_name'].value.decode():
                    m.attributes['DW_AT_data_member_location'].value
                    for m in obj.iter_children() if m.tag == 'DW_TAG_member'
                }

    def peripheral(self, cpu, address, size, name):
        self.calls[name] += 1
        result = int(name == 'canopen_master_lock')
        if name == 'calloc':
            result = self.heap
            size = cpu.reg_read(UC_RISCV_REG_A0) * cpu.reg_read(UC_RISCV_REG_A0 + 1)
            self.heap += (size + 15) & ~15
            assert self.heap < 0x40000
        elif name == 'can_read_received_message':
            cpu.mem_write(cpu.reg_read(UC_RISCV_REG_A0 + 1), self.frame)
        elif name == 'can_init' and self.calls[name] == self.fail_can_init:
            result = 1
        cpu.reg_write(UC_RISCV_REG_A0, result)
        cpu.reg_write(UC_RISCV_REG_PC, cpu.reg_read(UC_RISCV_REG_RA))

    def call(self, name, *args):
        cpu = self.cpu
        for i, arg in enumerate(args):
            cpu.reg_write(UC_RISCV_REG_A0 + i, arg)
        cpu.reg_write(UC_RISCV_REG_SP, 0x80000)
        cpu.reg_write(UC_RISCV_REG_RA, 0x90000)
        try:
            cpu.emu_start(self.symbols[name], 0x90000, count=500000)
            assert cpu.reg_read(UC_RISCV_REG_PC) == 0x90000, 'instruction limit'
        except Exception as exc:
            raise RuntimeError(f"{name}: pc={cpu.reg_read(UC_RISCV_REG_PC):#x}") from exc
        return cpu.reg_read(UC_RISCV_REG_A0)

    def word(self, address):
        return int.from_bytes(self.cpu.mem_read(address, 4), 'little')

    def inject(self, bus, ident, payload):
        self.frame = struct.pack('<II', ident, len(payload)) + payload
        self.call('hpm_can_get_message', self.word(self.symbols['s_canopen_context'] + 4 * bus))

    def feedback(self, service, node, field):
        assert self.call('canopen_master_service_get_node_feedback', service, node, 0x10000)
        return self.word(0x10000 + self.fields['canopen_node_feedback_t'][field])


def replay(rv, bus, node):
    service = 0x40000 + bus * 0x10000
    assert rv.call('canopen_master_service_init', service, bus, 1000000, 127, node, 0)
    co = rv.word(rv.symbols['co'])
    client = rv.word(co + rv.fields['CO_t']['SDOclient'])
    initial = rv.calls['can_init']
    # The last observer must survive both repeated uploads and a node change.
    for step, dest in enumerate([node, node, node, node + 1] * 8):
        if step:
            assert rv.call('CO_SDOclient_setup', client, 0x600 + dest,
                           0x580 + dest, dest) == 0
            assert rv.call('CO_SDOclientUploadInitiate', client, 0x6041, 0, 100, 0) == 0
            rx_new = client + rv.fields['CO_SDOclient_t']['CANrxNew']
            reply = bytes.fromhex('4b 41 60 00 70 16 00 00')
            rv.inject(bus, 0x580 + dest + 1, reply)
            assert not rv.word(rx_new), 'foreign SDO response was accepted'
            rv.inject(bus, 0x580 + dest, reply)
            assert rv.word(rx_new), 'current SDO response was lost'
            rv.call('CO_SDOclientClose', client)
        rv.inject(bus, 0x080, b'')
        rv.inject(bus, 0x080 + node, bytes.fromhex('90 73 81 00 00 08 00 00'))
        rv.inject(bus, 0x080 + node, bytes(8))
        rv.inject(bus, 0x180 + node, bytes(8))
        rv.inject(bus, 0x280 + node, bytes(8))
        faults = rv.feedback(service, node, 'emcy_fault_count')
        assert faults == step + 1, f'CAN{bus+2} lost EMCY after {step} SDO binds: count={faults}'
        assert rv.feedback(service, node, 'last_emcy_fault_code') & 0xffff == 0x7390
        assert rv.feedback(service, node, 'emcy_rx_count') == 2 * faults
        assert rv.feedback(service, node, 'tpdo0_rx_count') == step + 1
        assert rv.feedback(service, node, 'tpdo1_rx_count') == step + 1
    assert rv.calls['can_init'] == initial, 'SDO binding reset the live CAN controller'
    print(f'CAN{bus+2} Node{node}: {faults} fault/clear pairs preserved; TPDO0/1 intact')
    return service


class Lift:
    """Inject measured frames and inspect all four RPDOs before FIFO dispatch."""
    nodes = (9, 11, 12, 10)
    state = 0x60000

    def __init__(self, rv, service):
        self.rv, self.service = rv, service
        self.config = rv.call('ecu_hardware_config_default')
        self.offset = rv.fields['lift_hydraulic_device_state_t']
        for function in ('realtime_pdo_idle', 'pdo_group_result',
                         'queue_pdo_batch_with_descriptor'):
            pc = rv.symbols['canopen_master_service_' + function]
            rv.cpu.hook_add(UC_HOOK_CODE, self.fifo, function, pc, pc)

    def fifo(self, cpu, address, size, name):
        result = 1
        if name == 'realtime_pdo_idle':
            result = int(self.idle)
        elif name == 'pdo_group_result':
            result = 2 if self.complete else 1
        else:
            req, count, desc = (cpu.reg_read(UC_RISCV_REG_A0 + i) for i in (1, 2, 3))
            d = self.rv.fields['canopen_master_pdo_group_descriptor_t']
            assert count == 4 and cpu.mem_read(desc + d['sync_after_arm'], 1) == b'\x01'
            key = 'canopen_master_pdo_request_t'
            f = self.rv.fields[key]
            batch = []
            for _ in range(count):
                cob = self.rv.word(req + f['cob_id']) & 0x7ff
                length = cpu.mem_read(req + f['size'], 1)[0]
                batch.append((cob, bytes(cpu.mem_read(req + f['data'], length))))
                req += self.rv.sizes[key]
            self.batches.append(batch)
        cpu.reg_write(UC_RISCV_REG_A0, result)
        cpu.reg_write(UC_RISCV_REG_PC, cpu.reg_read(UC_RISCV_REG_RA))

    def put(self, name, fmt, *values):
        self.rv.cpu.mem_write(self.state + self.offset[name], struct.pack('<' + fmt, *values))

    def respond_to_read(self, ms, **values):
        respond_to_lift_read(self.rv, self.service, ms, **values)

    def start(self, phase=7):
        self.idle = self.complete = True
        self.batches = []
        rv = self.rv
        self.time(0)
        rv.call('lift_hydraulic_device_init', self.state)
        self.put('lift_interpolation_state', 'I', phase)
        self.put('lift_requested_direction', 'b', 1)
        self.put('lift_active_direction', 'b', int(phase == 7))
        self.put('lift_command_target_position_counts', 'i', -10 * 262144)
        self.put('lift_emcy_fault_count_seen', '4I', *(
            rv.feedback(self.service, n, 'emcy_fault_count') for n in self.nodes))
        if 'lift_bootup_count_seen' in self.offset:
            self.put('lift_bootup_count_seen', '4I', *(
                rv.feedback(self.service, n, 'bootup_count') for n in self.nodes))
        for n in self.nodes:
            rv.inject(1, 0x180 + n, struct.pack('<ii', -52 * 262144, 0))
            rv.inject(1, 0x280 + n, struct.pack('<IHh', 0, 0x5237, 0))

    def time(self, ms):
        rv = self.rv
        rv.cpu.mem_write(rv.symbols['xTickCount'], struct.pack('<I', ms))
        rv.cpu.mem_write(self.service + rv.fields['canopen_master_service_t'][
            'callback_now_ms'], struct.pack('<I', ms))

    def tick(self, now, request=3, accepted=True, *, hv=True):
        direction = {3: 1, 2: 0xffffffff}.get(request, 0)
        target = 490.0 if request == 2 else 10.0
        args = (self.state, self.service, self.config, direction,
                int.from_bytes(struct.pack('<f', target), 'little'), request, int(hv), now)
        assert self.rv.call('process_lift_interpolation', *args) == accepted, f'FSM t={now}'

    def expect_group(self, word):
        assert len(self.batches) == 1, f'expected one {word:#06x} group, got {self.batches}'
        assert [(c, p[:3]) for c, p in self.batches[0]] == [
            (0x300 + n, struct.pack('<HB', word, 7)) for n in self.nodes]

    def alarm(self):
        self.rv.inject(1, 0x08a, bytes.fromhex('90 73 81 00 00 08 00 00'))
        self.rv.inject(1, 0x08a, bytes(8))

    def exercise(self):
        for phase in (7, 5, 6, 11, 12, 4, 14):
            self.start(phase)
            self.alarm()
            self.idle = False
            self.tick(2)
            assert not self.batches
            self.idle = True
            self.tick(4)
            self.expect_group(0)
            for t in range(6, 50, 2):
                self.tick(t)
            self.expect_group(0)
            assert self.rv.word(self.state + self.offset['lift_interpolation_state']) == 0
            self.tick(50, request=1)
            self.tick(52)
            assert self.rv.word(self.state + self.offset['lift_interpolation_state']) == 1
        print('Lift: transient Node10 EMCY preempts 7 active phases; neutral required to restart')

        self.start()
        self.put('lift_target_group_feedback_pending', '?', True)
        self.put('lift_target_group_tpdo0_baseline_count', '4I', *(
            self.rv.feedback(self.service, n, 'tpdo0_rx_count') for n in self.nodes))
        self.rv.inject(1, 0x28b, struct.pack('<IHh', 128, 0x5237, 0))
        self.tick(60)
        self.expect_group(0)
        self.start()
        self.tick(202)
        self.expect_group(0)
        self.start(phase=5)
        self.rv.inject(1, 0x18a, struct.pack('<ii', -2147483648, 0))
        self.tick(22)
        self.expect_group(0)
        print('Lift: vendor latch and stale feedback preempt point retry')

        self.start(phase=6)
        self.idle = False
        self.tick(2)
        self.idle = True
        self.tick(4)
        self.expect_group(0x3f)
        # A CAN ISR can run after the task took its timestamp. A newer valid
        # sample is not 0xffffffff milliseconds old.
        self.start(phase=6)
        self.time(5)
        self.rv.inject(1, 0x18a, struct.pack('<ii', -52 * 262144, 0))
        self.tick(4)
        self.expect_group(0x3f)
        self.rv.inject(1, 0x18d, struct.pack('<ii', 0, -2500000))
        assert self.rv.call('read_hydraulic_pump_feedback', self.state, self.service,
                            self.config, 4), 'new pump TPDO mistaken for timed-out sample'
        for request in (1, 2):
            self.start()
            self.put('lift_group_in_flight', '?', True)
            self.complete = False
            self.tick(2, request=request)
            self.complete = True
            self.tick(4, request=request if request == 2 else 3)
            self.expect_group(0)
        print('Lift: busy lane preserves start edge, neutral and reversal stop')

        self.start()
        # Simulate a controller outage. Do not emulate recovery of physical
        # registers: the first group on the next usable lane must be disable.
        self.rv.call('recover_lift_transport_state', self.state, 0, 10)
        self.tick(12)
        self.expect_group(0)
        self.tick(14)
        assert self.rv.word(self.state + self.offset['lift_interpolation_state']) == 0
        self.start()
        self.tick(2)
        self.rv.inject(1, 0x70a, bytes(1))
        self.rv.inject(1, 0x18a, struct.pack('<ii', -52 * 262144, 0))
        self.tick(4)
        self.expect_group(0)
        print('Lift: bus outage or lift node reboot invalidates an active stream')

        self.start(phase=5)
        self.put('lift_preload_group_pending', '?', True)
        self.put('lift_preload_points_completed', 'B', 2)
        self.put('lift_target_group_feedback_pending', '?', True)
        self.tick(4)
        self.tick(6)
        self.expect_group(0x3f)
        self.start(phase=1)
        self.put('lift_setup_nmt_sent_mask', 'I', 15)
        self.put('lift_setup_deadline_ms', 'I', 10)
        self.put('lift_setup_enable_operation', '?', True)
        queue_count = self.service + self.rv.fields['canopen_master_service_t']['command_queue_count']
        self.rv.cpu.mem_write(queue_count, b'\x01')
        self.tick(12, accepted=False)
        self.rv.cpu.mem_write(queue_count, b'\x00')
        assert self.rv.word(self.state + self.offset['lift_interpolation_state']) == 9
        print('Lift: delayed last preload counted once; busy setup queue has a deadline')

    def capture(self, path):
        """Replay the first retract after the 12:07:46 capture's start edge.

        Replay TPDOs and EMCYs only, using the recorded ms clock rounded to
        the next 2 ms task pass. Never feed recorded commands into the FSM.
        """
        with open(path, encoding='utf-8-sig') as source:
            frames = [(int(row['ms']), int(row['can_id'], 16), bytes.fromhex(row['data']))
                      for row in csv.DictReader(source) if row['channel'] == '1'
                      and 1400 <= int(row['ms']) <= 3100]
        self.start()
        self.put('last_lift_interpolation_ms', 'I', 1478)
        index = 0
        sent = []
        for now in range(1496, 3101, 2):
            while index < len(frames) and frames[index][0] <= now:
                stamp, cob, payload = frames[index]
                if (cob & 0x7f) in self.nodes and (cob & 0x780) in (0x80, 0x180, 0x280):
                    self.time(stamp)
                    self.rv.inject(1, cob, payload)
                index += 1
            self.time(now)
            self.tick(now)
            if self.batches:
                assert len(self.batches) == 1
                sent.append((now, self.batches.pop()))
        assert len(sent) > 40 and sent[-1][0] == 2534
        assert [t for t, _ in sent[:-1]] == list(range(1498, 2534, 20))
        assert all([c for c, _ in group] == [0x400 + n for n in self.nodes]
                   for _, group in sent[:-1])
        for axis in range(4):
            positions = [struct.unpack('<i', group[axis][1])[0] for _, group in sent[:-1]]
            assert all(x <= y for x, y in zip(positions, positions[1:]))
        self.batches.append(sent[-1][1])
        self.expect_group(0)
        print(f'CAN3 field replay: {len(sent)-1} monotonic groups; 2533 ms EMCY, '
              '2534 ms disable submitted, no later points with held request')

    def check_profile(self, speed_mm_s):
        """Read the real queued SDO values, without a CAN device or remote writes."""
        self.start(phase=1)
        self.put('lift_setup_enable_operation', '?', True)
        rv = self.rv
        service = rv.fields['canopen_master_service_t']
        request = 'canopen_master_sdo_write_request_t'
        offsets = rv.fields[request]
        count_addr = self.service + service['command_queue_count']
        assert rv.cpu.mem_read(count_addr, 1)[0] == 0
        assert rv.call('queue_lift_setup_sdos', self.state, self.service, self.config, 0)
        count = rv.cpu.mem_read(count_addr, 1)[0]
        base = self.service + service['command_queue']
        # The replay starts from a fresh, empty SDO queue.
        assert rv.cpu.mem_read(self.service + service['command_queue_tail'], 1)[0] == 0
        # 20 mm/s @ 2 rev/mm: 40 motor rev/s. BC2 velocity units are
        # 0.1 count/s, while one acceleration unit is 10 counts/s^2.
        expected = {0x6081: 16000000 if speed_mm_s == 6 else speed_mm_s * 262144 * 10}
        if speed_mm_s in (20, 25):
            expected.update({0x6083: 131072 if speed_mm_s == 20 else 262144,
                             0x6084: 131072})
        settings = {index: [] for index in expected}
        for i in range(count):
            entry = rv.cpu.mem_read(base + i * rv.sizes[request], rv.sizes[request])
            index = struct.unpack_from('<H', entry, offsets['index'])[0]
            if index not in settings:
                continue
            assert entry[offsets['subindex']] == 0 and entry[offsets['size']] == 4
            value = struct.unpack_from('<i', entry, offsets['value'])[0]
            settings[index].append((entry[offsets['node_id']], value))
        for index, value in expected.items():
            assert settings[index] == [(n, value) for n in self.nodes], (hex(index), settings[index])
            print(f'CAN3 setup: 0x{index:04X}:00 queued on all four axes: {value}')

    def stroke(self, extend, speed_mm_s, distance_mm=480):
        """Check rate as well as travel with delayed ideal feedback, not a load model."""
        request, direction, goal = (2, -1, 490) if extend else (3, 1, 10)
        # 262144 count/mm, 50 points/s. Allow integer rounding of one point.
        max_step = (speed_mm_s * 262144 + 49) // 50
        peak_step = 0
        self.start(phase=10)  # Disabled, mode and timing already configured.
        self.put('lift_requested_direction', 'b', direction)
        self.put('lift_command_target_position_counts', 'i', -262144 * goal)
        self.put('lift_setup_deadline_ms', 'I', 2000)
        origins = [-round((goal + direction * (distance_mm - d)) * 262144)
                   for d in (1, 0, 2, 0.5)]
        actual = last = origins
        prior_steps = [0] * 4
        max_rise = max_fall = 0
        pending = deque()
        controls, stamps = [], []
        for ms in range(2, 90000, 2):
            self.time(ms)
            if ms % 20 == 2:
                prior = actual
                if len(pending) >= 3:
                    actual = pending.popleft()
                for node, x, old in zip(self.nodes, actual, prior):
                    self.rv.inject(1, 0x180 + node, struct.pack('<ii', x, (x - old) * 500))
                    self.rv.inject(1, 0x280 + node, struct.pack('<IHh', 0, 0x5237, 0))
            self.respond_to_read(ms)
            self.tick(ms, request)
            if not self.batches:
                continue
            assert len(self.batches) == 1
            batch = self.batches.pop()
            if batch[0][0] == 0x309:
                word = batch[0][1][0]
                assert all(c == 0x300 + n and p[:3] == struct.pack('<HB', word, 7)
                           for n, (c, p) in zip(self.nodes, batch))
                controls.append(word)
                if word == 0:
                    break
                continue
            assert [c for c, _ in batch] == [0x400 + n for n in self.nodes]
            new = [struct.unpack('<i', p)[0] for _, p in batch]
            deltas = [(y - x) * direction for x, y in zip(last, new)]
            assert all(0 <= d <= max_step for d in deltas), (ms, deltas, max_step)
            peak_step = max(peak_step, *deltas)
            changes = [x - y for x, y in zip(deltas, prior_steps)]
            max_rise = max(max_rise, max(changes))
            max_fall = max(max_fall, -min(changes))
            if speed_mm_s in (20, 25):
                # At 20 ms, 5 mm/s^2 changes a step by 524.288 counts.
                # The previous 25 mm/s test build used twice the launch slope.
                rise_limit = 527 if speed_mm_s == 20 else 1051
                assert all(-527 <= change <= rise_limit for change in changes), (
                    distance_mm, ms, prior_steps, deltas)
            elif len(stamps) == 250:  # Legacy 6 and 10 mm/s profiles.
                assert peak_step >= max_step - 1, (speed_mm_s, peak_step, max_step)
            prior_steps = deltas
            if len(stamps) < 3:
                assert new == origins
            pending.append(new)
            stamps.append(ms)
            last = new
        if 'lift_read_verified_mask' in self.offset:
            assert controls == [7, 15, 15, 63, 0]
            # The trigger has its own SYNC between the third hold and first move.
            assert stamps[3] - stamps[2] >= 20
            assert all(b - a == 20 for i, (a, b) in enumerate(zip(stamps, stamps[1:])) if i != 2)
        else:  # Historical ELF files predate the post-enable anchor.
            assert controls == [7, 15, 63, 0]
            assert all(b - a == 20 for a, b in zip(stamps, stamps[1:]))
        assert actual == [-262144 * goal] * 4
        if distance_mm == 480:
            assert peak_step >= max_step - 1, (speed_mm_s, peak_step, max_step)
        if speed_mm_s in (20, 25):
            assert max(prior_steps) <= 527, prior_steps
            assert 522 <= max_fall <= 527, max_fall
        if speed_mm_s == 20:
            assert 522 <= max_rise <= 527, max_rise
            cruise = speed_mm_s * 262144 // 50
            if distance_mm < 80:
                assert peak_step < cruise, 'short travel must not reach cruise'
            elif distance_mm >= 80.5:
                assert peak_step == cruise, (distance_mm, peak_step)
        if speed_mm_s == 25:
            assert 1046 <= max_rise <= 1051, max_rise
            if distance_mm < 93.75:
                assert peak_step < max_step, 'short travel must not reach cruise'
            elif distance_mm == 94.0:
                # Each 20 ms launch increment is floor(52428.8) count/s.
                # After 125 samples that is 100 count/s (= 2 counts/point)
                # below cruise. Another full point needs about 0.5 mm.
                assert peak_step == max_step - 2, (distance_mm, peak_step)
            elif distance_mm >= 94.5:
                assert peak_step == max_step, (distance_mm, peak_step)
        self.time(ms + 2)
        self.tick(ms + 2, request)
        assert self.rv.word(self.state + self.offset['lift_interpolation_state']) == 0
        print(f'Ideal feedback: {distance_mm} mm, {len(stamps)} groups at 20 ms; '
              f'peak {peak_step} counts/step; max rise/fall {max_rise}/{max_fall}; '
              f'all reached {goal} mm and disabled at {ms} ms')

    def motion_feedback(self, ms, positions, steps, *, skip=None):
        self.time(ms)
        for node, position, step in zip(self.nodes, positions, steps):
            if node != skip:
                self.rv.inject(1, 0x180 + node, struct.pack('<ii', position, step * 500))
                self.rv.inject(1, 0x280 + node, struct.pack('<IHh', 0, 0x5237, 0))

    def pop_point(self):
        assert len(self.batches) == 1, self.batches
        batch = self.batches.pop()
        assert [c for c, _ in batch] == [0x400 + n for n in self.nodes], batch
        return [struct.unpack('<i', p)[0] for _, p in batch]

    def check_neutral_curve(self, ms, positions, steps, lag):
        """Model a bounded drive queue. Measure from TPDO0, not the last ECU point."""
        sign = 1 if steps[0] > 0 else -1
        queue = [[p - i * v for p, v in zip(positions, steps)] for i in range(lag, -1, -1)]
        origin = actual = queue[0]
        velocity = steps
        self.motion_feedback(ms + 2, actual, velocity)
        self.tick(ms + 2, 1)
        assert not self.batches, 'healthy neutral cut torque before ramping down'
        zero_samples = moving_points = 0
        for delay in range(20, 501, 20):
            feedback = queue.pop(0)
            if delay > 20:
                velocity = [p - old for p, old in zip(feedback, actual)]
            actual = feedback
            zero_samples = zero_samples + 1 if not any(velocity) else 0
            self.motion_feedback(ms + delay, actual, velocity)
            self.tick(ms + delay, 1)
            if self.batches and self.batches[0][0][0] == 0x309:
                self.expect_group(0)
                assert zero_samples >= 2 and moving_points >= 4, (delay, moving_points)
                assert actual == positions
                self.batches.clear()
                self.time(ms + delay + 2)
                self.tick(ms + delay + 2, 1)
                assert not self.batches
                assert self.rv.word(self.state + self.offset['lift_interpolation_state']) == 0
                extra = max(abs(p - o) for p, o in zip(positions, origin)) / 262144
                print(f'Neutral: lag={lag} points, {moving_points} ramp points, '
                      f'{extra:.3f} mm incl. queued travel, disable at {delay} ms')
                return moving_points
            target = self.pop_point()
            delta = [p - old for p, old in zip(target, positions)]
            assert all(0 <= sign * d <= sign * v for d, v in zip(delta, steps))
            assert all(0 <= sign * (p - o) <= 5 * 262144 for p, o in zip(target, origin))
            assert all(-490 * 262144 <= p <= -10 * 262144 for p in target)
            if any(delta):
                assert all(0 < sign * d < sign * v for d, v in zip(delta, steps))
                moving_points += 1
            queue.append(target)
            positions, steps = target, delta
        raise AssertionError('neutral did not disable the group within the stop budget')

    def check_cruise_interrupts(self, speed_mm_s):
        """Only healthy operator neutral may decelerate at cruise."""
        cruise = speed_mm_s * 262144 // 50
        ramp_ms = 4000 if speed_mm_s == 20 else 2500
        for request, reverse, sign, goal in ((2, 3, -1, 490), (3, 2, 1, 10)):
            for event, stop in (('neutral', 1), ('buffered', 1), ('long queue', 1), ('reverse', reverse),
                                ('safe stop', 0), ('EMCY', request)):
                self.start()
                self.put('lift_requested_direction', 'b', sign)
                self.put('lift_active_direction', 'b', sign)
                self.put('lift_command_target_position_counts', 'i', -262144 * goal)
                position, step = -250 * 262144, 0
                for ms in range(20, 5601, 20):
                    self.motion_feedback(ms, [position] * 4, [step] * 4)
                    self.tick(ms, request)
                    target = self.pop_point()[0]
                    step, position = target - position, target
                    if step == sign * cruise:
                        break
                assert ramp_ms <= ms <= ramp_ms + 40 and step == sign * cruise, (event, ms, step)
                if stop == 1:
                    lag = {'neutral': 0, 'buffered': 3, 'long queue': 5}[event]
                    n = self.check_neutral_curve(ms, [position] * 4, [step] * 4, lag)
                    # Four usable mm including previously issued travel;
                    # each pair of complementary weights adds one full step.
                    assert n == min(15, (2 * (4 * 262144 - lag * cruise)) // cruise)
                    continue
                self.time(ms + 2)
                if event == 'EMCY':
                    self.alarm()
                self.tick(ms + 2, stop)
                self.expect_group(0)
        print('Lift: both cruise directions ramp on neutral; reversal, safe stop and EMCY preempt')


def respond_to_lift_read(rv, can3, ms, *, mode=7, buffered=0, drive_status=None):
    """Complete one queued CAN3 upload in RAM, never touch a CAN adapter."""
    service = rv.fields['canopen_master_service_t']
    def address(field):
        return can3 + service[field]
    count = rv.cpu.mem_read(address('read_queue_count'), 1)[0]
    if not count:
        return
    name = 'canopen_master_sdo_read_request_t'
    tail = rv.cpu.mem_read(address('read_queue_tail'), 1)[0]
    entry = address('read_queue') + tail * rv.sizes[name]
    fields = rv.fields[name]
    node = rv.cpu.mem_read(entry + fields['node_id'], 1)[0]
    index = struct.unpack('<H', rv.cpu.mem_read(entry + fields['index'], 2))[0]
    sub = rv.cpu.mem_read(entry + fields['subindex'], 1)[0]
    status = (drive_status or {}).get(node, 0xf000)
    size, value = {(0x6061, 0): (1, mode), (0x60c4, 4): (4, buffered),
                   (0x1002, 0): (4, status)}[index, sub]
    assert node in Lift.nodes
    rv.cpu.mem_write(address('read_queue_tail'), bytes([(tail + 1) % 32]))
    rv.cpu.mem_write(address('read_queue_count'), bytes([count - 1]))
    rv.cpu.mem_write(address('active_sdo_start_ms'), struct.pack('<I', ms))
    snapshot = rv.fields['canopen_master_snapshot_t']
    def field(key):
        return address('snapshot') + snapshot[key]
    for key, fmt, val in [('node_id', 'B', node), ('index', 'H', index),
                          ('subindex', 'B', sub), ('size', 'B', size), ('value', 'I', value)]:
        rv.cpu.mem_write(field('last_sdo_' + key), struct.pack('<' + fmt, val))
    rv.cpu.mem_write(field('last_sdo_abort_code'), bytes(4))
    seq = field('sdo_upload_count')
    rv.cpu.mem_write(seq, struct.pack('<I', rv.word(seq) + 1))


def check_joystick(rv, speed_mm_s=None):
    req, cmd = 0x70000, 0x71000
    remote = rv.fields['remote_control_request_t']
    command = rv.fields['vehicle_actuator_command_t']
    # Track/suspension arbitration can suppress lift, but cannot turn a held
    # CH2 into an operator acknowledgement of a lift fault.
    cases = [(2, -1000, 2), (2, 1000, 3), (1, 0, 1),
             (5, 1000, 0), (4, -1000, 0), (7, 0, 0)]
    if 'lift_soft_stop' in rv.fields['lift_hydraulic_device_state_t']:
        cases.extend([(2, 0, 1), (3, 0, 0), (4, 0, 0), (5, 0, 0), (6, 0, 0)])
    for phase, stick, expected in cases:
        rv.cpu.mem_write(req, bytes(rv.sizes['remote_control_request_t']))
        rv.cpu.mem_write(cmd, bytes(rv.sizes['vehicle_actuator_command_t']))
        rv.cpu.mem_write(req + remote['adjust_state'], struct.pack('<I', phase))
        rv.cpu.mem_write(req + remote['clearance_per_mille'], struct.pack('<h', stick))
        rv.call('apply_remote_adjust_command', req, cmd)
        assert rv.word(cmd + command['lift_request']) == expected, (phase, stick)
        if speed_mm_s in (20, 25) and expected in (2, 3):
            rate, = struct.unpack('<f', rv.cpu.mem_read(cmd + command['height_rate_mm_s'], 4))
            assert rate == (speed_mm_s if expected == 2 else -speed_mm_s), (stick, rate)
    if 'lift_soft_stop' in rv.fields['lift_hydraulic_device_state_t']:
        for key, value in [('steer_zero_calibration_request', 1),
                           ('traction_quality', 1), ('traction_quality', 2)]:
            rv.cpu.mem_write(req, bytes(rv.sizes['remote_control_request_t']))
            rv.cpu.mem_write(req + remote['adjust_state'], struct.pack('<I', 1))
            rv.cpu.mem_write(req + remote[key], bytes([value]))
            rv.cpu.mem_write(cmd + command['lift_request'], struct.pack('<I', 1))
            rv.call('apply_remote_adjust_command', req, cmd)
            assert rv.word(cmd + command['lift_request']) == 0, key
    print('Arbiter: only actual stick neutral can acknowledge; up extends, down retracts')


def check_filter_failure(target, last_filter):
    """The SDK reports zero on can_init failure even for a nonzero slot."""
    target.fail_can_init = last_filter
    service = 0x50000
    initialized = target.call('canopen_master_service_init', service, 1, 1000000, 127, 10, 0)
    assert target.calls['can_init'] == last_filter
    snapshot = service + target.fields['canopen_master_service_t']['snapshot']
    flag = snapshot + target.fields['canopen_master_snapshot_t']['emcy_observer_registered']
    assert not initialized or not target.cpu.mem_read(flag, 1)[0], 'failed EMCY slot marked ready'
    print('CAN3: failed hardware filter installation is not advertised as ready')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('elf')
    parser.add_argument('--capture', help='CAN CSV from lift_post_ferrite_live_20261217_120746')
    strokes = parser.add_mutually_exclusive_group()
    for speed in (6, 10, 20, 25):
        strokes.add_argument(f'--stroke-{speed}', dest='stroke_speed', action='store_const',
                             const=speed, help=f'Exercise {speed} mm/s ELF in both directions')
    args = parser.parse_args()
    with open(args.elf, 'rb') as stream:
        target = CPU0(ELFFile(stream))
    can3 = replay(target, 1, 10)
    last_filter = target.calls['can_init']
    replay(target, 0, 5)
    lift = Lift(target, can3)
    if args.capture:
        lift.capture(args.capture)
    if args.stroke_speed:
        lift.stroke(True, args.stroke_speed)
        lift.stroke(False, args.stroke_speed)
        if args.stroke_speed in (20, 25):
            distances = ((25.0, 79.5, 80.0, 80.5) if args.stroke_speed == 20 else
                         (25.0, 93.5, 94.0, 94.5))
            for i, distance in enumerate(distances):
                lift.stroke(i % 2 == 0, args.stroke_speed, distance)
            lift.check_cruise_interrupts(args.stroke_speed)
    check_joystick(target, args.stroke_speed)
    lift.exercise()
    if args.stroke_speed:
        lift.check_profile(args.stroke_speed)
    with open(args.elf, 'rb') as stream:
        check_filter_failure(CPU0(ELFFile(stream)), last_filter)
