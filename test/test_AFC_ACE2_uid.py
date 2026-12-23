"""AFC_ACE2_uid: an ACE 2 spool's tag UID, read over the MFRC522 register
commands, sets the lane's Spoolman spool."""

import ast
import contextlib
import importlib.util
import inspect
import itertools
import json
import os
import pathlib
import re
import struct
import tempfile
import threading
import traceback
import types
import unittest

_PATH = pathlib.Path(__file__).resolve().parents[1] / 'klippy' / 'extras' / 'AFC_ACE2_uid.py'
_SPEC = importlib.util.spec_from_file_location('AFC_ACE2_uid', _PATH)
mod = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(mod)


class Rejected(Exception):
    """A command the unit refused. On the printer this is ACESerialError, raised
    by send_command when the reply carries code != 0; the module catches any
    failure rather than importing that class, so the exact type is the one thing
    this fake does not need to match."""


class Tag:
    def __init__(self, uid_hex, supports_read=True, readable=None, flaky=False):
        self.uid = bytes.fromhex(uid_hex)
        self.state = 'idle'
        # READ (0x30). A MIFARE Classic-style clone wants authentication first
        # and answers a NAK, and the ACE's tags are known not to be NXP
        # (PLAN §19.3), so this is not a hypothetical.
        self.supports_read = supports_read
        # None: readable wherever it sits. A callable: True only once the tag is
        # far enough into the field - detection happens at field *entry*, so a
        # braked tag can select and still be too marginal to read, which is the
        # whole case centring exists for.
        self.readable = readable
        # A marginal spot that returns one good frame and then flickers
        # (multiACE ace_rc522.py:331). The flicker is a flipped byte, not a
        # miss: a miss is the easy failure, a quietly wrong frame is not.
        self.flaky = flaky
        self.reads = 0
        # Times a REQA or WUPA brought this tag out of idle or halt. A known
        # neighbour should be woken and halted once, not once per attempt -
        # re-walking its cascade every time is what held the printer at 0.8
        # attempts a second (PLAN §33.1).
        self.wakes = 0
        self.halts = 0

    def cl(self, level):
        if len(self.uid) == 4:
            return self.uid
        return bytes([mod.CASCADE_TAG]) + self.uid[:3] if level == 1 else self.uid[3:7]

    def memory(self):
        """Pages 0-3 as ISO 14443-3 lays them out: 16 bytes, UID and BCCs
        included, which is what makes a page read a second opinion on the UID
        rather than a repeat of anticollision."""
        if len(self.uid) == 7:
            return (self.uid[0:3] + bcc(bytes([mod.CASCADE_TAG]) + self.uid[0:3])
                    + self.uid[3:7]
                    + bcc(self.uid[3:7]) + b'\x48\x00\x00'
                    + b'\xe1\x10\x12\x00')
        return (self.uid[0:4] + bcc(self.uid) + b'\x08\x04\x00'
                + b'\x00\x00\x00\x00' + b'\x00\x00\x00\x00')


def bcc(b):
    return bytes([b[0] ^ b[1] ^ b[2] ^ b[3]])


#: Seconds of continuous RF field a tag needs before it can answer: the
#: ISO 14443-A guard time plus the tag's own power-up. A command sent sooner
#: than this after the field comes up reaches a tag with no power, and the
#: exchange times out. Measured in clock seconds, not register accesses,
#: because that is what the tag actually waits for.
FIELD_SETTLE_SECONDS = 0.005

#: Register accesses an exchange takes to complete once StartSend goes out. The
#: reply and its ComIrqReg bits do not exist before then, so a poll loop that
#: breaks out on a *stale* IRQ bit reads an empty FIFO.
REPLY_LATENCY = 2


class FakeChip:
    """Register-level MFRC522 with ISO 14443-A tags in its field."""

    def __init__(self, tags=(), capture=True, pending=None, clock=None):
        self.tags = list(tags)
        # capture: the strongest (first) tag drowns the others out, as one
        # reader on two spools mostly sees it; False: a bit-level collision
        self.capture = capture
        # pending: (time, tag) for a tag the feed sweeps into the field later
        self.pending = pending
        self.clock = clock or (lambda: 0.)
        self.powered = False
        self.regs = {}
        self.fifo = []
        self.command = 0
        self.irq = 0
        self.err = 0
        self.level = 0
        # Register accesses so far, and the clock reading at which the RF field
        # last came up (None while it is down).
        self.accesses = 0
        self.field_at = None
        # An exchange in flight: (reply, err, access count it completes at).
        self.in_flight = None
        # Times the field dropped while the reader was powered, for tests that
        # assert a scan does not keep power-cycling the tag.
        self.field_drops = 0
        # Commands that went out before the field had settled.
        self.too_early = 0

    def power(self, on):
        """Reader power from the firmware. Coming back up is a cold start."""
        self.powered = on
        self.regs.clear()
        self.fifo = []
        self.irq = 0
        self.command = 0
        self.field_at = None
        self.in_flight = None
        if not on:
            for t in self.tags:
                t.state = 'idle'

    def _field_up(self):
        return bool(self.regs.get(mod.TxControlReg, 0) & 0x03)

    def _note_field(self, was_up):
        """Start or stop the tag's power-up clock around a register write."""
        up = self._field_up()
        if up and not was_up:
            self.field_at = self.clock()
        elif was_up and not up:
            self.field_at = None
            self.field_drops += 1
            for t in self.tags:
                t.state = 'idle'

    def _settled(self):
        return (self.field_at is not None
                and self.clock() - self.field_at >= FIELD_SETTLE_SECONDS)

    def _tick(self):
        """One register access went by; land an exchange that has completed."""
        self.accesses += 1
        if self.in_flight is None or self.accesses < self.in_flight[2]:
            return
        reply, self.err, _ = self.in_flight
        self.in_flight = None
        self.irq |= 0x30 if reply is not None else 0x01
        self.fifo = list(reply or b'')

    def reg_read(self, reg):
        if not self.powered:
            return 0
        self._tick()
        if reg == mod.FIFODataReg:
            return self.fifo.pop(0) if self.fifo else 0
        if reg == mod.FIFOLevelReg:
            return len(self.fifo)
        if reg == mod.ComIrqReg:
            return self.irq
        if reg == mod.ErrorReg:
            return self.err
        if reg == mod.VersionReg:
            return 0x92
        return self.regs.get(reg, 0)

    def reg_write(self, reg, val):
        if not self.powered:
            return
        self._tick()
        was_up = self._field_up()
        if reg == mod.CommandReg:
            if val == 0x0F:                                # soft reset
                self.regs.clear()
                self.fifo = []
                self.irq = 0
                self.in_flight = None
                self._note_field(was_up)
            self.command = val
        elif reg == mod.ComIrqReg:
            # Sticky, as on the real chip: bit 7 set means set these bits, bit 7
            # clear means clear them. Nothing else clears them.
            if val & 0x80:
                self.irq |= val & 0x7F
            else:
                self.irq &= ~(val & 0x7F) & 0xFF
        elif reg == mod.FIFODataReg:
            self.fifo.append(val)
        elif reg == mod.FIFOLevelReg and val & 0x80:
            self.fifo = []
        elif reg == mod.BitFramingReg and val & 0x80 and self.command == mod.PCD_TRANSCEIVE:
            frame, self.fifo = bytes(self.fifo), []
            if self._settled():
                reply, err = self._picc(frame)
            else:
                # The tag has no power yet, so it never hears the command.
                self.too_early += 1
                reply, err = None, 0
            # In flight: no reply, and no IRQ bit for it, for REPLY_LATENCY
            # register accesses yet.
            self.in_flight = (reply, err, self.accesses + REPLY_LATENCY)
        else:
            self.regs[reg] = val
            self._note_field(was_up)

    def _picc(self, f):
        if self.pending is not None and self.clock() >= self.pending[0]:
            self.tags.append(self.pending[1])
            self.pending = None
        if f[:1] in (b'\x26', b'\x52'):
            wake = f[0] == 0x52
            for t in self.tags:
                if t.state == 'idle' or (wake and t.state == 'halt'):
                    t.state = 'ready'
                    t.wakes += 1
                elif t.state != 'halt':
                    t.state = 'idle'
            return (b'\x44\x00', 0) if any(t.state == 'ready' for t in self.tags) else (None, 0)
        level = {0x93: 1, 0x95: 2}.get(f[0])
        ready = [t for t in self.tags if t.state == ('ready' if level == 1 else 'ready2')]
        if level and f[1] == 0x20:
            if not ready:
                return None, 0
            if not self.capture and len({t.cl(level) for t in ready}) > 1:
                return b'\x00' * 5, 0x08                   # CollErr
            c = ready[0].cl(level)
            return c + bcc(c), 0
        if level and f[1] == 0x70:
            assert struct.unpack('<H', f[7:9])[0] == mod.crc_a(f[:7])
            for t in ready:
                if t.cl(level) == f[2:6]:
                    for o in self.tags:
                        if o is not t and o.state in ('ready', 'ready2'):
                            o.state = 'idle'
                    if len(t.uid) == 7 and level == 1:
                        t.state = 'ready2'
                        return b'\x04', 0
                    t.state = 'active'
                    return (b'\x00' if len(t.uid) == 7 else b'\x08'), 0
            return None, 0
        if f[:2] == b'\x50\x00':
            for t in self.tags:
                if t.state == 'active':
                    t.state = 'halt'
                    t.halts += 1
            return None, 0
        if f[0] == mod.PICC_READ and len(f) == 4:
            assert struct.unpack('<H', f[2:4])[0] == mod.crc_a(f[:2])
            active = [t for t in self.tags if t.state == 'active']
            if not active:
                return None, 0
            t = active[0]
            if not t.supports_read:
                return b'\x00', 0              # 4-bit NAK: one byte on the wire
            if t.readable is not None and not t.readable():
                return None, 0                 # in the field, too far out to answer
            t.reads += 1
            start = 4 * f[1]
            mem = (t.memory() + bytes(32))[start:start + mod.PAGE_READ_BYTES]
            if t.flaky and t.reads % 2 == 0:
                mem = bytes([mem[0] ^ 0x01]) + mem[1:]
            # RxCRCEn is off on this chip, so the tag's own CRC_A rides along in
            # the reply for the driver to check (as it does on every reply here).
            return mem + struct.pack('<H', mod.crc_a(mem)), 0
        return None, 0


class Conn:
    def __init__(self, chips, supported=True, firmware='AFCACE2PRO'):
        self.chips = chips
        self.connected = True
        self.supported = supported
        self.device_info = {'model': 'ACE 2 Pro', 'firmware': firmware}
        self.identify = []
        self.sent = []
        # Staging feed: what was commanded, and the per-slot length counter
        # get_feed_info serves. `rate` is the unit's real speed as a fraction of
        # the commanded one - the ACE's lags (420mm commanded at 100mm/s took
        # 10s), which is why the module biases its fed estimate high.
        self.feeds = []
        self.stopped = []
        self.clock = lambda: 0.
        self.rate = 1.0
        # Register accesses whose reply the ACE loses. The chip has already
        # acted by then - that is what a real 0.8s mfrc522 timeout looks like
        # (§7.4.4), and why resending a write is not safe. Either a container of
        # 1-based register-access numbers or a callable (n, method, reg) -> bool.
        self.drop_reply = None
        self.reg_calls = 0
        # A lost reply is not free: the caller waits reg_timeout for it. `advance`
        # moves the test clock by that much, so a stall measured in seconds
        # (§15.3) ends after the right number of swallowed commands rather than
        # instantly - the difference between a recovery that is patient enough
        # to outlast a stall and one that only looks like it.
        self.timeout_cost = 0.8
        self.advance = None
        self._moving = {}
        self._done = [0.] * 4
        # What the unit's per-slot counters read for a slot with no move in
        # flight: the LAST move's distance, not the running total. The real
        # `length`/`decoder` pair is per-move and the next move overwrites it
        # (PLAN §17.3 read 10mm back where the scan had fed 376mm). The fake
        # used to serve the cumulative total, which is exactly why 103 tests
        # passed over the `after - before` defect PLAN §25.1 found: with one
        # move per slot and a total that never resets, the subtraction and the
        # reading agree. Seed it to give a scan a leftover from a previous move.
        self._last_move = [0.] * 4
        # Seconds the slot keeps moving after an ACCEPTED stop. The whole
        # question Round 5 exists to answer (PLAN §17.3): the logs read 8-10s,
        # the load path reads under a second, and the operator sees the spool
        # stop around the reader. 0 = the brake bites at once.
        self.stop_lag = 0.
        # Stops the unit refuses before it accepts one. The ACE rejects a stop
        # while it is busy, and on this transport that surfaces as code != 0 for
        # STOP_FEED_OR_ROLLBACK, which send_command raises on.
        self.stop_rejections = 0
        # ('sync'|'async', slot) per stop, so a test can tell a verified stop
        # from Cart's fire-and-forget one.
        self.stop_calls = []
        # What `decoder` reads against `length`: the encoder sees ~1.2342x the
        # commanded mm (AFC_ACE.cmd_AFC_ACE_FEED_INFO), and a signed value comes
        # back as uint64.
        self.decoder_ratio = 1.2342
        # slot -> a raw decoder value to serve instead of the derived one
        self.decoder_override = {}

    @property
    def fed_total(self):
        """Real filament into each slot across every move - the test's own
        accounting, not anything the unit reports."""
        return [self._done[i] + self._moved(i) for i in range(4)]

    def counter(self, slot):
        """`length` as the unit serves it: this move's distance while one is in
        flight, otherwise the last move's."""
        return self._moved(slot) if slot in self._moving else self._last_move[slot]

    def _decoder(self, slot):
        """The encoder's own count for the slot, in the unit's wire form: signed
        but carried as uint64, so a retract comes back near 2**64."""
        raw = self.decoder_override.get(slot)
        if raw is None:
            raw = int(round(self.counter(slot) * self.decoder_ratio))
        return raw + (1 << 64) if raw < 0 else raw

    def _moved(self, slot):
        if slot not in self._moving:
            return 0.
        length, speed, start = self._moving[slot]
        return min(length, max(self.clock() - start, 0.) * speed * self.rate)

    def feed_filament(self, slot, length, speed):
        self.feeds.append((slot, length, speed))
        # Bank whatever the previous move did before this one replaces it. The
        # unit's own per-slot counters reset per move (PLAN §17.3 read 10mm back
        # where the scan had fed 376mm), so a second move really does overwrite
        # the first - but the filament it fed went in, and a fake that forgets
        # it would let a centring step cost real filament nothing accounts for.
        self.settle(slot)
        self._moving[slot] = (length, speed, self.clock())
        return {}

    def stop_feed_filament(self, slot):
        """Cart's fire-and-forget stop: the unit may refuse it and the caller
        cannot tell, so the fake accepts it unconditionally - that *is* the
        behaviour."""
        self.stop_calls.append(('async', slot))
        self.stopped.append(slot)
        self._brake(slot)

    def _brake(self, slot):
        """Accept a stop. With `stop_lag` the move does not end here: it ends
        that many seconds from now, so the counters keep climbing until then and
        hold afterwards - what a slot coasting past the antenna looks like."""
        if self.stop_lag > 0. and slot in self._moving:
            length, speed, start = self._moving[slot]
            end = self.clock() + self.stop_lag
            self._moving[slot] = (min(length, max(end - start, 0.) * speed * self.rate),
                                  speed, start)
            return
        self.settle(slot)

    def wait_out(self, slot):
        """Let the slot's move run to its end, which takes as long as it takes."""
        if slot in self._moving:
            length, speed, start = self._moving[slot]
            left = start + length / (speed * self.rate) - self.clock()
            if left > 0. and self.advance is not None:
                self.advance(left)
        self.settle(slot)

    def settle(self, slot):
        """Bank what the move did."""
        if slot in self._moving:
            did = self._moved(slot)
            self._done[slot] += did
            # The counter holds the finished move's distance until the next move
            # overwrites it, which is what makes `before` leftover junk.
            self._last_move[slot] = did
        self._moving.pop(slot, None)

    def send_command(self, method, params=None, timeout=1.0):
        self.sent.append(method)
        if not self.supported:
            raise mod.ACETimeoutError(f"{method} timed out")
        if method == 'get_feed_info':
            return {'feed_info': [{'steps': 0, 'length': self.counter(i),
                                   'decoder': self._decoder(i)} for i in range(4)]}
        if method == 'feed_filament':
            return self.feed_filament(params['index'], params['length'], params['speed'])
        if method == 'stop_feed_filament':
            slot = params['index']
            self.stop_calls.append(('sync', slot))
            if self.stop_rejections > 0:
                self.stop_rejections -= 1
                # The real one is ACESerialError from AFC_ACE; the module
                # deliberately catches any failure rather than importing it.
                raise Rejected(f"ACE2 command '{method}' failed: code=1, msg=error_1")
            self.stopped.append(slot)
            self._brake(slot)
            return {'raw_fields': {}}
        arg = params['arg']
        chip = self.chips[arg >> 16]
        if method == 'mfrc522_reader_power':
            chip.power(bool(arg & 1))
            return {}
        if method == 'mfrc522_reg_read':
            val = chip.reg_read(arg & 0xFF)
            self._reg_op(method, arg & 0xFF)
            return {'val': val}
        chip.reg_write((arg >> 8) & 0xFF, arg & 0xFF)
        self._reg_op(method, (arg >> 8) & 0xFF)
        return {}

    def get_status(self, timeout=3.0):
        moving = [i for i, (length, _speed, _start) in self._moving.items()
                  if self._moved(i) < length]
        return {'status': 'busy' if moving else 'ready',
                'slots': [{'status': 'ready', 'slot_status': 'feeding' if i in moving else 'ready'}
                          for i in range(4)]}

    def _reg_op(self, method, reg):
        """Count a register access and lose its reply if the test asked for it.
        The chip acted first, deliberately: a lost reply says nothing about
        whether the command ran."""
        self.reg_calls += 1
        drop = self.drop_reply
        if drop is None:
            return
        hit = drop(self.reg_calls, method, reg) if callable(drop) else self.reg_calls in drop
        if hit:
            if self.advance is not None:
                self.advance(self.timeout_cost)
            raise mod.ACETimeoutError(f"ACE2 command '{method}' (id={self.reg_calls}) "
                                      f"timed out after {self.timeout_cost}s")

    def send_command_async(self, method, params):
        self.identify.append((params['index'], params['enable']))


class Reactor:
    """A reactor whose timers run while something else waits, as Klipper's do."""
    NEVER = 9999999999999999.

    def __init__(self):
        self.now = 0.
        self.callbacks = []
        self.timers = []

    def monotonic(self):
        return self.now

    def register_timer(self, callback, waketime=NEVER):
        timer = [waketime, callback]
        self.timers.append(timer)
        return timer

    def update_timer(self, timer, waketime):
        timer[0] = waketime

    def unregister_timer(self, timer):
        if timer in self.timers:
            self.timers.remove(timer)

    def pause(self, until):
        while True:
            due = min((t for t in self.timers if t[0] <= until), key=lambda t: t[0],
                      default=None)
            if due is None:
                break
            self.now = max(self.now, due[0])
            due[0] = self.NEVER         # not again while its own callback waits
            wake = due[1](self.now)
            if due[0] == self.NEVER:
                due[0] = wake
        self.now = max(self.now, until)
        return self.now

    def register_callback(self, fn):
        self.callbacks.append(fn)


class afcACE2:
    SLOTS_PER_UNIT = 4

    def __init__(self, conn):
        self.name = 'ACE_1'
        self._ace = conn
        self._slot_map = {'lane1': 0, 'lane2': 1, 'lane3': 2, 'lane4': 3}
        self._slot_inventory = [{} for _ in range(4)]
        self._operation_active = False
        self.clock = lambda: 0.
        # _unit_idle reads this; the ACE's own heartbeat keeps it up to date
        self._cached_hw_status = {'status': 'ready',
                                  'slots': [{'status': 'ready'} for _ in range(4)]}
        self.skip_factory_autostage = False
        # Staging geometry, as ace-2-pro.cfg sets it on .195
        self.stage_initial_dist = 0.0
        self.load_approach_length = 50.0
        self.feed_speed = 100.0
        self.prep_ready_timeout = 90.0
        self._assist_suppressed = set()
        self._feed_assist_active = set()
        self.assist_stops = []
        self.empty_slots = set()
        self.waited_ready = 0
        self.waited_feeds = []

    def _stop_feed_assist(self, slot):
        self.assist_stops.append(slot)
        self._feed_assist_active.discard(slot)

    def _wait_for_ace_ready(self, timeout=30.0):
        self.waited_ready += 1
        return True

    def _wait_for_feed_complete(self, slot, length, speed, lane=None, poll_interval=0.5):
        self.waited_feeds.append((slot, length, speed))
        self._ace.wait_out(slot)
        return True

    def _slot_reports_empty(self, slot, confirm=3, pause=0.15):
        return slot in self.empty_slots

    def _slot_is_moving(self, hw_status, slot):
        return hw_status['status'] == 'busy'

    def _head_switch_now(self, lane):
        return False


class Hub:
    def __init__(self, bowden):
        self.afc_bowden_length = bowden


#: Everything AFC_spool.clear_values empties, and what an empty one looks like.
#: A lane that starts life empty makes every clear assertion pass whether the
#: clear ran or not, so the bare-lane tests seed `stale()` first (PLAN §27.7).
EMPTY_LANE = {'spool_id': None, 'material': '', 'color': '', 'multi_color': [],
              'color_mode': '', 'weight': 0, 'extruder_temp': None, 'bed_temp': None,
              'spool_vendor': '', 'filament_name': '', 'filament_id': '',
              'auto_switch_triggered': False}

#: Where a bare lane is meant to end up: everything `clear_values` empties,
#: *except* that the spool is known to be present and full. Distinct from
#: EMPTY_LANE in exactly the two fields the module writes back, so a test using
#: this one fails both if the clear did not run and if the placeholder did not.
BARE_LANE = dict(EMPTY_LANE, color='#000000', weight=1000)

#: The record .195 found on every bare lane: the ACE firmware's stale cache,
#: applied by AFC_ACE's post-insert tag watch (PLAN §27.1).
STALE_LANE = {'spool_id': 41, 'material': 'PLA', 'color': '#003594', 'multi_color': ['#003594'],
              'color_mode': 'single', 'weight': 1000, 'extruder_temp': 210, 'bed_temp': 60,
              'spool_vendor': 'Anycubic', 'filament_name': 'Anycubic PLA',
              'filament_id': '12', 'auto_switch_triggered': True}


def stale(lane):
    """Give a lane a full previous-spool identity, not just a spool id."""
    for field, value in STALE_LANE.items():
        setattr(lane, field, value.copy() if isinstance(value, list) else value)
    return lane


class Lane:
    def __init__(self, name, unit, spool_id=None, loaded=True, bowden=410.0):
        self.name = name
        self.unit_obj = unit
        self.prep_state = loaded
        self.dist_hub = 60.0
        self.hub_obj = Hub(bowden)
        # AFC's per-lane opt-out: keep this lane's spool across inserts
        self.remember_spool = False
        # The token AFC_ACE._watch_slot_tag checks before applying the
        # firmware's cached record
        self._afc_tag_watch = None
        # AFC_spool's lookup-invalidation counter. It is also one of the
        # preconditions AFC_ACE:1703 checks before starting the post-staging tag
        # watch, which is how a clear inside the scan stops that watch without
        # the vendored file being touched.
        self._spool_request_generation = 0
        self.lane_data_cleared = 0
        for field, value in EMPTY_LANE.items():
            setattr(self, field, list(value) if isinstance(value, list) else value)
        self.spool_id = spool_id

    def clear_lane_data(self):
        self.lane_data_cleared += 1


class Spool:
    def __init__(self, afc):
        self.afc = afc
        self.active = None
        self.cleared = []

    def set_spoolID(self, lane, spool_id, gcmd=None):
        if spool_id in ('', None):
            lane.spool_id = None
            return True
        if any(o is not lane and o.spool_id == spool_id for o in self.afc.lanes.values()):
            return False
        lane.spool_id = spool_id
        return True

    def clear_values(self, lane, *, cancel_lookups=True):
        """AFC_spool.clear_values:1645, field for field. A fake that only
        nulled `spool_id` would agree with the bug (PLAN §26.3, §27.7)."""
        self.cleared.append((lane.name, cancel_lookups))
        for field, value in EMPTY_LANE.items():
            setattr(lane, field, list(value) if isinstance(value, list) else value)
        lane.clear_lane_data()
        if cancel_lookups:
            # AFC_spool.cancel_spool_lookups:1680, which clear_values calls for
            # us. The bump is what drops an in-flight Spoolman reply - and what
            # AFC_ACE:1703 reads to decide not to start its tag watch.
            lane._spool_request_generation += 1

    def set_active_spool(self, spool_id):
        self.active = spool_id


class Moonraker:
    """Moonraker's Spoolman proxy (use_v2_response) in front of Spoolman's
    POST /v1/tag/scan. `state`: 'ok', 'old' (no tag API) or 'down'."""
    host = 'http://localhost:7125/'

    def __init__(self, spools=None, filaments=None, state='ok'):
        self.spools = dict(spools or {})          # uid -> spool id
        self.filaments = dict(filaments or {})    # uid -> filament id
        self.state = state
        self.requests = []

    def _get_results(self, req, print_error=True):
        sent = json.loads(req.data.decode())
        self.requests.append({'method': req.get_method(), 'url': req.full_url,
                              'type': req.get_header('Content-type'), 'sent': sent})
        if self.state == 'down':
            return None
        if self.state == 'old':
            return {'response': None, 'error': {'status_code': 404, 'message': 'Not Found'}}
        uid = mod.norm_uid(sent['body']['uid'])
        return {'response': {'uid': uid, 'matched_spool_id': self.spools.get(uid),
                             'matched_filament_id': self.filaments.get(uid)},
                'response_headers': {}, 'error': None}


class Config:
    def __init__(self, printer, **opts):
        self.printer = printer
        self.opts = opts

    def get_printer(self):
        return self.printer

    def get(self, name, default=None):
        return self.opts.get(name, default)

    def getboolean(self, name, default=None):
        return self.opts.get(name, default)

    def getfloat(self, name, default=None, minval=None, maxval=None):
        return self.opts.get(name, default)


class Printer:
    def __init__(self, afc):
        self.reactor = Reactor()
        self.afc = afc
        self.events = {}
        self.commands = {}
        self.gcode = types.SimpleNamespace(
            register_command=lambda name, fn, desc=None: self.commands.__setitem__(name, fn))

    def get_reactor(self):
        return self.reactor

    def lookup_object(self, name, default=None):
        return {'gcode': self.gcode, 'AFC': self.afc}.get(name, default)

    def register_event_handler(self, event, fn):
        self.events[event] = fn


class Logger:
    def __init__(self):
        self.lines = []

    def __getattr__(self, level):
        return lambda msg: self.lines.append((level, msg))


def build(tags_r0=(), tags_r1=(), spools=None, filaments=None, spoolman='ok',
          supported=True, firmware='AFCACE2PRO', pending=None, rate=1.0, stage=False,
          bowden=410.0, varfile=None, **opts):
    """`pending`: (seconds, Tag) the reader 0 feed sweeps into the field.
    `stage`: the unit set up for option 2 (skip_factory_autostage).
    `varfile`: AFC's var file path, which the remembered UIDs hang off
    (UID_STATE_SUFFIX). Left out by default, so a test that does not ask about
    persistence neither reads nor writes a file."""
    chips = [FakeChip(tags_r0, pending=pending), FakeChip(tags_r1)]
    conn = Conn(chips, supported, firmware)
    conn.rate = rate
    unit = afcACE2(conn)
    if stage:
        unit.skip_factory_autostage = True
        unit.stage_initial_dist = 330.0
    afc = types.SimpleNamespace(lanes={}, spoolman='http://spoolman', current=None,
                                logger=Logger(), moonraker=Moonraker(spools, filaments, spoolman),
                                saves=[])
    afc.save_vars = lambda: afc.saves.append(len(afc.saves))
    if varfile is not None:
        afc.VarFile = varfile
    afc.spool = Spool(afc)
    for name in unit._slot_map:
        afc.lanes[name] = Lane(name, unit, bowden=bowden)
    printer = Printer(afc)
    for chip in chips:
        chip.clock = printer.reactor.monotonic
    conn.clock = printer.reactor.monotonic
    conn.advance = lambda s: printer.reactor.pause(printer.reactor.monotonic() + s)
    unit.clock = printer.reactor.monotonic
    m = mod.AFC_ACE2_uid(Config(printer, **opts))
    m._handle_ready()
    return m, unit, afc, conn, chips


NTAG = '04A1B2C3D4E5F6'
CLASSIC = 'DEADBEEF'


class DriverTests(unittest.TestCase):
    def field(self, *tags, capture=True):
        """A powered reader with `tags` in its field, settled and ready to read.
        Tag order is signal strength: the first drowns the others out."""
        self.now = [0.]
        chip = self.chip = FakeChip([Tag(t) if isinstance(t, str) else t for t in tags],
                                    capture, clock=lambda: self.now[0])
        chip.power(True)
        self.mfrc = mod.Mfrc522(chip)
        # What _reader now does once per scan, before it hands the driver over:
        # reset, field up, then wait out the tag's power-up
        self.mfrc.reset()
        self.mfrc.antenna_on()
        self.now[0] += mod.FIELD_GUARD_SECONDS
        return self.mfrc

    def read(self, *tags, exclude=(), capture=True):
        seen = []
        mfrc = self.field(*tags, capture=capture)
        uid = mfrc.read_uid(is_excluded=lambda u: u in exclude, seen=seen)
        return uid, seen

    def test_reads_seven_byte_ntag_uid(self):
        self.assertEqual(self.read(NTAG)[0], NTAG)

    def test_reads_four_byte_classic_uid(self):
        self.assertEqual(self.read(CLASSIC)[0], CLASSIC)

    def test_empty_field_reads_nothing(self):
        self.assertEqual(self.read(), (None, []))

    def test_excluded_neighbour_is_halted_and_the_other_tag_answers(self):
        uid, seen = self.read(NTAG, '04112233445566', exclude={NTAG})
        self.assertEqual(uid, '04112233445566')
        self.assertEqual(seen, [NTAG, '04112233445566'])

    def test_two_equal_tags_collide_and_say_so(self):
        self.assertEqual(self.read(NTAG, '04112233445566', capture=False), (None, []))
        self.assertTrue(self.mfrc.collided)

    def test_only_the_excluded_tag_reads_nothing_but_is_seen(self):
        self.assertEqual(self.read(NTAG, exclude={NTAG}), (None, [NTAG]))

    def test_a_halted_tag_is_remembered_as_asleep(self):
        self.read(NTAG, exclude={NTAG})
        self.assertEqual(self.mfrc.halted, {NTAG})
        self.assertEqual(self.chip.tags[0].halts, 1)

    def test_without_a_wake_a_halted_neighbour_is_left_alone(self):
        """The fix. A second attempt that opens with REQA instead of WUPA does
        not drag the neighbour back through its two-level cascade - and the
        tag that matters, a new one arriving in the field, is idle rather than
        halted, so REQA reaches it anyway (PLAN §33.2)."""
        self.read(NTAG, exclude={NTAG})
        neighbour = self.chip.tags[0]
        self.assertEqual(neighbour.wakes, 1)
        own = Tag('04112233445566')              # sweeps into the field now
        self.chip.tags.append(own)
        uid = self.mfrc.read_uid(is_excluded=lambda u: u in {NTAG}, wake=False)
        self.assertEqual(uid, '04112233445566')
        self.assertEqual(neighbour.wakes, 1)     # still asleep, never re-read
        self.assertEqual(neighbour.halts, 1)

    def test_a_wake_brings_the_halted_tag_back_for_the_re_sync(self):
        """Why the wake is kept rather than dropped: it is the only way back
        for a tag that ended up somewhere REQA cannot see it."""
        self.read(NTAG, exclude={NTAG})
        self.assertEqual(self.mfrc.read_uid(wake=False), None)
        self.assertEqual(self.mfrc.read_uid(wake=True), NTAG)
        self.assertEqual(self.chip.tags[0].wakes, 2)

    def test_the_field_dropping_empties_the_sleeper_list(self):
        """A soft reset drops the RF field, every tag powers down and comes
        back idle, so nothing is asleep any more."""
        self.read(NTAG, exclude={NTAG})
        self.assertEqual(self.mfrc.halted, {NTAG})
        self.mfrc.reset()
        self.assertEqual(self.mfrc.halted, set())

    def test_a_named_select_takes_the_tag_asked_for_not_the_loudest(self):
        """Step 8k. `activate` takes whoever answers anticollision, and on a
        shared coil that is the neighbour parked flat against it rather than the
        spool that has just braked at the edge of the field. A page read off the
        wrong tag is the one thing a verification step must not do, so the probe
        names the UID it wants (PLAN §35.1)."""
        neighbour, own = Tag(NTAG), Tag(CLASSIC)
        mfrc = self.field(neighbour, own)             # neighbour answers first
        self.assertEqual(mfrc.select_uid(CLASSIC), CLASSIC)
        # Selected and ready for the page read, with the louder tag put aside
        self.assertEqual(own.state, 'active')
        self.assertEqual(neighbour.state, 'halt')
        self.assertEqual(mfrc.halted, {NTAG})

    def test_a_named_select_leaves_the_sleepers_asleep(self):
        """The probe used to open with a WUPA, which put the neighbour the scan
        had just halted straight back on its feet - undoing §33's rate fix at
        the end of every successful scan."""
        self.read(NTAG, exclude={NTAG})               # neighbour halted, asleep
        neighbour = self.chip.tags[0]
        self.assertEqual(neighbour.wakes, 1)
        own = Tag(CLASSIC)
        self.chip.tags.append(own)
        self.assertEqual(self.mfrc.select_uid(CLASSIC), CLASSIC)
        self.assertEqual(own.state, 'active')
        self.assertEqual(neighbour.wakes, 1)          # never woken by the probe

    def test_a_named_select_finds_nothing_when_that_tag_is_not_there(self):
        """The `gone` verdict has to stay reachable: a tag that has left the
        field is what centring steps forward to look for."""
        mfrc = self.field(NTAG)
        self.assertIsNone(mfrc.select_uid(CLASSIC))
        self.assertIsNone(mfrc.select_uid(CLASSIC, wake=True))

    def test_a_named_select_matches_a_uid_written_with_separators(self):
        """Lane records and Spoolman tags are not all stored bare, and a UID
        that fails to match itself would read as a tag that has left the field."""
        mfrc = self.field(NTAG)
        self.assertEqual(mfrc.select_uid('04:a1:b2:c3:d4:e5:f6'), NTAG)

    def test_a_tag_still_powering_up_answers_the_retry_shout(self):
        """
        The field has only just come up, so the WUPA goes out to a tag with no
        power and times out. The REQA retry is what catches it - and it only can
        if the exchange clears ComIrqReg, because the WUPA's TimerIRq is sticky.
        """
        chip = FakeChip([Tag(NTAG)])
        # Time moves with the serial link, one register access at a time. The
        # tag finishes powering up 25 accesses in - after the WUPA (access 19)
        # has gone out, and before the REQA that follows it (access ~32).
        chip.clock = lambda: FIELD_SETTLE_SECONDS if chip.accesses >= 25 else 0.
        chip.power(True)
        mfrc = mod.Mfrc522(chip)
        mfrc.reset()
        mfrc.antenna_on()                  # no guard wait: still powering up
        uid = mfrc.read_uid()
        self.assertTrue(chip.too_early, 'the first shout should have been early')
        self.assertEqual(uid, NTAG)

    def test_crc_a_matches_iso14443_reference(self):
        # HLTA 50 00 -> CRC_A 57 CD
        self.assertEqual(struct.pack('<H', mod.crc_a(b'\x50\x00')), b'\x57\xcd')


class RegLinkTests(unittest.TestCase):
    """Which register commands may be sent again when the ACE loses a reply."""

    def link(self, drop):
        self.chip = FakeChip([Tag(NTAG)])
        self.chip.power(True)
        self.conn = Conn([self.chip])
        self.conn.drop_reply = drop
        return mod.RegLink(types.SimpleNamespace(_ace=self.conn), 0, 0.8)

    def test_a_lost_reply_to_a_register_read_is_asked_again(self):
        link = self.link({1})
        self.assertEqual(link.reg_read(mod.VersionReg), 0x92)
        self.assertEqual(self.conn.reg_calls, 2)

    def test_register_reads_are_not_asked_again_for_ever(self):
        link = self.link(lambda n, method, reg: True)
        with self.assertRaises(mod.ACETimeoutError):
            link.reg_read(mod.VersionReg)
        self.assertEqual(self.conn.reg_calls, mod.REG_READ_RETRIES + 1)
        # Bounded and small whatever the constant is set to: a reader that has
        # stopped answering costs reg_timeout seconds per command asked.
        self.assertLessEqual(self.conn.reg_calls, 4)

    def test_a_lost_reply_to_a_register_write_is_never_sent_again(self):
        """
        The chip has already acted when the reply goes missing, so a resent
        write lands twice: a doubled FIFO byte corrupts the frame built for the
        tag and nothing downstream can tell. Losing the attempt is the cheap
        failure (multiACE ace_rc522.py:300-307, same hardware).
        """
        link = self.link({1})
        with self.assertRaises(mod.ACETimeoutError):
            link.reg_write(mod.FIFODataReg, mod.PICC_REQA)
        self.assertEqual(self.conn.reg_calls, 1)
        self.assertEqual(self.chip.fifo, [mod.PICC_REQA])


class SpoolmanLookupTests(unittest.TestCase):
    def test_lookup_is_spoolmans_tag_scan_and_never_creates(self):
        m, unit, afc, conn, chips = build(spools={NTAG: 7})
        self.assertEqual(m.lookup_uid('04:a1:b2:c3:d4:e5:f6', 'ACE_1'), ('spool', 7))
        req = afc.moonraker.requests[0]
        self.assertEqual((req['method'], req['url'], req['type']),
                         ('POST', 'http://localhost:7125/server/spoolman/proxy', 'application/json'))
        sent = req['sent']
        self.assertEqual((sent['request_method'], sent['path'], sent['use_v2_response']),
                         ('POST', '/v1/tag/scan', True))
        self.assertEqual(sent['body']['uid'], NTAG)
        self.assertNotIn('create', sent['body'])

    def test_reader_id_fits_spoolmans_pattern(self):
        rid = mod.reader_id('ACE 1/' + 'x' * 80)
        self.assertRegex(rid, r'^[A-Za-z0-9._:-]{1,64}$')

    def test_each_answer_kind(self):
        m, unit, afc, conn, chips = build(spools={NTAG: 7}, filaments={CLASSIC: 3})
        self.assertEqual(m.lookup_uid(CLASSIC, 'ACE_1'), ('filament', 3))
        self.assertEqual(m.lookup_uid('04FFFFFFFFFFFF', 'ACE_1'), ('none', None))
        afc.moonraker.state = 'old'
        self.assertEqual(m.lookup_uid(NTAG, 'ACE_1'), ('old', None))
        afc.moonraker.state = 'down'
        self.assertEqual(m.lookup_uid(NTAG, 'ACE_1'), ('down', None))
        afc.spoolman = None
        self.assertEqual(m.lookup_uid(NTAG, 'ACE_1'), ('down', None))


class LaneTests(unittest.TestCase):
    def test_tag_sets_the_lanes_spool_and_hands_the_reader_back(self):
        m, unit, afc, conn, chips = build([Tag(NTAG)], spools={NTAG: 7})
        msg = m.read_and_apply(afc.lanes['lane1'], 0, True, 'callback')
        self.assertEqual(afc.lanes['lane1'].spool_id, 7)
        self.assertIn('spool 7', msg)
        self.assertEqual(afc.moonraker.requests[0]['sent']['body']['uid'], NTAG)
        self.assertEqual(unit._slot_inventory[0]['uid'], NTAG)
        self.assertFalse(chips[0].powered)
        self.assertEqual(conn.identify, [(0, False), (1, False), (0, True), (1, True)])

    def test_slots_three_and_four_use_the_second_reader(self):
        m, unit, afc, conn, chips = build([], [Tag(CLASSIC)],
                                          spools={CLASSIC: 9})
        m.read_and_apply(afc.lanes['lane4'], 0, True, 'callback')
        self.assertEqual(afc.lanes['lane4'].spool_id, 9)
        self.assertEqual(conn.identify[:2], [(2, False), (3, False)])

    def test_identify_stays_off_when_afc_stages_inserts(self):
        m, unit, afc, conn, chips = build([Tag(NTAG)])
        unit.skip_factory_autostage = True
        m.read_and_apply(afc.lanes['lane1'], 0, False, 'callback')
        self.assertEqual(conn.identify, [(0, False), (1, False)])

    def test_unknown_tag_leaves_the_lane_alone(self):
        m, unit, afc, conn, chips = build([Tag(NTAG)], spools={})
        afc.lanes['lane1'].spool_id = 3
        msg = m.read_and_apply(afc.lanes['lane1'], 0, True, 'callback')
        self.assertEqual(afc.lanes['lane1'].spool_id, 3)
        self.assertIn('not linked', msg)

    def test_tag_linked_to_a_filament_leaves_the_lane_alone(self):
        m, unit, afc, conn, chips = build([Tag(NTAG)], filaments={NTAG: 4})
        msg = m.read_and_apply(afc.lanes['lane1'], 0, True, 'callback')
        self.assertIsNone(afc.lanes['lane1'].spool_id)
        self.assertIn('linked to filament 4', msg)

    def test_spoolman_without_tag_api_is_reported(self):
        m, unit, afc, conn, chips = build([Tag(NTAG)], spoolman='old')
        msg = m.read_and_apply(afc.lanes['lane1'], 0, True, 'callback')
        self.assertIsNone(afc.lanes['lane1'].spool_id)
        self.assertIn('needs Spoolman 0.27', msg)

    def test_spoolman_down_leaves_the_lane_alone(self):
        m, unit, afc, conn, chips = build([Tag(NTAG)], spoolman='down')
        afc.lanes['lane1'].spool_id = 3
        msg = m.read_and_apply(afc.lanes['lane1'], 0, True, 'callback')
        self.assertEqual(afc.lanes['lane1'].spool_id, 3)
        self.assertIn('not reachable', msg)

    def test_sibling_spool_tag_is_halted_and_own_tag_read(self):
        own = '04112233445566'
        m, unit, afc, conn, chips = build([Tag(NTAG), Tag(own)], spools={NTAG: 5, own: 6})
        afc.lanes['lane1'].spool_id = 5          # lane1 holds the NTAG spool
        msg = m.read_and_apply(afc.lanes['lane2'], 0, True, 'callback')
        self.assertEqual(afc.lanes['lane2'].spool_id, 6)
        self.assertEqual(afc.lanes['lane1'].spool_id, 5)
        self.assertIn('spool 6', msg)

    def test_only_sibling_tag_in_field_says_so(self):
        m, unit, afc, conn, chips = build([Tag(NTAG)], spools={NTAG: 5})
        afc.lanes['lane1'].spool_id = 5
        msg = m.read_and_apply(afc.lanes['lane2'], 0, True, 'callback')
        self.assertIsNone(afc.lanes['lane2'].spool_id)
        self.assertIn("only lane1's tag answered", msg)

    def test_collision_is_reported(self):
        chips_tags = [Tag(NTAG), Tag('04112233445566')]
        m, unit, afc, conn, chips = build(chips_tags)
        chips[0].capture = False
        msg = m.read_and_apply(afc.lanes['lane1'], 0, True, 'callback')
        self.assertIn('two tags answered at once', msg)

    def test_spool_remembered_by_an_empty_lane_moves(self):
        m, unit, afc, conn, chips = build([Tag(NTAG)], spools={NTAG: 5})
        afc.lanes['lane3'].spool_id = 5
        afc.lanes['lane3'].prep_state = False
        msg = m.read_and_apply(afc.lanes['lane1'], 0, True, 'callback')
        self.assertEqual(afc.lanes['lane1'].spool_id, 5)
        self.assertIsNone(afc.lanes['lane3'].spool_id)
        self.assertIn('moved from lane3', msg)

    def test_spool_on_another_loaded_lane_is_not_taken(self):
        m, unit, afc, conn, chips = build([Tag(NTAG)], spools={NTAG: 5})
        afc.lanes['lane3'].spool_id = 5
        msg = m.read_and_apply(afc.lanes['lane1'], 0, True, 'callback')
        self.assertIsNone(afc.lanes['lane1'].spool_id)
        self.assertEqual(afc.lanes['lane3'].spool_id, 5)
        self.assertIn('clear lane3 first', msg)

    def test_stock_and_opencubic_firmware_get_no_register_commands(self):
        for firmware in ('V1.1.31', 'V1.0.0', ''):
            m, unit, afc, conn, chips = build([Tag(NTAG)], firmware=firmware)
            msg = m.read_and_apply(afc.lanes['lane1'], 0, True, 'callback')
            self.assertIn('flash AFC_ACE2PRO.bin', msg)
            self.assertEqual((conn.sent, conn.identify), ([], []))

    def test_no_answer_is_reported_once_then_skipped(self):
        m, unit, afc, conn, chips = build([Tag(NTAG)], supported=False)
        first = m.read_and_apply(afc.lanes['lane1'], 0, True, 'callback')
        self.assertIn('timed out', first)
        self.assertEqual(sum(1 for lvl, _ in afc.logger.lines if lvl == 'warning'), 1)
        second = m.read_and_apply(afc.lanes['lane1'], 0, True, 'callback')
        self.assertIn('AFC_ACE2PRO.bin', second)
        # Identify is handed back even though the read failed
        self.assertEqual(conn.identify[-2:], [(0, True), (1, True)])

    def test_reconnect_retries_the_register_commands(self):
        m, unit, afc, conn, chips = build([Tag(NTAG)], supported=False)
        m.read_and_apply(afc.lanes['lane1'], 0, False, 'callback')
        unit._ace = Conn(chips)                  # flashed and reconnected
        self.assertIn(NTAG, m.read_and_apply(afc.lanes['lane1'], 0, False, 'callback'))

    def test_polls_until_the_tag_turns_into_the_field(self):
        m, unit, afc, conn, chips = build([])
        reactor = m.reactor
        pause = reactor.pause

        def turn(until):
            pause(until)
            if reactor.now >= 2.0 and not chips[0].tags:
                chips[0].tags.append(Tag(NTAG))
        reactor.pause = turn
        res = m.read_lane(afc.lanes['lane1'], 5.0)
        self.assertEqual(res['uid'], NTAG)

    def test_a_scan_brings_the_field_up_once_and_leaves_it_up(self):
        """
        A soft reset per attempt would power-cycle the tag all through the scan,
        so every attempt would shout at a tag that has just lost its power.
        """
        m, unit, afc, conn, chips = build([])
        res = m.read_lane(afc.lanes['lane1'], 1.0)
        self.assertIsNone(res['uid'])
        self.assertGreater(m._stat_attempts, 1)
        self.assertEqual(chips[0].field_drops, 0)
        self.assertEqual(chips[0].too_early, 0)
        self.assertFalse(chips[0].powered)

    def test_insert_waits_for_the_ace_to_go_idle(self):
        m, unit, afc, conn, chips = build([Tag(NTAG)], spools={NTAG: 7})
        unit._cached_hw_status = {'status': 'busy'}
        reactor = m.reactor
        pause = reactor.pause

        def finish(until):
            pause(until)
            if reactor.now >= 10.0:
                unit._cached_hw_status = {'status': 'ready'}
        reactor.pause = finish
        m._handle_post_insert(afc.lanes['lane1'])
        self.assertEqual(len(reactor.callbacks), 1)
        reactor.callbacks[0](0.)
        self.assertGreaterEqual(reactor.now, 10.0)
        self.assertEqual(afc.lanes['lane1'].spool_id, 7)

    def test_non_ace2_lane_is_ignored(self):
        m, unit, afc, conn, chips = build([Tag(NTAG)])
        other = Lane('extruder0', types.SimpleNamespace(name='Toolchanger'))
        m._handle_post_insert(other)
        self.assertEqual(m.reactor.callbacks, [])


#: What `build(stage=True)`'s geometry makes AFC stage: stage_initial_dist 330
#: + dist_hub 60 + bowden 410 - load_approach_length 50.
STAGING_MM = 750.0
#: ...and how much of that the scan itself feeds, under the default
#: `stage_scan_dist` of 700. The read needs one spool revolution, not the
#: bowden's length, so the scan stops there and the last 50mm is AFC's to stage
#: at `feed_speed`. Every assertion that says SCAN_MM is about the scan's own
#: move; the ones that say STAGING_MM are about the distance AFC was going to
#: feed either way, which is what centring borrows from.
SCAN_MM = 700.0


def ctx_for(unit):
    """The context AFC_ACE._feed_to_hub_probing sends with the hook."""
    return {'active': False, 'done': False, 'initial': unit.stage_initial_dist,
            'fed': 0.0, 'removed': False}


class StageReadTests(unittest.TestCase):
    """The read that matters: across the insert's staging feed."""

    def probe(self, m, afc, unit, lane='lane1'):
        ctx = ctx_for(unit)
        m._handle_stage_probe(afc.lanes[lane], ctx)
        return ctx

    def test_the_hook_is_registered_and_takes_the_two_args_cart_sends(self):
        m, unit, afc, conn, chips = build(stage=True)
        handler = m.printer.events['afc_ace:stage_probe_begin']
        # Cart's AFC_ACE sends (lane, ctx); J0eB0l's fork sends a third gcmd and
        # a handler copied from it raises TypeError here.
        self.assertEqual(inspect.signature(handler).parameters.keys(), {'lane', 'ctx'})
        handler(afc.lanes['lane1'], ctx_for(unit))

    def test_the_scan_budget_is_the_whole_staging_feed_not_dist_hub(self):
        """Uncapped, the scan feed is AFC's whole staging distance:
        stage_initial_dist + dist_hub + bowden - load_approach_length, never
        J0eB0l's initial + dist_hub (390mm here, 60mm without it)."""
        for bowden, budget in ((410., 750.), (400., 740.), (440., 780.)):
            with self.subTest(bowden=bowden):
                m, unit, afc, conn, chips = build(stage=True, bowden=bowden,
                                                  stage_scan_dist=0.0)
                self.probe(m, afc, unit)
                self.assertEqual(conn.feeds, [(0, budget, 25.0)])

    def test_the_scan_stops_at_one_spool_revolution_however_long_the_bowden_is(self):
        """A read needs the spool to turn once (314-628mm, finding 12); the
        staging distance is a property of the bowden. Tying the scan to the
        staging distance is what made a 2m bowden mean 2340mm at 25mm/s - 94
        seconds of slow feed, four or five revolutions."""
        for bowden, budget in ((410., 750.), (2000., 2340.)):
            with self.subTest(bowden=bowden):
                m, unit, afc, conn, chips = build(stage=True, bowden=bowden)
                ctx = self.probe(m, afc, unit)
                # One revolution's worth, not the bowden's worth
                self.assertEqual(conn.feeds, [(0, SCAN_MM, 25.0)])
                self.assertGreater(SCAN_MM, mod.SPOOL_REVOLUTION_MM)
                # ...and the rest is handed back, for AFC to stage at feed_speed
                self.assertEqual(ctx['fed'], SCAN_MM)
                self.assertTrue(ctx['done'])
                self.assertTrue(any(f'the other {budget - SCAN_MM:.0f}mm' in msg
                                    for _l, msg in afc.logger.lines), afc.logger.lines)

    def test_a_staging_shorter_than_the_cap_is_scanned_whole(self):
        """The cap is a ceiling, not a target: a bowden that stages less than
        one revolution still gets every mm of it scanned."""
        m, unit, afc, conn, chips = build(stage=True, bowden=100.0)
        self.probe(m, afc, unit)                           # 330 + 60 + 100 - 50
        self.assertEqual(conn.feeds, [(0, 440.0, 25.0)])

    def test_an_uncapped_scan_of_a_long_bowden_is_refused_as_one_move(self):
        """`stage_scan_dist=0` is the old behaviour, and on a 2m bowden the old
        behaviour cannot run at all: 2340mm as a single move is past
        MOVE_MAX_MM, so the move guard refuses it and the whole staging goes
        back to AFC unscanned. The cap is what makes a long bowden readable."""
        m, unit, afc, conn, chips = build(stage=True, bowden=2000.0, stage_scan_dist=0.0)
        ctx = self.probe(m, afc, unit)
        self.assertEqual(conn.feeds, [])
        self.assertEqual(ctx['fed'], 0.0)
        self.assertTrue(any(lvl == 'error' and 'refusing a 2340mm feed' in msg
                            for lvl, msg in afc.logger.lines), afc.logger.lines)

    def test_a_scan_too_short_to_turn_the_spool_once_does_not_claim_no_tag(self):
        """Under one revolution the tag can simply have stayed on the far side
        the whole way. The lane gets the unknown spool all the same, since what
        it held belongs to the spool before, but the message must not say that
        this one has no tag."""
        m, unit, afc, conn, chips = build(stage=True, stage_scan_dist=300.0)
        lane = afc.lanes['lane1']
        lane.spool_id = 11
        ctx = self.probe(m, afc, unit)
        self.assertEqual(conn.feeds, [(0, 300.0, 25.0)])
        self.assertEqual(ctx['fed'], 300.0)
        self.assertIsNone(lane.spool_id)
        self.assertEqual(lane.color, mod.BARE_COLOR)
        self.assertTrue(any('could not be read' in msg and 'under one spool revolution' in msg
                            for _l, msg in afc.logger.lines), afc.logger.lines)
        self.assertFalse(any('no tag' in msg for _l, msg in afc.logger.lines),
                         afc.logger.lines)

    def test_a_parked_tag_costs_no_motion_at_all(self):
        m, unit, afc, conn, chips = build([Tag(NTAG)], spools={NTAG: 7}, stage=True)
        ctx = self.probe(m, afc, unit)
        self.assertEqual(conn.feeds, [])
        self.assertEqual(ctx['fed'], 0.0)
        self.assertFalse(ctx['done'])
        self.assertEqual(afc.lanes['lane1'].spool_id, 7)

    def test_a_tag_swept_past_mid_feed_stops_the_feed_and_credits_what_it_fed(self):
        m, unit, afc, conn, chips = build(spools={NTAG: 7}, stage=True,
                                          pending=(8.0, Tag(NTAG)))
        ctx = self.probe(m, afc, unit)
        self.assertEqual(conn.feeds, [(0, SCAN_MM, 25.0)])
        self.assertEqual(conn.stopped, [0])
        self.assertEqual(afc.lanes['lane1'].spool_id, 7)
        # AFC stages initial + dist_hub - fed next, so a credit it cannot check
        # has to be a real measurement inside the budget
        self.assertTrue(ctx['done'])
        self.assertGreater(ctx['fed'], 0.0)
        self.assertLessEqual(ctx['fed'], STAGING_MM)
        self.assertEqual(unit._slot_inventory[0]['uid'], NTAG)

    def test_a_miss_feeds_the_whole_budget_and_says_the_lane_is_bare(self):
        m, unit, afc, conn, chips = build(stage=True)
        ctx = self.probe(m, afc, unit)
        self.assertEqual(ctx['fed'], SCAN_MM)
        self.assertTrue(ctx['done'])
        self.assertIsNone(afc.lanes['lane1'].spool_id)
        # It had stopped by itself, so AFC's own wait has nothing to watch
        self.assertEqual(unit.waited_feeds, [])
        self.assertTrue(any('no tag found' in msg and 'unknown spool' in msg
                            for _lvl, msg in afc.logger.lines), afc.logger.lines)

    def test_a_tag_spoolman_does_not_know_leaves_a_bare_lane_and_says_so(self):
        m, unit, afc, conn, chips = build(stage=True, pending=(8.0, Tag(NTAG)))
        self.probe(m, afc, unit)
        self.assertIsNone(afc.lanes['lane1'].spool_id)
        self.assertTrue(any('not linked to a spool in Spoolman' in msg
                            for _lvl, msg in afc.logger.lines), afc.logger.lines)

    def test_the_credit_is_the_units_own_counter_not_the_commanded_speed(self):
        # The real rate lags badly; crediting elapsed * commanded speed would
        # over-state the staging and leave the approach unable to reach.
        m, unit, afc, conn, chips = build(spools={NTAG: 7}, stage=True, rate=0.4,
                                          pending=(8.0, Tag(NTAG)))
        ctx = self.probe(m, afc, unit)
        self.assertAlmostEqual(ctx['fed'], conn.fed_total[0], places=3)
        self.assertLess(ctx['fed'], 8.0 * 25.0)

    def test_no_counter_falls_back_to_time_and_warns_that_it_over_states(self):
        m, unit, afc, conn, chips = build(spools={NTAG: 7}, stage=True,
                                          pending=(8.0, Tag(NTAG)))
        # The whole counter has to be gone, not just the _feed_length wrapper:
        # the credit now comes from the brake's own at-rest reading, which is
        # _feed_info's (PLAN §25.8 rule 1).
        m._feed_info = lambda unit, slot: None
        ctx = self.probe(m, afc, unit)
        self.assertGreater(ctx['fed'], 0.0)
        self.assertLessEqual(ctx['fed'], STAGING_MM)
        self.assertTrue(any(lvl == 'warning' and 'over-states' in msg
                            for lvl, msg in afc.logger.lines), afc.logger.lines)

    def test_a_spool_pulled_back_out_is_reported_and_never_fed(self):
        m, unit, afc, conn, chips = build(stage=True)
        unit.empty_slots = {0}
        ctx = self.probe(m, afc, unit)
        self.assertTrue(ctx['removed'])
        self.assertEqual(conn.feeds, [])

    def test_feed_assist_is_off_for_the_pair_during_the_scan_and_put_back(self):
        m, unit, afc, conn, chips = build(stage=True)
        unit._feed_assist_active = {0}
        self.probe(m, afc, unit)
        self.assertEqual(unit.assist_stops, [0])
        self.assertEqual(unit._assist_suppressed, set())

    def test_a_users_own_assist_suppression_is_left_alone(self):
        m, unit, afc, conn, chips = build(stage=True)
        unit._assist_suppressed = {1}
        self.probe(m, afc, unit)
        self.assertEqual(unit._assist_suppressed, {1})

    def test_the_reader_is_handed_back_after_the_scan(self):
        m, unit, afc, conn, chips = build(spools={NTAG: 7}, stage=True,
                                          pending=(8.0, Tag(NTAG)))
        self.probe(m, afc, unit)
        self.assertFalse(chips[0].powered)
        # skip_factory_autostage leaves identify off for good, so it is never
        # switched back on
        self.assertEqual([(s, e) for s, e in conn.identify if e], [])

    def test_a_sibling_spools_tag_does_not_take_the_lane(self):
        m, unit, afc, conn, chips = build(spools={NTAG: 7}, stage=True,
                                          pending=(8.0, Tag(NTAG)))
        m._slot_uid[(unit.name, 1)] = NTAG
        afc.lanes['lane2'].spool_id = 7
        ctx = self.probe(m, afc, unit)
        self.assertIsNone(afc.lanes['lane1'].spool_id)
        self.assertTrue(ctx['done'])

    def test_a_tagged_spool_in_the_shadow_of_a_loaded_neighbour_gets_its_own_spool(self):
        """The user's question that found PLAN §30: *"right now if i use tagged
        spool will that fail too?"* It did - the neighbour's tag answered the
        parked poll, the scan ended at 0mm, and this spool's own tag was never
        given a chance, so the lane got nothing."""
        m, unit, afc, conn, chips = build([Tag(NTAG)], spools={NTAG: 7, CLASSIC: 9},
                                          stage=True, pending=(8.0, Tag(CLASSIC)))
        afc.lanes['lane2'].spool_id = 7                      # the neighbour holds it, loaded
        ctx = self.probe(m, afc, unit)
        self.assertEqual(conn.feeds, [(0, SCAN_MM, 25.0)])
        self.assertEqual(afc.lanes['lane1'].spool_id, 9)     # its own, not the neighbour's
        self.assertEqual(afc.lanes['lane2'].spool_id, 7)
        self.assertEqual(unit._slot_inventory[0]['uid'], CLASSIC)
        self.assertTrue(ctx['done'])

    def test_a_siblings_tag_swept_into_the_field_does_not_buy_a_second_sweep(self):
        """The `fed == 0` half of §30.5: read mid-sweep, the budget really is
        spent, and the early return that cost nothing at 0mm is right here."""
        m, unit, afc, conn, chips = build(spools={NTAG: 7}, stage=True,
                                          pending=(8.0, Tag(NTAG)))
        afc.lanes['lane2'].spool_id = 7       # no cached UID: only the holder check names it
        ctx = self.probe(m, afc, unit)
        self.assertEqual(len(conn.feeds), 1, conn.feeds)
        self.assertIsNone(afc.lanes['lane1'].spool_id)
        self.assertEqual(m._slot_uid[(unit.name, 1)], NTAG)
        self.assertTrue(ctx['done'])

    def test_a_loaded_neighbour_does_not_cost_the_scan_its_sampling_rate(self):
        """PLAN §33, the printer's own numbers: every scan where the
        neighbour's tag answered ran at 0.7-0.8 attempts a second, and the one
        scan where nothing answered ran at 3.0 - because WUPA at the top of
        every attempt un-halted the neighbour and made the scan re-identify,
        re-select and re-halt it, eight exchanges at a time, all the way down
        the staging feed. The neighbour is now woken once per poll plus one
        re-sync every WAKE_EVERY_ATTEMPTS, and never once per attempt."""
        neighbour = Tag(NTAG)
        m, unit, afc, conn, chips = build([neighbour], spools={NTAG: 7, CLASSIC: 9},
                                          stage=True, pending=(8.0, Tag(CLASSIC)))
        afc.lanes['lane2'].spool_id = 7                  # loaded, so 8i puts it aside
        wakes = []
        original = mod.Mfrc522.read_uid
        original_select = mod.Mfrc522.select_uid
        # The probe reads through `select_uid` as well, and its own fallback
        # wake is the last thing the scan does. Counting that one here would
        # answer the re-sync question below on the probe's behalf, so the depth
        # flag keeps this to the poll's own attempts - the rate this is about.
        probing = []

        def select_spy(chip_self, uid, wake=False):
            probing.append(True)
            try:
                return original_select(chip_self, uid, wake=wake)
            finally:
                probing.pop()

        def spy(chip_self, is_excluded=None, seen=None, wake=True):
            if not probing:
                wakes.append(wake)
            return original(chip_self, is_excluded=is_excluded, seen=seen, wake=wake)
        mod.Mfrc522.read_uid = spy
        mod.Mfrc522.select_uid = select_spy
        try:
            self.probe(m, afc, unit)
        finally:
            mod.Mfrc522.read_uid = original
            mod.Mfrc522.select_uid = original_select
        self.assertEqual(afc.lanes['lane1'].spool_id, 9)  # its own tag, still read
        self.assertGreater(len(wakes), mod.WAKE_EVERY_ATTEMPTS, 'too short to tell')
        # Not every attempt - that is the defect, and it cost three quarters of
        # the rate
        self.assertLess(wakes.count(True), len(wakes) / 2, wakes)
        # ...and not only the opening attempts that identify the neighbour
        # (index 0 is the parked poll, 1 the feed poll's first, which still has
        # an empty sleeper list). Dropping the re-sync would make this a
        # one-way door: a tag left out of REQA's reach would never be looked
        # for again for the rest of the feed.
        self.assertIn(True, wakes[2:], wakes)
        # And the tag itself bears it out: woken and halted a handful of times
        # across ~80 attempts, not once each per attempt
        self.assertLess(neighbour.wakes, len(wakes) / 2)
        self.assertLessEqual(neighbour.halts, neighbour.wakes)

    def test_a_spool_an_empty_lane_only_remembers_is_not_put_aside(self):
        """`prep_state` is what makes the question "is this the neighbour's?"
        rather than "has anyone had it?". An empty lane still carrying the
        record means the spool moved here, and `apply_uid` hands it over."""
        m, unit, afc, conn, chips = build([Tag(NTAG)], spools={NTAG: 7}, stage=True)
        afc.lanes['lane2'].spool_id = 7
        afc.lanes['lane2'].prep_state = False
        ctx = self.probe(m, afc, unit)
        self.assertEqual(conn.feeds, [])                     # still the free parked read
        self.assertEqual(ctx['fed'], 0.0)
        self.assertEqual(afc.lanes['lane1'].spool_id, 7)
        self.assertIsNone(afc.lanes['lane2'].spool_id)

    def test_spoolman_being_unable_to_answer_leaves_a_parked_hit_as_it_was(self):
        """An outage must not turn every parked read into a 750mm sweep: with
        no answer the tag is treated as possibly ours, which is what the module
        did before step 8i (PLAN §30.5)."""
        for state in ('down', 'old'):
            with self.subTest(spoolman=state):
                m, unit, afc, conn, chips = build([Tag(NTAG)], spools={NTAG: 7},
                                                  stage=True, spoolman=state)
                afc.lanes['lane2'].spool_id = 7
                ctx = self.probe(m, afc, unit)
                self.assertEqual(conn.feeds, [])
                self.assertEqual(ctx['fed'], 0.0)
                self.assertFalse(ctx['done'])

    def test_stage_read_off_leaves_the_insert_to_afc(self):
        m, unit, afc, conn, chips = build(stage=True, stage_read=False)
        ctx = self.probe(m, afc, unit)
        self.assertEqual(conn.feeds, [])
        self.assertFalse(ctx['done'])

    def test_stock_firmware_is_not_sent_register_commands_during_staging(self):
        m, unit, afc, conn, chips = build(stage=True, firmware='ACE2PRO')
        ctx = self.probe(m, afc, unit)
        self.assertEqual(conn.feeds, [])
        self.assertFalse(ctx['done'])
        self.assertEqual(conn.sent, [])

    def test_a_failed_scan_still_credits_the_feed_it_started(self):
        m, unit, afc, conn, chips = build(stage=True)
        original = m._poll_for_uid
        calls = []

        def once(*a, **kw):
            calls.append(1)
            if len(calls) > 1:          # the parked poll is fine, the scan is not
                m.reactor.pause(m.reactor.now + 6.0)
                raise IOError('reader fell off the bus')
            return original(*a, **kw)
        m._poll_for_uid = once
        ctx = self.probe(m, afc, unit)
        # The feed was already running, so AFC must not stage the full distance
        # again on top of it
        self.assertEqual(conn.stopped, [0])
        self.assertTrue(ctx['done'])
        self.assertAlmostEqual(ctx['fed'], conn.fed_total[0], places=3)
        self.assertGreater(ctx['fed'], 0.0)
        self.assertLess(ctx['fed'], SCAN_MM)

    def drop_one_write_mid_scan(self, conn):
        """Lose the reply to the first register write once the feed is running.
        This is the failure that killed 2 of 5 insert tests (§7.4.4, §12.4)."""
        dropped = []

        def drop(n, method, reg):
            if method == 'mfrc522_reg_write' and conn.feeds and not dropped:
                dropped.append(n)
                return True
            return False
        conn.drop_reply = drop
        return dropped

    def test_a_dropped_register_command_costs_one_attempt_not_the_scan(self):
        """
        One lost mfrc522_reg_write used to leave _poll_for_uid altogether: the
        750mm scan was abandoned mid-feed and reported no numbers at all.
        """
        m, unit, afc, conn, chips = build(spools={NTAG: 7}, stage=True,
                                          pending=(8.0, Tag(NTAG)))
        dropped = self.drop_one_write_mid_scan(conn)
        ctx = self.probe(m, afc, unit)
        self.assertEqual(len(dropped), 1)
        self.assertEqual(afc.lanes['lane1'].spool_id, 7)
        self.assertTrue(ctx['done'])
        self.assertEqual(m._stat_recoveries, 1)
        self.assertTrue(any('1 register timeouts' in msg for _lvl, msg in afc.logger.lines),
                        afc.logger.lines)

    def test_the_field_is_back_up_and_settled_before_the_attempt_after_a_drop(self):
        """
        A dropped command leaves the chip mid-exchange, so the recovery resets
        it - which drops the RF field. The tag then needs the guard time again
        before the next attempt shouts at it.
        """
        m, unit, afc, conn, chips = build(spools={NTAG: 7}, stage=True,
                                          pending=(8.0, Tag(NTAG)))
        self.drop_one_write_mid_scan(conn)
        self.probe(m, afc, unit)
        self.assertEqual(chips[0].field_drops, 1)      # the recovery's reset, and only it
        self.assertEqual(chips[0].too_early, 0)        # the guard wait was paid after it

    def test_a_stall_that_swallows_the_reset_too_does_not_end_the_scan(self):
        """
        §15.3: a crash is one stall event that takes a command *and* its resend,
        not two unlucky drops - so the reset the recovery sends can be swallowed
        as well. The recovery has to wait that out, and must never leave a
        half-written reset standing: the chip would sit at power-on defaults,
        with no Force100ASK and no CRC preset, reading nothing for the rest of
        the scan.
        """
        m, unit, afc, conn, chips = build(spools={NTAG: 7}, stage=True,
                                          pending=(8.0, Tag(NTAG)))
        stall = {'until': None}

        def drop(n, method, reg):
            now = m.reactor.monotonic()
            if stall['until'] is None and conn.feeds:
                stall['until'] = now + 3.0        # the longest stall the logs bound
            return stall['until'] is not None and now < stall['until']
        conn.drop_reply = drop
        ctx = self.probe(m, afc, unit)
        # Each swallowed command costs reg_timeout, so a 3s stall takes several
        # of them: the attempt, its resend, and at least one reset.
        self.assertGreater(m._stat_recoveries, 1)
        self.assertLessEqual(m._stat_recoveries, mod.MAX_REG_TIMEOUT_RECOVERIES)
        self.assertEqual(afc.lanes['lane1'].spool_id, 7)
        self.assertTrue(ctx['done'])

    def test_a_reader_that_keeps_dropping_commands_is_given_up_on(self):
        """
        Recovery is bounded: a chip that is really gone swallows every command
        for reg_timeout seconds each. The parked poll giving up does not cost
        the feed scan, and the feed that was started is still credited.
        """
        # The parked poll is given long enough to reach the bound rather than
        # its own deadline, so both polls' recovery budgets are exercised.
        m, unit, afc, conn, chips = build(stage=True, stage_parked_seconds=10.0)
        # Every StartSend write is lost, so no attempt can finish - but a
        # recovery touches neither register, so each recovery itself succeeds.
        conn.drop_reply = lambda n, method, reg: (method == 'mfrc522_reg_write'
                                                  and reg == mod.BitFramingReg)
        ctx = self.probe(m, afc, unit)
        self.assertEqual(conn.feeds, [(0, SCAN_MM, 25.0)])
        # once for the parked poll, once for the scan across the feed
        self.assertEqual(m._stat_recoveries, 2 * (mod.MAX_REG_TIMEOUT_RECOVERIES + 1))
        # Braked where the reader was lost and credited what the counter says,
        # well short of a revolution - so a warning, no verdict, and no error
        self.assertTrue(ctx['done'])
        self.assertLess(ctx['fed'], mod.SPOOL_REVOLUTION_MM)
        self.assertEqual(ctx['fed'], conn.counter(0))
        self.assertTrue(any(lvl == 'warning' and 'stopped answering' in msg
                            for lvl, msg in afc.logger.lines), afc.logger.lines)
        self.assertTrue(any(lvl == 'debug' and 'register timeouts' in msg
                            for lvl, msg in afc.logger.lines), afc.logger.lines)
        self.assertEqual([msg for lvl, msg in afc.logger.lines if lvl == 'error'], [])

    def test_eight_dropped_commands_in_one_scan_still_read_the_tag(self):
        """2026-12-22 17:56: five recoveries were spent on drops spread across
        the feed and the sixth lost the reader 698mm in. The budget is eight."""
        m, unit, afc, conn, chips = build(spools={NTAG: 7}, stage=True,
                                          pending=(8.0, Tag(NTAG)))
        dropped = []

        def drop(n, method, reg):
            if (method == 'mfrc522_reg_write' and reg == mod.BitFramingReg
                    and conn.feeds and len(dropped) < 8):
                dropped.append(n)
                return True
            return False
        conn.drop_reply = drop
        self.probe(m, afc, unit)
        self.assertEqual(len(dropped), 8)
        self.assertEqual(m._stat_recoveries, 8)
        self.assertEqual(afc.lanes['lane1'].spool_id, 7)

    def test_the_poll_ends_when_the_slot_stops_feeding(self):
        """
        The unit's own status says so, within a second or two of the feed's end.
        """
        m, unit, afc, conn, chips = build(stage=True)
        ctx = self.probe(m, afc, unit)
        self.assertEqual(ctx['fed'], SCAN_MM)
        # 700mm at 25mm/s runs 28s
        self.assertGreater(m.reactor.now, 28.0)
        self.assertLess(m.reactor.now, 32.0)

    def test_a_scan_that_cannot_be_closed_off_credits_the_whole_budget(self):
        m, unit, afc, conn, chips = build(stage=True)
        original = m._poll_for_uid
        calls = []

        def once(*a, **kw):
            calls.append(1)
            if len(calls) > 1:
                raise IOError('reader fell off the bus')
            return original(*a, **kw)
        m._poll_for_uid = once
        # The brake itself cannot raise, so what "cannot be closed off" means
        # now is a stop the unit never accepts: it is free to run the rest of
        # the commanded feed, and the measurement is of a move still running.
        conn.stop_rejections = 99
        ctx = self.probe(m, afc, unit)
        # Guessing low would push filament past the head switch; short staging
        # only costs the stepped approach or a wind-back
        self.assertEqual(ctx['fed'], SCAN_MM)
        self.assertTrue(ctx['done'])


class BrakeTests(unittest.TestCase):
    """Stopping the scan feed, and measuring the move once it has really ended.

    `stop_feed_filament` is the only brake on a commanded feed, and the ACE can
    refuse it while it is busy. Cart's wrapper cannot tell a refusal from a
    success, and the old fixed 0.5s settle measured a move that was still
    running (PLAN §7.4.3, §17)."""

    def probe(self, m, afc, unit, lane='lane1'):
        ctx = ctx_for(unit)
        m._handle_stage_probe(afc.lanes[lane], ctx)
        return ctx

    def read_mid_feed(self, **kw):
        return build(spools={NTAG: 7}, stage=True, pending=(8.0, Tag(NTAG)), **kw)

    def test_the_stop_is_sent_where_the_unit_can_refuse_it(self):
        m, unit, afc, conn, chips = self.read_mid_feed()
        self.probe(m, afc, unit)
        # Through send_command, never Cart's fire-and-forget wrapper: on this
        # transport a refusal only surfaces on the synchronous path
        self.assertEqual(conn.stop_calls, [('sync', 0)])
        self.assertEqual(conn.stopped, [0])

    def test_a_refused_stop_is_asked_again_until_it_lands(self):
        m, unit, afc, conn, chips = self.read_mid_feed()
        conn.stop_rejections = 2
        ctx = self.probe(m, afc, unit)
        self.assertEqual(conn.stop_calls, [('sync', 0)] * 3)
        self.assertEqual(conn.stopped, [0])
        # It stopped in the end, so the measured credit stands
        self.assertLess(ctx['fed'], SCAN_MM)
        self.assertTrue(any('accepted on try 3' in msg for _l, msg in afc.logger.lines),
                        afc.logger.lines)

    def test_a_stop_refused_every_time_credits_the_whole_budget_and_warns(self):
        m, unit, afc, conn, chips = self.read_mid_feed()
        conn.stop_rejections = 99
        ctx = self.probe(m, afc, unit)
        self.assertEqual(len(conn.stop_calls), mod.STOP_FEED_RETRIES)
        # The unit is free to run the rest of the commanded feed, so measuring
        # what it had done would under-state the staging - the direction that
        # pushes filament past the head switch
        self.assertEqual(ctx['fed'], SCAN_MM)
        self.assertTrue(any(lvl == 'warning' and 'may still be running' in msg
                            for lvl, msg in afc.logger.lines), afc.logger.lines)
        self.assertTrue(any('NOT accepted' in msg for _l, msg in afc.logger.lines),
                        afc.logger.lines)

    def test_the_counter_is_read_once_the_slot_is_at_rest(self):
        # The §7.4.3 bug: the counter was read 0.5s after the stop, so a slot
        # that kept moving was measured for the part before the brake only.
        # This is about where the measurement is *taken*; what the credit then
        # becomes is the slip rule's business, tested below.
        m, unit, afc, conn, chips = self.read_mid_feed()
        conn.stop_lag = 3.0
        at_stop = []
        original = m._stop_feed_verified

        def spy(conn_, slot, lane):
            at_stop.append(conn_.fed_total[slot])
            return original(conn_, slot, lane)
        m._stop_feed_verified = spy
        self.probe(m, afc, unit)
        measured = [float(msg.split('scan fed ')[1].split('mm')[0])
                    for _l, msg in afc.logger.lines if 'scan fed ' in msg]
        self.assertEqual(len(measured), 1, afc.logger.lines)
        # 3s of coasting at the 25mm/s scan speed is ~75mm nobody was measuring
        self.assertGreater(measured[0], at_stop[0] + 60.0)
        self.assertAlmostEqual(measured[0], conn.fed_total[0], delta=1.0)

    def test_a_slot_that_runs_on_past_an_accepted_stop_credits_the_whole_budget(self):
        # PLAN §19.9 Finding A: one run logged `accepted on try 1` and then
        # 554mm on the counter, so the ack is necessary and not sufficient. The
        # two explanations left - a second feed AFC started itself, or a stop
        # the unit acked and dropped - both predict 0mm on a healthy unit, so no
        # insert can choose between them; the rule is safe under either (§19.10).
        m, unit, afc, conn, chips = self.read_mid_feed()
        conn.stop_lag = 3.0                      # ~75mm, well past BRAKE_SLIP_MM
        ctx = self.probe(m, afc, unit)
        self.assertTrue(any('accepted on try 1' in msg for _l, msg in afc.logger.lines),
                        afc.logger.lines)
        self.assertEqual(ctx['fed'], SCAN_MM)
        self.assertTrue(any(lvl == 'warning' and 'past an accepted stop' in msg
                            for lvl, msg in afc.logger.lines), afc.logger.lines)

    def test_a_brake_that_bites_at_once_credits_the_measurement(self):
        # The healthy case, and the one both clean runs measured (PLAN §18.6,
        # §19.5): 0mm after the stop, so the slip rule never fires.
        m, unit, afc, conn, chips = self.read_mid_feed()
        ctx = self.probe(m, afc, unit)
        self.assertLess(ctx['fed'], SCAN_MM)
        self.assertFalse(any('past an accepted stop' in msg
                             for _l, msg in afc.logger.lines), afc.logger.lines)

    def test_a_slot_that_never_stops_gives_up_at_the_cap_and_says_so(self):
        m, unit, afc, conn, chips = self.read_mid_feed()
        conn.stop_lag = 600.0            # the stop lands, the slot runs on
        ctx = self.probe(m, afc, unit)
        self.assertTrue(any('at the' in msg and 'cap' in msg
                            for _l, msg in afc.logger.lines), afc.logger.lines)
        # Still moving at the cap is the same risk as a refused stop
        self.assertEqual(ctx['fed'], SCAN_MM)

    def test_the_settle_waits_for_stillness_not_a_fixed_pause(self):
        m, unit, afc, conn, chips = self.read_mid_feed()
        conn.stop_lag = 2.0
        began = m.reactor.monotonic()
        conn.feed_filament(0, 750.0, 25.0)
        m._stop_feed_verified(conn, 0, afc.lanes['lane1'])
        settle = m._wait_motion_settled(unit, 0)
        took = m.reactor.monotonic() - began
        self.assertTrue(settle['settled'])
        self.assertFalse(settle['capped'])
        self.assertGreaterEqual(took, 2.0)
        self.assertGreater(settle['moved'], 0.0)

    def test_the_decoder_count_is_folded_back_to_signed(self):
        m, unit, afc, conn, chips = build(stage=True)
        # A retract leaves it negative, and the unit carries it as uint64
        conn.decoder_override = {0: -5}
        self.assertEqual(m._feed_info(unit, 0)[1], -5.0)
        # Cart's AFC_ACE_FEED_INFO prints this raw, which is why its ratio
        # column is nonsense on a slot that last moved backwards
        self.assertEqual(m._fold_signed(18446744073709551611), -5.0)
        self.assertEqual(m._fold_signed(240), 240.0)
        self.assertIsNone(m._fold_signed(None))

    def test_both_counters_are_logged_for_the_round_that_picks_between_them(self):
        m, unit, afc, conn, chips = self.read_mid_feed()
        self.probe(m, afc, unit)
        self.assertTrue(any('length' in msg and 'decoder' in msg and 'brake' in msg
                            for _l, msg in afc.logger.lines), afc.logger.lines)

    def test_a_unit_with_no_counter_still_brakes_and_falls_back_to_a_pause(self):
        m, unit, afc, conn, chips = self.read_mid_feed()
        m._feed_info = lambda unit, slot: None
        ctx = self.probe(m, afc, unit)
        self.assertEqual(conn.stopped, [0])
        self.assertTrue(any('no counter to watch' in msg for _l, msg in afc.logger.lines),
                        afc.logger.lines)
        self.assertGreater(ctx['fed'], 0.0)

    def test_an_impossible_scan_distance_is_refused_before_anything_moves(self):
        m, unit, afc, conn, chips = build(stage=True, bowden=100000.0)
        ctx = self.probe(m, afc, unit)
        # A corrupted distance is the one failure here that damages hardware:
        # multiACE saw a rollback of 80738 units throw the strand out of the unit
        self.assertEqual(conn.feeds, [])
        self.assertEqual(ctx['fed'], 0.0)
        self.assertTrue(any(lvl == 'error' and 'refusing' in msg
                            for lvl, msg in afc.logger.lines), afc.logger.lines)


class StagingCreditTests(unittest.TestCase):
    """What we tell AFC went in, which is the number it subtracts from the
    staging budget before feeding the remainder *at full speed*
    (AFC_ACE.py:_feed_to_hub_probing). Under-reporting by N mm therefore feeds
    N mm of real filament too many: PLAN §25.3 traces 148mm reported for a
    738mm scan into ~590mm past the head switch and a strand in the toolhead.
    Over-reporting only shortens AFC's stepped approach, so every case that is
    not a measurement credits MORE (PLAN §25.8)."""

    def probe(self, m, afc, unit, lane='lane1'):
        ctx = ctx_for(unit)
        m._handle_stage_probe(afc.lanes[lane], ctx)
        return ctx

    def read_mid_feed(self, **kw):
        return build(spools={NTAG: 7}, stage=True, pending=(8.0, Tag(NTAG)), **kw)

    def measure(self, m, unit, afc, before, after, elapsed=29.6, budget=740.0, speed=25.0):
        return m._measure_fed(unit, 0, before, elapsed, speed, budget,
                              afc.lanes['lane1'], after=after)

    def test_a_counter_left_over_from_the_previous_move_is_never_subtracted(self):
        """THE lane2 bug (PLAN §25.1). The unit's counter is per-move, so
        `before` holds whatever the slot's *previous* move left on it - 590mm of
        a wind-back here - and `after` is this scan's own 738mm. Subtracting
        gave 148mm, AFC fed the 592mm difference at full speed, the filament went
        past the head switch and the slow creep never ran (§25.3, §25.4)."""
        m, unit, afc, conn, chips = build(stage=True)
        self.assertAlmostEqual(self.measure(m, unit, afc, 590.0, 738.0), 738.0)

    def test_the_healthy_shape_credits_exactly_what_it_did_before(self):
        """The two clean runs took the same branch by luck - their `delta` came
        out negative, so they fell through to `after` (PLAN §25.2). Dropping the
        subtraction must not move them: 279mm of a 750mm budget behind a 982mm
        leftover, and 393mm behind 406mm, the run that was 13mm from flipping
        into the failure above (§25.5)."""
        m, unit, afc, conn, chips = build(stage=True)
        self.assertAlmostEqual(self.measure(m, unit, afc, 982.0, 279.0,
                                            elapsed=13.4, budget=750.0), 279.0)
        self.assertAlmostEqual(self.measure(m, unit, afc, 406.0, 393.0,
                                            elapsed=17.8, budget=780.0), 393.0)

    def test_a_leftover_counter_does_not_shrink_a_real_scans_credit(self):
        """The same thing through the whole staging path rather than the
        arithmetic alone: the slot's previous move is still on the counter when
        the scan starts, and the credit has to be the scan's own distance."""
        m, unit, afc, conn, chips = self.read_mid_feed()
        conn._last_move[0] = 120.0      # a short previous move, below this scan's
        ctx = self.probe(m, afc, unit)
        self.assertAlmostEqual(ctx['fed'], conn.fed_total[0], delta=1.0)
        self.assertGreater(ctx['fed'], 120.0)

    def test_a_no_tag_feed_that_ran_out_credits_the_whole_budget(self):
        """PLAN §25.7: with no tag there is nothing to brake, the whole budget
        went out as one move and `_wait_for_feed_complete` waited it out, so the
        budget went in by construction. The counter is not consulted - here it
        would answer with a stale 10mm, and the credit still has to be 750."""
        m, unit, afc, conn, chips = build(stage=True)
        m._feed_info = lambda unit_, slot: (10.0, 0.0)
        ctx = self.probe(m, afc, unit)
        self.assertEqual(unit.waited_feeds, [(0, SCAN_MM, 25.0)])
        self.assertEqual(ctx['fed'], SCAN_MM)
        self.assertTrue(ctx['done'])

    def test_a_feed_the_unit_never_confirmed_still_credits_the_budget(self):
        """A wait that comes back False - no reported motion, or the move
        outlasting its bound - is the unclear case, and unclear credits more.
        Crediting 0 would hand AFC the whole budget to feed at full speed into
        whatever stopped the slot."""
        m, unit, afc, conn, chips = build(stage=True)
        unit._wait_for_feed_complete = lambda *a, **kw: False
        conn.get_status = lambda timeout=3.0: {'status': 'busy', 'slots': []}
        ctx = self.probe(m, afc, unit)
        self.assertEqual(ctx['fed'], SCAN_MM)
        self.assertTrue(any('did NOT confirm' in msg for _l, msg in afc.logger.lines),
                        afc.logger.lines)

    def test_a_counter_outside_the_budget_falls_back_to_the_clock(self):
        m, unit, afc, conn, chips = build(stage=True)
        self.assertAlmostEqual(self.measure(m, unit, afc, 100.0, 9000.0), 740.0)
        self.assertTrue(any(lvl == 'warning' and 'over-states' in msg
                            for lvl, msg in afc.logger.lines), afc.logger.lines)

    def test_a_counter_the_clock_says_cannot_be_this_move_is_refused(self):
        """PLAN §25.8 rule 2, from the 04:23 run: `length 10` against 652mm of
        elapsed time, i.e. a reading left over from a move that never started.
        The clock over-states, which is the safe way to be wrong."""
        m, unit, afc, conn, chips = build(stage=True)
        self.assertAlmostEqual(self.measure(m, unit, afc, 739.0, 10.0, elapsed=26.1), 652.5)
        self.assertTrue(any(lvl == 'warning' and 'not this move' in msg
                            for lvl, msg in afc.logger.lines), afc.logger.lines)

    def test_an_honestly_slow_feed_is_still_believed(self):
        """The floor must sit below the unit's worst honest lag, or it throws
        the measurement away on an ordinary slow feed and over-credits 2-3x.
        Five logged scans read 0.82-1.00 of the clock estimate (PLAN §25.2) and
        the fake models 0.4 from a 420mm feed at 100mm/s that took 10s."""
        m, unit, afc, conn, chips = build(stage=True)
        for fraction in (0.40, 0.60, 0.82):
            with self.subTest(fraction=fraction):
                after = round(740.0 * fraction, 1)
                self.assertAlmostEqual(self.measure(m, unit, afc, 0.0, after), after)

    def test_a_counter_that_went_backwards_credits_the_whole_budget(self):
        """PLAN §22.6 Finding D / §25.8 rule 3. A counter that went backwards
        was zeroed by a move that is not ours, so the reading it ends on
        measures that move: `moved` was -353mm and the 10mm it credited came
        from a 652mm feed. `slipped = moved > BRAKE_SLIP_MM` is False for a
        negative number, so the stop looked clean and nothing warned."""
        m, unit, afc, conn, chips = self.read_mid_feed()
        real = m._wait_motion_settled

        def reset_under_us(unit_, slot, expect_start=False):
            out = real(unit_, slot, expect_start=expect_start)
            if not expect_start:          # the brake's own settle, not a step's
                out.update(moved=-353.0, after=10.0)
            return out
        m._wait_motion_settled = reset_under_us
        ctx = self.probe(m, afc, unit)
        self.assertEqual(ctx['fed'], SCAN_MM)
        self.assertTrue(any(lvl == 'warning' and 'went backwards' in msg
                            for lvl, msg in afc.logger.lines), afc.logger.lines)


class BareLaneClearTests(unittest.TestCase):
    """PLAN §27 / step 8h: a spool with no tag must not inherit the previous
    one's filament identity.

    The restraint is the design, not the clear: only `no tag answered across
    Nmm of staging` means *this spool has no readable tag*. Every other outcome
    means *we got no answer*, and clearing on those destroys real data (§27.4).
    """

    def setUp(self):
        # The token AFC_ACE._watch_slot_tag:1735 puts on the lane, for the
        # inserts where AFC gets as far as starting that watch.
        self.watch = object()

    def probe(self, m, afc, unit, lane='lane1'):
        """The staging feed, inside AFC_ACE.on_filament_insert's own order.

        AFC snapshots `_spool_request_generation` at `:1695`, runs the staging
        feed - us - inside `prep_post_load` at `:1697`, and only then starts the
        post-staging tag watch, and only if the snapshot still matches
        (`:1703`). A clear inside the scan bumps the counter, so modelling that
        check is what makes this fixture able to tell a scan that stopped the
        watch from one that merely happened before it.

        Only the generation half of `:1702-1705` is modelled. The others turn on
        lane state AFC reads *after* its own pre-staging clear, which these
        tests deliberately do not reproduce - `stale()` puts the previous
        spool's whole record back on the lane, which is the state the watch
        produces rather than the one it starts from.
        """
        obj = afc.lanes[lane]
        ctx = ctx_for(unit)
        generation = obj._spool_request_generation
        m._handle_stage_probe(obj, ctx)
        if obj._spool_request_generation == generation:
            obj._afc_tag_watch = self.watch
        return ctx

    def insert(self, m, afc, unit, lane='lane1'):
        """A whole insert, in AFC_ACE's own order."""
        ctx = self.probe(m, afc, unit, lane)
        m._handle_post_insert(afc.lanes[lane])
        return ctx

    def assertStale(self, lane):
        """Nothing was cleared."""
        for field, value in STALE_LANE.items():
            self.assertEqual(getattr(lane, field), value, field)
        self.assertEqual(lane.lane_data_cleared, 0)
        self.assertIs(lane._afc_tag_watch, self.watch)

    def assertUnknown(self, lane):
        for field, value in BARE_LANE.items():
            self.assertEqual(getattr(lane, field), value, field)
        self.assertIsNone(lane._afc_tag_watch)

    def bare(self, lane='lane1', **kw):
        """An insert whose scan will find no tag, on a lane that still holds a
        previous spool's whole record."""
        m, unit, afc, conn, chips = build(stage=True, **kw)
        stale(afc.lanes[lane])
        return m, unit, afc, conn, chips

    def test_a_tagless_spool_has_its_whole_filament_identity_cleared(self):
        m, unit, afc, conn, chips = self.bare()
        lane = afc.lanes['lane1']
        self.insert(m, afc, unit)
        for field, value in BARE_LANE.items():
            self.assertEqual(getattr(lane, field), value, field)
        self.assertEqual(lane.lane_data_cleared, 1)
        self.assertEqual(afc.spool.cleared, [('lane1', True)])

    def test_the_lane_is_left_as_a_full_unknown_spool_not_an_empty_one(self):
        """The user's own card: black spool, 1000g, `--` for material, no spool
        id. `clear_values` alone leaves weight 0, which draws as an empty lane -
        untrue, the spool is sitting right there (PLAN §32)."""
        m, unit, afc, conn, chips = self.bare()
        lane = afc.lanes['lane1']
        self.insert(m, afc, unit)
        self.assertEqual(lane.color, '#000000')
        self.assertEqual(lane.weight, 1000)
        # The three that must NOT be invented along with it.
        self.assertEqual(lane.material, '')
        self.assertIsNone(lane.spool_id)
        self.assertEqual(lane.spool_vendor, '')

    def test_the_placeholder_is_written_after_the_clear_not_before_it(self):
        """`clear_values` zeroes weight and empties colour, so a placeholder
        written first would be wiped by the very call that is meant to precede
        it."""
        m, unit, afc, conn, chips = self.bare()
        lane = afc.lanes['lane1']
        order = []
        real = afc.spool.clear_values

        def record(cur_lane, **kw):
            order.append(('clear', cur_lane.color, cur_lane.weight))
            return real(cur_lane, **kw)

        afc.spool.clear_values = record
        self.insert(m, afc, unit)
        self.assertEqual(len(order), 1, order)
        # The stale record was still on the lane when the clear ran...
        self.assertEqual(order[0][1:], ('#003594', 1000))
        # ...and the placeholder is what survived it.
        self.assertEqual((lane.color, lane.weight), ('#000000', 1000))

    def test_the_console_line_says_the_data_was_cleared(self):
        m, unit, afc, conn, chips = self.bare()
        self.insert(m, afc, unit)
        self.assertTrue(any('no tag found in 700mm' in msg
                            and 'lane set to an unknown spool' in msg
                            for lvl, msg in afc.logger.lines if lvl == 'info'),
                        afc.logger.lines)

    def test_the_clear_is_saved_so_it_does_not_come_back_on_a_restart(self):
        m, unit, afc, conn, chips = self.bare()
        before = len(afc.saves)
        self.insert(m, afc, unit)
        self.assertGreater(len(afc.saves), before)

    def test_the_slots_cached_uid_is_dropped_with_the_rest(self):
        """PLAN §19.6.2, open since round 4: the module wrote `uid` into the
        unit's inventory on a read and never took it out again."""
        m, unit, afc, conn, chips = self.bare()
        unit._slot_inventory[0]['uid'] = NTAG
        m._slot_uid[(unit.name, 0)] = NTAG
        self.insert(m, afc, unit)
        self.assertEqual(unit._slot_inventory[0]['uid'], '')
        self.assertNotIn((unit.name, 0), m._slot_uid)

    def test_the_placeholder_is_on_the_lane_when_the_sweep_ends(self):
        """What the user asked for, and what the previous build got wrong. The
        card has to change at the end of the sweep - the same moment a tag that
        *did* read gets its spool written - not 28s later at post_insert, which
        is how .195 came to show `Anycubic PLA #003594` from 08:00:04 to
        08:00:32 *after* the console had said the lane was cleared (PLAN §32)."""
        m, unit, afc, conn, chips = self.bare()
        lane = afc.lanes['lane1']
        self.probe(m, afc, unit)                 # the sweep, and nothing after it
        for field, value in BARE_LANE.items():
            self.assertEqual(getattr(lane, field), value, field)

    def test_the_console_line_is_not_printed_before_the_clear_it_announces(self):
        """`lane set to an unknown spool` has to be true when it prints. It
        was not: the line went out at sweep end and the clear ran at
        post_insert (PLAN §32)."""
        m, unit, afc, conn, chips = self.bare()
        lane = afc.lanes['lane1']
        seen = {}
        real = afc.logger.info

        def record(msg, *a, **kw):
            if 'lane set to an unknown spool' in msg:
                seen['color'] = lane.color
                seen['spool_id'] = lane.spool_id
            return real(msg, *a, **kw)

        afc.logger.info = record
        self.probe(m, afc, unit)
        self.assertEqual(seen, {'color': '#000000', 'spool_id': None}, seen)

    def test_afc_does_not_start_its_tag_watch_after_a_clearing_scan(self):
        """The reason the clear can live in the scan at all. `clear_values`
        bumps `_spool_request_generation`, AFC_ACE snapshots that counter at
        `:1695` and re-checks it at `:1703`, so AFC itself declines to start the
        60s watch that would otherwise put the firmware's stale cache back on
        the lane (PLAN §27.1, §32)."""
        m, unit, afc, conn, chips = self.bare()
        lane = afc.lanes['lane1']
        before = lane._spool_request_generation
        self.probe(m, afc, unit)
        self.assertGreater(lane._spool_request_generation, before)
        self.assertIsNone(lane._afc_tag_watch)
        self.assertEqual(afc.spool.cleared, [('lane1', True)])

    def test_a_watch_already_running_before_the_scan_is_cancelled(self):
        """The other route: AFC starts a legacy watch *before* staging when the
        slot reported no factory record (`previous_sku is None`), and that one
        tests only its token, not the generation. Dropping the token is what
        ends it."""
        m, unit, afc, conn, chips = self.bare()
        lane = afc.lanes['lane1']
        lane._afc_tag_watch = self.watch          # registered before prep_post_load
        self.probe(m, afc, unit)
        self.assertIsNone(lane._afc_tag_watch)
        self.assertTrue(any('tag watch was cancelled' in msg
                            for _lvl, msg in afc.logger.lines), afc.logger.lines)

    def test_a_placeholder_overwritten_during_the_insert_is_written_again(self):
        """Belt and braces. The scan stops both routes that could re-dirty the
        lane, but if a future AFC finds a third one, post_insert is still the
        last word in the insert - so the lane ends up plain rather than wrong."""
        m, unit, afc, conn, chips = self.bare()
        lane = afc.lanes['lane1']
        self.probe(m, afc, unit)
        stale(lane)                               # something put a spool back on
        m._handle_post_insert(lane)
        for field, value in BARE_LANE.items():
            self.assertEqual(getattr(lane, field), value, field)
        self.assertEqual(afc.spool.cleared, [('lane1', True), ('lane1', True)])
        self.assertTrue(any('placeholder was overwritten' in msg
                            for _lvl, msg in afc.logger.lines), afc.logger.lines)

    def test_a_spool_id_put_back_on_a_black_lane_still_counts_as_overwritten(self):
        """The subtle version: a late `set_spoolID` names the spool without
        touching the colour, so the card looks like the placeholder and is not.
        A spool id is an identity; the whole point is that there isn't one."""
        m, unit, afc, conn, chips = self.bare()
        lane = afc.lanes['lane1']
        self.probe(m, afc, unit)
        lane.spool_id = 41                        # colour and material left black/blank
        m._handle_post_insert(lane)
        self.assertIsNone(lane.spool_id)
        self.assertEqual(afc.spool.cleared, [('lane1', True), ('lane1', True)])

    def test_a_default_colour_stamped_over_the_placeholder_is_put_back(self):
        """And the mirror: AFC's own `default_color` lands on the lane without a
        spool id, material or vendor to go with it. Black is the placeholder;
        anything else means something wrote to this lane after the scan."""
        m, unit, afc, conn, chips = self.bare()
        lane = afc.lanes['lane1']
        self.probe(m, afc, unit)
        lane.color = '#FFFFFF'
        m._handle_post_insert(lane)
        self.assertEqual(lane.color, '#000000')
        self.assertEqual(afc.spool.cleared, [('lane1', True), ('lane1', True)])

    def test_a_placeholder_that_survived_is_not_written_twice(self):
        """The normal insert: nothing overwrote it, so post_insert must not
        clear, log or save a second time."""
        m, unit, afc, conn, chips = self.bare()
        self.probe(m, afc, unit)
        saves = len(afc.saves)
        m._handle_post_insert(afc.lanes['lane1'])
        self.assertEqual(afc.spool.cleared, [('lane1', True)])
        self.assertEqual(len(afc.saves), saves)

    def test_only_the_siblings_tag_answering_across_a_whole_sweep_clears(self):
        """The printer's 2026-12-21 05:40 insert, which §27.4's blanket sibling
        rule refused to clear: 740mm swept, 30 attempts, 42s, and the only tag
        that ever answered was the neighbour's - whose UID is excluded and HLTA'd
        on every attempt, so it is not what kept this lane's tag out. The spool
        turned its full sweep; it has no tag (PLAN §29.2)."""
        m, unit, afc, conn, chips = self.bare(pending=(8.0, Tag(NTAG)))
        m._slot_uid[(unit.name, 1)] = NTAG
        ctx = self.insert(m, afc, unit)
        lane = afc.lanes['lane1']
        self.assertEqual(ctx['fed'], SCAN_MM)                   # the whole budget
        self.assertIsNone(lane.spool_id)
        self.assertEqual(lane.color, '#000000')
        self.assertEqual(lane.spool_vendor, '')
        self.assertIsNone(lane._afc_tag_watch)
        self.assertTrue(any("only lane2's tag answered" in msg
                            and 'no tag found' in msg
                            and 'lane set to an unknown spool' in msg
                            for lvl, msg in afc.logger.lines if lvl == 'info'),
                        afc.logger.lines)

    def test_a_parked_siblings_tag_is_put_aside_and_the_feed_still_scanned(self):
        """The printer's 05:35 insert, as step 8i makes it come out. With no
        history to exclude it, the neighbour's tag answers the parked poll in
        under a second - and because **nothing has been fed**, the whole budget
        is still there to look across. It is put aside and the sweep runs, which
        is the only way a tagless spool can reach the clear at all (PLAN §30.1).

        This test replaces `test_a_parked_siblings_tag_with_nothing_fed_clears_
        nothing`, which pinned the defect: 0mm fed, the staging handed back
        unscanned, the stale record kept."""
        m, unit, afc, conn, chips = self.bare(tags_r0=[Tag(NTAG)], spools={NTAG: 7})
        lane = afc.lanes['lane1']
        afc.lanes['lane2'].spool_id = 7                     # the neighbour holds it, loaded
        ctx = self.insert(m, afc, unit)
        self.assertEqual(conn.feeds, [(0, SCAN_MM, 25.0)])    # it looked, all 750mm of it
        self.assertEqual(ctx['fed'], SCAN_MM)
        self.assertIsNone(lane.spool_id)
        self.assertEqual(lane.color, '#000000')
        self.assertEqual(lane.spool_vendor, '')
        self.assertIsNone(lane._afc_tag_watch)
        # On record now, so the next insert's exclusion halts it from attempt 1
        self.assertEqual(m._slot_uid[(unit.name, 1)], NTAG)
        self.assertTrue(any("only lane2's tag answered" in msg
                            and 'no tag found' in msg
                            and 'lane set to an unknown spool' in msg
                            for lvl, msg in afc.logger.lines if lvl == 'info'),
                        afc.logger.lines)

    def test_two_tags_answering_at_once_leave_an_unknown_spool(self):
        m, unit, afc, conn, chips = self.bare(tags_r0=[Tag(NTAG), Tag('04112233445566')])
        chips[0].capture = False
        self.insert(m, afc, unit)
        self.assertUnknown(afc.lanes['lane1'])
        self.assertTrue(any('could not be read, two tags answered at once' in msg
                            for _lvl, msg in afc.logger.lines), afc.logger.lines)

    def lose_reader_from(self, conn, mm):
        """Every StartSend write is lost once the scan feed's counter reaches
        `mm`, so the reader is given up for lost a few attempts later."""
        conn.drop_reply = lambda n, method, reg: (method == 'mfrc522_reg_write'
                                                  and reg == mod.BitFramingReg
                                                  and bool(conn.feeds)
                                                  and conn.counter(0) >= mm)

    def test_a_reader_lost_past_one_revolution_still_calls_the_lane_bare(self):
        """2026-12-22 17:56: the reader was lost 698mm into a 700mm scan, the
        scan raised, and the tagless spool kept the firmware's stale record.
        The spool had turned past the reader by then, so that is a sweep."""
        m, unit, afc, conn, chips = self.bare(bowden=600.0, stage_scan_dist=0.0)
        self.lose_reader_from(conn, 640.0)
        ctx = self.insert(m, afc, unit)
        lane = afc.lanes['lane1']
        for field, value in BARE_LANE.items():
            self.assertEqual(getattr(lane, field), value, field)
        # Braked where the reader went, mid-feed, and credited by the counter
        self.assertGreaterEqual(ctx['fed'], mod.SPOOL_REVOLUTION_MM)
        self.assertLess(ctx['fed'], conn.feeds[0][1])
        self.assertTrue(any(lvl == 'debug' and 'the reader stopped answering' in msg
                            for lvl, msg in afc.logger.lines), afc.logger.lines)
        self.assertTrue(any(lvl == 'info' and 'no tag found' in msg
                            for lvl, msg in afc.logger.lines), afc.logger.lines)
        self.assertEqual([msg for lvl, msg in afc.logger.lines
                          if lvl in ('warning', 'error')], [], afc.logger.lines)

    def test_a_reader_lost_before_one_revolution_leaves_an_unknown_spool(self):
        m, unit, afc, conn, chips = self.bare()
        self.lose_reader_from(conn, 200.0)
        ctx = self.insert(m, afc, unit)
        self.assertUnknown(afc.lanes['lane1'])
        self.assertLess(ctx['fed'], mod.SPOOL_REVOLUTION_MM)
        self.assertTrue(ctx['done'])
        self.assertTrue(any(lvl == 'warning' and 'could not be read' in msg
                            and 'stopped answering' in msg
                            for lvl, msg in afc.logger.lines), afc.logger.lines)
        self.assertEqual([msg for lvl, msg in afc.logger.lines if lvl == 'error'], [])

    def test_a_reader_lost_past_a_revolution_on_a_silent_counter_does_not_claim_no_tag(self):
        """The credit is biased high for the head switch; a bare verdict needs
        the opposite bias. With no counter reading at the moment the reader was
        lost, nothing says how far the spool turned under a polling reader."""
        m, unit, afc, conn, chips = self.bare(bowden=600.0, stage_scan_dist=0.0)
        self.lose_reader_from(conn, 640.0)
        real = m._feed_length
        m._feed_length = lambda unit, slot: (None if conn.counter(0) >= 640.0
                                             else real(unit, slot))
        ctx = self.insert(m, afc, unit)
        self.assertUnknown(afc.lanes['lane1'])
        self.assertTrue(ctx['done'])
        self.assertTrue(any(lvl == 'warning' and 'could not be read' in msg
                            and 'could not confirm' in msg
                            for lvl, msg in afc.logger.lines), afc.logger.lines)

    def test_a_reader_lost_early_on_a_stale_counter_does_not_claim_no_tag(self):
        """The counter holds the previous move's distance until this move
        overwrites it. A reading over what the commanded speed could have fed
        in the time is that, not a sweep."""
        m, unit, afc, conn, chips = self.bare()
        self.lose_reader_from(conn, 100.0)
        real = m._feed_length
        m._feed_length = lambda unit, slot: (650.0 if conn.counter(0) >= 100.0
                                             else real(unit, slot))
        self.insert(m, afc, unit)
        self.assertUnknown(afc.lanes['lane1'])
        self.assertTrue(any(lvl == 'warning' and 'could not be read' in msg
                            and 'could not confirm' in msg
                            for lvl, msg in afc.logger.lines), afc.logger.lines)

    def test_a_reader_lost_past_a_revolution_counts_the_counter_before_the_brake(self):
        """A stop the unit refuses lets the feed run out, so the reading after
        the brake is the whole scan. The sweep is what the reader polled
        across, so it is read before the brake: here the reader went ~200mm
        after 640mm, which is a sweep either way, and the credit is still the
        whole scan for the head switch."""
        m, unit, afc, conn, chips = self.bare(bowden=600.0, stage_scan_dist=0.0)
        self.lose_reader_from(conn, 640.0)
        conn.stop_rejections = 99
        ctx = self.insert(m, afc, unit)
        self.assertEqual(ctx['fed'], conn.feeds[0][1])
        line = next(msg for lvl, msg in afc.logger.lines if 'stopped answering' in msg)
        polled = float(re.search(r'answering (\d+)mm', line).group(1))
        self.assertGreaterEqual(polled, 640.0)
        self.assertLess(polled, conn.feeds[0][1])
        self.assertEqual(afc.lanes['lane1'].color, BARE_LANE['color'])

    def test_a_scan_that_never_ran_leaves_an_unknown_spool(self):
        m, unit, afc, conn, chips = self.bare()
        m._busy.add((unit.name, 0))
        self.insert(m, afc, unit)
        self.assertUnknown(afc.lanes['lane1'])
        self.assertTrue(any('could not be read, the reader is busy' in msg
                            for _lvl, msg in afc.logger.lines), afc.logger.lines)

    def test_a_spool_pulled_back_out_clears_nothing(self):
        m, unit, afc, conn, chips = self.bare()
        unit.empty_slots = {0}
        self.insert(m, afc, unit)
        self.assertStale(afc.lanes['lane1'])

    def test_a_parked_read_that_saw_nothing_leaves_an_unknown_spool(self):
        """A mid-print insert: no staging feed ever happens, so the read usually
        misses. The user has to correct the lane, so it must not look right."""
        m, unit, afc, conn, chips = self.bare()
        lane = afc.lanes['lane1']
        lane._afc_tag_watch = self.watch
        m._handle_post_insert(lane)
        m.reactor.callbacks[0](0.)
        self.assertUnknown(lane)

    def test_remember_spool_keeps_the_lanes_data(self):
        """The user has asked AFC to keep this lane's spool across inserts, so
        clearing would override their own switch. This is also why step 8h adds
        no option of its own (PLAN §27.3)."""
        m, unit, afc, conn, chips = self.bare()
        lane = afc.lanes['lane1']
        lane.remember_spool = True
        self.insert(m, afc, unit)
        self.assertStale(lane)
        self.assertEqual(afc.spool.cleared, [])
        self.assertTrue(any('no tag found' in msg and 'keeps its spool' in msg
                            for lvl, msg in afc.logger.lines if lvl == 'info'),
                        afc.logger.lines)

    def test_a_tag_that_does_read_clears_nothing_and_keeps_its_watch(self):
        m, unit, afc, conn, chips = build(spools={NTAG: 7}, stage=True,
                                          pending=(8.0, Tag(NTAG)))
        lane = stale(afc.lanes['lane1'])
        self.insert(m, afc, unit)
        self.assertEqual(lane.spool_id, 7)
        self.assertEqual(lane.color, STALE_LANE['color'])
        self.assertIs(lane._afc_tag_watch, self.watch)
        self.assertEqual(afc.spool.cleared, [])
        self.assertEqual(unit._slot_inventory[0]['uid'], NTAG)

    def test_one_inserts_verdict_cannot_clear_the_next_insert(self):
        """The verdict is per-insert. The next spool's tag reads, so it keeps its
        record: the post_insert re-check must answer to this insert's scan, not
        the last one's."""
        m, unit, afc, conn, chips = self.bare(spools={NTAG: 7})
        lane = afc.lanes['lane1']
        self.probe(m, afc, unit)                                   # bare, cleared, no post_insert
        stale(lane)                                                # a new spool, with a record
        chips[0].tags.append(Tag(NTAG))
        self.insert(m, afc, unit)
        for field, value in dict(STALE_LANE, spool_id=7).items():
            self.assertEqual(getattr(lane, field), value, field)
        self.assertEqual(afc.spool.cleared, [('lane1', True)])      # once, for the first insert

    def test_a_bare_verdict_does_not_leak_into_a_mid_print_insert(self):
        """The same leak by the other door: a mid-print insert fires no staging
        hook at all, so nothing pops the previous verdict on its way in. It has
        to have been consumed by the insert that made it."""
        m, unit, afc, conn, chips = self.bare()
        lane = afc.lanes['lane1']
        self.insert(m, afc, unit)                                  # bare, cleared
        stale(lane)
        m._handle_post_insert(lane)                                # no probe before it
        for field, value in STALE_LANE.items():
            self.assertEqual(getattr(lane, field), value, field)


class MidPrintInsertTests(unittest.TestCase):
    """post_insert covers only the inserts the staging hook cannot reach."""

    def test_post_insert_adds_nothing_after_a_staging_read(self):
        m, unit, afc, conn, chips = build(stage=True)
        m._handle_stage_probe(afc.lanes['lane1'], ctx_for(unit))
        m._handle_post_insert(afc.lanes['lane1'])
        self.assertEqual(m.reactor.callbacks, [])

    def test_post_insert_still_runs_when_the_staging_hook_never_fired(self):
        # A mid-print insert never reaches the staging feed at all
        m, unit, afc, conn, chips = build([Tag(NTAG)], spools={NTAG: 7}, stage=True)
        m._handle_post_insert(afc.lanes['lane1'])
        self.assertEqual(len(m.reactor.callbacks), 1)
        m.reactor.callbacks[0](0.)
        self.assertEqual(afc.lanes['lane1'].spool_id, 7)

    def test_an_at_rest_miss_says_what_the_lane_has_lost(self):
        m, unit, afc, conn, chips = build(stage=True)
        m._handle_post_insert(afc.lanes['lane1'])
        m.reactor.callbacks[0](0.)
        self.assertTrue(any('no filament identity' in msg
                            for _lvl, msg in afc.logger.lines), afc.logger.lines)


class ReentrantStagingTests(unittest.TestCase):
    """A second staging hook arriving while a scan is still running.

    `_stage_scan` runs inline from the hook, but every `reactor.pause` in the
    poll and the brake yields to Klipper's reactor, so a second
    `afc_ace:stage_probe_begin` can land mid-scan. It happened on the printer:
    an eject followed by AFC's own `_sync_slot_states` re-stage (PLAN §19.9).

    AFC_ACE now claims a lane for the length of its staging, so on a printer
    the second hook is the *other* lane on the shared reader. The tests that
    re-enter with the same lane reach the same reader-keyed guard, and get the
    same answer: no read, nothing credited, nothing fed."""

    def reenter_during_brake(self, m, afc, unit, lane='lane1', again=None):
        """Fire the staging hook again from inside the running scan's brake.

        `again` is the lane the second hook names, which is `lane` itself unless
        a test says otherwise. Returns the first hook's ctx, the second hook's
        return value, and the second hook's ctx - the one AFC would read to
        decide how much more to feed."""
        real_brake = m._brake
        fired = []
        second = ctx_for(unit)

        def brake(*a, **kw):
            fired.append(m._handle_stage_probe(afc.lanes[again or lane], second))
            return real_brake(*a, **kw)

        m._brake = brake
        ctx = ctx_for(unit)
        m._handle_stage_probe(afc.lanes[lane], ctx)
        return ctx, fired, second

    def test_a_sibling_hook_landing_in_the_closing_brake_is_still_turned_away(self):
        """The reader is given up *after* the feed is closed off, not before.
        The scan that broke mid-feed brakes from its `finally`, and that brake
        waits on the slot - so it yields, and lane2's hook landing in the yield
        would otherwise find a free reader and start a scan of its own, which
        resets `_collided` and the counters before lane1's verdict reads them."""
        m, unit, afc, conn, chips = build(spools={NTAG: 7}, stage=True,
                                          pending=(8.0, Tag(NTAG)))
        original = m._poll_for_uid
        polls = []

        def once(*a, **kw):
            polls.append(1)
            if len(polls) > 1:
                raise IOError('reader fell off the bus')
            return original(*a, **kw)
        m._poll_for_uid = once
        _ctx, _fired, second = self.reenter_during_brake(m, afc, unit, again='lane2')
        # The scan died with the feed running, so the brake it hit was the one
        # in `finally` - and the hook that landed in it still found the reader
        # claimed
        self.assertTrue(any('the reader is busy with another read' in msg
                            for _lvl, msg in afc.logger.lines), afc.logger.lines)
        self.assertEqual(second['fed'], 0.0)
        self.assertFalse(second['done'])
        self.assertEqual(len(conn.feeds), 1, conn.feeds)

    def test_the_sibling_lane_on_the_shared_reader_is_told_the_reader_is_busy(self):
        """The other half of the guard: reader 0 is slots 0 and 1, so a staging
        of lane2 lands on a reader lane1's scan owns. Nothing of lane2's has
        been fed, so there is nothing to credit - it just does not get a read."""
        m, unit, afc, conn, chips = build(spools={NTAG: 7}, stage=True,
                                          pending=(8.0, Tag(NTAG)))
        _ctx, _fired, second = self.reenter_during_brake(m, afc, unit, again='lane2')
        self.assertEqual(second['fed'], 0.0)
        self.assertFalse(second['done'])
        self.assertTrue(any('the reader is busy with another read' in msg
                            for _lvl, msg in afc.logger.lines), afc.logger.lines)

    def test_the_second_scan_is_turned_away_by_the_busy_guard(self):
        m, unit, afc, conn, chips = build(spools={NTAG: 7}, stage=True,
                                          pending=(8.0, Tag(NTAG)))
        self.reenter_during_brake(m, afc, unit)
        # Proves the re-entry really landed; without this the test below could
        # pass without ever exercising the overlap
        self.assertTrue(any('the reader is busy with another read' in msg
                            for _lvl, msg in afc.logger.lines), afc.logger.lines)

    def test_a_turned_away_scan_does_not_wipe_the_running_scans_stats(self):
        m, unit, afc, conn, chips = build(spools={NTAG: 7}, stage=True,
                                          pending=(8.0, Tag(NTAG)))
        self.reenter_during_brake(m, afc, unit)
        # The read succeeded, so its line must not claim it never tried.
        # `_stat_reset` used to run before the busy guard, so the scan that was
        # turned away zeroed the live counters on its way out and the printer
        # logged `0 read attempts in 0.00s` on a read that found a tag.
        # Since PLAN §23.3 the spool and the numbers are on two lines: the one
        # console line, and the debug line AFC.log keeps either way.
        self.assertTrue(any(lvl == 'info' and 'spool 7' in msg
                            for lvl, msg in afc.logger.lines), afc.logger.lines)
        line = next(msg for _lvl, msg in afc.logger.lines if 'scan feed [' in msg)
        self.assertNotIn('0 read attempts in 0.00s', line)
        self.assertGreater(m._stat_attempts, 0)

    def test_a_turned_away_scan_does_not_cost_the_running_one_its_spool(self):
        """Turned away means not read, so it sets the lane to an unknown spool.
        The scan it ran into then reads the tag, and that is the last word."""
        m, unit, afc, conn, chips = build(spools={NTAG: 7}, stage=True,
                                          pending=(8.0, Tag(NTAG)))
        self.reenter_during_brake(m, afc, unit)
        m._handle_post_insert(afc.lanes['lane1'])
        self.assertEqual(afc.lanes['lane1'].spool_id, 7)

    def test_the_turned_away_scan_commands_no_feed_of_its_own(self):
        m, unit, afc, conn, chips = build(spools={NTAG: 7}, stage=True,
                                          pending=(8.0, Tag(NTAG)))
        _ctx, fired, _second = self.reenter_during_brake(m, afc, unit)
        # One feed and one stop for the whole insert, not two of each: a second
        # budget commanded on top of the one being braked is the damaging
        # version of this bug. Note the guard is not the only thing holding
        # this: with the guard removed the re-entrant scan's parked poll finds
        # the tag the first scan swept onto the antenna and returns before
        # `feed_filament`. So read this as a regression fence, not as proof of
        # the guard - `test_the_second_scan_is_turned_away_by_the_busy_guard`
        # is what covers the guard itself.
        self.assertEqual(len(conn.feeds), 1, conn.feeds)
        self.assertEqual(conn.stop_calls, [('sync', 0)])
        self.assertEqual(fired, [None])


class PageReadTests(unittest.TestCase):
    """READ (0x30) through _transceive: the second opinion on a UID that
    centring is judged by. Driver level, no feed, no lane."""

    def chip_with(self, tag):
        self.now = [0.]
        chip = self.chip = FakeChip([tag], clock=lambda: self.now[0])
        chip.power(True)
        self.mfrc = mod.Mfrc522(chip)
        self.mfrc.reset()
        self.mfrc.antenna_on()
        self.now[0] += mod.FIELD_GUARD_SECONDS
        return self.mfrc

    def test_a_page_read_answers_sixteen_bytes_once_the_tag_is_selected(self):
        tag = Tag(NTAG)
        mfrc = self.chip_with(tag)
        self.assertEqual(mfrc.activate(), bytes.fromhex(NTAG))
        data, why = mfrc.read_page(0)
        self.assertEqual(why, 'ok')
        self.assertEqual(len(data), mod.PAGE_READ_BYTES)
        self.assertEqual(data, tag.memory())

    def test_a_page_read_with_no_tag_selected_gets_nothing(self):
        mfrc = self.chip_with(Tag(NTAG))
        # No activate(): READ only answers a selected tag
        self.assertEqual(mfrc.read_page(0), (None, 'no answer'))

    def test_the_tags_own_crc_is_checked_and_a_bad_one_refused(self):
        """RxCRCEn is off on this chip, so nothing but this code checks the
        reply's CRC_A - exactly as select() appends the outgoing one."""
        mfrc = self.chip_with(Tag(NTAG))
        mfrc.activate()
        original = self.chip._picc

        def corrupt(f):
            reply, err = original(f)
            if f[0] == mod.PICC_READ:
                reply = reply[:-1] + bytes([reply[-1] ^ 0xFF])
            return reply, err
        self.chip._picc = corrupt
        self.assertEqual(mfrc.read_page(0), (None, 'crc'))

    def test_a_tag_with_no_read_command_is_told_apart_from_a_bad_position(self):
        """A MIFARE Classic-style clone NAKs READ. That says the tag cannot be
        probed anywhere, where a timeout says this position is bad - and the
        ACE's tags are known not to be NXP (PLAN §19.3), so the two must not be
        merged into one failure."""
        mfrc = self.chip_with(Tag(CLASSIC, supports_read=False))
        mfrc.activate()
        data, why = mfrc.read_page(0)
        self.assertIsNone(data)
        self.assertTrue(why.startswith('NAK'), why)

    def test_two_frames_that_disagree_are_not_a_clean_probe(self):
        """One good frame is not evidence of a good position: multiACE measured
        a marginal spot returning one lucky frame and then flickering."""
        mfrc = self.chip_with(Tag(NTAG, flaky=True))
        mfrc.activate()
        self.assertEqual(mfrc.probe_page(0), (None, 'two frames disagreed'))
        # ...and the single frame on its own would have passed
        self.assertEqual(mfrc.read_page(0)[1], 'ok')

    def test_a_clean_probe_costs_two_frames_not_one(self):
        mfrc = self.chip_with(Tag(NTAG))
        mfrc.activate()
        self.chip.tags[0].reads = 0
        self.assertEqual(mfrc.probe_page(0)[1], 'ok')
        # Literally two, not CENTRE_FRAMES_CLEAN: asserting against the constant
        # would move with it and prove nothing if it were turned down to one.
        self.assertEqual(self.chip.tags[0].reads, 2)


class PageUidTests(unittest.TestCase):
    """uid_from_page0: the UID as the tag's own memory states it."""

    def test_page_zero_restates_a_seven_byte_uid_and_its_check_bytes(self):
        self.assertEqual(mod.uid_from_page0(Tag(NTAG).memory(), 7), NTAG)

    def test_page_zero_restates_a_four_byte_uid(self):
        self.assertEqual(mod.uid_from_page0(Tag(CLASSIC).memory(), 4), CLASSIC)

    def test_a_flipped_byte_breaks_bcc0_and_is_refused(self):
        """The point of the check bytes: a frame that is wrong rather than
        missing is the failure centring exists to catch."""
        mem = Tag(NTAG).memory()
        self.assertIsNone(mod.uid_from_page0(bytes([mem[0] ^ 0x01]) + mem[1:], 7))

    def test_a_flipped_byte_in_the_second_half_breaks_bcc1(self):
        mem = Tag(NTAG).memory()
        self.assertIsNone(mod.uid_from_page0(mem[:4] + bytes([mem[4] ^ 0x01]) + mem[5:], 7))

    def test_a_short_frame_or_an_odd_length_says_nothing(self):
        self.assertIsNone(mod.uid_from_page0(Tag(NTAG).memory()[:8], 7))
        self.assertIsNone(mod.uid_from_page0(Tag(NTAG).memory(), 10))


class CentringTests(unittest.TestCase):
    """Round 5b: the braked stop parks the tag at the edge of the field it came
    in by (detection is field *entry*), so the position is checked by a page
    read and nudged forward until it reads properly."""

    def probe(self, m, afc, unit, lane='lane1'):
        ctx = ctx_for(unit)
        m._handle_stage_probe(afc.lanes[lane], ctx)
        return ctx

    def read_mid_feed(self, tag, **kw):
        return build(spools={NTAG: 7, CLASSIC: 9}, stage=True, pending=(8.0, tag), **kw)

    def test_a_clean_position_confirms_the_uid_and_moves_nothing(self):
        m, unit, afc, conn, chips = self.read_mid_feed(Tag(NTAG))
        self.probe(m, afc, unit)
        self.assertEqual(conn.feeds, [(0, SCAN_MM, 25.0)])      # the scan feed, no steps
        self.assertTrue(any('centre - clean' in msg and 'UID confirmed against page 0' in msg
                            for _l, msg in afc.logger.lines), afc.logger.lines)
        self.assertEqual(afc.lanes['lane1'].spool_id, 7)

    def test_a_marginal_position_steps_forward_until_page_zero_reads(self):
        """The tag selects but cannot be read: forward is the way to the middle
        of the field, because detection happened at the edge it entered by."""
        gate = {'at': None}
        tag = Tag(NTAG, readable=lambda: (gate['at'] is not None
                                          and self.fed(conn) >= gate['at'] + 15.0))
        m, unit, afc, conn, chips = self.read_mid_feed(tag)
        original = m._stop_feed_verified

        def spy(conn_, slot, lane):
            gate['at'] = self.fed(conn_)
            return original(conn_, slot, lane)
        m._stop_feed_verified = spy
        ctx = self.probe(m, afc, unit)
        steps = [f for f in conn.feeds if f[1] == mod.CENTRE_STEP_MM]
        self.assertEqual(len(steps), 2, conn.feeds)           # 15mm needs two 10mm steps
        self.assertTrue(any('centre - clean' in msg and '2 step(s), 20mm' in msg
                            for _l, msg in afc.logger.lines), afc.logger.lines)
        # Forward only: a rollback unloaded the spool on multiACE's hardware
        self.assertTrue(all(f[1] > 0 for f in conn.feeds), conn.feeds)
        self.assertEqual(afc.lanes['lane1'].spool_id, 7)
        self.assertLessEqual(ctx['fed'], STAGING_MM)

    def fed(self, conn):
        return conn.fed_total[0]

    def test_the_centring_steps_are_credited_to_the_staging_feed(self):
        """Every mm comes out of the staging budget AFC was going to feed, so it
        must be reported - under-reporting is what pushes filament past the head
        switch."""
        gate = {'at': None}
        tag = Tag(NTAG, readable=lambda: (gate['at'] is not None
                                          and self.fed(conn) >= gate['at'] + 15.0))
        m, unit, afc, conn, chips = self.read_mid_feed(tag)
        original = m._stop_feed_verified

        def spy(conn_, slot, lane):
            gate['at'] = self.fed(conn_)
            return original(conn_, slot, lane)
        m._stop_feed_verified = spy
        ctx = self.probe(m, afc, unit)
        self.assertAlmostEqual(ctx['fed'], conn.fed_total[0], delta=1.0)

    def test_a_tag_with_no_read_command_is_not_chased_with_steps(self):
        """Two of the three spools read so far have 4-byte non-NXP UIDs
        (PLAN §19.3), so this is the likely case on this hardware, not a corner.
        Stepping would cost 40mm and eight probes on every insert for nothing."""
        m, unit, afc, conn, chips = self.read_mid_feed(Tag(CLASSIC, supports_read=False))
        self.probe(m, afc, unit)
        self.assertEqual(conn.feeds, [(0, SCAN_MM, 25.0)])
        line = [msg for _l, msg in afc.logger.lines if 'centre -' in msg]
        self.assertEqual(len(line), 1, afc.logger.lines)
        self.assertIn('unsupported', line[0])
        self.assertIn('NAK', line[0])
        self.assertIn('0 step(s), 0mm', line[0])
        # The UID still stands on anticollision, as it has done for 3 of 3
        # spools cross-checked against the firmware's own record (PLAN §19.9)
        self.assertEqual(afc.lanes['lane1'].spool_id, 9)

    def test_centring_gives_up_after_the_step_cap_and_still_applies_the_uid(self):
        m, unit, afc, conn, chips = self.read_mid_feed(Tag(NTAG, readable=lambda: False))
        self.probe(m, afc, unit)
        steps = [f for f in conn.feeds if f[1] == mod.CENTRE_STEP_MM]
        self.assertEqual(len(steps), mod.CENTRE_MAX_STEPS, conn.feeds)
        self.assertTrue(any('gave up after' in msg for _l, msg in afc.logger.lines),
                        afc.logger.lines)
        self.assertEqual(afc.lanes['lane1'].spool_id, 7)

    def test_centring_never_borrows_more_than_the_staging_budget_has_left(self):
        """The steps are free only because the budget was going to be fed
        anyway. With none left they are real extra filament, so they stop.

        `stage_scan_dist=0` so the scan owns the whole staging distance: under
        the default cap the credited lot is only the scan's own 700mm and the
        50mm AFC still has to stage is headroom the steps may legitimately use.
        """
        m, unit, afc, conn, chips = self.read_mid_feed(Tag(NTAG, readable=lambda: False),
                                                       stage_scan_dist=0.0)
        conn.stop_lag = 600.0            # still moving at the cap: credit is the lot
        ctx = self.probe(m, afc, unit)
        self.assertEqual(ctx['fed'], STAGING_MM)
        self.assertEqual([f for f in conn.feeds if f[1] == mod.CENTRE_STEP_MM], [])
        self.assertTrue(any('no staging distance left' in msg
                            for _l, msg in afc.logger.lines), afc.logger.lines)

    def test_a_page_that_disagrees_with_the_anticollision_uid_is_shouted_about(self):
        """multiACE's stated reason for centring: *"even a double-read UID can
        pass with a flipped byte"*. Two clean, agreeing frames whose UID is not
        the one anticollision gave is that, and it must be loud."""
        tag = Tag(NTAG)
        # A different UID whose own check bytes are *consistent*: flipping a UID
        # byte alone breaks BCC0, and the frame would then be thrown out as
        # corrupt rather than reported as a disagreement. This is the nastier
        # case - a frame with nothing wrong with it that says something else.
        other = Tag('05A1B2C3D4E5F6').memory()
        tag.memory = lambda: other
        m, unit, afc, conn, chips = self.read_mid_feed(tag)
        self.probe(m, afc, unit)
        self.assertTrue(any('PAGE 0 DISAGREES' in msg for _l, msg in afc.logger.lines),
                        afc.logger.lines)

    def test_a_probe_that_throws_costs_the_probe_and_never_the_read(self):
        """The UID is already read by the time this runs. A verification step
        that can throw the read away is worse than no verification."""
        m, unit, afc, conn, chips = self.read_mid_feed(Tag(NTAG))
        m._probe_position = lambda *a, **k: (_ for _ in ()).throw(
            mod.ACETimeoutError('register command dropped'))
        with self.assertRaises(mod.ACETimeoutError):
            m._probe_position(None, NTAG, None)
        # _centre_on_read is what must swallow it, so restore a throwing probe
        # at the driver level instead and run the real scan
        m, unit, afc, conn, chips = self.read_mid_feed(Tag(NTAG))
        mod_probe = mod.Mfrc522.probe_page
        try:
            mod.Mfrc522.probe_page = lambda self, page, frames=2: (_ for _ in ()).throw(
                mod.ACETimeoutError("ACE2 command 'mfrc522_reg_read' timed out"))
            self.probe(m, afc, unit)
        finally:
            mod.Mfrc522.probe_page = mod_probe
        self.assertEqual(afc.lanes['lane1'].spool_id, 7)
        self.assertTrue(any('centre - error' in msg for _l, msg in afc.logger.lines),
                        afc.logger.lines)

    def test_the_page_comes_off_the_tag_that_was_read_not_the_neighbours(self):
        """Step 8k on the hardware this module actually runs on: one reader, two
        lanes, the neighbour's spool loaded and parked on the coil for the whole
        scan. The probe used to read page 0 off whoever answered, which is the
        neighbour - so a perfectly good read came back shouting that page 0
        disagreed with it (PLAN §35.1)."""
        neighbour = Tag(NTAG)
        own = Tag(CLASSIC)
        m, unit, afc, conn, chips = build([neighbour], spools={NTAG: 7, CLASSIC: 9},
                                          stage=True, pending=(8.0, own))
        afc.lanes['lane2'].spool_id = 7                    # the neighbour, loaded
        self.probe(m, afc, unit)
        self.assertEqual(afc.lanes['lane1'].spool_id, 9)   # its own tag
        # The page read went to our tag and the neighbour's memory was never
        # asked for - that frame is what the UID was checked against
        self.assertEqual(own.reads, mod.CENTRE_FRAMES_CLEAN)
        self.assertEqual(neighbour.reads, 0)
        self.assertTrue(any('centre - clean' in msg and 'UID confirmed against page 0' in msg
                            for _l, msg in afc.logger.lines), afc.logger.lines)
        self.assertFalse([msg for _l, msg in afc.logger.lines if 'DISAGREES' in msg],
                         afc.logger.lines)
        # ...and no step was chased on a verdict that belonged to another tag
        self.assertEqual(conn.feeds, [(0, SCAN_MM, 25.0)])

    def test_the_probe_costs_the_neighbour_one_wake_at_most(self):
        """The probe is the one place a WUPA is still earned: a tag the read
        left selected answers neither shout until it has moved, and stepping
        forward to find it is what centring is for. What §33 cannot afford is
        a wake per *attempt* - so the probe shouts quietly first, and whichever
        shout answers, the neighbour is halted again on the way past."""
        neighbour = Tag(NTAG)
        m, unit, afc, conn, chips = build([neighbour], spools={NTAG: 7, CLASSIC: 9},
                                          stage=True, pending=(8.0, Tag(CLASSIC)))
        afc.lanes['lane2'].spool_id = 7
        calls = []
        original = mod.Mfrc522.select_uid

        def spy(chip_self, uid, wake=False):
            calls.append(wake)
            return original(chip_self, uid, wake=wake)
        mod.Mfrc522.select_uid = spy
        try:
            self.probe(m, afc, unit)
        finally:
            mod.Mfrc522.select_uid = original
        self.assertEqual(afc.lanes['lane1'].spool_id, 9)
        # Quietly first, and the loud one only as a fallback - never on its own
        self.assertEqual(calls[0], False, calls)
        self.assertLessEqual(calls.count(True), 1, calls)
        # Every wake the neighbour got was paid back with a halt, bar the one
        # the scan ends on: it is never left awake for the next attempt.
        self.assertLessEqual(neighbour.wakes, neighbour.halts + 1)

    def test_a_parked_read_is_not_centred(self):
        """Centring is about where a *brake* leaves the tag. A parked read found
        the tag already on the antenna without turning the spool, so there is no
        field-edge argument and no staging feed to borrow a step from."""
        m, unit, afc, conn, chips = build([Tag(NTAG)], spools={NTAG: 7}, stage=True)
        self.probe(m, afc, unit)
        self.assertEqual(conn.feeds, [])
        self.assertFalse([msg for _l, msg in afc.logger.lines if 'centre -' in msg],
                         afc.logger.lines)


class ConsoleNoiseTests(unittest.TestCase):
    """Step 8e / PLAN §23: a normal insert leaves exactly one console line
    saying whether the tag was read and which spool arrived. Everything measured
    goes to debug, which AFC_logger writes to AFC.log either way - so nothing is
    lost, it just stops reaching the console."""

    def probe(self, m, afc, unit, lane='lane1'):
        ctx = ctx_for(unit)
        m._handle_stage_probe(afc.lanes[lane], ctx)
        return ctx

    @staticmethod
    def at(afc, level):
        return [msg for lvl, msg in afc.logger.lines if lvl == level]

    def read_mid_feed(self, tag, **kw):
        return build(spools={NTAG: 7, CLASSIC: 9}, stage=True, pending=(8.0, tag), **kw)

    def test_a_scan_that_raises_puts_one_line_on_the_console_not_a_traceback(self):
        """The printer, 2026-12-22 09:36: the reader exhausted its register
        timeout recoveries, the exception reached `_handle_stage_probe`, and
        **34 lines of Python traceback** went to the operator's screen. The
        console gets the cause in one line; the stack goes to debug, which
        AFC.log keeps either way. What it costs is a tag read and nothing else -
        the credit is settled in `_stage_scan`'s `finally` before this runs."""
        m, unit, afc, conn, chips = build(stage=True)
        m._stage_scan = lambda *a, **kw: (_ for _ in ()).throw(
            mod.ACETimeoutError("ACE2 command 'mfrc522_reg_write' timed out after 0.8s"))
        self.probe(m, afc, unit)
        # A warning, not an error: the insert carries on and nothing is damaged
        self.assertEqual(self.at(afc, 'error'), [], afc.logger.lines)
        warnings = self.at(afc, 'warning')
        self.assertEqual(len(warnings), 1, afc.logger.lines)
        self.assertEqual(warnings[0].count('\n'), 0, warnings[0])
        self.assertIn('letting AFC finish the insert', warnings[0])
        self.assertIn('timed out after 0.8s', warnings[0])     # the cause, not just "failed"
        self.assertNotIn('Traceback', warnings[0])
        # ...and the stack is still recorded, just not on the console
        self.assertTrue(any('Traceback' in msg for msg in self.at(afc, 'debug')),
                        afc.logger.lines)

    def test_a_clean_staged_read_leaves_exactly_one_console_line(self):
        m, unit, afc, conn, chips = self.read_mid_feed(Tag(NTAG))
        self.probe(m, afc, unit)
        info = self.at(afc, 'info')
        self.assertEqual(len(info), 1, afc.logger.lines)
        self.assertEqual(info[0], 'ACE UID: lane1: tag %s = spool 7' % NTAG)
        # No warnings and no errors on the happy path either
        self.assertEqual(self.at(afc, 'warning'), [], afc.logger.lines)
        self.assertEqual(self.at(afc, 'error'), [], afc.logger.lines)

    def test_the_numbers_are_still_recorded_just_at_debug(self):
        """§15.2's table of insert scans is assembled out of these, so they must
        survive the demotion - AFC.log keeps debug lines whatever `[AFC] debug`
        is set to."""
        m, unit, afc, conn, chips = self.read_mid_feed(Tag(NTAG))
        self.probe(m, afc, unit)
        debug = self.at(afc, 'debug')
        numbers = [msg for msg in debug if 'scan feed [' in msg]
        self.assertEqual(len(numbers), 1, afc.logger.lines)
        self.assertIn('read attempts', numbers[0])
        self.assertIn('register timeouts', numbers[0])
        self.assertIn('VersionReg', numbers[0])
        self.assertTrue(any('brake - stop' in msg for msg in debug), afc.logger.lines)
        self.assertTrue(any('centre - clean' in msg for msg in debug), afc.logger.lines)

    def test_a_centring_step_puts_the_centre_line_back_on_the_console(self):
        """Steps mean filament actually moved, which is not boring."""
        gate = {'at': None}
        tag = Tag(NTAG, readable=lambda: (gate['at'] is not None
                                          and conn.fed_total[0] >= gate['at'] + 15.0))
        m, unit, afc, conn, chips = self.read_mid_feed(tag)
        original = m._stop_feed_verified

        def spy(conn_, slot, lane):
            gate['at'] = conn_.fed_total[0]
            return original(conn_, slot, lane)
        m._stop_feed_verified = spy
        self.probe(m, afc, unit)
        self.assertTrue(any('centre - clean' in msg and '2 step(s)' in msg
                            for msg in self.at(afc, 'info')), afc.logger.lines)

    def test_putting_the_neighbours_parked_tag_aside_is_not_console_news(self):
        """Step 8i's new line. The insert still leaves one `info` line - its
        verdict - and the reason the sweep ran goes to AFC.log (PLAN §30.6)."""
        m, unit, afc, conn, chips = build([Tag(NTAG)], spools={NTAG: 7, CLASSIC: 9},
                                          stage=True, pending=(8.0, Tag(CLASSIC)))
        afc.lanes['lane2'].spool_id = 7
        self.probe(m, afc, unit)
        self.assertEqual(self.at(afc, 'info'),
                         ['ACE UID: lane1: tag %s = spool 9' % CLASSIC], afc.logger.lines)
        self.assertTrue(any("the parked poll answered with lane2's tag" in msg
                            for msg in self.at(afc, 'debug')), afc.logger.lines)

    def test_a_verdict_other_than_clean_stays_on_the_console(self):
        m, unit, afc, conn, chips = self.read_mid_feed(Tag(CLASSIC, supports_read=False))
        self.probe(m, afc, unit)
        self.assertTrue(any('centre - unsupported' in msg for msg in self.at(afc, 'info')),
                        afc.logger.lines)

    def test_a_page_that_disagrees_is_never_demoted(self):
        """Clean verdict, no steps - the boring shape - but the tag's own memory
        contradicts the UID being applied. Must not be quietened."""
        tag = Tag(NTAG)
        other = Tag('05A1B2C3D4E5F6').memory()
        tag.memory = lambda: other
        m, unit, afc, conn, chips = self.read_mid_feed(tag)
        self.probe(m, afc, unit)
        self.assertTrue(any('PAGE 0 DISAGREES' in msg for msg in self.at(afc, 'info')),
                        afc.logger.lines)

    def test_a_bare_lane_still_says_what_happened_and_how_far_it_looked(self):
        m, unit, afc, conn, chips = build(stage=True)
        self.probe(m, afc, unit)
        bare = [msg for level in ('info', 'warning', 'error') for msg in self.at(afc, level)]
        self.assertEqual(len(bare), 1, afc.logger.lines)
        self.assertIn(f'no tag found in {SCAN_MM:.0f}mm of scanning', bare[0])
        self.assertIn('lane set to an unknown spool', bare[0])
        # The stat block moved off it, but not out of the log
        self.assertNotIn('read attempts', bare[0])
        self.assertTrue(any('scan feed [' in msg for msg in self.at(afc, 'debug')),
                        afc.logger.lines)

    def test_a_brake_that_did_not_go_to_plan_stays_on_the_console(self):
        """Only the healthy shape is quietened. A settle that hit the cap is the
        scan feed possibly still running, and the operator should see the
        numbers, not just the warning."""
        m, unit, afc, conn, chips = self.read_mid_feed(Tag(NTAG))
        conn.stop_lag = 600.0            # still moving at the settle cap
        self.probe(m, afc, unit)
        self.assertTrue(any('credit is the whole' in msg for msg in self.at(afc, 'warning')),
                        afc.logger.lines)
        self.assertTrue(any('brake - stop' in msg for msg in self.at(afc, 'info')),
                        afc.logger.lines)

    def test_a_settle_that_hit_the_cap_is_not_quietened_on_its_own(self):
        """Separate from the test above, which is non-quiet by its 300mm slip
        anyway. Here the slot looks still but the settle never confirmed it -
        the one signal is `capped`, and it must be enough by itself."""
        m, unit, afc, conn, chips = self.read_mid_feed(Tag(NTAG))
        real = m._wait_motion_settled

        def capped(unit_, slot, expect_start=False):
            out = real(unit_, slot, expect_start=expect_start)
            if not expect_start:
                out.update(moved=0.0, capped=True, settled=False)
            return out
        m._wait_motion_settled = capped
        self.probe(m, afc, unit)
        self.assertTrue(any('brake - stop' in msg for msg in self.at(afc, 'info')),
                        afc.logger.lines)

    def test_a_counter_that_reset_under_the_scan_is_not_quietened(self):
        """PLAN §22.6 Finding D: a negative delta used to pass every test
        _credit_after_brake made, so it warned about nothing. §25.8 rule 3 now
        credits the budget for it, and the brake line stays on the console on
        its own account - the numbers are the evidence, not just the warning."""
        m, unit, afc, conn, chips = self.read_mid_feed(Tag(NTAG))
        real = m._wait_motion_settled

        def reset_under_us(unit_, slot, expect_start=False):
            out = real(unit_, slot, expect_start=expect_start)
            if not expect_start:          # the brake's own settle, not a step's
                out['moved'] = -353.0
            return out
        m._wait_motion_settled = reset_under_us
        self.probe(m, afc, unit)
        self.assertTrue(any('brake - stop' in msg and '-353mm' in msg
                            for msg in self.at(afc, 'info')), afc.logger.lines)

    def test_a_missing_fed_length_is_still_a_warning(self):
        m, unit, afc, conn, chips = self.read_mid_feed(Tag(NTAG))
        # _feed_info, not _feed_length: both the brake's at-rest reading and
        # _feed_length come through it, so stubbing only the wrapper leaves the
        # brake with a perfectly good counter and nothing falls back.
        m._feed_info = lambda unit, slot: None
        self.probe(m, afc, unit)
        self.assertTrue(any('over-states' in msg for msg in self.at(afc, 'warning')),
                        afc.logger.lines)


class RememberedUidTests(unittest.TestCase):
    """PLAN §37: the UID last read on each slot, kept between restarts.

    The shared-reader guard excludes the UID last read on the other slot of the
    pair, and held in RAM that guard was blind for the first read after every
    Klipper restart - the first of the three conditions that let two inserts
    apply each other's spools (PLAN §36.2). It is a cache and not proof: it says
    nothing about a tag nothing has read yet, and §36.6 row 1's sweep
    corroboration is still what a parked read needs before it is applied.
    """

    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.dir.cleanup)
        self.var = os.path.join(self.dir.name, 'AFC.var')
        self.path = self.var + mod.UID_STATE_SUFFIX

    def saved(self):
        with open(self.path) as f:
            return json.load(f)

    def restart(self, m):
        """A fresh module on the same printer and var file: `_slot_uid` starts
        empty and whatever is on disk is read back, which is exactly what the
        two 8k deploy restarts did at 06:49 and 06:51 (PLAN §36.2)."""
        after = mod.AFC_ACE2_uid(Config(m.printer))
        after._handle_ready()
        return after

    def test_a_read_is_remembered_on_disk(self):
        m, unit, afc, conn, chips = build([Tag(NTAG)], spools={NTAG: 7}, varfile=self.var)
        m.read_and_apply(afc.lanes['lane1'], 0, True, 'callback')
        self.assertEqual(self.saved(), {'slot_uid': {'ACE_1': {'0': NTAG}}})
        # Written through a temp file and renamed, so nothing is left behind and
        # a crash mid-write leaves the previous file rather than half of this one
        self.assertEqual(os.listdir(self.dir.name), ['AFC.var' + mod.UID_STATE_SUFFIX])

    def test_the_remembered_uid_guards_the_first_read_after_a_restart(self):
        m, unit, afc, conn, chips = build([Tag(NTAG)], spools={NTAG: 7}, varfile=self.var)
        m.read_and_apply(afc.lanes['lane1'], 0, True, 'callback')   # lane1's tag, on record
        # Neither of the other two guards can help here: AFC no longer has the
        # spool on the lane, and Spoolman cannot name the tag either
        afc.lanes['lane1'].spool_id = None
        afc.moonraker.spools = {}
        after = self.restart(m)
        msg = after.read_and_apply(afc.lanes['lane2'], 0, True, 'callback')
        self.assertIsNone(afc.lanes['lane2'].spool_id)
        self.assertIn("only lane1's tag answered", msg)

    def test_without_the_remembered_uid_the_same_read_takes_the_neighbours_tag(self):
        """The control for the test above, and the state PLAN §36.2 recorded:
        restart, nothing on record, and the neighbour's spool lying flat on the
        shared coil is the first thing that answers."""
        m, unit, afc, conn, chips = build([Tag(NTAG)], spools={NTAG: 7}, varfile=self.var)
        m.read_and_apply(afc.lanes['lane1'], 0, True, 'callback')
        afc.lanes['lane1'].spool_id = None
        os.remove(self.path)
        after = self.restart(m)
        after.read_and_apply(afc.lanes['lane2'], 0, True, 'callback')
        self.assertEqual(afc.lanes['lane2'].spool_id, 7)    # the neighbour's spool, on lane2

    def test_an_ejected_neighbour_still_bypasses_the_remembered_uid(self):
        """**Known limitation, asserted so it is not taken for fixed.**
        `_sibling_uid` returns nothing while the neighbour lane is not
        `prep_state`, so a remembered UID is never consulted after an eject -
        and an eject unwinds filament past the prep sensor while the spool and
        its tag stay exactly where they were in the bay (PLAN §36.2, §36.5).
        Closing this is §36.6 row 3 - ask the unit whether the sibling *bay* is
        empty, `_slot_reports_empty(slot ^ 1)` - and that work should rewrite
        this test."""
        m, unit, afc, conn, chips = build([Tag(NTAG)], spools={NTAG: 7}, varfile=self.var)
        m.read_and_apply(afc.lanes['lane1'], 0, True, 'callback')
        afc.lanes['lane1'].spool_id = None
        afc.lanes['lane1'].prep_state = False
        after = self.restart(m)
        self.assertEqual(after._slot_uid[(unit.name, 0)], NTAG)      # on record
        after.read_and_apply(afc.lanes['lane2'], 0, True, 'callback')
        self.assertEqual(afc.lanes['lane2'].spool_id, 7)             # and not consulted

    def test_a_cleared_lane_forgets_its_remembered_uid(self):
        """A slot the scan found no tag on must not go on excluding the UID it
        used to hold, in this boot or any later one."""
        m, unit, afc, conn, chips = build([Tag(NTAG)], spools={NTAG: 7}, varfile=self.var)
        m.read_and_apply(afc.lanes['lane1'], 0, True, 'callback')
        m._clear_bare_lane(afc.lanes['lane1'], unit, 0)
        self.assertEqual(self.saved(), {'slot_uid': {}})
        self.assertEqual(self.restart(m)._slot_uid, {})

    def test_a_corrupt_file_does_not_stop_startup(self):
        m, unit, afc, conn, chips = build([Tag(NTAG)], spools={NTAG: 7}, varfile=self.var)
        with open(self.path, 'w') as f:
            f.write('{"slot_uid": [tru')
        after = self.restart(m)
        self.assertEqual(after._slot_uid, {})
        self.assertTrue(any('could not be read' in line for level, line in afc.logger.lines
                            if level == 'warning'), afc.logger.lines)
        # What is lost is one exclusion, not the read
        after.read_and_apply(afc.lanes['lane1'], 0, True, 'callback')
        self.assertEqual(afc.lanes['lane1'].spool_id, 7)

    def test_hand_edited_junk_entries_are_ignored(self):
        """The file is editable by hand, so entries are validated rather than
        trusted - a bad slot number would otherwise sit in `_slot_uid` for the
        whole boot."""
        with open(self.path, 'w') as f:
            json.dump({'slot_uid': {'ACE_1': {'0': '04:a1:b2:c3:d4:e5:f6',
                                              'two': 'AABBCC', '1': ''},
                                    'ACE_2': 'not an object'}}, f)
        m, unit, afc, conn, chips = build(varfile=self.var)
        self.assertEqual(m._slot_uid, {('ACE_1', 0): NTAG})

    def test_a_write_that_fails_does_not_break_the_read(self):
        m, unit, afc, conn, chips = build([Tag(NTAG)], spools={NTAG: 7},
                                          varfile=os.path.join(self.dir.name, 'gone', 'AFC.var'))
        msg = m.read_and_apply(afc.lanes['lane1'], 0, True, 'callback')
        self.assertEqual(afc.lanes['lane1'].spool_id, 7)
        self.assertIn('spool 7', msg)
        self.assertTrue(any('could not be saved' in line for level, line in afc.logger.lines
                            if level == 'error'), afc.logger.lines)

    def test_re_reading_the_same_tag_does_not_rewrite_the_file(self):
        m, unit, afc, conn, chips = build([Tag(NTAG)], spools={NTAG: 7}, varfile=self.var)
        writes = []
        inner = m._save_slot_uids
        m._save_slot_uids = lambda: (writes.append(1), inner())[1]
        m.read_and_apply(afc.lanes['lane1'], 0, True, 'callback')
        m.read_and_apply(afc.lanes['lane1'], 0, True, 'callback')
        self.assertEqual(len(writes), 1)

    def test_without_a_var_file_nothing_is_written(self):
        """Every other test in this suite, and a printer whose AFC names no var
        file: the guard behaves as it did before this file existed."""
        m, unit, afc, conn, chips = build([Tag(NTAG)], spools={NTAG: 7})
        m.read_and_apply(afc.lanes['lane1'], 0, True, 'callback')
        self.assertEqual(m._slot_uid[(unit.name, 0)], NTAG)
        # No path at all, rather than one built out of a missing VarFile - which
        # would write `None.ace2_uid` into whatever the working directory is
        self.assertIsNone(m._state_path())
        self.assertEqual(os.listdir(self.dir.name), [])


# ---------------------------------------------------------------------------
# Where the filament really is
#
# The tests above ask what the module *says*. These ask where the filament
# *is*: the fake ACE below moves a tip, can go wrong in every way a device
# command can (did not happen, happened and reported wrong, happened late or
# partly, happened next to something else), and AFC's own staging code, loaded
# out of AFC_ACE.py, feeds the remainder on top of the module's credit.
# ---------------------------------------------------------------------------

_ACE_PATH = _PATH.with_name('AFC_ACE.py')
_ACE2_PATH = _PATH.with_name('AFC_ACE2.py')

#: lane1 on the printer: 330 + 60 + 515 - 50 is staged, 300 of creep may follow,
#: and the head switch sits 935mm from the point the ACE's gears grip at.
LANE1_BOWDEN = 515.0
LANE1_STAGING = 855.0
SWITCH_MM = 935.0
#: Staging plus the whole creep: as far as a lane whose switch is dead may go.
TRAVEL_CAP_MM = 1155.0
#: What an eject winds back: from the head's side, and from the park point.
EJECT_FULL_MM = 1240.0
EJECT_PARKED_MM = 535.0
#: Rounding only. A credit may not be short by more than this.
CREDIT_SLACK_MM = 1.0
#: How far past the switch a feed that is stopped *by* the switch may coast.
SWITCH_COAST_MM = 20.0

#: The record the printer's firmware serves for a slot whatever spool is in it
#: (logs-20261221, 03:11:58).
FIRMWARE_RECORD = {'index': 0, 'version': 101, 'sku': 'AHPLDB-107', 'type': 'PLA', 'brand': '',
                   'color': [0, 53, 148], 'rfid': 2, 'diameter': 1.75,
                   'extruder_temp': {'min': 190, 'max': 230},
                   'hotbed_temp': {'min': 50, 'max': 60}}


class TaskReactor(Reactor):
    """A reactor for more than one task. Klipper's are greenlets; here each is a
    thread, but they hand over only inside `pause`, and always to the one that
    wakes first, so one runs at a time and every run goes the same way."""

    def __init__(self):
        super().__init__()
        self._waiting = []                  # [when it wakes, order, its turn]
        self._order = itertools.count()
        self.running = 0
        self.failures = []

    def _queue(self, wake):
        entry = [wake, next(self._order), threading.Event()]
        self._waiting.append(entry)
        return entry

    def spawn(self, delay, fn):
        entry = self._queue(self.now + delay)
        self.running += 1

        def body():
            entry[2].wait()
            try:
                fn()
            except BaseException as e:
                self.failures.append(e)
            self.running -= 1
            self._advance(self.NEVER, None)
        threading.Thread(target=body, daemon=True).start()

    def pause(self, until):
        return self._advance(until, self._queue)

    def _advance(self, until, queue):
        while True:
            task = min((t for t in self._waiting if t[0] <= until), default=None,
                       key=lambda t: t[:2])
            limit = until if task is None else task[0]
            timer = min((t for t in self.timers if t[0] <= limit), key=lambda t: t[0],
                        default=None)
            if timer is not None:
                self.now = max(self.now, timer[0])
                timer[0] = self.NEVER
                wake = timer[1](self.now)
                if timer[0] == self.NEVER:
                    timer[0] = wake
            elif task is None:
                self.now = max(self.now, until)
                return self.now
            else:
                mine = queue(until) if queue else None
                self._waiting.remove(task)
                self.now = max(self.now, task[0])
                task[2].set()
                if mine is None:
                    return self.now
                mine[2].wait()
                return self.now


class AfcUnitBase(afcACE2):
    """What AFC_ACE's methods expect to inherit or find on the unit."""
    insert_events = 0

    def on_filament_insert(self, lane, gcmd=None):
        self.insert_events += 1

    def _lanes_flagged(self, kind):
        return self.flags.setdefault(kind, set())

    def _set_lane_flag(self, kind, name, on):
        (self._lanes_flagged(kind).add if on else self._lanes_flagged(kind).discard)(name)

    def _parked_near_switch(self):
        return self._lanes_flagged('parked_near_switch')

    def _set_parked_near_switch(self, name, on):
        self._set_lane_flag('parked_near_switch', name, on)

    def _is_virtual_hub(self, lane):
        return True

    def _clear_slot_inventory(self, slot):
        self._slot_inventory[slot] = {}

    def _dispatch_load_runout(self, lane, eventtime, load_state, gcmd=None):
        """AFC_lane.handle_load_runout, as far as the ACE's part of it goes."""
        if not load_state:
            self.on_filament_remove(lane, gcmd=gcmd)
            return
        lane.status = 'Loaded'
        if not lane._load_suppressed:
            self.on_filament_insert(lane, gcmd=gcmd)
        lane._load_suppressed = False

    def lane_illuminate_spool(self, lane):
        pass

    def _get_slot(self, name):
        return self._slot_map[name]

    def _set_hub_state(self, lane, state):
        pass

    def _set_toolhead_staged(self, name, reached):
        self.staged[name] = reached

    def _toolhead_staged(self):
        return {name for name, reached in self.staged.items() if reached}


def _load_staging_ace():
    """AFC's own staging and insert code on the fake unit, so the remainder,
    the creep and the wind-back are the real ones. Mirrors
    test_AFC_ACE_stage_claim.py, which cannot import AFC_ACE.py either."""
    wanted = {'_claim_staging', '_operation', '_stage_to_toolhead', '_feed_to_hub_probing',
              '_feed_until_sensor', 'prep_post_load', '_wait_for_ace_ready',
              '_slot_reports_empty', '_wait_for_feed_complete', '_slot_is_moving',
              '_record_move_errors', '_slot_in_error', '_note_move_error',
              '_stop_feed_at_sensor', 'on_filament_insert', '_watch_slot_tag',
              '_defer_factory_rfid', '_read_slot_tag', '_refresh_slot_inventory',
              '_store_slot_rfid', '_shared_rfid_ambiguous', '_sync_slot_loaded_state',
              '_head_switch_now', '_feed_to_switch', '_feed_until_switch', '_stop_until_idle',
              '_feed_counters', '_feed_not_sent', '_log_switch_readings',
              'eject_lane', '_eject_lane_checked', '_eject_lane_inner', 'lane_move',
              '_get_eject_length', '_get_unload_length', 'prepare_unload', 'finish_unload',
              '_ace_load_sequence', '_ace_load_inner', 'calibrate_bowden', 'calibrate_lane',
              'calibrate_td1',
              'capture_td1_data', 'prep_capture_td1', 'cmd_AFC_ACE_FEED_TEST',
              'cmd_AFC_ACE_FEED_ASSIST', 'on_filament_remove', '_unload_lane_with_empty_slot',
              '_sync_slot_states', 'cmd_AFC_ACE_CALIBRATE_HUB_EJECT',
              # NEW
              '_staging_cancelled', '_end_if_cancelled', '_wait_to_stage', '_release_staging',
              '_clear_the_way', '_moves_refused', '_eject_lane_now'}
    constants = {'FEED_SPEED_CEILING', 'SENSOR_POLL_S', 'STOP_CONFIRM_TRIES', 'MODE_DIRECT',
                 'SWITCH_STOP_REPEAT_S', 'STOP_IDLE_LIMIT_S', 'FEED_SHORT_MM',
                 'FEED_NO_START_S', 'SWITCH_LOG_TAIL_S', 'STALE_LOADED_EMPTY_S',
                 # NEW
                 'STAGING_END_LIMIT_S', 'STAGING_WAIT_LIMIT_S',
                 'TAG_NOZZLE_RANGE', 'TAG_BED_RANGE', '_BRAND_SKUS'}
    functions = {'rgb_array_to_hex', 'tag_brand', '_tag_temp', 'apply_filament_defaults'}
    tree = ast.parse(_ACE_PATH.read_text(encoding='utf-8'))
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'afcACE')
    ace2 = next(n for n in ast.parse(_ACE2_PATH.read_text(encoding='utf-8')).body
                if isinstance(n, ast.ClassDef) and n.name == 'afcACE2')
    settings = {'TAG_WATCH_S', 'TAG_WATCH_INTERVAL_S', 'RESCAN_RECOGNIZE_S',
                '_uses_firmware_rfid'}

    def assigns(body, names):
        return [n for n in body if isinstance(n, ast.Assign)
                and isinstance(n.targets[0], ast.Name) and n.targets[0].id in names]
    methods = [n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name in wanted]
    # The ACE 2's own answer to which slot shares the reader, not the base's None
    methods += [n for n in ace2.body
                if isinstance(n, ast.FunctionDef) and n.name == '_reader_sibling_slot']
    top = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name in functions]
    top += [n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'StagingEnded']
    const = assigns(tree.body, constants)
    assert len(methods) == len(wanted) + 1, 'method set changed in AFC_ACE.py'
    assert len(top) == len(functions) + 1, 'tag helpers changed in AFC_ACE.py'
    assert len(const) == len(constants), 'constants changed in AFC_ACE.py'
    unit = ast.ClassDef(name='StagingAce', bases=[ast.Name(id='AfcUnitBase', ctx=ast.Load())],
                        keywords=[], body=assigns(cls.body, settings) + methods,
                        decorator_list=[], type_params=[])
    future = ast.ImportFrom(module='__future__', names=[ast.alias(name='annotations')], level=0)
    module = ast.Module(body=[future] + const + top + [unit], type_ignores=[])
    namespace = {'AfcUnitBase': AfcUnitBase, 'contextlib': contextlib, 're': re,
                 'traceback': traceback, 'AFCLaneState': types.SimpleNamespace(
                     NONE='None', LOADED='Loaded', TOOLED='Tooled'),
                 'AFCprompt': lambda *a: types.SimpleNamespace(
                     create_custom_p=lambda *a: None)}
    exec(compile(ast.fix_missing_locations(module), str(_ACE_PATH), 'exec'), namespace)
    return namespace['StagingAce']


StagingAce = _load_staging_ace()


class WriteFailed(Exception):
    """AFC_ACE2.send_command's `ACE2 write failed`: it raises after the frame
    may already have left, so it says nothing about whether the ACE acted."""


class Move:
    def __init__(self, sign, length, speed, start):
        self.sign, self.length, self.speed, self.start = sign, length, speed, start

    def done(self, now):
        return min(max(now - self.start, 0.) * self.speed, self.length)

    def running(self, now):
        return self.start <= now < self.start + self.length / self.speed


class MotionConn(Conn):
    """An ACE that moves filament, and can fail to in each way a command can.

    `position(slot)` is the true tip, in mm past the gears' grip point, and
    `peak[slot]` the furthest it has been. Nothing the module reads comes from
    either; a test compares the module's account against them.

    `feed_faults[n]` is what the nth feed command (from 1) does:
      'dead'          acked, never moves, and the counter keeps the last move's
      'refused'       code != 0, never moves
      'lost_command'  never arrives: no motion, no reply
      'lost_reply'    moves, but the caller waits out its whole timeout
      'write_failed'  moves, but the write raises
      ('late', s)     moves s seconds after the ack
      ('partial', mm) stops by itself after mm
    `stop_faults` is the same for the next stops, in order: 'refused',
    'lost_command' or 'lost_reply'. None in either means nothing goes wrong.
    """
    #: AFC_ACE.REQUEST_TIMEOUT and the length/speed + 10 of feed_filament
    REQUEST_TIMEOUT = 5.0

    def __init__(self, chips, reactor):
        super().__init__(chips)
        self.reactor = reactor
        self.clock = reactor.monotonic
        self.advance = self._wait
        self.start = [0.] * 4               # tip before the slot's current move
        self.peak = [0.] * 4
        self.moves = {}
        self.unwinds = []
        self.order = []                     # feeds and unwinds, as they were sent
        self.feed_faults = {}
        self.stop_faults = []
        self.stuck_busy = False
        self.no_counter = False
        # No status or counter reply arrives before this time
        self.mute_until = 0.
        # 1-based get_feed_info replies to lose, counted from the last stop the
        # unit acted on (nothing is lost before it)
        self.lose_info_after_stop = set()
        self._infos = None
        # (seconds, fn): run fn that long after the first stop the unit acts on
        self.after_stop = None
        self.after_idle = None              # the same, from the first feed's own end
        self._events = []
        self._at = None
        self.records = [dict(FIRMWARE_RECORD, index=i, sku='', rfid=0) for i in range(4)]

    def _wait(self, seconds):
        self.reactor.pause(self.reactor.monotonic() + seconds)

    def _now(self):
        """The clock, or the moment of the scheduled event being run."""
        return self.clock() if self._at is None else self._at

    def _sync(self):
        """Run what was due by now, each at its own time rather than at the
        end of whatever pause it fell inside."""
        while self._at is None and self._events and self._events[0][0] <= self.clock():
            self._at, fn = self._events.pop(0)
            try:
                fn()
            finally:
                self._at = None

    def _schedule(self, delay, fn, start=None):
        self._events.append(((self._now() if start is None else start) + delay, fn))
        self._events.sort(key=lambda e: e[0])

    def position(self, slot=0):
        self._sync()
        move = self.moves.get(slot)
        tip = self.start[slot] + (move.sign * move.done(self._now()) if move else 0.)
        self.peak[slot] = max(self.peak[slot], tip)
        return tip

    def place(self, slot, tip):
        """Start a slot with its tip already that far in."""
        self.start[slot] = self.peak[slot] = tip

    def busy(self):
        self._sync()
        return self.stuck_busy or any(m.running(self._now()) for m in self.moves.values())

    def _begin(self, slot, sign, length, speed, delay=0.):
        self.start[slot] = self.position(slot)
        self.moves[slot] = Move(sign, float(length), float(speed), self._now() + delay)

    def move(self, slot, sign, length, speed):
        """Somebody else's move: an eject's rollback, a second staging's feed.
        The unit takes it only when idle, like any other."""
        assert not self.busy(), 'the ACE refuses a move while it is busy'
        self._begin(slot, sign, length, speed)

    def feed_filament(self, slot, length, speed, timeout=None):
        self.feeds.append((slot, length, speed))
        self.order.append(('feed', slot, length))
        fault = self.feed_faults.get(len(self.feeds))
        kind, value = fault if isinstance(fault, tuple) else (fault, 0.)
        if timeout is None:
            timeout = max(self.REQUEST_TIMEOUT, length / max(speed, 1) + 10)
        if kind == 'refused' or (self.busy() and kind != 'lost_command'):
            raise Rejected("ACE2 command 'feed_filament' failed: code=2, msg=error_2")
        if kind not in ('dead', 'lost_command'):
            self._begin(slot, 1, value if kind == 'partial' else length, speed,
                        value if kind == 'late' else 0.)
            if self.after_idle is not None:
                delay, fn = self.after_idle
                self.after_idle = None
                self._schedule(delay, fn, self._now() + length / speed)
        if kind in ('lost_reply', 'lost_command'):
            self._wait(timeout)
            raise mod.ACETimeoutError(f"ACE2 command 'feed_filament' timed out after {timeout}s")
        if kind == 'write_failed':
            raise WriteFailed('ACE2 write failed: device reports readiness to read')
        return {}

    def unwind_filament(self, slot, length, speed, mode='normal'):
        if self.busy():
            raise Rejected("ACE2 command 'unwind_filament' failed: code=2, msg=error_2")
        self.unwinds.append((slot, length, speed))
        self.order.append(('unwind', slot, length))
        self._begin(slot, -1, length, speed)
        return {}

    def _brake(self, slot):
        """The unit acts on a stop: the move ends `stop_lag` seconds from now."""
        self._sync()
        move = self.moves.get(slot)
        if move is not None and move.running(self._now()):
            move.length = min(move.length, move.done(self._now() + self.stop_lag))
        self._infos = 0
        if self.after_stop is not None:
            delay, fn = self.after_stop
            self.after_stop = None
            self._schedule(delay, fn)

    def stop_feed_filament(self, slot):
        self.stop_calls.append(('async', slot))
        self.stopped.append(slot)
        self._brake(slot)

    def counter(self, slot):
        """`length`: this move's distance, whichever way it went, held until
        the next move starts."""
        self._sync()
        move = self.moves.get(slot)
        if move is None or self._now() < move.start:
            return self._last_move[slot]
        self._last_move[slot] = move.done(self._now())
        return self._last_move[slot]

    def _decoder(self, slot):
        """The encoder: signed, and a little under `length`."""
        length = self.counter(slot)
        move = self.moves.get(slot)
        raw = int(round(length * 0.93)) * (move.sign if move else 1)
        return raw + (1 << 64) if raw < 0 else raw

    def send_command(self, method, params=None, timeout=1.0):
        if method == 'feed_filament':
            return self.feed_filament(params['index'], params['length'], params['speed'],
                                      timeout)
        if method == 'get_feed_info':
            if self.clock() < self.mute_until:
                self._wait(timeout)
                raise mod.ACETimeoutError(f"'{method}' timed out after {timeout}s")
            if self.no_counter:
                raise Rejected("ACE2 command 'get_feed_info' failed: code=1, msg=unknown")
            if self._infos is not None:
                self._infos += 1
                if self._infos in self.lose_info_after_stop:
                    self._wait(timeout)
                    raise mod.ACETimeoutError(f"'{method}' timed out after {timeout}s")
        fault = None
        if method == 'stop_feed_filament' and self.stop_faults:
            fault = self.stop_faults.pop(0)
        if fault == 'refused':
            self.stop_calls.append(('sync', params['index']))
            raise Rejected(f"ACE2 command '{method}' failed: code=1, msg=error_1")
        if fault is not None:
            self.stop_calls.append(('sync', params['index']))
            if fault == 'lost_reply':
                self._brake(params['index'])
            self._wait(timeout)
            raise mod.ACETimeoutError(f"'{method}' timed out after {timeout}s")
        return super().send_command(method, params, timeout)

    def get_status(self, timeout=3.0):
        if self.clock() < self.mute_until:
            self._wait(timeout)
            raise mod.ACETimeoutError(f"'get_status' timed out after {timeout}s")
        busy = self.busy()
        slots = []
        for i in range(4):
            move = self.moves.get(i)
            state = 'ready'
            if move is not None and move.running(self._now()):
                state = 'feeding' if move.sign > 0 else 'rollback'
            slots.append({'status': 'ready', 'slot_status': state,
                          'rfid': self.records[i].get('rfid')})
        return {'status': 'busy' if busy else 'ready', 'slots': slots}

    def get_filament_info(self, slot, timeout=3.0):
        return dict(self.records[slot])


class FeedChip(FakeChip):
    """Tags that come into the field when the filament has gone far enough."""

    def __init__(self, clock):
        super().__init__(clock=clock)
        self.arriving = []                  # (is it here yet, tag)

    def _picc(self, frame):
        for item in [i for i in self.arriving if i[0]()]:
            self.arriving.remove(item)
            self.tags.append(item[1])
        return super()._picc(frame)


class HeadLane(Lane):
    """A lane whose head switch reads the true tip position."""

    def __init__(self, name, unit, slot, bowden):
        super().__init__(name, unit, bowden=bowden)
        self.slot = slot
        self.dead_switch = False
        self.tool_loaded = False
        self.loaded_to_hub = False
        self.load_to_hub = True
        self.td1_when_loaded = False
        self.td1_device_id = None
        self.status = 'Loaded'
        self._afc_prep_done = True
        self._load_suppressed = False
        self.hub_obj.afc_unload_bowden_length = EJECT_FULL_MM - self.dist_hub
        #: Seconds each of the switch's three readings lags the switch. On the
        #: printer Fluidd's is about 11 s late; the other two should be prompt.
        self.raw_late = self.afc_late = self.fluidd_late = 0.
        self._closed_at = 0.
        lane = self

        class Button:
            @property
            def physical_state(self):
                return lane._switch_reads(lane.raw_late)

        class RunoutHelper:
            @property
            def filament_present(self):
                return lane._switch_reads(lane.fluidd_late)
        self.extruder_obj = types.SimpleNamespace(
            debounce_button_start=Button(),
            fila_tool_start=types.SimpleNamespace(runout_helper=RunoutHelper()))

    def get_toolhead_pre_sensor_state(self):
        return self._switch_reads(self.afc_late)

    def _switch_reads(self, late):
        conn = self.unit_obj._ace
        if self.dead_switch or conn.position(self.slot) < SWITCH_MM:
            return False
        # When it closed, not when somebody first looked
        start, move = conn.start[self.slot], conn.moves.get(self.slot)
        if move is not None and start < SWITCH_MM:
            self._closed_at = move.start + (SWITCH_MM - start) / move.speed
        return conn.clock() >= self._closed_at + late


class InsertSpool(Spool):
    def _set_values(self, lane, on_done=None, *, gcmd=None):
        """AFC_spool._set_values: defaults, unless something is already known."""
        if not lane.remember_spool and lane.spool_id is None and not lane.color:
            lane.material = self.afc.default_material_type
            lane.weight = 1000


class UnitLogger(Logger):
    def __getattr__(self, level):
        return lambda msg, **kw: self.lines.append((level, msg))


class Rig:
    """The module, the fake ACE and AFC's real staging code on lane1."""

    def __init__(self, spools=None, **opts):
        self.reactor = TaskReactor()
        chips = [FeedChip(self.reactor.monotonic), FeedChip(self.reactor.monotonic)]
        self.chip = chips[0]
        self.conn = conn = MotionConn(chips, self.reactor)
        self.unit = unit = StagingAce(conn)
        self.log = UnitLogger()
        self.unit_log = UnitLogger()
        self.afc = afc = types.SimpleNamespace(
            lanes={}, spoolman='http://spoolman', current=None, logger=self.log,
            moonraker=Moonraker(spools), reactor=self.reactor, saves=[],
            default_material_type='PLA', td1_present=False,
            function=types.SimpleNamespace(is_printing=lambda: False))
        afc.save_vars = lambda: afc.saves.append(len(afc.saves))
        afc.spool = InsertSpool(afc)
        for name, slot in unit._slot_map.items():
            afc.lanes[name] = HeadLane(name, unit, slot, LANE1_BOWDEN)
        self.lane = afc.lanes['lane1']
        printer = Printer(afc)
        printer.reactor = self.reactor
        printer.send_event = lambda event, *a: (printer.events[event](*a)
                                                if event in printer.events else None)
        unit.__dict__.update(
            afc=afc, printer=printer, reactor=self.reactor, logger=self.unit_log,
            clock=self.reactor.monotonic, lanes=afc.lanes, staged={}, mode='direct',
            skip_factory_autostage=True, stage_initial_dist=330.0, multiplex=False,
            insert_feed_to_toolhead=True, insert_feed_extra=250.0, insert_feed_step=10.0,
            retract_speed=100.0, feed_departure_timeout=3.0, calibration_step=10.0,
            _staging=set(), _empty_since={}, _prev_states_stale=False, _hw_status_time=None,
            _last_move_error=None, _hub_calibration_saved_lane_load_to_hub={},
            _unit_load_to_hub=None, _hub_load_suppressed=set(), _switch_logs={}, flags={},
            _staging_cancel=set(), _eject_blocked=set(), eject_buffer=475.0,
            _seen_empty_idle=set(), _stage_attempted=set(), _unconfirmed_inserts=set(),
            _prev_slot_states={}, _preloads_to_hub_on_insert=False)
        afc.units = {'ACE_1': unit}
        self.printer_event = printer.send_event
        self.module = mod.AFC_ACE2_uid(Config(printer, **opts))
        self.module._handle_ready()

    def tag_at(self, mm, tag):
        """A tag the reader first sees once the tip is that far in."""
        self.chip.arriving.append((lambda: self.conn.position(0) >= mm, tag))
        return tag

    def firmware_knows(self, rfid=2):
        """The ACE's cached record: the previous spool's, whatever is in now."""
        self.conn.records[0] = dict(FIRMWARE_RECORD, rfid=rfid)

    def lose_reader_at(self, mm):
        self.conn.drop_reply = lambda n, method, reg: (
            method == 'mfrc522_reg_write' and reg == mod.BitFramingReg
            and bool(self.conn.feeds) and self.conn.position(0) >= mm)

    def scan(self):
        """The module's half of the staging, then let everything still moving
        finish: AFC waits for the unit to go ready before it feeds on top."""
        ctx = ctx_for(self.unit)
        self.module._handle_stage_probe(self.lane, ctx)
        self.run_out()
        return ctx

    def run_out(self):
        for _ in range(600):
            self.reactor.pause(self.reactor.monotonic() + 0.25)
            if not self.conn.busy() and not self.conn._events:
                self.conn.position(0)
                return
        raise AssertionError('the fake ACE never came to rest')

    def stage(self):
        """A whole staging: the scan, AFC's remainder, the creep."""
        self.unit._stage_to_toolhead(self.lane)
        self.run_out()

    def insert(self):
        """A whole insert, in AFC's own order, and the tag watch after it."""
        self.unit.on_filament_insert(self.lane, 'gcmd')
        self.run_out()
        while self.reactor.callbacks:
            self.reactor.callbacks.pop(0)(self.reactor.monotonic())

    def stage_only(self):
        self.unit._stage_to_toolhead(self.lane)

    def eject(self, name='lane1'):
        """AFC.LANE_UNLOAD, which does not look at what the unit made of it."""
        lane = self.afc.lanes[name]
        self.unit.prepare_unload(lane, lane.hub_obj, lane.extruder_obj)
        lane.status = 'Ejecting'
        self.unit.eject_lane(lane, gcmd='gcmd')
        lane.loaded_to_hub = False
        lane.status = 'None'
        self.afc.spool.clear_values(lane)

    def run(self, main, *others, settle=True):
        """Run `main`, and each (delay, fn) beside it, until all are done."""
        for delay, fn in others:
            self.reactor.spawn(delay, fn)
        main()
        for _ in range(6000):
            if not self.reactor.running:
                break
            self.reactor.pause(self.reactor.now + 0.25)
        if self.reactor.failures:
            raise self.reactor.failures[0]
        assert not self.reactor.running, 'a task never ended'
        if settle:
            self.run_out()

    def poll_slots(self, every):
        """AFC's heartbeat: slot states are synced while nothing is moving."""
        polls = []
        for lane in self.afc.lanes.values():
            lane.loaded_to_hub = lane is not self.lane      # nothing to do for the others

        def poll(eventtime):
            if not self.unit._operation_active:
                polls.append(eventtime)
                self.unit._sync_slot_states(self.conn.get_status(), gcmd='callback')
            return self.reactor.monotonic() + every
        self.reactor.register_timer(poll, 0.0)
        return polls

    def console(self):
        return [msg for level, msg in self.log.lines
                if level in ('info', 'warning', 'error')]


class MotionFakeTests(unittest.TestCase):
    """The fake itself. A red test below only means something if the fake ACE
    does what the printer was seen to do."""

    def test_a_healthy_tagless_insert_creeps_eighty_mm_to_the_switch(self):
        """Five fresh lane1 inserts on the printer: scan 700, remainder 155,
        and the creep triggered at 80.0mm every time."""
        rig = Rig()
        rig.stage()
        self.assertEqual(rig.conn.feeds[:2], [(0, 700.0, 25.0), (0, 155.0, 100.0)])
        self.assertEqual(rig.conn.feeds[2:], [(0, 10.0, 100.0)] * 8)
        self.assertAlmostEqual(rig.conn.position(0), SWITCH_MM)
        self.assertEqual(rig.unit.staged, {'lane1': True})
        self.assertEqual(rig.conn.unwinds, [])

    def test_a_healthy_read_credits_where_the_tip_is(self):
        rig = Rig(spools={NTAG: 7})
        rig.tag_at(200.0, Tag(NTAG))
        ctx = rig.scan()
        self.assertGreater(rig.conn.position(0), 199.0)
        self.assertAlmostEqual(ctx['fed'], rig.conn.position(0), delta=CREDIT_SLACK_MM)

    def test_length_climbs_both_ways_and_decoder_is_signed(self):
        """bowden-measure/moves.log: an unwind of 520 left 519 / -500 or so."""
        rig = Rig()
        rig.conn.move(0, 1, 100.0, 100.0)
        rig.run_out()
        self.assertEqual(rig.module._feed_info(rig.unit, 0), (100.0, 93.0))
        rig.conn.move(0, -1, 50.0, 100.0)
        rig.run_out()
        length, decoder = rig.module._feed_info(rig.unit, 0)
        self.assertEqual(length, 50.0)
        self.assertLess(decoder, 0.0)
        self.assertEqual((rig.conn.position(0), rig.conn.peak[0]), (50.0, 100.0))

    def test_each_feed_fault_moves_what_it_says(self):
        for fault, raises, moved in (
                (None, None, 100.0), ('dead', None, 0.0), (('late', 5.0), None, 100.0),
                (('partial', 40.0), None, 40.0), ('refused', Rejected, 0.0),
                ('lost_command', mod.ACETimeoutError, 0.0),
                ('lost_reply', mod.ACETimeoutError, 100.0),
                ('write_failed', WriteFailed, 100.0)):
            with self.subTest(fault=fault):
                rig = Rig()
                rig.conn._last_move[0] = 535.0
                rig.conn.feed_faults = {1: fault}
                if raises is None:
                    rig.conn.feed_filament(0, 100.0, 25.0)
                else:
                    with self.assertRaises(raises):
                        rig.conn.feed_filament(0, 100.0, 25.0)
                if fault in ('dead', ('late', 5.0)):
                    # Nothing has moved yet, so the counter is the last move's
                    self.assertEqual(rig.conn.counter(0), 535.0)
                    self.assertFalse(rig.conn.busy())
                rig.reactor.pause(rig.reactor.now + 10.0)
                self.assertAlmostEqual(rig.conn.position(0), moved)

    def test_the_wait_wants_a_start_like_the_real_one(self):
        rig = Rig()
        rig.conn.feed_faults = {1: 'dead'}
        rig.conn.feed_filament(0, 700.0, 25.0)
        self.assertFalse(rig.unit._wait_for_feed_complete(0, 700.0, 25.0))
        self.assertLess(rig.reactor.now, 4.0)
        rig.conn.feed_filament(0, 700.0, 25.0)
        self.assertTrue(rig.unit._wait_for_feed_complete(0, 700.0, 25.0))
        self.assertAlmostEqual(rig.conn.position(0), 700.0)

    def test_a_busy_unit_refuses_a_second_move(self):
        rig = Rig()
        rig.conn.feed_filament(0, 100.0, 25.0)
        with self.assertRaises(Rejected):
            rig.conn.feed_filament(0, 100.0, 25.0)
        rig.conn.stuck_busy = True
        self.assertFalse(rig.unit._wait_for_ace_ready(timeout=5.0))


class TrueDistanceTests(unittest.TestCase):
    """The credit is never less than what moved. AFC feeds `855 - credit` blind
    at 100mm/s, so every mm the credit is short goes past the head switch."""

    def assertCredited(self, rig, ctx):
        moved = rig.conn.position(0)
        self.assertGreaterEqual(
            ctx['fed'] + CREDIT_SLACK_MM, moved,
            f"credited {ctx['fed']:.0f}mm but the tip moved {moved:.0f}mm")

    def assertStagedToSwitch(self, rig):
        self.assertEqual(rig.conn.unwinds, [], 'the lane was wound back')
        self.assertEqual(rig.unit.staged, {'lane1': True})
        self.assertAlmostEqual(rig.conn.position(0), SWITCH_MM, delta=SWITCH_COAST_MM)

    def read_at_200(self, **kw):
        """A scan that reads its tag at 200mm, so the module brakes there."""
        rig = Rig(spools={NTAG: 7}, **kw)
        rig.tag_at(200.0, Tag(NTAG))
        return rig

    def test_d1_a_feed_whose_reply_is_lost_is_credited(self):
        rig = Rig()
        rig.conn.feed_faults = {1: 'lost_reply'}
        ctx = rig.scan()
        self.assertAlmostEqual(rig.conn.position(0), 700.0)
        self.assertCredited(rig, ctx)

    def test_d1_a_finished_feed_that_reads_like_the_last_move_is_credited(self):
        """The last move was a 700mm scan too, so the counter reads 700 before
        this feed and 700 after it. Looked at once, after the reply was given up
        for lost, that is a feed that never moved. It moved 700mm."""
        rig = Rig()
        rig.conn._last_move[0] = 700.0
        rig.conn.feed_faults = {1: 'lost_reply'}
        ctx = rig.scan()
        self.assertAlmostEqual(rig.conn.position(0), 700.0)
        self.assertCredited(rig, ctx)

    def test_d1_a_feed_nobody_could_watch_is_credited(self):
        """The same, and the unit answers nothing else either until the move is
        over. Every sample there is says nothing moved."""
        for muted in (10.0, 29.0, 34.0):
            with self.subTest(muted=muted):
                rig = Rig()
                rig.conn._last_move[0] = 700.0
                rig.conn.feed_faults = {1: 'lost_reply'}
                real = rig.conn.feed_filament

                def feed(*a, rig=rig, real=real, muted=muted, **kw):
                    rig.conn.mute_until = rig.reactor.now + muted
                    return real(*a, **kw)
                rig.conn.feed_filament = feed
                ctx = rig.scan()
                self.assertAlmostEqual(rig.conn.position(0), 700.0)
                self.assertCredited(rig, ctx)

    def test_d1_a_lost_reply_does_not_stop_the_scan(self):
        """The unit is feeding, so the read goes on, and is not kept waiting for
        a reply that takes longer to give up on than the whole move."""
        rig = self.read_at_200()
        rig.conn.feed_faults = {1: 'lost_reply'}
        ctx = rig.scan()
        self.assertEqual(rig.lane.spool_id, 7)
        self.assertLess(rig.conn.position(0), 300.0)
        self.assertCredited(rig, ctx)

    def test_a_feed_that_stops_by_itself_is_credited_what_it_moved(self):
        rig = Rig()
        rig.conn.feed_faults = {1: ('partial', 400.0)}
        rig.stage()
        self.assertStagedToSwitch(rig)

    def test_a_feed_that_starts_late_is_credited(self):
        rig = Rig()
        rig.conn.feed_faults = {1: ('late', 3.0)}
        ctx = rig.scan()
        self.assertAlmostEqual(rig.conn.position(0), 700.0)
        self.assertCredited(rig, ctx)

    def test_d2_a_write_failure_after_the_frame_went_out_is_credited(self):
        rig = Rig()
        rig.conn.feed_faults = {1: 'write_failed'}
        ctx = rig.scan()
        self.assertGreater(rig.conn.position(0), 0.0)
        self.assertCredited(rig, ctx)

    def test_d3_a_slip_behind_a_lost_settle_reading_is_credited(self):
        """The stop is acked, the slot runs on for 5s, and one of the readings
        that would have shown it never comes back."""
        for nth in (1, 2, 3):
            with self.subTest(lost_reading=nth):
                rig = self.read_at_200()
                rig.conn.stop_lag = 5.0
                rig.conn.lose_info_after_stop = {nth}
                ctx = rig.scan()
                self.assertGreater(rig.conn.position(0), 300.0)
                self.assertCredited(rig, ctx)

    def test_d3_a_lost_settle_reading_does_not_lose_the_measurement(self):
        """The slot stopped at once; only the first reading went missing."""
        rig = self.read_at_200()
        rig.conn.lose_info_after_stop = {1}
        ctx = rig.scan()
        self.assertAlmostEqual(ctx['fed'], rig.conn.position(0), delta=CREDIT_SLACK_MM)

    def test_a_slot_never_confirmed_idle_is_credited_the_whole_scan(self):
        rig = self.read_at_200()
        rig.conn.no_counter = True
        rig.conn.after_stop = (0.0, lambda: setattr(rig.conn, 'stuck_busy', True))
        ctx = ctx_for(rig.unit)
        rig.module._handle_stage_probe(rig.lane, ctx)
        self.assertEqual(ctx['fed'], 700.0)

    def test_a_counter_that_never_moved_is_not_this_feeds(self):
        """The slot feeds 200mm with the last move's 150 stuck on the counter."""
        rig = self.read_at_200()
        rig.conn.counter = lambda slot: 150.0
        self.assertCredited(rig, rig.scan())

    def test_a_counter_restarted_behind_a_lost_reading_is_not_this_feeds(self):
        """A short move that is not ours starts right after the stop, and the one
        reading that would have shown the counter drop never arrives."""
        rig = Rig(spools={NTAG: 7})
        rig.tag_at(300.0, Tag(NTAG))
        rig.conn.after_stop = (0.05, lambda: rig.conn.move(0, 1, 100.0, 100.0))
        rig.conn.lose_info_after_stop = {1}
        ctx = rig.scan()
        self.assertGreater(rig.conn.position(0), 399.0)
        self.assertCredited(rig, ctx)

    def test_a_counter_that_ran_backwards_is_not_this_feeds(self):
        rig = Rig()
        watch = mod.FeedWatch(rig.module, rig.unit, rig.conn, 0, rig.lane, 700.0, 25.0)
        watch.before = (535.0, 498.0)
        self.assertFalse(watch.is_ours({'after': 535.0, 'decoder': 498.0}))
        self.assertFalse(watch.is_ours({'after': 536.0, 'decoder': -498.0}))
        self.assertTrue(watch.is_ours({'after': 536.0, 'decoder': 498.0}))

    def test_d4_a_slow_brake_without_a_counter_is_credited(self):
        """Three stops never arrive, 2s each, and the slot feeds through all of
        them. Without a counter the clock is the only account there is."""
        rig = self.read_at_200()
        rig.conn.no_counter = True
        rig.conn.stop_faults = ['lost_command'] * 3
        ctx = rig.scan()
        self.assertGreater(rig.conn.position(0), 300.0)
        self.assertCredited(rig, ctx)

    def test_d5_a_centring_step_whose_reply_is_lost_is_credited(self):
        rig = Rig(spools={NTAG: 7})
        rig.tag_at(200.0, Tag(NTAG, readable=lambda: False))
        rig.conn.feed_faults = {2: 'lost_reply'}
        ctx = rig.scan()
        self.assertEqual(rig.conn.feeds[1], (0, mod.CENTRE_STEP_MM, 25.0))
        self.assertCredited(rig, ctx)

    def test_d6_an_ejects_rollback_inside_the_scan_never_lowers_the_credit(self):
        """2026-12-21 03:12:41: the scan's feed had ended, the poll had not, and
        a UI eject wound the same slot back 535mm. `length` climbs on that too."""
        def rollback(rig):
            return lambda: rig.conn.move(0, -1, 535.0, 100.0)
        with self.subTest('after the feed ran out, no tag'):
            rig = Rig()
            rig.conn.after_idle = (7.6, rollback(rig))
            ctx = rig.scan()
            self.assertAlmostEqual(rig.conn.peak[0], 700.0)
            self.assertAlmostEqual(rig.conn.position(0), 165.0)
            self.assertCredited(rig, ctx)
        with self.subTest('during the settle after a read'):
            rig = self.read_at_200()
            rig.conn.after_stop = (0.3, rollback(rig))
            ctx = rig.scan()
            self.assertLess(rig.conn.position(0), 0.0)
            self.assertCredited(rig, ctx)

    def test_d7_a_lane_move_during_the_settle_never_reaches_the_slot(self):
        """2026-12-21 03:17:38: 190mm of scan, then 744mm more were put on the
        slot while the brake was still settling."""
        rig = self.read_at_200()
        rig.unit._staging.add('lane1')          # as AFC has it during a scan
        rig.conn.after_stop = (0.3, lambda: rig.reactor.spawn(
            0.0, lambda: rig.unit.lane_move(rig.lane, 744.0, None)))
        ctx = ctx_for(rig.unit)
        rig.run(lambda: rig.module._handle_stage_probe(rig.lane, ctx))
        self.assertLess(rig.conn.position(0), 250.0)
        self.assertCredited(rig, ctx)

    @unittest.expectedFailure
    def test_d7_a_feed_afc_did_not_send_is_credited(self):
        """The same, below AFC: nothing on the host can refuse it, and the
        module does not account for it. What the lane_move refusal is for."""
        rig = self.read_at_200()
        rig.conn.after_stop = (0.3, lambda: rig.conn.move(0, 1, 744.0, 70.0))
        ctx = rig.scan()
        self.assertGreater(rig.conn.position(0), 900.0)
        self.assertCredited(rig, ctx)

    def test_d8_a_dead_scan_feed_still_reaches_the_switch(self):
        """2026-12-22 18:56: acked, never moved, credited 700, and the lane
        ended 480mm short and was wound back."""
        rig = Rig()
        rig.conn._last_move[0] = 535.0
        rig.conn.feed_faults = {1: 'dead'}
        rig.stage()
        self.assertStagedToSwitch(rig)

    def test_d9_a_scan_feed_that_never_arrives_still_reaches_the_switch(self):
        rig = Rig()
        rig.conn.feed_faults = {1: 'lost_command'}
        rig.stage()
        self.assertStagedToSwitch(rig)

    def test_d9_a_dead_feed_whose_stops_are_lost_still_reaches_the_switch(self):
        rig = Rig()
        rig.conn.feed_faults = {1: 'dead'}
        rig.conn.stop_faults = ['lost_command'] * 2
        rig.stage()
        self.assertStagedToSwitch(rig)

    def test_d10_a_scan_started_deep_in_the_tube_stops_at_the_switch(self):
        for start in (300.0, 600.0):
            with self.subTest(start=start):
                rig = Rig()
                rig.conn.place(0, start)
                rig.stage()
                self.assertLessEqual(
                    rig.conn.peak[0], SWITCH_MM + SWITCH_COAST_MM,
                    f"the tip went {rig.conn.peak[0] - SWITCH_MM:.0f}mm past the head switch")

    def test_d10_a_switch_that_already_sees_filament_gets_no_feed(self):
        rig = Rig()
        rig.conn.place(0, SWITCH_MM + 1.0)
        ctx = rig.scan()
        self.assertEqual(rig.conn.feeds, [])
        self.assertEqual(ctx['fed'], LANE1_STAGING)     # AFC has nothing to add

    def test_d10_a_centring_step_stops_at_the_switch(self):
        """The tag is read 5mm short of the switch and does not read cleanly."""
        rig = Rig(spools={NTAG: 7})
        rig.conn.place(0, 730.0)
        rig.tag_at(SWITCH_MM - 5.0, Tag(NTAG, readable=lambda: False))
        ctx = rig.scan()
        self.assertEqual(rig.lane.spool_id, 7)
        self.assertLessEqual(rig.conn.peak[0], SWITCH_MM + 2.0)
        self.assertEqual(ctx['fed'], LANE1_STAGING)

    def test_d10_the_switch_stops_a_feed_whose_reply_is_still_awaited(self):
        rig = Rig()
        rig.conn.place(0, SWITCH_MM - 25.0)             # one second away
        rig.conn.feed_faults = {1: 'lost_reply'}
        rig.scan()
        self.assertLessEqual(rig.conn.peak[0], SWITCH_MM + 2.0)

    def test_the_timers_are_gone_once_the_scan_is_over(self):
        for fault in (None, 'refused', 'dead', 'lost_reply'):
            with self.subTest(fault=fault):
                rig = Rig()
                rig.conn.feed_faults = {1: fault}
                rig.scan()
                self.assertEqual(rig.reactor.timers, [])

    def test_a_switch_that_cannot_be_read_does_not_raise_out_of_its_timer(self):
        rig = Rig()
        rig.unit._head_switch_now = lambda lane: 1 / 0
        ctx = rig.scan()
        self.assertCredited(rig, ctx)
        self.assertEqual(sum('head switch could not be read' in msg for msg in rig.console()), 1)

    def test_d11_a_refused_feed_credits_nothing(self):
        rig = Rig()
        rig.conn.feed_faults = {1: 'refused'}
        ctx = rig.scan()
        self.assertEqual(len(rig.conn.feeds), 1)
        self.assertEqual(rig.conn.position(0), 0.0)
        self.assertEqual(ctx['fed'], 0.0)

    def test_d11_a_refused_feed_credits_nothing_without_a_counter_either(self):
        """The unit said no, so nothing has to be measured. A write that failed
        says no such thing, whatever its text looks like."""
        rig = Rig()
        rig.conn.no_counter = True
        rig.conn.feed_faults = {1: 'refused'}
        self.assertEqual(rig.scan()['fed'], 0.0)
        not_sent = rig.module._feed_not_sent
        self.assertTrue(not_sent(Exception('ACE2 not connected')))
        self.assertFalse(not_sent(Exception('ACE2 write failed: code=5, not connected')))
        self.assertFalse(not_sent(mod.ACETimeoutError("ACE2 command 'feed_filament' timed out")))

    def test_d12_a_unit_that_never_goes_ready_is_sent_no_feed(self):
        rig = Rig()
        rig.conn.stuck_busy = True
        ctx = ctx_for(rig.unit)
        rig.module._handle_stage_probe(rig.lane, ctx)
        self.assertEqual(rig.conn.feeds, [], 'a feed was sent to a unit that is not ready')
        self.assertEqual(ctx['fed'], 0.0)

    def test_d13_a_dead_head_switch_never_takes_the_travel_past_the_cap(self):
        for tagged in (False, True):
            with self.subTest(tagged=tagged):
                rig = self.read_at_200() if tagged else Rig()
                rig.lane.dead_switch = True
                rig.stage()
                self.assertEqual(len(rig.conn.unwinds), 1)
                self.assertGreater(rig.conn.peak[0], SWITCH_MM)
                self.assertLessEqual(rig.conn.peak[0], TRAVEL_CAP_MM + CREDIT_SLACK_MM)


class RemainderTests(unittest.TestCase):
    """The feed AFC adds after the scan. It ends at the head switch, whatever
    the code that sent it is waiting for, and nothing is fed again or wound back
    on a guess about how far it went."""
    READ_MM = 200.0

    def rig(self, start=0.0, fault=None, read=True, **opts):
        """A lane whose tip starts `start` mm in. The tag is read 200mm further
        on, so the remainder is feed 2, and `fault` is what happens to it."""
        rig = Rig(spools={NTAG: 7}, **opts)
        rig.conn.place(0, start)
        if read:
            rig.tag_at(start + self.READ_MM, Tag(NTAG))
        rig.conn.feed_faults = {2: fault}
        return rig

    def blind(self, start=0.0, fault=None):
        """No scan: AFC feeds the whole staging in one go, as feed 1."""
        rig = self.rig(start, read=False, stage_read=False)
        rig.conn.feed_faults = {1: fault}
        return rig

    def before_remainder(self, rig, fn):
        """Run fn right before AFC gets the remainder ready."""
        real = rig.unit._slot_reports_empty

        def hook(*a, **kw):
            if rig.conn.feeds:          # the module asks too, before its scan
                rig.unit._slot_reports_empty = real
                fn()
            return real(*a, **kw)
        rig.unit._slot_reports_empty = hook

    def errors(self, rig):
        return [msg for level, msg in rig.unit_log.lines if level == 'error']

    def switch_lines(self, rig):
        return [msg for level, msg in rig.unit_log.lines
                if level == 'debug' and 'head switch: raw' in msg]

    def assertAtSwitch(self, rig):
        self.assertEqual(rig.conn.unwinds, [], 'the lane was wound back')
        self.assertLessEqual(
            rig.conn.peak[0], SWITCH_MM + SWITCH_COAST_MM,
            f"the tip went {rig.conn.peak[0] - SWITCH_MM:.0f}mm past the head switch")
        self.assertEqual(rig.unit.staged, {'lane1': True},
                         f"not staged, the tip is at {rig.conn.position(0):.0f}mm")
        self.assertGreaterEqual(rig.conn.position(0), SWITCH_MM)
        self.assertTrue(rig.lane.loaded_to_hub)

    def assertGaveUp(self, rig, feeds):
        """An error, nothing recorded, and nothing moved after the last feed."""
        self.assertEqual(len(rig.conn.feeds), feeds)
        self.assertEqual(rig.conn.unwinds, [])
        self.assertEqual(rig.unit.staged, {})
        self.assertFalse(rig.lane.loaded_to_hub)
        self.assertEqual(len(self.errors(rig)), 1)

    def test_r1_a_remainder_started_deep_stops_at_the_switch(self):
        for start in (300.0, 600.0):
            with self.subTest(start=start):
                rig = self.rig(start)
                rig.stage()
                self.assertAtSwitch(rig)

    def test_r2_the_same_without_a_scan(self):
        for start in (300.0, 600.0):
            with self.subTest(start=start):
                rig = self.blind(start)
                rig.stage()
                self.assertAtSwitch(rig)

    def test_r3_a_remainder_that_runs_without_a_reply_is_finished(self):
        for fault in ('lost_reply', 'write_failed'):
            with self.subTest(fault=fault):
                rig = self.rig(fault=fault)
                rig.stage()
                self.assertAtSwitch(rig)

    def test_r4_the_switch_stops_it_while_the_reply_is_still_awaited(self):
        for fault in ('lost_reply', 'write_failed'):
            with self.subTest(fault=fault):
                rig = self.rig(300.0, fault)
                rig.stage()
                self.assertAtSwitch(rig)
                self.assertEqual(len(rig.conn.feeds), 2)

    def test_r5_a_remainder_that_falls_short_is_made_up(self):
        for fault in ('dead', ('late', 5.0), ('partial', 60.0)):
            with self.subTest(fault=fault):
                rig = self.rig(fault=fault)
                rig.stage()
                self.assertAtSwitch(rig)

    def test_r5_a_late_start_is_waited_for_not_fed_twice(self):
        rig = self.rig(fault=('late', 5.0))
        rig.stage()
        self.assertEqual([f for f in rig.conn.feeds if f[1] > 10.0][2:], [])

    def test_r5_a_few_mm_short_is_left_to_the_creep(self):
        rig = self.rig()
        self.before_remainder(rig, lambda: rig.conn.feed_faults.update(
            {2: ('partial', LANE1_STAGING - rig.conn.position(0) - 40.0)}))
        rig.stage()
        self.assertAtSwitch(rig)
        self.assertEqual([f for f in rig.conn.feeds if f[1] > 10.0][2:], [])

    def test_r5_a_remainder_dead_twice_is_not_crept_or_wound_back(self):
        """With the tip 650mm short the creep cannot reach the switch, and the
        wind-back after it would pull the filament out of the gears."""
        rig = self.rig()
        rig.conn.feed_faults = {2: 'dead', 3: 'dead'}
        rig.stage()
        self.assertGaveUp(rig, feeds=3)
        self.assertGreater(rig.conn.position(0), 199.0)

    def test_r5_a_spool_pulled_out_meanwhile_is_not_fed_again(self):
        rig = self.rig(fault=('partial', 60.0))
        real = rig.conn.get_status

        def status(timeout=3.0):
            st = real(timeout)
            if len(rig.conn.feeds) > 1 and st['status'] == 'ready':
                st['slots'][0]['status'] = 'empty'
            return st
        rig.conn.get_status = status
        rig.stage()
        self.assertEqual(len(rig.conn.feeds), 2)
        self.assertFalse(rig.lane.prep_state)
        self.assertEqual(self.errors(rig), [])

    def test_r6_a_remainder_that_never_arrives_is_sent_again(self):
        rig = self.rig(fault='lost_command')
        rig.stage()
        self.assertAtSwitch(rig)

    def test_r7_a_lost_remainder_nobody_can_measure_moves_nothing_more(self):
        with self.subTest('no counter'):
            rig = self.rig(fault='lost_command')
            rig.conn.no_counter = True
            rig.stage()
            self.assertGaveUp(rig, feeds=2)
        with self.subTest('the counter already read about this long'):
            rig = self.rig(fault='lost_command')

            def same_as_last():
                conn = rig.conn
                conn.start[0] = conn.position(0)
                conn.moves.pop(0)
                conn._last_move[0] = LANE1_STAGING - conn.start[0]
            self.before_remainder(rig, same_as_last)
            rig.stage()
            self.assertGaveUp(rig, feeds=2)

    def test_r7_a_healthy_remainder_without_a_counter_counts_as_fed(self):
        rig = self.rig()
        rig.conn.no_counter = True
        rig.stage()
        self.assertAtSwitch(rig)

    def test_r8_a_refused_remainder_is_not_sent_again(self):
        rig = self.rig(fault='refused')
        rig.stage()
        self.assertGaveUp(rig, feeds=2)

    def test_r9_a_switch_that_closed_before_the_remainder_gets_no_feed(self):
        rig = self.rig()

        def at_switch():
            rig.conn.position(0)
            rig.conn.moves.pop(0)
            rig.conn.place(0, SWITCH_MM + 1.0)
        self.before_remainder(rig, at_switch)
        rig.stage()
        self.assertEqual(len(rig.conn.feeds), 1, 'a remainder was sent')
        self.assertAtSwitch(rig)

    def test_r10_a_dead_switch_never_takes_the_travel_past_the_cap(self):
        for fault in (None, 'lost_reply', 'write_failed', 'dead', ('late', 5.0),
                      ('partial', 60.0), 'lost_command'):
            with self.subTest(fault=fault):
                rig = self.rig(fault=fault)
                rig.lane.dead_switch = True
                rig.stage()
                self.assertLessEqual(rig.conn.peak[0], TRAVEL_CAP_MM + CREDIT_SLACK_MM)
                self.assertGreater(rig.conn.position(0), 0.0, 'out of the gears')

    def test_r11_no_timer_outlives_the_staging(self):
        for fault in (None, 'refused', 'lost_reply', 'write_failed', 'dead', ('late', 5.0),
                      ('partial', 60.0), 'lost_command'):
            for start in (0.0, 300.0):
                with self.subTest(fault=fault, start=start):
                    rig = self.rig(start, fault)
                    rig.unit._stage_to_toolhead(rig.lane)
                    # What may be left is the one that logs the switch readings
                    self.assertLessEqual(len(rig.reactor.timers), 1)
                    rig.reactor.pause(rig.reactor.now + 16.0)
                    self.assertEqual(rig.reactor.timers, [])

    def test_r11_a_switch_read_that_raises_stays_inside_the_timer(self):
        rig = self.rig()
        real = rig.unit._head_switch_now

        def read(lane):
            if len(rig.conn.feeds) == 2 and rig.conn.busy():
                raise RuntimeError('no reading')
            return real(lane)
        rig.unit._head_switch_now = read
        rig.stage()
        self.assertAtSwitch(rig)

    def test_r11_a_stop_that_raises_stays_inside_the_timer(self):
        rig = self.rig(300.0)
        real = rig.conn.stop_feed_filament
        failed = []

        def stop(slot):
            if len(rig.conn.feeds) == 2 and not failed:
                failed.append(slot)
                raise RuntimeError('port gone')
            real(slot)
        rig.conn.stop_feed_filament = stop
        rig.stage()
        self.assertEqual(failed, [0])
        self.assertLessEqual(rig.conn.peak[0], SWITCH_MM + 40.0)
        self.assertEqual(rig.conn.unwinds, [])

    def test_a_dropped_stop_is_sent_again(self):
        """The unit drops a stop that comes too soon after the feed."""
        rig = self.rig(300.0)
        real = rig.conn.stop_feed_filament
        dropped = []

        def stop(slot):
            if len(rig.conn.feeds) == 2 and not dropped:
                dropped.append(slot)
                return
            real(slot)
        rig.conn.stop_feed_filament = stop
        rig.stage()
        self.assertLessEqual(rig.conn.peak[0], SWITCH_MM + 40.0)
        self.assertEqual(rig.unit.staged, {'lane1': True})

    def test_a_slot_that_never_goes_idle_is_not_crept(self):
        rig = self.rig(300.0)
        real = rig.conn.stop_feed_filament

        def stop(slot):
            real(slot)
            if len(rig.conn.feeds) == 2:
                rig.conn.stuck_busy = True
        rig.conn.stop_feed_filament = stop
        rig.unit._stage_to_toolhead(rig.lane)
        self.assertGaveUp(rig, feeds=2)

    def test_one_idle_reading_is_not_a_stopped_feed(self):
        rig = Rig()
        told = ['ready', 'busy', 'ready', 'ready', 'busy']
        rig.conn.get_status = lambda timeout: {'status': told.pop(0), 'slots': []}
        self.assertTrue(rig.unit._stop_until_idle(0))
        self.assertEqual(told, ['busy'])

    def test_a_rollback_on_the_counter_is_not_this_feeds(self):
        """The reply is lost, and an eject winds the slot back before it is given
        up on. The counter climbed for that too, but its encoder ran backwards."""
        rig = self.rig(fault='lost_reply')
        real = rig.conn.feed_filament

        def feed(*a, **kw):
            if len(rig.conn.feeds) == 1:
                rig.conn._schedule(8.0, lambda: rig.conn.move(0, -1, 535.0, 100.0))
            return real(*a, **kw)
        rig.conn.feed_filament = feed
        rig.stage()
        self.assertGaveUp(rig, feeds=2)

    def test_a_connection_that_drops_ends_the_staging(self):
        """AFC's wait returns at once on a closed connection, so anything that
        repeats it has to let time pass itself."""
        rig = self.rig()
        real = rig.conn.feed_filament

        def feed(*a, **kw):
            result = real(*a, **kw)
            if len(rig.conn.feeds) == 2:
                rig.conn.connected = False
                rig.conn.send_command = rig.conn.get_status = gone
            return result

        def gone(*a, **kw):
            raise Rejected('ACE2 not connected')
        rig.conn.feed_filament = feed
        waits = []
        wait = rig.unit._wait_for_feed_complete

        def counted(*a, **kw):
            waits.append(rig.reactor.now)
            if len(waits) > 200:
                raise AssertionError('spinning without letting time pass')
            return wait(*a, **kw)
        rig.unit._wait_for_feed_complete = counted
        rig.unit._stage_to_toolhead(rig.lane)
        self.assertLess(len(waits), 200)
        self.assertGreater(len(waits), 0)
        self.assertEqual((rig.conn.unwinds, rig.unit.staged), ([], {}))

    def test_r12_a_hub_only_staging_is_left_as_it_was(self):
        rig = self.rig()
        rig.unit.insert_feed_to_toolhead = False
        timers = []
        real = rig.conn.feed_filament

        def feed(*a, **kw):
            timers.append(len(rig.reactor.timers))
            return real(*a, **kw)
        rig.conn.feed_filament = feed
        reads = []
        rig.unit._head_switch_now = lambda lane: reads.append(rig.conn.feeds[:]) or False
        rig.unit.prep_post_load(rig.lane, 'gcmd')
        self.assertEqual(len(rig.conn.feeds), 2)
        self.assertAlmostEqual(rig.conn.position(0), 330.0 + 60.0, delta=3.0)
        self.assertEqual(timers[1], 0, 'a timer ran during the hub remainder')
        self.assertTrue(all(len(feeds) < 2 for feeds in reads), 'the switch was read')
        self.assertEqual(rig.reactor.timers, [])
        self.assertTrue(rig.lane.loaded_to_hub)

    def test_r13_a_late_reading_is_never_the_one_that_stops_it(self):
        for scan in (True, False):
            with self.subTest(scan=scan):
                rig = self.rig(300.0) if scan else self.blind(300.0)
                rig.lane.afc_late = rig.lane.fluidd_late = 10.0
                rig.stage()
                self.assertAtSwitch(rig)
                self.assertEqual(len(rig.conn.feeds), 2 if scan else 1, 'it crept on')

    def test_r13_the_message_claims_no_distance(self):
        rig = self.rig(300.0)
        rig.stage()
        self.assertIn('ACE: lane1 is at its head switch, ready to load',
                      [msg for _level, msg in rig.unit_log.lines])

    def test_r14_the_three_readings_are_logged_once(self):
        rig = Rig()
        rig.lane.fluidd_late = 10.0
        rig.unit._stage_to_toolhead(rig.lane)
        ended = rig.reactor.now
        self.assertEqual(self.switch_lines(rig), [], 'the staging waited for the log')
        rig.reactor.pause(ended + 12.0)
        self.assertEqual(rig.conn.feeds, [(0, 700.0, 25.0), (0, 155.0, 100.0)]
                         + [(0, 10.0, 100.0)] * 8)
        self.assertEqual(rig.conn.unwinds, [])
        self.assertEqual(rig.conn.stop_calls, [])
        self.assertAtSwitch(rig)
        lines = self.switch_lines(rig)
        self.assertEqual(len(lines), 1)
        self.assertRegex(lines[0], r'lane1 head switch: raw 0\.00 s, AFC \+0\.0\d s, '
                                   r'Fluidd \+(9\.9|10\.0)\d s$')
        self.assertEqual(rig.reactor.timers, [])

    def test_r15_a_reading_that_is_missing_or_never_comes_ends_the_log(self):
        def no_sensor(lane):
            lane.extruder_obj.fila_tool_start = None

        def dead(lane):
            lane.dead_switch = True

        def stuck(lane):
            lane.fluidd_late = 1e9
        for name, spoil, line in (('missing', no_sensor, 'Fluidd not seen'),
                                  ('never', stuck, 'Fluidd not seen'), ('dead', dead, None)):
            with self.subTest(name):
                rig = Rig()
                spoil(rig.lane)
                rig.unit._stage_to_toolhead(rig.lane)
                self.assertEqual(rig.unit.staged, {'lane1': name != 'dead'})
                rig.reactor.pause(rig.reactor.now + 16.0)
                self.assertEqual(rig.reactor.timers, [])
                lines = self.switch_lines(rig)
                self.assertEqual(len(lines), 0 if line is None else 1)
                if line:
                    self.assertIn(line, lines[0])

    def test_r15_a_reading_left_on_from_the_last_spool_is_not_the_start(self):
        rig = Rig()
        fluidd = types.SimpleNamespace(filament_present=True)
        rig.lane.extruder_obj.fila_tool_start = types.SimpleNamespace(runout_helper=fluidd)
        rig.unit._stage_to_toolhead(rig.lane)
        rig.reactor.pause(rig.reactor.now + 16.0)
        self.assertEqual(len(self.switch_lines(rig)), 1)
        self.assertIn('Fluidd not seen', self.switch_lines(rig)[0])

    def test_r15_a_new_staging_ends_the_last_ones_log(self):
        rig = Rig()
        rig.lane.fluidd_late = 1e9
        rig.unit._stage_to_toolhead(rig.lane)
        self.assertEqual(len(rig.reactor.timers), 1)
        rig.conn.moves.pop(0)
        rig.conn.place(0, 0.0)
        counts = []
        real = rig.conn.feed_filament

        def feed(*a, **kw):
            counts.append(len(self.switch_lines(rig)))
            return real(*a, **kw)
        rig.conn.feed_filament = feed
        rig.unit._stage_to_toolhead(rig.lane)
        self.assertEqual(set(counts), {1}, 'the last log was still open')
        self.assertEqual(len(rig.reactor.timers), 1)


class OneMoveAtATimeTests(unittest.TestCase):
    """What else may move filament while a lane is staging. An eject ends the
    staging and then runs, a load waits for it, anything else is refused."""
    LOST = ('lost_command', 'lost_reply', 'refused')

    def rig(self, start=0.0, read=False, scan=True, **opts):
        rig = Rig(spools={NTAG: 7}, **({} if scan else {'stage_read': False}), **opts)
        rig.conn.place(0, start)
        if read:
            rig.tag_at(start + 200.0, Tag(NTAG))
        return rig

    def said(self, rig, text, level=None):
        return [msg for lvl, msg in rig.unit_log.lines
                if text in msg and level in (None, lvl)]

    def errors(self, rig):
        return self.said(rig, '', 'error')

    def assertEjected(self, rig, lane='lane1'):
        """The filament is back in the unit, and nothing fed it out again."""
        slot = rig.unit._slot_map[lane]
        moves = [m for m in rig.conn.order if m[1] == slot]
        self.assertEqual([m for m in moves if m[0] == 'unwind'], [('unwind', slot, EJECT_FULL_MM)])
        self.assertEqual(moves[-1][0], 'unwind', 'fed again after the eject')
        self.assertLessEqual(rig.conn.position(slot), 0.0)
        self.assertNotStaged(rig, lane)

    def assertNotStaged(self, rig, lane='lane1'):
        self.assertFalse(rig.afc.lanes[lane].loaded_to_hub)
        self.assertFalse(rig.unit.staged.get(lane))
        self.assertEqual(rig.unit._staging, set())
        self.assertFalse(rig.unit._operation_active)
        self.assertEqual(rig.unit._lanes_flagged('tip_unknown'), set())
        self.assertFalse(rig.unit._staging_cancel)
        self.assertIsNone(rig.afc.lanes[lane].spool_id)

    def assertStaged(self, rig):
        self.assertEqual(rig.conn.unwinds, [], 'the lane was wound back')
        self.assertEqual(rig.unit.staged, {'lane1': True})
        self.assertAlmostEqual(rig.conn.peak[0], SWITCH_MM, delta=SWITCH_COAST_MM)

    # An eject of the lane that is staging
    def test_m1_an_eject_ends_the_staging_and_then_runs(self):
        for at in (10.0, 29.5, 33.0, 40.0):
            with self.subTest(at=at):
                rig = self.rig()
                rig.run(rig.stage_only, (at, rig.eject))
                self.assertEjected(rig)
                self.assertEqual(self.said(rig, 'lane1: staging stopped by the eject', 'info'),
                                 ['ACE: lane1: staging stopped by the eject'])
                self.assertEqual(self.errors(rig), [])
                self.assertEqual(self.said(rig, '', 'warning'), [])

    def test_m1_whenever_it_comes(self):
        """Every second of a staging, for each way it can go."""
        for kw in ({}, {'read': True}, {'scan': False}, {'start': 300.0}):
            for at in range(0, 46):
                with self.subTest(at=at, **kw):
                    rig = self.rig(**kw)
                    rig.run(rig.stage_only, (at + 0.03, rig.eject))
                    self.assertEjected(rig)
                    self.assertLessEqual(rig.conn.peak[0], SWITCH_MM + SWITCH_COAST_MM)
                    self.assertEqual(self.errors(rig), [])

    def test_m1_the_scan_does_not_run_on_first(self):
        """It would work without the module's part, but up to 28s later."""
        rig = self.rig()
        rig.run(rig.stage_only, (10.0, rig.eject))
        self.assertLess(rig.conn.peak[0], 300.0)

    def timed(self, rig, at):
        """Eject at `at`. When the first stop, the last feed and the staging's
        end came, in seconds after that."""
        times = {'stop': None, 'feed': None, 'end': None}
        stop, feed = rig.conn.stop_feed_filament, rig.conn.feed_filament

        def stopped(slot):
            if rig.reactor.now >= at and times['stop'] is None:
                times['stop'] = rig.reactor.now - at
            stop(slot)

        def fed(*a, **kw):
            times['feed'] = rig.reactor.now - at
            return feed(*a, **kw)

        def stage():
            rig.stage_only()
            times['end'] = rig.reactor.now - at
        rig.conn.stop_feed_filament, rig.conn.feed_filament = stopped, fed
        rig.run(stage, (at, rig.eject))
        self.assertEjected(rig)
        self.assertEqual(self.errors(rig), [])
        return times

    def test_m1_the_feed_is_stopped_at_once(self):
        """Also while the code that sent it still waits for the reply."""
        cases = {'scan': (dict(), 10.0), 'scan, no reply': (dict(), 3.0),
                 'whole': (dict(scan=False), 3.0), 'whole, no reply': (dict(scan=False), 3.0)}
        for name, (kw, at) in cases.items():
            with self.subTest(name):
                rig = self.rig(**kw)
                if 'no reply' in name:
                    rig.conn.feed_faults = {1: 'lost_reply'}
                self.assertLess(self.timed(rig, at)['stop'], 0.05)
                if not kw:
                    self.assertIn(('sync', 0), rig.conn.stop_calls, 'not a stop that is checked')

    def test_m1_the_eject_is_not_kept_waiting(self):
        for name, kw, at, limit in (('scan', {}, 10.0, 3.0), ('whole', {'scan': False}, 3.0, 3.0),
                                    ('creep', {}, 33.0, 3.0), ('dead', {'scan': False}, 1.0, 5.0)):
            with self.subTest(name):
                rig = self.rig(**kw)
                if name == 'dead':
                    rig.conn.feed_faults = {1: 'dead'}
                self.assertLess(self.timed(rig, at)['end'], limit)

    def test_m1_a_feed_nobody_can_measure_is_no_error(self):
        for fault in (None, 'lost_reply'):
            with self.subTest(fault=fault):
                rig = self.rig(scan=False)
                rig.conn.no_counter = True
                rig.conn.feed_faults = {1: fault}
                self.timed(rig, 3.0)

    def test_m1_no_centring_step_after_it(self):
        rig = Rig(spools={NTAG: 7})
        rig.tag_at(200.0, Tag(NTAG, readable=lambda: False))
        real, steps = rig.conn.feed_filament, []

        def feed(slot, length, *a, **kw):
            if length == mod.CENTRE_STEP_MM:
                steps.append(rig.reactor.now)
                if len(steps) == 1:
                    rig.reactor.spawn(0.1, rig.eject)
            return real(slot, length, *a, **kw)
        rig.conn.feed_filament = feed
        rig.run(rig.stage_only)
        self.assertEqual(len(steps), 1)
        self.assertEjected(rig)

    def test_m1_a_tag_read_just_then_is_not_applied(self):
        rig = self.rig(read=True)
        rig.conn.stop_lag = 1.0
        applied = []
        rig.module.apply_uid = lambda *a, **kw: applied.append(a) or ('', False)
        brake = rig.module._brake

        def braking(*a):
            rig.reactor.spawn(0.1, rig.eject)
            return brake(*a)
        rig.module._brake = braking
        rig.run(rig.stage_only)
        self.assertEqual(applied, [])
        self.assertEjected(rig)

    def test_m1_an_eject_in_the_last_creep_step_announces_no_wind_back(self):
        for step in range(8):
            with self.subTest(step=step):
                rig = self.rig()
                rig.lane.dead_switch = True
                real = rig.conn.feed_filament

                def feed(*a, **kw):
                    if len(rig.conn.feeds) == 31:       # the scan, the rest and 30 steps
                        rig.reactor.spawn(step * 0.2, rig.eject)
                    return real(*a, **kw)
                rig.conn.feed_filament = feed
                rig.run(rig.stage_only)
                self.assertEqual(len(self.said(rig, 'winding it back')),
                                 len(rig.conn.unwinds) - 1)

    def test_m1_a_hub_staging_the_scan_could_not_stop(self):
        """All of it is credited then, so there is nothing left to feed: that is
        not a lane parked at the hub."""
        rig = self.rig()
        rig.unit.insert_feed_to_toolhead = False
        rig.conn.stop_feed_filament = lambda slot: None
        rig.conn.stop_faults = ['refused'] * 50
        rig.run(lambda: rig.unit.prep_post_load(rig.lane, 'gcmd'), (3.0, rig.eject))
        self.assertEjected(rig)

    def test_m1_a_scan_that_breaks_on_it_writes_no_dummy_values(self):
        rig = self.rig()
        left = []
        rig.module._leave_unknown = lambda *a: left.append(a)

        def scan(*a):
            rig.unit._staging_cancel.add('lane1')
            raise RuntimeError('reader gone')
        rig.module._stage_scan = scan
        rig.module._handle_stage_probe(rig.lane, ctx_for(rig.unit))
        self.assertEqual(left, [])

    def test_m2_no_scan_feed_when_the_unit_goes_ready_just_then(self):
        rig = self.rig()

        def ready(timeout=30.0, staging=None):
            rig.unit._staging_cancel.add('lane1')
            return True
        rig.unit._wait_for_ace_ready = ready
        rig.module._handle_stage_probe(rig.lane, ctx_for(rig.unit))
        self.assertEqual(rig.conn.feeds, [])

    def test_m1_a_hub_only_staging_ends_too(self):
        for scan in (True, False):
            for at in (0.6, 3.0, 5.0, 10.0, 20.0):
                with self.subTest(at=at, scan=scan):
                    rig = self.rig(scan=scan)
                    rig.unit.insert_feed_to_toolhead = False
                    done = []

                    def stage():
                        rig.unit.prep_post_load(rig.lane, 'gcmd')
                        done.append(rig.reactor.now)
                    rig.run(stage, (at, rig.eject))
                    self.assertNotStaged(rig)
                    self.assertEqual(len(rig.conn.unwinds), 1)
                    self.assertEqual(rig.conn.order[-1][0], 'unwind')
                    self.assertLessEqual(rig.conn.position(0), 0.0)
                    self.assertEqual(self.errors(rig), [])
                    self.assertEqual(self.said(rig, '', 'warning'), [])

    def test_m2_an_eject_before_anything_was_fed(self):
        for scan in (True, False):
            with self.subTest(scan=scan):
                rig = self.rig(scan=scan)
                rig.conn.stuck_busy = True
                rig.reactor.spawn(20.0, lambda: setattr(rig.conn, 'stuck_busy', False))
                self.assertLess(self.timed(rig, 10.0)['end'], 1.5)
                self.assertEqual(rig.conn.feeds, [])

    def test_m2_inside_the_modules_own_ready_wait(self):
        rig = self.rig()
        real = rig.unit._stop_feed_assist
        rig.unit._feed_assist_active.add(0)

        def assist_stop(slot):          # the scan's first step; the unit goes busy there
            real(slot)
            rig.conn.stuck_busy = not rig.unit._staging_cancel
        rig.unit._stop_feed_assist = assist_stop
        rig.reactor.spawn(20.0, lambda: setattr(rig.conn, 'stuck_busy', False))
        self.assertLess(self.timed(rig, 10.0)['end'], 1.5)
        self.assertEqual(rig.conn.feeds, [])

    def test_m3_no_unwind_before_the_slot_is_known_to_be_still(self):
        def nothing(rig):
            pass

        def stops(fault):
            def spoil(rig):
                rig.conn.stop_faults = [fault] * 2
            return spoil

        def coasting(rig):
            rig.conn.stop_lag = 3.0

        def statuses(rig):
            real = rig.conn.get_status
            asked = []

            def status(timeout=3.0):
                asked.append(1)
                if len(asked) % 3 == 0:
                    rig.conn._wait(timeout)
                    raise mod.ACETimeoutError('get_status timed out')
                return real(timeout)
            rig.conn.get_status = status

        def reply(rig):
            rig.conn.feed_faults = {1: 'lost_reply', 2: 'lost_reply'}
        spoils = {'healthy': nothing, 'coasts': coasting, 'status lost': statuses,
                  'reply awaited': reply}
        spoils.update({f'stop {fault}': stops(fault) for fault in self.LOST})
        for name, spoil in spoils.items():
            for scan in (True, False):
                for at in (2.0, 5.0, 32.0):
                    with self.subTest(name, scan=scan, at=at):
                        rig = self.rig(scan=scan)
                        spoil(rig)
                        # Idle readings in a row, and the most since it last moved
                        idle, at_unwind = [0, 0], []
                        status, unwind = rig.conn.get_status, rig.conn.unwind_filament

                        def counted(timeout=3.0):
                            try:
                                st = status(timeout)
                            except Exception:
                                idle[0] = 0
                                raise
                            idle[0] = 0 if st['status'] == 'busy' else idle[0] + 1
                            idle[1] = max(idle) if idle[0] else 0
                            return st

                        def unwound(*a, **kw):
                            at_unwind.append(idle[1])
                            return unwind(*a, **kw)
                        rig.conn.get_status = counted
                        rig.conn.unwind_filament = unwound
                        rig.run(rig.stage_only, (at, rig.eject))
                        self.assertEjected(rig)
                        self.assertGreaterEqual(at_unwind[0], 2)

    def test_m3_a_slot_that_will_not_stop_is_not_forgotten(self):
        """The unit never confirms the stop, so the eject is refused by a busy
        unit. Where the tip is stays unknown until an eject gets through."""
        rig = self.rig(scan=False)
        real = rig.conn.stop_feed_filament

        def stop(slot):
            real(slot)
            rig.conn.stuck_busy = True
        rig.conn.stop_feed_filament = stop
        rig.run(rig.stage_only, (3.0, rig.eject), settle=False)
        self.assertEqual(rig.conn.unwinds, [])
        self.assertEqual(rig.unit._lanes_flagged('tip_unknown'), {'lane1'})
        self.assertIn('lane1', rig.unit._hub_load_suppressed)
        rig.conn.stuck_busy = False
        rig.run(rig.eject)
        self.assertEjected(rig)

    def test_m4_an_eject_during_the_wind_back_lets_it_finish(self):
        for at in (0.5, 4.0, 7.0):
            with self.subTest(at=at):
                rig = self.rig()
                rig.lane.dead_switch = True
                real = rig.conn.unwind_filament

                def unwind(*a, **kw):
                    if not rig.conn.unwinds:
                        rig.reactor.spawn(at, rig.eject)
                    return real(*a, **kw)
                rig.conn.unwind_filament = unwind
                rig.run(rig.stage_only)
                # Back at the park point, so the short eject is the right one
                self.assertEqual([length for _s, length, _v in rig.conn.unwinds],
                                 [765.0, EJECT_PARKED_MM])
                self.assertNotStaged(rig)

    def test_m4_an_eject_just_as_the_switch_triggers(self):
        for start in (0.0, 300.0):
            rig = self.rig(start)
            closed = []
            read = rig.unit._head_switch_now

            def noted(lane):
                on = read(lane)
                if on and not closed:
                    closed.append(rig.reactor.now)
                return on
            rig.unit._head_switch_now = noted
            rig.run(rig.stage_only)
            self.assertEqual(len(closed), 1)
            for step in range(-10, 11):
                with self.subTest(start=start, step=step):
                    rig = self.rig(start)
                    rig.run(rig.stage_only, (closed[0] + step * 0.05, rig.eject))
                    self.assertEjected(rig)
                    self.assertEqual(self.errors(rig), [])

    # Moves that are refused
    def test_m5_a_lane_move_while_staging_is_refused(self):
        for distance in (200.0, -200.0):
            for at in (10.0, 33.0, 38.0):
                for lane in ('lane1', 'lane2'):
                    with self.subTest(distance=distance, at=at, lane=lane):
                        rig = self.rig()
                        rig.run(rig.stage_only, (at, lambda: rig.unit.lane_move(
                            rig.afc.lanes[lane], distance, None)))
                        self.assertStaged(rig)
                        self.assertEqual(rig.conn.position(1), 0.0)
                        self.assertEqual(rig.conn.feeds, [(0, 700.0, 25.0), (0, 155.0, 100.0)]
                                         + [(0, 10.0, 100.0)] * 8)
                        warned = self.said(rig, '', 'warning')
                        self.assertEqual(len(warned), 1)
                        self.assertIn('lane1', warned[0])

    def test_m5_a_lane_move_on_a_unit_that_stages_nothing_moves(self):
        rig = self.rig()
        rig.unit.lane_move(rig.lane, 200.0, None)
        rig.unit.lane_move(rig.lane, -50.0, None)
        self.assertAlmostEqual(rig.conn.position(0), 150.0)
        self.assertEqual(self.said(rig, '', 'warning'), [])

    def test_m13_calibration_feed_test_and_assist_are_refused(self):
        def gcmd(**values):
            return types.SimpleNamespace(
                get=lambda key, default=None: values.get(key, default),
                get_int=lambda key, default=None, **kw: values.get(key, default),
                get_float=lambda key, default=None, **kw: values.get(key, default),
                respond_info=said.append, error=RuntimeError)
        moves = {
            'bowden': lambda unit, lane: unit.calibrate_bowden(lane, 10.0, 1.0, 'gcmd'),
            'hub': lambda unit, lane: unit.calibrate_lane(lane, 1.0, 'gcmd'),
            'TD-1': lambda unit, lane: unit.calibrate_td1(lane, 10.0, 1.0, 'gcmd'),
            'feed test': lambda unit, lane: unit.cmd_AFC_ACE_FEED_TEST(gcmd(SLOT=1)),
            'assist': lambda unit, lane: unit.cmd_AFC_ACE_FEED_ASSIST(gcmd(SLOT=1, ENABLE=1)),
        }
        for name, move in moves.items():
            for lane in ('lane1', 'lane2'):
                with self.subTest(name, lane=lane):
                    said, moved, results = [], [], []
                    rig = self.rig()
                    for inner in ('_calibrate_bowden_inner', '_calibrate_hub_inner',
                                  '_calibrate_td1_inner', '_start_feed_assist'):
                        setattr(rig.unit, inner, lambda *a, **kw: moved.append(a))
                    guard = []

                    def attempt():
                        results.append(move(rig.unit, rig.afc.lanes[lane]))
                        guard.append(rig.unit._operation_active)
                    rig.run(rig.stage_only, (33.0, attempt))
                    self.assertEqual(moved, [])
                    self.assertEqual({slot for slot, _l, _v in rig.conn.feeds}, {0})
                    self.assertStaged(rig)
                    self.assertEqual(guard, [True], 'the staging lost its guard')
                    if isinstance(results[0], tuple):
                        ok, msg, dist = results[0]
                        self.assertEqual((ok, dist), (False, 0))
                        warned = self.said(rig, '', 'warning')
                        self.assertEqual(warned, [], 'the caller shows the message')
                    else:
                        (msg,) = self.said(rig, '', 'warning')
                        self.assertEqual(said, [])
                    self.assertIn('lane1', msg)

    def test_m13_assist_can_still_be_stopped(self):
        rig = self.rig()
        said = []
        off = types.SimpleNamespace(get=lambda key, default=None: default,
                                    get_int=lambda key, default=None: {'SLOT': 1, 'ENABLE': 0}[key],
                                    respond_info=said.append)
        rig.run(rig.stage_only, (33.0, lambda: rig.unit.cmd_AFC_ACE_FEED_ASSIST(off)))
        self.assertIn(1, rig.unit._assist_suppressed)
        self.assertEqual(len(said), 1)

    def test_m13_the_stagings_own_td1_capture_still_runs(self):
        rig = self.rig()
        rig.unit.insert_feed_to_toolhead = False
        rig.afc.td1_present = True
        rig.afc.function.check_for_td1_id = lambda device: (True, '')
        rig.lane.td1_when_loaded, rig.lane.td1_device_id = True, 'td1'
        rig.lane.td1_bowden_length = 100.0
        captured = []
        rig.unit._capture_td1_data_inner = lambda *a, **kw: captured.append(a) or (True, '')
        rig.unit.prep_post_load(rig.lane, 'gcmd')
        self.assertEqual(len(captured), 1)
        self.assertEqual(self.said(rig, '', 'warning'), [])

    # Moves that wait
    def test_m6_an_eject_of_another_lane_waits_for_the_staging(self):
        rig = self.rig()
        guard = []
        rig.reactor.spawn(15.0, lambda: guard.append(rig.unit._operation_active))
        rig.conn.place(1, 60.0)
        rig.afc.lanes['lane2'].loaded_to_hub = True
        staged = []

        def stage():
            rig.stage_only()
            staged.append(len(rig.conn.order))
        rig.run(stage, (10.0, lambda: rig.eject('lane2')))
        self.assertEqual(guard, [True])
        self.assertEqual(rig.conn.order[staged[0]:], [('unwind', 1, EJECT_PARKED_MM)])
        self.assertEqual(rig.unit.staged, {'lane1': True, 'lane2': False})
        self.assertEqual(rig.unit._lanes_flagged('tip_unknown'), set())
        self.assertFalse(rig.unit._operation_active)
        self.assertEqual(self.said(rig, '', 'warning'), [])
        self.assertEqual(len(self.said(rig, 'lane2 waits', 'info')), 1)

    def test_m6_an_eject_of_a_lane_queued_behind_another_staging(self):
        """Both lanes were filled: lane1 waits for the unit while lane2 stages."""
        rig = self.rig(scan=False)
        rig.lane2 = rig.afc.lanes['lane2']
        rig.run(lambda: rig.unit._stage_to_toolhead(rig.lane2),
                (0.5, rig.stage_only), (2.0, rig.eject))
        self.assertEqual([m for m in rig.conn.order if m[1] == 0], [('unwind', 0, EJECT_FULL_MM)])
        self.assertEqual(rig.conn.order[-1][:2], ('unwind', 0))
        self.assertEqual(rig.unit.staged, {'lane2': True, 'lane1': False})
        self.assertEqual(self.errors(rig), [])

    def load(self, rig, lane, seen):
        def inner(cur_lane, *a, **kw):
            seen.append((rig.reactor.now, set(rig.unit._staging),
                         cur_lane.name in rig.unit._toolhead_staged(),
                         rig.unit._operation_active))
            return True
        rig.unit._ace_load_inner = inner
        return lambda: rig.unit._ace_load_sequence(rig.afc.lanes[lane], None, gcmd='gcmd')

    def test_m7_a_load_waits_and_finds_the_lane_at_the_switch(self):
        for lane in ('lane1', 'lane2'):
            for at in (5.0, 33.0):
                with self.subTest(lane=lane, at=at):
                    rig, seen = self.rig(), []
                    rig.run(rig.stage_only, (at, self.load(rig, lane, seen)))
                    self.assertStaged(rig)
                    self.assertEqual([s[1:] for s in seen], [(set(), lane == 'lane1', True)])
                    self.assertFalse(rig.unit._operation_active)
                    self.assertEqual(self.said(rig, '', 'warning'), [])
                    self.assertEqual(self.said(rig, 'stopped by the eject'), [])

    def test_m8_a_tool_unload_of_another_lane_waits(self):
        rig = self.rig()
        lane2 = rig.afc.lanes['lane2']
        lane2.tool_loaded = True
        seen = []

        def unload():
            rig.unit.prepare_unload(lane2, None, None)
            seen.append((set(rig.unit._staging), rig.unit._operation_active))
            rig.reactor.pause(rig.reactor.now + 20.0)
            seen.append((set(rig.unit._staging), rig.unit._operation_active))
            rig.unit.finish_unload(lane2)
        rig.run(rig.stage_only, (10.0, unload))
        self.assertEqual(seen, [(set(), True)] * 2)
        self.assertFalse(rig.unit._operation_active)
        self.assertStaged(rig)

    def test_n1_the_end_of_another_move_leaves_the_stagings_guard_up(self):
        """Also when a wait has run out, and both go on side by side."""
        for finish in ('finish_unload', '_eject_lane_checked'):
            with self.subTest(finish):
                rig = self.rig()
                lane2 = rig.afc.lanes['lane2']
                rig.unit._eject_lane_inner = lambda lane, gcmd: True
                guard = []

                def other():
                    getattr(rig.unit, finish)(lane2)
                    guard.append(rig.unit._operation_active)
                rig.run(rig.stage_only, (10.0, other))
                self.assertEqual(guard, [True])
                self.assertFalse(rig.unit._operation_active)

    # After it
    def test_m9_no_poll_stages_the_lane_again(self):
        for at in (10.0, 33.0, 38.0):
            with self.subTest(at=at):
                rig = self.rig()
                polls = rig.poll_slots(0.01)
                rig.run(lambda: rig.unit.on_filament_insert(rig.lane, 'gcmd'), (at, rig.eject))
                rig.reactor.pause(rig.reactor.now + 60.0)
                self.assertGreater(len(polls), 100)
                self.assertEjected(rig)
                self.assertEqual(self.said(rig, '', 'warning'), [])

    def test_m10_the_module_writes_nothing_and_forgets_the_insert(self):
        for at in (0.3, 5.0, 10.0, 28.6, 33.0, 40.0):
            for read in (False, True):
                with self.subTest(at=at, read=read):
                    rig = self.rig(read=read)
                    rig.conn.stop_lag = 0.3
                    ended = []

                    def insert():
                        rig.unit.on_filament_insert(rig.lane, 'gcmd')
                        ended.append(rig.reactor.now)
                    rig.run(insert, (at, rig.eject))
                    self.assertEjected(rig)
                    self.assertEqual(rig.reactor.callbacks, [], 'an at-rest read was started')
                    module = rig.module
                    self.assertEqual((module._staged, module._bare, module._tagged), ({}, {}, {}))
                    self.assertEqual(rig.unit.insert_events, 0)
                    if at < 28.0 and not read:
                        self.assertEqual(rig.lane.color, '', 'dummy values on an ejected lane')
                        self.assertEqual(rig.console(), [])
                    self.assertFalse(rig.reactor.timers and rig.reactor.timers[0][1].__name__
                                     != 'tick', 'a timer was left behind')

    def test_m10_a_mid_print_insert_after_it_is_still_read(self):
        """The note that the last insert was scanned must not vouch for this one."""
        rig = self.rig()
        rig.run(lambda: rig.unit.on_filament_insert(rig.lane, 'gcmd'), (10.0, rig.eject))
        rig.afc.function.is_printing = lambda: True
        rig.reactor.callbacks.clear()
        rig.unit.on_filament_insert(rig.lane, 'gcmd')
        self.assertEqual(len(rig.reactor.callbacks), 1)

    def test_m10_no_td1_capture_of_a_lane_being_ejected(self):
        """AFC asks for one right after the insert."""
        rig = self.rig()
        rig.lane.td1_when_loaded = True
        asked = []

        def insert():
            rig.unit.on_filament_insert(rig.lane, 'gcmd')
            asked.append(rig.unit.prep_capture_td1(rig.lane, 'gcmd'))
        rig.run(insert, (10.0, rig.eject))
        self.assertIsNotNone(asked[0], 'the stepper path would run a capture')

    def test_a_staging_that_fails_starts_no_tag_watch(self):
        """AFC's own rule for a unit whose firmware reads the tags."""
        for fails in (False, True):
            with self.subTest(fails=fails):
                rig = self.rig(stage_read=False, read_on_insert=False)
                rig.unit._uses_firmware_rfid = True
                rig.unit.skip_factory_autostage = False
                watched = []
                rig.unit._watch_slot_tag = lambda *a, **kw: watched.append(a)

                def staging(lane, gcmd):
                    rig.unit.staged['lane1'] = True
                    if fails:
                        raise RuntimeError('after the feed')
                rig.unit.prep_post_load = staging
                rig.unit.on_filament_insert(rig.lane, 'gcmd')
                self.assertEqual(len(watched), 0 if fails else 1)
                self.assertEqual(rig.unit.insert_events, 1)

    def test_m1_the_hub_wizard_ends_a_staging_too(self):
        rig = self.rig()
        rig.lane.is_direct_hub = lambda: False
        rig.unit._pending_hub_calibration_lanes = ['lane1']
        rig.run(rig.stage_only,
                (10.0, lambda: rig.unit.cmd_AFC_ACE_CALIBRATE_HUB_EJECT('gcmd')))
        self.assertEjected(rig)
        self.assertEqual(rig.unit._hub_calibration_saved_lane_load_to_hub, {'lane1': True})

    def test_m11_a_staging_that_never_ends(self):
        for lane, limit in (('lane1', 60.0), ('lane2', 300.0)):
            with self.subTest(lane=lane):
                rig = self.rig()
                rig.unit._staging.add('lane1')
                rig.unit._operation_active = True
                rig.eject(lane)
                self.assertAlmostEqual(rig.reactor.now, limit, delta=1.0)
                self.assertEqual(rig.conn.order, [], 'it moved the lane anyway')
                warned = self.said(rig, '', 'warning')
                self.assertEqual(len(warned), 1)
                self.assertIn(f'{lane} was not ejected', warned[0])
                self.assertTrue(rig.unit._operation_active)
                # Once that is over an eject works again, without a wait
                rig.unit._staging.clear()
                began = rig.reactor.now
                rig.eject(lane)
                self.assertLess(rig.reactor.now - began, 20.0)
                self.assertEqual(len(rig.conn.unwinds), 1)

    def test_m11_a_staging_that_outlives_the_eject_still_ends(self):
        """It hangs for longer than the eject waits. When it comes back it must
        not feed on: AFC shows the lane as ejected."""
        rig = self.rig(scan=False)
        real = rig.unit._slot_reports_empty

        def hang(*a, **kw):
            rig.unit._slot_reports_empty = real
            rig.reactor.pause(rig.reactor.now + 100.0)
            return False
        rig.unit._slot_reports_empty = hang
        polls = rig.poll_slots(0.1)
        rig.run(lambda: rig.unit.on_filament_insert(rig.lane, 'gcmd'), (1.0, rig.eject))
        rig.reactor.pause(rig.reactor.now + 60.0)
        self.assertTrue(polls)
        self.assertEqual(rig.conn.order, [])
        self.assertEqual(rig.unit._lanes_flagged('tip_unknown'), {'lane1'})
        rig.eject()
        self.assertEjected(rig)

    def test_m11_the_same_for_a_lane_reset(self):
        """It goes to the eject itself, without prepare_unload first."""
        rig = self.rig(scan=False)
        rig.unit._staging.add('lane1')
        rig.unit.eject_lane(rig.lane, 'gcmd')
        self.assertEqual(rig.unit._staging_cancel, {'lane1'})
        self.assertEqual(rig.conn.order, [])

    def test_m11_another_lanes_staging_gets_its_own_time(self):
        rig = self.rig()
        rig.unit._staging.update(('lane1', 'lane2'))
        rig.reactor.spawn(50.0, lambda: rig.unit._staging.discard('lane1'))
        rig.reactor.spawn(200.0, lambda: rig.unit._staging.discard('lane2'))
        rig.eject()
        self.assertEqual(self.said(rig, '', 'warning'), [])
        self.assertEqual(rig.conn.order, [('unwind', 0, EJECT_PARKED_MM)])

    def test_m11_a_load_carries_on_after_its_limit(self):
        rig, seen = self.rig(), []
        rig.unit._staging.add('lane1')
        self.assertTrue(self.load(rig, 'lane2', seen)())
        self.assertAlmostEqual(seen[0][0], 300.0, delta=1.0)
        self.assertEqual(len(self.said(rig, '', 'warning')), 1)

    def test_m12_the_next_insert_stages_normally(self):
        for removed in (False, True):
            with self.subTest(removed=removed):
                rig = self.rig()
                rig.run(rig.stage_only, (33.0, rig.eject))
                if removed:
                    rig.unit.on_filament_remove(rig.lane, 'gcmd')
                rig.lane.prep_state = True
                rig.conn.moves.clear()
                rig.conn.place(0, 0.0)
                rig.conn.unwinds.clear()
                rig.conn.feeds.clear()
                rig.unit.on_filament_insert(rig.lane, 'gcmd')
                self.assertStaged(rig)
                self.assertEqual(len(rig.conn.feeds), 10)
                self.assertEqual(rig.unit._lanes_flagged('tip_unknown'), set())
                self.assertFalse(rig.unit._staging_cancel)

    def test_m12_a_lane_on_its_way_out_is_not_staged(self):
        for hub_only in (False, True):
            rig = self.rig()
            rig.unit.insert_feed_to_toolhead = not hub_only
            rig.unit._staging_cancel.add('lane1')
            rig.unit.prep_post_load(rig.lane, 'gcmd')
            self.assertEqual(rig.conn.order, [])
            self.assertEqual(self.said(rig, '', 'warning') + self.said(rig, 'stopped'), [])

    def test_m12_a_leftover_request_ends_nothing_but_a_staging(self):
        rig = self.rig()
        rig.conn.place(0, SWITCH_MM - 15.0)
        rig.unit._staging_cancel.add('lane1')
        self.assertEqual(rig.unit._feed_until_sensor(0, rig.lane, 100.0), (20.0, True))

    def test_m12_a_finished_staging_and_a_load_know_where_the_tip_is(self):
        rig = self.rig()
        rig.unit._set_lane_flag('tip_unknown', 'lane1', True)
        rig.stage_only()
        self.assertStaged(rig)
        self.assertEqual(rig.unit._lanes_flagged('tip_unknown'), set())
        rig.unit._set_lane_flag('tip_unknown', 'lane1', True)
        rig.unit._staging_cancel.add('lane1')
        rig.lane.buffer_obj = None
        rig.unit.sensor_to_gears = 0.0
        rig.unit.load_approach_speed = 25.0
        rig.unit._use_feed_assist = lambda lane: False
        rig.unit._log_delta = lambda msg: None
        extruder = types.SimpleNamespace(tool_stn=0)
        self.assertTrue(rig.unit._ace_load_sequence(rig.lane, extruder, gcmd='gcmd'))
        self.assertEqual(rig.unit._lanes_flagged('tip_unknown'), set())
        self.assertFalse(rig.unit._staging_cancel)

    def test_m12_a_removal_clears_what_a_failed_eject_left(self):
        rig = self.rig()
        rig.unit._staging_cancel.add('lane1')
        rig.unit._set_lane_flag('tip_unknown', 'lane1', True)
        self.assertEqual(rig.unit._get_eject_length(rig.lane), EJECT_FULL_MM)
        rig.unit.on_filament_remove(rig.lane, 'gcmd')
        self.assertFalse(rig.unit._staging_cancel)
        self.assertEqual(rig.unit._lanes_flagged('tip_unknown'), set())
        self.assertEqual(rig.unit._get_eject_length(rig.lane), EJECT_PARKED_MM)


class FeedEndTests(unittest.TestCase):
    """The scan ends soon after its feed does, and never before: AFC feeds the
    rest of the staging the moment the hook returns."""

    def scan(self, rig):
        ctx = ctx_for(rig.unit)
        began = rig.reactor.monotonic()
        rig.module._handle_stage_probe(rig.lane, ctx)
        self.assertFalse(rig.conn.busy(), 'handed back to AFC with the slot still moving')
        self.assertGreaterEqual(ctx['fed'] + 1.0, rig.conn.position(0))
        return ctx, rig.reactor.monotonic() - began

    def wait_calls(self, rig):
        calls = []
        real = rig.unit._wait_for_feed_complete
        rig.unit._wait_for_feed_complete = lambda *a, **kw: (calls.append(a), real(*a, **kw))[1]
        return calls

    def test_nothing_waits_on_a_feed_that_is_over(self):
        rig = Rig()
        calls = self.wait_calls(rig)
        ctx, took = self.scan(rig)
        self.assertEqual(ctx['fed'], 700.0)
        self.assertEqual(calls, [])
        # The parked poll, 28s of feed, and the checks that it is over
        self.assertLess(took, 34.0)

    def test_a_feed_that_stopped_early_is_noticed(self):
        rig = Rig()
        rig.conn.feed_faults = {1: ('partial', 300.0)}
        _ctx, took = self.scan(rig)
        self.assertLess(took, 20.0)

    def test_a_counter_that_freezes_does_not_end_a_running_feed(self):
        for seconds in (3.0, 60.0):
            with self.subTest(seconds=seconds):
                rig = Rig()
                real = rig.conn.counter

                def counter(slot, rig=rig, real=real, seconds=seconds):
                    move = rig.conn.moves.get(slot)
                    now = rig.reactor.monotonic()
                    if move and move.start + 6.0 <= now < move.start + 6.0 + seconds:
                        return 150.0
                    return real(slot)
                rig.conn.counter = counter
                self.scan(rig)

    def status_lies(self, rig, lie):
        """`lie(n)` is what the nth status reading of the feed says instead, None
        for the truth."""
        real = rig.conn.get_status
        count = []

        def status(timeout=3.0):
            if not rig.conn.feeds:
                return real(timeout)
            count.append(1)
            told = lie(len(count))
            return real(timeout) if told is None else told
        rig.conn.get_status = status

    IDLE = {'status': 'ready', 'slots': [{'status': 'ready', 'slot_status': 'ready'}] * 4}

    def slow(self):
        """The unit can feed slower than it was told, so the tag can still be on
        its way when the feed was due to be over."""
        rig = Rig(spools={NTAG: 7})
        begin = rig.conn._begin
        rig.conn._begin = lambda slot, sign, length, speed, delay=0.: begin(
            slot, sign, length, speed * 0.7, delay)
        rig.tag_at(650.0, Tag(NTAG))
        return rig

    def test_one_wrong_idle_reading_does_not_end_a_slow_feed(self):
        rig = self.slow()
        self.status_lies(rig, lambda n: self.IDLE if n % 2 else None)
        self.scan(rig)
        self.assertEqual(rig.lane.spool_id, 7, rig.console())

    def test_no_answer_is_not_an_idle_reading(self):
        rig = self.slow()

        def silent(n):
            raise mod.ACETimeoutError('no status')
        self.status_lies(rig, silent)
        self.scan(rig)
        self.assertEqual(rig.lane.spool_id, 7, rig.console())

    def test_a_status_that_never_answers_leaves_it_to_the_counter(self):
        rig = Rig()

        def silent(n):
            raise mod.ACETimeoutError('no status')
        self.status_lies(rig, silent)
        ctx, _took = self.scan(rig)
        self.assertEqual(ctx['fed'], 700.0)

    def test_a_unit_that_stays_busy_still_ends(self):
        rig = Rig()
        self.status_lies(rig, lambda n: {'status': 'busy', 'slots': []})
        ctx, took = self.scan(rig)
        self.assertEqual(ctx['fed'], 700.0)
        self.assertLess(took, 140.0)


class UnreadTagTests(unittest.TestCase):
    """A tag that was not read, for whatever reason, leaves an unknown spool:
    black, 1000g, no material, no spool id. Never the previous spool's data.

    These run AFC's whole insert, which first puts the firmware's cached record
    (the previous spool's) on the lane, so `kept` here is what the printer shows."""

    #: Whether AFC still puts the ACE's cached record on the lane. The module
    #: turns that off; UnreadTagWithCachedRecordTests runs all this with it on.
    cached = False

    def rig(self, **kw):
        rig = Rig(**kw)
        rig.firmware_knows()
        if self.cached:
            rig.unit._uses_firmware_rfid = True
        return rig

    def assertUnknownSpool(self, rig):
        wrong = {field: getattr(rig.lane, field) for field, value in BARE_LANE.items()
                 if getattr(rig.lane, field) != value}
        self.assertEqual(wrong, {}, 'the lane still carries a spool it cannot vouch for')

    def assertRecordKept(self, rig):
        self.assertEqual((rig.lane.material, rig.lane.color, rig.lane.spool_vendor),
                         ('PLA', '#003594', 'Anycubic'))

    def test_the_insert_puts_the_firmwares_record_on_the_lane_first(self):
        """What there is to keep: without the module's scan the lane wears it."""
        rig = self.rig(stage_read=False, read_on_insert=False)
        rig.insert()
        self.assertRecordKept(rig)

    def insert_twice(self, rig, when):
        """AFC starts one insert twice (seen on the printer): the second one is
        turned away by the staging claim and ends first. `when` says at which
        point of the first one's staging it lands."""
        done = []

        def again():
            if not done and when():
                done.append(True)
                rig.unit.on_filament_insert(rig.lane, 'gcmd')
        real_pause = rig.reactor.pause

        def pause(until):
            result = real_pause(until)
            if rig.lane.name in rig.unit._staging:
                again()
            return result
        rig.reactor.pause = pause
        rig.insert()
        self.assertTrue(done, 'the second insert never landed')
        self.assertTrue(any('already staging' in msg for _lvl, msg in rig.unit_log.lines))

    MOMENTS = {
        'before the scan feed': lambda rig: True,
        'during the scan feed': lambda rig: rig.conn.position(0) >= 100.0,
        'after the tag was read': lambda rig: bool(rig.lane.spool_id),
        'during the creep': lambda rig: rig.conn.position(0) >= 860.0,
    }

    def test_an_insert_started_twice_keeps_the_spool_its_tag_named(self):
        for name, when in self.MOMENTS.items():
            with self.subTest(name):
                rig = self.rig(spools={NTAG: 7})
                rig.tag_at(300.0, Tag(NTAG))
                real = rig.module._insert_read

                def at_rest(lane, mark, rig=rig, real=real):
                    # The feed has turned the tag away from the reader
                    rig.chip.tags = []
                    real(lane, mark)
                rig.module._insert_read = at_rest
                self.insert_twice(rig, lambda rig=rig, when=when: when(rig))
                self.assertEqual(rig.lane.spool_id, 7, rig.console())
                self.assertFalse(any('unknown spool' in msg for msg in rig.console()),
                                 rig.console())

    def test_an_insert_started_twice_without_a_tag_ends_unknown(self):
        for name in ('before the scan feed', 'during the scan feed', 'during the creep'):
            with self.subTest(name):
                rig = self.rig()
                self.insert_twice(rig, lambda rig=rig, w=self.MOMENTS[name]: w(rig))
                self.assertUnknownSpool(rig)
                self.assertEqual(len([m for m in rig.console() if 'unknown spool' in m]), 1,
                                 rig.console())

    def tagged(self):
        rig = self.rig(spools={NTAG: 7})
        rig.chip.tags = [Tag(NTAG)]
        rig.insert()
        self.assertEqual(rig.lane.spool_id, 7)
        rig.chip.tags = []
        return rig

    def at_rest_again(self, rig):
        rig.module._handle_post_insert(rig.lane)
        while rig.reactor.callbacks:
            rig.reactor.callbacks.pop(0)(rig.reactor.monotonic())

    def test_a_later_miss_never_undoes_a_tag_read_in_the_same_insert(self):
        rig = self.tagged()
        self.at_rest_again(rig)
        self.assertEqual(rig.lane.spool_id, 7)
        self.assertTrue(any('keeps spool 7' in msg for msg in rig.console()), rig.console())

    def test_a_second_miss_mid_print_never_undoes_the_first_read(self):
        """Nothing is staged mid-print, so both starts get an at-rest read."""
        rig = self.mid_print(spools={NTAG: 7})
        rig.chip.tags = [Tag(NTAG)]
        rig.insert()
        self.assertEqual(rig.lane.spool_id, 7)
        rig.chip.tags = []
        self.at_rest_again(rig)
        self.assertEqual(rig.lane.spool_id, 7)

    def test_the_next_insert_does_not_inherit_the_last_ones_tag(self):
        """Mid-print, so only the at-rest read runs, and it misses."""
        rig = self.tagged()
        rig.afc.function.is_printing = lambda: True
        rig.insert()
        self.assertUnknownSpool(rig)

    def overwritten(self, change):
        rig = self.rig(spools={NTAG: 7})
        rig.chip.tags = [Tag(NTAG)]
        rig.scan()
        self.assertEqual(rig.lane.spool_id, 7)
        change(rig)
        rig.module._handle_post_insert(rig.lane)
        return rig

    def test_the_tags_spool_is_set_again_when_afc_wrote_over_it(self):
        def cached(rig):
            rig.lane.color = '#003594'
        def cleared(rig):
            rig.afc.spool.clear_values(rig.lane, cancel_lookups=False)
        for change in (cached, cleared):
            with self.subTest(change.__name__):
                calls = []
                def spy(rig, change=change):
                    change(rig)
                    real = rig.afc.spool.set_spoolID
                    rig.afc.spool.set_spoolID = lambda lane, sid, **kw: (
                        calls.append(sid), real(lane, sid, **kw))[1]
                rig = self.overwritten(spy)
                self.assertEqual(calls, [7])
                self.assertEqual(rig.lane.spool_id, 7)

    def test_the_tags_spool_does_not_replace_what_the_user_set(self):
        rig = self.overwritten(lambda rig: self.set_by_hand(rig, spool_id=12))
        self.assertEqual(rig.lane.spool_id, 12)

    def test_the_tags_spool_is_not_put_on_a_lane_that_was_emptied(self):
        def out(rig):
            rig.lane.prep_state = False
            rig.afc.spool.clear_values(rig.lane, cancel_lookups=False)
        self.assertIsNone(self.overwritten(out).lane.spool_id)

    def test_t1_a_dead_feed_says_the_tag_could_not_be_read(self):
        rig = self.rig()
        rig.conn.feed_faults = {1: 'dead'}
        rig.insert()
        self.assertUnknownSpool(rig)
        console = '\n'.join(rig.console())
        self.assertIn('could not be read', console)
        self.assertNotIn('no tag', console)

    def test_spool_that_turned_before_the_first_poll_was_not_looked_at(self):
        """The reply is lost and the reader sits idle for the 4s it is waited
        for. The rest of the scan is under a full turn, so it proves nothing."""
        rig = self.rig()
        rig.conn.feed_faults = {1: 'lost_reply'}
        rig.insert()
        self.assertUnknownSpool(rig)
        console = '\n'.join(rig.console())
        self.assertIn('could not be read', console)
        self.assertNotIn('no tag', console)

    def test_a_scan_vouches_for_the_register_commands(self):
        """One failed at-rest read after good scans is a failed read, not a
        firmware that has no register commands and is never asked again."""
        rig = self.rig()
        rig.insert()
        rig.conn.drop_reply = lambda n, method, reg: True
        self.assertIn('error', rig.module.read_lane(rig.lane, 0.5))
        self.assertIsNone(rig.module._unit_blocked(rig.unit))

    def test_t2_a_reader_lost_early_leaves_an_unknown_spool(self):
        rig = self.rig()
        rig.lose_reader_at(200.0)
        rig.insert()
        self.assertUnknownSpool(rig)

    def test_t3_a_reader_busy_with_the_other_lane_leaves_an_unknown_spool(self):
        rig = self.rig()
        rig.module._busy.add((rig.unit.name, 0))
        rig.insert()
        self.assertUnknownSpool(rig)

    def test_t4_two_tags_at_once_leave_an_unknown_spool(self):
        rig = self.rig()
        rig.chip.capture = False
        rig.chip.tags = [Tag(NTAG), Tag('04112233445566')]
        rig.insert()
        self.assertTrue(any('two tags answered at once' in msg for msg in rig.console()),
                        rig.console())
        self.assertUnknownSpool(rig)

    def test_t5_a_scan_too_short_for_a_full_turn_leaves_an_unknown_spool(self):
        rig = self.rig(stage_scan_dist=400.0)
        rig.insert()
        self.assertEqual(rig.conn.feeds[0], (0, 400.0, 25.0))
        self.assertUnknownSpool(rig)

    def restage(self, rig):
        """`lane1 is loaded but not staged, staging it to the hub`: straight to
        the staging, with no insert around it and no post_insert after it."""
        stale(rig.lane)
        rig.unit.prep_post_load(rig.lane, 'gcmd')
        rig.run_out()

    def test_t6_a_restage_that_finds_no_tag_leaves_an_unknown_spool(self):
        rig = self.rig()
        self.restage(rig)
        self.assertUnknownSpool(rig)

    def test_t6_a_restage_that_loses_the_reader_leaves_an_unknown_spool(self):
        rig = self.rig()
        rig.lose_reader_at(200.0)
        self.restage(rig)
        self.assertUnknownSpool(rig)

    def test_t7_remember_spool_keeps_the_data_however_the_read_failed(self):
        for case in ('no tag', 'dead feed', 'reader lost', 'reader busy'):
            with self.subTest(case=case):
                rig = self.rig()
                rig.lane.remember_spool = True
                rig.lane.spool_id = 41
                if case == 'dead feed':
                    rig.conn.feed_faults = {1: 'dead'}
                elif case == 'reader lost':
                    rig.lose_reader_at(200.0)
                elif case == 'reader busy':
                    rig.module._busy.add((rig.unit.name, 0))
                rig.insert()
                self.assertEqual(rig.lane.spool_id, 41)
                self.assertNotEqual(rig.lane.color, mod.BARE_COLOR)
                if self.cached:
                    self.assertRecordKept(rig)

    def test_t8_a_tag_that_reads_gets_its_spool(self):
        rig = self.rig(spools={NTAG: 7})
        rig.tag_at(200.0, Tag(NTAG))
        rig.insert()
        self.assertEqual(rig.lane.spool_id, 7)
        self.assertNotEqual(rig.lane.color, mod.BARE_COLOR)
        self.assertEqual(rig.unit.staged, {'lane1': True})

    def test_t9_the_insert_tag_watch_does_not_refill_the_lane(self):
        """The record was not there when AFC asked, so AFC keeps asking for 60s
        and would apply it when it turns up."""
        rig = self.rig()
        rig.firmware_knows(rfid=1)
        ran = []
        real = rig.unit._wait_for_ace_ready
        rig.unit._wait_for_ace_ready = lambda *a, **kw: (ran.append(1), rig.firmware_knows(),
                                                         real(*a, **kw))[-1]
        rig.insert()
        self.assertTrue(ran)
        self.assertEqual(rig.conn.records[0]['rfid'], 2)
        self.assertUnknownSpool(rig)

    def restart(self, rig):
        """AFC's connect step, on a lane already restored from AFC's saved
        data: it reads each slot's cached record and applies it."""
        rig.unit._slot_inventory = [{} for _ in range(4)]
        if rig.unit._uses_firmware_rfid:                    # _sync_inventory
            rig.unit._refresh_slot_inventory(0)
        rig.unit._slot_inventory[0]['status'] = 'ready'
        rig.unit._sync_slot_loaded_state()
        rig.module._handle_connected(rig.unit, False)
        # PREP's system_Test, which applies whatever the inventory holds
        type(rig.unit)._sync_slot_loaded_state.__globals__['apply_filament_defaults'](
            rig.lane, rig.unit._slot_inventory[0])

    def test_t9_a_restart_leaves_an_unknown_spool_as_it_was(self):
        """User decision 2026-12-22: after a restart a lane shows what it
        showed before, not what the ACE last recognised."""
        rig = self.rig()
        rig.insert()
        self.assertUnknownSpool(rig)
        self.restart(rig)
        self.assertUnknownSpool(rig)

    def test_t9_a_restart_leaves_a_known_spool_as_it_was(self):
        rig = self.rig()
        before = {'spool_id': 7, 'material': 'PETG', 'color': '#ff8800', 'weight': 640,
                  'extruder_temp': 245, 'bed_temp': 80, 'spool_vendor': 'Prusament'}
        for field, value in before.items():
            setattr(rig.lane, field, value)
        self.restart(rig)
        self.assertEqual({field: getattr(rig.lane, field) for field in before}, before)


    def test_an_insert_does_not_ask_the_ace_for_its_record(self):
        """That query is what times out for 3s and makes AFC start the insert twice."""
        rig = self.rig()
        asked = []
        real = rig.conn.get_filament_info
        rig.conn.get_filament_info = lambda *a, **kw: (asked.append(a), real(*a, **kw))[1]
        rig.insert()
        self.assertEqual(asked, [])

    def test_a_tag_spoolman_does_not_know_does_not_show_the_previous_spool(self):
        rig = self.rig()
        rig.chip.tags = [Tag(NTAG)]
        rig.insert()
        self.assertTrue(any('not linked' in msg for msg in rig.console()), rig.console())
        self.assertIsNone(rig.lane.spool_id)
        self.assertNotEqual(rig.lane.color, '#003594')
        self.assertNotEqual(rig.lane.spool_vendor, 'Anycubic')

    def test_t10_a_mid_print_insert_that_reads_no_tag_leaves_an_unknown_spool(self):
        """User decision 2026-12-22. No staging feed runs during a print, so
        the at-rest read is the only one, and it usually misses."""
        rig = self.rig()
        rig.afc.function.is_printing = lambda: True
        rig.insert()
        self.assertEqual(rig.conn.feeds, [])
        self.assertTrue(any('the spool was not moved' in msg for msg in rig.console()),
                        rig.console())
        self.assertUnknownSpool(rig)

    def mid_print(self, **kw):
        rig = self.rig(**kw)
        rig.afc.function.is_printing = lambda: True
        return rig

    def set_by_hand(self, rig, **fields):
        """AFC's own SET_ commands: each counts the lane's generation up."""
        rig.lane._spool_request_generation += 1
        for field, value in fields.items():
            setattr(rig.lane, field, value)

    def test_t10_a_unit_that_stays_busy_or_a_read_that_fails_leaves_an_unknown_spool(self):
        with self.subTest('busy'):
            rig = self.mid_print()
            rig.unit._operation_active = True
            rig.insert()
            self.assertUnknownSpool(rig)
        with self.subTest('exception'):
            rig = self.mid_print()
            rig.module.read_lane = lambda *a: 1 / 0
            rig.insert()
            self.assertUnknownSpool(rig)
        with self.subTest('reader not answering, first read on this connection'):
            rig = self.mid_print()
            rig.conn.drop_reply = lambda n, method, reg: True
            rig.insert()
            self.assertUnknownSpool(rig)

    def test_t10_only_the_neighbours_tag_leaves_an_unknown_spool(self):
        rig = self.mid_print(spools={NTAG: 7})
        rig.chip.tags = [Tag(NTAG)]
        rig.afc.lanes['lane2'].spool_id = 7
        rig.insert()
        self.assertUnknownSpool(rig)

    def test_a_spool_set_by_hand_while_the_read_waits_is_kept(self):
        """The at-rest read can wait 90s for the unit. The user can have put the
        lane right in that time."""
        for by_hand in ({'spool_id': 12}, {'material': 'PETG', 'color': '#ff8800'}):
            with self.subTest(by_hand=by_hand):
                rig = self.mid_print()
                rig.unit._operation_active = True
                rig.conn._schedule(20.0, lambda rig=rig, by_hand=by_hand:
                                   self.set_by_hand(rig, **by_hand))
                real = rig.module._unit_idle
                rig.module._unit_idle = lambda unit, rig=rig, real=real: (rig.conn._sync(),
                                                                          real(unit))[1]
                rig.insert()
                for field, value in by_hand.items():
                    self.assertEqual(getattr(rig.lane, field), value, field)
                self.assertTrue(any('set by hand' in msg for msg in rig.console()
                                    if 'the lane keeps' in msg), rig.console())

    def test_a_spool_set_by_hand_during_the_scan_is_kept(self):
        rig = self.rig()
        done = []

        def correct_it():
            if not done and rig.conn.position(0) >= 300.0:
                done.append(self.set_by_hand(rig, spool_id=12))
            return False
        rig.chip.arriving.append((correct_it, None))
        rig.insert()
        self.assertEqual(rig.lane.spool_id, 12)

    def test_a_spool_id_spoolman_did_not_know_is_not_a_correction(self):
        """AFC counts the command, but nothing was set."""
        rig = self.mid_print()
        rig.unit._operation_active = True
        real = rig.module._unit_idle
        rig.module._unit_idle = lambda unit: (self.set_by_hand(rig), real(unit))[1]
        rig.insert()
        self.assertUnknownSpool(rig)

    def test_afcs_own_tag_watch_is_not_a_correction(self):
        """It puts the firmware's cached record on the lane while the read waits."""
        rig = self.mid_print()
        rig.unit._operation_active = True
        real = rig.module._unit_idle
        rig.module._unit_idle = lambda unit: (setattr(rig.lane, 'color', '#123456'),
                                              real(unit))[1]
        rig.insert()
        self.assertUnknownSpool(rig)

    def test_a_correction_after_the_scan_survives_the_end_of_the_insert(self):
        rig = self.rig()
        ctx = rig.scan()
        self.assertTrue(ctx['done'])
        self.assertUnknownSpool(rig)
        self.set_by_hand(rig, spool_id=12)
        rig.module._handle_post_insert(rig.lane)
        self.assertEqual(rig.lane.spool_id, 12)

    def test_a_spool_that_is_out_again_gets_no_dummy_values(self):
        with self.subTest('during the scan'):
            rig = self.rig()
            rig.lose_reader_at(200.0)
            rig.unit._slot_reports_empty = lambda slot: bool(rig.conn.feeds)
            stale(rig.lane)
            ctx = rig.scan()
            self.assertTrue(ctx['removed'])
            self.assertEqual(rig.lane.spool_id, STALE_LANE['spool_id'])
        with self.subTest('mid-print'):
            rig = self.mid_print()
            rig.module._read_and_apply = lambda lane, *a: (setattr(lane, 'prep_state', False),
                                                           ('no tag', False))[1]
            rig.insert()
            self.assertNotEqual(rig.lane.color, mod.BARE_COLOR)
            if self.cached:
                self.assertRecordKept(rig)

    @staticmethod
    def about_the_tag(rig):
        return [(lvl, msg) for lvl, msg in rig.log.lines
                if lvl != 'debug' and (NTAG in msg or 'unknown spool' in msg)]

    def assertDownWarning(self, rig, outcome='lane set to an unknown spool'):
        """The one line of it, a warning, and nothing else about the tag."""
        self.assertEqual(self.about_the_tag(rig), [
            ('warning', f"ACE UID: lane1: tag {NTAG} was read, but Spoolman can't be reached; "
                        f"{outcome}")])

    def spoolman_down(self, where):
        rig = self.mid_print() if where == 'mid-print' else self.rig()
        rig.afc.moonraker.state = 'down'
        if where == 'during the feed':
            rig.tag_at(300.0, Tag(NTAG))
        else:
            rig.chip.tags = [Tag(NTAG)]
        return rig

    WHERE = ('parked', 'during the feed', 'mid-print')

    def test_a_tag_read_while_spoolman_is_down_leaves_an_unknown_spool(self):
        for where in self.WHERE:
            with self.subTest(where):
                rig = self.spoolman_down(where)
                rig.insert()
                self.assertUnknownSpool(rig)
                self.assertDownWarning(rig)

    def test_a_tag_read_while_spoolman_is_down_is_still_known_as_this_slots(self):
        """The reader is shared: the other lane has to go on ignoring this tag."""
        for where in self.WHERE:
            with self.subTest(where):
                rig = self.spoolman_down(where)
                rig.insert()
                self.assertEqual(rig.module._sibling_uid(rig.unit, 1)[1], NTAG)
                self.assertEqual(rig.unit._slot_inventory[0]['uid'], NTAG)

    def test_spoolman_down_keeps_what_an_unread_tag_keeps(self):
        for where in self.WHERE:
            with self.subTest(where):
                rig = self.spoolman_down(where)
                stale(rig.lane)
                rig.lane.remember_spool = True
                rig.insert()
                self.assertEqual(rig.lane.spool_id, STALE_LANE['spool_id'])
                self.assertDownWarning(rig, 'the lane keeps its spool (remember_spool is on)')

    def test_spoolman_that_goes_down_after_naming_the_tag(self):
        """AFC asks for the spool's data itself, and warns itself when it can't."""
        for where in self.WHERE:
            with self.subTest(where):
                rig = self.spoolman_down(where)
                rig.afc.moonraker.state = 'ok'
                rig.afc.moonraker.spools[NTAG] = 7
                rig.afc.spool.set_spoolID = lambda lane, spool_id, gcmd=None: False
                rig.insert()
                self.assertUnknownSpool(rig)
                self.assertEqual([lvl for lvl, _msg in self.about_the_tag(rig)], ['info'])

    def test_one_outage_says_nothing_about_the_next_insert(self):
        for before in ('insert', 'read by hand'):
            with self.subTest(before):
                rig = self.spoolman_down('parked')
                if before == 'insert':
                    rig.insert()
                else:
                    rig.module.read_and_apply(rig.lane, 0, True, 'gcmd')
                rig.afc.moonraker.state = 'ok'
                rig.afc.moonraker.spools[NTAG] = 7
                rig.insert()
                self.assertEqual(rig.lane.spool_id, 7)

    def test_firmware_without_register_commands_keeps_the_aces_own_read(self):
        """There the ACE's own tag read is the only source the lane has."""
        for printing in (False, True):
            with self.subTest(printing=printing):
                rig = self.rig()
                rig.afc.function.is_printing = lambda printing=printing: printing
                rig.conn.device_info = {'firmware': 'V1.1.31'}
                rig.module._handle_connected(rig.unit, False)
                rig.insert()
                self.assertRecordKept(rig)

    def test_an_unread_insert_leaves_one_console_line(self):
        for case in ('no tag', 'dead feed', 'reader lost', 'reader busy', 'not ready',
                     'mid-print'):
            with self.subTest(case=case):
                rig = self.mid_print() if case == 'mid-print' else self.rig()
                if case == 'dead feed':
                    rig.conn.feed_faults = {1: 'dead'}
                elif case == 'reader lost':
                    rig.lose_reader_at(200.0)
                elif case == 'reader busy':
                    rig.module._busy.add((rig.unit.name, 0))
                elif case == 'not ready':
                    rig.unit._wait_for_ace_ready = lambda *a, **kw: False
                rig.insert()
                self.assertUnknownSpool(rig)
                lines = rig.console()
                self.assertEqual(len(lines), 1, lines)
                self.assertEqual('no tag found' in lines[0], case == 'no tag', lines)
                self.assertEqual('could not be read' in lines[0], case != 'no tag', lines)


class UnreadTagWithCachedRecordTests(UnreadTagTests):
    """The same with AFC writing the ACE's cached record on the lane, as on a
    unit whose switch something else turned back on: the module's own guards have
    to hold without it."""
    cached = True
    # What only the switch can give
    test_t9_a_restart_leaves_an_unknown_spool_as_it_was = None
    test_t9_a_restart_leaves_a_known_spool_as_it_was = None
    test_an_insert_does_not_ask_the_ace_for_its_record = None
    test_a_tag_spoolman_does_not_know_does_not_show_the_previous_spool = None


class WhoReadsTheTagsTests(unittest.TestCase):
    """AFC's `_uses_firmware_rfid` is off exactly while this module reads the
    unit's tags."""

    def test_off_with_the_module_before_the_unit_connects(self):
        self.assertFalse(Rig().unit._uses_firmware_rfid)
        self.assertTrue(StagingAce._uses_firmware_rfid, 'other units must not be touched')

    def test_left_alone_when_the_module_reads_nothing_by_itself(self):
        self.assertTrue(Rig(stage_read=False, read_on_insert=False).unit._uses_firmware_rfid)
        self.assertFalse(Rig(stage_read=False).unit._uses_firmware_rfid)

    def test_left_alone_with_the_factory_identify_on(self):
        rig = Rig()
        rig.unit._uses_firmware_rfid = True
        rig.unit.skip_factory_autostage = False
        rig.module._handle_ready()
        rig.module._handle_connected(rig.unit, False)
        self.assertTrue(rig.unit._uses_firmware_rfid)

    def test_a_unit_without_register_commands_reads_its_own(self):
        rig = Rig()
        patched = rig.conn.device_info
        rig.conn.device_info = {'firmware': 'V1.1.31'}
        rig.printer_event('afc_ace:connected', rig.unit, False)
        self.assertTrue(rig.unit._uses_firmware_rfid)
        # Flashed since
        rig.conn.device_info = patched
        rig.printer_event('afc_ace:connected', rig.unit, True)
        self.assertFalse(rig.unit._uses_firmware_rfid)

    def test_other_kinds_of_unit_are_left_alone(self):
        rig = Rig()
        other = types.SimpleNamespace(name='BT', _uses_firmware_rfid=True,
                                      skip_factory_autostage=True, _ace=None)
        rig.afc.units['BT'] = other
        rig.module._handle_ready()
        self.assertTrue(other._uses_firmware_rfid)
        rig.module._handle_connected(other, False)
        self.assertTrue(other._uses_firmware_rfid)


if __name__ == '__main__':
    unittest.main()
