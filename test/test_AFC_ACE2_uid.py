"""AFC_ACE2_uid: an ACE 2 spool's tag UID, read over the MFRC522 register
commands, sets the lane's Spoolman spool."""

import importlib.util
import inspect
import json
import os
import pathlib
import re
import struct
import tempfile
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

    def settle(self, slot, complete=False):
        """Bank what the move did; `complete` runs it out to its full length."""
        if slot in self._moving:
            did = self._moving[slot][0] if complete else self._moved(slot)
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
    def __init__(self):
        self.now = 0.
        self.callbacks = []

    def monotonic(self):
        return self.now

    def pause(self, until):
        self.now = max(self.now, until)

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
        self._ace.settle(slot, complete=True)
        return True

    def _slot_reports_empty(self, slot, confirm=3, pause=0.15):
        return slot in self.empty_slots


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

    def test_a_scan_too_short_to_turn_the_spool_once_cannot_call_a_lane_bare(self):
        """`swept` is the claim that a tag of ours would have faced the antenna.
        Under one revolution the tag can simply have stayed on the far side the
        whole way, so the lane is left as it was and the log says why - the read
        attempt is still worth making, the verdict is not."""
        m, unit, afc, conn, chips = build(stage=True, stage_scan_dist=300.0)
        lane = afc.lanes['lane1']
        lane.spool_id = 11
        ctx = self.probe(m, afc, unit)
        self.assertEqual(conn.feeds, [(0, 300.0, 25.0)])
        self.assertEqual(ctx['fed'], 300.0)
        self.assertEqual(lane.spool_id, 11)                # not cleared
        self.assertTrue(any('under one spool revolution' in msg
                            for _l, msg in afc.logger.lines), afc.logger.lines)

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
        self.assertEqual(unit.waited_feeds, [(0, SCAN_MM, 25.0)])
        self.assertTrue(any('no tag answered' in msg and 'lane left bare' in msg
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
        The watch reads the slot's fed counter every stage_progress_interval and
        needs three stalled readings, so it ends the poll a few seconds after
        the feed itself does.
        """
        m, unit, afc, conn, chips = build(stage=True)
        ctx = self.probe(m, afc, unit)
        self.assertEqual(ctx['fed'], SCAN_MM)
        # 750mm at 25mm/s runs 30s, and three stalled 2s checks follow it
        self.assertGreater(m.reactor.now, 29.0)
        self.assertLess(m.reactor.now, 40.0)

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
        self.assertTrue(any('no tag answered' in msg
                            and 'lane left bare and its filament data cleared'
                                ' to an unknown spool' in msg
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
        """`lane left bare and its filament data cleared` has to be true when it
        prints. It was not: the line went out at sweep end and the clear ran at
        post_insert (PLAN §32)."""
        m, unit, afc, conn, chips = self.bare()
        lane = afc.lanes['lane1']
        seen = {}
        real = afc.logger.info

        def record(msg, *a, **kw):
            if 'lane left bare' in msg:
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
                            and 'lane left bare and its filament data cleared'
                                ' to an unknown spool' in msg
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
                            and 'lane left bare and its filament data cleared'
                                ' to an unknown spool' in msg
                            for lvl, msg in afc.logger.lines if lvl == 'info'),
                        afc.logger.lines)

    def test_two_tags_answering_at_once_clears_nothing(self):
        m, unit, afc, conn, chips = self.bare(tags_r0=[Tag(NTAG), Tag('04112233445566')])
        chips[0].capture = False
        self.insert(m, afc, unit)
        self.assertStale(afc.lanes['lane1'])
        self.assertTrue(any('two tags answered at once' in msg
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
        self.assertTrue(any(lvl == 'debug' and 'counts as a full sweep' in msg
                            for lvl, msg in afc.logger.lines), afc.logger.lines)
        self.assertTrue(any(lvl == 'info' and 'no tag answered' in msg
                            for lvl, msg in afc.logger.lines), afc.logger.lines)
        self.assertEqual([msg for lvl, msg in afc.logger.lines
                          if lvl in ('warning', 'error')], [], afc.logger.lines)

    def test_a_reader_lost_before_one_revolution_clears_nothing(self):
        m, unit, afc, conn, chips = self.bare()
        self.lose_reader_from(conn, 200.0)
        ctx = self.insert(m, afc, unit)
        self.assertStale(afc.lanes['lane1'])
        self.assertLess(ctx['fed'], mod.SPOOL_REVOLUTION_MM)
        self.assertTrue(ctx['done'])
        self.assertTrue(any(lvl == 'warning' and 'stopped answering' in msg
                            and 'keeps its filament data' in msg
                            for lvl, msg in afc.logger.lines), afc.logger.lines)
        self.assertEqual([msg for lvl, msg in afc.logger.lines if lvl == 'error'], [])

    def test_a_reader_lost_past_a_revolution_on_a_silent_counter_clears_nothing(self):
        """The credit is biased high for the head switch; a bare verdict needs
        the opposite bias. With no counter reading at the moment the reader was
        lost, nothing says how far the spool turned under a polling reader."""
        m, unit, afc, conn, chips = self.bare(bowden=600.0, stage_scan_dist=0.0)
        self.lose_reader_from(conn, 640.0)
        real = m._feed_length
        m._feed_length = lambda unit, slot: (None if conn.counter(0) >= 640.0
                                             else real(unit, slot))
        ctx = self.insert(m, afc, unit)
        self.assertStale(afc.lanes['lane1'])
        self.assertTrue(ctx['done'])
        self.assertTrue(any(lvl == 'warning' and 'could not confirm' in msg
                            for lvl, msg in afc.logger.lines), afc.logger.lines)

    def test_a_reader_lost_early_on_a_stale_counter_clears_nothing(self):
        """The counter holds the previous move's distance until this move
        overwrites it. A reading over what the commanded speed could have fed
        in the time is that, not a sweep."""
        m, unit, afc, conn, chips = self.bare()
        self.lose_reader_from(conn, 100.0)
        real = m._feed_length
        m._feed_length = lambda unit, slot: (650.0 if conn.counter(0) >= 100.0
                                             else real(unit, slot))
        self.insert(m, afc, unit)
        self.assertStale(afc.lanes['lane1'])
        self.assertTrue(any(lvl == 'warning' and 'could not confirm' in msg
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

    def test_a_scan_that_never_ran_clears_nothing(self):
        m, unit, afc, conn, chips = self.bare()
        m._busy.add((unit.name, 0))
        self.insert(m, afc, unit)
        self.assertStale(afc.lanes['lane1'])

    def test_a_spool_pulled_back_out_clears_nothing(self):
        m, unit, afc, conn, chips = self.bare()
        unit.empty_slots = {0}
        self.insert(m, afc, unit)
        self.assertStale(afc.lanes['lane1'])

    def test_a_parked_read_that_saw_nothing_clears_nothing(self):
        """A mid-print insert: no staging feed ever happens, so the spool was
        never turned and silence means nothing (PLAN §1, §21.9)."""
        m, unit, afc, conn, chips = self.bare()
        lane = afc.lanes['lane1']
        lane._afc_tag_watch = self.watch
        m._handle_post_insert(lane)
        m.reactor.callbacks[0](0.)
        self.assertStale(lane)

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
        self.assertTrue(any('lane left bare' in msg and 'cleared' not in msg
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
        """The verdict is per-insert. A spool swapped in after a bare one keeps
        its record even though the scan that would confirm it never runs - the
        post_insert re-check must answer to this insert's scan, not the last
        one's."""
        m, unit, afc, conn, chips = self.bare()
        lane = afc.lanes['lane1']
        self.probe(m, afc, unit)                                   # bare, cleared, no post_insert
        stale(lane)                                                # a new spool, with a record
        m._busy.add((unit.name, 0))                                # this one never scans
        self.insert(m, afc, unit)
        for field, value in STALE_LANE.items():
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
        bare = [msg for msg in self.at(afc, 'info') if 'lane left bare' in msg]
        self.assertEqual(len(bare), 1, afc.logger.lines)
        self.assertIn('no tag answered across', bare[0])
        self.assertIn(f'{SCAN_MM:.0f}mm of staging', bare[0])
        self.assertIn(f'scanned {SCAN_MM:.0f}mm of {STAGING_MM:.0f}mm', bare[0])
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


if __name__ == '__main__':
    unittest.main()
