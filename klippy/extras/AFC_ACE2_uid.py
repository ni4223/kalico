# Read the chip UID of each ACE 2 Pro spool tag and set the lane's Spoolman spool
#
# Setup, options and troubleshooting: docs/Creator5_ACE_Tag_UID.md
#
# The ACE never reports a tag's UID, so this module reads it itself through the
# MFRC522 register commands of the AFC ACE 2 Pro firmware (AFC_ACE2PRO.bin,
# opcodes 0x50-0x52), asks Spoolman which spool the tag is linked to and sets
# that spool on the lane. Stock and OpenCubic firmware have no register
# commands, so nothing is sent to a unit whose get_info firmware string is not
# the AFC one (AFCACE2PRO).
#
# A parked tag only answers if it happens to sit on the antenna, so the read
# that matters runs *across the insert's staging feed*: AFC_ACE's
# `afc_ace:stage_probe_begin` fires before that feed and lets a listener own it.
# This module takes the reader, feeds the slot itself at a slow scan speed while
# polling for a UID, stops on the first hit and reports the distance fed, so AFC
# stages only the remainder and the filament travels no further than it would
# have. That window is only long enough to sweep a full spool's circumference
# when the unit runs `skip_factory_autostage: True`, which also turns the
# firmware's own tag identify off for good:
#
#   *** With skip_factory_autostage: True the ACE no longer identifies tags at  *
#   *** all, so Spoolman is the only source of material, colour and temps. A    *
#   *** spool whose tag is not linked in Spoolman gets a bare lane.             *
#
# An insert whose tag is not read, for whatever reason, ends as an unknown
# spool: black, 1000g, no material, no spool id. The previous spool's data is
# never kept because a read failed. A tag that was read while Spoolman can't be
# reached ends the same way. Three things are left alone: a lane with
# `remember_spool` on, a spool the user set by hand while the read was running,
# and a unit whose firmware has no register commands.
#
# The distance handed back to AFC is the most that can have moved. AFC feeds the
# rest blind, so too little sends filament past the head switch; too much only
# costs its stepped approach. While the scan feeds, the module watches the head
# switch itself and stops there.
#
# A mid-print insert never reaches the staging feed (AFC_ACE._stage_to_toolhead
# returns early while printing), so `afc_ace:post_insert` stays registered as
# the only hook there - as an at-rest read it will usually miss, and it says so.
#
# The lookup is Spoolman's own: POST /v1/tag/scan (Spoolman 0.27+, native tags)
# through Moonraker's Spoolman proxy. Spoolman resolves the UID and answers with
# the linked spool or filament; nothing is matched here, and the `card_uids`
# extra field is deliberately not used. An older Spoolman has no tag API and is
# reported as such.
#
#   [AFC_ACE2_uid]
#   #stage_read: True           # read across the insert's staging feed
#   #stage_parked_seconds: 0.5  # poll before any motion (identify is off, so
#                               # nothing has turned the spool - keep it short)
#   #stage_speed: 25            # mm/s for the scan feed
#   #stage_scan_dist: 700       # mm the slow scan may feed before it hands the
#                               # rest of the staging back to AFC (one spool
#                               # revolution is 314-628mm; 0 = no cap)
#   #stage_poll_interval: 0.1   # reader polls while the scan feed runs
#   #read_on_insert: True       # also read after a mid-print insert
#   #insert_read_seconds: 4     # keep polling this long after the ACE is idle
#
#   ACE_READ_UID LANE=lane1 [SECONDS=10] [APPLY=0]
#
# The MFRC522 driver below is the UID part of AFC_rfid_readers.py and the
# register link of AFC_ACE2_rfid.py from J0eB0l's AFC-Klipper-Add-On fork
# (BridgeBox branches, GPLv3).
#
# ---------------------------------------------------------------------------
# KNOWN DEFECTS AND LIMITATIONS - read this before trusting a read
# ---------------------------------------------------------------------------
# Written down because they are real, reproduced, and not fixed. None of them
# are theoretical.
#
# BROKEN
#
# 1. A *parked* read cannot be attributed, and is applied anyway. Each reader
#    serves two bays through one coil, so a tag that answers before any motion
#    may belong to either of them. On 2026-12-21 two inserts applied each
#    other's spools this way. Every guard below abstains in the state that
#    produced it:
#      - `_sibling_uid` returns before it consults any remembered UID unless the
#        sibling lane is at `prep_state`, so an *ejected* neighbour bypasses the
#        exclusion entirely. The occupancy question it should be asking the unit
#        instead (`_slot_reports_empty(slot ^ 1)`) is not wired up.
#      - the remembered UIDs say nothing about a tag nothing has read yet, which
#        is every first-ever insert on a lane pair.
#      - a spool moved between the two bays of a pair while Klipper is off makes
#        the remembered UID actively wrong: it halts the tag that is now ours and
#        lets the other one answer. Nothing detects the swap.
#    The fix is to treat a parked UID as a *candidate* and corroborate it with a
#    sweep read before applying it. It is not built. A sweep read is attributable
#    (only our bay moves); a parked one never is.
#
# 2. A move on the slot that is not ours, while the scan runs or brakes, can
#    still make the credit too small: the time ceiling only covers our own feed.
#    AFC_ACE.py therefore refuses other moves on a unit that is staging, and an
#    eject ends the staging before it winds anything back. What is left is a move
#    AFC does not know about, such as a raw `AFC_ACE_CMD`.
# 3. A spool swapped while the printer is off is not noticed: the lane comes
#    back with what AFC saved for it, until the spool is inserted again.
# 4. A lane staged again from an unknown position is stopped by its head switch
#    and by nothing else. With a switch that is dead as well, it can overrun.
# 5. Two tags answering at once is detected and never resolved. The lane becomes
#    an unknown spool; a genuinely shared field is unreadable.
# 6. A spool set by hand counts only from when the read starts. One set while AFC
#    is still waiting for the unit, or staged beforehand with SET_NEXT_SPOOL_ID,
#    is replaced by the unknown spool when the tag is not read. SET_FILAMENT_INFO
#    alone is never seen as a correction: AFC does not count it as one.
#
# NOT PROVEN ON HARDWARE
#
# 7. Everything that decides the staging credit when something goes wrong: a feed
#    that never starts, a lost reply, a lost counter reading, the stop at the
#    head switch. Tested against a fake ACE only. A dead feed is recognised by a
#    counter that still holds the last move's value; a unit that zeroes it and
#    then does not move is credited by time instead, which can end in a wind-back.
# 8. All of it rests on a slot that was stopped and reads idle not starting again.
#    Every stop in AFC assumes the same; nobody has tested it.
# 9. The page cross-check (`READ 0x30` against the anticollision UID) is verified
#    on 7-byte tags only. Whether a 4-byte tag answers READ at all is unknown; if
#    one NAKs, the probe reports `unsupported` and the read still stands.
# 10. The remembered-UID file has not been through a restart on a printer.
#
# WORKS, BUT NOT FOR THE REASON IT WAS BUILT
#
# 11. Centring (`_probe_position` plus the nudge) is insurance, not a fix. It was
#     built on multiACE's finding that a braked tag parks at the *edge* of the
#     field and reads marginally. On this unit the braked position reads cleanly
#     every time measured, and the nudge has never taken a step. Do not spend more
#     effort on it; do not remove it either, since it is also the UID's second
#     witness.
# 12. The page read costs ~1.6s per successful insert and has no config switch to
#     turn it off. Nothing is broken by that, but it is the obvious thing to make
#     optional.
#
# LIMITS OF "NO TAG FOUND"
#
# 13. It is said when the slot counter shows one full turn went past a reader that
#     was being polled. Each register-timeout recovery leaves the reader deaf for
#     about a second, 10-25mm of feed, and a loose loop of filament comes in
#     before the spool turns at all. So the tag can have been missed. Only the
#     message is affected: the lane is an unknown spool either way.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from __future__ import annotations

import json
import os
import re
import socket
import struct
import traceback
from contextlib import contextmanager
from typing import Any, Callable, Dict, Iterator, List, NamedTuple, Optional, Set, Tuple
from urllib.parse import urljoin
from urllib.request import Request

try:
    from extras.AFC_ACE import ACETimeoutError
except Exception:
    class ACETimeoutError(Exception):
        pass


# MFRC522 registers and commands (subset)
CommandReg, ComIrqReg, ErrorReg, Status2Reg = 0x01, 0x04, 0x06, 0x08
FIFODataReg, FIFOLevelReg, ControlReg, BitFramingReg = 0x09, 0x0A, 0x0C, 0x0D
TxControlReg, VersionReg = 0x14, 0x37
PCD_IDLE, PCD_TRANSCEIVE = 0x00, 0x0C
PICC_REQA, PICC_WUPA = 0x26, 0x52
PICC_CL1, PICC_CL2 = 0x93, 0x95
SAK_UID_INCOMPLETE = 0x04
CASCADE_TAG = 0x88
#: Tags a read halts to get past a known neighbour before it gives up.
MAX_FIELD_TAGS = 4
#: Attempts between WUPAs. A halted tag stays halted until the field drops or a
#: WUPA wakes it, so opening every attempt with one makes the scan re-identify
#: and re-halt the neighbour's spool for the whole staging feed - measured at
#: 0.8 attempts a second with a neighbour answering against 3.0 without, across
#: six scans and one control. Waking now and then is still worth
#: it: a tag left mid-cascade, or selected and never halted, is in a state REQA
#: cannot reach, and only a WUPA brings it back. 16 attempts is ~5s of scan.
WAKE_EVERY_ATTEMPTS = 16
#: ComIrqReg polls per exchange. Each poll is a serial round trip, far longer
#: than the reader's own ~0.3 ms timeout, so a few are plenty.
MAX_IRQ_POLLS = 50
#: Seconds to leave the RF field up before the first command of a scan: the
#: ISO 14443-A guard time (~5 ms) plus the tag's own power-up. Paid once per
#: scan, because the field then stays up for every attempt in it.
FIELD_GUARD_SECONDS = 0.01
#: Resends of a register *read* whose reply the ACE lost. A read is idempotent:
#: asking again costs a round trip and nothing else. Writes and the command
#: trigger are never resent - a lost reply does not say whether the op ran, and
#: a doubled FIFO byte corrupts the frame sent to the tag without failing
#: (multiACE ace_rc522.py:58 and :300-307, same hardware).
#:
#: One, not multiACE's two: on the wire an ordinary drop is a single vanished
#: command and the first resend answers it - two captured serial traces show
#: exactly that - while the drop that kills a scan is one stall swallowing a
#: command *and* its resend, where a further immediate try lands inside the same
#: stall. Each try costs
#: reg_timeout, so the budget here only sets how long an attempt takes to fail;
#: carrying on afterwards is MAX_REG_TIMEOUT_RECOVERIES' job, not this one's.
REG_READ_RETRIES = 1
#: Register timeouts one poll recovers from before it gives the reader up for
#: lost. A recovery costs a reset, the field guard and the attempt that was
#: dropped; a chip that is really gone swallows every command for reg_timeout
#: seconds each, so this stays bounded - at ~0.8s per swallowed command it
#: spans several seconds, which is what a stall needs outlasting (the one stall
#: whose length the logs bound is 3.0s). 8, not 5: on 2026-12-22 a scan used all
#: five on scattered drops, then lost the reader 698mm into a 700mm feed.
MAX_REG_TIMEOUT_RECOVERIES = 8
#: Resends of the *feed stop*, and the pause between them. `stop_feed_filament`
#: is the only brake on a commanded feed - the ACE runs a fixed length and the
#: host stops it early - and the unit can refuse it while it is busy. Cart's
#: wrapper is `send_command_async`, so a refusal is indistinguishable from
#: success there; this module sends it through `send_command` instead, where
#: AFC_ACE2's decoder turns a refusal into `code != 0` for STOP_FEED_OR_ROLLBACK
#: (`_ERROR_CODE_OPCODES`) and `send_command` raises. multiACE were bitten by
#: exactly the fire-and-forget version (ace.py:449): *"a REJECTED stop looked
#: like a successful one and the ACE would run the whole remaining length into a
#: filament already hard-stopped at the extruder gears"*. Their ladder, kept:
#: 4 tries paced tight, because the point is to brake fast.
STOP_FEED_RETRIES = 4
STOP_FEED_RETRY_DELAY = 0.15
#: Seconds to wait for the unit to answer one stop.
STOP_FEED_TIMEOUT = 2.0
#: Motion settle after a stop: sample the unit's own per-slot counters this
#: often, and call the slot stopped once this many consecutive samples match the
#: one before (so three equal readings, ~0.75s of stillness). A fixed sleep
#: cannot do this job - the whole open question is how long the slot keeps
#: moving after an accepted stop - and reading the counter at a fixed 0.5s after
#: the stop is what over-credited the staging on an earlier build.
SETTLE_POLL_INTERVAL = 0.25
SETTLE_SAMPLES_EQUAL = 2
#: Give up waiting for stillness here and say so, rather than hanging the insert.
SETTLE_MAX_SECONDS = 12.0
#: What to wait instead when the unit has no counter to watch, and how many
#: readings in a row have to fail before it is taken to have none. One lost reply
#: is not that, and it is not stillness either.
SETTLE_FALLBACK_SECONDS = 0.5
SETTLE_NO_COUNTER_TRIES = 3
#: Status readings in a row that must say the slot is not moving.
IDLE_READS = 2
#: How often the scan asks for that status once its feed could be over.
FEED_END_POLL_SECONDS = 1.0
#: Seconds to wait for the unit to answer a feed command. The reply comes at the
#: start of the move, within about 0.3s; AFC's own wrapper waits length/speed +
#: 10, which for a lost reply is longer than the whole move.
FEED_ACK_TIMEOUT = 4.0
#: How often the unit's status and counters are sampled until the feed is seen
#: moving, and how long it may show no sign of moving before it is given up. AFC
#: itself allows a feed 3s to start.
FEED_SAMPLE_SECONDS = 0.5
NO_START_SECONDS = 5.0
#: The head switch check while the module feeds, and the pause before the stop it
#: sends is sent again: the unit drops a stop that lands right after the feed.
SWITCH_POLL_SECONDS = 0.02
SWITCH_STOP_REPEAT_SECONDS = 0.3
#: One full turn of filament off the spool, worst case. A 1kg spool's wound
#: radius runs 50-100mm, so a revolution is 314-628mm of filament
#: (RESEARCH-insert-read.md finding 12). Two things turn on it: how far the scan
#: has to feed before a tag of ours is guaranteed to have faced the antenna, and
#: therefore whether the message may say the spool has no tag. J0eB0l's 600mm
#: `stage_scan_dist` default is a little short of the worst case; ours is not.
SPOOL_REVOLUTION_MM = 630.0
#: Hard cap on one move this module commands, feed or step (multiACE
#: `MOVE_MAX_MM`, ace_rc522.py:49: a corrupted depth once produced *"a rollback
#: of 80738 units that threw the strand out of the unit"*). The scan's own move
#: is `stage_scan_dist`, 700mm, so anything near this is an accounting fault,
#: not a long sweep.
MOVE_MAX_MM = 2000.0
#: Hard cap on the *staging distance* AFC is taken to be feeding, which is not a
#: move and is not bounded by MOVE_MAX_MM: a 2m bowden stages 2340mm as a matter
#: of course. Past this it is not a long bowden, it is corrupt accounting - the
#: scan is refused and nothing is credited off it.
BUDGET_MAX_MM = 5000.0
#: ISO 14443-3 READ. Answers four 4-byte pages - 16 bytes - from `page`.
PICC_READ = 0x30
PAGE_READ_BYTES = 16
#: Page the centring probe reads. Page 0 is the one worth asking for: it
#: carries UID bytes 0-2 and BCC0, and the 16-byte answer runs on into page 1's
#: UID bytes 3-6 and page 2's BCC1, so one clean frame re-states the whole UID
#: out of the tag's memory and can be checked against the UID anticollision
#: returned (see `uid_from_page0`). Every tag that implements READ at all has it.
CENTRE_PROBE_PAGE = 0
#: Clean, *identical* frames a position must return before it counts as read
#: properly. Two, not one, because multiACE measured the failure on this
#: hardware (ace_rc522.py:331): *"a marginal spot returns a single lucky frame
#: and then flickers"*. Identical as well as clean, which costs nothing and
#: catches the flipped byte that is the whole reason for centring.
CENTRE_FRAMES_CLEAN = 2
#: How far to nudge the spool when the braked position does not read cleanly,
#: and how many nudges before giving up. Forward only: detection happens at
#: field *entry* (multiACE ace_rc522.py:83-88), so the brake parks the tag at
#: the edge it came in by and the field centre is ahead of it, not behind -
#: which is lucky, because a rollback unloaded the spool on their hardware
#: and ours is forward-only by rule. 40mm of travel against
#: multiACE's ±40mm PROBE_OFFSETS, taken out of the staging budget that was
#: going to be fed anyway, so it costs no net filament.
CENTRE_STEP_MM = 10.0
CENTRE_MAX_STEPS = 4
#: Movement after an *accepted* stop past which the brake is not believed.
#: One logged run answered `accepted on try 1` and then put 554mm on the
#: counter, so the ack is necessary and not sufficient; either a second feed was
#: running or the unit acked and dropped the stop, and the credit must be safe
#: under both. Well clear of the 0mm two clean runs measured.
BRAKE_SLIP_MM = 20.0
#: How far below the elapsed-time estimate the unit's own counter may read
#: before it stops being believed. The counter is the better measurement and
#: normally reads a little under the estimate - five logged scans gave 0.82 to
#: 1.00 of it - but a counter the feed never advanced reads *orders* below: one
#: logged run read `length 10` against 652mm of elapsed time, 0.015 of it. The
#: floor sits below the worst honest lag this unit has shown (the fake models
#: 0.4 from a 420mm feed at 100mm/s that took 10s) and far above a stale
#: counter, and it credits the estimate - the over-stating direction - when it
#: fires. 0.5 was tried first and fires on an honest slow feed.
COUNTER_FLOOR_FRACTION = 0.25

#: What a lane holds once an insert has ended without reading its spool's tag.
#: `AFC_spool.clear_values` leaves `weight = 0`, which the UI draws as an *empty*
#: lane - untrue, there is a full spool sitting in it that we simply cannot
#: name. These two writes go back on after the clear so the card reads "a spool
#: is here, identity unknown": a black spool at full weight, no material, no
#: spool id.
#:
#: Writing a colour has one deliberate side effect. `AFC_spool._set_values`
#: treats *"colour is empty"* as "nothing has been assigned to this lane", so
#: with black in place AFC stops stamping its own default material and 1000g on
#: the lane later. That is wanted here - the card should say `--`, not invent a
#: PLA that was never read - but it outlives the insert, so it is named rather
#: than left to be discovered.
BARE_COLOR = "#000000"
BARE_WEIGHT = 1000

#: Where the UID last read on each slot is kept between restarts: AFC's own var
#: file with this suffix, so a user who moved `VarFile` takes this with it and
#: nothing new has to be configured. AFC's file itself is left alone - its
#: schema belongs to the vendored `save_vars`/`AFC_prep` pair, and a key of ours
#: in it would be one more thing to keep in step with upstream.
#:
#: **Why it is kept at all.** The shared-reader guard excludes the UID last read
#: on the other slot of the pair (`_sibling_uid`), and in RAM that guard was
#: blind for the first read after every Klipper restart. A restart plus an eject
#: is exactly the state that let two inserts apply each other's spools on
#: 2026-12-21. It is a **cache, not proof** - useless on a first-ever read and
#: wrong if the user swaps spools between bays while Klipper is off - so it
#: mitigates defect 1 at the top of this file and does not close it. Only
#: corroborating a parked UID against a sweep read would do that.
UID_STATE_SUFFIX = ".ace2_uid"


class Mfrc522:
    """
    ISO 14443-A UID read on an MFRC522 behind a register link (reg_read/reg_write).
    """
    def __init__(self, link: Any) -> None:
        self.l = link
        # Set when two tags answered an anticollision bit for bit at once. Not
        # resolved here: the stronger tag usually wins outright, and a known
        # neighbour is then halted (see read_uid).
        self.collided = False
        # UIDs HLTA'd since the RF field last came up. A halted tag ignores
        # REQA, so this is the field's sleeper list - and `read_uid(wake=False)`
        # is what keeps them asleep instead of waking them all over again.
        self.halted: Set[str] = set()

    def _set(self, reg: int, mask: int) -> None:
        self.l.reg_write(reg, self.l.reg_read(reg) | mask)

    def _clr(self, reg: int, mask: int) -> None:
        self.l.reg_write(reg, self.l.reg_read(reg) & (~mask & 0xFF))

    def reset(self) -> None:
        """
        Soft reset, then timer, 100% ASK and CRC preset as the tag needs them.
        """
        self.l.reg_write(CommandReg, 0x0F)
        # The reset drops the RF field, so every halted tag powers down and
        # comes back idle - answering REQA again. Nothing is asleep any more.
        self.halted.clear()
        self.l.reg_write(0x2A, 0x8D)           # TModeReg: timer starts on send
        self.l.reg_write(0x2B, 0x3E)           # TPrescalerReg
        self.l.reg_write(0x2D, 30)             # TReloadReg low
        self.l.reg_write(0x2C, 0)              # TReloadReg high
        self.l.reg_write(0x15, 0x40)           # TxASKReg: Force100ASK
        self.l.reg_write(0x11, 0x3D)           # ModeReg: CRC preset 0x6363

    def antenna_on(self) -> None:
        if not (self.l.reg_read(TxControlReg) & 0x03):
            self._set(TxControlReg, 0x03)

    def _transceive(self, send: bytes, err_mask: int = 0x1B) -> Optional[bytes]:
        """
        Send bytes to the tag and return its reply.

        :param send: bytes for the FIFO
        :param err_mask: ErrorReg bits that fail the exchange
        :return Optional[bytes]: the reply, None on timeout or error
        """
        self.l.reg_write(CommandReg, PCD_IDLE)
        self._set(FIFOLevelReg, 0x80)          # flush the FIFO
        for b in send:
            self.l.reg_write(FIFODataReg, b)
        # The ComIrqReg bits are sticky: they only clear when written back with
        # bit 7 = 0. Without this the poll below reads a previous exchange's
        # TimerIRq or RxIRq on its first look and breaks out before the tag has
        # answered - which is what killed the REQA retry in request().
        self.l.reg_write(ComIrqReg, 0x7F)
        self.l.reg_write(CommandReg, PCD_TRANSCEIVE)
        self._set(BitFramingReg, 0x80)         # StartSend
        try:
            for _ in range(MAX_IRQ_POLLS):
                irq = self.l.reg_read(ComIrqReg)
                if irq & 0x30:                 # RxIRq or IdleIRq
                    break
                if irq & 0x01:                 # TimerIRq: nothing answered
                    return None
            else:
                return None
        finally:
            self._clr(BitFramingReg, 0x80)
        err = self.l.reg_read(ErrorReg)
        if err & 0x08:                         # CollErr
            self.collided = True
        if err & err_mask:
            return None
        n = self.l.reg_read(FIFOLevelReg)
        return bytes(self.l.reg_read(FIFODataReg) for _ in range(n))

    def request(self, req: int) -> bool:
        """
        Send REQA or WUPA (7-bit frame).

        :return bool: True when a tag answered with an ATQA
        """
        self.l.reg_write(BitFramingReg, 0x07)
        atqa = self._transceive(bytes([req]))
        return atqa is not None and len(atqa) == 2

    def anticoll(self, level: int) -> Optional[bytes]:
        """
        One cascade level's 4 UID bytes, None on failure or a collision.
        """
        self.l.reg_write(BitFramingReg, 0x00)
        uid5 = self._transceive(bytes([level, 0x20]))
        if (uid5 is None
            or len(uid5) != 5
            or uid5[0] ^ uid5[1] ^ uid5[2] ^ uid5[3] != uid5[4]):
            return None
        return uid5[:4]

    def select(self, uid4: bytes, level: int) -> Optional[int]:
        """
        Select on one cascade level.

        :return Optional[int]: the SAK byte, None on failure
        """
        buf = bytes([level, 0x70]) + uid4 + bytes([uid4[0] ^ uid4[1] ^ uid4[2] ^ uid4[3]])
        buf += struct.pack("<H", crc_a(buf))
        sak = self._transceive(buf)
        return sak[0] if sak else None

    def halt(self) -> None:
        """
        HLTA: the selected tag stops answering REQA until the field drops.
        """
        buf = bytes([0x50, 0x00])
        self._transceive(buf + struct.pack("<H", crc_a(buf)))

    def _activate_once(self, wake: bool) -> Optional[bytes]:
        """
        REQA (or WUPA), anticollision and select, over a second cascade level
        for a 7-byte UID (every NTAG21x).

        :param wake: WUPA first, which also wakes halted tags
        :return Optional[bytes]: the UID, None when no tag answered
        """
        if wake:
            if not (self.request(PICC_WUPA) or self.request(PICC_REQA)):
                return None
        elif not self.request(PICC_REQA):
            return None
        uid = self.anticoll(PICC_CL1)
        if uid is None:
            return None
        sak = self.select(uid, PICC_CL1)
        if sak is None:
            return None
        if not sak & SAK_UID_INCOMPLETE:
            return uid
        if uid[0] != CASCADE_TAG:
            return None
        rest = self.anticoll(PICC_CL2)
        if rest is None or self.select(rest, PICC_CL2) is None:
            return None
        return uid[1:4] + rest

    def read_uid(self, is_excluded: Optional[Callable[[str], bool]] = None,
                 seen: Optional[List[str]] = None,
                 wake: bool = True) -> Optional[str]:
        """
        Read the UID of the tag in the field. A tag is_excluded() flags is
        halted, so another tag in the field can answer.

        The caller resets the chip once before it starts reading (see
        AFC_ACE2_uid._reader): a reset per attempt drops the RF field and the
        tag loses power, so it cannot answer the attempt that follows.

        **`wake` is the difference between 0.8 and 3.0 attempts a second on a
        shared reader.** WUPA wakes halted tags, so opening every attempt with
        one un-halts the neighbour's spool and makes this walk its whole
        two-level cascade, select it and halt it again - eight exchanges spent
        on a tag already known to be the wrong one, on every attempt, for the
        length of the staging feed. With `wake=False` the halt sticks: REQA
        leaves the sleepers alone and only a *new* tag answers, which is the one
        being hunted. A tag arriving for the first time is idle,
        not halted, so REQA reaches it.

        :param is_excluded: uid hex -> True for a tag to skip
        :param seen: collects every UID that answered, skipped ones too
        :param wake: WUPA first, which also wakes tags halted earlier in this
            scan. The caller re-syncs with it now and then, in case a tag was
            left somewhere REQA cannot reach
        :return Optional[str]: uppercase UID hex, None when no other tag answered
        """
        self.antenna_on()
        self.collided = False
        for i in range(MAX_FIELD_TAGS):
            uid = self._activate_once(wake=(wake and i == 0))
            if uid is None:
                return None
            uid_hex = uid.hex().upper()
            if seen is not None:
                seen.append(uid_hex)
            if is_excluded is None or not is_excluded(uid_hex):
                return uid_hex
            self.halt()
            self.halted.add(uid_hex)
        return None

    def activate(self, wake: bool = True) -> Optional[bytes]:
        """
        Wake, anticollide and select the tag in the field, leaving it ready for
        a page read.

        The same sequence `read_uid` uses, without the exclusion walk: a page
        read needs a *selected* tag, and this is the shortest way to get one -
        but it takes whoever answers, so a caller that already knows which tag
        it wants asks `select_uid` instead.

        :param wake: WUPA first, which also wakes a tag halted earlier
        :return Optional[bytes]: the UID, None when nothing selected
        """
        self.antenna_on()
        return self._activate_once(wake=wake)

    def select_uid(self, uid: str, wake: bool = False) -> Optional[str]:
        """
        Select *this* tag, leaving it ready for a page read.

        `activate` takes whoever answers anticollision, which on a shared
        antenna is not necessarily the tag that was just read: the neighbour's
        spool is parked on the coil while ours has braked at the edge of the
        field, so it is the likelier of the two to win. Reading page 0 off the
        wrong tag is the one thing a verification step must not do. This reuses
        `read_uid`'s exclusion walk - every answer but ours is halted and the
        walk goes on - so what ends up selected is the UID asked for or nothing.

        Defaults to `wake=False` so the sleepers the scan halted stay asleep.

        :param uid: the UID to select, in any separator form
        :param wake: WUPA first, which also wakes tags halted earlier
        :return Optional[str]: the UID hex, None when that tag did not select
        """
        want = norm_uid(uid)
        return self.read_uid(is_excluded=lambda u: norm_uid(u) != want, wake=wake)

    def read_page(self, page: int) -> Tuple[Optional[bytes], str]:
        """
        READ (0x30): the 16 bytes starting at `page` from the selected tag.

        The chip is left with RxCRCEn off - `reset()` sets ModeReg's CRC preset
        and nothing touches RxModeReg - so the tag's own CRC_A arrives in the
        reply and is checked here, exactly as `select` appends the outgoing one.

        **Why the failures are named rather than merged into None:** a tag that
        does not implement READ, or wants authentication first as a MIFARE
        Classic-style clone does, answers a 4-bit NAK that arrives as a single
        byte. That says *this tag cannot be probed anywhere*; a timeout or a bad
        CRC says *this position is bad*. Centring helps with the second and is
        pure cost on the first, and the ACE's tags are known not to be NXP (two
        brands read, neither with an NXP manufacturer byte), so the two must be
        told apart.

        :param page: first page to read
        :return Tuple[Optional[bytes], str]: the 16 bytes and "ok", or None and
            why not ("nak", "no answer", "crc", or the length seen)
        """
        self.l.reg_write(BitFramingReg, 0x00)
        buf = bytes([PICC_READ, page & 0xFF])
        buf += struct.pack("<H", crc_a(buf))
        reply = self._transceive(buf)
        if reply is None:
            return None, "no answer"
        if len(reply) == 1:
            return None, f"NAK 0x{reply[0]:02X}"
        if len(reply) != PAGE_READ_BYTES + 2:
            return None, f"{len(reply)} bytes, expected {PAGE_READ_BYTES + 2}"
        data = reply[:PAGE_READ_BYTES]
        if struct.unpack("<H", reply[PAGE_READ_BYTES:])[0] != crc_a(data):
            return None, "crc"
        return data, "ok"

    def probe_page(self, page: int, frames: int = CENTRE_FRAMES_CLEAN
                   ) -> Tuple[Optional[bytes], str]:
        """
        `frames` consecutive READs of `page` that are clean *and* identical.

        One frame is not evidence of a good position (see CENTRE_FRAMES_CLEAN).
        Two that disagree are worse than a miss - that is the flipped byte
        centring exists to catch - so they are reported as their own failure
        rather than as a timeout.

        :return Tuple[Optional[bytes], str]: the agreed bytes and "ok", or None
            and why not
        """
        first: Optional[bytes] = None
        for _ in range(frames):
            data, why = self.read_page(page)
            if data is None:
                return None, why
            if first is None:
                first = data
            elif data != first:
                return None, "two frames disagreed"
        return first, "ok"


def crc_a(data: bytes) -> int:
    """
    ISO 14443-A CRC (init 0x6363).
    """
    c = 0x6363
    for b in data:
        b ^= c & 0xFF
        b = (b ^ (b << 4)) & 0xFF
        c = ((c >> 8) ^ (b << 8) ^ (b << 3) ^ (b >> 4)) & 0xFFFF
    return c


class RegLink:
    """
    MFRC522 register access over the ACE 2 connection (firmware opcodes 0x50-0x52).
    Reader `reader` (0 or 1) covers the slot pair (2*reader, 2*reader+1).
    """
    def __init__(self, unit: Any, reader: int, timeout: float) -> None:
        self.unit = unit
        self.reader = reader & 0xFF
        self.timeout = timeout

    def _conn(self) -> Any:
        # AFC_ACE may replace the connection on reconnect, so never cache it
        conn = getattr(self.unit, "_ace", None)
        if conn is None or not getattr(conn, "connected", False):
            raise IOError("ACE 2 not connected")
        return conn

    def _send(self, method: str, arg: int, retries: int = 0) -> Any:
        """
        One command, resent `retries` times if the ACE loses the reply.

        Only the caller knows whether resending is safe, so the default is not
        to: a timeout says the *reply* is missing, never that the command did
        not run.

        :param retries: resends allowed on ACETimeoutError
        """
        while True:
            try:
                return self._conn().send_command(method, {"arg": arg}, timeout=self.timeout)
            except ACETimeoutError:
                if retries <= 0:
                    raise
                retries -= 1

    def reg_read(self, reg: int) -> int:
        # Idempotent: the ACE drops a reply now and then, and asking the same
        # register again costs a round trip and changes nothing on the chip.
        res = self._send("mfrc522_reg_read", (self.reader << 16) | (reg & 0xFF),
                         retries=REG_READ_RETRIES)
        return int((res or {}).get("val", 0)) & 0xFF

    def reg_write(self, reg: int, val: int) -> None:
        # Never resent. A write that silently landed twice corrupts the frame
        # being built for the tag - a doubled FIFO byte, a second StartSend -
        # and nothing downstream can tell. Losing the attempt is the cheap
        # failure; the caller resets the chip and tries again (_poll_for_uid).
        # The risk is argued, not observed: the writes seen dropped on the wire
        # were CommandReg, where a double is harmless. What *is*
        # measured is that one resend rescued a dropped write (trace #12), so
        # this costs an attempt now and then - cheap, and bought honestly.
        self._send("mfrc522_reg_write",
                   (self.reader << 16) | ((reg & 0xFF) << 8) | (val & 0xFF))

    def reader_power(self, on: bool) -> None:
        self._conn().send_command("mfrc522_reader_power",
                                  {"arg": (self.reader << 16) | (1 if on else 0)},
                                  timeout=self.timeout)

    def set_identify(self, slot: int, enable: bool) -> None:
        # Fire-and-forget, as AFC_ACE2 sends it; wire order keeps it ahead of
        # the register commands that follow.
        self._conn().send_command_async("set_rfid_enable",
                                        {"index": slot & 0xFF, "enable": bool(enable)})


def norm_uid(uid: Any) -> str:
    """
    UID for comparison: no separators, uppercase.
    """
    return re.sub(r"[\s:_\-]", "", str(uid or "")).upper()


def uid_from_page0(data: bytes, length: int) -> Optional[str]:
    """
    The UID as page 0 of the tag's own memory records it.

    This is the point of reading a page at all: anticollision and the tag's
    memory are two independent statements of the same UID, and a flipped byte at
    the field edge shows up as a disagreement between them. The check bytes make
    it stronger still - BCC0 over the cascade tag and UID bytes 0-2, BCC1 over
    bytes 3-6 - so a frame that passes this has three ways to have failed and
    took none of them.

    Layout is ISO 14443-3: a 7-byte UID puts bytes 0-2 in page 0 with BCC0 after
    them and bytes 3-6 in page 1, with BCC1 first in page 2; a 4-byte UID fills
    page 0 and puts its single BCC first in page 1. The page cannot say which it
    is, so the caller passes the length anticollision found.

    :param data: the 16 bytes a READ of page 0 returned
    :param length: UID bytes anticollision read, 4 or 7
    :return Optional[str]: uppercase UID hex, None when the check bytes or the
        layout do not hold
    """
    if length == 7 and len(data) >= 9:
        if data[3] != CASCADE_TAG ^ data[0] ^ data[1] ^ data[2]:
            return None
        if data[8] != data[4] ^ data[5] ^ data[6] ^ data[7]:
            return None
        return (data[0:3] + data[4:8]).hex().upper()
    if length == 4 and len(data) >= 5:
        if data[4] != data[0] ^ data[1] ^ data[2] ^ data[3]:
            return None
        return data[0:4].hex().upper()
    return None


def reader_id(name: str) -> str:
    """
    A Spoolman reader id (^[A-Za-z0-9._:-]{1,64}$) for this printer's unit.
    """
    rid = re.sub(r"[^A-Za-z0-9._:-]", "-", f"{socket.gethostname()}-{name}")
    return rid[:64] or "afc-ace2"


# Spoolman's answer to a tag scan, as (kind, id): kind is "spool", "filament",
# "none" (not linked), "old" (no tag API, before 0.27) or "down" (not asked).
Lookup = Tuple[str, Optional[int]]


class Unread(NamedTuple):
    """
    An insert that ended without a tag. `no_tag` is the claim that the spool has
    none, which takes a full turn past a working reader; anything short of that
    is a tag that could not be read, and `why` says what got in the way.

    With `tag` set the read itself went well, but nothing came of it: Spoolman
    could not say which spool the tag is, or AFC could not get that spool's data.
    `why` is then the whole sentence.
    """
    why: str
    no_tag: bool = False
    tag: str = ""
    #: AFC has warned about it already, so the module's own line is not another one
    warned: bool = False


class FeedWatch:
    """
    One feed of ours, watched by two reactor timers from before it is sent.

    The first samples the unit's status and the slot's counters until the feed
    is seen moving. It has to run while the feed command is still waiting for its
    reply: the counter keeps the last move's value, so a finished feed can read
    the same as one that never started, and only a sample from the time it was
    running tells them apart.

    The second reads the head switch and stops the feed itself, whatever the code
    that sent the feed is waiting for. It does the same when an eject ends the
    staging.
    """
    def __init__(self, module: Any, unit: Any, conn: Any, slot: int, lane: Any,
                 length: float, speed: float) -> None:
        self.m = module
        self.reactor = module.reactor
        self.unit = unit
        self.conn = conn
        self.slot = slot
        self.lane = lane
        self.length = length
        self.speed = speed
        self.before: Optional[Tuple[float, Optional[float]]] = None
        self.sent = 0.0
        # A feed of this length cannot hide between two samples closer than this
        self.max_gap = length / speed / 2.0
        self.moving = False         # the unit said so
        self.changed = False        # the counters did
        self.gap = False            # too long without a sample to know
        self.fell = False           # the counter was restarted by another move
        self.peak = 0.0
        self.at_switch = False
        self.stop_at_switch = True
        self._sampled = 0.0
        self._stop_at = 0.0
        self._switch_failed = False
        self._open = False
        self._timers: List[Any] = []

    def start(self) -> None:
        """Call right before the feed is sent."""
        self._open = True
        self.sent = self._sampled = self.reactor.monotonic()
        self._timers = [
            self.reactor.register_timer(self._switch_timer, self.sent),
            self.reactor.register_timer(self._sample_timer, self.sent + FEED_SAMPLE_SECONDS)]

    def close(self) -> None:
        self._open = False
        for timer in self._timers:
            self.reactor.unregister_timer(timer)
        self._timers = []

    # An exception out of a timer shuts Klipper down, so neither lets one through
    def _switch_timer(self, eventtime: float) -> float:
        if not self._open:
            return self.reactor.NEVER
        wanted = self.check_switch() or self.m._cancelled(self.unit, self.lane)
        if wanted and self.stop_at_switch and eventtime >= self._stop_at:
            self._stop_at = eventtime + SWITCH_STOP_REPEAT_SECONDS
            try:
                self.conn.stop_feed_filament(self.slot)
            except Exception as e:
                self.m._log("debug", f"{self.lane.name}: stopping the feed failed: {e}")
        return self.reactor.monotonic() + SWITCH_POLL_SECONDS

    def _sample_timer(self, eventtime: float) -> float:
        if not self._open:
            return self.reactor.NEVER
        self.sample()
        if not self.quiet:
            return self.reactor.NEVER   # it moved, or it can no longer be shown not to have
        return self.reactor.monotonic() + FEED_SAMPLE_SECONDS

    def check_switch(self) -> bool:
        """
        :return bool: True once the lane's head switch has seen filament
        """
        try:
            if self.unit._head_switch_now(self.lane):
                self.at_switch = True
        except Exception as e:
            if not self._switch_failed:
                self._switch_failed = True
                self.m._log("warning", f"{self.lane.name}: the head switch could not be read "
                            f"({e}); the scan feed is not stopped by it")
        return self.at_switch

    def sample(self) -> bool:
        """
        One look at the unit.

        :return bool: False when it did not answer, which counts as no look
        """
        asked = self.reactor.monotonic()
        try:
            moving = self.unit._slot_is_moving(self.conn.get_status(timeout=2.0), self.slot)
        except Exception as e:
            self.m._log("debug", f"slot {self.slot} status unavailable: {e}")
            return False
        self.moving = self.moving or moving
        info = self.m._feed_info(self.unit, self.slot)
        if info is None:
            return False
        if self.reactor.monotonic() - self._sampled > self.max_gap:
            self.gap = True
        self._sampled = asked
        self.note(info)
        return True

    def note(self, info: Tuple[float, Optional[float]]) -> None:
        """Take in a counter reading, whoever asked for it."""
        if not self.changed:
            if self.before is None or info == self.before:
                return
            self.changed = True
            self.peak = info[0]
        # Not any drop: two readings can be handed over in the wrong order
        self.fell = self.fell or info[0] < self.peak - BRAKE_SLIP_MM
        self.peak = max(self.peak, info[0])

    def note_length(self, length: float) -> None:
        """`note` for a reading of `length` alone."""
        self.note((length, None if self.before is None else self.before[1]))

    @property
    def quiet(self) -> bool:
        """No sign of motion in any sample, and no gap one could hide in."""
        return (self.before is not None and not self.moving and not self.changed
                and not self.gap)

    def never_started(self) -> bool:
        """
        Every sample was quiet, up to one taken when a feed would long have been
        running. Asked of the last sample, not of the clock: a unit that has
        stopped answering has not said that nothing moved.
        """
        return self.quiet and self._sampled - self.sent >= NO_START_SECONDS

    def is_ours(self, settle: Dict[str, Any]) -> bool:
        """
        Whether the counter a settle ended on measures this feed: it changed
        since before the feed, nothing restarted it, and it did not run backwards.
        """
        after, decoder = settle.get("after"), settle.get("decoder")
        if after is None or settle.get("capped"):
            return False
        self.note((after, decoder))
        return self.changed and not self.fell and (decoder is None or decoder >= 0.0)


class AFC_ACE2_uid:
    """
    Tag UID -> Spoolman spool for the lanes of every AFC_ACE2 unit.
    """
    def __init__(self, config: Any) -> None:
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object("gcode")
        self.read_on_insert = config.getboolean("read_on_insert", True)
        # The insert ends with the ACE still running its own identify cycle;
        # wait for it to go idle so the reader can be taken.
        self.insert_idle_timeout = config.getfloat("insert_idle_timeout", 90.0, minval=1.0)
        self.insert_read_seconds = config.getfloat("insert_read_seconds", 4.0, minval=0.0)
        self.poll_interval = config.getfloat("poll_interval", 0.3, minval=0.05)
        # Read across the insert's staging feed (afc_ace:stage_probe_begin)
        self.stage_read = config.getboolean("stage_read", True)
        # With the firmware identify off nothing has turned the spool, so the
        # tag is only on the antenna by luck; don't spend long here.
        self.stage_parked_seconds = config.getfloat("stage_parked_seconds", 0.5, minval=0.0)
        self.stage_speed = config.getfloat("stage_speed", 25.0, minval=1.0)
        # How far the slow scan feed may run, regardless of how far AFC was
        # going to stage. A read needs one spool revolution
        # (SPOOL_REVOLUTION_MM); AFC's staging distance is
        # `initial + dist_hub + afc_bowden_length - load_approach_length`, which
        # is a property of the *bowden*, not of the spool. Scanning the whole of
        # it turns a long bowden into four or five pointless revolutions at
        # `stage_speed` - a 2m bowden gives 2340mm, 94 seconds. Past this the
        # scan stops and hands the rest back, which AFC then feeds at
        # `feed_speed`, exactly as it does after a tag brakes the scan early.
        # 0 disables the cap.
        # Set it under SPOOL_REVOLUTION_MM and reads still happen, but a miss can
        # only ever say the tag could not be read, not that there is none.
        self.stage_scan_dist = config.getfloat("stage_scan_dist", 700.0, minval=0.0)
        # 0.1 is the rate every successful read to date was measured at, and the
        # one the live config leaves to this default. 0.02 reads too, and faster
        # - one run measured 3.4 attempts/s against 2.5 - but that has never been
        # exercised beyond a single insert, so the default stays where the
        # evidence is.
        self.stage_poll_interval = config.getfloat("stage_poll_interval", 0.1, minval=0.02)
        # The unit's real feed rate against the commanded one: 420mm commanded
        # at 100mm/s took 10s on this machine, so the scan's time bound has to
        # allow for well under half speed or it ends while filament still moves.
        self.stage_rate_factor = config.getfloat("stage_rate_factor", 0.4,
                                                 minval=0.05, maxval=1.0)
        self.stage_timeout_margin = config.getfloat("stage_timeout_margin", 20.0, minval=1.0)
        # How often the scan checks the slot's fed counter for progress
        self.stage_progress_interval = config.getfloat("stage_progress_interval", 2.0,
                                                       minval=0.5)
        self.reg_timeout = config.getfloat("reg_timeout", 0.8, minval=0.2)
        # get_info firmware string of a build with the register commands
        self.firmware_match = config.get("firmware_match", "AFC").strip().upper()
        self.afc: Any = None
        self.logger: Any = None
        # (unit name, slot) -> UID last read there, for the shared-reader check.
        # Written through `_remember_uid`/`_forget_uid` so it survives a restart
        # (UID_STATE_SUFFIX); never assign to it directly.
        self._slot_uid: Dict[Tuple[str, int], str] = {}
        # unit name -> the connection register commands answered / failed on
        self._reg_ok: Dict[str, Any] = {}
        self._unsupported: Dict[str, Any] = {}
        self._busy: Set[Tuple[str, int]] = set()
        self._collided = False
        self._last: Dict[str, Dict[str, Any]] = {}
        # Instrumentation: read_uid calls and seconds spent in the poll loop
        # since the last _stat_reset, and the VersionReg read at the end of the
        # last scan, before the reader was powered off.
        self._stat_attempts = 0
        self._stat_seconds = 0.0
        self._stat_recoveries = 0
        self._end_version: Optional[int] = None
        # Lanes whose tag was read but not named, by the last `apply_uid`: a manual
        # read leaves such a lane alone, an insert makes it an unknown spool
        self._unnamed: Dict[str, Unread] = {}
        # Lanes whose staging hook fired this insert, so the at-rest post_insert
        # read knows it has nothing to add
        self._staged: Dict[str, float] = {}
        # Lanes this insert's scan set to an unknown spool, and the lane's
        # `_spool_request_generation` right after. Only so post_insert can
        # re-check that the placeholder survived the rest of the insert
        # (`_clear_bare_lane`), and tell the user's own edit from a leftover.
        self._bare: Dict[str, int] = {}
        # Lanes this insert's read put a tag's spool on, and `_spool_mark` right
        # after: AFC can start one insert twice, and neither the second one's
        # late write nor a later miss may undo a tag that was read.
        self._tagged: Dict[str, Tuple[int, Tuple[Any, ...]]] = {}
        self.printer.register_event_handler("klippy:ready", self._handle_ready)
        self.printer.register_event_handler("afc_ace:connected", self._handle_connected)
        # Fires before the insert's staging feed and hands that feed over to us.
        # Cart's AFC_ACE sends (lane, ctx); J0eB0l's fork sends (lane, ctx, gcmd)
        # - this signature is deliberately two-arg, a three-arg one raises
        # TypeError here.
        self.printer.register_event_handler("afc_ace:stage_probe_begin",
                                            self._handle_stage_probe)
        # Fires at the end of the insert, after any staging feed. Only a
        # mid-print insert is left for it to cover; see _handle_post_insert.
        self.printer.register_event_handler("afc_ace:post_insert", self._handle_post_insert)
        # Instead of it, when an eject ended the insert
        self.printer.register_event_handler("afc_ace:insert_cancelled", self._forget_insert)
        self.gcode.register_command(
            "ACE_READ_UID", self.cmd_ACE_READ_UID,
            desc="Read the tag UID of an ACE 2 lane's spool and set its Spoolman spool")

    def _handle_ready(self) -> None:
        self.afc = self.printer.lookup_object("AFC", None)
        if self.afc is not None:
            self.logger = self.afc.logger
            self._load_slot_uids()
            # Before any unit connects: AFC does that from a callback, and puts
            # the ACE's cached records on the lanes when it has
            for unit in (getattr(self.afc, "units", None) or {}).values():
                self._own_the_tags(unit, True)

    def _handle_connected(self, unit: Any, reconnected: bool) -> None:
        """
        `afc_ace:connected`: only now is the unit's firmware known.
        """
        self._own_the_tags(unit, self._no_register_commands(unit) is None)

    def _own_the_tags(self, unit: Any, ours: bool) -> None:
        """
        Tell AFC whether this module reads the unit's tags, or the ACE does.

        With `_uses_firmware_rfid` on, AFC asks the ACE for the tag it last
        recognised at every connect and insert and writes that on the lane. With
        the factory identify off that record is an earlier spool's, and it went
        over the data AFC had just restored from its own file. A unit without the
        register commands has nothing but the ACE's own read, so it keeps it.
        """
        if (self._is_ace2(unit) and getattr(unit, "skip_factory_autostage", False)
                and (self.stage_read or self.read_on_insert)):
            unit._uses_firmware_rfid = not ours

    # Remembered UIDs (see UID_STATE_SUFFIX)
    def _state_path(self) -> Optional[str]:
        """
        The file the per-slot UIDs are remembered in, None when AFC names no var
        file - in which case nothing is read or written and the guard behaves as
        it did before this file existed.
        """
        var = getattr(self.afc, "VarFile", None)
        return f"{var}{UID_STATE_SUFFIX}" if var else None

    def _load_slot_uids(self) -> None:
        """
        Read back the UIDs remembered from earlier boots, at klippy:ready.

        A missing file is an ordinary first boot. A corrupt one is not worth
        failing a startup over either: what is lost is one exclusion, which costs
        a sweep rather than a wrong spool - so it is logged and startup goes on.
        Entries are validated here, not trusted: the file is editable by hand and
        a bad slot number would otherwise sit in `_slot_uid` forever.
        """
        path = self._state_path()
        if not path or not os.path.exists(path):
            return
        try:
            with open(path) as f:
                slots = (json.load(f) or {}).get("slot_uid") or {}
            if not isinstance(slots, dict):
                raise ValueError(f"slot_uid is {type(slots).__name__}, expected an object")
        except Exception as e:
            self._log("warning", f"the remembered tag UIDs could not be read from {path} "
                      f"({e}); the shared-reader guard starts empty, so the first read on each "
                      "slot pair runs without it")
            return
        kept = 0
        for unit_name, by_slot in slots.items():
            if not isinstance(by_slot, dict):
                continue
            for slot, uid in by_slot.items():
                try:
                    key = (str(unit_name), int(slot))
                except (TypeError, ValueError):
                    continue
                uid = norm_uid(uid)
                if uid:
                    self._slot_uid[key] = uid
                    kept += 1
        self._log("debug", f"{kept} remembered tag UID(s) read back from {path}")

    def _save_slot_uids(self) -> None:
        """
        Write the remembered UIDs out, replacing the file in one step.

        Written inline rather than handed to a writer thread as `AFC.save_vars`
        is: this is one short line per slot, written at most once per read and
        never while the toolhead is moving to a position, whereas AFC's file
        carries every lane and is rewritten on every lane event. The temp file
        and `os.replace` are the part worth copying from it - a crash mid-write
        then leaves the previous file rather than half of this one.

        A failure is logged and dropped. The next restart starts the guard empty,
        which is where it was before any of this existed.
        """
        path = self._state_path()
        if not path:
            return
        by_unit: Dict[str, Dict[str, str]] = {}
        for (unit_name, slot), uid in sorted(self._slot_uid.items()):
            by_unit.setdefault(unit_name, {})[str(slot)] = uid
        tmp = f"{path}.tmp"
        try:
            with open(tmp, "w") as f:
                json.dump({"slot_uid": by_unit}, f, indent=4)
                f.flush()
                os.fsync(f.fileno())
            os.replace(tmp, path)
        except Exception as e:
            self._log("error", f"the remembered tag UIDs could not be saved to {path} ({e}); "
                      "the shared-reader guard will start empty after the next restart")

    def _remember_uid(self, unit_name: str, slot: int, uid: str) -> None:
        """
        Record the UID last read on a slot, for this boot and the next.

        :param uid: UID hex as read; stored normalised
        """
        key = (str(unit_name), int(slot))
        uid = norm_uid(uid)
        if not uid or self._slot_uid.get(key) == uid:
            # Nothing to write: re-reading the same tag is the common case, and
            # a no-op here keeps a repeated insert from rewriting the file.
            return
        self._slot_uid[key] = uid
        self._save_slot_uids()

    def _forget_uid(self, unit_name: str, slot: int) -> None:
        """
        Drop a slot's remembered UID: the spool it belonged to is gone, or the
        tag turned out to be the other slot's. A slot with no tag must not go on
        excluding the UID it used to hold.
        """
        if self._slot_uid.pop((str(unit_name), int(slot)), None) is None:
            return
        self._save_slot_uids()

    def _log(self, level: str, msg: str) -> None:
        if self.logger is not None:
            getattr(self.logger, level)(f"ACE UID: {msg}")

    def _stat_reset(self) -> None:
        self._stat_attempts = 0
        self._stat_seconds = 0.0
        self._stat_recoveries = 0
        self._end_version = None

    def _stat_line(self) -> str:
        """
        Read attempts and rate for the scan just finished, the register timeouts
        it carried on through, and the VersionReg read before the reader was
        powered off. Instrumentation only.
        """
        rate = (self._stat_attempts / self._stat_seconds) if self._stat_seconds > 0.0 else 0.0
        ver = "none" if self._end_version is None else f"0x{self._end_version:02X}"
        return (f"{self._stat_attempts} read attempts in {self._stat_seconds:.2f}s "
                f"({rate:.1f}/s), {self._stat_recoveries} register timeouts, "
                f"end-of-scan VersionReg {ver}")

    # Lane and unit lookup
    @staticmethod
    def _is_ace2(unit: Any) -> bool:
        return any(c.__name__ == "afcACE2" for c in type(unit).__mro__)

    def _lane_slot(self, lane: Any) -> Tuple[Any, Optional[int]]:
        """
        The lane's ACE 2 unit and 0-based slot, (None, None) for any other lane.
        """
        unit = getattr(lane, "unit_obj", None)
        if unit is None or not self._is_ace2(unit):
            return None, None
        slot = getattr(unit, "_slot_map", {}).get(lane.name)
        if slot is None or not 0 <= int(slot) < unit.SLOTS_PER_UNIT:
            return None, None
        return unit, int(slot)

    def _lane_at(self, unit: Any, slot: int) -> Any:
        for name, s in getattr(unit, "_slot_map", {}).items():
            if int(s) == slot:
                return self.afc.lanes.get(name)
        return None

    def _sibling_uid(self, unit: Any, slot: int) -> Tuple[Any, Optional[str]]:
        """
        The lane on the slot sharing this slot's reader and the UID last read
        there, while that lane still holds a spool.
        """
        sib = slot ^ 1
        lane = self._lane_at(unit, sib)
        if lane is None or not getattr(lane, "prep_state", False):
            return lane, None
        return lane, self._slot_uid.get((unit.name, sib))

    @staticmethod
    def _cancelled(unit: Any, lane: Any) -> bool:
        """
        Whether an eject has asked AFC to end the lane's staging. The eject waits
        for that, and clears the lane itself.
        """
        return lane.name in getattr(unit, "_staging_cancel", ())

    def _forget_insert(self, lane: Any) -> None:
        """
        Drop what this insert's read noted, so the next one does not find it.
        """
        for notes in (self._staged, self._bare, self._tagged):
            notes.pop(lane.name, None)

    def _unit_idle(self, unit: Any) -> bool:
        conn = getattr(unit, "_ace", None)
        return (conn is not None
                and getattr(conn, "connected", False)
                and not getattr(unit, "_operation_active", False)
                and (getattr(unit, "_cached_hw_status", {}) or {}).get("status") == "ready")

    # Reading
    def _bring_field_up(self, mfrc: Mfrc522) -> None:
        """
        Reset the chip, raise the RF field and leave the tag time to power up.

        Once per scan (see `_reader`), and again only when a dropped register
        command has left the chip in an unknown state (see `_poll_for_uid`) -
        never per attempt: the soft reset switches the antenna off and the six
        register writes after it keep the field down for six more serial round
        trips, so a tag re-powered here cannot answer until the guard wait
        below is over.
        """
        mfrc.reset()
        mfrc.antenna_on()
        self.reactor.pause(self.reactor.monotonic() + FIELD_GUARD_SECONDS)

    def _recover_reader(self, mfrc: Mfrc522) -> bool:
        """
        Put the chip back in a known state after a dropped register command.

        The stall that swallowed the command outlasts it - a lost scan is one
        stall taking a command *and* its resend - so the reset can be
        swallowed too - and a half-written reset is worse than none, leaving the
        chip at power-on defaults with no Force100ASK and no CRC preset, which
        reads nothing at all. So say whether it landed and let the caller try
        again rather than shout at the tag with the chip in that state.

        :return bool: True when the chip is reset and the field is back up
        """
        try:
            self._bring_field_up(mfrc)
            return True
        except ACETimeoutError as e:
            self._log("debug", f"the reader swallowed the reset too ({e}); "
                      "trying it again before the next read attempt")
            return False

    @contextmanager
    def _reader(self, unit: Any, slot: int) -> Iterator[Tuple[RegLink, Mfrc522]]:
        """
        Hold the slot pair's MFRC522: take it from the firmware, power it on and
        check it answers, then hand it back however the caller leaves.

        With `skip_factory_autostage: True` AFC_ACE2 has already turned identify
        off on every slot for good, so the identify commands here are a no-op
        kept for the other setting; the reader power is the part that matters,
        and it is sent synchronously so it lands before any feed starts.

        :param unit: AFC_ACE2 unit
        :param slot: 0-based slot whose reader to take
        :return Iterator: yields (register link, MFRC522 driver)
        """
        reader = slot >> 1
        pair = (reader * 2, reader * 2 + 1)
        link = RegLink(unit, reader, self.reg_timeout)
        version = -1
        try:
            # Identify off on both slots of the pair frees the reader: the
            # firmware's identify loop gates its power
            for s in pair:
                link.set_identify(s, False)
            self.reactor.pause(self.reactor.monotonic() + 0.1)
            link.reader_power(True)
            self.reactor.pause(self.reactor.monotonic() + 0.1)
            mfrc = Mfrc522(link)
            # Once per scan, never per read attempt: the tag needs the
            # ISO 14443-A guard time and its own power-up before it answers,
            # which an attempt that resets first can never give it. Bring the
            # field up here and leave it up for the whole scan.
            self._bring_field_up(mfrc)
            version = link.reg_read(VersionReg)
            if version in (0x00, 0xFF):
                raise IOError(f"reader {reader} not answering (VersionReg 0x{version:02X})")
            yield link, mfrc
        finally:
            # Instrumentation only: is the reader still ours at the end of the
            # scan, or did the firmware take it back mid-way? Read before the
            # power-off below, which is what would mask the answer.
            try:
                self._end_version = link.reg_read(VersionReg)
                again = link.reg_read(VersionReg)
                self._log("debug", f"reader {reader} VersionReg start 0x{version:02X} "
                          f"end 0x{self._end_version:02X} 0x{again:02X}")
            except Exception as e:
                self._end_version = None
                self._log("debug", f"reader {reader} end-of-scan VersionReg read failed: {e}")
            try:
                link.reader_power(False)
            except Exception as e:
                self._log("debug", f"reader {reader} power-off failed: {e}")
            # Identify goes back as AFC_ACE2 keeps it: on unless
            # skip_factory_autostage leaves the staging to AFC
            restore = not getattr(unit, "skip_factory_autostage", False)
            if restore:
                for s in pair:
                    try:
                        link.set_identify(s, True)
                    except Exception:
                        self._log("error", f"slot {s} identify restore failed")

    def _poll_for_uid(self, mfrc: Mfrc522, seconds: float, exclude: Set[str],
                      seen: List[str], interval: Optional[float] = None,
                      give_up: Optional[Callable[[], bool]] = None) -> Optional[str]:
        """
        Poll an already-powered reader for a tag UID not in `exclude`.

        A register command the ACE drops costs the attempt it was in, not the
        poll: the chip is reset, the field brought back up and the next attempt
        goes out. Only `MAX_REG_TIMEOUT_RECOVERIES` of those are allowed, after
        which the reader is taken to be gone and the timeout is raised.

        :param seconds: how long to keep polling
        :param seen: collects every UID that answered
        :param interval: pause between polls, `poll_interval` by default
        :param give_up: called each round; True stops the poll early
        :return Optional[str]: the UID, None when none answered in time
        :raises ACETimeoutError: too many dropped register commands
        """
        pause = self.poll_interval if interval is None else interval
        began = self.reactor.monotonic()
        deadline = began + seconds
        recoveries = 0
        attempt = 0
        while True:
            uid = None
            dropped: Optional[ACETimeoutError] = None
            try:
                # Wake the field while nothing is known to be asleep - the
                # neighbour has to be identified before it can be halted - and
                # then leave the sleepers alone, re-syncing every
                # WAKE_EVERY_ATTEMPTS in case a tag ended up out of REQA's
                # reach. Waking every time is what held the rate at 0.8/s, and
                # reading `halted` rather than counting from zero is what lets
                # the feed poll start without re-walking what the parked poll
                # already put to sleep.
                uid = mfrc.read_uid(is_excluded=lambda u: u in exclude, seen=seen,
                                    wake=(not mfrc.halted
                                          or attempt % WAKE_EVERY_ATTEMPTS == 0))
            except ACETimeoutError as e:
                # The ACE lost a register command of ours. That costs this one
                # attempt and nothing more: the chip is left mid-exchange, so
                # put it back in a known state and keep scanning. Before this,
                # one dropped command threw away the whole staging feed - and
                # with it every number the scan would have reported.
                dropped = e
            attempt += 1
            # Instrumentation only: count the attempt and the time it took
            self._stat_attempts += 1
            self._stat_seconds += self.reactor.monotonic() - began
            began = self.reactor.monotonic()
            self._collided |= mfrc.collided
            if dropped is not None:
                recoveries += 1
                self._stat_recoveries += 1
                if recoveries > MAX_REG_TIMEOUT_RECOVERIES:
                    # Beyond this the reader is not coming back and every
                    # further command costs reg_timeout seconds of the scan.
                    raise dropped
                self._log("debug", f"register command dropped mid-read "
                          f"({dropped}); resetting the reader and carrying on "
                          f"(recovery {recoveries}/{MAX_REG_TIMEOUT_RECOVERIES})")
                # Every swallowed reset counts against the same budget, so a
                # stall is waited out - each try costs reg_timeout, which is
                # what makes this patient enough to be worth doing - but a dead
                # reader still gives up inside a handful of commands.
                while not self._recover_reader(mfrc):
                    recoveries += 1
                    self._stat_recoveries += 1
                    if recoveries > MAX_REG_TIMEOUT_RECOVERIES:
                        raise dropped
                    self.reactor.pause(self.reactor.monotonic() + pause)
            elif uid is not None:
                return uid
            if self.reactor.monotonic() >= deadline:
                return None
            if give_up is not None and give_up():
                return None
            self.reactor.pause(self.reactor.monotonic() + pause)

    def _poll_uid(self, unit: Any, slot: int, seconds: float,
                  exclude: Set[str]) -> Tuple[Optional[str], List[str]]:
        """
        Take the slot's reader from the firmware, poll it for a tag UID not in
        `exclude` for up to `seconds`, then hand the reader back.

        :return tuple: (UID or None, every UID seen)
        """
        seen: List[str] = []
        self._collided = False
        with self._reader(unit, slot) as (_link, mfrc):
            return self._poll_for_uid(mfrc, seconds, exclude, seen), seen

    def _unit_blocked(self, unit: Any) -> Optional[str]:
        """
        Why the unit cannot be read right now, None when it can.

        :return Optional[str]: a reason for the log, None when the register
            commands are usable on the current connection
        """
        conn = getattr(unit, "_ace", None)
        if conn is None or not getattr(conn, "connected", False):
            return f"{unit.name} is not connected"
        return self._no_register_commands(unit)

    def _no_register_commands(self, unit: Any) -> Optional[str]:
        """
        Why the unit's firmware cannot be asked for a UID at all, None when it
        can. On such a unit the ACE's own tag read is all a lane has, so a UID
        that was not read says nothing about the lane's data.
        """
        conn = getattr(unit, "_ace", None)
        firmware = str((getattr(conn, "device_info", None) or {}).get("firmware", ""))
        if self.firmware_match not in firmware.upper():
            return (f"{unit.name} firmware {firmware or '(unknown)'} has no MFRC522 "
                    "register commands (flash AFC_ACE2PRO.bin)")
        if self._unsupported.get(unit.name) is conn:
            return (f"{unit.name} firmware has no MFRC522 register commands "
                    "(flash AFC_ACE2PRO.bin)")
        return None

    def read_lane(self, lane: Any, seconds: float) -> Dict[str, Any]:
        """
        Read the UID of the lane's spool, skipping the tag of the spool on the
        shared-reader sibling slot.

        :return dict: uid (or None), seen, and error when the read could not run
        """
        unit, slot = self._lane_slot(lane)
        if unit is None:
            return {"uid": None, "seen": [], "error": f"{lane.name} is not an ACE 2 lane"}
        blocked = self._unit_blocked(unit)
        if blocked:
            return {"uid": None, "seen": [], "error": blocked}
        conn = getattr(unit, "_ace", None)
        key = (unit.name, slot)
        # One reader serves a slot pair, so one read per pair at a time
        reader_key = (unit.name, slot >> 1)
        if reader_key in self._busy:
            return {"uid": None, "seen": [], "error": "the reader is busy with another read"}
        sib_lane, sib_uid = self._sibling_uid(unit, slot)
        exclude = {sib_uid} if sib_uid else set()
        self._busy.add(reader_key)
        try:
            uid, seen = self._poll_uid(unit, slot, seconds, exclude)
        except Exception as e:
            if self._reg_ok.get(unit.name) is not conn:
                # Never answered a register command on this connection: stock
                # or OpenCubic firmware. Don't try again until it reconnects.
                self._unsupported[unit.name] = conn
                self._log("warning", f"{unit.name}: no answer to MFRC522 register commands "
                          f"({e}); tag UIDs need the AFC ACE 2 Pro firmware (AFC_ACE2PRO.bin)")
            return {"uid": None, "seen": [], "error": str(e)}
        finally:
            self._busy.discard(reader_key)
        self._reg_ok[unit.name] = conn
        result: Dict[str, Any] = {"uid": uid, "seen": seen, "sibling": None,
                                  "collided": self._collided}
        if uid is None and sib_uid and sib_uid in seen:
            result["sibling"] = sib_lane.name
        if uid is not None:
            self._remember_uid(key[0], key[1], uid)
            try:
                unit._slot_inventory[slot]["uid"] = uid
            except Exception:
                pass
        return result

    # Spoolman
    def lookup_uid(self, uid: str, unit_name: str) -> Lookup:
        """
        Ask Spoolman what the tag is linked to: POST /v1/tag/scan through
        Moonraker's proxy. Spoolman matches the UID itself, and also tells its
        scan listeners which reader saw the tag. Never creates anything.

        :param uid: tag UID, uppercase hex
        :param unit_name: ACE unit, names the reader
        :return Lookup: what Spoolman answered
        """
        moonraker = getattr(self.afc, "moonraker", None)
        if getattr(self.afc, "spoolman", None) is None or moonraker is None:
            return "down", None
        payload = {"request_method": "POST", "path": "/v1/tag/scan",
                   "use_v2_response": True,
                   "body": {"uid": norm_uid(uid), "reader_id": reader_id(unit_name),
                            "name": f"AFC {unit_name}"}}
        req = Request(urljoin(moonraker.host, "server/spoolman/proxy"),
                      json.dumps(payload).encode(),
                      headers={"Content-Type": "application/json"}, method="POST")
        resp = moonraker._get_results(req, print_error=False)
        if not isinstance(resp, dict):
            return "down", None
        err = resp.get("error")
        if err:
            # 404/405: the route isn't there, a Spoolman before native tags
            code = err.get("status_code") if isinstance(err, dict) else None
            return ("old" if code in (404, 405) else "down"), None
        scan = resp.get("response")
        if not isinstance(scan, dict):
            return "down", None
        if scan.get("matched_spool_id") is not None:
            return "spool", int(scan["matched_spool_id"])
        if scan.get("matched_filament_id") is not None:
            return "filament", int(scan["matched_filament_id"])
        return "none", None

    def _spool_holder(self, lane: Any, spool_id: int) -> Any:
        """
        The other lane AFC already has this spool on, loaded or not.

        :return Any: that lane, None when no other lane claims the spool
        """
        return next((other for other in self.afc.lanes.values()
                     if other is not lane and other.spool_id == spool_id), None)

    def _tag_holder(self, lane: Any, uid: str, unit_name: str = "") -> Any:
        """
        The *loaded* lane whose spool this tag belongs to - `apply_uid`'s holder
        question asked without applying anything, so a caller can act on the
        answer before it has committed to anything.

        One Spoolman round trip, the same one `apply_uid` makes on this path a
        moment later, so asking here is a reordering rather than an extra call.

        **Every other answer is None, an unreachable Spoolman included.** The
        tag is then treated as possibly this lane's own and the caller behaves
        as it did before the question existed; a Spoolman outage must not turn
        every parked read into a whole staging sweep.

        :return Any: the loaded lane holding it, None when it may be this
            lane's own
        """
        kind, found = self.lookup_uid(uid, unit_name or "ace")
        if kind != "spool" or found is None:
            return None
        holder = self._spool_holder(lane, int(found))
        if holder is None or not getattr(holder, "prep_state", False):
            # No other lane claims the spool, or the one that does is empty and
            # only remembering it - in which case the spool moved here and
            # `apply_uid` is the thing that should decide, not this.
            return None
        return holder

    def apply_uid(self, lane: Any, uid: str, sibling_lane: Any, gcmd: Any,
                  unit_name: str = "") -> Tuple[str, bool]:
        """
        Set the spool Spoolman links to `uid` on the lane.

        :return tuple: (message, True when the tag turned out to be the
            sibling's spool, so the read should go on without it)
        """
        self._unnamed.pop(lane.name, None)
        kind, found = self.lookup_uid(uid, unit_name or "ace")
        if kind == "down":
            self._unnamed[lane.name] = Unread(
                f"tag {uid} was read, but Spoolman can't be reached", tag=uid)
            return f"{lane.name}: tag {uid}, Spoolman not reachable", False
        if kind == "old":
            return (f"{lane.name}: tag {uid}, Spoolman has no tag API "
                    "(needs Spoolman 0.27 or newer)"), False
        if kind == "filament":
            return (f"{lane.name}: tag {uid} is linked to filament {found} in Spoolman, "
                    "not to a spool; lane left as is"), False
        if kind != "spool" or found is None:
            return f"{lane.name}: tag {uid} is not linked to a spool in Spoolman", False
        spool_id = found
        if lane.spool_id == spool_id:
            return f"{lane.name}: tag {uid} = spool {spool_id}, already set", False
        holder = self._spool_holder(lane, spool_id)
        if holder is not None:
            if getattr(holder, "prep_state", False):
                if holder is sibling_lane:
                    # The shared reader saw the neighbour's spool
                    return f"{lane.name}: tag {uid} is {holder.name}'s spool {spool_id}", True
                return (f"{lane.name}: tag {uid} = spool {spool_id}, but {holder.name} has it "
                        f"and is loaded; not set (clear {holder.name} first)"), False
            # An empty lane still remembering the spool: it moved here
            self.afc.spool.clear_values(holder)
        if not self.afc.spool.set_spoolID(lane, spool_id, gcmd=gcmd):
            self._unnamed[lane.name] = Unread(
                f"tag {uid} = spool {spool_id}, but its data could not be fetched",
                tag=uid, warned=True)
            return f"{lane.name}: tag {uid} = spool {spool_id}, Spoolman lookup failed", False
        if lane.name == getattr(self.afc, "current", None):
            self.afc.spool.set_active_spool(spool_id)
        moved = f" (moved from {holder.name})" if holder is not None else ""
        return f"{lane.name}: tag {uid} = spool {spool_id}{moved}", False

    def read_and_apply(self, lane: Any, seconds: float, apply: bool, gcmd: Any) -> str:
        """
        Read the lane's tag UID and, with `apply`, set its Spoolman spool.

        :return str: one line for the console and AFC.log
        """
        return self._read_and_apply(lane, seconds, apply, gcmd)[0]

    def _read_and_apply(self, lane: Any, seconds: float, apply: bool,
                        gcmd: Any) -> Tuple[str, bool]:
        """
        `read_and_apply`, and whether a tag of this lane's own was read.
        """
        unit, slot = self._lane_slot(lane)
        sib_lane = self._lane_at(unit, slot ^ 1)
        msg = ""
        for _ in range(2):
            res = self.read_lane(lane, seconds)
            if res.get("error"):
                return f"{lane.name}: {res['error']}", False
            uid = res["uid"]
            if uid is None:
                if res.get("sibling"):
                    return (f"{lane.name}: only {res['sibling']}'s tag answered; turn "
                            f"{lane.name}'s spool so its tag faces the reader"), False
                if res.get("collided"):
                    return (f"{lane.name}: two tags answered at once (both spools of the "
                            "pair face the reader); turn one spool a little and read again"), False
                return (msg + "; " if msg else "") + f"{lane.name}: no tag answered", False
            self._last[lane.name] = {"uid": uid, "time": self.reactor.monotonic()}
            if not apply:
                return f"{lane.name}: tag {uid}", True
            msg, sibling = self.apply_uid(lane, uid, sib_lane, gcmd,
                                          getattr(unit, "name", ""))
            self._last[lane.name]["spool_id"] = lane.spool_id
            if not sibling:
                return msg, True
            # Seen through the shared reader: it is the sibling's tag, so read
            # again with it halted
            self._remember_uid(unit.name, slot ^ 1, uid)
            self._forget_uid(unit.name, slot)
            self._last.pop(lane.name, None)
        return msg, False

    # Stage-feed read
    def _stage_budget(self, unit: Any, lane: Any, ctx: Dict[str, Any]) -> float:
        """
        How far AFC_ACE will take this insert's staging feed, in mm.

        `_feed_to_hub_probing` stages `ctx['initial'] + (dist_hub +
        afc_bowden_length - load_approach_length)`, but `ctx` carries only the
        first term, so the rest is re-derived here. J0eB0l's `_run_stage_scan`
        caps its scan at `initial + lane.dist_hub` instead, which collapses to
        ~60 mm under Cart's defaults, so do not copy it.

        This is AFC's distance, not the scan's: it is how much filament is going
        in either way. How far the *scan* feeds is `stage_scan_dist`, which is
        about the spool, not the bowden; `_stage_scan` takes the smaller of the
        two and leaves the remainder to AFC at `feed_speed`.

        :return float: the whole staging distance, 0.0 when it cannot be derived
        """
        hub = getattr(lane, "hub_obj", None)
        bowden = float(getattr(hub, "afc_bowden_length", 0.0) or 0.0)
        approach = min(max(float(getattr(unit, "load_approach_length", 0.0) or 0.0), 0.0),
                       bowden)
        fast = float(getattr(lane, "dist_hub", 0.0) or 0.0) + bowden - approach
        # Use ctx's initial, the same value AFC will stage the remainder from,
        # but say so when the unit disagrees with it.
        initial = max(float(ctx.get("initial") or 0.0), 0.0)
        unit_initial = max(float(getattr(unit, "stage_initial_dist", 0.0) or 0.0), 0.0)
        if abs(initial - unit_initial) > 0.5:
            self._log("warning", f"{lane.name}: staging initial {initial:.0f}mm from the hook "
                      f"but {unit_initial:.0f}mm on {unit.name}; using the hook's")
        if initial <= 0.0:
            # skip_factory_autostage is off, so the firmware still owns the
            # preload and only the post-preload stretch is ours to scan. That is
            # under one spool revolution (finding 12) - option 1, not option 2.
            self._log("info", f"{lane.name}: {unit.name} has skip_factory_autostage off, so the "
                      f"scan window is only {fast:.0f}mm and may not sweep a full spool")
        return max(initial + fast, 0.0)

    @staticmethod
    def _fold_signed(raw: Any) -> Optional[float]:
        """
        The ACE's `decoder` counter folded back to signed.

        It is a signed counter transported as uint64, so a retract reads as
        ~2**64 (slot 1 sat at 18446744073709551611 = -5 on a parked unit).
        Cart's `AFC_ACE_FEED_INFO` prints it unfolded, which is why its ratio
        column is nonsense on any slot whose last move went backwards.

        :return Optional[float]: the signed value, None when it is not a number
        """
        try:
            val = int(raw)
        except (TypeError, ValueError):
            return None
        return float(val - (1 << 64) if val >= (1 << 63) else val)

    def _feed_info(self, unit: Any, slot: int) -> Optional[Tuple[float, Optional[float]]]:
        """
        The slot's two per-move distance counters, as the ACE reports them.

        `get_feed_info` is the only per-slot distance the unit exposes
        (AFC_ACE.cmd_AFC_ACE_FEED_INFO, which names the fields). They are not
        the same measurement: `length` is the **commanded** mm of the current
        move, `decoder` is what the **encoder** saw, and Cart's own note puts
        the encoder at ~1.2342x the commanded length, with a reading well under
        that meaning slip. Both reset per move, so neither can be read after the
        fact - a scan has to sample them while it still owns the move.

        Nothing is credited from `decoder` yet: picking between the two needs the
        pair logged side by side on real hardware first, and under-crediting the
        staging is the dangerous direction.

        :return Optional[Tuple[float, Optional[float]]]: (length, decoder),
            decoder None when the firmware does not report one; None when the
            unit cannot answer at all
        """
        try:
            conn = getattr(unit, "_ace", None)
            if conn is None or not getattr(conn, "connected", False):
                return None
            feeds = (conn.send_command("get_feed_info", timeout=2.0) or {}).get("feed_info") or []
            if slot >= len(feeds):
                return None
            fi = feeds[slot] or {}
            return float(fi.get("length", 0.0)), self._fold_signed(fi.get("decoder"))
        except Exception as e:
            self._log("debug", f"slot {slot} feed info unavailable: {e}")
            return None

    def _feed_length(self, unit: Any, slot: int) -> Optional[float]:
        """
        The slot's commanded fed length counter, as the ACE reports it.

        :return Optional[float]: `length` for the slot, None when unavailable
        """
        info = self._feed_info(unit, slot)
        return None if info is None else info[0]

    def _feed_guard(self, lane: Any, slot: int, length: float) -> bool:
        """
        Whether a move this module is about to command is a sane distance.

        A corrupted distance is the one failure here that damages hardware
        rather than costing a read, so it is refused rather than clamped: the
        caller then leaves the whole feed to AFC, which is the safe direction.

        :return bool: True to go ahead
        """
        if not 0.0 < float(length) <= MOVE_MAX_MM:
            self._log("error", f"{lane.name}: refusing a {float(length):.0f}mm feed on slot {slot} "
                      f"- outside 0-{MOVE_MAX_MM:.0f}mm (corrupted distance accounting?)")
            return False
        return True

    def _stop_feed_verified(self, conn: Any, slot: int, lane: Any) -> Tuple[bool, int]:
        """
        Stop the slot's feed and check the unit accepted it.

        Cart's `stop_feed_filament` is fire-and-forget, so a refusal reads as a
        success and the unit runs on. Sent through `send_command` the refusal
        raises instead, and a refusal is worth retrying: it means *busy*, not
        *no*.

        Any exception counts as a rejection to retry - a timeout says the stop
        may never have arrived, and a refusal says it arrived and was declined.
        Neither stopped the slot, which is all the caller needs to know. (The
        classes live in AFC_ACE; catching them by name here would couple this
        module to that import for no gain.)

        :return Tuple[bool, int]: accepted, tries spent
        """
        last = ""
        for attempt in range(1, STOP_FEED_RETRIES + 1):
            try:
                conn.send_command("stop_feed_filament", params={"index": slot},
                                  timeout=STOP_FEED_TIMEOUT)
                return True, attempt
            except Exception as e:
                last = str(e)
                if attempt < STOP_FEED_RETRIES:
                    self.reactor.pause(self.reactor.monotonic() + STOP_FEED_RETRY_DELAY)
        self._log("warning", f"{lane.name}: the unit did not accept a stop for slot {slot} in "
                  f"{STOP_FEED_RETRIES} tries ({last}); it may run the rest of the commanded feed")
        return False, STOP_FEED_RETRIES

    def _wait_motion_settled(self, unit: Any, slot: int,
                             expect_start: bool = False) -> Dict[str, Any]:
        """
        Wait until the slot's own counters stop changing.

        This is what replaces a fixed sleep after a stop. It answers the
        question the sleep assumed away - how long the slot really keeps moving
        - and it is also the honest moment to read the distance, since a counter
        sampled while the slot is still turning under-reports the move: an
        earlier build credited 223mm of a longer move that way.

        :param expect_start: True when the move is only just commanded, so
            stillness does not count until the counter has moved at least once
        :return Dict[str, Any]: seconds, after (`length`), decoder, moved,
            settled, capped, started
        """
        began = self.reactor.monotonic()
        first: Optional[Tuple[float, Optional[float]]] = None
        last = first
        same = 0
        failed = 0
        moving = not expect_start
        capped = False
        while True:
            now = self._feed_info(unit, slot)
            if now is None:
                # A lost reply says nothing about the slot: ask again
                failed += 1
                if first is None and failed >= SETTLE_NO_COUNTER_TRIES:
                    self.reactor.pause(self.reactor.monotonic() + SETTLE_FALLBACK_SECONDS)
                    return {"seconds": self.reactor.monotonic() - began, "after": None,
                            "decoder": None, "moved": None, "settled": False,
                            "capped": False, "started": False}
            elif first is None:
                first = last = now
                # A start that fell inside a lost reply cannot be waited for
                moving = moving or failed > 0
            elif now != last:
                moving = True
                same = 0
                last = now
            elif moving:
                same += 1
                if same >= SETTLE_SAMPLES_EQUAL:
                    break
            if self.reactor.monotonic() - began >= SETTLE_MAX_SECONDS:
                capped = True
                break
            self.reactor.pause(self.reactor.monotonic() + SETTLE_POLL_INTERVAL)
        if first is None or last is None:
            return {"seconds": self.reactor.monotonic() - began, "after": None, "decoder": None,
                    "moved": None, "settled": False, "capped": True, "started": False}
        return {"seconds": self.reactor.monotonic() - began, "after": last[0],
                "decoder": last[1], "moved": last[0] - first[0],
                "settled": not capped, "capped": capped, "started": moving}

    def _confirm_idle(self, unit: Any, conn: Any, slot: int) -> Optional[float]:
        """
        Wait until the unit's status says the slot is not moving, twice running.

        :return Optional[float]: when it did, None when it never would
        """
        began = self.reactor.monotonic()
        idle = 0
        while self.reactor.monotonic() - began < SETTLE_MAX_SECONDS:
            try:
                moving = unit._slot_is_moving(conn.get_status(timeout=2.0), slot)
            except Exception as e:
                self._log("debug", f"slot {slot} status unavailable: {e}")
                moving = True
            idle = 0 if moving else idle + 1
            if idle >= IDLE_READS:
                return self.reactor.monotonic()
            self.reactor.pause(self.reactor.monotonic() + SETTLE_POLL_INTERVAL)
        return None

    @staticmethod
    def _feed_not_sent(error: Exception) -> bool:
        """
        Whether a failed feed command certainly moved nothing: the unit refused
        it, or there was no connection to send it on. A lost reply or a failed
        write says neither, since the unit may have the command and be feeding.
        """
        if isinstance(error, ACETimeoutError):
            return False
        text = str(error)
        return (re.search(r"^ACE2? command '\w+' failed: code=\d+", text) is not None
                or re.fullmatch(r"ACE2? not connected", text) is not None)

    def _send_feed(self, conn: Any, slot: int, length: float, speed: float) -> None:
        conn.send_command("feed_filament",
                          params={"index": slot, "length": length, "speed": speed},
                          timeout=FEED_ACK_TIMEOUT)

    def _brake(self, unit: Any, conn: Any, slot: int, lane: Any) -> Dict[str, Any]:
        """
        Stop the scan feed, wait for the slot to actually come to rest, and say
        what that took.

        Never raises: it runs on the scan's failure path as well, where the one
        thing that must still happen is that the filament stops moving.

        :return Dict[str, Any]: `_wait_motion_settled`'s result plus accepted/tries
        """
        accepted, tries = self._stop_feed_verified(conn, slot, lane)
        settle = self._wait_motion_settled(unit, slot)
        settle["accepted"] = accepted
        settle["tries"] = tries
        moved = settle.get("moved")
        dec = settle.get("decoder")
        detail = "no counter to watch" if moved is None else (
            f"{moved:.0f}mm more on the slot counter, {settle['seconds']:.2f}s to go still, "
            f"length {settle['after']:.0f} / decoder "
            f"{'none' if dec is None else format(dec, '.0f')}")
        if settle.get("capped"):
            detail += f" (still moving at the {SETTLE_MAX_SECONDS:.0f}s cap)"
        # debug for the healthy shape only. _credit_after_brake warns for a
        # refused stop, a capped settle and a slip past an accepted stop, but
        # a *negative* delta - the counter being reset under the scan by a move
        # that is not ours - passes all three of those tests silently, so that
        # case has to stay on the console on its own account.
        quiet = (accepted and not settle.get("capped")
                 and moved is not None and 0.0 <= moved <= BRAKE_SLIP_MM)
        self._log("debug" if quiet else "info", f"{lane.name}: brake - stop "
                  f"{'accepted on try ' + str(tries) if accepted else 'NOT accepted'}, {detail}")
        return settle

    def _credit_after_brake(self, settle: Dict[str, Any], fed: float, budget: float,
                            lane: Any) -> float:
        """
        What to credit AFC once the brake has been tried.

        A stop the unit never accepted leaves it free to run the rest of the
        commanded feed, and a slot still moving at the settle cap is doing just
        that - in both cases the measurement is of a move that has not finished,
        so crediting it would under-state the staging. Under-stating is the
        direction that pushes filament past the head switch, so the whole budget
        is credited instead: a short stage only costs the stepped approach.

        **The third case, and the reason this is not just the ack:** one run
        logged `stop accepted on try 1` and then 554mm on the slot counter. So an
        accepted stop is necessary and not sufficient, and
        the two explanations left - a second feed that AFC started itself, or a
        stop the unit acked and dropped - cannot be separated by any insert,
        because both predict the 0mm a healthy unit gives. They do not need
        separating: motion after the stop means the move did not end where the
        measurement says, whichever caused it, so the budget is credited. On a
        healthy unit the number is 0mm and this never fires.

        :return float: mm to credit
        """
        moved = settle.get("moved")
        slipped = moved is not None and moved > BRAKE_SLIP_MM
        reset_under_us = moved is not None and moved < 0.0
        if (settle.get("accepted") and not settle.get("capped")
                and not slipped and not reset_under_us):
            return fed
        if slipped and settle.get("accepted") and not settle.get("capped"):
            why = f"the slot ran {moved:.0f}mm past an accepted stop"
        elif reset_under_us:
            # A counter that went backwards was zeroed by a move that is not
            # ours, so the reading it ends on measures that move, not the scan
            # feed - "I do not know", and the safe answer to that is the same as
            # a refused stop. One logged
            # run read -353mm and credited 10mm of a 652mm feed.
            why = f"the slot counter went backwards ({moved:.0f}mm), so it is not the scan's"
        else:
            why = "the scan feed may still be running"
        self._log("warning", f"{lane.name}: {why}, so the staging "
                  f"credit is the whole {budget:.0f}mm rather than the {fed:.0f}mm measured")
        return budget

    def _probe_position(self, mfrc: Mfrc522, uid: str, lane: Any) -> Dict[str, Any]:
        """
        Whether the tag sits where it can be *read*, not merely detected.

        Detection happens at field entry, so a braked stop parks the tag at the
        edge of the field, where multiACE measured reads failing in the way that
        matters most - *"even a double-read UID can pass with a flipped byte"*
        (ace_rc522.py:83-88). This asks the tag for page 0 twice and checks the
        UID it reads back against the one anticollision gave.

        Never raises. It runs after a UID has already been read and applied-in-
        waiting, and a verification step that can throw the read away is worse
        than no verification at all.

        :param uid: the UID anticollision returned, to check the page against
        :return Dict[str, Any]: verdict - "clean", "marginal", "unsupported",
            "gone" or "error" - plus why, and uid_ok (None when not checkable)
        """
        out: Dict[str, Any] = {"verdict": "error", "why": "", "uid_ok": None, "page": None}
        try:
            # REQA first, so the neighbour the scan halted is left asleep, and
            # only then a WUPA - which costs the halt - for a tag that ended up
            # somewhere REQA cannot reach. Both ask for *this* UID by name: a
            # page read checked against the wrong tag's memory would read as a
            # UID mismatch, which is the loudest thing this module says.
            if (mfrc.select_uid(uid) is None
                    and mfrc.select_uid(uid, wake=True) is None):
                # Nothing selects here any more. Either the tag has left the
                # field or this position is too marginal to activate - both are
                # answered by moving on, so they share a verdict.
                out.update(verdict="gone", why="the tag no longer selects")
                return out
            data, why = mfrc.probe_page(CENTRE_PROBE_PAGE)
            if data is None:
                # A NAK is the tag saying it has no READ command (or wants
                # authentication first). No position fixes that.
                out.update(verdict="unsupported" if why.startswith("NAK") else "marginal",
                           why=why)
                return out
            page_uid = uid_from_page0(data, len(uid) // 2)
            out.update(verdict="clean", why="ok", page=data.hex().upper(),
                       uid_ok=None if page_uid is None else page_uid == norm_uid(uid))
            return out
        except Exception as e:
            # Includes ACETimeoutError: a dropped register command here costs
            # the probe, never the read it was checking.
            out.update(why=str(e))
            self._log("debug", f"{lane.name}: the page probe failed ({e}); "
                      "the UID stands on anticollision alone")
            return out

    def _centre_on_read(self, unit: Any, conn: Any, slot: int, lane: Any, mfrc: Mfrc522,
                        uid: str, room: float, watch: FeedWatch) -> Dict[str, Any]:
        """
        Nudge the spool forward until page 0 reads cleanly twice, or give up.

        Forward only, in `CENTRE_STEP_MM` steps, at most `CENTRE_MAX_STEPS` of
        them, and never more than `room` - the staging distance AFC would have
        fed anyway - so centring costs no net filament and cannot overrun the
        head switch. No stop is sent per step: a fixed-length move of this size
        self-completes (multiACE ace_rc522.py:204), so the step waits for the
        counter to start and stop instead.

        Never raises, for `_probe_position`'s reason, and never changes which
        UID is applied - this verifies a read, it does not replace one.

        :param room: mm of the staging budget still unspent
        :param watch: the scan feed's watch, whose head switch stop covers the
            steps as well
        :return Dict[str, Any]: the last probe's fields plus steps and moved
        """
        probe = self._probe_position(mfrc, uid, lane)
        moved = 0.0
        steps = 0
        while probe["verdict"] in ("marginal", "gone"):
            if self._cancelled(unit, lane):
                probe["why"] += "; the lane is being ejected"
                break
            if steps >= CENTRE_MAX_STEPS:
                probe["why"] += f"; gave up after {CENTRE_MAX_STEPS} steps"
                break
            if CENTRE_STEP_MM > room - moved:
                probe["why"] += "; no staging distance left to borrow for a step"
                break
            if watch.check_switch():
                probe["why"] += "; the filament is at the head switch"
                break
            if not self._feed_guard(lane, slot, CENTRE_STEP_MM):
                break
            watch.stop_at_switch = True
            failed: Optional[Exception] = None
            try:
                self._send_feed(conn, slot, CENTRE_STEP_MM, self.stage_speed)
            except Exception as e:
                failed = e
                probe["why"] += f"; a centring step failed ({e})"
                self._log("debug", f"{lane.name}: centring step {steps + 1} failed ({e})")
                if self._feed_not_sent(e):
                    break
            # expect_start: the move is only just commanded, so stillness does
            # not count until the counter has moved at least once. A step whose
            # reply was lost is long done if it ran at all.
            settle = self._wait_motion_settled(unit, slot, expect_start=failed is None)
            steps += 1
            # Credit the larger of the two: over-reporting leaves the staging
            # short for the stepped approach, under-reporting pushes filament
            # past the head switch (see `_stage_scan`).
            stepped = settle.get("moved")
            moved += max(CENTRE_STEP_MM, 0.0 if stepped is None else float(stepped))
            if failed is not None:
                break
            probe = self._probe_position(mfrc, uid, lane)
        probe["steps"] = steps
        probe["moved"] = moved
        uid_ok = probe.get("uid_ok")
        detail = {True: ", UID confirmed against page 0",
                  False: ", BUT PAGE 0 DISAGREES WITH THE UID ANTICOLLISION READ",
                  None: ""}[uid_ok]
        if probe["verdict"] != "clean":
            detail = f" ({probe['why']})"
        # info only when something actually happened: a verdict other than
        # clean, any step (filament moved), or page 0 contradicting the
        # anticollision UID. The boring case - clean, 0 steps, UID confirmed -
        # is every run to date, so it goes to debug.
        quiet = probe["verdict"] == "clean" and steps == 0 and uid_ok is not False
        self._log("debug" if quiet else "info",
                  f"{lane.name}: centre - {probe['verdict']}{detail}, "
                  f"{steps} step(s), {moved:.0f}mm")
        return probe

    def _feed_watch(self, unit: Any, slot: int, ctx: Dict[str, Any],
                    watch: FeedWatch) -> Callable[[], bool]:
        """
        A `give_up` for the scan poll: True once the scan feed has clearly ended,
        never started, or was stopped by the head switch or an eject.

        Stopping the poll does not stop the feed - `_stage_scan` still waits the
        feed out and measures what moved - so an early answer here costs a
        missed read at worst, never filament position.

        :return Callable: called each poll round, True to stop polling
        """
        # The unit's own status ends it: asked once the feed is due to be over, or
        # earlier when the counter has stopped. The counter alone needs three
        # stalled checks, since a reader poll can hold the serial link long
        # enough to stall it briefly. That is left for a unit whose status does
        # not answer, or stays busy with something else.
        state: Dict[str, Any] = {"at": 0.0, "last": None, "still": 0, "ask": 0.0, "idle": 0}
        due = watch.sent + watch.length / watch.speed

        def stopped(now: float) -> bool:
            """Not moving in `IDLE_READS` status readings in a row."""
            if now < float(state["ask"]):
                return False
            try:
                moving = unit._slot_is_moving(watch.conn.get_status(timeout=2.0), slot)
            except Exception as e:
                self._log("debug", f"slot {slot} status unavailable: {e}")
                moving = True
            state["idle"] = 0 if moving else int(state["idle"]) + 1
            state["ask"] = self.reactor.monotonic() + (FEED_END_POLL_SECONDS if moving
                                                       else SETTLE_POLL_INTERVAL)
            return int(state["idle"]) >= IDLE_READS

        def finished() -> bool:
            if (ctx.get("removed") or watch.at_switch or watch.never_started()
                    or self._cancelled(unit, watch.lane)):
                return True
            now = self.reactor.monotonic()
            seen_moving = watch.moving or watch.changed
            if seen_moving and (now >= due or int(state["still"])):
                if stopped(now):
                    return True
            else:
                state["idle"] = 0
            if now - float(state["at"]) < self.stage_progress_interval:
                return False
            state["at"] = now
            length = self._feed_length(unit, slot)
            if length is None:
                return False        # no counter on this firmware: time decides
            watch.note_length(length)
            if state["last"] is not None and length - float(state["last"]) < 1.0:
                state["still"] = int(state["still"]) + 1
            else:
                state["still"] = 0
            state["last"] = length
            return int(state["still"]) >= 3

        return finished

    @contextmanager
    def _suppress_assist(self, unit: Any, slot: int) -> Iterator[None]:
        """
        Keep ACE feed assist off the slot pair for the scan.

        The reader polls pause the feed for seconds at a time and the unit's
        stuck-spool check would trip (RESEARCH finding 14). Restores whatever
        suppression was there before, so a user's own `AFC_ACE_FEED_ASSIST
        ENABLE=0` is not cleared by us.
        """
        pair = (slot & ~1, (slot & ~1) + 1)
        suppressed = getattr(unit, "_assist_suppressed", None)
        if suppressed is None:
            yield
            return
        ours = [s for s in pair if s not in suppressed]
        try:
            for s in pair:
                suppressed.add(s)
                if s in getattr(unit, "_feed_assist_active", ()):
                    try:
                        unit._stop_feed_assist(s)
                    except Exception as e:
                        self._log("debug", f"slot {s} assist stop failed: {e}")
            yield
        finally:
            for s in ours:
                suppressed.discard(s)

    def _handle_stage_probe(self, lane: Any, ctx: Dict[str, Any]) -> None:
        """
        `afc_ace:stage_probe_begin`: own the insert's staging feed and read the
        tag UID across it.

        Runs inline, not on a reactor callback: AFC reads `ctx` the moment this
        returns and stages `initial + dist_hub - ctx['fed']` on the strength of
        it.

        :param lane: lane being staged
        :param ctx: the hook's context, see `_stage_scan`
        """
        if not self.stage_read or self.afc is None:
            return
        unit, slot = self._lane_slot(lane)
        if unit is None or slot is None:
            return
        # The hook firing is itself the proof this is not a mid-print insert
        self._staged[lane.name] = self.reactor.monotonic()
        # A verdict from an earlier insert must never clear this one's lane:
        # only the scan below may set it again.
        self._bare.pop(lane.name, None)
        self._tagged.pop(lane.name, None)
        no_commands = self._no_register_commands(unit)
        if no_commands:
            self._log("info", f"{lane.name}: tag not read during staging, {no_commands}")
            return
        if ctx.get("removed"):
            return
        mark = self._spool_mark(lane)
        blocked = self._unit_blocked(unit)
        unread: Optional[Unread]
        if blocked:
            unread = Unread(blocked)
        else:
            try:
                unread = self._stage_scan(unit, slot, lane, ctx)
            except Exception as e:
                # One line to the console, the stack to AFC.log. A reader that
                # gives up mid-scan put **34 lines of traceback** on the
                # operator's screen on 2026-12-22 09:36 - for a failure that
                # costs a tag read and nothing else, since the credit is settled
                # before the exception gets here. `_log("debug", ...)` still
                # writes to AFC.log whatever `[AFC] debug` is set to.
                unread = Unread(f"the read failed ({e}), letting AFC finish the insert")
                self._log("debug", f"{lane.name}: staging read traceback "
                          f"[{self._stat_line()}]\n{traceback.format_exc()}")
        if unread is None or ctx.get("removed") or self._cancelled(unit, lane):
            return
        if unit._slot_reports_empty(slot):
            ctx["removed"] = True
            self._log("info", f"{lane.name}: spool removed during the scan")
            return
        self._leave_unknown(lane, unit, slot, mark, unread)

    def _stage_scan(self, unit: Any, slot: int, lane: Any,
                    ctx: Dict[str, Any]) -> Optional[Unread]:
        """
        Poll the tag parked, then scan across a feed we issue ourselves.

        Reports the distance fed in `ctx['fed']` and sets `ctx['done']` so
        `_feed_to_hub_probing` stages only the remainder; net filament travel is
        unchanged. The scan feeds at most `stage_scan_dist` of that staging
        distance - a read needs one spool revolution, not a bowden's length -
        and the remainder is handed back for AFC to feed at `feed_speed`, the
        same hand-back a tag read mid-feed already leaves behind.

        `ctx['fed']` is **the most that can have moved**: the commanded distance,
        made smaller only by proof (`_credit_feed`). Over-reporting leaves the
        staging short and the stepped approach that follows (up to
        `load_approach_length + insert_feed_extra`, 300 mm here) picks it up,
        while under-reporting would push filament past the head switch, which
        nothing downstream stops.

        :return Optional[Unread]: why no tag of this lane's was read, None when
            one was, or when the spool is out again or on its way out
        """
        # First, before `_stat_reset`: this runs inline from the hook, but every
        # `reactor.pause` in the poll and the brake yields, so the staging hook
        # of the other lane on this reader (slots 0 and 1 share one MFRC522) can
        # land mid-scan. A scan that is turned away here must leave the running
        # scan's instrumentation alone; resetting first made it report
        # `0 read attempts in 0.00s` on a read that had already succeeded.
        # Nothing of the turned-away lane has been fed, so nothing is credited.
        # The same lane does not reach here twice: AFC_ACE claims a lane for the
        # length of its staging and refuses a second one before this hook.
        reader_key = (unit.name, slot >> 1)
        if reader_key in self._busy:
            return Unread("the reader is busy with another read")
        # Before anything that can fail: a scan that dies still reports its
        # numbers, and they are this scan's rather than the last one's.
        self._stat_reset()
        budget = self._stage_budget(unit, lane, ctx)
        if budget <= 1.0:
            return Unread("there is no staging distance to scan across")
        # What the *scan* feeds, as against what AFC was going to stage. A read
        # needs one spool revolution; the staging distance is whatever the bowden
        # makes it. Feed the smaller of the two and credit it, and AFC stages
        # `budget - fed` at `feed_speed` afterwards - the same hand-back a tag
        # that brakes the scan early already leaves behind, so nothing new has to
        # be trusted for the remainder to be fed.
        # Sanity-checked *before* the cap, not after: capping a corrupted
        # 100000mm budget to a tidy 700mm would hide the fault behind a move
        # that looks perfectly reasonable. Nothing is fed on a budget like
        # that. The bound is BUDGET_MAX_MM rather than the per-move MOVE_MAX_MM
        # because a budget is an accounting figure, not a move: a real 2m bowden
        # stages 2340mm, which is past MOVE_MAX_MM and perfectly legitimate.
        if not 0.0 < budget <= BUDGET_MAX_MM:
            self._log("error", f"{lane.name}: refusing a {budget:.0f}mm staging distance on slot "
                      f"{slot} - over {BUDGET_MAX_MM:.0f}mm (corrupted distance accounting?); "
                      "no scan, and nothing credited")
            return Unread("the staging distance makes no sense, so nothing was scanned")
        scan = min(budget, self.stage_scan_dist) if self.stage_scan_dist > 0.0 else budget
        if scan < budget:
            self._log("debug", f"{lane.name}: scanning the first {scan:.0f}mm of the "
                      f"{budget:.0f}mm staging feed; the other {budget - scan:.0f}mm is "
                      "AFC's to stage at its own feed speed")
        conn = unit._ace
        sib_lane, sib_uid = self._sibling_uid(unit, slot)
        exclude = {sib_uid} if sib_uid else set()
        uid: Optional[str] = None
        unread: Optional[Unread] = None
        seen: List[str] = []
        self._busy.add(reader_key)
        self._collided = False
        try:
            with self._suppress_assist(unit, slot), self._reader(unit, slot) as (_link, mfrc):
                # The reader answered, so one failed at-rest read later on does
                # not mean this firmware has no register commands
                self._reg_ok[unit.name] = conn
                # Free: the tag may be sitting on the antenna already. With
                # identify off nothing has turned the spool, so keep it short.
                if self.stage_parked_seconds > 0.0:
                    try:
                        uid = self._poll_for_uid(mfrc, self.stage_parked_seconds, exclude, seen,
                                                 interval=self.stage_poll_interval)
                    except ACETimeoutError as e:
                        # The parked poll is the free half-second of the scan;
                        # giving the reader up for lost in it must not cost the
                        # feed scan, which is the part that reads tags.
                        self._log("debug", f"{lane.name}: the parked poll gave the reader up "
                                  f"({e}); trying again across the feed")
                        # Not fatal if this is swallowed as well: the feed
                        # scan's own recovery picks the chip up from there.
                        self._recover_reader(mfrc)
                if uid is not None:
                    # Ask whose tag it is *now*, while the whole budget is still
                    # there to look across. The same question is asked below by
                    # `apply_uid`, but that runs after the feed decision, so a
                    # parked hit on the neighbour's tag ended the scan with 0mm
                    # fed and handed the staging back unscanned - correct answer,
                    # too late to act on it (the printer's 2026-12-21 05:35
                    # insert). With nothing fed there is no cost to
                    # putting that tag aside and scanning for this lane's own.
                    holder = self._tag_holder(lane, uid, unit.name)
                    if holder is not None:
                        exclude.add(uid)
                        if uid not in seen:
                            seen.append(uid)
                        if holder is sib_lane:
                            # What `_sibling_uid` could not tell us on a cold
                            # start: the remembered file (UID_STATE_SUFFIX)
                            # covers a slot read on some earlier boot, this
                            # covers the first read of a tag nothing has ever
                            # seen. On record now, for this
                            # scan's verdict and for every later one.
                            sib_uid = uid
                            self._remember_uid(unit.name, slot ^ 1, uid)
                        self._log("debug", f"{lane.name}: the parked poll answered with "
                                  f"{holder.name}'s tag {uid}; ignoring it and scanning "
                                  "the feed for this lane's own")
                        uid = None
                if uid is None:
                    # Only an AFC that can end a staging takes the lane
                    ends = {"staging": lane} if hasattr(unit, "_staging_cancel") else {}
                    ready = unit._wait_for_ace_ready(timeout=unit.prep_ready_timeout, **ends)
                    if self._cancelled(unit, lane):
                        return None
                    if unit._slot_reports_empty(slot):
                        ctx["removed"] = True
                        self._log("info", f"{lane.name}: spool removed before the scan feed")
                        return None
                    if ready:
                        ctx["active"] = True
                        uid, unread = self._scan_feed(unit, conn, slot, lane, mfrc, ctx, scan,
                                                      budget, exclude, seen)
                    else:
                        # Whatever keeps the unit busy may be a move on this
                        # slot; a feed of ours would go on top of it
                        unread = Unread(f"{unit.name} did not become ready")
        finally:
            # Given up last, and whatever happened above: the scan owns the
            # reader until it is done. The closing brake waits on the slot,
            # so it yields to the reactor, and the other lane's staging hook
            # landing in that yield has to still find the reader claimed -
            # let in, its scan resets `_collided` and the counters before
            # `_scan_feed` has read them.
            self._busy.discard(reader_key)
        self._log_scan_numbers(lane, float(ctx.get("fed") or 0.0), scan)
        if self._cancelled(unit, lane):
            return None
        if uid is None:
            unread = unread or Unread("the scan did not finish")
            if sib_uid and sib_uid in seen:
                unread = unread._replace(why=f"{unread.why} (only {sib_lane.name}'s tag answered)")
            return unread
        self._remember_uid(unit.name, slot, uid)
        try:
            unit._slot_inventory[slot]["uid"] = uid
        except Exception:
            pass
        self._last[lane.name] = {"uid": uid, "time": self.reactor.monotonic()}
        msg, sibling = self.apply_uid(lane, uid, sib_lane, "stage", unit.name)
        self._last[lane.name]["spool_id"] = lane.spool_id
        if sibling:
            # The shared reader saw the neighbour's spool, and re-reading would
            # cost another sweep we no longer have the staging distance for
            self._remember_uid(unit.name, slot ^ 1, uid)
            self._forget_uid(unit.name, slot)
            self._last.pop(lane.name, None)
            return Unread(f"only {sib_lane.name}'s tag answered")
        unnamed = self._unnamed.pop(lane.name, None)
        if unnamed is not None:
            return unnamed
        # A hook turned away while this scan ran must not have the last word
        self._bare.pop(lane.name, None)
        if lane.spool_id:
            self._tagged[lane.name] = self._spool_mark(lane)
        # The one line a normal insert leaves in the console: `msg` from
        # apply_uid already says whether the tag was read and which spool
        # arrived. Everything measured about the scan went to the debug line
        # above, which AFC.log keeps either way.
        self._log("info", msg)
        return None

    def _scan_feed(self, unit: Any, conn: Any, slot: int, lane: Any, mfrc: Mfrc522,
                   ctx: Dict[str, Any], scan: float, budget: float, exclude: Set[str],
                   seen: List[str]) -> Tuple[Optional[str], Optional[Unread]]:
        """
        Feed `scan` mm past the reader, polling it, and leave the slot stopped.

        However it ends, `ctx['fed']` is set to the most that can have moved. A
        feed the head switch stopped counts as the whole staging: the filament is
        where AFC wants it, and there is nothing left to add.

        :return tuple: (UID or None, why there is none)
        """
        speed = self.stage_speed
        watch = FeedWatch(self, unit, conn, slot, lane, scan, speed)
        if watch.check_switch():
            ctx.update(fed=budget, done=True)
            return None, Unread("the filament is already at the head switch")
        if not self._feed_guard(lane, slot, scan):
            # Nothing fed, nothing credited: AFC stages the lot
            return None, Unread("the scan distance makes no sense, so nothing was scanned")
        watch.before = self._feed_info(unit, slot)
        uid: Optional[str] = None
        lost: Optional[ACETimeoutError] = None
        fed = 0.0
        feeding = True
        watch.start()
        try:
            try:
                self._send_feed(conn, slot, scan, speed)
            except Exception as e:
                if self._feed_not_sent(e):
                    feeding = False
                    return None, Unread(f"the scan feed was refused ({e})")
                self._log("debug", f"{lane.name}: no answer to the scan feed ({e}); it may be "
                          "running, so the scan goes on")
            # Spool that turned before the first poll was not looked at
            missed = (self.reactor.monotonic() - watch.sent) * speed
            # Outer bound only; the fed counter is what normally ends
            # the poll, since the unit's real rate is not the commanded
            # one and guessing it either cuts the sweep short or idles.
            window = scan / (speed * self.stage_rate_factor) + self.stage_timeout_margin
            try:
                uid = self._poll_for_uid(mfrc, window, exclude, seen,
                                         interval=self.stage_poll_interval,
                                         give_up=self._feed_watch(unit, slot, ctx, watch))
            except ACETimeoutError as e:
                # The reader is gone (MAX_REG_TIMEOUT_RECOVERIES spent), but the
                # spool may already have turned past it, so this still gets a
                # verdict of its own.
                lost = e
            dead = uid is None and watch.never_started()
            turned = None if uid is not None or dead else self._turned(unit, slot, watch, scan)
            if turned is not None:
                turned = max(turned - missed, 0.0)
            if lost is not None:
                self._log("debug", f"{lane.name}: the reader stopped answering "
                          + (f"{turned:.0f}mm into the {scan:.0f}mm scan feed"
                             if turned is not None else
                             "at an unmeasured point in the scan feed") + f" ({lost})")
            if (uid is None and lost is None and not dead and not watch.at_switch
                    and not ctx.get("removed") and not self._cancelled(unit, lane)):
                # Nothing braked the feed, so make sure it is over. AFC's own
                # wait first wants to see the slot move, and spends 3s on a feed
                # that has already ended: only for one that has not.
                ran = (self._confirm_idle(unit, conn, slot) is not None
                       or unit._wait_for_feed_complete(slot, scan, speed))
                self._log("debug", f"{lane.name}: the {scan:.0f}mm scan feed ran out and "
                          f"{'it completed' if ran else 'the unit did NOT confirm it'} "
                          f"(counter before={watch.before})")
                settle = self._wait_motion_settled(unit, slot)
                fed = self._credit_feed(unit, conn, slot, lane, watch, settle, scan)
            else:
                fed = self._stop_and_credit(unit, conn, slot, lane, watch, scan)
            feeding = False
            if uid is not None and not watch.at_switch:
                # Only now, with the scan feed measured and credited: the unit's
                # counters reset per move, so a centring step overwrites the
                # reading the credit needs and its own distance has to be added
                # on separately.
                centred = self._centre_on_read(unit, conn, slot, lane, mfrc, uid,
                                               budget - fed, watch)
                fed = min(fed + float(centred["moved"]), budget)
            if uid is not None:
                return uid, None
            return None, self._why_unread(dead, lost is not None, watch.at_switch, turned)
        finally:
            try:
                if feeding:
                    # The scan broke with filament moving: stop it and still
                    # credit what went in, or AFC stages the whole budget again
                    # on top.
                    try:
                        fed = self._stop_and_credit(unit, conn, slot, lane, watch, scan)
                    except Exception as e:
                        # Credit all of it rather than guess low: a short stage
                        # ends in the stepped approach or a wind-back, an
                        # over-long one pushes filament past the head switch.
                        fed = scan
                        self._log("error", f"{lane.name}: could not close the scan feed off "
                                  f"cleanly ({e}); crediting the whole {scan:.0f}mm it was fed")
            finally:
                watch.close()
                if watch.at_switch:
                    fed = budget
                    self._log("debug", f"{lane.name}: the scan feed was stopped at the head "
                              "switch, so the staging is done")
                if fed > 0.0:
                    ctx["fed"] = fed
                    ctx["done"] = True

    def _turned(self, unit: Any, slot: int, watch: FeedWatch, scan: float) -> Optional[float]:
        """
        How far the scan feed has turned the spool, for the no-tag verdict only.

        Asked before any brake adds its coast, and biased the other way from the
        staging credit: a number that may not be this feed's is no number. The
        counter holds the previous move's distance until this move overwrites it,
        so it has to have changed since before the feed, and it cannot be past
        what the commanded speed could have fed in the time.

        :return Optional[float]: mm, None when nothing measured it
        """
        length = self._feed_length(unit, slot)
        if length is None:
            return None
        watch.note_length(length)
        most = min((self.reactor.monotonic() - watch.sent) * self.stage_speed, scan)
        if not watch.changed or watch.fell or not 0.0 <= length <= most:
            return None
        return length

    @staticmethod
    def _full_turn(turned: Optional[float]) -> bool:
        return turned is not None and turned >= SPOOL_REVOLUTION_MM

    def _why_unread(self, dead: bool, lost: bool, at_switch: bool,
                    turned: Optional[float]) -> Unread:
        """
        Name a scan that read no tag. "No tag" needs the spool to have made a
        full turn past the reader, and no two tags answering together: one of
        those may be ours.
        """
        if dead:
            return Unread("the scan feed never started")
        if self._collided:
            return Unread("two tags answered at once")
        if self._full_turn(turned):
            return Unread(f"no tag found in {turned:.0f}mm of scanning", no_tag=True)
        if lost:
            return Unread("the reader stopped answering "
                          + (f"{turned:.0f}mm into the scan" if turned is not None else
                             "at a point the slot counter could not confirm"))
        if at_switch:
            return Unread("the filament reached the head switch first")
        if turned is None:
            return Unread("the ACE did not confirm how far the spool turned")
        return Unread(f"the reader only saw {turned:.0f}mm go by, under one spool revolution "
                      f"({SPOOL_REVOLUTION_MM:.0f}mm)")

    def _stop_and_credit(self, unit: Any, conn: Any, slot: int, lane: Any, watch: FeedWatch,
                         scan: float) -> float:
        """
        Brake the scan feed and say how much of it to credit.
        """
        settle = self._brake(unit, conn, slot, lane)
        # Accepted: the switch need not go on stopping a slot that has stopped
        watch.stop_at_switch = not settle["accepted"]
        fed = self._credit_feed(unit, conn, slot, lane, watch, settle, scan)
        if fed <= 0.0:
            return fed
        return self._credit_after_brake(settle, fed, scan, lane)

    def _credit_feed(self, unit: Any, conn: Any, slot: int, lane: Any, watch: FeedWatch,
                     settle: Dict[str, Any], scan: float) -> float:
        """
        The most the scan feed can have moved, once it is over.

        - Nothing, when the unit took a stop, is idle, and not one sample since
          the feed was sent showed any motion.
        - The slot counter, when it is this feed's.
        - Otherwise what the commanded speed could have fed by the time the slot
          was confirmed idle, or the whole scan if it never was.

        Both of the first two rest on one assumption, the same one every stop in
        AFC makes: a slot that was stopped and reads idle does not start again.
        The third also assumes nothing but this feed moved the slot.
        """
        idle = self._confirm_idle(unit, conn, slot)
        if idle is None or settle.get("capped"):
            self._log("debug", f"{lane.name}: slot {slot} was never confirmed still, so the "
                      f"whole {scan:.0f}mm scan is credited")
            return scan
        if (settle.get("accepted") and watch.quiet and watch.sample()
                and watch.never_started()):
            self._log("debug", f"{lane.name}: the scan feed never started: no motion in "
                      f"{idle - watch.sent:.1f}s and the counter still reads "
                      f"{watch.before}, so nothing is credited")
            return 0.0
        ours = watch.is_ours(settle)
        if watch.fell:
            self._log("debug", f"{lane.name}: another move ran on slot {slot} during the scan, "
                      f"so the whole {scan:.0f}mm is credited")
            return scan
        return self._measure_fed(unit, slot, watch.before and watch.before[0],
                                 idle - watch.sent, self.stage_speed, scan, lane,
                                 after=settle["after"] if ours else None)

    def _log_scan_numbers(self, lane: Any, fed: float, scan: float) -> None:
        """
        How far the scan got and what the reader did, for AFC.log.

        Always emitted, always at debug: `AFC_logger.debug` writes the line to
        AFC.log whatever `[AFC] debug` is set to, and only forwards it to the
        console when that option is on. The module must not try to read the
        option itself.
        """
        self._log("debug", f"{lane.name}: read {fed:.0f}mm into the {scan:.0f}mm "
                  f"scan feed [{self._stat_line()}]")

    #: The lane fields that say which spool it holds. Weight is not one of them.
    IDENTITY = ("spool_id", "material", "color", "spool_vendor", "filament_name", "filament_id",
                "extruder_temp", "bed_temp")

    def _spool_mark(self, lane: Any) -> Tuple[int, Tuple[Any, ...]]:
        """
        What the lane shows now, to compare against with `_set_by_hand`.
        """
        return (getattr(lane, "_spool_request_generation", 0),
                tuple(getattr(lane, field, None) for field in self.IDENTITY))

    def _set_by_hand(self, lane: Any, mark: Tuple[int, Tuple[Any, ...]]) -> bool:
        """
        Whether somebody has set the lane's spool since the mark was taken.

        AFC counts `_spool_request_generation` up on each of its own commands
        that set a lane's spool, colour, material or temperatures, and not when
        it applies the ACE's cached record by itself. The count alone is not
        enough: a spool id Spoolman could not look up counts too and sets nothing.
        """
        generation, fields = self._spool_mark(lane)
        return generation != mark[0] and (fields != mark[1] or bool(fields[0]))

    def _wears_its_tag(self, lane: Any) -> bool:
        """
        Whether the lane still has the spool its tag named in this insert.

        A new insert starts with AFC clearing the lane, so this never vouches
        for the spool before it.
        """
        mark = self._tagged.get(lane.name)
        generation, fields = self._spool_mark(lane)
        return mark is not None and mark[0] == generation and mark[1][0] == fields[0]

    def _restore_tagged(self, lane: Any) -> None:
        """
        Put the tag's spool back when AFC wrote over it during the insert.

        A second insert AFC started for the same spool clears the lane, or puts
        the ACE's cached record on it, without counting
        `_spool_request_generation` up. Whatever the user set does count, and
        stays.
        """
        mark = self._tagged.get(lane.name)
        if mark is None or not getattr(lane, "prep_state", False):
            return
        generation, fields = self._spool_mark(lane)
        # Not the names and ids: SET_FILAMENT_INFO sets those without counting
        written = ("spool_id", "material", "color", "extruder_temp", "bed_temp")
        changed = [name for name, was, now in zip(self.IDENTITY, mark[1], fields)
                   if name in written and was != now]
        if generation != mark[0] or not changed:
            return
        spool_id = mark[1][0]
        if self.afc.spool.set_spoolID(lane, spool_id, gcmd="callback"):
            self._tagged[lane.name] = self._spool_mark(lane)
            self._log("debug", f"{lane.name}: {', '.join(changed)} overwritten during the "
                      f"insert; spool {spool_id} from the tag set again")
        else:
            self._log("warning", f"{lane.name}: the filament data of spool {spool_id} was "
                      "overwritten during the insert and could not be set again")

    def _leave_unknown(self, lane: Any, unit: Any, slot: int,
                       mark: Tuple[int, Tuple[Any, ...]], unread: Unread) -> None:
        """
        End an insert whose tag was not read, or was read while nothing could
        say which spool it is: the lane shows an unknown spool,
        never the previous one's data, and the console gets its one line.

        :param mark: `_spool_mark` from the start of the insert's read
        """
        if not getattr(lane, "prep_state", False):
            self._log("info", f"{lane.name}: the spool is out again, tag not read")
            return
        if getattr(lane, "remember_spool", False):
            # The user has asked AFC to keep this lane's spool across inserts.
            # Clearing would override their own switch, and `remember_spool`
            # is why this needs no option of its own.
            outcome = "the lane keeps its spool (remember_spool is on)"
        elif self._wears_its_tag(lane):
            outcome = f"the lane keeps spool {lane.spool_id}, read from its tag in this insert"
        elif self._set_by_hand(lane, mark):
            outcome = "the lane keeps the spool that was set by hand"
        elif self._clear_bare_lane(lane, unit, slot):
            self._bare[lane.name] = getattr(lane, "_spool_request_generation", 0)
            outcome = "lane set to an unknown spool"
        else:
            outcome = "the lane still shows its old filament data"
        if unread.tag:
            # The reader is shared, so the other lane must go on ignoring this tag
            self._remember_uid(unit.name, slot, unread.tag)
            try:
                unit._slot_inventory[slot]["uid"] = unread.tag
            except Exception:
                pass
            self._log("info" if unread.warned else "warning",
                      f"{lane.name}: {unread.why}; {outcome}")
        elif unread.no_tag:
            self._log("info", f"{lane.name}: {unread.why}; {outcome}")
        else:
            self._log("warning", f"{lane.name}: the tag could not be read, {unread.why}; "
                      f"{outcome}")

    def _clear_bare_lane(self, lane: Any, unit: Any, slot: int) -> bool:
        """
        Empty a lane whose spool's tag was not read: material, colour, vendor,
        weight and both temperatures, not just the spool id - then put back the
        one thing that is still true, which is that a full spool is sitting in
        the lane. See `BARE_COLOR`/`BARE_WEIGHT` for why the lane ends up black
        at 1000g with no material instead of blank at 0g.

        **Called the moment the scan ends without a tag** - the same point in the
        insert at which a tag that *did* read has its spool written to the lane.
        An earlier build deferred this to `afc_ace:post_insert` and the lane went
        on showing the previous spool
        for the rest of the insert: on .195, 08:00:04 to 08:00:32, 28 seconds of
        `Anycubic PLA #003594` after the console had already said the lane was
        cleared.

        What made the deferral look necessary was that two things in
        `AFC_ACE.on_filament_insert` write a stale identity onto a bare lane
        *after* the scan: the Spoolman lookup `clear_values(lane,
        cancel_lookups=False)` deliberately keeps alive at `:1657`, and the 60s
        `_watch_slot_tag` that applies the firmware's cached - per-unit, and on
        .195 identical for every slot - `get_filament_info` record.
        Both are stopped from here, and neither needs the vendored file touched:

        - `clear_values(lane)` defaults to `cancel_lookups=True`, which bumps
          `lane._spool_request_generation`. That drops the in-flight lookup, and
          AFC snapshots the same counter at `:1695` and re-checks it at `:1703`
          before registering the watch - so the bump makes AFC itself decline to
          start the deferred watch. The scan runs inside `prep_post_load` at
          `:1697`, i.e. between the snapshot and the check, which is what makes
          this work.
        - the legacy watch (`previous_sku is None`) is registered *before*
          staging and tests only its token, so that one is ended by dropping
          `lane._afc_tag_watch` below.

        `_handle_post_insert` still re-checks the lane afterwards and writes the
        placeholder again if anything got through, so a future AFC that reorders
        those lines degrades to the old late card rather than to a wrong one.

        :return bool: True when the lane now shows an unknown spool
        """
        spool = getattr(self.afc, "spool", None)
        if spool is None:
            return False
        try:
            spool.clear_values(lane)
        except Exception as e:
            # A half-cleared lane is worse than a stale one: leave the watch
            # alone so the firmware's record is at least self-consistent.
            self._log("error", f"{lane.name}: no tag was read but its filament data could "
                      f"not be cleared ({e})")
            return False
        # The spool itself is real and full; only its identity is unknown. Say
        # that, rather than leaving a card that reads as an empty lane.
        try:
            lane.color = BARE_COLOR
            lane.weight = BARE_WEIGHT
        except Exception as e:
            # The clear itself went through, so the lane is honest if plain.
            self._log("debug", f"{lane.name}: filament data cleared but the unknown-spool "
                      f"placeholder could not be set ({e})")
        watch = getattr(lane, "_afc_tag_watch", None)
        if watch is not None:
            # The token `_watch_slot_tag.pending()` checks. Dropping it ends the
            # watch on its next tick; AFC_ACE itself drops it the same way on
            # eject and on the next insert. No edit to the vendored file.
            lane._afc_tag_watch = None
        try:
            unit._slot_inventory[slot]["uid"] = ""
        except Exception:
            pass
        # Our own copy of the same fact, which the shared-reader check excludes
        # the neighbour's UID by. A slot with no tag must not go on excluding
        # the UID it used to hold - in this boot or any later one.
        self._forget_uid(unit.name, slot)
        try:
            self.afc.save_vars()
        except Exception as e:
            self._log("error", f"{lane.name}: filament data cleared but AFC vars could not "
                      f"be saved ({e}); it will come back on the next restart")
        self._log("debug", f"{lane.name}: tag not read, so spool id, material, colour, vendor, "
                  f"weight and temperatures were cleared and the lane set to an unknown "
                  f"spool ({BARE_COLOR}, {BARE_WEIGHT:.0f}g, no material)"
                  f"{'; the firmware tag watch was cancelled' if watch is not None else ''}")
        return True

    def _looks_bare(self, lane: Any) -> bool:
        """
        Is the lane still the unknown-spool placeholder the scan wrote, or has
        something put an identity back on it?

        Only the fields that carry an identity are checked. Weight is not one of
        them: AFC's own defaults also land on 1000g, so a lane that was
        re-stamped would still pass on weight alone, and a user who edited the
        weight of a spool we could not name has not thereby made it known.
        """
        return (not getattr(lane, "spool_id", None)
                and not getattr(lane, "material", "")
                and not getattr(lane, "spool_vendor", "")
                and getattr(lane, "color", "") == BARE_COLOR)

    def _measure_fed(self, unit: Any, slot: int, before: Optional[float], elapsed: float,
                     speed: float, budget: float, lane: Any,
                     after: Optional[float] = None) -> float:
        """
        How far the scan feed actually went.

        The unit's own per-slot `length` counter (`get_feed_info`) is the
        measurement and is used whenever it can be trusted; nothing else reports
        the distance of a move in progress. Elapsed time is only a ceiling: the
        unit feeds at about the commanded speed (24.7mm/s measured against 25)
        and `elapsed` runs until the slot was confirmed idle, so `elapsed *
        speed` is the most it can have fed. Over-stating is the safer way to be
        wrong - it leaves the staging short for the stepped approach to finish,
        while under-stating would push filament past the head switch - but it can
        overshoot far enough to need a wind-back, so say when it is used.

        :param before: the counter before the feed, None when unavailable.
            **Logged, never credited from** - see the note on `counted` below
        :param elapsed: seconds from sending the feed to the slot being idle
        :param after: the counter read once the slot had come to rest, None when
            it did not answer or is not this feed's
        :return float: mm fed, never more than the budget
        """
        counted: Optional[float] = None
        if after is not None and 0.0 <= after <= budget:
            # `after` alone, never `after - before`. The counter is per-move and
            # the next move overwrites it - one measurement read 10mm back
            # where the scan had fed 376mm - so there is no accumulating case for a
            # subtraction to serve: `before` holds whatever the slot's
            # *previous* move left on it. Subtracting it under-reported three
            # logged scans by 2-5x, AFC fed the difference at full speed, and
            # the filament went past the head switch into the toolhead
            # on three separate inserts. `before` stays in the log line below -
            # both defects were found from it - but no credit comes from it.
            counted = after
        timed = min(elapsed * speed, budget)
        if counted is None:
            self._log("warning", f"{lane.name}: {unit.name} did not report a fed length that can "
                      f"be trusted, so the staging credit falls back to {timed:.0f}mm from "
                      f"{elapsed:.1f}s at the commanded {speed:.0f}mm/s, which over-states it")
            return timed
        if counted < COUNTER_FLOOR_FRACTION * timed:
            # The counter answered, but with a number the clock says cannot be
            # this move's - a reading left over from a move that never started,
            # or one taken after the next move zeroed it. Unknown, so credit the
            # over-stating estimate.
            self._log("warning", f"{lane.name}: {unit.name} reported only {counted:.0f}mm fed "
                      f"against {timed:.0f}mm from {elapsed:.1f}s at the commanded "
                      f"{speed:.0f}mm/s, so the counter is not this move's; crediting "
                      f"{timed:.0f}mm instead (before={before}, after={after})")
            return timed
        self._log("debug", f"{lane.name}: scan fed {counted:.0f}mm by the slot counter "
                  f"(before={before}, after={after}); {timed:.0f}mm by elapsed time")
        return counted

    # Insert
    def _handle_post_insert(self, lane: Any) -> None:
        """
        `afc_ace:post_insert`: the at-rest read, for the inserts the staging
        hook cannot cover.

        A mid-print insert never reaches the staging feed at all
        (`_stage_to_toolhead` returns early while printing, or when the head
        switch already sees filament), so `stage_probe_begin` never fires and
        this is the only hook left (RESEARCH finding 16). When the staging scan
        *did* run, this adds nothing and is skipped - except for one re-check:
        a scan that ended bare has already written the unknown-spool placeholder
        itself, and this is the last point in the insert at which anything that
        overwrote it can still be answered (`_clear_bare_lane`).
        """
        if self.afc is None:
            return
        unit, slot = self._lane_slot(lane)
        if unit is None:
            return
        if lane.name in getattr(unit, "_staging", ()):
            # AFC started this insert twice and turned the second one away; it
            # got here first. The insert that is feeding ends with its own
            # event, and needs the notes below.
            self._log("debug", f"{lane.name}: a second insert ended while the lane is still "
                      "staging; nothing to do for it")
            return
        staged = self._staged.pop(lane.name, None)
        if staged is not None:
            # Only for the insert that was scanned: any other starts with a new
            # spool, and must not be given the last one's
            self._restore_tagged(lane)
        bare = self._bare.pop(lane.name, None)
        if (bare is not None and not self._looks_bare(lane)
                and bare == getattr(lane, "_spool_request_generation", 0)):
            # The scan wrote the placeholder at sweep end and disarmed both
            # routes that could undo it. If the lane is wearing a spool again
            # anyway, one of them got through - a Spoolman reply that beat the
            # cancel, or an AFC that registers its watch somewhere new - so say
            # it once more, now, while this is still the last word. A spool the
            # user has set since changes the generation, and stays.
            self._log("debug", f"{lane.name}: the unknown-spool placeholder was overwritten "
                      f"during the insert; writing it again")
            self._clear_bare_lane(lane, unit, slot)
        if not self.read_on_insert:
            return
        if staged is not None:
            return
        mark = self._spool_mark(lane)
        self.reactor.register_callback(lambda et, ln=lane: self._insert_read(ln, mark))

    def _insert_read(self, lane: Any, mark: Tuple[int, Tuple[Any, ...]]) -> None:
        """
        The at-rest read of an insert nothing was fed for.

        :param mark: `_spool_mark` from the insert. This can wait a minute and a
            half for the unit, long enough for the user to set the spool by hand
        """
        unit, slot = self._lane_slot(lane)
        if unit is None or slot is None:
            return
        # Asked before the read: one failed read marks the connection as having
        # no register commands, and this insert would then keep its old data
        no_commands = self._no_register_commands(unit)
        why = ""
        try:
            deadline = self.reactor.monotonic() + self.insert_idle_timeout
            self.reactor.pause(self.reactor.monotonic() + 1.0)
            while not self._unit_idle(unit):
                if self.reactor.monotonic() >= deadline:
                    why = f"{unit.name} stayed busy"
                    break
                self.reactor.pause(self.reactor.monotonic() + 0.5)
            if not getattr(lane, "prep_state", False):
                return
            if not why:
                msg, read = self._read_and_apply(lane, self.insert_read_seconds, True, "callback")
                unnamed = self._unnamed.pop(lane.name, None)
                if read and unnamed is not None:
                    self._leave_unknown(lane, unit, slot, mark, unnamed)
                    return
                if read:
                    if lane.spool_id:
                        self._tagged[lane.name] = self._spool_mark(lane)
                    self._log("info", msg)
                    return
                why = msg.replace(f"{lane.name}: ", "", 1)
                if getattr(unit, "skip_factory_autostage", False) and not no_commands:
                    # Nothing has turned the spool, so a parked tag answering is
                    # luck. Say what the miss costs rather than dressing it up as
                    # a failure worth retrying.
                    why += (" (the spool was not moved, so its tag may not be in the reader's "
                            "field; there is no filament identity until it is re-inserted "
                            "outside a print or set by hand)")
        except Exception as e:
            # Same split as `_handle_stage_probe`: the console gets the cause,
            # AFC.log gets the stack.
            why = f"the read failed ({e})"
            self._log("debug", f"{lane.name}: post-insert read traceback\n"
                      f"{traceback.format_exc()}")
        if no_commands:
            self._log("info", f"{lane.name}: tag UID not read, {why}")
            return
        self._leave_unknown(lane, unit, slot, mark, Unread(why))

    # G-code
    def cmd_ACE_READ_UID(self, gcmd: Any) -> None:
        """
        Read the tag UID of an ACE 2 lane's spool and, with APPLY=1 (the
        default), set the spool Spoolman links to it. SECONDS keeps the reader
        polling, so the spool can be turned by hand until its tag faces it.

        Usage
        -----
        `ACE_READ_UID LANE=<lane> [SECONDS=<s>] [APPLY=<0|1>]`

        Example
        -----
        ```
        ACE_READ_UID LANE=lane1 SECONDS=10
        ```
        """
        if self.afc is None:
            raise gcmd.error("AFC is not ready")
        name = gcmd.get("LANE")
        lane = self.afc.lanes.get(name)
        if lane is None:
            raise gcmd.error(f"Unknown lane {name}")
        unit, _slot = self._lane_slot(lane)
        if unit is None:
            raise gcmd.error(f"{name} is not an ACE 2 lane")
        if not self._unit_idle(unit):
            raise gcmd.error(f"{unit.name} is busy, try again when it is idle")
        seconds = gcmd.get_float("SECONDS", 0.0, minval=0.0, maxval=60.0)
        apply = bool(gcmd.get_int("APPLY", 1, minval=0, maxval=1))
        gcmd.respond_info(self.read_and_apply(lane, seconds, apply, gcmd))

    def get_status(self, eventtime: Optional[float] = None) -> Dict[str, Any]:
        return {"lanes": {name: dict(rec) for name, rec in self._last.items()}}


def load_config(config: Any) -> AFC_ACE2_uid:
    return AFC_ACE2_uid(config)
