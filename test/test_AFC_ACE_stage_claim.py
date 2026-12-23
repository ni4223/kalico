"""ACE staging claim: one staging feed per lane at a time.

A staging waits for the unit and then feeds for up to minutes. A second
staging of the same lane dispatched in that time used to wait its turn and
then feed the whole distance again on top of the first, ramming filament past
the head switch. _claim_staging refuses it instead.

Loads the methods out of AFC_ACE.py without importing the full Klipper extras
stack, mirroring test_AFC_ACE_slot_sync.py. A yield inside a feed, where the
reactor can run another greenlet, is modelled by calling the second staging
from inside the fake at that point.
"""

from __future__ import annotations

import ast
import contextlib
import pathlib
import traceback
import unittest
from typing import Any

_SOURCE = pathlib.Path(__file__).resolve().parents[1] / 'klippy' / 'extras' / 'AFC_ACE.py'
_METHOD_NAMES = {'_claim_staging', '_stage_to_toolhead', 'prep_post_load', '_operation',
                 '_release_staging', '_staging_cancelled', '_end_if_cancelled',
                 '_wait_to_stage'}


def _load():
    source = _SOURCE.read_text(encoding='utf-8')
    tree = ast.parse(source)
    ace_cls = next(node for node in tree.body
                   if isinstance(node, ast.ClassDef) and node.name == 'afcACE')
    methods = [node for node in ace_cls.body
               if isinstance(node, ast.FunctionDef) and node.name in _METHOD_NAMES]
    assert len(methods) == len(_METHOD_NAMES), 'method set changed in AFC_ACE.py'
    ended = [node for node in tree.body
             if isinstance(node, ast.ClassDef) and node.name == 'StagingEnded']
    dummy = ast.ClassDef(name='StageACE', bases=[], keywords=[], body=methods,
                         decorator_list=[])
    module = ast.Module(body=[ast.ImportFrom(module='__future__',
                                             names=[ast.alias(name='annotations')],
                                             level=0),
                              *ended, dummy],
                        type_ignores=[])
    namespace = {'Any': Any, 'AFCLane': Any, 'AFCGcmd': Any,
                 'contextlib': contextlib, 'traceback': traceback}
    exec(compile(ast.fix_missing_locations(module), str(_SOURCE), 'exec'), namespace)
    return namespace


StageACE = _load()['StageACE']

DIST_HUB = 300.0
BOWDEN = 600.0
APPROACH = 50.0
FAST = DIST_HUB + BOWDEN - APPROACH


class Hub:
    afc_bowden_length = BOWDEN


class Lane:
    def __init__(self, name='lane1'):
        self.name = name
        self.prep_state = True
        self.loaded_to_hub = False
        self.tool_loaded = False
        self.load_to_hub = True
        self.dist_hub = DIST_HUB
        self.hub_obj = Hub()
        self.td1_when_loaded = False
        self.td1_device_id = None
        self.head_switch = False

    def get_toolhead_pre_sensor_state(self):
        return self.head_switch


class Logger:
    def __init__(self):
        self.messages = []

    def info(self, msg):
        self.messages.append(('info', msg))

    def debug(self, msg, only_debug=False, traceback=None):
        self.messages.append(('debug', msg, traceback))

    def warning(self, msg):
        self.messages.append(('warning', msg))

    def error(self, msg, **kwargs):
        self.messages.append(('error', msg))


class Reactor:
    def __init__(self):
        self.now = 100.0

    def monotonic(self):
        return self.now

    def pause(self, until):
        self.now = max(self.now, until)


class Function:
    def is_printing(self):
        return False


class Afc:
    def __init__(self):
        self.reactor = Reactor()
        self.function = Function()
        self.td1_present = False

    def save_vars(self):
        pass


class Ace:
    def __init__(self, unit):
        self.unit = unit
        self.connected = True

    def unwind_filament(self, slot, length, speed):
        self.unit.calls.append(('unwind', slot, length))


def make_unit(*lanes, insert_feed_to_toolhead=True):
    """An ACE unit staging `lanes` (default one, lane1 on slot 0).

    `unit.calls` records every wait and feed in order. `unit.reached_after`
    decides what the head switch reads: 'fast' (after the fast feed), 'creep'
    (after the creep), or None (never, so the lane is wound back).
    `unit.at[point]` is a callable run once when a staging reaches `point`:
    'ready_wait', 'feed', 'creep' or 'wind_back'.
    """
    if not lanes:
        lanes = (Lane(),)
    unit = StageACE()
    unit.lanes = {lane.name: lane for lane in lanes}
    unit._slot_map = {lane.name: i for i, lane in enumerate(lanes)}
    unit._get_slot = lambda name: unit._slot_map[name]
    unit._staging = set()
    unit._staging_cancel = set()
    unit._hub_load_suppressed = set()
    unit._set_lane_flag = lambda kind, name, on: None
    unit._operation_active = False
    unit._empty_since = {}
    unit._prev_states_stale = False
    unit._hub_calibration_saved_lane_load_to_hub = {}
    unit._unit_load_to_hub = None
    unit.multiplex = False
    unit.insert_feed_to_toolhead = insert_feed_to_toolhead
    unit.load_approach_length = APPROACH
    unit.insert_feed_extra = 20.0
    unit.insert_feed_step = 10.0
    unit.retract_speed = 100.0
    unit.prep_ready_timeout = 90.0
    unit.logger = Logger()
    unit.afc = Afc()
    unit._ace = Ace(unit)
    unit.calls = []
    unit.reached_after = 'fast'
    unit.fast_result = True
    unit.fast_raises = None
    unit.at = {}
    unit.staged = {}

    def yield_at(point):
        hook = unit.at.pop(point, None)
        if hook is not None:
            hook()

    def wait_for_ace_ready(timeout=None, staging=None):
        unit.calls.append(('ready_wait',))
        yield_at('ready_wait')

    def feed_to_hub_probing(lane, slot, dist, stop_at=None):
        unit.calls.append(('feed', lane.name, dist))
        if unit.fast_raises is not None:
            raise unit.fast_raises
        yield_at('feed')
        if unit.fast_result and unit.reached_after == 'fast':
            lane.head_switch = True
        return unit.fast_result

    def feed_until_sensor(slot, lane, dist, step_size=None):
        unit.calls.append(('creep', lane.name, dist))
        yield_at('creep')
        if unit.reached_after == 'creep':
            lane.head_switch = True
            return step_size, True
        return dist, False

    def wait_for_feed_complete(slot, length, speed):
        unit.calls.append(('feed_complete', slot, length))
        yield_at('wind_back')

    def set_toolhead_staged(name, reached):
        unit.staged[name] = reached

    unit._wait_for_ace_ready = wait_for_ace_ready
    unit._feed_to_hub_probing = feed_to_hub_probing
    unit._feed_until_sensor = feed_until_sensor
    unit._head_switch_now = lambda lane: lane.head_switch
    unit._log_switch_readings = lambda lane: lambda: None
    unit._wait_for_feed_complete = wait_for_feed_complete
    unit._set_hub_state = lambda lane, state: None
    unit._set_toolhead_staged = set_toolhead_staged
    unit.capture_td1_data = lambda lane, gcmd=None: None
    return unit


def warnings(unit):
    return [m[1] for m in unit.logger.messages if m[0] == 'warning']


def feeds(unit, lane_name='lane1'):
    return [c for c in unit.calls if c[0] == 'feed' and c[1] == lane_name]


def refusal(lane_name='lane1'):
    return f"ACE: {lane_name} is already staging, not staging it again"


class SecondStagingTests(unittest.TestCase):
    """A second staging of a lane that is still staging feeds nothing."""

    POINTS = {
        # yield point -> what the head switch does, so the staging reaches it
        'ready_wait': 'fast',
        'feed': 'fast',
        'creep': 'creep',
        'wind_back': None,
    }

    def _baseline(self, reached_after):
        unit = make_unit()
        unit.reached_after = reached_after
        unit.prep_post_load(unit.lanes['lane1'], 'gcmd')
        return unit.calls

    def test_a_second_staging_inside_the_first_feeds_nothing(self):
        for point, reached_after in self.POINTS.items():
            with self.subTest(point=point):
                unit = make_unit()
                lane = unit.lanes['lane1']
                unit.reached_after = reached_after
                second = []
                unit.at[point] = lambda: second.append(unit.prep_post_load(lane, 'gcmd'))
                unit.prep_post_load(lane, 'gcmd')
                self.assertEqual(second, [None], 'the second staging never ran')
                # Not one wait or feed more than the first staging alone makes
                self.assertEqual(unit.calls, self._baseline(reached_after))
                self.assertEqual(warnings(unit).count(refusal()), 1)
                self.assertEqual(unit._staging, set())

    def test_the_refusal_logs_the_second_stagings_caller_stack(self):
        unit = make_unit()
        lane = unit.lanes['lane1']

        def dispatcher_of_the_second_staging():
            unit.prep_post_load(lane, 'gcmd')

        unit.at['feed'] = dispatcher_of_the_second_staging
        unit.prep_post_load(lane, 'gcmd')
        stacks = [m[2] for m in unit.logger.messages
                  if m[0] == 'debug' and m[2] is not None]
        self.assertEqual(len(stacks), 1)
        self.assertIn('dispatcher_of_the_second_staging', stacks[0])

    def test_a_direct_second_call_is_refused_too(self):
        unit = make_unit()
        lane = unit.lanes['lane1']
        unit.at['feed'] = lambda: unit._stage_to_toolhead(lane)
        unit._stage_to_toolhead(lane)
        self.assertEqual(len(feeds(unit)), 1)
        self.assertEqual(warnings(unit).count(refusal()), 1)

    def test_the_hub_only_branch_refuses_a_second_staging(self):
        unit = make_unit(insert_feed_to_toolhead=False)
        lane = unit.lanes['lane1']
        unit.at['feed'] = lambda: unit.prep_post_load(lane, 'gcmd')
        unit.prep_post_load(lane, 'gcmd')
        self.assertEqual(feeds(unit), [('feed', 'lane1', DIST_HUB)])
        self.assertEqual(warnings(unit).count(refusal()), 1)
        self.assertTrue(lane.loaded_to_hub)
        self.assertEqual(unit._staging, set())


class ReleaseTests(unittest.TestCase):
    """Every way out of a staging frees the lane for the next one."""

    def _stage_again(self, unit):
        lane = unit.lanes['lane1']
        lane.loaded_to_hub = False
        lane.prep_state = True
        lane.head_switch = False
        unit.fast_raises = None
        unit.fast_result = True
        unit.reached_after = 'fast'
        before = len(feeds(unit))
        unit.prep_post_load(lane, 'gcmd')
        self.assertEqual(len(feeds(unit)), before + 1, 'the next staging did not feed')
        self.assertNotIn(refusal(), warnings(unit))

    def test_a_failed_feed_releases_the_lane(self):
        unit = make_unit()
        unit.fast_raises = RuntimeError('ACE error_2')
        unit.prep_post_load(unit.lanes['lane1'], 'gcmd')
        self.assertEqual(unit._staging, set())
        self._stage_again(unit)

    def test_a_spool_pulled_mid_feed_releases_the_lane(self):
        unit = make_unit()
        unit.fast_result = False
        unit.prep_post_load(unit.lanes['lane1'], 'gcmd')
        self.assertFalse(unit.lanes['lane1'].prep_state)
        self.assertEqual(unit._staging, set())
        self._stage_again(unit)

    def test_a_wind_back_releases_the_lane(self):
        unit = make_unit()
        unit.reached_after = None
        unit.prep_post_load(unit.lanes['lane1'], 'gcmd')
        self.assertTrue(any(c[0] == 'unwind' for c in unit.calls))
        self.assertEqual(unit._staging, set())
        self._stage_again(unit)

    def test_an_exception_escaping_the_staging_releases_the_lane(self):
        unit = make_unit()

        def broken(name, reached):
            raise RuntimeError('save failed')

        unit._set_toolhead_staged = broken
        with self.assertRaises(RuntimeError):
            unit.prep_post_load(unit.lanes['lane1'], 'gcmd')
        self.assertEqual(unit._staging, set())
        unit._set_toolhead_staged = lambda name, reached: None
        self._stage_again(unit)

    def test_a_finished_staging_releases_the_lane(self):
        unit = make_unit()
        unit.prep_post_load(unit.lanes['lane1'], 'gcmd')
        self.assertEqual(unit.staged, {'lane1': True})
        self.assertEqual(unit._staging, set())
        self._stage_again(unit)

    def test_an_early_return_never_holds_the_claim(self):
        unit = make_unit()
        lane = unit.lanes['lane1']
        lane.head_switch = True
        unit.prep_post_load(lane, 'gcmd')
        self.assertEqual(feeds(unit), [])
        self.assertEqual(unit._staging, set())
        self._stage_again(unit)

    def test_the_hub_only_branch_releases_after_its_last_retry(self):
        unit = make_unit(insert_feed_to_toolhead=False)
        unit.fast_raises = RuntimeError('ACE error_2')
        unit.prep_post_load(unit.lanes['lane1'], 'gcmd')
        self.assertEqual(len(feeds(unit)), 3)
        self.assertEqual(unit._staging, set())
        self._stage_again(unit)


class OtherLaneTests(unittest.TestCase):
    """The claim is per lane: it must never cost another lane its staging."""

    def test_two_lanes_stage_one_after_the_other(self):
        unit = make_unit(Lane('lane1'), Lane('lane2'))
        unit.prep_post_load(unit.lanes['lane1'], 'gcmd')
        unit.prep_post_load(unit.lanes['lane2'], 'gcmd')
        self.assertEqual(len(feeds(unit, 'lane1')), 1)
        self.assertEqual(len(feeds(unit, 'lane2')), 1)
        self.assertEqual(unit.staged, {'lane1': True, 'lane2': True})
        self.assertEqual(warnings(unit), [])

    def test_another_lane_dispatched_mid_feed_is_not_refused(self):
        unit = make_unit(Lane('lane1'), Lane('lane2'))
        unit.at['feed'] = lambda: unit.prep_post_load(unit.lanes['lane2'], 'gcmd')
        unit.prep_post_load(unit.lanes['lane1'], 'gcmd')
        self.assertEqual(len(feeds(unit, 'lane1')), 1)
        self.assertEqual(len(feeds(unit, 'lane2')), 1)
        self.assertEqual(warnings(unit), [])
        self.assertEqual(unit._staging, set())


if __name__ == '__main__':
    unittest.main()
