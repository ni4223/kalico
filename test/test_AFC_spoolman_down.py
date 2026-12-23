"""What AFC does with the lanes' filament data while Spoolman can't be reached.

Runs the real `PREP`, `AFCSpool` and `AFC_moonraker.get_spool`, loaded out of their
files without the Klipper stack. Only the HTTP call below them is a fake: it answers
the way Moonraker's Spoolman proxy does, in both of its forms.
"""

from __future__ import annotations

import ast
import copy
import email.message
import inspect
import io
import json
import os
import pathlib
import re
import tempfile
import traceback
import types
import unittest
from datetime import datetime
from queue import Empty, Queue
from unittest.mock import MagicMock
from urllib.error import HTTPError, URLError
from urllib.parse import parse_qs, quote, urlencode, urljoin
from urllib.request import Request

_EXTRAS = pathlib.Path(__file__).resolve().parents[1] / 'klippy' / 'extras'


def load(filename, *names, **symbols):
    """The named classes and functions of one file, as they are."""
    path = _EXTRAS / filename
    tree = ast.parse(path.read_text(encoding='utf-8'))
    nodes = [n for n in tree.body
             if isinstance(n, (ast.ClassDef, ast.FunctionDef)) and n.name in names]
    future = ast.ImportFrom(module='__future__', names=[ast.alias(name='annotations')], level=0)
    namespace = dict(symbols, traceback=traceback, json=json, os=os, re=re, copy=copy,
                     inspect=inspect)
    exec(compile(ast.fix_missing_locations(ast.Module(body=[future, *nodes], type_ignores=[])),
                 str(path), 'exec'), namespace)
    return namespace


SPOOLS = {
    148: {'id': 148, 'remaining_weight': 610.0, 'initial_weight': 1000.0, 'spool_weight': 200,
          'filament': {'material': 'PETG', 'name': 'Matte Teal', 'color_hex': '0A7E8C',
                       'vendor': {'name': 'Sunlu'}, 'density': 1.27, 'diameter': 1.75,
                       'settings_extruder_temp': 240, 'settings_bed_temp': 75,
                       'extra': {'orca_filament_id': '"SPOOLMAN-ID"'}}},
    152: {'id': 152, 'remaining_weight': 333.0, 'initial_weight': 1000.0, 'spool_weight': 180,
          'filament': {'material': 'PLA', 'name': 'Basic', 'color_hex': 'FFFFFF',
                       'density': 1.24, 'diameter': 1.75, 'settings_extruder_temp': 210,
                       'settings_bed_temp': 60}},
}

#: What the lane file holds for a lane with a spool. Every value differs from Spoolman's.
SAVED = {
    'material': 'PETG', 'color': '#123456', 'multi_color_hexes': [], 'color_mode': '',
    'filament_name': 'Saved name', 'spool_vendor': 'Saved vendor', 'weight': 640.0,
    'density': 1.3, 'diameter': 1.7, 'empty_spool_weight': 150, 'bed_temp': 70.0,
    'extruder_temp': 235.0, 'filament_id': 'SAVED-ID',
}
FIELDS = {
    'material': 'material', 'color': 'color', 'multi_color_hexes': 'multi_color',
    'color_mode': 'color_mode', 'filament_name': 'filament_name', 'spool_vendor': 'spool_vendor',
    'weight': 'weight', 'density': 'filament_density', 'diameter': 'filament_diameter',
    'empty_spool_weight': 'empty_spool_weight', 'bed_temp': 'bed_temp',
    'extruder_temp': 'extruder_temp', 'filament_id': 'filament_id', 'spool_id': 'spool_id',
    'need_purge': 'need_purge',
}
BLANK = {'material': (None, ''), 'color': ('', None), 'weight': (0, None)}


class Proxy:
    """
    Moonraker's `/server/spoolman/proxy`. `state`: 'up', 503 (Moonraker has no
    connection to Spoolman), any other status, or 'silent' (no answer at all).
    """
    def __init__(self):
        self.state = 'up'
        self.spools = copy.deepcopy(SPOOLS)
        self.asked = []
        self.while_asked = None

    def urlopen(self, req, timeout=None):
        body = req.data.decode()
        if req.get_header('Content-type') == 'application/json':
            sent = json.loads(body)
        else:
            sent = {k: v[0] for k, v in parse_qs(body).items()}
        spool_id = int(sent['path'].rsplit('/', 1)[1])
        self.asked.append(spool_id)
        hook, self.while_asked = self.while_asked, None
        if hook is not None:
            hook()
        if self.state == 'silent':
            raise URLError('timed out')
        status, spool = 200, self.spools.get(spool_id)
        if self.state != 'up':
            status = self.state
        elif spool is None:
            status = 404
        if str(sent.get('use_v2_response')).lower() == 'true':
            error = None if status == 200 else {'status_code': status, 'message': 'x'}
            return self.reply({'response': spool if status == 200 else None,
                               'response_headers': {}, 'error': error})
        if status != 200:
            raise HTTPError(req.full_url, status, 'x', email.message.Message(), None)
        return self.reply(spool)

    @staticmethod
    def reply(result):
        resp = io.StringIO(json.dumps({'result': result}))
        resp.status, resp.reason = 200, 'OK'
        return resp


class Logger:
    def __init__(self):
        self.lines = []

    def __getattr__(self, level):
        if level not in ('debug', 'info', 'warning', 'error', 'raw'):
            raise AttributeError(level)

        def log(message='', **kw):
            self.lines.append((level, message))
        log.__name__ = level
        return log

    def at(self, *levels):
        return [msg for level, msg in self.lines if level in levels]


class Reactor:
    """Time that only `run` moves. An error out of a callback stops Klipper."""
    NOW = 0.0

    def __init__(self):
        self.now = 0.0
        self.due = []

    def monotonic(self):
        return self.now

    def pause(self, until):
        self.now = max(self.now, until)

    def register_callback(self, fn, waketime=NOW):
        self.due.append((max(waketime, self.now), len(self.due), fn))

    register_async_callback = register_callback

    def run(self, seconds):
        end = self.now + seconds
        while True:
            ready = sorted(entry for entry in self.due if entry[0] <= end)
            if not ready:
                break
            self.due.remove(ready[0])
            self.now = ready[0][0]
            ready[0][2](self.now)
        self.now = end


class Lane:
    def __init__(self, afc, name):
        self.afc, self.name, self.unit = afc, name, 'ACE_1'
        self._spool_request_generation = 0
        self.spool_id = None
        self._material, self.color, self.multi_color, self.color_mode = None, '', [], ''
        self.weight, self.extruder_temp, self.bed_temp = 0, None, None
        self.filament_density, self.filament_diameter = 1.24, 1.75
        self.empty_spool_weight = 190
        self.filament_name = self.spool_vendor = self.filament_id = ''
        self.need_purge = self.auto_switch_triggered = self.remember_spool = False
        self.load_state = self.prep_state = True
        self.multi_hubs_found = False
        self.map, self.current_map, self.runout_lane = ['T0'], '', None
        self.td1_data, self.tool_loaded, self.loaded_to_hub = {}, False, True
        self.espooler = types.SimpleNamespace(
            espooler_values=types.SimpleNamespace(full_weight=1000))
        self.sent = 0

    @property
    def material(self):
        return self._material

    @material.setter
    def material(self, value):
        self.filament_density = self._get_material_density(value)
        self._material = value

    def _get_material_density(self, value):
        if value is not None and not isinstance(value, str):
            raise ValueError('Filament material must be text or None')
        return 1.24

    def send_lane_data(self):
        self.sent += 1

    def clear_lane_data(self):
        pass

    def shown(self):
        return {key: getattr(self, attr) for key, attr in FIELDS.items()}


class Gcmd:
    def __init__(self, **params):
        self.params = params

    def get(self, name, default=None):
        return self.params.get(name, default)


class Rig:
    def __init__(self, **lanes):
        """`lane3={'spool_id': 148}`: a lane, and what it adds to `SAVED`."""
        self.proxy, self.log, self.reactor = Proxy(), Logger(), Reactor()
        self.dir = tempfile.TemporaryDirectory()
        self.file = os.path.join(self.dir.name, 'AFC.var')
        stored = {name: {**SAVED, **extra} for name, extra in lanes.items()}
        with open(self.file + '.unit', 'w') as f:
            json.dump({'ACE_1': stored}, f)
        self.pauses, self.saves = [], []
        self.printer = MagicMock(state_message='Printer is ready')
        self.printer.is_shutdown.return_value = False
        self.printer.command_error = RuntimeError
        self.printer.lookup_object = lambda name, default=None: (
            MagicMock() if name == 'webhooks' else default)
        afc = self.afc = MagicMock()
        afc.printer, afc.logger, afc.reactor = self.printer, self.log, self.reactor
        afc.VarFile, afc.spoolman, afc.prep_done = self.file, 'http://spoolman', False
        afc.absent_units, afc.tools, afc.tool_cmds, afc.buffers = [], {}, {}, {}
        afc.snapmaker_printer = afc.td1_present = afc.disable_weight_check = False
        afc.ignore_spoolman_material_temps = False
        afc.current, afc.default_material_type = None, 'PLA'
        afc.bypass = types.SimpleNamespace(name='bypass', filament_present=False)
        afc.get_bypass_state.return_value = False
        afc.verify_macro_positions.return_value = ''
        afc.function.get_current_lane_obj.return_value = None
        afc.error.AFC_error = self.afc_error
        afc.save_vars = self.save_vars
        afc.lanes = {name: Lane(afc, name) for name in lanes}
        self.unit = MagicMock(lanes=dict(afc.lanes), type='ACE', logo='ok', logo_error='bad')
        self.unit.system_Test.return_value = True
        afc.units = {'ACE_1': self.unit}
        for lane in afc.lanes.values():
            lane.unit_obj = self.unit
        self.make_moonraker()
        config = MagicMock()
        config.get_printer.return_value = self.printer
        spool = load('AFC_spool.py', 'AFCSpool', 'SpoolmanUnreachable')['AFCSpool'](config)
        spool.register_commands(afc)
        spool.handle_connect()
        self.spool = afc.spool = spool
        self.prep = load('AFC_prep.py', 'afcPrep')['afcPrep'](MagicMock(
            get_printer=lambda: self.printer, getfloat=lambda *a, **k: 0.1,
            getboolean=lambda *a, **k: False))
        # As `handle_connect` does; the macros it renames are not part of this
        self.prep.afc, self.prep.logger, self.prep.rename_occurred = afc, self.log, True

    def make_moonraker(self):
        cls = load('AFC_utils.py', 'AFC_moonraker', Queue=Queue, Empty=Empty, urljoin=urljoin,
                   urlencode=urlencode, quote=quote, Request=Request, HTTPError=HTTPError,
                   datetime=datetime, urlopen=self.proxy.urlopen,
                   threading=MagicMock())['AFC_moonraker']
        moonraker = cls('http://localhost', '7125', self.log, self.reactor)
        self.closed = False

        def call(func, args):
            if self.closed:
                raise RuntimeError('AFC Moonraker worker is closed')
            result = func(*args)
            moonraker._drain_logs()
            return result
        moonraker._call_worker = call
        self.moonraker = self.afc.moonraker = moonraker
        self.log.lines.clear()

    def afc_error(self, msg, pause=True, stack_name=None, *, gcmd):
        self.log.error(msg)
        if pause:
            self.pauses.append(msg)

    def save_vars(self):
        if self.afc.prep_done:
            self.saves.append({n: copy.deepcopy(l.shown()) for n, l in self.afc.lanes.items()})

    def boot(self, state='up'):
        self.proxy.state = state
        self.prep.PREP(Gcmd())
        return self

    def lane(self, name='lane3'):
        return self.afc.lanes[name]

    def alerts(self):
        return [m for m in self.log.at('warning', 'error')]

    def console(self):
        return self.log.at('info', 'warning', 'error', 'raw')


DOWN = ("Spoolman can't be reached. lane3 keeps its saved data for spool 148. Trying again.")


class Case(unittest.TestCase):
    def rig(self, **lanes):
        rig = Rig(**(lanes or {'lane3': {'spool_id': 148}}))
        self.addCleanup(rig.dir.cleanup)
        return rig

    def assert_saved_data(self, rig, name='lane3', spool_id=148):
        want = {**SAVED, 'spool_id': spool_id, 'need_purge': False}
        self.assertEqual(rig.lane(name).shown(), want)
        self.assertTrue(rig.saves)
        self.assertEqual(rig.saves[-1][name], want)

    def assert_spoolmans_data(self, rig, filament_id='SAVED-ID'):
        shown = rig.lane().shown()
        self.assertEqual(shown, {
            'material': 'PETG', 'color': '#0A7E8C', 'multi_color_hexes': [], 'color_mode': '',
            'filament_name': 'Matte Teal', 'spool_vendor': 'Sunlu', 'weight': 610.0,
            'density': 1.27, 'diameter': 1.75, 'empty_spool_weight': 200, 'bed_temp': 75,
            'extruder_temp': 240, 'filament_id': filament_id, 'spool_id': 148,
            'need_purge': False})


class PrepTests(Case):
    def test_s1_a_lane_keeps_its_saved_data(self):
        for state in (503, 500, 'silent'):
            with self.subTest(state=state):
                rig = self.rig().boot(state)
                self.assert_saved_data(rig)

    def test_s2_two_lanes_one_warning_one_lookup(self):
        rig = self.rig(lane3={'spool_id': 148}, lane4={'spool_id': 152}).boot(503)
        self.assertEqual(rig.log.at('error'), [])
        self.assertEqual(rig.log.at('warning'), [
            "Spoolman can't be reached. lane3 keeps its saved data for spool 148, "
            "lane4 for spool 152. Trying again."])
        self.assertEqual(rig.proxy.asked, [148])
        self.assertEqual(rig.pauses, [])
        self.assert_saved_data(rig, 'lane3', 148)
        self.assert_saved_data(rig, 'lane4', 152)

    def test_s2_the_warning_for_one_lane(self):
        self.assertEqual(self.rig().boot(503).alerts(), [DOWN])

    def test_s2_an_outage_that_starts_at_the_second_lane(self):
        rig = self.rig(lane3={'spool_id': 148}, lane4={'spool_id': 152})
        ask = rig.proxy.urlopen
        states = iter(['up', 503])

        def next_state(req, timeout=None):
            rig.proxy.state = next(states)
            return ask(req, timeout)
        type(rig.moonraker)._get_results_sync.__globals__['urlopen'] = next_state
        rig.boot()
        self.assertEqual(rig.alerts(), ["Spoolman can't be reached. lane4 keeps its saved data "
                                        "for spool 152. Trying again."])
        self.assert_spoolmans_data(rig)

    def test_s5_an_unknown_spool_has_its_own_warning_and_no_retry(self):
        rig = self.rig(lane3={'spool_id': 9}, lane4={'spool_id': 152}).boot()
        self.assertEqual(rig.alerts(), ['Spoolman has no spool 9. lane3 keeps its saved data.'])
        self.assert_saved_data(rig, spool_id=9)
        self.assertEqual(rig.lane('lane4').material, 'PLA')
        rig.reactor.run(3600)
        self.assertEqual(rig.proxy.asked, [9, 152])

    def test_s8_the_saved_filament_id_wins_at_boot(self):
        self.assertEqual(self.rig().boot().lane().filament_id, 'SAVED-ID')

    def test_s9_spoolman_up_is_as_before(self):
        rig = self.rig().boot()
        self.assert_spoolmans_data(rig)
        self.assertEqual(rig.alerts(), [])
        self.assertEqual(rig.lane().espooler.espooler_values.full_weight, 1000.0)
        self.assertEqual(rig.lane().sent, 1)
        rig.reactor.run(3600)
        self.assertEqual(rig.proxy.asked, [148])

    def test_s9_ignored_spoolman_temperatures_stay_unset(self):
        """The saved temperature may be another spool's: with that option on, the
        material's default is used after a restart, as before."""
        rig = self.rig()
        rig.afc.ignore_spoolman_material_temps = True
        rig.boot()
        self.assertIsNone(rig.lane().extruder_temp)

    def test_s9_a_spool_with_no_weight_left_is_still_cleared(self):
        rig = self.rig()
        rig.proxy.spools[148]['remaining_weight'] = 0
        rig.boot()
        self.assertIsNone(rig.lane().spool_id)
        self.assertEqual(rig.lane().color, '')
        self.assertIn('Invalid weight for spoolID: 148', rig.log.at('error')[0])

    def test_s10_a_lane_without_an_id_is_as_before(self):
        for state in ('up', 503):
            with self.subTest(state=state):
                rig = self.rig(lane3={'spool_id': None, 'need_purge': True}).boot(state)
                want = {**SAVED, 'spool_id': None, 'need_purge': True}
                self.assertEqual(rig.lane().shown(), want)
                self.assertEqual(rig.proxy.asked, [])
                self.assertEqual(rig.alerts(), [])

    def test_s10_need_purge_is_not_restored_for_a_lane_with_an_id(self):
        for state in ('up', 503):
            with self.subTest(state=state):
                rig = self.rig(lane3={'spool_id': 148, 'need_purge': True}).boot(state)
                self.assertFalse(rig.lane().need_purge)

    def test_without_spoolman_in_moonraker_nothing_is_asked(self):
        rig = self.rig()
        rig.afc.spoolman = None
        rig.boot()
        self.assert_saved_data(rig)
        self.assertEqual((rig.proxy.asked, rig.alerts()), ([], []))

    def test_an_answer_that_makes_no_sense_keeps_the_saved_data(self):
        rig = self.rig()
        rig.proxy.spools[148]['filament'] = None
        rig.boot()
        self.assert_saved_data(rig)
        self.assertEqual(len(rig.log.at('error')), 1)
        rig.reactor.run(3600)
        self.assertEqual(rig.proxy.asked, [148])

    def test_a_second_prep_saves_once_when_it_is_done(self):
        rig = self.rig().boot()
        rig.saves.clear()
        rig.boot()
        self.assertEqual(len(rig.saves), 1)

    def test_an_id_that_is_no_number_does_not_stop_prep(self):
        rig = self.rig(lane3={'spool_id': 'x'}, lane4={'spool_id': 152}).boot()
        self.assertTrue(rig.afc.prep_done)
        self.assertEqual(len(rig.log.at('error')), 1)
        self.assertEqual(rig.lane().color, '#123456')
        self.assertEqual(rig.lane('lane4').color, '#FFFFFF')

    def test_an_older_lookup_that_answers_after_prep_is_dropped(self):
        rig = self.rig().boot()

        def prep_now():
            rig.boot(503)
            rig.proxy.state = 'up'
        rig.proxy.while_asked = prep_now
        rig.spool.cmd_SET_SPOOL_ID(Gcmd(LANE='lane3', SPOOL_ID='152'))
        self.assertEqual(rig.lane().shown(), {**SAVED, 'spool_id': 148, 'need_purge': False})

    def test_a_lane_that_changed_during_the_lookup_is_left_alone(self):
        for state in ('up', 503):
            with self.subTest(state=state):
                rig = self.rig()
                rig.proxy.while_asked = lambda: rig.spool.clear_values(rig.lane())
                rig.prep.afc.prep_done = True
                rig.boot(state)
                self.assertIsNone(rig.lane().spool_id)
                self.assertEqual(rig.lane().color, '')
                self.assertEqual(rig.alerts(), [])


class RetryTests(Case):
    def test_s3_back_at_the_second_retry(self):
        rig = self.rig(lane3={'spool_id': 148}, lane4={'spool_id': 152}).boot(503)
        rig.reactor.run(11)
        self.assertEqual(rig.proxy.asked, [148, 148])      # one lane asked, still down
        rig.proxy.state = 'up'
        before = rig.console()
        rig.saves.clear()
        rig.reactor.run(28)
        self.assertEqual(rig.proxy.asked, [148, 148])      # 10 s, then 30 s later
        rig.reactor.run(2)
        self.assert_spoolmans_data(rig)
        self.assertEqual(rig.lane('lane4').color, '#FFFFFF')
        self.assertEqual(rig.saves[-1], {n: rig.lane(n).shown() for n in ('lane3', 'lane4')})
        self.assertEqual(rig.console(), before)
        self.assertEqual(rig.proxy.asked, [148, 148, 148, 152])
        rig.reactor.run(3600)
        self.assertEqual(rig.proxy.asked, [148, 148, 148, 152])

    def test_s3_down_again_halfway_the_round(self):
        rig = self.rig(lane3={'spool_id': 148}, lane4={'spool_id': 152}).boot(503)
        rig.proxy.state = 'up'
        rig.proxy.spools[148]['filament']['name'] = 'first'
        states = iter(['up', 503, 'up'])
        ask = rig.proxy.urlopen

        def next_state(req, timeout=None):
            rig.proxy.state = next(states)
            return ask(req, timeout)
        type(rig.moonraker)._get_results_sync.__globals__['urlopen'] = next_state
        rig.reactor.run(11)
        self.assertEqual(rig.lane().filament_name, 'first')
        self.assert_saved_data(rig, 'lane4', 152)
        rig.reactor.run(3600)
        self.assertEqual(rig.lane('lane4').color, '#FFFFFF')
        self.assertEqual(rig.proxy.asked, [148, 148, 152, 152])

    def test_s4_down_for_an_hour(self):
        rig = self.rig(lane3={'spool_id': 148}, lane4={'spool_id': 152}).boot(503)
        rig.reactor.run(3600)
        self.assertEqual(rig.alerts(), [
            "Spoolman can't be reached. lane3 keeps its saved data for spool 148, "
            "lane4 for spool 152. Trying again."])
        self.assert_saved_data(rig)
        for saved in rig.saves:
            for name in saved:
                for field, blank in BLANK.items():
                    self.assertNotIn(saved[name][field], blank)
        # 1 at PREP, then after 10, 40, 100 s and every minute
        self.assertEqual(len(rig.proxy.asked), 1 + 2 + 59)

    def changes(self):
        return {
            'colour set': lambda rig: rig.spool.cmd_SET_COLOR(
                Gcmd(LANE='lane3', COLOR='FF0000')),
            'ejected': lambda rig: rig.spool.clear_values(rig.lane()),
            'another spool': self.other_spool,
            'another id, not by a command': lambda rig: setattr(rig.lane(), 'spool_id', 152),
            'a lane object of its own': lambda rig: rig.afc.lanes.update(
                lane3=Lane(rig.afc, 'lane3')),
        }

    @staticmethod
    def other_spool(rig):
        state, rig.proxy.state = rig.proxy.state, 'up'
        rig.spool.cmd_SET_SPOOL_ID(Gcmd(LANE='lane3', SPOOL_ID='152'))
        rig.proxy.state = state

    def test_s6_a_lane_changed_before_the_retry_is_left_alone(self):
        for what, change in self.changes().items():
            with self.subTest(what=what):
                rig = self.rig().boot(503)
                change(rig)
                shown, asked = rig.lane().shown(), len(rig.proxy.asked)
                rig.proxy.state = 'up'
                rig.reactor.run(3600)
                self.assertEqual(rig.lane().shown(), shown)
                self.assertEqual(len(rig.proxy.asked), asked)

    def test_s6_a_lane_changed_while_the_answer_is_awaited_is_left_alone(self):
        for what, change in self.changes().items():
            with self.subTest(what=what):
                rig = self.rig().boot(503)
                shown = []
                rig.proxy.state = 'up'
                rig.proxy.while_asked = lambda: (change(rig), shown.append(rig.lane().shown()))
                rig.reactor.run(3600)
                self.assertEqual(rig.lane().shown(), shown[0])
                self.assertNotIn(148, rig.proxy.asked[2:])

    def test_s6_the_other_lanes_go_on(self):
        rig = self.rig(lane3={'spool_id': 148}, lane4={'spool_id': 152}).boot(503)
        rig.spool.clear_values(rig.lane())
        rig.proxy.state = 'up'
        rig.reactor.run(11)
        self.assertEqual(rig.lane('lane4').color, '#FFFFFF')
        self.assertIsNone(rig.lane().spool_id)

    def test_s7_an_empty_lane_that_remembers_its_spool_is_updated(self):
        rig = self.rig()
        rig.lane().remember_spool = True
        rig.lane().prep_state = rig.lane().load_state = False
        rig.boot(503)
        rig.proxy.state = 'up'
        rig.reactor.run(11)
        self.assert_spoolmans_data(rig)

    def test_s8_the_saved_filament_id_wins_after_a_retry(self):
        for saved in ('SAVED-ID', ''):
            with self.subTest(saved=saved):
                rig = self.rig(lane3={'spool_id': 148, 'filament_id': saved}).boot(503)
                rig.proxy.state = 'up'
                rig.reactor.run(11)
                self.assertEqual(rig.lane().color, '#0A7E8C')
                self.assertEqual(rig.lane().filament_id, saved)

    def test_the_light_of_a_lane_in_the_toolhead_is_left_alone(self):
        for tool_loaded in (False, True):
            with self.subTest(tool_loaded=tool_loaded):
                rig = self.rig().boot(503)
                rig.lane().tool_loaded = tool_loaded
                rig.unit.lane_loaded.reset_mock()
                rig.proxy.state = 'up'
                rig.reactor.run(11)
                self.assertEqual(rig.lane().color, '#0A7E8C')
                self.assertEqual(rig.unit.lane_loaded.called, not tool_loaded)

    def test_ignored_spoolman_temperatures_keep_the_saved_one_after_a_retry(self):
        rig = self.rig()
        rig.afc.ignore_spoolman_material_temps = True
        rig.boot(503)
        rig.proxy.state = 'up'
        rig.reactor.run(11)
        self.assertEqual((rig.lane().color, rig.lane().extruder_temp), ('#0A7E8C', 235.0))

    def test_a_spool_spoolman_turns_out_not_to_have(self):
        rig = self.rig().boot(503)
        del rig.proxy.spools[148]
        rig.proxy.state = 'up'
        rig.reactor.run(3600)
        self.assertEqual(rig.alerts(), [
            DOWN, 'Spoolman has no spool 148. lane3 keeps its saved data.'])
        self.assertEqual(rig.proxy.asked, [148, 148])
        self.assert_saved_data(rig)

    def test_a_second_prep_starts_a_new_list(self):
        rig = self.rig().boot(503)
        rig.reactor.run(5)
        rig.boot(503)
        self.assertEqual(rig.alerts(), [DOWN, DOWN])
        rig.proxy.asked.clear()
        rig.reactor.run(100)
        self.assertEqual(len(rig.proxy.asked), 3)          # one set of retries, not two

    def test_a_second_prep_that_reaches_it_ends_the_retries(self):
        rig = self.rig().boot(503)
        rig.boot('up')
        rig.proxy.asked.clear()
        rig.reactor.run(3600)
        self.assertEqual(rig.proxy.asked, [])

    def test_a_prep_during_a_retry_takes_over(self):
        rig = self.rig().boot(503)

        def again():
            rig.boot('up')
            rig.lane().color = '#PREP'
            rig.proxy.spools[148]['filament']['color_hex'] = 'LATE'
        rig.proxy.while_asked = again
        rig.reactor.run(3600)
        self.assertEqual(rig.lane().color, '#PREP')

    def test_shutdown_ends_the_retries(self):
        rig = self.rig().boot(503)
        rig.closed = True
        before = rig.console()
        rig.reactor.run(3600)                              # nothing may come out of it
        self.assertEqual(rig.console(), before)
        self.assertEqual(rig.reactor.due, [])

    def test_a_printer_in_shutdown_is_not_asked_for(self):
        rig = self.rig().boot(503)
        rig.printer.is_shutdown.return_value = True
        rig.proxy.state = 'up'
        rig.reactor.run(3600)
        self.assertEqual(rig.proxy.asked, [148])
        self.assertEqual(rig.reactor.due, [])

    def test_an_error_in_a_retry_never_reaches_the_reactor(self):
        rig = self.rig().boot(503)
        rig.proxy.state = 'up'
        rig.afc.save_vars = MagicMock(side_effect=OSError('disk full'))
        rig.reactor.run(3600)
        self.assertEqual(rig.lane().color, '#0A7E8C')


class LookupTests(Case):
    def ask(self, state, spool_id=148):
        rig = self.rig()
        rig.proxy.state = state
        try:
            result = rig.moonraker.get_spool(spool_id)
        except Exception as e:
            result = type(e).__name__
        return result, rig.console()

    def test_s11_each_answer(self):
        self.assertEqual(self.ask('up'), (SPOOLS[148], []))
        self.assertEqual(self.ask('up', 9), (None, []))
        for state in (503, 500, 'silent'):
            with self.subTest(state=state):
                self.assertEqual(self.ask(state), ('SpoolmanUnreachable', []))

    def test_s12_set_spool_id_while_down(self):
        rig = self.rig().boot()
        shown, saves = rig.lane().shown(), len(rig.saves)
        rig.proxy.state = 503
        rig.spool.set_active_spool = MagicMock()
        rig.spool.cmd_SET_SPOOL_ID(Gcmd(LANE='lane3', SPOOL_ID='152'))
        self.assertEqual(rig.alerts(), ["Spoolman can't be reached. lane3 was not changed."])
        self.assertEqual((rig.lane().shown(), rig.pauses), (shown, []))
        self.assertEqual(len(rig.saves), saves)
        rig.proxy.state = 'up'
        rig.reactor.run(3600)
        self.assertEqual(rig.proxy.asked, [148, 152])      # no retry of its own
        rig.spool.set_active_spool.assert_not_called()

    def test_set_spool_id_still_sets_the_light_of_a_lane_in_the_toolhead(self):
        rig = self.rig().boot()
        rig.lane().tool_loaded = True
        rig.unit.lane_loaded.reset_mock()
        rig.spool.cmd_SET_SPOOL_ID(Gcmd(LANE='lane3', SPOOL_ID='152'))
        rig.unit.lane_loaded.assert_called_once()

    def test_set_spool_id_with_an_unknown_spool_says_so(self):
        rig = self.rig().boot()
        rig.spool.cmd_SET_SPOOL_ID(Gcmd(LANE='lane3', SPOOL_ID='9'))
        self.assertEqual(len(rig.alerts()), 1)
        self.assertIn('Spoolman has no spool 9', rig.log.at('error')[0])
        self.assertEqual(rig.lane().spool_id, 148)

    def test_set_spool_id_while_up_takes_spoolmans_filament_id(self):
        rig = self.rig().boot()
        rig.spool.cmd_SET_SPOOL_ID(Gcmd(LANE='lane3', SPOOL_ID='148'))
        self.assertEqual(rig.lane().filament_id, 'SPOOLMAN-ID')


if __name__ == '__main__':
    unittest.main()
