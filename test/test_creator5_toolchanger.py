import importlib.util
import json
import os
import tempfile
import sys
import types
import threading
import time
import unittest
from unittest import mock
from pathlib import Path

EXTRAS_DIR = Path(__file__).resolve().parents[1] / 'klippy' / 'extras'
extras_package = types.ModuleType('klippy.extras')
extras_package.__path__ = [str(EXTRAS_DIR)]
with mock.patch.dict(sys.modules, {
        'klippy': types.ModuleType('klippy'),
        'klippy.extras': extras_package,
        'klippy.extras.filament_switch_sensor': types.ModuleType(
            'klippy.extras.filament_switch_sensor')}):
    sensor_spec = importlib.util.spec_from_file_location(
        'klippy.extras.filament_motion_sensor',
        EXTRAS_DIR / 'filament_motion_sensor.py')
    filament_motion_sensor = importlib.util.module_from_spec(sensor_spec)
    sensor_spec.loader.exec_module(filament_motion_sensor)


MODULE = importlib.import_module('klippy.extras.creator5_toolchanger')


class GCmd:
    def __init__(self, **params):
        self.params = params
        self.messages = []

    def get_int(self, name, default=None, **kwargs):
        return self.params.get(name, default)

    def get_float(self, name, default=None, **kwargs):
        return self.params.get(name, default)

    def get(self, name, default=None):
        return self.params.get(name, default)

    def get_command_parameters(self):
        return dict(self.params)

    def error(self, message):
        return RuntimeError(message)

    def respond_info(self, message):
        self.message = message
        self.messages.append(message)


class Creator5OffsetTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.path = os.path.join(self.temp.name, 'extruder.json')
        with open(self.path, 'w') as target:
            target.write('{"now_extruder": -1, "t0_offset_x": 16.25, '
                         '"z_station_pos": -1.5}\n/* stock comment */\n')
        self.board = MODULE.Creator5Toolchanger.__new__(
            MODULE.Creator5Toolchanger)
        self.board.extruder_json_path = self.path
        self.board.test_json_path = os.path.join(self.temp.name, 'test.json')
        with open(self.board.test_json_path, 'w') as target:
            target.write('{"generalFirmware": false, "tempOffset": 0.00045, '
                         '"cylinder_x": 28.5, "cylinder_y": 214.5}\n')
        self.board.toolchange_count_path = os.path.join(
            self.temp.name, 'toolchanges.txt')
        self.board.toolchange_count_writer = MODULE.LatestFileWriter(
            self.board.toolchange_count_path, 'test_toolchanges')
        self.addCleanup(self.board.toolchange_count_writer.close)
        self.addCleanup(lambda: self.board._zoffset_writer
                        and self.board._zoffset_writer.close())
        self.board.toolchange_counts = [0] * 4
        self.board.measurements = [[15., 215., 1.] for _ in range(4)]
        self.board.docks = [[298., 50. + i * 50.] for i in range(4)]
        self.board.station_x = 29.
        self.board.station_y = 214.
        self.board.station_z = -1.
        self.board.plate_check_x = 43.
        self.board.plate_check_y = 226.
        self.board.plate_check_min_delta = .8
        self.board.plate_check_travel_speed = 100.
        self.board.build_plate_detected = None
        self.board._stock_pin_approach_z = None
        self.board.print_z_baseline = [None] * 4
        self.board.print_z_corrections = [None] * 4
        self.board._button_objects = {}
        self.board.dock_buttons = ['dock%d' % i for i in range(4)]
        self.board.grab_buttons = ['grab%d' % i for i in range(4)]
        self.board._ui_sensor_cache = None
        self.board.busy = False
        self.board.toolchange_sensor_settle_ms = 0
        self.board.dock_seat_timeout_ms = 1000
        self.board.dock_seat_retries = 2
        self.board.dock_retry_speed = 40.
        self.board.pickup_grab_retries = 2
        self.board.pickup_mount_timeout_ms = 1000
        self.board.dock_rehome = False
        self.board.clog_confirm_ms = 0
        self.board.pullback_slow_distance = 20.
        self.board.pickup_departure_speed = 80.
        self.board.clear_travel_speed = 600.
        self.board._tool_pa_memory = {}
        self.board._afc = None
        self.board._restore_pressure_advance = mock.Mock()
        self.board.post_select_accel = None
        self.board.flow_verdict_settle_ms = 50
        self.board.lower_bed_speed = 10.
        self.board.lower_bed_z = 254.
        self.board.offset_calibration_lift = 3.
        self.board.offset_calibration_lift_speed = 10.
        # Heating for offset calibration has its own tests below.
        self.board.offset_calibration_hotend_temp = 0.
        self.board.offset_calibration_bed_temp = 0.
        self.board.safe_z = 10.
        self.board.purge_x = 276.5
        self.board.purge_y = 257.
        self.board.purge_exit_x = 5.
        self.board.prep_approach_x = 250.
        self.board.prep_approach_y = 250.
        self.board.purge_z = 8.
        self.board.purge_length = 50.
        self.board.purge_speed = 3.
        self.board.scan_spans = {
            ('X', 1): 7., ('Y', 1): 7.,
            ('X', -1): 7., ('Y', -1): 7.}
        self.board._g28_passthrough = False
        self.board._offset_batch_active = False
        self.board.clog_switch = mock.Mock(enabled=True)
        self.board.printer = mock.Mock()
        self.board.printer.lookup_object.return_value.get_status.return_value = {
            'homing_origin': (.1, .2, .3, 0.)}
        # Carriage outboard of approach_x: travel to a dock lane is X, then Y.
        self.board.printer.lookup_object.return_value.get_position.return_value = [
            300., 0., 10., 0.]
        self.stepper_enable = types.SimpleNamespace(
            get_steppers=lambda: ['extruder'],
            set_motors_enable=lambda names, enable: False)

    def _afc_tool_fixture(self, t0_alias='extruder0'):
        afc = types.SimpleNamespace(
            tools={}, lanes={}, current=t0_alias, in_toolchange=False,
            error_state=False, error=mock.Mock(), position_saved=False,
            function=types.SimpleNamespace(
                is_printing=lambda: True, is_paused=lambda: True))
        for tool in range(4):
            physical = 'extruder' if tool == 0 else 'extruder%d' % tool
            alias = t0_alias if tool == 0 else physical
            extruder = types.SimpleNamespace(
                name=alias, creator5_tool_index=tool, tool_start_state=True,
                fila_tool_start=None, lane_loaded=alias, lanes={},
                tc_lane=None)
            lane = types.SimpleNamespace(
                name=alias, extruder_obj=extruder,
                _is_normal_printing_state=lambda: True)
            extruder.lanes[alias] = lane
            extruder.tc_lane = lane
            afc.tools[physical] = extruder
            afc.lanes[alias] = lane
        return afc

    def test_leaving_the_bucket_goes_straight_out_along_x_first(self):
        self.board._move = mock.Mock()
        toolhead = self.board.printer.lookup_object.return_value
        toolhead.get_position.return_value = [277.5, 257., 10., 0.]
        self.board._leave_bucket()
        self.board._move.assert_called_once_with(x=272.5, feed=3000)
        self.board._move.reset_mock()
        # beside a dock, or anywhere else, it stays put
        for position in ([298., 207., 10., 0.], [150., 257., 10., 0.]):
            toolhead.get_position.return_value = position
            self.board._leave_bucket()
        self.board._move.assert_not_called()

    def test_dock_keeps_a_unit_fed_lane_loaded(self):
        afc = self._afc_tool_fixture('extruder0')
        extruder = afc.tools['extruder']
        extruder.is_standalone = lambda: False
        lane = afc.lanes['extruder0']
        lane.set_tool_unloaded = mock.Mock()
        objects = {
            'AFC': afc,
            'AFC_extruder extruder0': extruder,
            'toolhead': mock.Mock(get_position=lambda: [250., 0., 0., 0.]),
            'gcode_move': types.SimpleNamespace(
                get_status=lambda: {'homing_origin': (0., 0., 2., 0.)})}
        self.board.printer.lookup_object.side_effect = (
            lambda name, default=None: objects.get(name, default))
        self.board.approach_x = 250.
        self.board.dock_predock_offset = 20.
        self.board.dock_approach_speed = 25.
        self.board.release_latch_wait_ms = 50
        self.board.departure_speed = 90.
        self.board._move = mock.Mock()
        self.board._run = mock.Mock()
        self.board._pause_ms = mock.Mock()
        self.board._verify = mock.Mock()
        self.board._button = mock.Mock(return_value=True)

        self.board._dock(GCmd(), 0, raise_z=False)

        lane.set_tool_unloaded.assert_not_called()

    def test_wheel_clog_resolves_numbered_and_legacy_t0_lanes(self):
        for alias in ('extruder0', 'extruder'):
            with self.subTest(alias=alias):
                afc = self._afc_tool_fixture(alias)
                self.board.printer.lookup_object.side_effect = (
                    lambda name, default=None: afc if name == 'AFC' else default)
                self.board.attached_tool_from_pins = lambda: 0

                self.board.cmd_wheel_runout(GCmd(TOOL=0))

                self.assertIn('T0 clog detected',
                              afc.error.AFC_error.call_args.args[0])

    def test_t0_wheel_with_empty_alias_sensor_defers_to_presence_runout(self):
        afc = self._afc_tool_fixture()
        afc.tools['extruder'].tool_start_state = False
        self.board.printer.lookup_object.side_effect = (
            lambda name, default=None: afc if name == 'AFC' else default)
        self.board.attached_tool_from_pins = lambda: 0

        self.board.cmd_wheel_runout(GCmd(TOOL=0))

        afc.error.AFC_error.assert_not_called()

    def _need_purge_fixture(self, alias='extruder0'):
        afc = self._afc_tool_fixture(alias)
        afc.save_vars = mock.Mock()
        for lane in afc.lanes.values():
            lane.need_purge = True
        self.board.printer.lookup_object.side_effect = (
            lambda name, default=None: afc if name == 'AFC' else default)
        self.board._run = mock.Mock()
        self.board._move = mock.Mock()
        return afc

    def test_clear_need_purge_clears_only_that_tool_and_saves(self):
        for alias in ('extruder0', 'extruder'):
            for tool in range(4):
                with self.subTest(alias=alias, tool=tool):
                    afc = self._need_purge_fixture(alias)
                    self.board.cmd_clear_need_purge(GCmd(T=tool))
                    name = (alias if tool == 0 else 'extruder%d' % tool)
                    self.assertEqual(
                        {lane.name: lane.need_purge
                         for lane in afc.lanes.values()},
                        {lane.name: lane.name != name
                         for lane in afc.lanes.values()})
                    afc.save_vars.assert_called_once_with()
                    # never moves or heats anything
                    self.board._run.assert_not_called()
                    self.board._move.assert_not_called()

    def test_status_reports_afc_need_purge_per_tool(self):
        # AFC_lane leaves need_purge out of its live status; print start
        # reads it from here instead.
        self.board.attached_tool_from_pins = lambda: None
        for alias in ('extruder0', 'extruder'):
            with self.subTest(alias=alias):
                afc = self._need_purge_fixture(alias)
                afc.lanes['extruder2'].need_purge = False
                self.board._afc = afc
                self.assertEqual(self.board.get_status()['need_purge'],
                                 [True, True, False, True])
        # no AFC: nothing is marked
        self.board._afc = None
        self.assertEqual(self.board.get_status()['need_purge'], [False] * 4)

    def test_clear_need_purge_skips_the_save_when_already_clear(self):
        afc = self._need_purge_fixture()
        afc.lanes['extruder2'].need_purge = False
        self.board.cmd_clear_need_purge(GCmd(T=2))
        afc.save_vars.assert_not_called()

    def test_clear_need_purge_without_afc_does_nothing(self):
        self.board.printer.lookup_object.side_effect = (
            lambda name, default=None: default)
        self.board._run = mock.Mock()
        self.board.cmd_clear_need_purge(GCmd(T=1))
        self.board._run.assert_not_called()

    def test_clear_need_purge_rejects_a_bad_tool(self):
        class RangeGCmd(GCmd):
            def get_int(self, name, default=None, minval=None, maxval=None):
                value = self.params.get(name, default)
                if value is None or not minval <= value <= maxval:
                    raise self.error('bad %s' % name)
                return value
        afc = self._need_purge_fixture()
        for params in ({'T': 4}, {'T': -1}, {}):
            with self.subTest(params=params), self.assertRaises(RuntimeError):
                self.board.cmd_clear_need_purge(RangeGCmd(**params))
        afc.save_vars.assert_not_called()

    def test_runout_switch_resolves_t0_alias_as_source_and_target(self):
        for alias in ('extruder0', 'extruder'):
            for source, target, heater in ((0, 1, 'extruder'),
                                           (1, 0, 'extruder1')):
                with self.subTest(alias=alias, source=source, target=target):
                    afc = self._afc_tool_fixture(alias)
                    source_name = alias if source == 0 else 'extruder1'
                    target_name = alias if target == 0 else 'extruder1'
                    afc.current = source_name
                    source_lane = afc.lanes[source_name]
                    source_lane._perform_creator5_infinite_runout = mock.Mock()
                    pause = types.SimpleNamespace(is_paused=True)
                    objects = {'AFC': afc, 'pause_resume': pause}
                    self.board.printer.lookup_object.side_effect = (
                        lambda name, default=None: objects.get(name, default))
                    self.board._run = mock.Mock()

                    self.board.cmd_runout_switch(
                        GCmd(TOOL=source, TO=target, TEMP=215.))

                    source_lane._perform_creator5_infinite_runout.assert_called_once_with(
                        afc.lanes[target_name], target_temp=215.)
                    self.assertFalse(pause.is_paused)
                    self.board._run.assert_called_once_with(
                        'SET_HEATER_TEMPERATURE HEATER=%s TARGET=0' % heater)

    def test_runout_switch_keeps_the_position_saved_by_the_runout_pause(self):
        # restore_pos only returns to the print if position_saved is still set.
        afc = self._afc_tool_fixture()
        afc.current = 'extruder1'
        afc.position_saved = True
        afc.error.reset_failure.side_effect = (
            lambda: setattr(afc, 'position_saved', False))
        seen = []
        afc.lanes['extruder1']._perform_creator5_infinite_runout = mock.Mock(
            side_effect=lambda *args, **kwargs: seen.append(afc.position_saved))
        objects = {'AFC': afc, 'pause_resume': types.SimpleNamespace(is_paused=True)}
        self.board.printer.lookup_object.side_effect = (
            lambda name, default=None: objects.get(name, default))
        self.board._run = mock.Mock()

        self.board.cmd_runout_switch(GCmd(TOOL=1, TO=0, TEMP=215.))

        self.assertEqual(seen, [True])

    def test_offset_reference_unselects_afc_owned_t0_alias(self):
        for alias in ('extruder0', 'extruder'):
            with self.subTest(alias=alias):
                afc = self._afc_tool_fixture(alias)
                self.board.printer.lookup_object.side_effect = (
                    lambda name, default=None: afc if name == 'AFC' else default)
                self.board._raise_z = mock.Mock()
                self.board._preflight = lambda command: ([], [], None)
                self.board._run = mock.Mock()

                self.board._dock_for_offset_reference(GCmd(), 0)

                self.board._run.assert_called_once_with('AFC_UNSELECT_TOOL')

    def _rotation_fixture(self, afc, legacy_sensor=None):
        objects = {
            'AFC': afc,
            'toolhead': types.SimpleNamespace(
                get_status=lambda eventtime: {'homed_axes': 'xyz'}),
            'heater_bed': types.SimpleNamespace(
                get_status=lambda eventtime: {'target': 60.}),
            'filament_switch_sensor extruder_tool_start': legacy_sensor}
        self.board.printer.lookup_object.side_effect = (
            lambda name, default=None: objects.get(name, default))
        self.board._preflight = lambda command: ([], [], 0)
        self.board._run = mock.Mock()
        self.board._move = mock.Mock()
        self.board._with_motion = lambda command, operation: operation()
        self.board.cmd_move_to_purge_bucket = mock.Mock()
        self.board.purge_z = 3.
        self.board.purge_speed = 2.

    def test_rotation_uses_mapped_afc_sensor_without_changing_physical_heater(self):
        for alias in ('extruder0', 'extruder', 'custom_t0'):
            with self.subTest(alias=alias):
                afc = self._afc_tool_fixture(alias)
                afc.tools['extruder'].fila_tool_start = types.SimpleNamespace(
                    get_status=lambda eventtime: {'filament_detected': True})
                legacy = types.SimpleNamespace(
                    get_status=lambda eventtime: {'filament_detected': False})
                self._rotation_fixture(afc, legacy)

                self.board._prepare_rotation(GCmd(), 0, 220.)

                self.board._run.assert_any_call(
                    'SET_HEATER_TEMPERATURE HEATER=extruder TARGET=220')
                self.board._run.assert_any_call(
                    'TEMPERATURE_WAIT SENSOR=extruder MINIMUM=218')
                self.board._run.assert_any_call(
                    'ACTIVATE_EXTRUDER EXTRUDER=extruder')
                self.assertTrue(any(call.args[0].startswith('G1 E')
                                    for call in self.board._run.call_args_list))

    def test_rotation_empty_afc_alias_sensor_cannot_fall_back_to_legacy_true(self):
        afc = self._afc_tool_fixture()
        afc.tools['extruder'].fila_tool_start = types.SimpleNamespace(
            get_status=lambda eventtime: {'filament_detected': False})
        legacy = types.SimpleNamespace(
            get_status=lambda eventtime: {'filament_detected': True})
        self._rotation_fixture(afc, legacy)

        with self.assertRaisesRegex(RuntimeError, 'No filament loaded in T0'):
            self.board._prepare_rotation(GCmd(), 0, 220.)

        self.board.cmd_move_to_purge_bucket.assert_not_called()
        self.assertFalse(any(call.args[0].startswith(
            ('SET_HEATER_TEMPERATURE', 'G1 E')) for call in
            self.board._run.call_args_list))

    def test_rotation_without_afc_retains_optional_legacy_presence_sensor(self):
        for present in (None, True, False):
            with self.subTest(present=present):
                sensor = None if present is None else types.SimpleNamespace(
                    get_status=lambda eventtime: {'filament_detected': present})
                self._rotation_fixture(None, sensor)
                if present is False:
                    with self.assertRaisesRegex(
                            RuntimeError, 'No filament loaded in T0'):
                        self.board._prepare_rotation(GCmd(), 0, 220.)
                    self.board.cmd_move_to_purge_bucket.assert_not_called()
                else:
                    self.board._prepare_rotation(GCmd(), 0, 220.)
                    self.assertTrue(any(
                        call.args[0].startswith('G1 E')
                        for call in self.board._run.call_args_list))

    def test_wheel_clog_pauses_even_with_infinite_spool_replacement(self):
        afc = mock.Mock(current='extruder1', in_toolchange=False,
                        error_state=False)
        afc.function.is_printing.return_value = True
        lane = mock.Mock(runout_lane='extruder3')
        lane.name = 'extruder1'
        lane.extruder_obj.creator5_tool_index = 1
        lane.extruder_obj.tool_start_state = True
        lane._is_normal_printing_state.return_value = True
        lane.extruder_obj.is_standalone.return_value = True
        afc.lanes = {'extruder1': lane}
        lane.extruder_obj.name = 'extruder1'
        afc.tools = {'extruder1': lane.extruder_obj}
        self.board.printer.lookup_object.return_value = afc
        self.board.attached_tool_from_pins = mock.Mock(return_value=1)

        self.board.cmd_wheel_runout(GCmd(TOOL=1))

        lane._perform_infinite_runout.assert_not_called()
        self.assertIn('clog detected',
                      afc.error.AFC_error.call_args.args[0])

    def test_wheel_runout_pauses_without_selected_replacement(self):
        afc = mock.Mock(current='extruder1', in_toolchange=False,
                        error_state=False)
        afc.function.is_printing.return_value = True
        lane = mock.Mock(runout_lane=None)
        lane.name = 'extruder1'
        lane.extruder_obj.creator5_tool_index = 1
        lane.extruder_obj.tool_start_state = True
        lane._is_normal_printing_state.return_value = True
        afc.lanes = {'extruder1': lane}
        lane.extruder_obj.name = 'extruder1'
        afc.tools = {'extruder1': lane.extruder_obj}
        self.board.printer.lookup_object.return_value = afc
        self.board.attached_tool_from_pins = mock.Mock(return_value=1)

        self.board.cmd_wheel_runout(GCmd(TOOL=1))

        afc.error.AFC_error.assert_called_once()
        lane._perform_infinite_runout.assert_not_called()

    def test_inactive_wheel_cannot_interrupt_current_tool(self):
        afc = mock.Mock(current='extruder1', in_toolchange=False,
                        error_state=False)
        afc.function.is_printing.return_value = True
        lane = mock.Mock(runout_lane='extruder3')
        lane.name = 'extruder2'
        afc.lanes = {'extruder2': lane}
        lane.extruder_obj.name = 'extruder2'
        afc.tools = {'extruder2': lane.extruder_obj}
        self.board.printer.lookup_object.return_value = afc
        self.board.attached_tool_from_pins = mock.Mock(return_value=1)

        self.board.cmd_wheel_runout(GCmd(TOOL=2))

        lane._perform_infinite_runout.assert_not_called()
        afc.error.AFC_error.assert_not_called()

    def test_wheel_failure_during_runout_switch_defers_to_empty_switch(self):
        afc = self._afc_tool_fixture()
        afc.current = None
        afc.tools['extruder'].tool_start_state = False
        self.board.printer.lookup_object.side_effect = (
            lambda name, default=None: afc if name == 'AFC' else default)
        self.board.attached_tool_from_pins = mock.Mock(return_value=0)

        self.board.cmd_wheel_runout(GCmd(TOOL=0))

        afc.error.AFC_error.assert_not_called()
        self.board.attached_tool_from_pins.assert_not_called()

    def test_wheel_failure_during_requested_pause_is_ignored(self):
        afc = self._afc_tool_fixture()
        pause = types.SimpleNamespace(pause_command_sent=True)
        self.board.printer.lookup_object.side_effect = (
            lambda name, default=None:
            afc if name == 'AFC' else pause if name == 'pause_resume' else default)
        self.board.attached_tool_from_pins = mock.Mock(return_value=0)

        self.board.cmd_wheel_runout(GCmd(TOOL=0))

        afc.error.AFC_error.assert_not_called()
        self.board.attached_tool_from_pins.assert_not_called()

    def test_wheel_failure_with_absent_filament_defers_to_afc_runout(self):
        afc = mock.Mock(current='extruder1', in_toolchange=False,
                        error_state=False)
        afc.function.is_printing.return_value = True
        lane = mock.Mock(runout_lane='extruder3')
        lane.name = 'extruder1'
        lane.extruder_obj.creator5_tool_index = 1
        lane.extruder_obj.tool_start_state = False
        lane.extruder_obj.debounce_button_start.physical_state = False
        lane._is_normal_printing_state.return_value = True
        afc.lanes = {'extruder1': lane}
        lane.extruder_obj.name = 'extruder1'
        afc.tools = {'extruder1': lane.extruder_obj}
        self.board.printer.lookup_object.return_value = afc
        self.board.attached_tool_from_pins = mock.Mock(return_value=1)

        self.board.cmd_wheel_runout(GCmd(TOOL=1))

        afc.error.AFC_error.assert_not_called()
        lane._perform_infinite_runout.assert_not_called()

    def test_clog_detection_off_ignores_wheel_failure(self):
        self.board.clog_switch.enabled = False
        self.board.printer.lookup_object = mock.Mock()

        self.board.cmd_wheel_runout(GCmd(TOOL=1))

        self.board.printer.lookup_object.assert_not_called()

    def test_clog_arms_only_selected_wheel_and_resets_threshold(self):
        sensors = [mock.Mock() for _ in range(4)]
        for sensor in sensors:
            sensor.runout_helper.sensor_enabled = True
        self.board.printer.lookup_object.side_effect = (
            lambda name: sensors[int(name[-1])])

        self.board._sync_clog_sensors(2)

        self.assertEqual([sensor.runout_helper.sensor_enabled
                          for sensor in sensors], [False, False, True, False])
        sensors[2]._update_filament_runout_pos.assert_called_once_with()
        self.assertTrue(sensors[2].runout_helper.filament_present)
        self.board.clog_switch.enabled = False
        self.board._sync_clog_sensors(2)
        self.assertFalse(any(sensor.runout_helper.sensor_enabled
                             for sensor in sensors))

    def test_clog_misc_switch_persists_and_resyncs_sensors(self):
        printer, gcode = mock.Mock(), mock.Mock()
        printer.lookup_object.return_value = mock.Mock(
            allVariables={'c5_clog_detection': 1})
        on_change = mock.Mock()
        switch = MODULE.Creator5MiscSwitch(
            printer, gcode, 'clog_detection', False, on_change)
        switch._handle_ready()
        self.assertTrue(switch.enabled)
        on_change.assert_called_once_with()
        switch.cmd_set(GCmd(ENABLE=0))
        self.assertFalse(switch.enabled)
        self.assertEqual(on_change.call_count, 2)
        gcode.run_script_from_command.assert_called_once_with(
            'SAVE_VARIABLE VARIABLE=c5_clog_detection VALUE=0')

    def test_reset_filament_sensor_does_not_emit_insert_event(self):
        sensor = filament_motion_sensor.EncoderSensor.__new__(
            filament_motion_sensor.EncoderSensor)
        sensor.extruder = mock.Mock()
        sensor._update_filament_runout_pos = mock.Mock()
        sensor.runout_helper = mock.Mock(filament_present=False)

        sensor.cmd_RESET_FILAMENT_SENSOR(GCmd())

        sensor._update_filament_runout_pos.assert_called_once_with()
        self.assertTrue(sensor.runout_helper.filament_present)
        sensor.runout_helper.note_filament_present.assert_not_called()

    def test_wheel_runout_pauses_if_mount_state_is_invalid(self):
        afc = mock.Mock(current='extruder1', in_toolchange=False,
                        error_state=False)
        afc.function.is_printing.return_value = True
        lane = mock.Mock(runout_lane='extruder3')
        lane.name = 'extruder1'
        lane.extruder_obj.creator5_tool_index = 1
        lane._is_normal_printing_state.return_value = True
        afc.lanes = {'extruder1': lane}
        lane.extruder_obj.name = 'extruder1'
        afc.tools = {'extruder1': lane.extruder_obj}
        self.board.printer.lookup_object.return_value = afc
        self.board.attached_tool_from_pins = mock.Mock(
            side_effect=RuntimeError('grab switch conflict'))

        self.board.cmd_wheel_runout(GCmd(TOOL=1))

        afc.error.AFC_error.assert_called_once()
        lane._perform_infinite_runout.assert_not_called()

    def test_flow_calibration_misc_switch_controls_live_state(self):
        printer, gcode = mock.Mock(), mock.Mock()
        switch = MODULE.Creator5FlowSwitch(printer, gcode, True)
        printer.add_object.assert_called_once_with(
            'output_pin flow_calibration', switch)
        self.assertEqual(switch.get_status(0.), {'value': 1.})
        switch.cmd_set(GCmd(VALUE=0))
        self.assertEqual(switch.get_status(0.), {'value': 0.})
        switch.cmd_set(GCmd(VALUE=.2))
        self.assertEqual(switch.get_status(0.), {'value': 1.})
        gcode.register_mux_command.assert_called_once_with(
            'SET_PIN', 'PIN', 'flow_calibration', switch.cmd_set)

    def test_purge_misc_switch_controls_live_state(self):
        printer, gcode = mock.Mock(), mock.Mock()
        switch = MODULE.Creator5MiscSwitch(printer, gcode, 'purge', True)
        printer.add_object.assert_called_once_with(
            'output_pin purge', switch)
        self.assertEqual(switch.get_status(0.), {'value': 1.})
        command = GCmd(VALUE=0)
        switch.cmd_set(command)
        self.assertEqual(switch.get_status(0.), {'value': 0.})
        self.assertEqual(command.message, 'Creator 5 purge disabled')
        self.assertEqual(gcode.register_mux_command.call_count, 1)

    def test_lower_bed_on_end_misc_switch_starts_disabled(self):
        printer, gcode = mock.Mock(), mock.Mock()
        switch = MODULE.Creator5MiscSwitch(
            printer, gcode, 'lower_bed_on_end', False)
        printer.add_object.assert_called_once_with(
            'output_pin lower_bed_on_end', switch)
        self.assertEqual(switch.get_status(0.), {'value': 0.})
        switch.cmd_set(GCmd(VALUE=1))
        self.assertEqual(switch.get_status(0.), {'value': 1.})

    def test_dock_on_cancel_misc_switch_starts_enabled(self):
        printer, gcode = mock.Mock(), mock.Mock()
        switch = MODULE.Creator5MiscSwitch(
            printer, gcode, 'dock_on_cancel', True)
        printer.add_object.assert_called_once_with(
            'output_pin dock_on_cancel', switch)
        self.assertEqual(switch.get_status(0.), {'value': 1.})
        switch.cmd_set(GCmd(VALUE=0))
        self.assertEqual(switch.get_status(0.), {'value': 0.})
        switch.cmd_set(GCmd(VALUE=1))
        self.assertEqual(switch.get_status(0.), {'value': 1.})

    def test_misc_switch_restores_and_saves_fluidd_changes(self):
        printer, gcode = mock.Mock(), mock.Mock()
        printer.lookup_object.return_value = mock.Mock(
            allVariables={'c5_purge': 0})
        switch = MODULE.Creator5MiscSwitch(printer, gcode, 'purge', True)
        switch._handle_ready()
        self.assertFalse(switch.enabled)
        switch.cmd_set(GCmd(VALUE=1))
        self.assertTrue(switch.enabled)
        gcode.run_script_from_command.assert_called_once_with(
            'SAVE_VARIABLE VARIABLE=c5_purge VALUE=1')
        switch.cmd_set(GCmd(VALUE=1))
        gcode.run_script_from_command.assert_called_once()

    def test_misc_switch_does_not_change_when_save_fails(self):
        printer, gcode = mock.Mock(), mock.Mock()
        printer.lookup_object.return_value = mock.Mock(allVariables={})
        gcode.run_script_from_command.side_effect = RuntimeError('disk full')
        switch = MODULE.Creator5MiscSwitch(
            printer, gcode, 'lower_bed_on_end', False)
        with self.assertRaisesRegex(RuntimeError, 'disk full'):
            switch.cmd_set(GCmd(VALUE=1))
        self.assertFalse(switch.enabled)

    def test_flow_macro_commands_use_persistent_switch(self):
        self.board.flow_switch = mock.Mock()
        self.board.cmd_flow_on(GCmd())
        self.board.cmd_flow_off(GCmd())
        self.assertEqual(
            self.board.flow_switch.set_enabled.call_args_list,
            [mock.call(True), mock.call(False)])

    def test_rotation_mapped_tool_without_start_sensor_remains_optional(self):
        afc = self._afc_tool_fixture()
        del afc.tools['extruder'].fila_tool_start
        self._rotation_fixture(afc)

        self.board._prepare_rotation(GCmd(), 0, 220.)

        self.assertTrue(any(call.args[0].startswith('G1 E')
                            for call in self.board._run.call_args_list))

    def test_lower_bed_uses_configured_machine_z(self):
        self.board.lower_bed_z = 256.
        toolhead = mock.Mock()
        toolhead.get_status.return_value = {
            'homed_axes': 'xyz', 'axis_maximum': mock.Mock(z=270.)}
        toolhead.get_position.return_value = [10., 20., 100., 0.]
        self.board.printer.lookup_object.return_value = toolhead
        self.board._move = mock.Mock()

        self.board.cmd_lower_bed(GCmd())

        self.board._move.assert_called_once_with(z=256., feed=600.)

    def test_lower_bed_requires_homed_z_and_skips_at_max(self):
        toolhead = mock.Mock()
        toolhead.get_status.return_value = {
            'homed_axes': 'xy', 'axis_maximum': mock.Mock(z=270.)}
        toolhead.get_position.return_value = [10., 20., 100., 0.]
        self.board.printer.lookup_object.return_value = toolhead
        self.board._move = mock.Mock()

        with self.assertRaisesRegex(RuntimeError, 'Home Z'):
            self.board.cmd_lower_bed(GCmd())
        self.board._move.assert_not_called()

        toolhead.get_status.return_value['homed_axes'] = 'xyz'
        toolhead.get_position.return_value = [10., 20., 256., 0.]
        self.board.cmd_lower_bed(GCmd())
        self.board._move.assert_not_called()

    def _park_fixture(self, position):
        self.board.park_x, self.board.park_y = 5., 250.
        self.board.approach_x = 250.
        toolhead = mock.Mock()
        toolhead.get_status.return_value = {
            'axis_minimum': mock.Mock(x=-2., y=-5.),
            'axis_maximum': mock.Mock(x=310., y=260.)}
        toolhead.get_position.return_value = position
        self.board.printer.lookup_object.return_value = toolhead
        self.board._preflight = mock.Mock(return_value=([], [], None))
        self.board._with_motion = lambda command, operation: operation()
        self.board._move = mock.Mock()

    def test_park_clears_the_docks_in_x_before_moving_in_y(self):
        # Where the print-end dock leaves the carriage: pre_dock_x, by a lane.
        self._park_fixture([286., 107.1, 20., 0.])

        self.board.cmd_park_carriage(GCmd())

        self.board._preflight.assert_called_once_with(mock.ANY, axes='xy')
        self.assertEqual(self.board._move.call_args_list, [
            mock.call(x=250., feed=36000.),
            mock.call(x=5., y=250., feed=36000.)])

    def test_park_goes_straight_there_from_inboard_of_the_docks(self):
        self._park_fixture([120., 80., 20., 0.])

        self.board.cmd_park_carriage(GCmd())

        self.board._move.assert_called_once_with(x=5., y=250., feed=36000.)

    def test_park_refuses_a_spot_outside_the_axis_limits(self):
        self._park_fixture([120., 80., 20., 0.])
        self.board.park_y = 300.

        with self.assertRaisesRegex(RuntimeError, 'outside the axis limits'):
            self.board.cmd_park_carriage(GCmd())
        self.board._move.assert_not_called()

    def test_park_does_not_move_when_preflight_refuses(self):
        self._park_fixture([286., 107.1, 20., 0.])
        self.board._preflight.side_effect = RuntimeError(
            'Home XY before Creator 5 motion')

        with self.assertRaisesRegex(RuntimeError, 'Home XY'):
            self.board.cmd_park_carriage(GCmd())
        self.board._move.assert_not_called()

    def test_park_carriage_on_end_misc_switch_starts_disabled(self):
        printer, gcode = mock.Mock(), mock.Mock()
        switch = MODULE.Creator5MiscSwitch(
            printer, gcode, 'park_carriage_on_end', False)
        printer.add_object.assert_called_once_with(
            'output_pin park_carriage_on_end', switch)
        self.assertEqual(switch.get_status(0.), {'value': 0.})

    def test_open_door_blocks_only_with_chamber_heater_active(self):
        heater = mock.Mock()
        heaters = mock.Mock()
        heaters.lookup_heater.return_value = heater
        self.board.printer.lookup_object.return_value = heaters
        self.board.door_buttons = ['topDoor', 'frontDoor']
        # PRESSED means closed; topDoor reads not-pressed here, i.e. open.
        self.board._button = lambda name, gcmd: name != 'topDoor'
        heater.get_status.return_value = {'target': 0., 'power': 0.}
        self.board._check_chamber_doors(GCmd(), 'Door %s is open')
        heater.get_status.return_value = {'target': 40., 'power': 0.}
        with self.assertRaisesRegex(RuntimeError, 'Door topDoor is open'):
            self.board._check_chamber_doors(GCmd(), 'Door %s is open')
        heater.get_status.return_value = {'target': 0., 'power': 0.5}
        with self.assertRaisesRegex(RuntimeError, 'Door topDoor is open'):
            self.board._check_chamber_doors(GCmd(), 'Door %s is open')

    def _holder_measure_setup(self, x_trigger, y_trigger):
        self.board.max_mount_correction = 2.
        self.board.pullback_slow_distance = 20.
        self.board.pullback_speed = 80.
        self.board.pickup_latch_wait_ms = 0
        self.board.sensor_settle_ms = 0
        self.board.docks[1] = [298., 100.]
        self.board._run = mock.Mock()
        self.board._move = mock.Mock()
        self.board._pause_ms = mock.Mock()
        self.board._button = lambda name, gcmd: name == 'grab1'
        x_home, y_home = mock.Mock(), mock.Mock()
        x_home.measure_axis.return_value = x_trigger
        y_home.measure_axis.return_value = y_trigger
        self.board.printer.lookup_object.side_effect = (
            lambda name, *default: {'hd_home X': x_home,
                                    'hd_home Y': y_home}[name])
        return x_home, y_home

    def test_toolchange_counter_persists_per_tool_and_total(self):
        self.board._count_toolchange(2)
        self.board._count_toolchange(2)
        self.board._count_toolchange(0)
        self.board.toolchange_count_writer.flush()
        with open(self.board.toolchange_count_path) as source:
            self.assertEqual(source.read(),
                             'Total: 3\nT0: 1\nT1: 0\nT2: 2\nT3: 0\n')
        self.assertEqual(self.board._load_toolchange_counts(), [1, 0, 2, 0])

    def test_unknown_chamber_heater_state_does_not_bypass_open_doors(self):
        self.board.door_buttons = ['topDoor']
        heaters = mock.Mock()
        heaters.lookup_heater.side_effect = Exception('lookup failed')
        self.board.printer.lookup_object.side_effect = (
            lambda name, *default: heaters if name == 'heaters'
            else mock.Mock())
        with self.assertRaisesRegex(RuntimeError,
                                    'Cannot verify chamber heater state'):
            self.board._check_chamber_doors(GCmd(), 'Door %s is open')

    def test_open_door_allowed_without_a_chamber_heater(self):
        self.board.door_buttons = ['topDoor']
        self.board._button = lambda name, gcmd: False
        self.board.printer.lookup_object.side_effect = (
            lambda name, *default: default[0] if default else mock.Mock())
        self.board._check_chamber_doors(GCmd(), 'Door %s is open')

    def test_attached_tool_and_status_use_only_dock_grab_pins(self):
        states = {'dock0': 'PRESSED', 'dock1': 'PRESSED',
                  'dock2': 'RELEASED', 'dock3': 'PRESSED',
                  'grab0': 'RELEASED', 'grab1': 'RELEASED',
                  'grab2': 'PRESSED', 'grab3': 'RELEASED'}
        self.board.dock_buttons = ['dock%d' % i for i in range(4)]
        self.board.grab_buttons = ['grab%d' % i for i in range(4)]
        self.board.printer.command_error = RuntimeError
        self.board.printer.lookup_object.side_effect = lambda name, default=None: (
            mock.Mock(get_status=lambda: {'state': states[name.split()[-1]]})
            if name.startswith('gcode_button ') else default)
        self.board.active = 1  # Cached state must not override the pins.
        self.assertEqual(self.board.attached_tool_from_pins(), 2)
        self.assertEqual(self.board.get_status()['active_tool'], 2)
        states['grab0'] = 'PRESSED'
        with self.assertRaisesRegex(RuntimeError, 'Conflicting dock/grab'):
            self.board.attached_tool_from_pins()
        self.assertIsNone(self.board.get_status()['active_tool'])
        self.assertIn('Conflicting dock/grab',
                      self.board.get_status()['sensor_error'])

    def test_ui_status_polling_is_bounded_but_safety_reads_live_pins(self):
        states = {'dock0': 'RELEASED', 'dock1': 'PRESSED',
                  'dock2': 'PRESSED', 'dock3': 'PRESSED',
                  'grab0': 'PRESSED', 'grab1': 'RELEASED',
                  'grab2': 'RELEASED', 'grab3': 'RELEASED'}
        self.board.dock_buttons = ['dock%d' % i for i in range(4)]
        self.board.grab_buttons = ['grab%d' % i for i in range(4)]
        self.board.printer.command_error = RuntimeError
        self.board.printer.lookup_object.side_effect = (
            lambda name, default=None: mock.Mock(
                get_status=lambda: {'state': states[name.split()[-1]]})
            if name.startswith('gcode_button ') else default)
        self.assertEqual(self.board.get_status(1.)['active_tool'], 0)
        self.assertEqual(self.board.printer.lookup_object.call_count, 8)
        states['grab0'] = 'RELEASED'
        self.assertEqual(self.board.get_status(1.1)['active_tool'], 0)
        self.assertEqual(self.board.printer.lookup_object.call_count, 8)
        with self.assertRaisesRegex(RuntimeError, 'Missing dock'):
            self.board.attached_tool_from_pins()
        self.assertIsNone(self.board.get_status(2.1)['active_tool'])
        self.assertEqual(self.board.printer.lookup_object.call_count, 8)

    def _dock_board(self, seated, at_mount):
        board = self.board
        board.approach_x = 250.
        board.clear_travel_speed = 600.
        board.dock_approach_speed = 25.
        board.dock_predock_offset = 20.
        board.departure_speed = 90.
        board.release_latch_wait_ms = 50
        board.toolchange_sensor_settle_ms = 20
        board.dock_buttons = ['d0', 'd1', 'd2', 'd3']
        board.grab_buttons = ['g0', 'g1', 'g2', 'g3']
        board._move = mock.Mock()
        board._run = mock.Mock()
        board._pause_ms = mock.Mock()
        board._verify = mock.Mock()
        board._travel_to_lane = mock.Mock()
        if callable(seated):
            board._button = seated
        else:
            board._button = lambda name, gcmd: {'d0': seated, 'g0': at_mount}.get(name, False)
        board.z_adjustments = [0.] * 4
        board.printer.lookup_object.return_value.get_status.return_value = {
            'homing_origin': (0., 0., 2., 0.)}
        return board

    def test_dock_releases_only_when_seated_at_mount(self):
        board = self._dock_board(seated=True, at_mount=True)
        gcmd = GCmd()
        board._dock(gcmd, 0, raise_z=False)
        board._run.assert_any_call('MOTOR_RELEASE')
        board._verify.assert_called_once_with(mock.ANY, None, parked=0)
        # A dock that passes on the first read logs nothing.
        self.assertEqual(gcmd.messages, [])

    def test_dock_keeps_head_locked_when_not_seated(self):
        for seated, at_mount in ((False, True), (True, False), (False, False)):
            with self.subTest(seated=seated, at_mount=at_mount):
                board = self._dock_board(seated, at_mount)
                with self.assertRaisesRegex(RuntimeError, 'not seated in its dock'):
                    board._dock(GCmd(), 0, raise_z=False)
                commands = [c.args[0] for c in board._run.call_args_list]
                self.assertNotIn('MOTOR_RELEASE', commands)
                self.assertIn('TURN_OFF_HEATERS', commands)
                board._verify.assert_not_called()

    def test_dock_error_names_the_open_sensor(self):
        board = self._dock_board(seated=True, at_mount=False)
        with self.assertRaisesRegex(
                RuntimeError, r'dock sensor closed, mount sensor open at '
                r'X=298\.000 Y=50\.000 after 3 approaches'):
            board._dock(GCmd(), 0, raise_z=False)

    def test_dock_waits_for_a_head_that_seats_late(self):
        reads = {'d0': 0}

        def button(name, gcmd):
            if name == 'd0':
                reads['d0'] += 1
                return reads['d0'] > 5
            return name == 'g0'
        board = self._dock_board(button, None)
        gcmd = GCmd()
        board._dock(gcmd, 0, raise_z=False)
        board._run.assert_any_call('MOTOR_RELEASE')
        self.assertEqual(gcmd.messages,
                         ['T0 dock seated after 250 ms (approach 1 of 3)'])
        # One approach: no back-off and re-approach was needed.
        self.assertEqual(
            [c for c in board._move.call_args_list if c.kwargs.get('x') == 298.],
            [mock.call(x=298., feed=1500.)])

    def test_dock_backs_out_and_reapproaches_before_releasing(self):
        moves = []

        def button(name, gcmd):
            # Seats only once the head has been backed out and pushed in again.
            if name == 'd0':
                return moves.count(298.) >= 2
            return name == 'g0'
        board = self._dock_board(button, None)
        board._move.side_effect = lambda x=None, **kw: moves.append(x)
        gcmd = GCmd()
        board._dock(gcmd, 0, raise_z=False)
        board._run.assert_any_call('MOTOR_RELEASE')
        self.assertEqual(gcmd.messages, [
            'T0 not seated after approach 1 of 3 (dock sensor open, mount '
            'sensor closed); backing out to retry',
            'T0 dock seated after 0 ms (approach 2 of 3)'])
        # Pre-dock, slow in to the dock, then back out 10 mm and push in
        # again before the release and the departure to approach_x.
        self.assertEqual(moves, [278., 298., 288., 298., 250.])

    def test_dock_retries_slower_and_gives_up_after_configured_retries(self):
        board = self._dock_board(seated=False, at_mount=True)
        board.dock_seat_retries = 1
        with self.assertRaisesRegex(RuntimeError, 'after 2 approaches'):
            board._dock(GCmd(), 0, raise_z=False)
        # The retry backs out and goes back in at dock_retry_speed.
        self.assertEqual(board._move.call_args_list[-3:], [
            mock.call(x=298., feed=1500.),
            mock.call(x=288., feed=2400.),
            mock.call(x=298., feed=2400.)])

    def test_pickup_speeds_come_from_config(self):
        board = self.board
        board.approach_x = 250.
        board.pre_dock_x = 280.
        board.pullback = 20.
        board.clear_travel_speed = 600.
        board.pickup_predock_speed = 45.
        board.pickup_latch_speed = 25.
        board.pullback_speed = 70.
        board.departure_speed = 90.
        board.pickup_departure_speed = 90.
        board.pickup_latch_wait_ms = 1800
        board.grab_buttons = ['grab0']
        board._button = mock.Mock(return_value=True)
        board._raise_z = mock.Mock()
        board._move = mock.Mock()
        board._run = mock.Mock()
        board._pause_ms = mock.Mock()
        board._verify = mock.Mock()
        board._apply_offsets = mock.Mock()

        board._pickup(GCmd(), 0)

        self.assertEqual(board._move.call_args_list, [
            mock.call(x=250., feed=36000.),
            mock.call(y=50., feed=36000.),
            mock.call(x=280., feed=2700.),
            mock.call(x=298., feed=1500.),
            mock.call(x=278., feed=4200.),
            mock.call(x=250., feed=5400.),
        ])
        board._pause_ms.assert_any_call(1800)

    def test_pickup_uses_fast_travel_only_after_latch_clearance(self):
        board = self.board
        board.approach_x, board.pre_dock_x = 250., 280.
        board.pullback, board.pullback_slow_distance = 60., 20.
        board.clear_travel_speed = 600.
        board.pickup_predock_speed = board.pickup_latch_speed = 60.
        board.pullback_speed = 80.
        board.pickup_departure_speed = 600.
        board.pickup_latch_wait_ms = 0
        board.grab_buttons = ['grab0']
        board._button = mock.Mock(return_value=True)
        board._raise_z = mock.Mock()
        board._move = mock.Mock()
        board._run = mock.Mock()
        board._pause_ms = mock.Mock()
        board._verify = mock.Mock()
        board._apply_offsets = mock.Mock()
        activation_move_counts = []
        board._run.side_effect = lambda command: (
            activation_move_counts.append(board._move.call_count)
            if command.startswith('ACTIVATE_EXTRUDER') else None)
        board._pickup(GCmd(), 0)
        self.assertEqual(board._move.call_args_list[-2:], [
            mock.call(x=278., feed=4800.),
            mock.call(x=238., feed=36000.)])
        # Activation follows the pullback; it ends inboard of approach_x
        # (238 < 250), so no departure move follows.
        self.assertEqual(activation_move_counts, [6])
        self.assertEqual(board._move.call_count, 6)
        board._apply_offsets.assert_called_once_with(0)
        self.assertEqual(board._run.call_args_list[-1],
                         mock.call('ACTIVATE_EXTRUDER EXTRUDER=extruder'))

    def _grab_board(self, readings):
        # Real _verify over scripted (dock, grab) switch readings, one per
        # verification; picking up T1.
        board = self.board
        board.approach_x, board.pre_dock_x = 250., 280.
        board.pullback, board.pullback_slow_distance = 60., 20.
        board.pickup_predock_speed = board.pickup_latch_speed = 60.
        board.pullback_speed = 80.
        board.pickup_latch_wait_ms = board.release_latch_wait_ms = 0
        board._button = mock.Mock(return_value=True)
        board._raise_z = mock.Mock()
        board._travel_to_lane = mock.Mock()
        board._move = mock.Mock()
        board._pause_ms = mock.Mock()
        board._apply_offsets = mock.Mock()
        board._apply_print_z = mock.Mock()
        board.active = None
        states = []
        for dock, grab in readings:
            attached = [i for i in range(4) if grab[i] and not dock[i]]
            states.append((dock, grab, attached[0] if attached else None))
        board._sensor_state = mock.Mock(side_effect=states)
        commands = []
        board._run = commands.append
        return board, commands

    ALL_DOCKED = ([True] * 4, [False] * 4)
    T1_ATTACHED = ([True, False, True, True], [False, True, False, False])

    def test_pickup_grabs_again_when_head_stays_in_dock(self):
        board, commands = self._grab_board([self.ALL_DOCKED, self.T1_ATTACHED])
        gcmd = GCmd()
        board._pickup(gcmd, 1)
        latch = [c for c in commands if c.startswith(('MOTOR_', 'ACTIVATE_'))]
        self.assertEqual(latch, [
            'MOTOR_GRAB', 'MOTOR_GRAB2', 'MOTOR_RELEASE',
            'MOTOR_GRAB', 'MOTOR_GRAB2', 'ACTIVATE_EXTRUDER EXTRUDER=extruder1'])
        self.assertNotIn('TURN_OFF_HEATERS', commands)
        self.assertEqual(board.active, 1)
        self.assertEqual(gcmd.messages, [
            'T1 stayed in its dock after grab 1 of 3; releasing the lock to '
            'grab again'])
        # Every grab goes back in to the mount before it locks.
        approach = [mock.call(x=280., feed=3600.), mock.call(x=298., feed=3600.),
                    mock.call(x=278., feed=4800.), mock.call(x=238., feed=36000.)]
        self.assertEqual(board._move.call_args_list, approach * 2)

    def test_pickup_fails_closed_after_every_grab_misses(self):
        board, commands = self._grab_board([self.ALL_DOCKED] * 3)
        with self.assertRaisesRegex(
                RuntimeError, 'T1 stayed in its dock after 3 grabs; heaters disabled'):
            board._pickup(GCmd(), 1)
        self.assertEqual(commands.count('MOTOR_GRAB'), 3)
        self.assertEqual(commands.count('MOTOR_RELEASE'), 2)
        self.assertIn('TURN_OFF_HEATERS', commands)
        self.assertFalse(any(c.startswith('ACTIVATE_EXTRUDER') for c in commands))

    def test_pickup_never_retries_when_another_head_reads_attached(self):
        # Only "every head docked" is safe to grab again; T2 on the carriage
        # while picking T1 is not.
        wrong = ([True, True, False, True], [False, False, True, False])
        board, commands = self._grab_board([wrong])
        with self.assertRaisesRegex(RuntimeError, 'Tool sensor verification failed'):
            board._pickup(GCmd(), 1)
        self.assertEqual(commands.count('MOTOR_GRAB'), 1)
        self.assertNotIn('MOTOR_RELEASE', commands)
        self.assertIn('TURN_OFF_HEATERS', commands)

    def test_pickup_never_retries_when_target_is_neither_docked_nor_attached(self):
        # A head out of its holder and not on the carriage may be loose or
        # dropped: fail closed, never open the lock and go back in.
        loose = ([True, False, True, True], [False] * 4)
        board, commands = self._grab_board([loose])
        with self.assertRaisesRegex(RuntimeError, 'Missing dock confirmation for T1'):
            board._pickup(GCmd(), 1)
        self.assertEqual(commands.count('MOTOR_GRAB'), 1)
        self.assertNotIn('MOTOR_RELEASE', commands)
        self.assertIn('TURN_OFF_HEATERS', commands)

    def _mount_board(self, mount_reads):
        # Picking up T1; records settle pauses and mount switch reads in order.
        board, commands = self._grab_board([self.T1_ATTACHED])
        board.toolchange_sensor_settle_ms = 50
        events = []
        reads = iter(mount_reads)
        board._pause_ms = lambda ms: events.append(('pause', ms))
        def read(name, gcmd):
            value = next(reads)
            events.append((name, value))
            return value
        board._button = read
        return board, commands, events

    def test_pickup_locks_only_after_mount_settles_and_closes(self):
        board, commands, events = self._mount_board([False, False, True])
        gcmd = GCmd()
        board._pickup(gcmd, 1)
        self.assertEqual(events[:6], [
            ('pause', 50), ('grab1', False), ('pause', 50), ('grab1', False),
            ('pause', 50), ('grab1', True)])
        self.assertIn('MOTOR_GRAB', commands)
        self.assertEqual(board.active, 1)
        self.assertEqual(gcmd.messages, ['T1 mount sensor closed after 100 ms'])

    def test_pickup_never_locks_when_mount_sensor_stays_open(self):
        board, commands, events = self._mount_board([False] * 3)
        board.pickup_mount_timeout_ms = 100
        with self.assertRaisesRegex(RuntimeError, 'T1 grab sensor did not engage'):
            board._pickup(GCmd(), 1)
        self.assertEqual([e for e in events if e[0] == 'grab1'],
                         [('grab1', False)] * 3)
        self.assertNotIn('MOTOR_GRAB', commands)

    def test_xy_only_tool_motion_uses_safe_home_hop(self):
        board = self.board
        board.safe_z = 10.
        board._preflight = mock.Mock(return_value=([True] * 4, [], None))
        board._run = mock.Mock()
        toolhead = mock.Mock()
        toolhead.get_status.return_value = {'homed_axes': 'xy'}
        safe_home = mock.Mock(z_hop=10.)
        board.printer.lookup_object.side_effect = lambda name, default=None: {
            'toolhead': toolhead, 'safe_z_home': safe_home}.get(name, default)
        self.assertEqual(board._prepare_tool_motion(GCmd()),
                         ([True] * 4, None, False))
        board._run.assert_called_once_with('G28 X Y')
        self.assertEqual(board._preflight.call_count, 2)

    def test_pickup_without_z_home_does_not_command_absolute_z(self):
        board = self.board
        board.approach_x = 250.
        board.pre_dock_x = 280.
        board.pullback = 20.
        board.clear_travel_speed = 600.
        board.pickup_predock_speed = 40.
        board.pickup_latch_speed = 20.
        board.pullback_speed = 80.
        board.departure_speed = 80.
        board.pickup_latch_wait_ms = 0
        board.grab_buttons = ['grab0']
        board._button = mock.Mock(return_value=True)
        board._raise_z = mock.Mock()
        board._move = mock.Mock()
        board._run = mock.Mock()
        board._pause_ms = mock.Mock()
        board._verify = mock.Mock()
        board._apply_offsets = mock.Mock()
        board._pickup(GCmd(), 0, raise_z=False)
        board._raise_z.assert_not_called()
        self.assertTrue(all('z' not in call.kwargs for call in
                            board._move.call_args_list))

    def test_xy_only_tool_motion_requires_clearance_hop(self):
        board = self.board
        board.safe_z = 10.
        board._preflight = mock.Mock(return_value=([True] * 4, [], None))
        board._run = mock.Mock()
        toolhead = mock.Mock()
        toolhead.get_status.return_value = {'homed_axes': 'xy'}
        safe_home = mock.Mock(z_hop=5.)
        board.printer.lookup_object.side_effect = lambda name, default=None: {
            'toolhead': toolhead, 'safe_z_home': safe_home}.get(name, default)
        with self.assertRaisesRegex(RuntimeError, 'z_hop of at least'):
            board._prepare_tool_motion(GCmd())
        board._run.assert_not_called()

    def test_load_and_save_stock_schema(self):
        self.board._load_extruder_json()
        self.assertEqual(self.board.measurements[0][0], 16.25)
        self.assertEqual(self.board.station_z, -1.5)
        self.board.measurements[1][2] = 1.23
        self.board.cmd_save_offsets_json(GCmd())
        data, comment = self.board._read_stock_json(self.path)
        self.assertEqual(data['t1_offset_z'], 1.23)
        self.assertEqual(data['now_extruder'], -1)
        self.assertEqual(comment, '/* stock comment */')
        backups = list(Path(self.temp.name).glob('extruder.json.bak-*'))
        self.assertEqual(len(backups), 1)

    def test_applies_relative_xy_and_positive_absolute_nozzle_z(self):
        self.board.measurements[0] = [16.25, 214., 1.3]
        self.board.measurements[1] = [15.95, 213.5, 1.2]
        self.board.z_adjustments = [0., 0.04, 0., 0.]
        commands = []
        self.board._run = commands.append
        self.board._apply_offsets(1)
        self.assertEqual(commands, [
            'SET_GCODE_OFFSET X=-0.3000 Y=-0.5000 Z=2.2400 MOVE=0'])

    def test_attached_nozzle_rejects_zero_offset(self):
        self.board._sensor_state = lambda command: ([False] * 4, [], 0)
        self.board._validate_sensor_state = mock.Mock()
        with self.assertRaisesRegex(RuntimeError,
                                    'Refusing nozzle Z offset 0.0000'):
            self.board.validate_nozzle_z_offset(GCmd(), 0.)
        self.board.validate_nozzle_z_offset(GCmd(), 2.86)
        self.board._sensor_state = lambda command: ([True] * 4, [], None)
        self.board.validate_nozzle_z_offset(GCmd(), 0.)

    def test_missing_touchscreen_zoffset_clears_stale_values(self):
        self.board.zoffset_json_path = os.path.join(
            self.temp.name, 'missing-zoffset.json')
        self.board.z_adjustments = [0., 0.2, 0., 0.]
        self.board._load_zoffset_json()
        self.assertEqual(self.board.z_adjustments, [0.] * 4)

    def test_save_touchscreen_offset_subtracts_levelboard_baseline(self):
        zpath = os.path.join(self.temp.name, 'zoffset.json')
        with open(zpath, 'w') as target:
            target.write('{"z_offset_t2": 0.01}\n/* stock comment */\n')
        self.board.zoffset_json_path = zpath
        self.board.z_adjustments = [0.] * 4
        self.board.measurements[0][2] = 1.3
        self.board.measurements[1][2] = 1.2
        self.board._sensor_state = lambda command: ([True] * 4, [], 1)
        self.board._validate_sensor_state = lambda *args: None
        self.board.printer.lookup_object.return_value.get_status.return_value = {
            'homing_origin': (0., 0., 2.45, 0.)}
        self.board.cmd_save_touchscreen_z_offset(GCmd())
        data, suffix = self._saved(zpath)
        self.assertAlmostEqual(data['z_offset_t2'], 0.25)
        self.assertEqual(suffix, '/* stock comment */')
        self.assertAlmostEqual(self.board.z_adjustments[1], 0.25)
        self.assertEqual(len(list(Path(self.temp.name).glob(
            'zoffset.json.bak-*'))), 1)

    def test_factory_nozzle_z_from_tool_station_and_touchscreen(self):
        zpath = os.path.join(self.temp.name, 'zoffset.json')
        with open(zpath, 'w') as target:
            target.write('{"z_offset_t2": 0.05}\n/* stock comment */\n')
        with open(self.path, 'w') as target:
            target.write('{"t1_offset_z": 1.3, '
                         '"z_station_pos": -1.5}\n')
        self.board.zoffset_json_path = zpath
        self.board.z_adjustments = [0.] * 4
        self.board._preflight = lambda command: ([True] * 4, [], 1)
        self.board._run = mock.Mock()
        self.board.cmd_auto_nozzle_z(GCmd(T=1))
        self.board._run.assert_called_once_with(
            'SET_GCODE_OFFSET Z=2.8500 MOVE=1 MOVE_SPEED=100')
        self.assertAlmostEqual(self.board.print_z_baseline[1], 2.8)

    def _saved(self, zpath):
        """zoffset.json once the background writer has written it."""
        self.board._zoffset_file_writer().flush()
        return self.board._read_stock_json(zpath)

    def _babystep_fixture(self, origin_after):
        zpath = os.path.join(self.temp.name, 'zoffset.json')
        with open(zpath, 'w') as target:
            target.write('{"z_offset_t2": 0.05}\n/* stock comment */\n')
        with open(self.path, 'w') as target:
            target.write('{"t1_offset_z": 1.3, "z_station_pos": -1.5}\n')
        self.board.zoffset_json_path = zpath
        self.board.z_adjustments = [0.] * 4
        self.board.persist_babystep = True
        self.board._preflight = lambda command: ([True] * 4, [], 1)
        self.board._sensor_state = lambda command: ([True] * 4, [], 1)
        self.board._run = mock.Mock()
        self.board.cmd_auto_nozzle_z(GCmd(T=1))     # sets Z 2.85
        self.board.printer.lookup_object.return_value.get_status.return_value = {
            'homing_origin': (0., 0., origin_after, 0.)}
        return zpath

    def test_babystep_is_kept_for_later_prints(self):
        zpath = self._babystep_fixture(2.80)          # baby stepped -0.05
        self.board.cmd_save_babystep(GCmd())
        data, suffix = self._saved(zpath)
        self.assertAlmostEqual(data['z_offset_t2'], 0.0)
        self.assertAlmostEqual(self.board.z_adjustments[1], 0.0)
        self.assertEqual(suffix, '/* stock comment */')
        # Saved once: the same offset again is no new baby stepping
        self.board.cmd_save_babystep(GCmd())
        self.assertEqual(len(list(Path(self.temp.name).glob(
            'zoffset.json.bak-*'))), 1)

    def test_babystep_is_saved_as_it_happens(self):
        zpath = self._babystep_fixture(2.83)          # baby stepped -0.02
        self.board.busy = False
        self.board.attached_tool_from_pins = lambda: 1
        self.board.prev_set_gcode_offset = mock.Mock()
        gcmd = GCmd(Z_ADJUST=-0.02)
        self.board.cmd_set_gcode_offset(gcmd)
        self.board.prev_set_gcode_offset.assert_called_once_with(gcmd)
        data, _ = self._saved(zpath)
        self.assertAlmostEqual(data['z_offset_t2'], 0.03)
        self.assertEqual(list(Path(self.temp.name).glob(
            'zoffset.json.bak-*')), [])
        # A plain Z offset is not baby stepping
        self.board.printer.lookup_object.return_value.get_status.return_value = {
            'homing_origin': (0., 0., 2.9, 0.)}
        self.board.cmd_set_gcode_offset(GCmd(Z=2.9))
        data, _ = self._saved(zpath)
        self.assertAlmostEqual(data['z_offset_t2'], 0.03)

    def test_babystep_saved_after_a_restart_with_the_tool_on(self):
        # After a restart this module hasn't set the offset (_applied_z is
        # None); the Z_ADJUST step is still added to zoffset.json
        zpath = self._babystep_fixture(2.83)
        self.board._applied_z = None
        self.board.busy = False
        self.board.attached_tool_from_pins = lambda: 1
        self.board.prev_set_gcode_offset = mock.Mock()
        self.board.cmd_set_gcode_offset(GCmd(Z_ADJUST=-0.02))
        data, _ = self._saved(zpath)
        self.assertAlmostEqual(data['z_offset_t2'], 0.03)

    def test_babystep_is_not_counted_again_at_dock_or_save(self):
        zpath = self._babystep_fixture(2.83)
        self.board.busy = False
        self.board.attached_tool_from_pins = lambda: 1
        self.board.prev_set_gcode_offset = mock.Mock()
        self.board.cmd_set_gcode_offset(GCmd(Z_ADJUST=-0.02))
        self.board.cmd_save_babystep(GCmd())
        data, _ = self._saved(zpath)
        self.assertAlmostEqual(data['z_offset_t2'], 0.03)

    def test_babystep_keeps_a_value_written_by_something_else(self):
        zpath = self._babystep_fixture(2.83)
        self.board.busy = False
        self.board.attached_tool_from_pins = lambda: 1
        self.board.prev_set_gcode_offset = mock.Mock()
        # the touchscreen (or a hand edit) set T1 to 0.10 meanwhile
        with open(zpath, 'w') as target:
            target.write('{"z_offset_t2": 0.10}\n/* stock comment */\n')
        self.board.cmd_set_gcode_offset(GCmd(Z_ADJUST=-0.02))
        data, _ = self._saved(zpath)
        self.assertAlmostEqual(data['z_offset_t2'], 0.08)

    def test_pickup_applies_what_zoffset_json_says_now(self):
        zpath = self._babystep_fixture(2.85)
        self.board.measurements[1] = [0., 0., 1.3]
        self.board.station_z = -1.5
        with open(zpath, 'w') as target:
            target.write('{"z_offset_t2": 0.20}\n')
        self.board._run.reset_mock()
        self.board._apply_offsets(1)
        cmd = self.board._run.call_args[0][0]
        self.assertTrue(cmd.endswith('Z=3.0000 MOVE=0'), cmd)

    def test_unreadable_zoffset_json_keeps_the_last_values(self):
        zpath = self._babystep_fixture(2.85)
        self.board.z_adjustments = [0., 0.05, 0., 0.]
        with open(zpath, 'w') as target:
            target.write('{"z_offset_t2": "nan"}\n')
        gcmd = GCmd()
        self.board._reload_z_adjustments(gcmd)
        self.assertEqual(self.board.z_adjustments[1], 0.05)
        self.assertIn('last saved Z adjustments', gcmd.messages[0])

    def test_babystep_is_per_nozzle(self):
        zpath = self._babystep_fixture(2.83)
        with open(zpath, 'w') as target:
            target.write('{"z_offset_t1": 0.01, "z_offset_t2": 0.05, '
                         '"z_offset_t3": -0.02, "z_offset_t4": 0.04}\n')
        self.board.busy = False
        self.board.prev_set_gcode_offset = mock.Mock()
        # T1 attached: only T1's value (z_offset_t2) changes
        self.board.attached_tool_from_pins = lambda: 1
        self.board.cmd_set_gcode_offset(GCmd(Z_ADJUST=-0.02))
        data, _ = self._saved(zpath)
        self.assertEqual([round(data['z_offset_t%d' % n], 4) for n in range(1, 5)],
                         [0.01, 0.03, -0.02, 0.04])
        # then T3 attached: only T3's value (z_offset_t4) changes
        self.board.attached_tool_from_pins = lambda: 3
        self.board.cmd_set_gcode_offset(GCmd(Z_ADJUST=0.01))
        data, _ = self._saved(zpath)
        self.assertEqual([round(data['z_offset_t%d' % n], 4) for n in range(1, 5)],
                         [0.01, 0.03, -0.02, 0.05])
        # and each pickup applies its own nozzle's value
        self.board.measurements = [[0., 0., 1.3] for _ in range(4)]
        self.board.station_z = -1.5
        for tool, expected in ((0, 2.81), (1, 2.83), (2, 2.78), (3, 2.85)):
            self.board._run.reset_mock()
            self.board._apply_offsets(tool)
            self.assertTrue(self.board._run.call_args[0][0].endswith(
                'Z=%.4f MOVE=0' % expected), (tool, self.board._run.call_args))

    def test_babystep_list_and_clear(self):
        zpath = self._babystep_fixture(2.85)          # T1 attached at 2.85
        self.board.busy = False
        self.board.attached_tool_from_pins = lambda: 1
        gcmd = GCmd(T='1')
        self.board.cmd_list_babystep(gcmd)
        self.assertIn('T1: +0.0500 mm', gcmd.messages[0])
        self.board._run.reset_mock()
        self.board.cmd_clear_babystep(GCmd(T='1'))
        data, _ = self._saved(zpath)
        self.assertAlmostEqual(data['z_offset_t2'], 0.)
        self.board._run.assert_called_once_with(
            'SET_GCODE_OFFSET Z=2.8000 MOVE=0')
        self.assertEqual(self.board._applied_z[0], 1)
        self.assertAlmostEqual(self.board._applied_z[1], 2.8)
        with self.assertRaisesRegex(RuntimeError, 'T must be'):
            self.board.cmd_clear_babystep(GCmd(T='5'))

    def test_large_z_change_is_not_saved_as_babystep(self):
        zpath = self._babystep_fixture(1.2)           # -1.65 mm
        gcmd = GCmd()
        self.board.cmd_save_babystep(gcmd)
        data, _ = self._saved(zpath)
        self.assertAlmostEqual(data['z_offset_t2'], 0.05)
        self.assertIn('not saved', gcmd.messages[0])

    def test_babystep_saving_can_be_turned_off(self):
        zpath = self._babystep_fixture(2.90)
        self.board.persist_babystep = False
        self.board.cmd_save_babystep(GCmd())
        data, _ = self._saved(zpath)
        self.assertAlmostEqual(data['z_offset_t2'], 0.05)
        self.board.cmd_save_babystep(GCmd(FORCE=1))
        data, _ = self._saved(zpath)
        self.assertAlmostEqual(data['z_offset_t2'], 0.10)

    def test_factory_print_temperature_bed_and_layer_z_compensation(self):
        zpath = os.path.join(self.temp.name, 'zoffset.json')
        with open(zpath, 'w') as target:
            target.write('{"z_offset_t1": 0.0}\n')
        with open(self.path, 'w') as target:
            target.write('{"t0_offset_z": 1.325, '
                         '"z_station_pos": -1.538889}\n')
        self.board.zoffset_json_path = zpath
        self.board.z_adjustments = [0.] * 4
        self.board._preflight = lambda command: ([True] * 4, [], 0)
        self.board._run = mock.Mock()
        self.board.cmd_auto_nozzle_z(GCmd(
            T=0, HOTEND=220., BED=100., FIRST_LAYER_HEIGHT=0.08))
        self.board._run.assert_called_once_with(
            'SET_GCODE_OFFSET Z=2.7689 MOVE=1 MOVE_SPEED=100')

    def test_nozzle_z_guard_rejects_zero_or_missing_offset(self):
        self.board._preflight = lambda command: ([True] * 4, [], 0)
        self.board.print_z_baseline[0] = 2.85
        self.board.z_adjustments = [0.] * 4
        self.board.printer.lookup_object.return_value.get_status.return_value = {
            'homing_origin': (0., 0., 0., 0.)}
        with self.assertRaisesRegex(RuntimeError, 'changed or reset'):
            self.board.cmd_verify_nozzle_z(GCmd())
        self.board.print_z_baseline[0] = None
        with self.assertRaisesRegex(RuntimeError, 'not applied'):
            self.board.cmd_verify_nozzle_z(GCmd())

    def test_factory_nozzle_z_rejects_out_of_range_value(self):
        zpath = os.path.join(self.temp.name, 'zoffset.json')
        with open(zpath, 'w') as target:
            target.write('{"z_offset_t1": 0.0}\n')
        with open(self.path, 'w') as target:
            target.write('{"t0_offset_z": 1.3, '
                         '"z_station_pos": 1.3}\n')
        self.board.zoffset_json_path = zpath
        self.board._preflight = lambda command: ([True] * 4, [], 0)
        self.board._run = mock.Mock()
        with self.assertRaisesRegex(RuntimeError, 'outside 0.5..5 mm'):
            self.board.cmd_auto_nozzle_z(GCmd(T=0))
        self.board._run.assert_not_called()

    def test_factory_nozzle_z_requires_matching_physical_tool(self):
        self.board._preflight = lambda command: ([True] * 4, [], None)
        self.board._run = mock.Mock()
        with self.assertRaisesRegex(RuntimeError, 'Attach T1'):
            self.board.cmd_auto_nozzle_z(GCmd(T=1))
        self.board._run.assert_not_called()

    def test_no_levelboard_motion_before_plate_confirmation(self):
        self.board.reference_scan_height = None
        self.board._preflight = lambda command: self.fail('preflight reached')
        with self.assertRaisesRegex(RuntimeError, 'Remove the build plate'):
            self.board.cmd_reference_calibrate(GCmd())
        with self.assertRaisesRegex(RuntimeError, 'Remove the build plate'):
            self.board.cmd_offset_calibrate(GCmd(T=0))

    def test_levelboard_xy_scan_starts_at_center_and_probes_outward(self):
        self.board.scan_span = 7.
        self.board._raise_z = mock.Mock()
        self.board._move = mock.Mock()
        self.board._estop = mock.Mock(side_effect=[32., 219., 26., 213.])

        self.assertEqual(self.board._scan_xy(GCmd(), 29., 216., 2.),
                         (29., 216.))
        self.assertEqual(self.board._estop.call_args_list, [
            mock.call('X', 36., mock.ANY),
            mock.call('Y', 223., mock.ANY),
            mock.call('X', 22., mock.ANY),
            mock.call('Y', 209., mock.ANY)])
        self.assertEqual(self.board._move.call_args_list[0],
                         mock.call(x=29., y=216., feed=1200))
        self.assertEqual(self.board._move.call_args_list[2],
                         mock.call(x=29., y=216., feed=1200))

    def test_levelboard_scan_reaches_are_independent(self):
        self.board.scan_spans = {
            ('X', 1): 6., ('Y', 1): 7.,
            ('X', -1): 8., ('Y', -1): 9.}
        self.board._raise_z = mock.Mock()
        self.board._move = mock.Mock()
        self.board._estop = mock.Mock(side_effect=[32., 219., 26., 210.])

        self.assertEqual(self.board._scan_xy(GCmd(), 29., 216., 2.),
                         (29., 214.5))
        self.assertEqual(self.board._estop.call_args_list, [
            mock.call('X', 35., mock.ANY),
            mock.call('Y', 223., mock.ANY),
            mock.call('X', 21., mock.ANY),
            mock.call('Y', 207., mock.ANY)])

    def test_single_offset_docks_checks_plate_references_then_selects(self):
        self.board.scan_height = None
        self.board._preflight = mock.Mock(side_effect=[
            ([], [], 1), ([], [], 1)])
        steps = []
        self.board._dock_for_offset_reference = (
            lambda gcmd, attached: steps.append(('dock', attached)))
        self.board._dock = lambda gcmd, tool: steps.append(('dock', tool))
        self.board._calibrate_offset_reference = (
            lambda gcmd, levelboard=True:
                steps.append(('plate-and-reference', levelboard)))
        def run(command):
            steps.append(command)
        self.board._run = run
        self.board._with_motion = lambda gcmd, operation: operation()
        self.board._calibrate_tool_z = lambda gcmd, tool: (
            steps.append(('z', tool)) or 1.3)
        self.board._calibrate_tool_xy = lambda gcmd, tool, height: (
            steps.append(('xy', tool, height)))
        self.board._apply_offsets = lambda tool: steps.append(('apply', tool))
        self.board._lift_after_offset_calibration = (
            lambda gcmd: steps.append('lift'))
        self.board.printer.lookup_object.side_effect = None
        self.board.printer.lookup_object.return_value = mock.Mock(
            get_status=mock.Mock(return_value={
                'homing_origin': (.1, .2, .3, 0.), 'state': 'standby'}))

        self.board.cmd_offset_calibrate(GCmd(
            BUILDPLATE_REMOVED=1, T=1, Z=1, SAVE=0))

        self.assertEqual(steps[:3], [
            ('dock', 1), ('plate-and-reference', 1),
            'AFC_SELECT_TOOL TOOL=extruder1'])
        self.assertEqual(steps[4:6], [('z', 1), ('xy', 1, 1.9)])
        self.assertIsNone(self.board._stock_pin_approach_z)

    def single_offset_setup(self):
        self.board.scan_height = None
        self.board._preflight = mock.Mock(side_effect=[
            ([], [], 1), ([], [], 1)])
        self.board._dock_for_offset_reference = lambda gcmd, attached: None
        self.board._dock = lambda gcmd, tool: None
        self.board._calibrate_offset_reference = (
            lambda gcmd, levelboard=True: None)
        self.board._run = mock.Mock()
        self.board._with_motion = lambda gcmd, operation: operation()
        self.board._calibrate_tool_z = lambda gcmd, tool: 1.3
        self.board._calibrate_tool_xy = lambda gcmd, tool, height: None
        self.board._apply_offsets = lambda tool: None
        self.board._lift_after_offset_calibration = lambda gcmd: None
        self.board.printer.lookup_object.side_effect = None
        self.board.printer.lookup_object.return_value = mock.Mock(
            get_status=mock.Mock(return_value={
                'homing_origin': (.1, .2, .3, 0.), 'state': 'standby'}))
        self.board.configfile = mock.Mock()
        self.board.cmd_save_offsets_json = mock.Mock()

    def test_single_offset_save_writes_json_not_save_config(self):
        # printer.creator5.cfg sets t0..t3_measure_*, so staging them for
        # SAVE_CONFIG would make every SAVE_CONFIG fail
        self.single_offset_setup()
        self.board.cmd_offset_calibrate(GCmd(
            BUILDPLATE_REMOVED=1, T=1, Z=1, SAVE=1))
        self.board.cmd_save_offsets_json.assert_called_once()
        self.board.configfile.set.assert_not_called()

    def test_single_offset_without_save_writes_nothing(self):
        self.single_offset_setup()
        self.board.cmd_offset_calibrate(GCmd(
            BUILDPLATE_REMOVED=1, T=1, Z=1, SAVE=0))
        self.board.cmd_save_offsets_json.assert_not_called()
        self.board.configfile.set.assert_not_called()

    def test_reference_save_writes_json_not_save_config(self):
        self.board.configfile = mock.Mock()
        self.board.cmd_save_offsets_json = mock.Mock()
        self.board._calibration_transaction = mock.MagicMock()
        self.board._with_motion = mock.Mock()
        self.board._preflight = mock.Mock(return_value=([], [], None))
        self.board.reference_scan_height = None
        self.board.cmd_reference_calibrate(GCmd(SAVE=1, BUILDPLATE_REMOVED=1))
        self.board.cmd_save_offsets_json.assert_called_once()
        self.board.configfile.set.assert_not_called()

    def test_single_offset_plate_check_failure_prevents_pickup_and_fixture(self):
        self.board.scan_height = None
        self.board._preflight = mock.Mock(return_value=([], [], None))
        self.board._with_motion = lambda gcmd, operation: operation()
        self.board._check_plate_removed = mock.Mock(
            side_effect=RuntimeError('Build plate may still be installed'))
        self.board._probe_fixture_z = mock.Mock()
        self.board._run = mock.Mock()
        self.board.printer.lookup_object.return_value.get_status.return_value = {
            'homing_origin': (.1, .2, .3, 0.), 'state': 'standby'}

        with self.assertRaisesRegex(RuntimeError, 'Build plate may'):
            self.board.cmd_offset_calibrate(GCmd(
                BUILDPLATE_REMOVED=1, T=0, Z=1, SAVE=0))

        self.board._check_plate_removed.assert_called_once()
        self.board._probe_fixture_z.assert_not_called()
        self.assertFalse(any('AFC_SELECT_TOOL' in call.args[0]
                             for call in self.board._run.call_args_list))

    def test_single_reference_uses_stock_pin_before_levelboard(self):
        self.board._with_motion = lambda gcmd, operation: operation()
        self.board._check_plate_removed = mock.Mock(return_value=1.25)
        self.board._run = mock.Mock()

        self.board._calibrate_offset_reference(GCmd())

        self.board._check_plate_removed.assert_called_once()
        self.assertEqual(self.board._stock_pin_approach_z, -3.75)
        self.board._run.assert_called_once_with(
            'C5_LEVELBOARD_REFERENCE_CALIBRATE SAVE=0 '
            'BUILDPLATE_REMOVED=1')

    def test_single_reference_can_skip_levelboard_but_not_plate_check(self):
        self.board._with_motion = lambda gcmd, operation: operation()
        self.board._check_plate_removed = mock.Mock(return_value=1.25)
        self.board._run = mock.Mock()

        self.board._calibrate_offset_reference(GCmd(), levelboard=0)

        self.board._check_plate_removed.assert_called_once()
        self.board._run.assert_not_called()
        self.assertEqual(self.board._stock_pin_approach_z, -3.75)

    def test_automatic_z_precedes_xy_and_sets_scan_height(self):
        calls = []
        self.board._offset_batch_active = True
        self.board.scan_height = None
        self.board._preflight = lambda command: ([], [], 1)
        self.board._with_motion = lambda command, operation: operation()
        self.board._run = calls.append
        self.board._calibrate_tool_z = lambda command, tool: (
            calls.append(('z', tool)) or 1.23)
        self.board._calibrate_tool_xy = lambda command, tool, height: (
            calls.append(('xy', tool, height)))
        self.board._apply_offsets = lambda tool: calls.append(('apply', tool))
        self.board._lift_after_offset_calibration = (
            lambda command: calls.append('lift'))
        self.board.cmd_offset_calibrate(GCmd(
            BUILDPLATE_REMOVED=1, T=1, Z=1, SAVE=0))
        self.assertEqual(calls[0],
                         'SET_GCODE_OFFSET X=0 Y=0 MOVE=0')
        self.assertEqual(calls[1], ('z', 1))
        self.assertEqual(calls[2][0:2], ('xy', 1))
        self.assertAlmostEqual(calls[2][2], 1.83)
        self.assertEqual(calls[3], ('apply', 1))
        self.assertEqual(calls[4], 'lift')

    def test_offset_calibration_lift_uses_physical_z_and_waits(self):
        toolhead = mock.Mock()
        toolhead.get_status.return_value = {
            'homed_axes': 'xyz', 'axis_maximum': mock.Mock(z=270.)}
        toolhead.get_position.return_value = [10., 20., 10., 0.]
        self.board.printer.lookup_object.return_value = toolhead
        self.board._move = mock.Mock()
        self.board._run = mock.Mock()

        self.board._lift_after_offset_calibration(GCmd())

        self.board._move.assert_called_once_with(z=13., feed=600.)
        self.board._run.assert_called_once_with('M400')

    def test_offset_calibration_lift_clears_fixture_to_safe_z(self):
        toolhead = mock.Mock()
        toolhead.get_status.return_value = {
            'homed_axes': 'xyz', 'axis_maximum': mock.Mock(z=270.)}
        toolhead.get_position.return_value = [29., 214., 2., 0.]
        self.board.safe_z = 10.
        self.board.printer.lookup_object.return_value = toolhead
        self.board._move = mock.Mock()
        self.board._run = mock.Mock()

        self.board._lift_after_offset_calibration(GCmd())

        self.board._move.assert_called_once_with(z=10., feed=600.)
        self.board._run.assert_called_once_with('M400')

    def test_offset_calibration_lift_is_bounded_by_z_max(self):
        toolhead = mock.Mock()
        toolhead.get_status.return_value = {
            'homed_axes': 'xyz', 'axis_maximum': mock.Mock(z=270.)}
        toolhead.get_position.return_value = [10., 20., 269., 0.]
        self.board.printer.lookup_object.return_value = toolhead
        self.board._move = mock.Mock()
        self.board._run = mock.Mock()

        self.board._lift_after_offset_calibration(GCmd())

        self.board._move.assert_called_once_with(z=270., feed=600.)
        self.board._run.assert_called_once_with('M400')

    def test_offset_calibration_lift_requires_homed_z(self):
        toolhead = mock.Mock()
        toolhead.get_status.return_value = {
            'homed_axes': 'xy', 'axis_maximum': mock.Mock(z=270.)}
        self.board.printer.lookup_object.return_value = toolhead
        self.board._move = mock.Mock()

        with self.assertRaisesRegex(RuntimeError, 'Home Z'):
            self.board._lift_after_offset_calibration(GCmd())
        self.board._move.assert_not_called()

    def test_xy_failure_restores_measurements_and_runtime_offsets(self):
        self.board._offset_batch_active = True
        self.board.scan_height = None
        self.board._preflight = lambda command: ([], [], 1)
        self.board._with_motion = lambda command, operation: operation()
        self.board._run = mock.Mock()
        original = [list(v) for v in self.board.measurements]
        def probe_z(command, tool):
            self.board.measurements[tool][2] = 2.
            return 2.
        self.board._calibrate_tool_z = probe_z
        self.board._calibrate_tool_xy = mock.Mock(
            side_effect=RuntimeError('XY probe failed'))
        self.board._lift_after_offset_calibration = mock.Mock()
        self.board.configfile = mock.Mock()
        with self.assertRaisesRegex(RuntimeError, 'XY probe failed'):
            self.board.cmd_offset_calibrate(GCmd(
                BUILDPLATE_REMOVED=1, T=1, Z=1, SAVE=1))
        self.assertEqual(self.board.measurements, original)
        self.board._lift_after_offset_calibration.assert_called_once()
        self.board.configfile.set.assert_not_called()
        self.board._run.assert_called_with(
            'SET_GCODE_OFFSET X=0.1000 Y=0.2000 MOVE=0')

    def test_manual_mount_save_survives_json_reload(self):
        self.board.max_mount_correction = 2.
        self.board.cmd_save_offsets_json(GCmd())
        self.board.cmd_mount_correct(GCmd(T=0, X=299., Y=51., SAVE=1))
        self.board._load_extruder_json()
        self.assertEqual(self.board.docks[0], [299., 51.])

    @staticmethod
    def _gcode_move_away():
        # Head over the bed, away from the purge spot
        gcode_move = mock.Mock()
        gcode_move.get_status.return_value = {
            'gcode_position': (120., 80., 8., 0.)}
        return gcode_move

    def test_purge_flow_envelope_stops_at_x279(self):
        board = self.board
        board.purge_x, board.purge_y = 276.5, 260.
        board.flow_sweep_x = 4.5
        board.purge_max_x = 279.
        board._validate_purge_envelope(RuntimeError)
        board.purge_x = 277.
        with self.assertRaisesRegex(RuntimeError, 'exceeds purge_max_x'):
            board._validate_purge_envelope(RuntimeError)

    def test_flow_strokes_apply_measured_pa(self):
        self.board.flow_test_z = 8.
        self.board.flow_sweep_x = 4.5
        self.board.flow_test_accel = 625.
        self.board.flow_slow_speed = 4.5
        self.board.flow_fast_speed = 22.875
        self.board.prep_approach_x = self.board.prep_approach_y = 250.
        self.board.purge_x, self.board.purge_y = 276.5, 260.
        self.board._preflight = lambda command: ([], [], 0)
        self.board.cmd_verify_nozzle_z = mock.Mock()
        self.board._with_motion = lambda command, operation: operation()
        self.board._raise_z = mock.Mock()
        self.board._move = mock.Mock()
        self.board._run = mock.Mock()
        self.board._pause_ms = mock.Mock()
        self.board._lock_xy = mock.Mock(return_value=None)
        self.board._unlock_xy = mock.Mock()
        heater, pa = mock.Mock(), mock.Mock()
        heater.get_status.return_value = {
            'can_extrude': True, 'pressure_advance': .02}
        pa.pa_get_value.return_value = 9
        self.board.printer.lookup_object.side_effect = (
            lambda name, *args: {
                'extruder': heater, 'pa_adjust': pa,
                'stepper_enable': self.stepper_enable,
                'gcode_move': self._gcode_move_away()}[name])
        self.board.printer.lookup_objects.return_value = []
        command = GCmd()
        self.board.cmd_flow_strokes(command)
        self.assertEqual(pa.pa_get_value.call_count, 3)
        self.board._pause_ms.assert_has_calls([mock.call(50)] * 3)
        self.board._run.assert_any_call(
            'SET_PRESSURE_ADVANCE EXTRUDER=extruder ADVANCE=0.01000')

    def test_flow_strokes_restore_pa_on_failed_measurement(self):
        self.board.flow_test_z = 8.
        self.board.flow_sweep_x = 4.5
        self.board.flow_test_accel = 625.
        self.board.flow_slow_speed = 4.5
        self.board.flow_fast_speed = 22.875
        self.board.prep_approach_x = self.board.prep_approach_y = 250.
        self.board.purge_x, self.board.purge_y = 270., 250.
        self.board._preflight = lambda command: ([], [], 0)
        self.board.cmd_verify_nozzle_z = mock.Mock()
        self.board._with_motion = lambda command, operation: operation()
        self.board._raise_z = mock.Mock()
        self.board._move = mock.Mock()
        self.board._run = mock.Mock()
        self.board._pause_ms = mock.Mock()
        self.board._lock_xy = mock.Mock(return_value=None)
        self.board._unlock_xy = mock.Mock()
        heater, pa = mock.Mock(), mock.Mock()
        heater.get_status.return_value = {
            'can_extrude': True, 'pressure_advance': .02}
        pa.pa_get_value.return_value = 0
        self.board.printer.lookup_object.side_effect = (
            lambda name, *args: {
                'extruder': heater, 'pa_adjust': pa,
                'stepper_enable': self.stepper_enable,
                'gcode_move': self._gcode_move_away()}[name])
        self.board.printer.lookup_objects.return_value = []
        command = GCmd()
        self.board.cmd_flow_strokes(command)
        self.assertEqual(pa.pa_get_value.call_count, 35)
        self.board._run.assert_any_call(
            'SET_PRESSURE_ADVANCE EXTRUDER=extruder ADVANCE=0.02000')
        self.assertIn('pressure advance unchanged', command.message)

    def test_flow_strokes_pause_extruder_tmc_checks(self):
        self.board.flow_test_z = 8.
        self.board.flow_test_accel = 625.
        self.board.flow_slow_speed = 4.5
        self.board.flow_fast_speed = 22.875
        self.board._preflight = lambda command: ([], [], 0)
        self.board.cmd_verify_nozzle_z = mock.Mock()
        self.board._with_motion = lambda command, operation: operation()
        self.board._raise_z = mock.Mock()
        self.board._move = mock.Mock()
        self.board._move_to_prep_bucket = mock.Mock()
        self.board._run = mock.Mock()
        self.board._pause_ms = mock.Mock()
        self.board._lock_xy = mock.Mock(return_value=None)
        self.board._unlock_xy = mock.Mock()
        heater, pa = mock.Mock(), mock.Mock()
        heater.get_status.return_value = {
            'can_extrude': True, 'pressure_advance': .02}
        pa.pa_get_value.return_value = 0
        order = mock.Mock()
        order.attach_mock(pa.pa_action, 'pa_action')
        drivers = []
        for name, running in (('tmc2209 extruder', True),
                              ('tmc2209 extruder1', False),
                              ('tmc2209 stepper_x', True)):
            driver = mock.Mock()
            echeck = driver.cmdhelper.echeck_helper
            echeck.check_timer = object() if running else None
            order.attach_mock(echeck.stop_checks, name + ' stop')
            order.attach_mock(echeck.start_checks, name + ' start')
            drivers.append((name, driver))
        self.board.printer.lookup_object.side_effect = (
            lambda name, *args: {
                'extruder': heater, 'pa_adjust': pa,
                'stepper_enable': self.stepper_enable,
                'gcode_move': self._gcode_move_away()}[name])
        self.board.printer.lookup_objects.return_value = drivers
        self.board.cmd_flow_strokes(GCmd())
        calls = [c[0] for c in order.mock_calls]
        self.assertEqual(calls[0], 'tmc2209 extruder stop')
        self.assertEqual(calls[1], 'pa_action')
        self.assertEqual(calls[-2], 'pa_action')
        self.assertEqual(calls[-1], 'tmc2209 extruder start')
        self.assertNotIn('tmc2209 extruder1 stop', calls)
        self.assertNotIn('tmc2209 stepper_x stop', calls)

    def test_flow_strokes_use_stock_xy_pattern_with_xy_locked(self):
        self.board.flow_test_z = 8.
        self.board.flow_test_accel = 5000.
        self.board.flow_slow_speed = 18.
        self.board.flow_fast_speed = 183.
        self.board._preflight = lambda command: ([], [], 0)
        self.board.cmd_verify_nozzle_z = mock.Mock()
        self.board._with_motion = lambda command, operation: operation()
        self.board._move = mock.Mock()
        self.board._move_to_prep_bucket = mock.Mock()
        self.board._pause_ms = mock.Mock()
        order = mock.Mock()
        self.board._run = order.run
        self.board._raise_z = order.raise_z
        self.board._lock_xy = order.lock
        self.board._unlock_xy = order.unlock
        order.lock.return_value = 'locked'
        heater, pa = mock.Mock(), mock.Mock()
        heater.get_status.return_value = {
            'can_extrude': True, 'pressure_advance': .02}
        pa.pa_get_value.return_value = 0
        order.attach_mock(pa.pa_action, 'pa_action')
        self.board.printer.lookup_object.side_effect = (
            lambda name, *args: {
                'extruder': heater, 'pa_adjust': pa,
                'stepper_enable': self.stepper_enable,
                'gcode_move': self._gcode_move_away()}[name])
        self.board.printer.lookup_objects.return_value = []
        self.board.cmd_flow_strokes(GCmd())
        calls = order.mock_calls
        names = [c[0] for c in calls]
        self.assertLess(names.index('lock'), names.index('pa_action'))
        self.assertEqual(names[-1], 'run')
        self.assertLess(len(names) - 1 - names[::-1].index('pa_action'),
                        names.index('unlock'))
        self.assertLess(names.index('unlock'), names.index('raise_z'))
        order.unlock.assert_called_once_with('locked')
        runs = [c[1][0] for c in calls if c[0] == 'run']
        self.assertIn('SET_VELOCITY_LIMIT ACCEL=5000 '
                      'SQUARE_CORNER_VELOCITY=9', runs)
        self.assertIn('G1 X40 Y50.0 F10980', runs)
        self.assertIn('G1 X40 Y80.0 F10980', runs)
        first = runs.index('G1 X40 Y50.0 F10980')
        self.assertEqual(runs[first + 1:first + 7], [
            'G1 X60.0 E1.13573 F1080', 'G1 X100.0 E2.27146 F10980',
            'G1 X120.0 E1.13573 F1080', 'G1 X140.0 E1.13573 F1080',
            'G1 X180.0 E2.27146 F10980', 'G1 X200.0 E1.13573 F1080'])
        self.assertFalse(any(r.startswith('G1 E') for r in runs))

    def test_lock_xy_holds_xy_steppers_and_restores_position(self):
        stepper_a, stepper_b, stepper_z = mock.Mock(), mock.Mock(), mock.Mock()
        stepper_a.is_active_axis.side_effect = lambda axis: axis in 'xy'
        stepper_b.is_active_axis.side_effect = lambda axis: axis in 'xy'
        stepper_z.is_active_axis.side_effect = lambda axis: axis == 'z'
        stepper_a.set_trapq.return_value = 'trapq'
        stepper_b.set_trapq.return_value = 'trapq'
        toolhead, gcode_move = mock.Mock(), mock.Mock()
        toolhead.get_kinematics.return_value.get_steppers.return_value = [
            stepper_a, stepper_b, stepper_z]
        toolhead.get_status.return_value = {'square_corner_velocity': 5.}
        toolhead.get_position.return_value = [276.5, 257., 8., 0.]
        self.board.printer.lookup_object.side_effect = (
            lambda name, *args: {'toolhead': toolhead,
                                 'gcode_move': gcode_move}[name])
        self.board._run = mock.Mock()
        locked = self.board._lock_xy()
        stepper_a.set_trapq.assert_called_once_with(None)
        stepper_b.set_trapq.assert_called_once_with(None)
        stepper_z.set_trapq.assert_not_called()
        # Planned XY moved during the test; Z and E are kept on unlock.
        toolhead.get_position.return_value = [200., 80., 8.5, 12.]
        self.board._unlock_xy(locked)
        stepper_a.set_trapq.assert_called_with('trapq')
        stepper_b.set_trapq.assert_called_with('trapq')
        toolhead.set_position.assert_called_once_with([276.5, 257., 8.5, 12.])
        gcode_move.reset_last_position.assert_called_once_with()
        self.board._run.assert_any_call('M400')
        self.board._run.assert_any_call(
            'SET_VELOCITY_LIMIT SQUARE_CORNER_VELOCITY=5.000')
        self.board._unlock_xy(None)

    def test_cool_for_dock_uses_stock_minus_100_rule(self):
        self.board._preflight = lambda command: ([], [], 1)
        self.board.cmd_verify_nozzle_z = mock.Mock()
        self.board._raise_z = mock.Mock()
        self.board._move = mock.Mock()
        self.board._run = mock.Mock()
        self.board.prep_approach_x = self.board.prep_approach_y = 250.
        self.board.cooldown_x, self.board.cooldown_y = 266.5, 13.8
        self.board.cooldown_wipe_z = 2.
        self.board.cooldown_lift_z = 10.
        self.board.cooldown_fan_speed = .6
        heater = mock.Mock()
        heater.get_status.side_effect = [
            {'temperature': 220.}, {'temperature': 121.}]
        toolhead = mock.Mock()
        toolhead.get_position.return_value = [277.5, 257., 10., 0.]
        self.board.printer.lookup_object.side_effect = (
            lambda name: {'extruder1': heater, 'toolhead': toolhead}[name])
        reactor = self.board.printer.get_reactor.return_value
        reactor.monotonic.side_effect = [0., 1., 2.]
        self.board.cmd_cool_for_dock(GCmd(HOTEND=220.))
        self.board._run.assert_any_call(
            'SET_HEATER_TEMPERATURE HEATER=extruder1 TARGET=120.0')
        self.board._run.assert_any_call(
            'SET_FAN_SPEED FAN=fanM106 SPEED=0.600')
        self.board._run.assert_any_call('SET_FAN_SPEED FAN=fanM106 SPEED=0')
        self.board.cmd_verify_nozzle_z.assert_called_once()
        self.board._raise_z.assert_called_once()
        # Straight out of the bucket along X before the inboard waypoint
        self.assertEqual(self.board._move.call_args_list, [
            mock.call(x=272.5, feed=3000),
            mock.call(x=250., y=250., feed=6000, machine=False),
            mock.call(y=13.8, feed=6000, machine=False),
            mock.call(x=266.5, feed=3000, machine=False),
            mock.call(z=2., feed=600, machine=False),
            mock.call(z=10., feed=600, machine=False)])

    def test_cool_for_dock_lifts_from_wiper_on_timeout(self):
        self.board._preflight = lambda command: ([], [], 1)
        self.board.cmd_verify_nozzle_z = mock.Mock()
        self.board._raise_z = mock.Mock()
        self.board._move = mock.Mock()
        self.board._run = mock.Mock()
        self.board.prep_approach_x = self.board.prep_approach_y = 250.
        self.board.cooldown_x, self.board.cooldown_y = 266.5, 13.8
        self.board.cooldown_wipe_z = 2.
        self.board.cooldown_lift_z = 10.
        self.board.cooldown_fan_speed = .6
        heater = mock.Mock()
        heater.get_status.return_value = {'temperature': 220.}
        toolhead = mock.Mock()
        toolhead.get_position.return_value = [277.5, 257., 10., 0.]
        self.board.printer.lookup_object.side_effect = (
            lambda name: {'extruder1': heater, 'toolhead': toolhead}[name])
        reactor = self.board.printer.get_reactor.return_value
        reactor.monotonic.side_effect = [0., 181.]
        with self.assertRaisesRegex(RuntimeError, 'did not cool'):
            self.board.cmd_cool_for_dock(GCmd(HOTEND=220.))
        self.board._move.assert_any_call(z=10., feed=600, machine=False)
        self.board._run.assert_any_call('SET_FAN_SPEED FAN=fanM106 SPEED=0')
        self.board._run.assert_any_call(
            'RESTORE_GCODE_STATE NAME=C5_COOLDOWN_TRAVEL MOVE=0')

    def test_print_homing_recovers_head_then_homes_only_z(self):
        calls = []
        self.board._preflight = mock.Mock(side_effect=[
            ([True, True, False, True], [], 2), ([True]*4, [], None)])
        self.board.cmd_recover_attached = lambda cmd: calls.append('recover')
        self.board._run = calls.append
        self.board.cmd_home_for_print(GCmd())
        self.assertEqual(calls, ['recover', 'G28 Z'])

    def test_failed_recovery_never_homes_z(self):
        self.board._preflight = lambda command, **kwargs: ([], [], 2)
        self.board._run = mock.Mock()
        self.board.cmd_recover_attached = mock.Mock(
            side_effect=RuntimeError('dock failed'))
        with self.assertRaisesRegex(RuntimeError, 'dock failed'):
            self.board.cmd_home_for_print(GCmd())
        self.board._run.assert_not_called()

    def test_recovery_uses_xy_homing_and_no_fixture_probe(self):
        self.board.safe_z = 10.
        self.board.printer.lookup_object.return_value = mock.Mock(z_hop=10.)
        self.board._preflight = lambda command, **kwargs: ([], [], 2)
        self.board._with_motion = lambda command, op: op()
        calls = []
        self.board._run = calls.append
        self.board._dock = lambda cmd, tool, **kw: calls.append((tool, kw))
        self.board.cmd_recover_attached(GCmd())
        self.assertEqual(calls, ['G28 X Y', (2, {'raise_z': False})])

    def test_print_homing_requires_all_heads_parked(self):
        self.board._run = mock.Mock()
        self.board._preflight = lambda command, **kwargs: (
            [True, False, True, True], [], None)
        with self.assertRaisesRegex(RuntimeError, 'all heads'):
            self.board.cmd_home_for_print(GCmd())
        self.board._run.assert_not_called()
        self.board._preflight = lambda command, **kwargs: ([True]*4, [], None)
        self.board.cmd_home_for_print(GCmd())
        self.board._run.assert_called_once_with('G28')
        self.assertFalse(self.board._g28_passthrough)

    def test_all_axis_g28_uses_tool_recovery_and_partial_homing_delegates(self):
        calls = []
        self.board._home_off_docked_head = mock.Mock()
        self.board.cmd_home_for_print = lambda gcmd: calls.append('recover')
        self.board.prev_G28 = lambda gcmd: calls.append('normal')
        self.board.attached_tool_from_pins = lambda: 1
        self.board.cmd_G28(GCmd())
        self.board.cmd_G28(GCmd(X='0', Y='0', Z='0'))
        self.board.cmd_G28(GCmd(X='0', Y='0'))
        self.assertEqual(calls, ['recover', 'recover', 'normal'])
        with self.assertRaisesRegex(RuntimeError, 'Dock the attached tool'):
            self.board.cmd_G28(GCmd(Z='0'))
        self.board.attached_tool_from_pins = lambda: None
        self.board.cmd_G28(GCmd(Z='0'))
        self.assertEqual(calls[-1], 'normal')
        self.board._g28_passthrough = True
        self.board.cmd_G28(GCmd())
        self.assertEqual(calls[-1], 'normal')

    def test_g28_wrapper_keeps_previous_safe_z_home_handler(self):
        previous = mock.Mock()
        self.board.gcode = mock.Mock()
        self.board.gcode.register_command.side_effect = [
            previous, None, None, None]
        self.board.printer.lookup_object.return_value.extruder_stepper = None
        self.board._handle_ready()
        self.assertIs(self.board.prev_G28, previous)
        self.assertEqual(self.board.gcode.register_command.call_args_list, [
            mock.call('G28', None),
            mock.call('G28', self.board.cmd_G28),
            mock.call('SET_GCODE_OFFSET', None),
            mock.call('SET_PRESSURE_ADVANCE', None),
        ])

    def test_no_head_all_axis_home_delegates_once_without_recursion(self):
        calls = []
        self.board._home_off_docked_head = mock.Mock()
        self.board._preflight = lambda command, **kwargs: ([True]*4, [], None)
        self.board.prev_G28 = lambda command: calls.append('normal G28')
        self.board._run = lambda script: (
            self.board.cmd_G28(GCmd()) if script.startswith('G28') else None)
        self.board.cmd_G28(GCmd())
        self.assertEqual(calls, ['normal G28'])
        self.assertFalse(self.board._g28_passthrough)

    def test_missing_dock_confirmation_is_rejected(self):
        with self.assertRaisesRegex(RuntimeError, 'Missing dock confirmation for T1'):
            self.board._validate_sensor_state(
                GCmd(), [True, False, True, True], None)

    def test_zero_toolchange_wait_skips_reactor_but_keeps_verification(self):
        self.board.release_latch_wait_ms = 0
        self.board._pause_ms(0)
        self.board.printer.get_reactor.assert_not_called()
        self.board._run = mock.Mock()
        self.board._sensor_state = mock.Mock(return_value=(
            [True] * 4, [False] * 4, None))
        self.board._verify(GCmd(), None, parked=0)
        self.board._run.assert_called_once_with('M400')
        self.board._sensor_state.assert_called_once()
        self.board.printer.get_reactor.assert_not_called()

    def test_failed_verification_turns_off_heaters(self):
        commands = []
        self.board._run = commands.append
        self.board._pause_ms = mock.Mock()
        self.board.sensor_settle_ms = 0
        self.board._sensor_state = mock.Mock(return_value=(
            [True, False, True, True], [False] * 4, None))

        with self.assertRaisesRegex(RuntimeError, 'Missing dock confirmation'):
            self.board._verify(GCmd(), None, parked=1)

        self.assertIn('TURN_OFF_HEATERS', commands)

    def test_attached_calibration_rolls_back_if_dock_fails(self):
        original = [list(values) for values in self.board.measurements]
        self.board._preflight = mock.Mock(return_value=([True] * 4, [], 0))
        self.board._with_motion = lambda gcmd, operation: operation()
        self.board._run = mock.Mock()
        self.board._apply_offsets = mock.Mock()
        self.board._calibrate_tool_xy = mock.Mock(
            side_effect=lambda gcmd, tool: self.board.measurements[tool].__setitem__(0, 99.))
        self.board._dock = mock.Mock(side_effect=RuntimeError('dock failed'))

        with self.assertRaisesRegex(RuntimeError, 'dock failed'):
            self.board.cmd_calibrate_attached(
                GCmd(BUILDPLATE_REMOVED=1))

        self.assertEqual(self.board.measurements, original)

    def test_move_rejects_non_finite_coordinates(self):
        self.board.printer.command_error = RuntimeError
        with self.assertRaisesRegex(RuntimeError, 'must be finite'):
            self.board._move(x=float('nan'))

    def test_machine_move_bypasses_gcode_and_resyncs_position(self):
        toolhead, gcode_move = mock.Mock(), mock.Mock()
        self.board.printer.lookup_object.side_effect = {
            'toolhead': toolhead, 'gcode_move': gcode_move}.__getitem__
        self.board._run = mock.Mock()
        self.board._move(x=298., y=50., feed=1200)
        toolhead.manual_move.assert_called_once_with([298., 50., None], 20.)
        gcode_move.reset_last_position.assert_called_once_with()
        self.board._run.assert_not_called()
        toolhead.manual_move.side_effect = RuntimeError('move rejected')
        with self.assertRaisesRegex(RuntimeError, 'move rejected'):
            self.board._move(x=299.)
        self.assertEqual(gcode_move.reset_last_position.call_count, 2)

    def test_purge_coordinates_can_keep_print_transform(self):
        self.board._run = mock.Mock()
        self.board._move(z=1., feed=600, machine=False)
        self.board._run.assert_called_once_with('G1 Z1.0000 F600')

    def test_all_offsets_failure_rolls_back_entire_batch(self):
        self.board._with_motion = lambda gcmd, operation: operation()
        self.board._check_plate_removed = mock.Mock(return_value=0.)
        original = [list(v) for v in self.board.measurements]
        station = self.board.station_x
        self.board._preflight = mock.Mock(return_value=([], [], None))
        self.board.configfile = mock.Mock()
        commands = []
        def run(command):
            commands.append(command)
            if command.startswith('C5_LEVELBOARD_REFERENCE'):
                self.board.station_x += 1.
            if command.startswith('C5_TOOL_OFFSET_CALIBRATE'):
                self.assertIn('SAVE=0', command)
                self.board.measurements[0][0] += .1
                if 'T=2 ' in command:
                    raise RuntimeError('T2 failed')
        self.board._run = run
        self.board.cmd_save_offsets_json = mock.Mock()
        with self.assertRaisesRegex(RuntimeError, 'T2 failed'):
            self.board.cmd_calibrate_all_offsets(GCmd(
                BUILDPLATE_REMOVED=1, SAVE=1))
        self.assertEqual(self.board.measurements, original)
        self.assertEqual(self.board.station_x, station)
        self.board.configfile.set.assert_not_called()
        self.board.cmd_save_offsets_json.assert_not_called()
        self.assertFalse(any('TOOL=extruder3' in cmd for cmd in commands))

    def test_all_offsets_json_failure_also_rolls_back(self):
        self.board._with_motion = lambda gcmd, operation: operation()
        self.board._check_plate_removed = mock.Mock(return_value=0.)
        original = [list(v) for v in self.board.measurements]
        self.board._preflight = mock.Mock(return_value=([], [], None))
        self.board.configfile = mock.Mock()
        def run(command):
            if command.startswith('C5_TOOL_OFFSET_CALIBRATE'):
                self.board.measurements[0][0] += .1
        self.board._run = run
        self.board.cmd_save_offsets_json = mock.Mock(
            side_effect=RuntimeError('disk full'))
        with self.assertRaisesRegex(RuntimeError, 'disk full'):
            self.board.cmd_calibrate_all_offsets(GCmd(
                BUILDPLATE_REMOVED=1, SAVE=1))
        self.assertEqual(self.board.measurements, original)
        self.board.configfile.set.assert_not_called()

    def test_all_offsets_saves_once_after_final_dock(self):
        self.board._with_motion = lambda gcmd, operation: operation()
        self.board._check_plate_removed = mock.Mock(return_value=0.)
        self.board._preflight = mock.Mock(return_value=([], [], None))
        self.board._run = mock.Mock()
        self.board.configfile = mock.Mock()
        def save(command):
            self.board._run.assert_called_with('AFC_UNSELECT_TOOL')
            self.assertEqual(sum('C5_TOOL_OFFSET_CALIBRATE' in c.args[0]
                                 for c in self.board._run.call_args_list), 4)
        self.board.cmd_save_offsets_json = mock.Mock(side_effect=save)
        self.board.cmd_calibrate_all_offsets(GCmd(
            BUILDPLATE_REMOVED=1, SAVE=1))
        self.board.cmd_save_offsets_json.assert_called_once()
        self.board.configfile.set.assert_not_called()

    def test_stock_pin_rejects_plate_present_before_tool_motion(self):
        self.board._preflight = mock.Mock(return_value=([], [], None))
        self.board._with_motion = lambda gcmd, operation: operation()
        self.board._probe_stock_pin = mock.Mock(side_effect=(0., -.2))
        self.board._run = mock.Mock()
        with self.assertRaisesRegex(RuntimeError, 'Build plate may'):
            self.board.cmd_calibrate_all_offsets(GCmd(BUILDPLATE_REMOVED=1,
                                                       SAVE=0))
        self.assertFalse(any('AFC_SELECT_TOOL' in c.args[0]
                             for c in self.board._run.call_args_list))

    def test_all_offsets_docks_attached_head_before_stock_pin_check(self):
        self.board._preflight = mock.Mock(side_effect=[
            ([], [], 2), ([], [], None)])
        self.board._raise_z = mock.Mock()
        self.board._with_motion = lambda gcmd, operation: operation()
        self.board._run = mock.Mock()
        self.board._check_plate_removed = mock.Mock(return_value=0.)
        self.board.cmd_calibrate_all_offsets(GCmd(BUILDPLATE_REMOVED=1,
                                                   SAVE=0))
        self.board._run.assert_any_call('C5_TOOL_DOCK')
        self.board._raise_z.assert_called_once_with()
        self.board._check_plate_removed.assert_called_once()
        self.assertLess(self.board._run.call_args_list.index(
            mock.call('C5_TOOL_DOCK')),
            self.board._run.call_args_list.index(
                mock.call('C5_LEVELBOARD_REFERENCE_CALIBRATE SAVE=0 '
                          'BUILDPLATE_REMOVED=1')))

    def offset_heaters(self, steps, names):
        heaters = mock.Mock()
        objects = {name: mock.Mock() for name in names}
        by_id = {id(heater): name for name, heater in objects.items()}
        heaters.lookup_heater.side_effect = lambda name: objects[name]
        heaters.set_temperature.side_effect = lambda heater, temp: (
            steps.append(('set', by_id[id(heater)], temp)))
        status = mock.Mock(**{'get_status.return_value': {
            'homing_origin': (.1, .2, .3, 0.), 'state': 'standby'}})
        self.board.printer.lookup_object.side_effect = (
            lambda name, *default: heaters if name == 'heaters' else status)

    def test_single_offset_heats_then_head_off_after_dock_then_all_off(self):
        self.single_offset_setup()
        del self.board._calibrate_offset_reference
        self.board.offset_calibration_hotend_temp = 120.
        self.board.offset_calibration_bed_temp = 50.
        steps = []
        self.offset_heaters(steps, ['heater_bed', 'extruder1'])
        self.board._run = steps.append
        self.board._dock = lambda gcmd, tool: steps.append(('dock', tool))
        self.board._check_plate_removed = lambda gcmd: (
            steps.append('plate') or 1.)
        self.board._calibrate_tool_z = lambda gcmd, tool: (
            steps.append('z') or 1.3)

        self.board.cmd_offset_calibrate(GCmd(
            BUILDPLATE_REMOVED=1, T=1, Z=1, SAVE=0, LEVELBOARD=0))

        self.assertEqual(steps, [
            ('set', 'heater_bed', 50.), ('set', 'extruder1', 120.),
            'TEMPERATURE_WAIT SENSOR=heater_bed MINIMUM=48', 'plate',
            'AFC_SELECT_TOOL TOOL=extruder1',
            'TEMPERATURE_WAIT SENSOR=extruder1 MINIMUM=118',
            'SET_GCODE_OFFSET X=0 Y=0 MOVE=0', 'z',
            ('dock', 1), ('set', 'extruder1', 0.), 'TURN_OFF_HEATERS'])

    def test_single_offset_failure_still_turns_heaters_off(self):
        self.single_offset_setup()
        self.board.offset_calibration_hotend_temp = 120.
        self.board.offset_calibration_bed_temp = 50.
        steps = []
        self.offset_heaters(steps, ['heater_bed', 'extruder1'])
        self.board._run = steps.append
        self.board._calibrate_tool_z = mock.Mock(
            side_effect=RuntimeError('probe failed'))
        with self.assertRaisesRegex(RuntimeError, 'probe failed'):
            self.board.cmd_offset_calibrate(GCmd(
                BUILDPLATE_REMOVED=1, T=1, Z=1, SAVE=0))
        self.assertEqual(steps[-1], 'TURN_OFF_HEATERS')

    def test_all_offsets_head_off_after_each_then_all_off(self):
        self.board.offset_calibration_hotend_temp = 120.
        self.board.offset_calibration_bed_temp = 50.
        self.board._with_motion = lambda gcmd, operation: operation()
        self.board._check_plate_removed = mock.Mock(return_value=0.)
        self.board._preflight = mock.Mock(return_value=([], [], None))
        self.board.configfile = mock.Mock()
        self.board.cmd_save_offsets_json = mock.Mock()
        tools = ('extruder', 'extruder1', 'extruder2', 'extruder3')
        steps = []
        self.offset_heaters(steps, ('heater_bed',) + tools)
        self.board._run = steps.append
        self.board.cmd_calibrate_all_offsets(GCmd(
            BUILDPLATE_REMOVED=1, SAVE=1))
        # bed and the first two heads, then the bed settles before the reference
        self.assertEqual(steps[:4], [
            ('set', 'heater_bed', 50.), ('set', 'extruder', 120.),
            ('set', 'extruder1', 120.),
            'TEMPERATURE_WAIT SENSOR=heater_bed MINIMUM=48'])
        # each finished head goes off at once and hands over to the head two on
        for tool, name in enumerate(tools):
            calibrate = steps.index(
                'C5_TOOL_OFFSET_CALIBRATE T=%d Z=1 SAVE=0 '
                'BUILDPLATE_REMOVED=1' % tool)
            after = ['AFC_UNSELECT_TOOL', ('set', name, 0.)]
            if tool < 2:
                after.append(('set', tools[tool + 2], 120.))
            self.assertEqual(steps[calibrate + 1:calibrate + 1 + len(after)],
                             after)
        # the shared 24 V supply never feeds more than two hotends
        on = set()
        for step in steps:
            if isinstance(step, tuple) and step[1] in tools:
                (on.add if step[2] > 0. else on.discard)(step[1])
                self.assertLessEqual(len(on), 2, steps)
        self.assertEqual(steps[-1], 'TURN_OFF_HEATERS')

    def test_all_offsets_failure_still_turns_heaters_off(self):
        self.board.offset_calibration_hotend_temp = 120.
        self.board.offset_calibration_bed_temp = 50.
        self.board._with_motion = lambda gcmd, operation: operation()
        self.board._check_plate_removed = mock.Mock(return_value=0.)
        self.board._preflight = mock.Mock(return_value=([], [], None))
        self.board.configfile = mock.Mock()
        steps = []
        self.offset_heaters(steps, ('heater_bed', 'extruder', 'extruder1',
                                    'extruder2', 'extruder3'))
        def run(command):
            steps.append(command)
            if command.startswith('C5_TOOL_OFFSET_CALIBRATE T=1 '):
                raise RuntimeError('T1 failed')
        self.board._run = run
        with self.assertRaisesRegex(RuntimeError, 'T1 failed'):
            self.board.cmd_calibrate_all_offsets(GCmd(
                BUILDPLATE_REMOVED=1, SAVE=0))
        self.assertIn('TURN_OFF_HEATERS', steps)
        self.assertNotIn('C5_TOOL_OFFSET_CALIBRATE T=2 Z=1 SAVE=0 '
                         'BUILDPLATE_REMOVED=1', steps)

    def test_stock_pin_uses_three_repeatable_probe_samples(self):
        probe = mock.Mock(sample_retract_dist=2.)
        probe.run_probe.side_effect = [
            [43., 226., z] for z in (1.00, 1.02, 1.01)]
        probe.get_lift_speed.return_value = 5.
        toolhead = types.SimpleNamespace(
            get_position=lambda: [43., 226., 5., 0.])
        self.board.printer.lookup_object.side_effect = (
            lambda name, default=None: {
                'probe': probe, 'toolhead': toolhead}.get(name, default))
        self.board._move = mock.Mock()
        self.board._raise_z = mock.Mock()
        self.assertAlmostEqual(self.board._probe_stock_pin(GCmd(), 43., 226.),
                               1.01)
        self.assertEqual(probe.run_probe.call_count, 3)
        probe.multi_probe_end.assert_called_once()

    def test_stock_pin_rejects_inconsistent_samples(self):
        probe = mock.Mock(sample_retract_dist=2.)
        probe.run_probe.side_effect = [
            [43., 226., z] for z in (1.00, 1.12, 1.01)]
        probe.get_lift_speed.return_value = 5.
        toolhead = types.SimpleNamespace(
            get_position=lambda: [43., 226., 5., 0.])
        self.board.printer.lookup_object.side_effect = (
            lambda name, default=None: {
                'probe': probe, 'toolhead': toolhead}.get(name, default))
        self.board._move = mock.Mock()
        self.board._raise_z = mock.Mock()
        with self.assertRaisesRegex(RuntimeError, 'not repeatable'):
            self.board._probe_stock_pin(GCmd(), 43., 226.)
        probe.multi_probe_end.assert_called_once()

    def test_load_check_requires_attached_and_matching_active_hotend(self):
        self.board._preflight = mock.Mock(return_value=([], [], 1))
        active = self.board.printer.lookup_object.return_value.get_extruder()
        active.get_name.return_value = 'extruder1'
        self.board.cmd_check_load_tool(GCmd(T=1))
        with self.assertRaisesRegex(RuntimeError, 'requested tool'):
            self.board.cmd_check_load_tool(GCmd(T=0))
        active.get_name.return_value = 'extruder'
        with self.assertRaisesRegex(RuntimeError, 'Active hotend'):
            self.board.cmd_check_load_tool(GCmd(T=1))

    def test_status_reports_conflict_instead_of_erroring(self):
        self.board.dock_buttons = ['dock%d' % i for i in range(4)]
        self.board.grab_buttons = ['grab%d' % i for i in range(4)]
        # T1 shows both sensors active at once - exactly the case the old
        # implementation refused to report anything for.
        sensor = {'dock1': True, 'grab1': True}
        self.board._button = lambda name, gcmd: sensor.get(name, False)
        gcmd = GCmd()

        self.board.cmd_status(gcmd)

        self.assertEqual(gcmd.messages,
                         ['attached=conflict(T1) dock=0100 grab=0100'])

    def test_status_reports_attached_tool_normally(self):
        self.board.dock_buttons = ['dock%d' % i for i in range(4)]
        self.board.grab_buttons = ['grab%d' % i for i in range(4)]
        sensor = {'dock0': True, 'dock2': True, 'dock3': True, 'grab1': True}
        self.board._button = lambda name, gcmd: sensor.get(name, False)
        gcmd = GCmd()

        self.board.cmd_status(gcmd)

        self.assertEqual(gcmd.messages,
                         ['attached=T1 dock=1011 grab=0100'])
        self.assertEqual(self.board.active, 1)

    def _plate_step(self, homed, z):
        toolhead = self.board.printer.lookup_object.return_value
        toolhead.get_status.return_value = {'homed_axes': homed}
        toolhead.get_position.return_value = [150., 150., z, 0.]
        self.board.plate_removal_z = 60.
        self.board.lower_bed_speed = 10.
        self.board.gcode = mock.Mock()
        self.board._move = mock.Mock()
        self.board._offset_wizard_step(GCmd(), 'plate', 'ALL')
        prompt = ' '.join(c.args[0] for c in self.board.gcode.respond_raw.call_args_list)
        return self.board._move, prompt

    def test_offset_wizard_lowers_bed_before_plate_removal(self):
        move, prompt = self._plate_step('xyz', 10.)
        move.assert_called_once_with(z=60., feed=600.)
        self.assertIn('Remove the build plate', prompt)

    def test_offset_wizard_leaves_a_low_bed_and_unhomed_z_alone(self):
        move, prompt = self._plate_step('xyz', 120.)
        move.assert_not_called()
        self.assertIn('Remove the build plate', prompt)
        self.board.printer.lookup_object.return_value.get_status.return_value = {
            'homed_axes': 'xy'}
        self.board._move = mock.Mock()
        self.board._offset_wizard_step(GCmd(), 'plate', '2')
        self.board._move.assert_not_called()

    def test_purge_bucket_trip_takes_speed_and_accel(self):
        self.board.prep_approach_x = self.board.prep_approach_y = 250.
        self.board.purge_x, self.board.purge_y = 276.5, 257.
        self.board._preflight = lambda command: ([], [], 1)
        self.board._raise_z = mock.Mock()
        self.board._run = mock.Mock()
        stats = mock.Mock()
        stats.get_status.return_value = {'state': 'printing'}
        gcode_move = mock.Mock()
        gcode_move.get_status.return_value = {
            'gcode_position': [120., 80., 1.4, 0.]}
        objects = {'print_stats': stats, 'gcode_move': gcode_move}
        self.board.printer.lookup_object.side_effect = (
            lambda name, default=None: objects.get(name, default))
        for params, feeds, accel in (
                ({}, [6000, 6000, 3000], None),
                ({'SPEED': 300., 'ACCEL': 20000.}, [18000.] * 3, 20000.)):
            with self.subTest(params=params):
                self.board._move = mock.Mock()
                motion = mock.Mock(
                    side_effect=lambda command, operation, **kw: operation())
                self.board._with_motion = motion
                self.board.cmd_move_to_purge_bucket(GCmd(**params))
                self.assertEqual([c.kwargs['feed'] for c in
                                  self.board._move.call_args_list], feeds)
                self.assertEqual(motion.call_args.kwargs['accel'], accel)

    def test_babystep_save_does_not_wait_for_a_slow_disk(self):
        # A Z_ADJUST in a tool change must not block on fsync, and a second
        # one must build on the first while that is still being written
        zpath = self._babystep_fixture(2.83)
        self.board.busy = False
        self.board.attached_tool_from_pins = lambda: 1
        self.board.prev_set_gcode_offset = mock.Mock()
        release = threading.Event()
        real_fsync = os.fsync
        def slow_fsync(fd):
            release.wait(5.)
            real_fsync(fd)
        with mock.patch.object(os, 'fsync', slow_fsync):
            start = time.monotonic()
            self.board.cmd_set_gcode_offset(GCmd(Z_ADJUST=-0.07))
            self.board.cmd_set_gcode_offset(GCmd(Z_ADJUST=0.01))
            self.assertLess(time.monotonic() - start, 1.)
            self.assertAlmostEqual(self.board.z_adjustments[1], -0.01)
            release.set()
            data, _ = self._saved(zpath)
        self.assertAlmostEqual(data['z_offset_t2'], -0.01)


class Creator5PausedPurgeTests(unittest.TestCase):
    """While a print is paused nothing may move Z: the part is on the bed."""

    setUp = Creator5OffsetTests.setUp

    def _fixture(self, state, position=(276.5, 257., 1.4)):
        board = self.board
        stats = mock.Mock()
        stats.get_status.return_value = {'state': state}
        heater = mock.Mock()
        heater.get_status.return_value = {'can_extrude': True}
        gcode_move = mock.Mock()
        gcode_move.get_status.return_value = {
            'homing_origin': (0., 0., 1., 0.),
            'gcode_position': list(position) + [0.]}
        toolhead = mock.Mock()
        toolhead.get_status.return_value = {'homed_axes': 'xyz'}
        toolhead.get_position.return_value = list(position) + [0.]
        objects = {'print_stats': stats, 'extruder1': heater,
                   'gcode_move': gcode_move, 'toolhead': toolhead}
        board.printer.lookup_object.side_effect = (
            lambda name, default=None: objects.get(name, default))
        board._preflight = mock.Mock(return_value=([], [], 1))
        board._with_motion = mock.Mock(
            side_effect=lambda gcmd, operation, **kw: operation())
        board.cmd_verify_nozzle_z = mock.Mock()
        board._raise_z = mock.Mock()
        board._run = mock.Mock()
        board.gcode = mock.Mock()
        board.gcode.create_gcode_command = (
            lambda cmd, raw, params: dict(params))
        return board

    def _moves(self):
        return [c.args[0] for c in self.board._run.call_args_list
                if c.args[0].startswith('G1')]

    # PAUSE asks for notower's faster trip: SPEED=300 (mm/s) ACCEL=20000
    FAST_TO_BUCKET = ['G1 X250.0000 F18000', 'G1 Y250.0000 F18000',
                      'G1 X276.5000 Y257.0000 F18000']
    SLOW_TO_BUCKET = ['G1 X250.0000 F6000', 'G1 Y250.0000 F6000',
                      'G1 X276.5000 Y257.0000 F3000']

    def test_paused_purge_never_moves_z(self):
        board = self._fixture('paused', position=(120., 80., 1.4))
        board.cmd_purge(GCmd(LENGTH=20.))
        moves = self._moves()
        self.assertEqual(moves[:3], self.SLOW_TO_BUCKET)
        self.assertFalse([m for m in moves if 'Z' in m])
        board._raise_z.assert_not_called()
        # The paused print keeps its Z offset: no auto nozzle Z
        board.cmd_verify_nozzle_z.assert_not_called()
        self.assertIn('G1 E20.000 F180', moves)
        self.assertEqual(moves[-1], 'G1 E-5 F1200')

    def test_idle_purge_still_lifts_and_goes_to_purge_z(self):
        for state in ('standby', 'printing'):
            with self.subTest(state=state):
                board = self._fixture(state, position=(120., 80., 1.4))
                board.cmd_purge(GCmd(LENGTH=20.))
                self.assertIn('G1 Z8.0000 F600', self._moves())
                self.assertEqual(self._moves()[:3], self.SLOW_TO_BUCKET)
                self.assertEqual(board._raise_z.call_count, 3)
                board.cmd_verify_nozzle_z.assert_called_once()

    def test_paused_move_to_purge_bucket_never_moves_z(self):
        board = self._fixture('paused', position=(120., 80., 1.4))
        board.cmd_move_to_purge_bucket(GCmd(SPEED=300., ACCEL=20000.))
        board._raise_z.assert_not_called()
        self.assertEqual(self._moves(), self.FAST_TO_BUCKET)
        self.assertEqual(board._with_motion.call_args.kwargs['accel'], 20000.)

    def test_idle_move_to_purge_bucket_still_lifts(self):
        board = self._fixture('standby', position=(120., 80., 1.4))
        board.cmd_move_to_purge_bucket(GCmd())
        self.assertEqual(board._raise_z.call_count, 2)
        self.assertEqual(self._moves(), self.SLOW_TO_BUCKET)

    def _xy_moves(self):
        return [m for m in self._moves() if 'X' in m or 'Y' in m]

    def test_paused_purge_at_the_purge_spot_skips_the_trip(self):
        # RESUME after a parked pause: no jerk out to prep_approach and back
        board = self._fixture('paused')
        board.cmd_purge(GCmd(LENGTH=20.))
        self.assertEqual(self._xy_moves(), [])
        self.assertFalse([m for m in self._moves() if 'Z' in m])
        board._raise_z.assert_not_called()
        self.assertIn('G1 E20.000 F180', self._moves())
        self.assertEqual(self._moves()[-1], 'G1 E-5 F1200')

    def test_idle_purge_at_the_purge_spot_skips_the_trip(self):
        # Heated at the purge spot (C5_MOVE_TO_PURGE_BUCKET), then purged
        board = self._fixture('standby')
        board.cmd_purge(GCmd(LENGTH=20.))
        self.assertEqual(self._xy_moves(), [])
        self.assertIn('G1 Z8.0000 F600', self._moves())
        self.assertEqual(board._raise_z.call_count, 3)

    def test_move_to_purge_bucket_at_the_purge_spot_stays(self):
        for state in ('paused', 'standby'):
            with self.subTest(state=state):
                board = self._fixture(state)
                board.cmd_move_to_purge_bucket(GCmd())
                self.assertEqual(self._moves(), [])

    def test_near_but_not_at_the_purge_spot_takes_the_full_path(self):
        board = self._fixture('paused', position=(276., 257., 1.4))
        board.cmd_purge(GCmd(LENGTH=20.))
        self.assertEqual(self._moves()[:3], self.SLOW_TO_BUCKET)

    def test_paused_leave_purge_bucket_only_steps_out_along_x(self):
        # RESUME leaves with notower's exit: straight out along X, no Z
        board = self._fixture('paused')
        toolhead = board.printer.lookup_object('toolhead')
        board.cmd_leave_purge_bucket(GCmd())
        toolhead.manual_move.assert_called_once_with([271.5, None, None], 50.)
        self.assertEqual(self._moves(), [])
        board._raise_z.assert_not_called()

    def test_status_exposes_the_purge_spot_for_macros(self):
        self.board.attached_tool_from_pins = lambda: 1
        status = self.board.get_status()
        self.assertEqual(
            {k: status[k] for k in ('purge_x', 'purge_y', 'prep_approach_x',
                                    'prep_approach_y', 'purge_retract',
                                    'travel_speed')},
            {'purge_x': 276.5, 'purge_y': 257., 'prep_approach_x': 250.,
             'prep_approach_y': 250., 'purge_retract': 5.,
             'travel_speed': 600.})


class NarrowOnlyConfig:
    """getfloat with Klipper's minval/maxval checks, for window settings."""

    def __init__(self, **values):
        self.values = values

    def getfloat(self, name, default, minval=None, maxval=None, **kwargs):
        value = self.values.get(name, default)
        if minval is not None and value < minval:
            raise RuntimeError('%s must be at least %s' % (name, minval))
        if maxval is not None and value > maxval:
            raise RuntimeError('%s must be at most %s' % (name, maxval))
        return value


class Creator5PurgeWipeSettingsTests(unittest.TestCase):
    """C5_PURGE_WIPE, its switch and its guard. Nothing here moves the head."""

    setUp_board = Creator5OffsetTests.setUp
    TEST_PAD = dict(X1=263., Y1=251., X2=273., Y2=257.)
    MOD_PAD = (265.5, 246., 267., 258.)

    def setUp(self):
        self.setUp_board()
        board = self.board
        # T3 sits 1.33 mm further back than the others, to test the Y limit
        board.measurements = [[15.8, 213.899, 1.4] for _ in range(3)] + [
            [15.8, 215.229, 1.4]]
        toolhead = mock.Mock()
        toolhead.get_status.return_value = {
            'axis_minimum': (-2., -5., -10., 0.),
            'axis_maximum': (310., 260., 270., 0.)}
        self.saved = types.SimpleNamespace(allVariables={})
        self.objects = {'toolhead': toolhead, 'save_variables': self.saved}
        board.printer.lookup_object.side_effect = (
            lambda name, default=None: self.objects.get(name, default))
        board.gcode = mock.Mock()
        board.purge_wipe_switch = MODULE.Creator5MiscSwitch(
            board.printer, board.gcode, 'purge_wipe', False,
            can_enable=board._purge_wipe_problem)

    def _saved_lines(self):
        return [c.args[0] for c in
                self.board.gcode.run_script_from_command.call_args_list]

    def test_switch_is_off_by_default_and_turns_on_with_the_mod_pad(self):
        switch = self.board.purge_wipe_switch
        self.board.printer.add_object.assert_called_once_with(
            'output_pin purge_wipe', switch)
        self.assertEqual(switch.get_status(0.), {'value': 0.})
        # Nothing saved: the pad it ships with
        self.assertEqual(self.board.purge_wipe_corners, self.MOD_PAD)
        self.assertEqual((self.board.purge_wipe_passes,
                          self.board.purge_wipe_speed), (25, 4500.))
        switch.cmd_set(GCmd(VALUE=1))
        self.assertEqual(switch.get_status(0.), {'value': 1.})
        self.assertEqual(self._saved_lines(),
                         ['SAVE_VARIABLE VARIABLE=c5_purge_wipe VALUE=1'])
        # Off is always allowed
        command = GCmd(VALUE=0)
        switch.cmd_set(command)
        self.assertEqual(command.message, 'Creator 5 purge_wipe disabled')

    def test_switch_refuses_on_when_the_pad_fails_the_guard(self):
        # Tool offsets that push the mod pad's back edge past Y260
        self.board.measurements[3][1] = 213.899 + 2.5
        with self.assertRaisesRegex(RuntimeError, r'^Pad too far back: T3 '
                                    r'would reach Y260\.5, past Y260\.$'):
            self.board.purge_wipe_switch.cmd_set(GCmd(VALUE=1))
        self.assertFalse(self.board.purge_wipe_switch.enabled)
        self.assertEqual(self._saved_lines(), [])

    def test_switch_refuses_on_when_saved_corners_no_longer_pass(self):
        self.board.cmd_purge_wipe(GCmd(**self.TEST_PAD))
        # The purge spot was moved onto the pad after the corners were saved
        self.board.purge_x, self.board.purge_y = 268., 254.
        with self.assertRaisesRegex(RuntimeError,
                                    'Pad too close to the purge spot'):
            self.board.purge_wipe_switch.cmd_set(GCmd(VALUE=1))
        self.assertFalse(self.board.purge_wipe_switch.enabled)

    def test_test_pad_is_saved_with_save_variable(self):
        command = GCmd(**self.TEST_PAD)
        self.board.cmd_purge_wipe(command)
        self.assertEqual(self._saved_lines(), [
            'SAVE_VARIABLE VARIABLE=c5_purge_wipe_x1 VALUE=263.0',
            'SAVE_VARIABLE VARIABLE=c5_purge_wipe_y1 VALUE=251.0',
            'SAVE_VARIABLE VARIABLE=c5_purge_wipe_x2 VALUE=273.0',
            'SAVE_VARIABLE VARIABLE=c5_purge_wipe_y2 VALUE=257.0'])
        self.assertEqual(self.board.purge_wipe_corners,
                         (263., 251., 273., 257.))
        self.assertIn('Pad: X263 Y251 to X273 Y257 (10 x 6 mm), wipes along X',
                      command.message)
        self.assertNotIn('Not wiping', command.message)

    def test_no_arguments_prints_the_values_and_saves_nothing(self):
        command = GCmd()
        self.board.cmd_purge_wipe(command)
        self.assertEqual(command.message.splitlines(), [
            'Purge wipe: OFF',
            'Pad: X265.5 Y246 to X267 Y258 (1.5 x 12 mm), wipes along Y',
            'Passes: 25, speed: 4500 mm/min, fan first: 2 s',
            'Allowed area: X263-276, Y251 or more (Y246 or more within '
            'X264-267)'])
        self.assertEqual(self._saved_lines(), [])
        self.board.cmd_purge_wipe(GCmd(**self.TEST_PAD))
        self.board.gcode.run_script_from_command.reset_mock()
        command = GCmd()
        self.board.cmd_purge_wipe(command)
        self.assertEqual(self._saved_lines(), [])
        self.assertEqual(command.message.splitlines()[1],
                         'Pad: X263 Y251 to X273 Y257 (10 x 6 mm), '
                         'wipes along X')

    def test_corners_may_come_in_any_order(self):
        self.board.cmd_purge_wipe(GCmd(X1=273., Y1=251., X2=263., Y2=257.))
        self.assertEqual(
            self.board._purge_wipe_strokes(self.board.purge_wipe_corners, 3),
            self.board._purge_wipe_strokes((263., 251., 273., 257.), 3))

    def test_one_corner_alone_is_refused(self):
        with self.assertRaisesRegex(RuntimeError, 'Give both pad corners'):
            self.board.cmd_purge_wipe(GCmd(X1=263., Y1=251.))
        self.assertEqual(self._saved_lines(), [])

    def test_guard_refuses_unsafe_pads_and_saves_nothing(self):
        cases = (
            ((263., 251., 263.5, 257.), r'^Pad too small \(0\.5 x 6 mm\)\. Use '
                                        'two opposite corners: the pad needs '
                                        '2 mm or more one way and 1 mm or '
                                        r'more the other\.$'),
            ((263., 251., 273., 251.), r'Pad too small \(10 x 0 mm\)'),
            # Narrow is fine, but not short both ways
            ((263., 251., 264.5, 252.5), r'Pad too small \(1\.5 x 1\.5 mm\)'),
            ((262., 251., 270., 257.), r'^Pad too far left: X262 is over the '
                                       r'bed\. Keep both X corners between 263 '
                                       r'and 276\.$'),
            ((265., 251., 277., 257.), r'^Pad too far right: X277 hits the back '
                                       r'wall\. Keep both X corners between 263 '
                                       r'and 276\.$'),
            ((263., 250., 270., 256.), r'^Pad too close to the docks: Y250 hits '
                                       r'the docked T3\. Keep both Y corners at '
                                       r'251 or more \(246 or more within '
                                       r'X264-267\)\.$'),
            # The mod's strip: only within X264-267, and not past Y246
            ((264., 245., 266., 257.), r'^Pad too close to the docks: Y245'),
            ((263., 246., 266., 257.), r'^Pad too close to the docks: Y246'),
            ((265.5, 246., 267.5, 257.), r'^Pad too close to the docks: Y246'),
            ((263., 252., 270., 259.), r'^Pad too far back: T3 would reach '
                                       r'Y260\.33, past Y260\.$'),
            ((270., 251., 275., 256.), r'^Pad too close to the purge spot '
                                       r'\(X276\.5 Y257\)\. Keep it 3 mm '
                                       r'away\.$'),
        )
        for corners, message in cases:
            with self.subTest(corners=corners):
                self.board.gcode.run_script_from_command.reset_mock()
                with self.assertRaisesRegex(RuntimeError, message):
                    self.board.cmd_purge_wipe(GCmd(**dict(zip(
                        ('X1', 'Y1', 'X2', 'Y2'), corners))))
                self.assertEqual(self._saved_lines(), [])
                self.assertEqual(self.board.purge_wipe_corners, self.MOD_PAD)

    def test_mod_pad_is_accepted(self):
        for corners in (self.MOD_PAD, (267., 258., 265.5, 246.),
                        (264., 246., 267., 257.), (264., 246., 266., 250.)):
            with self.subTest(corners=corners):
                self.board.cmd_purge_wipe(GCmd(**dict(zip(
                    ('X1', 'Y1', 'X2', 'Y2'), corners))))
                self.assertEqual(self.board.purge_wipe_corners, corners)
        # A narrower window moves the strip with it
        self.board._read_purge_wipe_window(NarrowOnlyConfig(
            purge_wipe_min_y=252.))
        with self.assertRaisesRegex(RuntimeError, r'Y246 hits the docked T3\. '
                                    r'Keep both Y corners at 252 or more '
                                    r'\(247 or more within X264-267\)'):
            self.board.cmd_purge_wipe(GCmd(X1=265.5, Y1=246., X2=267.,
                                           Y2=258.))

    def test_pad_at_the_window_edges_is_accepted(self):
        # Y258.67 + T3's 1.33 = Y260, the limit; X263 is the left edge
        self.board.cmd_purge_wipe(GCmd(X1=263., Y1=251., X2=272., Y2=258.67))
        self.assertEqual(self.board.purge_wipe_corners,
                         (263., 251., 272., 258.67))

    def test_guard_checks_the_whole_path_for_every_tool(self):
        # A narrower X axis: the pad fits, but the purge spot at the start of
        # the path doesn't
        self.objects['toolhead'].get_status.return_value = {
            'axis_minimum': (-2., -5., -10., 0.),
            'axis_maximum': (276., 260., 270., 0.)}
        with self.assertRaisesRegex(
                RuntimeError,
                r'^Wipe path out of range for T0 at X276\.5 Y257\.$'):
            self.board.cmd_purge_wipe(GCmd(**self.TEST_PAD))
        self.assertEqual(self.board.purge_wipe_corners, self.MOD_PAD)

    def test_window_settings_can_narrow_but_not_widen(self):
        board = self.board
        board._read_purge_wipe_window(NarrowOnlyConfig())
        self.assertEqual((board.purge_wipe_min_x, board.purge_wipe_max_x,
                          board.purge_wipe_min_y), (263., 276., 251.))
        board._read_purge_wipe_window(NarrowOnlyConfig(
            purge_wipe_min_x=264., purge_wipe_max_x=275.,
            purge_wipe_min_y=252.))
        self.assertEqual((board.purge_wipe_min_x, board.purge_wipe_max_x,
                          board.purge_wipe_min_y), (264., 275., 252.))
        for name, value in (('purge_wipe_min_x', 262.),
                            ('purge_wipe_max_x', 277.),
                            ('purge_wipe_min_y', 250.)):
            with self.subTest(name=name):
                with self.assertRaisesRegex(RuntimeError, name):
                    board._read_purge_wipe_window(
                        NarrowOnlyConfig(**{name: value}))
        # A narrowed window applies to saved corners
        board._read_purge_wipe_window(NarrowOnlyConfig(purge_wipe_min_x=265.))
        with self.assertRaisesRegex(RuntimeError,
                                    'Pad too far left: X263 is over the bed. '
                                    'Keep both X corners between 265 and 276'):
            board.cmd_purge_wipe(GCmd(**self.TEST_PAD))

    def test_passes_round_up_to_odd_and_speed_saves_alone(self):
        command = GCmd(PASSES=4, SPEED=3000.)
        self.board.cmd_purge_wipe(command)
        self.assertEqual(self._saved_lines(), [
            'SAVE_VARIABLE VARIABLE=c5_purge_wipe_passes VALUE=5',
            'SAVE_VARIABLE VARIABLE=c5_purge_wipe_speed VALUE=3000.0'])
        self.assertEqual(command.messages[0], 'Passes set to 5 (must be odd).')
        self.assertEqual((self.board.purge_wipe_passes,
                          self.board.purge_wipe_speed), (5, 3000.))
        self.assertEqual(self.board.purge_wipe_corners, self.MOD_PAD)

    def test_test_pad_strokes_cover_the_pad_and_end_nearest_the_purge_spot(self):
        strokes = self.board._purge_wipe_strokes((263., 251., 273., 257.), 3)
        self.assertEqual(strokes, [(263., 251.), (273., 251.),
                                   (273., 254.), (263., 254.),
                                   (263., 257.), (273., 257.)])
        # Ends at the pad's corner nearest the purge spot at X276.5 Y257
        self.assertEqual(strokes[-1], (273., 257.))

    def test_long_pad_along_y_strokes_along_y(self):
        strokes = self.board._purge_wipe_strokes((264., 251., 268., 257.), 3)
        self.assertEqual(strokes, [(264., 251.), (264., 257.),
                                   (266., 257.), (266., 251.),
                                   (268., 251.), (268., 257.)])
        # Square pads stroke along X
        square = self.board._purge_wipe_strokes((263., 251., 269., 257.), 1)
        self.assertEqual(square, [(263., 254.), (269., 254.)])

    def test_mod_pad_strokes_cover_the_whole_pad(self):
        strokes = self.board._purge_wipe_strokes(self.MOD_PAD, 25)
        # 25 strokes along Y, each 1/16 mm further across, X265.5 to X267
        self.assertEqual(len(strokes), 50)
        lines = [x for x, _ in strokes[::2]]
        self.assertEqual(lines, sorted(lines))
        self.assertEqual((lines[0], lines[-1]), (265.5, 267.))
        self.assertTrue(all(abs(b - a - 1. / 16.) < 1e-9
                            for a, b in zip(lines, lines[1:])))
        # Edge to edge: Y246 to Y258, starting at the end away from the spot
        self.assertEqual(strokes[:2], [(265.5, 246.), (265.5, 258.)])
        self.assertEqual(set(y for _, y in strokes), {246., 258.})
        # Ends at the pad's corner nearest the purge spot
        self.assertEqual(strokes[-2:], [(267., 246.), (267., 258.)])

    def test_saved_values_load_at_ready(self):
        self.saved.allVariables.update({
            'c5_purge_wipe_x1': 263., 'c5_purge_wipe_y1': 251,
            'c5_purge_wipe_x2': 273., 'c5_purge_wipe_y2': 257.,
            'c5_purge_wipe_passes': 4, 'c5_purge_wipe_speed': 4000.})
        self.board._load_purge_wipe()
        self.assertEqual(self.board.purge_wipe_corners,
                         (263., 251., 273., 257.))
        self.assertEqual((self.board.purge_wipe_passes,
                          self.board.purge_wipe_speed), (5, 4000.))

    def test_partial_or_broken_saved_values_are_ignored(self):
        self.saved.allVariables.update({
            'c5_purge_wipe_x1': 263., 'c5_purge_wipe_y1': 251.,
            'c5_purge_wipe_x2': True, 'c5_purge_wipe_y2': 257.,
            'c5_purge_wipe_passes': 0, 'c5_purge_wipe_speed': float('nan')})
        self.board._load_purge_wipe()
        self.assertEqual(self.board.purge_wipe_corners, self.MOD_PAD)
        self.assertEqual((self.board.purge_wipe_passes,
                          self.board.purge_wipe_speed), (25, 4500.))

    def test_status_exposes_the_wipe_settings(self):
        self.board.attached_tool_from_pins = lambda: 1
        keys = ('purge_wipe_x1', 'purge_wipe_y1', 'purge_wipe_x2',
                'purge_wipe_y2', 'purge_wipe_passes', 'purge_wipe_speed',
                'purge_wipe_min_x', 'purge_wipe_max_x', 'purge_wipe_min_y')
        status = self.board.get_status()
        self.assertEqual([status[k] for k in keys],
                         [265.5, 246., 267., 258., 25, 4500., 263., 276.,
                          251.])
        self.board.cmd_purge_wipe(GCmd(**self.TEST_PAD))
        status = self.board.get_status()
        self.assertEqual([status[k] for k in keys],
                         [263., 251., 273., 257., 25, 4500., 263., 276., 251.])


class Creator5PurgeWipeMotionTests(unittest.TestCase):
    """The wipe inside C5_TOOL_PURGE, and C5_PURGE_WIPE_TRACE."""

    setUp_board = Creator5OffsetTests.setUp
    PAD = (263., 251., 273., 257.)
    # The test pad: start at the corner away from the purge spot, cover the
    # whole pad, then back to the purge spot
    STROKES = ['G1 X263.0000 Y251.0000 F3000', 'G1 X273.0000 Y251.0000 F5000',
               'G1 X273.0000 Y254.0000 F5000', 'G1 X263.0000 Y254.0000 F5000',
               'G1 X263.0000 Y257.0000 F5000', 'G1 X273.0000 Y257.0000 F5000',
               'G1 X276.5000 Y257.0000 F3000']
    FAN_ON = ['SET_FAN_SPEED FAN=fanM106 SPEED=1', 'G4 P2000']
    FAN_BACK = 'SET_FAN_SPEED FAN=fanM106 SPEED=0.500'

    def setUp(self):
        self.setUp_board()
        self.board.gcode = mock.Mock()
        self.switch = MODULE.Creator5MiscSwitch(
            self.board.printer, self.board.gcode, 'purge_wipe', False,
            can_enable=self.board._purge_wipe_problem)

    def _fixture(self, state, position=(276.5, 257., 5.4), wipe=True, fan=.5,
                 tool=1):
        board = self.board
        stats = mock.Mock()
        stats.get_status.return_value = {'state': state}
        heater = mock.Mock()
        heater.get_status.return_value = {'can_extrude': True}
        gcode_move = mock.Mock()
        gcode_move.get_status.return_value = {
            'homing_origin': (0., 0., 1., 0.),
            'gcode_position': list(position) + [0.]}
        toolhead = mock.Mock()
        self.limits = {'homed_axes': 'xyz',
                       'axis_minimum': (-2., -5., -10., 0.),
                       'axis_maximum': (310., 260., 270., 0.)}
        toolhead.get_status.return_value = self.limits
        self.objects = {'print_stats': stats, 'extruder1': heater,
                        'gcode_move': gcode_move, 'toolhead': toolhead}
        if fan is not None:
            part_fan = mock.Mock()
            part_fan.get_status.return_value = {'speed': fan, 'rpm': None}
            self.objects['fan_generic fanM106'] = part_fan
        board.printer.lookup_object.side_effect = (
            lambda name, default=None: self.objects.get(name, default))
        board._preflight = mock.Mock(return_value=([], [], tool))
        board._with_motion = lambda gcmd, operation: operation()
        board.cmd_verify_nozzle_z = mock.Mock()
        board._raise_z = mock.Mock()
        board._run = mock.Mock()
        board.purge_wipe_switch = self.switch
        board.purge_wipe_corners = self.PAD
        board.purge_wipe_passes, board.purge_wipe_speed = 3, 5000.
        self.switch.enabled = wipe
        return board

    def _lines(self):
        return [c.args[0] for c in self.board._run.call_args_list]

    def test_switch_off_purges_exactly_as_without_the_wipe(self):
        for state, position in (('paused', (276.5, 257., 5.4)),
                                ('paused', (120., 80., 1.4)),
                                ('standby', (120., 80., 1.4))):
            with self.subTest(state=state, position=position):
                board = self._fixture(state, position, wipe=False)
                off = GCmd(LENGTH=20.)
                board.cmd_purge(off)
                lines = self._lines()
                board = self._fixture(state, position)
                board.purge_wipe_switch = None   # Kalico before the wipe
                before = GCmd(LENGTH=20.)
                board.cmd_purge(before)
                self.assertEqual(lines, self._lines())
                self.assertEqual(off.messages, before.messages)
                self.assertFalse([line for line in lines if 'FAN' in line])

    def test_paused_purge_wipes_after_the_retract(self):
        board = self._fixture('paused')
        board.cmd_purge(GCmd(LENGTH=20.))
        lines = self._lines()
        self.assertEqual(
            lines[lines.index('G1 E-5 F1200'):],
            ['G1 E-5 F1200', 'M400'] + self.FAN_ON + self.STROKES
            + [self.FAN_BACK, 'RESTORE_GCODE_STATE NAME=C5_PURGE_PREP'])
        # Paused at Z5.4: no Z move at all
        self.assertFalse([line for line in lines
                          if line.startswith('G1') and 'Z' in line])
        board._raise_z.assert_not_called()

    def test_idle_purge_wipes_at_purge_z(self):
        board = self._fixture('standby', position=(276.5, 257., 8.))
        board.cmd_purge(GCmd(LENGTH=20.))
        lines = self._lines()
        self.assertLess(lines.index('G1 Z8.0000 F600'),
                        lines.index(self.STROKES[0]))
        self.assertEqual([line for line in lines if 'Z' in line],
                         ['G1 Z8.0000 F600'])
        self.assertEqual(lines[-len(self.STROKES) - 2:-2], self.STROKES)

    def test_nozzle_under_2_mm_lowers_the_bed_to_z2_first(self):
        board = self._fixture('paused', position=(276.5, 257., 1.4))
        board.cmd_purge(GCmd(LENGTH=20.))
        lines = self._lines()
        self.assertEqual([line for line in lines if 'Z' in line],
                         ['G1 Z2.0000 F600'])
        self.assertEqual(lines.index('G1 Z2.0000 F600'),
                         lines.index('M400') + 1)

    def test_failed_guard_skips_the_wipe_and_keeps_the_purge(self):
        board = self._fixture('paused')
        self.limits['axis_maximum'] = (310., 255., 270., 0.)
        command = GCmd(LENGTH=20.)
        board.cmd_purge(command)
        self.assertIn('Not wiping: Pad too far back: T0 would reach Y257, '
                      'past Y255.', command.messages)
        lines = self._lines()
        self.assertIn('G1 E20.000 F180', lines)
        self.assertEqual(lines[-3:], ['G1 E-5 F1200', 'M400',
                                      'RESTORE_GCODE_STATE NAME=C5_PURGE_PREP'])

    def test_status_says_whether_the_last_purge_wiped(self):
        # RESUME's fan blast reads this after the purge
        def wiped(**kwargs):
            board = self._fixture('paused', **kwargs)
            board.attached_tool_from_pins = lambda: 1
            board.cmd_purge(GCmd(LENGTH=20.))
            return board.get_status()['purge_wiped']
        self.assertFalse(self.board.get_status()['purge_wiped'])
        self.assertTrue(wiped())
        # Each purge starts over: off, or the guard failing, is not a wipe
        self.assertFalse(wiped(wipe=False))
        self.assertTrue(wiped())
        self.limits['axis_maximum'] = (310., 255., 270., 0.)
        self.board.cmd_purge(GCmd(LENGTH=20.))
        self.assertFalse(self.board.get_status()['purge_wiped'])

    def test_a_failed_wipe_is_not_counted_as_wiped(self):
        board = self._fixture('paused')
        board.attached_tool_from_pins = lambda: 1
        board.purge_wiped = True

        def run(line):
            if line == self.STROKES[2]:
                raise RuntimeError('Move out of range')
        board._run.side_effect = run
        with self.assertRaises(RuntimeError):
            board.cmd_purge(GCmd(LENGTH=20.))
        self.assertFalse(board.get_status()['purge_wiped'])

    def test_fan_comes_back_when_a_stroke_fails(self):
        board = self._fixture('paused')

        def run(line):
            if line == self.STROKES[2]:
                raise RuntimeError('Move out of range')
        board._run.side_effect = run
        with self.assertRaisesRegex(RuntimeError, 'Move out of range'):
            board.cmd_purge(GCmd(LENGTH=20.))
        self.assertEqual(self._lines()[-2:], [
            self.FAN_BACK, 'RESTORE_GCODE_STATE NAME=C5_PURGE_PREP'])

    def test_without_the_part_fan_it_still_wipes(self):
        board = self._fixture('paused', fan=None)
        board.cmd_purge(GCmd(LENGTH=20.))
        lines = self._lines()
        self.assertFalse([line for line in lines if 'FAN' in line])
        self.assertEqual(lines[-len(self.STROKES) - 1:-1], self.STROKES)

    def test_trace_runs_the_whole_trip_slowly_with_no_purge_or_fan(self):
        # The switch may be off: the trace is how a pad is checked first.
        # No Z move: the bed only goes down (_raise_z, to safe_z), never up
        # to purge_z.
        board = self._fixture('standby', position=(120., 80., 8.), wipe=False)
        toolhead = self.objects['toolhead']
        # Where the carriage is when it leaves: back at the purge spot
        toolhead.get_position.return_value = [276.5, 257., 8., 0.]
        command = GCmd()
        board.cmd_purge_wipe_trace(command)
        # Out of the bucket like any other purge: 5 mm along X first
        toolhead.manual_move.assert_called_once_with([271.5, None, None], 50.)
        slow = [line.rsplit(' F', 1)[0] + ' F600' for line in self.STROKES]
        self.assertEqual(self._lines(), [
            'SAVE_GCODE_STATE NAME=C5_PURGE_WIPE_TRACE', 'G90',
            'G1 X250.0000 F6000', 'G1 Y250.0000 F6000',
            'G1 X276.5000 Y257.0000 F3000'] + slow + [
            'G1 X250.0000 Y250.0000 F6000',
            'RESTORE_GCODE_STATE NAME=C5_PURGE_WIPE_TRACE'])
        self.assertEqual(board._raise_z.call_count, 3)
        self.assertEqual(command.messages,
                         ['Tracing the wipe path slowly, no purge'])

    def test_trace_refuses_and_does_not_move(self):
        cases = (
            (dict(state='printing'), 'Not while printing.'),
            (dict(state='paused'), 'Not while printing.'),
            (dict(state='standby', tool=None), 'Pick up a tool first.'),
            (dict(state='standby', pad=(270., 251., 275., 256.)),
             'Pad too close to the purge spot (X276.5 Y257). Keep it 3 mm '
             'away.'),
        )
        for case, message in cases:
            with self.subTest(**case):
                case = dict(case)
                pad = case.pop('pad', self.PAD)
                board = self._fixture(position=(120., 80., 8.), **case)
                board.purge_wipe_corners = pad
                with self.assertRaises(RuntimeError) as caught:
                    board.cmd_purge_wipe_trace(GCmd())
                self.assertEqual(str(caught.exception), message)
                board._run.assert_not_called()

    def test_mod_pad_goes_in_down_x264_and_ends_at_the_purge_spot(self):
        # Through Y251 (the measured area), never across to the strip
        board = self._fixture('paused')
        board.purge_wipe_corners = (264., 246., 266., 257.)
        board.purge_wipe_passes, board.purge_wipe_speed = 25, 4500.
        board.cmd_purge(GCmd(LENGTH=20.))
        lines = self._lines()
        moves = lines[lines.index('G4 P2000') + 1:-2]
        self.assertEqual(moves[:3], ['G1 X264.0000 Y251.0000 F3000',
                                     'G1 X264.0000 Y246.0000 F3000',
                                     'G1 X264.0000 Y257.0000 F4500'])
        # In, 50 points for 25 strokes, back to the purge spot
        self.assertEqual(len(moves), 52)
        self.assertEqual(moves[-2:], ['G1 X266.0000 Y257.0000 F4500',
                                      'G1 X276.5000 Y257.0000 F3000'])
        self.assertEqual(lines[-2:], [self.FAN_BACK,
                                      'RESTORE_GCODE_STATE NAME=C5_PURGE_PREP'])

    def test_strip_pad_that_ends_in_the_strip_comes_back_up_x265(self):
        board = self._fixture('paused')
        board.purge_wipe_corners = (264., 246., 266., 250.)
        board.purge_wipe_passes = 1
        board.cmd_purge(GCmd(LENGTH=20.))
        lines = self._lines()
        self.assertEqual(lines[lines.index('G4 P2000') + 1:-2], [
            'G1 X265.0000 Y251.0000 F3000', 'G1 X265.0000 Y246.0000 F3000',
            'G1 X265.0000 Y250.0000 F5000', 'G1 X265.0000 Y251.0000 F5000',
            'G1 X276.5000 Y257.0000 F3000'])


class Creator5PurgeWipeShapeAccelTests(unittest.TestCase):
    """Circle wipe, wipe acceleration and C5_PURGE_WIPE_NOW."""

    setUp_board = Creator5OffsetTests.setUp
    PAD = (264., 246., 267., 257.)   # 3 x 11 mm, along Y
    setUp = Creator5PurgeWipeMotionTests.setUp
    _fixture = Creator5PurgeWipeMotionTests._fixture
    _lines = Creator5PurgeWipeMotionTests._lines

    def _circle(self, board, diameter=5., loops=2):
        board.purge_x, board.purge_y = 276., 257.
        board.purge_wipe_shape = 'circle'
        board.purge_wipe_diameter, board.purge_wipe_loops = diameter, loops
        return board._purge_wipe_path(self.PAD, 3)

    def test_circle_is_capped_to_the_pad_width_and_stays_on_it(self):
        board = self._fixture('standby')
        points = self._circle(board)
        xs = [x for x, _ in points]
        ys = [y for _, y in points]
        # 5 mm asked, 3 mm pad: radius 1.5 about the pad's middle X
        self.assertAlmostEqual(min(xs), 264.)
        self.assertAlmostEqual(max(xs), 267.)
        self.assertGreaterEqual(min(ys), 246. - 1e-6)
        self.assertLessEqual(max(ys), 257. + 1e-6)
        self.assertEqual(len(points),
                         2 * MODULE.PURGE_WIPE_CIRCLE_SEGMENTS + 1)

    def test_circle_walks_from_the_far_end_to_the_purge_spot_end(self):
        board = self._fixture('standby')
        points = self._circle(board, diameter=3., loops=4)
        # Purge spot is at Y257: start at Y246 + r, finish at Y257 - r
        self.assertAlmostEqual(points[0][1], 247.5)
        self.assertAlmostEqual(points[-1][1], 255.5)

    def test_circle_passes_the_guard(self):
        board = self._fixture('standby')
        board.purge_x, board.purge_y = 276., 257.
        board.purge_wipe_shape = 'circle'
        board.purge_wipe_diameter, board.purge_wipe_loops = 5., 3
        board.purge_wipe_corners = self.PAD
        board.measurements = [[15.8, 213.899, 1.4] for _ in range(4)]
        self.assertIsNone(board._purge_wipe_problem())

    def test_accel_is_set_for_the_wipe_and_put_back(self):
        board = self._fixture('paused')
        self.limits['max_accel'] = 20000.
        board.purge_wipe_accel = 8000.
        board.cmd_purge(GCmd(LENGTH=20.))
        lines = self._lines()
        start = lines.index('SET_VELOCITY_LIMIT ACCEL=8000')
        back = lines.index('SET_VELOCITY_LIMIT ACCEL=20000')
        self.assertLess(start, back)
        # Every wipe move runs at the wipe accel
        moves = [i for i, line in enumerate(lines) if line.startswith('G1 X')]
        self.assertTrue(all(start < i < back for i in moves))

    def test_no_accel_set_leaves_the_accel_alone(self):
        board = self._fixture('paused')
        board.cmd_purge(GCmd(LENGTH=20.))
        self.assertFalse([line for line in self._lines()
                          if 'SET_VELOCITY_LIMIT' in line])

    def test_wipe_now_wipes_at_the_purge_spot_only(self):
        board = self._fixture('printing', position=(276.5, 257., 5.4))
        board.purge_x, board.purge_y = 276.5, 257.
        board.measurements = [[15.8, 213.899, 1.4] for _ in range(4)]
        board.purge_wipe_corners = (263., 251., 273., 257.)
        command = GCmd()
        board.cmd_purge_wipe_now(command)
        self.assertEqual(self._lines(),
                         Creator5PurgeWipeMotionTests.FAN_ON
                         + Creator5PurgeWipeMotionTests.STROKES
                         + [Creator5PurgeWipeMotionTests.FAN_BACK])
        board = self._fixture('printing', position=(120., 80., 5.4))
        board.purge_x, board.purge_y = 276.5, 257.
        command = GCmd()
        board.cmd_purge_wipe_now(command)
        self.assertEqual(self._lines(), [])
        self.assertEqual(command.messages,
                         ['Not wiping: not at the purge spot'])

    def test_fan_time_sets_the_dwell_before_the_wipe(self):
        board = self._fixture('paused')
        board.purge_wipe_fan_seconds = 1.5
        board.cmd_purge(GCmd(LENGTH=20.))
        lines = self._lines()
        fan = lines.index('SET_FAN_SPEED FAN=fanM106 SPEED=1')
        self.assertEqual(lines[fan + 1], 'G4 P1500')
        board = self._fixture('paused')
        board.purge_wipe_fan_seconds = 0.
        board.cmd_purge(GCmd(LENGTH=20.))
        self.assertFalse([line for line in self._lines()
                          if line.startswith('G4')])

    def test_wipe_now_does_nothing_with_the_switch_off(self):
        board = self._fixture('printing', wipe=False)
        command = GCmd()
        board.cmd_purge_wipe_now(command)
        self.assertEqual((self._lines(), command.messages), ([], []))


class Creator5PurgeWipeShapeSettingsTests(unittest.TestCase):
    """C5_PURGE_WIPE SHAPE/DIAMETER/LOOPS/ACCEL, saved and reloaded."""

    setUp_board = Creator5OffsetTests.setUp
    setUp = Creator5PurgeWipeSettingsTests.setUp
    _saved_lines = Creator5PurgeWipeSettingsTests._saved_lines

    def test_saves_circle_settings_and_accel(self):
        command = GCmd(SHAPE='circle', DIAMETER=5., LOOPS=15, ACCEL=8000.)
        self.board.cmd_purge_wipe(command)
        self.assertEqual(self._saved_lines(), [
            'SAVE_VARIABLE VARIABLE=c5_purge_wipe_shape VALUE=1',
            'SAVE_VARIABLE VARIABLE=c5_purge_wipe_diameter VALUE=5.0',
            'SAVE_VARIABLE VARIABLE=c5_purge_wipe_loops VALUE=15',
            'SAVE_VARIABLE VARIABLE=c5_purge_wipe_accel VALUE=8000.0'])
        self.assertEqual((self.board.purge_wipe_shape,
                          self.board.purge_wipe_diameter,
                          self.board.purge_wipe_loops,
                          self.board.purge_wipe_accel),
                         ('circle', 5., 15, 8000.))
        self.assertIn('Shape: circle, diameter 5 mm (at most the pad width), '
                      '15 loops, speed: 4500 mm/min, accel: 8000 mm/s^2, '
                      'fan first: 2 s',
                      command.message)

    def test_straight_means_strokes_and_accel_0_clears(self):
        self.board.purge_wipe_accel = 8000.
        self.board.purge_wipe_shape = 'circle'
        command = GCmd(SHAPE='STRAIGHT', ACCEL=0.)
        self.board.cmd_purge_wipe(command)
        self.assertEqual((self.board.purge_wipe_shape,
                          self.board.purge_wipe_accel), ('strokes', None))
        self.assertIn('Passes: 25, speed: 4500 mm/min, fan first: 2 s\n',
                      command.message)

    def test_fan_time_is_saved_and_shown(self):
        command = GCmd(FAN_TIME=4.)
        self.board.cmd_purge_wipe(command)
        self.assertEqual(self._saved_lines(), [
            'SAVE_VARIABLE VARIABLE=c5_purge_wipe_fan_time VALUE=4.0'])
        self.assertEqual(self.board.purge_wipe_fan_seconds, 4.)
        self.assertIn('fan first: 4 s', command.message)
        self.saved.allVariables.update({'c5_purge_wipe_fan_time': 1.5})
        self.board._load_purge_wipe()
        self.assertEqual(self.board.purge_wipe_fan_seconds, 1.5)

    def test_bad_shape_is_refused(self):
        with self.assertRaises(RuntimeError):
            self.board.cmd_purge_wipe(GCmd(SHAPE='zigzag'))
        self.assertEqual(self._saved_lines(), [])

    def test_saved_settings_load_and_bad_ones_are_ignored(self):
        self.saved.allVariables.update({
            'c5_purge_wipe_shape': 1, 'c5_purge_wipe_diameter': 4.,
            'c5_purge_wipe_loops': 20, 'c5_purge_wipe_accel': 6000.})
        self.board._load_purge_wipe()
        self.assertEqual((self.board.purge_wipe_shape,
                          self.board.purge_wipe_diameter,
                          self.board.purge_wipe_loops,
                          self.board.purge_wipe_accel),
                         ('circle', 4., 20, 6000.))
        self.saved.allVariables.update({
            'c5_purge_wipe_shape': 7, 'c5_purge_wipe_diameter': 40.,
            'c5_purge_wipe_loops': 0, 'c5_purge_wipe_accel': 0})
        self.board._load_purge_wipe()
        self.assertEqual((self.board.purge_wipe_shape,
                          self.board.purge_wipe_diameter,
                          self.board.purge_wipe_loops,
                          self.board.purge_wipe_accel),
                         ('circle', 4., 20, None))


if __name__ == '__main__':
    unittest.main()
