"""Exercise Creator 5's AFC sensor callback without importing Linux-only Klippy."""

import ast
import pathlib
import types
import unittest
from unittest import mock


class AFCLaneState:
    NONE             = "None"
    ERROR            = "Error"
    LOADED           = "Loaded"
    TOOLED           = "Tooled"
    TOOL_LOADED      = "Tool Loaded"
    TOOL_LOADING     = "Tool Loading"
    TOOL_UNLOADING   = "Tool Unloading"
    HUB_LOADING      = "HUB Loading"
    EJECTING         = "Ejecting"
    CALIBRATING      = "Calibrating"
    INFINITE_RUNOUT  = "Infinite Runout"


def load_method(filename, class_name, method_name, symbols=None):
    source = pathlib.Path(__file__).resolve().parents[1] / (
        'klippy/extras' + '/' + filename)
    tree = ast.parse(source.read_text(encoding='utf-8'))
    cls = next(node for node in tree.body
               if isinstance(node, ast.ClassDef) and node.name == class_name)
    method = next(node for node in cls.body
                  if isinstance(node, ast.FunctionDef)
                  and node.name == method_name)
    namespace = {'READY': 'Ready'}
    if symbols:
        namespace.update(symbols)
    future = ast.ImportFrom(module='__future__',
                            names=[ast.alias(name='annotations')], level=0)
    exec(compile(ast.fix_missing_locations(
        ast.Module(body=[future, method], type_ignores=[])), str(source),
                 'exec'), namespace)
    return namespace[method_name]


class Creator5AfcSensorTest(unittest.TestCase):
    def test_runout_delay_switch_sets_distance_and_debounce(self):
        setter = load_method('AFC_extruder.py', 'AFCExtruder',
                             'set_creator5_runout_delay')
        source = mock.Mock()
        source.runout_distance = 592.
        source.runout_debounce_delay = .1
        source.debounce_delay = 10.
        helper = source.fila_tool_start.runout_helper
        setter(source, True)
        self.assertEqual(helper.runout_distance, 592.)
        self.assertEqual(source.debounce_button_start.debounce_delay, .1)
        self.assertTrue(source.creator5_runout_delay)
        # off: the runout fires after the old debounce, with no distance
        setter(source, False)
        self.assertEqual(helper.runout_distance, 0.)
        self.assertEqual(source.debounce_button_start.debounce_delay, 10.)
        self.assertFalse(source.creator5_runout_delay)

    def test_refill_during_the_delay_cancels_the_runout(self):
        pause = load_method('AFC_extruder.py', 'AFCExtruder',
                            '_creator5_pause_after_distance',
                            {'RunoutHelper': mock.Mock()})
        source = mock.Mock()
        helper = source.fila_tool_start.runout_helper
        helper.filament_present = True
        helper.event_delay = 3.
        source.reactor.NEVER = 9999.
        self.assertEqual(pause(source, 10.), 9999.)
        helper.reset_runout_distance_info.assert_called_once()
        self.assertEqual(helper.min_event_systime, 13.)

    def test_distance_counts_the_sensor_tools_own_extruder(self):
        position = load_method('AFC_extruder.py', 'AFCExtruder',
                               '_creator5_sensor_extruder_pos')
        source = mock.Mock()
        source.printer.lookup_object.return_value.estimated_print_time.return_value = 12.5
        source.toolhead_extruder.find_past_position.return_value = 350.
        self.assertEqual(position(source, 10.), 350.)
        source.toolhead_extruder.find_past_position.assert_called_once_with(12.5)

    def test_infinite_spool_changes_to_selected_loaded_head(self):
        runout = load_method('AFC_lane.py', 'AFCLane',
                             '_perform_creator5_infinite_runout',
                             {'MIN_PRINT_TEMP': 150.})
        source = mock.Mock(name='source')
        source.name = 'extruder'
        source.runout_lane = 'extruder2'
        source.extruder_obj.toolhead_extruder.get_heater.return_value.target_temp = 220
        source.extruder_obj.toolhead_extruder.get_heater.return_value.min_extrude_temp = 170
        target = mock.Mock(name='target')
        target.name = 'extruder2'
        target.extruder_obj.creator5_tool_index = 2
        target.extruder_obj.tool_start_state = True
        target.extruder_obj.on_shuttle.return_value = True
        heater = target.extruder_obj.toolhead_extruder.get_heater.return_value
        heater.get_name.return_value = 'extruder2'
        source.afc.lanes = {'extruder2': target}
        source.afc.error_state = False
        gcmd = mock.Mock()

        runout(source, gcmd=gcmd)

        source.afc.CHANGE_TOOL.assert_called_once_with(
            target, restore_pos=False, gcmd=gcmd)
        source.printer.lookup_object.return_value.set_temperature.assert_called_once_with(
            heater, 220)
        self.assertEqual(
            source.gcode.run_script_from_command.call_args_list,
            [mock.call('TEMPERATURE_WAIT SENSOR=extruder2 MINIMUM=220.0'),
             mock.call('AFC_SWAP_MAPPING FROM=extruder TO=extruder2')])
        target.set_tool_loaded.assert_called_once_with(
            normal_toolchange=True, gcmd=gcmd)
        source.afc.restore_pos.assert_called_once_with(
            move_z_first=False, keep_offsets=True)
        source.afc.error.pause_resume.send_resume_command.assert_called_once()

    def _runout_lane(self, runout_lane=None, backup_loaded=True):
        runout = load_method('AFC_lane.py', 'AFCLane', '_creator5_runout',
                             {'AFCLaneState': AFCLaneState})
        source = mock.Mock(name='source', runout_lane=runout_lane)
        source.name = 'extruder'
        source.extruder_obj.creator5_tool_index = 0
        backup = mock.Mock(name='backup')
        backup.name = 'extruder2'
        backup.extruder_obj.creator5_tool_index = 2
        backup.extruder_obj.tool_start_state = backup_loaded
        source.afc.lanes = {'extruder2': backup}
        source.afc.position_saved = True   # stale from an earlier change
        calls = []
        source.afc.error.pause_resume.send_pause_command.side_effect = (
            lambda: calls.append('pause'))
        source.afc.save_pos.side_effect = (
            lambda: calls.append('save %s' % source.afc.position_saved))
        return runout, source, calls

    def test_runout_with_backup_switches_without_asking(self):
        runout, source, calls = self._runout_lane('extruder2')
        runout(source)
        # stopped after the current line, then a fresh position saved
        self.assertEqual(calls, ['pause', 'save False'])
        source.gcode.run_script.assert_called_once_with(
            'C5_FILAMENT_RUNOUT TOOL=0 TO=2')
        source.set_tool_unloaded.assert_called_once_with()

    def test_runout_without_backup_asks(self):
        runout, source, calls = self._runout_lane(None)
        runout(source)
        source.gcode.run_script.assert_called_once_with(
            'PAUSE REASON=runout\nC5_FILAMENT_RUNOUT TOOL=0')

    def test_runout_with_empty_backup_asks(self):
        runout, source, calls = self._runout_lane('extruder2', backup_loaded=False)
        runout(source)
        source.gcode.run_script.assert_called_once_with(
            'PAUSE REASON=runout\nC5_FILAMENT_RUNOUT TOOL=0')

    def test_eject_tells_operator_to_use_the_cutter(self):
        load_unload_sequence = load_method('AFC_extruder.py', 'AFCExtruder',
                                           'load_unload_sequence')
        source = mock.Mock(name='source')
        source.creator5_tool_index = 2
        source.load_active = False

        load_unload_sequence(source, -100)

        source.gcode.respond_info.assert_called_once_with(
            "T2: use the cutter to remove the filament; it does not "
            "retract automatically.")
        source.logger.info.assert_not_called()
        self.assertFalse(source.load_active)

    def test_infinite_spool_refuses_below_printable_temperature(self):
        runout = load_method('AFC_lane.py', 'AFCLane',
                             '_perform_creator5_infinite_runout',
                             {'MIN_PRINT_TEMP': 150.})
        source = mock.Mock(name='source')
        source.runout_lane = 'extruder2'
        source.extruder_obj.toolhead_extruder.get_heater.return_value.target_temp = 40
        source.extruder_obj.toolhead_extruder.get_heater.return_value.min_extrude_temp = -200
        target = mock.Mock(name='target')
        target.extruder_obj.creator5_tool_index = 2
        target.extruder_obj.tool_start_state = True
        source.afc.lanes = {'extruder2': target}
        source.afc.error_state = False
        gcmd = mock.Mock()

        runout(source, target_temp=40., gcmd=gcmd)

        source.afc.error.AFC_error.assert_called_once()
        source.printer.lookup_object.return_value.set_temperature.assert_not_called()
        source.afc.CHANGE_TOOL.assert_not_called()
        source.afc.error.pause_resume.send_resume_command.assert_not_called()

    def test_infinite_spool_does_not_change_to_empty_head(self):
        runout = load_method('AFC_lane.py', 'AFCLane',
                             '_perform_creator5_infinite_runout',
                             {'MIN_PRINT_TEMP': 150.})
        source = mock.Mock(name='source')
        source.runout_lane = 'extruder2'
        target = mock.Mock(name='target')
        target.extruder_obj.creator5_tool_index = 2
        target.extruder_obj.tool_start_state = False
        source.afc.lanes = {'extruder2': target}

        runout(source, gcmd=mock.Mock())

        source.afc.CHANGE_TOOL.assert_not_called()
        source.afc.error.pause_resume.send_resume_command.assert_not_called()
        source.afc.error.AFC_error.assert_called_once()

    def test_infinite_spool_keeps_print_paused_on_swap_failure(self):
        runout = load_method('AFC_lane.py', 'AFCLane',
                             '_perform_creator5_infinite_runout',
                             {'MIN_PRINT_TEMP': 150.})
        source = mock.Mock(name='source', map='T1')
        source.name = 'extruder1'
        source.runout_lane = 'extruder3'
        source.extruder_obj.toolhead_extruder.get_heater.return_value.target_temp = 230
        source.extruder_obj.toolhead_extruder.get_heater.return_value.min_extrude_temp = 170
        target = mock.Mock(name='target')
        target.name = 'extruder3'
        target.extruder_obj.creator5_tool_index = 3
        target.extruder_obj.tool_start_state = True
        target.extruder_obj.toolhead_extruder.get_heater.return_value.get_name.return_value = 'extruder3'
        source.afc.lanes = {'extruder3': target}
        source.afc.CHANGE_TOOL.side_effect = RuntimeError('grab failed')

        runout(source, gcmd=mock.Mock())

        source.afc.error.AFC_error.assert_called_once()
        source.afc.error.pause_resume.send_resume_command.assert_not_called()
        source.gcode.run_script_from_command.assert_called_once_with(
            'TEMPERATURE_WAIT SENSOR=extruder3 MINIMUM=230.0')
        source.afc.restore_pos.assert_not_called()


    def test_standalone_print_start_skips_blocking_metadata_timer(self):
        reset = load_method('AFC.py', 'afc', '_reset_file_callback')
        afc = types.SimpleNamespace(
            enable_print_metadata=False, in_print_timer=None,
            reactor=mock.Mock(), error=mock.Mock(), gcode=mock.Mock(),
            print_data_metadata=mock.Mock(), save_vars=mock.Mock(),
            number_of_toolchanges=9, current_toolchange=4,
            print_tool_temperatures=[220])

        reset(afc)

        afc.reactor.register_timer.assert_not_called()
        afc.print_data_metadata.reset.assert_called_once_with()
        self.assertEqual(afc.number_of_toolchanges, 0)
        self.assertEqual(afc.current_toolchange, -1)
        self.assertEqual(afc.print_tool_temperatures, [])

    def test_creator5_swap_does_not_wait_twice_before_return_travel(self):
        state = types.SimpleNamespace(TOOL_DOCK='dock', TOOL_SWAP='swap',
                                      TOOL_PICKUP='pickup', IDLE='idle')
        swap = load_method('AFC_Toolchanger.py', 'AfcToolchanger',
                           'tool_swap', {'State': state})
        afc = mock.Mock()
        afc.last_gcode_position = [0., 0., 0., 0.]
        afc.gcode_move.base_position = [0., 0., 0., 0.]
        afc.gcode_move.homing_position = [0., 0., 0., 0.]
        afc.afcDeltaTime.delta_time = 1.
        unit = mock.Mock(afc=afc)
        unit.function.get_current_extruder_obj.return_value = None
        extruder = mock.Mock(creator5_tool_index=0,
                             custom_tool_swap='C5_TOOL_SELECT T=0',
                             th_extruder_name='extruder')
        lane = mock.Mock(extruder_obj=extruder)

        swap(unit, lane)

        afc.gcode.run_script_from_command.assert_called_once_with(
            'C5_TOOL_SELECT T=0')
        lane.activate_toolhead_extruder.assert_called_once_with()
        afc.function._handle_activate_extruder.assert_not_called()
        afc.toolhead.wait_moves.assert_not_called()

    def test_unused_td1_probe_is_disabled_without_moonraker_query(self):
        get_td1_present = load_method('AFC.py', 'afc', 'td1_present')
        afc = types.SimpleNamespace(enable_td1_detection=False,
                                    moonraker=mock.Mock())
        self.assertFalse(get_td1_present.fget(afc))
        afc.moonraker.check_for_td1.assert_not_called()

    def test_unused_weight_timer_is_not_started_for_standalone_tools(self):
        enable = load_method('AFC_lane.py', 'AFCLane',
                             'enable_weight_timer')
        disable = load_method('AFC_lane.py', 'AFCLane',
                              'disable_weight_timer')
        lane = types.SimpleNamespace(cb_update_weight=None,
                                     reactor=mock.Mock(), afc=mock.Mock())
        enable(lane)
        disable(lane)
        lane.reactor.update_timer.assert_not_called()
        lane.afc.save_vars.assert_not_called()

    def test_only_pin_confirmed_head_reports_idle_or_printing(self):
        state = types.SimpleNamespace(ERROR='Error', PARKED='Parked',
                                      PRINTING='Printing',
                                      TOOL_DOCK='ToolDock',
                                      TOOL_PICKUP='ToolPickup')
        status = load_method('AFC_extruder.py', 'AFCExtruder', 'get_status',
                             {'State': state})
        afc = mock.Mock()
        extruder = mock.Mock(
            creator5_tool_index=1, creator5_mount_error=None,
            lanes={}, status='Idle', afc=afc)
        extruder.on_shuttle.return_value = False
        self.assertEqual(status(extruder)['status'], 'Parked')
        afc.function.is_printing.assert_not_called()

        extruder.on_shuttle.return_value = True
        afc.function.is_printing.return_value = False
        self.assertEqual(status(extruder)['status'], 'Idle')
        afc.function.is_printing.return_value = True
        self.assertEqual(status(extruder)['status'], 'Printing')

        extruder.creator5_mount_error = 'Missing dock confirmation'
        extruder.on_shuttle.return_value = False
        self.assertEqual(status(extruder)['status'], 'Error')

    def test_prep_labels_filament_and_mount_separately(self):
        prep = load_method('AFC_Toolchanger.py', 'AfcToolchanger',
                           'system_Test')
        extruder = mock.Mock(creator5_tool_index=0, lane_loaded='extruder',
                             tool_start_state=True)
        extruder.prep_on_shuttle_check.return_value = ' parked'
        lane = mock.Mock(name='extruder', prep_state=True, load_state=True,
                         extruder_obj=extruder)
        lane.map_to_string.return_value = 'T0'
        lane.name = 'extruder'
        unit = mock.Mock()
        unit.afc.function.TcmdAssign = mock.Mock()
        prep(unit, lane, 0., '', False)
        line = unit.logger.raw.call_args.args[0]
        self.assertIn('FILAMENT PRESENT', line)
        self.assertIn('parked', line)
        self.assertNotIn('in ToolHead', line)

        lane.load_state = False
        extruder.tool_start_state = False
        extruder.prep_on_shuttle_check.return_value = ' mounted'
        prep(unit, lane, 0., '', False)
        line = unit.logger.raw.call_args.args[0]
        self.assertIn('FILAMENT ABSENT', line)
        self.assertIn('mounted', line)

    def test_filament_switch_updates_state_without_extruding(self):
        lane = mock.Mock(_afc_prep_done=True, custom_load_cmd=None)
        afc = mock.Mock()
        afc.function.is_printing.return_value = False
        extruder = types.SimpleNamespace(
            tc_unit_name='Tools', is_standalone=lambda: True,
            tc_lane=lane, tool_start_state=False, afc=afc,
            on_shuttle=lambda: True, printer=mock.Mock(state_message='Ready'),
            auto_load_on_tool_start=False, load_active=False,
            enable_standalone_purge=False,
            tool_stn=100, load_unload_sequence=mock.Mock(),
            logger=mock.Mock())

        callback = load_method('AFC_extruder.py', 'AFCExtruder',
                               'tool_start_callback')
        callback(extruder, 0., True)
        self.assertTrue(extruder.tool_start_state)
        lane.set_tool_loaded.assert_called_once_with()
        lane.set_loaded.assert_called_once_with()
        extruder.load_unload_sequence.assert_not_called()
        afc.save_vars.assert_called_once_with()

        callback(extruder, 1., False)
        lane.set_tool_unloaded.assert_called_once_with()
        lane.set_unloaded.assert_called_once_with()
        extruder.load_unload_sequence.assert_not_called()

    def test_filament_present_while_parked_does_not_mark_loaded(self):
        lane = mock.Mock(_afc_prep_done=True, custom_load_cmd=None)
        afc = mock.Mock()
        afc.function.is_printing.return_value = False
        extruder = types.SimpleNamespace(
            tc_unit_name='Tools', is_standalone=lambda: True,
            tc_lane=lane, tool_start_state=False, afc=afc,
            on_shuttle=lambda: False, printer=mock.Mock(state_message='Ready'),
            auto_load_on_tool_start=False, load_active=False,
            enable_standalone_purge=False,
            tool_stn=100, load_unload_sequence=mock.Mock(),
            logger=mock.Mock())

        callback = load_method('AFC_extruder.py', 'AFCExtruder',
                               'tool_start_callback')
        callback(extruder, 0., True)

        lane.set_tool_loaded.assert_not_called()
        lane.set_loaded.assert_not_called()
        self.assertTrue(extruder.tool_start_state)

    def _fresh_filament_extruder(self, printing=False, prep_done=True,
                                 mounted=False, standalone_purge=True):
        lane = mock.Mock(_afc_prep_done=prep_done, custom_load_cmd=None,
                         need_purge=False)
        afc = mock.Mock()
        afc.function.is_printing.return_value = printing
        return types.SimpleNamespace(
            tc_unit_name='Tools', is_standalone=lambda: True,
            tc_lane=lane, tool_start_state=False, afc=afc,
            on_shuttle=lambda: mounted,
            printer=mock.Mock(state_message='Ready'),
            auto_load_on_tool_start=False, load_active=False,
            enable_standalone_purge=standalone_purge,
            tool_stn=100, load_unload_sequence=mock.Mock(),
            logger=mock.Mock())

    def test_filament_pushed_in_without_load_marks_need_purge(self):
        # Docked or mounted, new filament without AFC's load is marked so
        # print start purges it, and the mark is saved to AFC.var.
        callback = load_method('AFC_extruder.py', 'AFCExtruder',
                               'tool_start_callback')
        for mounted in (False, True):
            with self.subTest(mounted=mounted):
                extruder = self._fresh_filament_extruder(mounted=mounted)
                callback(extruder, 0., True)
                self.assertIs(extruder.tc_lane.need_purge, True)
                extruder.afc.save_vars.assert_called_once_with()
                extruder.load_unload_sequence.assert_not_called()

    def test_filament_pushed_in_with_standalone_purge_off_is_not_marked(self):
        callback = load_method('AFC_extruder.py', 'AFCExtruder',
                               'tool_start_callback')
        extruder = self._fresh_filament_extruder(standalone_purge=False)
        callback(extruder, 0., True)
        self.assertIs(extruder.tc_lane.need_purge, False)

    def test_need_purge_not_marked_while_printing_or_before_prep(self):
        callback = load_method('AFC_extruder.py', 'AFCExtruder',
                               'tool_start_callback')
        for case in ({'printing': True, 'mounted': True},
                     {'prep_done': False}):
            with self.subTest(**case):
                extruder = self._fresh_filament_extruder(**case)
                callback(extruder, 0., True)
                self.assertIs(extruder.tc_lane.need_purge, False)
                # the switch state is still tracked
                self.assertTrue(extruder.tool_start_state)

    def test_filament_removed_leaves_need_purge_alone(self):
        callback = load_method('AFC_extruder.py', 'AFCExtruder',
                               'tool_start_callback')
        extruder = self._fresh_filament_extruder()
        extruder.tool_start_state = True
        extruder.tc_lane.need_purge = True
        callback(extruder, 0., False)
        self.assertIs(extruder.tc_lane.need_purge, True)

    def test_on_shuttle_marks_loaded_once_mounted_with_filament_already_present(self):
        on_shuttle = load_method('AFC_extruder.py', 'AFCExtruder',
                                 'on_shuttle', symbols={
                                     'AFCLaneState': AFCLaneState})
        toolchanger = mock.Mock()
        toolchanger.attached_tool_from_pins.return_value = 1
        lane = mock.Mock(tool_loaded=False, status=AFCLaneState.NONE)
        source = types.SimpleNamespace(
            creator5_tool_index=1, tool_start_state=True, tc_lane=lane,
            creator5_mount_error='stale',
            printer=mock.Mock(
                lookup_object=mock.Mock(return_value=toolchanger)))

        result = on_shuttle(source)

        self.assertTrue(result)
        lane.set_tool_loaded.assert_called_once_with()
        lane.set_loaded.assert_called_once_with()
        self.assertIsNone(source.creator5_mount_error)

    def test_on_shuttle_fixes_status_after_restart_restores_tool_loaded(self):
        # AFC_prep restores tool_loaded from saved vars on every restart but
        # deliberately leaves status at its NONE default. Confirmed live: a
        # mounted tool came back as tool_loaded=True, status="None" after a
        # restart, which Mainsail reads as "nothing to eject". The old
        # `not tool_loaded` guard never re-fired here since tool_loaded was
        # already True, so status stayed stuck at None forever. Keying off
        # status instead must catch this case too.
        on_shuttle = load_method('AFC_extruder.py', 'AFCExtruder',
                                 'on_shuttle', symbols={
                                     'AFCLaneState': AFCLaneState})
        toolchanger = mock.Mock()
        toolchanger.attached_tool_from_pins.return_value = 1
        lane = mock.Mock(tool_loaded=True, status=AFCLaneState.NONE)
        source = types.SimpleNamespace(
            creator5_tool_index=1, tool_start_state=True, tc_lane=lane,
            creator5_mount_error=None,
            printer=mock.Mock(
                lookup_object=mock.Mock(return_value=toolchanger)))

        result = on_shuttle(source)

        self.assertTrue(result)
        lane.set_tool_loaded.assert_not_called()
        lane.set_loaded.assert_called_once_with()

    def test_on_shuttle_fixes_stale_status_while_docked(self):
        # Same restart scenario, but for a docked (not mounted) tool: this
        # was also seen live as tool_loaded=True, status="None".
        on_shuttle = load_method('AFC_extruder.py', 'AFCExtruder',
                                 'on_shuttle', symbols={
                                     'AFCLaneState': AFCLaneState})
        toolchanger = mock.Mock()
        toolchanger.attached_tool_from_pins.return_value = None
        lane = mock.Mock(tool_loaded=True, status=AFCLaneState.NONE)
        source = types.SimpleNamespace(
            creator5_tool_index=1, tool_start_state=True, tc_lane=lane,
            creator5_mount_error=None,
            printer=mock.Mock(
                lookup_object=mock.Mock(return_value=toolchanger)))

        result = on_shuttle(source)

        self.assertFalse(result)
        lane.set_loaded.assert_called_once_with()
        lane.set_tool_unloaded.assert_not_called()
        lane.set_unloaded.assert_not_called()

    def test_on_shuttle_leaves_busy_lane_alone(self):
        # A lane mid-load/unload/eject/etc must not have its status stomped
        # on by this re-sync, even if tool_loaded/mounted would otherwise
        # qualify.
        on_shuttle = load_method('AFC_extruder.py', 'AFCExtruder',
                                 'on_shuttle', symbols={
                                     'AFCLaneState': AFCLaneState})
        toolchanger = mock.Mock()
        toolchanger.attached_tool_from_pins.return_value = 1
        lane = mock.Mock(tool_loaded=True,
                         status=AFCLaneState.TOOL_UNLOADING)
        source = types.SimpleNamespace(
            creator5_tool_index=1, tool_start_state=True, tc_lane=lane,
            creator5_mount_error=None,
            printer=mock.Mock(
                lookup_object=mock.Mock(return_value=toolchanger)))

        result = on_shuttle(source)

        self.assertTrue(result)
        lane.set_loaded.assert_not_called()
        lane.set_tool_loaded.assert_not_called()

    def test_on_shuttle_keeps_loaded_once_docked(self):
        # This is a standalone toolchanger: each tool keeps its own filament
        # loaded while parked, so docking must not forget lane_loaded. Only
        # an actual filament-sensor runout (tool_start_callback) should clear
        # it.
        on_shuttle = load_method('AFC_extruder.py', 'AFCExtruder',
                                 'on_shuttle', symbols={
                                     'AFCLaneState': AFCLaneState})
        toolchanger = mock.Mock()
        toolchanger.attached_tool_from_pins.return_value = None
        lane = mock.Mock(tool_loaded=True, status=AFCLaneState.TOOLED)
        source = types.SimpleNamespace(
            creator5_tool_index=1, tool_start_state=True, tc_lane=lane,
            creator5_mount_error=None,
            printer=mock.Mock(
                lookup_object=mock.Mock(return_value=toolchanger)))

        result = on_shuttle(source)

        self.assertFalse(result)
        lane.set_tool_unloaded.assert_not_called()
        lane.set_unloaded.assert_not_called()

    def test_on_shuttle_leaves_a_unit_fed_head_alone(self):
        # Fed by a unit's lane (an ACE), the head's own standalone lane must
        # not be marked loaded: it would name a lane that no longer exists
        on_shuttle = load_method('AFC_extruder.py', 'AFCExtruder',
                                 'on_shuttle', symbols={
                                     'AFCLaneState': AFCLaneState})
        toolchanger = mock.Mock()
        toolchanger.attached_tool_from_pins.return_value = 1
        lane = mock.Mock(tool_loaded=False, status=AFCLaneState.NONE)
        source = types.SimpleNamespace(
            creator5_tool_index=1, tool_start_state=True, tc_lane=lane,
            creator5_mount_error=None, no_lanes=False,
            printer=mock.Mock(
                lookup_object=mock.Mock(return_value=toolchanger)))

        self.assertTrue(on_shuttle(source))
        lane.set_tool_loaded.assert_not_called()
        lane.set_loaded.assert_not_called()

    def test_on_shuttle_downgrades_tooled_to_loaded_once_docked(self):
        # AFCLaneState.TOOLED means "mounted in the toolhead right now" --
        # Mainsail/grumpyscreen grey out Eject and swap Load->Unload based on
        # it. A docked-but-still-loaded tool is not in the toolhead, so this
        # must downgrade back to LOADED (keeping tool_loaded/lane_loaded
        # intact) rather than staying TOOLED forever.
        on_shuttle = load_method('AFC_extruder.py', 'AFCExtruder',
                                 'on_shuttle', symbols={
                                     'AFCLaneState': AFCLaneState})
        toolchanger = mock.Mock()
        toolchanger.attached_tool_from_pins.return_value = None
        lane = mock.Mock(tool_loaded=True, status=AFCLaneState.TOOLED)
        source = types.SimpleNamespace(
            creator5_tool_index=1, tool_start_state=True, tc_lane=lane,
            creator5_mount_error=None,
            printer=mock.Mock(
                lookup_object=mock.Mock(return_value=toolchanger)))

        result = on_shuttle(source)

        self.assertFalse(result)
        lane.set_loaded.assert_called_once_with()
        lane.set_tool_loaded.assert_not_called()
        lane.set_tool_unloaded.assert_not_called()
        lane.set_unloaded.assert_not_called()

    def test_on_shuttle_does_not_redowngrade_already_loaded_lane(self):
        # Once status is already LOADED (post-dock), repeated on_shuttle()
        # polls while still docked must not keep calling set_loaded() again.
        on_shuttle = load_method('AFC_extruder.py', 'AFCExtruder',
                                 'on_shuttle', symbols={
                                     'AFCLaneState': AFCLaneState})
        toolchanger = mock.Mock()
        toolchanger.attached_tool_from_pins.return_value = None
        lane = mock.Mock(tool_loaded=True, status=AFCLaneState.LOADED)
        source = types.SimpleNamespace(
            creator5_tool_index=1, tool_start_state=True, tc_lane=lane,
            creator5_mount_error=None,
            printer=mock.Mock(
                lookup_object=mock.Mock(return_value=toolchanger)))

        result = on_shuttle(source)

        self.assertFalse(result)
        lane.set_loaded.assert_not_called()

    def test_t_command_swaps_head_without_filament_change(self):
        lane = mock.Mock(extruder_obj=types.SimpleNamespace(
            creator5_tool_index=0))
        afc = types.SimpleNamespace(position_saved=False, in_toolchange=False,
                                    afcDeltaTime=mock.Mock(),
                                    _creator5_multiplex_swap_needed=lambda lane: False)
        afc.save_pos = mock.Mock(side_effect=lambda: setattr(
            afc, 'position_saved', True))
        afc.restore_pos = mock.Mock()

        change_tool = load_method('AFC.py', 'afc', 'CHANGE_TOOL')
        change_tool(afc, lane)
        lane.tool_swap.assert_called_once_with()
        afc.restore_pos.assert_called_once_with(move_z_first=False,
                                                keep_offsets=True)
        self.assertFalse(afc.in_toolchange)
        afc.afcDeltaTime.set_start_time.assert_called_once_with()
        afc.afcDeltaTime.log_total_time.assert_called_once_with(
            'Total change time:')

        lane.tool_swap.reset_mock()
        afc.restore_pos.reset_mock()
        afc.afcDeltaTime.set_start_time.reset_mock()
        afc.afcDeltaTime.log_total_time.reset_mock()
        lane.tool_swap.side_effect = RuntimeError('grab sensor failed')
        with self.assertRaisesRegex(RuntimeError, 'grab sensor failed'):
            change_tool(afc, lane)
        afc.restore_pos.assert_not_called()
        self.assertFalse(afc.in_toolchange)
        # Timing is still logged (and still useful) even when the swap fails.
        afc.afcDeltaTime.set_start_time.assert_called_once_with()
        afc.afcDeltaTime.log_total_time.assert_called_once_with(
            'Total change time:')

    def _restore_afc(self, current_z, old_offset, new_offset):
        restore = load_method('AFC.py', 'afc', 'restore_pos', {
            'round_floats': lambda value: value,
            'State': types.SimpleNamespace(RESTORING_POS='restoring',
                                           IDLE='idle'),
            'get_gcode_absolute_extrude': lambda gcode_move: True,
            'set_gcode_absolute_extrude': lambda gcode_move, value: None})
        afc = mock.Mock()
        afc.position_saved = True
        afc.z_hop = .4
        afc.last_gcode_position = [100., 100., 12. + old_offset, 50.]
        afc.homing_position = [0., 0., old_offset, 0.]
        afc.base_position = [0., 0., old_offset, 0.]
        afc.gcode_move.homing_position = [0., 0., new_offset, 0.]
        afc.gcode_move.last_position = [300., 50., current_z, 50.]
        moves = []
        afc.gcode_move.move_with_transform.side_effect = (
            lambda pos, speed: moves.append(list(pos[:3])))

        def move_z(z, label):
            afc.gcode_move.last_position[2] = z
            moves.append(['z', z])
            return z
        afc.move_z_pos.side_effect = move_z
        restore(afc, move_z_first=False, keep_offsets=True)
        return moves

    def test_toolchange_return_lifts_when_the_new_nozzle_is_lower(self):
        # T0 printing at Z12 (offset 3.03) above safe_z, so nothing was
        # raised for the change; T1's offset is 0.21 mm larger
        moves = self._restore_afc(15.03, 3.03, 3.2429)
        self.assertEqual(moves[0][0], 'z')
        self.assertAlmostEqual(moves[0][1], 12. + 3.2429 + .4)
        self.assertEqual(moves[1][:2], [100., 100.])      # XY at that height
        self.assertAlmostEqual(moves[2][2], 12. + 3.2429)  # then down

    def test_toolchange_return_keeps_a_higher_clearance(self):
        # Raised to safe travel height: no extra move before the XY return
        moves = self._restore_afc(20., 3.03, 3.2429)
        self.assertEqual(moves[0], [100., 100., 20.])
        self.assertAlmostEqual(moves[1][2], 12. + 3.2429)


if __name__ == '__main__':
    unittest.main()
