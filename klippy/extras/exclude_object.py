# Exclude moves toward and inside objects
#
# Copyright (C) 2019  Eric Callahan <arksine.code@gmail.com>
# Copyright (C) 2021  Troy Jacobson <troy.d.jacobson@gmail.com>
#
# This file may be distributed under the terms of the GNU GPLv3 license.

import json
import logging
import re

# Plain moves as slicers write them. Anything else takes the normal path.
_NUM = r"([-+.\d]+)"
SKIP_MOVE_R = re.compile(
    r"\s*(?:G[01](?=\s)|(G[23])(?=\s))"
    r"(?:\s+X{n})?(?:\s+Y{n})?(?:\s+Z{n})?"
    r"(?:\s+I{n})?(?:\s+J{n})?(?:\s+E{n})?(?:\s+F{n})?"
    r"\s*(?:;.*)?$".replace("{n}", _NUM)
)
# Lines handled between two looks at the clock
SKIP_BATCH = 32


class ExtruderState:
    # Each extruder has its own E position, so its records are kept apart
    def __init__(self, num_coord, pos_e):
        self.offset = [0.0] * num_coord
        self.max_extruded = self.max_excluded = pos_e
        self.last_extruded = self.last_excluded = pos_e
        # Retraction left to correct on this extruder's next E or XY move
        self.adj = 0.0
        # Moves were skipped since this extruder's last normal move
        self.skipped = False
        # A normal move showed how far this extruder is retracted
        self.known = False


class ExcludeObject:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.gcode = self.printer.lookup_object("gcode")
        self.gcode_move = self.printer.load_object(config, "gcode_move")
        self.arc_support = None

        if not config.getboolean("enable_exclude_object", True):
            return

        self.printer.register_event_handler(
            "klippy:connect", self._handle_connect
        )
        self.printer.register_event_handler(
            "virtual_sdcard:reset_file", self._reset_file
        )
        self.next_transform = None
        self.last_position_extruded = [0.0, 0.0, 0.0, 0.0]
        self.last_position_excluded = [0.0, 0.0, 0.0, 0.0]

        self._reset_state()
        self.gcode.register_command(
            "EXCLUDE_OBJECT_START",
            self.cmd_EXCLUDE_OBJECT_START,
            desc=self.cmd_EXCLUDE_OBJECT_START_help,
        )
        self.gcode.register_command(
            "EXCLUDE_OBJECT_END",
            self.cmd_EXCLUDE_OBJECT_END,
            desc=self.cmd_EXCLUDE_OBJECT_END_help,
        )
        self.gcode.register_command(
            "EXCLUDE_OBJECT",
            self.cmd_EXCLUDE_OBJECT,
            desc=self.cmd_EXCLUDE_OBJECT_help,
        )
        self.gcode.register_command(
            "EXCLUDE_OBJECT_DEFINE",
            self.cmd_EXCLUDE_OBJECT_DEFINE,
            desc=self.cmd_EXCLUDE_OBJECT_DEFINE_help,
        )

    def _register_transform(self):
        if self.next_transform is None:
            tuning_tower = self.printer.lookup_object("tuning_tower")
            if tuning_tower.is_active():
                logging.info(
                    "The ExcludeObject move transform is not being "
                    "loaded due to Tuning tower being Active"
                )
                return

            self.next_transform = self.gcode_move.set_move_transform(
                self, force=True
            )
            self.extruder_states = {}
            self.initial_extrusion_moves = 5
            self.last_position = [0.0, 0.0, 0.0, 0.0]

            self.get_position()
            self.last_position_extruded[:] = self.last_position
            self.last_position_excluded[:] = self.last_position

    def _handle_connect(self):
        self.toolhead = self.printer.lookup_object("toolhead")
        self.arc_support = self.printer.lookup_object("gcode_arcs", None)
        sdcard = self.printer.lookup_object("virtual_sdcard", None)
        if sdcard is not None:
            sdcard.skip_moves = self.skip_moves

    def _unregister_transform(self):
        if self.next_transform:
            tuning_tower = self.printer.lookup_object("tuning_tower")
            if tuning_tower.is_active():
                logging.error(
                    "The Exclude Object move transform was not "
                    "unregistered because it is not at the head of the "
                    "transform chain."
                )
                return

            self.gcode_move.set_move_transform(self.next_transform, force=True)
            self.next_transform = None
            self.gcode_move.reset_last_position()

    def _reset_state(self):
        self.objects = []
        self.excluded_objects = []
        self.current_object = None
        self.in_excluded_region = False

    def _reset_file(self):
        self._reset_state()
        self._unregister_transform()

    def _get_extruder_state(self, pos):
        ename = self.toolhead.get_extruder().get_name()
        state = self.extruder_states.get(ename)
        if state is None:
            state = ExtruderState(len(pos), pos[3])
            self.extruder_states[ename] = state
        offset = state.offset
        if len(offset) < len(pos):
            offset.extend([0.0] * (len(pos) - len(offset)))
        return state

    def get_position(self):
        pos = self.next_transform.get_position()
        offset = self._get_extruder_state(pos).offset
        for i in range(len(pos)):
            self.last_position[i] = pos[i] + offset[i]
        return list(self.last_position)

    def _normal_move(self, newpos, speed):
        state = self._get_extruder_state(newpos)
        offset = state.offset

        if state.skipped:
            state.skipped = False
            if state.known:
                # This adjustment value is used to compensate for any
                # retraction differences between the last object this extruder
                # printed and the excluded one.
                state.adj = (state.max_excluded - state.last_excluded) - (
                    state.max_extruded - state.last_extruded
                )

        if self.last_position[3] != newpos[3]:
            state.known = True
            if self.initial_extrusion_moves > 0:
                # Since the transform is not loaded until there is a request
                # to exclude an object, the transform needs to track a few
                # extrusions to get the state of the extruder
                self.initial_extrusion_moves -= 1

        self.last_position[:] = newpos
        self.last_position_extruded[:] = self.last_position
        state.last_extruded = newpos[3]
        state.max_extruded = max(state.max_extruded, newpos[3])

        # These next few conditionals handle the moves immediately after leaving
        # and excluded object.  The toolhead is at the end of the last printed
        # object and the gcode is at the end of the last excluded object.
        #
        # Ideally, there will be Z and E moves right away to adjust any offsets
        # before moving away from the last position.  Any remaining corrections
        # will be made on the firs XY move.
        if (offset[0] != 0 or offset[1] != 0) and (
            newpos[0] != self.last_position_excluded[0]
            or newpos[1] != self.last_position_excluded[1]
        ):
            for i in range(len(newpos)):
                if i != 3:
                    offset[i] = 0
            offset[3] += state.adj
            state.adj = 0.0

        if offset[2] != 0 and newpos[2] != self.last_position_excluded[2]:
            offset[2] = 0

        if state.adj != 0 and newpos[3] != state.last_excluded:
            offset[3] += state.adj
            state.adj = 0.0

        tx_pos = newpos[:]
        for i in range(len(newpos)):
            tx_pos[i] = newpos[i] - offset[i]
        self.next_transform.move(tx_pos, speed)

    def _ignore_move(self, newpos, speed):
        state = self._get_extruder_state(newpos)
        offset = state.offset
        for i in range(len(newpos)):
            if i != 3:
                offset[i] = newpos[i] - self.last_position_extruded[i]
        offset[3] = offset[3] + newpos[3] - self.last_position[3]
        self.last_position[:] = newpos
        self.last_position_excluded[:] = self.last_position
        state.last_excluded = newpos[3]
        state.max_excluded = max(state.max_excluded, newpos[3])
        state.skipped = True

    def _move_into_excluded_region(self, newpos, speed):
        self.in_excluded_region = True
        self._ignore_move(newpos, speed)

    def _move_from_excluded_region(self, newpos, speed):
        self.in_excluded_region = False
        self._normal_move(newpos, speed)

    def _test_in_excluded_region(self):
        # Inside cancelled object
        return (
            self.current_object in self.excluded_objects
            and self.initial_extrusion_moves == 0
        )

    def get_status(self, eventtime=None):
        status = {
            "objects": self.objects,
            "excluded_objects": self.excluded_objects,
            "current_object": self.current_object,
        }
        return status

    def move(self, newpos, speed):
        move_in_excluded_region = self._test_in_excluded_region()
        self.last_speed = speed

        if move_in_excluded_region:
            if self.in_excluded_region:
                self._ignore_move(newpos, speed)
            else:
                self._move_into_excluded_region(newpos, speed)
        else:
            if self.in_excluded_region:
                self._move_from_excluded_region(newpos, speed)
            else:
                self._normal_move(newpos, speed)

    def skip_moves(self, lines, deadline):
        # Take the moves at the end of lines (next line last) that belong to
        # an excluded object, only tracking the position. Dispatching each one
        # to _ignore_move() ends in the same state, but takes so much CPU that
        # the move buffer runs dry. Stops at the first other line, or at the
        # deadline. Returns the bytes taken and the highest G-code Z.
        gcode_move = self.gcode_move
        if (
            not self.in_excluded_region
            or not self._test_in_excluded_region()
            or gcode_move.move_transform is not self
        ):
            return 0, None
        handlers = self.gcode.gcode_handlers
        if (
            handlers.get("G0") != gcode_move.cmd_G1
            or handlers.get("G1") != gcode_move.cmd_G1
        ):
            return 0, None
        absolute = gcode_move.absolute_coord
        absolute_e = absolute and gcode_move.absolute_extrude
        arcs = (
            absolute
            and self.arc_support is not None
            and handlers.get("G2") == self.arc_support.cmd_G2
            and handlers.get("G3") == self.arc_support.cmd_G3
        )
        factor = gcode_move.extrude_factor
        base_x, base_y, base_z, base_e = gcode_move.base_position[:4]
        x, y, z, e = gcode_move.last_position[:4]
        state = self._get_extruder_state(gcode_move.last_position)
        max_e = state.max_excluded
        top_z = z
        speed = None
        match = SKIP_MOVE_R.match
        monotonic = self.printer.get_reactor().monotonic
        count = size = 0
        while lines:
            line = lines[-1]
            move = match(line)
            if move is None:
                break
            arc, mx, my, mz, mi, mj, me, mf = move.groups()
            try:
                if arc is not None:
                    if not arcs or not (float(mi or 0) or float(mj or 0)):
                        break
                elif mi is not None or mj is not None:
                    break
                new_speed = float(mf) if mf is not None else speed
                if mf is not None and new_speed <= 0.0:
                    break
                nx = x if mx is None else float(mx)
                ny = y if my is None else float(my)
                nz = z if mz is None else float(mz)
                ne = e if me is None else float(me) * factor
            except ValueError:
                break
            if mx is not None:
                nx += base_x if absolute else x
            if my is not None:
                ny += base_y if absolute else y
            if mz is not None:
                nz += base_z if absolute else z
            if me is not None:
                ne += base_e if absolute_e else e
            if ne > max_e:
                max_e = ne
            x, y, z, e, speed = nx, ny, nz, ne, new_speed
            if z > top_z:
                top_z = z
            lines.pop()
            size += (len(line) if line.isascii() else len(line.encode())) + 1
            count += 1
            if not count % SKIP_BATCH and monotonic() >= deadline:
                break
        if not count:
            return 0, None
        gcode_move.last_position[:4] = [x, y, z, e]
        if speed is not None:
            gcode_move.speed = speed * gcode_move.speed_factor
        self.last_speed = gcode_move.speed
        self._ignore_move(gcode_move.last_position, gcode_move.speed)
        state.max_excluded = max_e
        return size, top_z - base_z

    cmd_EXCLUDE_OBJECT_START_help = (
        "Marks the beginning the current object as labeled"
    )

    def cmd_EXCLUDE_OBJECT_START(self, gcmd):
        name = gcmd.get("NAME").upper()
        if not any(obj["name"] == name for obj in self.objects):
            self._add_object_definition({"name": name})
        self.current_object = name
        self.was_excluded_at_start = self._test_in_excluded_region()

    cmd_EXCLUDE_OBJECT_END_help = "Marks the end the current object"

    def cmd_EXCLUDE_OBJECT_END(self, gcmd):
        if self.current_object is None and self.next_transform:
            gcmd.respond_info(
                "EXCLUDE_OBJECT_END called, but no object is currently active"
            )
            return
        name = gcmd.get("NAME", default=None)
        if name is not None and name.upper() != self.current_object:
            gcmd.respond_info(
                "EXCLUDE_OBJECT_END NAME=%s does not match the"
                " current object NAME=%s" % (name.upper(), self.current_object)
            )

        self.current_object = None

    cmd_EXCLUDE_OBJECT_help = "Cancel moves inside a specified objects"

    def cmd_EXCLUDE_OBJECT(self, gcmd):
        reset = gcmd.get("RESET", None)
        current = gcmd.get("CURRENT", None)
        name = gcmd.get("NAME", "").upper()

        if reset:
            if name:
                self._unexclude_object(name)

            else:
                self.excluded_objects = []

        elif name:
            if name.upper() not in self.excluded_objects:
                self._exclude_object(name.upper())

        elif current:
            if not self.current_object:
                raise self.gcode.error("There is no current object to cancel")

            else:
                self._exclude_object(self.current_object)

        else:
            self._list_excluded_objects(gcmd)

    cmd_EXCLUDE_OBJECT_DEFINE_help = "Provides a summary of an object"

    def cmd_EXCLUDE_OBJECT_DEFINE(self, gcmd):
        reset = gcmd.get("RESET", None)
        name = gcmd.get("NAME", "").upper()

        if reset:
            self._reset_file()

        elif name:
            parameters = gcmd.get_command_parameters().copy()
            parameters.pop("NAME")
            center = parameters.pop("CENTER", None)
            polygon = parameters.pop("POLYGON", None)

            obj = {"name": name.upper()}
            obj.update(parameters)

            if center is not None:
                obj["center"] = json.loads("[%s]" % center)

            if polygon is not None:
                obj["polygon"] = json.loads(polygon)

            self._add_object_definition(obj)

        else:
            self._list_objects(gcmd)

    def _add_object_definition(self, definition):
        self.objects = sorted(
            self.objects + [definition], key=lambda o: o["name"]
        )

    def _exclude_object(self, name):
        self._register_transform()
        self.gcode.respond_info("Excluding object {}".format(name.upper()))
        if name not in self.excluded_objects:
            self.excluded_objects = sorted(self.excluded_objects + [name])

    def _unexclude_object(self, name):
        self.gcode.respond_info("Unexcluding object {}".format(name.upper()))
        if name in self.excluded_objects:
            excluded_objects = list(self.excluded_objects)
            excluded_objects.remove(name)
            self.excluded_objects = sorted(excluded_objects)

    def _list_objects(self, gcmd):
        if gcmd.get("JSON", None) is not None:
            object_list = json.dumps(self.objects)
        else:
            object_list = " ".join(obj["name"] for obj in self.objects)
        gcmd.respond_info("Known objects: {}".format(object_list))

    def _list_excluded_objects(self, gcmd):
        object_list = " ".join(self.excluded_objects)
        gcmd.respond_info("Excluded objects: {}".format(object_list))


def load_config(config):
    return ExcludeObject(config)
