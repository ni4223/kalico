# Virtual sdcard support (print files directly from a host g-code file)
#
# Copyright (C) 2018-2024  Kevin O'Connor <kevin@koconnor.net>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import io
import logging
import os
import re
import sys

VALID_GCODE_EXTS = ["gcode", "g", "gco"]


DEFAULT_ERROR_GCODE = """
{% if 'heaters' in printer %}
   TURN_OFF_HEATERS
{% endif %}
"""


def creator5_start_command(header, footer=""):
    if re.search(r"^\s*C5_PRINT_START\b", header, re.I | re.M):
        return None
    tool = 0
    tool_seen = False
    hotend = bed = preheat = first_layer = chamber = None
    for raw in header.splitlines():
        meta = re.match(r"^\s*;\s*first_layer_height\s*=\s*([0-9.]+)", raw, re.I)
        if meta and first_layer is None:
            first_layer = float(meta.group(1))
        line = raw.split(";", 1)[0].strip()
        match = re.match(r"^T([0-3])(?:\s|$)", line, re.I)
        if match and not tool_seen:
            tool, tool_seen = int(match.group(1)), True
        match = re.match(r"^AFC_SELECT_TOOL\s+TOOL=extruder([0-3]?)\b", line, re.I)
        if match and not tool_seen:
            tool, tool_seen = int(match.group(1) or 0), True
        match = re.match(r"^M(104|109|140|190)\b.*?\bS\s*([0-9.]+)", line, re.I)
        if match and match.group(1) in ("104", "109"):
            value = float(match.group(2))
            if value > 0:
                if match.group(1) == "109" and hotend is None:
                    hotend = value
                elif match.group(1) == "104" and preheat is None:
                    preheat = value
        elif match and bed is None and match.group(1) in ("140", "190"):
            value = float(match.group(2))
            if value > 0:
                bed = value
        match = re.match(r"^M(141|191)\b.*?\bS\s*([0-9.]+)", line, re.I)
        if match and chamber is None and float(match.group(2)) > 0:
            chamber = float(match.group(2))
    material_header = header
    if len(header) >= 65536 and not header.endswith(("\n", "\r")):
        material_header = header.rpartition("\n")[0]
    tools, slots = creator5_tool_slots(footer, material_header)
    if not tool_seen and tools:
        tool = tools[0]
    # Orca's per-filament first-layer nozzle temperatures
    temps = creator5_slot_list(r"nozzle_temperature_initial_layer",
                               footer, material_header)
    if hotend is None:
        hotend = preheat
    if hotend is None and creator5_tool_value(temps, slots, tool) > 0:
        # Single-tool Orca jobs can heat inside the start G-code only
        hotend = creator5_tool_value(temps, slots, tool)
    if hotend is None:
        raise ValueError("No hotend temperature found in G-code header; "
                         "add C5_PRINT_START TOOL=n HOTEND=n BED=n")
    materials = ()
    for source in (footer, material_header):
        meta = None
        for candidate in re.finditer(
                r"^[ \t]*;[ \t]*filament_type[ \t]*=[ \t]*([^\r\n]*)",
                source, re.M):
            meta = candidate
        if meta:
            materials = meta.group(1).split(";")
            break
    command = "C5_PRINT_START TOOL=%d HOTEND=%g BED=%g" % (tool, hotend, bed or 0.)
    if first_layer is not None:
        command += " FIRST_LAYER_HEIGHT=%g" % first_layer
    for index in range(4):
        material = "UNKNOWN"
        slot = slots.get(index)
        if slot is not None and slot < len(materials):
            value = materials[slot].strip()
            if (len(value) >= 2 and value[0] in "\"'"
                    and value[-1] == value[0]):
                value = value[1:-1].strip()
            if re.fullmatch(r"[A-Za-z0-9+_./-]+", value):
                material = value.upper()
        command += " MATERIAL%d=%s" % (index, material)
    if tools:
        command += " USED_TOOLS=%s" % ",".join(map(str, tools))
    # The other tools' own first-layer temperatures, for their purge lines
    for index in tools:
        if index != tool and creator5_tool_value(temps, slots, index) > 0:
            command += " HOTEND%d=%g" % (
                index, creator5_tool_value(temps, slots, index))
    # After the first layer: what notower heats a tool to for its purge, so it
    # doesn't purge at the hotter first-layer temperature and then cool back
    # down over the print
    print_temps = creator5_slot_list(r"nozzle_temperature", footer,
                                     material_header)
    for index in tools:
        if creator5_tool_value(print_temps, slots, index) > 0:
            command += " PRINT_TEMP%d=%g" % (
                index, creator5_tool_value(print_temps, slots, index))
    idle = creator5_slot_list(r"idle_temperature", footer, material_header)
    for index in range(4):
        if creator5_tool_value(idle, slots, index) > 0:
            command += " IDLE%d=%g" % (
                index, creator5_tool_value(idle, slots, index))
    if chamber is None:
        # Orca's per-filament chamber temperature, for the slots this print
        # uses that have chamber control on
        temps = creator5_slot_list(r"chamber_temperature", footer, material_header)
        active = creator5_slot_list(r"activate_chamber_temp_control",
                                    footer, material_header)
        chamber = max([temps[slots[index]] for index in (tools or [tool])
                       if slots.get(index) is not None
                       and slots[index] < len(temps)
                       and (slots[index] >= len(active)
                            or active[slots[index]] > 0)] or [0.])
    if chamber > 0:
        command += " CHAMBER=%g" % chamber
    # notower: a 'poop=<grams>' line asks for a bucket purge after every tool
    # change; grams become a length with each used filament's density
    poop = creator5_poop(header, footer)
    if poop is not None:
        density = creator5_slot_list(r"filament_density", footer, material_header)
        for index in tools or [tool]:
            if creator5_tool_value(density, slots, index) > 0:
                command += " DENSITY%d=%g" % (
                    index, creator5_tool_value(density, slots, index))
        retracts = creator5_toolchange_retracts(tools or [tool], slots,
                                                footer, material_header)
        for index in sorted(retracts):
            command += " RETRACT%d=%g" % (index, retracts[index])
        command += " POOP=%g" % poop
    return command


def creator5_poop(*sources):
    """Grams from the first 'poop=<grams>' line (';' optional), 0.05 without a
    number; None without the line or for 0."""
    for source in sources:
        match = re.search(r"^[ \t]*;?[ \t]*poop[ \t]*=[ \t]*([0-9]*\.?[0-9]+)?[ \t]*$",
                          source, re.I | re.M)
        if match:
            grams = float(match.group(1)) if match.group(1) else .05
            return grams if grams > 0 else None
    return None


def creator5_toolchange_retracts(tools, slots, *sources):
    """Each used tool's tool-change retraction (mm), which Orca pushes back
    out on the tool's first move after a tool change. notower's purge pulls
    back the same length, so that push only refills the nozzle. A filament's
    own override wins; else the extruder's setting (one per tool). Tools
    with neither are left out and notower keeps its own retract."""
    override = creator5_slot_list(r"filament_retract_length_toolchange",
                                  *sources)
    extruder = creator5_slot_list(r"retract_length_toolchange", *sources)
    retracts = {}
    for index in tools:
        value = creator5_tool_value(override, slots, index)
        if value <= 0 and index < len(extruder):
            value = extruder[index]
        if value > 0:
            retracts[index] = value
    return retracts


def creator5_slot_list(key, *sources):
    """Orca's '; <key> = a,b,...' per-filament numbers, from the first source
    that has the line (its last occurrence)."""
    for source in sources:
        meta = None
        for candidate in re.finditer(
                r"^[ \t]*;[ \t]*" + key + r"[ \t]*=[ \t]*([^\r\n]*)",
                source, re.M):
            meta = candidate
        if meta:
            values = []
            for value in meta.group(1).split(","):
                try:
                    values.append(float(value))
                except ValueError:
                    values.append(0.)
            return values
    return []


def creator5_tool_slots(*sources):
    """The tools a print uses, and the filament slot each tool prints. Orca's
    filament_nozzle_map gives each slot's tool (0-based); filament_map
    (1-based) when it's missing, since that one can be all 1s for the
    Creator 5. Without either, slot n is tool n."""
    used = creator5_slot_list(r"filament used \[mm\]", *sources)
    mapping = ([v + 1 for v in creator5_slot_list(r"filament_nozzle_map",
                                                  *sources)]
               or creator5_slot_list(r"filament_map", *sources))
    if not mapping:
        return ([i for i, v in enumerate(used[:4]) if v > 0],
                {i: i for i in range(4)})
    tool_of = [int(v) - 1 for v in mapping]
    order = [i for i, v in enumerate(used) if v > 0]
    slots = {}
    for slot in order + list(range(len(tool_of))):
        if slot < len(tool_of) and 0 <= tool_of[slot] < 4:
            slots.setdefault(tool_of[slot], slot)
    tools = sorted({tool_of[s] for s in order
                    if s < len(tool_of) and 0 <= tool_of[s] < 4})
    return tools, slots


def creator5_tool_value(values, slots, tool):
    """A per-filament number for the slot the tool prints, 0 without one."""
    slot = slots.get(tool)
    return values[slot] if slot is not None and slot < len(values) else 0.


def creator5_by_object(*sources):
    """Orca's '; print_sequence = by object': one object at a time, so the
    head must clear the finished objects when it leaves the print."""
    for source in sources:
        meta = None
        for candidate in re.finditer(
                r"^[ \t]*;[ \t]*print_sequence[ \t]*=[ \t]*([^\r\n]*)",
                source, re.M):
            meta = candidate
        if meta:
            return meta.group(1).strip().lower() == "by object"
    return False


def creator5_slicer_z_offset(line):
    command = line.lstrip()
    if not command:
        return False
    if command[0] in "Gg":
        if command[:3].upper() != "G92":
            return False
    elif command[0] in "Ss":
        if command[:16].upper() != "SET_GCODE_OFFSET":
            return False
    else:
        return False
    command = command.split(";", 1)[0].strip()
    if (re.match(r"^SET_GCODE_OFFSET\s+", command, re.I)
            and re.search(r"\bZ(?:_ADJUST)?\s*=", command, re.I)):
        return True
    return bool(re.match(r"^G92\b", command, re.I)
                and re.search(r"\bZ\s*=?\s*[-+]?(?:\d|\.)", command, re.I))


def creator5_object_definitions(header):
    definitions = []
    offset = 0
    for raw in header.splitlines(True):
        if len(header) >= 65536 and not raw.endswith(("\n", "\r")):
            break
        command = raw.split(";", 1)[0].strip()
        if re.match(r"^EXCLUDE_OBJECT_DEFINE\s+", command, re.I):
            definitions.append((offset, command))
        offset += len(raw.encode())
    return definitions


class VirtualSD:
    def __init__(self, config):
        self.printer = config.get_printer()
        # sdcard state
        sd = config.get("path")
        self.with_subdirs = config.getboolean("with_subdirs", False)
        self.sdcard_dirname = os.path.normpath(os.path.expanduser(sd))
        self.current_file = None
        self.file_position = self.file_size = 0
        self.auto_creator5_start = config.getboolean("auto_creator5_start", False)
        self.creator5_start_done = False
        self.creator5_stop_done = False
        self.creator5_preloaded_definitions = set()
        # Print by object: the highest G-code Z printed so far (the tallest
        # finished object), for PAUSE to clear before the head travels
        self.creator5_by_object = False
        self.creator5_max_z = 0.
        # Print Stat Tracking
        self.print_stats = self.printer.load_object(config, "print_stats")
        # Work timer
        self.reactor = self.printer.get_reactor()
        self.must_pause_work = self.cmd_from_sd = False
        self.cancelled_work = False
        self.next_file_position = 0
        self.work_timer = None
        self._in_worker_script = False
        # Error handling
        gcode_macro = self.printer.load_object(config, "gcode_macro")
        self.on_error_gcode = gcode_macro.load_template(
            config, "on_error_gcode", DEFAULT_ERROR_GCODE
        )
        # Register commands
        self.gcode = self.printer.lookup_object("gcode")
        for cmd in ["M20", "M21", "M23", "M24", "M25", "M26", "M27"]:
            self.gcode.register_command(cmd, getattr(self, "cmd_" + cmd))
        for cmd in ["M28", "M29", "M30"]:
            self.gcode.register_command(cmd, self.cmd_error)
        self.gcode.register_command(
            "SDCARD_RESET_FILE",
            self.cmd_SDCARD_RESET_FILE,
            desc=self.cmd_SDCARD_RESET_FILE_help,
        )
        self.gcode.register_command(
            "SDCARD_PRINT_FILE",
            self.cmd_SDCARD_PRINT_FILE,
            desc=self.cmd_SDCARD_PRINT_FILE_help,
        )
        self.printer.register_event_handler(
            "klippy:analyze_shutdown", self._handle_analyze_shutdown
        )

    def _handle_analyze_shutdown(self, msg, details):
        if self.work_timer is not None:
            self.must_pause_work = True
            try:
                readpos = max(self.file_position - 1024, 0)
                readcount = self.file_position - readpos
                self.current_file.seek(readpos)
                data = self.current_file.read(readcount + 128)
            except:
                logging.exception("virtual_sdcard shutdown read")
                return
            logging.info(
                "Virtual sdcard (%d): %s\nUpcoming (%d): %s",
                readpos,
                repr(data[:readcount]),
                self.file_position,
                repr(data[readcount:]),
            )

    def stats(self, eventtime):
        if self.work_timer is None:
            return False, ""
        return True, "sd_pos=%d" % (self.file_position,)

    def get_file_list(self, check_subdirs=False):
        if check_subdirs:
            flist = []
            for root, dirs, files in os.walk(
                self.sdcard_dirname, followlinks=True
            ):
                for name in files:
                    ext = name[name.rfind(".") + 1 :]
                    if ext not in VALID_GCODE_EXTS:
                        continue
                    full_path = os.path.join(root, name)
                    r_path = full_path[len(self.sdcard_dirname) + 1 :]
                    size = os.path.getsize(full_path)
                    flist.append((r_path, size))
            return sorted(flist, key=lambda f: f[0].lower())
        else:
            dname = self.sdcard_dirname
            try:
                filenames = os.listdir(self.sdcard_dirname)
                return [
                    (fname, os.path.getsize(os.path.join(dname, fname)))
                    for fname in sorted(filenames, key=str.lower)
                    if not fname.startswith(".")
                    and os.path.isfile((os.path.join(dname, fname)))
                ]
            except:
                logging.exception("virtual_sdcard get_file_list")
                raise self.gcode.error("Unable to get file list")

    def get_status(self, eventtime):
        return {
            "file_path": self.file_path(),
            "progress": self.progress(),
            "is_active": self.is_active(),
            "file_position": self.file_position,
            "file_size": self.file_size,
            "print_by_object": self.creator5_by_object,
            "print_max_z": self.creator5_max_z,
        }

    def file_path(self):
        if self.current_file:
            return self.current_file.name
        return None

    def progress(self):
        if self.file_size:
            return float(self.file_position) / self.file_size
        else:
            return 0.0

    def is_active(self):
        return self.work_timer is not None

    def do_pause(self):
        if self.work_timer is not None:
            self.must_pause_work = True
            while (self.work_timer is not None and not self.cmd_from_sd
                   and not self._in_worker_script):
                self.reactor.pause(self.reactor.monotonic() + 0.001)

    def do_resume(self):
        if self.work_timer is not None:
            raise self.gcode.error("SD busy")
        self.must_pause_work = False
        self.work_timer = self.reactor.register_timer(
            self.work_handler, self.reactor.NOW
        )

    def do_cancel(self):
        if self.current_file is not None:
            self.do_pause()
            self.cancelled_work = True
            self.current_file.close()
            self.current_file = None
            self.print_stats.note_cancel()
        self.file_position = self.file_size = 0

    # G-Code commands
    def cmd_error(self, gcmd):
        raise gcmd.error("SD write not supported")

    def _reset_file(self):
        if self.current_file is not None:
            self.do_pause()
            self.current_file.close()
            self.current_file = None
        self.file_position = self.file_size = 0
        self.creator5_start_done = False
        self.creator5_stop_done = False
        self.cancelled_work = False
        self.creator5_preloaded_definitions = set()
        self.creator5_by_object = False
        self.creator5_max_z = 0.
        self.print_stats.reset()
        self.printer.send_event("virtual_sdcard:reset_file")

    cmd_SDCARD_RESET_FILE_help = (
        "Clears a loaded SD File. Stops the print if necessary"
    )

    def cmd_SDCARD_RESET_FILE(self, gcmd):
        if self.cmd_from_sd:
            raise gcmd.error("SDCARD_RESET_FILE cannot be run from the sdcard")
        self._reset_file()

    cmd_SDCARD_PRINT_FILE_help = (
        "Loads a SD file and starts the print.  May "
        "include files in subdirectories."
    )

    def cmd_SDCARD_PRINT_FILE(self, gcmd):
        if self.work_timer is not None:
            raise gcmd.error("SD busy")
        self._reset_file()
        filename = gcmd.get("FILENAME")
        if filename[0] == "/":
            filename = filename[1:]
        self._load_file(gcmd, filename, check_subdirs=True)
        self.do_resume()

    def cmd_M20(self, gcmd):
        # List SD card
        files = self.get_file_list(self.with_subdirs)
        gcmd.respond_raw("Begin file list")
        for fname, fsize in files:
            gcmd.respond_raw("%s %d" % (fname, fsize))
        gcmd.respond_raw("End file list")

    def cmd_M21(self, gcmd):
        # Initialize SD card
        gcmd.respond_raw("SD card ok")

    def cmd_M23(self, gcmd):
        # Select SD file
        if self.work_timer is not None:
            raise gcmd.error("SD busy")
        self._reset_file()
        filename = gcmd.get_raw_command_parameters().strip()
        if filename.startswith("/"):
            filename = filename[1:]
        self._load_file(gcmd, filename, self.with_subdirs)

    def _load_file(self, gcmd, filename, check_subdirs=False):
        files = self.get_file_list(check_subdirs)
        flist = [f[0] for f in files]
        files_by_lower = {fname.lower(): fname for fname, fsize in files}
        fname = filename
        try:
            if fname not in flist:
                fname = files_by_lower[fname.lower()]
            fname = os.path.join(self.sdcard_dirname, fname)
            f = io.open(fname, "r", newline="")
            f.seek(0, os.SEEK_END)
            fsize = f.tell()
            f.seek(0)
        except:
            logging.exception("virtual_sdcard file open")
            raise gcmd.error("Unable to open file")
        gcmd.respond_raw("File opened: %s Size: %d" % (filename, fsize))
        gcmd.respond_raw("File selected")
        self.current_file = f
        self.file_position = 0
        self.file_size = fsize
        self.creator5_start_done = False
        self.creator5_stop_done = False
        self.cancelled_work = False
        self.creator5_preloaded_definitions = set()
        self.creator5_by_object = False
        self.creator5_max_z = 0.
        self.print_stats.set_current_file(filename)
        self.printer.send_event("virtual_sdcard:load_file")

    def cmd_M24(self, gcmd):
        # Start/resume SD print
        self.do_resume()

    def cmd_M25(self, gcmd):
        # Pause SD print
        self.do_pause()

    def cmd_M26(self, gcmd):
        # Set SD position
        if self.work_timer is not None:
            raise gcmd.error("SD busy")
        pos = gcmd.get_int("S", minval=0)
        self.file_position = pos

    def note_resumed_print(self):
        # A print resumed partway (power-loss recovery) already ran its
        # automatic Creator 5 start: don't run it again, but still run the
        # automatic end at EOF, which only follows a start
        self.creator5_start_done = True

    def cmd_M27(self, gcmd):
        # Report SD print status
        if self.current_file is None:
            gcmd.respond_raw("Not SD printing.")
            return
        gcmd.respond_raw(
            "SD printing byte %d/%d" % (self.file_position, self.file_size)
        )

    def get_file_position(self):
        return self.next_file_position

    def set_file_position(self, pos):
        self.next_file_position = pos

    def is_cmd_from_sd(self):
        return self.cmd_from_sd

    # Background work timer
    def _run_worker_script(self, script):
        # Synchronous worker scripts outside ordinary SD-file dispatch.
        # Do not claim worker ownership while another dispatcher owns the
        # mutex: its cancellation must be able to wait for this worker.
        gcode_mutex = self.gcode.get_mutex()
        while gcode_mutex.test():
            if self.must_pause_work:
                return False
            self.reactor.pause(self.reactor.monotonic() + 0.100)
        was_in_worker_script = self._in_worker_script
        self._in_worker_script = True
        try:
            self.gcode.run_script(script)
        finally:
            self._in_worker_script = was_in_worker_script
        return True

    # Set by exclude_object: takes an excluded object's moves off lines
    skip_moves = None

    def work_handler(self, eventtime):
        logging.info("Starting SD card print (position %d)", self.file_position)
        self.reactor.unregister_timer(self.work_timer)
        try:
            self.current_file.seek(self.file_position)
        except:
            logging.exception("virtual_sdcard seek")
            self.work_timer = None
            return self.reactor.NEVER
        self.print_stats.note_start()
        gcode_mutex = self.gcode.get_mutex()
        partial_input = ""
        lines = []
        final_line = False
        error_message = None
        next_yield = self.reactor.monotonic() + 0.010
        if (self.auto_creator5_start and not self.creator5_start_done
                and not self.file_position):
            try:
                header = self.current_file.read(65536)
                # Read bytes so a tail offset inside UTF-8 cannot corrupt
                # the text decoder used to execute the print afterward.
                footer_offset = max(0, self.file_size - 65536)
                self.current_file.buffer.seek(max(0, footer_offset - 1))
                at_line_start = (not footer_offset
                                 or self.current_file.buffer.read(1) == b"\n")
                footer = self.current_file.buffer.read(65536).decode(
                    errors="replace")
                if not at_line_start:
                    footer = footer.partition("\n")[2]
                self.current_file.seek(0)
                # Every print, even one with its own C5_PRINT_START line
                self.creator5_by_object = creator5_by_object(footer, header)
                self.creator5_max_z = 0.
                definitions = creator5_object_definitions(header)
                if (definitions and self._run_worker_script(
                        "EXCLUDE_OBJECT_DEFINE RESET=1")):
                    for offset, definition in definitions:
                        if (self.must_pause_work
                                or not self._run_worker_script(definition)):
                            break
                        self.creator5_preloaded_definitions.add(offset)
                if not self.must_pause_work:
                    start_command = creator5_start_command(header, footer)
                    self.creator5_start_done = True
                    if (start_command is not None
                            and not self._run_worker_script(start_command)):
                        self.creator5_start_done = False
            except (ValueError, self.gcode.error) as e:
                error_message = str(e)
            except:
                logging.exception("virtual_sdcard Creator 5 print start")
                error_message = "Creator 5 print start failed"
            if error_message is not None:
                # on_error_gcode may cancel, which hides the print_stats error
                self.gcode.respond_raw("!! " + error_message)
                try:
                    self._run_worker_script(self.on_error_gcode.render())
                except:
                    logging.exception("virtual_sdcard on_error")
                self.must_pause_work = True
        gcode_move = (self.printer.lookup_object("gcode_move")
                      if self.creator5_by_object else None)
        while not self.must_pause_work:
            # Include reads and EOF scripts in the dispatcher availability
            # check, so external cancellation can stop the worker first.
            if gcode_mutex.test():
                self.reactor.pause(self.reactor.monotonic() + 0.100)
                continue
            if not lines:
                # Read more data
                try:
                    data = self.current_file.read(8192)
                except:
                    logging.exception("virtual_sdcard read")
                    break
                if not data:
                    if partial_input:
                        lines = [partial_input]
                        partial_input = ""
                        final_line = True
                        continue
                    # End of file
                    if (self.auto_creator5_start and self.creator5_start_done
                            and not self.creator5_stop_done):
                        try:
                            if not self._run_worker_script("C5_PRINT_STOP"):
                                break
                            self.creator5_stop_done = True
                        except self.gcode.error as e:
                            error_message = str(e)
                            try:
                                if not self._run_worker_script(
                                        self.on_error_gcode.render()):
                                    break
                            except:
                                logging.exception("virtual_sdcard on_error")
                        except:
                            logging.exception("virtual_sdcard Creator 5 print stop")
                            error_message = "Creator 5 print stop failed"
                            try:
                                if not self._run_worker_script(
                                        self.on_error_gcode.render()):
                                    break
                            except:
                                logging.exception("virtual_sdcard on_error")
                    if self.current_file is not None:
                        self.current_file.close()
                        self.current_file = None
                    if error_message is None and not self.cancelled_work:
                        logging.info("Finished SD card print")
                        self.gcode.respond_raw("Done printing file")
                    break
                lines = data.split("\n")
                lines[0] = partial_input + lines[0]
                partial_input = lines.pop()
                lines.reverse()
                self.reactor.pause(self.reactor.NOW)
                continue
            if self.skip_moves is not None and not final_line:
                # Moves of an excluded object
                size, z = self.skip_moves(lines, next_yield)
                if size:
                    self.file_position += size
                    self.next_file_position = self.file_position
                    if gcode_move is not None and z > self.creator5_max_z:
                        self.creator5_max_z = z
                    if self.reactor.monotonic() >= next_yield:
                        self.reactor.pause(self.reactor.NOW)
                        next_yield = self.reactor.monotonic() + 0.010
                    continue
            # Dispatch command
            self.cmd_from_sd = True
            line = lines.pop()
            if sys.version_info.major >= 3:
                line_length = len(line) if line.isascii() else len(line.encode())
            else:
                line_length = len(line)
            next_file_position = (self.file_position + line_length
                                  + (0 if final_line else 1))
            self.next_file_position = next_file_position
            try:
                if self.file_position in self.creator5_preloaded_definitions:
                    pass
                elif self.auto_creator5_start and creator5_slicer_z_offset(line):
                    logging.warning("Ignoring slicer Z offset in Creator 5 "
                                    "print file: %s", line.strip())
                else:
                    self.gcode.run_script(line)
                    stripped = line.lstrip()
                    if (gcode_move is not None and stripped[:3].upper()
                            in ("G0 ", "G1 ", "G2 ", "G3 ")):
                        # Only the file's own moves: tool changes and the
                        # purge bucket trips are macros, not G0-G3 lines
                        z = (gcode_move.last_position[2]
                             - gcode_move.base_position[2])
                        if z > self.creator5_max_z:
                            self.creator5_max_z = z
                    if (stripped[:1] in ("C", "c")
                            and re.match(r"^C5_PRINT_STOP(?:\s|$)",
                                         stripped.split(";", 1)[0], re.I)):
                        self.creator5_stop_done = True
            except self.gcode.error as e:
                error_message = str(e)
                try:
                    self.gcode.run_script(self.on_error_gcode.render())
                except:
                    logging.exception("virtual_sdcard on_error")
                break
            except:
                logging.exception("virtual_sdcard dispatch")
                break
            self.cmd_from_sd = False
            self.file_position = self.next_file_position
            if self.reactor.monotonic() >= next_yield:
                self.reactor.pause(self.reactor.NOW)
                next_yield = self.reactor.monotonic() + 0.010
            # Do we need to skip around?
            if self.next_file_position != next_file_position:
                try:
                    self.current_file.seek(self.file_position)
                except:
                    logging.exception("virtual_sdcard seek")
                    self.work_timer = None
                    return self.reactor.NEVER
                lines = []
                partial_input = ""
                final_line = False
        logging.info("Exiting SD card print (position %d)", self.file_position)
        self.work_timer = None
        self.cmd_from_sd = False
        if error_message is not None:
            self.print_stats.note_error(error_message)
        elif self.cancelled_work:
            pass
        elif self.current_file is not None:
            self.print_stats.note_pause()
        else:
            self.print_stats.note_complete()
        return self.reactor.NEVER


def load_config(config):
    return VirtualSD(config)
