"""Skipping an excluded object's moves in bulk must end in the same state as
dispatching each one, and send the same moves to the toolhead."""

import io
import random
import unittest
from types import SimpleNamespace
from unittest import mock

from klippy.extras import exclude_object, gcode_arcs, gcode_move, virtual_sdcard
from klippy.gcode import GCodeDispatch


class Reactor:
    NOW = 0.0
    NEVER = 9e99

    def __init__(self):
        self.now = 0.0
        self.pauses = 0

    def monotonic(self):
        self.now += 0.0001
        return self.now

    def pause(self, waketime):
        self.pauses += 1
        return self.monotonic()

    def unregister_timer(self, timer):
        pass

    def mutex(self):
        return mock.MagicMock(test=lambda: False)

    def completion(self):
        return mock.Mock(test=lambda: False)


class ToolHead:
    def __init__(self):
        self.position = [0.0, 0.0, 0.0, 0.0]
        self.moves = []
        self.extruder = "extruder"
        self.parked = {}
        self.longest_e = 0.0

    def get_position(self):
        return list(self.position)

    def move(self, newpos, speed):
        self.longest_e = max(self.longest_e, abs(newpos[3] - self.position[3]))
        self.position = list(newpos)
        self.moves.append((list(newpos), speed))

    def get_extruder(self):
        return SimpleNamespace(get_name=lambda: self.extruder)

    def activate(self, extruder):
        self.parked[self.extruder] = self.position[3]
        self.extruder = extruder
        self.position[3] = self.parked.get(extruder, 0.0)


class Printer:
    config_error = RuntimeError

    def __init__(self):
        self.reactor = Reactor()
        self.objects = {"tuning_tower": mock.Mock(is_active=lambda: False)}

    def get_reactor(self):
        return self.reactor

    def get_start_args(self):
        return {}

    def is_shutdown(self):
        return False

    def register_event_handler(self, event, callback):
        pass

    def send_event(self, event, *args):
        pass

    def invoke_shutdown(self, msg):
        raise AssertionError(msg)

    def lookup_object(self, name, default=None):
        return self.objects.get(name, default)

    def load_object(self, config, name):
        return self.objects[name]


class Print:
    def __init__(self, fast):
        self.printer = printer = Printer()
        config = mock.Mock()
        config.get_printer.return_value = printer
        config.getfloat.return_value = 1.0
        config.getboolean.return_value = True
        objects = printer.objects
        self.gcode = objects["gcode"] = GCodeDispatch(printer)
        self.toolhead = objects["toolhead"] = ToolHead()
        self.move = objects["gcode_move"] = gcode_move.GCodeMove(config)
        objects["gcode_arcs"] = gcode_arcs.ArcSupport(config)
        self.sd = sd = virtual_sdcard.VirtualSD.__new__(
            virtual_sdcard.VirtualSD
        )
        objects["virtual_sdcard"] = sd
        self.exclude = exclude_object.ExcludeObject(config)
        self.move._handle_ready()
        self.gcode.is_printer_ready = True
        self.gcode.gcode_handlers = self.gcode.ready_gcode_handlers
        self.exclude._handle_connect()
        for name, extruder in (("T0", "extruder"), ("T1", "extruder1")):
            self.gcode.register_command(
                name, lambda gcmd, extruder=extruder: self.change(extruder)
            )
        self.taken = 0
        if fast:
            skip = sd.skip_moves

            def counted(lines, deadline):
                before = len(lines)
                result = skip(lines, deadline)
                self.taken += before - len(lines)
                return result

            sd.skip_moves = counted
        else:
            sd.skip_moves = None

    def change(self, extruder):
        self.toolhead.activate(extruder)
        self.move._handle_activate_extruder()

    def run(self, text, by_object=False):
        sd = self.sd
        data = text.encode()
        sd.current_file = io.TextIOWrapper(io.BytesIO(data), newline="")
        sd.file_position = sd.next_file_position = 0
        sd.file_size = len(data)
        sd.auto_creator5_start = sd.creator5_start_done = False
        sd.creator5_stop_done = sd.cancelled_work = False
        sd.creator5_preloaded_definitions = set()
        sd.creator5_by_object = by_object
        sd.creator5_max_z = 0.0
        sd.must_pause_work = sd.cmd_from_sd = False
        sd.work_timer = object()
        sd._in_worker_script = False
        sd.printer = self.printer
        sd.reactor = self.printer.reactor
        sd.gcode = self.gcode
        sd.print_stats = mock.Mock()
        sd.on_error_gcode = mock.Mock()
        sd.on_error_gcode.render.return_value = ""
        sd.work_handler(0.0)
        return self

    def state(self):
        move, exclude = self.move, self.exclude
        numbers = [
            *move.last_position,
            *move.base_position,
            move.speed,
            *exclude.last_position,
            *exclude.last_position_extruded,
            *exclude.last_position_excluded,
            self.sd.creator5_max_z,
        ]
        for state in getattr(exclude, "extruder_states", {}).values():
            numbers += [
                *state.offset,
                state.max_extruded,
                state.max_excluded,
                state.last_extruded,
                state.last_excluded,
                state.adj,
            ]
        for position, speed in self.toolhead.moves:
            numbers += [*position, speed]
        return numbers


HEAD = """EXCLUDE_OBJECT_DEFINE NAME=A
EXCLUDE_OBJECT_DEFINE NAME=B
G90
{mode}
G92 E0
G1 X10 Y10 Z0.2 F6000
EXCLUDE_OBJECT NAME=B
EXCLUDE_OBJECT_START NAME=A
"""


def moves(rng, count, relative_e):
    e = 0.0
    for i in range(count):
        x, y = rng.uniform(5, 250), rng.uniform(5, 250)
        step = rng.choice([0.05, 0.21, 0.4])
        e += step
        extrude = "E%.5f" % (step if relative_e else e)
        kind = rng.randrange(12)
        if kind < 6:
            yield "G1 X%.3f Y%.3f %s" % (x, y, extrude)
        elif kind == 6:
            yield "G1 X%.3f Y%.3f %s F%d ; w\u00e4ll" % (
                x, y, extrude, rng.randrange(600, 9000))
        elif kind == 7:
            yield "G%d X%.3f Y%.3f I%.3f J%.3f %s" % (
                rng.choice([2, 3]), x, y, rng.uniform(1, 9),
                rng.uniform(1, 9), extrude)
        elif kind == 8:
            e -= step + 0.8
            yield "G1 %s F1800" % ("E-.8" if relative_e else "E%.5f" % e)
            yield "G1 Z%.2f F1200" % rng.uniform(0.2, 3)
            yield "G0 X%.3f Y%.3f F30000" % (x, y)
            e += 0.8
            yield "G1 %s F1800" % ("E.8" if relative_e else "E%.5f" % e)
        elif kind == 9:
            e -= step
            yield ";TYPE:Outer wall"
        elif kind == 10:
            e -= step
            yield "M221 S%d" % rng.choice([95, 100, 104])
        else:
            yield "g1 x%.3f y%.3f %s" % (x, y, extrude.lower())


def print_file(seed, relative_e):
    rng = random.Random(seed)
    out = [HEAD.format(mode="M83" if relative_e else "M82")]
    out += [line + "\n" for line in moves(rng, 40, relative_e)]
    for layer in range(4):
        for name in "BA":
            out.append("EXCLUDE_OBJECT_START NAME=%s\nG92 E0\n" % name)
            out += [line + "\n" for line in moves(rng, 300, relative_e)]
            out.append("EXCLUDE_OBJECT_END NAME=%s\n" % name)
    return "".join(out)


class ExcludedMoveSkipTests(unittest.TestCase):
    def compare(self, text, **args):
        slow = Print(False).run(text, **args)
        fast = Print(True).run(text, **args)
        self.assertEqual(len(slow.toolhead.moves), len(fast.toolhead.moves))
        for expected, actual in zip(slow.state(), fast.state()):
            self.assertAlmostEqual(expected, actual, places=6)
        self.assertEqual(fast.sd.file_position, len(text.encode()))
        return fast

    def test_same_moves_and_state_as_the_normal_path(self):
        for relative_e in (True, False):
            for seed in range(8):
                with self.subTest(relative_e=relative_e, seed=seed):
                    fast = self.compare(
                        print_file(seed, relative_e), by_object=True
                    )
                    self.assertGreater(fast.taken, 700)

    def test_odd_lines_take_the_normal_path(self):
        for line in (
            "G1 X20 X30", "G1 E1 X40", "G1X50Y60", "N5 G1 X20", "G91",
            "G1 X1 Y1 E1\r", "G2 X30 Y30 I5", "G1 F900", "G1", "",
        ):
            with self.subTest(line=line):
                self.compare(
                    HEAD.format(mode="M83")
                    + "G1 X11 E1\nG1 X12 E1\nG1 X13 E1\nG1 X14 E1\nG1 X15 E1\n"
                    + "EXCLUDE_OBJECT_START NAME=B\nG1 X16 Y16 E1\n"
                    + line + "\nG1 X17 Y18 E1\nG1 X1 Y2 E1\nG90\n"
                    + "EXCLUDE_OBJECT_END NAME=B\nG1 X5 Y6 E1\nG1 X7 E1"
                )

    def test_bad_move_still_stops_the_print(self):
        for line in ("G1 X1.2.3 E1", "G1 X5 F0", "G2 X5 Y5 E1"):
            with self.subTest(line=line):
                fast = Print(True).run(
                    HEAD.format(mode="M83")
                    + "G1 X11 E1\nG1 X12 E1\nG1 X13 E1\nG1 X14 E1\nG1 X15 E1\n"
                    + "EXCLUDE_OBJECT_START NAME=B\nG1 X16 E1\nG1 X17 E1\n"
                    + line + "\nG1 X18 E1\n"
                )
                fast.sd.print_stats.note_error.assert_called_once()

    def test_tool_changes_keep_each_extruders_position(self):
        # Every section ends retracted by 0.8 mm, as slicers leave a tool
        def section(name, count, x):
            return (
                "EXCLUDE_OBJECT_START NAME=%s\nG1 X%d Y20 F9000\n"
                "G1 E.8 F1800\n" % (name, x)
                + "".join("G1 X%d E.05\n" % (x + i % 40) for i in range(count))
                + "G1 E-.8 F1800\nEXCLUDE_OBJECT_END NAME=%s\n" % name
            )

        good, long, short = (
            section("A", 50, 20), section("B", 2000, 90), section("B", 9, 90)
        )
        orders = {
            "one tool": (long + good) * 3,
            "good object first": (
                "T0\n" + good + long + "T1\n" + good + long) * 3,
            "excluded object first": (
                "T0\n" + good + long + "T1\n" + short + good) * 3,
            "change inside the excluded object": (
                "T0\n" + good + long.rsplit("EXCLUDE", 1)[0] + "T1\n"
                + short + good) * 3,
            "less used tool second": (
                "T0\n" + good + short + "T1\n" + long + good) * 3,
        }
        for name, order in orders.items():
            with self.subTest(name):
                text = HEAD.format(mode="M83") + good + order
                toolhead = self.compare(text).toolhead
                self.assertLess(toolhead.longest_e, 0.81)
                # Each tool extruded its own good sections, nothing else
                toolhead.activate(None)
                expected = {"extruder": 0.0, "extruder1": 0.0}
                tool = "extruder"
                for line in text.splitlines():
                    if line in ("T0", "T1"):
                        tool = "extruder" if line == "T0" else "extruder1"
                    elif line == "EXCLUDE_OBJECT_END NAME=A":
                        expected[tool] += 50 * 0.05
                for tool, amount in expected.items():
                    self.assertAlmostEqual(
                        toolhead.parked.get(tool, 0.0), amount, places=6
                    )

    def test_long_skip_still_yields_to_the_reactor(self):
        text = (
            HEAD.format(mode="M83")
            + "G1 X11 E1\nG1 X12 E1\nG1 X13 E1\nG1 X14 E1\nG1 X15 E1\n"
            + "EXCLUDE_OBJECT_START NAME=B\n"
            + "G1 X16.123 Y17.456 E.0123\n" * 20000
        )
        run = Print(True)
        # 0.1 ms per look at the clock, one look every SKIP_BATCH lines
        run.run(text)
        reads = len(text) // 8192
        self.assertGreater(
            run.printer.reactor.pauses,
            reads + 20000 * 0.0001 / exclude_object.SKIP_BATCH / 0.010,
        )


if __name__ == "__main__":
    unittest.main()
