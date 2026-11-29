"""Tests for the SeeingREDTonight fork's patches (see docs/FORK_CHANGES.md).

Uses the stand-in printer objects from test_adapter.py.
Run from the repo root:  python -m unittest discover -s tests -v
"""
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(__file__))
from test_adapter import (  # noqa: E402
    BASE_CONFIG, FakeConfig, FakeGcmd, FakePrinter, FakeSaveVariables, fb,
)


class FakeTemplate:
    def __init__(self, text):
        self.text = text

    def create_template_context(self):
        return {}

    def render(self, ctx):
        out = self.text
        for k, v in ctx.items():
            out = out.replace("{%s}" % k, str(v))
        return out


class FakeGcodeMacro:
    def load_template(self, config, option):
        return FakeTemplate(config.get(option))


def make(extra=None, saved=None):
    printer = FakePrinter()
    printer.objects["gcode_macro"] = FakeGcodeMacro()
    if saved is not None:
        printer.objects["save_variables"] = FakeSaveVariables(saved)
    values = dict(BASE_CONFIG)
    values.update(extra or {})
    buf = fb.FilamentBuffer(FakeConfig(printer, values))
    printer.send_event("klippy:connect")
    printer.send_event("klippy:ready")
    return printer, buf


class Base(unittest.TestCase):
    extra = None
    saved = None

    def setUp(self):
        self.printer, self.buf = make(self.extra, self.saved)
        self.pins = self.printer.objects["buttons"].pins
        self.cmds = self.printer.objects["gcode"].commands
        self.gcode = self.printer.objects["gcode"]

    def press(self, pin, state, dt=0.05):
        self.printer.reactor.now += dt
        self.pins[pin](self.printer.reactor.now, state)

    def tick(self, de):
        self.printer.objects["extruder"].e += de
        self.printer.reactor.now += 0.1
        self.buf._update(self.printer.reactor.now)

    def run_callbacks(self):
        cbs, self.printer.reactor.callbacks = self.printer.reactor.callbacks, []
        for cb in cbs:
            cb(self.printer.reactor.now)


class TestSavedTrim(Base):
    saved = {"buffer_trim": 1.2}   # out of range on purpose

    def test_saved_trim_is_loaded_and_clamped(self):
        self.assertAlmostEqual(self.buf.ctrl.trim, 1.0 + self.buf.ctrl.trim_limit)

    def test_unsync_and_set_trim_save_it(self):
        self.press("!buffer:PB7", 1)
        self.cmds["BUFFER_SYNC"](FakeGcmd())
        self.cmds["BUFFER_UNSYNC"](FakeGcmd())
        self.assertTrue(any(s.startswith("SAVE_VARIABLE VARIABLE=buffer_trim")
                            for s in self.gcode.scripts))
        self.gcode.scripts.clear()
        self.cmds["BUFFER_SET"](FakeGcmd(trim=0.98))
        self.assertIn("SAVE_VARIABLE VARIABLE=buffer_trim VALUE=0.98000",
                      self.gcode.scripts)


class TestSaveTrimOff(Base):
    extra = {"save_trim": "False"}
    saved = {"buffer_trim": 1.03}

    def test_nothing_loaded_or_saved(self):
        self.assertEqual(self.buf.ctrl.trim, 1.0)
        self.cmds["BUFFER_SET"](FakeGcmd(trim=0.98))
        self.assertFalse(any("buffer_trim" in s for s in self.gcode.scripts))


class TestFaultGcode(Base):
    extra = {"fault_gcode": "MY_PARK REASON='{fault}'"}

    def test_fault_runs_fault_gcode_instead_of_pause(self):
        self.printer.objects["print_stats"].state = "printing"
        self.buf._pause(self.printer.reactor.now, "jam")
        self.assertIn("MY_PARK REASON='jam'", self.gcode.scripts)
        self.assertNotIn("PAUSE", self.gcode.scripts)


class TestInletRunout(Base):
    def runout_while_printing(self):
        self.press("!buffer:PB7", 1)
        self.cmds["BUFFER_SYNC"](FakeGcmd())
        self.printer.objects["print_stats"].state = "printing"
        self.tick(1.0)
        self.press("!buffer:PB7", 0)

    def test_status_reads_like_a_filament_switch_sensor(self):
        self.press("!buffer:PB7", 1)
        st = self.buf.get_status(0)
        self.assertTrue(st["enabled"])
        self.assertTrue(st["filament_detected"])
        self.cmds["BUFFER_SET"](FakeGcmd(runout=0))
        self.press("!buffer:PB7", 0)
        st = self.buf.get_status(0)
        self.assertFalse(st["enabled"])
        self.assertFalse(st["filament_detected"])

    def test_runout_off_does_not_fault(self):
        self.cmds["BUFFER_SET"](FakeGcmd(runout=0))
        self.runout_while_printing()
        self.assertEqual(self.printer.reactor.callbacks, [])

    def test_runout_on_faults(self):
        self.runout_while_printing()
        self.assertEqual(len(self.printer.reactor.callbacks), 1)


class TestAutoloadAfterStartup(Base):
    def test_inlet_empty_at_startup_counts_as_empty(self):
        # Kalico sends no event for an input that stays 0 at startup
        self.press("buffer:PB4", 1)            # slider at rest
        self.buf._inlet_settled(self.printer.reactor.now)
        self.press("!buffer:PB7", 1)           # first insert after restart
        self.assertEqual(len(self.printer.reactor.callbacks), 1)
        self.run_callbacks()
        self.assertIn("BUFFER_LOAD", self.gcode.scripts)

    def test_inlet_full_at_startup_is_still_not_an_insert(self):
        self.press("buffer:PB4", 1)
        self.press("!buffer:PB7", 1)
        self.buf._inlet_settled(self.printer.reactor.now)
        self.assertEqual(self.printer.reactor.callbacks, [])


class TestDoubleTap(Base):
    extra = {"retract_double_tap_gcode": "UNLOAD_FILAMENT TEMP={spool_temp}",
             "moonraker_url": "http://127.0.0.1:1",   # nothing listens
             "spool_temp_default": "245"}

    def test_double_tap_runs_the_macro_with_the_fallback_temp(self):
        pin = "!buffer:PB13"
        self.press(pin, 1)
        self.press(pin, 0, dt=0.1)
        self.press(pin, 1, dt=0.1)
        self.assertTrue(self.buf.double_tap_running)
        self.run_callbacks()
        self.assertIn("UNLOAD_FILAMENT TEMP=245", self.gcode.scripts)
        self.assertFalse(self.buf.double_tap_running)

    def test_slow_presses_are_ordinary_moves(self):
        pin = "!buffer:PB13"
        self.press(pin, 1)
        self.press(pin, 0, dt=1.0)    # too long for a tap
        self.press(pin, 1, dt=0.1)
        self.assertFalse(self.buf.double_tap_running)
        self.assertEqual(self.buf.button_held, "key_retract")

    def test_buffer_spool_reports_the_fallback(self):
        g = FakeGcmd()
        self.cmds["BUFFER_SPOOL"](g)
        self.assertIn("using 245 C", g.responses[-1])


if __name__ == "__main__":
    unittest.main()
