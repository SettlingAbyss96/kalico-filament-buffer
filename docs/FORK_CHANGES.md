# Changes in this fork

This is [SeeingREDTonight/kalico-filament-buffer](https://github.com/SeeingREDTonight/kalico-filament-buffer),
branch `integration-patches`, a fork of
[SettlingAbyss96/kalico-filament-buffer](https://github.com/SettlingAbyss96/kalico-filament-buffer)
at commit `137e431`. The control law, loading, unloading and calibration are unchanged. The patches
fit the plugin into a printer that already has its own macros (Demon Klipper Essentials here), park
routine and Spoolman. Every change is marked `PATCH:` in `filament_buffer.py`, and the new tests are in
`tests/test_fork_patches.py`. All 71 upstream tests still pass.

Running on a modded Sovol SV08 (Kalico, Demon macros, Mellow LLL Plus).

## 1. The learned trim survives restarts (`save_trim`, default on)

**What.** The trim is written to `[save_variables]` as `buffer_trim` on `BUFFER_UNSYNC` (normally
in `PRINT_END`) and on `BUFFER_SET TRIM=`. It is read back at startup, clamped to `trim_limit`.

**Why.** Upstream keeps the trim only in memory, so every Klipper restart started from 1.0 and the
first part of every print after it re-learned the trim, with extra zone changes while it did. On a
printer that rarely changes filament the trim converges once and should stay. Set
`save_trim: False` to get upstream behaviour.

## 2. Custom fault action (`fault_gcode`)

**What.** An optional G-code template run instead of `PAUSE` when the buffer faults (tangle, jam,
impossible sensor state, inlet runout). `{fault}` holds the reason.

**Why.** The printer already had a filament-change park macro used by its other runout sensor
(`_FIL_CHANGE_PARK` in Demon). A plain `PAUSE` skipped it, so a buffer fault parked differently from
every other filament problem. With `fault_gcode` all of them go through the same routine. Without the
option the plugin pauses as upstream does.

## 3. Inlet runout on/off, and switch-sensor status fields (`inlet_runout`, default on)

**What.** `inlet_runout: False` (or `BUFFER_SET RUNOUT=0|1` at runtime) stops an empty inlet from
faulting the print. `printer.filament_buffer` gains `enabled` and `filament_detected`.

**Why.** Macros and UIs written for a `[filament_switch_sensor]` read exactly those two fields
(Demon's runout checks, Mainsail's check before `RESUME`). With them the buffer's inlet switch works as
the printer's runout sensor without changing those macros, and it can be switched off without a
config edit and restart, e.g. while feeding a spool by hand.

## 4. Autoload after a restart with the inlet empty (bug fix)

**What.** Two seconds after `klippy:ready`, an inlet that still reads empty counts as empty.

**Why.** Kalico's `buttons` module only reports inputs that changed from 0. An inlet that was empty
at startup never sent an "absent" event, so `inlet_was_empty` stayed false and the first filament
inserted after a restart did not autoload. A later remove-and-insert did. Filament present at startup
is still not treated as an insert.

## 5. Double tap on the buttons (`feed_double_tap_gcode`, `retract_double_tap_gcode`)

**What.** Two short presses of the same button (each shorter than `double_tap_time`, 0.4 s, and no
further apart) run that button's macro instead of moving. Only when not printing, like the buttons
themselves. A second double tap while the macro runs is ignored.

**Why.** To load or unload the hotend from the buffer itself (e.g. `UNLOAD_FILAMENT`, which heats,
parks and lets the buffer pull the filament back) without walking to the screen. A held press still
moves the buffer as before.

## 6. Spoolman temperature for the double tap (`moonraker_url`, `spool_temp_default`, `BUFFER_SPOOL`)

**What.** In the double tap templates, `{spool_temp}` is the extruder temperature of the active
Spoolman spool's filament, asked from Moonraker (`/server/spoolman/spool_id` and the Spoolman proxy)
when the tap happens. With no active spool, no temperature on the filament or no answer within 4 s it
is `spool_temp_default` (250). `{spool}` holds the id, name, material and temp. The HTTP requests
run in a worker thread while the reactor keeps running. `BUFFER_SPOOL` prints what a tap would use.

**Why.** An unload or load needs the right temperature for the loaded filament, and typing it each
time defeats the point of a button.

## Options added

| Option | Default | |
|---|---|---|
| `save_trim` | True | keep the learned trim in `[save_variables]` |
| `fault_gcode` | none | template run instead of `PAUSE` on a fault, `{fault}` = reason |
| `inlet_runout` | True | an empty inlet faults the print (runtime: `BUFFER_SET RUNOUT=0/1`) |
| `feed_double_tap_gcode`, `retract_double_tap_gcode` | none | macro for a double tap of that button; `{spool_temp}`, `{spool}` available |
| `double_tap_time` | 0.4 s | longest press and gap that count as a tap |
| `moonraker_url` | `http://127.0.0.1:7125` | where to ask for the Spoolman spool |
| `spool_temp_default` | 250 | `{spool_temp}` when Spoolman has no answer |

New command: `BUFFER_SPOOL`. New `BUFFER_SET` option: `RUNOUT=0|1`. New status fields: `enabled`,
`filament_detected`.

## Staying current with upstream

Upstream changes are merged into `integration-patches` by hand, so that the patches survive. Install
from this branch (see the README) and Moonraker updates from here.
