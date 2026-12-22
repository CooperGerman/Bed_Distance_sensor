# Bed Distance Sensor — Klipper Plugin Rework

> Analysis of the current `klipper/BDsensor.py` + `klipper/BD_sensor.c` plugin, a comparison
> against the in-tree `probe_eddy_current` (LDC1612, eddy probe) and out-of-tree `beacon_klipper`
> (Beacon eddy probe), a catalogue of the current implementation's shortcuts, and a proposal for
> a clean ground-up plugin structured around Klipper's probe framework.

---

## 1. Why this rework, and how the three implementations differ

### 1.1 The motivation

The current BDsensor Klipper plugin **is not a probe driver** in the sense that the eddy and Beacon
plugins are. It is a **replacement probe implementation**: a fork of Klipper's `probe.py` combined
with a hardware wrapper, bolted on to Klipper by overwriting the probe object, re-registering
probe G-code commands, monkeypatching a `probe.py` method, and installing itself into the Klipper
source tree by symlink + `Makefile` edit.

Consequences of that structure:

* It duplicates ~900 lines of Klipper's probe framework and has already drifted from upstream
  (the forked code is from an older `probe.py` generation and is missing later refactors such as
  `ProbeParameterHelper`, `SampleAveragingHelper`, `ProbeCommandHelper`, `LookupZSteppers`).
* It reaches into private state of other Klipper modules to implement "rapid scan"
  (`bed_mesh.bmc.probe_mgr.probe_helper`, `quad_gantry_level.probe_helper`,
  `gcode_move.last_position` / `base_position`).
* It monkeypatches `probe.ProbePointsHelper.start_probe` **process-wide** to get retry behaviour,
  which affects every probe consumer.
* Its "rapid scan" is a host-reactor timer that polls the sensor one reading per tick during a
  move, correlated to the toolhead by lookahead print-time — instead of streaming timestamped
  samples from the MCU.
* Its Z homing endstop performs a **bit-banged I²C read inside a C timer callback on the main
  MCU**.
* Its real-time Z adjustment pokes stepper structures and GPIO from a C timer, and the host
  pushes stepper step-rate / OID data over the same I²C command channel.
* Installation symlinks `BD_sensor.c` into `klippy/../src`, edits `src/Makefile`, and a script
  `sed -i`s `src/Makefile` and `scripts/buildcommands.py` before `make`, then `git checkout`s them
  afterwards.

By contrast, `probe_eddy_current.py` and `beacon.py` both treat the probe as a **sensor + pluggable
probing strategies**, and delegate the generic probe surface (PROBE / PROBE_ACCURACY /
PROBE_CALIBRATE / Z_OFFSET_APPLY_PROBE, calibration formula, offsets, sample averaging, Z-stepper
discovery, homing endstop) to Klipper's `probe.py` helpers and the sanctioned
session protocol.

### 1.2 The three implementations compared

#### BDsensor (current plugin)

| Aspect | Detail |
|---|---|
| Sensor bus | **Bit-banged soft I²C on two GPIOs of the printer MCU** (`BD_sensor.c`, host-side Python `I2C_BD_send`). Not a hardware I²C peripheral. |
| MCU side | A C module (`BD_sensor.c`, 702 lines) linked into the *main* printer MCU: `config_I2C_BD`, `I2CBD` (request/response), `BDendstop_home` (homing endstop), plus a timer (`bd_event`) for real-time Z adjustment. |
| Sample delivery | **Host-polled request/response**: `lookup_query_command("I2CBD ...", "I2CBDr ...")`. The host issues one `CMD_READ_DATA` query and blocks for the response. Each sample is a host↔MCU round trip. |
| Rapid scan | Host reactor timer `scan_sample_event` registered via `register_lookahead_callback`; it keeps a list of lookahead print-times (`_probe_times`) and, for each, reads one distance value and derives toolhead position from `get_past_mcu_position(pos_time)`. |
| Timestamps | None on the wire. The host associates a sample with the *lookahead print-time it queued*, not with an MCU clock. Sensor latency is implicit. |
| Homing endstop | MCU `BDendstop_home` timer calls `read_endstop_pin()` → `BD_i2c_read()` (bit-bang) and triggers trsync when distance ≤ `homing_pose`. A firmware "switch mode" lets the sensor compare a threshold itself (used for collision homing). |
| Probe strategies | Just two: a plunge flow (`_probe`, which is itself a Klipper homing move to the threshold, then a distance read) and the rapid-scan timer. No contact/tap strategy, no analog trigger abstraction. |
| Calibration | Dumbest: host has only `z_offset` + `position_endstop`. The "calibration" is a firmware routine (`BD_calibrate`) that walks the sensor through a height ramp and stores a table in sensor flash; the host does not model the response curve. |
| Real-time Z | **Yes** — host pushes stepper OID, steps/mm, dir invert, sampling time via commands 1025–1032; MCU timer `adust_Z_calc` / `adjust_z_move` nudges the Z steppers while printing. |
| Extra | Nozzle-collision homing/calibration; auto-calibration ramp; version-string capability detection (`switch_mode` from `V1.x` in the version string). |
| Integration | **Replaces** the probe framework (see §2). |

#### `probe_eddy_current` (in-tree reference)

| Aspect | Detail |
|---|---|
| Sensor bus | **LDC1612 over hardware SPI** to the printer MCU (`sensor_ldc1612.c`). |
| MCU side | `sensor_ldc1612.c` streams sample batches; host subscribes through `LDC1612.add_client`. |
| Sample delivery | **Streamed batches** with timestamps; host matches to print-time windows through `EddyGatherSamples` (`_pull_measurements(start_time, end_time)`). |
| Timestamps | Samples carry timestamps; `_lookup_toolhead_pos(pos_time)` interpolates position at sample time. |
| Homing endstop | `trigger_analog.MCU_trigger_analog` with the C module `trigger_analog.c` (`trigger_analog_home`) — an endstop that triggers on a filtered analog value in C. (Contact/tap has a separate strategy.) |
| Probe strategies | Three, each implementing only `start_probe_session / run_probe / pull_probed_results / end_probe_session`: `EddyDescend` (plunge), `EddyTap` (contact/tap), `EddyScanningProbe` (scan & rapid_scan). |
| Calibration | `EddyCalibration`: piecewise freq↔height model with bisect lookups + `[temperature_probe]` drift compensation. |
| Real-time Z | **No** — eddy is mesh/trigger based, no closed-loop Z follower. |
| Integration | **Plugs in**: `probe.ProbeCommandHelper`, `probe.SampleAveragingHelper`, `probe.LookupZSteppers`, `trigger_analog`, `LookupZSteppers`; `printer.add_object('probe', self)` is the sanctioned registration. |


#### Beacon (`beacon_klipper`, out-of-tree reference)

| Aspect | Detail |
|---|---|
| Sensor bus | **Own MCU** over its own serial/USB link (`MCU(config, SecondarySync(...))`, `printer.add_object("mcu "+name, self._mcu)`). Firmware is its own project (`.dfu` firmwares in the repo). |
| MCU side | Beacon firmware streams `beacon_data` sample batches; host buffers and correlates them (`_handle_beacon_data`, `streaming_session`, `_get_position_at_time`, `_sample`). Also `beacon_status` / `beacon_contact` messages. |
| Sample delivery | Streamed batches with clock32→time conversion. |
| Timestamps | Explicit: samples carry an MCU clock; host converts to print-time. |
| Homing endstop | Dedicated C endstop in Beacon firmware (`beacon_home`, `BeaconEndstopWrapper`); separate `BeaconContactEndstopWrapper` for contact. |
| Probe strategies | Two modes (`proximity` streamed measurement at a probe height, `contact` tap), plus a separate `beacon_mesh` for continuous path scanning. |
| Calibration | `BeaconModel` (polynomial per model, `ModelManager`), temperature model (`BeaconTempModelBuilder`), `BEACON_CALIBRATE`, `BEACON_AUTO_CALIBRATE`. |
| Real-time Z | **No** (Beacon uses mesh + trigger point). |
| Extra | Backlash estimation, `BEACON_POKE`, `BEACON_STREAM`, accelerometer passthrough, webhooks (`beacon/status`, `beacon/dump`). |
| Integration | Similar to eddy: own probe object; wraps `G28`/`BED_MESH_CALIBRATE`/`Z_TILT_ADJUST`/`QUAD_GANTRY_LEVEL`/`SCREWS_TILT_ADJUST`/`DELTA_CALIBRATE` by **saving and calling the previous handler** (`self.prev_gcmd(gcmd)`), not by rewriting module internals. |

### 1.3 Summary differences table

| Aspect | BDsensor | probe_eddy_current | Beacon |
|---|---|---|---|
| Bus | Bit-banged soft I²C on two printer-MCU GPIOs | Hardware SPI (LDC1612) on printer MCU | Own MCU, own serial link |
| Sample delivery | Host-polled request/response | MCU streamed batches | MCU streamed batches |
| On-wire timestamp | No (host-assigned lookahead print-time) | Yes | Yes (clock32) |
| Homing endstop | Bit-bang I²C inside C endstop timer; optional firmware switch mode | `trigger_analog.c` endstop | Firmware endstop |
| Probe strategies | Plunge + host-timer "rapid scan" | Descend / Tap / Scan | Proximity / Contact / `beacon_mesh` |
| Calibration model | Firmware table + `z_offset` | Host piecewise model + drift comp | Host polynomial model + temp model |
| Real-time Z follower | **Yes (C timer pokes steppers)** | No | No |
| Integration style | Replaces probe framework; monkeypatches | Plugs into probe framework | Own probe object; handler wrapping |
| Install | Symlink + `Makefile` edit | In-tree | Own firmware + MCU object |

---


## 2. Key identified misimplemented features

The following are concrete violations of Klipper's extension patterns, each with the file/line
evidence in the current plugin.

### 2.1 Probe object is overwritten, not registered

`load_config()` does:

```python
bdl = BDsensorEndstopWrapper(config)
bd_probe = BDPrinterProbe(config, bdl)
printer.add_object('probe', bd_probe)
```

`printer.add_object('probe', ...)` overwrites any existing `probe` object (there is no guard).
On a printer that also has `[probe]`/`[bltouch]`/`[smart_effector]`, the last loader wins and the
other is silently lost. The sanctioned pattern is that exactly one component owns `'probe'` and
drivers either expose `setup_pin('endstop','z_virtual_endstop')` or are themselves the owner via
`add_object`; the eddy probe owns it through `PrinterEddyProbe` and is configured with
`load_config_prefix` so it cannot collide with `[probe]`.

### 2.2 Probe G-code commands are re-registered by the plugin

`BDPrinterProbe.__init__` registers `PROBE`, `QUERY_PROBE`, `PROBE_CALIBRATE`, `PROBE_ACCURACY`,
`Z_OFFSET_APPLY_PROBE` itself, duplicating `probe.ProbeCommandHelper`. The plugin also carries its
own copies of `calc_probe_z_average`, `run_single_probe`, `_calc_mean`/`_calc_median`, the sample
tolerance loop, the calibrate formula, and `ProbeResult` fallback — all of which live in
`probe.py`/`manual_probe.py` today. The eddy probe instead constructs `probe.ProbeCommandHelper`
and exposes only `get_status`, `get_offsets`, `get_probe_params`, `start_probe_session`.

### 2.3 `ProbePointsHelper.start_probe` is monkeypatched process-wide

`_wrap_start_probe_with_retry()` replaces `probe.ProbePointsHelper.start_probe` globally at import
time to retry rapid scans. This mutates `probe.py` behaviour for every probe in the process and
cannot be expressed as a plugin-local contract. The clean equivalent is to return an error from
`pull_probed_results()` (as `EddyGatherSamples` does by deferring errors to `pull_probed()`) and
let the strategy/`SampleAveragingHelper` own retry semantics.

### 2.4 Private attribute reach-in across modules

* `start_probe_session()` reads
  `bed_mesh.bmc.probe_mgr.probe_helper.probe_points` and
  `quad_gantry_level.probe_helper.probe_points` to know how many points a rapid scan will visit.
* `_get_next_probe_xy()` reads `bedmesh.bmc.probe_mgr.probe_helper` again.
* `bd_update_event()` reads `gcode_move.last_position` and `base_position`.
* `BD_real_time()` / `bd_update_z()` walk `kin.get_steppers()` and call
  `stepper.get_oid()`, `stepper.get_dir_inverted()`, `stepper.get_step_dist()` to feed the MCU
  real-time loop.

None of these are public APIs. The eddy probe obtains toolhead kinematics through
`toolhead.get_kinematics()` + `kin.calc_position(kin_spos)` and gets its point list from the
command's own parameters / the helper it is passed.



### 2.5 "Rapid scan" is a host-reactor polling hack

`scan_sample_event(eventtime)` loops over `self._probe_times` (filled by
`register_lookahead_callback`) and calls `BD_Sensor_Read(0)` once per point, sleeping 0.002 s
inside the reactor between reads. There is no MCU-side timestamp: the sample is attributed to
the lookahead print-time that was queued, and position is reconstructed with
`get_past_mcu_position(pos_time)`. Risks:

* The sample is read *after* the toolhead has moved past the point; the mapping is only as good as
  the lookahead scheduling.
* Errors cannot be retried per point (the toolhead has already moved on), so the entire scan must
  be redone — hence the monkeypatch in §2.3.
* It cannot run at a sample rate higher than the host's reactor tick + the I²C round-trip.
* `pull_probed_results()` busy-waits with `toolhead.dwell(0.1)` up to a 10 s timeout while the
  reactor callback produces results.

The eddy/Beacon equivalents stream timestamped samples from the MCU and correlate them to
`[start_time, end_time]` windows; nothing blocks the reactor inside a callback.

### 2.6 Z homing endstop bit-bangs I²C inside a C timer

`command_BDendstop_home` installs an `endstop_event` timer; on each tick `read_endstop_pin()`
calls `BD_i2c_read()`, which does a full bit-banged 11-clock read on the two GPIOs. This runs at
sample_time granularity (30 ms or 6 ms depending on switch mode) on the *main* MCU, in a timer
callback alongside stepper timing. It also has a "switch mode" where the sensor firmware itself
compares a threshold; switching between modes is done with `BD_i2c_write(CMD_SWITCH_MODE)` from
the command handler. The eddy/Beacon pattern is an endstop object that reads a *sampled* value or
analog trigger prepared by the sensor module, not a synchronous I²C transaction inside the
endstop callback.

### 2.7 Real-time Z adjustment reaches into stepper internals

`bd_event` + `adust_Z_calc` + `adjust_z_move` in `BD_sensor.c` compute a step delta from
(sensor distance, `cur_z`, `adj_z_range`, `steps_per_mm`) and directly toggle `s->step_pin` /
`s->dir_pin` for up to `NUM_Z_MOTOR` (6) steppers. The host configures this by sending
`CMD_Z_INDEX`/`CMD_CUR_Z`/`CMD_ADJ_Z`/`CMD_DIR_INV`/`CMD_STEP_MM`/`CMD_ZOID`/`CMD_RT_SAMPLE_TIME`/
`CMD_RT_RANGE` (1025–1032) and `BD_ZOID` = `stepper.get_oid()`. This is not part of the probe
abstraction at all; it is a closed-loop Z follower that relies on private stepper structure layout
in `stepper.h` and will break when Klipper's stepper internals change.

### 2.8 Installation mutates the Klipper source tree

`install_BDsensor.sh` symlinks `BDsensor.py` into `klippy/extras/` and `BD_sensor.c` into
`klipper/src/`, appends `src-y += BD_sensor.c` to `src/Makefile`, and `make_with_bdsensor.sh`
`sed -i`s `src/Makefile` and `scripts/buildcommands.py` before `make`, then `git checkout`s them
after. The firmware must be recompiled with a modified source tree for the sensor to work at all.
(Eddy is in-tree; Beacon builds its own separate firmware for its own MCU.)



### 2.9 Version/capability detection is string matching scattered through the code

`switch_mode` is derived from `"V1.0 "`/`"V1.1 "`/`"V1.2 "` substrings in the version string read
over I²C, and re-checked in `home_start`, `BD_calibrate`, `multi_probe_end`, `bd_update_z`,
`start_probe_session`, etc. A clean design does one `klippy:connect` handshake and stores
capability flags on the sensor object (cf. `BeaconProbe._handle_connect` / `_check_mcu_version`).

### 2.10 Calibration is a blocked loop with inline waits

`BD_calibrate` runs a firmware ramp: it sets `SET_KINEMATIC_POSITION Z=0`, moves Z in 0.1 mm steps
for 40 iterations with `dwell(0.2)`/`wait_moves()`/`dwell(0.2)` per step, sends `ncount` four
times per step, then `CMD_END_CALIBRATE` and reads back 40 calibration values with `dwell(0.03)`
each. `BD_read_calibration` prints each value. This belongs behind an explicit calibration tool
class (cf. `EddyCalibrationTool`, `BEACON_CALIBRATE`), with a calibration model (piecewise or
table) stored in config rather than only in sensor flash, and a defined result message.

### 2.11 Offset bookkeeping is duplicated and inconsistent

The plugin has both `ProbeOffsetsHelper` (x/y/z_offset) and `HomingProbeOffsetsHelper`
(homing_probe_x/y/z_offset) and manually adds `endstop_bdsensor_offset` + `z_offset` in `_probe`,
`scan_sample_event`, and the rapid-scan branch of `run_probe`. The comment in `_probe` about
"issue #263" and "add back one z_offset" shows the single-application of z_offset is already
fragile. The eddy probe keeps `EddyProbeOffsets` (x/y only) and lets the calibration apply
z; offsets are applied once, in one place.

### 2.12 Non-standard `QUERY_PROBE`

`query_endstop()` prints `"params:%d"` from `gcode.respond_info` on every call (side effect inside
a status query) and returns the I²C endstop read. `ProbeCommandHelper.cmd_QUERY_PROBE` expects a
callable `query_endstop(print_time)` returning a bool and handles reporting itself.

---


## 3. Identified improvement path

The goal is to convert the plugin from "a fork of `probe.py`" into "a sensor driver plus
probing strategies" that uses Klipper's probe framework as-is.

### 3.1 Split transport from policy

Move every wire-level detail (I²C bit-bang command numbers, 1015–1033, the 10.24 sentinel,
validity ranges, retry counts/delays, version handshake) into a dedicated
`BDSensorHelper` class that owns the MCU command object. The probe code must never see a raw
command number or call `I2C_BD_send` directly. Expose a small, typed API:

* `read_distance()` — one validated distance (mm); raises on invalid.
* `read_raw()` — raw sensor counts (for calibration/diagnostics).
* `read_endstop()` — the sensor's digital endstop state.
* `version()` / `capabilities` — populated once at `klippy:connect`.
* `configure_rt_*` / `start_ramp_*` — the configuration/calibration command sequences that are
  currently inline in `BD_real_time` and `BD_calibrate`.

### 3.2 Move sampling into the MCU C module (streaming)

Replace the host-polled `I2CBD` request/response with a streaming model:

* The C module samples the sensor on a timer and emits **timestamped batches** (`bd_data`-style
  response, like `sensor_ldc1612.c` / `ldc1612.py`'s `_process_batch`).
* The host accumulates batches in a `BDGatherSamples` object (analogue of `EddyGatherSamples`)
  and matches them to `[start_time, end_time]` windows for probing.
* An endstop object triggers from the **sampled** value (an `analog`-style trigger in C, cf.
  `trigger_analog.c`), instead of doing an I²C read inside the endstop timer.

This makes `scan`/`rapid_scan` first-class (toolhead position is interpolated at the sample clock)
and removes the reactor-polling race.

### 3.3 Reuse `probe.py` helpers wholesale

* `probe.ProbeCommandHelper` for PROBE / QUERY_PROBE / PROBE_CALIBRATE / PROBE_ACCURACY /
  Z_OFFSET_APPLY_PROBE (delete the forked copies and the plugin's own registrations).
* `probe.ProbeParameterHelper` (or a small subclass adding `SAMPLE_TIME`) for sample params.
* `probe.SampleAveragingHelper` around each strategy for the sample/tolerance/retract loop.
* `probe.ProbeOffsetsHelper` / a BD-specific offsets subclass for offsets.
* `probe.LookupZSteppers` (+ a `HomingViaProbeHelper`-style endstop) for homing and stepper
  discovery — no reaching into `kin.get_steppers()` for OIDs.

### 3.4 Introduce probing strategies implementing the session protocol

Mirror `probe_eddy_current`:

* `BDDescend` — plunge to the trigger threshold (via `HomingMove`/`probing_move`), then take a
  distance sample; result = toolhead z minus distance, with offsets applied once.
* `BDScanProbe` — scan / rapid_scan using the streamed samples + `register_lookahead_callback`,
  returning immediately from `run_probe` in rapid mode and flushing lookahead in
  `pull_probed_results` (exactly `EddyScanningProbe`).
* `BDTap` — the nozzle-collision/contact flow currently in `adjust_probe` / `M102 S-6`, using
  `HomingMove` with a contact endstop.

With strategies in place, `bed_mesh`'s own `RapidScanHelper` (which calls
`probe.start_probe_session` with `METHOD=scan/rapid_scan`) drives scanning — **no monkeypatch of
`ProbePointsHelper`** is needed.



### 3.5 Model the sensor calibration

Add a `BDCalibration` class (cf. `EddyCalibration`) that holds the sensor calibration (at minimum
the validity range and the sensor's response table; ideally a piecewise model persisted in config
like the eddy `calibrate` option), applies temperature/drift compensation if available, and
provides `raw_to_dist()` / `dist_to_raw()`. Put the ramp routine in a `BDCalibrationTool` with a
`BDSENSOR_CALIBRATE` command (cf. `EddyCalibrationTool`, `BEACON_CALIBRATE`).

### 3.6 Separate the real-time Z follower from the probe

The real-time Z adjustment is not a probe. Build it as its own component (`BDRealtimeHelper`)
with an explicit, event-driven interface (`stepper_enable:motor_off`, `gcode_move` z tracking,
`toolhead` position), and implement the step generation in a Klipper-style C object rather than
toggling stepper pins. If it remains intrusive, document it as an opt-in add-on, not part of the
probing/endstop driver.

### 3.7 Capability handshake at connect

Do the version negotiation once in `klippy:connect` (send `CMD_READ_VERSION`, parse it, set
capability booleans like `has_switch_mode`, `has_collision`). All feature checks then read the
cached flags.

### 3.8 Installation

Drop the source-tree mutation: build the C module as an in-tree driver, or (if it must stay
out-of-tree) at minimum avoid `sed -i` on `scripts/buildcommands.py` and `Makefile`. The cleanest
option is to follow the eddy model and get `BD_sensor.c` upstreamed into `klipper/src/` so the
plugin becomes pure Python (`klippy/extras/bdsensor.py`) plus a config section.



---

## 4. Proposed rework — classes and files

### 4.1 File layout

Split into a small package under `klippy/extras/bdsensor/`:

```
klippy/extras/bdsensor/
  __init__.py        # load_config / load_config_prefix + re-exports
  transport.py       # BDSensorHelper: MCU commands, wire protocol, validity/retry, version
  calibration.py     # BDCalibration (raw<->dist model, ranges, drift) + BDCalibrationTool
  gathering.py       # BDGatherSamples: buffered, timestamped sample windows
  strategies.py      # BDDescend, BDScanProbe, BDTap (session protocol)
  realtime.py        # BDRealtimeHelper: closed-loop Z follower (opt-in, not a probe)
  probe.py           # PrinterBDProbe: the `probe` object wiring it all together
src/
  bd_sensor.c        # MCU module: streaming sampler + analog-style endstop trigger
```

(If a package is undesirable, a single `bdsensor.py` module with the classes split by section is
acceptable; the class boundaries are what matter.)

### 4.2 Classes

#### `transport.BDSensorHelper` — MCU/wire layer

Owns the C object OID, command queue, `lookup_query_command`/`lookup_command` objects, and the
`klippy:connect` handshake.

```python
class BDSensorHelper:
    def __init__(self, config): ...
    def read_distance(self) -> float:      # validated mm, raises printer.command_error
    def read_raw(self) -> int:             # raw counts
    def read_endstop(self) -> bool:        # sensor digital endstop
    def version(self) -> str:              # parsed at connect; cached
    def capabilities(self) -> dict:        # {"switch_mode": bool, "collision": bool}
    def set_rt_state(self, z, adj_range, steppers):  # real-time config (or via realtime.py)
    def ramp_begin(self) -> None: ...      # ramping helpers used by BDCalibrationTool
    def ramp_step(self, idx: int) -> None: ...
    def ramp_end(self) -> list[int]: ...
```

Subscribes to `bd_data` batch messages and fans them out to registered clients (the
`BDGatherSamples` object), exactly like `LDC1612.add_client`.

#### `calibration.BDCalibration` — sensor model

```python
class BDCalibration:
    def __init__(self, config):
        # 'calibrate' config option (like eddy): "raw:z,raw:z,..."
        ...
    def raw_to_dist(self, raw) -> float: ...
    def dist_to_raw(self, dist) -> int: ...
    def valid_range(self) -> tuple[float, float]: ...
    def register_drift_compensation(self, comp): ...
    def verify_calibrated(self): ...
```

`BDCalibrationTool` registers `BDSENSOR_CALIBRATE` and `BDSENSOR_READ_CALIBRATION`, drives the
ramp through `transport.ramp_*`, and saves via `configfile.set` (like `EddyCalibrationTool`).

#### `gathering.BDGatherSamples` — sample correlation

```python
class BDGatherSamples:
    def __init__(self, printer, sensor_helper):
        sensor_helper.add_client(self._add_sensor_message)
    def _add_sensor_message(self, batch): ...
    def add_probe_request(self, cb, start_time, end_time, *args): ...
    def _await_sensor_messages(self): ...
    def pull_probed(self): ...     # raises deferred errors here
    def finish(self): ...
```

Mirrors `EddyGatherSamples`: errors are latched and raised in `pull_probed()` (the gcode thread),
never inside a reactor callback.



#### `strategies.BDDescend` / `BDScanProbe` / `BDTap` — session protocol

Each implements only:

```python
def start_probe_session(self, gcmd) -> self
def run_probe(self, gcmd)
def pull_probed_results(self) -> list[ProbeResult]
def end_probe_session(self)
```

* `BDDescend` — `run_probe` ensures homed, does a `probing_move` to the threshold (via a
  `HomingViaProbeHelper`-style endstop), then measures the distance from the streamed samples at
  that time window; result is a `manual_probe.ProbeResult`.
* `BDScanProbe` — `run_probe` registers `lookahead_callback` and returns; `pull_probed_results`
  flushes lookahead (`toolhead.get_last_move_time()`) and gathers results from `BDGatherSamples`.
  `start_probe_session` reads `METHOD` (`scan`/`rapid_scan`) from `gcmd`.
* `BDTap` — `HomingMove` with a contact endstop for collision-based zeroing.

#### `realtime.BDRealtimeHelper` — real-time Z follower (non-probe)

```python
class BDRealtimeHelper:
    def __init__(self, config, sensor): ...
    def enable(self, height): ...     # BD_REALTIME_HEIGHT=...
    def disable(self): ...
```

Handles `stepper_enable:motor_off`, tracks `gcode_move` z, and pushes the remote Z parameters.
It reads stepper data only through `probe.LookupZSteppers`-style public helpers, not
`kin.get_steppers()` OID poking.

#### `probe.PrinterBDProbe` — the `probe` object

```python
class PrinterBDProbe:
    def __init__(self, config):
        self.calibration = BDCalibration(config)
        BDCalibrationTool(config, self.calibration)
        self.sensor = BDSensorHelper(config)
        self.offsets = BDProbeOffsets(config)       # x/y (and optional z) via ProbeOffsetsHelper
        self.params = BDParameterHelper(config)     # probe.ProbeParameterHelper + SAMPLE_TIME
        self.mcu_probe = BDEndstopWrapper(config, ...)  # homing endstop (HomingViaProbeHelper)
        self.descend = probe.SampleAveragingHelper(
            config, self.params, BDDescend(...).start_probe_session)
        self.scan = BDScanProbe(...)
        self.tap = probe.SampleAveragingHelper(
            config, self.params, BDTap(...).start_probe_session)
        self.cmd_helper = probe.ProbeCommandHelper(config, self)
        self.printer.add_object('probe', self)
    def get_offsets(self, gcmd=None): ...
    def get_probe_params(self, gcmd=None): ...
    def get_status(self, eventtime): ...
    def start_probe_session(self, gcmd):
        method = gcmd.get('METHOD', 'automatic').lower()
        if method in ('scan', 'rapid_scan'): return self.scan.start_probe_session(gcmd)
        if method == 'tap':                  return self.tap.start_probe_session(gcmd)
        return self.descend.start_probe_session(gcmd)
```

### 4.3 `BD_sensor.c` changes (MCU side)

* Add a `bd_start_stream` / `bd_stop_stream` command pair; a timer samples the sensor at a
  configurable rate and emits `bd_data` batches with `clock` timestamps (like
  `sensor_ldc1612.c`).
* Replace the endstop's in-timer `BD_i2c_read()` with a check against the latest sampled value,
  and/or add a `trigger_analog`-style trigger object (threshold + hysteresis) triggered from the
  sampler.
* Keep the existing `config_I2C_BD` bit-bang helpers for the sensor's own command protocol
  (version, calibrate, switch mode) but move them out of timing-critical callbacks.
* For the real-time follower, model the step generation as a proper Klipper object (or clearly
  document the stepper-structure dependency).

### 4.4 Config surface

```ini
[bdsensor]
sda_pin: mcu:probe_pin
scl_pin: mcu:bltouch_control_pin
delay: 10
x_offset: -14.29
y_offset: 6.87
# sensor-visible trigger distance (replaces position_endstop semantics)
trigger_distance: 2.0
# calibration
calibrate: ...            # optional raw:z pairs, like probe_eddy_current
# probe params (delegated to ProbeParameterHelper)
speed: 5
samples: 3
samples_tolerance: 0.02
samples_tolerance_retries: 5
samples_result: median
# optional real-time follower (separate helper)
realtime_z: False
[probe_eddy_current] …   # not used; bdsensor owns 'probe'
```

G-code surface: the standard `PROBE`, `QUERY_PROBE`, `PROBE_CALIBRATE`, `PROBE_ACCURACY`,
`Z_OFFSET_APPLY_PROBE` (from `ProbeCommandHelper`), plus sensor-specific:
`BDSENSOR_CALIBRATE`, `BDSENSOR_READ_CALIBRATION`, `BDSENSOR_VERSION`, `BDSENSOR_DISTANCE`, and
(if kept) `BDSENSOR_SET`/`M102` compatibility shims, and `BD_REALTIME_HEIGHT=...` for the
follower.

---


## 5. Mode flowcharts

The diagrams below describe the **proposed** (clean) flow. Notes call out where the current
plugin differs.

### 5.1 G28 Z homing (plunge via probe endstop)

```mermaid
flowchart TD
    A[G28 Z] --> B[homing state: add_stepper via LookupZSteppers]
    B --> C[homing_move_begin event]
    C --> D[mcu_probe.home_start via HomingViaProbeHelper]
    D --> E[MCU endstop object armed<br/>threshold = trigger_distance]
    E --> F[Sensor sampler timer in C<br/>compares latest sample to threshold]
    F -->|sample <= threshold| G[trsync trigger]
    F -->|not yet| F
    G --> H[homing_move_end]
    H --> I[set_kinematic_position / z_offset applied once]
    I --> J[end_probe_session / probe_finish]
    %% Current plugin: endstop_event calls BD_i2c_read inside the C timer
    %% instead of comparing the latest sampled value (see §2.6).
```

### 5.2 `PROBE` (descend strategy, one sample loop)

```mermaid
flowchart TD
    A[PROBE] --> B[ProbeCommandHelper.cmd_PROBE]
    B --> C[run_single_probe: probe.start_probe_session]
    C --> D[PrinterBDProbe.start_probe_session<br/>METHOD default -> automatic]
    D --> E[SampleAveragingHelper.start_probe_session<br/>BDDescend.start_probe_session]
    E --> F[run_probe loop: SAMPLES times]
    F --> G[ensure homed]
    G --> H[probing_move to threshold<br/>endstop triggers]
    H --> I[pull distance from BDGatherSamples<br/>window at trigger time]
    I --> J[ProbeResult = toolhead_z - dist + offsets]
    J --> K{samples within tolerance?}
    K -->|no, retries left| F
    K -->|no, exhausted| X[gcmd error]
    K -->|yes| L[SampleAveragingHelper calc avg/median]
    L --> M[pull_probed_results -> epos]
    M --> N[PROBE reports z]
```

### 5.3 `PROBE_ACCURACY`

```mermaid
flowchart TD
    A[PROBE_ACCURACY] --> B[ProbeCommandHelper.cmd_PROBE_ACCURACY]
    B --> C[params = get_probe_params]
    C --> D[loop sample_count times:<br/>probe_session.run_probe SAMPLES=1]
    D --> E[move up by sample_retract_dist]
    E --> D
    D --> F[pull_probed_results]
    F --> G[compute max/min/range/avg/median/sigma]
    G --> H[report]
```

### 5.4 `BED_MESH_CALIBRATE` — METHOD=automatic (plunge)

```mermaid
flowchart TD
    A[BED_MESH_CALIBRATE] --> B[ProbePointsHelper.start_probe]
    B --> C[for each probe point]
    C --> D[probe_session.run_probe]
    D --> E[BDDescend as in PROBE]
    E --> C
    C --> F[pull_probed_results]
    F --> G[bed_mesh finalize callback]
```

### 5.5 `BED_MESH_CALIBRATE` — METHOD=scan / rapid_scan

```mermaid
flowchart TD
    A[BED_MESH_CALIBRATE METHOD=rapid_scan] --> B[bed_mesh RapidScanHelper.perform_rapid_scan]
    B --> C[probe.start_probe_session gcmd METHOD=rapid_scan]
    C --> D[BDScanProbe.start_probe_session<br/>BDGatherSamples created]
    D --> E[for pos, is_probe_pt in iter_rapid_path]
    E --> F[toolhead.manual_move pos]
    F --> G{is_probe_pt?}
    G -->|yes| H[run_probe: register_lookahead_callback]
    H --> I[lookahead cb queues<br/>Gather request start/end window]
    G -->|no| E
    E --> J[pull_probed_results: flush lookahead]
    J --> K[BDGatherSamples._await_sensor_messages]
    K --> L[streamed bd_data batches matched<br/>to time windows, toolhead position interpolated]
    L --> M[results -> finalize_callback]
    %% Current plugin: scan_sample_event polls BD_Sensor_Read per tick and
    %% monkeypatches ProbePointsHelper.start_probe for retries (see §2.3/§2.5).
```

### 5.6 `PROBE_CALIBRATE` and `Z_OFFSET_APPLY_PROBE`

```mermaid
flowchart TD
    A[PROBE_CALIBRATE] --> B[ProbeCommandHelper.cmd_PROBE_CALIBRATE]
    B --> C[verify no manual probe]
    C --> D[run_single_probe -> ppos]
    D --> E[move up 5mm]
    E --> F[move nozzle over ppos.bed_x/y]
    F --> G[ManualProbeHelper with probe_calibrate_finalize]
    G --> H[user adjusts Z; finalize computes z_offset]
    H --> I[configfile.set name z_offset]
    I --> J[SAVE_CONFIG]

    K[Z_OFFSET_APPLY_PROBE] --> L[gcode_move homing_origin.z]
    L --> M[new_offset = old - offset]
    M --> N[configfile.set]
```

### 5.7 `BDSENSOR_CALIBRATE` (firmware ramp)

```mermaid
flowchart TD
    A[BDSENSOR_CALIBRATE] --> B[BDCalibrationTool]
    B --> C[toolhead: SET_KINEMATIC_POSITION Z=0]
    C --> D[transport.ramp_begin]
    D --> E[for idx in 0..39:<br/>ramp_step idx, move Z +0.1]
    E --> F[transport.ramp_end -> cal_values]
    F --> G[analyze monotonicity / stuck samples]
    G --> H[save calibration to config<br/>and sensor flash]
    H --> I[report]
```

### 5.8 Real-time Z follower (opt-in, separate from probe)

```mermaid
flowchart TD
    A[BD_REALTIME_HEIGHT=<mm>] --> B[BDRealtimeHelper.enable]
    B --> C[push stepper params to MCU object]
    C --> D[enable MCU timer]
    D --> E[MCU: sample distance<br/>compute diff -> step delta]
    E --> F[adjust Z stepper pins<br/>within adj_z_range]
    F --> E
    G[motor_off event] --> H[BDRealtimeHelper.disable]
    H --> I[MCU timer stop]
```

---



## 6. Estimated development bottlenecks, technical limits and implementation difficulties

### 6.1 Bit-banged I²C sample-rate ceiling (fundamental)

The sensor is read by **software bit-banging** on two GPIOs (`BD_i2c_read` / `BD_i2c_write` in
`BD_sensor.c`, `delay=10` µs parameters). Each read is an 11-clock transaction; the achievable
sample rate is on the order of hundreds of samples per second to ~1 kHz, and it **blocks the MCU**
for the duration of the transaction (no interrupt-driven I²C peripheral is in use). This is the
hard ceiling for:
* `SAMPLE_TIME` precision in scan/rapid_scan — an eddy probe's LDC1612 streams at ~10 kS/s with
  hardware support; BDsensor cannot match that density.
* The scan speed at which "no-stop probing" is still accurate. `bed_mesh.RapidScanHelper`
  assumes the probe can sample fast enough for the `hit_dist` window; verify the resulting window
  vs BD sample latency before claiming parity.

**Implication:** the streaming rework removes the host-correlation race, but it cannot exceed the
sensor's bit-bang bandwidth. Set realistic expectations and document the max scan speed.

### 6.2 No on-wire timestamps from the sensor

The sensor firmware returns an 11-bit distance word; there is no timestamp. To stream with
timestamps (as eddy/beacon do), the **MCU-side sampler** must timestamp each read in its own
clock. This is doable, but the `bd_data` batch layout must let the host convert MCU clock → print
time (as `ldc1612.py` does). Watch for clock-domain consistency with
`toolhead.get_last_move_time()` and with `clocksync`.

### 6.3 Main-MCU timing competition

`bd_event`, `endstop_event`, and the sampler all run as `struct timer` callbacks on the **main
printer MCU**, alongside stepper step generation (`stepper_event`). The current code already has
this pattern (`RT_SAMPLE_TIME` 11–19 ms) and a blocker: `BD_i2c_read()` disables IRQs during the
bit-bang (`irq_disable()` in `bd_event`) and spins with `ndelay_bd`. A faster streaming sampler
increases the chance of disturbing stepper timing. Mitigations:
* Keep sampling in the C module with a bounded bit-bang duration and sample only at a modest rate
  during scans.
* Consider a separate dedicated MCU (Beacon's approach) if the main MCU cannot tolerate the load;
  that is the only option for truly high-rate streaming.
* This trade-off is why eddy/beacon put sampling on dedicated hardware/streamed peripherals.

### 6.4 Sensor firmware is proprietary and defines the command contract

The I²C command set (1015–1033), the `switch_mode` behavior, the internal calibration table, and
the collision-sensing behavior live in the **BDsensor's own STM32 firmware**. The plugin only
talks to it with those commands. A rework must:
* Keep the existing command sequences for version read, calibrate ramp, switch mode, reboot, etc.
* Not assume newer firmware features exist on older sensor firmware (capability detection is
  required — §3.7).
* Accept that the sensor's response curve is internal; the host `BDCalibration` model can only
  mirror what the sensor reports unless the sensor is re-calibrated through the ramp.

Write new firmware features (e.g. streaming mode) only if the sensor firmware team supports it;
otherwise the rework is host/MCU-side only.



### 6.5 `probe_eddy_current` scanning assumptions do not directly transfer

`EddyScanningProbe` / `EddyGatherSamples` assume a continuous timestamped sample stream (LDC1612),
a calibration model (`EddyCalibration`), and a `trigger_analog` endstop object for plunging.
Mapping these to BDsensor:
* `BDGatherSamples` needs the same `_pull_measurements(start_time, end_time)` semantics, but the
  batches come from the MCU sampler, so the batch format and timestamps must be designed (§6.2).
* `BDCalibration` is much thinner unless the sensor's internal table is modeled; `valid_range()`
  and an optional `dist_to_raw()` are sufficient to start.
* `trigger_analog` is a C object that filters an analog stream and triggers; the BD equivalent is
  a C object that triggers when the sampled distance crosses `trigger_distance` (with
  hysteresis) — a new `bd_trigger` object, or reuse `trigger_analog` if distance is exposed as an
  analog channel.

### 6.6 Real-time Z follower is outside the probe abstraction

There is **no analogue in eddy or beacon** for a closed-loop Z follower that nudges the Z
steppers during printing based on the live distance reading. The current implementation:
* runs in `BD_sensor.c` (`adust_Z_calc`, `adjust_z_move`, `speed_smooth`) with an IRQ-disabled
  timer (`bd_event`),
* toggles `struct stepper` GPIO pins directly and walks `NUM_Z_MOTOR` (6) steppers,
* is configured by host-sent stepper OIDs / steps per mm / dir inversion.

Rewriting this cleanly is the **hardest** part of the rework because:
* It depends on Klipper's internal `struct stepper` layout and step timing model — there is no
  public API for "add small corrective steps to a moving Z axis mid-print".
* It inherently competes with Klipper's stepper scheduler and must not desynchronize the kinematic
  position.
* It has no equivalent in the probe framework, so it cannot be "plugged in"; it must be a
  separate, explicitly opt-in module with a documented contract.

**Recommendation:** keep it as `BDRealtimeHelper` in the rework, treat it as a stretch/optional
item, and validate it heavily against Klipper's stepper model before shipping. The core probe
rework does not depend on it.

### 6.7 Probe offset / z_offset semantics must stay compatible

The current plugin's `z_offset` / `position_endstop` / `homing_probe_z_offset` / external-endstop
tap combination (see the printer's config: `[BDsensor]` with `position_endstop: -2.141`,
`endstop_pin: ^toolboard_t0:probe_pin`, `samples: 3`, `samples_result: median`) has evolved to
work around issue #263 (z_offset double-counting in rapid scan). A rework must:
* Reproduce the **single** application of z_offset; the eddy `EddyProbeOffsets` (z=0) +
  calibration model pattern avoids the double count by construction.
* Keep backward compatibility for existing configs (`position_endstop`, `x_offset`, `y_offset`,
  `samples` keys) or provide a migration path with deprecation warnings.
* Handle the "external endstop (Tap) + BD sensor" combined mode (`has_external_endstop`) — decide
  whether to model it as the `BDTap` strategy or as a separate "homing reference" offset.

### 6.8 Testing and regression risk

The plugin drives hardware whose exact timing is not reproducible in a unit test. Validation will
need:
* A hardware-in-the-loop bench comparing current vs reworked results (mesh values, homing z,
  PROBE_ACCURACY), including temperature drift scenarios.
* Tests for the streaming sampler's clock→print-time correlation (can be faked like
  `EddyGatherSamples` does when `mcu.is_fileoutput()`).
* Regression checks against `bed_mesh` rapid scan, `quad_gantry_level`, `z_tilt`, and
  `PROBE_CALIBRATE` on a real printer.

### 6.9 Effort estimate (rough)

| Work item | Difficulty | Notes |
|---|---|---|
| `BDSensorHelper` (transport split) | Medium | Wraps existing commands; low risk. |
| `BDCalibration` + `BDCalibrationTool` | Medium | Ramp loop + config persistence. |
| `BDGatherSamples` + streaming C sampler | Hard | New C timer/sampler + batch protocol + clock→print-time correlation. |
| `BDDescend` / `BDScanProbe` / `BDTap` strategies | Medium | Mirrored from `probe_eddy_current`; careful offset handling. |
| `PrinterBDProbe` wiring + config migration | Medium | Backward compat for existing configs. |
| `BDEndstopWrapper` / `trigger_analog`-style trigger | Medium–Hard | C-level trigger object; replaces in-timer I²C read. |
| `BDRealtimeHelper` | Hard | No framework analogue; stepper-internal dependency. |
| Installation cleanup | Low–Medium | In-tree C module or at least non-mutating build. |

---

## 7. Conclusion

The rework is feasible and `probe_eddy_current` is the right template. The bulk of the work is
**moving** existing behavior into the right layer (transport, calibration, strategies, helpers),
not inventing new sensor capability. The genuine new engineering is the **MCU-side streaming
sampler with timestamps** and the **real-time Z follower** — the latter being the only part with
no analogue in the eddy/beacon probe abstraction and the highest technical risk due to its
reliance on Klipper's stepper internals.

Verify before committing to the rework:
1. Achievable I²C sample rate and whether it supports the scan speeds claimed for "no-stop
   probing" (`bed_mesh` rapid-scan window math).
2. Whether the sensor firmware can be extended to emit streaming/timestamps, or whether the
   sampler must live on the main MCU.
3. Whether the real-time Z follower needs to be preserved in a plugin-legal form (it depends on
   stepper internals and has no framework equivalent).



---

## 8. Implementation status — pass 1 (Python-only, behavior-preserving)

> Status of the branch `klipper_plugin_rework` at the time of writing: all `klipper/` changes
> below are **uncommitted working-tree changes** on top of `a8a621e` (docs commit).
> This pass did **not** implement §3.2/§3.4/§3.5 (streaming sampler, strategies, calibration
> model) or touch `klipper/BD_sensor.c`; it is the low-risk first step: delete duplicated
> `probe.py` logic, remove dead code, and split the module by class.

### 8.1 What actually changed

| File | Change |
|---|---|
| `klipper/BDsensor.py` | Reduced to a 26-line entry point: license header, module docstring, re-exports from the two sibling modules, and `load_config(config)`. Klipper still loads it as `[BDsensor]` -> `extras/BDsensor.py`. |
| `klipper/BDsensor_probe.py` (new, ~660 lines) | `BDPrinterProbe`, `ProbeOffsetsHelper`, `HomingProbeOffsetsHelper`, `BDProbeCommandHelper`, `_wrap_start_probe_with_retry`; `PROBE_TIMEOUT`; `HINT_TIMEOUT = probe.HINT_TIMEOUT`. |
| `klipper/BDsensor_endstop.py` (new, ~1040 lines) | All module constants (`BD_TIMER`, `TRSYNC_*`, `CMD_*` 1015–1033, `DATA_ERROR`, validity thresholds, `DEFAULT_*_RETRIES`), `BDSensorReadError`, `BDsensorEndstopWrapper`. |
| `klipper/install_BDsensor.sh` | Links **all three** `BDsensor*.py` files into `klippy/extras/` (loop) and adds each to `.git/info/exclude`; previously only `BDsensor.py`. |
| `klipper/uninstall.sh` | Removes all three `BDsensor*.py` files (`rm -f` in a loop). |

The split follows §4.1's "if a package is undesirable, split by sibling modules" opt-out: it is
**not** the `klippy/extras/bdsensor/` package layout — `BDsensor.py` stays the module name Klipper
loads, and the other two are imported with `from . import` (the in-tree `probe_eddy_current` ->
`ldc1612` convention).

### 8.2 Duplication removed (follows §2.2 and §3.3)

Replaced with the stock helpers (all in `BDsensor_probe.py`):

* `probe.calc_probe_z_average` / `probe.run_single_probe` replace the module-level copies.
* `probe.ProbeParameterHelper` replaces the hand-rolled `get_probe_params` body and the
  `sample_count` / `sample_retract_dist` / `samples_result` / `samples_tolerance` /
  `samples_retries` config fields in the probe `__init__`.
* `probe.ProbeCommandHelper` (subclassed as `BDProbeCommandHelper`) replaces the plugin's own
  `PROBE`, `QUERY_PROBE`, `PROBE_ACCURACY` handlers and registrations. The subclass overrides
  only the **dual-offset** flow: `probe_calibrate_finalize`, `cmd_Z_OFFSET_APPLY_PROBE`,
  `cmd_PROBE_CALIBRATE` (BD `z_offset` vs. `homing_probe_z_offset` for the external-endstop /
  Tap mode).
* `probe.ProbeOffsetsHelper` is now the base of the plugin's `ProbeOffsetsHelper` (adds
  `create_probe_result`); `manual_probe.create_probe_result` replaces the hand-built
  `ProbeResult`; the fallback `ProbeResult` list shim class is gone.
* `probe.HINT_TIMEOUT` is reused instead of a local copy.

### 8.3 Dead code removed (`BDsensorEndstopWrapper`)

Write-only state (nothing read it anywhere in the module or through `getattr`):
`homing_probe_z_offset` (still read via `HomingProbeOffsetsHelper` from config — the wrapper's
copy was unused), `speed`, `next_cmd_time`/`action_end_time`, `bedmesh`, `ncont`, `_rest_ticks`,
`old_count`, `finish_home_complete`, `test_v`, `wait_trigger_complete` (the
`reactor.register_callback(self.wait_for_trigger)` side effect is kept, only the unused handle was
dropped), `self.config` (inlined `config.error` in `__init__`), `_invert` (inlined into
`_invert_endstop`), duplicate `self.gcode = lookup_object('gcode')`, dead `self.process_m102`, and
the dead commented-out `#self.gcode_que` / `#self.mcu_pwm` / `#self.test_v` lines.

Dead methods: `_handle_BD_Update` and `handle_probe_Update` (registered only in commented-out
`register_serial_response` calls), and `_get_next_probe_xy` (never called).

Verification: compared method/class/top-level-name sets against `HEAD:klipper/BDsensor.py` — only
those three methods disappeared, no other names added or lost.

### 8.4 Class boundaries (verified, not yet split further)

* **`BDPrinterProbe`** — the probe-facing session object registered as `'probe'` and the `probe`
  pin chip. Exposes `start_probe_session` / `run_probe` / `pull_probed_results` /
  `end_probe_session`, `get_status`, `get_offsets`, `get_probe_params`, `get_lift_speed`, homing
  event handlers. Only BD-specific strategies remain (plunge `_probe`, `_probe_external_endstop`,
  rapid-scan timer `scan_sample_event` / `_scan_lookahead_cb`).
* **`BDsensorEndstopWrapper`** — still one class with two roles: I2C/MCU transport + commands
  (`I2C_BD_send`, `BD_Sensor_Read`, calibration/version, real-time Z, `M102`/`BDSENSOR_*`), and
  the Klipper endstop protocol (`home_start` / `home_wait` / `query_endstop` / `add_stepper` /
  `multi_probe_begin`/`end`, `probe_prepare`/`finish`). The role split from §3.1 is **not** done;
  the `mcu_probe.*` attribute contract between the two classes is documented in its docstring.
* Module/class docstrings were added to all three files.

### 8.5 Deliberately NOT changed in pass 1

* `_wrap_start_probe_with_retry` still monkeypatches `probe.ProbePointsHelper.start_probe`
  process-wide (§2.3) — kept for behavior parity; moving retry into the session/strategy is the
  follow-up.
* `probe.SampleAveragingHelper` is not adopted yet: BDPrinterProbe's `run_probe` is point-level
  (one result per call from `bed_mesh`/`ProbePointsHelper`) and the rapid-scan branch returns
  immediately, so a swap needs the strategy split (§3.4).
* `rapid_scan` reactor-timer design, external-endstop / Tap mode, collision homing / `adjust_probe`,
  real-time Z (`BD_real_time` / `bd_update_event` / 1025–1032 raw writes), `BDSENSOR_*` / `M102`,
  and the `BD_sensor.c` MCU side are untouched.
* The installation still mutates the Klipper tree (symlinks in `klippy/extras/`); only the file
  list grew from 1 to 3. `install_BDsensor.sh` now also links the two new `.py` files and adds
  them to `.git/info/exclude`; uninstall removes all three.

### 8.6 Validation performed

* `python3 -m py_compile` on all three files; AST parse; import through
  `extras.BDsensor` under the klippy venv (all three modules resolve).
* Mock-config smoke test constructs both `BDsensorEndstopWrapper` and `BDPrinterProbe`, confirms
  the 11 registered commands (`M102`, `BDSENSOR_VERSION/CALIBRATE/READ_CALIBRATION/DISTANCE/SET`,
  `PROBE`, `QUERY_PROBE`, `PROBE_CALIBRATE`, `PROBE_ACCURACY`, `Z_OFFSET_APPLY_PROBE`) and that
  `get_offsets`, `get_probe_params`, `get_lift_speed`, `get_status` return expected values.
* Harness is mock-only: no hardware-in-the-loop run was possible in this pass, so real
  timing-sensitive behavior (rapid scan, homing, real-time Z) is not re-validated here.
