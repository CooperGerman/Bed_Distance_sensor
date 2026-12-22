# Bed leveling sensor BDsensor(Bed Distance sensor)
# https://github.com/markniu/Bed_Distance_sensor
# Copyright (C) 2023 Mark yue <niujl123@sina.com>
# This file may be distributed under the terms of the GNU GPLv3 license.
"""BDsensor probe object built on Klipper's probe.py helpers.

BDPrinterProbe is the object registered as 'probe'.  It exposes the
session protocol (start_probe_session/run_probe/pull_probed_results/
end_probe_session) used by ProbePointsHelper, bed_mesh, QGL and
z_tilt, and reuses probe.ProbeParameterHelper/ProbeCommandHelper/
ProbeOffsetsHelper instead of forking them.  The sensor itself is
reached through the injected mcu_probe (BDsensorEndstopWrapper).
"""
from . import manual_probe
from . import probe
from .BDsensor_endstop import BDSensorReadError

PROBE_TIMEOUT = 10.0  # seconds to wait for a probe result during rapid_scan

HINT_TIMEOUT = probe.HINT_TIMEOUT


# Probe offsets (x/y/z_offset) - extends the stock helper with ProbeResult
# creation so the probe code never constructs the namedtuple by hand.
class ProbeOffsetsHelper(probe.ProbeOffsetsHelper):
    def create_probe_result(self, test_pos):
        return manual_probe.create_probe_result(
            test_pos, (self.x_offset, self.y_offset, self.z_offset))


# Homing probe offsets for the external-endstop (Tap) mode.  The stock helper
# has no homing_probe_* keys, so this one reads them directly from config and
# supports the coarse z offset carried by the Tap endstop position.
class HomingProbeOffsetsHelper:
    def __init__(self, config):
        self.x_offset = config.getfloat('homing_probe_x_offset', 0.)
        self.y_offset = config.getfloat('homing_probe_y_offset', 0.)
        self.z_offset = config.getfloat('homing_probe_z_offset', 0.)
    def get_offsets(self, gcmd=None, coarse_z_offset=0.):
        return self.x_offset, self.y_offset, self.z_offset + coarse_z_offset
    def create_probe_result(self, test_pos, coarse_z_offset=0.):
        z_offset = self.z_offset + coarse_z_offset
        return manual_probe.create_probe_result(
            test_pos, (self.x_offset, self.y_offset, z_offset))

# Probe commands helper.  The stock ProbeCommandHelper handles PROBE,
# QUERY_PROBE, PROBE_ACCURACY and the single-z_offset calibrate/apply flow.
# BD has two offset sets (BD z_offset for sensor-only mode, and
# homing_probe_z_offset for the external-endstop/Tap mode), so the calibrate
# and Z_OFFSET_APPLY_PROBE commands are overridden here.
class BDProbeCommandHelper(probe.ProbeCommandHelper):
    def __init__(self, config, probe_obj, query_endstop=None):
        self.mcu_probe = probe_obj.mcu_probe
        probe.ProbeCommandHelper.__init__(
            self, config, probe_obj, query_endstop=query_endstop)
        self.homing_probe_offsets = probe_obj.homing_probe_offsets
    def probe_calibrate_finalize(self, mpresult):
        if mpresult is None:
            return
        ppos, offsets = self.probe_calibrate_info
        configfile = self.printer.lookup_object('configfile')
        if self.mcu_probe.has_external_endstop:
            new_total_offset = offsets[2] - mpresult.bed_z + ppos.bed_z
            new_offset = (
                new_total_offset - self.mcu_probe.position_endstop)
            self.gcode.respond_info(
                "%s: homing_probe_z_offset: %.3f\n"
                "The SAVE_CONFIG command will update the printer config file\n"
                "with the above and restart the printer."
                % (self.name, new_offset))
            configfile.set(self.name, 'homing_probe_z_offset',
                           "%.3f" % new_offset)
            # Reset any stale z_offset left over from a previous BD-only run.
            configfile.set(self.name, 'z_offset', '0.000')
        else:
            # BD sensor mode: calibrate BD z_offset (standard formula).
            z_offset = offsets[2] - mpresult.bed_z + ppos.bed_z
            self.gcode.respond_info(
                "%s: z_offset: %.3f\n"
                "The SAVE_CONFIG command will update the printer config file\n"
                "with the above and restart the printer." % (self.name,
                                                             z_offset))
            configfile.set(self.name, 'z_offset', "%.3f" % z_offset)
    def cmd_Z_OFFSET_APPLY_PROBE(self, gcmd):
        gcode_move = self.printer.lookup_object("gcode_move")
        offset = gcode_move.get_status()['homing_origin'].z
        configfile = self.printer.lookup_object('configfile')
        if offset == 0:
            self.gcode.respond_info("Nothing to do: Z Offset is 0")
        elif self.mcu_probe.has_external_endstop:
            hp_z_offset = self.homing_probe_offsets.get_offsets(gcmd)[2]
            new_hp = hp_z_offset - offset
            self.gcode.respond_info(
                "%s: homing_probe_z_offset: %.3f\n"
                "The SAVE_CONFIG command will update the printer config file\n"
                "with the above and restart the printer."
                % (self.name, new_hp))
            configfile.set(self.name, 'homing_probe_z_offset',
                           "%.3f" % new_hp)
        else:
            z_offset = self.probe.get_offsets(gcmd)[2]
            new_calibrate = z_offset - offset
            self.gcode.respond_info(
                "%s: z_offset: %.3f\n"
                "The SAVE_CONFIG command will update the printer config file\n"
                "with the above and restart the printer."
                % (self.name, new_calibrate))
            configfile.set(self.name, 'z_offset',
                           "%.3f" % (new_calibrate,))
    def cmd_PROBE_CALIBRATE(self, gcmd):
        # Same as the stock command, but record the Tap homing offsets when
        # an external endstop is configured.
        manual_probe.verify_no_manual_probe(self.printer)
        params = self.probe.get_probe_params(gcmd)
        # Perform initial probe
        ppos = probe.run_single_probe(self.probe, gcmd)
        # Move away from the bed
        curpos = self.printer.lookup_object('toolhead').get_position()
        curpos[2] += 5.
        self._move(curpos, params['lift_speed'])
        # Move the nozzle over the probe point
        curpos[0] = ppos.bed_x
        curpos[1] = ppos.bed_y
        self._move(curpos, params['probe_speed'])
        # Start manual probe
        if self.mcu_probe.has_external_endstop:
            self.probe_calibrate_info = (
                ppos,
                self.homing_probe_offsets.get_offsets(
                    gcmd, self.mcu_probe.position_endstop))
        else:
            self.probe_calibrate_info = (ppos, self.probe.get_offsets(gcmd))
        manual_probe.ManualProbeHelper(self.printer, gcmd,
                                       self.probe_calibrate_finalize)


class BDPrinterProbe:
    """Probe-facing session object for the BDsensor.

    Registered with ``printer.add_object('probe', ...)`` and also owns the
    ``probe`` pin chip.  Delegates parameter/command/offset handling to the
    stock probe helpers; only the BD-specific probing strategies (plunge,
    rapid scan, external-endstop / Tap mode) live here.
    """
    def __init__(self, config, mcu_probe):
        self.printer = config.get_printer()
        self.probe_offsets = ProbeOffsetsHelper(config)
        self.homing_probe_offsets = HomingProbeOffsetsHelper(config)
        self.name = config.get_name()
        self.mcu_probe = mcu_probe
        self.z_offset = config.getfloat('z_offset')
        self.console_verbosity = mcu_probe.console_verbosity
        self.multi_probe_pending = False
        self.rapid_scan = False
        self._rapid_scan_error = None   # latched BDSensorReadError in rapid scan
        self.homing_speed_tmp = 0
        # Infer Z position to move to during a probe
        if config.has_section('stepper_z'):
            zconfig = config.getsection('stepper_z')
            self.z_position = zconfig.getfloat('position_min', 0.,
                                               note_valid=False)
        else:
            pconfig = config.getsection('printer')
            self.z_position = pconfig.getfloat('minimum_z_position', 0.,
                                               note_valid=False)
        # Multi-sample parameters (samples, sample_retract_dist,
        # samples_result, samples_tolerance, samples_tolerance_retries)
        self.param_helper = probe.ProbeParameterHelper(config)
        # Register z_virtual_endstop pin
        self.printer.lookup_object('pins').register_chip('probe', self)
        self.probe_calibrate_info = None
        # Register homing event handlers
        self.printer.register_event_handler("homing:homing_move_begin",
                                            self._handle_homing_move_begin)
        self.printer.register_event_handler("homing:homing_move_end",
                                            self._handle_homing_move_end)
        self.printer.register_event_handler("homing:home_rails_begin",
                                            self._handle_home_rails_begin)
        self.printer.register_event_handler("homing:home_rails_end",
                                            self._handle_home_rails_end)
        self.printer.register_event_handler("gcode:command_error",
                                            self._handle_command_error)
        # Standard probe commands (PROBE, QUERY_PROBE, PROBE_CALIBRATE,
        # PROBE_ACCURACY, Z_OFFSET_APPLY_PROBE) via the stock helper, with BD's
        # dual-offset calibrate/apply overrides.
        self.gcode = self.printer.lookup_object('gcode')
        self.cmd_helper = BDProbeCommandHelper(
            config, self, query_endstop=self.mcu_probe.query_endstop)
        self.reactor = self.printer.get_reactor()
        self.bd_sample_timer = self.reactor.register_timer(
            self.scan_sample_event)

    def _probe_state_error(self):
        raise self.printer.command_error(
                "Internal probe error - start/end probe session mismatch")

    def start_probe_session(self, gcmd):
        self._probe_times=[]
        self._rapid_scan_error = None
        self.mcu_probe.current_probe_cmd = gcmd.get_command()
        #self.gcode.respond_info("start_probe_session probe session cmd: %s" % self.mcu_probe.current_probe_cmd)
        if "BED_MESH_CALIBRATE" in gcmd.get_command():
            try:
                bm = self.printer.lookup_object('bed_mesh', None)
                self.probe_points = bm.bmc.probe_mgr.probe_helper.probe_points
            except AttributeError as e:
                gcmd.respond_info("%s" % str(e))
                raise gcmd.error("%s" % str(e))
        elif "QUAD_GANTRY_LEVEL" in gcmd.get_command():
            try:
                qgl = self.printer.lookup_object('quad_gantry_level', None)
                self.probe_points = qgl.probe_helper.probe_points
            except AttributeError as e:
                gcmd.respond_info("%s" % str(e))
                raise gcmd.error("%s" % str(e))
        elif "Z_TILT_ADJUST" in gcmd.get_command():
            try:
                zt = self.printer.lookup_object('z_tilt', None)
                self.probe_points = zt.probe_helper.probe_points
            except AttributeError as e:
                gcmd.respond_info("%s" % str(e))
                raise gcmd.error("%s" % str(e))
        else:
            gcmd.respond_info("Unknown probe command: %s" % gcmd.get_command())
        if self.multi_probe_pending:
            self._probe_state_error()
        self.mcu_probe.multi_probe_begin()
        self.multi_probe_pending = True
        self.mcu_probe.results = []
        _cmd = gcmd.get_command()

        # rapid scan enabled if no_stop_probe is set (and switch it off on any if encountering contrary conditions)
        _z_move_on_probe = self.mcu_probe.QGL_Tilt_Probe
        if (getattr(self.mcu_probe, 'no_stop_probe', None) is not None
            and self.mcu_probe.no_stop_probe):
            self.rapid_scan = True

        if not any(cmd in _cmd for cmd in self._RAPID_SCAN_CMDS):
            if self.rapid_scan and self.console_verbosity > 0: gcmd.respond_info("Rapid scan disabled as command does not support it (%s)" % _cmd)
            self.rapid_scan = False

        if self.mcu_probe.use_endstop:
            if self.rapid_scan and self.console_verbosity > 0: gcmd.respond_info("Rapid scan disabled due to external handling (USE_ENDSTOP=1)")
            self.rapid_scan = False

        if _z_move_on_probe:
            if self.rapid_scan and self.console_verbosity > 0: gcmd.respond_info("Rapid scan disabled due to Z move on probe (QGL_Tilt_Probe=1)")
            self.rapid_scan = False

        if self.rapid_scan:
            self.reactor.update_timer(self.bd_sample_timer, self.reactor.NOW)
            if self.console_verbosity > 0: gcmd.respond_info("Rapid scan enabled")

        return self

    def pull_probed_results(self):
        toolhead = self.printer.lookup_object("toolhead")
        toolhead.get_last_move_time()
        if self.rapid_scan == True:
            pull_timeout = 0
            while (len(self.mcu_probe.results) < len(self.probe_points)
                   and self._rapid_scan_error is None
                   and pull_timeout < PROBE_TIMEOUT):
                toolhead.dwell(0.1)
                pull_timeout += 0.1
            if self._rapid_scan_error is not None:
                # A sample failed during the rapid scan; the scan is aborted.
                # Raise in the gcode thread (not from the reactor) so the
                # caller can retry the whole scan.
                err = self._rapid_scan_error
                self._rapid_scan_error = None
                self.mcu_probe.results = []
                raise err
            if pull_timeout >= PROBE_TIMEOUT:
                raise self.printer.command_error(
                    "Probe pull timeout reached")
        res = self.mcu_probe.results
        self.mcu_probe.results = []
        return res

    def end_probe_session(self):
        if not self.multi_probe_pending:
            self._probe_state_error()
        self.mcu_probe.results = []
        self.multi_probe_pending = False
        self._rapid_scan_error = None
        if self.rapid_scan:
            self.reactor.update_timer(self.bd_sample_timer, self.reactor.NEVER)
            self.rapid_scan = False
            self._probe_times = []
        self.mcu_probe.multi_probe_end()

    def get_probe_params(self, gcmd=None):
        return self.param_helper.get_probe_params(gcmd)


    def _handle_homing_move_begin(self, hmove):
        if self.mcu_probe in hmove.get_mcu_endstops():
            self.mcu_probe.homing = 1
            self.mcu_probe.probe_prepare(hmove)

    def _handle_homing_move_end(self, hmove):
        if self.mcu_probe in hmove.get_mcu_endstops():
            self.mcu_probe.probe_finish(hmove)
            # homing = 0 is already handled in multi_probe_end()

    def _handle_home_rails_begin(self, homing_state, rails):
        endstops = [es for rail in rails for es, name in rail.get_endstops()]
        self.mcu_probe.homing = 1
        if self.mcu_probe in endstops:
            self.mcu_probe.multi_probe_begin()
            self.multi_probe_pending = True
            for i, rail in enumerate(rails):
                if (self.mcu_probe.collision_homing == 1
                          and rail.homing_retract_dist == 0):
                    self.homing_speed_tmp = rail.homing_speed
                    rail.homing_speed = rail.second_homing_speed
                    if self.console_verbosity > 0 : self.gcode.respond_info("Homing_speed at %.3f" % (rail.homing_speed))

    def _handle_home_rails_end(self, homing_state, rails):
        endstops = [es for rail in rails for es, name in rail.get_endstops()]
        if self.mcu_probe in endstops:
            for i, rail in enumerate(rails):
                if (self.homing_speed_tmp > rail.homing_speed
                         and rail.homing_retract_dist == 0):
                    rail.homing_speed = self.homing_speed_tmp
            self.multi_probe_end()


    def _handle_command_error(self):
        try:
            self.multi_probe_end()
        except:
            raise Exception("Multi-probe end")

    def multi_probe_begin(self):
        self.mcu_probe.multi_probe_begin()
        self.multi_probe_pending = True
        self._probe_times = []
        self.mcu_probe.results = []

    def multi_probe_end(self):
        if self.multi_probe_pending:
            self.multi_probe_pending = False
            self._rapid_scan_error = None
            if self.rapid_scan:
                self.reactor.update_timer(self.bd_sample_timer,
                                          self.reactor.NEVER)
                self.rapid_scan = False
                self._probe_times = []
                self.mcu_probe.results = []
            self.mcu_probe.multi_probe_end()

    def setup_pin(self, pin_type, pin_params):
        pins = self.printer.lookup_object('pins')
        if pin_type != 'endstop' or pin_params['pin'] != 'z_virtual_endstop':
            raise pins.error("Probe virtual endstop only"
                             "useful as endstop pin")
        if pin_params['invert'] or pin_params['pullup']:
            raise pins.error("Can not pullup/invert probe virtual endstop")
        return self.mcu_probe

    def get_lift_speed(self, gcmd=None):
        return self.param_helper.get_probe_params(gcmd)['lift_speed']

    def get_offsets(self, gcmd=None):
        return self.probe_offsets.get_offsets(gcmd)

    def _probe_external_endstop(self, speed):
        toolhead = self.printer.lookup_object('toolhead')
        curtime = self.printer.get_reactor().monotonic()
        if 'z' not in toolhead.get_status(curtime)['homed_axes']:
            raise self.printer.command_error("Must home before probe")
        phoming = self.printer.lookup_object('homing')
        pos = toolhead.get_position()
        pos[2] = self.z_position
        try:
            ppos = phoming.probing_move(self.mcu_probe, pos, speed)
        except self.printer.command_error as e:
            reason = str(e)
            if "Timeout during endstop homing" in reason:
                reason += HINT_TIMEOUT
            raise self.printer.command_error(reason)
        # Allow axis_twist_compensation to update results
        epos = self.homing_probe_offsets.create_probe_result(
            ppos, self.mcu_probe.position_endstop)
        poslist = [epos]
        self.printer.send_event("probe:update_results", poslist)
        epos = poslist[0]
        # add z compensation to probe position
        gcode = self.printer.lookup_object('gcode')
        if self.console_verbosity > 1:
            gcode.respond_info("external probe: at %.3f,%.3f bed will contact at z=%.6f"
                           % (epos.bed_x, epos.bed_y, epos.bed_z))
        return epos

    def _read_probe_distance(self, samples=3):
        """Average `samples` distance readings for a stationary probe.

        Each sample is read with BD_Sensor_Read(2), which already performs the
        low-level retries.  If a sample is still invalid a BDSensorReadError
        is raised; since the toolhead is stationary we retry the whole sample
        up to sample_read_retries times before giving up.  On final failure a
        printer.command_error is raised (we are in the gcode thread here).
        """
        sample_retries = self.mcu_probe.sample_read_retries
        delay = self.mcu_probe.sensor_retry_delay
        for attempt in range(sample_retries + 1):
            try:
                total = 0.
                for _ in range(samples):
                    total += self.mcu_probe.BD_Sensor_Read(2)
                return total / samples
            except BDSensorReadError as e:
                if attempt >= sample_retries:
                    raise self.printer.command_error(str(e))
                if self.console_verbosity > 0:
                    self.gcode.respond_info(
                        "%s (retry %d/%d)" % (str(e), attempt + 1,
                                              sample_retries))
                if delay > 0.:
                    self.reactor.pause(self.reactor.monotonic() + delay)

    def _probe(self, speed):
        self.mcu_probe.homing = 0
        if self.mcu_probe.has_external_endstop:
            return self._probe_external_endstop(speed)
        toolhead = self.printer.lookup_object('toolhead')
        curtime = self.printer.get_reactor().monotonic()
        if 'z' not in toolhead.get_status(curtime)['homed_axes']:
            raise self.printer.command_error("Must home before probe")
        phoming = self.printer.lookup_object('homing')
        pos = toolhead.get_position()
        self.mcu_probe.reactor.update_timer(self.mcu_probe.bd_update_timer,
                                   self.mcu_probe.reactor.NEVER)
        pos[2] = self.z_position
        try:
            ppos = phoming.probing_move(self.mcu_probe, pos, speed)
        except self.printer.command_error as e:
            reason = str(e)
            if "Timeout during endstop homing" in reason:
                reason += HINT_TIMEOUT
            raise self.printer.command_error(reason)
        # self.mcu_probe.adjust_probe()
        toolhead.wait_moves()
        toolhead.dwell(0.1)
        b_value = self._read_probe_distance()
        pos_new = toolhead.get_position()
        # Add back one z_offset so the probe result is consistent with the
        # homing reference (z_offset is applied exactly once, at homing).
        # Otherwise the saved z_offset would be double counted (in the bed
        # mesh and again during printing). See issue #263.
        ppos[2] = pos_new[2] - b_value + self.mcu_probe.endstop_bdsensor_offset \
            + self.z_offset
        epos = self.probe_offsets.create_probe_result(ppos)
        # Allow axis_twist_compensation to update results
        poslist = [epos]
        self.printer.send_event("probe:update_results", poslist)
        epos = poslist[0]
        # Report results
        gcode = self.printer.lookup_object('gcode')
        if self.console_verbosity > 1:
            gcode.respond_info("probe: at %.3f,%.3f bed will contact at z=%.6f"
                           % (epos.bed_x, epos.bed_y, epos.bed_z))
        #self.mcu_probe.homeing = 0
        return epos

    def _move(self, coord, speed):
        self.printer.lookup_object('toolhead').manual_move(coord, speed)


    def _lookup_toolhead_pos(self, pos_time):
        toolhead = self.printer.lookup_object('toolhead')
        kin = toolhead.get_kinematics()
        kin_spos = {s.get_name(): s.mcu_to_commanded_position(
                                      s.get_past_mcu_position(pos_time))
                    for s in kin.get_steppers()}
        return kin.calc_position(kin_spos)

    def scan_sample_event(self, eventtime):
        toolhead = self.printer.lookup_object("toolhead")
        while self._probe_times:
            pos_time = self._probe_times[0]
            while 1:
                systime = toolhead.reactor.monotonic()
                est_print_time = toolhead.mcu.estimated_print_time(systime)
                if est_print_time>=pos_time:
                    pos = self._lookup_toolhead_pos(pos_time)
                    try:
                        intd = self.mcu_probe.BD_Sensor_Read(0)
                    except BDSensorReadError as e:
                        # Never let a sensor error escape into the reactor
                        # (that would trigger "Unhandled exception during
                        # run" and shut the printer down).  Latch the error
                        # and stop sampling; a rapid scan cannot be patched
                        # up sample-by-sample because the toolhead has
                        # already moved past this point, so the enclosing
                        # command restarts the whole scan (or raises).
                        self._rapid_scan_error = e
                        self._probe_times = []
                        self.reactor.update_timer(self.bd_sample_timer,
                                                  self.reactor.NEVER)
                        return self.reactor.NEVER
                    # Add back one z_offset (see _probe / issue #263)
                    pos[2] = pos[2] - intd + self.mcu_probe.endstop_bdsensor_offset \
                        + self.z_offset
                    epos = self.probe_offsets.create_probe_result(pos)
                    # Allow axis_twist_compensation to update results
                    poslist = [epos]
                    self.printer.send_event("probe:update_results", poslist)
                    epos = poslist[0]
                    self.mcu_probe.results.append(epos)
                    # limit the message output to the console else it may take a lot of time
                    if len(self.mcu_probe.results) < 500:
                        if self.console_verbosity > 1:
                            self.gcode.respond_info("probe: at %.3f,%.3f bed will contact at z=%.6f"
                                 % (epos.bed_x, epos.bed_y, epos.bed_z))
                    break
                toolhead.reactor.pause(systime + 0.002)
            self._probe_times.pop(0)

        return eventtime + 0.005


    def _scan_lookahead_cb(self, printtime):
        self._probe_times.append(printtime)

    _RAPID_SCAN_CMDS = ("BED_MESH_CALIBRATE", "QUAD_GANTRY_LEVEL",
                        "Z_TILT_ADJUST")

    def run_probe(self, gcmd, retry_session=None):
        toolhead = self.printer.lookup_object("toolhead")
        if self.rapid_scan == True:
            if len(self._probe_times) == 0:
                toolhead.wait_moves()
            toolhead.register_lookahead_callback(self._scan_lookahead_cb)
            return
        params = self.get_probe_params(gcmd)
        speed = params['probe_speed']
        lift_speed = params['lift_speed']
        sample_count = params['samples']
        sample_retract_dist = params['sample_retract_dist']
        samples_tolerance = params['samples_tolerance']
        samples_retries = params['samples_tolerance_retries']
        samples_result = params['samples_result']

        must_notify_multi_probe = not self.multi_probe_pending
        if must_notify_multi_probe:
            self.start_probe_session(gcmd)
        probexy = self.printer.lookup_object('toolhead').get_position()[:2]
        retries = 0
        positions = []
        toolhead = self.printer.lookup_object('toolhead')
        # gcmd.respond_info("speed:%.3f"%speed)
        while len(positions) < sample_count:
            # Probe position
            try:
                if self.rapid_scan :
                    # pos = self._probe(speed)
                    toolhead.wait_moves()
                    toolhead.dwell(0.1)
                    pos = toolhead.get_position()
                    intd = self.mcu_probe.BD_Sensor_Read(0)
                    # Add back one z_offset (see _probe / issue #263)
                    pos[2] = pos[2] - intd + self.mcu_probe.endstop_bdsensor_offset \
                        + self.z_offset
                    epos = self.probe_offsets.create_probe_result(pos)
                    # Allow axis_twist_compensation to update results
                    poslist = [epos]
                    self.printer.send_event("probe:update_results", poslist)
                    epos = poslist[0]
                    # Report results
                    if self.console_verbosity > 1:
                        gcmd.respond_info("run probe: at %.3f,%.3f bed will contact at z=%.6f"
                                    % (epos.bed_x, epos.bed_y, epos.bed_z))
                    # return pos[:3]
                   # positions.append(pos[:3])
                    positions.append(epos)
                    # Check samples tolerance
                    z_positions = [p.bed_z for p in positions]
                    if max(z_positions) - min(z_positions) > samples_tolerance:
                        if retries >= samples_retries:
                            raise gcmd.error("Probe samples "
                                             "exceed samples_tolerance")
                        gcmd.respond_info("Probe samples exceed tolerance."
                                          "Retrying...")
                        retries += 1
                        positions = []
                    continue
            except Exception as e:
                gcmd.respond_info("%s" % str(e))
                raise gcmd.error("%s" % str(e))
                # pass
            pos = self._probe(speed)
            positions.append(pos)
            # Check samples tolerance
            z_positions = [p.bed_z for p in positions]
            if max(z_positions) - min(z_positions) > samples_tolerance:
                if retries >= samples_retries:
                    raise gcmd.error("Probe samples exceed samples_tolerance")
                gcmd.respond_info("Probe samples exceed tolerance. Retrying...")
                retries += 1
                positions = []
            # Retract
            if len(positions) < sample_count:
                cur_z = toolhead.get_position()[2]
                self._move(probexy + [cur_z + sample_retract_dist], lift_speed)
        if must_notify_multi_probe:
            self.multi_probe_end()
        # Calculate result
        epos = probe.calc_probe_z_average(positions, samples_result)
        self.mcu_probe.results.append(epos)

    def get_status(self, eventtime):
        return self.cmd_helper.get_status(eventtime)


def _wrap_start_probe_with_retry(printer, bd_probe):
    """Wrap probe.ProbePointsHelper.start_probe() so a rapid scan that fails
    due to a BDsensor read error is retried as a whole (up to
    rapid_scan_retries times).

    An individual rapid-scan sample cannot be retried on its own: the sample
    is tied to a print-time position and the toolhead has already moved past
    that point by the time the error is known (and bed_mesh/QGL/z_tilt map
    results to probe points by index, so a missing sample would corrupt the
    mesh).  Restarting the whole probe loop is the only correct recovery.
    """
    orig_start_probe = probe.ProbePointsHelper.start_probe
    if getattr(orig_start_probe, '_bd_retry_wrapped', False):
        return
    max_retries = bd_probe.mcu_probe.rapid_scan_retries
    def start_probe_with_retry(self, gcmd):
        attempt = 0
        while True:
            try:
                return orig_start_probe(self, gcmd)
            except BDSensorReadError as e:
                # Only retry rapid scans; stationary probes already retried
                # the individual sample in _read_probe_distance().  rapid_scan
                # is set inside start_probe_session() (which runs before the
                # failing sample read), so it is still True here.
                if not getattr(bd_probe, 'rapid_scan', False) \
                        or attempt >= max_retries:
                    raise gcmd.error(str(e))
                attempt += 1
                gcmd.respond_info(
                    "%s - retrying rapid scan (%d/%d)" % (str(e), attempt,
                                                          max_retries))
                # Tear down the aborted probe session so start_probe can
                # create a fresh one.
                try:
                    if bd_probe.multi_probe_pending:
                        bd_probe.end_probe_session()
                except Exception:
                    bd_probe.rapid_scan = False
                    bd_probe.multi_probe_pending = False
    start_probe_with_retry._bd_retry_wrapped = True
    probe.ProbePointsHelper.start_probe = start_probe_with_retry

