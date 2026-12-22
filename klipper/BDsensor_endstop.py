# Bed leveling sensor BDsensor(Bed Distance sensor)
# https://github.com/markniu/Bed_Distance_sensor
# Copyright (C) 2023 Mark yue <niujl123@sina.com>
# This file may be distributed under the terms of the GNU GPLv3 license.
"""BDsensor MCU driver / endstop wrapper.

This module owns every wire-level detail of the BDsensor: the I2C
command numbers, the distance validity rules/retries, the sensor
calibration/version handshakes and the Klipper endstop protocol
(homing trigger, probe prepare/finish, multi-probe).  It is the
object that BDsensor_probe's BDPrinterProbe drives through the
mcu_probe attribute.
"""
import time
import chelper
from mcu import MCU_trsync

BD_TIMER = 0.600
TRSYNC_TIMEOUT = 0.025
TRSYNC_SINGLE_MCU_TIMEOUT = 0.250

CMD_READ_DATA = 1015
CMD_READ_VERSION = 1016
CMD_START_READ_CALIBRATE_DATA = 1017
CMD_DISTANCE_MODE = 1018
CMD_START_CALIBRATE = 1019
CMD_DISTANCE_RAWDATA_TYPE = 1020
CMD_END_CALIBRATE = 1021
CMD_REBOOT_SENSOR = 1022
CMD_SWITCH_MODE = 1023
DATA_ERROR = 1024
CMD_READ_ENDSTOP = 1033


# Sensor read validity thresholds (in mm, as returned by BD_Sensor_Read)
BD_DATA_ERROR_VALUE = 10.24   # value reported by the MCU/firmware on read errors
BD_MAX_VALID_DISTANCE = 3.8   # values above this are considered out of range

DEFAULT_SENSOR_READ_RETRIES = 5      # retries for a single BD_Sensor_Read()
DEFAULT_SENSOR_RETRY_DELAY = 0.02    # seconds between individual read retries
DEFAULT_SAMPLE_READ_RETRIES = 3      # retries for one probe sample (_probe)
DEFAULT_RAPID_SCAN_RETRIES = 2       # retries for a complete rapid scan

try:
    from gcode import CommandError as _CommandError
except ImportError:
    # Allows importing this module outside of Klipper (e.g. unit tests).
    _CommandError = Exception


class BDSensorReadError(_CommandError):
    """Raised when the BDsensor returns an invalid reading after all retries.

    Subclasses gcode.CommandError (= printer.command_error) so that callers in
    the gcode/homing thread handle it as a normal command error.  The rapid
    scan reactor callback (scan_sample_event) catches it explicitly and never
    lets it escape into the reactor (that would shut the printer down).
    """
    pass

# BDsensor wrapper that enables probe specific features
# set this type of sda_pin 2 as virtual endstop
# add new gcode command M102 for BDsensor
class BDsensorEndstopWrapper:
    """Sensor driver + Klipper endstop interface for the BDsensor.

    Two roles live in one object because Klipper's homing/probing machinery
    needs the virtual z-endstop (``home_start``/``home_wait``/``add_stepper``/
    ...) to be the same object that reads the sensor over I2C.

    * Transport / sensor API: ``I2C_BD_send``, ``BD_Sensor_Read`` and the
      calibration/version/real-time helpers.
    * Endstop protocol: ``home_start``, ``wait_for_trigger``, ``home_wait``,
      ``multi_probe_begin``/``multi_probe_end``, ``probe_prepare``/
      ``probe_finish``, ``query_endstop``, ``add_stepper``, ...

    State shared with BDPrinterProbe (``homing``, ``results``,
    ``current_probe_cmd``, ``multi``, ``no_stop_probe``, ``endstop_bdsensor_offset``)
    is intentionally readable as plain attributes.
    """
    def __init__(self, config):
        self.printer = config.get_printer()
        self.printer.register_event_handler('klippy:mcu_identify', self._handle_mcu_identify)

        self.name = config.get_name()
        self.console_verbosity = config.getint('console_verbosity', 0, minval=0, maxval=2)
        self.g28_cmd = config.get('homing_cmd', 'G28')
        self.z_adjust = config.getfloat('z_adjust', 0., minval=-0.3, below=0.3)
        self.z_offset = config.getfloat('z_offset', 0., minval=-0.6, maxval=0.6)
        # When an external endstop (e.g. Tap) is configured the position_endstop
        # is used as a coarse trigger-height setting and may span the full Z
        # travel range.  For BD-sensor-only mode the original tight limits apply.
        self.has_external_endstop = config.get('endstop_pin', None) is not None
        if self.has_external_endstop:
            self.position_endstop = config.getfloat('position_endstop', 0.)
        else:
            self.position_endstop = config.getfloat('position_endstop', 0.7,
                                                    minval=0.5, below=2.5)
            if self.z_adjust > self.position_endstop:
                raise self.printer.command_error(
                    "The 'z_adjust' cannot be greater than 'position_endstop'"
                    " in section [BDsensor]")
            if self.z_offset > self.position_endstop:
                raise self.printer.command_error(
                    "The 'z_offset' cannot be greater than 'position_endstop'"
                    " in section [BDsensor]")
        # Fine-tune offset for external endstop (Tap); calibrated via
        # PROBE_CALIBRATE or Z_OFFSET_APPLY_PROBE, kept separate from
        # position_endstop so the coarse value never needs editing.  It is
        # read from the config by HomingProbeOffsetsHelper.
        self.stow_on_each_sample = config.getboolean(
            'deactivate_on_each_sample', True)
        self.no_stop_probe = config.get('no_stop_probe', None)
        # Retry behaviour for invalid sensor readings (see BD_Sensor_Read)
        self.sensor_read_retries = config.getint(
            'sensor_read_retries', DEFAULT_SENSOR_READ_RETRIES, minval=0)
        self.sensor_retry_delay = config.getfloat(
            'sensor_retry_delay', DEFAULT_SENSOR_RETRY_DELAY, minval=0.)
        self.sample_read_retries = config.getint(
            'sample_read_retries', DEFAULT_SAMPLE_READ_RETRIES, minval=0)
        self.rapid_scan_retries = config.getint(
            'rapid_scan_retries', DEFAULT_RAPID_SCAN_RETRIES, minval=0)
        self.collision_homing = config.getint('collision_homing', 0)
        self.collision_calibrate = config.getint('collision_calibrate', 0)
        self.rt_sample_time = config.getint('rt_sample_time', 0)#ms
        self.rt_max_range = config.getfloat('rt_max_range', 0, minval=0)
        self.QGL_Tilt_Probe = config.getint('QGL_Tilt_Probe', 1) # wether to use z lowering mecanism to probe the Z_TILT or QGL points
        self.use_endstop = 0 # wether to use external probe, should be set at runtime by bd_set()
        self.switch_mode_sample_time = config.getfloat('SWITCH_MODE_SAMPLE_TIME', 0.006)

        gcode_macro = self.printer.load_object(config,
                                               'gcode_macro')
        self.activate_gcode = \
            gcode_macro.load_template(config, 'activate_gcode', '')
        self.deactivate_gcode = \
            gcode_macro.load_template(config, 'deactivate_gcode', '')

        self.collision_calibrating = 0
        self.switch_mode = 0
        self.printer.register_event_handler("stepper_enable:motor_off",
                                            self.event_motor_off)
        ppins = self.printer.lookup_object('pins')
        # self.mcu_pwm = ppins.setup_pin('pwm', config.get('scl_pin'))
        self.bdversion = ''
        pin = config.get('sda_pin')
        pin_params = ppins.lookup_pin(pin, can_invert=False, can_pullup=True)
        mcu = pin_params['chip']
        self.sda_pin_num = pin_params['pin']
        self.mcu = mcu
        # print("b2:%s"%mcu)
        pin_s = []
        try:
            pin_s = config.get('scl_pin')
        except Exception as e:
            try:
                pin_s = config.get('clk_pin')
            except Exception as e:
                raise self.printer.command_error("%s" % str(e))
            pass
        pin_params = ppins.lookup_pin(pin_s, can_invert=False, can_pullup=True)
        mcu = pin_params['chip']
        scl_pin_num = pin_params['pin']
        # print("b3:%s"%mcu)
        # pin_params['pullup']=2
        # self.mcu_endstop = mcu.setup_pin('endstop', pin_params)
        self._invert_endstop = pin_params['invert']

        self.oid = self.mcu.create_oid()

        self.mcu_endstop = self.mcu
        self.oid_endstop = self.oid
        self.endstop_pin_num = self.sda_pin_num
        self.endstop_pin_num_resolved = self.sda_pin_num
        self.endstop_bdsensor_offset = 0
        try:
            pin = config.get('endstop_pin')
            pin_params = ppins.lookup_pin(pin, can_invert=True, can_pullup=True)
            self.endstop_pin_num = pin_params['pin']
            pin_resolver = ppins.get_pin_resolver(pin_params['chip_name'])
            self.endstop_pin_num_resolved = pin_resolver.aliases.get(
                pin_params['pin'], pin_params['pin'])
            self.mcu_endstop = pin_params['chip']
            self._invert_endstop = pin_params['invert']
            if self.mcu_endstop is not self.mcu:
                self.oid_endstop = self.mcu_endstop.create_oid()
        except Exception as e:
            raise config.error("%s" % str(e))
        self.cmd_queue = self.mcu.alloc_command_queue()
        self.config_fmt = (
                "config_I2C_BD oid=%d sda_pin=%s scl_pin=%s delay=%s"
                " h_pos=%d z_adjust=%d estop_pin=%s"
                % (self.oid, self.sda_pin_num, scl_pin_num, config.get('delay'), self.position_endstop * 100, self.z_adjust * 100,self.endstop_pin_num))

        self.mcu.add_config_cmd(self.config_fmt)
        self.I2C_BD_send_cmd = None
        # MCU_BD_I2C_from_config(self.mcu,config)

        # Register commands
        self.gcode = self.printer.lookup_object('gcode')
        self.width_filament = config.getint('width_filament', 0)
        if self.width_filament == 0:
            self.gcode.register_command('M102', self.cmd_M102)
            self.gcode.register_command('BDSENSOR_VERSION', self.BD_version)
            self.gcode.register_command('BDSENSOR_CALIBRATE', self.BD_calibrate)
            self.gcode.register_command('BDSENSOR_READ_CALIBRATION', self.BD_read_calibration)
            self.gcode.register_command('BDSENSOR_DISTANCE', self.bd_distance)
            self.gcode.register_command('BDSENSOR_SET', self.bd_set)

        self.gcode_move = self.printer.load_object(config, "gcode_move")
        # Wrappers
        self.bd_value = 10.24
        self.results = []
        # multi probes state
        self.multi = 'OFF'
        self.mcu.register_config_callback(self.build_config)
        self.adjust_range = 0
        self.homing = 0
        self.reactor = self.printer.get_reactor()
        self.bd_update_timer = self.reactor.register_timer(
            self.bd_update_event)

        self.status_dis = None
        ffi_main, ffi_lib = chelper.get_ffi()
        self._trdispatch = ffi_main.gc(ffi_lib.trdispatch_alloc(), ffi_lib.free)
        self._trsyncs = [MCU_trsync(self.mcu_endstop, self._trdispatch)]
        self.z_last = 0
        self.z_offset_adj = 0

    def get_mcu(self):
        return self.mcu

    def build_config(self):
        cmd_queue = self._trsyncs[0].get_command_queue()
        self.I2C_BD_send_cmd = self.mcu.lookup_query_command(
            "I2CBD oid=%c c=%c d=%c",
            "I2CBDr oid=%c r=%c",
            oid=self.oid, cq=self.cmd_queue)

        self.mcu_endstop.add_config_cmd(
            "BDendstop_home oid=%d clock=0 sample_ticks=0 sample_count=0"
            " rest_ticks=0 pin_value=0 trsync_oid=0 trigger_reason=0"
            " endstop_pin=%s sw=0 sw_val=0"
            % (self.oid_endstop, self.endstop_pin_num), on_restart=True)
        # Lookup commands

        self._home_cmd = self.mcu_endstop.lookup_command(
            "BDendstop_home oid=%c clock=%u sample_ticks=%u sample_count=%c"
            " rest_ticks=%u pin_value=%c trsync_oid=%c trigger_reason=%c"
            " endstop_pin=%c sw=%c sw_val=%c",
            cq=cmd_queue
        )

    def I2C_BD_send(self, cmd, data=0):
        data = int(data)
        if cmd == CMD_READ_DATA or cmd == CMD_READ_ENDSTOP:
            pr = self.I2C_BD_send_cmd.send([self.oid, cmd, data])
            #self.gcode.respond_info(f"{pr}")
            return int(pr['r'])
        else:
            return self.I2C_BD_send_cmd.send([self.oid, cmd, data])

    def bd_set_cur_z(self, hgt, s_log):
        if s_log == 1:
            self.gcode.respond_info("Curent z:%.2f (gcode_z:%.2f - (z_offset:%.2f - z_offset_adj:%.2f))" % (hgt-(self.z_offset-self.z_offset_adj),hgt,self.z_offset,self.z_offset_adj))
        if (hgt-self.z_offset)<=0:
            self.gcode.respond_info("The real_time_adjust is ignored because current z:%.2f (gcode_z:%.2f - (z_offset:%.2f - z_offset_adj:%.2f)) <=0" % (hgt-(self.z_offset-self.z_offset_adj),hgt,self.z_offset,self.z_offset_adj))
            #self.gcode.respond_info("Since current z <0 ")
            return;
        hgt = hgt-(self.z_offset-self.z_offset_adj)
        hgt=int(hgt*1000)
        self.I2C_BD_send(1026, hgt)
    def event_motor_off(self,print_time=0):
        if self.adjust_range != 0:
            self.BD_real_time(0)

    def bd_update_z(self,z):
        self.toolhead = self.printer.lookup_object('toolhead')
        kin = self.toolhead.get_kinematics()
        for stepper in kin.get_steppers():
            if stepper.is_active_axis('z') or stepper.is_active_axis('a') or stepper.is_active_axis('b') or stepper.is_active_axis('c'):
                self.bd_set_cur_z(z,1)
                break
        self.I2C_BD_send(CMD_DISTANCE_MODE)

    def bd_update_event(self, eventtime):
        z=self.gcode_move.last_position[2] - self.gcode_move.base_position[2]
        if self.homing == 1:
            self.reactor.update_timer(self.bd_update_timer, self.reactor.NEVER)

        gcode_move = self.printer.lookup_object("gcode_move")
        offset = gcode_move.get_status()['homing_origin'].z
        if self.z_offset_adj != offset and offset != 0:
            self.z_offset_adj = offset
            self.bd_update_z(z)

        if self.z_last != z  and self.homing == 0:
            self.z_last = z
            self.bd_update_z(z)
        return eventtime + BD_TIMER

    def cmd_M102(self, gcmd, wait=False):
        self.process_M102(gcmd)

    def _bd_is_invalid(self, fore_r, bd_value):
        """Return True if the reading is a data error / out of range.

        Mirrors the original validity rules per reading type:
          fore_r 0 (rapid scan): data error (>= 10.24) or out of range (> 3.8)
          fore_r 1 (user-facing distance): data error only
          fore_r 2 (probe sample): data error only
        """
        if bd_value >= BD_DATA_ERROR_VALUE:
            return True
        if fore_r == 0 and bd_value > BD_MAX_VALID_DISTANCE:
            return True
        return False

    def _bd_read_once(self, fore_r):
        """Perform the actual I2C read (with the original single re-read)."""
        if fore_r > 0:
            self.I2C_BD_send(CMD_DISTANCE_MODE)  #     prepare to read distance data
        intr = self.I2C_BD_send(CMD_READ_DATA, 1) # read data
        if intr >= DATA_ERROR:
            intr = self.I2C_BD_send(CMD_READ_DATA, 1)
        return intr / 100.00

    def BD_Sensor_Read(self, fore_r):
        """Read the sensor distance in mm (plus z_offset).

        fore_r selects the kind of reading:
          0 - rapid scan sample (called from the scan_sample_event reactor
              callback).  The toolhead is moving, so the sample is bound to
              the recorded print-time position; a delayed retry would sample
              a different XY point.  Only the immediate re-read inside
              _bd_read_once() is performed.  On failure a BDSensorReadError
              is raised - callers must catch it (raising a
              printer.command_error from this callback would propagate into
              the reactor and shut the printer down).
          1 - user-facing BDSENSOR_DISTANCE read.  The toolhead is stationary
              so invalid readings are retried with a small delay.
          2 - probe sample (_probe, = stationary toolhead).  Same retry
              behaviour as fore_r==1, and an eventual failure raises
              BDSensorReadError so the caller can retry the sample.
        Invalid means: data error (10.24) or out of range (> 3.8mm).
        """
        last_value = BD_DATA_ERROR_VALUE
        retries = self.sensor_read_retries if fore_r in (1, 2) else 0
        for attempt in range(retries + 1):
            last_value = self._bd_read_once(fore_r)
            if not self._bd_is_invalid(fore_r, last_value):
                self.bd_value = last_value
                return self.bd_value + self.z_offset
            if attempt < retries:
                if self.sensor_retry_delay > 0.:
                    self.reactor.pause(
                        self.reactor.monotonic() + self.sensor_retry_delay)
        # All retries exhausted - the reading is still invalid.
        self.bd_value = last_value
        if fore_r == 0:
            raise BDSensorReadError(
                "Bed Distance Sensor data error0:%.2f" % last_value)
        elif fore_r == 2:
            raise BDSensorReadError(
                "Bed Distance Sensor data error2:%.2f" % last_value)
        # fore_r == 1: user-facing BDSENSOR_DISTANCE - keep historical
        # behaviour of returning the value for display instead of raising.
        return self.bd_value + self.z_offset

    def BD_version(self, gcmd,r_lenght=20):
        self.I2C_BD_send(CMD_READ_VERSION)  # 1016 // // read sensor version
       # self.I2C_BD_send(CMD_READ_VERSION)
        self.toolhead = self.printer.lookup_object('toolhead')
        ncount1 = 0
        x = []
        while 1:
            intd = self.I2C_BD_send(CMD_READ_DATA, 1)
            if intd > 127:
                intd = 127
            if intd < 0x20:
                intd = 0x20
            x.append(intd)
            # self.toolhead.dwell(0.1)
            ncount1 = ncount1 + 1
            if ncount1 >= r_lenght:
                self.I2C_BD_send(CMD_DISTANCE_MODE)
                res = ''.join(map(chr, x))
                self.bdversion = res
                break
        self.I2C_BD_send(CMD_DISTANCE_MODE)
        #self.I2C_BD_send(CMD_DISTANCE_MODE)
        self.switch_mode = 1
        if "V1.0 " in self.bdversion \
           or "V1.1 " in self.bdversion \
           or "V1.2 " in self.bdversion:
            self.switch_mode = 0
        if "V1." in self.bdversion:
            self.gcode.respond_info("BDsensorVer:%s,switch_mode=%d,"
                                    "collision_homing=%d,collision_cal=%d"
                                    % (self.bdversion, self.switch_mode,
                                       self.collision_homing,
                                       self.collision_calibrate))
        else:
            self.gcode.respond_info("No data or corrupt data from BDsensor(%s), "
                                    "Please check connection"%self.bdversion)

    def _analyze_calibration_data(self, gcmd, cal_data):
        '''
        Checks the calibration output data and ties to see if the first N
        samples have equal values (small tolerance accepted). If this occurs
        then it means there might be a tap endstop installed and the nozzle
        was touching the plate for these N samples.
        If more than 3 samples are concerned, emit a message to the user saying
        homing_probe_z_offset might be wrong by Nxcal_z_step mm.
        '''
        def _verify_monotonic(data):
            for i in range(1, len(data)):
                if data[i] < data[i-1]:
                    return False
            return True

        if not cal_data or len(cal_data) < 3:
            gcmd.respond_info("Warning: Not enough calibration data")
            return False
        first_val = cal_data[0]
        tolerance = 5
        for i in range(1, len(cal_data)):
            if abs(cal_data[i] - first_val) > tolerance:
                break
            else:
                pass
        if i > 1:
            gcmd.respond_info("Calibration data appears inconsistent")
            gcmd.respond_info(f"The first {i} calibration samples seem to be stuck at the same value.")
            gcmd.respond_info(f"This might indicate an issue with the homing_probe_z_offset (if used).")
            gcmd.respond_info(f"The offset might be {i*0.1} mm too low.")

        if not _verify_monotonic(cal_data):
            gcmd.respond_info("Calibration data is not monotonic")
            gcmd.respond_info("BDSensor converision PCB might be underpowered due to small section power cable or insufficient power supply leading to random read errors.")
            return False
        return True

    def BD_calibrate(self, gcmd):
        if "V1." not in self.bdversion:
            self.BD_version(self.gcode,20)
        if self.switch_mode == 1 and self.collision_calibrate == 1:
            self.collision_calibrating = 1
            #gcmd.respond_info("Homing")
            self.gcode.run_script_from_command("BED_MESH_CLEAR")
            curtime = self.printer.get_reactor().monotonic()
            if 'x' not in self.toolhead.get_status(curtime)['homed_axes']:
                gstr=self.g28_cmd
                gcmd.respond_info("Homing all:"+gstr)
                self.gcode.run_script_from_command(gstr)
            elif 'z' not in self.toolhead.get_status(curtime)['homed_axes']:
                gstr=self.g28_cmd+" Z"
                gcmd.respond_info("Homing z:"+gstr)
                self.gcode.run_script_from_command(gstr)
            self.gcode.run_script_from_command("G1 Z0")
        self.toolhead.wait_moves()
        gcmd.respond_info("Calibrating, don't power off the printer")
        self.toolhead = self.printer.lookup_object('toolhead')
       # kin = self.toolhead.get_kinematics()
        self.I2C_BD_send(CMD_DISTANCE_RAWDATA_TYPE)
        self.I2C_BD_send(CMD_DISTANCE_RAWDATA_TYPE)
        raw_d = self.I2C_BD_send(CMD_READ_DATA, 1)
        if raw_d > 600 :
            if raw_d == DATA_ERROR:
                raise self.printer.command_error("Unable to communicate with bdsensor,%d"%raw_d)
            raise self.printer.command_error("BDsensor is too far from the bed:%d"%raw_d)
        self.I2C_BD_send(CMD_DISTANCE_MODE)

        self.I2C_BD_send(CMD_START_CALIBRATE)
        self.I2C_BD_send(CMD_START_CALIBRATE)
        self.gcode.run_script_from_command("SET_KINEMATIC_POSITION Z=0")
        curtime = self.printer.get_reactor().monotonic()
        if 'z' not in self.toolhead.get_status(curtime)['homed_axes']:
            raise self.printer.command_error("make sure [force_move]"
                                            " enable_force_move: true # in the printer.cfg")
        self.toolhead.dwell(0.2)
        gcmd.respond_info("Please Wait... ")
        z_pos = 0
        ncount = 0
        cal_data = []
        while 1:
            z_pos += 0.1
            self.I2C_BD_send((ncount))
            self.I2C_BD_send((ncount))
            self.I2C_BD_send((ncount))
            self.I2C_BD_send((ncount))
            self.toolhead.dwell(0.2)
            # self.gcode.run_script_from_command("G91")
            # self.gcode.run_script_from_command("G1 Z+0.1 F1500")
            # self.gcode.run_script_from_command("G90")
            self.toolhead.manual_move([None, None, z_pos], 2)
            self.toolhead.wait_moves()
            self.toolhead.dwell(0.2)
            ncount = ncount + 1
            if ncount >= 40:
                self.I2C_BD_send(CMD_END_CALIBRATE)
                self.toolhead.dwell(1)
                self.I2C_BD_send(CMD_DISTANCE_MODE)
                self.I2C_BD_send(CMD_DISTANCE_MODE)
                self.toolhead.dwell(1)
                cal_data = self.BD_read_calibration(gcmd)
                gcmd.respond_info("Calibrate Finished!")
                #gcmd.respond_info("You can send command "
                #                  "BDSENSOR_READ_CALIBRATION "
                #                  "to check the calibration data")
                self.z_adjust = 0
                #configfile = self.printer.lookup_object('configfile')
                #configfile.set(self.name, 'z_adjust', "0.0")
                break
        self.I2C_BD_send(CMD_DISTANCE_MODE)
        self.I2C_BD_send(CMD_DISTANCE_MODE)
        self.collision_calibrating = 0
        self._analyze_calibration_data(gcmd, cal_data)
        #self.toolhead.dwell(1)
        #self.BD_read_calibration(gcmd)
    def BD_read_calibration(self, gcmd):
        self.I2C_BD_send(CMD_START_READ_CALIBRATE_DATA)  # tart read raw calibrate data
        self.I2C_BD_send(CMD_START_READ_CALIBRATE_DATA)
        self.toolhead = self.printer.lookup_object('toolhead')
        ncount1 = 0
        cal_vals = []
        while 1:
            intd = self.I2C_BD_send(CMD_READ_DATA, 1)
            gcmd.respond_info("%d at %.1fmm"%(intd,ncount1/10.0))
            if ncount1 <= 3 and intd > 500:
                gcmd.respond_raw("BDSensor mounted too high!"
                                 "0.4mm to 2.4mm from BED at"
                                 "zero position is recommended")
                # break
            if intd < 45:
                gcmd.respond_raw("BDSensor mounted too close! please mount"
                                 "the BDsensor 0.2~0.4mm higher")
            # break
            cal_vals.append(intd)
            self.toolhead.dwell(0.03)
            ncount1 = ncount1 + 1
            if ncount1 >= 40:
                break
        self.I2C_BD_send(CMD_DISTANCE_MODE)
        self.I2C_BD_send(CMD_DISTANCE_MODE)
        # return the calibration data
        return cal_vals

    def bd_distance(self, gcmd):
        self.bd_value = self.BD_Sensor_Read(1)
        strd = str(self.bd_value) + "mm"
        if self.bd_value == 10.24:
            strd = "BDsensor:Connection Error or not calibrated"
        elif self.bd_value >= 3.9:
            strd = "BDsensor:Out of measure Range or too close to the bed"
        gcmd.respond_raw(strd)
        try:
            self.status_dis = self.printer.lookup_object('display_status')
            self.status_dis.message = strd
        except Exception as e:
            pass
        self.I2C_BD_send(CMD_DISTANCE_MODE)
        self.I2C_BD_send(CMD_DISTANCE_MODE)

    def bd_set(self, gcmd):
        cmd_bd = 0.0
        cmd_bd = gcmd.get_float('Z_ADJUST', None)
        if cmd_bd is not None:
            gcmd.respond_info("z_adjust:%f, recommend to move the nozzle "
                              "close to bed and calibrate again the BDsensor"
                              "instead of chang z_adjust" % cmd_bd)
            if cmd_bd >= 0.3:
                cmd_bd = 0.29
                gcmd.respond_info("it has been set to the max value 0.29")
            elif cmd_bd <= -0.3:
                cmd_bd = -0.29
                gcmd.respond_info("it has been set to the min value -0.29")
            self.z_adjust = cmd_bd
            configfile = self.printer.lookup_object('configfile')
            configfile.set(self.name, 'z_adjust', "%.3f" % cmd_bd)
            gcmd.respond_info("The SAVE_CONFIG command will update"
                              "the printer config")
            return

        cmd_bd = gcmd.get_float('REAL_TIME_HEIGHT', None)
        if cmd_bd is not None:
            self.BD_real_time(cmd_bd)
            return

        cmd_bd = gcmd.get_int('NO_STOP_PROBE', None)
        if cmd_bd is not None:
            configfile = self.printer.lookup_object('configfile')
            configfile.set(self.name, 'no_stop_probe', "%d" % cmd_bd)
            gcmd.respond_info("no_stop_probe is setted:%d The SAVE_CONFIG"
                              "command will update the printer config", cmd_bd)
            return

        cmd_bd = gcmd.get_int('QGL_TILT_PROBE', None)
        if cmd_bd is not None:
            self.QGL_Tilt_Probe = cmd_bd
            self.gcode.respond_info("QGL_Tilt_Probe:%d"%self.QGL_Tilt_Probe)
            return
        cmd_bd = gcmd.get_int('USE_ENDSTOP', None)
        if cmd_bd is not None:
            if self.has_external_endstop:
                self.use_endstop = cmd_bd
                self.gcode.respond_info("USE_ENDSTOP:%d"%self.use_endstop)
            else:
                gcmd.respond_info("Cannot set USE_ENDSTOP because there is no external endstop defined.")
            return

        cmd_bd = gcmd.get_int('COLLISION_HOMING', None)
        if cmd_bd is not None:
            self.collision_homing = cmd_bd
            self.gcode.respond_info("COLLISION_HOMING:%d"%self.collision_homing)
            return
        cmd_bd = gcmd.get_int('COLLISION_CALIBRATING', None)
        if cmd_bd is not None:
            self.collision_calibrating = cmd_bd
            self.gcode.respond_info("COLLISION_CALIBRATING:%d"%self.collision_calibrating)
            return
        cmd_bd = gcmd.get_float('POSITION_ENDSTOP', None)
        if cmd_bd is not None:
            self.position_endstop = cmd_bd
            self.gcode.respond_info("POSITION_ENDSTOP:%.3f"%self.position_endstop)
            return

    def BD_real_time(self, bd_height):
        if bd_height >= 3.0:
            bd_height = 3
        elif bd_height < 0.0:
            bd_height = 0
        self.gcode.respond_info("Real time leveling height:%.2f ( %.2f - z_offset:%.2f ) "%(bd_height-self.z_offset,bd_height,self.z_offset))

        if bd_height == 0:
            self.adjust_range = 0
        else:
            bd_height = bd_height-self.z_offset
            self.adjust_range = int((bd_height+0.01)*1000)
        self.I2C_BD_send(CMD_DISTANCE_MODE)
        self.toolhead = self.printer.lookup_object('toolhead')
        kin = self.toolhead.get_kinematics()
        z_index = 0
        for stepper in kin.get_steppers():
            if stepper.is_active_axis('z') or stepper.is_active_axis('a') or stepper.is_active_axis('b') or stepper.is_active_axis('c'):
                steps_per_mm = 1.0/stepper.get_step_dist()
                #z = self.gcode_move.last_position[2]
                z=self.gcode_move.last_position[2] - self.gcode_move.base_position[2]
                #stepper._query_mcu_position()
                invert_dir, orig_invert_dir = stepper.get_dir_inverted()
                #z = int(z*1000)
                self.I2C_BD_send(1025, z_index)
                #self.I2C_BD_send(1026, z)
                self.bd_set_cur_z(z,0)
                self.I2C_BD_send(1027, self.adjust_range)
                self.I2C_BD_send(1028, orig_invert_dir)
                self.I2C_BD_send(1029, steps_per_mm)
                if self.rt_sample_time > 0:
                    self.I2C_BD_send(1031, self.rt_sample_time)
                if self.rt_max_range > 0:
                    self.I2C_BD_send(1032, self.rt_max_range*1000)
                self.I2C_BD_send(1030, stepper.get_oid())
                z_index = z_index + 1
        self.I2C_BD_send(CMD_DISTANCE_MODE)
        if self.adjust_range == 0:
            self.reactor.update_timer(self.bd_update_timer, self.reactor.NEVER)
        else:
            self.reactor.update_timer(self.bd_update_timer, self.reactor.NOW)

    def process_M102(self, gcmd):
        cmd_bd = 0
        try:
            cmd_bd = gcmd.get_int('S', None)
        except Exception as e:
            pass
            return
        self.toolhead = self.printer.lookup_object('toolhead')
        if cmd_bd == -6:
            self.BD_calibrate(gcmd)
        elif cmd_bd == -5:
            self.BD_read_calibration(gcmd)
        elif cmd_bd == -1:
            self.BD_version(gcmd,20)
        elif cmd_bd == -2:  # gcode M102 S-2 read distance data
            self.bd_distance(gcmd)
        elif cmd_bd == -7:
            self.I2C_BD_send(CMD_DISTANCE_RAWDATA_TYPE)
            strd = "Raw data:" + str(self.I2C_BD_send(CMD_READ_DATA, 1))
            self.I2C_BD_send(CMD_DISTANCE_MODE)
            self.bd_value = self.BD_Sensor_Read(1)
            strd = strd + ",  Then we can calculate the distance by comparing to the calibration data:"+str(self.bd_value) + "mm"
            gcmd.respond_raw(strd)
            return
        elif cmd_bd == -8:
            self.I2C_BD_send(CMD_REBOOT_SENSOR)
        elif cmd_bd == -9:
            self.I2C_BD_send(CMD_SWITCH_MODE)
            self.I2C_BD_send(str(int(self.position_endstop * 100)))
            self.gcode.respond_info("in switch mode, the endstop position is"
                                    "%.3f mm" % self.position_endstop)
            return
        else:
            return
        self.I2C_BD_send(CMD_DISTANCE_MODE)
        self.I2C_BD_send(CMD_DISTANCE_MODE)

    def _handle_mcu_identify(self):
        kin = self.printer.lookup_object('toolhead').get_kinematics()
        for stepper in kin.get_steppers():
            if stepper.is_active_axis('z'):
                self.add_stepper(stepper)

    def raise_probe(self):
        toolhead = self.printer.lookup_object('toolhead')
        start_pos = toolhead.get_position()
        self.deactivate_gcode.run_gcode_from_command()
        if toolhead.get_position()[:3] != start_pos[:3]:
            raise self.printer.command_error(
                "Toolhead moved during probe deactivate_gcode script")
    def lower_probe(self):
        toolhead = self.printer.lookup_object('toolhead')
        start_pos = toolhead.get_position()
        self.activate_gcode.run_gcode_from_command()
        if toolhead.get_position()[:3] != start_pos[:3]:
            raise self.printer.command_error(
                "Toolhead moved during probe activate_gcode script")


    def query_endstop(self, print_time=0):
        params = 1
        params = self.I2C_BD_send(CMD_READ_ENDSTOP)
        if self.has_external_endstop and self._invert_endstop:
            if params == 0:
                params = 1
            else :
                 params = 0
        self.gcode.respond_info("params:%d" % params)
        return params

    def add_stepper(self, stepper):
        trsyncs = {trsync.get_mcu(): trsync for trsync in self._trsyncs}
        trsync = trsyncs.get(stepper.get_mcu())
        if trsync is None:
            trsync = MCU_trsync(stepper.get_mcu(), self._trdispatch)
            self._trsyncs.append(trsync)
        trsync.add_stepper(stepper)
        # Check for unsupported multi-mcu shared stepper rails
        sname = stepper.get_name()
        if sname.startswith('stepper_'):
            for ot in self._trsyncs:
                for s in ot.get_steppers():
                    if ot is not trsync and s.get_name().startswith(sname[:9]):
                        cerror = self.mcu.get_printer().config_error
                        raise cerror("Multi-mcu homing not supported on"
                                     " multi-mcu shared axis")

    def get_steppers(self):
        return [s for trsync in self._trsyncs for s in trsync.get_steppers()]

    def home_start(self, print_time, sample_time, sample_count, rest_time,
                   triggered=True):
        collision_value = int(self.position_endstop * 100)
        if "V1." not in self.bdversion:
            self.BD_version(self.gcode,5)
        #self.homing = 1
        if self.switch_mode == 1:
            #self.I2C_BD_send(CMD_SWITCH_MODE)
            sample_time = self.switch_mode_sample_time
            sample_count = 2
            if self.homing == 1 and (self.collision_homing == 1
               or self.collision_calibrating == 1):
                #self.I2C_BD_send(1)
                collision_value = 1
            #else:
           #     self.I2C_BD_send(int(self.position_endstop * 100))
                #self.gcode.respond_info("home_pos:%s" % str(int(self.position_endstop * 100)))
            # time.sleep(0.01)
        else:
            sample_time = .03
            sample_count = 1

        clock = self.mcu_endstop.print_time_to_clock(print_time)
        rest_ticks = \
            self.mcu_endstop.print_time_to_clock(print_time+rest_time) - clock
        reactor = self.mcu_endstop.get_printer().get_reactor()
        reactor.register_callback(self.wait_for_trigger)
        self.trigger_completion = reactor.completion()
        expire_timeout = TRSYNC_TIMEOUT
        if len(self._trsyncs) == 1:
            expire_timeout = TRSYNC_SINGLE_MCU_TIMEOUT
        for i, trsync in enumerate(self._trsyncs):
            report_offset = float(i) / len(self._trsyncs)
            trsync.start(print_time, report_offset,
                         self.trigger_completion, expire_timeout)
        self.etrsync = self._trsyncs[0]
        ffi_main, ffi_lib = chelper.get_ffi()
        ffi_lib.trdispatch_start(self._trdispatch,
                                 self.etrsync.REASON_HOST_REQUEST)

        # When endstop is on a different MCU, scl_gpio/sda_pin are not
        # initialized on that MCU (only config_I2C_BD on the main MCU sets
        # them up). Sending sw=1 would cause BD_setLow(scl_gpio) with an
        # uninitialized gpio_out -> "Not an output pin" firmware shutdown.
        ext_sw_mode = 0 if self.mcu_endstop is not self.mcu else self.switch_mode
        self._home_cmd.send(
            [
                self.oid_endstop,
                clock,
                self.mcu_endstop.seconds_to_clock(sample_time),
                sample_count,
                self.mcu_endstop.seconds_to_clock(sample_time),
                triggered ^ self._invert_endstop,
                self.etrsync.get_oid(),
                self.etrsync.REASON_ENDSTOP_HIT,
                self.endstop_pin_num_resolved,
                ext_sw_mode, collision_value
            ],
            reqclock=clock
        )
        return self.trigger_completion

    def wait_for_trigger(self, eventtime):
        self.trigger_completion.wait()
        if self.multi == 'OFF':
            self.raise_probe()

    def home_wait(self, home_end_time):
        etrsync = self._trsyncs[0]
        etrsync.set_home_end_time(home_end_time)
        if self.mcu_endstop.is_fileoutput():
            self.trigger_completion.complete(True)
        self.trigger_completion.wait()
        self._home_cmd.send([self.oid_endstop, 0, 0, 0, 0, 0, 0, 0,
                            self.endstop_pin_num_resolved,0,0])
        ffi_main, ffi_lib = chelper.get_ffi()
        ffi_lib.trdispatch_stop(self._trdispatch)
        res = [trsync.stop() for trsync in self._trsyncs]
        if any([r == etrsync.REASON_COMMS_TIMEOUT for r in res]):
            return -1.
        if res[0] != etrsync.REASON_ENDSTOP_HIT:
            return 0.
        if self.mcu_endstop.is_fileoutput():
            return home_end_time
        return home_end_time

    def multi_probe_begin(self):
       # self.BD_Sensor_Read(2)# check the if the BDsensor is working
        curtime = self.printer.get_reactor().monotonic()
        self.toolhead = self.printer.lookup_object('toolhead')
        kin_status = self.toolhead.get_kinematics().get_status(curtime)
        if 'z' not in kin_status['homed_axes'] and not self.has_external_endstop:
            #self.gcode.respond_info("Check bd sensor")
            self.BD_Sensor_Read(2)# check the if the BDsensor is working
        if self.stow_on_each_sample:
            return
        self.multi = 'FIRST'

    def adjust_probe_up(self, up_steps, second_steps, logd):
        homepos = self.toolhead.get_position()
        time.sleep(0.03)
        intr = self.I2C_BD_send(CMD_READ_DATA, 1)
        intr_old = intr
        if intr > 720:
            self.gcode.respond_info("warning: triggered in air, %d"%intr)
        pos_old = homepos[2]
        while 1:
            homepos[2] += up_steps
            self.toolhead.manual_move([None, None, homepos[2]], 2)
            self.toolhead.wait_moves()
            time.sleep(0.05)
            raw_d = self.I2C_BD_send(CMD_READ_DATA, 1)
            if (raw_d - intr) >= (up_steps*100*2):
                if second_steps == 0:
                    break
                pos_old_1 = homepos[2]
                homepos[2] -= 0.1 # (up_steps*1.5)
                self.toolhead.manual_move([None, None, homepos[2]], 2)
                self.toolhead.wait_moves()
                intr = raw_d
                while 1:
                    homepos[2] += second_steps
                    self.toolhead.manual_move([None, None, homepos[2]], 1)
                    self.toolhead.wait_moves()
                    time.sleep(0.05)
                    raw_d = self.I2C_BD_send(CMD_READ_DATA, 1)
                    #homepos_n = self.toolhead.get_position()
                    if (raw_d - intr) >= (second_steps*100*2) or homepos[2] >= pos_old_1:
                        if logd == 1:
                            temp = 0
                            try:
                                pheaters = self.printer.lookup_object('heaters')
                                heaters = pheaters.lookup_heater('heater_bed')
                                temp, target = heaters.get_temp(self.printer.get_reactor().monotonic())
                            except Exception as e:
                                pass
                            self.gcode.respond_info("Raw data:%d at 0 mm, BDsensor to bed: %.4f mm, Bed: %.1fC, z_offset: %.3f"
                                                % (raw_d,raw_d*0.004,temp,self.z_offset))
                        return homepos[2]-pos_old,raw_d-intr_old
                        break
                    intr = raw_d
                break
            intr = raw_d
        return 0,0

    def adjust_probe_down(self, down_steps):
        homepos = self.toolhead.get_position()
        raw_d = self.I2C_BD_send(CMD_READ_DATA, 1)
        intr = raw_d
        homepos[2] = 5
        self.toolhead.set_position(homepos)
        while 1:
            homepos[2] -= down_steps
            self.toolhead.manual_move([None, None, homepos[2]], 2)
            self.toolhead.wait_moves()
            time.sleep(0.05)
            raw_d = self.I2C_BD_send(CMD_READ_DATA, 1)
            #self.gcode.respond_info("  %d "%raw_d)
            if (intr - raw_d) < down_steps*200 and raw_d < 600:
                #self.gcode.respond_info(" stop at %d "%raw_d)
                break;
            intr = raw_d




    def adjust_probe(self):
        self.toolhead = self.printer.lookup_object('toolhead')
        homepos = self.toolhead.get_position()
        self.I2C_BD_send(CMD_DISTANCE_RAWDATA_TYPE)
        self.I2C_BD_send(CMD_DISTANCE_RAWDATA_TYPE)
        adj_z,adj_raw = self.adjust_probe_up(0.1,0,1)
        #if adj_z <= 0.15: # and adj_raw >= 6:

        self.adjust_probe_down(0.1)
        adj_z,adj_raw = self.adjust_probe_up(0.05,0.01,0)

        self.adjust_probe_down(0.05)
        adj_z,adj_raw = self.adjust_probe_up(0.05,0.005,1)

        #if adj_z <= 0.1: # and adj_raw >= 6:
        #    self.gcode.respond_info("re-adjusting")
        #    self.adjust_probe_down(0.1)
        #    adj_z,adj_raw = self.adjust_probe_up(0.05,0.01,1)
        self.bd_value = self.BD_Sensor_Read(2)
        self.I2C_BD_send(CMD_DISTANCE_MODE)

    def multi_probe_end(self):
        self.toolhead = self.printer.lookup_object('toolhead')
        homepos = self.toolhead.get_position()
        current_cmd = getattr(self, 'current_probe_cmd', '')
        if 'G28' not in current_cmd:
            self.homing = 0
        if self.console_verbosity > 0 : self.gcode.respond_info("multi_probe_end from: %s" % current_cmd)

        if not self.has_external_endstop:
            if self.switch_mode == 1 \
               and self.homing == 1 \
               and (self.collision_homing == 1
                    or self.collision_calibrating == 1):

                self.adjust_probe()
                #homepos[2] = 0
                if self.collision_calibrating != 1:
                  #  homepos[2] = 0 + self.z_offset + 0.5
                    self.I2C_BD_send(CMD_DISTANCE_MODE)
                    homepos = self.toolhead.get_position()
                    homepos[2] +=0.5
                    self.toolhead.manual_move([None, None, homepos[2]], 2)
                    self.toolhead.wait_moves()
                    self.bd_value = self.BD_Sensor_Read(2)
                    time.sleep(0.1)
                    homepos[2] -=0.5
                    self.toolhead.manual_move([None, None, homepos[2]], 2)
                    self.toolhead.wait_moves()
                    self.gcode.respond_info("bd_value at %.3f mm" % self.bd_value)
                    homepos[2] = 0 + self.z_offset
                    if abs(self.bd_value-self.z_offset-0.5)>0.05:
                        #self.gcode.respond_info("Detect the z offset changed like palte changed or bed zilt, the BD sensor needs recalibration %.3f" % (self.bd_value-0.5))
                        self.gcode.respond_info("WARNING: Unexpected Z offset detected (%.3fmm). "
                        "Possible causes: plate swap, bed tilt, or sensor drift. "
                        "Running auto-recalibration..." % (self.bd_value - 0.5))
                       # self.toolhead.manual_move([None, None, homepos[2]+10], 2)
                        self.gcode.run_script_from_command("SET_KINEMATIC_POSITION Z=0")
                        self.gcode.run_script_from_command("M102 S-6")

                        self.homing = 0
                        return


                else:
                    homepos[2] = 0
                self.toolhead.set_position(homepos)
            elif self.homing == 1:
                self.I2C_BD_send(CMD_DISTANCE_MODE)
                self.toolhead.dwell(0.1)
                #self.gcode.respond_info("multi_probe_end")
                self.bd_value = self.BD_Sensor_Read(2)
                if self.bd_value > (self.position_endstop + 2):
                    self.gcode.respond_info("triggered at %.3f mm" % self.bd_value)
                    self.I2C_BD_send(CMD_REBOOT_SENSOR)
                    self.toolhead.dwell(0.9)
                    self.bd_value = self.BD_Sensor_Read(2)
                    if self.bd_value > (self.position_endstop + 0.7):
                        raise self.printer.command_error("Home z failed! "
                                                         "the probe triggered at "
                                                         "%.3fmm" % self.bd_value)
                if self.bd_value <= 0:
                    self.gcode.respond_info("warning:triggered at 0mm")
                # time.sleep(0.1)
                self.endstop_bdsensor_offset = 0
                if self.has_external_endstop: # !FIXME: Might be dead code as the first if already checks this
                    self.endstop_bdsensor_offset = homepos[2] - self.bd_value
                    self.gcode.respond_info("offset of endstop to bdsensor %.3fmm"
                                            % self.endstop_bdsensor_offset)
                else:
                    homepos[2] = self.bd_value
                    self.toolhead.set_position(homepos)
                # time.sleep(0.1)
                #self.gcode.respond_info("Z triggered at %.3f mm,auto adjusted."
                #                        % self.bd_value)
        self.homing = 0
        if self.stow_on_each_sample:
            return
        self.raise_probe()
        self.multi = 'OFF'

    def probe_prepare(self, hmove):
        if self.multi == 'OFF' or self.multi == 'FIRST':
            self.lower_probe()
            if self.multi == 'FIRST':
                self.multi = 'ON'

    def probe_finish(self, hmove):
        self.I2C_BD_send(CMD_DISTANCE_MODE)
        if self.multi == 'OFF':
            self.raise_probe()

    def get_position_endstop(self):
        return self.position_endstop
