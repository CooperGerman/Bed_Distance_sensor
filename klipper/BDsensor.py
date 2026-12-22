# Bed leveling sensor BDsensor(Bed Distance sensor)
# https://github.com/markniu/Bed_Distance_sensor
# Copyright (C) 2023 Mark yue <niujl123@sina.com>
# This file may be distributed under the terms of the GNU GPLv3 license.
"""BDsensor Klipper extra - entry point.

Loaded by Klipper for the ``[BDsensor]`` config section.  The
implementation is split into:
  * BDsensor_endstop.py - MCU/I2C driver + endstop protocol
  * BDsensor_probe.py   - probe object and probe.py helper glue
"""
from .BDsensor_endstop import (
    BDSensorReadError, BDsensorEndstopWrapper)
from .BDsensor_probe import (
    BDPrinterProbe, BDProbeCommandHelper, ProbeOffsetsHelper,
    HomingProbeOffsetsHelper, _wrap_start_probe_with_retry)


def load_config(config):
    printer = config.get_printer()
    bdl = BDsensorEndstopWrapper(config)
    bd_probe = BDPrinterProbe(config, bdl)
    printer.add_object('probe', bd_probe)
    _wrap_start_probe_with_retry(printer, bd_probe)
    return bdl

