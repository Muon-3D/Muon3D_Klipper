# Load Cell Probe
#
# Copyright (C) 2025  Gareth Farrington <gareth@waves.ky>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging, math
import mcu
from . import probe, trigger_analog, load_cell, hx71x, ads1220, muon_ads1220

np = None  # delay NumPy import until configuration time

# KAN-1730: largest probe z_offset the M1 stages or uses (mm)
MAX_Z_OFFSET = 2.0

# MCU SOS filter scaled to "fractional grams" for consistent sensor precision
FRAC_GRAMS_CONV = 32768.0


class TapAnalysis:
    def __init__(self, samples):
        nd_samples = np.asarray(samples, dtype=np.float64)
        self.time = nd_samples[:, 0]
        self.force = nd_samples[:, 1]

    # convert to dictionary for JSON encoder
    def to_dict(self):
        return {
            'time': self.time.tolist(), 'force': self.force.tolist(),
            'is_valid': True,
        }


# Access a parameter from config or GCode command via a consistent interface
# stores name and constraints to keep things DRY
class ParamHelper:
    def __init__(self, config, name, type_name, default=None, minval=None,
            maxval=None, above=None, below=None, max_len=None):
        self._config_section = config.get_name()
        self._config_error = config.error
        self.name = name
        self._type_name = type_name
        self.value = default
        self.minval = minval
        self.maxval = maxval
        self.above = above
        self.below = below
        self.max_len = max_len
        # read from config once
        self.value = self.get(config=config)

    def _get_name(self, gcmd):
        return self.name.upper() if gcmd else self.name

    def _validate_float(self, description, error, value, above, below):
        above = above or self.above
        if above is not None and value <= above:
            raise error("%s must be above %s" % (description, above))
        below = below or self.below
        if below is not None and value >= below:
            raise error("%s must be below %s" % (description, below))

    # support for validating individual options in a list of floats
    def _validate_float_list(self, gcmd, values, above, below):
        if gcmd:
            description = ("Error on '%s': %s" % (
                gcmd.get_commandline(), self._get_name(gcmd)))
            error = gcmd.error
        else:
            description = ("Option '%s' in section '%s'" % (
                self._get_name(gcmd), self._config_section))
            error = self._config_error
        if self.max_len is not None and len(values) > self.max_len:
            raise error(
                "%s has maximum length %s" % (description, self.max_len))
        for value in values:
            self._validate_float(description, error, value, above, below)

    def _get_int(self, config, gcmd, minval, maxval):
        get = gcmd.get_int if gcmd else config.getint
        return get(self._get_name(gcmd), self.value, minval or self.minval,
            maxval or self.maxval)

    def _get_float(self, config, gcmd, minval, maxval, above, below):
        get = gcmd.get_float if gcmd else config.getfloat
        return get(self._get_name(gcmd), self.value, minval or self.minval,
            maxval or self.maxval, above or self.above, below or self.below)

    def _get_float_list(self, config, gcmd, above, below):
        # this code defaults to the empty list, never return None
        default = (self.value or [])
        if gcmd:
            # if the parameter isn't part of the command, return the default
            if not self._get_name(gcmd) in gcmd.get_command_parameters():
                return default
            # parameter exists, always prefer whatever is in the command
            value = gcmd.get(self._get_name(gcmd), default='')
            # Return an empty list for empty value
            if len(value.strip()) == 0:
                return []
            try:
                float_list = [float(p.strip()) for p in value.split(',')]
            except:
                raise gcmd.error("Error on '%s': unable to parse %s" % (
                    gcmd.get_commandline(), value))
        else:
            float_list = config.getfloatlist(self._get_name(gcmd),
                default=default)
        if float_list:
            self._validate_float_list(gcmd, float_list, above, below)
        return float_list

    def get(self, gcmd=None, minval=None, maxval=None, above=None, below=None,
            config=None):
        if config is None and gcmd is None:
            return self.value
        if self._type_name == 'int':
            return self._get_int(config, gcmd, minval, maxval)
        elif self._type_name == 'float':
            return self._get_float(config, gcmd, minval, maxval, above, below)
        else:
            return self._get_float_list(config, gcmd, above, below)


def intParamHelper(config, name, default=None, minval=None, maxval=None):
    return ParamHelper(config, name, 'int', default, minval=minval,
        maxval=maxval)


def floatParamHelper(config, name, default=None, minval=None, maxval=None,
        above=None, below=None):
    return ParamHelper(config, name, 'float', default, minval=minval,
        maxval=maxval, above=above, below=below)


def floatListParamHelper(config, name, default=None, above=None, below=None,
        max_len=None):
    return ParamHelper(config, name, 'float_list', default, above=above,
        below=below, max_len=max_len)


# container for filter parameters
# allows different filter configurations to be compared
class ContinuousTareFilter:
    def __init__(self, sps=None, drift=None, drift_delay=None, buzz=None,
            buzz_delay=None, notches=None, notch_quality=None):
        self.sps = sps
        self.drift = drift
        self.drift_delay = drift_delay
        self.buzz = buzz
        self.buzz_delay = buzz_delay
        self.notches = notches
        self.notch_quality = notch_quality

    def __eq__(self, other):
        if not isinstance(other, ContinuousTareFilter):
            return False
        return (
                self.sps == other.sps and self.drift == other.drift and
                self.drift_delay == other.drift_delay and self.buzz ==
                other.buzz and self.buzz_delay == other.buzz_delay and
                self.notches == other.notches and self.notch_quality ==
                other.notch_quality)

    # create a filter design from the parameters
    def design_filter(self, error_func):
        return trigger_analog.DigitalFilter(self.sps, error_func, self.drift,
            self.drift_delay, self.buzz, self.buzz_delay, self.notches,
            self.notch_quality)


# Combine ContinuousTareFilter and SosFilter into an easy-to-use class
class ContinuousTareFilterHelper:
    def __init__(self, config, sensor, sos_filter):
        self._sensor = sensor
        self._sos_filter = sos_filter
        self._sps = self._sensor.get_samples_per_second()
        max_filter_frequency = math.floor(self._sps / 2.)
        # setup filter parameters
        self._drift_param = floatParamHelper(config,
            "drift_filter_cutoff_frequency", default=None, minval=0.1,
            maxval=20.0)
        self._drift_delay_param = intParamHelper(config, "drift_filter_delay",
            default=2, minval=1, maxval=2)
        self._buzz_param = floatParamHelper(config,
            "buzz_filter_cutoff_frequency", default=None,
            above=min(80.0, max_filter_frequency - 1.0),
            below=max_filter_frequency)
        self._buzz_delay_param = intParamHelper(config, "buzz_filter_delay",
            default=2, minval=1, maxval=2)
        self._notches_param = floatListParamHelper(config,
            "notch_filter_frequencies", default=[], above=0.,
            below=max_filter_frequency, max_len=2)
        self._notch_quality_param = floatParamHelper(config,
            "notch_filter_quality", default=2.0, minval=0.5, maxval=6.0)
        # filter design specified in the config file, used for defaults
        self._config_design = ContinuousTareFilter()  # empty filter
        self._config_design = self._build_filter()
        # filter design currently inside the MCU
        self._active_design = self._config_design
        design = self._active_design.design_filter(config.error)
        self._sos_filter.set_filter_design(design)

    def _build_filter(self, gcmd=None):
        drift = self._drift_param.get(gcmd)
        drift_delay = self._drift_delay_param.get(gcmd)
        buzz = self._buzz_param.get(gcmd)
        buzz_delay = self._buzz_delay_param.get(gcmd)
        # notches must be between drift and buzz:
        notches = self._notches_param.get(gcmd, above=drift, below=buzz)
        notch_quality = self._notch_quality_param.get(gcmd)
        return ContinuousTareFilter(self._sps, drift, drift_delay, buzz,
            buzz_delay, notches, notch_quality)

    def update_from_command(self, gcmd, cq=None):
        gcmd_filter = self._build_filter(gcmd)
        # if filters are identical, no change required
        if self._active_design == gcmd_filter:
            return
        # update MCU filter from GCode command.  MUON: design the filter the
        # command asked for, and remember it as the active one.  Upstream
        # designed _active_design again, so a command's filter parameters
        # never reached the MCU and the config's filter always ran.  A
        # command without them builds the config's design, so the next
        # plain tap goes back to it.
        error = gcmd.error if gcmd is not None else ValueError
        design = gcmd_filter.design_filter(error)
        self._sos_filter.set_filter_design(design)
        self._active_design = gcmd_filter


# MUON: tell sensors sharing the load cell's ADC that a tap starts or ends
def send_tap_event(printer, event, load_cell_inst):
    printer.send_event(event, load_cell_inst)


# check results from the collector for errors and raise an exception is found
def check_sensor_errors(results, printer):
    samples, errors = results
    if errors:
        raise printer.command_error("Load cell sensor reported errors while"
                                    " probing: %i errors, %i overflows" % (
                                        errors[0], errors[1]))
    return samples


class LoadCellProbeConfigHelper:
    SAFETY_MODEL_REFERENCE_TARE = "reference_tare"
    SAFETY_MODEL_PRELOADED_MAX = "preloaded_max"
    # Trigger bounds in counts (Opus review of #157). The M1's defaults are
    # 120000 (home) and 200000 (mesh); the noise peak of a 10 mm/s descent
    # is under 61000 and the host ceiling is 2.5x the trigger.
    # The bounds are counts at REFERENCE_GAIN and scale with the ADC gain
    # (_scale_bounds), so they bound the same force at any gain.
    HOME_TRIGGER_MIN = 60000
    HOME_TRIGGER_MAX = 300000
    MESH_TRIGGER_MIN = 100000
    MESH_TRIGGER_MAX = 400000
    MESH_SETTLE_MAX = 0.2
    # Raw counts for one force scale with the ADS1220's PGA gain. Every
    # count value saved in a printer's calibration.cfg before 2026-12-08 was
    # taken at gain 64, so a block with no calibration_gain line is read as
    # gain 64 and carried over to the configured gain (KAN-8573: B1 moved to
    # gain 16 so the cell no longer rails under a hard press).
    REFERENCE_GAIN = 64

    def __init__(self, config, load_cell_inst):
        self._printer = config.get_printer()
        self._load_cell = load_cell_inst
        self._sensor = load_cell_inst.get_sensor()
        self._config_name = config.get_name()
        get_gain = getattr(self._sensor, 'get_gain', None)
        self._gain = get_gain() if get_gain is not None else self.REFERENCE_GAIN
        self._calibration_gain = config.getint(
            'calibration_gain', self.REFERENCE_GAIN, minval=1, maxval=128)
        # calibration.cfg's counts -> this gain's counts
        self._calibration_scale = float(self._gain) / self._calibration_gain
        self._scale_bounds()
        # Collect 4 x 60hz power cycles of data to average across power noise
        self._tare_time_param = floatParamHelper(config, 'tare_time',
            default=4. / 60., minval=0.01, maxval=1.0)
        self._safety_model = config.getchoice('safety_model', {
            self.SAFETY_MODEL_REFERENCE_TARE:
                self.SAFETY_MODEL_REFERENCE_TARE,
            self.SAFETY_MODEL_PRELOADED_MAX:
                self.SAFETY_MODEL_PRELOADED_MAX,
        }, default=self.SAFETY_MODEL_REFERENCE_TARE)
        self._reference_max_load_counts = self._from_calibration(
            config.getint('reference_max_load_counts', default=None))
        self._max_load_safety_margin_counts_param = intParamHelper(config,
            'max_load_safety_margin_counts', default=0, minval=0,
            maxval=(1 << 30))
        self._max_load_safety_margin_percent_param = floatParamHelper(config,
            'max_load_safety_margin_percent', default=5.0, minval=0.,
            below=100.0)
        # triggering options
        self._trigger_force_param = intParamHelper(config, 'trigger_force',
            default=75, minval=10, maxval=250)
        # The fixed triggers are per printer: trigger_counts,
        # mesh_trigger_counts and mesh_settle live in the SAVE_CONFIG block
        # of the printer's calibration.cfg, where they can be tuned without
        # a change to core. Core cannot also declare them (configfile.py
        # refuses an overlay key that core sets), so core gives the
        # default_* values, which a printer whose block lacks them uses. An
        # update never rewrites calibration.cfg, so every printer built
        # before these options existed runs on the defaults.
        # Bounds (counts): a typo in calibration.cfg, a Fluidd edit or a
        # typed TRIGGER_COUNTS must not move the trigger, and with it the
        # 2.5x ceiling, toward the cell's raw maximum. 0 or empty is "not
        # set": the core default_* value, never trigger_percent.
        self._saved_trigger = config.getint('trigger_counts', 0, minval=0)
        self._saved_mesh = config.getint('mesh_trigger_counts', 0, minval=0)
        self._trigger_counts = self._counts_option(
            config, 'trigger_counts', 'default_trigger_counts',
            self.HOME_TRIGGER_MIN, self.HOME_TRIGGER_MAX)
        # Read by the M1's PRINT_START mesh (_BED_MESH_ENSURE) from the
        # status and passed as TRIGGER_COUNTS and SETTLE. 0: not set.
        self._mesh_trigger_counts = self._counts_option(
            config, 'mesh_trigger_counts', 'default_mesh_trigger_counts',
            self.MESH_TRIGGER_MIN, self.MESH_TRIGGER_MAX)
        self._mesh_settle = config.getfloat('mesh_settle',
            config.getfloat('default_mesh_settle', 0., minval=0.),
            minval=0.)
        if self._mesh_settle > self.MESH_SETTLE_MAX:
            raise config.error(
                "Option 'mesh_settle' in section '%s' is %.3f s, above the "
                "%.1f s limit. Fix it in calibration.cfg's SAVE_CONFIG "
                "block, or delete the line to use core's default_mesh_settle"
                % (config.get_name(), self._mesh_settle,
                   self.MESH_SETTLE_MAX))
        self._trigger_percent_param = floatParamHelper(config,
            'trigger_percent', default=None, above=0., maxval=100.0)
        # KAN-3370: the side of the tare the press moves toward is a fact
        # about the unit, never inferred from the tare.
        self._press_direction = config.getint('press_direction',
                                              default=None)
        if self._press_direction not in (None, -1, 1):
            raise config.error("press_direction must be -1 or 1")
        self._min_tare_headroom_percent = config.getfloat(
            'min_tare_headroom_percent', 20., minval=0., below=100.)
        self._force_safety_limit_param = intParamHelper(config,
            'force_safety_limit', minval=100, maxval=5000, default=2000)

    def get_tare_samples(self, gcmd=None):
        tare_time = self._tare_time_param.get(gcmd)
        sps = self._sensor.get_samples_per_second()
        return max(2, math.ceil(tare_time * sps))

    def get_safety_model(self):
        return self._safety_model

    def get_reference_max_load_counts(self):
        return self._reference_max_load_counts

    def set_reference_max_load_counts(self, max_counts):
        self._reference_max_load_counts = int(max_counts)
        cfg = self._printer.lookup_object('configfile')
        cfg.set(self._config_name, 'reference_max_load_counts',
                "%i" % (self._reference_max_load_counts,))
        if self._calibration_gain != self._gain:
            # The block now holds a count at this gain. Rewrite its other
            # counts at this gain too, then record the gain, so the next
            # start reads all of them unscaled.
            for name, value in (('trigger_counts', self._saved_trigger),
                                ('mesh_trigger_counts', self._saved_mesh)):
                if value:
                    cfg.set(self._config_name, name,
                            "%i" % (self._from_calibration(value),))
            cfg.set(self._config_name, 'calibration_gain',
                    "%i" % (self._gain,))
            self._calibration_gain = self._gain
            self._calibration_scale = 1.

    # Class defaults so a helper built without __init__ (tests) is safe
    _press_direction = None
    _min_tare_headroom_percent = 20.

    def get_min_tare_headroom_percent(self):
        return self._min_tare_headroom_percent

    # The direction (-1. or 1.) that pressing on the nozzle moves the raw
    # counts.  Only for safety_model=preloaded_max.  Configured, else the
    # sign of reference_max_load_counts: the anchor is the fully loaded
    # reading, so it lies on the press side of ADC zero.
    def get_press_direction(self):
        if self._press_direction is not None:
            return float(self._press_direction)
        ref_max = self._reference_max_load_counts
        if ref_max is None:
            raise self._printer.command_error(
                "Missing reference_max_load_counts. Run "
                "LOAD_CELL_CALIBRATE_MAX first.")
        if ref_max == 0:
            raise self._printer.command_error(
                "reference_max_load_counts is 0, so the press direction "
                "is unknown: set press_direction to -1 or 1")
        return 1. if ref_max > 0 else -1.

    # Counts between the tare and the anchor, positive while the tare is
    # on the unloaded side of the anchor.  Returns
    # (press_direction, headroom_counts, headroom_percent_of_anchor)
    def get_tare_headroom(self, tare_counts):
        direction = self.get_press_direction()
        ref_max = self._reference_max_load_counts
        headroom = int(direction * (ref_max - tare_counts))
        percent = 100. * headroom / max(1, abs(ref_max))
        return direction, headroom, percent

    # KAN-3370: refuse before any motion when the nozzle is already
    # loaded.  Independent of the trigger mode and of counts_per_gram.
    # 20% default: the smallest normal headroom seen is one unit's worst
    # tare of -1750000 against an anchor of -3010747, which leaves
    # 1260747 = 42% of the anchor; another unit's normal tares leave about
    # 113% (about 75% after its known tare shift); the incident was -7.8%.
    # 20% is half the smallest normal headroom, so normal tares keep a 2x
    # margin, and a nozzle preloaded to within a fifth of the calibrated
    # maximum is refused.  The percent margin below shrinks to nothing as
    # the tare nears the anchor, hence the floor relative to abs(anchor).
    def check_tare_headroom(self, tare_counts, gcmd=None):
        if self._safety_model != self.SAFETY_MODEL_PRELOADED_MAX:
            return
        direction, headroom, percent = self.get_tare_headroom(tare_counts)
        ref_max = self._reference_max_load_counts
        margin = self.get_max_load_safety_margin_counts(tare_counts, gcmd)
        floor = int(self._min_tare_headroom_percent / 100. * abs(ref_max))
        required = max(margin, floor)
        if headroom <= required:
            raise self._printer.command_error(
                "The nozzle is already under load: check nothing is "
                "touching it (tare %i, max-load reference %i, headroom "
                "%.1f%%, need %.1f%%)"
                % (tare_counts, ref_max, percent,
                   100. * required / max(1, abs(ref_max))))

    def get_max_load_safety_margin_counts(self, tare_counts, gcmd=None):
        # Keep explicit raw-count override for compatibility and direct control.
        margin_counts = self._max_load_safety_margin_counts_param.get(gcmd)
        if margin_counts > 0:
            return margin_counts
        # Default behavior uses a percentage of tare->reference_max span.
        margin_percent = self._max_load_safety_margin_percent_param.get(gcmd)
        if margin_percent is None or margin_percent <= 0.:
            return 0
        ref_max = self._reference_max_load_counts
        if ref_max is None:
            return 0
        span_counts = abs(int(ref_max - tare_counts))
        return int(span_counts * (margin_percent / 100.0))

    def get_trigger_force_grams(self, gcmd=None):
        return self._trigger_force_param.get(gcmd)

    def _scale_bounds(self):
        f = float(self._gain) / self.REFERENCE_GAIN
        if f == 1.:
            return
        for name in ('HOME_TRIGGER_MIN', 'HOME_TRIGGER_MAX',
                     'MESH_TRIGGER_MIN', 'MESH_TRIGGER_MAX'):
            setattr(self, name, int(round(getattr(type(self), name) * f)))

    def _from_calibration(self, counts):
        # A count saved in calibration.cfg at calibration_gain, at this gain
        if counts is None or self._calibration_scale == 1.:
            return counts
        return int(round(counts * self._calibration_scale))

    def get_gain(self):
        return self._gain

    def _counts_option(self, config, name, default_name, lo, hi):
        # The configured value, else core's default_*; 0 is "not set".
        # Out of range is a config error that names the file to fix.
        big = 1 << 30
        default = config.getint(default_name, 0, minval=0, maxval=big)
        if default and not lo <= default <= hi:
            raise config.error(
                "Option '%s' in section '%s' is %d counts, outside %d-%d "
                "counts. Fix it in core.cfg"
                % (default_name, config.get_name(), default, lo, hi))
        value = (self._from_calibration(
            config.getint(name, 0, minval=0, maxval=big)) or default)
        if value and not lo <= value <= hi:
            raise config.error(
                "Option '%s' in section '%s' is %d counts, outside %d-%d "
                "counts. Fix it in calibration.cfg's SAVE_CONFIG block "
                "(#*# %s), or delete the line to use core's %s"
                % (name, config.get_name(), value, lo, hi, name,
                   default_name))
        return value

    # FILAMENT_GRAB (filament_grab.py) arms the trigger with its own count
    # for the length of one grab; it never applies to a tap.
    _trigger_override = None

    def set_trigger_override(self, counts):
        self._trigger_override = counts

    def get_trigger_counts(self, gcmd=None):
        if self._trigger_override:
            return self._trigger_override
        if gcmd is not None:
            raw = gcmd.get('TRIGGER_COUNTS', None)
            if raw is not None and raw.strip() not in ('', '0'):
                try:
                    value = int(raw)
                except ValueError:
                    raise gcmd.error(
                        "Error on '%s': unable to parse TRIGGER_COUNTS=%s"
                        % (gcmd.get_commandline(), raw))
                # one typed parameter serves the home and the mesh taps
                lo = min(self.HOME_TRIGGER_MIN, self.MESH_TRIGGER_MIN)
                hi = max(self.HOME_TRIGGER_MAX, self.MESH_TRIGGER_MAX)
                if not lo <= value <= hi:
                    raise gcmd.error(
                        "TRIGGER_COUNTS=%d is refused: it must be %d-%d "
                        "counts (0 or empty: the configured value)"
                        % (value, lo, hi))
                return value
        # 0 (empty, 0 or absent): the configured value, which is core's
        # default_trigger_counts unless calibration.cfg overrides it
        return self._trigger_counts if self._trigger_counts > 0 else None

    # One trigger for every tap (bradawl, 2026-12-01).  A mesh tap that
    # fires on a different count from the home's lands at a different depth
    # below contact: 200000 read 8-10 um deeper than 120000, so the mesh was
    # biased against Z0 and against the z_offset calibration.  200000 was
    # there to ride out the ring of the 400 mm/s travel under a one-sample
    # MCU zero; the settle before the zero (tare_settle_time) and the
    # descent's own zero removed that, and 120000 meshed clean.  A
    # mesh_trigger_counts already saved in a printer's calibration.cfg is
    # still read (so the file stays valid) but not used.
    def get_mesh_trigger(self):
        return self._trigger_counts, self._mesh_settle

    def get_saved_mesh_trigger(self):
        return self._mesh_trigger_counts

    def get_trigger_percent(self, gcmd=None):
        trigger_percent = self._trigger_percent_param.get(gcmd)
        if trigger_percent is None:
            return None
        return float(trigger_percent)

    def get_safety_limit_grams(self, gcmd=None):
        return self._force_safety_limit_param.get(gcmd)

    def validate_probe_setup(self, gcmd=None):
        cmd_err = self._printer.command_error
        if self._safety_model == self.SAFETY_MODEL_REFERENCE_TARE:
            if self._load_cell.get_counts_per_gram() is None:
                raise cmd_err(
                    "Load cell probe requires counts_per_gram calibration "
                    "for safety_model=reference_tare")
            if self._load_cell.get_reference_tare_counts() is None:
                raise cmd_err(
                    "Load cell probe requires reference_tare_counts "
                    "for safety_model=reference_tare")
        elif self._safety_model == self.SAFETY_MODEL_PRELOADED_MAX:
            if self._reference_max_load_counts is None:
                raise cmd_err(
                    "Load cell probe requires reference_max_load_counts for "
                    "safety_model=preloaded_max. Set it in config or run "
                    "LOAD_CELL_CALIBRATE_MAX.")
        else:
            raise cmd_err("Unsupported load cell probe safety_model '%s'"
                          % (self._safety_model,))
        if (self.get_trigger_counts(gcmd) is None
                and self.get_trigger_percent(gcmd) is None
                and self._load_cell.get_counts_per_gram() is None):
            raise cmd_err(
                "Load cell probe requires counts_per_gram unless "
                "TRIGGER_COUNTS/TRIGGER_PERCENT "
                "(or trigger_counts/trigger_percent) is configured")

    def _get_safety_range_reference_tare(self, gcmd=None):
        counts_per_gram = self._load_cell.get_counts_per_gram()
        # calculate the safety band
        zero = self._load_cell.get_reference_tare_counts()
        safety_counts = int(counts_per_gram * self.get_safety_limit_grams(gcmd))
        safety_min = int(zero - safety_counts)
        safety_max = int(zero + safety_counts)
        return safety_min, safety_max

    def _get_safety_range_preloaded_max(self, tare_counts, gcmd=None):
        cmd_err = self._printer.command_error
        ref_max = self._reference_max_load_counts
        if ref_max is None:
            raise cmd_err(
                "Missing reference_max_load_counts. Run "
                "LOAD_CELL_CALIBRATE_MAX first.")
        self.check_tare_headroom(tare_counts, gcmd)
        margin = self.get_max_load_safety_margin_counts(tare_counts, gcmd)
        sensor_min, sensor_max = self._load_cell.get_sensor().get_range()
        if self.get_press_direction() > 0:
            # Pressing raises the counts: limit travel toward the anchor
            # and allow unrestricted drift on the other side.
            safety_min = sensor_min + 1
            safety_max = ref_max - margin
        else:
            safety_min = ref_max + margin
            safety_max = sensor_max - 1
        return int(safety_min), int(safety_max)

    def get_safety_range(self, tare_counts, gcmd=None):
        if self._safety_model == self.SAFETY_MODEL_REFERENCE_TARE:
            safety_min, safety_max = self._get_safety_range_reference_tare(gcmd)
        else:
            safety_min, safety_max = self._get_safety_range_preloaded_max(
                tare_counts, gcmd)
        # don't allow a safety range outside the sensor's real range
        sensor_min, sensor_max = self._load_cell.get_sensor().get_range()
        if safety_min <= sensor_min or safety_max >= sensor_max:
            cmd_err = self._printer.command_error
            if self._safety_model == self.SAFETY_MODEL_REFERENCE_TARE:
                raise cmd_err(
                    "Load cell force_safety_limit exceeds sensor range!")
            raise cmd_err("Load cell preloaded_max safety range exceeds "
                          "sensor range!")
        if safety_min >= safety_max:
            cmd_err = self._printer.command_error
            raise cmd_err("Load cell computed an invalid safety range")
        if tare_counts < safety_min or tare_counts > safety_max:
            cmd_err = self._printer.command_error
            raise cmd_err("Load cell tare is outside the computed safety range")
        return safety_min, safety_max

    def _get_max_delta_before_raw_range(self, tare_counts, safety_min, safety_max,
                                        trigger_type, direction=None):
        if trigger_type == "gt":
            # Directed trigger where positive values move toward safety limit.
            if direction is not None and direction < 0:
                return tare_counts - safety_min
            return safety_max - tare_counts
        # abs_ge triggers in either direction, so use the nearest limit.
        return min(tare_counts - safety_min, safety_max - tare_counts)

    def get_trigger_setup(self, tare_counts, safety_min, safety_max, gcmd=None):
        trigger_counts = self.get_trigger_counts(gcmd)
        if trigger_counts is not None:
            scale = 1.
            scale_frac_bits = 0
            trigger_type = "abs_ge"
            direction = None
            if self._safety_model == self.SAFETY_MODEL_PRELOADED_MAX:
                direction = self.get_press_direction()
                scale = direction
                trigger_type = "gt"
            max_delta = self._get_max_delta_before_raw_range(
                tare_counts, safety_min, safety_max, trigger_type, direction)
            if trigger_counts >= max_delta:
                cmd_err = self._printer.command_error
                raise cmd_err("trigger_counts (%i) is too large for the active "
                              "safety range (%i available counts)"
                              % (trigger_counts, max_delta))
            return {
                'scale': scale,
                'scale_frac_bits': scale_frac_bits,
                'trigger_type': trigger_type,
                'trigger_value': int(trigger_counts),
                'trigger_mode': 'counts',
                # for the Z load backstop: the armed delta in counts, and
                # the press direction when the trigger is directed
                'trigger_delta_counts': int(trigger_counts),
                'press_direction': direction,
            }
        trigger_percent = self.get_trigger_percent(gcmd)
        if trigger_percent is not None:
            if self._safety_model != self.SAFETY_MODEL_PRELOADED_MAX:
                cmd_err = self._printer.command_error
                raise cmd_err("trigger_percent is only supported with "
                              "safety_model=preloaded_max")
            ref_max = self._reference_max_load_counts
            direction = self.get_press_direction()
            span_counts = abs(int(ref_max - tare_counts))
            if span_counts <= 0:
                cmd_err = self._printer.command_error
                raise cmd_err("trigger_percent has zero span between "
                              "tare_counts and reference_max_load_counts")
            trigger_counts = max(
                1, int(round(span_counts * (trigger_percent / 100.0))))
            max_delta = self._get_max_delta_before_raw_range(
                tare_counts, safety_min, safety_max, "gt", direction)
            if trigger_counts >= max_delta:
                cmd_err = self._printer.command_error
                raise cmd_err("trigger_percent (%.3f%% -> %i counts) is too "
                              "large for the active safety range "
                              "(%i available counts)"
                              % (trigger_percent, trigger_counts, max_delta))
            return {
                'scale': direction,
                'scale_frac_bits': 0,
                'trigger_type': "gt",
                'trigger_value': int(trigger_counts),
                'trigger_mode': 'percent',
                'trigger_delta_counts': int(trigger_counts),
                'press_direction': direction,
            }
        # Fall back to grams-based trigger logic
        trigger_val = self.get_trigger_force_grams(gcmd)
        gpc = self.get_grams_per_count() * FRAC_GRAMS_CONV
        trigger_frac_grams = trigger_val * FRAC_GRAMS_CONV
        max_delta = self._get_max_delta_before_raw_range(
            tare_counts, safety_min, safety_max, "abs_ge")
        counts_per_gram = self._load_cell.get_counts_per_gram()
        trigger_delta_counts = int(trigger_val * counts_per_gram)
        if trigger_delta_counts >= max_delta:
            cmd_err = self._printer.command_error
            raise cmd_err("trigger_force (%ig) is too large for the active "
                          "safety range (%i available counts)"
                          % (trigger_val, max_delta))
        return {
            'scale': gpc,
            'scale_frac_bits': 14,
            'trigger_type': "abs_ge",
            'trigger_value': int(trigger_frac_grams),
            'trigger_mode': 'grams',
            # abs_ge fires in either direction, so there is no press side
            'trigger_delta_counts': abs(trigger_delta_counts),
            'press_direction': None,
        }

    # calculate 1/counts_per_gram
    def get_grams_per_count(self):
        counts_per_gram = self._load_cell.get_counts_per_gram()
        # The counts_per_gram could be so large that it becomes 0.0 when
        # sent to the mcu. This would mean the ADC range only measures
        # a few grams which seems very unlikely. Treat this as an error:
        if counts_per_gram >= (1<<29):
            raise OverflowError("counts_per_gram value is too large to filter")
        return 1. / counts_per_gram


# KAN-3370 guard D: host-side load backstop for Z probing moves.
#
# The M1's Z homing and probe descents are blind searches: if the MCU
# trigger never fires (a wrong tare, a wrong trigger direction) the move
# runs on and pushes the bed up.  This watches the load cell samples on the
# host for the length of the descent and ends the move through
# PrinterHoming.abort_active_move() on either of two signs, whatever the
# MCU thinks:
#   (a) WRONG WAY: the load moved away from the tare on the side opposite
#       the press by more than z_move_wrong_way_factor x the trigger delta
#       (the count delta the probe's own trigger is armed with).  Only for
#       a directed trigger ("gt"); an abs_ge trigger (grams mode, the
#       reference_tare model) already fires on either side, so there is no
#       wrong side to watch.
#   (b) CEILING: |load - tare| above the ceiling on either side.  In the
#       press direction it is a backstop behind the MCU trigger and the raw
#       range; in the other it covers a sensor that has gone the wrong way.
# Either needs z_move_abort_confirm_time (20 ms) of consecutive samples, so
# one noisy sample never aborts a home.  20 ms is longer than the half
# period of the cell's 48 Hz ring (contact_guard uses the same reasoning).
# "20 ms" is both a count (ceil(20 ms x sps) samples in a row) and a span:
# the watch also fires when the run of bad samples has lasted 20 ms by
# the samples' own timestamps, so a stream with holes in it (the
# muon_ads1220 drops the slots of a temperature read) or a rate below the
# nominal one confirms as soon as it would on a clean stream.
#
# ONE DESCENT, ONE TARE (2026-11-24, measured on otter).  Every probing
# move is a single move armed on the tare taken at rest just before it.
# The KAN-4364 legs (1 s legs, a fresh tare and check_leg between them)
# and the KAN-4682 fast legs, rest measurement and temperature cap are
# gone, with their z_move_leg_* / z_move_fast_* / z_move_drift_* options
# (still accepted, with a deprecation warning, and ignored).  They were
# built to ride out a load cell zero that moved 1.7-2.4M counts over a
# heat-up (sloe, KAN-3818).  Otter showed the same size of shift and it was
# mechanical, not the cell: foam under the hot end (Airtable #297) and
# then a silicone sock rubbing the toolhead block (#296) pressed on the hot
# end as they heated (the zero moved +2.4 to +2.9M from cold to 135 C).
# With nothing pressing on the hot end it moves -0.1 to +0.4M and drifts
# under 1000 counts/s during a 14 s descent, so one tare holds the whole
# way down.  The legs had costs of their own:
# every leg was a tare taken in the wake of the last move, and check_leg's
# "load on the nozzle between Z legs" stopped homes that were fine.
#
# SIZING with the M1's fixed trigger_counts 120000 (see core/M1/core.cfg):
#   ceiling 2.5 x 120000 = 300000, wrong way 1 x 120000.  A touch reaches
#   the trigger within 1-2 samples (about 1 ms at 1926 sps), so the MCU
#   trigger wins by a wide margin.  The wrong-way rule allows about 8000
#   counts/s of drift over the longest descent (164 mm at 10 mm/s).  A hot
#   end with something pressing on it (16000 counts/s on otter with the
#   unshaved sock) is stopped by it, which is what it should do.
# MCUTARE: the MCU zeroes itself on the first descent sample and the host
#   only has _approx_tare, which note_baseline() lets move by at most
#   MAX_BASELINE_DRIFT_COUNTS (100000) a tap.  That error is most of a
#   trigger delta, so rule (a) is OFF under MCUTARE; the ceiling stays on.
class ZLoadBackstop:
    REASON_WRONG_WAY = "the load cell moved the wrong way during the Z move"
    REASON_CEILING = ("the load on the nozzle exceeded the safety ceiling "
                      "during the Z move")
    REASON_FAILED = "the load watch failed during the Z move"
    MIN_CONSECUTIVE = 3
    _wrong_way_rate = 0.
    # Under MCUTARE, the reference is the mean of this many samples from the
    # start of the descent (about 2 ms at 1938 sps).
    REF_SAMPLES = 4
    # Options of the removed legs (KAN-4364/4682).  Accepted so a config
    # that still sets one loads, with a deprecation warning, and ignored.
    REMOVED_OPTIONS = (
        'z_move_drift_rate_counts', 'z_move_leg_time',
        'z_move_leg_rate_counts', 'z_move_drift_total_factor',
        'z_move_press_total_factor', 'z_move_fast_leg_max',
        'z_move_fast_leg_growth', 'z_move_fast_drift_factor',
        'z_move_fast_rate_safety', 'z_move_fast_noise_counts',
        'z_move_fast_rest_time', 'z_move_fast_temp_margin')

    def __init__(self, config, printer, load_cell):
        self._printer = printer
        self._load_cell = load_cell
        self._ceiling_factor = config.getfloat(
            'z_move_abort_ceiling_factor', 2.5, minval=0.)
        if 0. < self._ceiling_factor < 1.5:
            raise config.error("z_move_abort_ceiling_factor must be 0 (off)"
                               " or at least 1.5, so it stays above the "
                               "trigger")
        self._ceiling_counts_param = config.getint(
            'z_move_abort_ceiling_counts', 0, minval=0)
        self._wrong_way_factor = config.getfloat(
            'z_move_wrong_way_factor', 1., minval=0.)
        if 0. < self._wrong_way_factor < 0.5:
            raise config.error("z_move_wrong_way_factor must be 0 (off) or "
                               "at least 0.5")
        self._confirm_time = config.getfloat(
            'z_move_abort_confirm_time', 0.020, minval=0.002, maxval=0.2)
        # The wrong-way limit grows by this many counts for each second of
        # the descent.  A long descent sees the zero creep: a Z home from
        # the park height on bradawl (2026-12-01) descends ~150 mm in ~15 s
        # while the zero creeps 20-40k counts a second after the X/Y homing
        # moves, so a fixed 120000 stopped 4 of 5 homes, each then re-tared
        # and retried.  A fault on the hot end moves the cell in tens of
        # milliseconds, far faster than this.  0 keeps the fixed limit.
        self._wrong_way_rate = config.getfloat(
            'z_move_wrong_way_rate_counts', 0., minval=0.)
        # The wrong-way side is judged on the load through a 2nd order
        # high-pass at this cutoff (Hz), the same shape as the trigger's
        # drift stage (bradawl, 2026-12-02).  A slow creep of the zero, such
        # as a hot end heating from cold during the home (120-150k counts a
        # second with a rubbing sock), is filtered out, as the trigger
        # already filters it.  A sudden move the wrong way (a snag, a sensor
        # glitch, a press read backwards) passes the filter within a few
        # milliseconds and still stops the move.  The press side of the
        # ceiling stays on the raw load.  0 judges the raw load.
        self._wrong_way_filter_hz = config.getfloat(
            'z_move_wrong_way_filter_hz', 0., minval=0., maxval=20.)
        self._hp = None         # biquad coefficients for the descent
        self._hp_z1 = self._hp_z2 = 0.
        for option in self.REMOVED_OPTIONS:
            if hasattr(config, 'deprecate'):
                config.deprecate(option)
            config.get(option, None)
        self._armed = False
        self._ref_from_descent = False
        self._ref_acc = []
        self._registered = False    # our client is on the load cell
        self._start_time = 0.
        self._tare = 0
        self._direction = None
        self._ceiling = 0
        self._wrong = 0
        self._need = self.MIN_CONSECUTIVE
        self._over_run = 0
        self._wrong_run = 0
        self._over_t0 = None    # timestamp of the first sample of the run
        self._wrong_t0 = None
        self.last_fired = None
        self._armed_rules = 'none'      # of the last descent
        self._last_not_armed = None     # logging dedupe, see _note_arming
        self._last_armed_key = None

    def is_armed(self):
        return self._armed

    def get_limits(self):
        return self._ceiling, self._wrong

    # Start watching a descent.  Only samples stamped at or after
    # start_time (print_time, as the sample timestamps are) are judged.
    def arm(self, start_time, tare_counts, trigger_delta, press_direction,
            mcutare=False):
        self.disarm()
        self.last_fired = None
        sps = self._load_cell.get_sensor().get_samples_per_second()
        need = max(self.MIN_CONSECUTIVE,
                   int(math.ceil(self._confirm_time * sps)))
        ceiling = 0
        if self._ceiling_counts_param > 0:
            ceiling = self._ceiling_counts_param
        elif self._ceiling_factor > 0. and trigger_delta:
            ceiling = int(self._ceiling_factor * abs(trigger_delta))
        wrong = 0
        if (press_direction in (-1, 1) and trigger_delta
                and self._wrong_way_factor > 0. and not mcutare):
            wrong = int(self._wrong_way_factor * abs(trigger_delta))
        self._start_time = start_time
        self._tare = tare_counts
        # MCUTARE: the MCU zeroes on the first sample of the descent, and the
        # host's _approx_tare can be far from it (an XY move shifts the
        # bradawl zero by up to ~900k counts, more than the ceiling). Judge
        # against the descent's own first samples instead, the same zero the
        # MCU took.  None until REF_SAMPLES have arrived.
        self._ref_from_descent = bool(mcutare)
        self._ref_acc = []
        if mcutare:
            self._tare = None
        self._direction = press_direction
        self._ceiling = ceiling
        self._wrong = wrong
        self._hp = None
        self._hp_z1 = self._hp_z2 = 0.
        if self._wrong_way_filter_hz > 0. and press_direction in (-1, 1):
            self._hp = self.highpass_coeffs(self._wrong_way_filter_hz, sps)
        self._need = need
        self._over_run = self._wrong_run = 0
        self._over_t0 = self._wrong_t0 = None
        self._note_arming(ceiling, wrong, trigger_delta, press_direction,
                          mcutare)
        if not ceiling and not wrong:
            return
        self._armed = True
        if not self._registered:
            # One client for good: the load cell drops it (False) at the
            # first batch after the watch ends, and arm() adds it again.
            self._load_cell.add_client(self._on_batch)
            self._registered = True

    def disarm(self):
        self._armed = False

    # Say in klippy.log what the descent that just started is watched for.
    # Logging only: it never changes what arms.  "Not armed" is warned once
    # per distinct reason until a descent arms again; the "armed" note is
    # written only when the rule set or a limit differs from the previous
    # descent's, so a bed mesh does not repeat either line per point.
    def _note_arming(self, ceiling, wrong, trigger_delta, press_direction,
                     mcutare):
        rules = [n for n, v in (('ceiling', ceiling),
                                ('wrong_way', wrong)) if v]
        self._armed_rules = '+'.join(rules) or 'none'
        no_ceiling = []
        no_wrong = []
        if not ceiling:
            if self._ceiling_counts_param <= 0 and not self._ceiling_factor:
                no_ceiling.append("z_move_abort_ceiling_factor is 0 and "
                                  "z_move_abort_ceiling_counts is 0")
            elif not trigger_delta:
                no_ceiling.append("no trigger delta (%r)" % (trigger_delta,))
        if not wrong:
            if mcutare:
                no_wrong.append("MCUTARE (the host tare is approximate)")
            if not self._wrong_way_factor:
                no_wrong.append("z_move_wrong_way_factor is 0")
            if press_direction not in (-1, 1):
                no_wrong.append("no press direction (%r)"
                                % (press_direction,))
            if not trigger_delta and not no_ceiling:
                no_wrong.append("no trigger delta (%r)" % (trigger_delta,))
        if not rules:
            why = "no ceiling: %s; no wrong-way: %s" % (
                ", ".join(no_ceiling) or "unknown",
                ", ".join(no_wrong) or "unknown")
            self._last_armed_key = None
            if why != self._last_not_armed:
                self._last_not_armed = why
                logging.warning("load_cell_probe: the Z load backstop is NOT"
                                " armed for this descent (%s)", why)
            return
        self._last_not_armed = None
        # The rule set only: the limits follow every tare, so keying on
        # them would log each tap of a bed mesh.  The limits of the last
        # descent are in get_status.
        key = self._armed_rules
        if key == self._last_armed_key:
            return
        self._last_armed_key = key
        logging.info(
            "load_cell_probe: Z load backstop armed (%s): ceiling %s, wrong"
            " way %s", self._armed_rules,
            "%i counts" % ceiling if ceiling else "off (%s)" % (
                ", ".join(no_ceiling) or "unknown"),
            "%i counts" % wrong if wrong else "off (%s)" % (
                ", ".join(no_wrong) or "unknown"))

    def _on_batch(self, msg):
        # Runs in the sensor's batch timer: it never raises.  False drops
        # the client from the load cell.
        if not self._armed:
            self._registered = False
            return False
        try:
            for sample in msg['data']:
                if sample[0] < self._start_time:
                    continue
                if self._tare is None:
                    self._ref_acc.append(sample[2])
                    if len(self._ref_acc) < self.REF_SAMPLES:
                        continue
                    self._tare = int(round(sum(self._ref_acc)
                                           / float(len(self._ref_acc))))
                    continue
                reason = self._judge(sample[2], sample[0])
                if reason is not None:
                    self._fire(reason)
                    self._registered = False
                    return False
            return True
        except Exception:
            logging.exception("load_cell_probe: the Z load watch failed")
            self._fire(self.REASON_FAILED)
            self._registered = False
            return False

    def _confirmed(self, run, t0, t):
        if run >= self._need:
            return True
        return (t is not None and t0 is not None
                and run >= self.MIN_CONSECUTIVE
                and t - t0 >= self._confirm_time)

    # 2nd order Butterworth high-pass (bilinear transform) as (b0, b1,
    # b2, a1, a2).  Its output starts at 0 from the tare, like the trigger's
    # drift stage.
    @staticmethod
    def highpass_coeffs(cutoff_hz, sps):
        k = math.tan(math.pi * min(cutoff_hz, 0.45 * sps) / float(sps))
        q = math.sqrt(2.)
        norm = 1. / (1. + q * k + k * k)
        return (norm, -2. * norm, norm, 2. * (k * k - 1.) * norm,
                (1. - q * k + k * k) * norm)

    def _highpass(self, x):
        b0, b1, b2, a1, a2 = self._hp
        y = b0 * x + self._hp_z1
        self._hp_z1 = b1 * x - a1 * y + self._hp_z2
        self._hp_z2 = b2 * x - a2 * y
        return y

    def _judge(self, counts, t=None):
        dev = counts - self._tare
        # The wrong side is judged on the high-passed load (see __init__)
        wdev = self._highpass(dev) if self._hp is not None else dev
        # The creep allowance (z_move_wrong_way_rate_counts) for the time
        # since the descent started.  It widens only the wrong-way side, of
        # both rules: a press is judged against the fixed ceiling.
        creep = 0.
        if self._wrong_way_rate > 0. and t is not None:
            creep = self._wrong_way_rate * max(0., t - self._start_time)
        if self._direction in (-1, 1):
            # press side on the raw load, wrong side on the filtered one
            over = (dev * self._direction > self._ceiling
                    or -wdev * self._direction > self._ceiling + creep)
        else:
            over = abs(dev) > self._ceiling
        if self._ceiling and over:
            if not self._over_run:
                self._over_t0 = t
            self._over_run += 1
        else:
            self._over_run = 0
        if (self._wrong and self._direction in (-1, 1)
                and wdev * self._direction < -(self._wrong + creep)):
            if not self._wrong_run:
                self._wrong_t0 = t
            self._wrong_run += 1
        else:
            self._wrong_run = 0
        if self._confirmed(self._over_run, self._over_t0, t):
            return self.REASON_CEILING
        if self._confirmed(self._wrong_run, self._wrong_t0, t):
            return self.REASON_WRONG_WAY
        return None

    def _fire(self, reason):
        self._armed = False
        try:
            homing = self._printer.lookup_object('homing')
            done = homing.abort_active_move(reason)
        except Exception:
            logging.exception("load_cell_probe: could not abort the Z move")
            return
        if done:
            self.last_fired = reason
            logging.warning("load_cell_probe: Z move aborted: %s (tare %s,"
                            " ceiling %i, wrong way %i%s)", reason,
                            self._tare, self._ceiling, self._wrong,
                            ", reference from the descent"
                            if self._ref_from_descent else "")
        else:
            logging.info("load_cell_probe: Z load watch tripped (%s) but no"
                         " move could be aborted", reason)

    def get_status(self):
        # The *_counts are the limits of the descent in progress (0 until
        # one arms); the rest is what is configured, readable at any time,
        # so an install can be checked with no probe having run.
        return {'z_backstop_ceiling_counts': self._ceiling,
                'z_backstop_wrong_way_rate_counts': self._wrong_way_rate,
                'z_backstop_wrong_way_filter_hz': self._wrong_way_filter_hz,
                'z_backstop_wrong_way_counts': self._wrong,
                'z_backstop_fired': self.last_fired,
                'z_backstop_armed_rules': self._armed_rules,
                'z_backstop_ceiling_factor': self._ceiling_factor,
                'z_backstop_ceiling_counts_config':
                    self._ceiling_counts_param,
                'z_backstop_wrong_way_factor': self._wrong_way_factor,
                'z_backstop_confirm_time': self._confirm_time}


# Execute probing moves using the MCU_trigger_analog
class LoadCellProbingMove:
    def __init__(self, config, load_cell_inst, mcu_trigger_analog, param_helper,
            continuous_tare_filter_helper, config_helper):
        self._printer = config.get_printer()
        self._load_cell = load_cell_inst
        self._mcu_trigger_analog = mcu_trigger_analog
        self._param_helper = param_helper
        self._continuous_tare_filter_helper = continuous_tare_filter_helper
        self._config_helper = config_helper
        self._mcu = mcu_trigger_analog.get_mcu()
        self._z_min_position = probe.lookup_minimum_z(config)
        dispatch = mcu_trigger_analog.get_dispatch()
        probe.LookupZSteppers(config, dispatch.add_stepper)
        # internal state tracking
        self._tare_counts = 0
        # last known zero, used for the raw-range envelope under MCUTARE
        self._approx_tare = None
        # KAN-4770: MCUTARE reuses that zero only while it is this recent
        self._mcutare_max_zero_age = config.getfloat(
            'mcutare_max_zero_age', 5., minval=0.)
        # Settle before the zero after an XY move.  The cell's zero jumps
        # when the toolhead moves (friction hysteresis: up to ~900k counts
        # after a 120 mm move on bradawl, 2026-12-01, sign set by the move's
        # direction) and then creeps back over seconds: 20-130k at 100 ms,
        # 10-40k at 500 ms.  A zero taken on arrival therefore drifts during
        # the descent, toward a press after a -X/-Y move (an early, mid-air
        # trigger) or away from it after a +X/+Y move (a wrong-way abort).
        # Waiting tare_settle_time before the zero bounds that drift (39k
        # peak over a 0.6 s descent at 200 ms, against 156k at 50 ms).  It
        # applies only when the toolhead has moved more than
        # tare_settle_travel in X/Y since the last tap, so the samples of
        # one point pay nothing.  0 turns it off.
        self._tare_settle_time = config.getfloat(
            'tare_settle_time', 0., minval=0., maxval=1.)
        self._tare_settle_travel = config.getfloat(
            'tare_settle_travel', 1., minval=0.)
        self._last_tap_xy = None
        # A probe that trips before the Z move starts ("Probe triggered
        # prior to movement") is retried this many times, each after a lift
        # of early_trigger_lift and a fresh host tare, instead of failing
        # the home or the mesh.  0 keeps the stock behaviour.  The trip says
        # the zero was taken under a load that then changed: on the M1 a
        # mesh tap that takes its MCU zero while the toolhead still rings
        # from a 400 mm/s move (otter, 2026-11-24), or a part pressing on
        # the toolhead (bradawl, 2026-11-16).  Every retry is counted in
        # early_triggers.
        self._early_trigger_retries = config.getint(
            'early_trigger_retries', 0, minval=0, maxval=10)
        self._early_trigger_lift = config.getfloat(
            'early_trigger_lift', 0.5, minval=0., maxval=5.)
        self._early_triggers = 0
        # A probe stopped by the MCU's raw range ("Trigger analog error:
        # RAW_RANGE": the load went past the calibrated lift-off load) is
        # retried this many times, after a lift and a fresh host tare.  It
        # is an overload stop, not a fault: a crash, a probe too fast, or
        # now and then the lift-off sample of a touch on a soft preload
        # spring (otter).  A second one in a row is an error, not latched.
        self._raw_range_retries = config.getint(
            'raw_range_retries', 1, minval=0, maxval=3)
        self._raw_range_lift = config.getfloat(
            'raw_range_lift', 1.0, minval=0., maxval=5.)
        self._raw_range_trips = 0
        # LOAD CELL FAULT (load_cell_fault).  A zero taken at rest within
        # fault_rail_fraction of the ADC's full scale is a reading no
        # mechanical load can make: before the cell gets there the hot end
        # lifts off its preload seat.  It is a broken cell, bridge or cable
        # (bradawl's ADC stepped to its negative rail at 61 C, no motion,
        # 2026-11-30).  It latches: every probe is refused, m1_machine lists
        # load_cell_fault and the start gate refuses a print, until
        # LOAD_CELL_FAULT_RESET or a Klipper restart.  A cell that is still
        # broken latches again on its next zero.
        self._fault_rail_fraction = config.getfloat(
            'fault_rail_fraction', 0.98, minval=0.5, maxval=1.)
        self._fault_reason = None
        # The Z of every tap's trigger, numbered, newest last.
        # LOAD_CELL_HOME_Z reads its confirm's taps from here.
        self._tap_count = 0
        self._tap_zs = []
        # Z at which the last probe actually triggered, or None when no
        # probe has triggered yet in this session.
        self._last_trigger_z = None
        # Any re-anchoring of the Z frame (G28, SET_KINEMATIC_POSITION)
        # makes the recorded trigger Z meaningless.  homing_move's own
        # set_position after a tap fires this too, before probing_move
        # records the new value, so ordinary taps are unaffected.
        self._printer.register_event_handler("toolhead:set_position",
                                             self._handle_set_position)
        self._safety_min = 0
        self._safety_max = 0
        self._trigger_mode = 'grams'
        # KAN-3370 guard D
        self._z_watch = ZLoadBackstop(config, self._printer, load_cell_inst)

    # Class defaults so a move built without __init__ (tests) is inert
    _z_watch = None
    _early_trigger_retries = 0
    _early_trigger_lift = 0.5
    lift_ceiling = None
    _early_triggers = 0
    _approx_tare_t = None
    _mcutare_max_zero_age = 5.
    _tare_settle_time = 0.
    _tare_settle_travel = 1.
    _last_tap_xy = None
    _tare_time = None
    _trigger_delta = None
    _trigger_press_dir = None
    _raw_range_retries = 0
    _raw_range_lift = 1.0
    _raw_range_trips = 0
    _fault_rail_fraction = 0.98
    _fault_reason = None
    _tap_count = 0
    _tap_zs = ()

    # --- Load cell fault (see __init__) -------------------------------
    FAULT_CODE = 'load_cell_fault'

    def get_fault(self):
        return self._fault_reason

    def clear_fault(self):
        self._fault_reason = None

    def _check_fault(self):
        if self._fault_reason is not None:
            raise self._printer.command_error(
                "Load cell fault: %s. Probing is stopped until it is"
                " fixed. Contact Muon3D support (%s)."
                % (self._fault_reason, self.FAULT_CODE))

    # A zero at rest at the ADC's rail latches the fault (and raises).
    def _check_rail(self, tare_counts):
        try:
            lo, hi = self._load_cell.get_sensor().get_range()
        except Exception:
            return
        f = self._fault_rail_fraction
        if f * lo < tare_counts < f * hi:
            return
        self._fault_reason = (
            "the load cell reads %i counts at rest, at the limit of its"
            " range (%i to %i): the load cell or its cable may be damaged"
            % (tare_counts, lo, hi))
        logging.error("load_cell_probe: %s: %s", self.FAULT_CODE,
                      self._fault_reason)
        self._check_fault()

    def _note_tap(self, z):
        self._tap_count += 1
        zs = list(self._tap_zs)
        zs.append((self._tap_count, z))
        self._tap_zs = zs[-20:]

    # The trigger Z of every tap after tap number `after`, oldest first.
    def get_taps_since(self, after):
        return [z for n, z in self._tap_zs if n > after]

    def get_tap_count(self):
        return self._tap_count
    _collect_start_time = None

    def _start_collector(self):
        toolhead = self._printer.lookup_object('toolhead')
        # homing uses the toolhead last move time which gets special handling
        # to significantly buffer print_time if the move queue has drained
        _est = self._load_cell.sensor.get_mcu().estimated_print_time(
            self._printer.get_reactor().monotonic())
        # The collector only needs the print_time the descent will start at.
        # get_last_move_time() primes BUFFER_TIME_START (0.25 s) out and the
        # descent then inherits that; the drip lead is what the homing move
        # uses itself.  Never earlier than now, so a stale print_time cannot
        # widen the window back into the previous tap.
        _drip = getattr(toolhead, 'get_drip_start_time', None)
        if _drip is not None:
            print_time = max(_drip(), _est)
        else:
            print_time = toolhead.get_last_move_time()
        collector = self._load_cell.get_collector()
        collector.start_collecting(min_time=print_time)
        # where the descent that follows starts, in sample time
        self._collect_start_time = print_time
        return collector

    def _log_tare(self, tare_counts):
        helper = self._config_helper
        if helper.get_safety_model() != helper.SAFETY_MODEL_PRELOADED_MAX:
            return
        try:
            direction, headroom, percent = helper.get_tare_headroom(
                tare_counts)
        except Exception as e:
            logging.info("load_cell_probe: tare=%i headroom unknown: %s",
                         tare_counts, e)
            return
        logging.info("load_cell_probe: tare=%i anchor=%i headroom=%i "
                     "(%.1f%%) press_direction=%i", tare_counts,
                     helper.get_reference_max_load_counts(), headroom,
                     percent, int(direction))

    # pauses for the last move to complete and then
    # sets the endstop tare value and range
    def _pause_and_tare(self, gcmd):
        tare, self._tare_time = self._measure_tare(gcmd)
        self._apply_tare(tare, gcmd, self._tare_time)

    # KAN-4364: the measuring half of _pause_and_tare: (tare, the time of
    # its last sample)
    def _measure_tare(self, gcmd):
        collector = self._start_collector()
        num_samples = self._config_helper.get_tare_samples(gcmd)
        # use collect_min collected samples are not wasted
        results = collector.collect_min(num_samples)
        tare_samples = check_sensor_errors(results, self._printer)
        arr = np.array(tare_samples)
        tare_counts = int(round(np.average(arr[:, 2].astype(float))))
        return tare_counts, float(arr[-1, 0])

    # ... and the half that stores it and sends it to the MCU
    def _apply_tare(self, tare_counts, gcmd, tare_time=None):
        # KAN-3370: refuse a loaded nozzle before the bad zero is stored
        # anywhere (load cell, approximate tare) or sent to the MCU
        self._log_tare(tare_counts)
        # A zero at the ADC's rail is a broken cell, not a load: latch it
        self._check_rail(tare_counts)
        self._config_helper.check_tare_headroom(tare_counts, gcmd)
        # update sos_filter with any gcode parameter changes
        self._continuous_tare_filter_helper.update_from_command(gcmd)
        # update the load cell so it reflects the new tare value
        self._load_cell.tare(tare_counts)
        self._tare_counts = tare_counts
        self._approx_tare = tare_counts
        self._approx_tare_t = tare_time
        # update raw range
        safety_min, safety_max = self._config_helper.get_safety_range(
            tare_counts, gcmd)
        self._mcu_trigger_analog.set_raw_range(safety_min, safety_max)
        self._safety_min = safety_min
        self._safety_max = safety_max
        # choose trigger + scaling model
        trigger_setup = self._config_helper.get_trigger_setup(
            tare_counts, safety_min, safety_max, gcmd)
        # update internal tare value
        sos_filter = self._mcu_trigger_analog.get_sos_filter()
        sos_filter.set_offset_scale(
            int(-tare_counts), trigger_setup['scale'],
            trigger_setup['scale_frac_bits'])
        self._mcu_trigger_analog.set_trigger(
            trigger_setup['trigger_type'], trigger_setup['trigger_value'])
        self._trigger_mode = trigger_setup['trigger_mode']
        self._trigger_delta = trigger_setup.get('trigger_delta_counts')
        self._trigger_press_dir = trigger_setup.get('press_direction')
        logging.debug(
            "load_cell_probe: tare=%i raw_range=[%i,%i] trigger_mode=%s",
            tare_counts, safety_min, safety_max, self._trigger_mode)

    # Arm the trigger without collecting anything: the MCU takes its own
    # zero on the first sample of the descent (sos_filter.c auto_offset).
    # Nothing here waits on print_time, so the move queue does not drain
    # and the descent does not pay BUFFER_TIME_START.
    def _mcu_tare(self, gcmd):
        # The host tare this replaces was also the only pre-descent proof
        # that samples are still arriving.  A descent with a dead sample
        # stream has no trigger and no raw-range guard, so wait for one
        # sample newer than now before arming; the collector raises
        # "LoadCellSampleCollector timed out!" if none comes.
        _now = self._load_cell.sensor.get_mcu().estimated_print_time(
            self._printer.get_reactor().monotonic())
        _fresh = self._load_cell.get_collector()
        _fresh.start_collecting(min_time=_now)
        check_sensor_errors(_fresh.collect_min(1), self._printer)
        tare_counts = self._approx_tare
        # KAN-3370: note_baseline moves _approx_tare without a check, so
        # refuse a loaded nozzle before the load cell takes the zero
        self._config_helper.check_tare_headroom(tare_counts, gcmd)
        self._continuous_tare_filter_helper.update_from_command(gcmd)
        self._load_cell.tare(tare_counts)
        self._tare_counts = tare_counts
        # The raw-range guard is computed from the approximate zero but is
        # checked on the MCU against the RAW sample, before the filter, so
        # it still bounds force no matter what zero the MCU picks.
        self._log_tare(tare_counts)
        safety_min, safety_max = self._config_helper.get_safety_range(
            tare_counts, gcmd)
        self._mcu_trigger_analog.set_raw_range(safety_min, safety_max)
        self._safety_min = safety_min
        self._safety_max = safety_max
        trigger_setup = self._config_helper.get_trigger_setup(
            tare_counts, safety_min, safety_max, gcmd)
        sos_filter = self._mcu_trigger_analog.get_sos_filter()
        # offset=0 is a placeholder the MCU overwrites from its own first
        # sample. auto_offset also makes reset_filter() re-send this every
        # time, which it must: the flag is consumed after one sample.
        sos_filter.set_offset_scale(
            0, trigger_setup['scale'], trigger_setup['scale_frac_bits'],
            auto_offset=True)
        self._mcu_trigger_analog.set_trigger(
            trigger_setup['trigger_type'], trigger_setup['trigger_value'])
        self._trigger_mode = trigger_setup['trigger_mode']
        self._trigger_delta = trigger_setup.get('trigger_delta_counts')
        self._trigger_press_dir = trigger_setup.get('press_direction')

    # Counts at the config helper's REFERENCE_GAIN (64); scaled by the gain
    MAX_BASELINE_DRIFT_COUNTS = 100000
    # see note_baseline (it was z_move_leg_rate_counts, KAN-4364)
    BASELINE_DRIFT_RATE_COUNTS = 50000

    # The MCU's auto_offset zero is RELATIVE: it becomes whatever the load
    # is when the descent arms.  Taking it while the nozzle is touching
    # absorbs the contact force into "zero".  Require this much clearance
    # above the last trigger before trusting it; below that, use the stock
    # host tare, whose zero is absolute and therefore safe in contact.
    MIN_TARE_CLEARANCE_MM = 0.2

    # Refresh the approximate zero from the pre-contact part of the tap
    # that just ran. Those samples are already collected and analysed, so
    # this costs nothing, and it tracks drift across a mesh.
    def note_baseline(self, samples):
        head = samples[:64]
        if len(head) < 8:
            return
        counts = sorted(float(s[2]) for s in head)
        candidate = int(round(counts[len(counts) // 2]))
        prev = self._approx_tare
        # An MCUTARE descent whose load watch took its reference from the
        # descent's own first samples has already measured the zero the MCU
        # used, before any contact (MCUTARE needs MIN_TARE_CLEARANCE_MM of
        # clearance).  Take that, without the plausibility bound: after an
        # X/Y move the real zero can be 900k from the last one (bradawl,
        # 2026-12-01), and rejecting it left a stale zero that aged out.
        watch = getattr(self, '_z_watch', None)
        if (watch is not None and getattr(watch, '_ref_from_descent', False)
                and watch._tare is not None):
            self._approx_tare = int(watch._tare)
            self._approx_tare_t = float(head[-1][0])
            return
        # The bound grows by BASELINE_DRIFT_RATE_COUNTS a second since the
        # last accepted baseline, so a mesh whose drift once outran it is
        # not stuck on a stale zero for good.
        now = float(head[-1][0])
        # Both constants are counts at REFERENCE_GAIN
        helper = getattr(self, '_config_helper', None)
        gf = (float(helper.get_gain()) / helper.REFERENCE_GAIN
              if hasattr(helper, 'get_gain') else 1.)
        bound = self.MAX_BASELINE_DRIFT_COUNTS * gf
        if self._approx_tare_t is not None and now > self._approx_tare_t:
            bound = max(bound, self.BASELINE_DRIFT_RATE_COUNTS * gf
                        * (now - self._approx_tare_t))
        # A tap that triggered almost immediately would put contact
        # samples in this window. A zero dragged toward the contact load
        # shrinks |ref_max - tare| and so shrinks the trigger threshold.
        # That fails toward triggering EARLY rather than into the plate,
        # but it is still wrong. Refuse an implausible jump and keep the
        # previous zero: it is still good, because the envelope and the
        # threshold are insensitive to it at this scale. Real thermal
        # drift across a mesh is orders of magnitude under this bound.
        if (prev is not None
                and abs(candidate - prev)
                > bound):
            logging.warning('load_cell_probe: rejected implausible'
                            ' baseline %i (previous %i), keeping previous',
                            candidate, prev)
            return
        self._approx_tare = candidate
        self._approx_tare_t = now

    def _handle_set_position(self):
        self._last_trigger_z = None

    def _nozzle_is_clear(self):
        # True only when the toolhead is known to be clear of the plate.
        # Unknown counts as not clear: the caller then takes the stock host
        # tare, which is slower but valid in contact.
        if self._last_trigger_z is None:
            return False
        try:
            z = self._printer.lookup_object('toolhead').get_position()[2]
        except Exception:
            return False
        if z < self._last_trigger_z + self.MIN_TARE_CLEARANCE_MM:
            logging.info('load_cell_probe: z=%.3f is within %.3f mm of the'
                         ' last trigger at %.3f; using the host tare so the'
                         ' zero is not taken under load',
                         z, self.MIN_TARE_CLEARANCE_MM, self._last_trigger_z)
            return False
        return True

    # KAN-4770: MCUTARE has the host reuse _approx_tare, the zero the last
    # tap left, as the zero the watch (guard D) arms on.  A hot cell drifts
    # far past the ceiling in the time between two meshes, so an old zero
    # must not be reused: the caller then takes a host tare, which also
    # refreshes it.  _approx_tare_t is a sample time (print_time), the same
    # clock as estimated_print_time(monotonic()).  0 turns the check off.
    def _host_zero_is_fresh(self):
        limit = self._mcutare_max_zero_age
        if limit <= 0.:
            return True
        if self._approx_tare_t is None:
            return False
        now = self._load_cell.sensor.get_mcu().estimated_print_time(
            self._printer.get_reactor().monotonic())
        age = now - self._approx_tare_t
        if age > limit:
            logging.info("load_cell_probe: MCUTARE asked for but the host "
                         "zero is %.1f s old (limit %.1f s); taking a host "
                         "tare for this tap", age, limit)
            return False
        return True

    EARLY_TRIGGER_MSG = "Probe triggered prior to movement"
    RAW_RANGE_MSG = "RAW_RANGE"
    OVERLOAD_CODE = 'load_cell_overload'

    # Probe towards z_min until the trigger_analog on the MCU triggers.
    # One move, armed on the tare taken at rest just before it (see
    # ZLoadBackstop for why there are no legs).  A trip before the move
    # starts is retried (early_trigger_retries), and so is a raw range
    # stop (raw_range_retries), each retry with a host tare.
    def probing_move(self, gcmd):
        early = raw = 0
        while True:
            try:
                return self._probing_move_once(gcmd,
                                               host_tare=early + raw > 0)
            except Exception as e:
                # homing.probing_move raises it as a command_error; the
                # message is what identifies it.
                text = str(e)
                is_early = (self.EARLY_TRIGGER_MSG in text
                            and early < self._early_trigger_retries)
                is_raw = self.RAW_RANGE_MSG in text
                if not (is_early or is_raw) or self._printer.is_shutdown():
                    raise
                gcode = self._printer.lookup_object('gcode')
                if is_early:
                    early += 1
                    self._early_triggers += 1
                    msg = ("load_cell_probe: probe triggered before moving;"
                           " lifting %.2f mm, re-taring and trying again"
                           " (retry %d of %d)"
                           % (self._early_trigger_lift, early,
                              self._early_trigger_retries))
                    logging.warning(msg)
                    gcode.respond_info(msg)
                    self._lift_for_retry()
                    continue
                self._raw_range_trips += 1
                if raw >= self._raw_range_retries:
                    raise self._printer.command_error(
                        "The load on the nozzle went past the load cell's"
                        " safe range %d time%s in a row (%s). Check that"
                        " nothing presses on the nozzle, then home again."
                        " If it keeps happening the load cell may be"
                        " damaged: contact Muon3D support. [%s]"
                        % (raw + 1, "" if raw == 0 else "s",
                           self.OVERLOAD_CODE, text))
                raw += 1
                msg = ("load_cell_probe: the load went past the load cell's"
                       " safe range (an overload stop); lifting %.2f mm,"
                       " re-taring and trying again (retry %d of %d)"
                       % (self._raw_range_lift, raw,
                          self._raw_range_retries))
                logging.warning(msg)
                gcode.respond_info(msg)
                self._lift_for_retry(self._raw_range_lift)

    # Up and clear before the retry's tare, so the new zero is not taken
    # with the nozzle on the plate.  Never above the axis maximum: the Z
    # home starts soft-homed at the top.  Nor above lift_ceiling, where
    # LOAD_CELL_HOME_Z's attempt began, in a frame it declared lower.
    def set_lift_ceiling(self, z):
        self.lift_ceiling = z

    def _lift_for_retry(self, lift=None):
        toolhead = self._printer.lookup_object('toolhead')
        if lift is None:
            lift = self._early_trigger_lift
        if lift > 0.:
            pos = toolhead.get_position()
            eventtime = self._printer.get_reactor().monotonic()
            z_max = toolhead.get_status(eventtime)['axis_maximum'][2]
            if self.lift_ceiling is not None:
                z_max = min(z_max, self.lift_ceiling)
            z = min(pos[2] + lift, z_max)
            if z > pos[2]:
                speed = self._param_helper.get_probe_params()['lift_speed']
                toolhead.manual_move([None, None, z], speed)
        toolhead.wait_moves()

    # Seconds to wait before this tap's zero: tare_settle_time when the
    # toolhead has travelled in X/Y since the last tap, and never less than
    # a SETTLE=<seconds> the command asks for.  TRAVEL_SETTLE=<seconds>
    # replaces tare_settle_time for this command (bench comparisons).
    def _settle_before_zero(self, gcmd):
        settle = 0. if gcmd is None else gcmd.get_float('SETTLE', 0.)
        travel_settle = self._tare_settle_time
        if gcmd is not None:
            travel_settle = gcmd.get_float('TRAVEL_SETTLE', travel_settle,
                                           minval=0., maxval=1.)
        toolhead = self._printer.lookup_object('toolhead')
        pos = toolhead.get_position()
        if travel_settle > 0.:
            last = self._last_tap_xy
            travelled = (last is None
                         or math.hypot(pos[0] - last[0], pos[1] - last[1])
                         > self._tare_settle_travel)
            if travelled:
                settle = max(settle, travel_settle)
        self._last_tap_xy = (pos[0], pos[1])
        return settle

    def _dwell(self, delay):
        # Queue time, not a host block.  drip_dwell does not re-prime the
        # 0.25 s BUFFER_TIME_START a drained queue would otherwise pay.
        toolhead = self._printer.lookup_object('toolhead')
        getattr(toolhead, 'drip_dwell', toolhead.dwell)(delay)

    def _probing_move_once(self, gcmd, host_tare=False):
        self._check_fault()
        self._config_helper.validate_probe_setup(gcmd)
        _settle = self._settle_before_zero(gcmd)
        # tare the sensor just before probing
        _mcutare = 0 if gcmd is None else gcmd.get_int('MCUTARE', 0)
        _used_mcutare = False
        if _mcutare and not host_tare and self._approx_tare is not None \
                and self._nozzle_is_clear() and self._host_zero_is_fresh():
            self._mcu_tare(gcmd)
            _used_mcutare = True
        else:
            # The host zero is measured from the samples after the settle,
            # so the settle goes before it, and nothing waits between the
            # zero and the descent for the cell to drift in.
            if _settle > 0.:
                self._dwell(_settle)
                _settle = 0.
            self._tare_time = None
            self._pause_and_tare(gcmd)
        # get params for the homing move
        toolhead = self._printer.lookup_object('toolhead')
        # MCUTARE: queued quiet time before the descent, to bound how much
        # of the travel ring and creep the MCU can bake into its zero (it
        # zeroes on the first sample of the descent).  This is queue time,
        # not a host block: it does not drain the move queue and so does
        # not cost a re-prime.
        if _settle > 0.:
            self._dwell(_settle)
        pos = toolhead.get_position()
        z_min = self._z_min_position
        speed = self._param_helper.get_probe_params(gcmd)['probe_speed']
        phoming = self._printer.lookup_object('homing')
        # [homing] max_search_distance_z bounds the descent (0 on the M1)
        cap = getattr(phoming, 'max_search_distance_z', 0.) or 0.
        capped = cap > 0. and pos[2] - z_min > cap
        if capped:
            z_min = pos[2] - cap
        pos[2] = z_min
        watch = self._z_watch
        # start collector after tare samples are consumed
        collector = self._start_collector()
        # KAN-3370 guard D: watch the load for the length of the descent
        if watch is not None:
            watch.arm(self._collect_start_time, self._tare_counts,
                      self._trigger_delta, self._trigger_press_dir,
                      mcutare=_used_mcutare)
        cmd_err = self._printer.command_error
        try:
            epos = phoming.probing_move(self._mcu_trigger_analog, pos, speed)
        except Exception as e:
            # KAN-463: the collector has no end time and no sample limit,
            # so a failed move must stop it here or it collects for the
            # life of klippy.
            collector.stop_collecting()
            if (capped and isinstance(e, cmd_err)
                    and "No trigger on" in str(e)):
                in_homing = getattr(phoming, '_in_homing', None)
                raise cmd_err(
                    "%s stopped: no contact within %g mm. Check the bed"
                    " is fitted and nothing is wrong with the nozzle"
                    % ("Z homing" if in_homing is not None
                       and in_homing() else "Z probing", cap))
            raise
        finally:
            # never left armed, whatever way the move ended
            if watch is not None:
                watch.disarm()
        # Where this tap actually stopped.  _nozzle_is_clear() needs it to
        # decide whether the next descent may take a relative MCU zero.
        self._last_trigger_z = epos[2]
        self._note_tap(epos[2])
        return epos, collector

    # Wait for the MCU to trigger with no movement
    def probing_test(self, gcmd, timeout):
        self._config_helper.validate_probe_setup(gcmd)
        send_tap_event(self._printer, "load_cell_probe:tap_begin",
                       self._load_cell)
        try:
            self._pause_and_tare(gcmd)
            toolhead = self._printer.lookup_object('toolhead')
            print_time = toolhead.get_last_move_time()
            self._mcu_trigger_analog.home_start(print_time, 0., 0, 0.)
            return self._mcu_trigger_analog.home_wait(print_time + timeout)
        finally:
            send_tap_event(self._printer, "load_cell_probe:tap_end",
                           self._load_cell)

    def get_last_trigger_time(self):
        return self._mcu_trigger_analog.get_last_trigger_time()

    def get_load_cell(self):
        return self._load_cell

    # FILAMENT_GRAB (filament_grab.py, Harry, bradawl 2026-12-02).  The
    # extruder rams the filament into the end of its path and the toolhead
    # reads that as a press, like a tap: -1.1M to -1.5M counts on bradawl
    # against +-0.22M for everything else in the grab.  So the tap's own MCU
    # trigger stops the extruder.  This zeroes the cell and arms the trigger
    # at trigger_counts for one move that is not a Z descent; the caller
    # points the trigger at the extruder stepper (grab_steppers) and runs
    # the move.  It returns the zero.
    def arm_for_grab(self, trigger_counts):
        self._check_fault()
        tare, tare_time = self._measure_tare(None)
        self._config_helper.set_trigger_override(int(trigger_counts))
        try:
            self._apply_tare(tare, None, tare_time)
        finally:
            self._config_helper.set_trigger_override(None)
        return tare

    # After a grab the last zero is the one taken before the ram, under a
    # different load from the next tap's.  MCUTARE must not reuse it.
    def forget_zero(self):
        self._approx_tare = None

    def get_mcu_trigger_analog(self):
        return self._mcu_trigger_analog

    def get_press_direction(self):
        return self._config_helper.get_press_direction()

    def get_status(self, eventtime):
        trig_time = self._mcu_trigger_analog.get_last_trigger_time()
        status = {
            'tare_counts': self._tare_counts,
            'raw_safety_min': self._safety_min,
            'raw_safety_max': self._safety_max,
            'trigger_mode': self._trigger_mode,
            'last_trigger_time': trig_time,
            'early_triggers': self._early_triggers,
            'raw_range_trips': self._raw_range_trips,
            'load_cell_fault': self._fault_reason is not None,
            'load_cell_fault_reason': self._fault_reason or '',
            'tap_count': self._tap_count,
        }
        if self._z_watch is not None:
            status.update(self._z_watch.get_status())
        return status


# Perform a single complete tap
class TappingMove:
    def __init__(self, config, load_cell_probing_move, config_helper):
        self._printer = config.get_printer()
        self._load_cell_probing_move = load_cell_probing_move
        self._config_helper = config_helper
        # track results of the last tap
        self._last_result = None
        self._is_last_result_valid = False
        # webhooks support
        self._clients = load_cell.ApiClientHelper(config.get_printer())
        name = config.get_name()
        header = {"header": ["probe_tap_event"]}
        self._clients.add_mux_endpoint("load_cell_probe/dump_taps",
            "load_cell_probe", name, header)

    # perform a probing move and a pullback move
    def run_tap(self, gcmd):
        load_cell_inst = self._load_cell_probing_move.get_load_cell()
        # MUON: the window from the tare to the end of the tap's samples.
        # A sensor that shares its ADC (muon_ads1220) keeps the probe's
        # samples unbroken and the heater quiet for it.
        send_tap_event(self._printer, "load_cell_probe:tap_begin",
                       load_cell_inst)
        try:
            # do the descending move
            epos, collector = self._load_cell_probing_move.probing_move(gcmd)
            try:
                results = self._collect_tap(gcmd, collector)
            except Exception:
                # KAN-463: same leak as a failed descent.  collect_until
                # stops the collector itself when it times out; nothing
                # before it did.
                collector.stop_collecting()
                raise
        finally:
            send_tap_event(self._printer, "load_cell_probe:tap_end",
                           load_cell_inst)
        samples = check_sensor_errors(results, self._printer)
        self._load_cell_probing_move.note_baseline(samples)
        # Analyze the tap data
        ppa = TapAnalysis(samples)
        # broadcast tap event data:
        self._clients.send({'tap': ppa.to_dict()})
        self._is_last_result_valid = True
        self._last_result = epos[2]
        return epos, self._is_last_result_valid

    def _collect_tap(self, gcmd, collector):
        # collect samples from the tap
        toolhead = self._printer.lookup_object('toolhead')
        toolhead.flush_step_generation()
        # TAIL=<seconds>: bound the post-trigger collection by the tap
        # itself rather than by a re-primed print_time.  The window can only
        # ever SHORTEN relative to stock (stock's bound is est + 0.25), never
        # extend.  With TAIL the stock get_last_move_time() is not called at
        # all: its side effect is to prime print_time 0.25 s out, which the
        # retract queued next would inherit, holding the nozzle on the plate.
        # Tradeoff: check_sensor_errors then inspects a shorter
        # span, so a sensor error delivered after trig+TAIL is no longer
        # seen.  The descent, trigger, tare and raw-range guard are all
        # untouched -- this runs entirely after the probe has stopped.
        _tail = None if gcmd is None else gcmd.get_float('TAIL', None,
                                                          minval=0.)
        _trig = None
        if _tail is not None:
            _trig = self._load_cell_probing_move.get_last_trigger_time()
        if _tail is not None and _trig:
            _mcu = self._load_cell_probing_move._load_cell.sensor.get_mcu()
            _est = _mcu.estimated_print_time(
                self._printer.get_reactor().monotonic())
            move_end = min(_trig + _tail, _est + 0.25)
        else:
            move_end = toolhead.get_last_move_time()
        return collector.collect_until(move_end)

    def get_status(self, eventtime):
        return {
            'last_z_result': self._last_result,
            'is_last_tap_valid': self._is_last_result_valid
        }


# ProbeSession that implements Tap logic
class TapSession:
    def __init__(self, config, tapping_move,
                 probe_offsets, probe_params_helper):
        self._printer = config.get_printer()
        self._tapping_move = tapping_move
        self._probe_offsets = probe_offsets
        self._probe_params_helper = probe_params_helper
        # Session state
        self._results = []

    def start_probe_session(self, gcmd):
        return self

    def end_probe_session(self):
        self._results = []

    # probe until a single good sample is returned or retries are exhausted
    def run_probe(self, gcmd):
        epos, is_good = self._tapping_move.run_tap(gcmd)
        res = self._probe_offsets.create_probe_result(epos)
        self._results.append(res)

    def pull_probed_results(self):
        res = self._results
        self._results = []
        return res


class LoadCellProbeCommands:
    def __init__(self, config, load_cell_inst, load_cell_probing_move,
                 config_helper):
        self._printer = config.get_printer()
        self._load_cell = load_cell_inst
        self._load_cell_probing_move = load_cell_probing_move
        self._config_helper = config_helper
        self._register_commands()

    def _register_commands(self):
        # Register commands
        gcode = self._printer.lookup_object('gcode')
        gcode.register_command("LOAD_CELL_TEST_TAP",
            self.cmd_LOAD_CELL_TEST_TAP, desc=self.cmd_LOAD_CELL_TEST_TAP_help)
        gcode.register_command("LOAD_CELL_CALIBRATE_MAX",
            self.cmd_LOAD_CELL_CALIBRATE_MAX,
            desc=self.cmd_LOAD_CELL_CALIBRATE_MAX_help)
        gcode.register_command("LOAD_CELL_FAULT_RESET",
            self.cmd_LOAD_CELL_FAULT_RESET,
            desc=self.cmd_LOAD_CELL_FAULT_RESET_help)

    cmd_LOAD_CELL_FAULT_RESET_help = (
        "Clear a latched load cell fault (it latches again on the next zero"
        " if the cell still reads at its limit)")

    def cmd_LOAD_CELL_FAULT_RESET(self, gcmd):
        move = self._load_cell_probing_move
        reason = move.get_fault()
        move.clear_fault()
        if reason is None:
            gcmd.respond_info("No load cell fault is latched")
        else:
            logging.info("load_cell_probe: fault cleared by"
                         " LOAD_CELL_FAULT_RESET (was: %s)", reason)
            gcmd.respond_info("Load cell fault cleared (was: %s)" % (reason,))

    cmd_LOAD_CELL_TEST_TAP_help = "Tap the load cell probe to verify operation"

    def cmd_LOAD_CELL_TEST_TAP(self, gcmd):
        taps = gcmd.get_int("TAPS", 3, minval=1, maxval=10)
        timeout = gcmd.get_float("TIMEOUT", 30., minval=1., maxval=120.)
        gcmd.respond_info("Tap the load cell %s times:" % (taps,))
        reactor = self._printer.get_reactor()
        for i in range(0, taps):
            result = self._load_cell_probing_move.probing_test(gcmd, timeout)
            if result == 0.:
                # notify of error, likely due to timeout
                raise gcmd.error("Test timeout out")
            gcmd.respond_info("Tap Detected!")
            # give the user some time for their finger to move away
            reactor.pause(reactor.monotonic() + 0.2)
        gcmd.respond_info("Test complete, %s taps detected" % (taps,))

    cmd_LOAD_CELL_CALIBRATE_MAX_help = (
        "Capture and save the current stable max-load raw ADC value")

    def cmd_LOAD_CELL_CALIBRATE_MAX(self, gcmd):
        default_samples = self._load_cell.get_sensor().get_samples_per_second()
        num_samples = gcmd.get_int("SAMPLES", default_samples, minval=2)
        gcmd.respond_info("Collecting %i samples for max-load calibration..."
                          % (num_samples,))
        max_counts = int(round(self._load_cell.avg_counts(num_samples)))
        self._config_helper.set_reference_max_load_counts(max_counts)
        max_pct = self._load_cell.counts_to_percent(max_counts)
        gcmd.respond_info(
            "reference_max_load_counts: %i (%.2f%%)\n"
            "The SAVE_CONFIG command will update the printer config file\n"
            "with the above and restart the printer."
            % (max_counts, max_pct))


class LoadCellPrinterProbe:
    def __init__(self, config):
        cfg_error = config.error
        try:
            global np
            import numpy as np
        except:
            raise cfg_error("[load_cell_probe] requires the NumPy module")
        self._printer = config.get_printer()
        # Sensor types supported by load_cell_probe
        sensors = {}
        sensors.update(hx71x.HX71X_SENSOR_TYPES)
        sensors.update(ads1220.ADS1220_SENSOR_TYPE)
        sensors.update(muon_ads1220.MUON_ADS1220_SENSOR_TYPE)
        sensor_class = config.getchoice('sensor_type', sensors)
        sensor = sensor_class(config)
        self._load_cell = load_cell.LoadCell(config, sensor)
        # Read all user configuration and build modules
        config_helper = LoadCellProbeConfigHelper(config, self._load_cell)
        self._config_helper = config_helper
        self._mcu = self._load_cell.get_sensor().get_mcu()
        self._mcu_trigger_analog = trigger_analog.MCU_trigger_analog(sensor)
        cmd_queue = self._mcu_trigger_analog.get_dispatch().get_command_queue()
        sos_filter = trigger_analog.MCU_SosFilter(self._mcu, cmd_queue, 4)
        self._mcu_trigger_analog.setup_sos_filter(sos_filter)
        continuous_tare_filter_helper = ContinuousTareFilterHelper(
            config, sensor, sos_filter)
        # Probe Interface
        self._param_helper = probe.ProbeParameterHelper(config)
        # KAN-1730: the nozzle is the probe, so a z_offset beyond this is a
        # bad calibration (or Z_OFFSET_APPLY_PROBE run in a loop). Staging
        # one is refused; one already saved is ignored at start (Klipper
        # still starts, homing and calibration work) and printing is blocked
        # until Z is calibrated again (muon_guard reads z_offset_invalid).
        self._cmd_helper = probe.ProbeCommandHelper(
            config, self, z_limit=MAX_Z_OFFSET)
        self._probe_offsets = probe.ProbeOffsetsHelper(config, MAX_Z_OFFSET)
        self._cmd_helper.z_offset_invalid = (
            self._probe_offsets.invalid_z_offset)
        load_cell_probing_move = LoadCellProbingMove(config, self._load_cell,
            self._mcu_trigger_analog, self._param_helper,
            continuous_tare_filter_helper, config_helper)
        self._load_cell_probing_move = load_cell_probing_move
        self._tapping_move = TappingMove(config, load_cell_probing_move,
            config_helper)
        tap_session = TapSession(config, self._tapping_move,
                                 self._probe_offsets, self._param_helper)
        self._probe_session = probe.ProbeSessionHelper(config,
            self._param_helper, tap_session.start_probe_session)
        # printer integration
        LoadCellProbeCommands(config, self._load_cell, load_cell_probing_move,
                              config_helper)
        probe.ProbeVirtualEndstopDeprecation(config)
        self._printer.add_object('probe', self)
        self.set_lift_ceiling = load_cell_probing_move.set_lift_ceiling
        # the tap record, for LOAD_CELL_HOME_Z's nozzle check
        self.get_tap_count = load_cell_probing_move.get_tap_count
        self.get_taps_since = load_cell_probing_move.get_taps_since
        # the latched fault's reason or None, for m1_machine
        self.get_load_cell_fault = load_cell_probing_move.get_fault
        self._printer.register_event_handler("klippy:connect",
                                             self._log_guard_settings)

    def _log_guard_settings(self):
        # One line in klippy.log with what the KAN-3370 guards are set to,
        # for checking an install with no motion (see also get_status).
        try:
            # Not get_status(): at connect the MCU may not answer yet
            st = self._load_cell_probing_move._z_watch.get_status()
            logging.info(
                "load_cell_probe: press_direction %s, min_tare_headroom %g%%"
                ", Z backstop: ceiling %g x delta (fixed %d counts, 0 = off)"
                ", wrong way %g x delta (0 = off), confirm %g s",
                self._get_status_press_direction(),
                self._config_helper.get_min_tare_headroom_percent(),
                st['z_backstop_ceiling_factor'],
                st['z_backstop_ceiling_counts_config'],
                st['z_backstop_wrong_way_factor'],
                st['z_backstop_confirm_time'])
        except Exception:
            logging.exception("load_cell_probe: guard settings unreadable")

    def get_probe_params(self, gcmd=None):
        return self._param_helper.get_probe_params(gcmd)

    def get_offsets(self, gcmd=None):
        return self._probe_offsets.get_offsets(gcmd)

    def start_probe_session(self, gcmd):
        return self._probe_session.start_probe_session(gcmd)

    # For contact_guard, which watches the same load cell between probes
    def get_load_cell(self):
        return self._load_cell

    def get_reference_max_load_counts(self):
        return self._config_helper.get_reference_max_load_counts()

    def get_last_trigger_time(self):
        return self._load_cell_probing_move.get_last_trigger_time()

    # 1. when pressing on the nozzle raises the raw counts above
    # zero_counts, -1. when it lowers them
    def get_press_direction(self, zero_counts):
        helper = self._config_helper
        ref_max = helper.get_reference_max_load_counts()
        if (helper.get_safety_model() == helper.SAFETY_MODEL_PRELOADED_MAX
                and ref_max is not None):
            # The direction the trigger uses: fixed, not inferred from
            # where the zero is.  This is called from contact_guard's
            # sample path, so an unknown direction (anchor 0, no
            # press_direction) must not raise here; probing refuses it.
            try:
                return helper.get_press_direction()
            except self._printer.command_error:
                pass
        return self._load_cell.invert

    def _get_status_press_direction(self):
        helper = self._config_helper
        if (helper.get_safety_model() != helper.SAFETY_MODEL_PRELOADED_MAX
                or helper.get_reference_max_load_counts() is None):
            return None
        try:
            return int(helper.get_press_direction())
        except Exception:
            return None

    # filament_grab.py drives the probe's trigger through this
    def get_probing_move(self):
        return self._load_cell_probing_move

    def get_status(self, eventtime):
        status = self._cmd_helper.get_status(eventtime)
        status.update(self._load_cell.get_status(eventtime))
        status.update(self._load_cell_probing_move.get_status(eventtime))
        status.update(self._tapping_move.get_status(eventtime))
        status.update({
            # the effective probe z_offset: the stand-in (0.0) when the
            # saved one was out of range (z_offset_invalid is then set)
            'z_offset': self._probe_offsets.z_offset,
            'safety_model': self._config_helper.get_safety_model(),
            'reference_max_load_counts':
                self._config_helper.get_reference_max_load_counts(),
            'press_direction': self._get_status_press_direction(),
            'min_tare_headroom_percent':
                self._config_helper.get_min_tare_headroom_percent(),
            # the fixed triggers in force (0: none), see trigger_counts
            'trigger_counts': self._config_helper.get_trigger_counts() or 0,
            'mesh_trigger_counts':
                self._config_helper.get_mesh_trigger()[0],
            'mesh_settle': self._config_helper.get_mesh_trigger()[1],
        })
        return status


def load_config(config):
    return LoadCellPrinterProbe(config)
