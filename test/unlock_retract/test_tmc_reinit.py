"""TMCCommandHelper.ensure_initialized: unlock_retract's arm check (KAN-9622).

On the cutter bench the firmware retract counted 25813 steps and the motor
never moved: the hot-plugged TMC2241 was still in reset (GSTAT reset=1
uv_cp=1 register_reset=1 vm_uvlo=1, CHOPCONF toff=0 mres=0), because the
firmware enables the driver without tmc.py's _do_enable.  This drives the
real ensure_initialized() with the TMC2240/2241 register map and a fake SPI
register file (no MCU, no hardware).

    python3 test/unlock_retract/test_tmc_reinit.py
"""
import os
import sys

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..')
sys.path.insert(0, os.path.join(ROOT, 'klippy'))

from extras import tmc, tmc2240  # noqa: E402


class CommandError(Exception):
    pass


def check(cond, msg):
    if not cond:
        raise AssertionError(msg)


class FakeDriver:
    """The chip's registers; GSTAT is write-1-to-clear, and vm_uvlo stays
    set while the motor supply is missing"""
    def __init__(self, fields, reset=True, vm_present=True):
        self.fields = fields
        self.regs = {'GSTAT': 0, 'CHOPCONF': 0}
        self.vm_present = vm_present
        self.writes = []
        if reset:
            g = fields.all_fields['GSTAT']
            self.regs['GSTAT'] = (g['reset'] | g['uv_cp']
                                  | g['register_reset'] | g['vm_uvlo'])
    def get_register(self, name):
        return self.regs.get(name, 0)
    def set_register(self, name, val, print_time=None):
        self.writes.append(name)
        if name == 'GSTAT':
            val = self.regs['GSTAT'] & ~val
            if not self.vm_present:
                val |= self.fields.all_fields['GSTAT']['vm_uvlo']
        self.regs[name] = val


class FakeErrorCheck:
    # TMCErrorCheck.start_checks clears GSTAT (try_clear) and raises if a
    # flag stays set
    def __init__(self, driver):
        self.driver = driver
        self.check_timer = None
    def start_checks(self):
        val = self.driver.get_register('GSTAT')
        self.driver.set_register('GSTAT', val)
        self.check_timer = 'timer'
        return bool(val & 1)
    def stop_checks(self):
        self.check_timer = None


class Mutex:
    def __enter__(self):
        return self
    def __exit__(self, *a):
        return False


def make(reset=True, vm_present=True):
    fields = tmc.FieldHelper(tmc2240.Fields, tmc2240.SignedFields,
                             tmc2240.FieldFormatters)
    fields.set_field("toff", 3)
    fields.set_field("mres", 4)    # 16 microsteps
    fields.set_field("irun", 20)
    driver = FakeDriver(fields, reset, vm_present)
    h = tmc.TMCCommandHelper.__new__(tmc.TMCCommandHelper)
    h.printer = type('P', (), {'command_error': CommandError})()
    h.stepper_name = 'extruder'
    h.fields = fields
    h.mcu_tmc = driver
    h.echeck_helper = FakeErrorCheck(driver)
    h.enable_mutex = Mutex()
    h.read_registers = tmc2240.ReadRegisters
    h.toff = None
    h.mcu_phase_offset = 12
    enabled = {'on': False}
    line = type('L', (), {'is_motor_enabled': lambda s: enabled['on']})()
    h.stepper_enable = type('E', (), {'lookup_enable':
                                      lambda s, n: line})()
    return h, driver


def test_reset_driver_is_reprogrammed():
    h, driver = make(reset=True)
    lost = h.ensure_initialized()
    check(lost is not None and 'reset' in lost, lost)
    chop = driver.regs['CHOPCONF']
    check(h.fields.get_field('toff', chop) == 3, "toff not written")
    check(h.fields.get_field('mres', chop) == 4, "mres not written")
    check('IHOLD_IRUN' in driver.writes, driver.writes)
    check(driver.regs['GSTAT'] == 0, "GSTAT not cleared")
    check(h.mcu_phase_offset is None, "phase offset kept across a reset")
    check(h.echeck_helper.check_timer is None,
          "periodic checks left running with the motor disabled")


def test_configured_driver_is_left_alone():
    h, driver = make(reset=True)
    h.ensure_initialized()
    driver.writes = []
    check(h.ensure_initialized() is None, "a configured driver re-init")
    check(driver.writes == [], driver.writes)


def test_cleared_gstat_but_lost_chopconf_is_caught():
    h, driver = make(reset=False)
    lost = h.ensure_initialized()
    check(lost is not None and 'toff' in lost, lost)
    check(h.fields.get_field('toff', driver.regs['CHOPCONF']) == 3, "toff")


def test_no_motor_supply_stays_not_ready():
    h, driver = make(reset=True, vm_present=False)
    try:
        h.ensure_initialized()
    except CommandError as e:
        check('vm_uvlo' in str(e), str(e))
        return
    raise AssertionError("armed with no motor supply")


def main():
    tests = [v for k, v in sorted(globals().items())
             if k.startswith('test_') and callable(v)]
    for t in tests:
        print("== " + t.__name__)
        t()
    print("All %d tmc re-init tests passed" % len(tests))


if __name__ == '__main__':
    main()
