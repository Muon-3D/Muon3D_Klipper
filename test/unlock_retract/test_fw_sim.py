"""unlock_retract firmware, simulated on the host (KAN-9622).

Compiles the real src/stepper.c and src/unlock_retract.c against the stub
headers in fw_sim/ (a simulated clock, timer list and pins) with the M1's
own retract profile from klippy/extras/unlock_retract.py, then runs the
scenarios in fw_sim/sim_main.c for both step paths: the fully scheduled
one and the RP2040's optimized step-on-both-edges one.

    python3 test/unlock_retract/test_fw_sim.py

Needs a host C compiler (cc).  No MCU, no klippy, no hardware.
"""
import os
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, '..', '..')
sys.path.insert(0, os.path.join(ROOT, 'klippy'))

from extras import unlock_retract  # noqa: E402

CLOCK_FREQ = 12000000
MAX_ERR = .000025
# core/M1/core.cfg [extruder]: rotation_distance 36.1, gear_ratio 91:10,
# microsteps 16, full_steps_per_rotation 400; [unlock_retract] 16 mm at
# 100 mm/s and 1000 mm/s^2
STEP_DIST = 36.1 / (400 * 16 * 91. / 10.)

VARIANTS = {
    'full path': {'CONFIG_INLINE_STEPPER_HACK': 0,
                  'CONFIG_WANT_STEPPER_OPTIMIZED_BOTH_EDGE': 0},
    'edge path': {'CONFIG_INLINE_STEPPER_HACK': 1,
                  'CONFIG_WANT_STEPPER_OPTIMIZED_BOTH_EDGE': 1},
}


def write_segs(path):
    steps, segs = unlock_retract.plan_segments(16., STEP_DIST, 100., 1000.,
                                               CLOCK_FREQ, MAX_ERR)
    ideal = unlock_retract.step_times(steps, STEP_DIST, 100., 1000.)
    with open(path, 'w') as f:
        f.write("#define PLAN_STEPS %d\n#define SEG_COUNT %d\n"
                "#define MAX_ERR_TICKS %.1f\n" % (
                    steps, len(segs), MAX_ERR * CLOCK_FREQ))
        f.write("static const int64_t SEGS[][3] = {\n")
        for seg in segs:
            f.write("    {%d, %d, %d},\n" % seg)
        f.write("};\nstatic const double IDEAL[] = {\n")
        for t in ideal:
            f.write("    %.3f,\n" % (t * CLOCK_FREQ,))
        f.write("};\n")
    return steps, len(segs)


def build_and_run(name, config, cc):
    tmp = tempfile.mkdtemp(prefix='unlock_retract_sim_')
    try:
        stubs = os.path.join(HERE, 'fw_sim')
        shutil.copytree(stubs, tmp, dirs_exist_ok=True)
        for f in ('stepper.c', 'stepper.h', 'unlock_retract.c',
                  'gpiocmds.h'):
            shutil.copy(os.path.join(ROOT, 'src', f), tmp)
        with open(os.path.join(tmp, 'autoconf.h'), 'w') as f:
            f.write("#define CONFIG_WANT_UNLOCK_RETRACT 1\n"
                    "#define CONFIG_MACH_AVR 0\n"
                    "#define CONFIG_CLOCK_FREQ %d\n" % (CLOCK_FREQ,))
            for k, v in config.items():
                f.write("#define %s %d\n" % (k, v))
        steps, nsegs = write_segs(os.path.join(tmp, 'segs.h'))
        exe = os.path.join(tmp, 'sim')
        subprocess.check_call(
            [cc, '-std=gnu11', '-O1', '-Wall', '-Werror',
             '-Wno-unused-function', '-I', tmp, '-o', exe,
             os.path.join(tmp, 'sim_main.c'), os.path.join(tmp, 'stepper.c'),
             os.path.join(tmp, 'unlock_retract.c')])
        res = subprocess.run([exe], stdout=subprocess.PIPE,
                             universal_newlines=True)
        print("== %s (%d steps, %d segments)" % (name, steps, nsegs))
        print(res.stdout, end='')
        return res.returncode == 0
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def main():
    cc = shutil.which('cc') or shutil.which('gcc')
    if cc is None:
        print("no host C compiler (cc): cannot run the firmware simulation")
        sys.exit(1)
    ok = True
    for name, config in VARIANTS.items():
        ok &= build_and_run(name, config, cc)
    if not ok:
        print("unlock_retract firmware simulation FAILED")
        sys.exit(1)
    print("unlock_retract firmware simulation passed")


if __name__ == '__main__':
    main()
