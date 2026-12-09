"""The cut stroke may pass Y position_min; nothing else may.

bradawl's Y back stop is at about -2.4 (2026-12-09), and Y position_min is
-0.3. The cut stroke runs 1 mm in front of the stop, so its G1 was refused
and the filament was never cut. CUT_STROKE_MOVE lets the stroke and the arm
reset pass position_min, and only those: each case below is one batch run of
the cut simulation (test/klippy/cut_filament.cfg), and batch mode stops at
the first error, so the cases read the log as test_cut_filament_bad_stop.py
does.

    python3 test/contact_guard/test_cut_stroke_move.py <dictdir>
"""
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))))
START = """
G28
G90
G1 X100 Y100 Z20 F6000
CONTACT_GUARD_SIMULATE LOAD=0 DURATION=0.5
"""
# The tap towards Y min, as CUT_FILAMENT runs it, with the simulated stop
TAP = "AXIS_PROTECTED_MOVE AXIS=Y DIR=MIN DIST=20 BEYOND=3.7\n"
# Assert a log line in order, from where the last one was found
CASES = [
    ("a stop behind position_min is cut against, in PRINT_END",
     START + "_CUT_TEST STOP_AT=-2.37\nPRINT_END\n",
     ["CUT_FILAMENT: Y back stop at -2.37",
      "CUT_STROKE_MOVE: to X130.500 Y-1.370, 1.070 mm behind Y"
      " position_min (stop at -2.370)",
      "CUT_STROKE_MOVE: to X109.500 Y-1.370, 1.070 mm behind Y"
      " position_min (stop at -2.370)",
      "cut-test: park-end pos=135.000,69.000,140.000"],
     ["parking skipped", "stopped early", "Move out of range"]),
    ("a stop behind position_min is cut against, outside PRINT_END",
     START + "_CUT_TEST STOP_AT=-2.37\nCUT_FILAMENT\nM84\n",
     ["CUT_STROKE_MOVE: to X130.500 Y-1.370",
      "CUT_STROKE_MOVE: to X109.500 Y-1.370",
      "cut-test: at M84"],
     ["Move out of range"]),
    ("a stop in front of position_min moves as before",
     START + "_CUT_TEST STOP_AT=-0.8\nCUT_FILAMENT\nM84\n",
     ["CUT_FILAMENT: Y back stop at -0.80", "cut-test: at M84"],
     ["CUT_STROKE_MOVE: to", "Move out of range"]),
    # The next move, from where the stroke left the head behind the limit,
    # that moves Y is checked against position_min again (Klipper checks
    # only the axes a move changes). The tap here skips the
    # harness's simulated press, which latches the guard: it would refuse
    # the move before the limit check.
    ("after the stroke an ordinary move behind position_min is refused",
     START + "_AXIS_PROTECTED_MOVE_REAL AXIS=Y DIR=MIN DIST=20 BEYOND=3.7"
     " SIM_STALL_AT=-2.37\n"
     + "CUT_STROKE_MOVE STOP=-2.37 X=130 Y=-1.37 F=600\nG1 X120 Y-1 F600\n",
     ["CUT_STROKE_MOVE: to X130.000 Y-1.370", "Move out of range"],
     []),
    ("with no tap, nothing may pass position_min",
     START + "CUT_STROKE_MOVE STOP=-2.37 X=130 Y=-1.37 F=600\n",
     ["no Y back stop was found by the last tap"],
     ["CUT_STROKE_MOVE: to"]),
    ("a STOP other than the one the tap found is refused",
     START + "_CUT_TEST STOP_AT=-2.37\n" + TAP
     + "CUT_STROKE_MOVE STOP=-3.37 X=130 Y=-2.37 F=600\n",
     ["is not the stop the tap found (-2.370)"],
     ["CUT_STROKE_MOVE: to"]),
    ("a move nearer than 0.5 mm to the stop is refused",
     START + "_CUT_TEST STOP_AT=-2.37\n" + TAP
     + "CUT_STROKE_MOVE STOP=-2.37 X=130 Y=-2.0 F=600\n",
     ["is within 0.5 mm of the Y back stop"],
     ["CUT_STROKE_MOVE: to"]),
    ("a home after the tap ends the permission",
     START + "_CUT_TEST STOP_AT=-2.37\n" + TAP + "G28 Y\n"
     + "CUT_STROKE_MOVE STOP=-2.37 X=130 Y=-1.37 F=600\n",
     ["or Y was homed since"],
     ["CUT_STROKE_MOVE: to"]),
]


def run(dictdir, gcode_text):
    with tempfile.TemporaryDirectory() as tmp:
        gcode = os.path.join(tmp, 'cut.gcode')
        log = os.path.join(tmp, 'klippy.log')
        with open(gcode, 'w') as f:
            f.write(gcode_text)
        subprocess.run(
            [sys.executable, os.path.join(ROOT, 'klippy', 'klippy.py'),
             os.path.join(ROOT, 'test', 'klippy', 'cut_filament.cfg'),
             '-i', gcode, '-o', os.path.join(tmp, 'output'), '-v',
             '-d', os.path.join(dictdir, 'atmega2560.dict'), '-l', log],
            cwd=ROOT, timeout=600, check=False,
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        with open(log) as f:
            return f.read().splitlines()


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    failed = []
    for name, gcode, expect, forbid in CASES:
        lines = run(sys.argv[1], gcode)
        at, problem = 0, None
        for text in expect:
            hit = next((i for i in range(at, len(lines))
                        if text in lines[i]), None)
            if hit is None:
                problem = "missing (in order): %r" % (text,)
                break
            at = hit + 1
        for text in forbid:
            if problem is None and any(text in l for l in lines):
                problem = "unexpected: %r" % (text,)
        print("%s: %s%s" % ("FAIL" if problem else "ok", name,
                            "\n    " + problem if problem else ""))
        if problem:
            failed.append(name)
    if failed:
        sys.exit("FAIL: %d of %d cases" % (len(failed), len(CASES)))
    print("OK: the cut stroke passes Y position_min, and nothing else does")


if __name__ == '__main__':
    main()
