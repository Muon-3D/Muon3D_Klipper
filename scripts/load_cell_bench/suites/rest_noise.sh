#!/bin/bash
# S1 Resting noise and fans.  ~2 min, cold, homed.  Holds the nozzle at Z5
# over the bed centre and records 10 s each with: all fans off, the part fan
# at 25 %, the part fan at 100 %, one capture per state.
# Analyse: analysis/noise_report.py rest_*.jsonl
# Expect (bradawl, 2026-12-01): cold with fans off sd ~1k; heatsink fan on
# (hot end warm) sd ~10k at 570 Hz; part fan 25 % sd ~9k, 100 % sd 69k.  The part fan must be off for any probing (PRINT_START
# sends M107); the heatsink fan's effect shows in the hot suites.
. ./common.sh
mark home; run "M107|G28|M400|G90|G1 X100 Y90 Z5 F6000|M400|G4 P2000"
for state in "off:M107" "part25:M106 S64" "part100:M106 S255"; do
  name=${state%%:*}; cmd=${state#*:}
  mark $name; run "$cmd|G4 P2000"
  python3 lc_record.py 10 rest_$name.jsonl --no-xy
done
mark fans_off; run "M107|M400"
mark DONE
