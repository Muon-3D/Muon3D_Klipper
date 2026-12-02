#!/bin/bash
# S2 Z motion noise in the air.  ~2 min, cold.  Homes, then moves Z UP ONLY
# (away from the bed) 2.5 mm at each speed, recording the raw signal.
# Analyse: analysis/air_sweep_report.py air_sweep.jsonl <speeds>
# Expect (bradawl): a 230-270 Hz toolhead mode excited at the Z full-step
# rate (60 Hz per mm/s on a B1): 3.5-4.5 mm/s and 8 mm/s ring 135-385k p-p
# raw, past the 120k trigger; 3, 5, 6 and 10 mm/s stay under ~90k.  With a
# 100 Hz buzz filter every speed is under ~70k.
. ./common.sh
SPEEDS=${SPEEDS:-"2 3 3.5 4 4.5 5 6 8 10"}
mark home; run "M107|G28|M400|G90|G1 X100 Y90 Z5 F6000|M400|G4 P2000"
rec air_sweep.jsonl 90
C="G4 P1000"; z=5
for s in $SPEEDS; do z=$(python3 -c "print($z+2.5)"); C="$C|G1 Z$z F$(python3 -c "print(int($s*60))")|M400|G4 P800"; done
mark sweep; run "$C"
wait; mark DONE
echo "speeds: $(echo $SPEEDS | tr ' ' ',')" >> "$LOG"
