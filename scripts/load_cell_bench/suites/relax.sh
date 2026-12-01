#!/bin/bash
# S4 How the zero settles after X/Y moves.  ~4 min, cold.  At Z5, long and
# short X, Y and diagonal moves at 5000 and 15000 mm/s^2, holding 4 s after
# each, recorded with the X/Y step streams.
# Analyse: analysis/relax_report.py relax.jsonl
# Expect (bradawl, 2026-12-01): jump 170-900k after a 120 mm move, the sign
# set by the direction; 20-130k left at 100 ms, 10-40k at 500 ms, ~10k at
# 2 s.  Acceleration barely matters.  This is what tare_settle_time covers.
. ./common.sh
mark home; run "M107|G28|M400|G90|G1 X100 Y90 Z5 F6000|M400|G4 P3000"
rec relax.jsonl 150
C="G4 P2000"
for a in 5000 15000; do
  C="$C|SET_VELOCITY_LIMIT ACCEL=$a"
  for mv in "X160" "X40" "Y150" "Y30" "X160 Y150" "X40 Y30" "X50" "X40" "Y40" "Y30" "X100 Y90"; do C="$C|G1 $mv F24000|M400|G4 P4000"; done
done
mark moves; run "$C|SET_VELOCITY_LIMIT ACCEL=15000"
wait; mark DONE
