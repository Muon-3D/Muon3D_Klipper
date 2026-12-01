#!/bin/bash
# S11 How the nozzle's height settles after the wipe.  ~15 min.  Bed 65 C,
# hot end 135 C, both soaked.  Three cycles of PRINT_START's own steps: a
# rough G28, NOZZLE_WIPE_SMART (200 C, wipe, back to 135), G28 Z, then a tap
# at the Z home point every 10 s for 150 s with no re-home.
# Analyse: analysis/phase_report.py post_wipe.log klippy_part.log --values
# (each settle_<n> phase lists its taps in order: the drift curve).
# Expect (bradawl, silicone sock on, 2026-12-01): the Z home point reads
# ~50 um low a minute after G28 Z, and two meshes 22 s apart differ by
# 20-50 um.  That is what PRINT_START's mesh drift check (mesh_drift_limit)
# catches.  With the sock off: if the curve stays, it is thermal (the hot
# end cooling from the 200 C wipe); if it flattens, it was the sock's
# friction after the wipe's scrubbing.
. ./common.sh
mark heat; run "M107|M140 S65|M104 S135|G28 PARK=0 TOLERANCE=1 STOW=0|G90|G1 X95 Y66 Z10 F6000|TEMPERATURE_WAIT SENSOR=heater_bed MINIMUM=64|TEMPERATURE_WAIT SENSOR=extruder MINIMUM=134|G4 P300000"
for n in 1 2 3; do
  mark g28_$n; run "G28 PARK=0 TOLERANCE=1 STOW=0|M400"
  mark wipe_$n; run "NOZZLE_WIPE_SMART|M104 S135|M400"
  mark g28z_$n; run "G28 Z PARK=0 X_OFFSET=-5 STOW=0|M400"
  C="G90|G1 X95 Y66 Z5 F6000|M400"
  for i in $(seq 15); do C="$C|PROBE|G1 Z5 F600|M400|G4 P8000"; done
  mark settle_$n; run "$C"
done
mark off; run "M104 S0|M140 S0|M107|G90|G1 Z10 F600|M400"
mark DONE
