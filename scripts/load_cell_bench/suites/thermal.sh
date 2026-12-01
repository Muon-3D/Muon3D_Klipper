#!/bin/bash
# S6 Hot end growth with temperature.  ~20 min.  Bed at 65 C throughout.
# Wipes (NOZZLE_WIPE_SMART), cools with the part fan, homes Z ONCE, then
# probes 5 times at 70, 100 and 135 C and back down at 100 and 70 C with no
# re-home, then re-homes.  Analyse: analysis/phase_report.py --values.
# Expect (bradawl, 2026-12-01): +4 um at 70 C, +9 at 100, +15 at 135 on the
# way up (copper alone would give ~0.3 um/K); -0.5 at 100 and -17 at 70 on
# the way down (hysteresis and the frame warming from the bed); the first
# taps after each step read 5-13 um high and settle.  Do not heat past
# 135 C here: above it the nozzle oozes and the plastic, not the metal, is
# what the probe measures.
. ./common.sh
probe5(){ run "G90|G1 X100 Y66 Z5 F6000|M400|G4 P300|PROBE|G1 Z5 F600|PROBE|G1 Z5 F600|PROBE|G1 Z5 F600|PROBE|G1 Z5 F600|PROBE|G1 Z5 F600|M400"; }
mark start; run "M107|M140 S65|M104 S135|G28 PARK=0 TOLERANCE=1 STOW=0|M400"
mark wipe; run "NOZZLE_WIPE_SMART|M104 S0|M106 S80|G90|G1 X100 Y66 Z10 F6000|M400|G4 P240000|M107|G4 P30000"
mark home_cool; run "G28 Z PARK=0 STOW=0|M400"
mark t_cool; probe5
for T in 70 100 135; do
  mark heat_$T; run "M104 S$T|TEMPERATURE_WAIT SENSOR=extruder MINIMUM=$((T-1))|G4 P60000"
  mark t_$T; probe5
done
for T in 100 70; do
  mark cool_$T; run "M104 S$T|M106 S80|G4 P90000|M107|G4 P60000"
  mark tc_$T; probe5
done
mark rehome; run "G28 Z PARK=0 STOW=0|M400"
mark t_rehome; probe5
mark off; run "M104 S0|M140 S0|M107|G1 Z10 F600|M400"
mark DONE
