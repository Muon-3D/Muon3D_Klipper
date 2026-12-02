#!/bin/bash
# S9 Z homes from the park height, cold and freshly hot.  ~12 min.
# A plain G28 parks high, so the next home's fast tap descends ~150 mm at
# 10 mm/s (~15 s) and the zero creeps all the way down: cold after the X/Y
# homing, 20-40k counts a second away from the press (wrong-way stops);
# freshly heated to 135 C, 125k toward the press in 11 s (a mid-air trigger
# ~40 mm up, then the bounded repeat cannot find the bed).
# Analyse: analysis/phase_report.py; taps_report.py on the capture shows the
# creep in each long descent.
# Expect (bradawl, final branch with the 1 Hz drift stage and the creep
# allowance): 3 of 3 cold and 3 of 3 hot, no wrong-way, no false touch.
# Without them: wrong-way re-tares on most cold homes, and hot homes from
# the park height can fail outright.
. ./common.sh
rec long_home.jsonl 900
for i in 1 2 3; do mark cold_$i; run "M107|G28|M400"; done
mark heat; run "M140 S65|M104 S135|G90|G1 Z10 F600|TEMPERATURE_WAIT SENSOR=heater_bed MINIMUM=64|TEMPERATURE_WAIT SENSOR=extruder MINIMUM=134|G28|M400"
for i in 1 2 3; do
  mark hot_$i; run "G28 PARK=0 TOLERANCE=1 STOW=0|M400"
  mark park_$i; run "G28|M400"
done
mark off; run "M104 S0|M140 S0|M107|M400"
kill %1 2>/dev/null
mark DONE
