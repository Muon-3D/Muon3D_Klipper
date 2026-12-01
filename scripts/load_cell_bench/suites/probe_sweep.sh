#!/bin/bash
# S3 Repeatability against probe speed and trigger level.  ~6 min, cold.
# PROBE_ACCURACY SAMPLES=10 at X100 Y66 for each speed, then for each
# trigger at 5 mm/s.  Analyse: analysis/phase_report.py (sd and range per
# phase) and analysis/taps_report.py probe_sweep.jsonl --filters.
# Expect (bradawl, stiff spring, 100 Hz filter): sd 1-3 um at 3-10 mm/s;
# without the filter 4, 6 and 8 mm/s fail (mid-air triggers).  Below ~90k
# the start-of-descent kick fires the probe; above 120k no gain.
. ./common.sh
SPEEDS=${SPEEDS:-"3 4 5 8 10"}
TRIGGERS=${TRIGGERS:-"90000 120000 200000"}
mark home; run "M107|G28|M400|G90|G1 X100 Y66 Z5 F6000|M400"
rec probe_sweep.jsonl 420
for s in $SPEEDS; do mark speed_$s; run "G1 X100 Y66 Z5 F6000|M400|PROBE_ACCURACY SAMPLES=10 PROBE_SPEED=$s|G1 Z5 F600|M400"; done
for t in $TRIGGERS; do mark trig_$t; run "G1 X100 Y66 Z5 F6000|M400|PROBE_ACCURACY SAMPLES=10 PROBE_SPEED=5 TRIGGER_COUNTS=$t|G1 Z5 F600|M400"; done
wait; mark DONE
