#!/bin/bash
# S7 PRINT_START's probing, repeated.  ~15 min a run (N=2 by default).
# Bed 65, hot end 135; then exactly PRINT_START's order: G28 TOLERANCE=1,
# NOZZLE_WIPE_SMART, G28 Z X_OFFSET=-5, then 30 touches at the home point
# 5 s apart, a plain BED_MESH_CALIBRATE and PRINT_START's fast mesh.
# Analyse: analysis/phase_report.py --values; taps_report.py on the capture.
# Expect (bradawl, sock fitted, wiped nozzle, 2026-12-01): G28 Z repeats to
# ~6 um between runs; the 30 touches are flat (sd 3.5-6 um, the first one
# up to 17 um deep); no ceiling or wrong-way aborts, no early triggers.
# Without the wipe the touches walk (3-7 um per touch at 135 C, up to
# 1.4 mm after a 200 C soak): that is plastic on the nozzle, not the cell.
. ./common.sh
N=${N:-2}
rec production_flow.jsonl $((N * 900))
for i in $(seq "$N"); do
  mark F${i}_start; run "M107|M140 S65|M104 S135|G28 PARK=0 TOLERANCE=1 STOW=0|M400|TEMPERATURE_WAIT SENSOR=heater_bed MINIMUM=64"
  mark F${i}_wipe; run "NOZZLE_WIPE_SMART|M104 S135|M400"
  mark F${i}_g28z; run "G28 Z PARK=0 X_OFFSET=-5 STOW=0|M400"
  mark F${i}_touches; touches 30 5000
  mark F${i}_mesh_plain; run "BED_MESH_CALIBRATE|M400|G90|G1 Z10 F600|M400"
  mark F${i}_mesh_fast; run "_BED_MESH_PLAN BED=65|_BED_MESH_ENSURE BED=65|M400|G90|G1 Z10 F600|M400"
done
mark off; run "M104 S0|M140 S0|M107|G90|G1 Z10 F600|M400"
wait; mark DONE
