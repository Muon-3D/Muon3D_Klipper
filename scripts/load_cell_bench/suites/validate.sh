#!/bin/bash
# S8 Regression battery for any probing change.  ~35 min.  Run it before
# and after the change with a different TAG, then compare with
# analysis/phase_report.py.  TAG=before ./validate.sh
# Cold: 5 full G28, PROBE_ACCURACY at 4 and 5 mm/s, 3 plain meshes, 3 fast
# (PRINT_START) meshes.  Then bed 65 / hot end 135 and PRINT_START's
# probing 3 times (G28, wipe, G28 Z, fast mesh).
# Pass: no ceiling or wrong-way aborts, no early triggers, no failed
# command; tolerance retries rare; PROBE_ACCURACY sd under 5 um.
TAG=${TAG:-run}
LOG=validate_$TAG.log
. ./common.sh
mark cold_g28x5; rec ${TAG}_cold_g28.jsonl 240
for i in 1 2 3 4 5; do run "M107|G28|M400"; done
wait
mark cold_pa4; run "G90|G1 X100 Y66 Z5 F6000|M400|PROBE_ACCURACY SAMPLES=10|G1 Z5 F600|M400"
mark cold_pa5; run "G90|G1 X100 Y66 Z5 F6000|M400|PROBE_ACCURACY SAMPLES=10 PROBE_SPEED=5|G1 Z5 F600|M400"
mark cold_meshes; rec ${TAG}_cold_mesh.jsonl 300
for i in 1 2 3; do mark cold_plain_$i; run "BED_MESH_CALIBRATE|M400|G90|G1 Z5 F600|M400"; done
for i in 1 2 3; do mark cold_fast_$i; run "_BED_MESH_PLAN BED=60|_BED_MESH_ENSURE BED=60|M400|G90|G1 Z5 F600|M400"; done
wait
mark prod_heat; run "M107|M140 S65|M104 S135|G90|G1 X100 Y66 Z10 F6000|TEMPERATURE_WAIT SENSOR=heater_bed MINIMUM=64|TEMPERATURE_WAIT SENSOR=extruder MINIMUM=134|M400"
rec ${TAG}_prod.jsonl 900
for i in 1 2 3; do
  mark prod_g28_$i; run "G28 PARK=0 TOLERANCE=1 STOW=0|M400"
  mark prod_wipe_$i; run "NOZZLE_WIPE_SMART|M104 S135|M400"
  mark prod_g28z_$i; run "G28 Z PARK=0 X_OFFSET=-5 STOW=0|M400"
  mark prod_mesh_$i; run "_BED_MESH_PLAN BED=65|_BED_MESH_ENSURE BED=65|M400|G90|G1 Z10 F600|M400"
done
wait
mark off; run "M104 S0|M140 S0|M107|G90|G1 Z10 F600|M400"
mark DONE
