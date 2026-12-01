#!/bin/bash
# S8 Regression battery for any probing change.  ~35 min (SHORT=1: ~15 min).
# Run it before and after the change with a different TAG, then compare with
# analysis/phase_report.py.  TAG=before ./validate.sh
# Cold: 5 full G28, PROBE_ACCURACY at the configured speed and at 10 mm/s,
# 3 plain meshes, 3 fast (PRINT_START) meshes.  Then bed 65 / hot end 135
# and PRINT_START's probing 3 times, as PRINT_START runs it: G28, wipe, G28 Z
# with the nozzle check, then the mesh between two taps at the Z home point
# (the mesh drift check).  SHORT=1 (the hot end service check): 3 G28, the
# configured-speed PROBE_ACCURACY, 1 plain and 1 fast mesh, 1 hot cycle.
# Pass (phase_report.py --verdict): no ceiling or wrong-way aborts, no
# failed command, at most 2 retried events, PROBE_ACCURACY sd under 5 um,
# mesh drift within 0.04 mm.
TAG=${TAG:-run}
LOG=${LOG:-validate_$TAG.log}
. ./common.sh
if [ "${SHORT:-0}" = "1" ]; then N_G28=3; N_MESH=1; N_HOT=1; else N_G28=5; N_MESH=3; N_HOT=3; fi
mark cold_g28; rec ${TAG}_cold_g28.jsonl $((N_G28 * 48))
for i in $(seq $N_G28); do run "M107|G28|M400"; done
wait
mark cold_pa; run "G90|G1 X100 Y66 Z5 F6000|M400|PROBE_ACCURACY SAMPLES=10|G1 Z5 F600|M400"
if [ "${SHORT:-0}" != "1" ]; then
  mark cold_pa10; run "G90|G1 X100 Y66 Z5 F6000|M400|PROBE_ACCURACY SAMPLES=10 PROBE_SPEED=10|G1 Z5 F600|M400"
fi
mark cold_meshes; rec ${TAG}_cold_mesh.jsonl $((N_MESH * 100))
for i in $(seq $N_MESH); do mark cold_plain_$i; run "BED_MESH_CALIBRATE|M400|G90|G1 Z5 F600|M400"; done
for i in $(seq $N_MESH); do mark cold_fast_$i; run "_BED_MESH_PLAN BED=60|_BED_MESH_ENSURE BED=60|M400|G90|G1 Z5 F600|M400"; done
wait
mark prod_heat; run "M107|M140 S65|M104 S135|G90|G1 X100 Y66 Z10 F6000|TEMPERATURE_WAIT SENSOR=heater_bed MINIMUM=64|TEMPERATURE_WAIT SENSOR=extruder MINIMUM=134|M400"
rec ${TAG}_prod.jsonl $((N_HOT * 300))
for i in $(seq $N_HOT); do
  mark prod_g28_$i; run "G28 PARK=0 TOLERANCE=1 STOW=0|M400"
  mark prod_wipe_$i; run "NOZZLE_WIPE_SMART|M104 S135|M400"
  mark prod_g28z_$i; run "G28 Z PARK=0 X_OFFSET=-5 STOW=0 NOZZLE_CHECK=1|_PRINT_START_NOZZLE_RECHECK OOZE=135|M400"
  mark prod_mesh_$i; run "_MESH_DRIFT_TAP WHICH=before|_PRINT_START_MESH BED=65|_MESH_DRIFT_TAP WHICH=after|_PRINT_START_MESH_DRIFT BED=65|M400|G90|G1 Z10 F600|M400"
done
wait
mark off; run "M104 S0|M140 S0|M107|G90|G1 Z10 F600|M400"
mark DONE
