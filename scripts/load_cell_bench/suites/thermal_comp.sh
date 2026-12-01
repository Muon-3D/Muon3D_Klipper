#!/bin/bash
# S10 Hot end growth from the probing temperature to print temperatures, for
# PRINT_START's hotend_growth_um_per_c (thermal Z).  ~50 min.
#
# NEEDS A NOZZLE THAT CANNOT OOZE: a clean, unused nozzle, or the filament
# unloaded and the nozzle wiped clean.  Above ~135 C a loaded nozzle oozes and
# the probe measures the plastic, not the metal (bradawl: sd 48-88 um at
# 250 C).  The suite refuses to start unless CLEAN=1 says this was done.
#
# Bed at 65 C and soaked 10 min first, so only the hot end changes.  Homes Z
# ONCE at 135 C, then probes the Z home point 5 times after a 3 min soak at
# each of 135, 170, 200, 230 and 260 C going up, and 230, 200, 170 and 135
# going down, with no re-home.  The first tap after each step is dropped in
# the analysis (it reads 5-13 um off and settles).
# Analyse: analysis/thermal_fit.py thermal_comp.log klippy_part.log
# Expect (bradawl to 135 C, 2026-12-01): +0.16-0.17 um per C rising, about
# +13 um at 210 C, +21 at 260.  The fit's rising slope is the value for
# PRINT_START's variable_hotend_growth_um_per_c.
if [ "${CLEAN:-0}" != "1" ]; then
  echo "S10 needs a nozzle that cannot ooze (a clean unused nozzle, or the"
  echo "filament unloaded and the nozzle wiped). Then: CLEAN=1 $0"
  exit 2
fi
. ./common.sh
probe5(){ run "G90|G1 X95 Y66 Z5 F6000|M400|G4 P300|PROBE|G1 Z5 F600|PROBE|G1 Z5 F600|PROBE|G1 Z5 F600|PROBE|G1 Z5 F600|PROBE|G1 Z5 F600|M400"; }
mark start; run "M107|M140 S65|M104 S135|G28 PARK=0 TOLERANCE=1 STOW=0|M400"
mark soak; run "G90|G1 X95 Y66 Z10 F6000|TEMPERATURE_WAIT SENSOR=heater_bed MINIMUM=64|TEMPERATURE_WAIT SENSOR=extruder MINIMUM=134|G4 P600000" 1800
mark home; run "G28 Z PARK=0 X_OFFSET=-5 STOW=0|M400"
for T in 135 170 200 230 260; do
  mark heat_$T; run "M104 S$T|TEMPERATURE_WAIT SENSOR=extruder MINIMUM=$((T-1))|G90|G1 X95 Y66 Z10 F6000|G4 P180000"
  mark up_$T; probe5
done
# Cooling waits are bounded: every target here is far above ambient.
for T in 230 200 170 135; do
  mark cool_$T; run "M104 S$T|M106 S80|TEMPERATURE_WAIT SENSOR=extruder MAXIMUM=$((T+1))|M107|G4 P180000"
  mark down_$T; probe5
done
mark rehome; run "G28 Z PARK=0 X_OFFSET=-5 STOW=0|M400"
mark rehome_135; probe5
mark off; run "M104 S0|M140 S0|M107|G90|G1 Z10 F600|M400"
mark DONE
