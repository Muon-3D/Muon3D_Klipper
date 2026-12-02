#!/bin/bash
# S5 The zero across the bed, out and back.  ~3 min, at the temperatures
# you set first (default: as found).  A 5 x 5 grid at Z5, 1.5 s per point,
# visited in one order and then the reverse, with lc_zero_log.py running.
# Analyse: the zero log rows for each grid point, pass 1 against pass 2.
# Expect (bradawl, sock fitted, 135 C): span ~1.2M on the first pass, ~0.5M
# on the return, up to 0.67M between the two passes at one point: the zero
# follows the last move, not the position (friction hysteresis).  A unit
# with a free hot end shows a small span and passes that agree.
. ./common.sh
nohup python3 lc_zero_log.py 300 xy_map_zero.csv >/dev/null 2>&1 &
mark home; run "M107|G28|M400|G90|G1 Z5 F600"
C="G90"
for y in 20 60 100 140 170; do for x in 20 60 100 140 180; do C="$C|G1 X$x Y$y F12000|M400|G4 P1500"; done; done
mark pass1; run "$C"
C="G90"
for y in 170 140 100 60 20; do for x in 180 140 100 60 20; do C="$C|G1 X$x Y$y F12000|M400|G4 P1500"; done; done
mark pass2; run "$C"
mark DONE
