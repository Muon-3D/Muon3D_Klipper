#!/bin/bash
# S1 Resting noise and fans.  ~2 min, cold, homed.  Needs: nothing loaded.
# Holds the nozzle at Z5 over the bed centre and records 10 s each with: all
# fans off, the part fan at 25 %, the part fan at 100 %.
# Expect (bradawl, 2026-12-01): fans off 5-15k peak-to-peak (sd ~1k); part
# fan 25 % ~180k p-p.  The part fan must be off for any probing (PRINT_START
# sends M107); the heatsink fan's effect shows in the hot suites.
. ./common.sh
mark home; run "M107|G28|M400|G90|G1 X100 Y90 Z5 F6000|M400|G4 P2000"
rec rest_noise.jsonl 45
mark fans_off; run "M107|G4 P10000"
mark part25; run "M106 S64|G4 P10000"
mark part100; run "M106 S255|G4 P10000"
mark off; run "M107|G4 P2000"
wait; mark DONE
