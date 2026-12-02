# Sourced by every suite.  Runs ON THE PRINTER from the directory that holds
# kgcode.py, lc_record.py and lc_zero_log.py (copy capture/*.py and
# suites/*.sh there; the README says how).
#
#   mark <phase>        writes "=== <phase> <unix time> line <klippy.log line>"
#   run "<g1>|<g2>|..." sends the commands in order and waits for each
#   rec <file> <secs>   starts lc_record.py in the background (then: wait)
#
# Every wait in a suite is bounded.  kgcode.py cannot cancel a command klippy
# is already running, so never wait for a temperature the printer may not
# reach (cooling towards ambient over a hot bed): use G4 instead.
L=/home/printer_data/logs/klippy.log
LOG=${LOG:-$(basename "$0" .sh)_$(date +%Y%m%d_%H%M%S).log}
mark(){ echo "=== $1 $(date +%s) line $(wc -l < $L)" >> "$LOG"; }
run(){ local IFS="|"; timeout "${2:-900}" python3 kgcode.py $1 >> "$LOG" 2>&1; }
rec(){ python3 lc_record.py "$2" "$1" >/dev/null 2>&1 & }
# n touches at the current X/Y, one PROBE (config samples) each, gap ms apart
touches(){ local n=$1 gap=$2 C="G90|G1 Z5 F600|M400"; for i in $(seq "$n"); do C="$C|PROBE|G1 Z5 F600|M400|G4 P$gap"; done; run "$C"; }
