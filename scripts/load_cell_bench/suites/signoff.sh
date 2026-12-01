#!/bin/bash
# SIGN-OFF: is this printer's load cell good enough to ship?  ~50 min.
# Runs S1 (resting noise), S8 (the regression battery) and S9 (homes from
# the park height, cold and hot) and gives one PASS or FAIL.  Needs the
# plate fitted, a clean nozzle, filament loaded (the wipe), and nobody
# touching the printer.  Every verdict and its limits: README, "Tiers".
#
#   cd /home/lc-bench && ./signoff.sh        (writes signoff_<date>/)
#
# The analysis runs here with Klipper's own Python (it has numpy).
PY=${PY:-/opt/klipper/klippy_env/bin/python}
L=/home/printer_data/logs/klippy.log
OUT=signoff_$(date +%Y%m%d_%H%M%S)
mkdir -p "$OUT"
first=$(wc -l < $L)
LOG=$OUT/rest_noise.log ./rest_noise.sh
mv rest_*.jsonl "$OUT"/ 2>/dev/null
LOG=$OUT/validate.log TAG=signoff ./validate.sh
mv signoff_*.jsonl "$OUT"/ 2>/dev/null
LOG=$OUT/long_home.log ./long_home.sh
mv long_home.jsonl "$OUT"/ 2>/dev/null
sed -n "${first},\$p" $L > "$OUT/klippy_part.log"
part(){ # the klippy.log lines from this suite log's first mark on
  local start=$(grep -m1 '^=== ' "$1" | awk '{print $5}')
  sed -n "$((start - first + 1)),\$p" "$OUT/klippy_part.log"; }
rc=0
echo "== S1 resting noise" | tee "$OUT/VERDICT.txt"
$PY noise_report.py "$OUT"/rest_*.jsonl --verdict | tee -a "$OUT/VERDICT.txt" || rc=1
for s in validate long_home; do
  echo "== $s" | tee -a "$OUT/VERDICT.txt"
  part "$OUT/$s.log" > "$OUT/klippy_$s.log"
  $PY phase_report.py "$OUT/$s.log" "$OUT/klippy_$s.log" --verdict | tee -a "$OUT/VERDICT.txt" || rc=1
done
echo | tee -a "$OUT/VERDICT.txt"
if [ $rc = 0 ]; then echo "SIGN-OFF: PASS" | tee -a "$OUT/VERDICT.txt"
else echo "SIGN-OFF: FAIL (see $OUT/VERDICT.txt)" | tee -a "$OUT/VERDICT.txt"; fi
exit $rc
