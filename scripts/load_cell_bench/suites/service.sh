#!/bin/bash
# HOT END SERVICE: after a hot end, silicone sock or toolhead change, is the
# hot end free in its mount?  ~25 min.  Runs S4 (how far the zero jumps and
# creeps after X/Y moves: the friction a tight or oversized sock adds), S1
# (resting noise) and a short S8 (SHORT=1), and gives one PASS or FAIL.  A
# FAIL on S4 means: refit the sock, check nothing touches the hot end.
#
#   cd /home/lc-bench && ./service.sh        (writes service_<date>/)
PY=${PY:-/opt/klipper/klippy_env/bin/python}
L=/home/printer_data/logs/klippy.log
OUT=service_$(date +%Y%m%d_%H%M%S)
mkdir -p "$OUT"
first=$(wc -l < $L)
LOG=$OUT/relax.log ./relax.sh
mv relax.jsonl "$OUT"/ 2>/dev/null
LOG=$OUT/rest_noise.log ./rest_noise.sh
mv rest_*.jsonl "$OUT"/ 2>/dev/null
LOG=$OUT/validate.log TAG=service SHORT=1 ./validate.sh
mv service_*.jsonl "$OUT"/ 2>/dev/null
sed -n "${first},\$p" $L > "$OUT/klippy_part.log"
start=$(grep -m1 '^=== ' "$OUT/validate.log" | awk '{print $5}')
sed -n "$((start - first + 1)),\$p" "$OUT/klippy_part.log" > "$OUT/klippy_validate.log"
rc=0
echo "== S4 friction after X/Y moves" | tee "$OUT/VERDICT.txt"
$PY relax_report.py "$OUT/relax.jsonl" --verdict | tee -a "$OUT/VERDICT.txt" || rc=1
echo "== S1 resting noise" | tee -a "$OUT/VERDICT.txt"
$PY noise_report.py "$OUT"/rest_*.jsonl --verdict | tee -a "$OUT/VERDICT.txt" || rc=1
echo "== S8 short" | tee -a "$OUT/VERDICT.txt"
$PY phase_report.py "$OUT/validate.log" "$OUT/klippy_validate.log" --verdict | tee -a "$OUT/VERDICT.txt" || rc=1
echo | tee -a "$OUT/VERDICT.txt"
if [ $rc = 0 ]; then echo "SERVICE CHECK: PASS" | tee -a "$OUT/VERDICT.txt"
else echo "SERVICE CHECK: FAIL (see $OUT/VERDICT.txt)" | tee -a "$OUT/VERDICT.txt"; fi
exit $rc
