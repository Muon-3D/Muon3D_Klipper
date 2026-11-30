pkill -f wsl_repro.sh; pkill -f test_klippy; pkill -f klippy.py
rm -rf /root/r5w && mkdir -p /root/r5w && cd /mnt/c/Users/jack/rev86-r5 && cp -r klippy scripts test config /root/r5w/ 2>/dev/null
cd /root/r5w
mkdir -p /tmp/r5rep
OUT=/mnt/c/Users/jack/rev86-r5/r5/out/repro.out
: > $OUT
for t in contact_guard_rezero_pressing contact_guard_m1home_rezero rev86_skp_fake_clearance rev86_forcemove_rezero rev86_xyhome_absorbs rev86_staircase rev86_stepper_disable_rezero rev86_control contact_guard_m1home contact_guard_motor_off_rezero contact_guard_rezero_low contact_guard_skp_clearance_refuse contact_guard_staircase_refuse contact_guard_xyhome_refuse load_cell; do
  [ -f test/klippy/$t.test ] || { echo "missing $t" >> $OUT; continue; }
  timeout 240 /root/kan462-venv/bin/python scripts/test_klippy.py -d /mnt/c/Users/jack/rev86-dict -t /tmp/r5rep test/klippy/$t.test > /tmp/r5rep/$t.log 2>&1
  echo "$? $t | $(grep -o 'contact_guard[.a-z_]* is [A-Za-z0-9]*, expected[^)]*)\|refused move.*\|re-zero needs[^\"]*' /tmp/r5rep/$t.log | head -1)" >> $OUT
done
echo DONE >> $OUT
