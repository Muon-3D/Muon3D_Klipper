cd /mnt/c/Users/jack/rev86-r5
mkdir -p /tmp/r5rep
: > r5/out/repro.out
for t in contact_guard_rezero_pressing contact_guard_m1home_rezero rev86_skp_fake_clearance rev86_forcemove_rezero rev86_xyhome_absorbs rev86_staircase rev86_stepper_disable_rezero rev86_control load_cell; do
  timeout 240 /root/kan462-venv/bin/python scripts/test_klippy.py -d /mnt/c/Users/jack/rev86-dict -t /tmp/r5rep test/klippy/$t.test > /tmp/r5rep/$t.log 2>&1
  echo "$? $t | $(grep -o 'contact_guard[.a-z_]* is [A-Za-z0-9]*, expected[^)]*)\|refused move.*\|re-zero needs[^\"]*' /tmp/r5rep/$t.log | head -1)" >> r5/out/repro.out
done
echo DONE >> r5/out/repro.out
