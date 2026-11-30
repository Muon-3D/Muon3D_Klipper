cd /root/r5w
OUT=/mnt/c/Users/jack/rev86-r5/r5/out/rest.out
: > $OUT
for f in test/klippy/contact_guard*.test; do
  timeout 240 /root/kan462-venv/bin/python scripts/test_klippy.py -d /mnt/c/Users/jack/rev86-dict -t /tmp/r5rep $f > /tmp/r5rep/x.log 2>&1
  echo "$? $f" >> $OUT
done
echo DONE >> $OUT
