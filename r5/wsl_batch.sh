cd /mnt/c/Users/jack/rev86-r5
mkdir -p /tmp/r5tmp
: > r5/out/batch.out
for t in test/klippy/contact_guard*.test test/klippy/load_cell.test; do
  timeout 300 /root/kan462-venv/bin/python scripts/test_klippy.py -d /mnt/c/Users/jack/rev86-dict -t /tmp/r5tmp "$t" > /tmp/r5tmp/last.log 2>&1
  echo "$? $t" >> r5/out/batch.out
done
echo DONE >> r5/out/batch.out
