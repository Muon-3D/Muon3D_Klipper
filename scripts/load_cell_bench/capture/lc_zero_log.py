#!/usr/bin/env python3
"""Slow log of the load cell zero, for hours at a time.

Runs ON THE PRINTER.  Every ~0.5 s (1000 samples) it appends one CSV row:

  unix time, hotend C, hotend target, bed C, X, Y, Z, part fan (0-1),
  heatsink fan (0-1), heatsink air C, raw median, raw p2-p98 spread,
  load_cell_probe tare_counts

Use it to see the zero against temperature, position and time, and the
resting noise (the spread column) against fans.  It reconnects if klippy
restarts, so a FIRMWARE_RESTART does not end the log.

    nohup python3 lc_zero_log.py 10800 zero.csv &     # 3 hours
"""
import socket, json, sys, time
dur = float(sys.argv[1]); out = open(sys.argv[2], "a", buffering=1)
OBJ = {"extruder": ["temperature", "target"], "heater_bed": ["temperature", "target"],
       "toolhead": ["position"], "fan": ["speed"],
       "temperature_fan toolhead_fan_air": ["speed", "temperature"],
       "load_cell_probe": ["tare_counts"]}
t_end = time.time() + dur
st = {"he": 0, "tgt": 0, "bed": 0, "x": 0, "y": 0, "z": 0, "pf": 0, "hf": 0, "air": 0, "tare": 0}
def upd(r):
    e = r.get("extruder", {}); st["he"] = e.get("temperature", st["he"]); st["tgt"] = e.get("target", st["tgt"])
    st["bed"] = r.get("heater_bed", {}).get("temperature", st["bed"])
    p = r.get("toolhead", {}).get("position")
    if p: st["x"], st["y"], st["z"] = p[0], p[1], p[2]
    st["pf"] = r.get("fan", {}).get("speed", st["pf"])
    tf = r.get("temperature_fan toolhead_fan_air", {}); st["hf"] = tf.get("speed", st["hf"]); st["air"] = tf.get("temperature", st["air"])
    st["tare"] = r.get("load_cell_probe", {}).get("tare_counts", st["tare"])
while time.time() < t_end:
    try:
        s = socket.socket(socket.AF_UNIX); s.connect("/home/printer_admin/comms/klippy.sock")
        def send(i, m, p): s.sendall(json.dumps({"id": i, "method": m, "params": p}).encode() + b"\x03")
        send(1, "load_cell/dump_force", {"load_cell": "load_cell_probe", "response_template": {"k": "f"}})
        send(2, "objects/subscribe", {"objects": OBJ, "response_template": {"k": "s"}})
        acc = []; buf = b""; s.settimeout(2.0); last = time.time()
        while time.time() < t_end:
            try: d = s.recv(1 << 20)
            except socket.timeout:
                if time.time() - last > 10: break
                continue
            if not d: break
            last = time.time(); buf += d; *msgs, buf = buf.split(b"\x03")
            for m in msgs:
                m = json.loads(m); k = m.get("k")
                if m.get("id") == 2 and "result" in m: upd(m["result"].get("status", {}))
                elif k == "s": upd(m["params"].get("status", {}))
                elif k == "f":
                    for row in m["params"]["data"]:
                        acc.append(row[2])
                        if len(acc) >= 1000:
                            acc.sort()
                            out.write("%.1f,%.1f,%.0f,%.1f,%.1f,%.1f,%.2f,%.2f,%.2f,%.1f,%d,%d,%d\n" % (
                                time.time(), st["he"], st["tgt"], st["bed"], st["x"], st["y"], st["z"],
                                st["pf"], st["hf"], st["air"], acc[500], acc[-20] - acc[19], st["tare"]))
                            acc = []
    except Exception as e:
        out.write("#reconnect %s %s\n" % (time.time(), e))
    time.sleep(3)
