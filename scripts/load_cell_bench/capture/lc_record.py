#!/usr/bin/env python3
"""Record the raw load cell stream and the motion that goes with it.

Runs ON THE PRINTER (it talks to klippy's API socket), for DURATION seconds,
and writes one JSON message per line to OUT.  Every stream is stamped on the
MCU print_time clock, so they line up exactly:

  k=force   load_cell/dump_force: [time, grams|None, raw counts, tare counts]
            at the ADC rate (~1940 sps on a B1)
  k=tap     load_cell_probe/dump_taps: the samples of each tap
  k=step    stepper_z step queue (motion_report/dump_stepper)
  k=sx/sy   stepper_x / stepper_y step queues
  k=status  load_cell_probe.last_trigger_time / last_z_result and
            contact_guard.contact / load, as they change

The raw counts are the ADC reading; a press on the nozzle LOWERS them on a
B1 (press_direction -1).  "press load" in the analysis is -(raw - tare).

    python3 lc_record.py 120 out.jsonl            # 2 minutes
    python3 lc_record.py 120 out.jsonl --no-xy    # Z only, smaller file

About 5 MB a minute.  Start it before the commands it should see, in the
background, then `wait` for it.
"""
import json, socket, sys, time

SOCK = "/home/printer_admin/comms/klippy.sock"


def main():
    dur = float(sys.argv[1])
    out = sys.argv[2]
    xy = '--no-xy' not in sys.argv
    s = socket.socket(socket.AF_UNIX)
    s.connect(SOCK)

    def send(i, method, params):
        s.sendall(json.dumps({"id": i, "method": method,
                              "params": params}).encode() + b"\x03")
    send(1, "load_cell/dump_force", {"load_cell": "load_cell_probe",
                                     "response_template": {"k": "force"}})
    send(2, "load_cell_probe/dump_taps", {
        "load_cell_probe": "load_cell_probe",
        "response_template": {"k": "tap"}})
    send(3, "motion_report/dump_stepper", {
        "name": "stepper_z", "response_template": {"k": "step"}})
    if xy:
        send(5, "motion_report/dump_stepper", {
            "name": "stepper_x", "response_template": {"k": "sx"}})
        send(6, "motion_report/dump_stepper", {
            "name": "stepper_y", "response_template": {"k": "sy"}})
    send(4, "objects/subscribe", {"objects": {
        "load_cell_probe": ["last_trigger_time", "last_z_result"],
        "contact_guard": ["contact", "load"]},
        "response_template": {"k": "status"}})
    buf = b""
    end = time.time() + dur
    s.settimeout(0.5)
    with open(out, "w") as f:
        while time.time() < end:
            try:
                d = s.recv(1 << 20)
            except socket.timeout:
                continue
            if not d:
                break
            buf += d
            *msgs, buf = buf.split(b"\x03")
            for m in msgs:
                f.write(m.decode() + "\n")


if __name__ == '__main__':
    main()
