#!/usr/bin/env python3
"""Send gcode to klippy one command at a time and wait for each to finish.

Runs ON THE PRINTER.  It talks to klippy's own API socket, so it bypasses
Moonraker's client allowlist, but klippy's muon_guard still applies: outside
developer mode, commands off the allowlist (SET_KINEMATIC_POSITION, ...) are
refused.  Prints one line per command: start, end, command, result.

    python3 kgcode.py "G28" "M400" "PROBE_ACCURACY SAMPLES=10"

WARNING: killing this script does NOT cancel a command klippy is already
running.  A TEMPERATURE_WAIT towards a temperature the printer cannot reach
(for example MAXIMUM=35 over a 65 C bed) blocks every later command until
it is met; only an emergency stop clears it.  Bound every wait.
"""
import json, socket, sys, time

SOCK = "/home/printer_admin/comms/klippy.sock"


def main():
    s = socket.socket(socket.AF_UNIX)
    s.connect(SOCK)
    buf = b""
    for i, line in enumerate(sys.argv[1:]):
        t = time.time()
        s.sendall(json.dumps({"id": i, "method": "gcode/script",
                              "params": {"script": line}}).encode() + b"\x03")
        r = None
        while r is None:
            while b"\x03" not in buf:
                buf += s.recv(65536)
            m, buf = buf.split(b"\x03", 1)
            msg = json.loads(m)
            if msg.get("id") == i:
                r = msg
        print("%.3f %.3f %s -> %s" % (
            t, time.time(), line,
            r.get("error", {}).get("message", "ok")), flush=True)


if __name__ == '__main__':
    main()
