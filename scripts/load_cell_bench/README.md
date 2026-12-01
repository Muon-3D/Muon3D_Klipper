# Load cell bench suites (B1 nozzle load cell)

These are the tests that characterised the B1 nozzle load cell on bradawl
(30 Nov - 1 Dec 2026). Each one measures one behaviour, says what a healthy
unit shows, and shows what a fault looks like. Use them to check a new unit,
a hardware change (spring, sock, mount), or a change to the probing code.

There are three layers:

- **`capture/`** runs on the printer and records data.
  - `lc_record.py` records the raw load cell at about 1940 sps, the Z, X and
    Y step streams, and the trigger times. All of them share the MCU clock,
    so you can line up the load with the motion to within one sample.
  - `lc_zero_log.py` logs the resting zero, the noise, the temperatures and
    the fans every 0.5 s, for hours.
  - `kgcode.py` sends gcode through klippy's socket and waits for each
    command.
- **`suites/`** runs on the printer. Each suite is one shell script. Every
  phase writes `=== <phase> <unix time> line <klippy.log line>` to the
  suite's log.
- **`analysis/`** runs on a PC with numpy and scipy. It turns a capture or a
  suite log into the numbers below.

## Running a suite

```
# on the PC, from this directory
scp capture/*.py suites/*.sh root@<printer>:/home/lc-bench/
ssh root@<printer>
cd /home/lc-bench
nohup ./validate.sh > /dev/null 2>&1 &        # TAG=before ./validate.sh ...
grep === validate_*.log                       # progress
```

**Developer mode.** Turn it on (Settings, or `/home/printer_admin/systemd/klipper.env`
pointing at the dev clone). Without it, muon_guard refuses commands that are
off the client allowlist, such as `SET_KINEMATIC_POSITION`. With it, every
suite here runs. Put the printer back to stock afterwards.

**Bound every wait.** `kgcode.py` cannot cancel a command that klippy is
already running. On 1 Dec, a `TEMPERATURE_WAIT ... MAXIMUM=35` over a 65 C
bed never finished and blocked every later command; only an emergency stop
cleared it. Wait for heating with `TEMPERATURE_WAIT MINIMUM=`. Wait for
cooling with `G4`.

**Wipe the nozzle before any hot test.** Above about 135 C the nozzle oozes,
even with no filament loaded. A probe then measures the plastic, not the
nozzle (see S7).

To analyse a run, copy back the suite log, the captures and the part of
`klippy.log` the log names:

```
scp root@<printer>:/home/lc-bench/{*.log,*.jsonl,*.csv} .
ssh root@<printer> "sed -n '<first line>,\$p' /home/printer_data/logs/klippy.log" > klippy_part.log
python3 analysis/phase_report.py validate_before.log klippy_part.log --values
```

## The suites

Each "Bradawl" line below is the reference result: B1, stiff preload spring,
silicone sock, 100 Hz buzz filter unless stated otherwise.

### S1 `rest_noise.sh`: resting noise and fans (2 min)

- **What it does:** holds the nozzle at Z5 and records 10 s with all fans
  off, 10 s with the part fan at 25 %, and 10 s with it at 100 %. Each state
  is its own capture.
- **Analysis:** `noise_report.py rest_off.jsonl rest_part25.jsonl rest_part100.jsonl`
- **Bradawl:**
  - Cold, all fans off: sd about 1k (5-15k counts peak-to-peak).
  - Heatsink fan running (the hot end above ~50 C): sd about 10k, at
    570 Hz. The 100 Hz buzz filter removes it.
  - Part fan at 25 %: sd about 9k. At 100 %: sd 69k, 237k p-p, which reaches
    the 120k trigger.
  - Compare the sd and the 2-98 % spread, not the full peak-to-peak, which
    one spike can dominate.
- **Look for:**
  - Fans-off noise well over 20k p-p means a loose part or something rubbing.
  - PRINT_START must keep the part fan off while it probes (it sends `M107`).

### S2 `air_sweep.sh`: Z motion noise in the air (2 min)

- **What it does:** homes, then moves Z up 2.5 mm at each speed.
- **Analysis:** `air_sweep_report.py capture.jsonl 2,3,3.5,4,4.5,5,6,8,10`
- **The physics:** the Z full-step rate is 60 Hz per mm/s on a B1 (1.2 motor
  turns per 4 mm). It excites a toolhead mode at 230-270 Hz.
- **Bradawl, raw signal (p-p):**

| Speed (mm/s) | 2 | 3 | 3.5 | 4 | 4.5 | 5 | 6 | 8 | 10 |
|---|---|---|---|---|---|---|---|---|---|
| Raw | 43k | 60k | 135k | **253k** | **385k** | 61k | 82k | **204k** | 87k |
| With the 100 Hz buzz filter | 13k | 15k | 44k | 64k | 67k | 15k | 22k | 41k | 20k |

  At 3.5-4.5 mm/s and at 8 mm/s (half-step) the raw signal goes past the
  trigger, so an unfiltered probe fires in mid-air.

- **Look for:** where the peaks sit on your unit. If the mode moves, so do
  the bad speeds.

### S3 `probe_sweep.sh`: repeatability against speed and trigger (6 min)

- **What it does:** runs `PROBE_ACCURACY SAMPLES=10` at each speed, then at
  each trigger level.
- **Analysis:** `phase_report.py` for the sd and range of each phase, and
  `taps_report.py capture.jsonl --filters` for each tap in detail.
- **Bradawl, filtered:** sd 1-3 um at 3, 4, 4.5, 5, 8 and 10 mm/s.
  - The mean z falls about 5 um for each extra mm/s, because the trigger is
    detected late. This is a constant offset, but only if the home and the
    mesh use the same speed.
- **Bradawl, unfiltered:**
  - 4, 6 and 8 mm/s fail with mid-air triggers.
  - A 60k or 90k trigger fails at any speed. The kick at the start of the
    descent fires the probe in either direction, because the wrong-way stop
    is 1 x the trigger.
  - 200k and 300k triggers repeat no better than 120k; they only press
    harder.
- **taps_report columns:**
  - `onset->trig`: the detection delay, 6-8 ms. Times the speed, this is how
    far below first contact the trigger lands.
  - `pre-contact`: the worst press-side noise before contact. It must stay
    well under the trigger.
  - A tap with no onset whose trigger z is well above the others: a
    mid-air trigger.

### S4 `relax.sh`: how the zero settles after X/Y moves (4 min)

- **What it does:** at Z5, long and short X, Y and diagonal moves at 5000 and
  15000 mm/s^2, holding 4 s after each.
- **Analysis:** `relax_report.py capture.jsonl`
- **Bradawl:**
  - The zero jumps 170-900k after a 120 mm move. The sign follows the
    direction, and acceleration barely matters.
  - It then creeps back: 20-130k left at 100 ms, 10-40k at 500 ms, about 10k
    at 2 s.
  - A tare taken N ms after the move sees, at worst, this much drift over a
    0.6 s descent:

| N (ms) | Raw | 100 Hz buzz | + 1.5 Hz drift filter |
|---|---|---|---|
| 50 | 156k | 155k | 133k |
| 100 | 72k | 71k | 48k |
| 200 | 39k | 38k | 15k |
| 300 | 26k | 26k | 11k |

- **Why it matters:**
  - Drift toward a press gives an early, mid-air trigger, after a -X/-Y
    move.
  - Drift away from it gives a wrong-way abort, after a +X/+Y move.
  - This is the case for `tare_settle_time` (0.2 s).

### S5 `xy_map.sh`: the zero across the bed, out and back (3 min)

- **What it does:** visits a 5 x 5 grid at Z5 in one order, then in reverse,
  with the zero log running.
- **Bradawl (sock fitted, 135 C):**
  - The zero spans 1.2M on the first pass and 0.46M on the return.
  - At one point, the two passes differed by up to 0.67M.
  - So the zero follows the last move, not the position: friction
    hysteresis in the hot end's mount.
- **Look for:** a unit with a free hot end shows a small span and passes that
  agree. Repeat this after any change to the mount, the sock or the spring.
  This is the test to run sock off and sock on.

### S6 `thermal.sh`: hot end growth with temperature (20 min)

- **What it does:** homes once with a cool, wiped nozzle and the bed at 65 C.
  It then probes 5 times at each of 70, 100 and 135 C, and back down at 100
  and 70 C, with no re-home.
- **Bradawl:**

| Hot end | Heating up | Cooling back down |
|---|---|---|
| 70 C | +4 um | -17 um |
| 100 C | +9 um | -0.5 um |
| 135 C | +15 um | - |

  - Copper alone (18 mm) would give about 0.3 um/K. The measured change is
    smaller going up and shows about 20 um of hysteresis.
  - The first taps after each temperature step read 5-13 um high, then
    settle.
- **Do not go above 135 C here** (ooze). Measuring growth from 135 C to
  print temperature needs another method: a dial gauge, or first-layer
  prints.

### S7 `production_flow.sh`: PRINT_START's probing, repeated (15 min per run)

- **What it does:** with the bed at 65 C and the hot end at 135 C, it runs
  PRINT_START's sequence:
  1. `G28 TOLERANCE=1`
  2. `NOZZLE_WIPE_SMART`
  3. `G28 Z X_OFFSET=-5`
  4. 30 touches 5 s apart
  5. a plain `BED_MESH_CALIBRATE`
  6. the fast mesh
- **Bradawl, wiped:**
  - G28 Z repeats to about 6 um between runs.
  - The 30 touches are flat: sd 3.5-6 um, with the first up to 17 um deep.
  - Before the settle and reference fix, every fast mesh aborted on the
    ceiling, and plain meshes aborted on the wrong-way rule or triggered in
    mid-air on the first tap after a long move. See S8.
- **Bradawl, unwiped:** the touches walk 3-7 um per touch at 135 C. After a
  200 C soak they walked 1.4 mm in 32 touches. That is plastic being
  squashed on the nozzle: the contact onset z itself moves.

### S8 `validate.sh`: regression battery (35 min)

- **What it does:**
  - Cold: 5 full G28s, PROBE_ACCURACY at 4 and 5 mm/s, 3 plain meshes and 3
    fast meshes.
  - Then, at 65 / 135 C, PRINT_START's probing 3 times.
- **How to use it:** run it before and after a change, for example
  `TAG=before` and `TAG=after`, and compare with `phase_report.py`.
- **Pass:**
  - Every event column is 0: no ceiling or wrong-way aborts, no early
    triggers, no failed command.
  - Tolerance retries are rare.
  - PROBE_ACCURACY sd is under 5 um.
- **Bradawl, shipping code (100 Hz filter only):** all 6 fast meshes
  aborted on the ceiling; cold homes passed only on 16 wrong-way re-tares.
- **Bradawl, the final branch:** every event column 0; fast meshes 6 of 6
  (21-22 s); cold mesh points repeat to 5 um median (24 um worst), hot to
  20 um (44 um worst, the hot end still settling after the wipe); G28 Z after
  the wipe within 11 um over 3 runs; PROBE_ACCURACY sd 4.4 um at 4 mm/s and
  2.0 um at 5 mm/s.

### S9 `long_home.sh`: Z homes from the park height, cold and hot (12 min)

- **What it does:** 3 plain G28s (each parks high, so the next descends
  ~150 mm), then heats to 135 C and runs PRINT_START's `G28 TOLERANCE=1`
  from the park height 3 times.
- **Bradawl:**
  - Without the drift stage and the creep allowance, the zero creeps 20-40k
    counts a second the wrong way when cold (wrong-way stops, re-tares). When
    freshly hot it crept 125k toward the press in 11 s; the trigger fired
    ~40 mm above the bed and the home failed.
  - With them: 3 of 3 cold, 3 of 3 hot, no retries.

## Failure signatures

| What you see | What it is | Suite |
|---|---|---|
| Each retry of a home lands ~0.28 mm higher | Mid-air trigger from Z resonance at the probe speed | S2, S3 |
| Home: "moved the wrong way" and a re-tare, or a false touch far above the bed | Zero creep over a long (~15 s) fast descent | S9 |
| "load ... exceeded the safety ceiling" with the nozzle mm above the bed, on a mesh | Stale MCUTARE reference after an XY move | S4, S8 |
| "moved the wrong way", or a mid-air trigger, on the first tap after a long move | Zero creep after XY travel, tare taken on arrival | S4 |
| Contact onset z walks the same way every touch | Plastic on the nozzle, or the hot end slipping | S7 (wipe first) |
| Zero jumps with the direction of the last move | Friction in the hot end mount or the sock | S5 |
| One touch reads 10-25 um deep, then the rest agree | First-touch effect after a move or a temperature step | S3, S6, S7 |
| Resting noise far above 15k p-p | A fan, or a loose part | S1 |
| The cell sits at -8388608 | ADC rail: wiring, or the hot end jammed hard against the cell | any (the zero log shows it) |
