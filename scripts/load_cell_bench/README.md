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
- **`analysis/`** turns a capture or a suite log into the numbers below. It
  needs numpy (and scipy for `filters.py`): a PC, or the printer's own
  `/opt/klipper/klippy_env/bin/python`, which is what `signoff.sh` and
  `service.sh` use.

## Which suites, when (the tiers)

| Tier | When | Run | Time | Result |
|---|---|---|---|---|
| **Sign-off** | Every new printer, before it ships | `signoff.sh` (S1, S8, S9) | ~50 min | One PASS or FAIL, in `signoff_<date>/VERDICT.txt` |
| **Hot end service** | After a hot end, silicone sock or toolhead change | `service.sh` (S4, S1, short S8) | ~25 min | One PASS or FAIL. A FAIL on S4 means refit the sock |
| **Development** | Any probing change, or a hardware experiment | S8 before and after, plus whichever of S2, S3, S5, S6, S7, S10 and S11 the change touches | varies | Numbers to compare with the reference results below |

The sign-off and service runs need the plate fitted, a clean nozzle and
nobody touching the printer. They need no filament; the wipe works without
it.

### The PASS / FAIL limits

They are bradawl's reference results with a margin. They are provisional
until more units have run them; the sock-off run sets the S4 floor.

| Check | Tool | FAIL when |
|---|---|---|
| Resting noise, fans off (S1) | `noise_report.py --verdict` | sd over 5k counts, or a 2-98 % spread over 40k |
| Probing events (S8, S9) | `phase_report.py --verdict` | any ceiling or wrong-way abort, tolerance failure, no trigger, overload error, load cell fault, rejected baseline, or failed command |
| Retried events (S8, S9) | `phase_report.py --verdict` | more than 2 in the run: wrong-way re-tares, early triggers, tolerance retries, overload retries, failed nozzle checks, re-meshes |
| PROBE_ACCURACY (S8) | `phase_report.py --verdict` | sd 5 um or more, first sample left out |
| Mesh drift (S8) | `phase_report.py --verdict` | the Z home point moves more than 0.04 mm during a mesh |
| Friction after X/Y moves (S4) | `relax_report.py --verdict` | over 80k of drift seen after a 0.2 s settle, or over 60k left 500 ms after a move |

## Running a suite

```
# on the PC, from this directory: everything goes into one directory
scp capture/*.py suites/*.sh analysis/*.py root@<printer>:/home/lc-bench/
ssh root@<printer>
cd /home/lc-bench
nohup ./signoff.sh > signoff_console.txt 2>&1 &   # or any one suite
grep === signoff_*/validate.log                    # progress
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
  the bad speeds. Since 2026-12-01 every tap runs at 5 mm/s and the home's
  search descends at 10 mm/s, the two clean speeds here; 15 mm/s (a quarter
  step at 225 Hz) is not clean.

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
- **Do not go above 135 C here** (ooze). S10 measures growth from 135 C to
  print temperature, with a nozzle that cannot ooze.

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

### S8 `validate.sh`: regression battery (35 min; `SHORT=1` 15 min)

- **What it does:**
  - Cold: 5 full G28s, PROBE_ACCURACY at the configured speed and at
    10 mm/s, 3 plain meshes and 3 fast meshes.
  - Then, at 65 / 135 C, PRINT_START's probing 3 times, as PRINT_START runs
    it: G28, the wipe, G28 Z with the nozzle check, and the mesh between two
    taps at the Z home point (the mesh drift check).
  - `SHORT=1` (the service tier): 3 G28s, one PROBE_ACCURACY, one plain and
    one fast mesh, one hot cycle.
- **How to use it:** run it before and after a change, for example
  `TAG=before` and `TAG=after`, and compare with `phase_report.py`.
- **Pass:** `phase_report.py --verdict` (the limits are in the tiers table).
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

### S10 `thermal_comp.sh`: hot end growth to print temperature (50 min)

- **Needs a nozzle that cannot ooze:** a clean, unused nozzle, or the
  filament unloaded and the nozzle wiped. The suite refuses to start without
  `CLEAN=1`.
- **What it does:** soaks the bed at 65 C for 10 min, homes Z once at
  135 C, then probes the Z home point 5 times after a 3 min soak at 135,
  170, 200, 230 and 260 C going up, and 230, 200, 170 and 135 C coming down,
  with no re-home.
- **Analysis:** `thermal_fit.py thermal_comp.log klippy_part.log` prints each
  temperature's Z against 135 C and the rising slope in um per C. That slope
  is PRINT_START's `variable_hotend_growth_um_per_c`.
- **Bradawl, to 135 C only (S6):** 0.16-0.17 um per C on the way up, which is
  what PRINT_START uses until S10 has run (+13 um for PLA at 210 C, +21 um at
  260 C).

### S11 `post_wipe.sh`: how the nozzle's height settles after the wipe (15 min)

- **What it does:** at 65 / 135 C, three cycles of G28, the wipe and G28 Z,
  each followed by a tap at the Z home point every 10 s for 150 s.
- **Analysis:** `phase_report.py post_wipe.log klippy_part.log --values`. Each
  `settle_<n>` phase lists its taps in order: the drift curve.
- **Bradawl, sock on:** the Z home point read ~50 um low a minute after G28
  Z, and two meshes 22 s apart differed by 20-50 um. PRINT_START's mesh drift
  check catches this case.
- **Sock off:** if the curve stays, it is thermal (the hot end cooling from
  the 200 C wipe). If it flattens, it was the sock's friction after the
  wipe's scrubbing.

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
| "Load cell fault ... (load_cell_fault)"; the printer refuses to print or home Z | A zero at rest at the ADC's rail (-8388608 or +8388607): a broken cell, bridge or cable. Latched until `LOAD_CELL_FAULT_RESET` | any (the zero log shows it) |
| "went past the load cell's safe range ... (load_cell_overload)" | Two overload stops in a row: something pressing on the nozzle, a crash, or a probe too fast for the spring | S3 |
| "nozzle check FAILED" in klippy.log, and PRINT_START wipes twice | The confirm taps after the wipe disagreed: plastic on the nozzle | S7, S8 |
| "meshing once more" in the console | The Z home point moved more than 0.04 mm during the mesh: the hot end still settling after the wipe | S8, S11 |
| The first touch of a home lands lower and the home fails on a soft-spring unit with the buzz filter on | The raw range wins the race against the filter's delay: turn the buzz filter off for that printer | S3 |
