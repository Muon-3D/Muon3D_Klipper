
---

# Round 5 (final): commit 47971b0c ("the unlock press clears its retract's guard offset")

- Reviewer: independent Claude subagent, 2026-10-22, fresh clone at `C:\Users\jack\rev86-r5`. I read `contact_guard.py` in full at 47971b0c, the d5784e9c and 47971b0c diffs, `gcode.py`'s error path, and the shipped `toolhead.cfg`, `homing.cfg`, `print.cfg`, `position.cfg` and `core.cfg` (`[contact_guard]`, `[stepper_z]`, the unlock button, `[force_move]`). Nothing was pushed, nothing was commented on, and nothing ran on a printer.
- Repros, all untracked: `C:\Users\jack\rev86-r5\r5\` (`r5_unit.py`, `r5_g28.py`, `r5_noop.py`, plus the round 2 to 4 scripts copied in). Output is in `r5\out\`. Run them with `python r5/<name>.py` from the clone root.

## Verdict: FIX FIRST (two small changes, then READY FOR BENCH)

No new way to drag a pressing nozzle came out of this round. Every earlier fail-open case stays closed, and the new pieces (fail closed on stale data, the post-trigger wait, REZERO's plateau and contact-level checks, the override anchor, the own-refusal identity match) hold up. Two things should change before Jack stands at the machine:

1. **R5-1 (HIGH, recovery, and it leads to a known crash path).** On the M1, a plain `G28` still does not recover a false latch. `_HOME_Y`'s `AXIS_PROTECTED_MOVE AXIS=Y` starts a homing move before any samples from after the Z lift have arrived, and `_handle_homing_move_begin` sets `lift_zero = None`. The tension offset then latches again, and `_HOME_X`'s `G1 Y10` is refused. That refusal aborts `_HOME_X` after its `SET_KINEMATIC_POSITION ... SET_HOMED=YX/Z` placeholders, which is exactly the fake-homed state from KAN-573: on boxwood on 19 Oct, BED_MESH then probed a full stroke on a false frame. R4-4 is only half closed: `G28 Z` recovers, but `G28` does not.
2. **R5-2 (design, human safety): the unlock macro's Z motion.** It is not a fail-open hole: a real touch under the nozzle latches again on the return, and a thumb that comes off the button mid-lift leaves the latch in place. But it moves Z on every armed press, at the one moment a person's hand is certain to be on the toolhead, and the motion is not needed for the problem it was added for. Recommendation: no motion. Details below.

Two smaller items can follow after the bench: R5-3 (a latched contact is judged before a queued lift has run) and R5-4 (a stuck ADC value reads as live data). The two open items from the brief, restart while pressing and a stuck sensor, are covered under R5-5 and R5-4.

## Earlier findings re-checked at 47971b0c

| Finding | Result now | Evidence |
|---|---|---|
| R1-A SKP fake clearance | closed | batch repro `rev86_skp_fake_clearance` (see Test runs) |
| R1-B FORCE_MOVE then REZERO | closed | batch repro `rev86_forcemove_rezero` |
| R1-C X/Y homing absorbs a touch | closed | batch repro `rev86_xyhome_absorbs` |
| R1-D staircase relock | closed | batch repro `rev86_staircase` |
| R2-1 drift lockout | as designed: pressing drift latches (15 s at 9000/s), a real 1 mm lift clears it | `r2_unit.py`; its "lift" only sets toolhead Z with no trapq motion, so "still latched" there is expected |
| R2-2 REZERO dead on the M1 | closed: the override probe grants trust | PR test `contact_guard_m1home_rezero` |
| R2-3 Z motor off, then REZERO | closed | `rev86_stepper_disable_rezero`, PR unit test |
| R3-a descent at the plateau re-zeroes | closed: latched, only rise counts, and out-of-range samples restart the window | `r3_unit.py` (a): refused at 1.80 M and 1.83 M |
| R3-b slow creep absorbed | closed: 5000/s latches at 27 s, 22000/s at 6.2 s | `r3_unit.py` (b) |
| R3-c / R4-7 own refusal drops Z trust | closed for errors raised through `gcode.py`: `sys.exc_info()` is set there, because `send_event("gcode:command_error")` runs inside `except self.error`, and the same object is re-raised at every macro level | PR test at `test_contact_guard.py:1141`. The old r3/r4 scripts send the event outside an `except`, so their "refused" output is an artifact. |
| R4-1a/b fail open on stale or lagging data | closed | `r4_unit.py`: both refused with NO_DATA |
| R4-2 blind after a trigger | closed | `r4_unit.py`: both refused |
| R4-3a/b REZERO on a part or at the plateau | closed (FORCE=1 still absorbs a contact-level load on purpose, and logs it) | `r4_unit.py` |
| R4-4 G28 cannot get past a false latch | **half closed, see R5-1** | `r5_g28.py` |
| R4-6 G28 never re-zeroes on hardware | closed in the unit rig (anchor samples between override moves) | `r4_unit.py`: REZEROED |
| R4-5 restart while pressing | open, accepted LOW (R5-5) | `r4_unit.py`, `r5_unit.py` |

## R5-1 (HIGH, recovery): `_HOME_Y` cancels the G28 lift's re-zero

The order in `G28` is: SKP `Z=100 SET_HOMED=Z`, then `AXIS_PROTECTED_MOVE AXIS=Z DIST=10` (homing move up, which sets `lift_zero`), then `_HOME_Y` (SKPs, then `AXIS_PROTECTED_MOVE AXIS=Y DIST=-5`, a homing move), then `G28.1 Y`, then `_HOME_X` (`SET_HOMED=YX/Z` placeholders, then `G1 Y10`, `G1 X-3`), and last `_HOME_Z`.

- `lift_zero` needs 20 ms of steady samples newer than the lift's end. Nothing waits for them before `_HOME_Y` begins its homing move, which is a few milliseconds of host time later. Load cell batches arrive tens of milliseconds behind print time.
- `_handle_homing_move_begin` sets `self.lift_zero = None`. Samples during the Y moves are ignored, and the gap after them resets the detector. The old baseline is still in place, so the tension offset latches again 20 ms later.
- `_HOME_X`'s `G1 Y10` is an ordinary checked move (the G28 macro is not `homing_override`), so it is refused.

`r5_g28.py`: unlock tension latched at 717295, Z motor off, then the G28 sequence.
- Lift then XY, which is what the R4 repro did: allowed (this is the d5784e9c fix working).
- With `_HOME_Y`'s homing moves in between: `_HOME_X G1 Y10 refused='Nozzle is touching the plate...'`.

The batch tests cannot see this, because samples only flow when `CONTACT_GUARD_SIMULATE` is called.

**Why it matters more than "G28 fails":** the refusal aborts `_HOME_X` before its `CLEAR_HOMED` lines. The machine is left reporting `xyz` homed at placeholder positions (memory `m1-aborted-g28-leaves-fake-homed`, KAN-573). Any UI or script motion after that runs on a false frame.

**Fix (pick one):**
- (a) Resolve the lift re-zero before anything else moves. In `_handle_homing_move_end`, when the lift branch is taken, `reactor.pause` until a sample newer than `after + ANCHOR_TIME` arrives or `LIFT_ZERO_WINDOW` passes, then apply or drop the re-zero. `homing_moves` has already been decremented there, so those samples are processed. This keeps the evidence tied to "just after a 10 mm lift, before any XY travel".
- (b) Not recommended: keeping `lift_zero` alive across X/Y homing moves. The first steady reading would then come after XY travel at lift height, and could be a nozzle resting against a tall part left on the plate.
- Separately, KAN-573: `_HOME_X` and `_HOME_Y` should clear their placeholder homed flags on every abort path. That is a macro fix, independent of this PR.
- Add a unit test with the `_HOME_Y` homing move between the lift and `_HOME_X`'s `G1`, as in `r5_g28.py`.

## R5-2 (design, human safety): `_UNLOCK_CLEAR_GUARD_OFFSET` moves Z with a hand on the toolhead

What the macro does, on every armed press unless `print_stats.state == "printing"`: `G4 P300`, then `G1 Z+1.2 F300` and `G1 Z-1.2 F300` (about 0.25 s each way), on a 4 mm-pitch leadscrew geared 12:20 x 30:15 at 0.7 A, with no force limit. The guard never refuses Z, and the load cell is not a Z stop outside probing. The hot end was switched off a second earlier, so the nozzle is still at print temperature.

**Can it trap a finger?** The motion opens the gap first and then closes it back to exactly where it started, so the net gap is unchanged. A finger that fitted before the press still fits afterwards. A finger can only be caught if it moves into the opened gap during the ~0.5 s it is open, or at a pinch point on the moving Z assembly that I cannot see from the config (Jack: look at what moves in Z near the umbilical latch). So the trap risk is low. The objections are these:

- **The motion always coincides with a hand at the toolhead.** Pressing the unlock button is the hand at the toolhead. That is the one moment automatic motion is least acceptable, and ISO 12100 treats unexpected start-up as a hazard in its own right. A user does not expect an unlock button to move the machine.
- **A spurious edge now moves the machine.** The toolhead GPIOs are known to float (KAN-232, `toolhead:gpio3`), and the unlock pin `toolhead:gpio5` has only a 50 ms debounce and the 1 s arm delay. Before this commit, a phantom press meant a filament retract. Now it also moves Z, possibly while someone is removing a part from the plate.
- **It runs in states where it does nothing useful.** While `paused`, the guard is inactive anyway, and a pause is exactly when someone is at the toolhead (filament swap). During a job streamed over the pty or sent line by line, print_stats is not `printing`, so the lift is spliced into the job. It also moves when nothing latched: the macro never checks `printer.contact_guard.contact`, and it could not do so reliably at render time, because the FORCE_MOVE has not executed in real time yet when the template renders.
- **It often will not work anyway.** The guard needs the load steady within 22500 counts across 1 mm of rise. A thumb on the button, or coming off it during the lift, changes the load. `r5_unit.py` R5-1b: thumb force of 120000 released mid-lift, and it stays latched (safe, but the motion bought nothing). How long the filament tension takes to settle after a 16 mm retract (the 0.3 s dwell) has not been measured.

**What it is not:** a fail-open path. `r5_unit.py` R5-1c: nozzle resting on the plate at Z 0.3 with a 300000 touch plus a 400000 tension offset. At the top of the lift the tension alone is re-zeroed (correct). Back on the plate the touch latches again: contact=True, load 300000, XY refused.

**The safer option, no motion, covers the problem the macro was written for.** KAN-742 was CANCEL_PRINT's park being refused. `PRINT_END` raises Z by 6 mm, runs `M400`, then moves XY. With positive clearance in place, that lift is the proof itself. `r5_noop.py`: tension latched at 717295 at Z 21.6 and at Z 0.3, then PRINT_END's lift and XY move: **allowed** in both cases, with no unlock-macro motion. Every other path still recovers:
- a user's Z jog of 1 mm or more (which is what the refusal message asks for);
- `G28 Z`, and plain `G28` once R5-1 is fixed;
- `Z_PARK`'s lift to Z 140, once R5-3 is fixed or with an `M400` added.

**Recommendation:** make `_UNLOCK_CLEAR_GUARD_OFFSET` report and not move. For example: "Unlock press: the load cell may read the filament tension as contact; lift Z 1 mm (or home) before moving X or Y." Keep `SET_CONTACT_GUARD TRY=1`; it is harmless. If Jack wants the lift kept, the minimum is:
- skip it when `paused` and during streamed jobs;
- run it from the button's **release** edge, not the press (the thumb is off the button by then);
- gate it on a latched contact read after an `M400` (in a second macro, so the status is read after the retract has executed);
- document it on the machine as "the head moves 1 mm after unlocking".

## R5-3 (LOW-MEDIUM, usability): a latched contact is judged before a queued lift has run

`_check_move` waits for queued motion (`_sync`) only near the plate, while settling, or while a lift re-zero is pending. At Z >= `sync_below_z` with a latched contact, an XY move queued right behind a Z lift is decided before the lift has executed or been sampled, and it is refused. `r5_unit.py` R5-2: latched at Z 21.6, `G1 Z+5` queued, then XY: refused, `waits=0`. That hits a UI "Z up then XY" pair sent quickly, and `PARK_PRINTER`, whose `Z_PARK` (`G0 Z140`, then `RESTORE_GCODE_STATE ... MOVE=0`) is followed by `G0 X135 Y63` with no `M400`. **Fix:** when `held`, call `_sync()` before refusing. It still fails closed, and it only stalls moves that would otherwise be refused.

## R5-4 (MEDIUM, open item): a stuck ADC value reads as live data

- **(a)** `r5_unit.py` R5-4a: latched at 200000 at Z 0.5, then the raw value freezes while batches keep arriving. A real 1 mm lift clears the latch (the reading is "steady"), and a 2 mm descent back into the plate reads nothing new. Result: XY allowed, active=True.
- **(b)** Frozen at the zero, 5 s of identical counts: active=True.

The likely stuck values from a SPI fault are mid-range, not at a rail: MISO stuck low reads 0x000000 = 0, and MISO stuck high reads 0xFFFFFF = -1 as signed 24-bit. On the M1 (tare about -1.09 M) both sit inside the range, and `_out_of_range` does not catch them. ADS1220 noise is about 270 counts sd at rest (memory `muon-m1-bed-no-go-and-frame`), so 50 ms of identical raw counts (100 samples) does not happen on a live cell. **Fix (after the bench is fine):** if the last N raw counts are identical (N = 100 at 2 kHz), treat the stream as having no data. That then falls under the R4-1 fail-closed rule. A unit test should feed identical counts and expect NO_DATA near the plate or while latched.

## R5-5 (LOW, open item, accepted): restart while pressing trusts the start-up zero

After FIRMWARE_RESTART with the nozzle pressing at 300000, the first sample becomes the zero (contact=False). On the M1 this is mitigated:
- klippy refuses XY until homed;
- every `G28` lifts Z 10 mm first;
- `r5_unit.py` R5-3: after the lift, the re-zero lands on the clear reading, and a later 200000 touch is refused.

Even with R5-1, where the lift re-zero is cancelled, the lift shows the old pressed baseline as a large unloading offset. That relocks freely after 0.5 s, so the zero still ends up correct. What remains is a hand-typed `SET_KINEMATIC_POSITION X.. Y..` followed by an XY move, or FORCE_MOVE of X/Y, which bypasses the guard anyway. Accept it for the bench. Cheap hardening for later: refuse XY near the plate until the first real zero after start-up.

## New design pieces, checked and found sound

- **Stale samples fail closed** (`_stale and (held or possible)`, and NO_DATA when `_sync` misses its target). High above the plate with no contact, a dead stream still allows XY, which is intended (toolhead unplugged). `get_status` reports contact=0 while refusing on stale data (`is_active` is False). That is cosmetic, but a UI that shows "contact" from status will not explain the refusal.
- **Post-trigger wait** (`_settling`): the target is `holdoff_end + on_time + SYNC_MARGIN`, and the first post-hold-off samples latch within on_time. OK.
- **REZERO:** it refuses the plateau and rails even with FORCE, refuses contact-level loads without FORCE, and FORCE logs a warning. TRY=1 clears `own_error`, so a TRY refusal raises nothing and costs no trust. OK. FORCE=1 is still an operator assertion that can absorb a real touch at Z >= 10 on a part. Whether MuonUI exposes it is outside this repo; it must not become a one-tap button on the refusal.
- **Override anchor (R4-6 fix):** anchor-only samples between override moves become the next probe's candidate, and are applied only after at least 0.1 mm of downward travel to a trigger. A probe started on the plate triggers in under 0.1 mm, so it gives no re-zero. OK.
- **G28 lift re-zero:** the evidence (stepper counts up by at least 1 mm, then the first 20 ms of steady, in-range samples) is sound. Something blocking the lift loads the cell in the unloading direction, which at worst gives a later false latch (safe). Its only problem is R5-1.
- **Own-refusal exemption:** identity-matched, and cleared by any homing begin, set_position or manual move. A different error is never the same object. OK.

## Bench test plan for Boxwood (Jack attending)

Before starting: take the bench lease (machine-queue). Klipper must run 47971b0c, or the fixed head, with matching firmware (the PR does not touch `src/`). Keep a terminal tailing `klippy.log` for `contact_guard:` lines. The bed must be empty, the brush is fine. Keep hands off the toolhead except in step 7, and keep a hand near the e-stop or power.

**Abort at once (M112 or power) if:**
- an XY move happens while `contact_guard` reports, or the log shows, contact and the nozzle is visibly on the plate;
- Z moves when no command or step calls for it;
- the nozzle is pushed into the plate or any part (audible motor skipping, or visible plate deflection);
- the load cell reads at or near `reference_max` outside a probe;
- any G28 is refused or fails. Then run **M84** and stop: the axes may be fake-homed (KAN-573). Never jog or re-home without looking first.

| # | Step | Expected | Abort / note |
|---|---|---|---|
| 1 | Cold, idle. `SET_CONTACT_GUARD` | `enabled=1 active=1 contact=0`, load within ±22500 | contact=1 at rest: stop, check the ventilation tube (memory `muon-boxwood-bed-damage-front-left`) |
| 2 | Static noise: 6 s `load_cell/dump_force` | sd in the hundreds of counts, no identical runs (R5-4 baseline) | sd near 0: the sensor is stuck, stop |
| 3 | `G28` (plate empty) | completes; log shows `Z homing move lifted 10.000 mm` and the probe re-zero | refused or failed: M84, stop |
| 4 | `G1 Z5 F600`, then push the nozzle gently in its probing direction (the way a plate touch loads it) with a wooden stick, about 2 to 5 N, and hold; `SET_CONTACT_GUARD`; `G1 X60 F1200` | contact=1, XY refused with "Nozzle is touching the plate" | XY moves: abort (fail open) |
| 5 | Release the stick, wait 0.2 s, `G1 X60` | contact=0, allowed | still refused: note it (false latch) |
| 6 | KAN-828 core case: `G1 Z0.3`, then jog down in `G1 Z-0.005` steps (cold) until the load first reads above 90000, then stop; about 20 M counts/mm, so each step is about 100000 counts; wait 5 s; `G1 X60` | stays latched for the whole 5 s; XY refused | XY allowed: abort. Load above 1,000,000: stop jogging and lift |
| 7 | Same position, `G91; G1 Z2 F300; G90`, then `G1 X60` | the load falls as Z rises; contact=0; allowed | |
| 8 | **Unlock, as shipped (if R5-2 is not changed yet):** Z 20, cold, filament loaded. Press the unlock button with one finger, other hand clear, and watch Z | log: retract, then `held steady over 1.0xx mm of Z; re-zeroed`; then `SET_CONTACT_GUARD` shows contact=0. Note whether the Z motion surprised you, and how long the tension takes to settle | record the load trace; if it stays latched, note the thumb-force effect |
| 9 | **Unlock, no-motion variant** (after R5-2, or with `_UNLOCK_CLEAR_GUARD_OFFSET` emptied for the test): press unlock at Z 20, `SET_CONTACT_GUARD`, then `G1 X60` | contact=1 (tension), XY refused | |
| 10 | Then `G91; G1 Z1.2 F300; G90; M400`, then `G1 X60` | `held steady ... re-zeroed`, allowed | still latched after a 1.2 mm lift: tension is still settling; repeat with 2 mm and note it |
| 11 | KAN-742 path: latch via unlock again (step 9), then `CANCEL_PRINT` from idle (or `PRINT_END`) | Z +6, then park XY allowed (`r5_noop.py` predicts this) | refused: note it; the park then needs a fix |
| 12 | **R5-1 check:** latch via unlock (step 9), `M84`, then `G28` | **at 47971b0c expect a refusal at `_HOME_X` (G1 Y10)**, then M84 at once (fake homed). With the R5-1 fix: completes, and the log shows the lift re-zero before `_HOME_Y` | after a refusal: M84 and no further motion until Jack checks |
| 13 | Latch via unlock, `M84`, then `G28 Z` | completes (the lift re-zero resolves at `_HOME_Z`'s `G0 X.. Y60`) | |
| 14 | Toolhead unplug while latched (step 9 state), then `G1 X60` with Z >= 3 | refused with "no current load cell data" | allowed while latched: abort |
| 15 | Replug; wait for the arm (1 s); `SET_CONTACT_GUARD` | stream resumes; contact reflects the new reading; a 1 mm lift clears it | |
| 16 | Drift (unarmed, with heaters on is attended only): head parked at Z 50, heat the hot end to 200 C and watch `load` for 5 min, then let it cool | record drift direction and rate. A latch from drift alone must clear with `G1 Z+1` | latched and not cleared by a 1 mm lift: note it |
| 17 | Finish: `SET_CONTACT_GUARD`, `M84`, heaters off, release the lease | contact=0 | |

Steps 8 and 16 are motion or heat with someone at the machine; per the standing rule, armed runs need Jack present. Steps 12 and 13 are the ones that confirm R5-1 on hardware: the unit rig shows it, but only the real sample timing proves it.

## Test runs

- `python test/contact_guard/test_contact_guard.py` (Windows): **47/47 pass**.
- `scripts/test_m1_unlock_guard_offset.py` in WSL: **8/8 pass**. On Windows it fails to open `core/M1/macros/filament.cfg`, a Windows path problem in the test harness, not a defect.
- Round 2 to 4 unit repros re-run against 47971b0c (`r5/out/`): results as in the table above.
- Round-5 repros: `r5/out/r5_unit.out`, `r5_g28.out`, `r5_noop.out`.
BATCH_RESULTS_PLACEHOLDER
- Nothing was pushed, nothing was commented on, and nothing ran on a printer.
