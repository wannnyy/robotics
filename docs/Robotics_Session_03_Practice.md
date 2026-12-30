# Robotics 03 · Can we reduce overshoot without losing too much time?

Four hours · Suggested 17:00–21:00 Bangkok · PX4 SITL and Gazebo X500 only

**Baseline.** [Session 02 telemetry](../experiments/square_20261230_140611_496428.csv) showed 0.920 m maximum overshoot, 0.568 m lateral error and 19.38 s navigation time. Peak speed was 6.66 m/s. [Inspect the track](../experiments/square_20261230_140611_496428.html) before predicting the next run.

**Minimum finish.** Pass the offline tests, verify a single simulated northbound leg and save one complete proportional square CSV with a report. **Full finish.** Run both velocity strategies three times each and explain the time versus accuracy trade-off.

## 17:00–17:25 · Reproduce the baseline

In Ubuntu, check the current files before editing. The exact filename of the working square mission may differ.

```bash
cd ~/robotics
git status --short --branch
ls scripts/
ls experiments/square_*.csv
.venv/bin/python scripts/square_lab.py --report experiments/square_20261230_140611_496428.csv
```

Use the actual CSV path if it was moved. The report command regenerates its companion HTML. Verify the 48.55 m path and 0.935 m peak segment error. Preserve the original mission. Work in a separate copy for each strategy.

Write down your predictions before checking the answers below.

1. With identical available deceleration, how much does ideal braking distance fall when speed drops from 6.66 to 2 m/s?
2. Which strategy will approach faster at 1 m remaining? Which do you expect to overshoot more?
3. Would a turn or a straight segment show the largest sideways error this time?

## 17:25–18:05 · Implement and test guidance offline

Reuse displacement, distance and velocity_vector from your navigation mathematics exercise. Use metres and seconds. For a remaining 3D distance d, compare these desired speeds.

| Strategy | Formula | Parameters |
|---|---|---|
| B · Proportional | min(2, 0.5 × d) | Gain 0.5/s |
| C · Braking distance | min(2, √(2 × 0.4 × d)) | Assumed deceleration 0.4 m/s² |

Return a zero vector inside 0.1 m. Otherwise multiply the unit displacement vector by the desired speed. The 0.1 m deadband and 0.5 m arrival test serve separate purposes. Both formulas give setpoints. Neither enforces actual vehicle acceleration.

- [ ] Test identical positions, a 3–4–5 triangle, an upward move and a diagonal move.
- [ ] Verify the vector magnitude never exceeds 2 m/s. Test both sides of the deadband.
- [ ] At 1 m remaining expect 0.50 m/s for B and 0.894 m/s for C.
- [ ] Simulate one out-of-band sample and one stale stream. Both must interrupt the arrival timer.

## 18:05–18:50 · One leg before four

Use the working simulator environment in terminal 1. If needed, start it with `cd ~/PX4-Autopilot && make px4_sitl gz_x500`. Connect QGroundControl. Confirm `commander check` passes and only the simulator is connected.

Keep the existing helper interface so [square_lab.py](../scripts/square_lab.py) can load the mission. Keep execution behind the Python main guard. Test the single leg in a separate harness. The recorder checks for a complete square.

1. Start with the existing takeoff, hover and Offboard checks. Keep yaw and the reference frame consistent.
2. In fly_to_waypoint, recompute velocity from each fresh NED position at approximately 10 Hz. A one-time command cannot respond to changing distance. Keep telemetry recording independent.
3. Check the mode and armed state throughout the leg. On stale position, lost mode or timeout, abort progression and use the existing simulator recovery and landing path. Verify touchdown and disarming.
4. On arrival, command zero velocity before returning. Verify no old command carries into the next leg. Review any failure before advancing.

## 18:50–19:00 · Break

## 19:00–20:10 · Controlled square trials

Keep the same X500, environment, origin convention, nominal hover height, square geometry, yaw, arrival radius of 0.5 m, one-second dwell and logging frequency. Record the actual peak speed. A shared command cap does not guarantee equal measured speeds.

Run B1, C1, C2, B2, B3, C3. Save separate CSV and HTML files with a run key. Record failures and reasons. Use the recorder only after the single-leg test passes and the reviewed mission defines every expected helper. An example for a new copy named square_B.py is below.

```bash
.venv/bin/python scripts/square_lab.py --sitl scripts/square_B.py
```

This command initiates a simulated flight. Keep the original position run A as context. Its higher speed confounds comparisons. Add a verified speed-matched position run later if you want to isolate position versus velocity control.

## 20:10–20:45 · Compare evidence

| Trial | Completed? | Nav s | Path m | Peak m/s | Overshoot m | Side error m | Height RMSE m | Landing offset m |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| A original | Yes | 19.38 | 48.55 | 6.66 | 0.920 | 0.568 | 0.087 | 0.689 |
| B1 | | | | | | | | |
| C1 | | | | | | | | |
| C2 | | | | | | | | |
| B2 | | | | | | | | |
| B3 | | | | | | | | |
| C3 | | | | | | | | |

Use the first and last navigation timestamps for duration. Report completion counts, medians and ranges for completed runs. Identify the worst leg and inspect the plot. Three trials give an exploratory comparison. Avoid attributing every change to the guidance algorithm.

## 20:45–21:00 · Save and decide

- [ ] Keep the scripts, tests, trial table, successful and failed logs, and one annotated plot per strategy.
- [ ] For an inspection mission, choose a strategy and quantify the extra seconds per square and centimetres of overshoot avoided.
- [ ] Record one surprise, one unresolved issue and the next variable you would change.

## Answer check

Ideal braking distance scales with speed squared at fixed deceleration. The reduction is 100 × [1 − (2 / 6.66)²] ≈ 91%. This does not predict a 91% drop in measured overshoot. Strategy C requests more speed at 1 m. Tracking delay and actual braking capability determine whether that produces more overshoot. Use the logs to settle the remaining predictions.
