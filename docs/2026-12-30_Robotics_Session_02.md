# Robotics 02 · From first telemetry to a measured square flight

29–30 December 2026 · PX4 SITL · Gazebo X500 · Python in Ubuntu WSL

**Result.** The simulated X500 flew all four legs, landed and disarmed. The recorded run traced 48.55 m around a planned 40 m square. The biggest departure from the active segment occurred on the southbound leg, just beyond D. The four successful arrival checks alone could not reveal that overshoot.

[Measured flight plot](../experiments/square_20261230_140611_496428.html) · [Raw CSV](../experiments/square_20261230_140611_496428.csv) · [Recorder](../scripts/square_lab.py)

## What worked

1. **Get connected.** QGroundControl resolved the missing GCS warning. Check `commander check` at the PX4 prompt. The Conda base package used a different MAVSDK API. Run the application with `.venv/bin/python` inside `~/robotics`. The rename warning did not block this session.
2. **Observe before commanding.** The disarmed drone reported HOLD. Stationary NED readings varied by millimetres. A new Python connection leaves the estimator origin intact. Capture a measured reference.
3. **Verify takeoff.** A command acknowledgement only tells us the request was accepted. The first hover check ended at 4.96 m after 5.00 s inside 4.5–5.5 m. This tests altitude containment. A stationary hover would also require velocity limits.
4. **Preserve state.** Set `stable_since = None` outside the stream loop. Start a monotonic timer on entry, clear it after a violation or stale data, and impose a timeout. From t = 5 to t = 10 is five elapsed seconds. Six samples at 1 Hz span those five seconds.
5. **Fly a single leg.** Hold the measured hover position first, enter Offboard once, send a target and verify it from fresh telemetry. The north test reported 0.40 m error for a final stability reading of 1.03 s. Let errors propagate so the caller cannot print success after failure. Confirm touchdown and disarming separately.
6. **Fly the square.** Use one hover origin A. Add (10,0,0), (10,10,0), (0,10,0), (0,0,0) metres to reach B, C, D and A. Keep Down constant. Allow the next leg only after 3D error stays within 0.5 m for one second. Keep recording during turns and landing.

## Worked examples to remember

- **NED.** Ascending 5 m changes Down by −5 m. Relative altitude increases by +5 m. A measured hover at (0.12, −0.08, −4.96) gives a north target of (10.12, −0.08, −4.96).
- **Vector guidance.** From (8,6,−4) to (10,10,−5), displacement is (2,4,−1), distance is √21 m, and velocity at 2 m/s is (0.873,1.746,−0.436) m/s. Return zero within the arrival radius before dividing by distance. Two 0.4 m axis errors combine to 0.566 m, outside a 0.5 m sphere.
- **Motion planning.** A 10 m rest-to-rest leg capped at 2 m/s with 1 m/s² acceleration and braking has a theoretical 2 + 3 + 2 = 7 s profile. With proportional gain 0.5/s, slowing begins 4 m away. Under ideal velocity tracking after the initial acceleration and cruise, reaching 0.1 m takes about 11.38 s total. Neither time was imposed on PX4.
- **Mechanics.** For constant height and negligible drag, the vertical thrust component balances weight, and tilt creates horizontal acceleration. A 2 kg drone at 3 m/s² needs about 17° tilt and 20.52 N total thrust, about 5.13 N per motor under equal sharing. These are model values.

## Two flights, two records

The initial square summary reported 19.58 s and a 0.399 m 3D return error before landing. The separate CSV run below had 502 rows, including 202 navigation samples over 19.38 s. All navigation samples reported OFFBOARD. Timing includes the arrival checks.

| Leg | Peak horizontal speed | Peak sideways error | Forward overshoot |
|---|---:|---:|---:|
| A → B north | 6.66 m/s | 0.032 m | 0.838 m |
| B → C east | 6.65 m/s | 0.548 m | 0.871 m |
| C → D south | 6.61 m/s | 0.568 m | 0.920 m |
| D → A west | 6.64 m/s | 0.447 m | 0.900 m |

| Question | Measured answer |
|---|---|
| How far did it travel? | 48.55 m horizontally, 21.4% over plan. Sampled positions include reversals and estimation noise. |
| How well did it hold height? | 0.087 m altitude RMSE against the starting hover level. |
| Where was sideways error largest? | 0.568 m at CSV time 29.62 s, 1.12 m into the south leg, at 3.60 m/s. |
| Where was distance from the finite leg largest? | 0.935 m at 32.02 s. It was 0.920 m past D and 0.164 m sideways. |
| Where was peak speed? | 6.66 m/s near the middle of leg 1, with 0.017 m sideways error. |
| How close did it return? | 0.383 m horizontally at the end of navigation and 0.689 m after disarming, both relative to hover origin. |

**Prediction review.** The tolerance circles allow a shorter or longer route. This run was longer. Speed exceeded 2 m/s as predicted. The greatest sideways deviation occurred soon after turning, while the greatest segment error occurred during braking. One run cannot establish the cause. A 0.5 m arrival radius constrains the final dwell, not the entire approach.

## Keep for the next experiment

Preserve the working mission, original CSV and report. The recorder assumes a 10 m north-first square. It measures wall-clock time and uses sampled position estimates. Keep simulator speed and logging cadence consistent. The next question is whether changing the guidance law reduces overshoot at a matched speed cap, and how much time that costs.
