# Session 02 - Autonomous Square Flight

## Mission
In PX4 SITL with Gazebo X500: take off to 5 m, fly a 10 by 10 m square, return to the starting position and land automatically. Record telemetry, plot intended and actual trajectories and calculate positioning error. This lesson is a starter, not a completed solution.

## Before coding
- Review MAVSDK connection and PX4 SITL status. Use only the simulated vehicle; no physical vehicle. Keep safety checks enabled.
- Choose and document a local coordinate frame, origin, units, heading, sampling rate and acceptance tolerances. In NED, up corresponds to negative down. Confirm the relevant API frame before commanding anything.
- Sketch the path and predict travel time, corner behavior and likely error. Decide how to detect connection loss, timeouts and unsuccessful transitions.

## Your work
1. Design mission states and guards, then implement the waypoint and landing logic in mission.py.
2. Record timestamped position and mission state. Preserve raw telemetry and configuration under experiments/.
3. Align actual and intended positions in the same frame and time basis. Implement plotting and error calculation in analysis.py. For N matched samples, planar RMSE = sqrt(mean((north_error)^2 + (east_error)^2)); also report maximum and per-leg errors, and describe alignment assumptions.
4. Verify in simulation with repeatable tests. Compare observed results with your prediction; record actual data and uncertainties in your local experiment notes.

## Deliverables and assessment
- A state diagram, documented waypoint convention and test plan; a telemetry log, trajectory plot and computed error from actual simulation data.
- Explain why local-frame signs matter, how missing samples affect error, and how timeouts and failsafes are handled.
- Define pass tolerances before running. Do not claim success or invent measurements before evidence exists.
