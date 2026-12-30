# Architecture

This repository is the learning and application workspace. PX4 remains a separate dependency at ~/PX4-Autopilot.

Simulation path: Gazebo X500 <-> PX4 SITL <-> MAVLink <-> MAVSDK application. A ground control station may independently monitor SITL. Confirm endpoints and networking before use.

simulation/ holds models, worlds and scenarios; src/ holds application components; experiments/ holds configurations, results and analysis; lessons/ holds exercises; tests/ holds automated tests. hardware/ is separate and is not connected to simulation scripts.

Coordinate frames, units, timestamps and assumptions must be stated for each experiment. Record actual outputs and versions. Never substitute simulated data for measurements or claim an unverified connection.
