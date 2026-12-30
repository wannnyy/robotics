# 26-week robotics roadmap

8 hours per week: 2 theory, 4 building, 1 testing, 1 reflection. The schedule is a plan. See the [square flight report](2026-12-30_Robotics_Session_02.md) for completed work. Predict experiment outcomes first; record methods and measured results. Simulation only for this setup.

| Week / objective | Theory | Practical experiment | Measurable deliverable | Implement yourself | Codex may automate | Assessment question |
|---|---|---|---|---|---|---|
| 1 Software: map SITL | PX4 and Gazebo roles, uORB | Inspect two topics in X500 SITL | Diagram and two topic observations | Trace data flow | Format notes | How do simulator and autopilot exchange state? |
| 2 Software: square mission | MAVLink, local frames | Plan 5 m, 10 m square in SITL | Mission spec and predicted path | Waypoint logic | Scaffolding and tests | Why do frame and origin matter? |
| 3 Software: telemetry | Sampling, timestamps | Log position during SITL | CSV schema and one trace | Logger | Parsing tests | What causes missing samples? |
| 4 Software: analysis | Error metrics, version control | Compare intended and actual paths | Plot and RMSE calculation | Alignment and metric | Plot polish | When is RMSE misleading? |
| 5 Physics: forces | Newton laws, gravity | Predict hover thrust in a model | Free-body diagram and calculation | Force balance | Unit tests | Why must thrust exceed weight to climb? |
| 6 Physics: attitude | Rotations, quaternions | Visualize simulated attitude | Frame diagram and rotation plot | Transform | Plot helper | Why is rotation order important? |
| 7 Control: feedback | PID, stability | Compare simulated step responses | Two plots with gains and overshoot | Controller calculation | Test harness | What does integral windup do? |
| 8 Control: tuning | Cascaded loops, saturation | Vary one simulated gain | Reproducible sweep and conclusion | Design sweep | Run and plot sweep | Why vary one parameter at a time? |
| 9 ROS 2: graph | Nodes, topics, messages | Sketch a drone graph | Node/topic diagram | Message flow | Lint docs | When use a topic rather than a service? |
| 10 ROS 2: pub/sub | QoS, rate, reliability | Build a local mock publisher and subscriber | Measured message counts | Nodes | Test fixtures | What does best effort trade away? |
| 11 ROS 2: frames | tf, timestamps | Transform synthetic points | Verified transform examples | Transform logic | Unit tests | What happens with stale transforms? |
| 12 ROS 2: integration | Interfaces, dependencies | Connect a mock telemetry adapter | Interface test and graph | Adapter | CI scaffolding | How can transport be decoupled? |
| 13 CAD: requirements | Constraints, mass budget | Sketch frame options | Requirements and trade study | Concept sketches | Table formatting | Which constraint drives size? |
| 14 CAD: geometry | Parametric modeling | Model a mounting plate | Dimensioned CAD model | Sketch and constraints | Checklist | Why constrain a sketch fully? |
| 15 Mechanics: structures | Bending, stress, stiffness | Estimate deflection under a stated load | Calculation and assumptions | Analysis | Spreadsheet checks | How does thickness affect stiffness? |
| 16 CAD: assembly | Fits, tolerances, vibration | Assemble a virtual frame | Interference-free assembly and BOM | Assembly | BOM formatting | How do tolerances stack? |
| 17 Perception: imaging | Projection, calibration | Project synthetic landmarks | Reprojection plot | Projection function | Tests | What is intrinsic calibration? |
| 18 Perception: estimation | Noise, filtering | Filter synthetic noisy data | Error comparison and parameters | Filter | Synthetic fixtures | What is bias vs variance? |
| 19 Autonomy: planning | Graph search, constraints | Plan around simulated obstacles | Path and cost plot | Planner | Visualization | Why can shortest path be unsafe? |
| 20 Autonomy: integration | State machines, failsafes | Exercise a simulated mission state machine | Transition tests and trace | States and guards | Test runner | How should a timeout change state? |
| 21 Prototype: requirements | Hazard analysis, interfaces | Review a proposed bench architecture | Interface and hazard table | Identify hazards | Format review | What separates bench from flight? |
| 22 Prototype: electronics | Power budget, regulators | Calculate margins on paper | Power budget with assumptions | Calculations | Unit checks | What happens under peak load? |
| 23 Prototype: components | Datasheets, connectors | Compare candidate parts without purchase | Traceable comparison matrix | Selection rationale | Tables | What rating needs margin? |
| 24 Prototype: verification | Test plans, instrumentation | Design unpowered bench checks | Test plan and pass criteria | Procedure | Checklist | How will a wiring error be detected? |
| 25 Prototype: integration | Interfaces, configuration control | Rehearse integration on diagrams | Integration procedure and rollback | Sequence and checks | Documentation | What dependencies must be verified first? |
| 26 Prototype: review | Validation, uncertainty | Review evidence and next steps | Review report and open issues | Conclusions | Summarize evidence | Which claims are not yet supported? |

Physical work requires a separate deliberate scope and safety review. No physical flight is part of this setup.
