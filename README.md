# pyUAV flight lab

pyUAV is a Python dashboard for modeling, controlling, and simulating fixed-wing UAVs.

Open [the operator dashboard](http://127.0.0.1:8050) on this computer. The local Flask server binds only to loopback. Simulations run locally and no hardware is connected.



https://github.com/user-attachments/assets/7b2fd1b7-0ae6-4ec2-bfd1-bcbec0b761f6



## Start with uv

Install [uv](https://docs.astral.sh/uv/getting-started/installation/) and run these commands from the repository root. The project selects Python 3.12 through `.python-version`. uv creates `.venv` and installs the versions recorded in `uv.lock`.

```powershell
uv sync --locked
uv run --locked python app.py
```

Leave the terminal running while using the [dashboard](http://127.0.0.1:8050). Press Ctrl+C to stop the server. On Windows, `.\Stop-Dashboard.ps1` can stop a background instance after checking its process location and arguments.

The default sync includes the development tools. For the dashboard alone, use `uv run --locked --no-dev python app.py`. Manage dependencies in `pyproject.toml` with `uv add`, `uv add --dev` or `uv add --group notebook`. Commit the updated `uv.lock` with any dependency changes.

## Jupyter flight lab

Open [pyUAV.ipynb](pyUAV.ipynb) to solve trim, inspect the linear model, compare LQR, PID, LQG and H∞ controllers and plot nonlinear flight responses. The notebook runs independently of the dashboard.

```powershell
uv run --locked --group notebook jupyter lab pyUAV.ipynb
```

In VS Code, run `uv sync --locked --group notebook`, open the notebook and select the project's `.venv` Python kernel. Choose **Run All** to reproduce the plots. Change the scenario cell and rerun from there to compare settings. Include `--group notebook` on subsequent syncs to keep the notebook tools installed.

## Choose a flight controller

Open **Scenario → Flight commands → Control**. Choose a mode, set the command changes and rate limits, then click **Run scenario**. The **Gain schedule** tab shows the active gains and response tests. See [controller design and measured tradeoffs](CONTROL_DESIGN.md) for the equations, references and a reproducible gust comparison.

| Flight mode | Controls and behavior |
|---|---|
| Scheduled LQR | Uses the default gain schedule and adjustable control cost. |
| Optimized LQR | Adjusts LQR costs for the selected channel and four response limits before flight. |
| Manual PID | Uses editable Kp, Ki and Kd values for airspeed, altitude, heading, pitch and roll. |
| Optimized PID | Starts with the entered PID values and tunes the selected channel and its inner loop. Use **Copy to Manual PID** on the Gain schedule tab to reuse the result. |
| LQG | Combines discrete LQR with a Kalman observer. **Measurement noise ×** adjusts the assumed noise. |
| Robust H∞ | Adjusts the local wind attenuation bound with **H∞ margin ×**. |
| Open loop | Holds the original trim commands except for an optional elevator pulse. Unavailable for waypoint missions. |

## First run

1. **Replay** opens the completed Climb and turn scenario. Drag the slider or click a plot to inspect a time. Press Play to animate from that point. The native sample interval is 10 ms and displayed telemetry is sampled every 50 ms.
2. Select **Level trim** and run to check open-loop drift. A zero turn radius requests straight flight. Positive radius requests a right turn and negative radius requests a left turn. Climb rate is positive up. Airspeed and altitude are in m/s and m.
3. Try **Speed transition**, **Climbing orbit**, **Crosswind gust** or **Elevator pulse**. Commands begin at the event time. Change their ramp speeds in **Scenario → Setpoint rates**. The wind disturbance is a rectangular NED gust and the pulse lasts 0.5 s. A turn's yaw-rate reference is based on the initial trim speed. Changing speed during that turn changes the achieved radius.
4. **Airframe** exposes mass, inertia in kg·m², density, geometry, propulsion, deflection limits and aerodynamic coefficients. Select the thrust convention before running. A change applies on the next run. Infeasible conditions produce an error and retain the prior results.
5. Inspect the **Trim**, **Linear models**, **Gain schedule** and **Validation** tabs. Control cost scales the LQR input penalty. Increasing it generally reduces control effort. The trial cap applies to each trim study. Identical inputs reuse cached trim points. Validation uses the final ramped references and flags unfinished commands.
6. **Export** offers SI telemetry CSV or a complete JSON run with settings, time history, checks, gains, matrices, offsets and trial scores. **Import** restores settings from a JSON run. Run again to recompute the results.

## Design STL parts

Select **STL Designer** in the [dashboard](http://127.0.0.1:8050) next to **Validation**. Switching views pauses replay and keeps your playback position, part dimensions and camera view. Use **Save design** before refreshing or closing the page. A [standalone designer](http://127.0.0.1:8050/designer) is also available. It uses the [Bambu Lab A1 specifications](https://cdn1.bambulab.com/documentation/quick-start-a75adcb1d5d5e/Quick%20Start%20Guide%20for%20A1.pdf#page=22) for the standard 256 × 256 × 256 mm printer with the included 0.4 mm nozzle.

1. Choose a template. Measure your hardware and enter the finished dimensions in millimetres. Include any desired clearance in the hole diameter. The example bolt patterns are illustrative.
2. Drag the preview to orbit, scroll to zoom, or use **Top**, **Front**, **Isometric** and **Full bed**. The grid represents 8 mm squares. Camera changes only affect the display. The part exports flat on Z = 0, centred on X = Y = 0.
3. **Save design** downloads editable JSON. **Load design** restores those parameters. **Download STL** saves the same binary mesh shown in the preview. The [example folder](print-examples/) contains one STL and matching JSON per template.
4. Open the STL in Bambu Studio, select your A1, installed nozzle, plate and material, and verify dimensions at 100% in mm. Inspect bed placement, brim, first layer, print time and filament usage after slicing. STL carries geometry without printer settings or explicit unit metadata. The solid volume displayed is geometric volume before slicing. No commands are sent to a printer.

| Template | Primary controls |
| --- | --- |
| Sensor mount | Four raised through-bored posts with independent X/Y hole spacing and two base fixing holes |
| Avionics tray | Four corner holes, adjustable rounded slots and base thickness |
| Tubular spacer | Bore, outer diameter and height |
| Wing rib | Symmetric [NACA four-digit thickness profile](https://www.pdas.com/naca456thick4.html), minimum aft edge thickness, spar position and extrusion depth |
| Fuselage frame | Elliptical outline, rim width and depth |

The default 190 mm rib chord follows the example aircraft's mean chord. Its profile is a separate geometric example. Changing a part does not change aircraft mass, inertia or aerodynamic coefficients. Check dimensions with a test print. Structural performance and hardware fit have not been verified.

The generator uses Manifold3D for solid geometry. It checks connectedness, paired opposing edges, positive signed volume and nondegenerate triangles in the final single-precision mesh. A 1.2 mm design allowance is used for common walls and gaps. The A1 bounding-box check applies to the exported orientation. Less than 5 mm of centred XY edge clearance triggers a warning. A passing envelope check cannot account for slicer exclusions, adhesion features or material shrinkage.

```python
from pathlib import Path
from fixedwing.printing import design_part

part = design_part("spacer", {"outer": 9, "bore": 3.4, "height": 15})
Path("spacer.stl").write_bytes(part.stl)
print(part.info)
```

`GET /api/parts` lists templates, field limits and defaults. `POST /api/parts/stl` accepts a JSON object with `part` and `dimensions`. It returns binary STL with an `X-Print-Info` JSON header or a 422 validation error. Preview code and the Three.js license are served locally under `static/vendor/three`.

## Waypoint map

1. Choose **Waypoint navigation** under Scenario or open **Map → Plan waypoints**. The four-point example uses home at 53.35°, −6.33° for illustration. Change home latitude and longitude to relocate the entire route. Local offsets are metres north and east, matching the first two position states. The origin is a map reference only.
2. Click the map to append a waypoint. Drag numbered markers or type offsets in Scenario. Use × to remove a point. Choose 1–24 points within ±10 km on each axis, a capture radius between 5 and 250 m and a duration up to 120 seconds. **Last flight** displays the previous flight while keeping the draft.
3. Choose **Fly route**. After computation the simulation replays at 5×. The aircraft symbol follows the nonlinear plant position and yaw. Amber dashes show the plan, teal shows the flown track and blue dots show the rest of the recorded flight. The active target shows range to its center. Arrival buttons jump to the first replay sample at or after capture. **Follow UAV** keeps the aircraft centered. Dragging the map or choosing **Fit route** releases follow mode. **GPS fix** adds a violet ring, horizontal offset and age for the held simulated receiver position.
4. Scrub or change playback speed. Map, Replay and Fusion share the sample cursor. **Validation** counts unreached waypoints. **Export → Run JSON** stores the last simulation including mission settings and arrival times. Import a run to edit and fly its route again.

**Local grid** works offline. Choosing **OpenStreetMap · online** sends visible map tile requests to OpenStreetMap in the browser, which reveals the viewed area. The choice lasts for the page session. On a tile error the map switches to the offline grid. [Leaflet 1.9.4](https://leafletjs.com/) is served from `static/vendor/leaflet` with its license. Street map data © [OpenStreetMap contributors](https://www.openstreetmap.org/copyright). Use the [tile service](https://operations.osmfoundation.org/policies/tiles/) for interactive viewing only. [Watch an example flight (MP4)](video/WPNvideo.mp4).

`fixedwing/navigation.py` guides the selected controller using simulated north and east position. The heading command follows the bearing to the next waypoint with a configurable slew limit of 10°/s by default. Speed and altitude commands stay constant. Capture occurs on entering the horizontal radius at a 100 Hz tick. The aircraft holds the last heading after the final capture. Short legs or sharp turns may prevent capture. This horizontal guidance model omits turn anticipation, obstacle checks, terrain and airspace data. The map uses a short-range approximation from the WGS84 radii of curvature at home. GPS is a diagnostic overlay for position, while GPS velocity still aids attitude estimation.

```python
from fixedwing.navigation import Mission
from fixedwing.simulation import Scenario, run

scenario = Scenario(duration=110, speed_step=0, height_step=0, heading_step=0)
flight = run(s=scenario, mission=Mission())
print(flight["arrivals"])
```

The optional top-level `mission` object for `POST /api/run` accepts `latitude`, `longitude`, `capture_m` and `points` as ordered [north, east] pairs. Use the waypoint preset's scenario from `GET /api/config`. Results include the requested mission and a list of arrival times in seconds in waypoint order. Other presets and operating-point replays can also be inspected on Map.

## Check an operating point

Use **Solve trim** to calculate the initial condition using the sidebar airframe, trim fields and design settings. PID modes retain the starting gains. LQG and H∞ also build a local schedule. **Run scenario** performs the complete design and flight. The isolated point tests ignore the scenario's command changes, winds and event time.

1. In **Trim**, inspect the state, derivatives and four commands. Use **Save point** to download a compact JSON file, or **Load point** to restore a point or an exported run. The point carries its own aircraft parameters. The sidebar remains independent.
2. Select **Open loop** for a two-second drift check. This initializes all 12 states and holds the four saved commands. Duration is adjustable from 2 to 120 seconds. Leave the elevator pulse at zero for an undisturbed check.
3. Use **Operating point** to return, then **Design schedule**. The design includes the selected trim and feasible nearby airspeeds. Existing scenario schedules are also available directly under **Gain schedule**.
4. Choose a **Design point** and select **Closed loop**. The scheduled LQR uses the loaded state and trim feedforward. Reference height and heading continue along the original climb and turn. Feedback gains interpolate with measured airspeed. **Save point** now includes the selected node and the complete schedule.
5. For a comparison, set an elevator pulse such as 1° and run both modes at the same point and duration. The pulse is applied after feedback, from 0.5 to 1.0 seconds, subject to actuator limits. Return to **Trim** or **Gain schedule** to compare peak errors from the two replays. Changing the point, sensor settings, pulse or duration clears the comparison.

**Load point** restores the numerical state and commands directly. It validates dimensions, limits, derivative residuals and any saved gain table against the restored model. An off-equilibrium state can be checked in open loop. Controller design requires a balanced point. Older JSON runs without per-node states load the initial trim only. Design a new schedule before running them closed loop. **Import** on a full run restores the sidebar settings. **Export** downloads the last simulation. The Linear models and Validation tabs also refer to the last simulation.

The endpoints under `/api/point/` are `trim`, `load`, `design`, `tune` and `simulate`. Each accepts POST JSON. The compact `pyUAV.point.v1` file contains aircraft, trim, design settings and controller data. Pass it to `simulate` with `mode` set to `open`, `scheduled`, `pid`, `lqg` or `hinf`, `duration` in seconds and `pulse` in degrees. The Python entry point is `fixedwing.operating.point_action(action, data)`. Saved PID and LQR gains are reused directly. LQG and H∞ rebuild and verify the design against the saved gains.

## Tune the response

1. Select **Optimized LQR** or **Optimized PID** under **Flight commands**, choose a channel and set four upper limits. **Run scenario** tunes at the starting trim and applies the resulting gains. You can also use **Gain schedule → Optimize gains** for an existing point. LQG and H∞ provide **Compare with LQR** at the selected point and retain their active designs.
2. Read the results for two independent 12-second simulations with ideal feedback. Rise time spans 10% to 90% of a direct command step. Overshoot is the peak excess as a percentage of the requested change. Settling requires staying within 2% through the end of the run for at least 0.5 seconds. Disturbance rejection is the peak absolute error during a 0.5-second actuator pulse and its recovery.

| Channel | Direct step | Disturbance | Peak error unit |
|---|---|---|---|
| Altitude | +1 m | +2° elevator | m |
| Heading | +5° | +2° aileron | degrees |
| Airspeed | +1 m/s, or −1 m/s at the upper end | +5 percentage points of throttle | m/s |

3. Use **Save point** to keep the active controller. **Run commands with active gains** flies the selected point with the sidebar commands, rate limits, disturbances and sensors. Keep the final speed within the schedule for scheduled controllers. **Run scenario** starts a fresh flight from the sidebar, including the selected optimization. Use it for waypoint missions.

In **Scenario → Setpoint rates**, adjust airspeed (`speed_rate`, default 1 m/s²), altitude (`height_rate`, 2 m/s) and heading (`heading_rate`, 8°/s). These rates apply to command changes on top of the trim climb and turn. Waypoints use `waypoint_rate` (10°/s). Zero disables the corresponding limiter. **Validation** reports unfinished ramps. The direct step tests bypass the ramps to isolate controller performance.

[The optimizer](fixedwing/tuning.py) uses seeded differential evolution to scale three state costs and one actuator cost in the local LQR design. It checks the resulting schedule at every design speed for stable linear poles, then compares the full and reduced weight changes with the original schedule in the nonlinear plant at the selected point. It keeps the best combined score. Some targets may still fail, and optimizing one channel can affect others. Inspect **Review** flags and clipped ticks before comparing a full maneuver. Section 6 of [the notebook](pyUAV.ipynb) uses the same optimizer.

## Sensor feedback and attitude fusion

1. Open **Sensors**. Choose **Error-state EKF** (default), the complementary filter or ideal feedback. Set the GPS rate, noise multiplier, seed, residual biases and local magnetic field. Keep the seed fixed when comparing algorithms. Noise at zero still leaves quantization and any configured offsets or bias.
2. Run a scenario or a closed-loop test from **Gain schedule**. In **Fusion**, compare the estimate with the simulated aircraft, select the error plot and move the time slider to inspect measurements and gyro bias. **Validation** checks RMS roll, pitch and yaw errors against engineering targets of 2°, 2° and 4°. The targets are simulation checks only.
3. For an open-loop point test the estimator runs while the saved commands are held, with any requested pulse. Ideal feedback sends the true angles and rates to the controller and runs the EKF for comparison. Export JSON to keep the sensor settings with the run.

`fixedwing/sensors.py` models aligned instruments at the center of gravity. Body axes point forward, right and down. The local frame is north, east and down (NED). Each sensor has a separate seeded random stream. All sensors sample at time zero. Slow signals hold their last value between updates.

| Instrument | Simulation settings and assumptions |
| --- | --- |
| [MPU-6050](https://resources.ampheo.com/static/datasheets/tdk-invensense/mpu-6050.pdf#page=12) | 100 Hz, ±4 g and ±500°/s, 8192 counts/g and 65.5 counts/(°/s). Specific force excludes gravity and uses the last applied command. The model assumes 42 Hz effective bandwidth with noise densities of 400 µg/√Hz and 0.005°/s/√Hz. Acceleration bias is drawn once per run. Gyro offsets are entered in °/s. |
| [QMC5883P](https://www.qstcorp.com/upload/pdf/202512/2C939E5AA0704285BC3BE71132B8629B.pdf#page=4) | 50 Hz, ±2 gauss, 150 counts/µT. Body-axis noise σ is 0.2, 0.2 and 0.3 µT. The example field is 48 µT with 63° inclination down and −3° east-positive declination. Set the field for the intended location. Body offsets represent residual hard-iron errors. |
| [GPS6MV2 with NEO-6M](https://content.u-blox.com/sites/default/files/products/documents/NEO-6_DataSheet_%28GPS.G6-HW-09005%29.pdf?hkey=EF798316E3902B6ED9A73243A3159BB0#page=6) | 5 Hz or 1 Hz with an established fix. Horizontal errors use an isotropic Gaussian matching 2.5 m CEP. Assumed vertical σ is 4 m, position correlation time is 10 s and NED velocity σ is 0.10, 0.10 and 0.15 m/s. Outputs are rounded to 0.01 m and 0.01 m/s. |

`fixedwing/fusion.py` initializes tilt and magnetic heading from measurements, assuming near-steady motion. It uses gyro rates and GPS velocity to compensate for turns during alignment. Both algorithms propagate a quaternion at 100 Hz, estimate gyro bias and correct only on fresh magnetic and GPS samples. After alignment they reject magnetic field magnitudes deviating by 20% or more. Magnetic heading uses the configured declination. GPS position is recorded for inspection.

- The error-state extended Kalman filter estimates rotation errors, NED velocity errors and gyro bias using a nine-state covariance. It corrects the predicted body magnetic vector and compares integrated velocity with GPS. Changing sensor noise leaves the filter tuning fixed for stress tests.
- The complementary filter compares integrated specific force with GPS velocity changes after gravity compensation. It corrects tilt during maneuvers and uses magnetic measurements for heading.

In the two estimated modes the navigator and feedback controller receive estimated roll, pitch, yaw and bias-corrected body rates. Position, body velocity and wind still use the plant values. Air data is calculated from this feedback state. The plant integrates its own true state. The estimator has no access to the true angles. The simulation assumes a valid initial fix, aligned axes and known field. It omits receiver outages, transport latency, temperature effects and device protocols. Hardware calibration and flight validation are outside these tests.

The JSON `fusion` object gives sample counts, RMS and peak wrapped errors in degrees at 100 Hz. CSV and JSON replay rows are at 20 Hz. Angles use radians, rates and gyro biases rad/s, acceleration m/s², magnetic field µT, GPS position m, GPS velocity m/s and GPS age s.

## Model and methods

- `fixedwing/model.py` implements a rigid 6-DOF Euler plant with a 12-element state ordered as north, east, down, roll, pitch, yaw, body u/v/w and p/q/r. Angles and rates use radians internally. Controls are normalized throttle followed by elevator, aileron and rudder in radians. The wind vector contains north/east/down velocity followed by three body angular gust rates. The model uses the Aerosonde linear coefficient laws, constant density and a quadratic motor law. The simulated plant and trim use the same thrust factor. The default 0.5 follows the Simulink motor block. Factor 1 follows MATLAB EOM6dof and the trim objective.
- `fixedwing/trim.py` uses [Optuna](https://optuna.org/) TPE studies with a seeded lift estimate. Airspeed, climb, attitude rates and turn geometry eliminate kinematic equalities. A moment balance gives the control surfaces and axial force balance gives throttle. Optuna selects incidence and, for turns, bank. Up to six locally refined candidates use finite-difference force corrections enqueued into the same study. Saturated commands are evaluated against the actual plant. The solver rejects a best penalized score greater than 1e-6 and independently checks kinematic errors. Straight trim assumes zero sideslip and bank. The model does not resolve stall or arbitrary asymmetric trim.
- `fixedwing/design.py` calculates central differences of derivatives and observations at the trim point, preserving all 12 states and four control plus six wind inputs. The 13 outputs use altitude, Euler angles, body velocities, rates, airspeed, incidence and sideslip. The separate five-state analytical models follow `UAV/Linearization/LinearizeUtilities.m`, including its original propulsion derivatives. They can differ from the numerical Jacobian. Compare in the same coordinates.
- [python-control 0.10.2](https://python-control.readthedocs.io/en/0.10.2/generated/control.lqr.html) constructs state-space models and solves continuous LQR at the scenario's initial and target speeds, midpoint and feasible outer nodes. The feedback states are down, attitude, air-relative body velocities and body rates. Measured airspeed selects interpolated gains. Ramped reference speed selects interpolated trim feedforward. The schedule clamps at its endpoints. The controller uses the selected attitude source and is independent of the original cascaded autopilot.
- `fixedwing/simulation.py` holds commands and wind constant during each fourth-order Runge–Kutta step. This integration differs from the original Simulink ode1be setting. Euler pitch singularity, invalid inertia, infeasible trims, excessive velocity and ground contact can terminate a run. Node stability and a few test cases do not establish closed-loop stability everywhere. The dashboard is intended for desktop simulation.

## Use from Python

```python
from fixedwing.model import Aircraft
from fixedwing.trim import trim
from fixedwing.design import linearize, analytical
from fixedwing.simulation import Scenario, run
from fixedwing.sensors import SensorConfig

aircraft = Aircraft(mass=14.0)
point = trim(aircraft, speed=25, climb=1, radius=200)
full = linearize(aircraft, point)
longitudinal, lateral = analytical(aircraft, point)
sensors = SensorConfig(feedback="ekf", gps_hz=5, seed=42)
result = run(aircraft, Scenario(speed=22, speed_step=5), sensors=sensors)
print(result["fusion"])
print(result["tests"])
```

To provide custom navigation, pass a callable as `run(..., navigator=provider)`. Each tick it receives `(scenario, trim_point, time_s, state)` and returns airspeed in m/s, altitude in m and heading in radians. Give each run its own stateful waypoint manager. Keep commands within the designed speed grid. Add presets in `app.py` and register display functions in the `views` object in `static/app.js`. The dashboard uses `GET /api/config` and `POST /api/run` with `aircraft`, `scenario` and `sensors` objects. The `feedback` field accepts `ekf`, `complementary` or `ideal`. The C/C++ port remains future work.

## Verification

Run the following from the project directory.

```powershell
uv run --locked python -m pytest -q
uv run --locked python -m tests.browser_smoke
uv run --locked python -m tests.browser_points
uv run --locked python -m tests.browser_tuning
uv run --locked python -m tests.compare_controllers
uv run --locked python -m tests.browser_fusion
uv run --locked python -m tests.browser_map
uv run --locked python -m tests.browser_designer
uv run --locked python -m tests.compare_matlab
```

The browser tests require the local server and Microsoft Edge. They save dashboard, operating point, fusion and map screenshots. The optional MATLAB check requires MATLAB with Control System Toolbox and the sibling UAV folder. It calls the original functions directly from a temporary directory, with no project startup or Simulink model saves.

For the initial verification, six derivative cases and three analytical model pairs used Python-generated trim states with thrust factor 1. Maximum absolute differences were 4.4e-15 for the ten shared derivative components, 3.6e-15 for longitudinal matrices and 1.5e-14 for lateral matrices. These checks cover MATLAB equations at supplied points. The MATLAB optimizer, compiled Simulink trajectories, and real aircraft performance have not been independently matched.
