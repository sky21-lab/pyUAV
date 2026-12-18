# Flight controller design and comparison

Select a controller in **Scenario → Flight commands**. For a first comparison use the **Crosswind gust** preset. Keep aircraft parameters, sensor mode, random seed and setpoint rates fixed. Run each design and examine **Replay**, **Gain schedule** and **Validation**. Section 6 of [pyUAV.ipynb](pyUAV.ipynb) exposes the design and response plots.

## What changed in a matched simulation?

Run `uv run --locked python -m tests.compare_controllers` from the repository root. [The comparison script](tests/compare_controllers.py) uses a common 25 m/s level trim at 100 m, zero command changes and 18 s of flight. From 3 to 8 s, wind is 5 m/s east and 1 m/s down. The EKF receives twice the default sensor noise. The two optimized modes start from the default gains and target altitude response.

These values are means across seeds 42, 43 and 44. Each peak is the maximum absolute tracking error in a run from 3 to 18 s, including recovery. Elevator motion is the RMS difference between consecutive 20 Hz replay samples. The last column indicates command smoothness. It does not measure servo energy.

| Mode | Peak airspeed error (m/s) | Peak altitude error (m) | Peak heading error (°) | RMS elevator change (°) |
|---|---:|---:|---:|---:|
| Scheduled LQR | 0.540 | 1.623 | 11.43 | 0.100 |
| Optimized LQR | 0.548 | 0.858 | 11.48 | 0.319 |
| Manual PID | 0.527 | 0.892 | 9.02 | 0.196 |
| Optimized PID | 0.526 | 0.484 | 9.02 | 0.272 |
| LQG | 0.542 | 1.697 | 11.40 | 0.083 |
| Robust H∞ | 0.725 | 1.620 | 20.04 | 0.104 |

**For this gust**, altitude-tuned PID had the smallest peak height error. LQG produced the smoothest elevator commands. H∞ had the largest peak heading error. Its objective combines state and input energy, so a lower design bound alone gives little information about a particular peak. Three seeds and one wind profile are a small experiment. Repeat with other trim speeds, wind directions and measurement quality before generalizing.

## Controller families

### Scheduled and optimized LQR

[The scheduler](fixedwing/design.py) solves trim at a grid of airspeeds. The feedback vector contains down position, Euler angles, body velocity and body rates. North and east position are reserved for guidance. The controller interpolates trim inputs at requested speed and feedback gains at measured airspeed. It wraps heading error, accounts for wind in body velocity and clips commands to actuator limits.

The optimized version searches over three state costs and one input cost using seeded differential evolution. The search uses the local model at the selected point. A nonlinear comparison at that point chooses among the original gains, the proposed cost multipliers and their square roots. The design is recalculated at each schedule node.

### Manual and optimized PID

[The cascade](fixedwing/pid.py) has five loops. Each input row lists proportional, integral and derivative gains. Use SI units and radians for calculations even though the dashboard displays angles in degrees.

| Loop | Error input | Controlled quantity |
|---|---|---|
| Airspeed | m/s | Throttle fraction, with motor feedforward |
| Altitude | m | Pitch offset from trim, limited to ±20° |
| Heading | Wrapped radians | Roll offset from trim, limited to ±40° |
| Pitch | Radians | Elevator, negative for nose-up |
| Roll | Radians | Aileron and coupled rudder with yaw-rate damping |

Derivative feedback uses measurements, with an 80 ms airspeed filter. Integral contributions are bounded and freeze when the error would increase saturation at that loop's output. Integrator and filter state reset between runs. The optimizer varies the selected loop and its inner loop when present. It scales existing terms, so a zero term stays disabled. Manual gains can destabilize the simulated plant. The optimizer requires a baseline that can complete both nonlinear tests.

### LQG

[The LQG implementation](fixedwing/advanced.py) combines a discrete LQR regulator and a current-estimate Kalman filter. This follows the regulator and estimator construction described in the [MathWorks LQG guide](https://www.mathworks.com/help/control/getstart/linear-quadratic-gaussian-lqg-design.html) and its [discrete estimation equations](https://www.mathworks.com/help/control/ref/ss.kalman.html).

The plant is discretized at 100 Hz with a zero-order hold. At each node, two [discrete Riccati solves](https://docs.scipy.org/doc/scipy/reference/generated/scipy.linalg.solve_discrete_are.html) determine the regulator and observer. With identity measurement matrix, prior covariance $P$ and assumed measurement covariance $V$, the current correction is $L=P(P+V)^{-1}$. The dashboard reports spectral radii of $A_d-B_d K$ and $(I-L)A_d$. Each must be below one.

The observer predicts from the previous applied controls and simulated wind. It interpolates predictions and correction gains, wraps yaw innovations and corrects against ten feedback signals. The Sensors tab supplies attitude and rates through ideal, complementary or EKF feedback. Position and body velocities still come from the simulated state. This is a second, model-based filter. The diagonal covariances are tuning assumptions. They do not model every correlation or bias in the upstream estimates.

**Measurement noise ×** scales assumed measurement standard deviations. Raising it gives the prediction more influence. To change the actual simulated noise, use **Sensors**. LQG has no universal gain or phase margin guarantee, as illustrated by [Doyle's counterexample](https://authors.library.caltech.edu/records/e39yd-evs06).

### Robust H∞

For a frozen linearization, let $A$ be the reduced plant, $B$ its four actuator columns and $E$ the north, east and down wind columns. The cost uses the same positive diagonal $Q$ and $R$ as the LQR baseline. The performance output stacks $Q^{1/2}x$ and $R^{1/2}u$ for perturbations about trim. The implementation uses the full-information state-feedback construction in [Lemmon's Advanced Control notes, chapter 3, theorem 10](https://academicweb.nd.edu/~lemmon/courses/advanced-control/lecture-book/advanced-control-2025.pdf#page=155), with actuator weighting included.

$$A^T P + PA + Q - P(BR^{-1}B^T - EE^T/\gamma^2)P = 0, \qquad K=R^{-1}B^T P.$$

[The continuous Riccati solver](https://docs.scipy.org/doc/scipy/reference/generated/scipy.linalg.solve_continuous_are.html) receives the augmented input matrix $[B\ E]$ and block penalty $\mathrm{diag}(R,-\gamma^2 I)$. The search checks positive definiteness, the relative residual and the stabilizing branch, brackets feasibility and bisects 16 times. **H∞ margin ×** multiplies the resulting feasible threshold. A value closer to one requests stronger wind attenuation. Body velocity feedback uses the plant's ground-relative components to match the disturbance model. Airspeed still selects the schedule node.

**Gain schedule** shows the local bound and an independent frequency sweep of the largest singular value of the wind-to-performance transfer. The sweep includes DC and 301 logarithmically spaced frequencies from 0.001 to 1,000 rad/s. It can miss peaks between samples. At the default 25 m/s trim, the design bound was 0.5604 and the sampled peak was 0.4915. These are weighted induced gains, with no direct interpretation as metres or degrees.

The analysis assumes ideal state feedback at each frozen continuous operating point. The simulator also checks the discrete regulator poles with commands held for 10 ms. Interpolation, sensor errors, actuator limits, disturbances outside the model and rapid changes of operating point can alter the response. [Shamma and Athans](https://ntrs.nasa.gov/citations/19900064029) discuss why local checks alone cannot establish global gain-scheduled stability. All comparisons here are simulations.
