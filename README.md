# Receding-Horizon Racing Control with Limited Track Preview: A Model Predictive Control Study in Simulink

**MathWorks Global Student Challenge 2026 | Category: Autonomous Vehicles | Project 208: Path Planning for Autonomous Race Cars**

> A race car that only sees part of the track. We control it with Model Predictive Control (MPC) that plans a few seconds ahead from the measured vehicle state, executes the first input, and re-plans. We then measure how much lap time is lost when the track preview is limited and noisy, compared with a planner that knows the whole circuit, and whether the solver is fast enough for real time.

> **Status (27 Nov 2026):** project direction revised from offline racing-line optimization (SCP) to receding-horizon control. `[TODO: confirm the three-layer structure and the prediction model (kinematic or dynamic) with our advisor, then remove this note.]`

<!-- Replace with a real image/GIF once available -->
![Hero: MPC with limited preview vs full-map reference](docs/media/hero.gif)

- Demo video: `[TODO: YouTube link, title tagged #GlobalStudentChallenge2026]`
- Team: `[TODO: team name]` (Keiza, Jeni, Kael)
- Institution: `[TODO]`
- MATLAB release: `[TODO: e.g. R2025b]`
- Required products: MATLAB, Simulink, Vehicle Dynamics Blockset, Optimization Toolbox
- Model Predictive Control Toolbox: `[TODO: confirm campus licence. If unavailable, the linear MPC is built manually with quadprog.]`

---

## Contents

1. [Problem Statement](#1-problem-statement)
2. [Contribution and Positioning](#2-contribution-and-positioning)
3. [Mapping to Project 208](#3-mapping-to-project-208)
4. [Solution Approach](#4-solution-approach)
5. [How MATLAB and Simulink Were Used](#5-how-matlab-and-simulink-were-used)
6. [How Generative AI Was Used](#6-how-generative-ai-was-used)
7. [Experiments](#7-experiments)
8. [Key Results](#8-key-results)
9. [Repository Structure](#9-repository-structure)
10. [Getting Started](#10-getting-started)
11. [Milestones and Decision Points](#11-milestones-and-decision-points)
12. [Limitations and Future Work](#12-limitations-and-future-work)
13. [Team](#13-team)
14. [References](#14-references)

---

## 1. Problem Statement

Most racing-line planners, including many Project 208 submissions, compute the line once, offline, from a complete and exact map of the circuit. A real autonomous car does not have this bird's-eye view. It perceives the track a limited distance ahead, its measurements are noisy, its model of the tyres is uncertain, and its controller must decide within a few milliseconds.

This project treats racing as a **closed-loop control problem** rather than an offline planning problem:

- The car is controlled by MPC: at every control step it predicts the vehicle motion over a short horizon, optimizes the inputs subject to steering, grip, and track limits, applies only the first input, and repeats from the newly measured state.
- The MPC is given only the track inside a **preview window** of length `L` ahead of the car.

**Research question:** How much lap time and safety margin are lost when track preview is limited and measurements are noisy, compared with a reference that knows the full track, and what keeps the solver fast enough for real-time control?

**Goal:** a reproducible MATLAB/Simulink toolchain that

- simulates a race car in Vehicle Dynamics Blockset under a classical baseline controller and under MPC,
- restricts the track information available to the controller to a configurable preview distance, with optional sensor noise,
- compares lap time, tracking error, off-track events, and per-step solve time against a full-map reference, and
- reports where the approach fails as well as where it works.

## 2. Contribution and Positioning

We do not claim a new control theory. MPC for autonomous racing, including contouring-style formulations that maximize progress along the track (MPCC), is well studied. Our contribution is a measured study, implemented in the MathWorks toolchain:

1. **A MATLAB/Simulink implementation** of racing MPC on a Vehicle Dynamics Blockset plant, built in layers from a classical baseline to limited-preview MPC, with open code and reproducible experiments.
2. **Quantified cost of limited preview:** lap time and off-track events as a function of preview distance, against a full-map reference that acts as a performance bound.
3. **Robustness study:** sensor noise and friction-coefficient mismatch between the prediction model and the plant.
4. **Real-time feasibility:** per-step solve time compared with the control period, reported as a result rather than assumed.

### Prior work we build on and compare against

| | Earlier Project 208 submissions (as described in their READMEs) | TUMFTM open-source tools | MPCC racing literature (e.g. Liniger et al.) | **This work** |
|---|---|---|---|---|
| Main approach | Offline racing line (min curvature, shortest path, or compromise) | Offline racing line (min curvature, min time) | Online MPC maximizing progress | Online MPC, from tracking MPC to progress-maximizing MPC |
| Track knowledge | Full map | Full map | `[TODO: check per paper]` | Limited preview window, varied in experiments |
| Platform | MATLAB / Simulink | Python | `[TODO: check per paper]` | MATLAB, Simulink, Vehicle Dynamics Blockset |
| Robustness to noise and model mismatch | Not described | Not the focus | `[TODO: check per paper]` | Measured (E3, E4) |
| Solve time reported against control period | Not described | Not applicable (offline) | `[TODO: check per paper]` | Yes (E5) |

The comparison reflects what the sources describe; it is not a line-by-line review of their code, and the table may omit features.

`[TODO before submission: complete the literature search on racing MPC, MPCC, and limited-preview control in docs/literature.md, fill the TODO cells above, and state the gap honestly. Novelty is expected to be moderate.]`

## 3. Mapping to Project 208

| # | Project 208 suggested step | Our implementation | Owner |
|---|---|---|---|
| 1 | Research optimization-based path planning | `docs/literature.md` (offline planning and racing MPC) | Keiza |
| 2 | Define a basic bicycle vehicle model | Bicycle model as MPC prediction model (`+mpc/`); Vehicle Dynamics Blockset vehicle as plant | Kael |
| 3 | Create or import a racetrack | CSV importer (TUMFTM format) and Driving Scenario Designer tracks | Jeni |
| 4 | Generate a minimum-time velocity profile | Forward-backward speed profile on the full-map reference line (Layer 0) | Keiza |
| 5 | Formulate an optimization problem | Min-curvature QP (Layer 0); one QP per control step in linear MPC (Layers 2 and 3) | Keiza |
| 6 | 2D visualization in real time | Animation of the car, its preview window, and the MPC predicted trajectory | Jeni |
| 7 | Test robustness on different racetracks | Benchmark suite of at least three tracks with different character (E6) | Jeni, Keiza |
| A1 | Advanced: Vehicle Dynamics Blockset | Plant for all closed-loop simulations | Kael |
| A1 | Advanced: obstacles | Out of scope (future work) | n/a |
| A2 | Advanced: Simscape and battery | Out of scope (future work) | n/a |

## 4. Solution Approach

The system is built in four layers. Each layer must work before the next starts, so a complete submission exists even if the highest layer is not finished.

| Layer | Content | Role |
|---|---|---|
| 0. Reference | Full-map racing line (min-curvature QP) and speed profile (forward-backward pass) | Performance bound and reference trajectory. Not the core. |
| 1. Classical baseline | Pure pursuit or Stanley for steering, PI for speed, in Simulink with Vehicle Dynamics Blockset | Working foundation and comparison point for MPC |
| 2. Linear tracking MPC (core) | Bicycle prediction model, one QP per control step, steering and tyre-force limits, follows the reference within the horizon | Closed-loop MPC framework |
| 3. Limited-preview MPC (stretch goal) | Car sees only `L` m of track ahead and maximizes progress inside that window (MPCC-style) | Answers the question of racing without a perfect map |

```
          Track map ──> Preview window (length L, optional noise)
                                     |
 measured state ──> MPC: predict over horizon, optimize inputs ──> first input
       ^                                                                |
       └────────────── Vehicle Dynamics Blockset plant <────────────────┘
```

Nonlinear MPC (for example `nlmpc`, or sequential convex iterations inside each control step) is an optional extension only if Layer 3 works and our advisor recommends it.

### 4.1 Vehicle models

**Plant (Simulink):** Vehicle Dynamics Blockset vehicle model `[TODO: specify the exact block / model]`. This is the "real car" in every experiment.

**Prediction model (MPC):** bicycle model in path (Frenet) coordinates.

| | Kinematic bicycle | Dynamic bicycle |
|---|---|---|
| States | lateral error `e_y`, heading error `e_psi`, speed `v` | adds lateral velocity and yaw rate |
| Tyres | none (slip ignored) | linear or simplified tyre model |
| Valid at | low to moderate lateral acceleration | closer to the grip limit |
| Solver cost | lower | higher |

`[TODO: choose kinematic or dynamic after advisor consultation; record the decision and reason here.]`

**Vehicle parameters** (shared between plant and prediction model where possible):

| Parameter | Symbol |
|---|---|
| Mass | `m` |
| Yaw inertia | `Iz` |
| Distances CG to front and rear axle | `lf`, `lr` |
| Tyre friction coefficient | `mu` |
| Cornering stiffness (dynamic model) | `Cf`, `Cr` |
| Max drive and braking force | `F_drive_max`, `F_brake_max` |
| Drag and downforce area | `CdA`, `ClA` |
| Max steering angle and rate | `delta_max`, `ddelta_max` |
| Vehicle width | `w` |

### 4.2 Track representation and preview window

- Input: `x, y, w_right, w_left` (TUMFTM Race Track Database format) or tracks exported from Driving Scenario Designer.
- Smoothing and spline resampling, with arc length `s`, curvature, and normal vectors.
- **Preview window:** at each control step the controller receives only the centerline, curvature, and track widths for `s` in `[s_car, s_car + L]`. Everything beyond `L` is unknown to the controller.
- **Sensor noise (optional):** Gaussian noise on measured position and heading, and on the track boundaries inside the window, with configurable standard deviation.

### 4.3 Layer 0: full-map reference

- Minimum-curvature line from a QP (`quadprog`), with iterative re-linearization as in Heilmeier et al.
- Speed profile on that line from a forward-backward pass under a friction-ellipse limit.
- Used as (a) the reference trajectory for Layers 1 and 2 and (b) the full-knowledge performance bound in the experiments.

### 4.4 Layer 1: classical baseline

- Lateral control: `[TODO: pure pursuit or Stanley]`.
- Longitudinal control: PI controller with feedforward from the reference speed profile.
- Logged: speed `v(s)`, lateral error `e_y(s)`, off-track events, lap time `T_lap`.

### 4.5 Layer 2: linear tracking MPC

At each control step `k` with period `Ts`:

1. Measure the state and project it onto the track to get `s`, `e_y`, `e_psi`, `v`.
2. Linearize and discretize the prediction model around the reference (or the shifted previous solution) over a horizon of `N` steps.
3. Solve one QP:
   - Cost: weighted tracking error to the reference, input effort, and input rate (`Q`, `R`, `S` weights).
   - Constraints: steering angle and rate limits, acceleration limits, a linearized (polygonal) friction-ellipse limit, and track bounds `-(w_right - w/2) <= e_y <= (w_left - w/2)`.
4. Apply the first input; shift the solution as the warm start for the next step.

Implementation: Model Predictive Control Toolbox (`mpc` object or Adaptive/Linear Time-Varying MPC blocks in Simulink) if licensed; otherwise a manual condensed QP with `quadprog` in a MATLAB Function block. `[TODO: record which was used.]`

### 4.6 Layer 3: limited-preview MPC (stretch goal)

- No precomputed racing line is given. The MPC receives only the track inside the preview window.
- Cost: maximize progress `s` at the end of the horizon, with penalties on contouring and lag error and on input effort (MPCC-style, following Liniger et al.).
- Constraints: same as Layer 2, with track bounds built only from the visible window. The horizon is clipped so predictions never extend beyond `L`.
- A terminal speed limit at the end of the window ensures the car can still stop or slow down for whatever lies beyond it. `[TODO: decide the terminal constraint and document it in docs/formulation.md.]`

### 4.7 Metrics

| Metric | Meaning |
|---|---|
| `T_lap` | Simulated lap time |
| `T_lap - T_ref` | Lap time lost relative to the full-map reference |
| `max |e_y|`, RMS `e_y` | Lateral tracking error (Layers 1 and 2) |
| Off-track events | Count of boundary violations by the plant |
| Solve time per step (median, max) | Compared with control period `Ts` |
| Solver failures | Infeasible or iteration-limit QPs per lap |

### 4.8 Validation checks

- Forward-backward speed profile on a simple oval checked against a hand-calculated lap time.
- Prediction model versus plant: open-loop comparison of the bicycle model and the Vehicle Dynamics Blockset vehicle for the same inputs.
- MPC with full preview and no noise should approach the Layer 0 reference; a large gap indicates a bug or a model limit, and is investigated before other experiments.
- Unit tests for units and signs (m/s versus km/h, left versus right, radians versus degrees).

## 5. How MATLAB and Simulink Were Used

| Product | Used for |
|---|---|
| MATLAB | Track processing, preview extraction, experiment scripts, plots, animation |
| Simulink | Closed-loop simulation harness, controllers, sensor model, logging |
| Vehicle Dynamics Blockset | Vehicle plant for all closed-loop experiments |
| Model Predictive Control Toolbox | MPC design and Simulink MPC blocks `[TODO: used / not available]` |
| Optimization Toolbox | `quadprog` for the min-curvature reference and, if needed, the manual MPC QP |
| Driving Scenario Designer | Importing or building tracks `[TODO: used / not used]` |
| App Designer | Interactive front end `[TODO: included / excluded]` |

## 6. How Generative AI Was Used

> This section must reflect what the team actually did. Fill it from `docs/genai_log.md`, which is updated at every working session.

**Tools used:** `[TODO: list the tools actually used, e.g. Claude, MATLAB Copilot, Simulink Copilot, GitHub Copilot]`

### Workflow

| Stage | How AI was used | How we verified the output |
|---|---|---|
| Literature review | Summarizing papers, finding related work | Checked titles, authors, venues, and DOIs against the original sources |
| Project scope revision | Proposing the shift from offline SCP to MPC with limited preview after advisor feedback, and explaining MPC concepts | Discussed with our advisor `[TODO: record outcome]`; checked against MPC textbooks |
| Planning and design | Discussing formulations, cost functions, and constraints | Compared against papers and tested on small examples |
| Code | Drafting MATLAB functions and tests | Unit tests, hand calculations, comparison with the full-map reference |
| Simulink | `[TODO]` | `[TODO]` |
| Debugging | Explaining errors and proposing fixes | Reproduced the bug, checked the fix with a test |
| Documentation | Drafting and editing README text | Team review against the actual results |

### Verification policy

- AI-generated code is not accepted until it passes a test we can explain.
- Every reference is checked against the original source before it is cited.
- Numbers in this README come from scripts in the repository, not from AI text.

### Examples where AI output was wrong and we caught it

`[Keep only the entries that match your own log, and add your own.]`

- A reference list drafted by AI contained a wrong venue for one paper (the sequential two-step algorithm); the error was found and corrected during a source check.
- In the earlier offline-planning version of the project, an AI explanation of how vehicle characteristics change the optimal racing line was inconsistent with vehicle-dynamics reasoning; the team revised it into a testable hypothesis.
- `[TODO: add code or Simulink errors from docs/genai_log.md]`

Full record: [`docs/genai_log.md`](docs/genai_log.md).

## 7. Experiments

All tables show planned results; values are filled from the scripts in `experiments/`. Controller settings (weights, horizon, `Ts`) are reported with every result.

**E1: Baseline versus MPC.** Same track and vehicle, full preview, no noise.

| Controller | Lap time (s) | RMS `e_y` (m) | Max `e_y` (m) | Off-track events | Median / max solve time (ms) |
|---|---|---|---|---|---|
| Layer 0 reference (planned) | `[TBD]` | n/a | n/a | n/a | n/a |
| Layer 1: pure pursuit / Stanley + PI | `[TBD]` | `[TBD]` | `[TBD]` | `[TBD]` | n/a |
| Layer 2: tracking MPC | `[TBD]` | `[TBD]` | `[TBD]` | `[TBD]` | `[TBD]` |
| Layer 3: limited-preview MPC | `[TBD]` | n/a | n/a | `[TBD]` | `[TBD]` |

**E2: Preview distance.** Vary `L` (for example 20, 40, 80 m, and full map). Report lap time, lap time lost against the reference, and off-track events. Hypothesis: lap time degrades as `L` falls below the braking distance from top speed. This may be wrong, and the results state whether it holds.

| Preview `L` (m) | Lap time (s) | Lost vs. reference (s) | Off-track events |
|---|---|---|---|
| 20 | `[TBD]` | `[TBD]` | `[TBD]` |
| 40 | `[TBD]` | `[TBD]` | `[TBD]` |
| 80 | `[TBD]` | `[TBD]` | `[TBD]` |
| Full map | `[TBD]` | `[TBD]` | `[TBD]` |

**E3: Sensor noise.** Noise on position, heading, and track boundaries at `[TODO: levels]`. Report lap time, tracking error, and off-track events for baseline and MPC.

**E4: Friction mismatch.** Prediction model uses `mu` off by `[TODO: e.g. +/-10%]` from the plant. Report lap time and off-track events.

**E5: Real-time feasibility.** Solve time per step against control period `Ts` for different horizon lengths `N` and prediction models. Report the share of steps that exceed `Ts`, with the machine stated.

**E6: Robustness across tracks.**

| Track | Character | Length (m) | Baseline lap (s) | MPC lap (s) | Reference lap (s) | Off-track events |
|---|---|---|---|---|---|---|
| `[TODO]` | Oval / fast | | | | | |
| `[TODO]` | Hairpin-heavy | | | | | |
| `[TODO]` | Technical / mixed | | | | | |

## 8. Key Results

> Fill this section with final figures, GIFs, and tables. Every claim of improvement must have a number next to it, and every number must be reproducible from `main.m` or a script in `experiments/`.

- Baseline versus MPC comparison (E1)
- Lap time lost as a function of preview distance (E2)
- Effect of noise and friction mismatch (E3, E4)
- Solve time against control period (E5)
- Results across tracks (E6)
- Animation of the car with its preview window and the MPC predicted trajectory
- Whether the hypotheses held, including negative results

## 9. Repository Structure

```
.
├── README.md
├── main.m                      % runs baseline and MPC on one track from scratch
├── +track/                     % loading, smoothing, resampling, normals, Frenet projection
├── +vehicle/                   % parameter structs and presets
├── +reference/                 % Layer 0: min-curvature QP, forward-backward speed profile
├── +mpc/                       % prediction models, QP setup, MPC configuration
├── +sensing/                   % preview window extraction and noise models
├── +viz/                       % plots and animation
├── simulink/                   % Vehicle Dynamics Blockset harness, controllers, run scripts
├── experiments/                % E1-E6 scripts and configuration
├── tracks/                     % example tracks (CSV) and data sources
├── tests/                      % unit tests and regression checks
└── docs/
    ├── literature.md
    ├── formulation.md          % MPC cost, constraints, terminal condition
    ├── genai_log.md            % generative AI usage log
    └── media/
```

### Shared data contracts

| From to | Structure |
|---|---|
| Track to Reference and Sensing | `x_c, y_c, w_left, w_right, normal, s, kappa` |
| Sensing to MPC (each step) | `s_window, kappa_window, w_left_window, w_right_window` (length `L`) and measured state |
| Vehicle to Reference and MPC | `m, Iz, lf, lr, mu, Cf, Cr, F_drive_max, F_brake_max, CdA, ClA, delta_max, ddelta_max, width` |
| Reference to Controllers | `s, x, y, kappa, v_ref, T_ref` |
| Simulink to Analysis | `t, s, v, e_y, e_psi, delta, a, solveTime, offTrackFlag, T_lap` |

## 10. Getting Started

**Requirements:** MATLAB `[TODO: release]`, Simulink, Vehicle Dynamics Blockset, Optimization Toolbox. Recommended: Model Predictive Control Toolbox. Optional: Driving Scenario Designer.

```matlab
% 1. Clone the repository and open the project folder in MATLAB
% 2. Run baseline and MPC on the default track
main

% 3. Run a single experiment
run(fullfile('experiments', 'E2_preview_distance.m'))
```

To use your own data, provide a vehicle struct (Section 4.1) and a track CSV with columns `x, y, w_right, w_left` (meters). Random seeds, noise levels, controller settings, and tested MATLAB releases are recorded in `experiments/config/`. `[TODO: add expected run time on a stated machine.]`

## 11. Milestones and Decision Points

| Date | Milestone | If not met |
|---|---|---|
| `[TODO: ~11 Dec 2026]` | One track, Vehicle Dynamics Blockset plant, Layer 1 baseline running with measured lap time | Simplify the plant or track before adding MPC |
| 31 Dec 2026 | Layer 2 linear MPC following the reference in closed loop | Fall back to MPC Toolbox defaults or a kinematic model |
| 31 Jan 2027 | Layer 3 limited-preview MPC running | Lock Layers 1 and 2 as the submission; run E2-E4 with tracking MPC on a truncated reference; state the limitation |
| `[TODO: submission deadline]` | Experiments, README results, video | n/a |

## 12. Limitations and Future Work

- The plant is a simulation model, not a real car. Results show relative trends between controllers and preview distances, not real-world lap times.
- The linear MPC relies on linearization around a reference or previous solution; behaviour far from that point, especially at the grip limit, may degrade.
- Preview is modelled as an exact map window plus noise, not as a perception pipeline from camera or lidar data.
- Results depend on controller tuning and on the computer used for timing. Settings and hardware are reported with the results.
- Track surfaces are flat and level, with constant `mu` along the lap.
- Future work: nonlinear MPC (`nlmpc` or sequential convex iterations per step), learning the friction limit online, perception-based track boundaries (for example cones in Formula Student Driverless), obstacles and other cars, energy-aware control with Simscape.

## 13. Team

| Member | Role | Responsibilities |
|---|---|---|
| **Kael** | Vehicle Model and Control Lead | Vehicle Dynamics Blockset plant, Simulink harness, Layer 1 baseline, MPC implementation in Simulink, closed-loop validation |
| **Keiza** | MPC Formulation and Reference Lead | Literature review, MPC cost, constraints and horizon, Layer 0 reference, solve-time and results analysis |
| **Jeni** | Track, Sensing and Experiments Lead | Track import and processing, preview window and noise models, experiment scripts, visualization and animation, documentation |
| All | | `docs/genai_log.md` entries, testing on a second machine, video |

## 14. References

`[TODO: every reference below must be checked against the original source (authors, venue, year, DOI) before submission. New references added in the Nov 2026 revision are marked (unverified).]`

1. A. Liniger, A. Domahidi, and M. Morari, "Optimization-based autonomous racing of 1:43 scale RC cars," *Optimal Control Applications and Methods*, vol. 36, no. 5, pp. 628-647, 2015. DOI: 10.1002/oca.2123 (unverified)
   *Used for: MPCC formulation that maximizes progress along the track (Layer 3).*
2. J. B. Rawlings, D. Q. Mayne, and M. M. Diehl, *Model Predictive Control: Theory, Computation, and Design*, 2nd ed. Nob Hill Publishing, 2017. (unverified)
   *Used for: MPC fundamentals, receding horizon, terminal constraints.*
3. R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed. Springer, 2012. (unverified)
   *Used for: kinematic and dynamic bicycle models, path-following error dynamics.*
4. A. Heilmeier, A. Wischnewski, L. Hermansdorfer, J. Betz, M. Lienkamp, and B. Lohmann, "Minimum curvature trajectory planning and control for an autonomous race car," *Vehicle System Dynamics*, vol. 58, no. 10, 2020. DOI: 10.1080/00423114.2019.1631455
   *Used for: min-curvature QP and forward-backward speed profile (Layer 0).*
5. TUM Institute of Automotive Technology, *global_racetrajectory_optimization*. https://github.com/TUMFTM/global_racetrajectory_optimization
   *Used for: comparison point for the Layer 0 reference.*
6. TUM Institute of Automotive Technology, *Race Track Database*. https://github.com/TUMFTM/racetrack-database
   *Used for: track data.*
7. MathWorks, Model Predictive Control Toolbox documentation and path-following examples. `[TODO: add exact example names and URLs after checking availability in our release]`
8. Earlier Project 208 submissions:
   - G. Shetty, https://github.com/putta54/MW208_Raceline_Optimization
   - A. Rodriguez, https://github.com/Arttrm/MW_EiI_208_Trajectory_Planning_and_Tracking
   - J. Chouinard, https://github.com/borealis31/MW208_AUTON_RACECARS `[TODO: confirm this is the third listed submission and the author names]`
9. MathWorks, *Project 208: Path Planning for Autonomous Race Cars*. https://github.com/mathworks/MathWorks-Excellence-in-Innovation/tree/main/projects/Path%20Planning%20for%20Autonomous%20Race%20Cars
10. MathWorks, *Global Student Challenge 2026*. https://www.mathworks.com/academia/students/competitions/student-challenge/global-student-challenge.html

`[TODO: add racing MPC papers found in the literature search, especially work on limited preview, robustness, and real-time solvers.]`

## Acknowledgements

Built for the MathWorks Global Student Challenge 2026. We thank `[TODO: academic advisor]` for guidance on control design and for the feedback that redirected this project toward closed-loop control; all code and models in this repository were written by the team. Earlier Project 208 contributors and the TUMFTM group made their work public, and it informed our literature review.

## Licence

`[TODO: e.g. MIT]`. Track data retain the licence of their source.
