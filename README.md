# Minimum-Time Racing Line Optimization using Sequential Convex Programming with Simulink-in-the-Loop Refinement

**MathWorks Global Student Challenge 2026 | Category: Autonomous Vehicles | Project 208: Path Planning for Autonomous Race Cars**

> Give the tool a car and a track. It computes the minimum-time racing line and speed profile, replays it in a Vehicle Dynamics Blockset simulation, measures how much lap time is lost between plan and execution, and refines the plan using that feedback.

<!-- Replace with a real image/GIF once available -->
![Hero: planned vs simulated racing line](docs/media/hero.gif)

- Demo video: `[TODO: YouTube link, title tagged #GlobalStudentChallenge2026]`
- Team: `[TODO: team name]` (Keiza, Jeni, Kael)
- Institution: `[TODO]`
- MATLAB release: `[TODO: e.g. R2025b]`
- Required products: MATLAB, Simulink, Optimization Toolbox, Vehicle Dynamics Blockset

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
11. [Limitations and Future Work](#11-limitations-and-future-work)
12. [Team](#12-team)
13. [References](#13-references)

---

## 1. Problem Statement

The fastest way around a circuit depends on both the track and the car. In autonomous racing, a planner usually computes a racing line and speed profile offline using a simplified vehicle model, and a controller then tries to follow it. Two problems follow:

1. **Proxy objectives.** Many fast planners minimize curvature as a stand-in for lap time. This ignores how acceleration, braking, drag, and downforce shape the best line for a given vehicle.
2. **The plan-to-execution gap.** A plan made with a simple model is rarely driven exactly as planned. The car runs wide, loses speed, or is slower than predicted, and this loss is usually not fed back into the plan.

**Goal:** build a reproducible MATLAB/Simulink toolchain that

- computes a minimum-time racing line and speed profile for a user-defined vehicle and track,
- replays the plan in a higher-fidelity Simulink vehicle model with a path-following controller,
- quantifies the gap between planned and simulated lap time, and
- uses the simulation result to refine the plan, reporting whether the simulated lap time actually improves.

## 2. Contribution and Positioning

We do not claim a new optimization theory. Minimum-time racing line optimization, convex speed profiles, and sequential convex programming are established. Our contribution is a combination, implemented and evaluated in the MathWorks toolchain:

1. **A MATLAB-native implementation** of minimum-time racing line optimization built on Optimization Toolbox solvers, with open code and reproducible experiments.
2. **Simulink-in-the-loop refinement:** a procedure that uses closed-loop results from Vehicle Dynamics Blockset to correct the planning limits and re-plan, with an ablation showing its effect.
3. **Quantified plan-to-execution gap** across vehicles and tracks, rather than only planned lap times.
4. **An experiment design that tests, rather than assumes,** how the optimal line changes with vehicle parameter ratios (Section 7).

### Prior work we build on and compare against

| | Earlier Project 208 submissions (as described in their READMEs) | TUMFTM open-source tools | Sequential convex min-lap-time paper (TU/e, 2025) | **This work** |
|---|---|---|---|---|
| Path objective | Min curvature, shortest path, or hand-tuned compromise | Shortest path, min curvature (iterative), min time | Minimum lap time with free trajectory | Min curvature initialization, then minimum lap time |
| Platform | MATLAB / Simulink | Python | MATLAB with YALMIP and ECOS | MATLAB with Optimization Toolbox, Simulink |
| Closed-loop validation | Varies (Stanley or pure pursuit in some) | Not the focus | Not described | Vehicle Dynamics Blockset with a path-following controller |
| Execution results fed back into the plan | Not described | Not described | Not described | Yes (Stage 4) |
| Reusable app | Not described | Command-line scripts | Research code | App Designer front end |

The comparison reflects what the sources describe; it is not a line-by-line review of their code, and the table may omit features. To our knowledge, among Project 208 submissions this combination has not been reported, but related ideas exist elsewhere in the literature.

`[TODO before submission: read arXiv:2602.15642 and arXiv:2601.21027 (execution-feedback trajectory optimization) and position this work against them in docs/literature.md.]`

## 3. Mapping to Project 208

| # | Project 208 suggested step | Our implementation | Owner |
|---|---|---|---|
| 1 | Research optimization-based path planning | `docs/literature.md` | Keiza |
| 2 | Define a basic bicycle vehicle model | Parametric point-mass and friction-ellipse planner model (`+vehicle/`); single-track model in Simulink | Kael |
| 3 | Create or import a racetrack | CSV importer (TUMFTM format) and Driving Scenario Designer tracks | Jeni |
| 4 | Generate a minimum-time velocity profile | Fixed-path convex speed optimization, cross-checked by a forward-backward pass | Keiza |
| 5 | Formulate an optimization problem | Iterative QP (min curvature), then sequential convex programming (min time) | Keiza |
| 6 | 2D visualization in real time | App Designer app with speed-coloured line and animation | Jeni |
| 7 | Test robustness on different racetracks | Benchmark suite of `[TODO: N]` tracks | Jeni, Keiza |
| A1 | Advanced: Vehicle Dynamics Blockset | Core of this project: replay and refinement (Stages 3 and 4) | Kael |
| A1 | Advanced: obstacles | Out of scope (future work) | n/a |
| A2 | Advanced: Simscape and battery | Out of scope (future work) | n/a |

## 4. Solution Approach

The pipeline has four stages.

```
Track + Vehicle  ->  Stage 1: min-curvature line  ->  Stage 2: min-time line + speed profile
                                                              |
                          Stage 4: refine limits, re-plan  <-  Stage 3: Simulink closed-loop replay
```

### 4.1 Planner vehicle model

A parametrized point-mass model with a friction ellipse and aerodynamics:

| Parameter | Symbol |
|---|---|
| Mass | `m` |
| Tyre friction coefficient | `mu` |
| Max drive force / engine power | `F_drive_max`, `P_max` |
| Max braking force | `F_brake_max` |
| Drag area | `CdA` |
| Downforce area | `ClA` |
| Vehicle width | `w` |
| Air density | `rho` |

Available grip grows with speed through downforce: `F_grip(v) = mu * (m*g + 0.5*rho*ClA*v^2)`.

For vehicle comparisons we report ratios as well as raw parameters, with the reference speed stated: power-to-weight `P_max/m`, downforce-to-weight `0.5*rho*ClA*v_ref^2/(m*g)`, drag-to-weight `0.5*rho*CdA*v_ref^2/(m*g)`, and longitudinal-to-lateral acceleration capability at a stated speed.

### 4.2 Track representation

- Input: `x, y, w_right, w_left` (TUMFTM Race Track Database format) or tracks exported from Driving Scenario Designer.
- Smoothing and spline resampling to `N` points, with arc length `s` and normal vectors.
- Decision variable: lateral offset from the centerline at each point, bounded by the track width minus half the vehicle width. The first and last points are tied so the line closes.

### 4.3 Stage 1: minimum-curvature initialization

A quadratic program (`quadprog`) minimizes the squared discrete curvature of the line within the track bounds. This gives a smooth, feasible starting line and serves as the first comparison baseline. The first version ignores the cross term in the curvature expression; an iterative re-linearization around the previous solution (as in Heilmeier et al.) is applied to reduce the resulting error.

### 4.4 Stage 2: minimum-time line and speed profile

- **Speed profile on a fixed line.** Using `b = v^2`, longitudinal acceleration becomes `b'/2` and lateral acceleration becomes `kappa*b` (Lipp and Boyd). The friction-ellipse constraint is second-order conic, and the drag term is linear in `b`.
- **Power limit.** A power limit is linear in the wheel force and the lethargy `dt/ds = 1/v`, not in `b`. We therefore follow the kinetic-energy and lethargy formulation of van den Eshof et al. for the combined problem. `[TODO: verify that every constraint in our final model is convex, and document the formulation in docs/formulation.md.]`
- **Reference check.** A forward-backward pass computes a speed profile for the same line; the two must agree within a stated tolerance before the solver is trusted.
- **Line update.** The nonconvex terms (curvature coupling with speed, arc-length change) are linearized around the previous iterate, giving a convex subproblem solved with `coneprog` (SOCP) or `quadprog`/`linprog` where sufficient. Iterations stop when the lap-time improvement falls below a tolerance. The best iterate is kept, and a trust region is added if iterations diverge.

`[TODO: decide by 31 Jan 2027 whether the final method is SCP (coneprog) or the iterative-QP fallback. Record the decision and the reason here.]`

### 4.5 Stage 3: Simulink closed-loop replay

- Plant: a Vehicle Dynamics Blockset vehicle model `[TODO: specify the exact block / model]`, parametrized with the same mass, aerodynamic, and power parameters as the planner. Differences that remain (load transfer, tyre behaviour, yaw dynamics) are what make the gap measurable.
- Controller: lateral control by `[TODO: pure pursuit or Stanley]` and longitudinal control by `[TODO: PI controller with feedforward from the planned speed profile]`.
- Logged outputs: simulated speed `v_sim(s)`, lateral deviation `e(s)`, off-track events, and simulated lap time `T_sim`.
- Reported metrics: planned lap time `T_plan`, `T_sim`, the gap `T_sim - T_plan`, maximum lateral deviation, and number of off-track events.

### 4.6 Stage 4: Simulink-in-the-loop refinement

The idea is to let simulation results correct the limits the planner assumed.

1. Divide the track into segments (for example, corners and the straights between them).
2. For each segment, compare simulated and planned speed, and record the lateral deviation.
3. Where the car is slower than planned or runs wide, reduce the planner's usable acceleration limits for that segment by a factor `gamma_j` in `(0, 1]`, and optionally increase the track-boundary margin by the observed deviation.
4. Re-plan with the adjusted limits (Stage 2) and replay (Stage 3).
5. Repeat until the improvement in `T_sim` falls below a tolerance or a maximum number of iterations is reached. Keep the iterate with the best `T_sim` that has no off-track events.

This is a hypothesis to test, not a guaranteed improvement. Experiment E6 compares simulated lap time with and without refinement, and we report the result whichever way it goes.

`[TODO: finalize the update rule for gamma_j and the stopping tolerance after the first Simulink replay.]`

### 4.7 Validation checks

- Forward-backward pass versus convex speed profile (must agree).
- Hand-calculated lap time on a simple oval (analytic check).
- Lap time on a shared real circuit compared against published values and the TUMFTM reference line, with differences in vehicle parameters stated.
- Unit tests for units and signs (m/s versus km/h, left versus right).

## 5. How MATLAB and Simulink Were Used

| Product | Used for |
|---|---|
| MATLAB | Track processing, vehicle model, experiment scripts, plots, animation |
| Optimization Toolbox | `quadprog` (min curvature), `coneprog` and `linprog` (convex subproblems), `fmincon` (comparison baseline) |
| Simulink | Closed-loop simulation harness, controller, logging |
| Vehicle Dynamics Blockset | Higher-fidelity vehicle model used to replay and refine the plan |
| Driving Scenario Designer | Importing or building tracks `[TODO: used / not used]` |
| App Designer | Interactive front end |
| Global Optimization Toolbox | Optional comparison with a genetic algorithm (`ga`) `[TODO: included / excluded]` |

## 6. How Generative AI Was Used

> This section must reflect what the team actually did. Fill it from `docs/genai_log.md`, which is updated at every working session.

**Tools used:** `[TODO: list the tools actually used, e.g. Claude, MATLAB Copilot, Simulink Copilot, GitHub Copilot]`

### Workflow

| Stage | How AI was used | How we verified the output |
|---|---|---|
| Literature review | Summarizing papers, finding related work | Checked titles, authors, venues, and DOIs against the original sources |
| Planning and design | Discussing formulations and project scope | Compared against papers and tested on small examples |
| Code | Drafting MATLAB functions and tests | Unit tests, hand calculations, comparison with the forward-backward reference |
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
- An AI explanation of how vehicle characteristics change the optimal racing line was inconsistent with vehicle-dynamics reasoning; the team revised it, and the claim is now stated as a hypothesis that Experiment E1 and the scaling control E3 test.
- `[TODO: add code or Simulink errors from docs/genai_log.md]`

Full record: [`docs/genai_log.md`](docs/genai_log.md).

## 7. Experiments

All tables show planned results; values are filled from the scripts in `experiments/`.

**E1: One track, three vehicles.** Vehicles are defined by relative capability. Exact values are in `experiments/config/`.

| Vehicle | Parameter relationship | Hypothesis to test |
|---|---|---|
| Car A | Low power relative to grip, modest aerodynamics | Line closer to minimum curvature |
| Car B | High power relative to grip, little downforce | More squaring-off and early throttle on corner exit |
| Car C | High downforce relative to weight | Speed-dependent line: fast corners differ from slow corners |

These hypotheses follow from the friction-ellipse trade-off between cornering and acceleration. They may be wrong, and the results section states whether the observed lines agree.

**E2: Cross-evaluation.** Each car is driven on each car's optimized line. If the line is vehicle-specific, the diagonal should be fastest in each row, subject to convergence and model limits.

| Lap time (s) | Line of Car A | Line of Car B | Line of Car C |
|---|---|---|---|
| Car A | `[TBD]` | `[TBD]` | `[TBD]` |
| Car B | `[TBD]` | `[TBD]` | `[TBD]` |
| Car C | `[TBD]` | `[TBD]` | `[TBD]` |

**E3: Scaling control.** Multiply grip, drive-force, and braking-force limits by the same factor. Under idealized scaling the optimal line should not change. We test this to avoid attributing line changes to "more grip" alone.

**E4: Baseline comparison.** Centerline, shortest path, minimum curvature, and our method, per vehicle.

| Method | Planned lap time (s) | Simulated lap time (s) | Improvement vs. centerline |
|---|---|---|---|
| Centerline | `[TBD]` | `[TBD]` | n/a |
| Shortest path | `[TBD]` | `[TBD]` | `[TBD]` |
| Minimum curvature | `[TBD]` | `[TBD]` | `[TBD]` |
| **Ours (Stage 2)** | `[TBD]` | `[TBD]` | `[TBD]` |
| **Ours (after Stage 4)** | `[TBD]` | `[TBD]` | `[TBD]` |

**E5: Sensitivity to friction.** Optimize for `mu` and simulate with `mu` off by `[TODO: for example +/-10%]`. Report lap-time change and off-track events.

**E6: Effect of Simulink-in-the-loop refinement.** Simulated lap time per refinement iteration, with and without refinement, plus the convergence plot. Negative or neutral results are reported.

**E7: Decision study.** For one track and base vehicle, compare the lap-time gain from `[TODO: +X% power]` versus `[TODO: +Y% downforce]`, with the assumptions stated.

**E8: Robustness across tracks.**

| Track | Character | Length (m) | Converged | Planned lap (s) | Simulated lap (s) | Compute time (s) |
|---|---|---|---|---|---|---|
| `[TODO]` | Oval / fast | | | | | |
| `[TODO]` | Hairpin-heavy | | | | | |
| `[TODO]` | Technical / mixed | | | | | |
| `[TODO]` | Real circuit | | | | | |

## 8. Key Results

> Fill this section with final figures, GIFs, and tables. Every claim of improvement must have a number next to it, and every number must be reproducible from `main.m` or a script in `experiments/`.

- Racing lines for the three vehicles, with ratios and reference speed stated
- Speed profiles `v(s)` for planned versus simulated
- Plan-to-execution gap per vehicle and track
- Refinement convergence (E6)
- Cross-evaluation matrix (E2) and baseline comparison (E4)
- Whether observed line changes agree with or contradict the hypotheses in E1

## 9. Repository Structure

```
.
├── README.md
├── main.m                      % runs the full pipeline from scratch
├── app/                        % App Designer application
├── +track/                     % loading, smoothing, resampling, normals
├── +vehicle/                   % parameter structs, presets, ratios
├── +optim/                     % min-curvature QP, speed profile, SCP, refinement loop
├── +viz/                       % plots and animation
├── simulink/                   % Vehicle Dynamics Blockset model, controller, run scripts
├── experiments/                % E1-E8 scripts and configuration
├── tracks/                     % example tracks (CSV) and data sources
├── tests/                      % unit tests and regression checks
└── docs/
    ├── literature.md
    ├── formulation.md
    ├── genai_log.md            % generative AI usage log
    └── media/
```

### Shared data contracts

| From to | Structure |
|---|---|
| Track to Optimizer | `x_c, y_c, w_left, w_right, normal, s` |
| Vehicle to Optimizer | `m, mu, g, F_drive_max, P_max, F_brake_max, CdA, ClA, rho, width` |
| Optimizer to Simulink and Visualization | `x, y, s, kappa, v, t, lapTime` |
| Simulink to Optimizer | `s, v_sim, e_lat, T_sim, offTrackFlag` |

## 10. Getting Started

**Requirements:** MATLAB `[TODO: release]`, Simulink, Optimization Toolbox, Vehicle Dynamics Blockset. Optional: Global Optimization Toolbox, Driving Scenario Designer.

```matlab
% 1. Clone the repository and open the project folder in MATLAB
% 2. Run the full pipeline (one track, three vehicles, Simulink replay)
main

% 3. Or launch the interactive app
app.RacingLineApp
```

To use your own data, provide a vehicle struct (Section 4.1) and a track CSV with columns `x, y, w_right, w_left` (meters). Random seeds, solver tolerances, and tested MATLAB releases are recorded in `experiments/config/`. `[TODO: add expected run time on a stated machine.]`

## 11. Limitations and Future Work

- The planner uses a point-mass model with constant `mu`: no load transfer, non-linear tyre behaviour, or yaw dynamics. The Simulink replay quantifies part of this gap but is itself a simplified representation of a real car.
- Refinement is a heuristic correction of planning limits, with no optimality guarantee. Its benefit is measured in E6, not assumed.
- Results depend on the chosen controller and its tuning. Controller settings are reported with the results.
- Track data are assumed perfectly known, with flat and level surfaces.
- Future work: static and moving obstacles, battery and energy-aware optimization with Simscape, cone-defined tracks for Formula Student Driverless, load-dependent tyre grip in the planner.

## 12. Team

| Member | Role | Responsibilities |
|---|---|---|
| **Keiza** | Path Planning and Optimization Lead | Literature review, min-curvature QP, convex speed profile, SCP, refinement loop, convergence analysis |
| **Jeni** | Track, Simulation and Visualization Lead | Track import and processing, multi-track suite, App Designer front end, animation, experiment scripts and figures |
| **Kael** | Vehicle Model and Control Lead | Vehicle parameter sets, Vehicle Dynamics Blockset model, controller, closed-loop logging and validation |
| All | | `docs/genai_log.md` entries, testing on a second machine, video |

## 13. References

1. A. Heilmeier, A. Wischnewski, L. Hermansdorfer, J. Betz, M. Lienkamp, and B. Lohmann, "Minimum curvature trajectory planning and control for an autonomous race car," *Vehicle System Dynamics*, vol. 58, no. 10, 2020. DOI: 10.1080/00423114.2019.1631455
   *Used for: min-curvature QP, iterative re-linearization, forward-backward speed profile.*
2. T. Lipp and S. Boyd, "Minimum-time speed optimisation over a fixed path," *International Journal of Control*, vol. 87, no. 6, pp. 1297-1311, 2014. DOI: 10.1080/00207179.2013.875224
   *Used for: convex fixed-path speed optimization.*
3. E. van den Eshof, J. van Kampen, and M. Salazar, "A computationally efficient framework for free-trajectory minimum-lap-time optimization of racing cars," arXiv:2511.13522, 2025.
   *Used for: sequential convex formulation of minimum-lap-time with free trajectory; main comparison point for our Stage 2.*
4. N. R. Kapania, J. Subosits, and J. C. Gerdes, "A sequential two-step algorithm for fast generation of vehicle racing trajectories," *ASME Dynamic Systems and Control Conference*, 2015. arXiv:1902.00606
   *Used for: alternating speed-profile and path steps. In that work the path step minimizes curvature under a fixed speed profile.*
5. F. Braghin, F. Cheli, S. Melzi, and E. Sabbioni, "Race driver model," *Computers & Structures*, vol. 86, no. 13-14, pp. 1503-1516, 2008.
   *Used for: the compromise between shortest path and minimum curvature.*
6. TUM Institute of Automotive Technology, *global_racetrajectory_optimization*. https://github.com/TUMFTM/global_racetrajectory_optimization
   *Used for: comparison point (open-source min-curvature and min-time tools).*
7. TUM Institute of Automotive Technology, *Race Track Database*. https://github.com/TUMFTM/racetrack-database
   *Used for: track data.*
8. Earlier Project 208 submissions:
   - G. Shetty, https://github.com/putta54/MW208_Raceline_Optimization
   - A. Rodriguez, https://github.com/Arttrm/MW_EiI_208_Trajectory_Planning_and_Tracking
   - J. Chouinard, https://github.com/borealis31/MW208_AUTON_RACECARS `[TODO: confirm this is the third listed submission and the author names]`
9. MathWorks, *Project 208: Path Planning for Autonomous Race Cars*. https://github.com/mathworks/MathWorks-Excellence-in-Innovation/tree/main/projects/Path%20Planning%20for%20Autonomous%20Race%20Cars
10. MathWorks, *Global Student Challenge 2026*. https://www.mathworks.com/academia/students/competitions/student-challenge/global-student-challenge.html

`[TODO: add the full citation for arXiv:2602.15642 and arXiv:2601.21027 after reading them, if they are used.]`

## Acknowledgements

Built for the MathWorks Global Student Challenge 2026. We thank `[TODO: academic advisor, if any]` for guidance on control design; all code and models in this repository were written by the team. Earlier Project 208 contributors and the TUMFTM and TU/e groups made their work public, and it informed our literature review.

## Licence

`[TODO: e.g. MIT]`. Track data retain the licence of their source.
