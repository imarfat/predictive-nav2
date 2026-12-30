# Experiment protocol

## Inputs

Each launch starts a fresh world. The development floor is 12 × 8 m with a main corridor, side passages, shelving, junctions and asymmetric landmarks. The occupancy map uses 5 cm cells rasterized from the fixed architectural plan. No moving objects, robot pose samples or simulator updates are included. AMCL receives the nominal start as an initial condition.

| Argument | Default | Meaning |
| --- | --- | --- |
| `scenario` | `static` | `static` routes around shelves. `crossing` traverses the junction. `head_on` approaches along the aisle. `multiple` uses three passages. `occluded` starts a fast crossing behind a rack. |
| `seed` | `42` | Integer from 0 to 2147483647 used for obstacle delay jitter and Gazebo's seed option. |
| `start`, `goal` | Layout values | Comma-separated x, y and yaw in metres and radians, e.g. `start:=-4.5,0,0 goal:=4.5,0,0`. |
| `timeout` | `90` | Positive simulated seconds from goal dispatch. |
| `layout` | [development.yaml](../src/predictive_nav_bench/config/development.yaml) | YAML file with walls, poses and obstacle scripts. Supply an absolute path for a separate layout. |
| `output` | `runs` | Parent of a new `<scenario>-<seed>` directory. Interactive repeats append `-2`, `-3`, etc. Measured trials require a fresh directory. |
| `headless`, `rviz` | `true`, `false` | Gazebo server only with headless rendering, and optional RViz. |
| `benchmark`, `slam` | `true`, `false` | Disable measurement for interactive static navigation. Mapping requires interactive mode because the map origin is relative to initialization. |

Wall records give center x, center y, width and depth. Each mover row gives initial x and y, final x and y, radius, speed in m/s and delay in seconds. A seeded uniform offset in ±0.3 s is added to each delay and clamped at zero. Change `delay_jitter_s` to vary this interval. A Gazebo VelocityControl system drives each upright cylinder along one segment, starting relative to goal dispatch. Commands stop after the nominal travel time. The evaluator measures actual positions. These are scripted obstacles with no pedestrian decision model. Verify trajectory timing and visibility in the traces before interpreting an encounter.

The generator validates poses, initial separation and sampled mover paths against fixed obstacles. Use the same map bounds for alternative layouts. Check mover-to-mover conflicts independently. The seed fixes scenario inputs. Middleware scheduling, renderer timing, AMCL and MPPI sampling can change execution. Record repeats in distinct output directories.

**Evaluation split.** All bundled cases and any variants inspected during tuning belong to development. Reserve a separate layout file, unseen motion scripts and seed manifest for later evaluation. Freeze parameters and reporting rules before producing those cases. A different seed on these five routes alone is insufficient to establish generalization.

## Baseline controls

The generator starts with the installed Jazzy `nav2_bringup` parameter file. Archive the resolved YAML with the run. The tested version uses eight stock critics, 2,000 samples, 56 steps at 0.05 s and a 20 Hz control loop. Rollout visualization is disabled. A 4 m local window covers the 1.29 m maximum forward horizon plus the robot envelope. The local update rate is 10 Hz with a 5 Hz LiDAR. The 0.70 m inflation radius is preserved. MPPI and smoothing limits follow the model's 0.46 m/s forward speed, 1.9 rad/s turn rate and 1 m/s² and 2 rad/s² acceleration magnitudes.

The nominal radius is 0.24 m, covering the rear chassis corners relative to the axle. The local and global grids also retain Nav2 footprint padding. The approach monitor uses the published footprint and a 1.2 s threshold. A separate 0.30 m stop circle requires two scan points. The scan timeout is 1 s. Retain the same monitor, recovery behavior and motion limits for comparisons. These settings require live verification of stopping distance and nuisance stops. They are simulation settings and provide no certified safety function.

## Records and outcomes

A trial waits for recent wheel, EKF, scan, IMU and scene samples, the map, the navigation lifecycle, the action server and connected TF. Startup must finish within 120 wall seconds. Motion and simulated elapsed time begin at NavigateToPose dispatch. The evaluator requests cancellation on a terminal condition while an accepted action is still outstanding. It then stops the scenario.

| Outcome | Rule |
| --- | --- |
| Collision | At a sampled scene pose, signed clearance is at most zero. This takes precedence over timeout and action success. |
| Timeout | The simulated deadline is reached, including a result arriving at that deadline. |
| Success | Nav2 succeeds before timeout without collision, ground-truth position error is at most 0.30 m and wrapped yaw error is at most 0.35 rad. The Nav2 checker uses 0.18 m and 0.25 rad in estimated coordinates. |
| Failure | Rejected, aborted or canceled action, or Nav2 success outside the independent goal tolerance (`goal_miss`). |
| Invalid or incomplete | Examples include readiness failure, spawn error above 5 cm, missing truth for over 0.5 s, the wall watchdog (4 × timeout + 30 s), a commanded mover remaining within 10 cm of spawn after 1 s, missing success evidence or a missing result file. Investigate these separately. |

Clearance is the distance from the robot center to the nearest wall rectangle or moving circle surface, less 0.24 m. This conservative planar envelope can report overlap before physical contact. Sampling can miss brief contacts. No physics contact count is implied. Path length sums planar displacements at increasing simulator timestamps.

- `world.sdf`, `floor.pgm`, `floor.yaml`, `nav2.yaml` and `trial.json` capture the environment, configuration, selected package versions, start, goal and resolved motion. Preserve the workspace revision and the bridge and EKF configuration with them.
- `poses.jsonl` contains arrays of relative simulation time, robot x, y and yaw followed by each mover's x and y in YAML order. The initial reference can precede dispatch slightly.
- `result.json` includes terminal status, action detail, observations, elapsed and wall time, completion time on success, minimum clearance, executed length, maximum pose sample gap, plan count and recovery timestamps inferred from increases in NavigateToPose feedback. Multiple recoveries between messages can share an observation time.
- `controller_ms` measures wall duration around MPPI's `computeVelocityCommands` with a steady clock, including throwing calls. Mean, nearest-rank p95, maximum and counts over the 50 ms loop period are included when samples arrive. This excludes costmap refresh, scheduling before invocation, smoothing and monitoring. Timing observations are delivered over ROS and can be lost at shutdown.
- The summary divides success and collision counts by all valid attempts, including failures and timeouts. It averages completion times over successes, path lengths over valid runs and controller means over runs with timing. Invalid or incomplete folders are listed separately and produce a nonzero report exit. Never silently replace failed attempts.

## Suite execution and teardown

The runner writes `suite.json` before starting the first launch and updates it atomically between trials. It preserves the schedule, launch exit codes, cleanup state and supervisor errors. A trial's `processes.jsonl` records child exits independently of the launch command's exit code. The report reads both files and checks each result against its scheduled scenario and seed. Older standalone results lack a schedule and process accounting.

Use `--scenario multiple` after the seed list to run only the multiple-mover case. This provides a short teardown check without changing its inputs. The manifest separates `group_exited` (no processes left in the launch group) from `clean` (valid measurement and no infrastructure errors). A zero `launch_code` alone does not establish a clean trial. Check `errors` for individual process failures and `measurement` for the navigation outcome.

Benchmark launches use standalone Nav2 servers so each process owns its executor and reports its own exit code. Interactive launches retain composition. The `use_composition` field in `trial.json` records this choice. Keep process layout constant across timing comparisons because scheduling and communication overhead can differ.

In benchmark mode Nav2 autostart is disabled. The evaluator waits for both lifecycle manager services, positive simulation time and the first valid scan, IMU, wheel and filtered odometry messages. It requests localization startup followed by navigation startup. Each reply has a 30 second wall limit within a 120 second readiness budget. A rejected or unanswered request invalidates the trial before goal dispatch. A startup request is never replayed against a manager in an unknown state. Interactive mode retains Nav2 autostart.

After saving a result, the evaluator allows up to five wall seconds for an outstanding goal to finish cancellation. It requests Nav2 lifecycle shutdown in navigation then localization order with the clock and bridge still available. Each manager has three seconds for discovery and fifteen for its reply. The first process exit initiates launch shutdown once. A process exiting before the evaluator is an infrastructure fault.

Each launch has its own process group and Gazebo partition. The supervisor bounds the default suite launch at 600 wall seconds, with tighter deadlines of 65 seconds after result creation and 25 seconds after the first process exit. On a hang or leftover processes it escalates within that group only, recording each signal. It continues after a failed launch once the group is gone. Operator interruption or unconfirmed cleanup stops the sweep and leaves unstarted entries visible.

| Suite exit | Meaning |
| --- | --- |
| 0 | All scheduled measurements are valid and process cleanup succeeded. Navigation failures still count in the rates. |
| 2 | Invalid or missing measurements, infrastructure errors, or an invalid invocation. A valid measurement survives a nonzero launch or child exit and remains in the rates. |
| 130 | Operator interruption during a trial. |

To inspect an interrupted suite, run `ros2 run predictive_nav_bench report.py <suite-directory>`. Use a new directory for the next sweep.
