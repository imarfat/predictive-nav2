# Stage 1 standard Nav2 MPPI baseline

**Gazebo verification complete.** The frozen standard MPPI baseline succeeded in 6 of 10 development trials. Four trials ended in moving-obstacle envelope overlap. All ten had valid measurements and clean shutdowns. The held-out scenarios remain reserved.

## Gazebo workstation results

The [run summary and encounters](results/stage1-gazebo.json) come from one sweep, `runs/stage1-gazebo-20261230T235502Z`. Every trial matched the frozen Nav2 parameter hash and package versions. The runner and standalone report summarized the same ten attempts. Earlier sandbox launches failed before navigation because Gazebo and DDS could not access network interfaces. They supplied no navigation measurements.

| Scenario | Seed 42 outcome, time, min gap | Seed 43 outcome, time, min gap |
| --- | --- | --- |
| Static | Success, 42.408 s, 0.517 m | Success, 41.856 s, 0.518 m |
| Crossing | Success, 29.403 s, 0.269 m | Success, 30.858 s, 0.279 m |
| Head-on | Collision, 10.782 s, −0.001 m | Collision, 10.419 s, −0.002 m |
| Multiple | Collision, 2.790 s, −0.006 m | Collision, 2.736 s, −0.012 m |
| Occluded | Success, 28.923 s, 0.191 m | Success, 27.711 s, 0.301 m |

Mean successful completion time was 33.5265 s. Mean path length across all attempts was 7.310 m, including early terminations. There were no recoveries or timeouts. Mean per-trial MPPI latency was 5.066 ms. None of the 4,539 measured calls exceeded 50 ms.

In all four failures the evaluator received Stop and a zero velocity command at the same simulated timestamp. The time from receipt to closest sampled separation was 228 and 291 ms head-on, and only 36 and 108 ms for the first mover in the multiple scenario, in seed order. The last wheel-speed samples were 0.050, 0.085, 0.318 and 0.298 m/s respectively. No sample below 0.01 m/s was recorded during those stops before termination. The head-on traces show braking. Both multiple encounters left less than one scan period after Stop. In occluded-42, wheel speed fell below 0.01 m/s 309 ms after Stop and the robot completed the route.

These observations support limited braking time as a contributor. They do not measure actuator receipt latency or prove that prediction would have prevented the collisions. The in-process fixture below produced different encounter timing and an additional occluded collision. Use the Gazebo sweep for full-stack comparisons.

## Configuration and split

The [lock](../src/predictive_nav_bench/config/stage1.lock.json) records ROS package versions, hashes for both layouts, bridge and EKF, and hashes of the resolved development Nav2 YAML files. Static and dynamic starts give different AMCL initial poses. The benchmark and test suite reject drift. The launch still builds on the installed Jazzy parameters, so run these checks on each workstation before comparison.

Use [development.yaml](../src/predictive_nav_bench/config/development.yaml) with seeds 42 and 43 for tuning, incident analysis and reproduction. The [held-out layout](../src/predictive_nav_bench/config/held_out.yaml) changes shelving, endpoints, directions and timing. Seeds 173 and 289 are reserved for later paired final evaluation. Only geometry and integrity checks have touched those inputs. No evaluation scores were used for selection.

| Development configuration | Successes / 10 | Collisions / 10 | Static time (s) |
| --- | ---: | ---: | ---: |
| Original 0.46 m/s, 0.30 m stop circle | 2 | 8 | 36.40 |
| 0.48 m stop circle alone | 3 | 7 | 36.40 |
| Larger circle and CostCritic weight 5.0 | 3 | 7 | 36.40 |
| Frozen 0.40 m/s, larger circle, stock weight 3.81 | 5 | 5 | 39.80 |

These are in-process development sweeps. The larger stop zone addresses a measured braking shortfall. More cost weight gave no net gain. The 0.40 m/s MPPI cap reduces travel between scans from 9.2 to 8.0 cm and ideal braking distance from 10.58 to 8.00 cm. Both crossings succeeded but multiple-42 regressed from success with the larger circle alone. Arrival timing matters. The speed change costs 3.4 s on the static route. This small sample does not establish a general optimum.

Keep the same limits and monitor for future comparisons. MPPI uses DiffDrive, 20 Hz, 2,000 rollouts, 56 × 50 ms, one iteration and all eight stock critics. The 4 m local window, 0.70 m inflation, 0.24 m envelope, 5 Hz LiDAR, approach threshold of 1.2 s with six returns, two-return stop, 1 s source timeout, drive and smoother limits, goal tolerances and recovery tree are unchanged. No predicted obstacle input is used.

## Braking and monitor response

The [fixture](../src/predictive_nav_bench/test/stage1.hpp) drives the installed Jazzy 1.3.14 velocity smoother and Collision Monitor, using the costmap footprint, synthetic scans and actual output and state subscriptions. It steps the smoother once per modeled 50 ms. With forward demand held at the drive limit of 0.46 m/s, nine clear returns passed 0.46, returns at 0.60 m reduced output to 0.2683 and 0.27 m triggered Stop at zero. Clearing the scan restored 0.46. A 1.1 s old scan produced zero with invalid source and a fresh scan restored motion.

For the sparse test, two returns first appear 0.36 m from the base. This leaves 0.12 m outside the envelope. Scan updates are 200 ms apart with ego-motion correction between scans. With the old circle, zero first appeared at 0.15 s. Modeled travel to rest was 0.1748 m, an overlap of 0.0548 m. The larger circle sent zero on the first tick. Modeled travel was 0.1058 m, leaving 0.0142 m. The first sampled rest tick was 0.50 s.

At 1 m/s² deceleration the design allowance for a stationary target is 0.24 + 0.46²/2 + 0.46 × (0.20 + 0.05) = 0.4608 m. Rounding up to 0.48 m adds 19 mm. Scan loss, noise, latency, moving targets and different drive dynamics can consume that margin. A larger all-around circle can also impede retreat or cause nuisance stops in narrow gaps. Neither static run triggered it. These tests give no physical safety guarantee.

## Archived Gazebo incidents before tuning

The standalone workstation sweep `runs/baseline-1798659560` had five successes and four collisions in nine valid measurements. Head-on 42 failed readiness and teardown. The older composed sweep `runs/dev-20261230T191759Z` had three successes and seven collisions, with teardown errors in all ten. Do not pool these sweeps or substitute the later standalone head-on 42 check. The standalone successes in crossing 42, crossing 43 and occluded 43 cleared by only 9.7, 8.5 and 19.1 mm.

| Standalone collision | Closest time (s) | Robot speed (m/s) | Time inside old zone (ms) | Stop log after trial log (ms) |
| --- | ---: | ---: | ---: | ---: |
| Head-on 43 | 10.146 | 0.312 | 90 | 57 |
| Multiple 42 | 2.808 | 0.398 | 72 | 59 |
| Multiple 43 | 2.703 | 0.341 | 54 | 91 |
| Occluded 42 | 9.507 | 0.460 | 54 | 35 |

Speeds are displacement over the preceding 198 ms. Zone lead measures first sampled surface distance ≤0.30 m to closest sample. Every lead was less than a scan period. Matched monitor and trial wall logs show the stop message after the outcome in these four incidents. The separate `runs/startup-1798673854` head-on 42 check logged Stop 84 ms before the outcome and still collided. Log order cannot establish drive receipt.

**Measured braking in the earlier Gazebo run.** In crossing-42, two 90 ms pose windows starting at 10.404 and 10.710 simulated seconds give 0.424 and 0.119 m/s, or about 1.00 m/s² deceleration. Between 10.404 and 10.908 s the robot displaced 0.111 m and the next window measured under 0.001 m/s. Relative to the dispatch log, Approach appeared at 10.412 wall seconds, Stop at 10.812 and release at 11.412. This is consistent with the modeled deceleration. The distinct clocks and missing command samples preclude assigning the whole slowdown to the monitor.

The laser-to-center segment cleared the rack at 8.013 s in occluded 42, 1.494 s before overlap. The head-on and first multiple movers had line of sight from spawn. This geometric test ignores partial visibility, scan phase and actual detections. No historic scan stream was available to establish which returns reached the costmap. Both multiple incidents involved mover 0. Freezing the robot 198 ms earlier in multiple-42 still gives an 18 mm overlap at the measured endpoint.

## In-process development benchmark

The [machine-readable results](results/stage1.json) contain the schedule, command probe, per-run metrics, configuration hashes and final stop diagnostics. A second fresh run reproduced all outcomes and minimum clearances.

| Case | Seed 42 outcome, time, min gap | Seed 43 outcome, time, min gap |
| --- | --- | --- |
| Static | Success, 39.80 s, 0.477 m | Success, 39.80 s, 0.477 m |
| Crossing | Success, 27.10 s, 0.130 m | Success, 27.05 s, 0.208 m |
| Head-on | Collision, 11.10 s, −0.020 m | Collision, 10.30 s, −0.008 m |
| Multiple | Collision, 3.00 s, −0.027 m | Collision, 2.90 s, −0.022 m |
| Occluded | Collision, 9.60 s, −0.025 m | Success, 26.35 s, 0.091 m |

There were no timeouts. Mean completion time over successes was 32.02 s. Mean path length over all trials was 6.72 m, including early stops. The mean of per-run controller means was 3.466 ms, the worst per-run p95 was 4.677 ms and the maximum was 12.915 ms. Zero of 3,940 calls exceeded 50 ms. This times MPPI only. Recovery counts are unavailable because the fixture has no behavior tree.

The final uninterrupted Stop began 0.20–0.50 s before each overlap. Both head-on cases and multiple-42 reached effectively zero speed by overlap. Multiple-43 still moved at 0.10 m/s and occluded-42 at 0.20 m/s. Holding each mover fixed at the start of Stop gives positive endpoint gaps of 0.079–0.249 m on the recorded robot path. Holding the robot fixed there still gives overlap in head-on 42 and both multiple runs. These are endpoint comparisons, not alternate closed-loop trajectories.

**Interpretation.** The original configuration left insufficient braking room for sparse returns. Occlusion and limited scan cadence can delay response. In several episodes stopping still left the robot in the mover's path, including a head-on encounter where MPPI was already reversing when Stop engaged. Standard MPPI samples future robot motion against current occupancy. Earlier yielding or lateral avoidance could help. The tests isolate a contribution from continued mover motion but cannot assign the residual failures solely to missing prediction. No predictive controller was tested.

### Scope of the in-process measurement

The fixture uses the installed NavFn, inflation layer, MPPI, SimpleGoalChecker, smoother and monitor. It generates 360 nearest-surface rays at 5 Hz from the offset laser and refreshes the static grid plus visible endpoints within 2.5 m. NavFn replans once a second. Only scan-derived obstacles enter the plugins. The evaluator integrates rate-limited planar motion, updates scripted movers and checks clearance every 50 ms. A collision means sampled envelope overlap, not confirmed contact.

It uses ideal localization, a shared snapshot grid, synthetic transforms and synchronous scheduling. It omits rendering, scan noise, rolling voxel persistence, AMCL, wheel slip, bridge delay, action servers and recovery logic. The 90 s timeout and goal tolerances are preserved. Different encounter timing can change outcomes dramatically. The measurements cannot be substituted for an end-to-end Gazebo comparison or a held-out score.

## Local verification

Start in a fresh Bash shell on the Jazzy workstation with an unused ROS domain. The build needs testing enabled, as it is by default. The lock checks versions and resolved settings. The 36 individual tests plus five suite entries produced 41 passes under colcon.

```bash
cd ~/predictive-nav2
source /opt/ros/jazzy/setup.bash
MAKEFLAGS=-j2 colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=86
export ROS_LOG_DIR="$PWD/log/ros"
colcon test --return-code-on-test-failure
colcon test-result --verbose

run="runs/stage1-$(date -u +%Y%m%dT%H%M%SZ)"
python3 src/predictive_nav_bench/test/stage1.py "$run"
cat "$run/summary.json"
build/predictive_nav_bench/check_nav "$run/static-42" --brake \
  --ros-args --params-file "$run/static-42/nav2.yaml"
```

The runner writes a fresh schedule and separate per-case logs. A missing aggregate means the sweep did not finish. To inspect the pre-tuning data on the original workstation, use the commands below. The archived reports exit 2 for the documented infrastructure faults. These ignored run directories are local and do not ship with the repository.

```bash
ros2 run predictive_nav_bench report.py runs/baseline-1798659560
ros2 run predictive_nav_bench report.py runs/dev-20261230T191759Z
ros2 run predictive_nav_bench encounters.py runs/baseline-1798659560
ros2 run predictive_nav_bench encounters.py runs/startup-1798673854
grep -hE 'Trial collision|Robot to stop' \
  log/ros/trial_{36129,36519,37817,38227,50211}_*.log \
  log/ros/collision_monitor_{36120,36515,37814,38224,50206}_*.log | sort
grep -hE 'Dispatched|Robot to' log/ros/{trial_35121,collision_monitor_35114}_*.log
python3 - <<'PYTHON'
import json, math
with open('runs/baseline-1798659560/crossing-42/poses.jsonl') as f:
    rows = [json.loads(line) for line in f]
def xy(t):
    return min(rows, key=lambda r: abs(r[0] - t))[1:3]
for t in (10.404, 10.710, 10.908):
    print(t, math.dist(xy(t), xy(t + .09)) / .09)
print(math.dist(xy(10.404), xy(10.908)))
PYTHON
```

To repeat the full-stack test, use a host with Gazebo Transport, local DDS and EGL. The existing suite supervisor isolates launches, retains failures and runs only development cases by default.

```bash
gzrun="runs/stage1-gazebo-$(date -u +%Y%m%dT%H%M%SZ)"
ros2 run predictive_nav_bench run_suite.sh "$gzrun" 42 43
ros2 run predictive_nav_bench report.py "$gzrun"
ros2 run predictive_nav_bench encounters.py "$gzrun"
sha256sum "$gzrun"/*/nav2.yaml
```

Require ten valid measurements, no infrastructure errors and matching hashes. Retain all navigation failures. Inspect [safety.jsonl events](experiments.md#records-and-outcomes) against poses and wheel odometry. The encounter report aligns the last named stop received by closest approach with the first observed zero command and first wheel sample below 0.01 m/s in that state. Missing evidence remains null. A zero command can precede the state callback, and recording can end before rest. Check for scan gaps and nuisance stops. Do not equate topic receipt with actuator latency.
