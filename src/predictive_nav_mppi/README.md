# PredictiveRiskCritic

A ROS 2 Jazzy plugin for Nav2 MPPI. It scores candidate robot positions against obstacle forecasts in a common frame and clock. The plugin needs no simulator, planner changes or custom controller server.

## Integration

[Build the packages and start the sensor pipeline](../../README.md#quick-start). Under your MPPI controller, append `PredictiveRiskCritic` to the existing `critics` list. Keep the existing critics and safety configuration. The following example uses the Jazzy defaults for the other critic names.

```yaml
controller_server:
  ros__parameters:
    FollowPath:
      critics: [ConstraintCritic, CostCritic, GoalCritic, GoalAngleCritic,
                PathAlignCritic, PathFollowCritic, PathAngleCritic,
                PreferForwardCritic, PredictiveRiskCritic]
      PredictiveRiskCritic:
        enabled: true
        topic: predicted_obstacles
        mode: gaussian
        cost_weight: 60.0
        clearance_margin: 0.25
        clearance_guard: true
        yield_in_corridors: false
        time_aware_passing: false
        decay_time: 1.5
        max_delay: 0.15
        max_observation_age: 0.70
        diagnostics: false
```

Merge these keys into your existing controller parameters. Restart Nav2 from the sourced workspace. All nodes must use the same clock. Use a continuous fixed tracking frame, preferably the local costmap frame. The plugin looks up one planar transform at the forecast origin when frames differ and rotates both centers and covariance.

| Parameter | Meaning |
| --- | --- |
| `enabled` | Set to false to leave MPPI costs unchanged. |
| `topic` | Relative or absolute [ObstaclePredictionArray](../predictive_nav_msgs/msg/ObstaclePredictionArray.msg) topic. Use a reliable publisher. |
| `mode` | `gaussian` scores matching times. `grid` projects future footprints onto one costmap. |
| `cost_weight` | Nonnegative multiplier for the combined cost. Zero disables scoring. |
| `clearance_margin` | Extra separation in metres beyond the sum of the radii in Gaussian mode. A soft target, never a guaranteed minimum. |
| `clearance_guard` | Optional Gaussian mode. Uses the inflation layer to discourage entering tight spaces and assist stalled trajectories even without predictions. Default false. |
| `yield_in_corridors` | Opt into early retreat for a single oncoming track. Requires Gaussian mode, `clearance_guard`, negative `vx_min` and an enabled inflation layer. Default false. |
| `time_aware_passing` | Compare passing and retreat durations with obstacle arrival. Requires `yield_in_corridors` and differential-drive motion with in-place turns. Default false. |
| `robot_radius` | Optional circular envelope in metres. Defaults to the costmap robot radius or the polygon's circumscribed radius at configuration. |
| `decay_time` | Exponential time constant in seconds. Larger values emphasize later encounters. |
| `max_delay` | Maximum age of the forecast header in seconds. |
| `max_observation_age` | Maximum time since an actual obstacle detection in seconds, including coasting. |
| `diagnostics` | Publish timing and RViz markers. Leave off for normal operation. |

While following a goal, inspect `predictive_risk/stats` (Float64MultiArray) for scoring milliseconds, number of aligned obstacle samples and ROS time in seconds. Add an RViz **Marker** display on `predictive_risk/markers`. Each dot is a forecast center used for scoring. Redder dots have a higher peak weight, independent of the selected robot path. The predictor's `prediction_markers` display shows physical footprints and uncertainty.

## Scoring

For trajectory column $k$ starting at zero, sample the forecast at $t_{now}+(k+1)\Delta t$ using MPPI's model interval. Linearly interpolate centers and covariance between absolute timestamps. Drop uncovered times. A 50 ms late forecast with 56 matching steps contributes 55 samples. Collision costs use only covered forecast timestamps.

Let $R$ be the sum of robot and obstacle radii. The smooth penalty $\exp(-\|d\|^2/R^2)$ integrates to $\pi R^2$, the area of the collision disc. Its expected value under a Gaussian obstacle center with covariance $\Sigma$ has a closed form. With $h=R^2/2$, $A=\Sigma+hI$ and $d$ the robot position minus the forecast mean,

$$
q(d)=\frac{h}{\sqrt{\det A}}\exp\left(-\tfrac12 d^T A^{-1}d\right).
$$

Sum over obstacles and take the weighted mean over the full horizon using $\exp(-t/\tau)$ with future offset $t$ and decay time $\tau$. This is a soft proximity cost. It does not estimate the probability of at least one collision along a path. Uncertainty spreads the penalty and lowers its peak. Covariance is neither clipped nor turned into a physical footprint.

The critic scales proximity, passing and clearance costs by `cost_weight`.

- **Closest encounter.** For buffered separation $D=R+\mathrm{margin}$, add half the square of the largest positive $1-\|d\|^2/D^2$ across all aligned samples. This preserves the influence of a brief near miss.
- **Passing direction.** Project the encounter using the forecast chord, local plan direction and `vx_max`. Penalize a shortfall in signed separation on the robot's current side of the obstacle path. An oncoming tie favors the right. Receding tracks and motion shorter than 10 cm have no directional term.
- **Crossings.** When a crossing obstacle ahead could turn onto the route within the horizon, favor lateral displacement behind it by the projected encounter. This steering preference also applies to some obstacles that continue straight. It can add travel time and reduce clearance from other obstacles.
- **Openings.** For an oncoming pass with insufficient lateral space, check the inflated map ahead for a clear approach to a wider section. Reward progress only up to the opening. This check cannot prove the robot can reach it in time.
- **Mapped clearance.** During a pass, penalize the peak inflation cost every other sample above the cost at the robot radius plus the margin and one raster cell. With `clearance_guard`, also check about one robot radius of travel outside passes. If translation stays below one cell for a full horizon away from the goal and no forecasts are usable, favor clear endpoints near the local path. Movement, a valid forecast or a clock reset clears this bias.

These are soft costs on MPPI's own trajectories. They cannot release a Collision Monitor stop, execute a recovery or change the velocity limits. The map terms require an enabled inflation layer.

The controller reads one immutable snapshot. It prepares quadratic coefficients once per aligned obstacle sample and reuses the buffer. The candidate loop performs no TF lookups or allocations. Missing TF, stale messages, empty arrays and invalid tracks contribute no forecast cost. With the guard off, missing forecasts leave MPPI unchanged. A new snapshot replaces the previous one, including during coasting.

The comparison mode builds a private 4 m square rolling costmap at 5 cm resolution. Each cell stores the maximum time-discounted deterministic footprint penalty over forecast means. MPPI samples it bilinearly and averages over trajectory steps. This preserves the standard Nav2 maps and safety layers. The comparison changes both time representation and uncertainty treatment.

## Corridor yielding

Enable `yield_in_corridors` only with reliable rear and side sensing and a local map covering the intended retreat. Unknown and out-of-map cells fail the clearance check. A map that marks unseen space as free can overestimate room.

For one nearly head-on track, the critic estimates closing time from the forecast chord and forward speed limit, up to three planning horizons. This estimate guides the decision only. If neither side offers passing room and no nearby opening is visible ahead, it checks a route back along the local plan direction and sideways into a wider area. The estimated retreat time at the reverse speed limit plus one horizon for manoeuvring must fit before the obstacle reaches that area.

With `time_aware_passing` enabled, the critic instead estimates braking, rotation and travel from the measured twist and heading. It uses MPPI's `vx_max`, `vx_min`, `ax_max`, `ax_min`, `wz_max` and `az_max` with triangular or speed-limited velocity profiles. Set these limits explicitly to match the robot. The estimate assumes a stop before turning and constant obstacle velocity along the forecast chord.

The critic checks both sides of the route for a clear waiting point. The robot must have time to reach it at least one control step before the obstacle enters the buffered approach distance. When the nominal encounter draws near, the fastest qualifying point becomes a fixed target. If none qualifies, a retreat must allow time to reverse, pivot and clear the obstacle path. Additional parking depth can be covered later. If neither manoeuvre qualifies, the usual MPPI passing costs remain in effect. These estimates guide trajectory selection and cannot certify a collision-free path.

MPPI scores distance to the turn point or waiting area at four evenly spaced times. This replaces the directional passing preference while yielding. The predictive risk, map penalties, original critics and Collision Monitor remain active. Losing the track releases retreat guidance. After reaching the waiting area, a stalled robot without usable predictions may favor a clear point back toward the aisle for up to 30 seconds from the decision.

The speed estimate assumes continued motion and can trigger unnecessary detours. The map check cannot guarantee a feasible turn or successful re-entry. Validate reversing and progress-checker behavior on the target robot.

## Verification

After the [workspace build](../../README.md#gazebo-demo), run the plugin tests from the sourced repository root.

```bash
colcon test --packages-select predictive_nav_mppi --return-code-on-test-failure
colcon test-result --test-result-base build/predictive_nav_mppi --verbose
```

The [Gazebo comparison](../../tools/mppi/evaluate.py) runs the same 50 scenarios with standard MPPI, a projected obstacle grid and the time-aligned critic. It requires the recorded package versions, EGL and ROS networking. Use a new directory for each build. Repeat the run command to resume.

```bash
out="runs/comparison-$(date +%s)"
python3 tools/mppi/evaluate.py "$out" --check
python3 tools/mppi/evaluate.py "$out"
```

## Limitations

A 5 Hz scanner and confirmation delay leave an initial blind interval. Abrupt turns and long occlusions can invalidate forecasts. A symmetric encounter can lead to backing up or waiting in the obstacle's path. The critic cannot guarantee a feasible escape or prevent a moving obstacle from hitting a stopped robot. Validate clearances, stopping and controller timing on the target system before deployment.
