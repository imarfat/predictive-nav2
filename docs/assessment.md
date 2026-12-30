# Predictive navigation in Nav2 Jazzy

## Engineering question

At an intersection a pedestrian can leave a cell before the robot reaches it, or enter a currently free cell just as the robot arrives. A single occupancy snapshot cannot distinguish these cases. Painting all possible future positions into one grid can also close a viable passage for the entire horizon. Replanning and scan-based braking may already suffice in many encounters. Test whether retaining arrival time improves clearance and completion together at a fixed compute budget.

## Interfaces and existing work

| Approach | What exists | Consequence for this project |
| --- | --- | --- |
| [Jazzy MPPI](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/controller_plugins/mppi_controller/configuring_mppic/) | Samples future robot motion. [CostCritic](https://api.nav2.org/nav2-jazzy/html/cost__critic_8cpp_source.html) queries the costmap. [ObstaclesCritic](https://api.nav2.org/nav2-jazzy/html/obstacles__critic_8cpp_source.html) uses inflation and collision costs. | Both can respond to newly observed obstacles as maps update. Neither source shows a timestamped track forecast matched to each sampled pose. Keep the existing collision costs. |
| [Jazzy Collision Monitor](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/collision_monitor/configuring_collision_monitor_node/) | Can stop within a zone or project robot motion toward sensor points and reduce speed. | Keep it downstream across all comparisons. It does not choose among MPPI rollouts using predicted agent velocities. |
| [Predictive dynamic obstacle navigation](https://github.com/Sachin6120/predictive-dynamic-obstacle-navigation) | Describes a C++ LiDAR tracker, Kalman prediction, uncertainty costs and a Nav2 costmap layer used with stock MPPI. | Substantial overlap through prediction. Evaluate reuse and compare against a single projected grid with the same tracks. A grid value alone does not expose a distinct occupancy for each arrival time. |
| [SE-MPPI](https://github.com/kjungmo/se-mppi-nav2) | Describes a Jazzy controller, escape critic and a command filter using tracked obstacles and control barrier functions. | Direct overlap in tracked-obstacle integration. Filtering a selected command and ranking timed rollouts address different decisions. Its published configuration should not be assumed equivalent to this safety chain. |
| [Trevisan et al., DRA-MPPI (2025)](https://arxiv.org/abs/2506.21205) | Estimates joint collision risk by Monte Carlo sampling of uncertain future obstacle trajectories. | Probabilistic collision scoring in MPPI has precedent. Its real-time claims do not establish latency under Jazzy with this CPU, scene and sample budget. |
| [Serfling et al. (2026)](https://arxiv.org/abs/2605.28330) | Investigates risk calibration with state and dynamic-object prediction uncertainty in chance-constrained MPPI. | Assess covariance calibration and freezing as well as mean prediction error. A risk score by itself provides no safety guarantee. |

The repositories are implementation references. Their reported results have not been independently reproduced here. This review supports a practical integration question and makes no priority claim.

## Integration boundary

In the installed Nav2 1.3.14 stack, [nav2_core::Controller](https://api.nav2.org/nav2-jazzy/html/classnav2__core_1_1Controller.html) is the controller server interface. The benchmark times this boundary. A future scoring plugin can use [CriticFunction](https://api.nav2.org/nav2-jazzy/html/classmppi_1_1critics_1_1CriticFunction.html) inside MPPI. Its [CriticData](https://api.nav2.org/nav2-jazzy/html/structmppi_1_1CriticData.html) exposes trajectories, model_dt and per-rollout costs. The [Jazzy loader](https://api.nav2.org/nav2-jazzy/html/critic__manager_8cpp_source.html) prefixes configured names with `mppi::critics::` and uses the `nav2_mppi_controller` plugin category. Check this contract again for other distributions.

For the supplied settings, 2,000 rollouts × 56 steps give 112,000 candidate poses per update before accounting for obstacle count. A future implementation needs a time origin, frame convention, bounded snapshot age, and an explicit fallback for stale or missing tracks. Validate the first sample time and sensing delay before scoring. Preserve the stock controller, costmap and independent monitor as fallbacks. Keep simulation and evaluation dependencies outside any distributable perception or critic package.

## Recommended next experiment

1. Reproduce the baseline on the target machine. Inspect trajectories, scan clearance, odometry, localization, monitor interventions and missed deadlines. Verify that crossings actually challenge the robot, including line of sight in the occluded case.
2. Record timestamped scans, filtered odometry and TF. Assess existing ROS 2 LiDAR trackers for licensing, Jazzy compatibility, latency and track output before selecting a detector or estimator. Compare ego-motion compensation, false motion on static walls, identity changes, velocity error and time to reacquire after occlusion. Keep truth exclusively in an offline evaluator.
3. Later, compare stock MPPI, an uncertainty-aware predictive layer and time-indexed scoring using paired cases, the same safety settings and matching compute budgets. Include missed detections, stale tracks and stopped obstacles. Report failures, recovery counts, completion time, clearance and compute distributions together. Freeze parameters before generating separate unseen layouts and motion patterns.
