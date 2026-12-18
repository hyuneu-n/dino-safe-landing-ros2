# Vision-Guided Safe Landing for an Urban Delivery Drone

Path planning and landing-site selection for a delivery drone, implemented as one integrated system on **ROS 2 Humble + Gazebo Classic 11**. A global A* route is corrected in flight by a depth-based local planner, and the landing point is chosen from the downward depth image (DINOv2 features are an auxiliary score term).

> **Status: completed (graduation project, Seokyeong University, Dept. of Computer Engineering, December 2026).**
> Full write-up (Korean): [Graduation report (PDF, Korean)](docs/report/%5B27%EB%85%842%EC%9B%94%5D%20%EB%8F%84%EC%8B%AC%20%EB%B0%B0%EC%86%A1%20%EB%93%9C%EB%A1%A0%EC%9D%98%20%EA%B2%BD%EB%A1%9C%20%EA%B3%84%ED%9A%8D%20%EB%B0%8F%20%EC%B0%A9%EB%A5%99%EC%A7%80%20%EC%84%A0%EC%A0%95%20%EC%8B%9C%EC%8A%A4%ED%85%9C%20%EA%B5%AC%ED%98%84_%EC%84%9C%ED%98%84%EC%9D%80.pdf)

<p align="center"><img src="docs/report/figures/fig_G8_gazebo_sequence_20261211.png" width="100%" alt="Gazebo sequence of the school-destination mission"></p>

## What it does

1. Build a 2D grid from the 135 building boxes in the world file and plan a global route with 8-connected A* at cruise altitude (z = 22 m, grid 1.0 m, inflation 1.2 m).
2. Fly the route. Each 0.25 s, the local planner builds a costmap from forward depth and evaluates **100 two-segment velocity-space rollouts** (4 speeds x 5 yaw rates x 5 yaw rates, 0.5 s per segment), then executes the first segment of the cheapest one. If the global route passes through an observed obstacle within 16 m, it creates a bypass goal and rejoins the route afterwards.
3. Hover at scan altitude (24 m) for 8 s and build landing candidates from the **downward depth image**: a 1.0 m footprint that fits on a surface within 6 m of the goal and within +/-0.12 m of the registered goal height.
4. Score candidates (goal proximity 0.40, flatness 0.20, clearance 0.25, DINOv2 cluster term 0.15), certify the best one, lock the surface, and descend at 0.6 m/s.

DINOv2 (ViT-S/14, 448 px, K-means k=5) cannot reject a candidate. Depth decides whether a candidate exists. No experiment compares runs with and without the DINOv2 term, so no benefit is claimed.

<p align="center"><img src="docs/report/figures/fig_G1_architecture_en.png" width="60%" alt="System architecture"></p>

The local planner is *inspired by* DWA (Fox, Burgard, Thrun, 1997) but does not implement its braking-distance condition, so it is not a DWA implementation.

## Results (10 recorded flights)

| Run | Goal (x, y, ground z) | Added obstacle | Result | Takeoff to end (s) | Path (m) | Final error (m) |
|---|---|---|---|---:|---:|---:|
| R1 | (310, 340, 12.0) | 1 pillar | LANDED | 174.7 | 725.3 | 0.682 |
| R2 | (310, 340, 12.0) | 1 pillar | ABORTED, `POSE_SERVICE_TIMEOUT` | - | 104.2 | - |
| R3 | (310, 340, 12.0) | none | LANDED | 171.2 | 716.8 | 0.868 |
| R4 | (310, 340, 12.0) | none | LANDED | 170.1 | 716.9 | 0.682 |
| R5 | (171.6, 68.1, 0.0) | 2 obstacles | ABORTED, `NO_FRESH_GOAL_BOUNDED_TARGET` | - | 453.9 | - |
| R6 | (172, 68, 0.0) | none | ABORTED, `NO_FRESH_GOAL_BOUNDED_TARGET` | - | 448.7 | - |
| R7 | (310, 340, 12.0) | none | LANDED | 171.3 | 717.8 | 0.992 |
| R8 | (310, 340, 12.0) | 1 pillar | ABORTED, `POSE_SERVICE_TIMEOUT` | - | 112.3 | - |
| R9 | (310, 340, 12.0) | 1 pillar | ABORTED, `NO_TRANSLATION_PROGRESS` | - | 114.1 | - |
| R10 | (310, 340, 12.0) | 1 pillar | LANDED | 170.7 | 722.5 | 0.558 |

- **School destination (310, 340):** 5 landings, final horizontal error 0.558-0.992 m.
- **Pillar added in flight (2x2x30 m, taller than cruise altitude):** 2 of 5 runs bypassed it and landed (R1, R10); 3 aborted during cruise.
- **McDonald's-area destination:** both runs reached the scan but produced no candidate. In R6 the observed surface height was 0.14 m against a registered 0.0 m with a +/-0.12 m tolerance, so every candidate was rejected.
- These runs use different conditions and small counts, so **no success rate is reported**.

<p align="center">
  <img src="docs/report/figures/fig_G8_trajectory.png" width="100%" alt="R1 trajectory around the added pillar">
</p>
<p align="center">
  <img src="docs/report/figures/fig_G10_mission_timeline.png" width="49%" alt="R7 mission timeline">
  <img src="docs/report/figures/fig_G9_landing_evidence_20261211.png" width="49%" alt="R10 landing evidence: RGB, DINOv2 PCA, depth, overlay">
</p>

Left to right: R1 route with the bypass around the pillar; R7 mission timeline (takeoff to landing, 171.3 s); R10 landing evidence (downward RGB, DINOv2 PCA, depth, selected point). The PCA image is a feature visualization, not a semantic label or a safety decision.

### Limitations

- The drone is moved by Gazebo `SetEntityState` at 30 Hz. There are no motors, thrust, wind, or sensor-noise models, so flight dynamics are **not** evaluated.
- The map is known from the world file and position comes from simulator odometry. This is not SLAM.
- Only one world was tested. All five landings are from one destination.
- Causes of the `POSE_SERVICE_TIMEOUT` aborts (R2, R8) and the R9 abort are not analyzed. The goal-height tolerance (+/-0.12 m) is a fixed setting and was not validated.

## Run it

Requirements: Ubuntu 22.04 or WSL2 (WSLg), ROS 2 Humble, Gazebo Classic 11, Python 3.10, a `~/venv_ros` environment with PyTorch and DINOv2.

```bash
# Environment only (no perception, no flight)
bash run_city_demo.sh 0 world

# School destination mission with the web dashboard
CITY_DESTINATION=campus_delivery WAIT_FOR_DESTINATION=1 ENABLE_INTRUDER_DEMO=0 SAVE_FRAMES=0 \
  bash run_city_demo.sh 0 norviz

# second terminal, same ROS_DOMAIN_ID
bash dashboard/run_dashboard.sh --host 127.0.0.1 --port 8080
```

Open `http://localhost:8080`, pick the school card, and start the mission. During cruise, the dashboard can add a 2x2x30 m pillar on the current route. `CITY_DESTINATION=mcdonalds_delivery` selects the ground-level destination. Stop with `Ctrl+C` and check no `gzserver` or `mission_controller` process is left.

```bash
# unit tests (72 passed on 2026-12-18)
python3 -m pytest -q eval/test_dashboard_telemetry.py eval/test_dashboard_obstacles.py \
  eval/test_geometric_planning.py eval/test_motion_feedback.py \
  eval/test_async_planner_guards.py eval/test_mission_policy_guards.py
```

<p align="center"><img src="docs/report/figures/fig_G7_dashboard_cruise_20261211.png" width="100%" alt="Dashboard during cruise"></p>

## Repository guide

| Path | Purpose |
|---|---|
| [mission_controller.py](mission_controller.py) | Mission state machine, local planning loop, bypass, pose commands |
| [geometric_global_planner.py](geometric_global_planner.py) | 8-connected A* on the world-file map |
| [geometric_rollout_planner.py](geometric_rollout_planner.py) | Two-segment velocity-space rollouts and cost |
| [local_path_planner.py](local_path_planner.py) | Forward-depth costmap and candidate cost terms |
| [local_bypass.py](local_bypass.py) | Bypass goals around observed obstacles |
| [landing_detector.py](landing_detector.py) | Depth-surface landing candidates, scoring, certify and lock |
| [dino_seg.py](dino_seg.py) | DINOv2 features, PCA, K-means |
| [dashboard/](dashboard/) | Web dashboard and ROS bridge ([details](dashboard/README.md)) |
| [worlds/](worlds/) | Procedural city world generator |
| [eval/](eval/) | Tests and evaluation scripts |
| [docs/report/](docs/report/) | Graduation report and its figures |

## Documentation

| Document | Content |
|---|---|
| [Graduation report (PDF, Korean)](docs/report/%5B27%EB%85%842%EC%9B%94%5D%20%EB%8F%84%EC%8B%AC%20%EB%B0%B0%EC%86%A1%20%EB%93%9C%EB%A1%A0%EC%9D%98%20%EA%B2%BD%EB%A1%9C%20%EA%B3%84%ED%9A%8D%20%EB%B0%8F%20%EC%B0%A9%EB%A5%99%EC%A7%80%20%EC%84%A0%EC%A0%95%20%EC%8B%9C%EC%8A%A4%ED%85%9C%20%EA%B5%AC%ED%98%84_%EC%84%9C%ED%98%84%EC%9D%80.pdf) | Final report (Korean): method, 10 flights, failures, limits |
| [docs/FINAL_HANDOFF_20261103.md](docs/FINAL_HANDOFF_20261103.md) | Professor feedback and how it was addressed |
| [docs/TECHNICAL_ARCHITECTURE_AND_ALGORITHMS.md](docs/TECHNICAL_ARCHITECTURE_AND_ALGORITHMS.md) | Algorithm notes |
| [docs/CITY_ENVIRONMENT.md](docs/CITY_ENVIRONMENT.md) | Simulation city |
| [docs/HANDOFF.md](docs/HANDOFF.md), [docs/PROJECT_STATUS.md](docs/PROJECT_STATUS.md) | Earlier (September 2026) status; superseded by the report |

## The city

Procedurally generated Gazebo world (downtown, logistics depot, industrial district, river, elevated roads, hillside housing, and a campus inspired by Seokyeong University; the campus is an original layout, not a survey).

<p align="center">
  <img src="docs/images/metropolis/downtown.png" width="49%" alt="Downtown">
  <img src="docs/images/metropolis/campus.png" width="49%" alt="Campus">
</p>
