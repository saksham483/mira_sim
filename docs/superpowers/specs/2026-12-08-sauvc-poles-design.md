# SAUVC Poles Simulation & `Dreadnought-Robotics/mira` Integration Design

**Date:** 2026-12-08  
**Repos:**
- Simulator: `/home/saksham/mira_sim` (`https://github.com/saksham483/mira_sim`, branches: `master`, `sauvc-poles`)
- Controller: `/home/saksham/mira_dnt` (clean clone of `https://github.com/Dreadnought-Robotics/mira`, branches: `master`, `sauvc-poles-sim`)
- Untouched existing fork: `/home/saksham/mira` (`saksham483/mira`, `docker-tryout` — **do not modify**)

---

## 1. Intent & Why

Set up `saksham483/mira_sim` on `master`, create a dedicated `sauvc-poles` branch for the SAUVC poles task, and set up a clean, isolated clone of `Dreadnought-Robotics/mira` to develop and test basic visual-servoing controls that hit/bump the colored poles in **any user-specified order**.

Execution follows an explicit four-stage progression:
1. **Stage 1 — Simulator & clean `mira` workspace setup** (`mira_sim` `master` + `sauvc-poles` branch, plus `/home/saksham/mira_dnt` wired over FastDDS UDPv4 + MAVLink SITL).
2. **Stage 2 — Simulator YOLO pole detector** (capture/label frames of the Gazebo poles, train a lightweight `yolo11n` model, export ONNX, and wire into `vision_boundingbox` publishing `/vision/detections`).
3. **Stage 3 — Simple visual-servoing script** (standalone ROS 2 script that takes any target pole sequence, visually servos to hit each pole in order, and verifies the actions in simulation).
4. **Stage 4 — Behavior Tree replication** (only *after* Stage 3's script actions are confirmed in sim, design and implement a new BehaviorTree.CPP tree and updated `mira2_actions` nodes/controller replicating the script — replacing the obsolete `sauvc_mission.xml`).

---

## 2. Goals, Non-Goals, and Anti-Goals

### Goals
1. **Stage 1 (`mira_sim` + `mira_dnt`):**
   - `mira_sim` `master` verified runnable (`ardupilot-sitl` + `mira_sim` Gazebo containers).
   - `mira_sim` `sauvc-poles` branch provides `worlds/sauvc_poles.world` with `bluerov2_heavy` and three floor-anchored, clearly visible colored poles (`sauvc_pole_red`, `sauvc_pole_yellow`, `sauvc_pole_blue`) plus `Makefile` targets (`simulator-sauvc-poles-gz`, `bringup-sauvc-poles`) and `ros_gz_bridge`.
   - Clean clone of `https://github.com/Dreadnought-Robotics/mira.git` at `/home/saksham/mira_dnt` (`master` clean, work on `sauvc-poles-sim`), isolated Docker container (`mira_dnt_sauvc`, `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`), and `alt_master.py` telemetry depth-in-meters fix so `mira` sees true water depth from SITL.
2. **Stage 2 (YOLO on simulator poles):**
   - Collect/annotate images of `sauvc_pole_{red,yellow,blue}` directly from Gazebo `/front_camera/left/image_raw` across varying angles/distances/lighting.
   - Train a lightweight `yolo11n` model (`red_pole`, `yellow_pole`, `blue_pole`), export ONNX (`poles.onnx`), and configure `vision_boundingbox` (`class_names.txt`, `launch` args for `ros2:///front_camera/left/image_raw`) to publish normalized `vision_msgs/Detection2DArray` on `/vision/detections`.
3. **Stage 3 (Simple visual-servoing script):**
   - A standalone ROS 2 Python node/script (`pole_hit_controller`) parameterized by target order (e.g., `["red_pole", "yellow_pole", "blue_pole"]` or any arbitrary permutation/subset).
   - Maintains target depth (`ALT_HOLD` / depth hold), searches via yaw sweep, visually servos (`yaw` + `lateral` centering on `bbox.center.position.x`, `forward` surge scaled/bounded toward target), completes the bump/hit when arrival criteria (`bbox.size_y` / width threshold + short forward push) trigger, backs off and turns clear of the struck pole, and advances through the target list.
4. **Stage 4 (Behavior Tree after script confirmation):**
   - Once Stage 3 actions are confirmed in `mira_sim`, replace the obsolete `sauvc_mission.xml` flow on `sauvc-poles-sim` with a clean BehaviorTree.CPP tree and updated `mira2_actions` nodes/controller replicating the confirmed script actions and target-order configuration.

### Non-Goals
- Modifying `/home/saksham/mira` (`saksham483/mira` `docker-tryout` branch) or interfering with its containers, volumes, or build artifacts.
- Editing upstream submodules (`src/sauvc_sim`, `src/bluerov2_gz`, `src/ardupilot_gazebo`).
- Reusing or preserving the obsolete `sauvc_mission.xml` / gate-flare BT logic.
- Pushing branches to GitHub remotes unless explicitly requested.

### Anti-Goals
- Breaking `mira_sim` `master` (`bringup-sauvc`, `bringup-tacc`, `bringup-gz` must remain clean).
- Using `sauvc_sim`'s `0.01 m`-radius `static=0` `red/yellow/blue_flare` models (too thin for 640×480 detection and unanchored/tipping).
- Building the Behavior Tree before Stage 3's visual-servoing script actions are tested and confirmed.
- Relying on area-only (`size_x * size_y`) arrival checks on thin poles or running `STABILIZE` with uncompensated vertical drift during visual servoing.

---

## 3. Constraints

- **Host environment:** No `/opt/ros` on host; no NVIDIA GPU (`nvidia-smi` unavailable — `mira_sim` uses CPU/iGPU auto-detected service and `mira_dnt` uses `mira-nogpu` ROS 2 Jazzy container + CPU ONNX Runtime).
- **ROS 2 DDS across containers:** Both `mira_sim` and `mira_dnt` must run with `network_mode: host` and `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` so `/front_camera/left/image_raw`, `/vision/detections`, `/master/telemetry`, and `/master/commands` communicate across containers.
- **In-container `ros_gz_bridge`:** Must run inside `mira_sim` container (per `mira_sim/Makefile` note that host-side bridges fail to receive Gazebo camera frames).
- **MAVLink connection:** `mira_sim`'s `ardupilot-sitl` listens on TCP `5760` (`tcp:127.0.0.1:5760` for `alt_master`) and broadcasts UDP `14550`/`14555` for QGC.
- **Submodule isolation:** `mira_sim` custom world/models live in `./worlds` (`/workspace/worlds`) and `./src/common_resources/data/object_files` (`/workspace/common_resources`), both already bind-mounted in `docker-compose.yml`.

---

## 4. Approaches Considered

### Simulator (`mira_sim`) SAUVC Poles Branch
- **Option A (Chosen):** Add `worlds/sauvc_poles.world`, static pole models under `src/common_resources/data/object_files/sauvc_pole_*`, and `bringup-sauvc-poles` / `simulator-sauvc-poles-gz` targets on a new `sauvc-poles` branch in `mira_sim`, leaving `src/sauvc_sim` untouched.
- **Option B (Rejected):** Edit `src/sauvc_sim` directly (dirties submodule and requires maintaining a separate `sauvc_sim` fork).

### Controller (`Dreadnought-Robotics/mira`) Isolation
- **Separate Clean Clone `/home/saksham/mira_dnt` (Chosen):** Fresh clone of `https://github.com/Dreadnought-Robotics/mira.git`, `master` kept clean, work done on `sauvc-poles-sim`. Completely isolated from `/home/saksham/mira`.
- **Git Worktree inside `/home/saksham/mira` (Rejected):** Shares `.git` metadata/remotes/hooks with the user's active development fork.

### Control Architecture Progression
- **YOLO (`vision_boundingbox`) → Standalone Visual-Servoing Script → Behavior Tree (Chosen):** Directly matches the requested progression: validate perception (`poles.onnx` in Gazebo), tune and confirm the simple script's dive/search/servo/bump/clear actions for arbitrary pole orders, and only then codify the confirmed actions into `mira2_actions` BehaviorTree.CPP.

---

## 5. Architecture & Design Decisions

### Stage 1: Simulator & Clean `mira_dnt` Setup
1. **Pole Models (`mira_sim/src/common_resources/data/object_files/`):**
   - Three floor-anchored (`<static>true</static>`) pole models: `sauvc_pole_red`, `sauvc_pole_yellow`, `sauvc_pole_blue`.
   - Geometry: `radius = 0.06 m`, `length = 1.5 m` cylinder centered at `z = 0.75 m` above floor (`z = -2.2 m`, top at `z = -0.7 m`), plus a dark weighted base disc (`radius = 0.2 m`, `length = 0.04 m`), distinct matte/underwater-visible materials, and matching `<collision>` cylinders.
2. **World (`mira_sim/worlds/sauvc_poles.world`):**
   - 50 m × 25 m `pool_world` (`pool_ground25`, `graded_buoyancy` density `1000`, inline `<light name="sun">` with no offline Fuel download stall, `gz-sim-imu/sensors/physics/buoyancy` systems).
   - `bluerov2_heavy` spawns at `(0.0, -8.0, -0.2)` facing `+Y` (`yaw = 1.5708`).
   - Three poles placed downrange in an uncluttered `+Y` arena (resting on `z = -2.2`, spaced 2.5–3.5 m apart across `x = -3.0 .. +3.0`, `y = -1.0 .. +5.0`) so any target sequence requires active visual search, servoing, and clear maneuvering without accidental hits on unselected poles.
3. **`mira_sim/Makefile`:**
   - Add `simulator-sauvc-poles-gz` and `bringup-sauvc-poles` (tmux 3-window: `ardupilot-sitl`, `ros_gz_bridge` bridging `/front_camera/left/image_raw`, `/front_camera/right/image_raw`, `/sim/front_camera/points`, `/bottom_camera`, `/cmd_vel`, `/world/pool_world/create`, and Gazebo).
4. **`mira_dnt` (`sauvc-poles-sim` branch):**
   - Update `docker-compose.yml`: fix `DISPLAY="${DISPLAY}"`, add `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`, and isolate `container_name: mira_dnt_sauvc` / `image: mira_dnt:latest`.
   - Update `mira2_control_master/alt_master.py` (parameterized, e.g., `use_vfr_depth:=true` / pressure-to-depth meters option) so `telemetry.external_pressure` (or a dedicated depth field/param) accurately reflects water depth in meters (`-vfr_hud_msg.alt` in SITL) instead of raw ~1013 hPa `press_abs`, and ensure non-blocking / clean MAVLink loop behavior so telemetry updates reliably.

### Stage 2: Simple YOLO Model on Simulator Poles
1. **Dataset Capture & Labeling (`mira_dnt` utility script):**
   - Subscribe to `/front_camera/left/image_raw` while driving/moving in `sauvc_poles.world` (or automated camera/pose sweep) to collect ~300–500 diverse Gazebo frames containing `red_pole`, `yellow_pole`, `blue_pole` (single, overlapping, partial, distant, close-up, plus negative pool-wall/floor frames).
   - Auto-generate initial YOLO bounding-box labels using Gazebo pole HSV color masks + connected components, visually spot-check/verify annotations, and split into train/val sets.
2. **Training & Export:**
   - Train `yolo11n` (`imgsz=640` or `320` for fast CPU inference; `epochs` tuned to convergence on small sim dataset) using `ultralytics`, export to ONNX (`poles.onnx`), and save `poles_class_names.txt` (`red_pole`, `yellow_pole`, `blue_pole`).
   - Wire into `vision_boundingbox` (`detection.launch.py` defaults/args: `image_source:=ros2:///front_camera/left/image_raw`, `model_name:=poles.onnx`, `device:=CPU`) and verify `/vision/detections` publishes clean normalized `Detection2DArray` boxes and `/vision/image` shows live annotated detections.

### Stage 3: Simple Visual-Servoing Script (`pole_hit_controller`)
1. **Configurable Target Order:**
   - ROS 2 Python node accepting parameter `target_order` (e.g., `["red_pole", "yellow_pole", "blue_pole"]` or any order/subset of the 3 pole classes) and `target_depth` (default `0.9 m` — mid-pole height).
2. **State Machine (Visual Servoing):**
   - `INIT / DIVE`: Arm in `ALT_HOLD` (or `STABILIZE` → sink → `ALT_HOLD` latch, matching ArduSub SITL behavior), settle at `target_depth`.
   - `SEARCH`: Gentle yaw sweep (`yaw_pwm`) while holding depth until current target pole appears in `/vision/detections` with confidence >= threshold for N consecutive frames.
   - `SERVO_APPROACH`: Closed-loop visual servoing in `ALT_HOLD`:
     - `yaw` + optional `lateral` PD control centering `bbox.center.position.x` around `0.5` (with small deadband).
     - `forward` thrust proportional/clamped to distance proxy (`1 - bbox.size_y`), slowing slightly as it centers, keeping `thr_pwm = 1500` so ArduSub `ALT_HOLD` holds depth automatically.
     - Obstacle safety: if a *non-target* pole fills a large center band, briefly sway/bias around it rather than hitting the wrong pole first.
   - `HIT_AND_CLEAR`: Triggered when target pole reaches hit threshold (`bbox.size_y >= hit_height_thresh`, e.g., `0.75` — and/or `size_x >= hit_width_thresh`, since height scales cleanly on vertical poles while width confirms proximity) or brief forward bump (`fwd > 1500` for ~1.5 s) → confirm hit → reverse (`fwd < 1500` for ~2.0 s) and yaw away (~60–90°) so the struck pole leaves FOV before advancing to the next target in `target_order`.
   - `DONE / SURFACE`: Disarm / surface cleanly once all targets in `target_order` are hit.
3. **Human Confirmation Checkpoint:**
   - Run full multi-order tests in `mira_sim` (e.g. `["red_pole", "yellow_pole", "blue_pole"]` and reversed/permuted orders), inspect Gazebo + `/vision/image` + telemetry logs, and confirm the script's actions with the user before starting Stage 4.

### Stage 4: Behavior Tree Replication (`mira2_actions`)
*(Designed in detail after Stage 3 confirmation; high-level architecture below)*
- Replace the obsolete `sauvc_mission.xml` flow on `sauvc-poles-sim` with a new BT (e.g., `sauvc_poles_mission.xml`) and updated `mira2_actions` leaf nodes / controller replicating the exact verified states from Stage 3 (`DiveAndHold`, `SearchPole`, `VisualServoHitPole`, `BackoffAndClear`, `Surface`) driven by a blackboard/parameterized pole sequence.

---

## 6. Verification Plan

- **Stage 1:** `mira_sim` (`master` and `sauvc-poles`) starts `ardupilot-sitl` + Gazebo + `ros_gz_bridge`; `mira_dnt` (`mira-nogpu`) builds via `make build`, receives `/front_camera/left/image_raw` and `/master/telemetry` (depth in meters) over FastDDS UDPv4, and leaves `/home/saksham/mira` untouched.
- **Stage 2:** Trained `poles.onnx` achieves clean precision/recall on held-out Gazebo validation frames and `vision_boundingbox` detects all three pole colors live at runtime in `sauvc_poles.world` on `/vision/detections`.
- **Stage 3:** `pole_hit_controller` hits the poles in at least two distinct user-specified sequences in `sauvc_poles.world` (verified via Gazebo pose/contact/video and ROS logs), then awaits user confirmation.
- **Stage 4:** `mira2_actions` Behavior Tree executes the same pole sequence end-to-end and passes `colcon build` + `colcon test` / `make validate-all`.

---

## 7. Left to the Builder

- Exact `(x, y)` coordinates of the three poles in `worlds/sauvc_poles.world` (within the `[-3, 3] × [-1, 5]` arena ahead of spawn).
- Dataset capture trajectory, train/val split counts, and `yolo11n` hyperparameters (`epochs`, `imgsz`, `conf_threshold`).
- Exact PD/PWM gains, `hit_height_thresh`, and backoff timings tuned during Stage 3 simulation runs.
