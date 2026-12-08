# SAUVC Poles Simulation & Visual-Servoing Script Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Set up `saksham483/mira_sim` on `master`, add a dedicated `sauvc-poles` branch for the SAUVC colored poles task (`red_pole`, `yellow_pole`, `blue_pole`), set up a clean `Dreadnought-Robotics/mira` clone (`/home/saksham/mira_dnt`, branch `sauvc-poles-sim`) leaving `/home/saksham/mira` untouched, train a `yolo11n` ONNX model on the simulator poles, and verify a standalone visual-servoing script that hits the poles in any given order (Stage 4 Behavior Tree is planned separately once Stage 3's script actions are confirmed).

**Architecture:** `mira_sim` runs Gazebo Harmonic + ArduSub SITL + an in-container `ros_gz_bridge` over `network_mode: host` with `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`. `mira_dnt` runs in an isolated `ros:jazzy` Docker container (`mira_dnt_sauvc`), bridging MAVLink via `alt_master` (`tcp:127.0.0.1:5760`), detecting poles via `vision_boundingbox` (`poles.onnx` on `/front_camera/left/image_raw`), and driving a parameterized ROS 2 visual-servoing script (`pole_hit_controller`) through `/vision/detections`, `/master/telemetry`, and `/master/commands`.

**Tech Stack:** Docker & Docker Compose, Gazebo Harmonic (`gz sim`), ArduSub SITL, `ros_gz_bridge`, ROS 2 Jazzy, Python 3.12 (`uv`, `ultralytics`, `onnxruntime`, `opencv-python`, `pytest`), `pymavlink`.

**Spec:** `/home/saksham/mira_sim/docs/superpowers/specs/2026-12-08-sauvc-poles-design.md`

---

## Global Constraints

- **Leave existing fork untouched:** Never modify `/home/saksham/mira` (`saksham483/mira`, `docker-tryout`), its containers, volumes, or build artifacts.
- **Leave upstream submodules untouched:** Never edit `src/sauvc_sim`, `src/bluerov2_gz`, or `src/ardupilot_gazebo` in `/home/saksham/mira_sim`.
- **Keep `master` clean:** `mira_sim` `master` (`bringup-sauvc`, `bringup-tacc`, `bringup-gz`) and `mira_dnt` `master` must remain clean; all task work happens on `sauvc-poles` (`mira_sim`) and `sauvc-poles-sim` (`mira_dnt`).
- **Host environment:** No `/opt/ros` on host; no NVIDIA GPU (`nvidia-smi` unavailable) — use `mira_sim` CPU/iGPU service (`MIRA_GPU=0` / auto-detect) and `mira-nogpu` ROS 2 Jazzy container + CPU ONNX Runtime.
- **DDS & Bridge:** Both containers must run `network_mode: host` with `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`, and `ros_gz_bridge` must run inside the `mira_sim` container.
- **No orange pole:** Only `sauvc_pole_red` (`red_pole`), `sauvc_pole_yellow` (`yellow_pole`), and `sauvc_pole_blue` (`blue_pole`).
- **Stage gating:** Do not implement or design the Behavior Tree (Stage 4) until Stage 3's visual-servoing script actions are verified and confirmed by the user.

---

## Review Focus

1. **Cross-container ROS 2 discovery failure** if `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` is missing on `mira_dnt` or `ros_gz_bridge` runs on the host → verified by cross-container `ros2 topic hz /front_camera/left/image_raw` check in Task 4.
2. **Pressure vs. depth-in-meters mismatch in `alt_master.py`** (`SCALED_PRESSURE2.press_abs` ~1013 hPa vs meters) → pinned by unit tests (`test_depth_conversion.py`) and live SITL `/master/telemetry` check in Task 4.
3. **Narrow vertical pole SDF instability or invalid SDF syntax** (`static=false` tipping or missing resources) → pinned by `gz sdf -k` validation on every model/world and static contact verification in Task 2.
4. **Arbitrary pole hit sequences & edge inputs** (permuted orders like `["blue_pole", "red_pole", "yellow_pole"]`, single-target lists, unknown target names, non-target pole occluding the path, lost target mid-approach) → pinned by unit tests in `test_pole_hit_controller.py` and multi-order sim runs in Task 7.
5. **Unintended dirtiness in `/home/saksham/mira` or `mira_sim` submodules** → verified via `git status` checks in Tasks 1, 3, and 7.

---

## File Structure

### `/home/saksham/mira_sim` (branches: `master`, `sauvc-poles`)
- **Create (`sauvc-poles`):** `src/common_resources/data/object_files/sauvc_pole_red/model.{config,sdf}` — static 0.06 m × 1.5 m red pole + weighted base.
- **Create (`sauvc-poles`):** `src/common_resources/data/object_files/sauvc_pole_yellow/model.{config,sdf}` — static yellow pole.
- **Create (`sauvc-poles`):** `src/common_resources/data/object_files/sauvc_pole_blue/model.{config,sdf}` — static blue pole.
- **Create (`sauvc-poles`):** `worlds/sauvc_poles.world` — 50 m × 25 m `pool_world`, `bluerov2_heavy` at `(0, -8, -0.2)` facing `+Y`, three poles downrange.
- **Modify (`sauvc-poles`):** `Makefile` — add `simulator-sauvc-poles-gz` and `bringup-sauvc-poles`.

### `/home/saksham/mira_dnt` (clone of `Dreadnought-Robotics/mira`, branches: `master`, `sauvc-poles-sim`)
- **Modify (`sauvc-poles-sim`):** `docker-compose.yml` — isolated `mira_dnt_sauvc` service, `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`, fix `DISPLAY` syntax.
- **Create (`sauvc-poles-sim`):** `src/mira2_control_master/mira2_control_master/depth_utils.py` — pure `compute_depth_m` helper (no ROS/MAVLink imports).
- **Modify (`sauvc-poles-sim`):** `src/mira2_control_master/mira2_control_master/alt_master.py` — use `compute_depth_m` + `use_vfr_depth`/`surface_pressure_hpa` params + non-blocking MAVLink receive.
- **Create (`sauvc-poles-sim`):** `src/mira2_control_master/test/test_depth_conversion.py` — unit tests for depth conversion.
- **Create (`sauvc-poles-sim`):** `src/dependencies/vision_boundingbox/scripts/pole_labeling.py` — pure HSV mask → YOLO bbox extraction helper.
- **Create (`sauvc-poles-sim`):** `src/dependencies/vision_boundingbox/scripts/collect_pole_dataset.py` — Gazebo camera capture node using `pole_labeling`.
- **Create (`sauvc-poles-sim`):** `src/dependencies/vision_boundingbox/test/test_collect_pole_dataset.py` — unit tests for synthetic HSV mask → YOLO bbox extraction.
- **Create (`sauvc-poles-sim`):** `src/dependencies/vision_boundingbox/models/poles.onnx` + `poles_class_names.txt` — trained `yolo11n` pole detector.
- **Modify (`sauvc-poles-sim`):** `src/dependencies/vision_boundingbox/launch/detection.launch.py` — support `class_names_path` / sim defaults cleanly.
- **Create (`sauvc-poles-sim`):** `src/mira2_actions/scripts/pole_hit_logic.py` + `src/mira2_actions/scripts/pole_hit_controller.py` + `src/mira2_actions/test/test_pole_hit_controller.py` — Stage 3 pure visual-servoing state machine, ROS 2 wrapper, & unit tests.
- **Create (`sauvc-poles-sim`):** `src/mira2_actions/launch/sauvc_poles_sim.launch.py` — launches `alt_master`, `vision_boundingbox`, and `pole_hit_controller`.

---

## Stage 1: Simulator & Clean `mira_dnt` Setup

### Task 1: Verify `mira_sim` `master` Baseline & Clone `Dreadnought-Robotics/mira`

**Files:**
- Verify: `/home/saksham/mira_sim` (`master`)
- Create: `/home/saksham/mira_dnt` (clean clone of `https://github.com/Dreadnought-Robotics/mira.git`)

**Interfaces:**
- Produces: Running/verified `mira_sim` Docker images (`ardupilot-sitl`, `mira_sim`) and clean `/home/saksham/mira_dnt` repo on `master`.

- [ ] **Step 1: Pull/verify `mira_sim` Docker images on `master`**

Run (requires Docker socket access):
```bash
cd /home/saksham/mira_sim && docker compose pull ardupilot-sitl mira_sim
```
Expected: Both GHCR images (`ghcr.io/davidnoronha1/mira_sim-ardupilot-sitl:latest` and `ghcr.io/davidnoronha1/mira_sim-gazebo:latest`) pull cleanly (or fall back to `docker compose build ardupilot-sitl mira_sim` if registry is unreachable).

- [ ] **Step 2: Smoke-test `mira_sim` `master` (`ardupilot-sitl` + headless `sauvc25.world`)**

Run a short headless check verifying Gazebo Harmonic loads `sauvc25.world`, ArduSub SITL boots and connects over UDP `9002`, and `gz topic -l` lists `/front_camera/left/image_raw` and `/bottom_camera`:
```bash
cd /home/saksham/mira_sim && bash ./docker/x11-setup.sh && docker compose up -d ardupilot-sitl mira_sim
docker compose exec mira_sim bash -c "source /tmp/gz-render-env.sh && timeout 15s gz sim -s -r -v3 /workspace/sauvc_sim/worlds/sauvc25.world"
```
Verify SITL logs show `Ready to fly` / `ArduSub` heartbeat and bring containers down cleanly:
```bash
cd /home/saksham/mira_sim && docker compose logs --tail=30 ardupilot-sitl && docker compose stop -t 0
```
Expected: No missing plugin/model errors in Gazebo; `ardupilot-sitl` reports `ArduSub` initialized.

- [ ] **Step 3: Clone `Dreadnought-Robotics/mira` cleanly to `/home/saksham/mira_dnt`**

Run:
```bash
git clone https://github.com/Dreadnought-Robotics/mira.git /home/saksham/mira_dnt
git -C /home/saksham/mira_dnt branch -a
git -C /home/saksham/mira status -s && git -C /home/saksham/mira rev-parse --abbrev-ref HEAD
```
Expected: `/home/saksham/mira_dnt` is on `master` pointing to `https://github.com/Dreadnought-Robotics/mira.git`, and `/home/saksham/mira` remains on `docker-tryout` with clean git status.

---

### Task 2: `mira_sim` `sauvc-poles` Branch — Static Pole Models & `worlds/sauvc_poles.world`

**Files:**
- Create: `/home/saksham/mira_sim/src/common_resources/data/object_files/sauvc_pole_red/model.config` & `model.sdf`
- Create: `/home/saksham/mira_sim/src/common_resources/data/object_files/sauvc_pole_yellow/model.config` & `model.sdf`
- Create: `/home/saksham/mira_sim/src/common_resources/data/object_files/sauvc_pole_blue/model.config` & `model.sdf`
- Create: `/home/saksham/mira_sim/worlds/sauvc_poles.world`

**Interfaces:**
- Consumes: `mira_sim/docker-compose.yml` mounts `./worlds:/workspace/worlds:ro` and `./src/common_resources/data/object_files:/workspace/common_resources:ro` into `GZ_SIM_RESOURCE_PATH`.
- Produces: Models `model://sauvc_pole_red`, `model://sauvc_pole_yellow`, `model://sauvc_pole_blue` and world `/workspace/worlds/sauvc_poles.world`.

- [ ] **Step 1: Create branch `sauvc-poles` in `/home/saksham/mira_sim`**

Note: Commit the spec & plan docs on `sauvc-poles` (or keep `master` clean as checked out).
```bash
git -C /home/saksham/mira_sim checkout -b sauvc-poles
```
Expected: Switched to new branch `sauvc-poles`; `master` remains untouched at `bde6410`.

- [ ] **Step 2: Author the three static floor-anchored pole models**

Create `sauvc_pole_red`, `sauvc_pole_yellow`, `sauvc_pole_blue` under `/home/saksham/mira_sim/src/common_resources/data/object_files/`:
- Each has `<static>true</static>`, a weighted dark base disc (`radius=0.20`, `length=0.04` at `z=0.02`), and a vertical cylinder (`radius=0.06`, `length=1.5` at `z=0.75`) with `<collision>` and distinct solid `<material>` (`ambient` + `diffuse` + `pbr` albedo):
  - Red: `0.95 0.1 0.1 1`
  - Yellow: `0.95 0.85 0.1 1`
  - Blue: `0.1 0.3 0.95 1`

- [ ] **Step 3: Author `worlds/sauvc_poles.world`**

Base on `src/sauvc_sim/worlds/sauvc25.world` (`pool_world`, 50 m × 25 m walls, `pool_ground25`, `graded_buoyancy` density `1000`, `gz-sim-physics/user-commands/scene-broadcaster/imu/sensors/buoyancy` systems), replacing the online Fuel `Sun` include with an inline directional `<light name="sun">` (from `worlds/tacc.world`) so startup never stalls offline.
- Spawn `bluerov2_heavy` at `<pose>0.0 -8.0 -0.2 0 0 1.5708</pose>` (facing `+Y`).
- Spawn the three poles resting on the pool floor (`z = -2.2`, top at `z = -0.7`, so mid-height is `0.95–1.45 m` depth) staggered in the `+Y` lane:
  - `sauvc_pole_red`: `<pose>-2.2 -1.0 -2.2 0 0 0</pose>`
  - `sauvc_pole_yellow`: `<pose>0.0 2.0 -2.2 0 0 0</pose>`
  - `sauvc_pole_blue`: `<pose>2.2 -0.5 -2.2 0 0 0</pose>`

- [ ] **Step 4: Validate all SDF files inside the `mira_sim` container**

Run:
```bash
cd /home/saksham/mira_sim && docker compose run --rm --no-deps --entrypoint "" mira_sim bash -c \
  "gz sdf -k /workspace/common_resources/sauvc_pole_red/model.sdf && \
   gz sdf -k /workspace/common_resources/sauvc_pole_yellow/model.sdf && \
   gz sdf -k /workspace/common_resources/sauvc_pole_blue/model.sdf && \
   gz sdf -k /workspace/worlds/sauvc_poles.world"
```
Expected: All four `gz sdf -k` validations return exit code `0` with `Valid.`.

- [ ] **Step 5: Commit pole models and world on `sauvc-poles`**

```bash
git -C /home/saksham/mira_sim add src/common_resources/data/object_files/sauvc_pole_* worlds/sauvc_poles.world docs/superpowers/
git -C /home/saksham/mira_sim commit -m "feat(sauvc): add anchored pole models and sauvc_poles.world"
```

---

### Task 3: `mira_sim` `sauvc-poles` Branch — `Makefile` Bringup Targets & Camera Bridge

**Files:**
- Modify: `/home/saksham/mira_sim/Makefile` (`.PHONY`, `simulator-sauvc-poles-gz`, `bringup-sauvc-poles`, `bringdown`, `help`)

**Interfaces:**
- Produces: `make simulator-sauvc-poles-gz` and `make bringup-sauvc-poles` publishing `/front_camera/left/image_raw`, `/front_camera/right/image_raw`, `/sim/front_camera/points`, `/bottom_camera`, `/cmd_vel`, and `/world/pool_world/create` over FastDDS UDPv4.

- [ ] **Step 1: Add `simulator-sauvc-poles-gz` and `bringup-sauvc-poles` to `Makefile`**

Add `simulator-sauvc-poles-gz` (mirrors `simulator-sauvc-gz` pointing to `/workspace/worlds/sauvc_poles.world`) and `bringup-sauvc-poles` (tmux session `mira-sauvc-poles` with `sitl`, in-container `ros_gz_bridge` under `__ns:=/sauvc_poles_bridge`, and `gazebo`), plus kill `mira-sauvc-poles` in `bringdown` and document both in `help`.

- [ ] **Step 2: Smoke-test `sauvc_poles.world` + `ros_gz_bridge` camera topics**

Run headless Gazebo + `ros_gz_bridge` in `mira_sim` container and confirm `/front_camera/left/image_raw` publishes actual `sensor_msgs/msg/Image` messages (`~640x480`, non-zero rate):
```bash
cd /home/saksham/mira_sim && docker compose up -d ardupilot-sitl mira_sim
# Start headless gz sim + bridge briefly and inspect one frame:
docker compose exec -d mira_sim bash -c "source /tmp/gz-render-env.sh && exec gz sim -s -r /workspace/worlds/sauvc_poles.world"
sleep 6
docker compose exec -d mira_sim bash -c "source /opt/ros/jazzy/setup.bash && exec ros2 run ros_gz_bridge parameter_bridge /front_camera/left/image_raw@sensor_msgs/msg/Image@gz.msgs.Image /bottom_camera@sensor_msgs/msg/Image@gz.msgs.Image"
docker compose exec mira_sim bash -c "source /opt/ros/jazzy/setup.bash && timeout 15s ros2 topic echo --once /front_camera/left/image_raw --no-arr"
cd /home/saksham/mira_sim && docker compose stop -t 0
```
Expected: Prints a `sensor_msgs/msg/Image` header with `height: 480`, `width: 640`, `encoding: rgb8`. Confirm `git -C /home/saksham/mira_sim/src/sauvc_sim status` is clean.

- [ ] **Step 3: Commit `Makefile` updates on `sauvc-poles`**

```bash
git -C /home/saksham/mira_sim add Makefile
git -C /home/saksham/mira_sim commit -m "feat(sauvc): add bringup-sauvc-poles and simulator-sauvc-poles-gz targets"
```

---

### Task 4: `mira_dnt` `sauvc-poles-sim` Branch — Docker Setup, Build & `alt_master` Depth Fix

**Files:**
- Modify: `/home/saksham/mira_dnt/docker-compose.yml`
- Modify: `/home/saksham/mira_dnt/Dockerfile` (only if needed for non-interactive Docker build)
- Create: `/home/saksham/mira_dnt/src/mira2_control_master/mira2_control_master/depth_utils.py`
- Modify: `/home/saksham/mira_dnt/src/mira2_control_master/mira2_control_master/alt_master.py`
- Create: `/home/saksham/mira_dnt/src/mira2_control_master/test/test_depth_conversion.py`

**Interfaces:**
- Consumes: `mira_sim` ArduSub SITL (`tcp:127.0.0.1:5760`) and `/front_camera/left/image_raw` over FastDDS UDPv4.
- Produces: Pure helper `compute_depth_m(vfr_alt: Optional[float], press_abs: Optional[float], use_vfr_depth: bool = True, surface_pressure_hpa: float = 1013.25) -> float` in `depth_utils.py`, `mira_dnt_sauvc` Docker image/container, and working `/master/telemetry` publishing water depth in meters.

- [ ] **Step 1: Create branch `sauvc-poles-sim` in `/home/saksham/mira_dnt`**

```bash
git -C /home/saksham/mira_dnt checkout -b sauvc-poles-sim
```

- [ ] **Step 2: Write failing unit tests for `compute_depth_m` in `src/mira2_control_master/test/test_depth_conversion.py`**

```python
from mira2_control_master.depth_utils import compute_depth_m


def test_vfr_depth_converts_negative_altitude_to_positive_depth():
    assert abs(compute_depth_m(vfr_alt=-0.85, press_abs=1096.0, use_vfr_depth=True) - 0.85) < 1e-6


def test_vfr_depth_clamps_above_surface_to_zero():
    assert compute_depth_m(vfr_alt=0.25, press_abs=1013.25, use_vfr_depth=True) == 0.0


def test_pressure_fallback_converts_hpa_to_meters():
    # ~98.0665 hPa per meter in freshwater (1000 * 9.80665 / 100)
    depth = compute_depth_m(vfr_alt=None, press_abs=1111.3165, use_vfr_depth=False, surface_pressure_hpa=1013.25)
    assert abs(depth - 1.0) < 1e-3
```

- [ ] **Step 3: Run pytest to verify test fails**

```bash
cd /home/saksham/mira_dnt && PYTHONPATH=src/mira2_control_master python3 -m pytest src/mira2_control_master/test/test_depth_conversion.py -v
```
Expected: FAIL (`ModuleNotFoundError: No module named 'mira2_control_master.depth_utils'`).

- [ ] **Step 4: Implement `depth_utils.py` and wire `alt_master.py`**

In `src/mira2_control_master/mira2_control_master/depth_utils.py`:
- Implement `compute_depth_m(vfr_alt: Optional[float], press_abs: Optional[float], use_vfr_depth: bool = True, surface_pressure_hpa: float = 1013.25) -> float`.
In `src/mira2_control_master/mira2_control_master/alt_master.py`:
- Import `compute_depth_m` from `mira2_control_master.depth_utils`.
- Declare ROS 2 parameters `use_vfr_depth` (bool, default `True`) and `surface_pressure_hpa` (double, default `1013.25`), and publish `compute_depth_m(...)` to `self.telem_msg.external_pressure`.
- Ensure the main `while rclpy.ok()` loop drains available MAVLink messages non-blockingly (`blocking=False` with a short loop rate) so stale `SCALED_PRESSURE2` or missing `SERVO_OUTPUT_RAW` packets never stall telemetry publishing or `Commands` callbacks.

- [ ] **Step 5: Run pytest to verify `test_depth_conversion.py` passes**

```bash
cd /home/saksham/mira_dnt && PYTHONPATH=src/mira2_control_master python3 -m pytest src/mira2_control_master/test/test_depth_conversion.py -v
```
Expected: 3 passed.

- [ ] **Step 6: Configure `docker-compose.yml` (and `Dockerfile` if needed) in `/home/saksham/mira_dnt` & build workspace**

Update `docker-compose.yml` in `/home/saksham/mira_dnt`:
- Set `image: mira_dnt:latest` and `container_name: mira_dnt_sauvc` on `mira-nogpu` so it never conflicts with `/home/saksham/mira`.
- Fix `DISPLAY="${DISPLAY}"` and add `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` + `ROS_DOMAIN_ID=0` to match `mira_sim`.
- Build image & ROS workspace (`colcon build`) cleanly inside `mira_dnt_sauvc`.

- [ ] **Step 7: Verify cross-container ROS 2 + SITL link with `mira_sim`**

Start `mira_sim` (`ardupilot-sitl` + headless `sauvc_poles.world` + `ros_gz_bridge`), run `alt_master` in `mira_dnt_sauvc` with `pixhawk_address:=tcp:127.0.0.1:5760`, and verify:
1. Inside `mira_dnt_sauvc`: `ros2 topic echo --once /front_camera/left/image_raw --no-arr` succeeds.
2. Inside `mira_dnt_sauvc`: `ros2 topic echo --once /master/telemetry` reports `external_pressure` in `[0.0, 0.5]` m (near spawn depth `0.2 m`, not ~`1013`).
Bring down containers cleanly afterwards.

- [ ] **Step 8: Commit `mira_dnt` Stage 1 changes on `sauvc-poles-sim`**

```bash
git -C /home/saksham/mira_dnt add docker-compose.yml src/mira2_control_master/
git -C /home/saksham/mira_dnt commit -m "feat(sim): configure mira_dnt container for UDPv4 and meter-scale depth telemetry"
```

---

## Stage 2: Simulator YOLO Pole Detector

### Task 5: Capture & Auto-Label Gazebo Pole Dataset (`pole_labeling.py` + `collect_pole_dataset.py`)

**Files:**
- Create: `/home/saksham/mira_dnt/src/dependencies/vision_boundingbox/scripts/pole_labeling.py`
- Create: `/home/saksham/mira_dnt/src/dependencies/vision_boundingbox/scripts/collect_pole_dataset.py`
- Create: `/home/saksham/mira_dnt/src/dependencies/vision_boundingbox/test/test_collect_pole_dataset.py`

**Interfaces:**
- Consumes: `/front_camera/left/image_raw` (`sensor_msgs/msg/Image`) from `mira_sim`.
- Produces: Pure helper `extract_pole_yolo_boxes(bgr_img: np.ndarray, min_area_px: int = 80, min_aspect_h_over_w: float = 1.5) -> list[tuple[int, float, float, float, float]]` in `pole_labeling.py` (class IDs `0: red_pole`, `1: yellow_pole`, `2: blue_pole`) and saved YOLO-format dataset under `/home/saksham/mira_dnt/datasets/sauvc_poles/` (gitignored).

- [ ] **Step 1: Write failing tests for synthetic pole HSV auto-labeling**

In `src/dependencies/vision_boundingbox/test/test_collect_pole_dataset.py`:
- Import `extract_pole_yolo_boxes` from `pole_labeling`.
- `test_extracts_red_yellow_blue_pole_boxes`: render synthetic 640×480 blue-water frame with three vertical colored bars (red, yellow, blue) and assert `extract_pole_yolo_boxes` returns all three class IDs `(0, 1, 2)` with normalized `[0..1]` centers within `±0.02` of ground truth.
- `test_ignores_horizontal_floor_blob_and_tiny_noise`: render a small 5×5 dot and a wide flat floor patch and assert `extract_pole_yolo_boxes` returns `[]`.

- [ ] **Step 2: Run pytest to verify failure**

```bash
cd /home/saksham/mira_dnt && PYTHONPATH=src/dependencies/vision_boundingbox/scripts python3 -m pytest src/dependencies/vision_boundingbox/test/test_collect_pole_dataset.py -v
```
Expected: FAIL (`ModuleNotFoundError: No module named 'pole_labeling'`).

- [ ] **Step 3: Implement `pole_labeling.py` and `collect_pole_dataset.py`**

Implement `extract_pole_yolo_boxes` in `pole_labeling.py` and a ROS 2 subscriber node in `collect_pole_dataset.py` that:
- Subscribes to `/front_camera/left/image_raw`, optionally teleops or steps the ROV / records while moving around `sauvc_poles.world` (every N ms when frame changes).
- Writes `images/{train,val}/*.jpg`, `labels/{train,val}/*.txt`, `data.yaml`, and annotated preview overlays in `previews/` so annotations can be visually inspected before training.
- Add `datasets/` to `/home/saksham/mira_dnt/.gitignore`.

- [ ] **Step 4: Run pytest to verify `test_collect_pole_dataset.py` passes**

```bash
cd /home/saksham/mira_dnt && PYTHONPATH=src/dependencies/vision_boundingbox/scripts python3 -m pytest src/dependencies/vision_boundingbox/test/test_collect_pole_dataset.py -v
```
Expected: 2 passed.

- [ ] **Step 5: Collect ~300–400 diverse Gazebo frames in `sauvc_poles.world` and inspect previews**

Launch `mira_sim` (`sauvc_poles.world`) and move the BlueROV2 Heavy (via SITL RC overrides / MAVLink or `gz service` pose sweep around the arena at `z = -0.5 .. -1.5 m`, varied yaws and distances `1.5 .. 8.0 m`, including frames with 0, 1, 2, or 3 poles visible). Inspect sample `previews/*.jpg` images (using `read_file` on a few previews) to verify tight, accurate boxes for `red_pole`, `yellow_pole`, and `blue_pole` with no false positives on pool walls/floor.

- [ ] **Step 6: Commit `pole_labeling.py`, `collect_pole_dataset.py`, test, and `.gitignore` update**

```bash
git -C /home/saksham/mira_dnt add .gitignore src/dependencies/vision_boundingbox/scripts/pole_labeling.py src/dependencies/vision_boundingbox/scripts/collect_pole_dataset.py src/dependencies/vision_boundingbox/test/test_collect_pole_dataset.py
git -C /home/saksham/mira_dnt commit -m "feat(vision): add Gazebo pole dataset collector and auto-labeler"
```

---

### Task 6: Train `yolo11n`, Export `poles.onnx`, and Wire `vision_boundingbox`

**Files:**
- Create: `/home/saksham/mira_dnt/src/dependencies/vision_boundingbox/scripts/train_poles_yolo.py`
- Create: `/home/saksham/mira_dnt/src/dependencies/vision_boundingbox/models/poles.onnx`
- Create: `/home/saksham/mira_dnt/src/dependencies/vision_boundingbox/models/poles_class_names.txt`
- Modify: `/home/saksham/mira_dnt/src/dependencies/vision_boundingbox/launch/detection.launch.py`

**Interfaces:**
- Consumes: `/home/saksham/mira_dnt/datasets/sauvc_poles/data.yaml` (Task 5) and `/front_camera/left/image_raw` (Task 3).
- Produces: `/vision/detections` (`vision_msgs/msg/Detection2DArray`, normalized `[0..1]`, `det.id` in `{"red_pole", "yellow_pole", "blue_pole"}`) and `/vision/image` (`sensor_msgs/msg/Image`).

- [ ] **Step 1: Train `yolo11n` on `sauvc_poles` dataset and export `poles.onnx`**

Write `train_poles_yolo.py` wrapping `ultralytics.YOLO("yolo11n.pt").train(...)` (`imgsz=640` or `320`, `epochs=50`, CPU-safe) and `.export(format="onnx", imgsz=...)`, copying best ONNX output to `models/poles.onnx` and writing `models/poles_class_names.txt` (`red_pole\nyellow_pole\nblue_pole\n`). Run training and verify validation `mAP50 >= 0.85`.

- [ ] **Step 2: Wire `detection.launch.py` and rebuild `vision_boundingbox`**

Allow overriding `detections_topic`, `image_topic`, `image_source` (add `sauvc_poles_detection.launch.py` or default-friendly args in `detection.launch.py` so `image_source:=ros2:///front_camera/left/image_raw model_name:=poles.onnx device:=CPU` works out of the box), then rebuild inside `mira_dnt_sauvc`:
```bash
cd /home/saksham/mira_dnt && docker compose run --rm mira-nogpu bash -c \
  "source /opt/ros/jazzy/setup.bash && colcon build --packages-select vision_boundingbox"
```

- [ ] **Step 3: Verify live ONNX detections against `mira_sim` `sauvc_poles.world`**

Start `sauvc_poles.world` + `ros_gz_bridge`, launch `vision_boundingbox` with `model_name:=poles.onnx image_source:=ros2:///front_camera/left/image_raw`, and confirm `/vision/detections` outputs normalized `red_pole`, `yellow_pole`, `blue_pole` boxes when aimed at each pole.

- [ ] **Step 4: Commit model, training script, and launch config on `sauvc-poles-sim`**

```bash
git -C /home/saksham/mira_dnt add src/dependencies/vision_boundingbox/
git -C /home/saksham/mira_dnt commit -m "feat(vision): train yolo11n poles.onnx and wire vision_boundingbox for sim"
```

---

## Stage 3: Simple Visual-Servoing Script & Confirmation Gate

### Task 7: Visual-Servoing `pole_hit_controller` + Multi-Order Verification

**Files:**
- Create: `/home/saksham/mira_dnt/src/mira2_actions/scripts/pole_hit_logic.py`
- Create: `/home/saksham/mira_dnt/src/mira2_actions/scripts/pole_hit_controller.py`
- Create: `/home/saksham/mira_dnt/src/mira2_actions/test/test_pole_hit_controller.py`
- Create: `/home/saksham/mira_dnt/src/mira2_actions/launch/sauvc_poles_sim.launch.py`
- Modify: `/home/saksham/mira_dnt/src/mira2_actions/CMakeLists.txt` (install Python scripts + launch file)

**Interfaces:**
- Consumes: `/vision/detections` (`vision_msgs/Detection2DArray` from Task 6), `/master/telemetry` (`custom_msgs/Telemetry` depth in meters from Task 4).
- Produces:
  - Pure classes `PoleDetection(class_id: str, cx: float, cy: float, w: float, h: float, score: float)` and `PoleHitStateMachine(target_order: list[str], ...)` with `.step(detections: list[PoleDetection], depth_m: float, now_sec: float) -> ControlCommand(arm: bool, mode: str, forward: int, lateral: int, thrust: int, yaw: int, state: str, current_target: Optional[str])`.
  - `/master/commands` (`custom_msgs/msg/Commands`).

- [ ] **Step 1: Write failing unit tests in `src/mira2_actions/test/test_pole_hit_controller.py`**

Cover all behaviors + Review Focus edge cases:
1. `test_rejects_empty_or_unknown_target_order`: raises `ValueError` on `[]` or `"orange_pole"`.
2. `test_dives_in_alt_hold_or_stabilize_until_target_depth`: outputs `arm=True` and downward `thrust < 1500` until `depth_m` reaches `target_depth ± tolerance`, then switches to `SEARCH`.
3. `test_search_sweeps_yaw_and_requires_confirmation_frames`: sweeps yaw until target appears `>= min_confirm_frames`, ignoring other pole colors.
4. `test_visual_servo_centers_target_and_advances_forward`: when target is left (`cx < 0.5`), emits CCW yaw (`yaw < 1500`) / left sway; when centered (`|cx - 0.5| < deadband`), drives forward (`forward > 1500`) with `mode="ALT_HOLD"`, `thrust=1500`.
5. `test_non_target_pole_avoidance_bias`: if a non-target pole occupies center band with `h >= avoid_height_thresh`, biases lateral PWM away from the obstacle while keeping target tracking.
6. `test_hit_backoff_clear_and_arbitrary_order`: for `target_order=["blue_pole", "red_pole", "yellow_pole"]`, hitting `blue_pole` (`h >= hit_height_thresh`) triggers bump → reverse (`forward < 1500`) + yaw turn → advances `current_target` to `"red_pole"`, then `"yellow_pole"`, then enters `DONE` (`arm=False`).
7. `test_lost_target_falls_back_to_search`: losing detections for `> lost_timeout_sec` resets cleanly to `SEARCH`.

- [ ] **Step 2: Run pytest to verify tests fail**

```bash
cd /home/saksham/mira_dnt && PYTHONPATH=src/mira2_actions/scripts python3 -m pytest src/mira2_actions/test/test_pole_hit_controller.py -v
```
Expected: FAIL (`ModuleNotFoundError: No module named 'pole_hit_logic'`).

- [ ] **Step 3: Implement `pole_hit_logic.py` and `pole_hit_controller.py`**

Implement `PoleHitStateMachine` in `pole_hit_logic.py` matching the tested contract, and `PoleHitControllerNode` in `pole_hit_controller.py`:
- ROS 2 parameters: `target_order` (`["red_pole", "yellow_pole", "blue_pole"]`), `target_depth` (`0.9`), `hit_height_thresh` (`0.72`), `yaw_kp` (`220.0`), `lat_kp` (`150.0`), `surge_max_pwm` (`1660`), `search_yaw_pwm` (`1565`), `bump_sec` (`1.5`), `backoff_sec` (`2.0`), `clear_yaw_sec` (`1.5`), `lost_timeout_sec` (`2.5`).
- 20 Hz control timer publishing `custom_msgs/Commands` to `/master/commands` and logging state transitions + current target cleanly.
- Install scripts in `src/mira2_actions/CMakeLists.txt` (`install(PROGRAMS scripts/pole_hit_controller.py scripts/pole_hit_logic.py DESTINATION lib/${PROJECT_NAME})`) and create `sauvc_poles_sim.launch.py` launching `alt_master`, `vision_boundingbox`, and `pole_hit_controller`.

- [ ] **Step 4: Run pytest & `colcon build` inside `mira_dnt_sauvc`**

```bash
cd /home/saksham/mira_dnt && PYTHONPATH=src/mira2_actions/scripts python3 -m pytest src/mira2_actions/test/test_pole_hit_controller.py -v
cd /home/saksham/mira_dnt && docker compose run --rm mira-nogpu bash -c \
  "source /opt/ros/jazzy/setup.bash && colcon build --packages-up-to mira2_actions mira2_control_master vision_boundingbox"
```
Expected: All 7 unit tests pass; `colcon build` succeeds with 0 errors.

- [ ] **Step 5: Closed-loop multi-order simulation verification in `mira_sim` (`sauvc_poles.world`)**

Run `sauvc_poles.world` + `ardupilot-sitl` + `ros_gz_bridge` in `mira_sim` and launch `sauvc_poles_sim.launch.py` in `mira_dnt_sauvc` for **two different target orders**:
1. `target_order:="['red_pole', 'yellow_pole', 'blue_pole']"`
2. `target_order:="['blue_pole', 'red_pole', 'yellow_pole']"`
Verify via ROS logs (`/master/telemetry`, state transitions `DIVE → SEARCH → SERVO_APPROACH → BUMP → BACKOFF → CLEAR → NEXT → DONE`) and Gazebo model pose/camera checks that the BlueROV2 Heavy physically reaches/bumps the requested poles in the exact requested order.

- [ ] **Step 6: Verify repository isolation & commit Stage 3**

```bash
git -C /home/saksham/mira status -s && git -C /home/saksham/mira rev-parse --abbrev-ref HEAD
git -C /home/saksham/mira_sim/src/sauvc_sim status -s
git -C /home/saksham/mira_dnt add src/mira2_actions/
git -C /home/saksham/mira_dnt commit -m "feat(sauvc): add visual-servoing pole_hit_controller script and launch"
```
Expected: `/home/saksham/mira` and `mira_sim/src/sauvc_sim` untouched.

- [ ] **Step 7: User Confirmation Checkpoint (Gate before Stage 4)**

Present recorded simulation logs / detection frames / state transition summary to the user so they can confirm the visual-servoing actions before planning Stage 4's Behavior Tree (`mira2_actions`).
