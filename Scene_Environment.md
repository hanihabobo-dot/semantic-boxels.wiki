[Back to Home](Home)

# Scene Environment

## Overview

The scene environment module (`boxel_env.py`) sets up and manages the PyBullet simulation that the entire system operates within. It creates the physical world -- table, robot, occluders, and targets -- configures the camera, and provides the perception interface that produces boxels from the scene. The `BoxelTestEnv` class is the central facade through which the [Execution Pipeline](Execution_Pipeline) interacts with the physics simulation.

---

## BoxelTestEnv

`BoxelTestEnv` owns the PyBullet physics clients, the scene objects, the camera parameters, and the helper modules for spatial reasoning.

### Constructor

```python
BoxelTestEnv(
    gui=True, scene_config=None,
    camera_position=None, camera_target=None, camera_up=None,
    image_width=640, image_height=480, fov=60.0,
    near_plane=0.01, far_plane=5.0,
    window_width=1280, window_height=600,
)
```

| Parameter | Default | Explanation |
|-----------|---------|-------------|
| `gui` | `True` | Open a PyBullet GUI window. `False` runs headless (`DIRECT`). |
| `scene_config` | `None` | Scene to create. `None` uses `default_scene()`. |
| `camera_position` / `camera_target` / `camera_up` | `None` | Override the semantic camera pose; `None` uses the defaults below. |
| `image_width` / `image_height` | `640` / `480` | Camera image resolution. |
| `fov` | `60.0` | Vertical field of view in degrees. |
| `near_plane` / `far_plane` | `0.01` / `5.0` | Render distances in meters. |

The constructor connects to PyBullet, sets gravity, calls `_setup_scene()`, initializes the helper modules (`ShadowCalculator`, `FreeSpaceGenerator`, `UniformGridGenerator`, `BoxelVisualizer`), and stores camera parameters.

### Dual PyBullet Clients

`BoxelTestEnv` maintains **two** PyBullet connections (audit #46):

| Attribute | Mode | Purpose |
|-----------|------|---------|
| `client_id` | GUI or `DIRECT` | Execution and rendering. |
| `plan_client_id` | `DIRECT` | A mirrored scene used for planning-time collision checks, so the GUI stays interactive during long `planner.plan()` calls. |

`sync_to_plan_client()` mirrors body poses and robot joint state into the plan client before each replan; `plan_body_id()` translates a GUI-side body ID to its plan-client counterpart.

### Key Attributes

| Attribute | Value | Explanation |
|-----------|-------|-------------|
| `camera_position` | `[0.1, -0.8, 0.7]` | Default semantic camera world position. |
| `camera_target` | `[0.1, 0.0, 0.5]` | Default camera look-at point. |
| `camera_up` | `[0, 0, 1]` | World Z-up. |
| `table_surface_height` | `~0.325` m | Z coordinate of the table top. |
| `table_x_range` | `(-0.4, 0.6)` | Workspace extent in X (shadows / free space). |
| `table_y_range` | `(-0.5, 0.5)` | Workspace extent in Y. |
| `_SAFE_TABLE_X_RANGE` | `(-0.1, 0.70)` | Reach-constrained spawn window in X. |
| `_SAFE_TABLE_Y_RANGE` | `(-0.40, 0.40)` | Reach-constrained spawn window in Y. |
| `_TABLE_PLACE_X_RANGE` | `(-0.20, 0.60)` | Unconstrained spawn window in X. |
| `_TABLE_PLACE_Y_RANGE` | `(-0.50, 0.50)` | Unconstrained spawn window in Y. |
| `_ROBOT_BASE_XY` | `(-0.4, 0.0)` | Franka Panda base position. |
| `_PANDA_REACH_RADIUS` | `0.65` m | Reach disk radius used by `constrain_to_reach`. |
| `use_uniform_grid` | `False` | When `True`, free-space generation uses the uniform-grid baseline. |
| `objects` | `Dict[str, ObjectInfo]` | All scene objects, including `"plane"`, `"table"`, `"robot"`. |

### Key Methods

| Method | Behavior |
|--------|----------|
| `get_camera_observation()` | Returns a `CameraObservation` built from a rendered observation (#P1 step 2): renders RGB + depth + segmentation with `ER_TINY_RENDERER` in **both** GUI and DIRECT mode, runs `perception.detect_objects_from_render()`, and derives boxels from the resulting AABB estimates. GUI mode additionally refreshes the ExampleBrowser panes via a display-only hardware render. |
| `detect_objects()` | Light detection path (#P1 step 2c): one TinyRenderer pass + `perception.detect_objects_from_render()`, no boxel/shadow generation. The pass is bracketed by `visualization.conceal_overlay_for_observation()` / `restore_overlay_after_observation()` (#P1 F19, 2026-08-23): the boxel visualizer's phantom AABB fills are visual-only bodies that TinyRenderer renders like any surface, so without concealment a GUI run's observation contained the debug overlay itself -- a fragment's own translucent box intercepted its own sense endpoints and an object's overlay hid the object from this render. Returns `(detections, rgb, raw depth buffer, seg mask)`. Used by `get_camera_observation()` and by `execution.refresh_object_aabbs()`, which re-poses registry OBJECT boxels from these estimates with rigid-size tracking. Undetected objects keep their last estimate -- unless (`check_lost=True`, #P1 step 3c, at handempty refresh sites) their believed region **renders observably empty** on every sense-grid slice: such objects are LOST and `execution.retire_lost_objects()` removes their boxel and shadow fragments (observation-backed, mirroring `clear_but_empty`; occluded regions are never claimed lost). |
| `generate_boxels(est_aabbs)` | Produces OBJECT + SHADOW `BoxelData` from `{name: (aabb_min, aabb_max)}` **perception estimates** (#P1 step 2). An object without an estimate gets no boxel — the structural mechanism that keeps hidden objects out of the planner's world. Iterates in spawn order (boxel order feeds grounding order). |
| `generate_free_space(known_boxels, visualize=False)` | Dispatches to `FreeSpaceGenerator` (octree) or `UniformGridGenerator` per `use_uniform_grid`. |
| `oracle_detect_objects(check_occlusion=True)` | Returns `(visible_names, all_poses)` via corner raycasting. **Harness ground truth only** since #P1 step 2 — feeds the Phase-1/Phase-4 eval checks and diagnostics, no longer the detection path. |
| `update_object_positions()` | Syncs `ObjectInfo` poses from live PyBullet state. |
| `set_uniform_cell_size(cell_size)` | Rebuilds the uniform-grid generator at a new cell size. |
| `annotate_free_space_surface(free_boxels)` | Tags table-contacting free boxels with `on_surface="table"`. |
| `sync_to_plan_client(held_body_id=None)` | Mirrors the scene into the plan client before replanning. |
| `step_simulation(num_steps=1)` | Steps the GUI physics client. |
| `reset(scene_config=None)` | Tears down and rebuilds the scene on both clients. |
| `close()` | Disconnects both PyBullet clients. |

---

## Scene Layout

The simulation uses a fixed coordinate frame. The robot sits at negative X and reaches across the table toward positive X.

```mermaid
graph LR
    subgraph workspace ["Workspace (top-down view)"]
        direction TB
        Robot["Franka Panda<br/>[-0.4, 0, 0]"]
        Table["Workspace<br/>X: [-0.4, 0.6]<br/>Y: [-0.5, 0.5]"]
        Camera["Camera<br/>[0.1, -0.8, 0.7]"]
    end
```

### Default Scene Objects

`default_scene()` creates a deterministic, hardcoded scene with no randomization:

**Occluders** -- 3 boxes, half-extents `[0.030, 0.030, 0.0375]` m (6 cm wide, 7.5 cm tall blocks; #P1 2026-08-20: narrowed from 7.5 cm cubes so a friction grasp clears the 0.08 m finger opening, height kept for unchanged shadows):

| Name | Position (X, Y) | Color |
|------|-----------------|-------|
| `red_object` | `(0.1, 0.2)` | Red |
| `green_object` | `(0.2, -0.1)` | Green |
| `orange_object` | `(0.0, -0.2)` | Orange |

**Targets** -- 4 boxes, half-extent `0.02` m (4 cm cubes):

| Name | Position (X, Y) | Color |
|------|-----------------|-------|
| `blue_target` | `(0.1, 0.4)` | Blue |
| `cyan_target` | `(0.2, 0.1)` | Cyan |
| `purple_target` | `(0.0, -0.1)` | Purple |
| `yellow_target` | `(0.3, -0.2)` | Yellow |

Objects are placed with their base on the table surface; the Z coordinate is `table_surface_height + half_height`. Object names and the 7-color `OBJECT_COLORS` palette (red, green, orange, blue, cyan, purple, yellow) are shared by all presets.

---

## Scene Setup (`_setup_scene`)

`_setup_scene()` is called once during construction:

1. **Load ground plane** -- `p.loadURDF("plane.urdf")`.
2. **Load table** -- the table is loaded with a Z offset; the surface height (`~0.325` m) is extracted from its AABB.
3. **Load Franka Panda** -- at `[-0.4, 0, 0]` with a fixed base; joints set to `REST_POSES`; gripper opened.
4. **Optional tray** -- if `scene_config.enable_tray`, a fixed-base tray is spawned (used by the find-and-tray-stack goal, audit #49).
5. **Create occluders, then targets** -- each via `p.createCollisionShape()` + `p.createMultiBody()`, supporting BOX, CYLINDER, and SPHERE shapes.
6. **Settle physics** -- 10 `p.stepSimulation()` steps.

---

## Scene Presets

Five preset scene factory functions are available, selected with the `--scene` CLI flag (`default`, `mixed`, `scalability`, `stack`, `random-pairs`).

### `default_scene()`

The deterministic hardcoded scene above -- 3 occluders, 4 targets, fixed positions. Used for development and debugging.

### `mixed_shapes_scene(seed=42)`

A demonstration scene with diverse object shapes: cylinders, boxes, and spheres at fixed positions. Exercises the spatial-reasoning pipeline on non-cubic geometry.

### `stack_scene(n_objects=3, seed=0, cube_half_extent=0.025)`

A scene with **no occluders** and `n_objects` identical 5 cm cubes (half-extent `0.025` m), used with `--goal stack`. Positions are randomized with `constrain_to_reach=True` (within the safe window intersected with the Panda reach disk) using seeded rejection sampling.

### `scalability_scene(n_occluders=3, n_targets=4, n_hidden=0, seed=0)`

A randomly generated scene for evaluation. All objects are boxes. #P1 (2026-08-20) resized them for friction grasping: occluders are tall narrow blocks (XY half-extent `uniform(0.025, 0.030)`, Z half-extent `uniform(0.050, 0.075)` -- 5-6 cm wide so they fit the 0.08 m gripper, 10-15 cm tall so occlusion improves), and target half-extents draw from `uniform(0.015, 0.020)` so the hidden-placement jitter window stays positive. (Pre-#P1: occluder cubes `uniform(0.030, 0.045)` -- up to 9 cm, over the gripper opening -- and targets `uniform(0.020, 0.028)`.) When `n_hidden > 0`, the first `n_hidden` targets are placed behind occluders via a raycast-verified hidden-position search (`_hidden_xy_positions`, audit #29). Seeded for reproducibility; note taller occluders cast longer shadows, so per-seed scenes and visibility statistics differ from thesis-era sweeps (re-baselined in CB#113).

### `random_pairs_scene(n_occluders=3, extra_distractors=0, seed=0)`

Wraps `scalability_scene`. The hidden-target count is drawn uniformly from `[1, n_occluders]` by the seeded RNG, and `constrain_to_reach=True` is forced. Total targets = hidden count + `extra_distractors`. The per-run hidden count varies with the seed; the same seed always reproduces the same scene.

---

## Camera Model

The system uses a fixed overhead camera for all perception and sensing. The camera never moves during a run.

| Parameter | Value |
|-----------|-------|
| Position | `[0.1, -0.8, 0.7]` |
| Target | `[0.1, 0.0, 0.5]` |
| Up vector | `[0, 0, 1]` |
| FOV | 60 degrees (vertical) |
| Resolution | 640 x 480 |
| Near plane | 0.01 m |
| Far plane | 5.0 m |

The view matrix is computed with `p.computeViewMatrix(eye, target, up)`; projection with `p.computeProjectionMatrixFOV()`. The GUI's separate ExampleBrowser debug camera is parameterized by yaw/pitch/distance constants (`_DEFAULT_DEBUG_VIS_*`) precomputed to approximate the semantic camera. The camera parameters drive `oracle_detect_objects()`, `ShadowCalculator`'s projection direction, and `sense_shadow_raycasting()`'s ray origins.

---

## Object Detection (#P1 step 2: rendered perception)

Since 2026-08-21 the detection path is **sim-grade real perception** (`perception.detect_objects_from_render()`), not the body-id oracle:

1. `get_camera_observation()` renders RGB + depth + instance segmentation with `p.getCameraImage(..., ER_TINY_RENDERER)` — the CPU rasterizer works identically on the GUI and DIRECT clients, so GUI twins and headless runs perceive bit-identical pixels (the audit-#56 DIRECT render-skip fast path is retired by design).
2. For each candidate body id (all scene objects except `plane`/`table`/`robot`) with at least `DETECTION_MIN_PIXELS = 6` segmentation pixels, the depth pixels are unprojected to a world-frame point cloud (canonical OpenGL inverse at pixel centres).
3. The cloud's AABB gets two **growth-only completion priors** for surfaces a single fixed camera cannot see: *support snap* (a bottom within 2 cm of the table extends down to it) and *square-footprint* (the shorter horizontal axis is extended away from the camera to match the longer one; the deliberately non-square tray is exempt).
4. Estimates land within ~1.3 mm of `p.getAABB` truth on the probe seeds (`tools/_probe_perception.py`); one observation costs ~180 ms render + ~7 ms detection.

An object below the pixel threshold is simply **not detected** — honest partial observability. Undetected objects appear nowhere in the observation, so their ground-truth poses cannot leak into planning through it.

### Oracle (harness ground truth)

`oracle_detect_objects()` still exists and still casts 8 corner rays per object (**visible** if any ray's first hit is that object). Since step 2 it serves only the eval harness: the Phase-1 settle sanity check, the Phase-4 hidden/visible split that defines the experiment, the F5 pre-flight's ground-truth target box, and diagnostics. It no longer feeds `get_camera_observation()`.

---

## Boxel Generation

`get_camera_observation()` orchestrates perception: it renders, runs `perception.detect_objects_from_render()`, then hands the estimated AABBs to `generate_boxels()`.

For each detected object, `generate_boxels()`:

1. Creates an OBJECT `BoxelData` from the **estimated** AABB (#P1 step 2 — no `p.getAABB` here).
2. Calls `ShadowCalculator` to compute shadow regions.
3. Marks the object boxel `is_occluder=True` if it produces shadows.

The result is a `List[BoxelData]` (object + shadow boxels) consumed by free-space generation and the `BoxelRegistry`. Free-space generation is triggered separately via `generate_free_space()` because it requires both object and shadow boxels as input -- see [Spatial Reasoning](Spatial_Reasoning).

---

## BoxelVisualizer

`visualization.py` provides `BoxelVisualizer` for debug drawing in the PyBullet GUI. It is **enabled by default** when running with the GUI (`draw_boxel_overlays=True`), and can be disabled with `--no-boxel-viz`.

| Method | Behavior |
|--------|----------|
| `draw_boxels(boxels, ...)` | Draws wireframe edges and semi-transparent phantom AABBs for a list of boxels. |
| `draw_registry(registry, ..., skip_free=True)` | Draws all boxels in a registry; skips free-space boxels by default. |
| `draw_boxel_data(bd, ...)` | Draws (and tracks) a single boxel for incremental update. |
| `remove_boxel_viz(boxel_id)` | Removes all visuals for one boxel ID. |
| `tracks_boxel(boxel_id)` | Whether any visual is still tracked for a boxel ID. |
| `clear_all()` | Removes all debug items and phantom bodies. |

**Color coding:** shadow boxels gray, free-space boxels cyan, occluder OBJECT boxels red, non-occluder OBJECT boxels blue. The `--show-free` flag includes free-space boxels in the overlay (`skip_free=False`); by default they are hidden to reduce clutter.

---

## Camera Calibration Tool

`tools/calibrate_debug_camera.py` is a one-shot utility that recomputes the GUI debug-camera constants (`_DEFAULT_DEBUG_VIS_*` in `boxel_env.py`). The ExampleBrowser GUI uses a yaw/pitch/distance camera, while the semantic camera uses an eye/target/up matrix. The tool grid-searches yaw/pitch to best match the two parameterizations and prints values to copy into `boxel_env.py`. It must be re-run whenever the semantic camera pose changes.

---

**See Also:**
- [Core Data Structures](Core_Data_Structures) -- `ObjectInfo`, `ObjectSpec`, `SceneConfig`, `CameraObservation`.
- [Spatial Reasoning](Spatial_Reasoning) -- Shadow calculation, free space, and cell merging triggered by this module.
- [Execution Pipeline](Execution_Pipeline) -- How the environment is used during plan execution.
- [Architecture Overview](Architecture_Overview) -- Where this module fits in the overall system.

---

[Back to Home](Home)
