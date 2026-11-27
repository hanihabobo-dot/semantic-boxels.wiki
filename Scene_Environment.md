[Back to Home](Home)

# Scene Environment

## Overview

The scene environment module (`world/boxel_env.py`) builds and runs the PyBullet simulation that the rest of the system works in. It creates the physical world (ground plane, table, Franka Panda, occluders, targets and an optional tray), holds the scene camera (fixed by default, the arm camera under `--eye arm`), and provides the perception interface that turns the camera's render into boxels. The `BoxelTestEnv` class is the central facade through which the [Execution Pipeline](Execution_Pipeline) interacts with the physics simulation. The same class can adopt a physics world that another program has already built, which is how the TAMPURA bridge runs the pipeline inside TAMPURA's find_dice task.

| File | Role |
|------|------|
| `world/boxel_env.py` | `BoxelTestEnv`: the two physics clients, scene construction, the camera and the perception interface. |
| `world/world_scenes.py` | `ObjectShape`, `ObjectSpec`, `SceneConfig`, `OBJECT_COLORS` and the five scene presets. |
| `world/world_placement.py` | `WorldPlacement`, the class `BoxelTestEnv` derives from: random, reach-checked and hidden-target placement. |
| `world/world_setup.py` | The world stages of an episode: `partition_extent`, `build_world`, `first_observation`, `build_registry`. |
| `pipeline_args.py` | `parse_pipeline_args`, the pipeline's command line, and the rules applied after parsing. |
| `sensing/perception.py` | Object detection from the rendered camera image; the sense-grid geometry that sensing and the blocker census share. |
| `console/visualization.py` | `BoxelVisualizer`, the GUI debug overlay, and its concealment during observations. |
| `world/world_eye.py` | Text snapshots of the world, the belief and the camera view; the optional camera PNGs. |
| `sensing/observe_views.py`, `acting/robot_utils.py` | The wrist camera and the observation configurations of the M8 model tweak (pose-gated pick, view-clear sense configurations and the wrist-camera `observe` action; `--m8`, on by default), and the camera poses of the look action. |
| `sensing/arm_eye.py` | The `--eye arm` mode: the arm camera as the scene camera (see Camera Model and [Look and Arm Camera](Look_and_Arm_Camera)). |
| `tampura_bridge/env_adapter.py`, `tampura_bridge/task_spec.py` | `TampuraWorldEnv`, the adopted find_dice world, and the task inputs the bridge declares for it. |
| `tampura_bridge/camera_overlay.py`, `tools/camera_view.ps1` | The camera window of `run tampura -Draw cameras` (see Camera Images and the World Eye). |
| `tools/calibrate_debug_camera.py` | Recomputes the GUI debug-camera constants. |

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
    window_width=1280, window_height=720,
    adopt_client=None,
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
| `window_width` / `window_height` | `1280` / `720` | Size of the GUI window in pixels. At 720 the window shows all three camera panes (RGB, depth, segmentation mask) in full. A size in the environment variable `SB_GUI_WINDOW` (`<width>x<height>`, set by `run.ps1` for the split of the screen) replaces both; every camera image keeps its own size. |
| `adopt_client` | `None` | An existing physics client to adopt as the executing world instead of building one (see Adopting an Existing World). |

The constructor stores the camera parameters, connects the executing client (the GUI with mouse picking and the segmentation preview switched off, or `DIRECT`), resets it, sets gravity to -9.81 m/s^2 along z, switches real-time simulation off and adds the `pybullet_data` search path. With the `solver_iters` slip fix on (a default), it sets `robot_utils.SOLVER_ITERATIONS` (200) contact-solver iterations per step on the executing client, and `reset()` sets them again after its `resetSimulation`; with `force_hold` on, `_setup_scene` couples the two finger joints with a `JOINT_GEAR` constraint on that client (see **Slip fixes** in [Execution Pipeline](Execution_Pipeline)). It then opens the plan client (always `DIRECT`) with the same set-up, calls `_setup_scene()` and creates the helper modules. If scene construction raises, the clients it opened are disconnected before the exception propagates.

| Helper | Built with |
|--------|------------|
| `ShadowCalculator` | The camera position, the table surface height, `table_x_range` and `table_y_range`. |
| `FreeSpaceGenerator` | The table surface height, `_SAFE_TABLE_X_RANGE` and `_SAFE_TABLE_Y_RANGE`. |
| `UniformGridGenerator` | The same arguments with `cell_size=0.05`; `set_uniform_cell_size()` rebuilds it. |
| `BoxelVisualizer` | `phantoms=True`; `False` draws debug lines and labels only (see **BoxelVisualizer** below). |

The free-space generators use the safe window rather than the wider shadow workspace, so no free cell overhangs the physical table edge.

Closing the GUI window in the middle of an episode leaves PyBullet's GUI client busy-waiting at full CPU. End a GUI run with Ctrl-C; the `run` launcher (`run.ps1`) also watches the window and ends the process if it closes.

### Dual PyBullet Clients

`BoxelTestEnv` maintains **two** PyBullet connections:

| Attribute | Mode | Purpose |
|-----------|------|---------|
| `client_id` | GUI or `DIRECT` | Execution and rendering. |
| `plan_client_id` | `DIRECT` | A twin of the scene used for planning-time work: IK, RRT-Connect, collision checks and the observation-configuration renders of M8. The GUI stays interactive during long `planner.plan()` calls, and the visible arm is never teleported by the planner. |

Body IDs differ between the clients. `_mirror_load_urdf()` and `_mirror_spawn_object()` create each body in both clients and record the pair in `_gui_to_plan`; `plan_body_id(gui_id)` translates at the planner boundary and raises `KeyError` for a body that exists only in the executing client.

`sync_to_plan_client(held_body_id=None, registry=None)` poses the twin. The pipeline calls it with the `registry` before every `planner.plan()` call and after any observation that changes the belief, so the motion planner's collision world is the belief, not the simulator:

- **The robot:** its base pose and every joint position and velocity are copied from the executing robot.
- **The plane, the table and the tray:** their true poses (static bodies known at design time).
- **The held body:** the end effector's position.
- **Every other body:** the center of its registry boxel, upright. A body with no boxel (a hidden target the robot has not seen, a retired lost object) is parked at `_PLAN_CLIENT_PARK = [5.0, 5.0, -5.0]`, so the planner cannot avoid what the robot does not know is there.

Without `registry`, every body takes its simulator pose; probes and tools that have no belief use that form.

### Adopting an Existing World

With `adopt_client=<client id>` the env adopts a physics world that already exists. It opens no executing client of its own (only the plan twin), never calls `resetSimulation` or `setGravity` on the adopted client, and never runs `_setup_scene()`; the caller does the world's physics set-up. A subclass implements `_adopt_scene()`: it fills `objects` from its own name-to-id table (`plane`, `table` and `robot` by those names), sets the table height and the table and safe workspace ranges, and builds the plan twin with the plan-client-only helpers `_plan_load_urdf()` and `_plan_register_twin()` (the mirror helpers would add a second copy of each body to the adopted world). `_finish_adoption()` then checks that the adopted client's body count is unchanged and that the executing robot and its twin resolve by name to the same `RobotModel`, which it installs for the process. `close()` disconnects only the plan twin; the adopted client belongs to the caller.

Three attributes carry the adopted scene's task inputs and are `None` in our own scenes:

| Attribute | Meaning when set |
|-----------|------------------|
| `shadow_raycast_client` | The client every shadow cast hits. Before each cast the plan twin is posed from the OBJECT boxels known at that moment (boxel-less bodies parked), so no ray reaches the executing world. `None` casts against the default client. |
| `pick_contact_floor` | The lowest pinch contact above the table, in meters. `None` keeps the 35 mm finger-tip depth of `acting/execution.py`. |
| `reach_envelope` | The arm's reach as (flat limit, sphere center world z, sphere radius). `None` keeps `planning/streams.py`'s `REACH_LIMIT_M`, `REACH_SPHERE_CENTER_Z_WORLD` and `REACH_SPHERE_R_M` (0.80 m, 0.066 m, 0.815 m). |

The bridge's subclass is `TampuraWorldEnv`, described under TAMPURA find_dice Scenes. `tampura_bridge/tests/test_b3_parameterisation.py` has a test subclass that adopts a world built from one of our own scenes.

### Key Attributes

| Attribute | Value | Explanation |
|-----------|-------|-------------|
| `camera_position` | `[0.1, -0.8, 0.7]` | Default semantic camera world position (the fixed camera). With `--eye arm` this and the other camera attributes hold the arm camera, set from the arm's current joints before every render (see Camera Model). |
| `camera_target` | `[0.1, 0.0, 0.5]` | Default camera look-at point. |
| `camera_up` | `[0, 0, 1]` | World Z-up. |
| `table_surface_height` | `0.325` m | Z coordinate of the table top. |
| `table_x_range` | `(-0.4, 0.6)` | Logical workspace in X. The shadow calculator clips shadows to it; it extends back to the robot's base so near-field shadow volumes behind occluders stay covered. |
| `table_y_range` | `(-0.5, 0.5)` | Logical workspace in Y. |
| `_SAFE_TABLE_X_RANGE` | `(-0.1, 0.70)` | Reach-constrained window in X: the free-space workspace, the window of the `on_surface` test, and, inset by 0.10 m, the spawn window when `constrain_to_reach` is set. |
| `_SAFE_TABLE_Y_RANGE` | `(-0.40, 0.40)` | The same window in Y. |
| `_TABLE_PLACE_X_RANGE` | `(-0.20, 0.60)` | Spawn window in X without the reach constraint. No preset uses it. |
| `_TABLE_PLACE_Y_RANGE` | `(-0.50, 0.50)` | Spawn window in Y without the reach constraint. |
| `_ROBOT_BASE_XY` | `(-0.4, 0.0)` | Franka Panda base position. |
| `_PANDA_REACH_RADIUS` | `0.65` m | Reach disk radius used by `constrain_to_reach` and the reach check of the chosen positions. |
| `use_uniform_grid` | `False` | When `True`, free-space generation uses the uniform-grid baseline. |
| `plan_robot_id` | | Body ID of the Panda in the plan client. |
| `shadow_raycast_client`, `pick_contact_floor`, `reach_envelope` | `None` | Task inputs of an adopted scene (see Adopting an Existing World). |
| `objects` | `Dict[str, ObjectInfo]` | All scene objects, including `"plane"`, `"table"`, `"robot"` and, when a tray is spawned, `"tray"`. |

### Key Methods

| Method | Behavior |
|--------|----------|
| `get_camera_observation()` | Renders the scene camera (the fixed camera, or the arm camera under `--eye arm`) and returns a `CameraObservation`: `rgb_image`, `depth_image` (meters), `seg_mask`, the names of the detected objects, their estimated centers (identity orientation), and the OBJECT and SHADOW boxels built from the estimates. The render uses `ER_TINY_RENDERER` in both GUI and `DIRECT` mode. In the GUI a display-only hardware render is made first, with the overlay's bodies out of view; PyBullet copies every camera render into the window's camera panes, so the panes end on the TinyRenderer image. |
| `detect_objects()` | The light detection path: one TinyRenderer pass plus `perception.detect_objects_from_render()`, with no boxel or shadow generation. It returns `(detections, rgb, raw depth buffer, seg mask)`. The pass is bracketed by `visualization.conceal_overlay_for_observation()` and `restore_overlay_after_observation()`, so the GUI's debug overlay never appears in the image (see BoxelVisualizer). Its callers include the first observation, the sense, the blocker census, the refresh after actions, the release check, the world-integrity monitor and the eye snapshots. |
| `generate_boxels(est_aabbs)` | Produces OBJECT and SHADOW `BoxelData` from `{name: (aabb_min, aabb_max)}` **perception estimates**. An object without an estimate gets no boxel, which keeps hidden objects out of the planner's world. Objects are visited in spawn order (boxel order feeds grounding order). |
| `generate_free_space(known_boxels, visualize=False)` | Dispatches to `FreeSpaceGenerator` (octree) or `UniformGridGenerator` per `use_uniform_grid`. |
| `oracle_detect_objects(check_occlusion=True, physics_client=None)` | Returns `(visible_names, all_poses)` via corner raycasting. **Harness ground truth only**; see Oracle (Harness Ground Truth). |
| `update_object_positions()` | Syncs `ObjectInfo` poses from live PyBullet state. |
| `set_uniform_cell_size(cell_size)` | Rebuilds the uniform-grid generator at a new cell size. |
| `annotate_free_space_surface(free_boxels)` | Tags free boxels that rest on the table with `on_surface="table"`: the bottom lies within 0.01 m of the table top and the XY center lies inside the safe window. |
| `sync_to_plan_client(held_body_id=None, registry=None)` | Poses the plan client before replanning (see Dual PyBullet Clients). |
| `plan_body_id(gui_id)` | Translates an executing-client body ID to the plan-client ID. |
| `refresh_debug_camera_views()` | GUI only: one hardware-OpenGL render of the scene camera so the window's three camera panes (RGB, depth, segmentation mask) update; they show the fixed camera, or the arm camera under `--eye arm`. The boxel overlay's bodies are put out of view for the render, as for every observation, so the panes show only what the robot's camera sees. It is called once when the env opens its own window (so the panes do not start empty), after each planner call, after each executed action, and by `world/world_eye.py` after its window screenshot. With the browser page the panes are off and the same render is handed to the page. |
| `step_simulation(num_steps=1)` | Steps the executing client (and ticks the world telemetry recorder). |
| `reset(scene_config=None)` | Tears down and rebuilds the scene on both clients. An adopting subclass can refuse it. |
| `close()` | Disconnects the plan client and, unless the world was adopted, the executing client. |

**Refresh and lost objects.** `execution.refresh_object_aabbs()` re-poses registry OBJECT boxels from the estimates of a fresh `detect_objects()` pass, with rigid-size tracking: an object's extents are the per-axis maximum over its observations, and a refresh moves that known-size box (centered on the estimate in XY, anchored at the estimate's top in Z). An object that is not detected keeps its last estimate, unless the caller passes `check_lost=True` (the sense handler, the world-integrity monitor and the failed-pick and transit-loss paths) and the object's believed region renders observably empty on every sense-grid slice. Such an object is lost, and `execution.retire_lost_objects()` removes its boxel; each of its shadow fragments is removed when the render shows it empty and kept as an unknown region when something still stands in front of it. A region that is occluded is never claimed empty.

---

## Scene Layout

The simulation uses a fixed coordinate frame. The robot sits at negative X and reaches across the table toward positive X. The table mesh (`table/table.urdf`) is centered at `[0.5, 0]` and spans about X in [-0.25, 1.25] and Y in [-0.50, 0.50]; the Panda stands on the floor at `[-0.4, 0, 0]`, about 0.15 m beyond the table's -X edge, and the table top is 0.325 m above the floor.

```mermaid
graph LR
    subgraph workspace ["Workspace (top-down view)"]
        direction TB
        Robot["Franka Panda<br/>[-0.4, 0, 0]"]
        Table["Shadow workspace<br/>X: [-0.4, 0.6]<br/>Y: [-0.5, 0.5]"]
        Camera["Camera<br/>[0.1, -0.8, 0.7]"]
    end
```

### Default Scene Objects

`default_scene()` creates a deterministic, hardcoded scene with no randomization:

**Occluders**: 3 boxes, half-extents `[0.030, 0.030, 0.0375]` m (6 cm wide, 7.5 cm tall blocks, mass 0.5 kg). At 6 cm wide a friction grasp clears the Panda's 0.08 m maximum finger opening with 1 cm to spare per finger.

| Name | Position (X, Y) | Color |
|------|-----------------|-------|
| `red_object` | `(0.1, 0.2)` | Red |
| `green_object` | `(0.2, -0.1)` | Green |
| `orange_object` | `(0.0, -0.2)` | Orange |

**Targets**: 4 boxes, half-extent `0.02` m (4 cm cubes, mass 0.1 kg).

| Name | Position (X, Y) | Color |
|------|-----------------|-------|
| `blue_object` | `(0.1, 0.4)` | Blue |
| `cyan_object` | `(0.2, 0.1)` | Cyan |
| `purple_object` | `(0.0, -0.1)` | Purple |
| `yellow_object` | `(0.3, -0.2)` | Yellow |

Objects are placed with their base on the table surface; the Z coordinate is `table_surface_height + half_height`. Object names and the 7-color `OBJECT_COLORS` palette (red, green, orange, blue, cyan, purple, yellow) are shared by all presets. Every spawned object has lateral friction 1.0 (the `ObjectSpec` default). Occluders are registered with `is_visible=True, is_occluder=True`, targets with `is_visible=False, is_occluder=False`; `oracle_detect_objects()` updates `is_visible`.

---

## Scene Setup (`_setup_scene`)

`_setup_scene()` builds the executing world and its plan twin once during construction:

1. **Load the ground plane**: `plane.urdf` at the origin, in both clients.
2. **Load the table**: `table/table.urdf` with a fixed base at `[0.5, 0, -0.3]`. The surface height is the URDF's 0.625 m top plus the -0.3 m offset, 0.325 m. The logical workspace ranges `table_x_range` and `table_y_range` are set here.
3. **Load the Franka Panda**: `franka_panda/panda.urdf` at `[-0.4, 0, 0]` with a fixed base. The robot model (arm joints, finger joints, end-effector link, gripper links) is resolved by joint and link name and installed with `robot_utils.use_robot_model()`; for this URDF it must equal `PANDA_PYBULLET_DATA` (arm joints 0 to 6, finger joints 9 and 10, end effector link 11). Both finger links get lateral friction 1.2 in the executing client: the grasp is held by pad friction alone, and against an object friction of 1.0 Bullet's multiplicative combination gives a coefficient of 1.2 at the contact. Both finger joints are reset to 0.04 m (open) in the executing and the plan client, because the URDF's prismatic fingers load closed.
4. **Optional tray**: if `scene_config.enable_tray`, a fixed-base tray (`tray/traybox.urdf`, scale 0.4, about 0.24 x 0.24 m with 3 cm walls) is spawned at `(-0.130, 0.380)`, registered as `"tray"` with `is_tray=True` and no occluder role. It is the support of the find-and-tray-stack goal, which enables it automatically. Random placement reserves its footprint.
5. **Create occluders, then targets**: each body is created in both clients with `p.createCollisionShape()` and `p.createMultiBody()`, supporting BOX, CYLINDER and SPHERE shapes.
6. **Settle physics**: 10 `p.stepSimulation()` steps, then `update_object_positions()`. `build_world()` (`world/world_setup.py`) runs 50 further steps (about 0.2 s at 240 Hz) before the first observation.

---

## Scene Presets

Five preset scene factory functions are available (defined in `world/world_scenes.py`, with `SceneConfig` and `ObjectSpec`; `world/boxel_env.py` re-exports them), selected with the `--scene` CLI flag (`default`, `mixed`, `scalability`, `stack`, `random-pairs`). Every preset object is narrower than the Panda's 0.08 m finger opening.

### `default_scene()`

The deterministic hardcoded scene above: 3 occluders, 4 targets, fixed positions. Used for development and debugging. `--seed` does not change its layout.

### `mixed_shapes_scene(seed=42)`

A demonstration scene with diverse object shapes at fixed positions. It exercises the spatial-reasoning pipeline on non-cubic geometry. The `seed` argument is stored in the config, but with fixed positions it does not change the layout. All positions lie 0.81 to 1.12 m from the robot base, outside the 0.65 m reach disk.

| Role | Name | Shape and size | Position (X, Y) |
|------|------|----------------|-----------------|
| Occluder | `red_object` | Cylinder, radius 0.03, half-height 0.075 | `(0.5, 0.2)` |
| Occluder | `orange_object` | Box, half-extents `[0.03, 0.03, 0.075]` | `(0.6, -0.1)` |
| Occluder | `purple_object` | Cylinder, radius 0.035, half-height 0.06 | `(0.4, -0.2)` |
| Target | `blue_object` | Box, half-extents `[0.025, 0.025, 0.025]` | `(0.5, 0.4)` |
| Target | `cyan_object` | Cylinder, radius 0.02, half-height 0.03 | `(0.6, 0.1)` |
| Target | `green_object` | Sphere, radius 0.025 | `(0.4, -0.1)` |
| Target | `yellow_object` | Box, half-extents `[0.02, 0.02, 0.03]` | `(0.7, -0.2)` |

### `stack_scene(n_objects=3, seed=0, cube_half_extent=0.025)`

A scene with **no occluders** and `n_objects` identical 5 cm cubes (half-extent `0.025` m, mass 0.2 kg), used with `--goal stack`. Identical cubes make every stack flat on flat, so the release height follows from a single half-extent. Every cube is a pick candidate and a support candidate. Positions are randomized with `constrain_to_reach=True` using seeded rejection sampling (see Random Placement). The cubes are named `<color>_object`, with a suffix `_2` from the eighth cube on and `_3` from the fifteenth.

### `scalability_scene(n_occluders=3, n_targets=4, n_hidden=0, seed=0)`

A randomly generated scene for evaluation. All objects are boxes.

- **Occluders** are tall narrow blocks: XY half-extent `uniform(0.025, 0.030)` (5 to 6 cm wide, so they fit the gripper) and Z half-extent `uniform(0.050, 0.075)` (10 to 15 cm tall, which makes them cast long shadows from the fixed camera). Mass 0.5 kg.
- **Targets** are cubes with half-extent `uniform(0.015, 0.020)` (3 to 4 cm), always smaller than an occluder's half-width, so the lateral jitter window of the hidden placement stays positive. Mass 0.1 kg.
- **Names and colors** follow the palette in index order, occluders first, then targets; a repeated color gets a suffix `_2`, `_3`.
- **Reach:** the config sets `constrain_to_reach=True`, so every object spawns inside the safe window and the Panda's reach disk (see Random Placement).
- **Hidden targets:** `n_hidden` is capped at `n_targets` and needs at least one occluder (`ValueError` otherwise). The first `n_hidden` targets are placed behind occluders (see Hidden-Target Placement).

The scene is seeded for reproducibility: the same arguments always produce the same layout.

### `random_pairs_scene(n_occluders=3, extra_distractors=0, seed=0)`

Wraps `scalability_scene`. The hidden-target count is drawn uniformly from `[1, n_occluders]` by `numpy.random.RandomState(seed)`, and `constrain_to_reach=True` is forced. Total targets = hidden count + `extra_distractors` (visible targets). The per-run hidden count varies with the seed; the same seed always reproduces the same scene. `n_occluders` must be at least 1 and `extra_distractors` at least 0.

### Declared Target Size

`SceneConfig.target_extent` is the upper bound (m) on a target's largest full extent, the size the agent may know of a target before it sees it. `build_world()` counts every target at this bound, and every occluder at its own size, when it sets `auto_cell` (the uniform cell and, without `--min-boxel-size`, the semantic leaf floor: the largest extent plus 0.01 m, through `partition_extent()` in `world/world_setup.py`). The presets declare `default_scene` 0.04, `mixed_shapes_scene` 0.06 and `scalability_scene` 0.040 (twice the largest target half-extent of 0.020; `random_pairs_scene` inherits it). A scene without occluders (`stack_scene`, or `scalability_scene` with `n_occluders=0`) declares none, since every target is in view, and each target counts its own size. The bridge's env passes no scene config and keeps its `task_spec` class sizes (`tests/test_partition_extent.py`).

### Random Placement

Scenes without fixed positions (`scalability`, `random-pairs`, `stack`) draw them, through the `WorldPlacement` methods (`world/world_placement.py`) that `_create_occluders()` and `_create_targets()` call, with `numpy.random.RandomState(seed)` for the occluders and `seed + 1000` for the targets:

- **Window:** with `constrain_to_reach=True` (all three presets) positions lie in the safe window inset by 0.10 m, X in [0.0, 0.60] and Y in [-0.30, 0.30], and within 0.65 m of the robot base. The reach disk ends the usable region at X = 0.25 on the center line. Without the constraint the window is `_TABLE_PLACE_*` inset by 0.10 m; only a hand-built `SceneConfig` does that.
- **Spacing:** at least 0.15 m center to center between spawned objects and from reserved positions (the occluders, the tray, the hidden targets already placed). The 0.10 m edge inset is independent of the spacing.
- **Budget:** 400 rejection-sampling attempts per requested object, pooled over the call. When the budget runs out a `RuntimeError` ("Could not place ...") is raised; there is no silent fallback.
- **Reach check:** with `constrain_to_reach`, the chosen occluder positions and then the chosen target positions are checked before their bodies are created, and a `RuntimeError` is raised when any lies outside the reach disk. It backstops caller-supplied positions.

### Hidden-Target Placement

`_hidden_xy_positions()` places the first `n_hidden` targets so that the fixed camera cannot see them. Placement runs during scene construction, so it uses the fixed camera in every `--eye` mode. For each target, candidates are drawn until one passes:

1. Pick a random occluder (a fresh draw for every candidate) and take the horizontal direction from the camera through the occluder.
2. Sample a candidate behind the occluder along that direction: distance occluder half-width + target half-width + 5 mm plus a random offset of up to the occluder's half-width, with lateral jitter bounded by the occluder's half-width minus the target's half-width and 5 mm.
3. Reject candidates outside the placement window or the reach disk, closer than the physical-overlap distance to any occluder, or closer than 0.10 m to a reserved point or an earlier hidden target.
4. Verify with PyBullet raycasts: 8 rays from the camera to the 8 corners of the prospective target (shrunk inward by 1 mm). The candidate is accepted only if every ray is intercepted by a non-background body. This is the same 8-corner criterion as `oracle_detect_objects()`, so the scene is self-consistent with the harness's visibility check.

The budget is 4000 candidates per target. When it runs out, `_create_targets()` raises `RuntimeError` with the seed and the counts; there is no fallback to random placement. Visible targets are placed afterwards by `_random_xy_positions()`, clear of the occluders, the tray and the hidden targets.

### Scene Flags

`parse_pipeline_args()` in `pipeline_args.py` defines the flags and applies the rules that tie them together (the scene promotions and the `random-pairs` checks below).

| Flag | Default | Effect |
|------|---------|--------|
| `--scene default\|mixed\|scalability\|stack\|random-pairs` | `default` | Scene preset. With `--goal holding`, `default` becomes `scalability` when `--n-hidden` is above 0 or `--n-occluders` or `--n-targets` is given on the command line; with `--goal stack`, `default` becomes `stack`. |
| `--n-occluders N` | `3` | Occluder count (`scalability`, `random-pairs`). |
| `--n-targets N` | `4` | Target count (`scalability` only). |
| `--n-hidden N` | `0` | Targets hidden from the camera at spawn (`scalability` only, with `--goal holding` or `find-and-tray-stack`). Capped at `--n-targets`; needs `--n-occluders` of at least 1. |
| `--n-extra-distractors N` | `0` | Visible targets added to the hidden ones (`random-pairs`). With `find-and-tray-stack` a value of 0 is raised to 1, because the goal needs a visible and a hidden target. |
| `--n-objects N` | `3` | Cube count of the stack scene; the scene gets the larger of `N` and `--stack-height`. |
| `--stack-height N` | `2` | Tower height for `--goal stack`. |
| `--seed N` | `0` | Seeds the scene placement and the process-wide `random` and `numpy` generators. It changes the layout of `scalability`, `random-pairs` and `stack` scenes only. `random-pairs` without `--seed` draws a fresh seed and prints it. |
| `--goal find-and-tray-stack` | | Enables the tray on whatever scene is selected. |
| `--no-gui` | off | Run headless. |
| `--no-boxel-viz` | off | Keep the GUI but skip the boxel overlay. |
| `--show-free` | off | Include free-space boxels in the overlay. |
| `--allow-unwinnable` | off | Inspection mode: the pre-flight's role check of a find-and-tray-stack scene warns instead of stopping, so the run opens on the scene. Goal formation in `main()` applies the same rule and still ends the run with an error when a role is missing. Scene-construction failures always stop the run. |
| `--save-screenshots on\|off` | `off` | Save the eye's camera PNGs (see Camera Images and the World Eye). |
| `--eye fixed\|arm` | `fixed` | The scene camera: the fixed camera, or the arm camera for every image (see Camera Model). `arm` needs `--look boxel` or `--look centred`. |
| `--eye-start-joints a,b,...` | empty | With `--eye arm`, the arm's start configuration (one angle per arm joint, radians), which is also `q_home`. Empty takes the caller's home joints (find_dice: TAMPURA's `DEFAULT_ARM_POS`), else `arm_eye.TAMPURA_HOME_JOINTS`. |
| `--look off\|on\|boxel\|centred` | `off` | Replace the sense and observe actions by one look action (needs `--m8 on`; `on` is `boxel`). See [Look and Arm Camera](Look_and_Arm_Camera). |

`--scene random-pairs` rejects `--n-hidden` and `--n-targets` (the hidden count comes from the seed) and needs `--goal holding` or `find-and-tray-stack`. The `run boxels` launcher uses `--scene random-pairs --seed 0 --goal holding --n-occluders 2` unless told otherwise. The curated console's header names the scene, the seed and the object counts in the form `<scene> seed <n>, <k> occluders, <m> targets, <h> hidden`.

### Pre-flight

Before the GUI opens, `test_full_pipeline.py` builds the scene once headless (a `DIRECT` `BoxelTestEnv`). Scene construction is deterministic in the seed, so this checks the exact scene the real run builds a moment later. A scene that cannot be built (`Could not place ...`, a spawn outside the reach disk), or a find-and-tray-stack scene without at least one visible and one hidden target, ends the run with `[pre-flight] seed N rejected: ...`. The seed on the command line is the seed that runs; no re-rolling of any kind happens. After the settle (and, under `--eye arm`, after the arm camera is installed, so the rays start at the arm camera), `build_world()` runs one oracle pass on scenes that request hidden targets and prints whether the guarantee holds; a mismatch is a warning and the run continues.

---

## TAMPURA find_dice Scenes

The `tampura_bridge/` package runs the pipeline inside TAMPURA's find_dice task. `run_bridge_on_finddice.py --global-seed N` seeds the process as TAMPURA's own runner does, lets TAMPURA build its world, and hands that world to `TampuraWorldEnv` (`tampura_bridge/env_adapter.py`), a `BoxelTestEnv` subclass that adopts TAMPURA's executing client. `run tampura -Seed N` starts it from the launcher (`-Headless` for no GUI). The driver also takes `--look` (default `boxel`), `--eye` (default `arm`) and `--interior-regions` (default `on`) (the launcher's `-Look` and `-Eye`); see Camera Model and [Look and Arm Camera](Look_and_Arm_Camera).

### The Scenes

A find_dice scene has one die and one or more upside-down YCB cups (`a_cups_ud` to `e_cups_ud`) on a table whose top is at z = 0. Their generator samples the cup centres at x in [0.3, 0.7] and y in [-0.4, 0.4] and puts the die at a cup's pose (`docs/PAPER_AUDIT.txt`, BF#64, citing `env_generator.py`); the repository's code reads no such extents, only the shortened table of `get_shortened_table_dims` (see What the Adapter Declares). The die sits under one of the cups in every layout. TAMPURA ships exactly three scene files. After the global seed is set it picks one with `random.choice` over the listing of its `problems/` directory, so the scene depends on the seed and on the order in which the file system lists that directory.

| Scene file id | Contents | Die | Campaign seeds that load it |
|---------------|----------|-----|-----------------------------|
| `1747173590` | Die and 4 cups | Under `d_cups_ud`, 1.5 cm off its center point | 5, 6, 10, 17, 19 |
| `1747173591` | Die and 1 cup | At the center point of `d_cups_ud` | 0, 7, 9, 11, 12, 13, 16 |
| `1747173593` | Die and 4 cups | At the center point of `e_cups_ud` | 1, 2, 3, 4, 8, 14, 15, 18 |

The last column is `SCENE_MAP` in `tools/bridge_gates.py`, which pins the scene each of the 20 seeds (0 to 19) of the bridge's evaluation campaign must load. It is the map of the cluster, whose directory lists `[1747173593, 1747173591, 1747173590]`. The laptop lists `[1747173590, 1747173591, 1747173593]`, so a seed draws the same list index on both machines but a different file; `SCENE_MAP_LAPTOP_2026_05_26` records the laptop's mapping of the 2026-05-26 run, and the two maps agree only for the seven seeds of `1747173591`. A scene file is named `<id>.<fraction>.json` (for example `1747173593.826745.json`); the pin is compared with the file name the loaded scene reports.

The driver learns the scene from the one log line TAMPURA writes when it loads it (`Loading scene from <file>`) and reads nothing else of the file. A headless run whose loaded scene differs from the pinned one stops with an error. A GUI run (`--vis 1`) or a run with `--allow-g19-mismatch 1` goes on with the scene its machine gave the seed; it is for watching or diagnosis, is never scored, and the run ledger records the mismatch.

### Generated Scenes

TAMPURA's own generator, `tampura_environments/find_dice/env_generator.py` (a file of TAMPURA's package, not of this repository), makes further scenes. `tools/gen_find_dice_scenes.py` runs it unmodified as a script in a scratch working directory, with `random` and `numpy.random` seeded with the scene's seed, so scene `s` is the first scene their generator accepts after `random.seed(s)`; it never writes into their tree. Every seed's first accepted scene is kept, none is filtered or replaced, and a seed whose generator produces nothing within the timeout is listed as such. `tampura_bridge/gen_scenes/find_dice/` holds 240 scenes, seeds 100 to 339 (`find_dice_gen_s<seed>.json`), and `manifest.json`, which lists the generator's path, sha256 and TAMPURA commit and, per seed, the scene file with its sha256, the categories, the cup count and the generation time. The scenes have one to five cups (42, 45, 44, 53 and 56 scenes for one to five).

Their loader picks a random file of `tampura_environments/find_dice/problems` under the working directory, so an episode on a generated scene starts in a directory that holds only that scene and a link to their `env_configs/`; `run tampura -Seed N -Gen` and `tools/gen_scene_eval.py` both do this. The global seed of such an episode is the scene's seed. Gate G19 pins these seeds through the manifest: when the environment variable `BRIDGE_SCENE_MANIFEST` names it, `tools/bridge_gates.py` (`merge_scene_manifest`) adds its seeds to `SCENE_MAP`, and refuses a manifest that re-pins one of the campaign's twenty seeds.

### What the Adapter Declares

`TampuraWorldEnv` registers the bodies of TAMPURA's world and builds the plan twin in the plan client (a fresh `DIRECT` client) from TAMPURA's own construction functions: the table, the Panda URDF and one YCB body per task object. It points `shadow_raycast_client` at the twin and sets the scene inputs below. Their values live in `tampura_bridge/task_spec.py`, each with its source.

| Input | Value |
|-------|-------|
| Scene camera (the eye) | The view of TAMPURA's wrist camera at its home arm position (`DEFAULT_ARM_POS`): position `(0.179, 0.049, 0.588)`, looking forward and 51.5 degrees down (look-at point `(3.286, -0.170, -3.323)`), up +z, 640 x 480, vertical field of view 49.13 degrees (2 atan(240/525)), near 0.02 m, far 5.0 m. Rendered with our TinyRenderer path. It stands still for the whole episode. With `--eye arm` the bridge declares no fixed eye (the gate's camera matrices are empty, so only wrist renders at the hand's forward-kinematics pose pass); the arm camera replaces it (see Camera Model). |
| Cavities | `HOLLOW_CAVITY`: per cup class the footprint and height of its inner cavity (a cups 0.040 x 0.040 x 0.0537 m up to e cups 0.056 x 0.057 x 0.0624 m), from the collision meshes. It is set as `ObjectInfo.cavity` and read only with `--interior-regions on` (see [Look and Arm Camera](Look_and_Arm_Camera)). |
| Workspace window | X in [0.35, 0.74], Y in [-0.28, 0.34] (`WINDOW_X`, `WINDOW_Y`; marked provisional in `task_spec.py`). It plays the role of the safe window (`_SAFE_TABLE_X_RANGE`, `_SAFE_TABLE_Y_RANGE`): it bounds free space and placement. |
| Shadow table | `table_x_range` and `table_y_range` hold TAMPURA's shortened table (x 0.10 to 0.85, y -0.61 to 0.61, as `tools/_probe_b1p2_tampura.py` records it), read from `get_shortened_table_dims` in `tampura_environments/panda_utils/panda_env_utils.py` by `shadow_table_ranges()` in `env_adapter.py`. The shadow caster clips to it, as in our scenes it clips to the logical table while free space keeps the safe window. A cup that TAMPURA's generator places outside the window therefore still casts a shadow. |
| Table top | z = 0 (`TABLE_TOP_Z`). |
| Object sizes | `ObjectInfo.size` holds the class size, not an instance's: die about 17.6 x 17.3 x 17.8 mm, cups 57.6 to 76.7 mm wide and 62.5 to 71.9 mm tall (`CLASS_EXTENTS`). |
| Roles | The category `dice` is the target; every cup category is an occluder. Symbols are the category name when it occurs once in the scene, else `<category>_<k>` in scene order. |
| Pick contact floor | 13.2 mm (`PICK_CONTACT_FLOOR`): TAMPURA's fingertip reaches 11.2 mm below `panda_grasptarget` with the gripper pointing down, plus 2 mm clearance. The 35 mm default of our scenes would put the pinch above the 17.8 mm die. |
| Reach envelope | `None`: the pipeline's own values. |

The adapter's object table carries no pose, orientation or box of any body. Reading `ObjectInfo.position` raises, `oracle_detect_objects()` raises, `update_object_positions()` is a counted no-op and `reset()` raises, so nothing in the pipeline can read the adopted world's ground truth through the env. Their world has no ground plane, so the names `plane` and `table` both map to their table. The die's boxel exists only if perception registers it: `main()` runs with `oracle_phases=False` and the die as the named target.

TAMPURA's world never sets gravity and never steps physics, so before any step the bridge sets, on the adopted client, the same gravity (-9.81 m/s^2), time step (1/240 s), pad friction (1.2), object friction (1.0) and finger opening (0.04 m) as our scenes, plus each task body's class mass (die 5.2 g, cups 13 to 21 g) and inertia, and with the slip fixes that are on (`d9_setup`) the 200 solver iterations and the finger gear constraint. The bridge's plan, gates and measurements are in `docs/PAPER_AUDIT.txt` and `archive/tampura_bridge_plan_2026-10-25/` (a local record, not in the repository; see [Architecture Overview](Architecture_Overview#records-outside-the-repository)).

---

## Camera Model

The system has one scene camera, called the eye in the logs, which carries all perception of the table, the shadows and the sensing. `--eye` chooses what it is:

| `--eye` | The eye | Default |
|---------|---------|---------|
| `fixed` | A fixed camera that never moves during a run (Fixed Scene Camera). With M8 on, the hand's wrist camera is a second camera for `observe` (Wrist Camera). | yes |
| `arm` | No fixed camera. Every image comes from the camera on the arm's hand, where the arm stands (Arm Camera). Needs `--look boxel` or `--look centred`, because sense is the fixed camera's action. | |

`run boxels` takes `-Eye arm` together with `-Look boxel` or `-Look centred`. The mechanics of following the arm and of the look action are on [Look and Arm Camera](Look_and_Arm_Camera). `run tampura` has the look from a boxel and the arm camera by default.

### Fixed Scene Camera

The fixed scene camera is the eye of every run with `--eye fixed`. It never moves during a run. It looks along +y from the side of the table, 14 degrees below horizontal and 0.375 m above the table top.

| Parameter | Value |
|-----------|-------|
| Position | `[0.1, -0.8, 0.7]` |
| Target | `[0.1, 0.0, 0.5]` |
| Up vector | `[0, 0, 1]` |
| FOV | 60 degrees (vertical) |
| Resolution | 640 x 480 |
| Near plane | 0.01 m |
| Far plane | 5.0 m |

The view matrix is computed with `p.computeViewMatrix(eye, target, up)`; projection with `p.computeProjectionMatrixFOV()` at an aspect ratio of width over height. Raw depth-buffer values convert to meters with `far * near / (far - (far - near) * d)`.

The camera parameters drive:

- the observation render of `detect_objects()`;
- `ShadowCalculator`, which casts its shadow rays from the back corners of an object boxel along the direction from the camera position through each corner;
- `oracle_detect_objects()`, whose 8 corner rays start at the camera position;
- sensing: `execution.sense_shadow_from_render()` and the blocker census `execution.compute_shadow_blockers()` classify the shared sense grid against a render of this camera, and the render's matrices define the viewpoint.

Shadows, sensing and detection are computed from the scene camera and the wrist camera only. The GUI's own view is for the user: the debug camera is read only by `world/world_eye.py`, to save `eye_<k>_gui.png` (after which the scene camera is rendered again, so the camera panes end on the robot's image), and the hardware-OpenGL renders that keep the camera panes fresh draw the scene camera's view and are ignored by detection. Nothing rendered for the GUI reaches perception, the shadows or the planner.

The arm can hide parts of the scene from the fixed camera. M8 therefore judges a candidate sense configuration by rendering the plan twin from the eye: the configuration can serve a region only if the robot hides at most 5 % of every sense slice of it. With M8 on and `--sense-over-region on` (the default), a region is sensed from the target's pick configuration over it when the arm there keeps out of the view, and the pick follows from there.

### GUI Debug Camera

The GUI's separate ExampleBrowser camera is a yaw/pitch/distance camera. Its constants (`_DEFAULT_DEBUG_VIS_*`) were precomputed to match the semantic camera: target `[0.1, 0.0, 0.5]`, distance 0.8246 m, yaw 0.0, pitch -14.04 degrees. The constructor applies them whenever the semantic eye and target are the defaults, so the GUI window shows the scene from the viewpoint of the fixed semantic camera. The debug camera is set at construction only (`resetDebugVisualizerCamera` is called nowhere else), so under `--eye arm` nothing moves the main GUI view with the arm. `tools/calibrate_debug_camera.py` recomputes them (see Camera Calibration Tool).

### Wrist Camera

With M8 on (`--m8`, on by default) the hand carries a second camera (with `--eye fixed`; with `--eye arm` this camera is the eye, see Arm Camera). `robot_utils.WRIST_CAMERA_XYZ` and `WRIST_CAMERA_RPY` declare its mount on `panda_hand`, the pose of the `camera_frame` link in TAMPURA's Panda; our Panda has no such link, so both robots use this one declared mount. Its image is 640 x 480 with a vertical field of view of 49.13 degrees, near 0.02 m and far 5.0 m. Its pose at run time is the hand's forward kinematics times the mount.

The `observe` action uses it, and the plan twin renders it to decide which look configurations exist. The look configurations (`sensing/observe_views.py`) place the camera straight down over an object whose pose is uncertain, 0.20 or 0.30 m above its top, at wrist yaws of 0 and 90 degrees. A configuration is offered when inverse kinematics succeeds, the arm is collision-free, the whole believed box lies in the wrist image with 8 pixels to spare, and no point of a 3 x 3 x 3 lattice of the box is hidden by another body or by the robot; the plan twin is rendered to decide this. `execution.handle_observe_action()` takes one wrist render at the reached configuration, runs the same overlay concealment and `detect_objects_from_render()` with the square-footprint prior switched off (a straight-down view sees the whole footprint), and re-poses every registered object the render shows completely. It registers no new object and touches no shadow or free boxel.

### Arm Camera (`--eye arm`)

`sensing/arm_eye.py` makes the wrist camera the scene camera. There is no fixed camera in this mode: the first image, the regions and every check come from the arm camera, and nothing from the fixed camera reaches the planner.

| | `--eye fixed` | `--eye arm` |
|---|---------------|-------------|
| Pose | Constant: position `[0.1, -0.8, 0.7]`, target `[0.1, 0.0, 0.5]`, up `[0, 0, 1]` (find_dice: the declared eye of What the Adapter Declares). | The hand's forward kinematics times the declared wrist mount (`robot_utils.wrist_camera_pose`): position the camera origin, target one meter along its optical axis, up the negative image-down axis (`arm_eye.start_camera`). It changes with every arm motion. |
| Intrinsics | 640 x 480, vertical field of view 60 degrees, near 0.01 m, far 5.0 m. | 640 x 480, vertical field of view 49.13 degrees (focal length 525 px, principal point at the image center), near 0.02 m, far 5.0 m (`WRIST_CAMERA_*`). |
| Projection | `computeProjectionMatrixFOV` at aspect 640/480. | The same call with the arm camera's values. |

Set-up runs in three places. Before the world is touched, `modes_from_args()` in `test_full_pipeline.py` checks that `--eye arm` has a look and chooses the start configuration. `build_world()` in `world/world_setup.py` then places the arm, settles the physics and makes the arm camera the env's camera; `first_observation()` takes the first image and adds the regions it does not show:

1. **Start configuration.** The arm is placed at the start configuration before the physics settle, in the executing client and in the plan twin, and is held there (motor force 240). The configuration is `--eye-start-joints`, else the caller's home joints (find_dice passes TAMPURA's `DEFAULT_ARM_POS`), else `arm_eye.TAMPURA_HOME_JOINTS` (TAMPURA's home joints, also on our tabletop); `--eye-start-joints` that differ from the caller's home joints are refused. It is `q_home`, the place the arm starts from and returns to. A start configuration that touches a task body is refused. An adopted world is not moved: its arm already stands at home.
2. **First image.** After the settle the env's camera attributes take the arm camera at the start configuration (`use_start_view`), so the first `get_camera_observation()` is an arm-camera image. On find_dice the start configuration is TAMPURA's `DEFAULT_ARM_POS`, the arm position that defines the fixed eye (`task_spec.EYE_*`), so the first image is taken from that arm position.
3. **Following.** From the first image on, `follow_arm` makes every render of the env (observation, detection, the GUI panes, the world eye) take the arm camera at the arm's current joints first, and the shadow calculator's camera position follows it. The camera is proprioception (the hand's kinematics and a declared mount), never a read of a simulator object.
4. **The unseen part of the table.** The part of the safe window that the first image does not show (a cell counts as seen only when its whole volume up to the planner's hidden-target height lies in the image with 8 px to spare) joins the first scan as hidden-region boxels, so free space is made only where the image showed the table.
5. **Judgements.** The planner is given no camera position. No blocker census is made. A check after an action gives an absence verdict only for a believed box wholly in the frame, and a presence verdict only for a detection wholly in the frame (`arm_eye.in_frame`).

The planner's world, the hidden regions, the look action and the per-image rules are on [Look and Arm Camera](Look_and_Arm_Camera).

### GUI Panes in Each Mode

With the browser page (`--gui-page on`, next section) PyBullet's own panels are switched off, the three panes with them, and the page shows the pictures instead.

| GUI element | `--eye fixed` | `--eye arm` |
|-------------|---------------|-------------|
| The RGB, depth and segmentation mask panes (`refresh_debug_camera_views()`) | The fixed camera's view, without the overlay's bodies. | The arm camera's view, where the arm stands, without the overlay's bodies. |
| The main 3D window (debug camera) | Set at construction to the fixed camera's viewpoint (`_DEFAULT_DEBUG_VIS_*`). | Set at construction as well; nothing moves it with the arm. |
| `eye_<k>_camera.png` (with `--save-screenshots on`) | The fixed camera's image. | The arm camera's image. |
| `eye_<k>_gui.png` | The main window (read through the debug camera). | The main window (the debug camera does not follow the arm). |

In both modes the GUI's views never reach the planner: detection, shadows and sensing read the scene camera's own TinyRenderer renders.

A `run tampura` GUI run shows the same three panes in TAMPURA's window. Their window setup hides PyBullet's side panel; `tampura_bridge/gui_panes.py` switches it back on after their initialization (`show`) and off again before the driver renders its final overview (`hide`), whose two views are not the robot's. The module sets window flags only: it renders nothing, reads nothing and moves no body, and nothing is set in a headless run.

### Camera Images and the World Eye

`world/world_eye.py` records the camera's view for debugging. At the initial observation, every replan, before every executed action, at every sense and at the final state it writes one snapshot into the run directory:

- `eye.log` (readable) and `eye.jsonl` (for tooling): each object's true pose next to the believed one, the error in millimeters, the body that hides it from the camera, the shadow fragments, the belief, the planner's init facts, and an ASCII picture of the camera's segmentation mask. `tools/eye.py` lists the snapshots and re-renders one by index, plan, simulation step, wall time or tag.
- `eye_<k>_camera.png` (what the robot's camera sees) and, under the GUI, `eye_<k>_gui.png` (what the user sees). These are written only with `--save-screenshots on`, and a run with `BOXEL_EYE_IMAGES=0` in its environment (the cluster job scripts set it) never writes them. When images are off, no render is made only for an image, and `eye.jsonl` records `"images": []`.

**Camera window (`run tampura -Draw cameras`).** `tampura_bridge/camera_overlay.py` observes the TinyRenderer renders on the executing client and writes, per camera, `<camera>.png` (the RGB image, with the depth and segmentation images below it at half size) and `<camera>.json` (render count, plan, step, clock) into the run's `cameras` folder. `eye` is the render with the declared eye's matrices, `wrist` every other render on the executing client; the plan twin's test renders are not shown. `tools/camera_view.ps1` is a separate window that polls the folder and shows the latest pictures; the GUI also draws each camera's view volume as debug lines. The observer reads the render's result and nothing else: it creates, moves and steps no body and draws no random number, so a run with it and a run without it perceive and do the same. It is ignored without the GUI (`--vis 1`).

Ground truth is read in this module for logging only; nothing in it feeds the registry, the belief or the planner. `tools/prune_screenshots.ps1` deletes sim screenshots older than seven days (a dry run unless `-Apply`).

---

## Object Detection (Rendered Perception)

Detection is sim-grade real perception (`perception.detect_objects_from_render()`), not a body-ID oracle:

1. `detect_objects()` (which `get_camera_observation()` calls) renders RGB, depth and instance segmentation with `p.getCameraImage(..., ER_TINY_RENDERER)`. The CPU rasterizer behaves the same on the GUI and `DIRECT` clients, so a GUI run and its headless twin perceive the same pixels. One render costs about 0.2 s.
2. For each candidate body ID (all scene objects except `plane`/`table`/`robot`) with at least `DETECTION_MIN_PIXELS = 6` segmentation pixels, the depth pixels are unprojected to a world-frame point cloud (canonical OpenGL inverse at pixel centers).
3. The cloud's axis-aligned box gets completion priors for surfaces a single camera cannot see. The priors only enlarge the box:
   - **Square footprint:** scene objects are box-like with near-square footprints, but the face away from the camera is invisible, so the observed footprint is shrunk along the viewing direction. The shorter horizontal axis is extended, on the side pointing away from the camera, to match the longer one. The tray, which is deliberately not square, is exempt.
   - **Support:** the bottom of a resting object is never observed (the support cuts it, or a body in front hides the lower image rows), and nothing in this world floats. A bottom within 2 cm of the table (`DETECTION_SUPPORT_SNAP`) is extended down to it. A higher bottom is lowered onto the highest support under the footprint: another detection that overlaps at least a quarter of the footprint (`SUPPORT_FOOTPRINT_MIN_FRACTION`) and whose top is at most 2 cm above the bottom, so a stacked cube keeps its support; otherwise the table. A cloud whose top is more than 2 cm below the table top (a body that fell off) is left as observed.
4. **Yaw fit:** the cloud points within 3 mm of the highest point form the top face. With at least 30 of them, the minimum-area rectangle of their convex hull gives the object's yaw, the rectangle's center and its extents (along the yaw, across it, and the box height). A near-square rectangle (sides within 5 mm) has its yaw taken modulo a quarter turn, any other modulo a half turn. Fewer top-face points leave `yaw_valid` false. The fit feeds the object-fitted grasps of M9 (`--m9`).

Each `ObjectDetection` also carries `pixel_steps` (the world displacement of one column step and one row step at the cloud's central pixel) and `raw_xy_ext` (the horizontal extents before completion). When any model-tweak switch is on (`--m8`, `--m9`, `--m10`, `--pick-aperture-from-pose`), `sensing/pose_belief.py` turns these into a per-boxel `pose_radius`, the XY uncertainty of the center. With M8 on, the planner commits to a pick only when the radius is within the margin the believed extents allow (`obj_pose_known`); otherwise it observes first.

An object below the pixel threshold is simply **not detected**, which is honest partial observability. Undetected objects appear nowhere in the observation, so their ground-truth poses cannot reach planning through it.

`sensing/perception.py` also holds the grid of endpoints that the sense action and the blocker census share (`sense_ray_slices()`: one dense low slice with 12 mm spacing and two coarse 7 x 7 slices). Both classify it against a render of the fixed camera with `first_surface_interceptors()`, which compares the rendered first surface at each endpoint's pixel with the endpoint's depth, so they agree about what the camera sees.

### Oracle (Harness Ground Truth)

`oracle_detect_objects()` casts 8 corner rays per object from the camera to the corners of the object's `p.getAABB` box (**visible** if any ray's first hit is that object) and refreshes each `ObjectInfo`'s pose and `is_visible`. It serves only the evaluation harness and never feeds `get_camera_observation()`:

- the post-settle check that a scene requesting hidden targets has them;
- the hidden/visible split that defines the experiment (the target is drawn among the hidden targets);
- the role check of the find-and-tray-stack pre-flight;
- probes and diagnostics under `tools/`.

`main(oracle_phases=False)` skips the first two, and `TampuraWorldEnv` replaces the method with one that raises. The optional `physics_client` argument names the client to read; `None` uses the default client.

---

## Boxel Generation

`get_camera_observation()` orchestrates perception: it renders, runs `perception.detect_objects_from_render()`, then hands the estimated AABBs to `generate_boxels()`.

For each detected object, in spawn order, `generate_boxels()`:

1. Creates an OBJECT `BoxelData` from the **estimated** AABB, with `id=<object name>`; `on_surface="table"` when the bottom lies within 0.01 m of the table top.
2. Calls `ShadowCalculator` to compute shadow regions, visiting the objects in sorted name order. Each cast takes every other object boxel and every shadow computed so far as obstacles, so overlapping shadow volumes are carved out of the later one and each table point belongs to at most one SHADOW boxel. The tray is never a caster. A shadow boxel is named `shadow_of_<object>`, with a suffix `__NN` when the object casts several slabs.
3. Marks the object boxel `is_occluder=True` if it produces shadows. An object resting more than 0.01 m above the table (held, or left mid-air) casts none.

The result is a `List[BoxelData]` (object and shadow boxels) consumed by free-space generation and the `BoxelRegistry`. Free-space generation is triggered separately via `generate_free_space()` because it requires both object and shadow boxels as input; `first_observation()` then merges the cells (unless the uniform baseline is on) and calls `annotate_free_space_surface()`. See [Spatial Reasoning](Spatial_Reasoning).

---

## The Page Beside the Window

`--gui-page on` (off by default; `run boxels` asks for it in a window run) opens our own window without PyBullet's panels (menu, tabs, Params column, white strip, status bar, grid and camera panes) and starts `console/gui_page.py`, a small web server on `127.0.0.1` that serves one page for a browser. The page shows the console's animated drawing of what the robot is doing, with its status, the three pictures of the robot's camera (colour, depth, segmentation mask), the world as boxels and the console's committed lines.

It is display only: nothing on it feeds a decision, the module does not import PyBullet, and no camera render is made for it. The run's main thread hands over copies: the renders the env makes anyway (`Page.offer_render`, called by the detection render of `detect_objects`, which `get_camera_observation` and `refresh_object_aabbs` use, and by `refresh_debug_camera_views`), the console's drawing and lines (`console_ui.page_snapshot`, `page_art`), and the boxels of the registry (`console/page_boxels.py`: each boxel with the overlay's own label and colour; `Page.follow_boxels` once the registry is built, then every change through `boxel_data`'s watcher). The boxel view shows the robot's belief as the registry holds it, never a body of the simulation; free-space boxels are drawn almost transparent (`FREE_OPACITY`), the view turns slowly by itself, dragging turns it, the wheel zooms and a double click starts it over.

The server answers `GET` only, refuses (403) a request whose `Host` is not `localhost`, `127.0.0.1` or `[::1]`, and serves no file of the disk (`/`, `/art`, `/state`, `/cam/rgb.png`, `/cam/depth.png`, `/cam/mask.png`, `/boxels`). The port is `SB_GUI_PAGE_PORT` (default 8765, else one of the nine after it; 0 takes any free port), and `SB_GUI_PAGE_TOKEN` is a word of the run that `/state` gives back, by which the launcher finds the page of its own run. With no free port the run says so and keeps PyBullet's window as it is. How `run boxels` places the two windows is on [Execution Pipeline](Execution_Pipeline#launcher).

---

## BoxelVisualizer
`console/visualization.py` provides `BoxelVisualizer` for debug drawing in the PyBullet GUI. It is **enabled by default** when running with the GUI (`draw_boxel_overlays=True`), and can be disabled with `--no-boxel-viz`.

| Method | Behavior |
|--------|----------|
| `draw_boxels(boxels, ...)` | Draws wireframe edges and semi-transparent phantom AABBs (fill opacity 0.05) for a list of boxels. |
| `draw_registry(registry, ..., skip_free=True)` | Draws all boxels in a registry with their IDs as labels; skips free-space boxels by default. |
| `draw_boxel_data(bd, ...)` | Draws (and tracks) a single boxel for incremental update; an ID that is already tracked is removed first. |
| `remove_boxel_viz(boxel_id)` | Removes all visuals for one boxel ID. |
| `tracks_boxel(boxel_id)` | Whether any visual is still tracked for a boxel ID. |
| `clear_all()` | Removes all debug items and phantom bodies. |

**Lines only.** `BoxelVisualizer(phantoms=False)` draws the debug lines and labels and creates no phantom body: nothing in the simulated world is created, moved or removed, so the camera images are what they would be without the overlay, and `_draw_boxel_phantom` raises if it is reached. The bridge's `run tampura -Draw boxels` uses it (through `main(overlay_bodies=False)`), because a body created on the executing client is a G14 violation.

**Color coding:** shadow boxels gray, free-space boxels cyan, occluder OBJECT boxels red, non-occluder OBJECT boxels blue. The `--show-free` flag includes free-space boxels in the overlay (`skip_free=False`); by default they are hidden to reduce clutter.

**Concealment during observations.** The phantom fills are visual-only bodies, and TinyRenderer renders visual shapes like any surface. Without precaution a GUI run's camera image would contain the overlay: a fragment's own translucent box would intercept its own sense endpoints, and an object's overlay would hide the object from the render. Every phantom registers its home position, and `detect_objects()` brackets its camera pass with `conceal_overlay_for_observation()`, which teleports the phantoms 100 m below the scene, and `restore_overlay_after_observation()`. The pair is re-entrant, and the massless, collisionless bodies leave the physics unaffected. The wrist render uses the same pair. The user-facing OpenGL view is drawn by a separate renderer and keeps its overlay (at worst one frame flickers during an observation).

---

## Camera Calibration Tool

`tools/calibrate_debug_camera.py` is a one-shot utility that recomputes the GUI debug-camera constants (`_DEFAULT_DEBUG_VIS_*` in `world/boxel_env.py`). The ExampleBrowser GUI uses a yaw/pitch/distance camera, while the semantic camera uses an eye/target/up matrix. The tool grid-searches yaw and pitch to best match the two parameterizations and prints the distance, yaw, pitch and target to copy into `world/boxel_env.py`. It does not read the env's camera: `EYE` and `TARGET` are constants at the top of the script, edited by hand, and the tool prints the values for the pose they hold. As committed they are `[0.5, -0.8, 0.7]` and `[0.5, 0.0, 0.5]`, while the env's default camera is at X = 0.1, so set them to the env's camera before copying values. The tool must be re-run whenever the semantic camera pose changes.

---

**See Also:**
- [Core Data Structures](Core_Data_Structures): `ObjectInfo`, `ObjectSpec`, `SceneConfig`, `CameraObservation`.
- [Spatial Reasoning](Spatial_Reasoning): Shadow calculation, free space, and cell merging triggered by this module.
- [Execution Pipeline](Execution_Pipeline): How the environment is used during plan execution.
- [Architecture Overview](Architecture_Overview): Where this module fits in the overall system.
- [Evaluation Framework](Evaluation_Framework): The evaluation matrices that build their scenes from these presets and flags.

---

*This page describes the code as committed (commit `cdc63b1`).*

[Back to Home](Home)
