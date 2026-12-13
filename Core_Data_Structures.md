[Back to Home](Home)

# Core Data Structures

## Overview

This page documents the data structures used throughout the Semantic Boxels system. They are defined across several modules and serve as the shared vocabulary between perception, spatial reasoning, planning, and execution. The structures fall into six categories:

| Category | Types | Modules |
|----------|-------|---------|
| Scene representation | `ObjectInfo`, `ObjectShape`, `ObjectSpec`, `SceneConfig`, `CameraObservation`, `ObjectDetection`, `SenseSlice` | `world/boxel_types.py`, `world/world_scenes.py`, `sensing/perception.py` |
| Boxel | `BoxelType`, `BoxelData`, `BoxelRegistry`, `OctreeNode` | `world/boxel_data.py`, `world/boxel_types.py` |
| Planning | `RobotConfig`, `Trajectory`, `Grasp` | `planning/streams.py` |
| Execution | `PickResult`, `ActionResult`, `LookResult`, `EpisodeState`, `EpisodeOptions`, `RobotModel` | `acting/execution.py`, `sensing/look_action.py`, `episode_state.py`, `acting/robot_utils.py` |
| Belief | `BeliefState`, the pose belief carried on `BoxelData` | `sensing/belief.py`, `sensing/pose_belief.py` |
| Run records | ledger rows, world-eye records, world counts, `EpisodeConfig` | `console/run_logger.py`, `world/world_eye.py`, `world/world_counts.py`, `tampura_bridge/policy.py` |

> **Note on `BoxelData`.** `boxel_data.BoxelData` is the single boxel representation everywhere, including the stateless geometry producers (`ShadowCalculator`, `FreeSpaceGenerator`, `CellMerger`, `UniformGridGenerator`) and the voxbox merge (`world/voxbox.py`). Perception output is a `List[BoxelData]`, and `world/boxel_types.py` defines no boxel class.

---

## Scene Representation Types

### ObjectInfo (`world/boxel_types.py`)

`ObjectInfo` stores metadata about a single object in the PyBullet scene. It is a `@dataclass`, populated during scene setup into `BoxelTestEnv.objects` (keyed by `name`) and consumed by the boxel generation pipeline. The same table holds the `plane`, `table` and `robot` entries and, when the scene enables it, the `tray`.

| Attribute | Type | Explanation |
|-----------|------|-------------|
| `object_id` | `int` | PyBullet body ID. Used for raycasting, collision queries, and contact queries. |
| `name` | `str` | Human-readable name (e.g., `"red_object"`, `"blue_object"`). Used as the key in all dictionaries and PDDL facts. A spec without a name gets `occluder_<n>` or `target_<n>`. |
| `position` | `np.ndarray` | Simulator position `[x, y, z]` in the world frame, refreshed by `update_object_positions()` and `oracle_detect_objects()`. Only scene construction and the harness's ground-truth checks read it; the planner works from boxels built on rendered estimates. |
| `orientation` | `np.ndarray` | Simulator quaternion `[x, y, z, w]`, refreshed together with `position`. |
| `size` | `np.ndarray` | Full extents along x, y and z (`ObjectSpec.full_extents`; the AABB size for the tray). |
| `is_visible` | `bool` | Set at spawn: `True` for occluders, the tray and the `plane`, `table` and `robot` entries, `False` for targets (and for every entry of the bridge's object table). Rewritten only by `oracle_detect_objects()`, which the harness calls for its ground-truth checks. No planning or execution code reads it. |
| `is_occluder` | `bool` | Whether the object was spawned from `SceneConfig.occluders`. Which objects actually cast shadows is recorded on the boxel (`BoxelData.is_occluder`). |
| `is_tray` | `bool` | Whether this is the fixed-base tray support surface (not pickable). Default `False`. |
| `cavity` | `Optional[np.ndarray]` | The cavity the object's class is declared to have, open towards the table: its inner footprint and height `[x, y, z]` in metres. Default `None` (a solid body, every object of the pipeline's own scenes). Read only through `world/interior_regions.py` (`cavity_of`): by the interior regions (see [Look and Arm Camera](Look_and_Arm_Camera)) and, with `--grid-scope cells`, by the grid of cells, which makes the cells of a seen body's cavity unknown (`uniform_grid.with_cavity_cells`). |

In the TAMPURA bridge (`tampura_bridge/env_adapter.py`) the object table holds `PoselessObjectInfo` entries, a subclass of `ObjectInfo` that carries no pose: `orientation` is `None`, `position` may only be set to `None` and reading it is an oracle read that raises a gate violation, and `size` of a task object is its class size from the task specification (zero for the `plane`, `table` and `robot` entries). A task object's `cavity` is its class's declared cavity, when the class has one. The bridge's `update_object_positions()` is a counted no-op.

---

### ObjectShape (`world/world_scenes.py`)

An enum defining the supported collision shape types for scene objects.

| Value | String | Description |
|-------|--------|-------------|
| `BOX` | `"box"` | Rectangular cuboid. Used by all scene presets. |
| `CYLINDER` | `"cylinder"` | Upright cylinder. Used in the mixed-shapes scene preset. |
| `SPHERE` | `"sphere"` | Sphere. Used in the mixed-shapes scene preset. |

---

### ObjectSpec (`world/world_scenes.py`)

A `@dataclass` specifying the physical properties of a single scene object. Used by `SceneConfig` to parameterize object creation. `OBJECT_COLORS` holds twelve RGBA colours (red, green, orange, blue, cyan, purple, yellow, pink, magenta, lime, violet, mint); the scene presets use them to give every manipulable object its appearance and a name of the form `<colour>_object`, with a numeric suffix (`_2`, `_3`, ...) when a colour repeats. In `scalability_scene` (and so `random_pairs_scene`) every target gets a colour no other object has, and the occluders cycle through the colours left over, so at most 11 targets fit beside occluders and 12 without; more raise `ValueError`.

| Attribute | Type | Default | Explanation |
|-----------|------|---------|-------------|
| `shape` | `ObjectShape` | required | Collision shape type. |
| `size` | `List[float]` | required | BOX: `[half_x, half_y, half_z]`; CYLINDER: `[radius, half_height]`; SPHERE: `[radius]`. |
| `color` | `List[float]` | `[0.5, 0.5, 0.5, 1.0]` | RGBA color. |
| `mass` | `float` | `0.5` | Mass in kg. |
| `lateral_friction` | `float` | `1.0` | PyBullet friction coefficient. |
| `name` | `Optional[str]` | `None` | Color-based name override (e.g., `"red_object"`). |

**Properties:**

| Property | Returns | Explanation |
|----------|---------|-------------|
| `aabb_half_extents` | `np.ndarray` | Shape-aware half-extents of the axis-aligned bounding box. |
| `full_extents` | `np.ndarray` | Full AABB dimensions (`2 * aabb_half_extents`). |
| `max_horizontal_width` | `float` | Largest horizontal dimension. Relevant for the 0.08 m Panda gripper capacity. |

---

### SceneConfig (`world/world_scenes.py`)

A `@dataclass` defining a complete scene: which objects to create, where to place them, and randomization controls.

| Attribute | Type | Default | Explanation |
|-----------|------|---------|-------------|
| `occluders` | `List[ObjectSpec]` | required | Specifications for occluder objects. |
| `targets` | `List[ObjectSpec]` | required | Specifications for target objects. |
| `occluder_positions` | `Optional[List[List[float]]]` | `None` | Fixed XY positions for occluders. `None` = random placement. |
| `target_positions` | `Optional[List[List[float]]]` | `None` | Fixed XY positions for targets. `None` = random placement. |
| `seed` | `Optional[int]` | `None` | Random seed for reproducible random placement. |
| `constrain_to_reach` | `bool` | `False` | Restrict random XY sampling to a safe on-table window intersected with a disk around the robot base. |
| `n_hidden_targets` | `int` | `0` | Number of leading targets placed behind occluders so that they fail the eye point's 8-corner visibility check (the eye point is set by `hide_from`). Each position is raycast-verified at placement, and scene construction raises `RuntimeError` when no position is found. Requires at least one occluder. |
| `enable_tray` | `bool` | `False` | Spawn a fixed-base tray as a non-pickable support surface. `--goal find-and-tray-stack` sets it. |
| `target_extent` | `Optional[float]` | `None` | Declared upper bound in metres on a target's largest full extent: what the planner may know of a target's size before it sees the target. The partition cell size (`world_setup.partition_extent`) counts every target at this size. `None` counts each target at its own size. |
| `least_extent` | `Optional[float]` | `None` | Declared lower bound in metres on the least full side of any object the scene can draw, a prior from the task like `target_extent` and never a drawn body's size. The seen rule (`--seen-rule on`, off by default; `sensing/arm_eye.py`; only in the original boxel arm, `--baseline semantic`, with `--eye arm`: it is refused with `--baseline uniform`) reads it: at the first picture, a voxel whose unseen part is too small to hide a cube of this side counts as seen. Only a scene of boxes inside the safe placement window declares it (`scalability_scene`, `stack_scene`); `None` keeps every such voxel whole. |
| `hide_from` | `str` | `"fixed"` | The eye point the hidden targets are hidden from (`world/hide_from.py`): `"fixed"` is the world's own camera, `"arm"` is the arm camera at the arm's start configuration of `--eye arm`. `--hide-from` sets it. |
| `hide_from_joints` | `Optional[List[float]]` | `None` | The start configuration the `"arm"` family hides from (`--eye-start-joints`). `None` takes the start configuration of `--eye arm`. |

The factory functions `default_scene()`, `mixed_shapes_scene()`, `stack_scene()`, `scalability_scene()`, and `random_pairs_scene()` (all in `world/world_scenes.py`) produce `SceneConfig` instances: see [Scene Environment](Scene_Environment). `random_pairs_scene()` draws the hidden-target count from `[1, n_occluders]`; the block count itself comes from `--n-occluders` as a count `N` or a range `LO-HI` (default `1-4` for `random-pairs`), drawn per instance by `occluder_count()` from its own random stream. Block and target sizes are whole centimetres, and `SCENE_SCALE` (environment variable `SB_SCENE_SCALE`) scales every block and target. With `SB_BLOCK_LAYOUT=mustmove_arm` or `mustmove_fixed`, `random_pairs_scene()` returns the instance of the challenging family that the seed names (`world/mustmove_scenes.py`).

---

### CameraObservation (`world/boxel_types.py`)

A `@dataclass` container for the results of a camera observation cycle. Returned by `BoxelTestEnv.get_camera_observation()`. Every field is derived from the rendered observation: an object that is not detected (a hidden object) appears nowhere in it, so ground-truth poses cannot reach planning through this structure.

| Attribute | Type | Default | Explanation |
|-----------|------|---------|-------------|
| `visible_objects` | `List[str]` | required | Names of objects **detected** in the render (at least `DETECTION_MIN_PIXELS` = 6 segmentation pixels), in spawn order. |
| `object_poses` | `Dict[str, Tuple[np.ndarray, np.ndarray]]` | required | Detected name -> `(estimated AABB-centre position, identity quaternion)`. |
| `boxels` | `Optional[List[BoxelData]]` | `None` | OBJECT and SHADOW boxels generated from the AABB estimates. Under `--grid-scope cells` (the full grid and voxbox arms) only OBJECT boxels: hidden space is read from the depth image and the segmentation, and no shadow boxel is cast. |
| `rgb_image` | `Optional[np.ndarray]` | `None` | RGB image `(H, W, 3)` from the TinyRenderer detection pass (GUI and DIRECT clients alike). |
| `depth_image` | `Optional[np.ndarray]` | `None` | Depth image `(H, W)` in meters. |
| `point_cloud` | `Optional[np.ndarray]` | `None` | Full-frame cloud `(N, 3)` in world coordinates: reserved and never populated; per-object clouds are built inside detection. |
| `seg_mask` | `Optional[np.ndarray]` | `None` | Label image `(H, W)` holding PyBullet body IDs. The labels come from the method's own segmentation of the RGB and depth images (`world/own_eye.py`, `sensing/own_segmentation.py`), not from the simulator's mask; `-1` is background and `-3` marks what the method sees but cannot name. The TAMPURA bridge opts out of the own segmentation and reads the simulator's mask. |

---

### ObjectDetection (`sensing/perception.py`)

A `@dataclass` holding one detected object: the estimate that `perception.detect_objects_from_render()` derives from the segmentation pixels of one body. `BoxelTestEnv.detect_objects()` returns the detections as a `Dict[str, ObjectDetection]`, together with the render's RGB image, depth buffer and label image; the arm camera's views (`sensing/observe_views.py`, `wrist_observation`) build `ObjectDetection` entries from the wrist render the same way. The detections feed `CameraObservation`, the registry refresh after a sense, a place and the integrity check, the pick's pre-descent re-aim, and the pose belief.

| Attribute | Type | Default | Explanation |
|-----------|------|---------|-------------|
| `name` | `str` | required | Object name, the key in `BoxelTestEnv.objects`. |
| `body_id` | `int` | required | PyBullet body ID whose pixels produced the detection. |
| `pixel_count` | `int` | required | Segmentation pixels of the body. A body is detected from `DETECTION_MIN_PIXELS` = 6 pixels. |
| `est_min` | `np.ndarray` | required | Estimated AABB minimum corner, world frame. |
| `est_max` | `np.ndarray` | required | Estimated AABB maximum corner, world frame. |
| `yaw` | `float` | `0.0` | Yaw of the minimum-area rectangle fitted to the top face (the cloud points within `TOP_FACE_BAND` = 3 mm of the highest point). Taken modulo pi/2 for a near-square footprint (sides within `YAW_SQUARE_TOL` = 5 mm), else modulo pi. |
| `yaw_valid` | `bool` | `False` | `True` when at least `YAW_MIN_TOP_PIXELS` = 30 top-face points exist and the fit succeeded. `yaw`, `rect_center` and `body_extents` are meaningful only then. |
| `rect_center` | `Optional[np.ndarray]` | `None` | xy centre of the fitted rectangle. |
| `body_extents` | `Optional[np.ndarray]` | `None` | Extents `[along yaw, across, height]` of the fitted rectangle and the box. |
| `pixel_steps` | `Optional[np.ndarray]` | `None` | `2 x 2` array: the world xy displacement of one column step and of one row step at the cloud's central pixel. |
| `raw_xy_ext` | `Optional[np.ndarray]` | `None` | xy extents of the raw cloud, before the square-footprint completion. |
| `outline_xy` | `Optional[np.ndarray]` | `None` | The cloud's extreme xy points: the farthest points along `OUTLINE_DIRS` (72) directions over the half turn, taken before the square-footprint completion. Filled only when `perception.OUTLINE_XY` is set (pick fix A, `--grasp-width-outline on` or `top`; the default is `top` with `--m9 on`, else off); with `OUTLINE_TOP_DEPTH` set (`--grasp-width-outline top`) only from the cloud points within that depth of the cloud's highest point, the band the gripper pads can touch. The pose belief builds the body's outline from it. |
| `points` | `Optional[np.ndarray]` | `None` | The world points of the body's depth pixels. Filled only under `VOXEL_INFO` (`--grid-scope cells`), where the cells the points lie in label the grid (`world/uniform_grid.py`). |

`est_center` (property) returns `(est_min + est_max) / 2`.

The estimate starts as the AABB of the body's unprojected depth pixels and only ever grows, so that it stays conservative when reasoning about what could hide behind or inside the object. Under `--grid-scope cells` (`VOXEL_INFO`, the full grid and voxbox arms) neither completion below applies: the estimate is the plain minimum and maximum of the depth points. Otherwise the shorter horizontal side is extended away from the camera to match the longer one, except for the names passed in `no_footprint_completion`: the tray for the eye, every body for the wrist camera (a straight-down view sees the whole footprint). A bottom within `DETECTION_SUPPORT_SNAP` (2 cm) of the table surface is set to the surface. Any other bottom above the table is lowered onto the highest support under the footprint: the top of another detection that reaches no more than 2 cm above this bottom and whose footprint overlaps its own by at least `SUPPORT_FOOTPRINT_MIN_FRACTION` (25 %), else the table. A body whose whole cloud lies more than 2 cm below the table surface is left as observed.

---

### SenseSlice (`sensing/perception.py`)

A `@dataclass` for one horizontal endpoint layer of the sense ray grid.

| Attribute | Type | Explanation |
|-----------|------|-------------|
| `z` | `float` | Height of the layer. |
| `points` | `np.ndarray` | `(n_x * n_y, 3)` ray endpoints. |
| `spacing_x` | `float` | Endpoint spacing along x (0 for a single column). |
| `spacing_y` | `float` | Endpoint spacing along y. |
| `pad_z_down` | `float` | Unobserved gap below this layer. |
| `pad_z_up` | `float` | Unobserved gap above this layer. |
| `dense` | `bool` | `True` for the low slice, which hits any target of at least 3 cm whose centre lies inside the fragment. |

`sense_ray_slices(min_corner, max_corner)` builds the layers for a shadow fragment and returns them sorted by z, together with a flag that is `True` when the dense slice reached its per-axis cap. The dense slice sits `SENSE_LOW_SLICE_OFFSET` (2 cm) above the fragment base (half the fragment height when that is less), with endpoints every `SENSE_DENSE_SPACING` (1.2 cm) and at most `SENSE_MAX_N_PER_AXIS` (64) per axis. Two coarse slices sit at 0.33 and 0.67 of the fragment height with `SENSE_COARSE_N` (7) endpoints per axis. Slices closer than 4 mm in z merge into one. The physical sense (`sense_shadow_from_render`), the blocker census (`compute_shadow_blockers`), the spawn-time findability check (`grid_would_hit`), the look's region views (`sensing/look_action.py`, `look_views.py`, `observe_views.py`) the planner's view-blocked facts (`planning/pddlstream_planner.py`), and with `--grid-scope cells` the label of every cell (`uniform_grid.ray_unknown_cells`, which samples each cell strictly inside its faces) all build their rays from this grid, so they cannot disagree.

---

## Boxel Types

### BoxelType (`world/boxel_data.py`)

An enum classifying boxels into their semantic role.

| Value | String | Description | ID form |
|-------|--------|-------------|---------|
| `OBJECT` | `"object"` | Bounding box around a detected physical object. | The object's name, e.g. `red_object`. |
| `SHADOW` | `"shadow"` | Occluded region where hidden objects may reside. | `shadow_of_<object>` for the fragments cast by the first observation (with a `__NN` suffix when one object casts several), `shadow_NNN` for fragments created later, `unseen_NNN` for the parts of the table window the first image does not show (`--eye arm` and `--eye fixed`, `arm_eye.unseen_boxels`; no caster), `interior_of_<object>` (with a `__NN` suffix when the region splits, and `__rK` when the ID is already taken) for an interior region. |
| `FREE_SPACE` | `"free_space"` | Known empty space available for object placement. | `free_NNN` |
| `OCCUPIED` | `"occupied"` | Only in a `--grid-scope cells` run (the full grid and voxbox arms, `world/uniform_grid.py`): a lattice cell that is seen and holds a block or part of one. The original boxel arm (`--baseline semantic`, the default) has no occupied boxels: an object there is its OBJECT boxel. | `cell_<ix>_<iy>_<iz>` |

A boxel added to a registry with an empty ID gets `obj_NNN`, `shadow_NNN` or `free_NNN` from one counter shared by all three prefixes (`BoxelRegistry.generate_id`); any other type gets `boxel_NNN`. Free-space cells and fragments created after the first observation arrive without an ID. In a `--grid-scope cells` run the lattice cells carry their own names: an unknown cell is a SHADOW boxel named `cell_<ix>_<iy>_<iz>`, a free cell a FREE_SPACE boxel (`free_NNN`), an occupied cell an OCCUPIED boxel named like an unknown cell, and the registry holds the object's OBJECT boxel besides (it carries the pose and size for the streams and the executor, but the planner is told no place of that name). With `--grid-merge on` (voxbox) the planner and the executor read the plan's places from `world/voxbox.py`, which merges neighbouring cells of one type into boxes right before every plan call: a boxel of one cell is the cell's own record, and a boxel of several cells, free, occupied or unknown, is named `box_<ix>_<iy>_<iz>_to_<ix>_<iy>_<iz>` after its first and last cell. With `--grid-scope all` an unknown cell past the window's edge has a negative index, written `m<k>`.

---

### BoxelData (`world/boxel_data.py`)

The **single boxel representation** used throughout the system. A `@dataclass(kw_only=True)` carrying a unique ID, typed classification, AABB geometry, relational metadata, and the pose belief of the object it describes. Instances are stored in the `BoxelRegistry`.

| Attribute | Type | Default | Explanation |
|-----------|------|---------|-------------|
| `id` | `str` | `""` | Unique identifier within a registry (forms under `BoxelType`). |
| `boxel_type` | `BoxelType` | `FREE_SPACE` | Semantic classification: OBJECT, SHADOW or FREE_SPACE, and OCCUPIED in a `--grid-scope cells` run. |
| `min_corner` | `np.ndarray` | `zeros(3)` | AABB minimum corner `[x_min, y_min, z_min]`. |
| `max_corner` | `np.ndarray` | `zeros(3)` | AABB maximum corner `[x_max, y_max, z_max]`. |
| `object_name` | `Optional[str]` | `None` | Name of the associated object (for OBJECT boxels). |
| `is_occluder` | `bool` | `False` | Whether this object hides space. Only relevant for OBJECT boxels. In the original boxel arm it is set when the shadow calculation returns at least one fragment for the object. With `--grid-scope cells` no shadow is cast: at the first image a block is an occluder when it is the named occluder of at least one unknown cell (`uniform_grid.ray_unknown_cells`), and a block registered later stays `False`. |
| `shadow_boxel_ids` | `List[str]` | `[]` | IDs of shadow boxels cast by this object. Only for occluder OBJECT boxels. With `--grid-scope cells`: the unknown cells of the first image whose occluder is this block. |
| `created_by_boxel_id` | `Optional[str]` | `None` | ID of the OBJECT boxel that cast this shadow. Only for SHADOW boxels. |
| `created_by_object` | `Optional[str]` | `None` | Name of the object that cast this shadow. Only for SHADOW boxels. For an unknown cell of `--grid-scope cells`: the named object that stopped most of the cell's rays in the first image, `None` when no named object stopped one; for a cell in the cavity of a seen hollow body, that body. |
| `neighbor_ids` | `Dict[str, List[str]]` | 6 empty lists | Adjacency slots keyed by `x_pos`, `x_neg`, `y_pos`, `y_neg`, `z_pos`, `z_neg`. They are serialized with the record, but no pipeline stage fills them; `BoxelRegistry.get_adjacent_free_boxels` computes adjacency geometrically instead. |
| `on_surface` | `Optional[str]` | `None` | `"table"` when the box bottom is within 1 cm of the table surface (for a free-space boxel also when its XY centre lies in the safe table window), else `None`. |
| `surface_z` | `Optional[float]` | `None` | Z coordinate of the supporting surface (the table height). |
| `region_kind` | `str` | `'lateral'` | For a SHADOW boxel: `'lateral'` (the space behind its caster) or `'interior'` (the space under a cover whose class declares a cavity, `interior_regions.KIND`). |
| `interior_boxel_ids` | `List[str]` | `[]` | IDs of the interior regions an OBJECT boxel owns, kept apart from `shadow_boxel_ids` so that the cleanups of the lateral shadows leave them alone. |
| `occupied_by` | `List[str]` | `[]` | Only with `--grid-scope cells` (`uniform_grid.label_cells`): the names of the seen blocks that stand in this cell, on an occupied and on an unknown cell alike, except that an unknown cell never names a hollow body (one whose class declares a cavity). A block stands in a cell when the cell holds depth points of it (`point_cells`). Empty in every other run. |

**Pose-belief attributes.** They describe how well the pose of an OBJECT boxel is known (see Pose Belief below). They live in memory only: `to_dict()`, `from_dict()` and `boxel_data.json` do not carry them.

| Attribute | Type | Default | Explanation |
|-----------|------|---------|-------------|
| `pose_radius` | `float` | `inf` | Uncertainty of the centre in xy, in metres. `inf` means the pose is unknown; it is never `None`. |
| `yaw` | `float` | `0.0` | The object's yaw from a top-face rectangle fit. |
| `yaw_valid` | `bool` | `False` | Whether `yaw`, `body_extents` and `rect_center` come from a valid fit. |
| `body_extents` | `Optional[np.ndarray]` | `None` | Fused rigid extents `[along yaw, across, height]`: the per-axis maximum over the complete detections that carry a valid fit (a rectangle larger than the stored one by more than two pixel steps is not fused), with the xy extents capped at the 0.076 m grasp span (not capped with pick fix D, `--fitted-size-uncapped on`). |
| `rect_center` | `Optional[np.ndarray]` | `None` | xy centre of the fitted rectangle. The grasp descent aims at it; the AABB stays the region every other consumer reads. |
| `complete_detections` | `int` | `0` | Number of complete detections that have set `pose_radius`. |

**Computed Properties:**

| Property | Type | Explanation |
|----------|------|-------------|
| `center` | `np.ndarray` | Midpoint `(min_corner + max_corner) / 2`. |
| `extent` | `np.ndarray` | Half-dimensions `(max_corner - min_corner) / 2`. |
| `volume` | `float` | Full AABB volume in cubic meters. |

**Methods:**

| Method | Returns | Explanation |
|--------|---------|-------------|
| `from_center_extent(center, extent, boxel_type=FREE_SPACE, **kwargs)` | `BoxelData` | Class method. Constructs a boxel from a center and half-extents. |
| `to_dict()` | `dict` | Serializes to a JSON-compatible dictionary (also embeds `center`, `extent`, `volume`; names `region_kind`, `interior_boxel_ids` and `occupied_by` only where they differ from their defaults). |
| `from_dict(data)` | `BoxelData` | Class method. Deserializes from a dictionary. |

---

### BoxelRegistry (`world/boxel_data.py`)

The central container for all boxels in a scene. Provides typed lookup, ID generation, JSON serialization, and a dirty flag that signals when the free-space partition must be rebuilt. A module-level watcher (`boxel_data.watch`, `note_change`) is told the id of every boxel the registry adds, removes or re-poses; it is `None` in every run without the browser page.

| Member | Type / Signature | Explanation |
|--------|------------------|-------------|
| `boxels` | `Dict[str, BoxelData]` | Primary store, keyed by boxel ID. |
| `cell_grid` | `Optional[UniformGridGenerator]` | `None` except with `--grid-scope cells`: the lattice of the grid, set by `uniform_grid.label_cells` (and carried into the registry that `voxbox.regions` builds), which the planner's place facts read. |
| `dirty` | `bool` (property) | `True` after a change that leaves the free-space partition stale and before the next `mark_clean()`. `update_after_place` sets it, and so does every code path that moves an OBJECT box or takes a box out outside the registry's methods: the world-integrity check, the AABB refresh, a shadow-fragment shrink, the registration of new detections, the `observe` and `look` re-poses, a look that clears a region, and `interior_regions` (`add_boxel` and `remove_boxel` do not). The replan step (`plan_or_stop`) re-boxelizes the free space before the planner call when it is set. |
| `mark_clean()` | `-> None` | Clears the dirty flag. Its only caller is `reboxelize_free_space`. |
| `generate_id(prefix="boxel")` | `-> str` | Returns `f"{prefix}_{n:03d}"` from one counter shared by all prefixes and increments it. |
| `add_boxel(boxel)` | `-> str` | Inserts a boxel, auto-assigning an ID by type prefix if empty. Raises `ValueError` when a different OBJECT boxel already claims the same `object_name`. |
| `get_boxel(boxel_id)` | `-> Optional[BoxelData]` | Retrieves a boxel by ID. |
| `get_boxels_by_type(boxel_type)` | `-> List[BoxelData]` | Returns all boxels of the given type. |
| `get_object_boxels()` / `get_shadow_boxels()` / `get_free_space_boxels()` | `-> List[BoxelData]` | Type-specific shorthands. |
| `remove_boxel(boxel_id)` | `-> Optional[BoxelData]` | Removes and returns a boxel. Removing a SHADOW boxel writes a `belief` row (`op` = `remove`) to the run ledger. |
| `get_adjacent_free_boxels(region_min, region_max, exclude_ids=None, tolerance=0.01)` | `-> List[BoxelData]` | Free-space boxels sharing a face with the given AABB. |
| `update_after_place(free_boxel_id, object_boxel_id, placed_min, placed_max, table_surface_height)` | `-> None` | Called by the `place` handler: removes the free boxel placed into, sets the object boxel's corners to the placed box and its `on_surface` to `"table"` when the bottom is within 1 cm of the table. Sets the dirty flag, since nothing yet replaces the removed free boxel. |
| `to_dict()` | `-> dict` | Serializes the registry plus a summary count breakdown. |
| `save_to_json(filepath)` | `-> None` | Writes the registry to a JSON file. |
| `load_from_json(filepath)` | `-> BoxelRegistry` | Class method. Loads a registry from JSON. |

The registry is built directly: callers instantiate `BoxelRegistry()` and call `add_boxel()` per boxel.

Two names that appear in planner facts are not registry boxels. `home` (`streams.HOME_PSEUDO_BOXEL`) stands for the declared goal configuration when a task declares one (`config_for_boxel q_home home`). Each observation configuration of a run without a look (M8's sense-view and look configurations), each configuration of the object-centred look and, under `--eye fixed` or `--grid-scope cells`, each view of the boxel look gets a pseudo-boxel named `view__<config name>` (`observe_views.VIEW_PREFIX`, `view_boxel`). `_build_init` raises when a registry boxel is named `home` (with a declared goal configuration, in `_facts_config_and_home`) or, in a run with M8 on and no look, starts with `view__` (in `_facts_m8`).

---

### OctreeNode (`world/boxel_types.py`)

A node in the octree used for free-space subdivision. A plain class (not a dataclass).

| Attribute | Type | Explanation |
|-----------|------|-------------|
| `center` | `np.ndarray` | World-frame center of this octree cell. |
| `extent` | `np.ndarray` | Half-dimensions of this cell. |
| `children` | `List[OctreeNode]` | Child nodes (8 when subdivided, empty when leaf). |
| `is_leaf` | `bool` | Whether this is a leaf node. |
| `state` | `str` | One of `'FREE'`, `'OCCUPIED'`, `'MIXED'`. |

**Properties:** `min_bound` (`center - extent`) and `max_bound` (`center + extent`).

---

## Planning Types

### RobotConfig (`planning/streams.py`)

A `@dataclass` representing a robot arm configuration produced by IK solving during planning.

| Attribute | Type | Default | Explanation |
|-----------|------|---------|-------------|
| `joint_positions` | `np.ndarray` | required | 7 joint angles (radians) for the Franka Panda arm. |
| `name` | `str` | `""` | Unique human-readable label (see below). |
| `is_heuristic` | `bool` | `False` | Marks a configuration from an approximate solver. `BoxelStreams` requires a robot ID and produces none; the dispatcher raises on a plan that contains one. |
| `ignored_body_ids` | `frozenset` | `frozenset()` | Plan-client body IDs excluded from collision checks for motions ending at this config. |
| `held_body_ids` | `frozenset` | `frozenset()` | Subset of `ignored_body_ids` physically attached to the end-effector. Distinguishes the held object from a stack support. |
| `grasp_ee_offset` | `np.ndarray` | `None` | End-effector-relative offset of the held object. |

`RobotConfig` is hashable and compared **by `name`**, as a PDDLStream atom requires. For a motion between two configs, `plan_motion` ignores the union of both endpoints' `ignored_body_ids` and takes the union of their `held_body_ids` as the held set (the intersection of the ignored sets when neither endpoint declares one).

Names by origin: `q_home` (the home configuration, `REST_POSES`), `q_kin_<object>_<n>` (`compute_kin_solution`), `q_stack_<object>_on_<support>_<n>` (`compute_stack_kin_solution`), `sense_retract_<k>` and `look_<object>_<k>` (M8 observation configurations, `observe_views.py`), `look_<goal>_<boxel>_<digest of the joints>` (the look action's configurations under `--look boxel`, the default; the digest makes equal names mean equal joints, `look_views.config_name`), `post_pick_contact`, `post_place_contact` and `post_stack_<object>_on_<support>` (the arm's configuration after a pick, a place and a stack), and `q_readback_<k>` and `<name>_runtime` (configurations the dispatcher reads back or re-solves from).

---

### Trajectory (`planning/streams.py`)

A `@dataclass` representing a collision-free path through joint space, produced by the motion planner.

| Attribute | Type | Default | Explanation |
|-----------|------|---------|-------------|
| `waypoints` | `List[RobotConfig]` | required | Ordered configurations from start to goal. First waypoint = start; last = goal. |
| `name` | `str` | `""` | Unique label (e.g., `"traj_3"`). |

Hashable and compared by `name`. `plan_motion` names a trajectory `traj_<n>`; its waypoints are `<q1>_to_<q2>_wp<k>` on the direct path (ten linearly interpolated waypoints) and `<q1>_to_<q2>_rrt<i>` on a path from RRT-Connect. During execution (`stream_move_waypoints`, `test_full_pipeline.py`), `waypoints[1:]` are iterated and each is passed to `move_robot_smooth()` with 30 steps; only the last waypoint is settled. With a body held and the `carry_trapezoid` slip fix on (`--slip-fixes`, off by default), one velocity-bounded schedule through `waypoints[1:]` is streamed instead, settled at the last waypoint.

---

### Grasp (`planning/streams.py`)

A `@dataclass` representing a grasp pose relative to the boxel being grasped.

| Attribute | Type | Default | Explanation |
|-----------|------|---------|-------------|
| `position` | `np.ndarray` | required | Offset from the boxel center to the end-effector target. Always `[0, 0, z]`: straight above the center. |
| `orientation` | `np.ndarray` | required | End-effector quaternion `[x, y, z, w]`. Always top-down (pitch pi); the yaw selects the pinch axis. |
| `name` | `str` | `""` | Unique label (e.g., `"grasp_red_object_4"`). |

Hashable and compared by `name`. `sample_grasp` emits one grasp per pinch yaw and approach clearance that passes its gates:

- **Clearances:** `_GRASP_Z_OFFSETS = [0.10, 0.06]` (metres above the boxel center). With an estimated box, a clearance below the box half-height plus 1 cm is never offered (altitude gate).
- **Yaws, AABB candidates:** before the wrist twin below, yaw 0 pinches along world y (span = the box's y extent), yaw pi/2 along world x (span = the x extent). A near-square footprint (sides within `GRASP_SQUARE_TOL` = 5 mm) gets yaw 0 only; a rectangular one gets both, the shorter span first. A yaw is offered only when its span is at most `GRASP_MAX_SPAN` = 0.076 m. An object without a boxel is sized by the class prior `NOMINAL_HIDDEN_EXTENTS` (a 4 cm cube) and keeps every clearance.
- **Yaws, fitted candidates:** with M9 on and a valid fitted yaw on the boxel (`pose_belief.uses_fitted_pose`), the yaws are the smallest wrist rotations that pinch across and along the fitted rectangle (a near-square rectangle gets one), and each span is the wider of the rectangle and the registry box along the pads. With pick fix A on (`--grasp-width-outline`, default `top` with M9 on) and an outline measured for the body (`pose_belief.body_hull`), each span is the outline's width along the pads and the box is not read; a body without an outline keeps the wider of the rectangle and the registry box.
- **Wrist twin:** with the `grasp_wrist_home` slip fix (on by default, `--slip-fixes`), each candidate yaw is replaced by its half-turn twin `yaw + pi` when the twin's predicted joint 7 is nearer the home configuration's by more than 10 degrees (twice `WRIST_HOME_TIE_BAND`; `pose_belief.wrist_home_twin`), else it is kept; an object without a believed box keeps its candidate yaws. The pinch is the same with the pads swapped, so spans, count and order stay. A grasp's yaw is therefore the candidate yaw or its half-turn twin.
- **Giveup:** an object on the pick give-up list (`BoxelStreams.ungraspable_objects`) yields no grasp.

See [Robot Control and Streams](Robot_Control_and_Streams).

---

## Execution Types

### PickResult (`acting/execution.py`)

A `namedtuple` returned by `execute_pick`.

| Field | Type | Explanation |
|-------|------|-------------|
| `held_body_id` | `Optional[int]` | PyBullet body ID of the held object; `None` when the pick failed. |
| `config` | `Optional[RobotConfig]` | The arm's actual joint configuration after the post-pick lift (named `post_pick_contact`); `None` when the pick failed. |
| `touched` | `frozenset` | Names of the objects a finger pad touched during the align, the descent and the close. Collected only with M10 on, and non-empty only on a failed pick. |

---

### ActionResult (`acting/execution.py`)

A frozen `@dataclass`: the outcome of an action handler. `handle_sense_action` returns it.

| Attribute | Type | Default | Explanation |
|-----------|------|---------|-------------|
| `continue_` | `bool` | required | `True`: the action succeeded and the dispatch loop runs the next action. `False`: the action was interrupted, the dispatch loop breaks, and the outer replan loop re-plans. |
| `reason` | `str` | `""` | Tag for the cause, recorded in the ledger's `sense_result` row: `sense_found_target`, `sense_clear_but_empty`, `sense_contains_nontarget`, `sense_contains_unlocalizable`, `sense_still_blocked`, `sense_missing_shadow`. |

---

### LookResult (`sensing/look_action.py`)

A `@dataclass` returned by `handle_look_action`, the handler of the look action that replaces sense and observe with `--look` on (see [Look and Arm Camera](Look_and_Arm_Camera)). `continue_` and `reason` mean what they mean in `ActionResult`.

| Attribute | Type | Default | Explanation |
|-----------|------|---------|-------------|
| `continue_` | `bool` | required | `True` when the look's unconditional effects hold in the belief: `?o` has a boxel (found in the planned region `?h`, or `?h` is `?o` itself) and its pose is known. The dispatch loop then runs the next action, unless the look registered a body (`registered`), which also ends the plan. |
| `reason` | `str` | required | `look_ok`, `look_not_found` (`?o` not at `?h`), `look_pose_incomplete` (there, pose not known), `look_blocked` (not continued and `?h` still blocked) or `look_stale_precondition`; for a `look_none` step of `--lw1`: `look_none_ok`, `look_none_found` or `look_none_blocked`. |
| `outcomes` | `Dict[str, str]` | `{}` | Named region to its sense outcome, or `unlocalizable` for a region holding a body the render cannot register. |
| `hidden` | `Dict[str, float]` | `{}` | Named region to the fraction of it the render left blocked. |
| `reposed` | `List[str]` | `[]` | Named objects whose pose the look re-measured. |
| `found_in` | `Optional[str]` | `None` | The region the target was found in. |
| `registered` | `List[str]` | `[]` | Bodies the image registered that the belief did not hold (monitor M-1). |
| `stale` | `Optional[str]` | `None` | Why a precondition no longer held; set only for `look_stale_precondition`. |
| `parked` | `List[str]` | `[]` | Regions parked by strikes. |
| `blocked` | `List[str]` | `[]` | Named regions still blocked. |
| `shrunk` | `List[str]` | `[]` | Of the blocked regions, those cut down to the box of their unseen part: what the image saw was observed empty. |
| `swept` | `List[str]` | `[]` | Regions the plan did not name that the image showed completely and that are cleared (the monitor's sweep rule). |
| `pose_known` | `Optional[bool]` | `None` | Whether the look gave the object's pose. |

`reached` (property) is `True` when `stale` is `None`: the precondition held and the look was made.

---

### EpisodeState and EpisodeOptions (`episode_state.py`)

`main()` in `test_full_pipeline.py` makes one `EpisodeState` object, `st`, and hands it to every stage function. The set-up stages run first (`announce_run`, `modes_from_args`, `check_domain_matches_switches`, `build_world`, `first_observation`, `build_registry`, `choose_target_and_goal`, `map_blockers_and_bodies`, `arm_observers`, `build_planner`, `export_initial_problem`, `arm_observe_views`, `start_loop`, `initial_home_readback`); then the loop repeats `plan_or_stop`, `dead_end_reboxelize` (with `--pick-blockers on`: after a no-plan with a blocked pick the free space is cut again and the round starts over), `no_plan_ends_episode` and `execute_plan`, which calls `dispatch_step` and its `do_<action>` handler per step, until the goal holds; `judge_success`, `report_episode` and `close_episode` end the episode. A stage binds its results as fields of `st`; what it returns is only control flow (`True` from a loop stage ends the plan or the loop, and `choose_target_and_goal` returns `EARLY_FALSE` when `main()` must return `False` at once). The module imports nothing of the pipeline. No field has a start value, except the three `setup` fields the constructor takes from `main()`'s parameters (`target_name`, `domain_file`, `home_joints`): a stage binds a field, and a read before that raises `AttributeError`.

| Field of `st` | Type | Explanation |
|---------------|------|-------------|
| `opts` | `EpisodeOptions` | The parameters of `main()` that are never rebound (`gui`, `run_logger`, `scene_config`, `goal_kind`, `stack_height`, `run_config`, `goal_at_home` and the others the stages read), filled by the constructor. Each holds the object the caller passed, not a copy. |
| `setup` | `SetupState` | What the set-up stages build: the look, eye and search modes (`modes_from_args`), the robot (`build_world`), the registry, shadow list, occluders and viewer (`build_registry`), the target, goal and stack bookkeeping (`choose_target_and_goal`), the blocker map and body-ID maps (`map_blockers_and_bodies`), the belief, the planner and its target list (`build_planner`), and the boxel centres (`start_loop`). The loop reads and changes it in place. |
| `counts` | `Counts` | Plan, sense, observe and look counters, observe strikes, per-plan M8, look and boxel-count records, plan times, integrity events. `start_loop` zeroes them. |
| `hand` | `Hand` | The held body, its boxel and the grasp offset in xy, as the dispatcher verified them: set by a verified pick, cleared on every release and loss. |
| `arm` | `Arm` | The arm's last read-back configuration and the at-home record (`at_home_ok`, consecutive misses, the read-back counter). |
| `strikes` | `Strikes` | The give-up and retry counters, bound by `start_loop`: blocked senses and looks, failed picks with their give-up and parole, transit losses, rediscoveries, failed stacks, disturbances (cleared every plan), and the dead-end re-boxelizations (`--pick-blockers on`, at most two an episode). |
| `round` | `Round` | What one round of the loop hands from `plan_or_stop` to execution: the plan, the held object's name and `regions`, the registry the plan's places are read from (the registry itself, or with `--grid-merge on` the cells merged into boxels by `world/voxbox.py`). |
| `ending` | `Ending` | Why and how the episode ended: `exit_reason`, `episode_over`, `target_lost_seen`, and `success` and `physics_failures` (set by `judge_success`). |

---

### RobotModel (`acting/robot_utils.py`)

A frozen `@dataclass` holding the joint and link indices of the Panda a process drives. The environment resolves it by joint and link name from the loaded URDF (`resolve_robot_model`) and installs it with `use_robot_model()`; every index consumer calls `robot_model()` at call time. `PANDA_PYBULLET_DATA`, what pybullet_data's Panda resolves to, is the default. TAMPURA's Panda carries extra links, so the same names resolve to other indices.

| Attribute | Type | Explanation |
|-----------|------|-------------|
| `arm_joints` | `Tuple[int, ...]` | The 7 arm joints (`panda_joint1` to `panda_joint7`). |
| `finger_joints` | `Tuple[int, ...]` | The two finger joints (`panda_finger_joint1`, `panda_finger_joint2`). |
| `ee_link` | `int` | The end-effector link `panda_grasptarget`. |
| `gripper_links` | `FrozenSet[int]` | `panda_link7` and every link below it. |
| `ignored_self_pairs` | `FrozenSet[Tuple[int, int]]` | Link pairs whose contacts the collision check ignores: every parent-child pair and every pair of the hand's child links. |
| `finger_limits` | `Tuple[Tuple[float, float], ...]` | `(lower, upper)` limit of each finger joint: `(0.0, 0.04)` for pybullet_data's Panda, and an upper limit of 0.04 m on both Pandas. |

---

## Belief Type

### BeliefState (`sensing/belief.py`)

A pure-Python class (no PyBullet or planner dependencies) tracking the robot's knowledge about where the target might be hidden. Constructed as `BeliefState(shadows, target)` and carried across replanning cycles. A "shadow" here is any hidden region the planner can look into: in the original boxel arm (`--baseline semantic`) a shadow fragment or a part of the table the first image does not show (`unseen_NNN`), an interior region, or, with `--grid-scope cells`, an unknown cell (named `cell_<ix>_<iy>_<iz>`; with `--grid-merge on`, `voxbox.names` maps the cells known to be empty onto the merged regions the planner is told). Each addition, status change and removal of a shadow writes a `belief` row to the run ledger (a no-op when no ledger is open).

| Attribute | Type | Explanation |
|-----------|------|-------------|
| `target` | `str` | Name of the object being searched for. |
| `shadow_status` | `Dict[str, str]` | Maps each shadow ID to `'unknown'`, `'not_here'`, `'found'`, or `'unresolved'`. |
| `target_found_in` | `Optional[str]` | Shadow ID where the target was discovered; `None` until found. |
| `occluders_moved` | `Dict[str, str]` | Maps relocated occluder IDs to their destination boxel IDs. A record of relocations: the planner is handed it, but it locates every registered object at that object's own boxel. |
| `redetected` | `set` | Names of bodies registered from a whole-workspace observation. The first time a sense discovers one of them inside a fragment is not counted as a rediscovery. |
| `suspended` | `Dict[str, dict]` | M7: each shadow ID with an open suspension (below) to its row: `region`, `bodies` (each body that reached the give-up, with its rediscovery count), `start`, `until`, `end`, `ended_by`. |
| `suspensions` | `List[dict]` | Every suspension of the episode in order, open or ended. Times are `time.perf_counter()` values, the clock of the ledger's `t`. |

**Lifecycle of a shadow:** `unknown`, then one of `not_here` (the sense showed the target absent), `found` (the target is there), or `unresolved` (the shadow was repeatedly observed to contain something the render could not localize). `unresolved` shadows are parked: the planner is not offered them, but that is not a claim that the target is absent, and the run outcome discloses them. With M7 on (the default), the rediscovery give-up parks a shadow as a suspension: it stays `unresolved` until its time is up (`execution.M7_SUSPEND_S`, 120 s), then returns to `unknown`. The outcome record then carries `m7_suspend_s` (the 120 s) and `m7_suspensions` (every suspension with `region`, `bodies`, `start_s`, `until_s`, `end_s` and `ended_by`, which is `open_at_end` for one still open); with M7 off it carries neither.

**Methods:**

| Method | Explanation |
|--------|-------------|
| `mark_sensed(shadow_id, found)` | Sets the shadow's status to `'found'` or `'not_here'`; sets `target_found_in` when found. |
| `mark_unresolved(shadow_id)` | Parks a shadow the robot could observe but never resolve. A `'found'` shadow is left alone. |
| `add_shadow(shadow_id)` | Registers a fragment created after construction as `'unknown'`; a fragment that already has a status keeps it. |
| `remove_shadow(shadow_id)` | Forgets a fragment that left the registry without an observation, so that `get_unknown_shadows()` never lists a fragment nobody can sense. |
| `mark_occluder_moved(occluder_id, destination)` | Records an occluder relocation. |
| `get_unknown_shadows()` | Returns shadow IDs marked `'unknown'`. |
| `get_known_empty_shadows()` | Returns shadow IDs marked `'not_here'`. |
| `get_parked_shadows()` | Returns shadow IDs marked `'unresolved'`. |
| `suspend(shadow_id, *, bodies, now, seconds)` | M7's rediscovery give-up: parks the shadow as `'unresolved'` until `now + seconds`. A shadow already `'found'` is left alone. A shadow still suspended has its open suspension ended as `resuspended` and a new one started. Writes an `m7_suspension` ledger row (`op` = `start`). |
| `release_suspended(now)` | Ends the suspensions whose time is up: each region goes back to `'unknown'` (it was never observed empty) and is offered to the planner again. A suspension whose region changed meanwhile ends without a release. Returns the released regions. Writes an `m7_suspension` row (`op` = `end`) per ended suspension. |
| `get_suspended_shadows()` | Returns the shadow IDs suspended and not yet released. |
| `is_target_found()` | Returns `True` once `target_found_in` is set. |

The belief state is the bridge between execution and replanning. The replan step (`plan_or_stop`) first calls `release_suspended()`, then hands the planner `get_known_empty_shadows()` together with `get_parked_shadows()` as `known_empty_shadows`, so it does not re-plan sensing for them. It also passes `occluders_moved`. Fragments cast for an object that enters the registry during the episode join the belief through `add_shadow`. `target_found_in` records where the target was found; a holding goal ends when the dispatcher's verified held body is the target.

---

### Pose Belief (`sensing/pose_belief.py`)

The pose belief says how well the position of an OBJECT boxel is known, in the six pose-belief attributes of `BoxelData`. With M8 on, the planner commits to a pick only when `pose_radius` is within the commit margin (the init fact `obj_pose_known`); otherwise a plan must look at the object first (a pose look; `observe` in a run without a look). Both sides come from the belief, never from the simulator.

**Setting the radius.** A complete detection (`execution_render.detection_complete`: at least 6 pixels, the 3 x 3 x 3 lattice of the box all in view, no lattice point hidden by the robot, another body of the scene or a surface the own segmentation could not name) sets `pose_radius` to the sum of three terms: `DETECTION_PIXEL_NOISE_PX` (1 px) times the larger world displacement of one pixel step along the pinch axis and across it; the camera's yaw noise times the larger xy half-extent; and a completion term, zero when the rectangle fit holds, else half the largest difference between the sorted side lengths of the completed footprint and the tracked rigid extents. `YAW_NOISE` is 9.475 degrees for the eye and 0.202 degrees for the wrist camera, and a fitted yaw below its camera's noise is stored as 0. A partial detection leaves the radius unchanged, except at an object's first registration, where it adds half the completion the footprint received to the formula. The slip fix `pose_radius_keep` (on by default) then caps a later radius at the radius of the detection that set the current bound plus the centre shift since: see [Execution Pipeline](Execution_Pipeline).

**Commit margin.** The smallest pose error a top-down pinch tolerates over the grasp families `sample_grasp` offers for the believed extents: per family `min(gripper_half_open - pinch_half - 2 mm, 0.5 * perp_half)`, with `gripper_half_open` the finger limit (0.04 m). With M9 on and a valid fit the families and spans come from the fitted rectangle.

| Function | Explanation |
|----------|-------------|
| `record_detection(boxel, det, camera, complete, first=False, rigid_ext=None, max_span=0.076)` | Writes a detection into a boxel: fuses its rectangle (M9) and sets the radius as above. `camera` is `'eye'` or `'wrist'`. A no-op while every switch is off. |
| `mark_pose_unknown(boxel)` | Sets `pose_radius` to `inf`: an inferred or disturbed pose (an object lost in transit or loose after a failed release, a post-stack re-pose from an occluded render, an emergency drop out of the camera's view, a topple re-initialization, an object found displaced without a complete detection). A failed pick sets `inf` directly on each body in `PickResult.touched`. |
| `mark_pose_commanded(boxel)` | Sets `pose_radius` to `PLACE_POSE_TOL` (3.609 mm): a pose set from a commanded placement, not observed. |
| `pose_known(boxel, gripper_half_open, max_span, square_tol)` | `pose_radius` is within the commit margin. Never while the body awaits its fit (pick fix B). With `--eye fixed` (`pose_belief.EYE_ONLY`) no camera could lower the radius, so a body that some grasp family fits counts as known. |
| `uses_fitted_pose(boxel)` | M9 is on and the boxel carries a valid yaw and fused extents. |

**Switches.** `pose_belief.SWITCHES` holds `M8`, `M9`, `M10` and `pick_aperture_from_pose`. All are `False` at import; `main()` sets them once per run from `--m8`, `--m9`, `--m10` and `--pick-aperture-from-pose`, each of which defaults to `on`.

- **M8:** the pose-gated pick. In a run with a look, which is every command-line run (`--look` has no `off` value and a look needs `--m8 on`), the planner loads a look domain generated from M8's, and the `look` action gives the pose. Only a caller that plans without a look gets M8's own generated domain `pddl/domain_pddlstream_m8.pddl` with its view-clear sense configurations and the wrist-camera `observe` action.
- **M9:** object-fitted grasps (yaw and extents of the top-face rectangle) in place of the AABB grasp candidates.
- **M10:** a failed pick makes the pose of every registered body its finger pads touched unknown (`PickResult.touched`), and a pick whose pads touched its own target is not retried inside the action.
- **`pick_aperture_from_pose`:** M8's aperture rule. The pads open to the pinch half-width plus `pose_radius` plus 8 mm, capped at the finger limit.

With all four off, `record_detection` and `mark_pose_commanded` write nothing; a caller that plans without a look then runs on the AABB grasps and the domain file `pddl/domain_pddlstream.pddl` (a command-line run refuses `--m8 off`, because its look needs M8).

**Pick fixes.** `pose_belief.PICK_FIXES` holds four further switches, kept apart from `SWITCHES` and set once per run by `main()` from the pick-fix flags:

- **`width_outline` (A, `--grasp-width-outline on` or `top`; default `top` with `--m9 on`):** the pinch is sized on the body's outline, the convex hull of the extreme points of the latest complete fitted detection (`ObjectDetection.outline_xy`), measured along the real pad direction instead of on the registry box. With `top` only the band the pads can touch counts, the top 16.25 mm (`perception.OUTLINE_TOP_DEPTH`). The hull sits on the boxel as the in-memory attribute `body_hull`.
- **`fit_first` (B, `--grasp-fit-first`, off by default):** a body with no fitted pose is not picked from its box until one complete wrist view since it last moved has been taken; then the box sizes the pick. Needs `--m8 on` and `--m9 on`.
- **`aim_fitted` (C, `--grasp-aim-fitted`; default on with `--m9 on`):** the reach check, the blocked-pick descent and the pick aim at one point, the fitted centre (`rect_center`), kept fresh at every box write (`pick_aim_xy`).
- **`size_uncapped` (D, `--fitted-size-uncapped`, off by default):** the fused rectangle is stored as measured, not cut at the 0.076 m grip limit.

These fixes attach further in-memory attributes to a boxel that are not `BoxelData` fields (`body_hull`, `unfit_wrist_views`).

---

## Run Records

A run writes structured records into its run directory (`logs/run_<stamp>/`) next to the human-readable log. This section documents the two record streams that tools read, the run's world counts, and the bridge's episode configuration. The run directory also holds `console_debug.log` (the raw stdout and stderr of the whole process at `--log-level smart`), `telemetry.jsonl` (frame-level poses, velocities and contacts of every body; on by default for headless runs), `boxel_data.json` (the registry as `BoxelRegistry.to_dict()` writes it after the first observation) and `timing_summary.json`, which [Evaluation Framework](Evaluation_Framework) describes. `timing_summary.json` also carries the world counts below, and `world_counts.json` holds the counts while the run is under way.

### Ledger Rows (`ledger.jsonl`)

`RunLogger` opens `<run_dir>/ledger.jsonl`, and `ledger_event(kind, **fields)` appends one JSON object per line: every plan result, every dispatched step and how it ended, the runtime motion re-solve before a move, the commanded place target, and one provenance row per belief change of a shadow fragment. The ledger observes only: arguments are copied out as names and numbers, a write never feeds a decision, and `ledger_event` does nothing while no ledger is open. A failed write is counted and printed, and recorded as `write_errors` when the ledger closes, so a reader can refuse an incomplete ledger. `tools/bridge_gates.py` reads the ledger (`run_ledger`: gates G3, G4, G5, G10, G11, G15, G18, G19 and G21); the curated console reads each row after it is written.

Every row carries:

| Field | Type | Explanation |
|-------|------|-------------|
| `t` | `float` | `time.perf_counter()` at the write. |
| `wall` | `float` | `time.time()` at the write. |
| `kind` | `str` | The event kind. |
| `plan`, `step` | `int` | Present while a dispatcher context is open: the plan counter and the 1-based step within it. `dispatch_begin` opens the context and `dispatch_end` closes it. |

The kinds the pipeline writes:

| Kind | Fields | Written |
|------|--------|---------|
| `ledger_open` | `pid` | When the logger opens the ledger. |
| `ledger_close` | `write_errors` | When it closes. |
| `domain` | `file`, `sha`, `stream_file`, `stream_sha`, `switches` | After the planner loads its domain and stream files; `switches` is `pose_belief.SWITCHES` plus the run's other switches: `sense_over_region`, `interior_regions`, `search_effort_weight`, `search_initial_complexity`, `slip_fixes` (the effective set of the die-slip fixes, as `slip_fixes.spec()` prints it), `look`, `task_search` and `lw1`, and, only when on, `pick_blockers` and `pick_fix_<name>` for each pick fix. |
| `plan` | `plan_id`, `call`, `goal`, `targets`, `actions`, `plan_obj`, `plan_time_s` | After each `plan()` call. `call` is `mission`, or `disposal` for the `(handempty)` plan made when no mission plan exists while an object is held. |
| `step` | `action`, `args`, `plan_obj` | When the dispatcher starts a step. |
| `step_end` | `status` | When the step ends (statuses below). |
| `move_resolve` | `goal_config`, `goal_equal`, `start_diff`, `cargo` | When a move is re-solved at run time from the arm's actual configuration. |
| `at_home_test` | `passed`, `max_abs_err`, `hold_steps`, `consecutive_misses`, `config` | After a move to the declared goal configuration. |
| `sense_result` | `reason`, `continue_` | After a sense (the fields of `ActionResult`). |
| `observe_result` | `obj`, `status`, `lost`, `config` | After an `observe`. `status` is `observe_ok` or `observe_incomplete`; the step ends with that status and the loop replans. |
| `look_reveals` | `config`, `named` | After a look, just before its `look_result` row: the regions and objects that the plan's `reveals` facts name for the look configuration (for the centred look and with `--eye fixed`, the planned region alone; with `--grid-merge on`, the cells of the named boxels). |
| `look_result` | `reason`, `continue_`, `obj`, `region`, `config`, `outcomes`, `hidden`, `reposed`, `found_in`, `registered`, `blocked`, `shrunk`, `swept`, `parked` | After a look (the fields of `LookResult`). A look that does not continue the plan, or that registered a body, ends the step as `look_outcome`; a stale precondition ends it as `stale_precondition`. |
| `lw1_init` | `plan_id`, `call`, `form`, `facts_in`, `facts_out`, `places`, `known_at`, `known_not`, `known_not_sources`, `known_not_more_than_one_source`, `no_note_places`, `closure_known_at_by_elimination`, `closure_known_not_by_exclusion`, `closure_concluded`, `closure_conflicts`, `all_places_known_not` | Only with `--lw1 literals` or `--lw1 fluents` (the boxel look planned with LW1's planning model, `planning/lw1_init.py`): once per plan call, the counts of the translated initial state. |
| `lw1_deduction` | `plan_id`, `step`, `action`, `args` | Only with `--lw1`: a deduction step (`deduce_at_by_elimination`, `deduce_not_elsewhere`) of a plan. Such a step is planned and logged but not executed (`acting/lw1_steps.py`). |
| `lw1_look_none` | `assumed`, `planned`, `left`, `found_in`, `reason` | Only with `--lw1`: after a `look_none` step, the regions assumed seen, the planned region, those still in the registry, and the decision (`look_none_ok`, `look_none_found`, `look_none_blocked`). |
| `place_target` | `boxel`, `target_xy`, `boxel_center_xy` | Before a place, with the commanded target. |
| `belief` | `region`, `op`, `status`, `channel`, plus provenance detail | On every change to a shadow fragment (below). |
| `m7_suspension` | `op`, `region`, plus `bodies` and `seconds` (`start`) or `ended_by` (`end`) | When an M7 suspension starts or ends. `ended_by` is `released`, `resuspended`, the region's later status, or `forgotten` when it left the belief. |
| `sense_discovery` | `body`, `region`, `rediscovery`, `kept`, `recast`, `giveup`, `parked` | With M7 on, once per body a sense finds inside the sensed fragment `region`: whether the body was registered before, its old fragments kept and its fragments cast again, whether its rediscovery give-up stopped the recast, and whether the sensed region was suspended. |
| `interior_region` | `obj`, `cast`, plus `region`, `min_corner`, `max_corner`, `first_observation` (cast) or `reason` (not cast) | When an object whose class declares a cavity is examined for an interior region: `cast` says whether a region was created. |
| `seen_under` | `target`, `cover`, `region`, `pixels` | The first time per target and region that a detection puts the target inside the box of a cover that still stands over its interior region. A note only: the target is not registered and the planner's problem is not changed. `pixels` is the detection's pixel count, `null` at the first observation. |

`step_end.status` is one of `STEP_END_STATUSES`: `ok` (the only value that lets the dispatcher go on to the next step of the plan), `sense_outcome`, `integrity_replan`, `motion_resolve_failed`, `pick_failure`, `place_failure`, `stack_failure`, `empty_hand`, `stale_precondition`, `home_not_reached`, `observe_ok`, `observe_incomplete`, `look_outcome`, `unlabelled`, `action_failed` and `dead`. `unlabelled` is written only when the dispatcher left a step without saying why, and fails gate G3. `action_failed` (an action that returned not ok) and `dead` (a move into a pit or the wumpus's cell) are written by the Wumpus world only; a bridge run never writes them.

A `belief` row has `region` (the fragment ID), `op` (`add`, `forget`, `status` or `remove`), `status` (`unknown`, `found`, `not_here`, `unresolved`, or `null`) and `channel`. The channel names the observation behind the change, taken from the innermost `provenance()` block: `planned_sense_render`, `planned_look_render`, `sweep_render`, `look_sweep_render`, `lost_caster_render`, `strike_park`, `suspension_over` (an M7 suspension whose time is up returns its region to `unknown`) or `superseded_unrendered`; it is `null` when no call site named one. `BeliefState` writes the rows for additions, status changes and forgotten fragments, `BoxelRegistry.remove_boxel` for each SHADOW boxel that leaves the registry.

The TAMPURA bridge adds rows for its episode (`episode`, `driver_clock`, `bridge_timing`, `after_settle`, `main_return_readback`) and for its runtime gates (`gate_phase`, `render`, `plan_call`, `gate_info`, `gate_violation`, `readback_check`, `gate_record`). The Wumpus world writes its own rows beside `plan`, `step` and `step_end` (`wumpus_mission`, `wumpus_think`, `wumpus_action_result`, `wumpus_percept`, `wumpus_result`, `wumpus_files`, `plane_note`): see [Wumpus World](Wumpus_World).

---

### World Eye Records (`eye.jsonl`)

`world_eye.snapshot(tag, ...)` writes one record per snapshot to `eye.jsonl`, and the same snapshot as a human-readable block to `eye.log`. Snapshots are taken at the observation and decision points of the sense-plan-act loop: see [Execution Pipeline](Execution_Pipeline). Ground truth (the true poses, and the simulator's segmentation mask where the environment opts out of the own segmentation) is read for logging only; nothing in the module feeds the registry, the belief or the planner. A snapshot that takes its own picture does so inside `own_eye.no_trace`, which leaves the method's perception state as it was.

| Field | Type | Explanation |
|-------|------|-------------|
| `k` | `int` | Snapshot index, from 1. |
| `tag` | `str` | What the snapshot marks, e.g. `"initial observation (phase 2-4)"` or `"plan#3 planned (7 actions)"`. |
| `t_wall` | `float` | Seconds since the eye was enabled. |
| `sim_step`, `sim_t` | `int`, `float` | Telemetry's step count and simulated time; `null` while telemetry is off. |
| `plan` | `int` | The plan counter. |
| `action` | `str` | The action in progress (the telemetry phase when none is given). |
| `held` | `str` | Name of the held object, if any. |
| `robot` | `dict` | `ee_pos`, `q` (the arm joints) and `fingers`. |
| `camera` | `dict` | `position` and `target` of the fixed camera. |
| `objects` | `list` | One record per scene object (below). |
| `shadows` | `list` | One record per SHADOW boxel: `id`, `aabb`, `caster`, `status` (the belief status) and `blockers`. |
| `free` | `list` | `id` and `aabb` of every free-space boxel. |
| `belief` | `dict` | `target`, `target_found_in`, `unknown`, `known_empty`, `parked`, `occluders_moved`, `on_relations`. |
| `symbolic` | `dict` | The planner's last init facts: `counts` per predicate, and `facts` (selected predicates verbatim). |
| `plan_actions` | `list` | The chosen plan as `"action arg arg"` strings, with the object and boxel names as arguments. |
| `view` | `dict` | A downsampled ASCII picture of the label image (the own segmentation's, or the simulator's mask in an environment that opts out): `rows`, `legend`, `image` (width and height in pixels). |
| `images` | `list` | File names of saved PNGs. |
| `extra` | `dict` | Free-form data the caller attached. |

An `objects` record has `name`, `id`, `role` (`tray`, `occluder` or `target`) and the simulator values `true_pos`, `true_aabb` and `tilt_deg`. When the object has an OBJECT boxel it also carries `believed_aabb`, `believed_pos`, `err_mm` (distance between believed and true centre, in millimetres), `on_surface`, `is_occluder` and `shadow_ids`; otherwise `believed_aabb` is `null`. With a segmentation mask it carries `visible_px` and `hidden_by` (the body the camera sees at the object's centre instead of the object), and with detections `detected` (`px`, `est_min`, `est_max`).

A snapshot that asks for images writes `eye_<k>_camera.png` (the robot's camera) and, under the GUI, `eye_<k>_gui.png`, but only when the run was started with `--save-screenshots on` and `BOXEL_EYE_IMAGES` is not `0`; otherwise `images` is empty. `tools/eye.py` selects and re-renders snapshots.

---

### World Counts (`world/world_counts.py`)

Every episode record carries how often a held object left the gripper outside a place (a drop) and how many bodies the arm or its load knocked (a collision), so that a success can be told from a clean success. `world/world_counts.py` builds and reads the fields and imports no simulator. The counts are the simulator's ground truth, read by the counts mode of `console/telemetry.py`; nothing in the pipeline decides on them. `--world-counts` (`auto`, `on`, `off`; default `auto`) arms them: `auto` and `on` count in every run, headless and under the GUI, also under `--no-telemetry` (the counts mode writes no frames, heartbeats or stream files); `off` counts nothing unless the telemetry recorder runs, and the record then says `not detected`.

| Field | Type | Explanation |
|-------|------|-------------|
| `drops` | `Optional[int]` | Number of drops: a carried body left both finger pads, or the gripper opened on it, outside the release of a place. `None` when nothing could see it. |
| `collisions` | `Optional[int]` | Number of distinct (action, body) pairs of a body the gripper did not hold that moved more than 3 mm after the arm, a body in its grip or a body so knocked touched it, plus the monitor's `knocked_off_table` bodies not among them. `None` when nothing could see it. |
| `drop_detector`, `collision_detector` | `str` | How each count was detected, `cannot happen (kinematic carry)` (TAMPURA's arm), or `not detected`. A 0 is never written where nothing could see the event. |
| `clean_success` | `Optional[bool]` | Success with no drop and no collision: `False` for a failure, `None` for a success whose counts are unknown. |
| `partial_success` | `Optional[bool]` | The goal achieved with at least one drop or collision. `False` for a failure and for a success with both counts 0; `None` for a success with a count nobody could take and no counted event. `success == (clean_success or partial_success)` when both counts are known. |
| `partial_success_why` | `list` | The reasons, from the events: `held object dropped`, `held object hit another object`, `arm hit an object`, `object knocked`. Empty unless `partial_success` is `True`. |
| `partial_only_empty_hand_hit` | `Optional[bool]` | For a partial success: `True` when its only events are the arm running into a body with nothing in the hand; `False` with a drop, a hit by the held body or a hit by a loaded arm; `None` when not partial or when the events do not say whether the hand was empty. |
| `drop_events`, `collision_events` | `list` | The events that were counted (fields below). |
| `drops_noticed` | `Optional[int]` | Losses the robot's own checks noticed. In `timing_summary.json` the split by check is `drops_noticed_by`: `entry` (the place and stack entry assert), `lift` (the re-verify after the post-pick lift) and `carry` (`carry_hold_check`). |
| `collisions_reported` | `Optional[int]` | Moves after which the executor's own contact report named a contact. |
| `counts_cost_s` | `Optional[float]` | Wall time the counting took in the episode, by the observer's own clock. |

A `drop_events` entry has `object`, `phase` (the telemetry phase), `t` (simulated seconds) and `how` (`left the finger pads with no release commanded`, `the gripper opened on it outside the release of a place` or `left the finger pads before the gripper was opened`). A `collision_events` entry has `object`, `phase`, `t`, `moved_mm` (the largest displacement seen in that action), `by` (what touched it first: `arm link <index>`, `held <object>` or `knocked <object>`) and `hand` (the names of the bodies the hand held in that action, empty for an empty hand); a body added from the monitor's `knocked_off_table` verdict has `object`, `phase` and `source` (`knocked_off_table`) instead. `world_counts.json` holds `drops` and `collisions` as these event lists, plus `mode` (`counts` or `recorder`), `steps`, `closed` and `check_s`.

`from_run_dir` reads the fields from a run's `timing_summary.json`, else from its `world_counts.json` (a run that crashed or was killed: the counts up to its end), else reports `not detected`. The bridge driver adds them to `EpisodeConfig.out` and `bridge_episode.json` under its own success test.

---

### EpisodeConfig (`tampura_bridge/policy.py`)

The TAMPURA bridge runs one pipeline episode inside TAMPURA's executing world as a single action, `boxel_episode`. `EpisodeConfig`, a `@dataclass`, is what the driver (`tampura_bridge/run_bridge_on_finddice.py`) hands to that action.

| Attribute | Type | Default | Explanation |
|-----------|------|---------|-------------|
| `seed` | `int` | required | The TAMPURA global seed of the episode. |
| `scene_file` | `str` | required | The scene file TAMPURA's loader reported. |
| `log_dir` | `str` | required | Directory of the run logger (the driver passes `<save_dir>/ours`). |
| `vis` | `bool` | `False` | GUI run. |
| `stop_before_planning` | `bool` | `False` | Return after the first plan-twin sync, before any `plan()` call. |
| `log_level` | `str` | `'smart'` | The pipeline's `--log-level`. |
| `max_plan_time` | `float` | `900.0` | Per-call planner time limit in seconds (`--max-plan-time`). |
| `draw` | `frozenset` | empty | What the GUI draws besides the scene, a subset of `policy.DRAW_KINDS` (`boxels`, `cameras`; the driver's `--draw`, the launcher's `-Draw`). Ignored without the GUI. `boxels` reads only our own registry; `cameras` writes what each of our cameras saw at every render to `camera_dir` and draws each camera's view volume as debug lines and a label. Neither adds a body to the executing world or changes a result. |
| `camera_dir` | `str` | `''` | Absolute directory for the pictures of `--draw cameras` (with `--draw cameras` the driver passes `<save_dir>/cameras`, else it stays empty). |
| `switches` | `dict` | `{}` | Pipeline flags by name with string values, for example `m7`, `m8`, `m9`, `m10`, `pick_aperture_from_pose`, `sense_over_region`, `interior_regions`, `look`, `eye`, `lw1`, `task_search`, `search_effort_weight`, `search_initial_complexity`, `pick_blockers`, the pick fixes `grasp_width_outline`, `grasp_fit_first`, `grasp_aim_fitted` and `fitted_size_uncapped`, `grip_squeeze_mm`, `world_counts`, `corridor_test`, `slip_fixes` (the effective set, `slip_fixes.resolve` of the flag), `save_screenshots`, and the grid flags `baseline`, `grid_scope` and `grid_merge` (always) and `grid_cell_cm`, `grid_hidden_rule` and `grid_xy` (only when not the default). Each becomes the pipeline flag `--<name with hyphens> <value>`. With `grid_scope` `cells` the `episode` ledger row also names `grid_scope`. |
| `out` | `dict` | `{}` | Filled during the episode: `run_dir`, `observation`, `readback_identical`, `gates`, `error`, the settle disclosure and, from the driver, `g13_runtime`, `rewards`, `time_deltas`, `ledger_gates` and `outcome`, then the world counts (see World Counts). |
| `driver` | `dict` | `{}` | The driver's clock stamps and RNG record, written to the ledger as the `driver_clock` row. |

The driver writes `seed`, `scene_file`, `switches` and everything in `out` to `bridge_episode.json` in the save directory.

---

**See Also:**
- [Architecture Overview](Architecture_Overview): How these types flow through the system.
- [Scene Environment](Scene_Environment): Where `ObjectInfo`, `ObjectSpec`, `SceneConfig`, and `CameraObservation` are created, and how detection produces `ObjectDetection`.
- [Spatial Reasoning](Spatial_Reasoning): Where `BoxelData`, `OctreeNode`, and `BoxelRegistry` are populated.
- [Robot Control and Streams](Robot_Control_and_Streams): Where `RobotConfig`, `Trajectory`, `Grasp`, and `RobotModel` are produced, and how `execute_pick` returns a `PickResult`.
- [PDDL Domain Reference](PDDL_Domain_Reference): How these types map to PDDL predicates and atoms.
- [Execution Pipeline](Execution_Pipeline): Where `ActionResult`, the ledger rows, and the world-eye records are written.
- [Evaluation Framework](Evaluation_Framework): How the run directory's `timing_summary.json` is aggregated.

---

[Back to Home](Home)
