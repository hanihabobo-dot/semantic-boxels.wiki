[Back to Home](Home)

# Core Data Structures

## Overview

This page documents all data structures used throughout the Semantic Boxels system. These types are defined across four modules and serve as the shared vocabulary between perception, spatial reasoning, planning, and execution. The structures fall into four categories: scene representation types, the boxel types, planning types, and the belief type.

> **Note on the removed `Boxel` class.** A standalone `Boxel` dataclass formerly lived in `boxel_types.py`. Audit **#35** (2026-04-17) removed it: the codebase now uses **`boxel_data.BoxelData` as the single boxel representation everywhere** -- including the stateless geometry producers (`ShadowCalculator`, `FreeSpaceGenerator`, `CellMerger`, `UniformGridGenerator`). Perception output is a `List[BoxelData]`, not a list of `Boxel`.

---

## Scene Representation Types

### ObjectInfo (`boxel_types.py`)

`ObjectInfo` stores metadata about a single object in the PyBullet scene. It is a `@dataclass`, populated during scene setup and consumed by the boxel generation pipeline.

| Attribute | Type | Explanation |
|-----------|------|-------------|
| `object_id` | `int` | PyBullet body ID. Used for raycasting, collision queries, and constraint creation. |
| `name` | `str` | Human-readable name (e.g., `"red_object"`, `"blue_target"`). Used as the key in all dictionaries and PDDL facts. |
| `position` | `np.ndarray` | World-frame position `[x, y, z]`. |
| `orientation` | `np.ndarray` | Quaternion `[x, y, z, w]`. |
| `size` | `np.ndarray` | Full dimensions `[width, height, depth]`. |
| `is_visible` | `bool` | Whether the object is visible from the camera. Written only by `oracle_detect_objects()`, i.e. only when the harness runs its ground-truth checks — since #P1 step 2 the detection path no longer updates it, and no live code reads it. |
| `is_occluder` | `bool` | Whether this object casts shadows. |
| `is_tray` | `bool` | Whether this is a fixed-base tray support surface (not pickable). Default `False`; added by audit #49. |

---

### ObjectShape (`boxel_env.py`)

An enum defining the supported collision shape types for scene objects.

| Value | String | Description |
|-------|--------|-------------|
| `BOX` | `"box"` | Rectangular cuboid. Used by all current scene presets. |
| `CYLINDER` | `"cylinder"` | Upright cylinder. Used in the mixed-shapes scene preset. |
| `SPHERE` | `"sphere"` | Sphere. Used in the mixed-shapes scene preset. |

---

### ObjectSpec (`boxel_env.py`)

A `@dataclass` specifying the physical properties of a single scene object. Used by `SceneConfig` to parameterize object creation.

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

### SceneConfig (`boxel_env.py`)

A `@dataclass` defining a complete scene: which objects to create, where to place them, and randomization controls.

| Attribute | Type | Default | Explanation |
|-----------|------|---------|-------------|
| `occluders` | `List[ObjectSpec]` | required | Specifications for occluder objects. |
| `targets` | `List[ObjectSpec]` | required | Specifications for target objects. |
| `occluder_positions` | `Optional[List[List[float]]]` | `None` | Fixed XY positions for occluders. `None` = random placement. |
| `target_positions` | `Optional[List[List[float]]]` | `None` | Fixed XY positions for targets. `None` = random placement. |
| `seed` | `Optional[int]` | `None` | Random seed for reproducible random placement. |
| `constrain_to_reach` | `bool` | `False` | Restrict random XY to the robot's reach envelope. |
| `n_hidden_targets` | `int` | `0` | Number of targets placed inside occluder footprints to guarantee hiddenness. |
| `enable_tray` | `bool` | `False` | Spawn a fixed-base tray as a non-pickable support surface (audit #49). |

The factory functions `default_scene()`, `mixed_shapes_scene()`, `stack_scene()`, `scalability_scene()`, and `random_pairs_scene()` produce `SceneConfig` instances -- see [Scene Environment](Scene_Environment).

---

### CameraObservation (`boxel_types.py`)

A `@dataclass` container for the results of a camera observation cycle. Returned by `BoxelTestEnv.get_camera_observation()`. Since #P1 step 2 (2026-08-21) **every field is derived from the rendered observation**: undetected (hidden) objects appear nowhere in it, so their ground-truth poses cannot leak into planning through this structure.

| Attribute | Type | Default | Explanation |
|-----------|------|---------|-------------|
| `visible_objects` | `List[str]` | required | Names of objects **detected** in the render (>= 6 segmentation pixels), spawn order. |
| `object_poses` | `Dict[str, Tuple[np.ndarray, np.ndarray]]` | required | Detected name -> `(estimated AABB-centre position, identity quaternion)`. |
| `boxels` | `Optional[List[BoxelData]]` | `None` | Object + shadow boxels generated from the AABB estimates. |
| `rgb_image` | `Optional[np.ndarray]` | `None` | RGB image `(H, W, 3)` from the TinyRenderer detection pass (both modes). |
| `depth_image` | `Optional[np.ndarray]` | `None` | Depth image `(H, W)` in meters (both modes). |
| `point_cloud` | `Optional[np.ndarray]` | `None` | Full-frame cloud: reserved, still not populated (per-object clouds live inside detection). |
| `seg_mask` | `Optional[np.ndarray]` | `None` | Instance segmentation `(H, W)`, pybullet body ids. |

---

## Boxel Types

### BoxelType (`boxel_data.py`)

An enum classifying boxels into their semantic role.

| Value | String | Description | ID Prefix |
|-------|--------|-------------|-----------|
| `OBJECT` | `"object"` | Bounding box around a detected physical object. | `obj_XXX` |
| `SHADOW` | `"shadow"` | Occluded region where hidden objects may reside. | `shadow_XXX` |
| `FREE_SPACE` | `"free_space"` | Known empty space available for object placement. | `free_XXX` |

---

### BoxelData (`boxel_data.py`)

The **single boxel representation** used throughout the system. A `@dataclass(kw_only=True)` carrying a unique ID, typed classification, AABB geometry, and relational metadata. Instances are stored in the `BoxelRegistry`.

| Attribute | Type | Default | Explanation |
|-----------|------|---------|-------------|
| `id` | `str` | `""` | Unique identifier (e.g., `"obj_006"`, `"shadow_001"`, `"free_042"`). |
| `boxel_type` | `BoxelType` | `FREE_SPACE` | Semantic classification: OBJECT, SHADOW, or FREE_SPACE. |
| `min_corner` | `np.ndarray` | `zeros(3)` | AABB minimum corner `[x_min, y_min, z_min]`. |
| `max_corner` | `np.ndarray` | `zeros(3)` | AABB maximum corner `[x_max, y_max, z_max]`. |
| `object_name` | `Optional[str]` | `None` | Name of the associated object (for OBJECT boxels). |
| `is_occluder` | `bool` | `False` | Whether this object casts shadows. Only relevant for OBJECT boxels. |
| `shadow_boxel_ids` | `List[str]` | `[]` | IDs of shadow boxels cast by this object. Only for occluder OBJECT boxels. |
| `created_by_boxel_id` | `Optional[str]` | `None` | ID of the OBJECT boxel that cast this shadow. Only for SHADOW boxels. |
| `created_by_object` | `Optional[str]` | `None` | Name of the object that cast this shadow. Only for SHADOW boxels. |
| `neighbor_ids` | `Dict[str, List[str]]` | 6 empty lists | Adjacent boxels keyed by `x_pos`, `x_neg`, `y_pos`, `y_neg`, `z_pos`, `z_neg`. |
| `on_surface` | `Optional[str]` | `None` | Name of the supporting surface (e.g., `"table"`). |
| `surface_z` | `Optional[float]` | `None` | Z coordinate of the supporting surface. |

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
| `to_dict()` | `dict` | Serializes to a JSON-compatible dictionary (also embeds `center`, `extent`, `volume`). |
| `from_dict(data)` | `BoxelData` | Class method. Deserializes from a dictionary. |

---

### BoxelRegistry (`boxel_data.py`)

The central container for all boxels in a scene. Provides typed lookup, ID generation, JSON serialization, and a dirty flag that signals when the planner must be re-initialized.

| Member | Type / Signature | Explanation |
|--------|------------------|-------------|
| `boxels` | `Dict[str, BoxelData]` | Primary store, keyed by boxel ID. |
| `dirty` | `bool` (property) | `True` when registry state has changed since the last `mark_clean()`. |
| `mark_clean()` | `-> None` | Clears the dirty flag. |
| `generate_id(prefix="boxel")` | `-> str` | Returns `f"{prefix}_{n:03d}"` and increments the counter. |
| `add_boxel(boxel)` | `-> str` | Inserts a boxel, auto-assigning an ID by type prefix if empty. Enforces unique `object_name` for OBJECT boxels. |
| `get_boxel(boxel_id)` | `-> Optional[BoxelData]` | Retrieves a boxel by ID. |
| `get_boxels_by_type(boxel_type)` | `-> List[BoxelData]` | Returns all boxels of the given type. |
| `get_object_boxels()` / `get_shadow_boxels()` / `get_free_space_boxels()` | `-> List[BoxelData]` | Type-specific shorthands. |
| `remove_boxel(boxel_id)` | `-> Optional[BoxelData]` | Removes and returns a boxel. |
| `get_adjacent_free_boxels(region_min, region_max, exclude_ids=None, tolerance=0.01)` | `-> List[BoxelData]` | Free-space boxels sharing a face with the given AABB. |
| `update_after_place(free_boxel_id, object_boxel_id, placed_min, placed_max, table_surface_height)` | `-> None` | Consumes a free boxel and updates the placed object's boxel after a `place` action. Sets the dirty flag. |
| `to_dict()` | `-> dict` | Serializes the registry plus a summary count breakdown. |
| `save_to_json(filepath)` | `-> None` | Writes the registry to a JSON file. |
| `load_from_json(filepath)` | `-> BoxelRegistry` | Class method. Loads a registry from JSON. |

> The registry is built directly: callers instantiate `BoxelRegistry()` and call `add_boxel()` per boxel. There is no longer a `create_boxel_registry_from_boxels()` factory function.

---

### OctreeNode (`boxel_types.py`)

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

### RobotConfig (`streams.py`)

A `@dataclass` representing a robot arm configuration produced by IK solving during planning.

| Attribute | Type | Default | Explanation |
|-----------|------|---------|-------------|
| `joint_positions` | `np.ndarray` | required | 7 joint angles (radians) for the Franka Panda arm. |
| `name` | `str` | `""` | Unique human-readable label (e.g., `"q_kin_red_object_7"`). |
| `is_heuristic` | `bool` | `False` | Whether produced by a fallback/approximate solver. Plans containing heuristic configs are rejected. |
| `ignored_body_ids` | `frozenset` | `frozenset()` | PyBullet body IDs excluded from collision checks for motions ending at this config. |
| `held_body_ids` | `frozenset` | `frozenset()` | Subset of `ignored_body_ids` physically attached to the end-effector (audit #58). Distinguishes the held object from a stack support. |
| `grasp_ee_offset` | `np.ndarray` | `None` | End-effector-relative offset of the held object. |

`RobotConfig` is hashable and compared **by `name`** -- required for use as a PDDLStream atom.

---

### Trajectory (`streams.py`)

A `@dataclass` representing a collision-free path through joint space, produced by the motion planner.

| Attribute | Type | Default | Explanation |
|-----------|------|---------|-------------|
| `waypoints` | `List[RobotConfig]` | required | Ordered configurations from start to goal. First waypoint = start; last = goal. |
| `name` | `str` | `""` | Unique label (e.g., `"traj_3"`). |

Hashable and compared by `name`. During execution, `waypoints[1:]` are iterated and each is passed to `move_robot_smooth()`.

---

### Grasp (`streams.py`)

A `@dataclass` representing a grasp pose relative to the boxel being grasped.

| Attribute | Type | Default | Explanation |
|-----------|------|---------|-------------|
| `position` | `np.ndarray` | required | Offset `[dx, dy, dz]` from the boxel center to the end-effector target. |
| `orientation` | `np.ndarray` | required | End-effector quaternion `[x, y, z, w]`. Currently always top-down. |
| `name` | `str` | `""` | Unique label (e.g., `"grasp_red_object_4"`). |

Hashable and compared by `name`. The grasp sampler emits top-down grasps at up to two clearances (`_GRASP_Z_OFFSETS = [0.10, 0.06]`), filtered by the 2026-08-21 altitude gate (an offset below the object's boxel half-height + 1 cm is never offered). See [Robot Control and Streams](Robot_Control_and_Streams).

---

## Belief Type

### BeliefState (`belief.py`)

A pure-Python class (no PyBullet or planner dependencies) tracking the robot's knowledge about where the target might be hidden. Constructed as `BeliefState(shadows, target)` and carried across replanning cycles. It was extracted from `test_full_pipeline.py` by audit #26.

| Attribute | Type | Explanation |
|-----------|------|-------------|
| `target` | `str` | Name of the object being searched for. |
| `shadow_status` | `Dict[str, str]` | Maps each shadow ID to `'unknown'`, `'not_here'`, or `'found'`. |
| `target_found_in` | `Optional[str]` | Shadow ID where the target was discovered; `None` until found. |
| `occluders_moved` | `Dict[str, str]` | Maps relocated occluder IDs to their destination boxel IDs. |

**Methods:**

| Method | Explanation |
|--------|-------------|
| `mark_sensed(shadow_id, found)` | Sets the shadow's status to `'found'` or `'not_here'`; updates `target_found_in`. |
| `mark_occluder_moved(occluder_id, destination)` | Records an occluder relocation. |
| `get_unknown_shadows()` | Returns shadow IDs still `'unknown'`. |
| `get_known_empty_shadows()` | Returns shadow IDs marked `'not_here'` -- passed to the planner so it does not re-plan sensing for them. |
| `is_target_found()` | Returns `True` once `target_found_in` is set. |

The belief state is the bridge between execution and replanning: each replan searches strictly fewer shadow candidates than the previous one, because the known-empty set grows monotonically.

---

**See Also:**
- [Architecture Overview](Architecture_Overview) -- How these types flow through the system.
- [Scene Environment](Scene_Environment) -- Where `ObjectInfo`, `ObjectSpec`, and `SceneConfig` are created.
- [Spatial Reasoning](Spatial_Reasoning) -- Where `BoxelData`, `OctreeNode`, and `BoxelRegistry` are populated.
- [Robot Control and Streams](Robot_Control_and_Streams) -- Where `RobotConfig`, `Trajectory`, and `Grasp` are produced.
- [PDDL Domain Reference](PDDL_Domain_Reference) -- How these types map to PDDL predicates and atoms.

---

[Back to Home](Home)
