[Back to Home](Home)

# Spatial Reasoning

## Overview

The spatial reasoning subsystem turns the scene camera's detections (the fixed camera, or the arm camera with `--eye arm`) into a typed spatial map of the workspace. It answers three questions: where the objects are (object boxels), what is hidden behind them (shadow boxels), and where the empty space is (free-space boxels). These three boxel types form the `BoxelRegistry` that the [Planning System](Planning_System) uses as its world model. Object boxels also carry a pose belief, a record of how well the believed centre is known, which decides when the planner may commit to a pick.

Five modules build and maintain the map: `world/shadow_calculator.py`, `world/free_space.py`, `world/cell_merger.py`, `world/uniform_grid.py` and `world/reboxelize.py`. All of them operate directly on `BoxelData`. Five further modules describe how the map is observed and inspected, or add a hiding region of another kind:

| Module | Role |
|--------|------|
| `world/interior_regions.py` | The interior hiding region of a hollow body: the space under a cover (see Interior Hiding Regions). Off by default. |
| `sensing/perception.py` | The per-object detections the object boxels are built from, and the sense grid: where a sense looks inside a shadow fragment and when an endpoint counts as hidden. |
| `sensing/pose_belief.py` | The pose radius, the commit margin and the fusion of fitted rectangles. |
| `sensing/observe_views.py` | The configurations from which the fixed camera sees a shadow region and from which the wrist camera sees an object. |
| `world/world_eye.py` | Textual snapshots of the map and the belief, written to the run directory. |

The map lives in two workspace windows. Both start at the table surface; free space reaches 0.5 m above it.

| Window | x (m) | y (m) | Used by |
|--------|-------|-------|---------|
| Logical workspace | -0.4 to 0.6 | -0.5 to 0.5 | Shadow casts: hit points and fragments are clamped to it. It reaches behind the near table edge so that shadows of objects close to the robot stay covered. |
| Safe table window | -0.1 to 0.7 | -0.4 to 0.4 | Free space (octree and uniform lattice). It is the intersection of the table mesh and the Panda's reach disk, so no free cell overhangs the table. |

---

## Shadow Calculation

**Module:** `world/shadow_calculator.py`, **class:** `ShadowCalculator`

The shadow calculator computes the regions on the table that the camera cannot see because an object stands in front of them. The camera is the calculator's `camera_position`: the fixed camera with `--eye fixed` (the default). With `--eye arm` the observation camera is the arm camera, and the position follows it: `arm_eye.use_start_view` and `arm_eye.follow_arm` copy the arm camera's position into the calculator before every env render, and `register_new_detections` casts from the pose of the render it was given (see [Look and Arm Camera](Look_and_Arm_Camera)). These regions are where hidden targets might reside. `calculate_shadow_boxel(obj_boxel, obstacles, physics_client=None)` returns the fragments of one caster; the caller assigns their IDs.

Only an object that rests on the table casts fragments. For an object whose lowest point is more than 1 cm above the table surface (a held object, or one left in mid-air) the call returns nothing, because such a body has no stable hidden region behind it. The tray is a support surface and never a caster, but it stays in the obstacle list for the other objects' shadows.

### Algorithm

```mermaid
flowchart TD
    A["1. Identify back corners of object AABB"] --> B["2. Cast rays outward from corners"]
    B --> C["3. Collect hit points; clamp to table"]
    C --> D["4. Build initial shadow AABB; subtract occluder"]
    D --> E["5. Two-slab lateral tightening (only if the overhang meets an obstacle)"]
    E --> F["6. Split around intersecting obstacles"]
    F --> G["7. Discard degenerate fragments"]
    G --> H["Shadow Boxels"]
```

**Step 1: back-corner identification.** For each of the 8 corners of the object's AABB, the dot product of `(corner - center)` with the camera-to-object direction decides whether the corner is a back corner. The direction is **projected into the horizontal plane** (its Z component is zeroed before normalising). The shadow model is 2.5-D: ray hits resolve onto the table and the shadow's height is an overestimate, so "back" means "away from the camera across the table", never "down". With the full 3-D direction, a tall narrow occluder close to the camera would classify its four bottom corners as back corners, the hit points would collapse onto the occluder's own footprint, and the subtraction in step 4 would invert the shadow. Corners with a strictly positive dot product are kept; if none qualifies, all 8 are used. An object directly under the camera (a near-zero horizontal distance) falls back to the full 3-D direction.

**Step 2: ray casting.** From each back corner a ray runs away from the camera along the camera-through-corner direction, extended by `max_dist = 5.0` m. One `p.rayTestBatch(..., numThreads=0)` call casts them all. The rays are cast in the default PyBullet client; with `physics_client` set they are cast in that client instead.

**Step 3: hit-point collection.** Hit points are clamped to the logical workspace in x and y and floored at the table height. A ray that misses is projected analytically onto the table plane.

**Step 4: initial AABB and occluder subtraction.** The initial box is the union of the object's AABB and the bounding box of the hit points, clamped to the logical workspace and the table, with its top at least as high as the object. The occluder is then subtracted by moving the shadow's near face to the occluder's far face along the dominant shadow-direction axis. That axis is chosen **in the horizontal plane only** (the mean hit-point direction has its Z component zeroed before `argmax`), so the subtraction always trims a lateral side and cannot clamp the shadow's top down to the occluder's own base. The same horizontal direction is passed to `_subtract_aabb()`, which does not use it.

**Step 5: two-slab lateral tightening.** Rays from the back corners diverge, so the box inherits the full hit-point spread and can overhang the occluder laterally. The tightening applies only when that overhang overlaps an obstacle (another object or an earlier fragment). The shadow is then split at its depth midpoint into a **near slab** (adjacent to the occluder) and a **far slab**. The near slab is clamped on the lateral axes to the occluder's own extent; the far slab keeps the full hit-point spread. The vertical axis keeps the height overestimate. Without such a collision the shadow stays one box.

**Step 6: obstacle splitting.** Every obstacle that overlaps a fragment by more than `AABB_OVERLAP_EPS` (1 mm) on every axis is carved out by `_subtract_aabb()`. A face or edge touch is not an intersection. Touches are the norm: a fragment carved by an object's estimated box ends exactly on that box's faces, on the same floats where the object's own shadow starts. The obstacles are the other objects' boxels plus every fragment of the casters processed earlier (casters are processed in order of name), so overlapping shadows are de-duplicated: each point of occluded space belongs to exactly one fragment.

**Step 7: degenerate filtering.** `_subtract_aabb()` discards a remainder with any half-extent below `MIN_EXTENT = 0.001` m. The two-slab path and the single-box path discard a box with any full extent at or below 1e-6 m, and the single-box path prints a warning when its guard trips. After the horizontal-plane rules the guard is unreachable, so a warning means the occlusion model lost a region.

### AABB Subtraction (`_subtract_aabb`)

When an obstacle overlaps a shadow, the shadow is split by six ordered axis-aligned slab cuts (-X, +X, -Y, +Y, -Z, +Z). Each cut narrows the residual so later cuts carve only what remains, and **every non-degenerate remainder is kept**: the result is the plain set difference of the shadow and the obstacle. The cross-shadow carve in step 6 already de-duplicates fragments, so coverage is exact: the union of all fragments equals the union of the raw shadows minus the solids. A coverage probe over the buildable random-pairs seeds from 0 to 24 and seed 999 finds the centre of every hidden target (44 of 44) inside a fragment, with no fragment overlapping another fragment or an object. `_is_downstream()` stays in the file, unused.

### Limits of the AABB Model

The box is built from back-corner ray hits only and starts at the occluder's back face, so the wedge hidden behind a side face of an off-axis object is never claimed: a lobe 2 cm wide for a lone 5 cm cube, and 114 to 120 cubic centimetres (a 4.9 cm cube's worth) for a taller box in front of a shorter one. The height overestimate and the lateral spread of ground-plane ray hits make roughly 54 to 69 percent of a fragment's volume camera-visible. Fragments therefore over-approximate occlusion in height and lateral spread and under-approximate it in the side lobes.

### Parameters

| Parameter | Value | Explanation |
|-----------|-------|-------------|
| `max_dist` | 5.0 m | Ray length past each back corner. |
| `MIN_EXTENT` | 0.001 m | Minimum half-extent of a remainder produced by `_subtract_aabb()`. |
| `AABB_OVERLAP_EPS` | 0.001 m | Two boxes intersect only when they overlap by more than this on every axis; a touch is not an intersection. |
| Slab guard | 1e-6 m | A two-slab or single-box shadow with any full extent at or below this is not registered. |
| Mid-air margin | 0.01 m | An object whose lowest point is higher above the table than this casts no shadow. |
| `numThreads` | 0 | Lets Bullet choose the thread count for `rayTestBatch`. |

### Sensing a Fragment

A sense classifies one fragment against one render of the fixed camera (`execution.sense_shadow_from_render`; the action itself is described in [Execution Pipeline](Execution_Pipeline)). The render is taken with the GUI's boxel overlay hidden, so the overlay's translucent boxes never intercept an endpoint. The geometry of the classification lives in `perception.sense_ray_slices`. The sense itself, the blocker census (`compute_shadow_blockers`), the lost-object and empty-fragment tests, the sense views (see Observation Views) and the planner's placement-blocking facts all read it, and `grid_would_hit` evaluates the same endpoints against a target box without a render. A fragment's sense grid has one dense and two coarse slices:

- a **dense low slice** 2 cm above the fragment base (or at half the fragment height, if that is lower), with endpoints every 12 mm and at most 64 per axis. At that spacing a target at least 3 cm in each dimension whose centre lies in the fragment has an endpoint inside its body;
- two **coarse slices** of 7 x 7 endpoints at 0.33 and 0.67 of the fragment height.

Slices closer than 4 mm in z collapse into one, so a thin fragment ends up with a single mid-height slice. An endpoint is intercepted when the rendered first surface at its pixel lies more than 3 mm in front of it (`first_surface_interceptors`); the segmentation mask names the interceptor. Endpoints outside the image count as hidden. The plane, the table and the tray walls are never counted as interceptors.

| Outcome | Condition |
|---------|-----------|
| `found_target` | The target's surface intercepts some endpoint. |
| `still_blocked` | The worst slice has more than 5 percent of its endpoints hidden by one of the fragment's blockers or by the robot arm (`SENSE_MARGINAL_BLOCKED_FRACTION = 0.05`). Up to 5 percent hidden endpoints are tolerated and the fragment is classified by the remaining ones. |
| `contains_nontarget` | The view is clear, but another dynamic body intercepts endpoints inside the fragment. |
| `clear_but_empty` | The view is clear and no other body intercepts an endpoint; supports in front of an endpoint do not count. |

The blocker census runs the same grid against one render and lists an object as a blocker of a fragment when removing it is needed to bring every slice under the 5 percent fraction. When no object qualifies, the fragment's creator is listed as a fallback while its box still touches the fragment within 1 cm. The planner turns the census into `blocks_view_at` facts (see [Planning System](Planning_System)); the census is recomputed after every place, after any new registration and after the integrity monitor reports a change. Under `--eye arm` no census is made.

### Shadow Lifecycle

A fragment is cast when its caster enters the registry. The initial observation casts for every detected object (`generate_boxels`, casters in order of name, each carved against the other objects and the fragments cast before it). An object that a later render shows for the first time casts against the other objects and the existing fragments; an object discovered inside a sensed fragment casts against the other objects only. The search target casts no fragments when it is registered later, and the fragments of an object that a sense has rediscovered three times are not recast.

A fragment keeps the geometry it was cast with until a sense shrinks it (see Partial reveal below). Moving the caster does not recompute it; the blocker census is recomputed instead, so `blocks_view_at` follows the relocation. The belief status of a fragment is `unknown`, `not_here`, `found` or `unresolved` (`sensing/belief.py`).

```mermaid
flowchart TD
    A["Fragment cast, status unknown"] --> B{"Planned sense: classify the fragment's grid in one render"}
    B -->|"view clear, nothing inside"| C["clear_but_empty: fragment removed, status not_here"]
    B -->|"some endpoint shows the target"| D["found_target: status found, target registered"]
    B -->|"another body inside"| E["contains_nontarget: fragment removed, body registered with its own fragments"]
    B -->|"a slice over 5 percent hidden"| F["still_blocked: fragment shrinks to the hidden part, one strike"]
    F -->|"third strike"| G["parked: status unresolved, fragment stays"]
```

- **Sweep.** The render of a sense is evidence about every fragment, so after every outcome except `found_target` the sense classifies all other fragments against it. A fragment that renders clear is removed (status `not_here`); a fragment that is still blocked shrinks as described next; a fragment that contains a non-target body is left for a planned sense; a target visible in another fragment is reported and left for the next plan.
- **Partial reveal.** A `still_blocked` fragment shrinks to the padded bounding box of its hidden endpoints (each endpoint padded by half its slice's spacing in x and y and by the gap to the neighbouring slice in z, clamped to the fragment). The shrink happens only when it reveals more than 2 mm on some axis and leaves every extent above 1 mm. The fragment keeps its ID, its status and its strikes.
- **Lost caster.** An object that is not detected while its believed region renders empty on every slice, or whose detection lies below the table, is retired with `retire_lost_objects`. Its object boxel is removed, along with each of its fragments that renders empty; fragments that are still occluded stay as unknown regions without a caster.
- **Rediscovery (M7, `--m7`, default `on`).** When a sense discovers an object that already has a boxel, nothing of its old fragments is dropped without a render. The sweep has just tested every other fragment against the same render: the ones it shows empty are gone (status `not_here`), the ones still hidden were shrunk to the hidden part. Those remaining fragments stay, unknown, and pass to the new object boxel. The recast fragments are carved against every other object box and every existing fragment, so no space is held twice. One `sense_discovery` row per discovered body goes to the ledger. A sense that finds the same body in a fragment for the third time reaches the give-up below.
- **Supersession (`--m7 off`).** The old fragments of the rediscovered object are removed and recast. No render backs this removal, and the ledger says so (`superseded_unrendered`).
- **Rediscovery give-up (M7).** After three rediscoveries of one body its fragments are not recast, so nothing would cover the space it hides. The sensed fragment is then not removed: it is parked as `unresolved` for a suspension of `execution.M7_SUSPEND_S` = 120 s of wall time (`BeliefState.suspend`). When the time is up, `BeliefState.release_suspended` sets it back to `unknown` and the planner is offered it again; a later give-up suspends it again. A suspension ends early, without a release, when a sweep shows the region empty or it leaves the belief. If only suspended regions are left to search, the episode ends with the exit reason `rediscovery_giveup`, without a planner call. Every start and end of a suspension is a `m7_suspension` ledger event, and `timing_summary.json` carries `m7_suspend_s` and `m7_suspensions`. With `--m7 off` the sensed fragment is removed and marked empty.
- **Parking.** A fragment that is `still_blocked` three times, or whose content the render cannot localize three times (a separate counter), is parked: its status becomes `unresolved`, the planner withholds it like an observed-empty fragment, it stays in the registry, and the run summary lists it as unsearched (`blocked_giveup_shadows` in `timing_summary.json`). A parked fragment is never recorded as empty.
- **Ledger.** Every change of a fragment's status and every removal of a fragment from the belief or the registry writes one `belief` row to `ledger.jsonl` in the run directory, naming the channel behind it: `planned_sense_render`, `sweep_render`, `lost_caster_render`, `superseded_unrendered`, `strike_park`, `suspension_over` (a suspended region back to unknown) or, for a look, `planned_look_render`. Gate G5 in `tools/bridge_gates.py` reads these rows and fails a row whose channel it does not recognise.

The wrist-camera observe action touches no fragment and no free cell; it re-poses registered object boxels only (see Observation Views).

---

## Interior Hiding Regions

**Module:** `world/interior_regions.py`, **switch:** `--interior-regions on|off` (default `off`)

A shadow fragment is the space behind an object. An object boxel is solid, so the space under a hollow body, such as an upside-down cup, would be no hiding place at all. An interior region adds that place. It is a `SHADOW` boxel with `region_kind = 'interior'` (a lateral fragment has `'lateral'`), and it is wired like a lateral fragment: registry, belief (status `unknown`), blocker census, planner facts, sense and its grid. The cover blocks the view, so the region is searched by moving the cover away and sensing or looking. Its ID is `interior_of_<object>`, with a `__NN` suffix when it is carved into several parts. `to_dict()` writes `region_kind` only for an interior region.

**When one is created.** With the switch on, an object whose class declares a cavity (`ObjectInfo.cavity`, the inner footprint and height; `None` for a solid body, as for every object of the tabletop scenes) owns one region when all of these hold:

- the cavity holds a target class, resting flat at either quarter turn (`holds`);
- the object rests on the table (its bottom within 1 cm of the surface);
- the region, the cavity's footprint centred on the object's box from the table up to the cavity height (never above the box top), is at least 1 mm thick in every axis.

In the TAMPURA bridge the cavities are `task_spec.HOLLOW_CAVITY`, one per cup class. The region is cast at the first observation (`cast_first_observation`) and for an object registered later, whether discovered in a fragment or detected anew. It is carved against every other object box and every existing fragment, so a point belongs to at most one region, and a remainder narrower than 1 cm is dropped. A placement by the robot casts none. For a body registered after the first observation the region is cast unless its whole footprint lay in free-space boxels, space observed empty before the body stood there (`observed_before`, a 5 x 5 lattice).

**What it does afterwards.** The region is a fixed region of space: moving the cover leaves it where it was. The IDs are kept in the cover's `interior_boxel_ids`, not in `shadow_boxel_ids`, so the rediscovery clean-up and the lost-caster retirement leave them alone; a region leaves the belief only through a render of its own grid.

**A target seen under a cover.** A detection of the target inside the box of a cover that still stands over its region is no pose the robot can use: no wrist view sees it and no grasp reaches it. It is not registered as an object. The module records it as seen under that cover, and while the record holds, the planner is offered only that region (`withheld` returns the other unknown regions, the belief itself is unchanged), so the plan is: move the cover, look, pick. If no plan binds through that region, the record ends (`release`) and is not made again for it, and every unknown region is on offer again. When a look or sense shows the target inside the region with the cover away, `holds_detection` reports it, because the lowest sense slice sits above a target shorter than 2 cm.

How the look action treats a cover that still stands over its region is described in [Look and Arm Camera](Look_and_Arm_Camera).

---

## Free Space Generation (Semantic Baseline)

**Module:** `world/free_space.py`, **class:** `FreeSpaceGenerator`

The free-space generator discretizes the safe workspace volume above the table into cells and keeps the cells that overlap no known boxel, neither an object nor a shadow. The surviving cells are the candidate placement locations for relocated occluders.

### Octree Algorithm

```mermaid
flowchart TD
    A["Root node covers entire workspace"] --> B{"Overlaps any known boxel?"}
    B -->|No| C["Mark FREE, emit FREE_SPACE BoxelData"]
    B -->|Yes| D{"max dimension > min_resolution?"}
    D -->|No| E["Mark OCCUPIED, discard"]
    D -->|Yes| F["Mark MIXED, subdivide into 8 children"]
    F --> B
```

The algorithm is a **breadth-first octree subdivision**. The root covers the safe table window in x and y and the first 0.5 m above the table surface. Each MIXED node splits into 8 octant children. A node becomes a leaf when it is FREE (no overlap) or OCCUPIED (it overlaps a boxel but its longest dimension is at or below `min_resolution`). Overlap is inclusive: a cell that only touches a boxel's face overlaps it. FREE leaves are emitted as `FREE_SPACE` `BoxelData` with empty IDs; the caller assigns IDs through `registry.add_boxel()`.

### `min_resolution` and the Auto-Cell Clamp

The constructor default for `min_resolution` is `0.035` m, but `build_world` in `world/world_setup.py` **overwrites it at run time**. It first computes `auto_cell = partition_extent(...) + 0.01` m, then sets the effective resolution by a three-way branch:

| Baseline | `--min-boxel-size` | Effective resolution |
|----------|--------------------|----------------------|
| `semantic` | not given | `auto_cell` |
| `semantic` | given explicitly | the raw `--min-boxel-size` value (may be finer than `auto_cell`) |
| `uniform` | not applicable | `max(--uniform-cell-size, auto_cell)` |

`partition_extent(objects, target_extent)` (also in `world/world_setup.py`) is the largest extent of any object's size: the plane, table, robot, tray and bodies without a size are left out, and an occluder counts at its own size. When the scene declares a class size bound (`SceneConfig.target_extent`), every target counts at that bound instead of its own size, so a hidden target's true size never sets the partition. A scene without a declared bound, and the TAMPURA bridge (whose sizes are already class sizes), count every body at its own size.

A uniform cell finer than the largest object makes the `boxel_fits` precondition of `place` unsatisfiable, which is why the uniform baseline is clamped to `auto_cell`. The explicit `--min-boxel-size` opt-out lets the semantic baseline produce boxels below `auto_cell` for the anytime-compactness sweep. Every halving of the leaf size adds an octree level along every boundary, so very small values multiply the boundary cells that each re-boxelization produces; the evaluation matrix includes 1 cm and 1 mm leaf sizes (see [Evaluation Framework](Evaluation_Framework)). The resolution actually used is recorded as `effective_min_boxel_size` in the run configuration. Neither knob affects object and shadow boxels, which stay per object and per caster.

### `split_free_boxel`

`split_free_boxel(free_boxel, object_boxel, min_extent=0.005)` subtracts a placed object's AABB from a free-space boxel with the same six-axis slab-cut pattern, keeping all surrounding fragments; fragments below a `0.005` m half-extent are discarded. The pipeline does not call it. After a place the consumed cell is removed and the whole free-space partition is rebuilt (see Re-Boxelization), because fragments carved around an object take their edges from the object's box and never align with the octree grid, so the cell merger could not recombine them.

---

## Cell Merging

**Module:** `world/cell_merger.py`, **class:** `CellMerger`

The octree produces many small free-space cells. The cell merger combines adjacent, axis-aligned cells into larger convex regions to reduce the number of boxels the planner reasons over. (The uniform baseline skips merging; see below.)

### Algorithm

The merger runs iterative greedy passes (up to `max_iterations = 100`):

1. For each pair of free-space boxels, `_try_merge()` checks mergeability.
2. Among all valid merges for a boxel, the one with the highest quality score is selected.
3. The selected pair is merged into a single larger boxel.
4. Repeat until a pass produces no merges.

The merged boxels are fresh `BoxelData` copies without `on_surface` and `surface_z`; `BoxelTestEnv.annotate_free_space_surface()` sets them afterwards. A free cell is tagged `on_surface = "table"` when its bottom lies within 1 cm of the table height and its centre lies inside the safe table window; the `place` action needs that tag.

### Merge Conditions (`_try_merge`)

Two boxels are mergeable along an axis if they are **aligned on the other two axes** (min and max corners match within `tolerance = 1e-4` m) **and adjacent on the merge axis** (one boxel's max face meets the other's min face within tolerance). All three axes are tried.

### Merge Quality (`_merge_quality`)

The quality score is the ratio of the merged boxel's smallest half-extent to its largest. A perfect cube scores `1.0`; an elongated slab scores near `0`. The merger prefers more cubic results.

---

## Free Space Generation (Uniform Baseline)

**Module:** `world/uniform_grid.py`, **class:** `UniformGridGenerator`

The uniform-grid generator is the **baseline** discretization, selected with `--baseline uniform`. Instead of an adaptive octree, it lays a static uniform 3D lattice of equal cubic cells over the same workspace volume.

- The lattice is precomputed once in the constructor and reused by every `generate()` call.
- The default `cell_size` is `0.05` m. `build_world` in `world/world_setup.py` sets it to `max(--uniform-cell-size, auto_cell)` through `set_uniform_cell_size()` (`auto_cell` is the partition extent + 1 cm, above), because a uniform cell finer than the largest object would make placement infeasible.
- `generate()` filters the lattice: a cell is kept as a `FREE_SPACE` boxel only if it overlaps no known boxel. The test is inclusive, as in the octree, so a cell that touches a face is rejected.
- The uniform baseline **skips cell merging**: merging uniform cubes would defeat the strict static lattice that makes the comparison meaningful.

When `use_uniform_grid` is `True`, `BoxelTestEnv.generate_free_space()` dispatches here instead of to the octree. See [Evaluation Framework](Evaluation_Framework) for how the baselines are compared.

---

## Re-Boxelization

**Module:** `world/reboxelize.py`, **function:** `reboxelize_free_space`

After an object moves, a fragment changes or an object appears, the free-space partition is stale. `reboxelize_free_space()` refreshes it between replans:

1. Snapshot the registry's current free-space boxels.
2. Re-run free-space generation over the registry's current OBJECT and SHADOW boxels (octree or uniform grid).
3. Merge the result for the semantic baseline; keep raw cells for uniform.
4. **Diff** the new cells against the snapshot (AABB equality within `1e-4` m): unchanged cells keep their IDs, removed cells are dropped, genuinely new cells are tagged with `annotate_free_space_surface()` and registered.
5. Call `registry.mark_clean()`.

Before each planner call, after the dirty check, the loop records the object, shadow and free-space boxel counts of that plan in `timing_summary.json` (`boxel_counts_per_replan`).

### The Registry Dirty Flag

`BoxelRegistry` carries a `_dirty` flag (exposed as the `dirty` property):

- **Set** by `update_after_place()` (a `place` action consumed a free boxel) and by these changes to the solids: an object boxel re-posed from an observation (`refresh_object_aabbs`, the wrist observe), a newly registered object, a fragment shrunk by a partial reveal, and any event of the world-integrity monitor.
- **Checked** by `plan_or_stop` in `test_full_pipeline.py`, the stage that opens every replan: if `registry.dirty`, `reboxelize_free_space()` runs before its `planner.plan()` call.
- **Cleared** by `mark_clean()` at the end of re-boxelization. The sense handler (`_sense_cleared` in `acting/execution.py`) re-boxelizes directly after `clear_but_empty` and `contains_nontarget`, so the check in `plan_or_stop` then finds the flag clear and skips a second octree and merge pass.

---

## Pose Belief on Object Boxels

**Module:** `sensing/pose_belief.py` (pure numpy), **fields:** on `BoxelData`

Three model tweaks read and write the pose belief. M8 gates the pick on a known pose and adds view-clear sensing and the wrist-camera observe action. M9 grasps the top-face rectangle that the yaw fit finds instead of the AABB. M10 marks a body touched in a failed pick as unknown. Each has a switch (see Switches below).

An object boxel starts as the AABB estimate of the render-based detection: the box around the object's segmented depth pixels, with its bottom extended down onto the support below it (the table, or another detected body) and the shorter side of its footprint extended away from the camera to match the longer (the tray keeps its own footprint). Every later observation re-poses it with its size kept rigid (`refresh_object_aabbs`): the extents are the per-axis maximum of the known extents and the fresh estimate's, the box is centred on the fresh estimate in x and y, and its top is anchored to the estimate's top. A body that the robot arm partly hides in the render keeps its last estimate, and the held object is never re-posed. A toppled body is re-initialised from its raw detection.

The box is the region every consumer reads. Beside it the boxel carries how well its centre is known:

| Field | Meaning |
|-------|---------|
| `pose_radius` | Uncertainty of the centre in x and y, in metres. `inf` marks an unknown pose and is the default; the value is never `None`. |
| `yaw`, `yaw_valid` | The object's yaw from the minimum-area rectangle fitted to its top face, and whether the fit is trusted (at least 30 top-face pixels within 3 mm of the highest point). |
| `body_extents` | The fused rigid extents: along the yaw, across it, and the height. |
| `rect_center` | The x and y centre of the fitted rectangle, the point M9 aims at. |
| `complete_detections` | How many complete detections have set `pose_radius`. |

These fields live in memory only; `to_dict()`, `boxel_data.json` and the ledger do not carry them.

**Radius.** A *complete* detection sets `pose_radius` to the sum of three terms: one pixel of detection noise times the larger world displacement of one pixel step along the two grasp axes; the camera's yaw noise times the larger half-extent of the footprint (of the fitted rectangle when its fit holds, else of the box in x and y); and a completion term, which is zero when the rectangle fit holds and otherwise half the difference between the completed footprint and the tracked rigid extents. A detection is complete when it covers at least 6 pixels, the 3 x 3 x 3 lattice of its box lies inside the image, and no lattice point is hidden by the robot or by any other body. A partial detection leaves the radius alone, except at an object's first registration, where it gets the formula plus half the completion it was given.

**Margin.** The commit margin is the position error that a top-down pinch tolerates for every grasp family the sampler offers for the believed size, so the smallest per-family value. Per family it is the smaller of the clearance left in the open gripper (the 0.04 m finger limit minus half the pinched side minus 2 mm) and a quarter of the side across the pinch, so the pads keep covering at least half of that face. A family wider than the maximum pinch span of 0.076 m is not offered. The pose is **known** when `pose_radius` is at most the margin. With M8 on, the planner emits `obj_pose_known` for such objects. `pick` requires it; `sense` (optimistically), `place`, `place_hiding`, `stack` and `observe` assert it for the object they handle. Before it executes a pick, the dispatcher checks the margin against the belief again and replans when the radius exceeds it, because an earlier `sense` in the plan only assumed the pose.

**Writers.**

| Event | Effect on `pose_radius` |
|-------|-------------------------|
| Complete detection by the fixed camera (refresh, integrity re-pose, first registration) | The formula with the fixed camera's yaw noise. |
| Wrist `observe` | The formula with the wrist's yaw noise. |
| Placement | A complete detection in the post-place render sets the formula. If the arm hides the object, the box is re-posed at the commanded cell with `PLACE_POSE_TOL`. |
| Stack | `PLACE_POSE_TOL` when the object is seen after the drop; an occluded re-pose is inferred and unknown. |
| Failed drop, transit loss, topple, disturbance without a complete detection | `inf`. |
| Body touched by the finger pads in a failed pick (M10) | `inf`, bystanders included. |

**Fusion (M9).** The rectangle of each complete detection is fused into the boxel: its yaw is aligned to the stored one by quarter turns, the extents become the per-axis maximum and are capped at the maximum pinch span, and an observation larger than the stored extents by more than two pixel footprints is not fused. A fitted yaw below its camera's deadband is stored as 0.

**Keeping a finer radius (`pose_radius_keep`, a default slip fix).** `record_detection` takes a `camera` argument (`eye` or `wrist`). With the fix on, a later complete detection of a body the belief already bounds does not loosen the radius beyond what the earlier detection still gives: the radius is `min(r_new, r_ref + |c_new - c_ref|)`, where `r_ref` and `c_ref` belong to the measured detection that set the current bound, and the shift is the larger of the shifts of the box centre and of the fitted rectangle's centre, so the bound holds for whichever centre a pick aims at. The reference is valid only while the radius is the one this rule last wrote and the box stands where that write left it (to 0.5 mm per axis); any other radius writer, or a box moved by a place or a partial re-pose, invalidates it, and a first registration is left as the formula sets it. The fixed camera's yaw does not replace a consistent wrist yaw: the wrist's yaw stays when the two discs overlap and the aligned yaws differ by less than the two cameras' yaw noises together. The extents and the rectangle centre stay the later detection's. See **Slip fixes** in the [Execution Pipeline](Execution_Pipeline) page.

| Constant | Value | Meaning |
|----------|-------|---------|
| `DETECTION_PIXEL_NOISE_PX` | 1 px | Detection noise, declared a priori. |
| `YAW_NOISE`, eye | 9.475 deg | Yaw error of the fixed camera's fit; also its deadband. |
| `YAW_NOISE`, wrist | 0.202 deg | Yaw error of the wrist camera's fit; also its deadband. |
| `PLACE_POSE_TOL` | 3.609 mm | Radius that a commanded placement leaves. |
| `PINCH_CLEARANCE` | 2 mm | Descent clearance on each side of a pinch. |
| `PERP_COMMIT_FRACTION` | 0.5 | Share of the face across the pinch that the pads must keep covering. |

The yaw noises and `PLACE_POSE_TOL` are 95th percentiles measured against ground truth on this repository's own scene objects, a die-sized box on the empty table and synthetic renders (`tools/_calib_pose_noise.py`), never on a TAMPURA layout.

**Consumers.** `sample_grasp` offers grasps at the fitted yaw when M9 is on and the boxel has a valid yaw, and the AABB grasps otherwise (with `grasp_wrist_home` on, each yaw may be replaced by its pad-swapped twin, `pose_belief.wrist_home_twin`). `execute_pick` opens the pads to the pinch half-width plus `pose_radius` plus 8 mm when `--pick-aperture-from-pose` is on, capped at the finger limit. Objects whose radius exceeds their margin get look views (next section).

---

## Observation Views

**Module:** `sensing/observe_views.py`, **class:** `ObserveViews`

With M8 on, the planner needs to know from which robot configuration the fixed camera sees a shadow region and from which one the wrist camera sees an object. `ObserveViews` computes these configurations at every planner init, once per `plan()` call, as **static init facts**. Each candidate is judged by the same render test the executor applies: the plan twin (a second, DIRECT-mode PyBullet client, `env.plan_client_id`) is posed with the candidate's joints, its bodies stand where the belief puts them, one TinyRenderer pass is taken, and `first_surface_interceptors` is evaluated on the sense grid of a region or on the 3 x 3 x 3 lattice of an object's box. Nothing reads the executing world. Static facts, not test streams, give the search the complete set up front, where a stream would let it try every sampled configuration at the cost of a search round each.

Every configuration gets its own pseudo-boxel `view__<name>` (`is_view`, `config_for_boxel`), which is not a registry boxel.

| View | Fact | Candidates | Passes when |
|------|------|------------|-------------|
| Sense view | `sense_view ?q ?region` | The current configuration, `q_home` and three retracted arm poses (0.30 m from the robot base at bearings of -60, 0 and +60 degrees, 0.40, 0.45 and 0.40 m above the table). | The arm hides at most 5 percent of every sense slice of the region in the twin's render of the fixed camera. |
| Look view | `look_config ?q ?object` | The wrist camera straight down over the believed centre (the fitted rectangle's centre when the yaw is valid), 0.20 m and 0.30 m above the box top, at wrist yaws of 0 and 90 degrees. | An IK solution exists, the configuration is collision-free, the whole believed box is inside the wrist image with 8 px to spare, and no lattice point is hidden by another body or the robot. |
| Over-region view | `sense_view`, `config_for_boxel`, `kin_solution` | The target's own first pick configuration over the region. | The sense-view rule above holds with the arm there. |

The current configuration and `q_home` are tested for every region still to be sensed, and all passing ones are kept. The retracted poses, which must also be collision-free, are tested only for regions that neither serves. A region with no passing configuration falls back to the current configuration. Look views are computed for every object that is not held, not parked and not given up on for grasping, whose pose is not known and whose margin is defined, at most four per object.

**Over-region sense.** With `--sense-over-region on`, `over_region_facts` offers a further option for every (target, region) pair on which the sense may ground. It takes the grasp and configuration that the streams would yield for the target's pick over the region, renders the twin with the arm there, and on a pass adds the facts that let a plan place, move over the region, sense and pick without another move. A region that the arm would block gets no such facts and is sensed from one of the sense views above.

**Observe action.** `observe(?o ?q)` takes one wrist render at a look view and re-poses every registered object that the render shows completely, with the wrist camera's noise. It registers nothing new and touches no fragment or free cell. Every observe ends the plan and a replan follows from the re-posed belief (see [Execution Pipeline](Execution_Pipeline)). An observe that does not bring the object within its margin removes that look view; after three such strikes, or when no look view is left, the object is parked and offered no further look views. The strikes reset when the object is re-registered or re-posed by more than 1 mm. An object that the wrist does not see at all while its believed region renders empty takes the lost-caster path, without a strike.

---

## Registry Construction

The `BoxelRegistry` ([Core Data Structures](Core_Data_Structures)) is built directly, in two steps of `world/world_setup.py`. `first_observation` takes the camera observation (`env.get_camera_observation()`), whose object and shadow boxels `generate_boxels()` builds from the render-based detections. It carves free space around them, merges for the semantic baseline, and tags the free cells with `annotate_free_space_surface()`. `build_registry` instantiates `BoxelRegistry()`, calls `add_boxel()` for every boxel, records the pose belief of the initial registrations (a no-op while all four switches are off), casts the interior regions with `--interior-regions on`, and saves the registry as `boxel_data.json`, which is copied into the run directory. The file is the initial snapshot; the planner reads the live registry.

The producers assign most IDs. An object boxel's ID is the object's name. The shadow fragments of the initial observation are `shadow_of_<object>`, with a suffix `__NN` when an occluder has several fragments. Free-space cells and fragments cast later get `free_NNN` and `shadow_NNN` from `add_boxel()`. Shadow-to-object links (`created_by_boxel_id`, `created_by_object`, `shadow_boxel_ids`) are set when the fragments are cast, and any object or shadow boxel whose bottom lies within 1 cm of the table is tagged `on_surface = "table"`. `add_boxel()` refuses a second OBJECT boxel for an `object_name` that another boxel already holds, and `remove_boxel()` writes a ledger row when a shadow fragment leaves.

**In the TAMPURA bridge.** `tampura_bridge/env_adapter.py` runs this code over TAMPURA's find_dice world. It takes the camera and the workspace window from the task specification, and the window bounds the free space and the placement. The shadow caster takes a different table: TAMPURA's shortened table (`shadow_table_ranges()`, read from `get_shortened_table_dims`, the region its place sampler draws from). The generator can put a cup outside the window, and a shadow clamped to the window would come out empty or reversed, so the shadow clamp uses the wider table. It sets `shadow_raycast_client` to the plan twin, whose bodies are posed from the believed object boxes; a body without a boxel is parked below the table, so the shadow rays do not meet bodies the robot has not seen. Each object's `ObjectInfo.cavity` is the class's `task_spec.HOLLOW_CAVITY` entry (class knowledge like the size, no pose), or `None` for a class without one; only `--interior-regions on` reads it. Detection, boxel generation and re-boxelization are the code described on this page.

---

## Inspecting the Map: The World Eye

**Module:** `world/world_eye.py`, **tool:** `tools/eye.py`

A run writes two files that let a reader rebuild the map at any moment without a GUI. `eye.log` holds one human-readable block per snapshot and `eye.jsonl` one JSON record. Snapshots are taken at the initial observation, after every plan, before every executed action, after every place and stack, at every sense observation and at the end of the run. Each one lists:

- every object with its true pose (read for logging only), its believed box, the error between the two in millimetres, whether the camera sees it and what hides it;
- every shadow fragment with its box, caster, belief status and blockers;
- the free cells (the log block gives their number, the JSON record their boxes);
- the belief sets (unknown, known empty, parked fragments, moved occluders);
- the planner's last init facts, as counts per predicate with selected facts spelled out (among them `obj_pose_known`, `is_view`, `sense_view` and `look_config`);
- an ASCII picture of the camera view.

The entries that need a render (the visible pixels, what hides an object, the ASCII picture) appear only in the snapshots that carry one: the initial observation, every sense observation and the final state, plus the placements and stacks under `--save-screenshots on`. The planner's init facts are recorded in the snapshot after each plan and in the final one.

Nothing in `world/world_eye.py` feeds the registry, the belief or the planner. `tools/eye.py` selects a snapshot by index, plan, simulation step, wall time or tag, compares two snapshots (`--diff`) and audits the run (`--audit`).

The camera and GUI images (`eye_<k>_camera.png`, and `eye_<k>_gui.png` under the GUI) are debugging aids. They are written only with `--save-screenshots on`, and `BOXEL_EYE_IMAGES=0` (set by the cluster job scripts) vetoes them. `tools/prune_screenshots.ps1` removes those older than seven days.

---

## Switches

| Flag | Default | Effect on the map |
|------|---------|-------------------|
| `--baseline semantic` or `uniform` | `semantic` | Octree with merging, or the static lattice. |
| `--uniform-cell-size F` | `0.05` | Edge of a uniform cell in metres; raised to `auto_cell`. |
| `--min-boxel-size F` | unset | Octree leaf floor for the semantic baseline; unset uses `auto_cell`. |
| `--sense-gate off` or `strict` | `off` | `off`: every view-clear fragment is sensable. `strict`: only fragments in which a target-class box can rest fully occluded. |
| `--m8 on` or `off` | `on` | Pose-gated pick, view-clear sense configurations and the wrist observe action; loads the generated `pddl/domain_pddlstream_m8.pddl` (see [PDDL Domain Reference](PDDL_Domain_Reference)). Off loads `pddl/domain_pddlstream.pddl` unchanged. |
| `--m9 on` or `off` | `on` | Grasps fitted to the top-face rectangle instead of the AABB candidates. |
| `--m10 on` or `off` | `on` | A body that the finger pads touch in a failed pick gets an unknown pose; a pick whose pads touched the target is not retried inside the action. |
| `--pick-aperture-from-pose on` or `off` | `on` | The pads open to the pinch half-width plus `pose_radius` plus 8 mm. |
| `--sense-over-region on` or `off` | `on` | With M8 on, the over-region sense views. |
| `--m7 on` or `off` | `on` | A sense that finds a registered body again keeps its still-hidden fragments and carves the recast against every fragment; the give-up after three rediscoveries suspends the region for 120 s. Off drops the old fragments unrendered. |
| `--interior-regions on` or `off` | `off` | The space under a hollow body is a hiding region (see Interior Hiding Regions). |
| `--eye fixed` or `arm` | `fixed` | The camera that casts the shadows and takes the images; `arm` needs a look mode (see [Look and Arm Camera](Look_and_Arm_Camera)). |
| `--save-screenshots on` or `off` | `off` | The world eye's PNG images. |
| `--show-free` | off | Draws the free-space cells in the GUI overlay, which otherwise shows objects and shadows. |
| `--no-boxel-viz` | off | Keeps the GUI but draws no boxel boxes or labels. |

The pose-belief switches (M8, M9, M10 and the aperture rule) are set once per run from the command line. With all four off, detections write no pose belief.

---

**See Also:**
- [Core Data Structures](Core_Data_Structures): `BoxelData`, `OctreeNode`, `BoxelRegistry`.
- [Scene Environment](Scene_Environment): the camera, the detections, and where `generate_boxels()` and `generate_free_space()` are called.
- [Planning System](Planning_System): how the `BoxelRegistry` feeds PDDL problem construction.
- [PDDL Domain Reference](PDDL_Domain_Reference): `sense_view`, `look_config`, `observe` and `obj_pose_known`.
- [Robot Control and Streams](Robot_Control_and_Streams): the grasp sampler and the pick that read the pose belief.
- [Execution Pipeline](Execution_Pipeline): the sense and observe handlers.
- [Evaluation Framework](Evaluation_Framework): the semantic-vs-uniform baseline comparison.

---

[Back to Home](Home)
