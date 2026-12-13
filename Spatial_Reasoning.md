[Back to Home](Home)

# Spatial Reasoning

## Overview

The spatial reasoning subsystem turns the camera's detections into a typed spatial map of the workspace. The camera is the arm camera (`--eye arm`, the default) or, with `--eye fixed`, the table's fixed overview camera. The map answers three questions: where the objects are (object boxels), what is hidden (hidden regions: shadow boxels behind objects, `unseen_NNN` boxels for the part of the table the first image does not show, and interior regions under a hollow body), and where the empty space is (free-space boxels). These boxel types form the `BoxelRegistry` that the [Planning System](Planning_System) uses as its world model. Object boxels also carry a pose belief, a record of how well the believed centre is known, which decides when the planner may commit to a pick.

Flags choose one of three forms of the map. Which arm a statement on this page is about is named where it matters.

| Arm | Flags | What the planner is told |
|-----|-------|--------------------------|
| Octree arm | `--baseline semantic` (the flag's default) | Object boxels, hidden regions and free-space boxels; the free space is an octree merged into larger boxels. |
| Full grid of cells | `--baseline uniform --grid-scope cells` (`--grid-cell-cm N` sets the cell size) | The cells of one lattice over the workspace and nothing else; each cell is free, occupied or unknown, and a block has no place of its own, it stands in the cells that hold its depth points. |
| Voxbox (the paper's semantic discretization) | the full grid with `--grid-merge on` | The same cells, merged by type into boxels right before every plan call. |

`--baseline uniform` alone (`--grid-scope free`, the default of that flag) is the earlier uniform baseline: object and shadow boxels as in the octree arm, and a static lattice of free cells in place of the octree. `--grid-scope all` puts the lattice over the whole workspace and keeps the objects' own boxels.

Six modules build and maintain the map: `world/shadow_calculator.py`, `world/free_space.py`, `world/cell_merger.py`, `world/uniform_grid.py`, `world/voxbox.py` and `world/reboxelize.py`. All of them operate directly on `BoxelData`. Further modules describe how the map is observed and inspected, or add a hiding region of another kind:

| Module | Role |
|--------|------|
| `sensing/arm_eye.py` | The arm camera as the map's eye: the start view, the part of the table the first image does not show (`unseen_boxels`), the seen rule and the image-frame tests (see [Look and Arm Camera](Look_and_Arm_Camera)). |
| `world/interior_regions.py` | The interior hiding region of a hollow body: the space under a cover (see Interior Hiding Regions). On by default. |
| `sensing/perception.py` | The per-object detections the object boxels are built from, and the sense grid: where a look or sense checks inside a region and when an endpoint counts as hidden. |
| `sensing/own_segmentation.py`, `world/own_eye.py` | The label image that detections and checks read on our table: the method's own segmentation (depth clusters named from the object models, the robot removed by a self filter). The TAMPURA bridge keeps the simulator's mask (`OWN_SEGMENTATION = False`, `tampura_bridge/env_adapter.py`). |
| `sensing/pose_belief.py` | The pose radius, the commit margin and the fusion of fitted rectangles. |
| `sensing/look_views.py`, `sensing/observe_views.py` | The viewpoints of the look action, and the configurations of the `sense` and `observe` actions of a run without a look (see Observation Views). |
| `world/world_eye.py` | Textual snapshots of the map and the belief, written to the run directory. |

The map lives in up to three workspace windows. All start at the table surface; free space reaches 0.5 m above it, except in the lattice of `--grid-scope cells` (the full grid and voxbox), which ends at a fixed height (see Free Space Generation (Uniform Baseline)).

| Window | x (m) | y (m) | Used by |
|--------|-------|-------|---------|
| Logical workspace | -0.4 to 0.6 | -0.5 to 0.5 | Shadow casts: hit points and fragments are clamped to it. It reaches behind the near table edge so that shadows of objects close to the robot stay covered. |
| Safe table window | -0.1 to 0.7 | -0.4 to 0.4 | Free space of the octree arm, and the unseen regions of the first image. It is the intersection of the table mesh and the Panda's reach disk, so no free cell overhangs the table. |
| Grid window | -0.1 to 0.4 | -0.4 to 0.4 | The lattice of `--baseline uniform`: the safe table window cut at the arm's flat reach (`REACH_LIMIT_M` = 0.80 m, measured from the robot base). The last cell of an axis is cut at the window's edge, so the cells fill the window exactly. The values are those of our table, whose robot base is at (-0.4, 0). |

---

## Shadow Calculation

**Module:** `world/shadow_calculator.py`, **class:** `ShadowCalculator`

The shadow calculator computes the regions on the table that the camera cannot see because an object stands in front of them. The camera is the calculator's `camera_position`: the arm camera with `--eye arm` (the default), whose position follows the arm: `arm_eye.use_start_view` and `arm_eye.follow_arm` copy the arm camera's position into the calculator before every env render, and `register_new_detections` casts from the pose of the render it was given (see [Look and Arm Camera](Look_and_Arm_Camera)). With `--eye fixed` it is the table's fixed overview camera. These regions are where hidden targets might reside. `calculate_shadow_boxel(obj_boxel, obstacles, physics_client=None)` returns the fragments of one caster; the caller assigns their IDs.

This section is about the octree arm and the earlier `--grid-scope free` and `all` grids. With `--grid-scope cells` (the full grid and voxbox) no shadow fragment is cast: `generate_boxels` returns the object boxels only, and the unknown cells come from the rays of the first image (see Free Space Generation (Uniform Baseline)).

Only an object that rests on the table casts fragments. For an object whose lowest point is more than 1 cm above the table surface (a held object, or one left in mid-air) the call returns nothing, because such a body has no stable hidden region behind it. The tray is a support surface and never a caster, but it stays in the obstacle list for the other objects' shadows.

### Algorithm

```mermaid
flowchart TD
    A["1. Identify back corners of object AABB"] --> B["2. Cast rays outward from corners"]
    B --> C["3. Collect hit points; clamp to table"]
    C --> D["4. Build initial shadow AABB; subtract occluder"]
    D --> E["5. Two-slab lateral tightening (only if the overhang meets an obstacle)"]
    E --> E2["5b. Behind rule: keep only the pieces the caster hides (arm and fixed camera runs)"]
    E2 --> F["6. Split around intersecting obstacles"]
    F --> G["7. Discard degenerate fragments; merge the pieces"]
    G --> H["Shadow Boxels"]
```

**Step 1: back-corner identification.** For each of the 8 corners of the object's AABB, the dot product of `(corner - center)` with the camera-to-object direction decides whether the corner is a back corner. The direction is **projected into the horizontal plane** (its Z component is zeroed before normalising). The shadow model is 2.5-D: ray hits resolve onto the table and the shadow's height is an overestimate, so "back" means "away from the camera across the table", never "down". With the full 3-D direction, a tall narrow occluder close to the camera would classify its four bottom corners as back corners, the hit points would collapse onto the occluder's own footprint, and the subtraction in step 4 would invert the shadow. Corners with a strictly positive dot product are kept; if none qualifies, all 8 are used. An object directly under the camera (a near-zero horizontal distance) falls back to the full 3-D direction.

**Step 2: ray casting.** From each back corner a ray runs away from the camera along the camera-through-corner direction, extended by `max_dist = 5.0` m. One `p.rayTestBatch(..., numThreads=0)` call casts them all. The rays are cast in the default PyBullet client; with `physics_client` set they are cast in that client instead.

**Step 3: hit-point collection.** Hit points are clamped to the logical workspace in x and y and floored at the table height. A ray that misses is projected analytically onto the table plane.

**Step 4: initial AABB and occluder subtraction.** The initial box is the union of the object's AABB and the bounding box of the hit points, clamped to the logical workspace and the table, with its top at least as high as the object. The occluder is then subtracted by moving the shadow's near face to the occluder's far face along the dominant shadow-direction axis. That axis is chosen **in the horizontal plane only** (the mean hit-point direction has its Z component zeroed before `argmax`), so the subtraction always trims a lateral side and cannot clamp the shadow's top down to the occluder's own base. The same horizontal direction is passed to `_subtract_aabb()`, which does not use it.

**Step 5: two-slab lateral tightening.** Rays from the back corners diverge, so the box inherits the full hit-point spread and can overhang the occluder laterally. The tightening applies only when that overhang overlaps an obstacle (another object or an earlier fragment). The shadow is then split at its depth midpoint into a **near slab** (adjacent to the occluder) and a **far slab**. The near slab is clamped on the lateral axes to the occluder's own extent; the far slab keeps the full hit-point spread. The vertical axis keeps the height overestimate. Without such a collision the shadow stays one box.

**Step 5b: behind rule.** The ray box still holds space that the camera sees. With `split_min_side` set, which `build_world` does in every run with `--eye arm` or `--eye fixed` (`world/world_setup.py`), `_behind_only` keeps only the part of each box that lies behind the caster. `behind_planes(camera, lo, hi)` gives that space as half-spaces: beyond every face of the caster's box that the camera sees, and inside the planes through the camera and each edge of the box's outline (`None` when the camera is inside the box). `behind_pieces` splits the box as an octree, breadth first and only where it is mixed: a node with no volume behind the caster is dropped; a node wholly behind it is kept, its x or y side over `max_fragment_side` halved where the minimum allows; any other node is halved on every side whose halves stay at least `split_min_side` long; a node that cannot be halved is kept whole although the camera sees part of it. `split_min_side` is the minimum boxel size (`arm_eye.min_boxel_side`: the octree's floor, which is the automatic cell unless `--min-boxel-size` is given). The pieces are merged by the free-space merger with no x or y side over `max_fragment_side`, which is `arm_eye.HIDDEN_MAX_SIDE_M` = 0.40 m; a piece that the minimum keeps whole may be longer.

With the seen rule on (`--seen-rule on`; the octree arm only, and only for the shadows cast at the first image), a node that the minimum keeps whole while the image shows part of it is dropped as seen when the part out of sight cannot hold a whole cube of the scene's smallest object (`SeenRule.test`, `sensing/arm_eye.py`). The node's box is then neither a hidden region nor free space at the first free-space cut.

**Step 6: obstacle splitting.** Every obstacle that overlaps a fragment by more than `AABB_OVERLAP_EPS` (1 mm) on every axis is carved out by `_subtract_aabb()`. A face or edge touch is not an intersection. Touches are the norm: a fragment carved by an object's estimated box ends exactly on that box's faces, on the same floats where the object's own shadow starts. The obstacles are the other objects' boxels plus every fragment of the casters processed earlier (casters are processed in order of name), so overlapping shadows are de-duplicated: each point of occluded space belongs to exactly one fragment.

**Step 7: degenerate filtering.** `_subtract_aabb()` discards a remainder with any half-extent below `MIN_EXTENT = 0.001` m. The two-slab path and the single-box path discard a box with any full extent at or below 1e-6 m, and the single-box path prints a warning when its guard trips. After the horizontal-plane rules the guard is unreachable, so a warning means the occlusion model lost a region. With the behind rule on, the surviving pieces are merged again under the 0.40 m limit and not cut any further. Without it (`split_min_side` is `None`, as for a caller that sets neither eye mode) `_cap_fragments` cuts a fragment longer than `max_fragment_side` in x or y into equal cells, when a cap is set, and returns it as it is otherwise.

### AABB Subtraction (`_subtract_aabb`)

When an obstacle overlaps a shadow, the shadow is split by six ordered axis-aligned slab cuts (-X, +X, -Y, +Y, -Z, +Z). Each cut narrows the residual so later cuts carve only what remains, and **every non-degenerate remainder is kept**: the result is the plain set difference of the shadow and the obstacle. The cross-shadow carve in step 6 already de-duplicates fragments, so coverage is exact: the union of all fragments equals the union of the shadow boxes (after the behind rule) minus the solids. `_is_downstream()` stays in the file, unused.

### Limits of the AABB Model

The box is built from back-corner ray hits only and starts at the occluder's back face, so the wedge hidden behind a side face of an off-axis object is never claimed. The height overestimate and the lateral spread of ground-plane ray hits make the box larger than the occluded space; the behind rule (step 5b) cuts the space the camera sees out of it, down to the minimum boxel size, and keeps a piece whole where the minimum allows no cut. Fragments therefore over-approximate occlusion in height and, at the minimum size, in lateral spread, and under-approximate it in the side lobes.

### Parameters

| Parameter | Value | Explanation |
|-----------|-------|-------------|
| `max_dist` | 5.0 m | Ray length past each back corner. |
| `max_fragment_side` | 0.40 m (`arm_eye.HIDDEN_MAX_SIDE_M`) | Longest x or y side of a merged hidden region; set with the behind rule. |
| `split_min_side` | the minimum boxel size | Shortest side a piece of the behind rule is halved to; `None` leaves the rule off. |
| `MIN_EXTENT` | 0.001 m | Minimum half-extent of a remainder produced by `_subtract_aabb()`. |
| `AABB_OVERLAP_EPS` | 0.001 m | Two boxes intersect only when they overlap by more than this on every axis; a touch is not an intersection. |
| Slab guard | 1e-6 m | A two-slab or single-box shadow with any full extent at or below this is not registered. |
| Mid-air margin | 0.01 m | An object whose lowest point is higher above the table than this casts no shadow. |
| `numThreads` | 0 | Lets Bullet choose the thread count for `rayTestBatch`. |

### Sensing a Fragment

A look classifies each region its one render holds (`look_action._judge`, described in [Look and Arm Camera](Look_and_Arm_Camera)). `_judge` calls `execution.sense_shadow_from_render`, the classification described here, and then counts the hidden endpoints again with the look's own rule. The `sense` action, which only a caller without a look reaches (the command line has no `--look off`), classifies one fragment against one render of the fixed camera with the same function (see [Execution Pipeline](Execution_Pipeline)). The render is taken with the GUI's boxel overlay hidden, so the overlay's translucent boxes never intercept an endpoint. The geometry of the classification lives in `perception.sense_ray_slices`. The look, the sense, the blocker census (`compute_shadow_blockers`, a run without a look only), the lost-object and empty-fragment tests, the look's viewpoint tests and the planner's placement-blocking facts all read it, and `grid_would_hit` evaluates the same endpoints against a target box without a render (only a diagnostic line of `test_full_pipeline.py`, which names the fragment that holds a hidden target, calls it; no planning or execution code does). A region's sense grid has one dense and two coarse slices:

- a **dense low slice** 2 cm above the fragment base (or at half the fragment height, if that is lower), with endpoints every 12 mm and at most 64 per axis. At that spacing a target at least 3 cm in each dimension whose centre lies in the fragment has an endpoint inside its body;
- two **coarse slices** of 7 x 7 endpoints at 0.33 and 0.67 of the fragment height.

Slices closer than 4 mm in z collapse into one, so a thin fragment ends up with a single mid-height slice. An endpoint is intercepted when the rendered first surface at its pixel lies more than 3 mm in front of it (`first_surface_interceptors`); the label image names the interceptor: on our table the method's own segmentation, where a surface it cannot name is labelled `UNIDENTIFIED` and hides like an occluder. An endpoint outside the image is never claimed observed: the sense counts it as hidden once some occluder or the robot hides an endpoint of the region, and the look always counts it as hidden. The plane, the table and the tray walls are never counted as interceptors.

| Outcome | Condition |
|---------|-----------|
| `found_target` | The target's surface intercepts some endpoint. |
| `still_blocked` | The worst slice has more than 5 percent of its endpoints hidden by an occluder (a registered body that does not stand in or at the region, or an unnamed surface) or by the robot arm (`SENSE_MARGINAL_BLOCKED_FRACTION = 0.05`). Up to 5 percent hidden endpoints are tolerated and the region is classified by the remaining ones. |
| `contains_nontarget` | The view is clear, but another dynamic body intercepts endpoints inside the region. |
| `clear_but_empty` | The view is clear and no other body intercepts an endpoint; supports in front of an endpoint do not count. |

The look counts again after the sense: it counts every endpoint outside the image, and every endpoint behind a body that stands in or at the region (outside that body's box grown by 5 mm), as hidden. A region the render shows less completely than that tolerance allows is `still_blocked`, never `contains_nontarget` or `clear_but_empty`. With `--grid-scope cells` the look's test is the cell rule instead: an endpoint is hidden when it is outside the image or any surface stands in front of it, and a cell is blocked when more than `--grid-hidden-rule`'s share of all its endpoints is hidden (any hidden endpoint with the default `any`).

The blocker census (`compute_shadow_blockers`) runs the same grid against one render and lists an object as a blocker of a fragment when removing it is needed to bring every slice under the 5 percent fraction. When no object qualifies, the fragment's creator is listed as a fallback while its box still touches the fragment within 1 cm. The planner turns the census into `blocks_view_at` facts (see [Planning System](Planning_System)); the census is recomputed after every place, after any new registration and after the integrity monitor reports a change. A run with `--eye arm` or `--eye fixed` makes no census; the look's viewpoint facts name what hides a view per configuration instead.

### Shadow Lifecycle

A fragment is cast when its caster enters the registry. The initial observation casts for every detected object (`generate_boxels`, casters in order of name, each carved against the other objects and the fragments cast before it). An object that a later render shows for the first time (`register_new_detections`) casts against the other objects and the existing fragments, from the pose of the render that showed it; the search target casts no fragments when it is registered later. In the sense path (see below), an object discovered inside a sensed fragment casts against the other objects and, with M7 on (the default), against every existing fragment (with `--m7 off` against the other objects only), and the fragments of an object that a sense has rediscovered three times are not recast.

A fragment keeps the geometry it was cast with until a look or sense shrinks it (see Partial reveal below). Moving the caster does not recompute it. In a run without a look the blocker census is recomputed instead, so `blocks_view_at` follows the relocation. The belief status of a fragment is `unknown`, `not_here`, `found` or `unresolved` (`sensing/belief.py`).

The lifecycle below is the look's, the default. The `sense` action of a caller without a look (a different PDDL domain, `pddl/domain_pddlstream_m8.pddl`) differs where it is said so.

```mermaid
flowchart TD
    A["Fragment cast, status unknown"] --> B{"Planned look: classify the region's grid in one render"}
    B -->|"view clear, nothing inside"| C["clear_but_empty: fragment removed, status not_here"]
    B -->|"some endpoint shows the target"| D["found_target: status found, target registered"]
    B -->|"another body inside"| E["contains_nontarget: fragment removed, body registered with its own fragments"]
    B -->|"a slice over 5 percent hidden"| F["still_blocked: fragment shrinks to the hidden part, one strike"]
    F -->|"third strike"| G["parked: status unresolved, fragment stays"]
```

- **Sweep.** The render of a look is evidence about every region, so the look judges all regions the plan did not name against it (`look_action.sweep_unnamed`, channel `look_sweep_render`): one the render shows completely and without the target is removed (status `not_here`); one with a body in it is removed only when that body can be registered; one shown only in part stays whole and unknown, with no strike and no shrink; a region that the target's detection overlaps or touches is left for the next plan. The sense's sweep (`execution.sweep_all_fragments`, channel `sweep_render`) classifies all other fragments after every outcome except `found_target`: a fragment that renders clear is removed, one that is still blocked shrinks as described next, one that contains a non-target body is left for a planned sense, and a target visible in another fragment is reported and left for the next plan.
- **Partial reveal.** A `still_blocked` named region shrinks to the padded bounding box of its hidden endpoints (each endpoint padded by half its slice's spacing in x and y and by the gap to the neighbouring slice in z, clamped to the fragment); the look takes the hidden endpoints by its own count (`_hidden`). The shrink happens only when it reveals more than 2 mm on some axis and leaves every extent above 1 mm (`_shrink_shadow_fragment`). The fragment keeps its ID, its status and its strikes. A cell of the grid of cells (`--grid-scope cells`, and `all`) is never cut: it stays the whole cell, unknown, until one look sees all of it.
- **Lost caster.** An object that is not detected while its believed region renders empty on every slice, or whose detection lies below the table, is retired with `retire_lost_objects`. Its object boxel is removed, along with each of its fragments that renders empty; fragments that are still occluded stay as unknown regions without a caster. With the arm camera a fragment that the render's image does not hold wholly is not observed empty by it and is kept, and an absence verdict needs the believed box wholly in the image (`arm_eye.in_frame`).
- **Rediscovery (M7, `--m7`, default `on`; the sense path).** The following three bullets, the rediscovery counts and the suspension belong to the sense action's discovery branch (`_register_discovered_bodies`), which a look does not run: a body without a boxel that a look finds inside a region is registered by `register_new_detections`, and the region is removed. When a sense discovers an object that already has a boxel, nothing of its old fragments is dropped without a render. The sweep has just tested every other fragment against the same render: the ones it shows empty are gone (status `not_here`), the ones still hidden were shrunk to the hidden part. Those remaining fragments stay, unknown, and pass to the new object boxel. The recast fragments are carved against every other object box and every existing fragment, so no space is held twice. One `sense_discovery` row per discovered body goes to the ledger. A sense that finds the same body in a fragment for the third time reaches the give-up below.
- **Supersession (`--m7 off`).** The old fragments of the rediscovered object are removed and recast. No render backs this removal, and the ledger says so (`superseded_unrendered`).
- **Rediscovery give-up (M7).** After three rediscoveries of one body its fragments are not recast, so nothing would cover the space it hides. The sensed fragment is then not removed: it is parked as `unresolved` for a suspension of `execution.M7_SUSPEND_S` = 120 s of wall time (`BeliefState.suspend`). When the time is up, `BeliefState.release_suspended` sets it back to `unknown` and the planner is offered it again; a later give-up suspends it again. A suspension ends early, without a release, when a sweep shows the region empty or it leaves the belief. If only suspended regions are left to search, the episode ends with the exit reason `rediscovery_giveup`, without a planner call. Every start and end of a suspension is a `m7_suspension` ledger event, and `timing_summary.json` carries `m7_suspend_s` and `m7_suspensions`. With `--m7 off` the sensed fragment is removed and marked empty.
- **Parking.** A fragment that is `still_blocked` three times (`look_action.STRIKE_PARK`; the look counts a body it cannot localize as one more blocked look, the sense keeps a separate counter for it) is parked: its status becomes `unresolved`, the planner withholds it like an observed-empty fragment, it stays in the registry, and the run summary lists it as unsearched (`blocked_giveup_shadows` in `timing_summary.json`). A parked fragment is never recorded as empty.
- **Ledger.** Every change of a fragment's status and every removal of a fragment from the belief or the registry writes one `belief` row to `ledger.jsonl` in the run directory, naming the channel behind it: `planned_look_render` (a look's named regions), `look_sweep_render` (the regions a look judged without being asked), `planned_sense_render`, `sweep_render`, `lost_caster_render`, `superseded_unrendered`, `strike_park`, or `suspension_over` (a suspended region back to unknown). Gate G5 in `tools/bridge_gates.py` reads these rows and fails a row whose channel it does not recognise.

The wrist-camera observe action of the sense path touches no fragment and no free cell; it re-poses registered object boxels only (see Observation Views). A look re-poses the registered bodies its render shows completely (`look_action._repose`) in the same way.

### Unseen Regions of the First Image

**Module:** `sensing/arm_eye.py`, **function:** `unseen_boxels`

With `--eye arm` or `--eye fixed` the first image shows only part of the table (with `--grid-scope cells` the first image's rays make the unknown cells instead, and no unseen region is cast). `world_setup.first_observation` adds the part of the safe table window that the image does not show to the known boxels as hidden regions, `SHADOW` boxels named `unseen_000`, `unseen_001`, ... in a fixed order. No caster belongs to them: the image just ends there. They reach from the table top up to `arm_eye.unseen_height`, which is the minimum boxel size (`UNSEEN_TOP = 'minimum'`).

The cut follows the octree rule of the shadows. `unseen_pieces` halves a node only where it is mixed, and never below the minimum boxel size. A node the image holds wholly (`box_in_frame`, with an 8 px margin) is seen and dropped; a node with no volume in the frame is kept whole, its x or y side over 0.40 m halved where the minimum allows; a partly seen node that cannot be halved is kept whole. The pieces are merged (`merge_boxes`: the free-space merger under the 0.40 m limit), each is cut by the object boxes and the shadow fragments of the first scan (`minus_known`, so a table point lies in at most one hidden region), and the remains are merged again. A remainder with a side under 1 mm is dropped. With `--eye fixed` the same rule runs on the fixed camera's first image, without the seen rule. With `--seen-rule on` (octree arm only) a voxel that the image shows but for a part that cannot hold a whole cube of the scene's smallest object counts as seen and is taken out whole, from the hidden regions and from the first free-space cut. The full grid of cells does not use these regions; its unknown cells come from the first image's rays.

---

## Interior Hiding Regions

**Module:** `world/interior_regions.py`, **switch:** `--interior-regions on|off` (default `on`)

A shadow fragment is the space behind an object. An object boxel is solid, so the space under a hollow body, such as an upside-down cup, would be no hiding place at all. An interior region adds that place. It is a `SHADOW` boxel with `region_kind = 'interior'` (a lateral fragment has `'lateral'`), and it is wired like a lateral fragment: registry, belief (status `unknown`), planner facts, the look or sense and its grid, and, in a run without a look, the blocker census. The cover blocks the view, so the region is searched by moving the cover away and sensing or looking. Its ID is `interior_of_<object>`, with a `__NN` suffix when it is carved into several parts and a further `__r<k>` when a region of that name is still in the registry (a body registered again). `to_dict()` writes `region_kind` only for an interior region. The switch has no effect on a scene whose classes declare no cavity, such as every block scene of our own table.

**When one is created.** With the switch on, an object whose class declares a cavity (`ObjectInfo.cavity`, the inner footprint and height; `None` for a solid body, as for every object of the tabletop scenes) owns one region when all of these hold:

- the cavity holds a target class, resting flat at either quarter turn (`holds`);
- the object rests on the table (its bottom within 1 cm of the surface);
- the region, the cavity's footprint centred on the object's box from the table up to the cavity height (never above the box top), is at least 1 mm thick in every axis.

In the TAMPURA bridge the cavities are `task_spec.HOLLOW_CAVITY`, one per cup class. The region is cast at the first observation (`cast_first_observation`) and for an object registered later, whether discovered in a fragment or detected anew. It is carved against every other object box and every existing fragment, so a point belongs to at most one region, and a remainder narrower than 1 cm is dropped. A placement by the robot casts none. For a body registered after the first observation the region is cast unless its whole footprint lay in free-space boxels, space observed empty before the body stood there (`observed_before`, a 5 x 5 lattice).

**What it does afterwards.** The region is a fixed region of space: moving the cover leaves it where it was. The IDs are kept in the cover's `interior_boxel_ids`, not in `shadow_boxel_ids`, so the rediscovery clean-up and the lost-caster retirement leave them alone; a region leaves the belief only through a render of its own grid.

**A target seen under a cover.** A detection of the target inside the box of a cover that still stands over its region is no pose the robot can use: no wrist view sees it and no grasp reaches it. It is not registered as an object. The sighting is written once to the log and the ledger (`note_seen_under`) and changes nothing the planner is given: every unknown region stays on offer, and the target is registered by the first observation that shows it with the cover away. When a look or sense shows the target inside the region with the cover away, `holds_detection` reports it, because the lowest sense slice sits above a target shorter than 2 cm.

How the look action treats a cover that still stands over its region is described in [Look and Arm Camera](Look_and_Arm_Camera).

---

## Free Space Generation (Semantic Baseline)

**Module:** `world/free_space.py`, **class:** `FreeSpaceGenerator`

This section and the next describe the octree arm, `--baseline semantic`. The free-space generator discretizes the safe workspace volume above the table into cells and keeps the cells that overlap no known boxel, neither an object nor a hidden region (a shadow, an unseen region or an interior region). The surviving cells are the candidate placement locations for relocated occluders.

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

The constructor default for `min_resolution` is `0.035` m, but `build_world` in `world/world_setup.py` **overwrites it at run time**. It first computes `auto_cell = partition_extent(...) + 0.01` m, rounded up to the next whole centimetre (a 9 cm object gives exactly 0.10 m), then sets the effective resolution by a branch:

| Baseline | `--min-boxel-size` / cell flags | Effective resolution |
|----------|---------------------------------|----------------------|
| `semantic` | `--min-boxel-size` not given | `auto_cell` |
| `semantic` | given explicitly | the raw `--min-boxel-size` value (may be finer than `auto_cell`) |
| `uniform` | `--grid-cell-cm N` with `--grid-scope cells` | exactly `N` cm, never raised to `auto_cell` |
| `uniform` | otherwise | `max(--uniform-cell-size, auto_cell)` |

`partition_extent(objects, target_extent)` (also in `world/world_setup.py`) is the largest extent of any object's size: the plane, table, robot, tray and bodies without a size are left out, and an occluder counts at its own size. When the scene declares a class size bound (`SceneConfig.target_extent`), every target counts at that bound instead of its own size, so a hidden target's true size never sets the partition. A scene without a declared bound, and the TAMPURA bridge (whose sizes are already class sizes), count every body at its own size.

A uniform cell finer than the largest object makes the `boxel_fits` precondition of `place` unsatisfiable, which is why the uniform baseline is clamped to `auto_cell`. The full grid of cells with `--grid-cell-cm` is the exception: a block there may be bigger than a cell, it stands in every cell that holds some of its depth points (`point_cells`), and it is put down on a free cell of the table layer only when the box it fills there stays inside the lattice and every cell that box meets is seen (`world/uniform_grid.py` at `CELL_M`, `place_cells`). The explicit `--min-boxel-size` opt-out lets the octree arm produce boxels below `auto_cell`. Every halving of the leaf size adds an octree level along every boundary, so very small values multiply the boundary cells that each re-boxelization produces (see [Evaluation Framework](Evaluation_Framework) for how the baselines are compared). The resolution actually used is recorded as `effective_min_boxel_size` in the run configuration. It is also the floor of the hidden regions' split (`arm_eye.min_boxel_side`). Neither knob affects the object boxels. The hidden regions follow the minimum boxel size: the behind rule and the unseen regions halve no side below it, and the unseen regions reach as high as it (`arm_eye.min_boxel_side`, `arm_eye.unseen_height`).

### `split_free_boxel`

`split_free_boxel(free_boxel, object_boxel, min_extent=0.005)` subtracts a placed object's AABB from a free-space boxel with the same six-axis slab-cut pattern, keeping all surrounding fragments; fragments below a `0.005` m half-extent are discarded. The pipeline does not call it. After a place the consumed cell is removed and the whole free-space partition is rebuilt (see Re-Boxelization), because fragments carved around an object take their edges from the object's box and never align with the octree grid, so the cell merger could not recombine them.

### `split_mixed` and the Seen Rule

The hidden regions (step 5b of the shadows and the unseen regions of the first image) are cut by `split_mixed(lo, hi, empty, full, min_side, max_side, seen_whole)`, not by the free-space octree. It halves a box breadth first and only where it is mixed, and each side on its own only when both halves stay at least `min_side` long, so no piece is shorter than the minimum boxel size; the free-space octree, in contrast, halves all three sides while the longest is over its floor, so its leaves can be shorter than the floor. A node that `empty` says holds none of the set is dropped. A node that `full` says lies wholly in the set is kept whole, after its x and y sides over `max_side` are halved where the minimum allows (z is not halved). Any other node is halved on every side the minimum allows, and one that no side of can be halved is kept whole, unless `seen_whole` says it counts as seen: then it is dropped whole.

`seen_when_no_room` is that test for the seen rule (`--seen-rule on`). A node whose floor is above the table, or that is shorter than the cube on some side, is never counted as seen. Any other node counts as seen when `room_to_hide` finds no place for a cube of the scene's smallest object side (`SceneConfig.least_extent`, a prior of the scene, never a drawn body's size) that lies wholly in the node, square to the axes, wholly out of sight (outside the image frame or behind a block the image shows) and without sharing volume with a block. The test is exact for a cube out of the frame or behind one block, and dense (2 mm steps) where two kinds of out of sight combine; it errs only toward room.

---

## Cell Merging

**Module:** `world/cell_merger.py`, **class:** `CellMerger`

The octree produces many small free-space cells. The cell merger combines adjacent, axis-aligned cells into larger convex regions to reduce the number of boxels the planner reasons over. The hidden regions use the same merger under a side limit (see Shadow Calculation, step 5b, and Unseen Regions of the First Image). The full grid of cells skips this merger; voxbox merges the cells by type with a rule of its own (see below).

### Algorithm

The merger runs iterative greedy passes (up to `max_iterations = 100`):

1. For each pair of free-space boxels, `_try_merge()` checks mergeability.
2. Among all valid merges for a boxel, the one with the highest quality score is selected.
3. The selected pair is merged into a single larger boxel.
4. Repeat until a pass produces no merges.

With a random generator (`rng`) every pass takes the boxels in a shuffled order, so the merged cells differ from the ordered merge. The loop uses it as a last resort with `--pick-blockers on` (default off): when no plan is found and a goal object's pick is blocked, free space is cut again with a shuffled merge, at most `DEAD_END_REBOXELIZE_MAX` = 2 times an episode and never under the uniform grid (`dead_end_reboxelize` in `test_full_pipeline.py`).

The merged boxels are fresh `BoxelData` copies without `on_surface` and `surface_z`; `BoxelTestEnv.annotate_free_space_surface()` sets them afterwards. A free cell is tagged `on_surface = "table"` when its bottom lies within 1 cm of the table height and its centre lies inside the safe table window; the `place` action needs that tag.

### Merge Conditions (`_try_merge`)

Two boxels are mergeable along an axis if they are **aligned on the other two axes** (min and max corners match within `tolerance = 1e-4` m) **and adjacent on the merge axis** (one boxel's max face meets the other's min face within tolerance). All three axes are tried. With `max_side` set (the hidden regions only; the free space has no limit) a merge whose union would have an x or y side over `max_side` is not made.

### Merge Quality (`_merge_quality`)

The quality score is the ratio of the merged boxel's smallest half-extent to its largest. A perfect cube scores `1.0`; an elongated slab scores near `0`. The merger prefers more cubic results.

---

## Free Space Generation (Uniform Baseline)

**Modules:** `world/uniform_grid.py` (class `UniformGridGenerator`) and `world/voxbox.py`

The uniform-grid generator is the grid discretization, selected with `--baseline uniform`. Instead of an adaptive octree, it lays a static uniform 3D lattice of equal cubic cells over the grid window (see the window table above). The full grid of cells and voxbox are the arms the paper compares; `--grid-scope` chooses how much of the map the lattice carries.

- The lattice is precomputed in the constructor and reused by every `generate()` call. `build_world` rebuilds it once per run at the effective cell size through `set_uniform_cell_size()`, after the robot is loaded, because the window is cut at the arm's flat reach. With `--grid-scope cells` (the full grid and voxbox) the lattice ends at a fixed height above the table, the same on every instance: 16 cm on our table (`BoxelTestEnv.GRID_TOP_M`, above the tallest block the scene generator makes) and 8.1 cm on the Find Die bridge (`task_spec.GRID_TOP_M`, above the tallest cup); every other grid reaches 0.5 m. An axis gets as many cells as it takes to cover the window (`ceil`), and the last cell of an axis is cut at the window's edge, so the cells fill the window exactly and none reaches past it.
- The constructor default `cell_size` is `0.05` m. `build_world` sets it to `max(--uniform-cell-size, auto_cell)` (`auto_cell` is the partition extent + 1 cm, rounded up to a whole centimetre, see above), because a uniform cell finer than the largest object would make placement infeasible. With `--grid-scope cells` and `--grid-cell-cm N` the cell is exactly `N` cm (0.5 to 80), never raised to `auto_cell`.
- `generate()` filters the lattice: a cell is kept as a `FREE_SPACE` boxel only if it overlaps no known boxel. The test is inclusive, as in the octree, so a cell that touches a face is rejected.
- The grid **skips the octree's cell merging**: merging uniform cubes would defeat the strict static lattice that makes the comparison meaningful. Voxbox, below, merges the cells by type for the planner only.

When `use_uniform_grid` is `True`, `BoxelTestEnv.generate_free_space()` dispatches here instead of to the octree. See [Evaluation Framework](Evaluation_Framework) for how the baselines are compared.

### Grid Scopes

`--grid-scope` takes three values:

| Scope | What the lattice carries |
|-------|--------------------------|
| `free` (default) | Free space only: the earlier uniform baseline. Objects keep their boxels and shadows are cast as in the octree arm. |
| `all` | The same lattice over the whole workspace. Every hidden region (shadows, the part the first image misses) becomes the whole cells it shares volume with, one unknown region per cell; the cells objects stand in are never free. Objects keep their own boxels. |
| `cells` | The full grid of cells: the planner knows the cells of the lattice and nothing else. |

### The Full Grid of Cells (`--grid-scope cells`)

Needs `--baseline uniform`, `--look boxel`, `--lw1 off` and `--pick-blockers off` (the default), and loads its own generated domain (`pddl/domain_pddlstream_look_cells.pddl`). Every cell is free, occupied or unknown. An unknown or an occupied cell is named `cell_<ix>_<iy>_<iz>`, so such a cell always has the same name. A free cell is a free-space record that the registry names `free_NNN` (`add_boxel()`); the code finds it by its centre, and the cell gets a new number each time it turns free. (The form `m<n>` for a negative index occurs only with `--grid-scope all`, where a hidden region past the window's low edge gets cells of the same lattice; the full grid of cells has no cell outside the window.) The code keeps its PDDL type `Boxel` and the names `BoxelData`, `BoxelType` and `BoxelRegistry` for "a place the planner knows"; in this run each of them is a grid cell.

- **Unknown cells come from voxel information only** (`VOXEL_INFO`, `sensing/perception.py`). At the first image `uniform_grid.ray_unknown_cells` samples every cell as a look samples a region (`sense_ray_slices`, at the cell's own size, strictly inside the cell: `CELL_INSET` in from its faces in x and y, so no point lies on a face it shares with a neighbour) against the depth image and the label image of that one render: a point is hidden when it lies outside the image or when a surface stands in front of it. No ray is traced in the simulated scene, and no shadow or unseen region is built. With `--grid-hidden-rule any` (the default) a cell is unknown when any of its points is hidden. `5pct` makes it unknown only when more than 5 percent of all the cell's points are hidden (the look's own tolerance), `51pct` when more than 51 percent; a cell hidden by no more counts as seen, so a target standing wholly in its hidden part is not searched. The occluder of an unknown cell is the named object that stopped most of its rays, none if no named object stopped one. A seen body whose class declares a cavity (the upside-down cups of the Find Die bridge; no block of our table) adds the cells that share volume with its cavity, whatever the rays said there (`uniform_grid.with_cavity_cells`): the cavity is the class's inner footprint and height centred on the body's box from the table up, a cell that only touches it is not in it, and the body is the occluder of those cells. Unknown cells are made at the first image only. A body registered later adds none: every cell it hides is unknown already or was seen (`register_new_detections`).
- **Objects are depth points.** With voxel information an object's box is the plain minimum and maximum of its depth points, without the square-footprint and support completions. The cells that hold some of its depth points are its cells (`point_cells`); a block is in every cell it stands in, and it has no place of its own in the plan: the planner is told one of its cells (`handle_cell`) and the table cells it stands over.
- **Occupied cells.** `label_cells` gives every seen cell with a block in it a record of type `OCCUPIED` (the whole cell) and lets every occupied and every unknown cell name the blocks that stand in it (`occupied_by`, written to `boxel_data.json`). An unknown cell names only the solid bodies in it, never a hollow one, so a hollow body is picked from an occupied cell only. It runs after the registry is built and before every plan call.
- **Unknown cells are never cut.** A look that sees only part of an unknown cell does not shrink it; it stays the whole cell, unknown, until one look sees all of it (`keeps_whole`).
- **Putting a block down.** A block is put down on one free cell of the table layer, its anchor: its box stands on the table, centred on the anchor in x and y, and covers every cell it meets. It may be put down only when that box stays inside the lattice and every cell it meets is seen (free or occupied, not unknown; `place_cells`), and, in the plan, while no block stands over a table cell under it (`planning/cells_domain.py`).
- `--grid-look group` aims a look at a group of unknown cells that share faces, at most 20 cm wide in x and y (see [Look and Arm Camera](Look_and_Arm_Camera)).
- **The x and y region (`--grid-xy`).** `w`, the default, cuts the lattice from the table window (on the Find Die bridge its window W; `BoxelTestEnv.grid_window`). `tampura` exists on the Find Die bridge only: the lattice is cut from TAMPURA's visibility region, x from 0.37 m to their table's far edge minus 5 cm and y the table's whole width (`env_adapter.visibility_ranges`); a put-down still needs a cell whose centre lies inside W (`annotate_free_space_surface`). Either region is then cut at the arm's flat reach. On our table `tampura` is refused, and any value other than `w` needs `--grid-scope cells`.

### Voxbox (`--grid-merge on`)

**Module:** `world/voxbox.py`

Voxbox is the full grid with the cells merged into boxels for the planner. Both arms run the same code on the same cells: every label, every look and every action works on the cells. The planner and the executor read the plan's places through `voxbox.regions`, which is the registry itself without `--grid-merge on` and, with it, a registry of the same records with the cells replaced by boxels. That is the only difference between the two arms.

- A cell's type is its kind (unknown, occupied, free) and by whom: the blocks that stand in it and, for an unknown cell, its occluder. An unknown cell that the look gave up on (three blocked looks, so the planner is told it is known empty) does not merge with one it did not give up on.
- Neighbouring cells of one type merge while the merged region stays a box (`grow`): from the first cell that is not yet in a boxel, in lattice order, the box grows along x while the next cell has its type, then along y while the whole row has it, then along z while the whole slab has it. There is no split step and no size limit.
- Right before every plan call (`plan_or_stop`) all cells are merged again from scratch, so the same labels give the same boxels. A boxel of one cell is that cell's own record; a bigger one is named `box_<first cell indices>_to_<last cell indices>` and keeps its cells (`cell_idx`, `cells`). A look's target region `?h` stands for the cells of its boxel.
- A put-down names a free boxel of the table layer as its anchor. The block stands centred on that boxel in x and y: for a boxel of several cells that is the centre of the merged box, which need not be the centre of a cell. The rule is the full grid's (`place_cells`: the block's box there stays inside the lattice and meets only seen cells), and the table cells under the box are named by the boxels that hold them.
- The seconds each merge takes are kept (`voxbox.MERGE_TIMES`, one entry per plan call). They are not part of the planning time; the run's `timing_summary.json` reports them as `total_merge_time_s` and `per_call_merge_time_s`.
- `--grid-merge on` is refused without `--grid-scope cells`, and with `--grid-look group`.

---

## Re-Boxelization

**Module:** `world/reboxelize.py`, **function:** `reboxelize_free_space`

After an object moves, a fragment changes or an object appears, the free-space partition is stale. `reboxelize_free_space()` refreshes it between replans:

1. Snapshot the registry's current free-space boxels.
2. Re-run free-space generation over the registry's current OBJECT and SHADOW boxels (octree or uniform grid; with `--grid-scope cells` an object keeps out of the free space the cells that hold its depth points, not its box).
3. Merge the result for the octree arm, the cells taken in the order the octree gave them or, with an `rng`, shuffled; keep the raw cells for the uniform grid.
4. **Diff** the new cells against the snapshot (AABB equality within `1e-4` m): unchanged cells keep their IDs, removed cells are dropped, genuinely new cells are tagged with `annotate_free_space_surface()` and registered.
5. Call `registry.mark_clean()`.
6. With `--grid-scope cells`, `label_cells` brings the occupied cells and every cell's blocks in line with the registry.

Before each planner call, after the dirty check, the loop calls `label_cells` again and `voxbox.regions` (the registry itself without `--grid-merge on`), then records the object, shadow and free-space boxel counts of that plan in `timing_summary.json` (`boxel_counts_per_replan`). With `--grid-scope cells` the entry also holds the grid's counts (the cells and their size, the occupied cells, the unknown cells with a block in them, each block's cells) and counts no object boxel (`n_object_boxels` is 0), and with `--grid-merge on` the boxels per kind and the cells they hold (`voxbox`).

### The Registry Dirty Flag

`BoxelRegistry` carries a `_dirty` flag (exposed as the `dirty` property):

- **Set** by `update_after_place()` (a `place` action consumed a free boxel) and by these changes to the solids: an object boxel re-posed from an observation (`refresh_object_aabbs`, a look's or the wrist observe's re-pose), a newly registered object, a region removed by a look (`look_action._remove_fragment`), a fragment shrunk by a partial reveal, a target taken out of the registry at the first observation because it was seen under a standing cover, and any event of the world-integrity monitor.
- **Checked** by `plan_or_stop` in `test_full_pipeline.py`, the stage that opens every replan: if `registry.dirty`, `reboxelize_free_space()` runs before its `planner.plan()` call.
- **Cleared** by `mark_clean()` at the end of re-boxelization. The sense handler of a run without a look (`_sense_cleared` in `acting/execution.py`) re-boxelizes directly after `clear_but_empty` and `contains_nontarget`, so the check in `plan_or_stop` then finds the flag clear and skips a second octree and merge pass; after a look, `plan_or_stop` does the cut.

---

## Pose Belief on Object Boxels

**Module:** `sensing/pose_belief.py` (pure numpy), **fields:** on `BoxelData`

Three model tweaks read and write the pose belief. M8 gates the pick on a known pose and, in a run that has a look, makes the look re-measure the pose of every object it sees completely (the look domains are named under Switches). M9 grasps the top-face rectangle that the yaw fit finds instead of the AABB. M10 marks a body touched in a failed pick as unknown. Each has a switch (see Switches below). Four pick fixes (A to D) refine how a fitted body is gripped; see **Pick fixes** below.

An object boxel starts as the AABB estimate of the render-based detection: the box around the object's segmented depth pixels, with its bottom lowered onto the highest support under it (`_rest_on_support`): the table when the bottom lies within `DETECTION_SUPPORT_SNAP` (2 cm) of the table height, else another detected body under its footprint (footprints overlapping by at least 25 % of its own, the other's top at most 2 cm above this bottom), else the table; a cloud that lies wholly more than 2 cm below the table is left as observed, and, in an env image (the first image, a refresh, the fixed camera's look), the shorter side of its footprint extended away from the camera to match the longer (the tray keeps its own footprint; a look's hand-camera image looks down on the footprint and takes no such completion). A detection needs at least `DETECTION_MIN_PIXELS` (6) pixels. With `--grid-scope cells` (the full grid of cells and voxbox), detections carry voxel information only: the box is the plain minimum and maximum of the object's depth points, with neither completion, and the points ride on the detection for the cells they lie in (`VOXEL_INFO`, `sensing/perception.py`). Every later observation re-poses it with its size kept rigid (`refresh_object_aabbs`): the extents are the per-axis maximum of the known extents and the fresh estimate's, the box is centred on the fresh estimate in x and y, and its top is anchored to the estimate's top. A body that the robot arm partly hides in the render keeps its last estimate, and the held object is never re-posed. With `--eye arm` the image is the arm camera's, and it re-poses a body only when the body's detection lies wholly in the frame (`frame_judgement`); a detection the frame cuts re-poses nothing. A toppled body is re-initialised from its raw detection.

The box is the region every consumer reads. Beside it the boxel carries how well its centre is known:

| Field | Meaning |
|-------|---------|
| `pose_radius` | Uncertainty of the centre in x and y, in metres. `inf` marks an unknown pose and is the default; the value is never `None`. |
| `yaw`, `yaw_valid` | The object's yaw from the minimum-area rectangle fitted to its top face, and whether the fit is trusted (at least 30 top-face pixels within 3 mm of the highest point). |
| `body_extents` | The fused rigid extents: along the yaw, across it, and the height. |
| `rect_center` | The x and y centre of the fitted rectangle, the point M9 aims at. |
| `complete_detections` | How many complete detections have set `pose_radius`. |

These fields live in memory only; `to_dict()`, `boxel_data.json` and the ledger do not carry them.

**Radius.** A *complete* detection sets `pose_radius` to the sum of three terms: one pixel of detection noise times the larger world displacement of one pixel step along the two grasp axes; the camera's yaw noise times the larger half-extent of the footprint (of the fitted rectangle when its fit holds, else of the box in x and y); and a completion term, which is zero when the rectangle fit holds and otherwise half the difference between the completed footprint and the tracked rigid extents. A detection is complete when it covers at least 6 pixels, the 3 x 3 x 3 lattice of its box lies inside the image, and no lattice point is hidden by the robot, by any other body or by a surface the label image cannot name (`UNIDENTIFIED`). A partial detection leaves the radius alone, except at an object's first registration, where it gets the formula plus half the completion it was given.

**Margin.** The commit margin is the position error that a top-down pinch tolerates for every grasp family the sampler offers for the believed size, so the smallest per-family value. Per family it is the smaller of the clearance left in the open gripper (the 0.04 m finger limit minus half the pinched side minus 2 mm) and a quarter of the side across the pinch, so the pads keep covering at least half of that face. A family wider than the maximum pinch span of 0.076 m is not offered. The pose is **known** when `pose_radius` is at most the margin. With M8 on, the planner emits `obj_pose_known` for such objects. `pick` requires it; `look` (optimistically, for the looked-for object and every object the view shows clear), `place`, `place_hiding` and `stack` assert it for the object they handle (in a run without a look, `sense` and `observe` do instead). Before it executes a pick, the dispatcher checks the margin against the belief again and replans when the radius exceeds it, because an earlier `look` in the plan only assumed the pose. With `--eye fixed` the fixed overview camera is the only camera and no closer view exists, so `pose_known` holds whenever a grasp family fits the believed size, whatever the radius (`EYE_ONLY`).

**Writers.**

| Event | Effect on `pose_radius` |
|-------|-------------------------|
| Complete detection in an overview render, camera `eye` (refresh, integrity re-pose, first registration) | The formula with the overview camera's yaw noise. |
| A look's render (camera `wrist`, or `eye` with `--eye fixed`), and a wrist `observe` in a run without a look | The formula with that camera's yaw noise. |
| Placement | A complete detection in the post-place render sets the formula. If the arm hides the object, the box is re-posed at the commanded cell with `PLACE_POSE_TOL`. |
| Stack | `PLACE_POSE_TOL` when the object is seen after the drop; an occluded re-pose is inferred and unknown. |
| Failed drop, transit loss, topple, disturbance without a complete detection | `inf`. |
| Body touched by the finger pads in a failed pick (M10) | `inf`, bystanders included. |

**Fusion (M9).** The rectangle of each complete detection is fused into the boxel: its yaw is aligned to the stored one by quarter turns, the extents become the per-axis maximum and are capped at the maximum pinch span, and an observation larger than the stored extents by more than two pixel footprints is not fused. A fitted yaw below its camera's deadband is stored as 0.

**Pick fixes (`pose_belief.PICK_FIXES`).** Four fixes act on bodies with a fitted pose. They are kept apart from the M8 to M10 switches and each has a flag; the table gives the flag's default.

| Fix | Flag | Default | Effect |
|-----|------|---------|--------|
| A | `--grasp-width-outline off`, `on` or `top` | `top` with `--m9 on`, else `off` | The pinch is sized on the outline of the body (`body_hull`: the hull of the body pixels of the latest complete fitted view, along the pads) instead of the wider of the fitted rectangle and the registry box. `top` uses only the pixels in the band the pads can touch, the top 16.25 mm. |
| B | `--grasp-fit-first` | `off` | A body without a fitted pose is not picked from its box until one complete wrist view has been taken since it last moved. Needs `--m8 on` and `--m9 on`. |
| C | `--grasp-aim-fitted` | `on` with `--m9 on`, else `off` | The reach check, the blocked-pick descent and the pick aim at one point, the fitted centre (`pick_aim_xy`), kept fresh at every box write. A box write that brings no fitted view and moves the box by more than `AIM_KEEP_SHIFT` (15 mm) drops the held centre, and the aim falls back to the box centre until the next fitted view. |
| D | `--fitted-size-uncapped` | `off` | The fused rectangle is stored as measured, not cut at the 76 mm grip limit. |

The parser refuses A, B and C when the switches they need are off.

**Keeping a finer radius (`pose_radius_keep`, a default slip fix).** `record_detection` takes a `camera` argument (`eye` or `wrist`). With the fix on, a later complete detection of a body the belief already bounds does not loosen the radius beyond what the earlier detection still gives: the radius is `min(r_new, r_ref + |c_new - c_ref|)`, where `r_ref` and `c_ref` belong to the measured detection that set the current bound, and the shift is the larger of the shifts of the box centre and of the fitted rectangle's centre, so the bound holds for whichever centre a pick aims at. The reference is valid only while the radius is the one this rule last wrote and the box stands where that write left it (its centre within 0.5 mm in x and y); any other radius writer, or a box moved by a place or a partial re-pose, invalidates it, and a first registration is left as the formula sets it. An `eye` detection's yaw does not replace a consistent wrist yaw: the wrist's yaw stays when the two discs overlap and the aligned yaws differ by less than the two cameras' yaw noises together. The extents and the rectangle centre stay the later detection's. See **Slip fixes** in the [Execution Pipeline](Execution_Pipeline) page.

| Constant | Value | Meaning |
|----------|-------|---------|
| `DETECTION_PIXEL_NOISE_PX` | 1 px | Detection noise, declared a priori. |
| `YAW_NOISE`, eye | 9.475 deg | Yaw error of a detection recorded under `eye` (every overview render; the value is calibrated on the fixed overview camera); also its deadband. |
| `YAW_NOISE`, wrist | 0.202 deg | Yaw error of the wrist camera's fit; also its deadband. |
| `PLACE_POSE_TOL` | 3.609 mm | Radius that a commanded placement leaves. |
| `PINCH_CLEARANCE` | 2 mm | Descent clearance on each side of a pinch. |
| `PERP_COMMIT_FRACTION` | 0.5 | Share of the face across the pinch that the pads must keep covering. |

The yaw noises and `PLACE_POSE_TOL` are 95th percentiles measured against ground truth on this repository's own scene objects, a die-sized box on the empty table and synthetic renders (`tools/_calib_pose_noise.py`), never on a TAMPURA layout.

**Consumers.** `sample_grasp` offers grasps at the fitted yaw when M9 is on and the boxel has a valid yaw, and the AABB grasps otherwise (with `grasp_wrist_home` on, each yaw may be replaced by its pad-swapped twin, `pose_belief.wrist_home_twin`). `execute_pick` opens the pads to the pinch half-width plus `pose_radius` plus 8 mm when `--pick-aperture-from-pose` is on, capped at the finger limit. An object whose radius exceeds its margin is a target of the look's pose look: the planner offers a look at the object's own boxel, from viewpoints chosen as described in the next section.

---

## Observation Views

**Modules:** `sensing/look_views.py` (class `LookViews`, the default look), `sensing/observe_views.py` (class `ObserveViews`, the centred look and the sense and observe views)

With M8 on, the planner needs to know from which robot configuration a camera sees a hidden region and from which one it sees an object. The facts are computed at every planner init, once per `plan()` call, as **static init facts**. Each candidate is judged by the same render test the executor applies: the plan twin (a second, DIRECT-mode PyBullet client, `env.plan_client_id`) is posed with the candidate's joints, its bodies stand where the belief puts them, one TinyRenderer pass is taken, and `first_surface_interceptors` is evaluated on the sense grid of a region or on the 3 x 3 x 3 lattice of an object's box. Nothing reads the executing world. Static facts, not test streams, give the search the complete set up front, where a stream would let it try every sampled configuration at the cost of a search round each.

Three producers exist, one per sensing action. The action a run plans with is the `look` (see [Look and Arm Camera](Look_and_Arm_Camera)) in its boxel form (`--look boxel`, the default) or its centred form (`--look centred`); the PDDL `sense` and `observe` actions exist only in the two domains that a run without a look loads, and the CLI offers no way to select that run.

### The boxel look (`--look boxel`)

`LookViews.facts` builds, for every goal, a camera pose inside a **viewpoint boxel**, a free-space boxel of the registry in the camera band (at least 0.12 m above the highest believed body within 0.10 m of the position, and at most 0.45 m over the table). With `--grid-scope cells` the lattice ends below or inside that band, so the camera may also stand in the space above it, up to 0.5 m over the table (`_camera_space`, boxes named `spot_...`): cells of the grid's size over its x and y region, merged into one box by voxbox's rule with `--grid-merge on`. These camera spots are no cell and no place, and no fact names them. A goal is a hidden region (a shadow, an unseen region, an interior region or a cell of the full grid) or an object whose pose is not known, the latter's box grown in x and y by its pose radius (at most 0.04 m). The search is in two stages with no randomness.

1. **Stage 1, analytic.** Positions come from a lattice inside the viewpoint boxel (fractions 0.25 and 0.75 per axis, kept 15 mm inside the boxel's footprint, at two heights within the band) plus the point over the goal projected into the boxel at the standoff that frames the goal's larger side. Per position the orientations are tilts of 0, 20 and 35 degrees from straight down at wrist yaws of 0 and 90 degrees, plus the orientation aimed at the goal's centre. Poses the arm cannot reach are dropped, and each remaining candidate is scored by projecting the goal's ray endpoints into the camera and testing the believed boxes in front of them.
2. **Stage 2, the executor's rule.** The best three candidates (`LOOK_TRIES`) get IK, a collision check and one wrist render in the plan twin. The first whose render shows the goal passes, and that one render names every region and object the view covers.

Viewpoint boxels are tried in order of horizontal distance to the goal, until two of them give a view that reveals the goal clear (`LOOK_BOXELS_PER_GOAL`) or four have been tried (`LOOK_BOXELS_RANKED`). The configuration that the arm already holds is tested first, because a look from where it stands needs no move. The facts per certified configuration `q` in viewpoint boxel `v` are `Config q`, `config_for_boxel q v`, `reveals q r` for every region or object `r` whose ray endpoints (a region) or lattice (an object) are in the frame and not hidden by the robot or a support, up to the sense tolerance (5 percent of a slice) for a region and none for an object; with `--grid-scope cells` (the full grid and voxbox) a cell's tolerance is the share of `--grid-hidden-rule` instead, taken per slice in this test: none with `any`, 5 percent with `5pct`, 51 percent with `51pct`, and `blocks_look_at x b q r`: a registered body `x` standing at boxel `b` hides part of that view, where it stands (`b` is its own boxel; with `--grid-scope cells` the fact is also given with `b` the cell the plan picks the block from, `uniform_grid.handle_cell`) or were it placed at an on-surface free cell `b`. With `--eye fixed`, every view is the fixed camera's.

With the full grid of cells and `--grid-look group`, the unknown cells that share a face are grouped (no group wider than 0.20 m in x or y) and each group is a goal of its own, aimed at the group's centre; a view counts only when it reveals every cell of the group. The default `--grid-look cell` makes every unknown cell a goal.

### The centred look (`--look centred`)

`ObserveViews.look_configs` returns the configurations of an object-centred look. An object's look is the wrist camera straight down over the believed centre (the fitted rectangle's centre when the yaw is valid), 0.20 m and 0.30 m above the box top, at wrist yaws of 0 and 90 degrees. A region's look tries poses at standoffs of 0.20, 0.30, 0.40 and 0.50 m and horizontal offsets of 0, 0.15, 0.25 and 0.35 m from its centre (toward the robot base or to either side), and keeps at most four. A pose passes when an IK solution exists, the configuration is collision-free, the whole believed box is inside the wrist image with 8 px to spare, and no lattice point is hidden by another body or the robot. The twin certifies this by one render. The facts are `look_config ?q ?goal` and `config_for_boxel`; nothing asks the boxel model about any other region, body or free space.

Every view configuration gets its own pseudo-boxel `view__<name>` (`Boxel` and `config_for_boxel`; `is_view` only in a run without a look, whose domain declares it), which is not a registry boxel. The boxel look instead reuses the free-space boxel that the camera stood in; with `--eye fixed`, and with `--grid-scope cells`, its viewpoint boxel is the configuration's `view__` pseudo-boxel too (`Boxel` and `config_for_boxel`), which the planner does not count as a place.

### Sense and observe views (a run without a look)

`ObserveViews.init_facts` builds the facts of the `sense` and `observe` actions only when the planner has no look (`pddlstream_planner.py:1213`). The `--sense-over-region` switch has an effect only there.

| View | Fact | Candidates | Passes when |
|------|------|------------|-------------|
| Sense view | `sense_view ?q ?region` | The current configuration, `q_home` and three retracted arm poses (0.30 m from the robot base at bearings of -60, 0 and +60 degrees, 0.40, 0.45 and 0.40 m above the table). | The arm hides at most 5 percent of every sense slice of the region in the twin's render of the fixed camera. |
| Observe view | `look_config ?q ?object` | The object look of the centred look above. | The pass rule of the centred look above. |
| Over-region view | `sense_view`, `config_for_boxel`, `kin_solution` | The target's own first pick configuration over the region. | The sense-view rule above holds with the arm there. |

The current configuration and `q_home` are tested for every region still to be sensed, and all passing ones are kept. The retracted poses, which must also be collision-free, are tested only for regions that neither serves. A region with no passing configuration falls back to the current configuration. Observe views are computed for every object that is not held, not parked and not given up on for grasping, whose pose is not known and whose margin is defined, at most four per object.

**Over-region sense.** With `--sense-over-region on`, `over_region_facts` (a function of `planning/pddlstream_planner.py`) offers a further option for every (target, region) pair on which the sense may ground. It takes the grasp and configuration that the streams would yield for the target's pick over the region, renders the twin with the arm there, and on a pass adds the facts that let a plan place, move over the region, sense and pick without another move. A region that the arm would block gets no such facts and is sensed from one of the sense views above.

**Observe action (a run without a look).** `observe(?o ?q)` takes one wrist render at an observe view and re-poses every registered object that the render shows completely, with the wrist camera's noise. It registers nothing new and touches no fragment or free cell. Every observe ends the plan and a replan follows from the re-posed belief (see [Execution Pipeline](Execution_Pipeline)). An observe that does not bring the object within its margin removes that observe view; after three such strikes, or when no observe view is left, the object is parked and offered no further observe views. In a run with a look, the look re-poses every object it shows completely and the strikes live in the look's own bookkeeping (see [Look and Arm Camera](Look_and_Arm_Camera)). The strikes reset when the object is re-registered or re-posed by more than 1 mm. An object that the wrist does not see at all while its believed region renders empty takes the lost-caster path, without a strike.

---

## Registry Construction

The `BoxelRegistry` ([Core Data Structures](Core_Data_Structures)) is built directly, in two steps of `world/world_setup.py`. `first_observation` takes the camera observation (`env.get_camera_observation()`), whose object and shadow boxels `generate_boxels()` builds from the render-based detections. With `--eye arm` (or `--eye fixed`) the part of the safe window that the first image does not show joins them as `unseen_NNN` regions, and with the seen rule on (arm eye only) the voxels that the first image shows but for a part that cannot hold a whole cube are taken out, whole, from the hidden regions and from the free space. With `--grid-scope cells` the unknown cells come from the first image's rays instead (`uniform_grid.ray_unknown_cells`), and with `--grid-scope all` every hidden region becomes the whole lattice cells it shares volume with. It then carves free space around all of them (the seen-rule boxes act as obstacles of this first cut only), merges for the octree arm (the grid of cells is not merged), and tags the free cells with `annotate_free_space_surface()`. `build_registry` instantiates `BoxelRegistry()`, calls `add_boxel()` for every boxel, connects the own segmentation to the registry's object boxels, records the pose belief of the initial registrations (`record_initial_detections`, a no-op while all four switches are off), casts the interior regions with `--interior-regions on`, labels the cells of `--grid-scope cells` (`uniform_grid.label_cells`), and saves the registry as `boxel_data.json`, which is copied into the run directory. The file is the initial snapshot; the planner reads the live registry.

The producers assign most IDs. An object boxel's ID is the object's name. The shadow fragments of the initial observation are `shadow_of_<object>`, with a suffix `__NN` when an occluder has several fragments, and the unseen regions are `unseen_NNN`. Free-space cells (the free cells of the grids too) and fragments cast later get `free_NNN` and `shadow_NNN` from `add_boxel()`; the unknown and the occupied cells of the full grid are `cell_...`, and a voxbox boxel of several cells is `box_..._to_...` (a boxel of one cell keeps that cell's name). Shadow-to-object links (`created_by_boxel_id`, `created_by_object`, `shadow_boxel_ids`) are set when the fragments are cast, and any object or shadow boxel whose bottom lies within 1 cm of the table is tagged `on_surface = "table"`. `add_boxel()` refuses a second OBJECT boxel for an `object_name` that another boxel already holds, and `remove_boxel()` writes a ledger row when a shadow fragment leaves.

**In the TAMPURA bridge.** `tampura_bridge/env_adapter.py` runs this code over TAMPURA's find_dice world. It takes the camera and the workspace window from the task specification, and the window bounds the free space and the placement. The shadow caster takes a different table: TAMPURA's shortened table (`shadow_table_ranges()`, read from `get_shortened_table_dims`, the region its place sampler draws from). The generator can put a cup outside the window, and a shadow clamped to the window would come out empty or reversed, so the shadow clamp uses the wider table. It sets `shadow_raycast_client` to the plan twin, whose bodies are posed from the believed object boxes; a body without a boxel is parked below the table, so the shadow rays do not meet bodies the robot has not seen. Each object's `ObjectInfo.cavity` is the class's `task_spec.HOLLOW_CAVITY` entry (class knowledge like the size, no pose), or `None` for a class without one; `--interior-regions on` reads it, and so does the grid of cells (a cup's cavity cells are unknown, see The Full Grid of Cells). The bridge's driver accepts `--eye arm` only, and the environment opts out of the own segmentation (`OWN_SEGMENTATION = False`), so detection reads the simulator's segmentation mask there. Detection, boxel generation and re-boxelization are otherwise the code described on this page. The bridge runs the octree arm by default; its driver also takes the pipeline's `--baseline` (`semantic` or `uniform`), `--grid-scope` (`free` or `cells`), `--grid-cell-cm`, `--grid-hidden-rule`, `--grid-merge` and `--grid-xy` and passes them on, so the full grid and voxbox run there too, with the lattice 8.1 cm high (`task_spec.GRID_TOP_M`).

---

## Inspecting the Map: The World Eye

**Module:** `world/world_eye.py`, **tool:** `tools/eye.py`

A run writes two files that let a reader rebuild the map at any moment without a GUI. `eye.log` holds one human-readable block per snapshot and `eye.jsonl` one JSON record. Snapshots are taken at the initial observation, after every plan, before every executed action, after every place and stack, at every sense observation (a run without a look; a look takes no snapshot of its own) and at the end of the run. Each one lists:

- every object with its true pose (read for logging only), its believed box, the error between the two in millimetres, whether the camera sees it and what hides it;
- every shadow fragment with its box, caster, belief status and blockers;
- the free cells (the log block gives their number, the JSON record their boxes);
- the belief sets (unknown, known empty, parked fragments, moved occluders);
- the planner's last init facts, as counts per predicate with selected facts spelled out (among them `obj_pose_known`, `is_view`, `sense_view` and `look_config`);
- an ASCII picture of the camera view.

The entries that need a render (the visible pixels, what hides an object, the ASCII picture) appear only in the snapshots that carry one: the initial observation, every sense observation (a run without a look) and the final state, plus the placements and stacks under `--save-screenshots on`. The planner's init facts are recorded in the snapshot after each plan and in the final one.

Nothing in `world/world_eye.py` feeds the registry, the belief or the planner. `tools/eye.py` selects a snapshot by index, plan, simulation step, wall time or tag, compares two snapshots (`--diff`) and audits the run (`--audit`).

The camera and GUI images (`eye_<k>_camera.png`, and `eye_<k>_gui.png` under the GUI) are debugging aids. They are written only with `--save-screenshots on`, and `BOXEL_EYE_IMAGES=0` (set by the cluster job scripts) vetoes them. `tools/prune_screenshots.ps1` removes those older than seven days.

---

## Switches

| Flag | Default | Effect on the map |
|------|---------|-------------------|
| `--baseline semantic` or `uniform` | `semantic` | The octree arm (octree with merging), or the static lattice of the full grid and voxbox (with `--grid-scope`). |
| `--grid-scope free`, `all` or `cells` | `free` | With `--baseline uniform`: `free` cuts only free space into cells, `all` puts the lattice over the whole workspace, `cells` is the full grid of cells with voxel information only (see Free Space Generation (Uniform Baseline)). |
| `--grid-cell-cm F` | unset | With `--grid-scope cells`: the cell size in cm (0.5 to 80), exactly, never raised to the largest object. Unset: the cell is `max(--uniform-cell-size, auto_cell)`, as in the other scopes. |
| `--grid-hidden-rule any`, `5pct` or `51pct` | `any` | With `--grid-scope cells`: when a cell is unknown, judged by the rays of the first image. `any`: when any of its sample points is hidden (outside the image, or a surface in front of it in the depth image). `5pct` and `51pct`: only when more than that share of all its points is hidden. A look judges a cell by the same share. |
| `--grid-xy w` or `tampura` | `w` | With `--grid-scope cells`: the x and y region the lattice is cut from before the cut at the arm's flat reach. `w`: the table window (on the Find Die bridge its window W). `tampura` (the Find Die bridge only): TAMPURA's visibility region; a put-down stays inside W. |
| `--grid-look cell` or `group` | `cell` | With `--grid-scope cells`: each look aims at one unknown cell, or at a group of unknown cells that share faces (at most 20 cm in x and y). |
| `--grid-merge on` or `off` | `off` | With `--grid-scope cells`: `on` is voxbox, the paper's semantic discretization: before every plan call the cells are merged into boxels by type. |
| `--uniform-cell-size F` | `0.05` | Edge of a uniform cell in metres with `--baseline uniform`, in every `--grid-scope`, unless `--grid-cell-cm` is given; raised to `auto_cell` when smaller. |
| `--min-boxel-size F` | unset | Octree leaf floor for the octree arm; unset uses `auto_cell`. |
| `--seen-rule on` or `off` | `off` | With `--eye arm` and a scene that declares its smallest object: a partly seen voxel that cannot hold a whole cube counts as seen at the first image (see `split_mixed` and the Seen Rule). Refused with `--baseline uniform` and with `--eye fixed`. |
| `--sense-gate off` or `strict` | `off` | `off`: any hidden region may hold the target. `strict`: only regions at least as large on every axis as the smallest box of the target class. The fuller test of `strict`, a box that rests in the region fully occluded, needs a camera that stands still; with `--eye arm` and `--eye fixed` the planner is given none, so the size test is all that runs. |
| `--m8 on` or `off` | `on` | Pose-gated pick and the view facts of the look. With a look the planner loads the generated look domain (`pddl/domain_pddlstream_look*.pddl`; see [PDDL Domain Reference](PDDL_Domain_Reference)); the files `pddl/domain_pddlstream_m8.pddl` and `pddl/domain_pddlstream.pddl` (M8 off) belong to a run without a look. `--m8 off` is refused in a run with a look (`--look boxel` or `centred` needs `--m8 on`), which is every command-line run. |
| `--m9 on` or `off` | `on` | Grasps fitted to the top-face rectangle instead of the AABB candidates. |
| `--m10 on` or `off` | `on` | A body that the finger pads touch in a failed pick gets an unknown pose; a pick whose pads touched the target is not retried inside the action. |
| `--pick-aperture-from-pose on` or `off` | `on` | The pads open to the pinch half-width plus `pose_radius` plus 8 mm. |
| `--grasp-width-outline off`, `on` or `top` | `top` with `--m9 on` | Pick fix A (see Pose Belief on Object Boxels). |
| `--grasp-fit-first on` or `off` | `off` | Pick fix B. |
| `--grasp-aim-fitted on` or `off` | `on` with `--m9 on` | Pick fix C. |
| `--fitted-size-uncapped on` or `off` | `off` | Pick fix D. |
| `--pick-blockers on` or `off` | `off` | Before every plan, the hand's way down to each pick is tested in the plan twin, and a body in the way blocks that pick until a plan moves it. Needs `--look boxel` (domain `pddl/domain_pddlstream_look_pickblock.pddl`). |
| `--sense-over-region on` or `off` | `on` | In a run without a look, the over-region sense views. |
| `--m7 on` or `off` | `on` | In the sense path: a sense that finds a registered body again keeps its still-hidden fragments and carves the recast against every fragment; the give-up after three rediscoveries suspends the region for 120 s. Off drops the old fragments unrendered. |
| `--interior-regions on` or `off` | `on` | The space under a hollow body is a hiding region (see Interior Hiding Regions). |
| `--look boxel` or `centred` (`on` means `boxel`) | `boxel` | The look action: a camera pose inside a free-space boxel, or the object-centred look (see Observation Views). There is no value that turns the look off. |
| `--eye arm` or `fixed` | `arm` | The camera that takes the images. `arm`: the arm camera, the first image at the start configuration. `fixed`: the table's fixed overview camera is the only camera (see [Look and Arm Camera](Look_and_Arm_Camera)); needs `--look boxel` and `--lw1 off`, and is refused with the arm camera's switches (`--seen-rule on`, `--grid-look group`, `--grasp-fit-first on`, `--hide-from arm`, `--eye-start-joints`, `--eye-start-tilt`). |
| `--eye-start-tilt F` | unset (30) | With `--eye arm` on our table: the start view's tilt in degrees below the horizon. |
| `--hide-from fixed` or `arm` | `fixed` | The eye point that a generated scene hides its hidden targets from. |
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
- [Evaluation Framework](Evaluation_Framework): how the arms are compared.

---

[Back to Home](Home)
