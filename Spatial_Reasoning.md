[Back to Home](Home)

# Spatial Reasoning

## Overview

The spatial reasoning subsystem transforms raw object detections into a complete, typed spatial map of the workspace. It answers three questions: where are the objects (object boxels), what is hidden behind them (shadow boxels), and where is the empty space (free-space boxels). These three boxel types form the `BoxelRegistry` that the [Planning System](Planning_System) uses as its world model.

The subsystem spans five modules: `shadow_calculator.py`, `free_space.py`, `cell_merger.py`, `uniform_grid.py`, and `reboxelize.py`. All of them now operate directly on `BoxelData` (audit #35 removed the older `Boxel` type).

---

## Shadow Calculation

**Module:** `shadow_calculator.py` -- **Class:** `ShadowCalculator`

The shadow calculator computes the regions on the table occluded from the camera's viewpoint by each object. These shadow regions are where hidden targets might reside.

### Algorithm

```mermaid
flowchart TD
    A["1. Identify back corners of object AABB"] --> B["2. Cast rays outward from corners"]
    B --> C["3. Collect hit points; clamp to table"]
    C --> D["4. Build initial shadow AABB; subtract occluder"]
    D --> E["5. Two-slab lateral tightening"]
    E --> F["6. Split around intersecting obstacles"]
    F --> G["7. Discard degenerate fragments"]
    G --> H["Shadow Boxels"]
```

**Step 1 -- Back-corner identification.** For each of the 8 object AABB corners, compute the dot product of `(corner - center)` with the camera-to-object direction **projected into the horizontal plane** (#P1 F3, 2026-08-20: the Z component is zeroed before normalising). The shadow model is 2.5-D -- ray hits always resolve onto the table and the shadow's height is an overestimate -- so "back" means "away from the camera across the table", never "down". With the full 3-D direction, a tall narrow occluder close to the camera had its downward component dominate: all four *bottom* corners passed the test, the hit points collapsed onto the occluder's own footprint, and the subtraction in Step 4 inverted the shadow to negative extent (a target hidden there was structurally unfindable because `test_boxel_fits` never holds on negative extents). Corners with a strictly positive dot product are kept; if none qualify, all 8 corners are used. A near-zero horizontal distance (object directly under the camera) falls back to the full 3-D direction.

**Step 2 -- Ray casting.** From each back corner, cast a ray away from the camera, extended by `max_dist = 5.0` m. `p.rayTestBatch(..., numThreads=0)` is used (audit #69).

**Step 3 -- Hit-point collection.** Hit points are clamped to `table_x_range`, `table_y_range`, and floored to the table Z. Rays that miss are projected analytically onto the table plane.

**Step 4 -- Initial AABB and occluder subtraction.** A bounding box is built from the hit points and the object's back face; its top is forced at least as high as the object. The occluder itself is then subtracted by shifting the shadow's near face to the occluder's far face along the dominant shadow-direction axis. The dominant axis is chosen **in the horizontal plane only** (#P1 F3: the mean-hit-point direction has its Z component zeroed before `argmax`), so the subtraction always trims a lateral side -- the pre-F3 code could pick the Z axis and clamp the shadow's top down to the occluder's own base, producing the inverted-sliver bug described in Step 1. The same horizontal direction feeds `_is_downstream()`.

**Step 5 -- Two-slab lateral tightening (audit #72).** The shadow is split at its depth midpoint into a **near slab** (adjacent to the occluder) and a **far slab**. The near slab is clamped laterally to the occluder's own perpendicular extent; the far slab keeps the full hit-point spread. This removes lateral overhang where the shadow is geometrically wider than the occluder near it.

**Step 6 -- Obstacle splitting.** For every other object that intersects a shadow fragment, `_subtract_aabb()` carves the obstacle out (see below).

**Step 7 -- Degenerate filtering.** Fragments with any half-extent at or below `MIN_EXTENT = 0.001` m are discarded. The single-AABB path (no overhang collision, so Step 5's carve is skipped) has its own degenerate-extent guard (#P1 F3): an inverted or zero-extent AABB is never registered, and tripping the guard prints a loud warning because after the horizontal-plane fixes it should be unreachable -- a fired guard means the occlusion model silently lost a region.

### Shadow Lifecycle (#P1 F4)

Shadows are removed by `sense` actions (observed empty, or superseded by discovery cleanup; a `clear_but_empty` sense also batch-removes the caster's sibling fragments that re-cast as observably empty, 2026-08-21) and -- since #P1 F4 -- by `retire_cast_shadows()` (`execution.py`) when their **caster** is stacked, placed, or emergency-dropped *while no search is active* (`--goal stack`, or the target already found). The gate matters: during a search, the unsensed shadow of a relocated occluder is the knowledge frontier the planner senses next; retiring it would make a hidden target structurally unfindable. Retirement removes the shadow from the registry, the GUI overlay, the `shadows` list, `shadow_occluder_map`, and `boxel_centers`, and marks the registry dirty so the next re-boxelization frees the region. Before F4, stack runs (which never sense) accumulated every spawn-time shadow for the whole episode.

### AABB Subtraction (`_subtract_aabb`)

When an obstacle intersects a shadow, the shadow is split by six ordered axis-aligned slab cuts (-X, +X, -Y, +Y, -Z, +Z). Each cut narrows the residual so subsequent cuts only carve what remains. After cutting, `_is_downstream()` discards fragments closer to the camera than the obstacle (using a `1e-4` m tolerance) -- those would not actually be shadowed.

### Parameters

| Parameter | Value | Explanation |
|-----------|-------|-------------|
| `max_dist` | 5.0 m | Ray length past each back corner. |
| `MIN_EXTENT` | 0.001 m | Minimum valid half-extent for a shadow fragment. |
| Downstream tolerance | 1e-4 m | Tolerance for downstream-fragment rejection. |
| `numThreads` | 0 | Lets Bullet choose the thread count for `rayTestBatch`. |

---

## Free Space Generation (Semantic Baseline)

**Module:** `free_space.py` -- **Class:** `FreeSpaceGenerator`

The free-space generator discretizes the workspace volume above the table into cells, marking each as FREE (no overlap with any known boxel) or OCCUPIED. Free cells become candidate placement locations for relocated occluders.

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

The algorithm is a **breadth-first octree subdivision**. The root covers the workspace: X and Y from `table_x_range`/`table_y_range`, Z from the table surface up `0.5` m. Each MIXED node splits into 8 octant children. A node becomes a leaf when it is FREE (no overlap) or OCCUPIED (overlaps a boxel but its longest dimension is at or below `min_resolution`). FREE leaves are emitted as `FREE_SPACE` `BoxelData` with empty IDs; the caller assigns IDs via `registry.add_boxel()`.

### `min_resolution` and the Auto-Cell Clamp

The constructor default for `min_resolution` is `0.035` m, but `test_full_pipeline.py` **overwrites it at runtime**. It first computes `auto_cell = (largest object AABB extent) + 0.01` m, then sets the effective resolution by a three-way branch (audit #67, #77):

| Baseline | `--min-boxel-size` | Effective resolution |
|----------|--------------------|----------------------|
| `semantic` | not given | `auto_cell` |
| `semantic` | given explicitly | the raw `--min-boxel-size` value (may be finer than `auto_cell`) |
| `uniform` | -- | `max(--uniform-cell-size, auto_cell)` |

The explicit `--min-boxel-size` opt-out (audit #77) lets the semantic baseline produce sub-`auto_cell` boxels for the anytime-compactness sweep.

### `split_free_boxel`

A module-level helper used during post-placement updates. It subtracts a placed object's AABB from a free-space boxel using the same six-axis slab-cut pattern, keeping all surrounding fragments. Fragments below a `0.005` m half-extent are discarded.

---

## Cell Merging

**Module:** `cell_merger.py` -- **Class:** `CellMerger`

The octree produces many small free-space cells. The cell merger combines adjacent, axis-aligned cells into larger convex regions to reduce the number of boxels the planner reasons over. (The uniform baseline skips merging -- see below.)

### Algorithm

The merger runs iterative greedy passes (up to `max_iterations = 100`):

1. For each pair of free-space boxels, `_try_merge()` checks mergeability.
2. Among all valid merges for a boxel, the one with the highest quality score is selected.
3. The selected pair is merged into a single larger boxel.
4. Repeat until a pass produces no merges.

### Merge Conditions (`_try_merge`)

Two boxels are mergeable along an axis if they are **aligned on the other two axes** (min and max corners match within `tolerance = 1e-4` m) **and adjacent on the merge axis** (one boxel's max face meets the other's min face within tolerance). All three axes are tried.

### Merge Quality (`_merge_quality`)

The quality score is the ratio of the merged boxel's smallest half-extent to its largest. A perfect cube scores `1.0`; an elongated slab scores near `0`. The merger prefers more cubic results.

---

## Free Space Generation (Uniform Baseline)

**Module:** `uniform_grid.py` -- **Class:** `UniformGridGenerator`

The uniform-grid generator is the **baseline** discretization, selected with `--baseline uniform`. Instead of an adaptive octree, it lays a static uniform 3D lattice of equal cubic cells over the same workspace volume.

- The lattice is precomputed once in the constructor and reused by every `generate()` call.
- The default `cell_size` is `0.05` m, but it is clamped up to `auto_cell` (the largest object AABB + 1 cm) because a uniform cell finer than the largest object would make placement infeasible (audit #66).
- `generate()` filters the lattice: a cell is kept as a `FREE_SPACE` boxel only if it does not overlap any known boxel.
- Crucially, the uniform baseline **skips cell merging** -- merging uniform cubes would defeat the "strict static lattice" property that makes the comparison meaningful.

When `use_uniform_grid` is `True`, `BoxelTestEnv.generate_free_space()` dispatches here instead of to the octree. See [Evaluation Framework](Evaluation_Framework) for how the baselines are compared.

---

## Re-Boxelization

**Module:** `reboxelize.py` -- **Function:** `reboxelize_free_space`

After an occluder is relocated, the free-space partition becomes stale. `reboxelize_free_space()` refreshes it between replans:

1. Snapshot the registry's current free-space boxels.
2. Re-run free-space generation over the current obstacles (octree or uniform grid).
3. Merge the result for the semantic baseline; keep raw cells for uniform.
4. **Diff** the new cells against the snapshot (AABB equality within `1e-4` m): unchanged cells keep their IDs, removed cells are dropped, genuinely new cells are registered.
5. Call `registry.mark_clean()`.

### The Registry Dirty Flag

`BoxelRegistry` carries a `_dirty` flag (exposed as the `dirty` property):

- **Set** by `update_after_place()` (a `place` action consumed a free boxel) and after an emergency drop in `execution.py`.
- **Checked** at the top of every replan iteration in `test_full_pipeline.py` -- if `registry.dirty`, `reboxelize_free_space()` runs before the next `planner.plan()` call.
- **Cleared** by `mark_clean()` at the end of re-boxelization.

This ensures the planner always sees an up-to-date free-space partition while avoiding a redundant octree+merge pass when a sensing action already triggered re-boxelization.

---

## Registry Construction

The `BoxelRegistry` ([Core Data Structures](Core_Data_Structures)) is built directly: `test_full_pipeline.py` instantiates `BoxelRegistry()` and calls `add_boxel()` for every object, shadow, and merged free-space boxel. `add_boxel()` assigns each boxel a unique typed ID (`obj_NNN`, `shadow_NNN`, `free_NNN`). Shadow-to-object links (`created_by_boxel_id`, `shadow_boxel_ids`) are populated during boxel generation, and table-contacting boxels are tagged `on_surface="table"`. The registry is serialized to `boxel_data.json` and consumed by the [Planning System](Planning_System).

---

**See Also:**
- [Core Data Structures](Core_Data_Structures) -- `BoxelData`, `OctreeNode`, `BoxelRegistry`.
- [Scene Environment](Scene_Environment) -- Where `generate_boxels()` and `generate_free_space()` are called.
- [Planning System](Planning_System) -- How the `BoxelRegistry` feeds PDDL problem construction.
- [Evaluation Framework](Evaluation_Framework) -- The semantic-vs-uniform baseline comparison.

---

[Back to Home](Home)
