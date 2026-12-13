[Back to Home](Home)

# Planning System

## Overview

The planning system bridges the spatial representation (boxels, or the cells of a grid) and the robot's physical actions. It uses PDDLStream, a framework that integrates classical PDDL planning with lazy geometric stream evaluation, to produce plans that combine symbolic reasoning (which hidden region to look at and from where, which body to move out of the way, which object to look at again for its pose, what to stack) with geometric reasoning (where to grasp, how to move the arm). The system is implemented in `planning/pddlstream_planner.py` and relies on `planning/streams.py` for the geometric stream generators documented in [Robot Control and Streams](Robot_Control_and_Streams). `planning/planner_setup.py` builds the planner for a run and exports its first problem. The domain texts the planner reads are generated from the live domain by `planning/m8_domain.py`, `planning/look_domain.py`, `planning/cells_domain.py`, `planning/pick_domain.py` and `planning/lw1_domain.py` (see [PDDL Domain Reference](PDDL_Domain_Reference)).

Three rules hold throughout:

- **The init state is rebuilt on every call.** Whatever can be computed from the current registry and belief (viewpoints and what each one shows, placement fitness, the pose commit rule, the hand's way down to a pick) is computed before the search and handed to FastDownward as static facts. Streams exist only for values that need continuous sampling: grasps, IK solutions and trajectories.
- **Sensing is optimistic.** The `look` action assumes the sought target is found in the region it looks at; the `sense` action of the sense domains (`pddl/domain_pddlstream.pddl` and M8's generated domain) makes the same assumption. When execution shows otherwise, the loop updates the belief and plans again (see [Design Decisions](Design_Decisions)).
- **A plan is executed as returned.** Nothing edits the action sequence between the planner and the executor; the loop is plan, act, look. The executor re-solves a move's trajectory only when the arm's actual configuration differs from the planned start by more than 0.01 rad (the norm of the joint difference); the TAMPURA bridge also re-solves every move made while holding (see [Planning in the TAMPURA bridge](#planning-in-the-tampura-bridge)).

### What the planner is told, by arm

One planner serves every arm; the flags decide which places it is told about and which domain file it reads. The default run uses the arm camera (`--eye arm`) and the boxel look (`--look boxel`): `--look` has no `off` value, so no command line starts the sense-and-observe domains.

| Arm | Flags | Places the planner is told | Domain file |
|-----|-------|----------------------------|-------------|
| Semantic boxels (default) | `--baseline semantic`, `--look boxel` | One OBJECT boxel per detected object, hidden-region (SHADOW) boxels, and free-space boxels merged from the octree. | `pddl/domain_pddlstream_look.pddl` |
| Full grid of cells | `--baseline uniform --grid-scope cells --grid-cell-cm N` | The cells of one lattice over the workspace and nothing else: each cell is free, occupied (seen, with depth points of a block in it) or unknown. A block is no place; the cells that hold its depth points name it (see [Grid of cells](#grid-of-cells)). | `pddl/domain_pddlstream_look_cells.pddl` |
| Voxbox | the full grid's flags plus `--grid-merge on` | The same cells merged into boxes before every plan call, by type and while the merged region stays a box (`world/voxbox.py`). | the same cells domain |

Other settings change the model or the search (several are refused in combinations the sections below name): `--look centred` (the object-centred look, `pddl/domain_pddlstream_look_centred.pddl`), `--pick-blockers on` (boxel look only, [Pick blockers](#pick-blockers)), `--lw1 literals|fluents` (the boxel look planned with LW1's planning model, [LW1 planning model](#lw1-planning-model)), `--task-search` (the engine of the optimistic search, [Task search](#task-search)), `--grid-scope free|all` with `--baseline uniform` (the earlier grids that keep the blocks' own boxels) and `--eye fixed` (the table's fixed camera as the only camera).

---

## PDDLStreamPlanner

**Module:** `planning/pddlstream_planner.py`. **Class:** `PDDLStreamPlanner`.

### Constructor

```python
PDDLStreamPlanner(
    registry,
    robot_id=None,
    shadow_occluder_map=None,
    physics_client=None,
    object_body_ids=None,
    support_body_ids=None,
    camera_pos=None,
    tray_name=None,
    domain_file=None,
)
```

| Parameter | Explanation |
|-----------|-------------|
| `registry` | The `BoxelRegistry` world model from [Spatial Reasoning](Spatial_Reasoning). |
| `robot_id` | PyBullet body ID of the Franka Panda in the plan client. Required: `BoxelStreams` raises without it. |
| `shadow_occluder_map` | `Dict[shadow_id, List[blocker_id]]`: every object blocking the camera's line of sight to each shadow. Empty with `--eye arm` (the default) and with `--eye fixed`, where no census is taken (`map_blockers_and_bodies`); read only by the sense-domain facts, which are not built with a look on (see [Look Mode](#look-mode)). |
| `physics_client` | PyBullet client ID used by the streams. |
| `object_body_ids` | Maps object names / boxel IDs to PyBullet body IDs. Threaded to streams for collision exclusion. |
| `support_body_ids` | `frozenset` of support-surface body IDs (table, ground) excluded from the collision checks of pick and place motions. |
| `camera_pos` | Camera position, used to compute the placement-blocking `blocks_view_at` and `placement_hides` facts. `build_planner` passes `None` with `--eye arm` (the default), where no camera stands still, and with `--eye fixed`, where the look's own facts say what hides a view: neither fact is built. |
| `tray_name` | If set, the tray entity is emitted into the init state as an `Obj` / `Boxel` / `is_tray`. |
| `domain_file` | Path of the PDDL domain to plan with. `None` reads `pddl/domain_pddlstream.pddl`. A run always passes one: `modes_from_args` in `test_full_pipeline.py` chooses the LW1 form's file with `--lw1`, else the generated look domain (`look_domain.domain_file`: the boxel look's file, the object-centred look's, the pick-blocker file with `--pick-blockers on`, the cells file with `--grid-scope cells`), and `build_planner` hands it on. `check_domain_matches_switches` refuses a domain file that does not match `--lw1`, `--pick-blockers`, `--grid-scope` and `--look` (see [The generated domain](#the-generated-domain) and [Look Mode](#look-mode)). |

The constructor reads the domain text (`domain_file`, else `pddl/domain_pddlstream.pddl`) and `pddl/stream.pddl`, builds a `BoxelStreams` instance, and exposes `home_config`: a `RobotConfig` named `q_home` at the Panda's rest pose, used as the initial robot configuration. A task may give the home configuration other joints through `BoxelStreams.set_home_joints`; the symbol stays `q_home`. With `--eye arm` the run's start configuration, the arm camera's first view, is `q_home`: `--eye-start-joints`, else the caller's home joints (the TAMPURA bridge passes TAMPURA's), else our table's start 30 degrees below the horizon (`arm_eye.TABLE_START_JOINTS`; `modes_from_args`). `--eye-start-tilt N` (-10 to 90 degrees below the horizon) is turned into the joints `--eye-start-joints` would give before `main()` runs (`sensing/start_tilt.py`), so the two flags cannot be combined.

`build_planner` in `planning/planner_setup.py` constructs the planner and sets further attributes: `search_options`, `sense_gate`, `corridor_test` and `search_sample_ratio` from the flags in the table under [Planning Call](#planning-call), `task_search` and `task_search_dir` with `--task-search` (see [Task search](#task-search)), the scene's reach envelope, contact floor and home joints on the streams, and `goal_config` (a declared goal configuration, see the robot and hand row below). It also writes the ledger's `domain` row. `arm_observe_views`, in the same file and run after the initial problem is exported, acts only when M8 is on (always, from the command line): it sets `m8_views` (the `ObserveViews` instance that computes the observation configurations and the object-centred look's configurations) and `sense_over_region`, and with a look mode on also `look_on` (`True`), `look_mode` (`'boxel'` or `'centred'`) and, for the boxel look, `look_views` (a `look_views.LookViews`, given the planner's `home_config`) and `pick_blockers` (`--pick-blockers`). With `--lw1` the loop sets `lw1_knowledge` before every plan call (see [LW1 planning model](#lw1-planning-model)). `last_look_stats` holds the look facts' statistics of the last call (the look attributes are `False`, `'off'`, `None` and `{}` before `arm_observe_views`, and the pick-blocker attribute is `False`); `last_cells_told` is `{'told': N}`, the number of places the planner was told, in a `--grid-scope cells` run and `None` in every other run (see [Grid of cells](#grid-of-cells)).

---

## Problem Construction

The `create_problem()` method builds a PDDLStream problem, `PDDLProblem(domain_pddl, constant_map, stream_pddl, stream_map, init, goal)`, from the current world state. The constant map is empty.

### `_build_init()`: Building the Init State

The init state encodes everything the planner needs as ground atoms. `_build_init()` is rebuilt from scratch on every `plan()` call, so it always reflects the current registry and belief. It is a sequence of builders, each appending its facts to the init list, run in this order:

1. `_facts_registry`: the type, Know-If and object position facts of every boxel (of every cell with `--grid-scope cells`), and the pose commit fact of registered objects.
2. `_facts_view_blocking`: the census `blocks_view_at` facts, the placement-blocking `blocks_view_at` facts and `marginally_blocked` (not built with a look on).
3. `_facts_placement_hides`: `placement_hides` (built through `_compute_placement_hides`; needs a camera position).
4. `_facts_targets_and_tray`: `(Obj t)` per target, the tray facts and the visible targets with their pose commit fact.
5. `_facts_boxel_fits`: `boxel_fits` (and `place_covers` with `--grid-scope cells`).
6. `_facts_config_and_home`: `(Config q)`, `(at_config q)` and the home pseudo-boxel facts.
7. `_facts_m8`: the observation configurations and the over-region folds (M8, not built with a look on).
8. `_look_facts` (boxel look) or `_look_facts_centred` (object-centred look), after `_look_for` has chosen what a look may hypothesise: the look facts (every run with a look, which is every run the command line starts).
9. `pick_blockers.add_facts`: the `blocks_pick` facts (a look on and `--pick-blockers on`; see [Pick blockers](#pick-blockers)).
10. `_facts_hand`: `handempty` or `holding`.
11. `_facts_stacking`: `clear`, `on_table` and `on`.

`_check_home_pseudo_boxel` then asserts that the facts naming `home` are the expected set (it appends nothing). With `--lw1` the init goes through `lw1_knowledge.translate` (see [LW1 planning model](#lw1-planning-model)). With a look on, the look domain's declared-predicate check runs. With `--grid-scope cells` the builder prints how many places the planner is told (`[grid cells] the planner is told N places`, or `[grid boxels]` with `--grid-merge on`; the view pseudo-boxels of `--eye fixed` are not counted). Last, the list is shuffled. The order of the appends is part of the behaviour, because the shuffle permutes the list it is given.

The rows of the table below that carry the note "not in look mode" belong to the sense domains. They are built only when the planner's `look_on` is false, which no command line sets (`--look` has no `off` value); they stay in the builder for a caller that constructs the planner without a look.

```mermaid
flowchart TD
    A["BoxelRegistry"] --> B["Type facts per boxel"]
    A --> C["KIF facts"]
    A --> D["Object position facts"]
    A --> P["placement_hides facts"]
    E["shadow_occluder_map + camera"] --> F["blocks_view_at facts"]
    G["Robot / hand state"] --> H["Config, handempty/holding"]
    I["Stacking state"] --> J["clear, on_table, on facts"]
    K["test_boxel_fits / can_hide / reach"] --> L["boxel_fits facts"]
    R["pose_radius per object"] --> S["obj_pose_known facts"]
    V["ObserveViews (M8)"] --> W["sense_view, look_config, view boxels, over-region folds"]
    LV["LookViews or ObserveViews (--look)"] --> LF["look_for, reveals, blocks_look_at, look_config, viewpoints"]
    PB["pick_blockers (--pick-blockers on)"] --> PBF["blocks_pick facts"]
    PBF --> M
    B --> M["PDDL Init"]
    LF --> M
    C --> M
    D --> M
    P --> M
    F --> M
    H --> M
    J --> M
    L --> M
    S --> M
    W --> M
```

The facts emitted, by category (with `--look` on, the rows marked "not in look mode" are skipped and the look facts of [Look Mode](#look-mode) replace the observation configurations):

| Category | Facts |
|----------|-------|
| **Type predicates** | `(Boxel b)` for every boxel (with `--grid-scope cells` for every cell, and for no OBJECT record: a block is no place); `(is_shadow b)`, `(is_object b)` + `(Obj b)`, or `(is_free_space b)` by type (an occupied cell of the grid of cells gets none of these); `(on_surface b)` for a free-space cell that rests on a support surface; `(Obj t)` for every name in `target_objects`. `is_shadow` and `is_object` are not in look mode. |
| **Know-If (KIF)** | `(obj_at_boxel_KIF target shadow)` for every shadow of the registry that is also in `known_empty_shadows` ("known not here"; a fragment sensed empty leaves the registry, a fragment parked as unresolved stays). `(obj_at_boxel_KIF target b)` for object and free-space boxels: the pipeline passes no `observed_clear_regions`, so all of them count as observed. They do not cover the whole table: the part of the table window the first image does not show is registered as hidden-region boxels (`arm_eye.unseen_boxels`, named `unseen_NNN`, shadow type), which get no Know-If fact for an unfound target until a look settles them. This holds for the arm camera's first image at `q_home` (`--eye arm`) and for the fixed camera's first image (`--eye fixed`). `(obj_at_boxel_KIF o s)` for every registered object `o` and every shadow fragment `s`: an object with a boxel of its own is known not to be in a fragment. **No** KIF fact for a target without a boxel and an unsensed shadow ("unknown"). With `--grid-scope cells` the free cells and the occupied cells (seen, with depth points of a block in them) get the target's Know-If fact, the unknown cells only when they are in `known_empty_shadows`, and the OBJECT records none. |
| **Object positions** | `(obj_at_boxel o o)` and `(obj_at_boxel_KIF o o)` for every registered object except the held one: its own OBJECT boxel, which `update_after_place` re-poses to the placed pose, is its location. The held object gets no location fact: `(holding o)` is its state, and its boxel is the stale pick-time box. `BeliefState.occluders_moved` is a belief annotation; no fact is built from it. If a fact ever names a boxel the registry does not hold, `compute_kin` reports it (see Diagnostics) and yields nothing. With `--grid-scope cells` a block has no place of its own: its location is one fact `(obj_at_boxel o c)` for its handle cell `c` (`uniform_grid.handle_cell`: the cell under the centre of its box when that cell names the block, else the first cell that names it) with its Know-If fact `(obj_at_boxel_KIF o c)` (written beside it when the cell is seen; for an unknown cell it comes from the Know-If row's rule that gives every registered object the fact of every hidden region), and `(place_covers o c t)` for every table cell `t` under a cell that names the block, so a block bigger than a cell is not offered once per cell. |
| **Pose commit (M8)** | `(obj_pose_known o)` for every registered, unheld object whose `pose_radius` is within its commit margin, and for each visible target under the same gate. With M8 off only visible targets get the fact, ungated. With `--eye fixed` no camera can lower a radius, so the rule asks only that a grasp family fit the believed extents (`pose_belief.pose_known` with `EYE_ONLY`). See [Pose-Gated Picks and Observation](#pose-gated-picks-and-observation-m8-to-m10). |
| **Visibility geometry** (not in look mode) | `(blocks_view_at occluder occluder shadow)` from `shadow_occluder_map`, keyed to the occluder's own boxel exactly like `obj_at_boxel` (the derived `blocks_view` needs the two keys to agree). The map comes from the blocker census over the registry (`compute_shadow_blockers`, one render of the fixed camera), refreshed after every place and whenever the integrity monitor or a new registration changes the registry, so a listed blocker blocks from wherever it stands. Without a map, each shadow is blocked by the object that casts it. |
| **Placement-blocking geometry** (not in look mode) | `(blocks_view_at obj free_boxel shadow)` facts stop the planner from placing an occluder into a corridor the robot has cleared. They use the **shared sense grid** (`perception.sense_ray_slices` endpoints and the 5 % per-slice `SENSE_MARGINAL_BLOCKED_FRACTION`): a free boxel blocks a shadow iff on some slice it would intercept more than the marginal fraction of that slice's rays, exactly the census's listing criterion. For cells the pair test does not flag, **per-object egregious volume triples** add the volume the census will actually see after a place: each object-extent class (mm-quantized; the tray is excluded as unpickable) is tested as a virtual box with the object's estimated extents centred on the cell, bottom on the cell floor. The triples use the looser `PLACEMENT_EGREGIOUS_BLOCKED_FRACTION` (0.15, "would blind more than one full row of a 7 x 7 coarse slice") because testing at the census margin itself counted so much of the table as corridor-blocking under the shallow camera that planning time doubled. Placements in the marginal band (5 to 15 %) stay allowed; if the census later lists them, the ordinary replan handles it. With `--corridor-test object` the cell test is skipped and only the virtual boxes are tested. Non-empty triple sets are logged (see Diagnostics). |
| **Tray** | `(Obj tray)`, `(Boxel tray)`, `(is_tray tray)` when `tray_name` is set (`is_tray` not in look mode). |
| **Visible targets** | `(obj_at_boxel t b)` and `(obj_at_boxel_KIF t b)` for already-visible targets, plus `(obj_pose_known t)` as described in the pose commit row. With `--grid-scope cells`, `b` is the target's handle cell. |
| **Placement fitness** | `(boxel_fits o b)` for each `(object, free-space)` pair satisfying `test_boxel_fits()` whose place target (the body's centre at the cell, which is the cell centre, raised to the body's resting height on the cell's floor when the cell is lower than the body, plus the lowest grasp offset that clears the body's half-height by 1 cm; the same target `compute_kin` tests) lies inside the reach envelope (`streams.ee_reachable`: a sphere of radius 0.815 m centred at world z 0.066 m, 1.6 cm above the Panda's base frame, and a flat horizontal limit of 0.80 m from the base; the flat limit alone admits cells at approach height that IK cannot reach, and another robot mounting declares its own envelope through `set_reach`). An object without a boxel yet, the hidden target, is sized by the class prior `NOMINAL_HIDDEN_EXTENTS` (a 4 cm cube): the planner knows the class of object it seeks, not the instance's size. For `(object, shadow)` pairs (not in look mode) the fact is the sense hideability fact: with `--sense-gate off` (default) it is emitted for every pair; with `strict` only where `test_target_can_hide_in_shadow()` passes, which tries resting positions every 1 cm inside the fragment (at most 12 per axis) and requires all eight corners of the object's box to be hidden from the camera while it rests on the table. A target without a boxel is sized by the class lower bound `NOMINAL_HIDDEN_EXTENTS_MIN` (3 cm) for this question, "could any sought-class instance hide here". With `--grid-scope cells` the pair test is the grid's own (`uniform_grid.place_cells`): `(boxel_fits o b)` for each free cell `b` on the table layer such that the block's box, centred on `b` and standing on the table, stays inside the lattice and every cell it meets is seen (free or occupied, not unknown), with the same reach gate on the place target; `(place_covers o b c)` then names each table cell `c` under that box. Blocks of one size share one test per anchor. |
| **Placement hides** | `(placement_hides o b)` for each (registered object, free cell) whose virtual box at the cell (footprint centred, bottom on the cell floor, the object's estimated extents) would intercept at least half the camera rays to a 3 x 3 x 3 lattice over another registered object's box (`_compute_placement_hides`). The fact needs a camera position (it is not built with `--eye arm` or `--eye fixed`). The tray is neither the placed nor the hidden body; the held object is not a body the camera can lose (its position is stale) but its extents still decide where it may be placed. `place` requires the fact's absence, `place_hiding` (cost 2) its presence. The per-object count is logged (see Diagnostics). |
| **Marginal blockage** (not in look mode) | `(marginally_blocked shadow)` for a blocked fragment whose worst census slice is at most half blocked (the `blocked_fraction` that `compute_shadow_blockers` records on the fragment). Diagnostic only: no action consumes it. |
| **Robot / hand** | `(Config q)`, `(at_config q)`; `(handempty)`, or `(holding o)` when an object is carried across replans. With a declared goal configuration (`goal_config`, set for the TAMPURA bridge's tasks) also `(Config q_home)`, `(Boxel home)` and `(config_for_boxel q_home home)`, so a move can reach home from any configuration; `home` is a pseudo-boxel, not a registry boxel. |
| **Observation configurations (M8)** (not in look mode) | `(sense_view q region)`, `(look_config q o)`, each configuration as `(Config q)` with a view pseudo-boxel `(Boxel view__q)`, `(is_view view__q)`, `(config_for_boxel q view__q)`, and the over-region folds. See the M8 section below. |
| **Look facts (`--look`)** | `(look_for o h)`, and for the boxel look `(Config q)`, `(config_for_boxel q v)`, `(reveals q r)`, `(blocks_look_at x b q r)`; for the object-centred look `(look_config q h)`, `(Config q)`, `(Boxel view__q)` and `(config_for_boxel q view__q)`. See [Look Mode](#look-mode). |
| **Pick blockers** (`--pick-blockers on`) | `(blocks_pick x bx o b)`: body `x`, standing at `bx`, is in the hand's way down to the pick of `o` at `b`. See [Pick blockers](#pick-blockers). |
| **Stacking** | `(clear o)` for every object with nothing on top (pick requires it), `(on_table o)` for every object that is neither stacked nor held, `(on a b)` for known stack relations when `stackable_objects` is supplied (stack goals only). |

The init list is shuffled before returning to avoid ordering bias in the search.

> **Placement fitness is static.** `(boxel_fits ?o ?b)` is **not** a PDDLStream test stream: adaptive search re-evaluates a test stream across skeletons and refinements, and that dominated runtime (the note in `pddl/stream.pddl` says the same). Facts are precomputed in `_build_init()` from the current registry snapshot, valid only for one `plan()` call, which is why `_build_init()` is fully rebuilt every replan.

---

## Pose-Gated Picks and Observation (M8 to M10)

Three model tweaks make the planner reason about how well an object's pose is known, not only where the object is. Each sits behind a switch that `main()` sets once per run (`pose_belief.SWITCHES`). `--m8`, `--m9`, `--m10`, `--pick-aperture-from-pose` and `--sense-over-region` default to `on`, and `off` runs the pipeline without the effect described; the pick fixes' defaults are in their rows. A look needs M8 (`modes_from_args` raises for `--look` with `--m8 off`), and every command-line run has a look, so in practice `--m8` stays `on`.

| Switch | Flag | Effect |
|--------|------|--------|
| M8 | `--m8` | `pick` requires `(obj_pose_known ?o)`; `sense` takes a sensing configuration; a wrist-camera `observe` action establishes the fact (in the look domains the `look` action does both jobs). Loads the generated domain `pddl/domain_pddlstream_m8.pddl`, the base of the look domains. |
| M9 | `--m9` | For an object with a valid fit, the grasp yaws and the commit margin follow the fitted top-face rectangle (yaw and fused extents), each pinch span being the wider of the fitted rectangle and the registry box along the pads (or, with pick fix A, the body's outline); other objects keep the registry-box candidates. |
| M10 | `--m10` | A failed pick marks every body its pads touched as pose unknown, and a touched target is not retried inside the action, so the next plan has to look at it before it picks. |
| Aperture rule | `--pick-aperture-from-pose` | Execution side: the pads open to the pinch half-width plus `pose_radius` plus 8 mm, capped at the finger limit. |
| Over-region fold | `--sense-over-region` | With M8 on and no look on, sense from the target's pick configuration over the region when the arm there keeps out of the camera's view (below; never built in a look run). |
| Pick fix A | `--grasp-width-outline` (`off`, `on`, `top`) | The pinch is sized on the body's outline (the hull of the body pixels of the latest complete fitted view, along the pads) instead of the wider of the fitted rectangle and the registry box; `top` uses only the pixels of the top 16.25 mm, the band the pads can touch. Default: `top` with `--m9 on`, else `off`; needs `--m9 on`. Read by `sample_grasp` and the commit margin (`pose_belief.body_hull`). |
| Pick fix B | `--grasp-fit-first` (default `off`) | A body with no fitted pose is not picked from its box until one complete wrist view since it last moved (`pose_belief.awaiting_fit` makes `pose_known` false and the body look-eligible). Needs `--m8 on` and `--m9 on`. |
| Pick fix C | `--grasp-aim-fitted` (default: `on` with `--m9 on`, else `off`) | The kin stream's reach check, the pick-blocker descent and the executor's pick aim at one point, the fitted centre (`pose_belief.pick_aim_xy`), kept fresh at every box write. |
| Pick fix D | `--fitted-size-uncapped` (default `off`) | The fused top-face rectangle is stored as measured, not cut at the 76 mm grip limit. |

The pick's grip squeeze (`--grip-squeeze-mm`, default 0.5), the pick's arrival check (`--pick-arrival-check`, default `on`) and the pick's contact floor (`--pick-floor-mm`, default the fingertips' reach plus 2 mm, 13.25 mm) are execution settings; the kin stream reads the contact floor (`BoxelStreams.contact_floor`, set by `build_planner`) for the contact pose it certifies, and none of the three changes what the planner is told.

### Pose belief and the commit rule

Each OBJECT boxel carries `pose_radius`, the uncertainty of its centre in the table plane in metres (`inf` means unknown), plus a fitted `yaw`, fused `body_extents` and `rect_center` for M9. A complete detection (at least 6 pixels, the box's 3 x 3 x 3 lattice in view, no lattice point hidden by the robot, by another body of the scene or by a surface the own segmentation could not name) sets the radius to one pixel of detection noise along the grasp axes, plus the camera's calibrated yaw noise times the larger half-extent, plus a completion term; a partial detection leaves it, except at an object's first registration, where a finite, larger radius is set. A placement that the post-place render does not show sets it to a declared tolerance (3.6 mm), the commanded pose. An inferred or disturbed pose, a drop, a failed pick that touched the body (M10) and a grip lost after the lift set it to `inf`.

The planner commits to a pick only when `pose_radius` is within the commit margin: the smallest pose error a top-down pinch tolerates, over the grasp families the sampler would offer for the believed extents. Per family the margin is the smaller of `gripper_half_open - pinch_half - 2 mm` and half the perpendicular half-extent. The margin comes from the belief (the registry box, or the fitted rectangle under M9), never from the simulator, and an object whose every family is wider than the pinch limit has no margin and is never known. With `--eye fixed` the table's fixed camera is the only camera and nothing could lower a radius, so a body is known whenever it has a margin (`pose_belief.pose_known`, `EYE_ONLY`); a pick that then fails counts as a failed pick.

`_facts_registry` emits `(obj_pose_known o)` for every registered, unheld object that passes the rule (`_facts_targets_and_tray` applies the same gate to visible targets). Actions then move the fact: `pick` requires it; `observe` establishes it; `sense`, `place`, `place_hiding` and `stack` assert it optimistically (a found target, a commanded pose). At execution the pick checks the rule against the belief again; if the radius has left the margin, the plan is dropped and the next call observes first.

### Observation configurations

`observe_views.ObserveViews` computes the observation configurations at every `_build_init`, in the plan client (the DIRECT-mode twin of the world, posed from the belief), and the results enter the problem as static facts, like `boxel_fits`: FastDownward sees the finished set at once, so no stream binding can stand by (see the solve parameters). With a look on, which is every run the command line starts, the sense configurations, the observation configurations and the over-region folds below are not built (`_facts_m8` builds nothing when `look_on` is set); [Look Mode](#look-mode) replaces them. The object-centred look reuses `ObserveViews.look_configs` with its own standoffs and offsets and the view pseudo-boxels below, and both looks read `ObserveViews.parked`, the bodies parked by strikes. Each candidate is judged by the executor's own render test: the twin's arm is posed with `resetJointState` and one `getCameraImage` is taken in the plan client.

- **Sense configurations.** For each unsensed shadow fragment, in a fixed order: the current configuration, `q_home`, then three retracted top-down configurations on a 30 cm arc around the robot base. A candidate passes when the robot hides at most the 5 % marginal fraction of every sense slice of the fragment in the twin's render of the fixed camera. The current configuration and `q_home` (when it differs) are tested for every fragment, the retracted ones only for fragments those did not serve. Each pass is a fact `(sense_view q region)`. A fragment with no passing candidate falls back to the current configuration, so its sense can still be planned. `sense` takes the configuration as its third parameter, with `(at_config ?q)` and `(sense_view ?q ?region)` as preconditions; the executor reads only the first two parameters.
- **Look configurations.** For each registered, unheld, graspable object whose pose is not known: the wrist camera straight down over the believed centre, 20 cm and 30 cm above the box top, at wrist yaws 0 and 90 degrees. A candidate passes when the hand has a collision-free IK solution, the whole believed box lies inside the wrist image with an 8 pixel margin, and no lattice point is hidden by another body or by the robot's own fingers. Each pass is a fact `(look_config q object)`. An `observe` costs a `move` to the look configuration and the action itself (cost 1).
- **View pseudo-boxels.** Each configuration is declared `(Config q)` and gets a pseudo-boxel `view__<configuration name>` so that a `move` can reach it, like `home`. View boxels are not registry boxels; `_facts_m8` raises if a registry boxel carries the `view__` prefix, and `compute_kin_solution` yields nothing for them.
- **Over-region folds** (`--sense-over-region`). For each target and each fragment it may be sensed in (the `boxel_fits` pairs), the planner takes the first grasp `sample_grasp` yields and the first configuration `compute_kin_solution` yields over that fragment. If the twin's render shows the arm there hiding at most the marginal fraction of the fragment's slices, the facts `(Grasp g)`, `(valid_grasp t g)`, `(Config q)`, `(kin_solution t r g q)`, `(config_for_boxel q r)` and `(sense_view q r)` are asserted, and a plan can move there, sense and pick without moving again. A fragment the arm would block from there gets nothing, and the plan senses from a view configuration instead. These are static facts, not a test stream, because a stream lets the search try every IK branch over a blocked fragment at the cost of a search round each.

The `observe` action is executed by one wrist render at the look configuration. It re-poses every registered object the render shows completely, registers nothing new and touches no shadow or free boxel. Every observe ends the plan, whether it confirms the observed object (`observe_ok`: seen completely, `pose_radius` within the margin) or not (`observe_incomplete`), and the next call plans from the re-posed belief. An observe that does not confirm the object removes that look configuration and counts a strike. After three strikes, or when every look configuration of an object has been removed, the object is parked: it gets no more look facts, so no observe is planned for it. A re-registration of the object, or a re-pose by more than 1 mm, clears its strikes, its removed look configurations and its parking. A wrist render that does not show the object at all, with its believed region rendering empty, sends the object down the lost path as after a sense, without a strike.

### The generated domain

Every domain a run reads except the live one is generated from `pddl/domain_pddlstream.pddl` by applying a fixed list of edits, each at an anchor that must occur once, so a change to a shared action reaches every generated file without a second edit. The chain is: the live domain; M8's domain (`m8_domain.generate`, `pddl/domain_pddlstream_m8.pddl`); the look domains built on M8's (`look_domain.generate`: the boxel look `pddl/domain_pddlstream_look.pddl`, the object-centred look `pddl/domain_pddlstream_look_centred.pddl`); and the deltas on the boxel look's text: `pick_domain.apply` (`pddl/domain_pddlstream_look_pickblock.pddl`), `cells_domain.apply` (`pddl/domain_pddlstream_look_cells.pddl`) and the two LW1 forms (`lw1_domain`, `pddl/domain_pddlstream_look_lw1_literals.pddl` and `..._lw1_fluents.pddl`). `tools/gen_bridge_domain.py` writes each file (no flag: M8's file; `--look`, `--look-centred`, `--look --pick-blockers`, `--look --cells`, `--lw1 literals|fluents` for the others; with `--check` it writes nothing, says whether the file is current and exits 1 when it is missing or stale). `modes_from_args` refuses a run whose generated file is missing or stale (`m8_domain.domain_file`, `look_domain.domain_file`), and `check_domain_matches_switches` refuses one whose file does not match the M8 switch, `--look`, `--pick-blockers`, `--grid-scope` and `--lw1`. A look needs M8 on, so no command-line run reads the live domain itself; the M8 domain is the base of the look domains. M8's delta:

- predicates `(is_view ?b)`, `(sense_view ?q ?region)` and `(look_config ?q ?o)`;
- `sense` gains `?q` as its last parameter, with `(at_config ?q)` and `(sense_view ?q ?region)` as preconditions;
- `pick` requires `(obj_pose_known ?o)`; `place`, `place_hiding` and `stack` add it as an effect;
- the action `observe(?o ?q)` with preconditions `(Obj ?o)`, `(Config ?q)`, `(handempty)`, `(at_config ?q)`, `(look_config ?q ?o)` and `(obj_at_boxel ?o ?o)`, effect `(obj_pose_known ?o)`, cost 1.

The stream file `pddl/stream.pddl` has no delta. The ledger's `domain` row records the domain and stream file names with their SHA-256 and the switches of the run. The full action definitions are in [PDDL Domain Reference](PDDL_Domain_Reference).

---

## Look Mode

`--look boxel` (the default; `on` is the same) and `--look centred` replace the `sense` and `observe` actions by one wrist-camera `look` action. There is no `--look off`: every command-line run plans with a look. A look needs M8 on: `modes_from_args` raises otherwise. The domain it plans with is `pddl/domain_pddlstream_look.pddl` or `pddl/domain_pddlstream_look_centred.pddl`, generated by `look_domain.generate` and described in [PDDL Domain Reference](PDDL_Domain_Reference#the-look-domains); with `--pick-blockers on`, `--grid-scope cells` or `--lw1` the boxel look's text carries one more delta (see [The generated domain](#the-generated-domain)). The arm camera as the robot's eye, how viewpoints are chosen and how the executor handles a look are on [Look and Arm Camera](Look_and_Arm_Camera); this section covers what `_build_init()` emits.

**What the look domains do not use.** The look domains declare only the predicates an action, a derived predicate or a stream uses, so with `_build_init()` in look mode: `is_shadow`, `is_object` and `is_tray` are not emitted; the census facts (`blocks_view_at` from `shadow_occluder_map`) and the placement-blocking `blocks_view_at` facts are not built; `marginally_blocked` is not emitted; `boxel_fits` is emitted for free-space pairs only; and the sense facts of M8 (the `sense_view` set and the over-region folds) are not computed. The boxel look computes no `look_config` and no view pseudo-boxels either; the object-centred look computes its own, below. The look facts name what hides a view per configuration instead. After building the init, `_build_init()` raises a `ValueError` for any emitted predicate the look domain does not declare.

**`look_for` (both looks).** `_look_for()` returns what a look may hypothesise: `(look_for target fragment)` for each hidden target (a target with no OBJECT boxel) and each shadow fragment that is not already known empty (no Know-If fact) and that passes the sense gate (`--sense-gate`: every pair with `off`; with `strict`, `test_target_can_hide_in_shadow`, which without a camera position, as in every command-line run, is the size test alone); and `(look_for b b)` for each registered, unheld OBJECT boxel `b` that is not ungraspable, not parked by observation strikes, whose pose is not known and that is look-eligible (a grasp family fits its believed extents, or, with pick fix B, it awaits its fit). The second kind is a pose look. With `--grid-scope cells` the fragments are the unknown cells.

**Boxel look** (`_look_facts()`, needing `planner.look_views`). `look_views.LookViews.facts` takes the regions of `look_for`, the bodies of the pose looks, the current configuration, the extent classes of the registered OBJECT boxels (mm-quantised, the tray excluded) and the free-space cells on a support surface within the arm's reach limit of the base, and certifies viewpoints in the plan twin: a free-space boxel `v` the camera stands in, a configuration `q` for it, and one render at `q`. The facts are `(Config q)`, `(config_for_boxel q v)`, `(reveals q r)` for every region or object the render shows (a region when on every slice at most the sense tolerance, 5 % of the slice's points, is outside the image or behind a surface that is no registered body; an object when its whole believed box is in the image with an 8 pixel margin, tolerance 0; with `--grid-scope cells` a cell's tolerance is the hidden rule's: none with `--grid-hidden-rule any`, 5 % or 51 % of a slice with `5pct` or `51pct`) and `(blocks_look_at x b q r)` for a registered body `x` that hides part of that view, at its own boxel and at each cell `b` where placing it would hide the view. For each goal (a region, or a pose look's object box grown by its pose radius, at most 4 cm) it ranks the viewpoint cells, tries at most `LOOK_BOXELS_RANKED` (4) of them until `LOOK_BOXELS_PER_GOAL` (2) viewpoints reveal the goal clear, scores the camera poses of each cell analytically, and gives the best `LOOK_TRIES` (3) of them IK, a collision check and one render in the plan twin (`sensing/look_views.py`). The look is a plan step like any other: the planner moves the arm to `q`, and a body that blocks the view may be relocated first. With `--grid-scope cells` the goals are unknown cells, and the camera stands in a free cell or in the space above the lattice's height limit (up to 0.5 m over the table, `spot_...` boxes that are no place); every view's viewpoint is then its configuration's view pseudo-boxel (`view__<name>`, emitted as `(Boxel ...)`), which the `[grid ...] the planner is told N places` count leaves out; `--grid-look group` also aims a look at a group of unknown cells that share faces, at most 20 cm wide in x and y, and keeps a view only when it shows every cell of the group (not with `--grid-merge on`). With `--eye fixed` every view is the table's fixed camera's image with the arm at home or at a retracted configuration (`LookViews._fixed_certs`), a view's viewpoint is that configuration's view pseudo-boxel (`view__<name>`, emitted as `(Boxel ...)`), and the bodies standing in front of a goal are its `blocks_look_at` bodies, so a plan stands them somewhere else first.

**Object-centred look** (`_look_facts_centred()`, needing `planner.m8_views`). The camera is aimed at the centre of what the look is about. A pose look uses the observation rule of M8's `observe` (straight down over the box). A region look tries standoffs of 0.20, 0.30, 0.40 and 0.50 m and horizontal offsets of 0, 0.15, 0.25 and 0.35 m from the centre (`CENTRED_REGION_STANDOFFS`, `CENTRED_REGION_OFFSETS` in `sensing/observe_views.py`) and keeps the first four passing configurations (`CENTRED_REGION_MAX_CONFIGS`). The plan twin certifies for each that all of `?h` is in view and unblocked. The facts are `(look_config q h)`, `(Config q)` and a view pseudo-boxel `view__<name of q>` with `(Boxel ...)` and `(config_for_boxel q view__q)`; `is_view` is not emitted. Nothing asks the boxel model about any other region, any other body or free space. A hypothesis with no passing configuration gets no look, and the log says why.

Both looks print a `[look] init:` line (see Diagnostics), and `planner.last_look_stats` holds its numbers. With `--eye arm` (the default) and with `--eye fixed`, `build_planner` gives the planner no camera position and `shadow_occluder_map` is empty, so the facts that rest on a fixed camera (`placement_hides`, the placement-blocking facts, the census) do not exist in any command-line run.

---

## Model Variants

The planner and its streams are the same in every variant; what changes is the init the builders emit, the domain text and, in one case, the engine of the optimistic search. Every variant here is behind a flag and keeps the other arms' runs as they were.

### Grid of cells

The full grid (`--baseline uniform --grid-scope cells`, cell size `--grid-cell-cm N`) tells the planner the cells of one lattice over the workspace and nothing else (`world/uniform_grid.py`). It needs `--look boxel`, `--pick-blockers off` and `--lw1 off` (`main()` and `look_domain.domain_file` refuse the others) and reads `pddl/domain_pddlstream_look_cells.pddl`.

- **Cells.** The lattice covers the workspace: the table window cut at the arm's flat reach (0.80 m from the robot's base, or the scene's reach envelope), up to a fixed height above the table, the same on every instance: 16 cm on our table (`BoxelTestEnv.GRID_TOP_M`) and 8.1 cm on the Find Die bridge (`task_spec.GRID_TOP_M`). On the Find Die bridge `--grid-xy tampura` cuts it from TAMPURA's visibility region instead of the window W, and a put-down still needs a cell whose centre lies inside W; `--grid-xy w` is the default, and on our table the only value. It starts at the workspace's low corner; every cell is the cell size (`--grid-cell-cm`, 0.5 to 80 cm, taken exactly; unset: the largest object size plus 1 cm, rounded up to a whole centimetre, or `--uniform-cell-size` when that is larger), except that the last cell of an axis is cut at the workspace's edge when the cell size does not divide it, so the cells cover the workspace exactly and none reaches past it. A cell is free, occupied (seen, with depth points of a block in it) or unknown (partly unseen). `--grid-hidden-rule` says when a cell is unknown. Every cell is sampled with the points a look samples a region with, strictly inside the cell, and a point is hidden when it lies outside the image or behind a surface in the depth image. `any` (default): the cell is unknown when any of its points is hidden; `5pct`: when more than 5 % of all its points are hidden; `51pct`: when more than 51 % are. The first image labels the cells by this rule (`uniform_grid.ray_unknown_cells`) and every look judges a cell by it; no shadow box is cast in this run. The cells that share volume with the cavity of a seen hollow body (a cup on the Find Die bridge) are unknown whatever the rays said (`uniform_grid.with_cavity_cells`). With `--grid-scope all` the same flag is a volume share instead: a cell is unknown when it shares volume with a hidden region (`any`) or when more than 5 % or 51 % of its volume is hidden. An unknown cell stays whole until one look sees all of it. A block is no place: the cells that hold some of its depth points name it (`uniform_grid.point_cells`), an occupied and an unknown cell alike, and its OBJECT record stays in the registry for the streams and the executor.
- **Names.** The domain keeps the names `Boxel`, `obj_at_boxel`, `config_for_boxel` and `boxel_fits` for "a place the planner knows"; in this run every one of them names a grid cell.
- **Where a block is.** One fact `obj_at_boxel` at its handle cell, and `place_covers` for the table cells under the cells that name it (for a put-down: the table cells under the box it fills at the anchor; see the fact table above), so a block bigger than a cell is not offered once per cell.
- **The domain delta** (`planning/cells_domain.py`, applied to the boxel look's text): a static `(place_covers ?o ?b ?c)`; derived `(cell_taken ?c)` (some block stands over `?c` now) and `(place_blocked ?o ?b)` (a cell under `?o` at `?b` is taken); `pick` also deletes `(obj_at_boxel ?o ?o)`, the place a pose look names, so a picked block hides nothing afterwards; `place` and `place_hiding` require `(not (place_blocked ?o ?b))`, so one plan cannot put two blocks on overlapping cells and can use the cells a picked block has left; `move` does not ask `(Boxel ?b)` of its target, so the configuration of a stack, which is for the block under it, is reachable; `stack` is refused onto itself. A block stacked in a plan is not picked again in the same plan, because `stack`'s effect names a place this run does not have.
- **Group look.** `--grid-look group` aims a look at a group of unknown cells (see [Look Mode](#look-mode)).
- **Each round.** Before every plan call the loop brings the cell labels in line with the registry (`uniform_grid.label_cells`) and prints `[grid cells] N cells of S m: ...` (free, unknown, occupied) and each block's cells.

`--grid-scope free` (the default with `--baseline uniform`) and `--grid-scope all` keep the blocks' own boxels and the unchanged look domain: `free` cuts only free space into cells, `all` puts the lattice over the whole workspace, one unknown region per cell.

**Voxbox** (`--grid-merge on`, only with the grid of cells and not with `--grid-look group`; `world/voxbox.py`) is the full grid with its cells merged before every plan call. Every cell has a type, its kind (free, occupied, unknown) and by whom (the blocks that stand in it; for an unknown cell what hides it and whether the planner is told it is known empty). Cells merge from scratch in lattice order: a box grows along x while the next cell has its type, then along y while the whole row has it, then along z while the whole slab has it; there is no split step and no size limit. A boxel of one cell is the cell's own record, a bigger one is named `box_<first cell>_to_<last cell>`. The planner and its streams get that registry (`voxbox.regions`), the executor reads the plan's places from it and maps a boxel back to its cells (`voxbox.cells_of`), and the known-empty list goes through `voxbox.names`; the labels stay on the cells, which every look and action change as in the full grid. The domain is the cells domain; the loop prints `[voxbox] boxels (cells they hold): ...` and the planner prints `[grid boxels] the planner is told N places`. The time of each merge is kept outside the planning time and reported in `timing_summary.json` (`total_merge_time_s`, `per_call_merge_time_s`).

### Pick blockers

With `--pick-blockers on` (default `off`; boxel look only) the planner is told, before every plan, which body stands in the hand's way down to which pick, and `pick` requires that none does, so a plan that needs the pick moves the blocker first. `planning/pick_blockers.py` puts the robot's hand in the plan twin on the way of every pick a plan could make (from the approach pose straight down to the contact pose, at the executor's finger opening, sampled at the motion check's resolution), asks the physics engine which other body the gripper links come nearer to than the sum of the two bodies' pose radii, and writes `(blocks_pick x bx o b)`: body `x` standing at `bx` blocks the pick of `o` at `b`. A pick counts as blocked only when every grip direction the grasp sampler offers (and that has IK) is blocked; then every body that blocks at least one direction gives a fact. For a body a plan could hold, each free cell on a surface where it could be put down gets a fact when, with the body there and the others where they stand, every direction of `o` is blocked and the body blocks at least one. The domain delta (`planning/pick_domain.py`) adds `blocks_pick`, the derived `(pick_blocked ?o ?b)` and one more condition of `pick`; the file is `pddl/domain_pddlstream_look_pickblock.pddl`. The loop reads the facts too: with the switch on, a no-plan while a goal object's pick is blocked in the last start state ends as `pick_blocked` (or `pick_giveup` when a blocking body was given up; the code does not check that the blocked pick is why no plan exists), and `dead_end_reboxelize` cuts the free space again with a shuffled merge, at most twice an episode and never under the uniform grid, before such a no-plan ends the episode.

### LW1 planning model

`--lw1 literals` and `--lw1 fluents` plan the boxel look with LW1's planning model (Bonet and Geffner, 2014), written by hand as PDDL; no LW1 code runs. They need `--look boxel`, `--pick-blockers off` (`pipeline_args._check_lw1` refuses the switch on) and `--eye arm` (`modes_from_args` refuses `--lw1` with `--eye fixed`), and are refused with the grid of cells (`main()`); `--lw1 off` (default) is the boxel look as described above. The domain texts (`planning/lw1_domain.py`, `pddl/domain_pddlstream_look_lw1_literals.pddl`, `pddl/domain_pddlstream_look_lw1_fluents.pddl`) add a second look outcome, `look_none` ("`?o` is seen in none of its candidate regions in clear view"), and LW1's two rules for a variable as plan steps, `deduce_at_by_elimination` and `deduce_not_elsewhere`. `literals` carries partial observability as knowledge literals `(K_at ?o ?b)` ("known there") and `(Kn_at ?o ?b)` ("known not there"); `fluents` keeps the two fluents `obj_at_boxel` and `obj_at_boxel_KIF`. `planning/lw1_init.py` (`Lw1Knowledge.translate`, called at the end of `_build_init`) translates the init for `literals` and, for both forms, closes it under the two rules to a fixed point, as LW1 closes its first state; it records the source of every "known not there" fact (a region seen empty, parked after three blocked looks, suspended, observed clear, registered body, the closure's own rule). The executor dispatches `look_none` with the look handler and decides only whether the plan goes on, and closes the two deduction steps at once without any motion or belief change (`acting/lw1_steps.py`).

### Task search

`--task-search` (default `off`) changes the engine of the optimistic search inside PDDLStream. `off` is Fast Downward with the search that `--planner` names. `ff` calls FF v2.3, as LW1 calls it, on the grounded task, without a time limit; `ff-30s` gives FF 30 s of CPU per search; `fd-unit` (Fast Downward with every action cost 1) and `ff+fd` (both engines on every search call, FF's plan returned) are diagnostics. `_bind_task_search` in `planning/pddlstream_planner.py` binds PDDLStream's two names that go to Fast Downward (`sas_from_instantiated` and `solve_from_task` in `plan_streams`) to the stand-ins of `planning/ff_seam.py`, once per process (one value and one run folder per process). The seam writes the grounded task as a ground PDDL file pair, runs the FF binary (`SB_FF_BINARY` names the copy to use; the binary's SHA-256 is checked), reads FF's text, and applies FF's plan to the grounded task before returning it; a plan that is not a plan of the task, a crash or a writer stop ends the episode with its cause, never as "no plan". FF ignores the `--planner` search keyword (`ff`, `ff-30s` and `ff+fd`; `ff+fd` also runs Fast Downward on the same task and records its answer, FF's plan is the one returned). The run directory receives `ff_calls.jsonl`, one line per search call, and the first call's two files, `ff_first_domain.pddl` and `ff_first_problem.pddl`.

---

## Stream Map

`_get_stream_map()` connects PDDL stream names to Python generator callables, each wrapped with PDDLStream's `from_gen_fn()` adapter. **Four** streams are registered:

| PDDL Stream | Python Generator | Explanation |
|-------------|-----------------|-------------|
| `sample-grasp` | `BoxelStreams.sample_grasp` | Yields `Grasp` objects: top-down grasps over the object's estimated box, one per feasible wrist yaw and approach offset (10 cm and 6 cm above the box centre; an offset that does not clear a registered box's half-height by 1 cm is skipped). A footprint whose two extents differ by at most 5 mm is square and gets one yaw. A pinch wider than 7.6 cm is not offered. With M9 on and a valid fitted yaw, the yaws follow the fitted rectangle and each span is the wider of the fitted rectangle and the registry box along the pads (with pick fix A, the span is sized on the body's outline instead). With the `grasp_wrist_home` slip fix on (a default, see **Slip fixes** in the Execution Pipeline page), each candidate yaw is replaced by its half-turn twin (yaw + 180 degrees) when the twin's predicted wrist joint is nearer home by more than 10 degrees (twice `WRIST_HOME_TIE_BAND`, `pose_belief.wrist_home_twin`), else it is kept, and an object without a believed box keeps its candidate yaws; a twin is the same pinch with the pads swapped, so the spans, the count and the order are unchanged. Yields nothing for an object marked ungraspable after repeated pick failures. |
| `plan-motion` | `BoxelStreams.plan_motion` | Yields `Trajectory` objects (collision-free paths from RRT-Connect with shortcut smoothing). |
| `compute-kin` | `BoxelStreams.compute_kin_solution` | Yields `RobotConfig` IK solutions for pick/place at a boxel. Certifies an approach configuration only when the contact pose below it also has an IK solution (the contact pose is the object's top minus 5 mm, not below the contact floor, 13.25 mm over the surface by default), and yields nothing outside the reach envelope or for the `home` and view pseudo-boxels. With `--grid-scope cells`, a cell that names the block standing in it is that block's pick, computed from the block's own record; the certified facts stay named after the cell. For a shadow fragment (an unknown cell too) whose centre is out of reach but part of which is within it, the pick aims at the reachable part (`region_reach_aim`, the centroid of the reachable points of a 9 x 9 lattice over the fragment's footprint); place destinations and known objects are never re-aimed. |
| `compute-stack-kin` | `BoxelStreams.compute_stack_kin_solution` | Yields `RobotConfig` IK solutions for stacking one object on another. |

There is no stream for `boxel_fits`, none for the observation configurations, none for the look facts and none for the pick-blocker facts. PDDLStream calls these generators lazily during search; if a stream yields nothing (IK failure, no collision-free path), the search retries with alternative bindings or reports failure. See [Robot Control and Streams](Robot_Control_and_Streams) for the generator implementations. The Wumpus world drives the same PDDLStream `solve` with these search settings and declares no stream at all (its motions and pick configurations are static init facts; see [Wumpus World](Wumpus_World)).

---

## Planning Call

```python
planner.plan(
    target_objects,
    goal,
    current_config=None,
    known_empty_shadows=None,
    moved_occluders=None,
    max_time=30.0,
    verbose=True,
    observed_clear_regions=None,
    visible_target_locations=None,
    on_relations=None,
    stackable_objects=None,
    unit_costs=False,
    held_obj=None,
    planner='ff-astar2',
)
```

| Parameter | Explanation |
|-----------|-------------|
| `target_objects` | The goal objects the planner names: the sought target for a holding goal, the cubes of the tower for stack goals. Registered objects enter through their OBJECT boxels and the tray through `tray_name`. |
| `goal` | The goal AST: `('holding', t)`, an `('and', ...)` of `('on', a, b)` clauses for stacking (a tower on the table adds `('on_table', base)`), `('handempty',)` for a disposal plan. With a declared goal configuration the mission goal gains an `('at_config', q_home)` conjunct. |
| `current_config` | The robot's actual joint configuration at plan time. |
| `known_empty_shadows` | Fragments the planner must not offer again: those confirmed empty by a look (or a sense) and those parked as unresolved, suspensions included. With `--grid-merge on` the loop passes the boxels all of whose cells are in that list (`voxbox.names`). |
| `moved_occluders` | Accepted for the belief annotation `BeliefState.occluders_moved`; no init fact is built from it. |
| `max_time` | Per-call PDDLStream time budget. The pipeline passes the `--max-plan-time` value (default `1800` s); the method's own default is `30.0` s. |
| `verbose` | Prints the call's header and PDDLStream's solution listing, and is passed on to PDDLStream's `solve()`, where it makes the solver print the result of each stream application; the pipeline sets it for `--log-level verbose`. |
| `observed_clear_regions`, `visible_target_locations`, `on_relations`, `stackable_objects` | Observation and stacking state threaded into `_build_init()`. `observed_clear_regions=None` treats every object and free-space boxel as observed; `visible_target_locations` maps each target seen in the first observation to its boxel (with `--grid-scope cells` the planner takes the handle cell under the target instead); `(on ...)` facts are emitted only when `stackable_objects` is supplied. |
| `unit_costs` | When `True`, overrides the domain action costs (`place_hiding` 2, `stack` 3, all others 1) with uniform cost `1`. That also removes the placement-hides penalty and the preference for placing over stacking. CLI `--unit-costs`. |
| `held_obj` | If set, the planner starts from `(holding held_obj)` instead of `(handempty)`. |
| `planner` | FastDownward search configuration (a PDDLStream `SEARCH_OPTIONS` name) used for every action-plan search inside the adaptive algorithm; CLI `--planner`, default `ff-astar2`. |

### Search configuration

The default `ff-astar2` is PDDLStream's own: eager weighted A* with the FF heuristic doubled (`f = g + 2h`) and preferred operators. The domain's action costs (`total-cost`) are in the search, but the doubled heuristic can outweigh them, so the first plan returned is not always the cheapest: it can, for example, place the same object twice while a shorter plan exists. `ff-astar1` (`f = g + h`) removes such detours but expands far more nodes in the searches that end without a plan (seed 13: 12 s at weight 2, 103 s at weight 1; seed 999: 4 to 15 s at weight 2, a 900 s cap at weight 1), so it is opt-in. No FF-based configuration is cost-optimal, since FF is inadmissible, and `success_cost` stays infinite, so every call returns the first plan under the bound; `dijkstra` is cost-optimal, blind and slow.

| `--planner` | FastDownward configuration |
|-------------|----------------------------|
| `ff-astar2` (default) | Eager weighted A*, FF heuristic with weight 2, preferred operators. |
| `ff-astar1` | The same with weight 1. |
| `ff-astar` | Plain A* with FF, no preferred operators. |
| `ff-wastar1`, `ff-wastar2` | Lazy weighted A* with FF and preferred operators. |
| `dijkstra` | A* with the blind heuristic: cost-optimal. |

With `--task-search ff`, `ff-30s` or `ff+fd` the search that runs is FF's and ignores this choice (see [Task search](#task-search)).

### Solve parameters

`plan()` calls `create_problem()`, prints the diagnostics listed below, and then invokes PDDLStream's `solve()`:

| Argument | Value |
|----------|-------|
| `algorithm` | `'adaptive'`: raises the stream complexity level until a plan exists, interleaving FastDownward searches with stream sampling. |
| `max_time`, `unit_costs`, `planner`, `verbose` | The parameters of the same names. |
| `search_sample_ratio` | `0.25` (`SEARCH_SAMPLE_RATIO`; `--search-sample-ratio` overrides it; PDDLStream's default is `1`). |
| `effort_weight` | `1` (`--search-effort-weight`; `off` is PDDLStream's own default, no weighting). A number weighs a stream result's effort against action cost in the optimistic search, so the search prefers results already refined to a fresh unrefined alternative. |
| `initial_complexity` | `3` (`--search-initial-complexity`; `0` is PDDLStream's own default). The stream complexity level the adaptive loop starts at: a pick needs a grasp, a kinematic solution and a motion, three stream levels, so the levels 0 to 2 find no plan. |

`search_options_from` builds the last two arguments from the flags (`modes_from_args` calls it), and `build_planner` hands them to the planner's `search_options` attribute.

The sample ratio sets how much sampling time each adaptive iteration gets relative to its search time. PDDLStream busy-waits that whole budget on bindings that stand by, so a skeleton that can never bind (an ungraspable box in the only corridor, say) doubles the wall clock every iteration until the plan cap. A quarter of the default still gives every binding its one call per iteration and cuts the spin fourfold. The solution is converted into a list of action tuples `(action_name, arg1, arg2, ...)`, or `None` on failure.

### Planner attributes and flags

| Flag | Default | Effect |
|------|---------|--------|
| `--max-plan-time` | `1800` | Per-call `max_time` in seconds (the bridge's default is 900). |
| `--planner` | `ff-astar2` | FastDownward search configuration. |
| `--unit-costs` | off | Every action costs 1. |
| `--sense-gate` | `off` | What the hideability test means: `off` passes every (object, fragment) pair; `strict` passes a pair only where a target-class box can rest fully occluded in the fragment, a test that needs the planner's camera position. With a look the same test decides which fragments get a `look_for` fact (`_look_for`); a command-line run gives the planner no camera position, and `strict` is then the size test alone: the fragment is at least as large as the object's box on every axis (a 3 cm cube for a target without a boxel). Planner attribute `sense_gate`. |
| `--corridor-test` | `cell+object` | How placement-blocking facts are tested: the cell's AABB at the census margin plus per-object virtual boxes, or `object` for the virtual boxes alone (the volume the census will see after the place; a coarse merged cell does not block a corridor that a placement at its centre would leave clear). Attribute `corridor_test`. Read only when the placement-blocking facts are built: not with a look, so no command-line run uses it. |
| `--search-sample-ratio` | unset (the planner's `0.25`) | Sampling-to-search budget ratio of the adaptive solve. Attribute `search_sample_ratio`. |
| `--m8`, `--m9`, `--m10`, `--pick-aperture-from-pose` | `on` | The model tweaks above. |
| `--sense-over-region` | `on` | Offer the over-region folds; needs M8; not offered in look mode, so no command-line run builds them. Attribute `sense_over_region`. |
| `--look` | `boxel` | `boxel` (`on` is the same) or `centred`: plan with the look domain, which replaces `sense` and `observe` by `look`. No `off` value. Needs M8. Attributes `look_on`, `look_mode`, `look_views`. See [Look Mode](#look-mode). |
| `--eye` | `arm` | `arm`: every image comes from the arm camera, the first one at the start configuration, which is `q_home`; needs a look mode. `fixed`: the table's fixed camera is the only camera (needs `--look boxel`, takes none of the arm camera's switches). With either, the planner gets no camera position and no census. `--eye-start-joints` (default empty) and `--eye-start-tilt` give the arm camera's start configuration. See [Look and Arm Camera](Look_and_Arm_Camera). |
| `--interior-regions` | `on` | An object whose class declares a cavity that holds the target class owns a hiding region under it, an ordinary shadow fragment to the planner (see Belief State Propagation); a scene whose classes declare no cavity gets none. `off` removes it. |
| `--pick-blockers` | `off` | `on` (boxel look only): the hand's way down to each pick is tested before every plan and a body in it blocks the pick. Attribute `pick_blockers`. See [Pick blockers](#pick-blockers). |
| `--lw1` | `off` | `literals` or `fluents`: plan the boxel look with LW1's planning model; needs `--pick-blockers off`. Attribute `lw1_knowledge`. See [LW1 planning model](#lw1-planning-model). |
| `--baseline`, `--grid-scope`, `--grid-cell-cm`, `--grid-hidden-rule`, `--grid-look`, `--grid-merge`, `--grid-xy` | `semantic`, `free`, unset, `any`, `cell`, `off`, `w` | The arm: semantic boxels, the full grid of cells (`--baseline uniform --grid-scope cells`), voxbox (`--grid-merge on`). See [What the planner is told, by arm](#what-the-planner-is-told-by-arm) and [Grid of cells](#grid-of-cells). |
| `--task-search` | `off` | `ff`, `ff-30s`, `fd-unit` or `ff+fd`: the engine of the optimistic search. Attribute `task_search`. See [Task search](#task-search). |
| Pick settings | | `--pick-floor-mm` (contact floor, default 13.25 mm), `--grasp-width-outline`, `--grasp-fit-first`, `--grasp-aim-fitted`, `--fitted-size-uncapped`: see [Pose-Gated Picks and Observation](#pose-gated-picks-and-observation-m8-to-m10). |
| `--m7` | `on` | Rediscovery of a registered body by a sense: `on` keeps the still-hidden fragments and suspends a region at the give-up (see Belief State Propagation); `off` drops them unrendered. Sets `execution.M7`, which the sense handler reads, so it changes no behaviour in a run with a look; with `off` the run's `timing_summary.json` has no `m7_suspend_s` and `m7_suspensions` keys. |
| `--search-effort-weight` | `1` | The solve's `effort_weight`: a number, or `off`. Attribute `search_options`. |
| `--search-initial-complexity` | `3` | The solve's `initial_complexity`; `0` is PDDLStream's own. Attribute `search_options`. |

### Diagnostics

Every call prints these lines. They land in the run log and in `console_debug.log`, as do PDDLStream's own iteration and summary dumps; with the default `--log-level smart` the terminal shows the curated console instead of the raw stream.

| Line | Meaning |
|------|---------|
| `[M8] init:` | With M8 on and no look (the sense domains only; never printed by a command-line run): the `sense_view` and `look_config` fact counts, the objects whose pose is unknown, the number of view boxels and of fragments on the current-configuration fallback, the twin renders and their time, the over-region folds passed out of those offered, and the total time. |
| `[look]` | With a look on: `[look] init:` (the boxel look) or `[look] init (centred):` with the regions, the pose looks, the viewpoint or `look_config` counts, the twin renders and their time, the IK counts and the total time; for the object-centred look, a `no view of <region>` line with the verdicts of the poses tried. |
| `[pick]` | With `--pick-blockers on`: `[pick] init:` (objects, grip directions and how many have no IK, the picks blocked, the `blocks_pick` facts now and for placements, the cells tested and skipped, the time) and, per object with a body near one of its ways, `[pick] <object>:` with the radii the test used and each way's nearest approach. |
| `[lw1]` | With `--lw1`: `[lw1] init (<form>, plan P call C):` with the facts in and out, the places, the sources of the known-not facts, the closure's conclusions and conflicts (and the ledger row `lw1_init`). |
| `[grid cells]`, `[grid boxels]`, `[voxbox]` | With `--grid-scope cells`: the cells of the lattice by kind and each block's cells (once per round), the number of places the planner is told (per `_build_init`), and with `--grid-merge on` the boxels by kind and the cells they hold. |
| `[BF#65]` | From `compute_kin`: a fragment's centre is out of reach and the pick aims at its reachable part, printed once per object, fragment and aim. |
| `[#76-diag]` | Init fact totals by predicate, the goal, `held_obj` and `max_time`, `boxel_fits` per object, the shadows and how many are view-clear, the sense options per object (view-clear and fits and not known), `obj_at_boxel` per object, and the closing `outcome`, `elapsed`, `plan_len`, `cost` line. The shadow and sense-option parts read `is_shadow` and `blocks_view_at`, which a look run does not emit: with a look they list no shadows. |
| `[F11-diag]` | The per-object placement-blocking triples, when there are any (never with `--eye arm` or `--eye fixed`). |
| `[F31-diag]` | The count of withheld placements per object, when there are any (never with `--eye arm` or `--eye fixed`). |
| `[F7-diag]` | A no-plan although action skeletons were found: the skeleton count, the sample time and the last skeleton. |
| `[F7]` | From `compute_kin`: a fact named a boxel the registry does not hold, so the init facts are inconsistent. |

The `elapsed` value times the solver only; the loop's `[timing] planner.plan()` line also covers problem construction, which with M8 includes the twin renders.

### Binding-death disclosure

`solve()` runs through a stdout tee (`_StdoutTee`), because PDDLStream prints its per-round skeleton lines and the final `Summary: {... skeletons: N, sample_time: S ...}` but returns only `(plan, cost, certificate)`, and patching the `pddlstream_lib` checkout (`<repo>/pddlstream_lib`, which `scripts/setup.sh` links, else a sibling `../pddlstream_lib`; `PDDLSTREAM_PATH` overrides) would leave an untracked library divergence. On a no-plan where the summary reports `skeletons > 0`, `plan()` prints `[F7-diag]` and stashes `last_no_plan_binding_death`. The replanning loop then classifies the episode as `exit_reason="no_plan_binding_death"` instead of the generic `planner_failed` (a goal-critical pick giveup takes precedence; with `--pick-blockers on` the `pick_blocked` exit is judged after it), and the disposal path discloses it too. The class is the silent stream-binding no-plan: FastDownward finds action skeletons, but the skeleton queue never gets values from a stream, and `sample_time` stays near zero. The exit means what it says: a skeleton existed and a stream could not deliver values for a geometric reason the log names (`sample_grasp` on a box wider than the pinch limit, a cell outside the reach envelope, a corridor test that fails).

### Planning Output

A successful plan is a sequence of actions. A plan of the boxel look for a find_dice episode, in which the die hides behind one of four cups, has this shape (the action names and the order of their parameters are those of `pddl/domain_pddlstream_look.pddl`; the names of the bodies, cells and regions are illustrative):

```
1. move(q_home, #q1, b_cups_ud, #t5)
2. pick(b_cups_ud, b_cups_ud, #g1, #q1)
3. move(#q1, #q13, free_007, #t14)
4. place(b_cups_ud, free_007, #g1, #q13)
5. move(#q13, look_shadow_of_b_cups_ud_free_012_3fa1c2d0, free_012, #t15)
6. look(dice, shadow_of_b_cups_ud, free_012, look_shadow_of_b_cups_ud_free_012_3fa1c2d0)
7. move(look_shadow_of_b_cups_ud_free_012_3fa1c2d0, #q0, shadow_of_b_cups_ud, #t0)
8. pick(dice, shadow_of_b_cups_ud, #g0, #q0)
9. move(#q0, q_home, home, #t1)
```

PDDLStream prints stream-sampled values as `#q`, `#g` and `#t`; in the plan that `plan()` returns, each is the sampled `RobotConfig`, `Grasp` or `Trajectory`, named `q_kin_<object>_<n>` (`q_stack_<object>_on_<support>_<n>` for a stack), `grasp_<object>_<n>` and `traj_<n>` by the stream counters. The configurations of a look are init facts, not stream outputs, so the plan names them: `look_<goal>_<viewpoint cell>_<digest of the joints>` for the boxel look (`look_grp_...` for a group look), `look_<object>_<k>` for the object-centred look, and the viewpoint of an object-centred or `--eye fixed` look is the pseudo-boxel `view__<configuration name>`. The plan says: move to the cup that blocks the fragment, pick it up, move to a free cell, place it, move to a viewpoint cell, look at the fragment behind the cup (assuming the die is there), move to the die, pick it up, and return home. The last move belongs to the bridge's goal `(and (holding dice) (at_config q_home))`, which reaches `q_home` through the `home` pseudo-boxel; the pipeline's own holding goal ends at the pick.

### Planning in the TAMPURA bridge

The TAMPURA bridge (`tampura_bridge/`) runs the same `main()` and planner inside TAMPURA's world. It passes the domain file for its switches (`tampura_bridge/policy.py`: the LW1 form's file with `--lw1`, else the generated look domain, the pick-blocker file with `--pick-blockers on`, the cells file with `--grid-scope cells`, by default the boxel look's file), plans with the arm camera only (`--eye arm`; the driver offers no other value), declares the home configuration (TAMPURA's own home joints) and the goal `(and (holding t) (at_config q_home))` (`goal_at_home`), re-solves every move made while holding with the held body as cargo, and plans with a 900 s default budget. Of the planning flags its command line offers `--look`, `--lw1`, `--pick-blockers`, `--task-search`, `--grasp-width-outline`, `--grasp-aim-fitted`, `--interior-regions`, `--m7`, `--corridor-test`, `--max-plan-time` and two of the search settings (`--search-effort-weight`, `--search-initial-complexity`; not `--planner`, `--search-sample-ratio` or `--unit-costs`), and the grid flags `--baseline`, `--grid-scope` (`free` or `cells`), `--grid-cell-cm`, `--grid-hidden-rule`, `--grid-merge` and `--grid-xy` (not `--grid-look`). By default the bridge runs the semantic-boxel arm; `--baseline uniform --grid-scope cells` runs the full grid there, and `--grid-merge on` voxbox, with the lattice 8.1 cm high (`task_spec.GRID_TOP_M`). Every `plan()` call and its result are written to the run ledger (`ledger.jsonl`, `plan` rows), which the bridge's gates read; with `--grid-scope cells` the `episode` row names `grid_scope`, and the domain gate then expects the cells file. See [Evaluation Framework](Evaluation_Framework) for the comparison with TAMPURA.

---

## Replanning Architecture

When a plan fails during execution (typically because a look shows the target is not in the expected region, or a pick fails) or finishes without reaching the goal, the execution loop updates the belief and requests a new plan.

The loop is in `main()` of `test_full_pipeline.py`, and each stage is a function that takes the episode state `st` (`EpisodeState`, in `episode_state.py`) first. Each round runs while the goal test `_loop_done(st)` is false. First the round prepares and plans (`plan_or_stop`): suspensions whose time is up are released, with `--lw1` the planner gets this round's `lw1_knowledge`, paroles and observe-strike resets are applied, the round ends the episode if a holding goal has nothing left to search, the free space is re-boxelized if the registry is dirty, with `--grid-scope cells` the cell labels are brought in line with the registry (`uniform_grid.label_cells`) and with `--grid-merge on` the cells are merged into the boxels the planner and its streams read (`voxbox.regions`), and `plan()` is called, followed by a disposal call when no mission plan exists while an object is held. With `--pick-blockers on`, `dead_end_reboxelize` then answers a no-plan in which a goal object's pick is blocked in the last start state by cutting the free space again and planning again (see [Pick blockers](#pick-blockers)). Otherwise a call that returned no plan ends the episode with its exit reason (`no_plan_ends_episode`). A plan is executed (`execute_plan`): a safety gate refuses heuristic configurations, then each action goes through `dispatch_step` to its `do_<action>` function (`do_move`, `do_sense`, `do_observe`, `do_look`, `do_pick`, `do_place` for `place` and `place_hiding`, `do_stack`; with `--lw1`, `look_none` goes to `lw1_steps.do_look_none` and the two deduction steps are logged and closed without any motion). A step that changes the belief or fails ends the plan, and the loop plans again; a step that sets an ending ends the episode. After the loop, `judge_success` checks the goal against the physics, `report_episode` writes the outcome and `close_episode` shuts the simulation down.

```mermaid
flowchart TD
    A["plan() from the current belief"] --> B["Execute the actions in order"]
    B --> C{"Outcome"}
    C -->|"sense: found_target"| B
    C -->|"sense: clear_but_empty, contains_nontarget"| E["Fragment removed, discoveries registered"]
    C -->|"sense: still_blocked"| F["Strike counted, fragment shrunk"]
    C -->|"failed action, belief changed"| H["Poses refreshed, lost objects retired"]
    C -->|"observe: pose confirmed"| I
    C -->|"observe: pose not confirmed"| G["Look configuration removed, strike counted"]
    C -->|"observe: object lost"| H
    C -->|"sense: a body rediscovered three times (M7)"| T["Fragment suspended, offered again after 120 s"]
    C -->|"look: found, pose known"| B
    C -->|"look: not found, blocked, pose incomplete, or a body registered"| LN["Belief updated, view withdrawn or strike counted"]
    C -->|"plan complete"| Z{"Goal reached?"}
    Z -->|"yes"| Y["Done"]
    Z -->|"no"| I["Re-boxelize if registry dirty"]
    E --> I
    F --> I
    G --> I
    H --> I
    T --> I
    LN --> I
    I --> A
```

The `sense` and `observe` branches of the diagram belong to the sense domains, which no command-line run plans with; a run with a look takes the `look` branches. The sense handler alone applies M7's rediscovery rule and its suspension (`handle_sense_action` in `acting/execution.py`); the look handler parks a region after three blocked looks and suspends none (`sensing/look_action.py`, `STRIKE_PARK`), so `--m7` changes no behaviour in a run with a look (it only decides whether `timing_summary.json` has its two M7 keys).

The loop also replans when the world-integrity monitor, a perception-only check after every move, pick, place and stack, finds that the belief changed (a body disturbed, toppled, off its support or lost, or a new body registered) while the hand is empty. While the hand holds an object, the plan continues and the next release observation absorbs the change. See [Execution Pipeline](Execution_Pipeline).

With a look on, a `look` step lets the plan continue only when its image gives the action's unconditional effects: the target found at `?h` with its pose within the commit margin (or, for a pose look, the pose of `?o`). Otherwise the loop replans (reasons `look_not_found`, `look_pose_incomplete`, `look_blocked`, and `look_stale_precondition` when the hand is not empty, the arm is not at `?q` or, for the boxel look, the camera is not inside `?v`), and so it does when the image registers a body the belief did not hold. The strike rules mirror the sense and observe ones: a look that does not give an object's pose counts a strike and three park the object (no more look facts until its box moves by more than 1 mm or it is re-registered); the object-centred look removes the configuration it looked from, and the boxel look withdraws that view for the body (`LookViews.refute`) until the body is re-posed; a look that leaves a region blocked counts a strike for it, and three park the region; the view it was taken from is withdrawn for that region as well (the boxel look: `LookViews.refute`, to the end of the episode; the object-centred look removes the configuration), so the next plan looks from another one. See [Look and Arm Camera](Look_and_Arm_Camera).

### Belief State Propagation

| Information | How It Propagates |
|-------------|-------------------|
| Shadow fragments | `BeliefState` tracks each fragment as unknown, `not_here`, `found` or `unresolved`. A fragment seen empty by a look (or sensed empty) leaves the registry, and so does every other fragment the same render shows empty. A fragment parked as unresolved (three blocked looks; with a sense, three blocked observations or three unlocalizable ones, counted separately) stays in the registry and goes to `plan()` in `known_empty_shadows` with the empty ones, so it gets a Know-If fact and is not offered again; the belief does not record it as empty, and the run outcome reports it as unsearched. Fragments cast by newly registered objects are added to the belief. In the sense domains, with M7 (`--m7 on`, the default) a sense that finds a registered body again keeps the body's old fragments that are still hidden, and the recast is carved against every OBJECT box but the body's own and every existing fragment. When a body found in the sensed fragment has been rediscovered three times (the rediscovery give-up), nothing recasts what it hides, so the fragment is not removed: it stays in the registry, parked as unresolved, as a suspension of `execution.M7_SUSPEND_S` (120 s of wall time). A suspended fragment goes to `plan()` in `known_empty_shadows` with the parked ones. At the head of every round `BeliefState.release_suspended` returns the fragments whose time is up to unknown, and the planner is offered them again; a further rediscovery suspends again. A suspension whose fragment changed meanwhile (a sweep saw it empty, it left the belief) ends without a release. With `--m7 off` the old fragments are dropped unrendered. |
| Moved occluders | `BeliefState.occluders_moved` records each relocation as an annotation. After a place, the consumed free cell leaves the registry, the object's own OBJECT boxel is re-posed to the placed pose, and (when a fixed-camera census exists, which no command-line run takes) the blocker census is rebuilt and handed to the planner, so the object's new position is what the next init encodes. |
| Object poses | Registered boxels are re-posed from fresh renders: after every look (or sense), after failed picks and places, and by the integrity monitor. The plan client (the motion planner's collision world) is posed from the registry before every call, and a body the belief does not hold is parked far below the workspace. With M8, each boxel carries its `pose_radius`, which decides the `obj_pose_known` facts of the next init. |
| Robot configuration | `current_config` is read from PyBullet's actual joint state, not the previous plan's expected outcome. |
| Held object | If the robot is still holding something when a plan finishes or fails, `held_obj` is threaded into the next `plan()`. When no mission plan exists with an object held, the loop plans a disposal (goal `('handempty',)`), which places the object under the same placement facts; if that has no plan either, the episode ends with `no_plan_while_holding`, still holding. The object is never dropped blindly. |
| Ungraspable objects | After three failed picks or three losses in transit, the object is added to `BoxelStreams.ungraspable_objects`, which persists across replans, and `sample_grasp` yields nothing for it. It is paroled after four replans, at most twice. |
| Interior regions | With `--interior-regions on` (the default), an object whose class declares a cavity that holds the target class owns a hiding region (`interior_of_<object>`, an ordinary shadow fragment to the planner: registry, belief, census, init facts and the sense work as for a lateral fragment), unknown until a render of its grid settles it. A detection of the target inside a standing cover's box is noted in the log and changes nothing in the problem the planner is given. See [Look and Arm Camera](Look_and_Arm_Camera). |
| Free-space partition | `reboxelize_free_space()` runs before the next `plan()` whenever the registry is dirty (see [Spatial Reasoning](Spatial_Reasoning)). With `--grid-scope cells` the lattice is fixed and only the cells' labels change (`uniform_grid.label_cells` before every plan call); with `--grid-merge on` the cells are merged again from scratch before every plan call. |

### Convergence

The loop has no per-episode replan cap; counters and wall-clock time bound it. It ends when the goal test (`_loop_done`) passes (a holding goal: the hand holds the object the plan picked under the target's name, and the arm is home when the goal includes `(at_config q_home)`; a stack goal: every clause of the goal holds in the loop's stack relations, each `(on a b)` and the tower's `(on_table base)`), or when one of these fires:

- for a holding goal, no unknown fragment remains and the target is not registered (`all_searched`, or `target_lost` if a goal object's region was observed empty);
- for a holding goal, no unknown fragment remains, the target is not registered, and at least one fragment is suspended at the rediscovery give-up (`rediscovery_giveup`, M7, which only a sense can set, so no run with a look reaches it): the round ends without a planner call, the `FAILED` line names the suspensions and the bodies rediscovered, and the exit is relabelled `target_lost` under the same condition;
- `plan()` returns no plan: `pick_giveup` if a goal-critical object was marked ungraspable, `no_plan_binding_death` if skeletons existed, with `--pick-blockers on` `pick_giveup` again when a goal object's pick is blocked by a body the robot gave up on and `pick_blocked` when a goal object's pick is blocked by other bodies (after `dead_end_reboxelize` has had its tries), otherwise `planner_failed`;
- no plan exists for the held object either (`no_plan_while_holding`);
- three physical failures to stack the same pair (`stack_giveup`);
- a goal-critical object leaves the table (`knocked_off_table`);
- with a declared goal configuration, two consecutive planned moves home miss the at-home test (`home_not_reached`);
- the evaluation runner's per-cell `--timeout` (default 300 s) kills the run (`timeout`).

`plan_or_stop` ends the episode for `all_searched`, `rediscovery_giveup` and `no_plan_while_holding`; `no_plan_ends_episode` sets `pick_giveup`, `no_plan_binding_death`, `pick_blocked` and `planner_failed`; the world-integrity check sets `knocked_off_table`, `do_move` sets `home_not_reached` and `do_stack` sets `stack_giveup`. `report_episode` relabels a failed `all_searched` or `rediscovery_giveup` as `target_lost` when a goal object was lost during the episode, and `judge_success` sets `physics_mismatch` when no other reason was set.

When the goal test passes but the physics check of the final state disagrees, the run is reported as `physics_mismatch`. An exception out of `main()` is a crash, not a failed episode: the process exits with code 70 (0 is a success, 1 a failed episode or a pre-flight rejection), and the evaluation runner files it as `crash_exit70`.

Repeated failures are counted per object or fragment. Three blocked looks (with a sense, three blocked observations or three unlocalizable ones) park a fragment; three failed picks or three losses in transit mark an object ungraspable; three observes or looks that do not confirm the pose park the object. On a crowded table the cell test of the placement-blocking facts can leave no admissible placement cell, and the search then has no plan; `--corridor-test object` drops the cell test (the placement-blocking facts need a camera position, which `--eye arm` and `--eye fixed` do not give). A fragment seen empty is removed and one render can clear several fragments, so the search shrinks. A look or a sense that discovers a non-target object adds the object and its new fragments, so the number of replans is not bounded by the initial number of shadows.

### Debug Export

`export_problem_pddl()` writes the static portion of the PDDL problem for offline analysis: a relative path (the default is `pddl/problem_debug.pddl`) resolves under the repository root (the parent of `planning/`), an absolute path is written where it says. Stream-certified facts (`kin_solution`, `motion`, `valid_grasp`) are absent because they are certified at runtime. `export_initial_problem` (`planning/planner_setup.py`) exports the initial problem once, before the planning loop, as `problem_debug.pddl` in the run directory (the system's temporary directory without a run logger) and archives a copy there as `problem_initial.pddl`. The export is taken before `arm_observe_views` runs, so it carries none of the M8 view facts, and with a look on it is built as without a look (the planner's `look_on` is still `False`): it holds the sense domain's facts (`is_shadow`, `is_object`, `blocks_view_at` of each shadow's casting body when there is no census map, `boxel_fits` for object and shadow pairs) and none of the look facts or pick-blocker facts. With `--grid-scope cells` the cells' facts of [Grid of cells](#grid-of-cells) are in it as in every init.

What a planning episode leaves in its run directory (`logs/run_<stamp>/`, or `ours/run_<stamp>/` under the bridge's save directory):

| File | Planning content |
|------|------------------|
| `run_<stamp>.log` | The planner diagnostics above, the plan listing and the `[timing]` line of every call. |
| `console_debug.log` | The raw stdout and stderr of the process, including PDDLStream's iteration and summary dumps and FastDownward's output (default console). |
| `problem_debug.pddl`, `problem_initial.pddl` | The initial problem's static init facts and goal, exported once before the first plan, and its archived copy. |
| `ledger.jsonl` | One `plan` row per `plan()` call (`mission` or `disposal`, the goal, the action list, `plan_time_s`) and the `domain` row (the domain and stream file names with their SHA-256 and the run's switches: the model tweaks, `look`, `task_search` and `lw1` always, `pick_blockers` and each `pick_fix_*` only when on). Look runs add a `look_reveals` and a `look_result` row per executed look; `--lw1` adds an `lw1_init` row per plan call; the sense handler's M7 adds an `m7_suspension` row at the start and at the end of each suspension. |
| `eye.log`, `eye.jsonl` | World snapshots at the decision and observation points; the snapshot taken after each plan carries its actions and the planner's init. The `eye_<k>_camera.png` images are saved only with `--save-screenshots on` (and not when `BOXEL_EYE_IMAGES=0`). |
| `ff_calls.jsonl`, `ff_first_domain.pddl`, `ff_first_problem.pddl` | With `--task-search ff`, `ff-30s` or `ff+fd`: one line per search call, and the first call's grounded task as FF read it. |
| `timing_summary.json` | `run_config`, `success`, `exit_reason` (one of the reasons under Convergence), `plan_count` (the number of rounds that called `planner.plan()`; a round that ends before planning is not counted, and a round that plans a mission and then a disposal counts once, with both times in one `per_call_planning_time_s` entry), `per_call_planning_time_s`, `total_planning_time_s`, `total_merge_time_s` and `per_call_merge_time_s` (voxbox's merge before each plan call, not part of the planning time; 0 and an empty list without `--grid-merge on`), `n_init_state_facts`, `n_facts_by_predicate`, `boxel_counts_per_replan`, with M8 an `m8` block (executed observes, parked objects, per-plan render and fact counts; with a look on also `n_look_actions` and `look_per_plan`), and with M7 on `m7_suspend_s` and `m7_suspensions` (each suspension's region, bodies, start, planned end, end and how it ended, in seconds from the ledger's opening). |

`python tools/episode_metrics.py RUN [RUN ...]` tabulates planning calls, planning seconds, the M8 build time and the steps by kind from these records.

---

**See Also:**
- [PDDL Domain Reference](PDDL_Domain_Reference): The formal PDDL domain (actions, predicates, derived predicates).
- [Robot Control and Streams](Robot_Control_and_Streams): The stream generators that produce geometric solutions.
- [Execution Pipeline](Execution_Pipeline): How plans are executed and how replanning is triggered.
- [Core Data Structures](Core_Data_Structures): `BoxelRegistry`, `RobotConfig`, `Trajectory`, `Grasp`, `BeliefState`.
- [Design Decisions](Design_Decisions): Why optimistic sensing with replanning was chosen over conditional planning.

---

[Back to Home](Home)
