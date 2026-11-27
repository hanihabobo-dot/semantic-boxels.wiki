[Back to Home](Home)

# Planning System

## Overview

The planning system bridges the spatial representation (boxels) and the robot's physical actions. It uses PDDLStream, a framework that integrates classical PDDL planning with lazy geometric stream evaluation, to produce plans that combine symbolic reasoning (which shadow to sense, which occluder to move, which object to observe, what to stack) with geometric reasoning (where to grasp, how to move the arm). The system is implemented in `planning/pddlstream_planner.py` and relies on `planning/streams.py` for the geometric stream generators documented in [Robot Control and Streams](Robot_Control_and_Streams).

Three rules hold throughout:

- **The init state is rebuilt on every call.** Whatever can be computed from the current registry and belief (visibility corridors, placement fitness, the pose commit rule, observation configurations) is computed before the search and handed to FastDownward as static facts. Streams exist only for values that need continuous sampling: grasps, IK solutions and trajectories.
- **Sensing is optimistic.** The `sense` action assumes the target is found, and so does the `look` action of the look modes. When execution shows otherwise, the loop updates the belief and plans again (see [Design Decisions](Design_Decisions)).
- **A plan is executed as returned.** Nothing edits the action sequence between the planner and the executor; the loop is plan, act, sense. The executor re-solves a move's trajectory only when the arm's actual configuration differs from the planned start by more than 0.01 rad (the norm of the joint difference); the TAMPURA bridge also re-solves every move made while holding (see [Planning in the TAMPURA bridge](#planning-in-the-tampura-bridge)).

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
| `shadow_occluder_map` | `Dict[shadow_id, List[blocker_id]]`: every object blocking the camera's line of sight to each shadow. Empty with `--eye arm`, where no census is taken. |
| `physics_client` | PyBullet client ID used by the streams. |
| `object_body_ids` | Maps object names / boxel IDs to PyBullet body IDs. Threaded to streams for collision exclusion. |
| `support_body_ids` | `frozenset` of support-surface body IDs (table, ground) excluded from the collision checks of pick and place motions. |
| `camera_pos` | Camera position, used to compute the placement-blocking `blocks_view_at` and `placement_hides` facts. `None` with `--eye arm`, where no camera stands still: neither fact is built. |
| `tray_name` | If set, the tray entity is emitted into the init state as an `Obj` / `Boxel` / `is_tray`. |
| `domain_file` | Path of the PDDL domain to plan with. `None` reads `pddl/domain_pddlstream.pddl`; `modes_from_args` in `test_full_pipeline.py` chooses the generated look domain when `--look` is on, else the generated M8 domain when M8 is on, and `build_planner` hands it on (see [Pose-Gated Picks and Observation](#pose-gated-picks-and-observation-m8-to-m10) and [Look Mode](#look-mode)). |

The constructor reads the domain text (`domain_file`, else `pddl/domain_pddlstream.pddl`) and `pddl/stream.pddl`, builds a `BoxelStreams` instance, and exposes `home_config`: a `RobotConfig` named `q_home` at the Panda's rest pose, used as the initial robot configuration. A task may give the home configuration other joints through `BoxelStreams.set_home_joints`; the symbol stays `q_home`.

`build_planner` in `planning/planner_setup.py` constructs the planner and sets further attributes: `search_options`, `sense_gate`, `corridor_test` and `search_sample_ratio` from the flags in the table under [Planning Call](#planning-call), the scene's reach envelope and home joints on the streams, and `goal_config` (a declared goal configuration, see the robot and hand row below). `arm_observe_views`, in the same file and run after the initial problem is exported, acts only when M8 is on: it sets `m8_views` (the `ObserveViews` instance that computes the observation configurations) and `sense_over_region`, and with a look mode on also `look_on` (`True`), `look_mode` (`'boxel'` or `'centred'`) and, for the boxel look, `look_views` (a `look_views.LookViews`). `last_look_stats` holds the look facts' statistics of the last call (the look attributes are `False`, `'off'`, `None` and `{}` otherwise).

---

## Problem Construction

The `create_problem()` method builds a PDDLStream problem, `PDDLProblem(domain_pddl, constant_map, stream_pddl, stream_map, init, goal)`, from the current world state. The constant map is empty.

### `_build_init()`: Building the Init State

The init state encodes everything the planner needs as ground atoms. `_build_init()` is rebuilt from scratch on every `plan()` call, so it always reflects the current registry and belief. It is a sequence of builders, each appending its facts to the init list, run in this order:

1. `_facts_registry`: the type, Know-If and object position facts of every boxel, and the pose commit fact of registered objects.
2. `_facts_view_blocking`: the census `blocks_view_at` facts, the placement-blocking `blocks_view_at` facts and `marginally_blocked`.
3. `_facts_placement_hides`: `placement_hides` (built through `_compute_placement_hides`).
4. `_facts_targets_and_tray`: `(Obj t)` per target, the tray facts and the visible targets with their pose commit fact.
5. `_facts_boxel_fits`: `boxel_fits`.
6. `_facts_config_and_home`: `(Config q)`, `(at_config q)` and the home pseudo-boxel facts.
7. `_facts_m8`: the observation configurations and the over-region folds (M8, not in look mode).
8. `_look_facts` (boxel look) or `_look_facts_centred` (object-centred look), after `_look_for` has chosen what a look may hypothesise: the look facts (`--look` only).
9. `_facts_hand`: `handempty` or `holding`.
10. `_facts_stacking`: `clear`, `on_table` and `on`.

`_check_home_pseudo_boxel` then asserts that the facts naming `home` are the expected set (it appends nothing), the look domain's declared-predicate check runs, and the list is shuffled. The order of the appends is part of the behaviour, because the shuffle permutes the list it is given.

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
| **Type predicates** | `(Boxel b)` for every boxel; `(is_shadow b)`, `(is_object b)` + `(Obj b)`, or `(is_free_space b)` by type; `(on_surface b)` for a free-space cell that rests on a support surface; `(Obj t)` for every name in `target_objects`. `is_shadow` and `is_object` are not in look mode. |
| **Know-If (KIF)** | `(obj_at_boxel_KIF target shadow)` for every shadow of the registry that is also in `known_empty_shadows` ("known not here"; a fragment sensed empty leaves the registry, a fragment parked as unresolved stays). `(obj_at_boxel_KIF target b)` for object and free-space boxels: the pipeline passes no `observed_clear_regions`, so all of them count as observed. With the fixed camera they cover the whole table. With `--eye arm` the first image comes from the arm camera at `q_home` and does not show the whole table: the part it does not show is registered as hidden-region boxels (`arm_eye.unseen_boxels`, named `unseen_NNN`, shadow type), which get no Know-If fact for an unfound target until a look settles them. `(obj_at_boxel_KIF o s)` for every registered object `o` and every shadow fragment `s`: an object with a boxel of its own is known not to be in a fragment. **No** KIF fact for a target without a boxel and an unsensed shadow ("unknown"). |
| **Object positions** | `(obj_at_boxel o o)` and `(obj_at_boxel_KIF o o)` for every registered object except the held one: its own OBJECT boxel, which `update_after_place` re-poses to the placed pose, is its location. The held object gets no location fact: `(holding o)` is its state, and its boxel is the stale pick-time box. `BeliefState.occluders_moved` is a belief annotation; no fact is built from it. If a fact ever names a boxel the registry does not hold, `compute_kin` reports it (see Diagnostics) and yields nothing. |
| **Pose commit (M8)** | `(obj_pose_known o)` for every registered, unheld object whose `pose_radius` is within its commit margin, and for each visible target under the same gate. With M8 off only visible targets get the fact, ungated. See [Pose-Gated Picks and Observation](#pose-gated-picks-and-observation-m8-to-m10). |
| **Visibility geometry** (not in look mode) | `(blocks_view_at occluder occluder shadow)` from `shadow_occluder_map`, keyed to the occluder's own boxel exactly like `obj_at_boxel` (the derived `blocks_view` needs the two keys to agree). The map comes from the blocker census over the registry (`compute_shadow_blockers`, one render of the fixed camera), refreshed after every place and whenever the integrity monitor or a new registration changes the registry, so a listed blocker blocks from wherever it stands. Without a map, each shadow is blocked by the object that casts it. |
| **Placement-blocking geometry** (not in look mode) | `(blocks_view_at obj free_boxel shadow)` facts stop the planner from placing an occluder into a corridor the robot has cleared. They use the **shared sense grid** (`perception.sense_ray_slices` endpoints and the 5 % per-slice `SENSE_MARGINAL_BLOCKED_FRACTION`): a free boxel blocks a shadow iff on some slice it would intercept more than the marginal fraction of that slice's rays, exactly the census's listing criterion. For cells the pair test does not flag, **per-object egregious volume triples** add the volume the census will actually see after a place: each object-extent class (mm-quantized; the tray is excluded as unpickable) is tested as a virtual box with the object's estimated extents centred on the cell, bottom on the cell floor. The triples use the looser `PLACEMENT_EGREGIOUS_BLOCKED_FRACTION` (0.15, "would blind more than one full row of a 7 x 7 coarse slice") because testing at the census margin itself counted so much of the table as corridor-blocking under the shallow camera that planning time doubled. Placements in the marginal band (5 to 15 %) stay allowed; if the census later lists them, the ordinary replan handles it. With `--corridor-test object` the cell test is skipped and only the virtual boxes are tested. Non-empty triple sets are logged (see Diagnostics). |
| **Tray** | `(Obj tray)`, `(Boxel tray)`, `(is_tray tray)` when `tray_name` is set (`is_tray` not in look mode). |
| **Visible targets** | `(obj_at_boxel t b)` and `(obj_at_boxel_KIF t b)` for already-visible targets, plus `(obj_pose_known t)` as described in the pose commit row. |
| **Placement fitness** | `(boxel_fits o b)` for each `(object, free-space)` pair satisfying `test_boxel_fits()` whose place target (cell centre plus the lowest admissible grasp offset, the same target `compute_kin` tests) lies inside the reach envelope (`streams.ee_reachable`: a sphere of radius 0.815 m centred at world z 0.066 m, 1.6 cm above the Panda's base frame, and a flat horizontal limit of 0.80 m from the base; the flat limit alone admits cells at approach height that IK cannot reach, and another robot mounting declares its own envelope through `set_reach`). An object without a boxel yet, the hidden target, is sized by the class prior `NOMINAL_HIDDEN_EXTENTS` (a 4 cm cube): the planner knows the class of object it seeks, not the instance's size. For `(object, shadow)` pairs (not in look mode) the fact is the sense hideability fact: with `--sense-gate off` (default) it is emitted for every pair; with `strict` only where `test_target_can_hide_in_shadow()` passes, which tries resting positions every 1 cm inside the fragment and requires all eight corners of the object's box to be hidden from the camera while it rests on the table. A target without a boxel is sized by the class lower bound `NOMINAL_HIDDEN_EXTENTS_MIN` (3 cm) for this question, "could any sought-class instance hide here". |
| **Placement hides** | `(placement_hides o b)` for each (registered object, free cell) whose virtual box at the cell (footprint centred, bottom on the cell floor, the object's estimated extents) would intercept at least half the camera rays to a 3 x 3 x 3 lattice over another registered object's box (`_compute_placement_hides`). The fact needs a camera position (it is not built with `--eye arm`). The tray is neither the placed nor the hidden body; the held object is not a body the camera can lose (its position is stale) but its extents still decide where it may be placed. `place` requires the fact's absence, `place_hiding` (cost 2) its presence. The per-object count is logged (see Diagnostics). |
| **Marginal blockage** (not in look mode) | `(marginally_blocked shadow)` for a blocked fragment whose worst census slice is at most half blocked (the `blocked_fraction` that `compute_shadow_blockers` records on the fragment). Diagnostic only: no action consumes it. |
| **Robot / hand** | `(Config q)`, `(at_config q)`; `(handempty)`, or `(holding o)` when an object is carried across replans. With a declared goal configuration (`goal_config`, set for the TAMPURA bridge's tasks) also `(Config q_home)`, `(Boxel home)` and `(config_for_boxel q_home home)`, so a move can reach home from any configuration; `home` is a pseudo-boxel, not a registry boxel. |
| **Observation configurations (M8)** (not in look mode) | `(sense_view q region)`, `(look_config q o)`, each configuration as `(Config q)` with a view pseudo-boxel `(Boxel view__q)`, `(is_view view__q)`, `(config_for_boxel q view__q)`, and the over-region folds. See the M8 section below. |
| **Look facts (`--look`)** | `(look_for o h)`, and for the boxel look `(Config q)`, `(config_for_boxel q v)`, `(reveals q r)`, `(blocks_look_at x b q r)`; for the object-centred look `(look_config q h)`, `(Config q)`, `(Boxel view__q)` and `(config_for_boxel q view__q)`. See [Look Mode](#look-mode). |
| **Stacking** | `(clear o)` for every object with nothing on top (pick requires it), `(on_table o)` for every object that is neither stacked nor held, `(on a b)` for known stack relations when `stackable_objects` is supplied (stack goals only). |

The init list is shuffled before returning to avoid ordering bias in the search.

> **Placement fitness is static.** `(boxel_fits ?o ?b)` is **not** a PDDLStream test stream: adaptive search re-evaluates a test stream across skeletons and refinements, and that dominated runtime. Facts are precomputed in `_build_init()` from the current registry snapshot, valid only for one `plan()` call, which is why `_build_init()` is fully rebuilt every replan. See the *BOXEL_FITS / STATIC INIT FACTS* policy in `archive/CODEBASE_AUDIT_FINAL.txt`.

---

## Pose-Gated Picks and Observation (M8 to M10)

Three model tweaks make the planner reason about how well an object's pose is known, not only where the object is. Each sits behind a switch that `main()` sets once per run (`pose_belief.SWITCHES`). All the command-line switches below default to `on`; `off` runs the pipeline without the effect described.

| Switch | Flag | Effect |
|--------|------|--------|
| M8 | `--m8` | `pick` requires `(obj_pose_known ?o)`; `sense` takes a sensing configuration; a wrist-camera `observe` action establishes the fact. Loads the generated domain `pddl/domain_pddlstream_m8.pddl`. |
| M9 | `--m9` | For an object with a valid fit, the grasp yaws and the commit margin follow the fitted top-face rectangle (yaw and fused extents), each pinch span being the wider of the fitted rectangle and the registry box along the pads; other objects keep the registry-box candidates. |
| M10 | `--m10` | A failed pick marks every body its pads touched as pose unknown, and a touched target is not retried inside the action, so the next plan has to observe before it picks. |
| Aperture rule | `--pick-aperture-from-pose` | Execution side: the pads open to the pinch half-width plus `pose_radius` plus 8 mm, capped at the finger limit. |
| Over-region fold | `--sense-over-region` | With M8 on, sense from the target's pick configuration over the region when the arm there keeps out of the camera's view (below). |

The pick's grip squeeze (`--grip-squeeze-mm`, default 0.5) is an execution setting and does not enter planning.

### Pose belief and the commit rule

Each OBJECT boxel carries `pose_radius`, the uncertainty of its centre in the table plane in metres (`inf` means unknown), plus a fitted `yaw`, fused `body_extents` and `rect_center` for M9. A complete detection (at least 6 pixels, the box's 3 x 3 x 3 lattice in view, no lattice point hidden by the robot or by another registered body) sets the radius to one pixel of detection noise along the grasp axes, plus the camera's calibrated yaw noise times the larger half-extent, plus a completion term; a partial detection leaves it, except at an object's first registration, where a finite, larger radius is set. A placement that the post-place render does not show sets it to a declared tolerance (3.6 mm), the commanded pose. An inferred or disturbed pose, a drop, a failed pick that touched the body (M10) and a grip lost after the lift set it to `inf`.

The planner commits to a pick only when `pose_radius` is within the commit margin: the smallest pose error a top-down pinch tolerates, over the grasp families the sampler would offer for the believed extents. Per family the margin is the smaller of `gripper_half_open - pinch_half - 2 mm` and half the perpendicular half-extent. The margin comes from the belief (the registry box, or the fitted rectangle under M9), never from the simulator, and an object whose every family is wider than the pinch limit has no margin and is never known.

`_facts_registry` emits `(obj_pose_known o)` for every registered, unheld object that passes the rule (`_facts_targets_and_tray` applies the same gate to visible targets). Actions then move the fact: `pick` requires it; `observe` establishes it; `sense`, `place`, `place_hiding` and `stack` assert it optimistically (a found target, a commanded pose). At execution the pick checks the rule against the belief again; if the radius has left the margin, the plan is dropped and the next call observes first.

### Observation configurations

`observe_views.ObserveViews` computes the observation configurations at every `_build_init`, in the plan client (the DIRECT-mode twin of the world, posed from the belief), and the results enter the problem as static facts, like `boxel_fits`: FastDownward sees the finished set at once, so no stream binding can stand by (see the solve parameters). With `--look` on the sense and observation facts below are not built; [Look Mode](#look-mode) replaces them. Each candidate is judged by the executor's own render test: the twin's arm is posed with `resetJointState` and one `getCameraImage` is taken in the plan client.

- **Sense configurations.** For each unsensed shadow fragment, in a fixed order: the current configuration, `q_home`, then three retracted top-down configurations on a 30 cm arc around the robot base. A candidate passes when the robot hides at most the 5 % marginal fraction of every sense slice of the fragment in the twin's render of the fixed camera. The current configuration and `q_home` (when it differs) are tested for every fragment, the retracted ones only for fragments those did not serve. Each pass is a fact `(sense_view q region)`. A fragment with no passing candidate falls back to the current configuration, so its sense can still be planned. `sense` takes the configuration as its third parameter, with `(at_config ?q)` and `(sense_view ?q ?region)` as preconditions; the executor reads only the first two parameters.
- **Look configurations.** For each registered, unheld, graspable object whose pose is not known: the wrist camera straight down over the believed centre, 20 cm and 30 cm above the box top, at wrist yaws 0 and 90 degrees. A candidate passes when the hand has a collision-free IK solution, the whole believed box lies inside the wrist image with an 8 pixel margin, and no lattice point is hidden by another body or by the robot's own fingers. Each pass is a fact `(look_config q object)`. An `observe` costs a `move` to the look configuration and the action itself (cost 1).
- **View pseudo-boxels.** Each configuration is declared `(Config q)` and gets a pseudo-boxel `view__<configuration name>` so that a `move` can reach it, like `home`. View boxels are not registry boxels; `_facts_m8` raises if a registry boxel carries the `view__` prefix, and `compute_kin_solution` yields nothing for them.
- **Over-region folds** (`--sense-over-region`). For each target and each fragment it may be sensed in (the `boxel_fits` pairs), the planner takes the first grasp `sample_grasp` yields and the first configuration `compute_kin_solution` yields over that fragment. If the twin's render shows the arm there hiding at most the marginal fraction of the fragment's slices, the facts `(Grasp g)`, `(valid_grasp t g)`, `(Config q)`, `(kin_solution t r g q)`, `(config_for_boxel q r)` and `(sense_view q r)` are asserted, and a plan can move there, sense and pick without moving again. A fragment the arm would block from there gets nothing, and the plan senses from a view configuration instead. These are static facts, not a test stream, because a stream lets the search try every IK branch over a blocked fragment at the cost of a search round each.

The `observe` action is executed by one wrist render at the look configuration. It re-poses every registered object the render shows completely, registers nothing new and touches no shadow or free boxel. Every observe ends the plan, whether it confirms the observed object (`observe_ok`: seen completely, `pose_radius` within the margin) or not (`observe_incomplete`), and the next call plans from the re-posed belief. An observe that does not confirm the object removes that look configuration and counts a strike. After three strikes, or when every look configuration of an object has been removed, the object is parked: it gets no more look facts, so no observe is planned for it. A re-registration of the object, or a re-pose by more than 1 mm, clears its strikes, its removed look configurations and its parking. A wrist render that does not show the object at all, with its believed region rendering empty, sends the object down the lost path as after a sense, without a strike.

### The generated domain

With M8 off, the planner reads `pddl/domain_pddlstream.pddl` unchanged. With M8 on it reads `pddl/domain_pddlstream_m8.pddl`, which `m8_domain.generate()` derives from the live domain by applying a fixed list of edits, each at an anchor that must occur once; `tools/gen_bridge_domain.py` writes the file (`--check` reports whether it is current), and `modes_from_args` refuses a run whose generated file is missing or stale (`m8_domain.domain_file`), and `check_domain_matches_switches` refuses one whose live or generated domain does not match the M8 switch or the `--look` mode. The delta:

- predicates `(is_view ?b)`, `(sense_view ?q ?region)` and `(look_config ?q ?o)`;
- `sense` gains `?q` as its last parameter, with `(at_config ?q)` and `(sense_view ?q ?region)` as preconditions;
- `pick` requires `(obj_pose_known ?o)`; `place`, `place_hiding` and `stack` add it as an effect;
- the action `observe(?o ?q)` with preconditions `(Obj ?o)`, `(Config ?q)`, `(handempty)`, `(at_config ?q)`, `(look_config ?q ?o)` and `(obj_at_boxel ?o ?o)`, effect `(obj_pose_known ?o)`, cost 1.

The stream file `pddl/stream.pddl` has no delta. The ledger's `domain` row records the domain and stream file names with their SHA-256 and the switches of the run. The full action definitions are in [PDDL Domain Reference](PDDL_Domain_Reference).

---

## Look Mode

`--look boxel` (or `on`) and `--look centred` replace the `sense` and `observe` actions by one wrist-camera `look` action (default `--look off`). A look needs M8 on: `modes_from_args` raises otherwise. The domain it plans with is `pddl/domain_pddlstream_look.pddl` or `pddl/domain_pddlstream_look_centred.pddl`, generated by `look_domain.generate` and described in [PDDL Domain Reference](PDDL_Domain_Reference#the-look-domains). The arm camera as the robot's eye, how viewpoints are chosen and how the executor handles a look are on [Look and Arm Camera](Look_and_Arm_Camera); this section covers what `_build_init()` emits.

**What the look domains do not use.** The look domains declare only the predicates an action, a derived predicate or a stream uses, so with `_build_init()` in look mode: `is_shadow`, `is_object` and `is_tray` are not emitted; the census facts (`blocks_view_at` from `shadow_occluder_map`) and the placement-blocking `blocks_view_at` facts are not built; `marginally_blocked` is not emitted; `boxel_fits` is emitted for free-space pairs only; and the sense facts of M8 (the `sense_view` set and the over-region folds) are not computed. The boxel look computes no `look_config` and no view pseudo-boxels either; the object-centred look computes its own, below. The look facts name what hides a view per configuration instead. After building the init, `_build_init()` raises a `ValueError` for any emitted predicate the look domain does not declare.

**`look_for` (both looks).** `_look_for()` returns what a look may hypothesise: `(look_for target fragment)` for each hidden target (a target with no OBJECT boxel) and each shadow fragment that is not already known empty (no Know-If fact) and that passes the sense gate (`--sense-gate`: every pair with `off`, `test_target_can_hide_in_shadow` with `strict`); and `(look_for b b)` for each registered, unheld OBJECT boxel `b` that is not ungraspable, not parked by observation strikes, whose pose is not known and that has a commit margin. The second kind is a pose look.

**Boxel look** (`_look_facts()`, needing `planner.look_views`). `look_views.LookViews.facts` takes the regions of `look_for`, the bodies of the pose looks, the current configuration, the extent classes of the registered OBJECT boxels (mm-quantised, the tray excluded) and the free-space cells on a support surface within the arm's reach limit of the base, and certifies viewpoints in the plan twin: a free-space boxel `v` the camera stands in, a configuration `q` for it, and one render at `q`. The facts are `(Config q)`, `(config_for_boxel q v)`, `(reveals q r)` for every region or object the render shows (up to the sense tolerance) and `(blocks_look_at x b q r)` for a registered body `x` that hides part of that view, at its own boxel and at each cell `b` where placing it would hide the view. The look is a plan step like any other: the planner moves the arm to `q`, and a body that blocks the view may be relocated first.

**Object-centred look** (`_look_facts_centred()`, needing `planner.m8_views`). The camera is aimed at the centre of what the look is about. A pose look uses the observation rule of M8's `observe` (straight down over the box). A region look tries standoffs of 0.20, 0.30, 0.40 and 0.50 m and horizontal offsets of 0, 0.15, 0.25 and 0.35 m from the centre (`CENTRED_REGION_STANDOFFS`, `CENTRED_REGION_OFFSETS` in `sensing/observe_views.py`) and keeps the first four passing configurations (`CENTRED_REGION_MAX_CONFIGS`). The plan twin certifies for each that all of `?h` is in view and unblocked. The facts are `(look_config q h)`, `(Config q)` and a view pseudo-boxel `view__<name of q>` with `(Boxel ...)` and `(config_for_boxel q view__q)`; `is_view` is not emitted. Nothing asks the boxel model about any other region, any other body or free space. A hypothesis with no passing configuration gets no look, and the log says why.

Both looks print a `[look] init:` line (see Diagnostics), and `planner.last_look_stats` holds its numbers. When the run uses `--eye arm`, `build_planner` gives the planner no camera position and `shadow_occluder_map` is empty, so the facts that rest on a fixed camera (`placement_hides`, the placement-blocking facts, the census) do not exist.

---

## Stream Map

`_get_stream_map()` connects PDDL stream names to Python generator callables, each wrapped with PDDLStream's `from_gen_fn()` adapter. **Four** streams are registered:

| PDDL Stream | Python Generator | Explanation |
|-------------|-----------------|-------------|
| `sample-grasp` | `BoxelStreams.sample_grasp` | Yields `Grasp` objects: top-down grasps over the object's estimated box, one per feasible wrist yaw and approach offset (10 cm and 6 cm above the box centre; an offset that does not clear a registered box's half-height by 1 cm is skipped). A pinch wider than 7.6 cm is not offered. With M9 on and a valid fitted yaw, the yaws follow the fitted rectangle and each span is the wider of the fitted rectangle and the registry box along the pads. With the `grasp_wrist_home` slip fix on (a default, see **Slip fixes** in the Execution Pipeline page), each candidate yaw is replaced by the member of the pair {yaw, yaw + 180 degrees} whose predicted wrist joint is nearer home: the same pinch with the pads swapped, so the spans, the count and the order are unchanged. Yields nothing for an object marked ungraspable after repeated pick failures. |
| `plan-motion` | `BoxelStreams.plan_motion` | Yields `Trajectory` objects (collision-free paths from RRT-Connect with shortcut smoothing). |
| `compute-kin` | `BoxelStreams.compute_kin_solution` | Yields `RobotConfig` IK solutions for pick/place at a boxel. Certifies an approach configuration only when the contact pose below it also has an IK solution, and yields nothing outside the reach envelope or for the `home` and view pseudo-boxels. For a shadow fragment whose centre is out of reach but part of which is within it, the pick aims at the reachable part (`region_reach_aim`, the centroid of the reachable points of a 9 x 9 lattice over the fragment's footprint); place destinations and known objects are never re-aimed. |
| `compute-stack-kin` | `BoxelStreams.compute_stack_kin_solution` | Yields `RobotConfig` IK solutions for stacking one object on another. |

There is no stream for `boxel_fits`, none for the observation configurations and none for the look facts. PDDLStream calls these generators lazily during search; if a stream yields nothing (IK failure, no collision-free path), the search retries with alternative bindings or reports failure. See [Robot Control and Streams](Robot_Control_and_Streams) for the generator implementations.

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
| `known_empty_shadows` | Fragments the planner must not offer again: those confirmed empty by sensing and those parked as unresolved. |
| `moved_occluders` | Accepted for the belief annotation `BeliefState.occluders_moved`; no init fact is built from it. |
| `max_time` | Per-call PDDLStream time budget. The pipeline passes the `--max-plan-time` value (default `1800` s); the method's own default is `30.0` s. |
| `verbose` | Prints the call's header and PDDLStream's solution listing, and is passed on to PDDLStream's `solve()`, where it makes the solver print the result of each stream application; the pipeline sets it for `--log-level verbose`. |
| `observed_clear_regions`, `visible_target_locations`, `on_relations`, `stackable_objects` | Observation and stacking state threaded into `_build_init()`. `observed_clear_regions=None` treats every object and free-space boxel as observed; `visible_target_locations` maps each target seen in the first observation to its boxel; `(on ...)` facts are emitted only when `stackable_objects` is supplied. |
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
| `--sense-gate` | `off` | What the sense hideability fact means: `off` emits it for every (object, fragment) pair, `strict` only where a target-class box can rest fully occluded. Planner attribute `sense_gate`. |
| `--corridor-test` | `cell+object` | How placement-blocking facts are tested: the cell's AABB at the census margin plus per-object virtual boxes, or `object` for the virtual boxes alone (the volume the census will see after the place; a coarse merged cell does not block a corridor that a placement at its centre would leave clear). Attribute `corridor_test`. |
| `--search-sample-ratio` | unset (the planner's `0.25`) | Sampling-to-search budget ratio of the adaptive solve. Attribute `search_sample_ratio`. |
| `--m8`, `--m9`, `--m10`, `--pick-aperture-from-pose` | `on` | The model tweaks above. |
| `--sense-over-region` | `on` | Offer the over-region folds; needs M8; not offered in look mode. Attribute `sense_over_region`. |
| `--look` | `off` | `boxel` (or `on`) or `centred`: plan with the look domain, which replaces `sense` and `observe` by `look`. Needs M8. Attributes `look_on`, `look_mode`, `look_views`. See [Look Mode](#look-mode). |
| `--eye` | `fixed` | `arm`: every image comes from the arm camera, the first one at the start configuration, which is `q_home`; needs a look mode. The planner gets no camera position and no census. `--eye-start-joints` (default empty) gives the start configuration. See [Look and Arm Camera](Look_and_Arm_Camera). |
| `--interior-regions` | `off` | `on`: an object whose class declares a cavity that holds the target class owns a hiding region under it, an ordinary shadow fragment to the planner (see Belief State Propagation). |
| `--m7` | `on` | Rediscovery of a registered body by a sense: `on` keeps the still-hidden fragments and suspends a region at the give-up (see Belief State Propagation); `off` drops them unrendered. Sets `execution.M7`. |
| `--search-effort-weight` | `1` | The solve's `effort_weight`: a number, or `off`. Attribute `search_options`. |
| `--search-initial-complexity` | `3` | The solve's `initial_complexity`; `0` is PDDLStream's own. Attribute `search_options`. |

### Diagnostics

Every call prints these lines. They land in the run log and in `console_debug.log`, as do PDDLStream's own iteration and summary dumps; with the default `--log-level smart` the terminal shows the curated console instead of the raw stream.

| Line | Meaning |
|------|---------|
| `[M8] init:` | With M8 on: the `sense_view` and `look_config` fact counts, the objects whose pose is unknown, the number of view boxels and of fragments on the current-configuration fallback, the twin renders and their time, the over-region folds passed out of those offered, and the total time. |
| `[look]` | With a look on: `[look] init:` (the boxel look) or `[look] init (centred):` with the regions, the pose looks, the viewpoint or `look_config` counts, the twin renders and their time, the IK counts and the total time; for the object-centred look, a `no view of <region>` line with the verdicts of the poses tried. |
| `[BF#65]` | From `compute_kin`: a fragment's centre is out of reach and the pick aims at its reachable part, printed once per object, fragment and aim. |
| `[#76-diag]` | Init fact totals by predicate, the goal, `held_obj` and `max_time`, `boxel_fits` per object, the shadows and how many are view-clear, the sense options per object (view-clear and fits and not known), `obj_at_boxel` per object, and the closing `outcome`, `elapsed`, `plan_len`, `cost` line. |
| `[F11-diag]` | The per-object placement-blocking triples, when there are any. |
| `[F31-diag]` | The count of withheld placements per object, when there are any. |
| `[F7-diag]` | A no-plan although action skeletons were found: the skeleton count, the sample time and the last skeleton. |
| `[F7]` | From `compute_kin`: a fact named a boxel the registry does not hold, so the init facts are inconsistent. |

The `elapsed` value times the solver only; the loop's `[timing] planner.plan()` line also covers problem construction, which with M8 includes the twin renders.

### Binding-death disclosure

`solve()` runs through a stdout tee (`_StdoutTee`), because PDDLStream prints its per-round skeleton lines and the final `Summary: {... skeletons: N, sample_time: S ...}` but returns only `(plan, cost, certificate)`, and patching the sibling `../pddlstream_lib` checkout would leave an untracked library divergence. On a no-plan where the summary reports `skeletons > 0`, `plan()` prints `[F7-diag]` and stashes `last_no_plan_binding_death`. The replanning loop then classifies the episode as `exit_reason="no_plan_binding_death"` instead of the generic `planner_failed` (a goal-critical pick giveup takes precedence), and the disposal path discloses it too. The class is the silent stream-binding no-plan: FastDownward finds action skeletons, but the skeleton queue never gets values from a stream, and `sample_time` stays near zero. The exit means what it says: a skeleton existed and a stream could not deliver values for a geometric reason the log names (`sample_grasp` on a box wider than the pinch limit, a cell outside the reach envelope, a corridor test that fails).

### Planning Output

A successful plan is a sequence of actions. This one is the first plan PDDLStream printed for a find_dice episode with M8 on, in which the die hides behind one of four cups and the plan optimistically senses the fragment behind cup `b_cups_ud`:

```
1. move(q_home, #q1, b_cups_ud, #t5)
2. pick(b_cups_ud, b_cups_ud, #g1, #q1)
3. move(#q1, #q13, free_007, #t14)
4. place(b_cups_ud, free_007, #g1, #q13)
5. move(#q13, q_home, view__q_home, #t15)
6. sense(dice, shadow_of_b_cups_ud, q_home)
7. move(q_home, #q0, shadow_of_b_cups_ud, #t0)
8. pick(dice, shadow_of_b_cups_ud, #g0, #q0)
9. move(#q0, q_home, view__q_home, #t1)
```

PDDLStream prints stream-sampled values as `#q`, `#g` and `#t`; in the plan that `plan()` returns, each is the sampled `RobotConfig`, `Grasp` or `Trajectory`, named `q_kin_<object>_<n>` (`q_stack_<object>_on_<support>_<n>` for a stack), `grasp_<object>_<n>` and `traj_<n>` by the stream counters. The plan says: move to the cup that blocks the fragment, pick it up, move to a free cell, place it, return home (a view configuration that keeps the arm out of the camera's view), sense the fragment behind the cup (assuming the die is there), move to the die, pick it up, and return home. The last move belongs to the bridge's goal `(and (holding dice) (at_config q_home))`; the pipeline's own holding goal ends at the pick.

### Planning in the TAMPURA bridge

The TAMPURA bridge (`tampura_bridge/`) runs the same `main()` and planner inside TAMPURA's world. It passes the domain file for its M8 switch (the generated one by default), declares the home configuration and the goal `(and (holding t) (at_config q_home))` (`goal_at_home`), re-solves every move made while holding with the held body as cargo, and plans with a 900 s default budget. Every `plan()` call and its result are written to the run ledger (`ledger.jsonl`, `plan` rows), which the bridge's gates read. See [Evaluation Framework](Evaluation_Framework) for the comparison with TAMPURA.

---

## Replanning Architecture

When a plan fails during execution (typically because sensing reveals the target is not in the expected shadow, or a pick fails) or finishes without reaching the goal, the execution loop updates the belief and requests a new plan.

The loop is in `main()` of `test_full_pipeline.py`, and each stage is a function that takes the episode state `st` (`EpisodeState`, in `episode_state.py`) first. Each round runs while the goal test `_loop_done(st)` is false. First the round prepares and plans (`plan_or_stop`): suspensions whose time is up are released, paroles and observe-strike resets are applied, the round ends the episode if a holding goal has nothing left to search, the free space is re-boxelized if the registry is dirty, and `plan()` is called, followed by a disposal call when no mission plan exists while an object is held. A round with no plan under the interior-region restriction releases the restriction and starts again. Otherwise a call that returned no plan ends the episode with its exit reason (`no_plan_ends_episode`). A plan is executed (`execute_plan`): a safety gate refuses heuristic configurations, then each action goes through `dispatch_step` to its `do_<action>` function (`do_move`, `do_sense`, `do_observe`, `do_look`, `do_pick`, `do_place` for `place` and `place_hiding`, `do_stack`). A step that changes the belief or fails ends the plan, and the loop plans again; a step that sets an ending ends the episode. After the loop, `judge_success` checks the goal against the physics, `report_episode` writes the outcome and `close_episode` shuts the simulation down.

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

The loop also replans when the world-integrity monitor, a perception-only check after every move, pick, place and stack, finds that the belief changed (a body disturbed, toppled, off its support or lost, or a new body registered) while the hand is empty. While the hand holds an object, the plan continues and the next release observation absorbs the change. See [Execution Pipeline](Execution_Pipeline).

With a look on, a `look` step lets the plan continue only when its image gives the action's unconditional effects: the target found at `?h` with its pose within the commit margin (or, for a pose look, the pose of `?o`). Otherwise the loop replans (reasons `look_not_found`, `look_pose_incomplete`, `look_blocked`, and `look_stale_precondition` when the hand is not empty, the arm is not at `?q` or, for the boxel look, the camera is not inside `?v`), and so it does when the image registers a body the belief did not hold. The strike rules mirror the sense and observe ones: a look that does not give an object's pose counts a strike and three park the object (no more look facts until its box moves by more than 1 mm or it is re-registered); the object-centred look removes the configuration it looked from, and the boxel look withdraws that view for the body (`LookViews.refute`) until the body is re-posed; a look that leaves a region blocked counts a strike for it, and three park the region. See [Look and Arm Camera](Look_and_Arm_Camera).

### Belief State Propagation

| Information | How It Propagates |
|-------------|-------------------|
| Shadow fragments | `BeliefState` tracks each fragment as unknown, `not_here`, `found` or `unresolved`. A fragment sensed empty leaves the registry, and so does every other fragment the same render shows empty. A fragment parked as unresolved (three blocked observations, or three unlocalizable ones, counted separately) stays in the registry and goes to `plan()` in `known_empty_shadows` with the empty ones, so it gets a Know-If fact and is not offered again; the belief does not record it as empty, and the run outcome reports it as unsearched. Fragments cast by newly registered objects are added to the belief. With M7 (`--m7 on`, the default) a sense that finds a registered body again keeps the body's old fragments that are still hidden, and the recast is carved against every OBJECT box but the body's own and every existing fragment. When a body found in the sensed fragment has been rediscovered three times (the rediscovery give-up), nothing recasts what it hides, so the fragment is not removed: it stays in the registry, parked as unresolved, as a suspension of `execution.M7_SUSPEND_S` (120 s of wall time). A suspended fragment goes to `plan()` in `known_empty_shadows` with the parked ones. At the head of every round `BeliefState.release_suspended` returns the fragments whose time is up to unknown, and the planner is offered them again; a further rediscovery suspends again. A suspension whose fragment changed meanwhile (a sweep saw it empty, it left the belief) ends without a release. With `--m7 off` the old fragments are dropped unrendered. |
| Moved occluders | `BeliefState.occluders_moved` records each relocation as an annotation. After a place, the consumed free cell leaves the registry, the object's own OBJECT boxel is re-posed to the placed pose, and the blocker census is rebuilt and handed to the planner, so the object's new position is what the next init encodes. |
| Object poses | Registered boxels are re-posed from fresh renders: after every sense, after failed picks and places, and by the integrity monitor. The plan client (the motion planner's collision world) is posed from the registry before every call, and a body the belief does not hold is parked far below the workspace. With M8, each boxel carries its `pose_radius`, which decides the `obj_pose_known` facts of the next init. |
| Robot configuration | `current_config` is read from PyBullet's actual joint state, not the previous plan's expected outcome. |
| Held object | If the robot is still holding something when a plan finishes or fails, `held_obj` is threaded into the next `plan()`. When no mission plan exists with an object held, the loop plans a disposal (goal `('handempty',)`), which places the object under the same placement facts; if that has no plan either, the episode ends with `no_plan_while_holding`, still holding. The object is never dropped blindly. |
| Ungraspable objects | After three failed picks or three losses in transit, the object is added to `BoxelStreams.ungraspable_objects`, which persists across replans, and `sample_grasp` yields nothing for it. It is paroled after four replans, at most twice. |
| Interior regions | With `--interior-regions on`, an object whose class declares a cavity that holds the target class owns a hiding region (`interior_of_<object>`, an ordinary shadow fragment to the planner: registry, belief, census, init facts and the sense work as for a lateral fragment), unknown until a render of its grid settles it. While the target is recorded as seen under a cover (a detection inside a standing cover's box), `interior_regions.withheld` adds every unknown region but that cover's to `known_empty_shadows`, so the plan is: move the cover, look, pick. A round with no plan under that restriction releases the record (`interior_regions.release`) and plans again without it, instead of ending the episode. See [Look and Arm Camera](Look_and_Arm_Camera). |
| Free-space partition | `reboxelize_free_space()` runs before the next `plan()` whenever the registry is dirty (see [Spatial Reasoning](Spatial_Reasoning)). |

### Convergence

The loop has no per-episode replan cap; counters and wall-clock time bound it. It ends when the goal test (`_loop_done`) passes (a holding goal: the target body is held, and the arm is home when the goal includes `(at_config q_home)`; a stack goal: every `(on a b)` clause holds), or when one of these fires:

- for a holding goal, no unknown fragment remains and the target is not registered (`all_searched`, or `target_lost` if a goal object's region was observed empty);
- for a holding goal, no unknown fragment remains, the target is not registered, and at least one fragment is suspended at the rediscovery give-up (`rediscovery_giveup`, M7): the round ends without a planner call, the `FAILED` line names the suspensions and the bodies rediscovered, and the exit is relabelled `target_lost` under the same condition;
- `plan()` returns no plan: `pick_giveup` if a goal-critical object was marked ungraspable, `no_plan_binding_death` if skeletons existed, otherwise `planner_failed`;
- no plan exists for the held object either (`no_plan_while_holding`);
- three physical failures to stack the same pair (`stack_giveup`);
- a goal-critical object leaves the table (`knocked_off_table`);
- with a declared goal configuration, two consecutive planned moves home miss the at-home test (`home_not_reached`);
- the evaluation runner's per-cell `--timeout` (default 300 s) kills the run (`timeout`).

`plan_or_stop` ends the episode for `all_searched`, `rediscovery_giveup` and `no_plan_while_holding`; `no_plan_ends_episode` sets `pick_giveup`, `no_plan_binding_death` and `planner_failed`; the world-integrity check sets `knocked_off_table`, `do_move` sets `home_not_reached` and `do_stack` sets `stack_giveup`. `report_episode` relabels a failed `all_searched` or `rediscovery_giveup` as `target_lost` when a goal object was lost during the episode, and `judge_success` sets `physics_mismatch` when no other reason was set.

When the goal test passes but the physics check of the final state disagrees, the run is reported as `physics_mismatch`. An exception out of `main()` is a crash, not a failed episode: the process exits with code 70 (0 is a success, 1 a failed episode or a pre-flight rejection), and the evaluation runner files it as `crash_exit70`.

Repeated failures are counted per object or fragment. Three blocked observations, or three unlocalizable ones, park a fragment; three failed picks or three losses in transit mark an object ungraspable; three observes or looks that do not confirm the pose park the object. On a crowded table the cell test of the placement-blocking facts can leave no admissible placement cell, and the search then has no plan; `--corridor-test object` drops the cell test. A fragment sensed empty is removed and one render can clear several fragments, so the search shrinks. A sense that discovers a non-target object adds the object and its new fragments, so the number of replans is not bounded by the initial number of shadows.

### Debug Export

`export_problem_pddl()` writes the static portion of the PDDL problem for offline analysis: a relative path (the default is `pddl/problem_debug.pddl`) resolves under the module's directory, an absolute path is written where it says. Stream-certified facts (`kin_solution`, `motion`, `valid_grasp`) are absent because they are certified at runtime. `export_initial_problem` (`planning/planner_setup.py`) exports the initial problem once, before the planning loop, as `problem_debug.pddl` in the run directory (the system's temporary directory without a run logger) and archives a copy there as `problem_initial.pddl`. The export is taken before `arm_observe_views` runs, so with M8 on it carries none of the M8 view facts, and with a look on it is built as without a look (the planner's `look_on` is still `False`): it holds the census and sense facts and none of the look facts.

What a planning episode leaves in its run directory (`logs/run_<stamp>/`, or `ours/run_<stamp>/` under the bridge's save directory):

| File | Planning content |
|------|------------------|
| `run_<stamp>.log` | The planner diagnostics above, the plan listing and the `[timing]` line of every call. |
| `console_debug.log` | The raw stdout and stderr of the process, including PDDLStream's iteration and summary dumps and FastDownward's output (default console). |
| `problem_debug.pddl`, `problem_initial.pddl` | The initial problem's static init facts and goal, exported once before the first plan, and its archived copy. |
| `ledger.jsonl` | One `plan` row per `plan()` call (`mission` or `disposal`, the goal, the action list, `plan_time_s`) and the `domain` row (its `switches` carry `look` when a look is on). Look runs add a `look_reveals` and a `look_result` row per executed look; M7 adds an `m7_suspension` row at the start and at the end of each suspension. |
| `eye.log`, `eye.jsonl` | World snapshots at the decision and observation points; the snapshot taken after each plan carries its actions and the planner's init. The `eye_<k>_camera.png` images are saved only with `--save-screenshots on` (and not when `BOXEL_EYE_IMAGES=0`). |
| `timing_summary.json` | `plan_count` (the number of rounds that called `planner.plan()`; a round that ends before planning is not counted, and a round that plans a mission and then a disposal counts once, with both times in one `per_call_planning_time_s` entry), `per_call_planning_time_s`, `total_planning_time_s`, `n_init_state_facts`, `n_facts_by_predicate`, `boxel_counts_per_replan`, with M8 an `m8` block (executed observes, parked objects, per-plan render and fact counts; with a look on also `n_look_actions` and `look_per_plan`), and with M7 on `m7_suspend_s` and `m7_suspensions` (each suspension's region, bodies, start, planned end, end and how it ended, in seconds from the ledger's opening). |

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
