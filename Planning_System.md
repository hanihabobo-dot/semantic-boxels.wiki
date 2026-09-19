[Back to Home](Home)

# Planning System

## Overview

The planning system bridges the spatial representation (boxels) and the robot's physical actions. It uses PDDLStream -- a framework that integrates classical PDDL planning with lazy geometric stream evaluation -- to produce plans that combine symbolic reasoning (which shadow to sense, which occluder to move, what to stack) with geometric reasoning (where to grasp, how to move the arm). The system is implemented in `pddlstream_planner.py` and relies on `streams.py` for the geometric stream generators documented in [Robot Control and Streams](Robot_Control_and_Streams).

---

## PDDLStreamPlanner

**Module:** `pddlstream_planner.py` -- **Class:** `PDDLStreamPlanner`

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
)
```

| Parameter | Explanation |
|-----------|-------------|
| `registry` | The `BoxelRegistry` world model from [Spatial Reasoning](Spatial_Reasoning). |
| `robot_id` | PyBullet body ID of the Franka Panda. |
| `shadow_occluder_map` | `Dict[shadow_id, List[blocker_id]]` -- every object blocking the camera's line of sight to each shadow (audit #78). |
| `physics_client` | PyBullet client ID used by the streams. |
| `object_body_ids` | Maps object names / boxel IDs to PyBullet body IDs. Threaded to streams for collision exclusion. |
| `support_body_ids` | `frozenset` of support-surface body IDs (table, ground) excluded from motion-plan collision checks. |
| `camera_pos` | Camera position, used to compute placement-blocking `blocks_view_at` facts (audit #5). |
| `tray_name` | If set, the tray entity is emitted into the init state as an `Obj` / `Boxel` / `is_tray` (audit #49). |

The constructor reads `pddl/domain_pddlstream.pddl` and `pddl/stream.pddl`, builds a `BoxelStreams` instance, and exposes `home_config` -- a `RobotConfig` at the Panda's rest pose, used as the initial robot configuration.

---

## Problem Construction

The `create_problem()` method builds a PDDLStream problem tuple `(domain, constant_map, stream_map, init, goal)` from the current world state.

### `_build_init()` -- Building the Init State

The init state encodes everything the planner needs as ground atoms. `_build_init()` is rebuilt from scratch on every `plan()` call, so it always reflects the current registry and belief.

```mermaid
flowchart TD
    A["BoxelRegistry"] --> B["Type facts per boxel"]
    A --> C["KIF facts"]
    A --> D["Object position facts"]
    E["shadow_occluder_map + camera"] --> F["blocks_view_at facts"]
    G["Robot / hand state"] --> H["Config, handempty/holding"]
    I["Stacking state"] --> J["clear, on_table, on facts"]
    K["test_boxel_fits / can_hide"] --> L["boxel_fits facts"]
    B --> M["PDDL Init"]
    C --> M
    D --> M
    F --> M
    H --> M
    J --> M
    L --> M
```

The facts emitted, by category:

| Category | Facts |
|----------|-------|
| **Type predicates** | `(Boxel b)` for every boxel; `(is_shadow b)`, `(is_object b)` + `(Obj b)`, or `(is_free_space b)` by type. |
| **Know-If (KIF)** | `(obj_at_boxel_KIF target shadow)` for every shadow in `known_empty_shadows` ("known not here"); `(obj_at_boxel_KIF target b)` for object/free-space boxels; **no** KIF fact for unsensed shadows ("unknown"). |
| **Object positions** | `(obj_at_boxel o o)` and `(obj_at_boxel_KIF o o)` for every registered object: its own OBJECT boxel, which `update_after_place` re-poses to the placed pose, is its location. Until 2026-09-19 a relocated occluder was located at the free cell it had been placed in (`belief.occluders_moved`), a boxel `update_after_place` had already removed from the registry; FastDownward grounded a pick from it, `compute_kin` found no such boxel and returned silently, and PDDLStream spun its sampling budget on the dead binding, doubling each iteration (the F7 "binding death", 15 -> 45 -> 140 s of search on seed 13 plan 4). The moved record is a belief annotation only now, and `compute_kin` prints `[F7]` if a fact ever names a boxel the registry does not hold. |
| **Visibility geometry** | `(blocks_view_at occluder occluder shadow)` from `shadow_occluder_map`, keyed to the occluder's own boxel like `obj_at_boxel` (the derived `blocks_view` needs the two keys to agree; the 2026-08-20 destination keying was itself repairing a mismatch between them, and both are the object's own boxel since the F7 fix; the map comes from the census over the registry, so a listed blocker blocks from wherever it now stands). Plus placement-blocking `(blocks_view_at obj free_boxel shadow)` facts (audit #5): since 2026-08-21 these use the **shared sense grid** (`perception.sense_ray_slices` endpoints + the 5 % per-slice `SENSE_MARGINAL_BLOCKED_FRACTION`) -- a free boxel blocks a shadow iff on some slice it would intercept more than the marginal fraction of that slice's rays, exactly the census's listing criterion. The previous 5x5 mid-height grid missed low blockers: a ~13 cm block placed at a free boxel passed under the mid-height rays but clipped the dense low slice, so the planner placed occluders into corridors the census then flagged blocked (forcing F7 re-pick no-plans). Since 2026-08-22 (#P1 F11) the cell-AABB pair criterion is complemented by **per-object egregious volume triples**: for cells the pair test does not flag, each object-extent class (mm-quantized; tray excluded as unpickable) is tested as a virtual box with the object's estimated extents centred on the cell, bottom on the cell floor -- the volume the census will actually see after a place. These extra triples use the looser `PLACEMENT_EGREGIOUS_BLOCKED_FRACTION` (0.15, i.e. "would blind more than one full row of a 7x7 coarse slice") rather than the census margin: an earlier honest-margin version (335ddc1, reverted) over-constrained the fact set under the shallow camera and doubled planning time. Placements in the marginal band (5-15 %) stay allowed prospectively; if the census later lists them the ordinary replan handles it. Non-empty triple sets are logged as `[F11-diag]`. |
| **Tray** | `(Obj tray)`, `(Boxel tray)`, `(is_tray tray)` when `tray_name` is set. |
| **Visible targets** | `(obj_at_boxel t b)`, `(obj_at_boxel_KIF t b)`, `(obj_pose_known t)` for already-visible targets. |
| **Placement fitness** | `(boxel_fits o b)` for each `(object, free-space)` pair satisfying `test_boxel_fits()` whose place target (cell centre + the lowest admissible grasp offset, the same target `compute_kin` tests) lies inside the measured reach envelope (`streams.ee_reachable`, #P3(c) 2026-09-19: a sphere of radius 0.815 m centred at world z 0.066 m (1.6 cm above the Panda's base frame), from `tools/_probe_reach_envelope.py`, plus the flat 0.80 m limit; the flat limit alone admitted cells 0.69 m out at approach height that IK failed by 36 mm at every attempt). For `(object, shadow)` pairs the fact is the sense hideability fact: with `--sense-gate off` (default) it is emitted for every pair, with `strict` only where `test_target_can_hide_in_shadow()` passes (F6: candidates every 1 cm, the class lower bound `NOMINAL_HIDDEN_EXTENTS_MIN` 3 cm for "could any sought-class instance hide here"; the old 3 x 3 grid with the 4 cm upper bound rejected the fragment the target sat in on 20 of 78 hidden targets, the dense lower-bound test on 1). |
| **Placement hides (F31)** | `(placement_hides o b)` for each (movable object, free cell) whose virtual box at the cell (footprint centred, bottom on the cell floor, the object's estimated extents) would intercept at least half the camera rays to a 3 x 3 x 3 lattice over another registered object's box (`_compute_placement_hides`; the tray is neither the placed nor the hidden body). `place` requires its absence, `place_hiding` (cost 3) its presence; the per-object count is logged as `[F31-diag]`. |
| **Marginal blockage (F12)** | `(marginally_blocked shadow)` for a blocked fragment whose worst census slice is at most half blocked (`BoxelData.blocked_fraction`, kept by `compute_shadow_blockers`). Diagnostic only; see PAPER_AUDIT F12 / F32. |
| **Robot / hand** | `(Config q)`, `(at_config q)`; `(handempty)` or `(holding o)` when an object is carried across replans (audit #58). |
| **Stacking** | `(clear o)` for objects with nothing on top, `(on_table o)` for non-stacked objects, `(on a b)` for known stack relations. |

The init list is shuffled before returning to avoid ordering bias in the search.

> **Placement fitness is static.** `(boxel_fits ?o ?b)` is **not** a PDDLStream test stream. An earlier test-stream version was abandoned because adaptive search re-evaluated it combinatorially. Facts are precomputed in `_build_init()` from the current registry snapshot -- valid only for one `plan()` call, which is why `_build_init()` is fully rebuilt every replan. See the *BOXEL_FITS / STATIC INIT FACTS* policy in `CODEBASE_AUDIT.txt`.

---

## Stream Map

`_get_stream_map()` connects PDDL stream names to Python generator callables, each wrapped with PDDLStream's `from_gen_fn()` adapter. **Four** streams are registered:

| PDDL Stream | Python Generator | Explanation |
|-------------|-----------------|-------------|
| `sample-grasp` | `BoxelStreams.sample_grasp` | Yields `Grasp` objects for an object. |
| `plan-motion` | `BoxelStreams.plan_motion` | Yields `Trajectory` objects (collision-free paths). |
| `compute-kin` | `BoxelStreams.compute_kin_solution` | Yields `RobotConfig` IK solutions for pick/place at a boxel. |
| `compute-stack-kin` | `BoxelStreams.compute_stack_kin_solution` | Yields `RobotConfig` IK solutions for stacking one object on another. |

There is no stream for `boxel_fits`. PDDLStream calls these generators lazily during search; if a stream yields nothing (IK failure, no collision-free path), the search retries with alternative bindings or reports failure. See [Robot Control and Streams](Robot_Control_and_Streams) for the generator implementations.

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
)
```

| Parameter | Explanation |
|-----------|-------------|
| `target_objects` | Objects the planner may reason about (targets, occluders, tray). |
| `goal` | The goal AST -- e.g. `('holding', t)`, or an `('and', ...)` of `('on', a, b)` clauses for stacking. |
| `current_config` | The robot's actual joint configuration at plan time. |
| `known_empty_shadows` | Shadow IDs confirmed empty by previous sensing. |
| `moved_occluders` | Maps relocated occluder IDs to destination boxel IDs. |
| `max_time` | Per-call PDDLStream time budget. The pipeline passes the `--max-plan-time` value (default `1800` s); the method's own default is `30.0` s. |
| `unit_costs` | When `True`, overrides domain action costs (`stack=2`, others `1`) with uniform cost `1`. |
| `planner` | FastDownward search configuration (a PDDLStream `SEARCH_OPTIONS` name) used for every action-plan search inside the adaptive algorithm; CLI `--planner`. Default `ff-astar2`, PDDLStream's own: eager weighted A* with the FF heuristic doubled (`f = g + 2h`) and preferred operators. The domain's action costs (`total-cost`, stack 2, others 1) are in the search, but the doubled heuristic can outweigh them: the GUI run 22-12-06 opened with a 10-action plan that placed the same object twice while a 7-action plan existed (audit F30, 2026-09-18). `ff-astar1` (`f = g + h`) removes such detours but expanded far more nodes in the searches that end without a plan (seed 13: 12 to 103 s; seed 999: a 900 s cap instead of 4 to 15 s), so it stays opt-in, and the plan is executed exactly as returned: nothing edits a plan between the planner and the executor (a post-planning rewrite that dropped such detours was tried and withdrawn the same day on the user's directive; the loop is plan-act-sense and only that). No configuration is cost-optimal: FF is inadmissible and `success_cost` stays infinite, so the first plan under the bound is returned; `dijkstra` is optimal and blind. |
| `held_obj` | If set, the planner starts from `(holding held_obj)` instead of `(handempty)` (audit #58). |

The planner attribute `sense_gate` (`'off'` or `'strict'`, set by the pipeline from `--sense-gate`, default `off`) decides what the sense hideability fact means; see the `_build_init()` table above and PAPER_AUDIT F6.
| `on_relations`, `stackable_objects`, `visible_target_locations`, `observed_clear_regions` | Stacking and observation state threaded into `_build_init()`. |

The method calls `create_problem()`, optionally exports a debug PDDL file, then invokes PDDLStream's `solve()` with `algorithm='adaptive'` (which iteratively raises the stream-evaluation budget) and `search_sample_ratio=0.25` (`SEARCH_SAMPLE_RATIO`; pddlstream's default is 1). The ratio sets how much sampling time each adaptive iteration gets relative to its search time, and pddlstream busy-waits that whole budget on STANDBY bindings, so a skeleton that can never bind (an ungraspable box in the only corridor, a stack the observation has just rejected) doubled the wall clock every iteration until the plan cap (F7 remedy 3, 2026-09-19: a tray-stack smoke spent a 900 s cap in one such plan). A quarter of the default still gives every binding its one call per iteration and cuts the spin fourfold; the same seed then reached its honest no-plan in 2 s. The solution is converted into a list of action tuples `(action_name, (arg1, arg2, ...))`, or `None` on failure.

**Binding-death disclosure** (#P1 F7, 2026-08-22): `solve()` runs through a stdout tee (`_StdoutTee`) because pddlstream *prints* its per-round skeleton lines and the final `Summary: {... skeletons: N, sample_time: S ...}` but returns only `(plan, cost, certificate)` -- and patching the sibling `../pddlstream_lib` checkout would be an untracked library divergence. On a no-plan where the summary reports `skeletons > 0`, `plan()` prints `[F7-diag]` (skeleton count, `sample_time`, the last skeleton line) and stashes `last_no_plan_binding_death`; the replan loop then classifies the episode as `exit_reason="no_plan_binding_death"` instead of the generic `planner_failed` (a goal-critical pick giveup still takes precedence), and the audit-#58 disposal path discloses it too. This is the "silent re-pick stream-binding no-plan" class -- FastDownward finds action skeletons (typically containing a re-pick of an already-relocated occluder) but the skeleton queue never invokes the re-pick kin streams and idles at `sample_time` near zero. Root cause (2026-09-19, see the Object positions row above): the re-pick was grounded from a location fact that named a boxel the registry no longer held, so the kin stream could never bind, and pddlstream's sampling loop spun its whole budget on the dead binding. Since the fix a `no_plan_binding_death` exit means what it says: a skeleton existed and a stream could not deliver values for a geometric reason the log names (`sample_grasp` on a box wider than the pinch limit, a cell outside the reach sphere, a corridor test that fails), and the F32 crowded-table dead ends in `PAPER_AUDIT.txt` are its remaining honest instances.

### Planning Output

A successful plan is a sequence of actions, for example:

```
1. move(q_home, q_kin_red_object_1, obj_000, traj_1)
2. pick(obj_000, obj_000, grasp_red_object_0, q_kin_red_object_1)
3. move(q_kin_red_object_1, q_kin_free_023_3, free_023, traj_2)
4. place(obj_000, free_023, grasp_red_object_0, q_kin_free_023_3)
5. sense(blue_target, shadow_001)
6. move(q_kin_free_023_3, q_kin_blue_target_0, shadow_001, traj_3)
7. pick(blue_target, shadow_001, grasp_blue_target_0, q_kin_blue_target_0)
```

This says: move to the occluder, pick it up, move to free space, place it, sense the now-visible shadow, move to the target, pick it up.

---

## Replanning Architecture

When a plan fails during execution -- typically because sensing reveals the target is not in the expected shadow -- the execution loop updates belief state and requests a new plan.

```mermaid
flowchart TD
    A["Initial Plan"] --> B["Execute Actions"]
    B --> C{"Sense outcome?"}
    C -->|"found_target"| D["Pick / stack target -- Success"]
    C -->|"clear_but_empty"| E["Mark shadow known-empty"]
    C -->|"still_blocked"| F["Increment blocked counter"]
    E --> G["Re-boxelize if registry dirty"]
    F --> G
    G --> H["Replan with updated belief"]
    H --> B
```

### Belief State Propagation

| Information | How It Propagates |
|-------------|-------------------|
| Known-empty shadows | `BeliefState.get_known_empty_shadows()` grows monotonically; each replan excludes already-sensed shadows via KIF facts. |
| Moved occluders | `BeliefState.occluders_moved` maps relocated objects to their new boxels; each replan places them at their destinations. |
| Robot configuration | `current_config` is read from PyBullet's actual joint state, not the previous plan's expected outcome. |
| Held object | If the robot is still holding something when a plan finishes or fails, `held_obj` is threaded into the next `plan()` (audit #58). |
| Free-space partition | `reboxelize_free_space()` runs before the next `plan()` whenever the registry is dirty (see [Spatial Reasoning](Spatial_Reasoning)). |

### Convergence

For N shadow candidates the system converges in at most N replan cycles (one per empty shadow), because the known-empty set grows monotonically and each replan searches strictly fewer candidates. The execution loop's `max_replans` budget adds margin for blocked-shadow retries -- see [Execution Pipeline](Execution_Pipeline).

### Debug Export

`export_problem_pddl()` writes the static portion of the PDDL problem to `pddl/problem_debug.pddl` for offline analysis. Stream-certified facts (`kin_solution`, `motion`, `valid_grasp`) are absent because they are certified at runtime. The exported file is archived in the run log directory.

---

**See Also:**
- [PDDL Domain Reference](PDDL_Domain_Reference) -- The formal PDDL domain (actions, predicates, derived predicates).
- [Robot Control and Streams](Robot_Control_and_Streams) -- The stream generators that produce geometric solutions.
- [Execution Pipeline](Execution_Pipeline) -- How plans are executed and how replanning is triggered.
- [Core Data Structures](Core_Data_Structures) -- `BoxelRegistry`, `RobotConfig`, `Trajectory`, `Grasp`, `BeliefState`.
- [Design Decisions](Design_Decisions) -- Why optimistic sensing with replanning was chosen over conditional planning.

---

[Back to Home](Home)
