[Back to Home](Home)

# Execution Pipeline

## Overview

This page documents the end-to-end pipeline. The main entry point `test_full_pipeline.py` orchestrates six phases -- environment setup, perception, registry creation, scenario construction, the planning/replanning loop, and reporting -- while `execution.py` provides the physical action primitives (pick, place, stack, sense) and `run_logger.py` provides the CLI parser, logging, and run reporting.

---

## Pipeline Phases

`main()` proceeds through six phases.

### Phase 1: Environment Setup

1. Instantiate `BoxelTestEnv(gui=..., scene_config=...)` with the selected scene preset (see [Scene Environment](Scene_Environment)).
2. Compute `auto_cell` = largest object AABB extent + 0.01 m, and resolve the effective free-space cell size for the chosen baseline (see [Spatial Reasoning](Spatial_Reasoning)).
3. Run **50 physics settling steps**, then `env.update_object_positions()`.

### Phase 2: Boxel Calculation

1. `env.get_camera_observation()` renders RGB + depth + segmentation (TinyRenderer, GUI and headless alike), estimates per-object AABBs (`perception.detect_objects_from_render`, #P1 step 2), and produces object + shadow boxels from the estimates.
2. `env.generate_free_space()` produces free-space boxels (octree or uniform grid).
3. For the semantic baseline, `merge_free_space_cells()` merges adjacent free cells; the uniform baseline skips this.
4. `env.annotate_free_space_surface()` tags table-contacting free boxels.

### Phase 3: Registry Creation

A `BoxelRegistry` is built from all boxels (objects, shadows, merged free space), saved to `boxel_data.json`, and archived as a run artefact. In GUI mode the `BoxelVisualizer` draws the registry.

### Phase 4: Hidden-Object Scenario

The goal is constructed based on `--goal` (see **Goal Modes** below). `oracle_detect_objects()` identifies hidden targets; `compute_shadow_blockers()` builds the `shadow_occluder_map`. The classification names the fragment the shared sense grid can actually hit (`perception.grid_would_hit`, F5), so the "ORACLE: Actually hidden in ..." line always points at a fragment whose sense can really find the target.

### Pre-flight (before `main()`; no seed retry, no winnability gate)

Before the real (possibly GUI) run starts, a headless DIRECT probe constructs the exact scene and vets it. Two things only, as of 2026-08-23:

1. **Scene constructibility** -- placement exhaustion ("Could not place ..."), the audit-#70 reach-disk asserts.
2. **The find-and-tray-stack role split** (>= 1 visible and >= 1 hidden target) -- this is *goal formation*, not winnability: the goal builder needs one of each to construct the tower goal at all.

**Seed retry was removed entirely (user directive).** There is no re-roll of any kind -- no `--seed-retry` flag, no auto-seed re-roll. A rejection prints `[pre-flight] seed N rejected: ...` and aborts loudly before any GUI opens; the seed on the command line is always the seed that ran. Eval sweeps therefore need pre-vetted seed corpora (or must count such cells as scene failures). `--allow-unwinnable` downgrades the role-split rejection to a warning and runs anyway (inspection only, never in evals).

**The F5 sensable guarantee was also removed (user directive, same day).** It used to reject any scene whose oracle-hidden target sat outside every sense-hittable shadow fragment, on the premise that fragment containment is the only route to discovery. That premise is false -- clearing the occluders and *looking* is another, and the render already supports it -- and the guardrail's real effect was to suppress a genuine defect: the pipeline never re-detects newly visible objects, so a target in plain view stays unknown (**F20**, top-priority open finding). Scenes of that kind now run and fail honestly with "searched everything, not found"; they are the F20 test set. `perception.grid_would_hit()` survives as a diagnostic (it picks which fragment the Phase-4 oracle line names).

### Phase 5: Planning Loop

The outer loop manages replanning:

```python
belief = BeliefState(shadows, target_name)
planner = PDDLStreamPlanner(...)
current_config = planner.home_config

while not loop_done():
    if registry.dirty:
        reboxelize_free_space(...)
    env.sync_to_plan_client(held_body_id=held_body_id)
    plan = planner.plan(...)
    dispatch_actions(plan)        # may break early on sensing / failure
```

Each iteration: re-boxelizes a dirty registry, mirrors the scene into the plan client, calls `planner.plan()`, and dispatches the plan action-by-action. If `planner.plan()` returns `None` while the robot is holding something, the loop plans a minimal **disposal** instead (goal `(handempty)` -- a reasoned `place` that respects the placement-blocking facts; 2026-08-21, replacing the retired audit-#58 blind release-in-place, whose unreasoned drop spot could land inside shadow corridors and re-block them). If even the disposal is unplannable, the episode ends honestly with `no_plan_while_holding` -- the held object is never blind-dropped.

**Termination** (audit #107 removed the per-episode replan cap): the loop ends when the goal is met, a give-up fires (3 failed drop retries -> `drop_failed`; per-shadow 3-strike `still_blocked` -> `all_searched` once every shadow is observed-empty or given up; per-object 3-strike pick failures withdrawing objects from the grasp stream -> `pick_giveup` when no plan remains, #P1 F2), the planner returns no plan (`planner_failed`), or the eval runner kills the cell at its wall-clock `--timeout`. Time-bounded, not replan-count-bounded.

### Phase 6: Results and Cleanup

The goal is verified by physics (not just symbolic belief -- see **Goal Verification**), `report_run_outcome()` prints the summary and writes `timing_summary.json`, and the environment is closed.

---

## Goal Modes

The `--goal` flag selects one of three goal modes.

| Goal | Description | Goal AST |
|------|-------------|----------|
| `holding` | Find one hidden target and pick it up. | `('holding', target)` |
| `stack` | Build a randomized tower of `--stack-height` cubes from a `stack` scene. | `('and', ('on', t1, t2), ..., ('on_table', tN))` |
| `find-and-tray-stack` | Sense for a hidden target, then build a 2-cube tower on a tray: a visible cube on the tray, the hidden cube on the visible cube. | `('and', ('on', visible, tray), ('on', hidden, visible))` |

`find-and-tray-stack` auto-enables the tray entity in the scene (audit #49). The `stack` and `find-and-tray-stack` goals exercise the `stack` PDDL action and the `compute-stack-kin` stream.

---

## Action Handlers

Each action in a plan is dispatched to a handler. The dispatcher iterates actions one at a time and breaks early when sensing yields new information or an action fails.

### move

Replays `trajectory.waypoints[1:]` with `move_robot_smooth(steps=30)` — a *minimum* step count since #P1 F14, not a fixed schedule: the executor stretches any waypoint pair that would drive a joint past its datasheet velocity (see [Robot Control and Streams](Robot_Control_and_Streams)). If the robot's actual `current_config` has diverged from the trajectory's start waypoint by more than 0.01 rad, the move is re-planned at runtime via `plan_motion()` (audit #60). After the trajectory, `current_config` is read back from the actual joint state.

### sense

Dispatched to `handle_sense_action()` in `execution.py`. See **Sensing** below.

### pick

`execute_pick()` runs a choreographed sequence: move to an approach pose, **re-aim at the object's live pose** (2026-08-21 -- the dispatcher's position can be stale; the descent targets `getBasePositionAndOrientation` read at pick entry), set a **pre-grasp aperture** sized to the object (max horizontal half-extent + 8 mm instead of full-open 0.04 m), then lower in **two stages**: a horizontal align at the approach altitude to directly above the live object, followed by a **strictly vertical descent** (the old single diagonal lower edge-clipped blocks and knocked them). It lowers to a contact height (the cube's top minus a 5 mm grasp margin) and closes the gripper toward a target 3 mm **inside** the object surface at a 60 N per-finger budget (raised from 40 N after field transit slips) so the finger motors keep pressing at the 40 N budget, and verify the grip (#P1, 2026-08-20 -- the former `p.createConstraint(JOINT_FIXED)` weld is removed; pad friction alone carries the object): both finger pads must be in contact with the object **and** each finger's aperture must sit within ~6 mm of the object's half-width (F1 -- fingertips standing on the object top satisfy the link-identity check alone). A close-time verification failure triggers a **one-shot grasp resample** (2026-08-21): the arm retreats to the approach altitude and re-runs the whole pick once against the fresh live pose, since the failed attempt may itself have nudged the block. After the post-action lift, pad contact is **re-verified** (F1): a phantom hold, close-then-eject, or slip-on-lift separates here and aborts to a replan. On any verification failure the gripper reopens and the handler returns `None`. The dispatcher keeps a per-object **3-strike counter** over failed picks (F2): the third strike marks the object ungraspable at the stream layer (see [Robot Control and Streams](Robot_Control_and_Streams)) so replans stop regenerating the identical doomed attempt; a later successful pick clears the counter.

### place

`execute_place()` first asserts the held object is actually between both finger pads (F1 entry assert -- a transport slip or residual phantom hold raises `EmptyHandError`, which gets its **own** dispatcher path: open gripper, clear held state, refresh object boxels, replan; the audit-#79 `fingers_open` classifier would misfile it as an IK failure). Transit losses have their own per-object 3-strike counter feeding the same giveup as pick failures (review fix -- pick success resets the pick counter, so without this a pick-slip-replan cycle was unbounded); a delivered place or stack clears it. It then moves to an approach pose, lowers to the release height, opens the gripper through the finger motors (no teleport, no constraint -- #P1), runs the drop-verification gate, and applies a post-action lift. The audit-#85 15 mm pre-release lift was removed with the weld: the friction grasp holds the cube flat between both pads (pick tilt <= ~1.6 deg observed), so the tilted-corner wedge that motivated it is gone. On success it calls `registry.update_after_place()`, recomputes shadow blockers, and records the relocation in the belief state.

### stack

`execute_stack()` is like `place` (including the F1 `EmptyHandError` entry assert) but the contact height is the support object's live AABB top plus the held object's half-height, and the XY target is the support's center. If the contact IK fails from the plan-config seed (which can be stale in a multi-step stack), it retries once from `REST_POSES` before aborting (F4); the retry is accepted only if it stays within 0.9 rad of the arm's current pose on every joint (review fix -- a different IK branch would mean an unplanned, collision-unchecked sweep with the cube in hand). On success the `on` relation is recorded only after `_verify_cube_on()` confirms it physically (audit #40).

### Post-Action Lift and Drop Verification

- **`_apply_post_action_lift()`** raises the end-effector ~0.10 m after pick, place, and stack. It is a workaround for motion-planning fragility and is invisible to the planner (audit #36).
- **`_release_and_verify_drop()`** is a 5-signal gate (audit #80 + #P1 F2, up to 3 attempts) confirming a release succeeded: (i) both fingers physically reached max open (>= 0.038 m -- the #P1 analog of the old constraint-gone probe), (ii) the cube's bottom is within 2 cm of the expected support height, (iii) lateral drift is under 1 mm across 20 settle steps, (iv) there are zero contacts between the released object and any robot link, and (v) the cube's tilt is <= 20 deg (F2 -- a topple-on-release used to pass "verify ok"; genuine landings measure <= ~2 deg). Gate (ii) only applies when the caller predicts a support height (tray stacks pass `None` -- the cube settles inside the cavity); gate (v) is opt-in via `enforce_tilt`, set by planned place and stack (including tray stacks) but not by the emergency-drop path, which tolerates sideways landings.

---

## Sensing

### `sense_shadow_from_render()`

Since #P1 step (3) (2026-08-22) sensing classifies against **one rendered observation** of the fixed camera (TinyRenderer depth + instance segmentation -- identical pixels in GUI and headless mode) instead of privileged `rayTestBatch` body-id casts. The classification grid is still the **shared sense ray grid** (`perception.sense_ray_slices()`, F5 2026-08-21) -- typically ~150-1000 endpoints depending on fragment size -- but each endpoint is now tested by `perception.first_surface_interceptors()`: project the endpoint to its pixel, compare view-axis depths; a rendered surface strictly in front (>3 mm, `SENSE_RENDER_DEPTH_TOL`) means the camera cannot see that endpoint, and the seg mask names the interceptor (the accepted sim-grade identity map standing in for a recognition model). Endpoints outside the image frame are never claimed observed (counted blocked; zero occurrences on the table scenes). Ray-vs-render agreement measured 96.8 % per endpoint over the 20 A/B eval seeds with **zero fragment-level outcome differences and zero found-chain differences** (`tools/_probe_render_sense.py`); the residual disagreements are boundary grazes in both directions. One render per sense action serves the main classification, the sibling batch-sense, the discovery estimates, and the closing AABB refresh -- a single observation instant.

| Z Slice | Height | Density |
|---------|--------|---------|
| Dense low | `shadow_z_min + min(0.02, height/2)` m | Adaptive, <= 12 mm endpoint spacing (capped at 64/axis, cap logged) |
| Mid | `shadow_z_min + 0.33 * height` | 7x7 |
| High | `shadow_z_min + 0.67 * height` | 7x7 |

Slice heights are clamped inside the fragment's Z range and near-duplicate slices are merged (thin elevated sliver fragments get one real slice instead of three vacuous ones above their top). The dense low slice is the F5 fix: rays terminate at their endpoints, so the old lowest slice at `+0.04` m flew **above** the tops of the post-resize 3-4 cm targets -- no ray could ever hit a table-resting target, every hidden target's fragment was eventually "observed empty", and every holding episode was structurally unwinnable. An endpoint 2 cm above the base lies *inside* any >= 3 cm cube whose footprint contains it, and 12 mm spacing guarantees such an endpoint exists for any cube centred inside the fragment. `perception.grid_would_hit()` answers the same question in pure geometry from the identical endpoint list, so spawn-time findability claims and the physical sense cannot disagree.

The outcome is one of four:

| Outcome | Condition | Effect |
|---------|-----------|--------|
| `found_target` | The target's rendered surface intercepts some grid endpoint (seg-mask id) | Mark the shadow `'found'`; register the target's OBJECT boxel from the same render's estimate (audit #76; a target below `DETECTION_MIN_PIXELS` stays unregistered this round, logged, and the next observation localizes it); proceed to retrieve the target. |
| `still_blocked` | More than 5% of **some slice's** rays hit an occluder or the robot, none hit the target (F5: fractions are per-slice -- the dense low slice must not dilute a genuinely blocked upper region below the tolerance; the reported fraction is the worst slice's) | **Partial-reveal shrink** (2026-08-21): the fragment is shrunk to the blocked rays' padded bounding box **in all three axes** -- each blocked endpoint is padded by half *its own slice's* X/Y spacing and by the actual Z gap to the neighbouring slice or fragment boundary, so unsampled volume is never claimed observed and the mixed-density grid pads honestly. The clear rays observed the rest of the region empty, so the belief, planner grounding, and GUI wireframe track only what is actually still hidden. Then increment a blocked counter; replan. After 3 strikes the shadow is **parked `'unresolved'`**, not marked empty (#P1 F15(c), 2026-08-22 -- this branch always said "shadow is NOT observed empty" while nonetheless writing `not_here`; parking withholds it from the planner exactly as before, but the belief no longer asserts an absence nobody observed, and the run outcome discloses it). Since #P1 F2 re-keyed `blocks_view_at` to the occluder's *current* boxel, the planner no longer walks into doomed senses after a relocation. The pick giveup that can make a blocker permanent is itself non-absorbing (parole after 4 replans, max 2). |
| `contains_nontarget` | A non-target body is detected in the shadow | Register the discovered body as a new occluder/shadow **from the same render's AABB estimate** (step 3 -- no `p.getAABB`; a body below the detection minimum stays unregistered this round; when NO discovery clears the whole-frame `DETECTION_MIN_PIXELS` gate, **#P1 F15(b) localizes from what is there** -- the same unprojection is re-run at `min_pixels=1` restricted to the intercepting bodies and the estimate is grown to the `NOMINAL_HIDDEN_EXTENTS` class box centred on that cloud, since the endpoints they intercepted prove they have pixels and those pixels carry depth. Only a genuinely zero-pixel body still burns an audit-#21-style strike, and after 3 such strikes the fragment is **parked `'unresolved'`, never marked empty** -- the observation is evidence of occupancy, and marking `not_here` is what retired the fragment the target was sitting in during run 17-14-10. The unlocalizable strikes use their own counter key so they no longer share a budget with `still_blocked`); mark this shadow empty; replan. **Rediscovery strike counter** (#P1 F9, 2026-08-22): discovering an object that already has a registry OBJECT boxel (a spawn occluder or an earlier discovery) counts a strike; after 3 strikes for the same object its shadows are no longer re-created -- the OBJECT boxel still refreshes for census/collision, only the occlusion model goes un-rebuilt (loud ERROR, belief disclosed as possibly incomplete). Absorbing, mirroring the audit-#21 sense giveup; it closes the bound asymmetry with the blocked-view / pick / transit-loss counters. First discoveries never count. |
| `clear_but_empty` | The shadow is clear but contains nothing | Mark the shadow `'not_here'`; replan. **Full-registry sweep** (#P1 F16, 2026-08-22, generalising the 2026-08-21 sibling batch-sense): `sweep_all_fragments()` classifies **every** registry shadow fragment against this one render, not just the caster's siblings, and it now runs on the `still_blocked` and F15-unresolved paths too -- a sense that could not settle its own fragment still rendered the whole table, and that observation used to be discarded. Removal criterion is unchanged (delete only on `clear_but_empty`, i.e. every grid endpoint of that fragment was seen), `still_blocked` fragments get the same partial-reveal shrink, `contains_nontarget` fragments are left for a planned sense that can do the discovery bookkeeping, and a `found_target` on another fragment is reported loudly but not acted on (promoting it would mean running the audit-#76 registration chain from inside a sweep). |

### `handle_sense_action()`

Dispatches on the outcome: updates `BeliefState`, removes emptied shadows from the registry, registers any newly discovered objects, refreshes object AABBs, and triggers re-boxelization. It returns an `ActionResult` whose `continue_` flag tells the dispatcher whether to keep executing the current plan or break to replan.

**The sense observes the whole workspace (#P1 F20, 2026-09-18).** Every outcome branch ends with `register_new_detections()`: any body the sense render detected that has **no registry boxel** becomes an OBJECT boxel at the render estimate -- the belief update the thesis's sensor model prescribes for a sense ("target found, region known-empty, or a new occluder revealed"), applied to the full observation instead of only the named fragment. Before this, objects entered the registry only at the initial observation or when a sense hit them *inside* the sensed fragment, so a target that became plainly visible after its occluders were relocated stayed unknown: run 13-25-19 on seed 999 carried the target in five consecutive sense detection dicts (54 px half behind green, later 267 px in the open) and discarded every one, ending "searched everything, not found". Now a re-detected **search target** is directly pickable (the planner's generic OBJECT-boxel facts satisfy `pick`; `belief.target_found_in` stays unset until the pick sets it, and the replan loop's all-searched exit consults the registry before declaring the target lost); a re-detected **non-target** joins `occluders`, casts its fragments against the current solids **and** the existing fragments (the audit-#68 carve, as the initial observation does), and every new fragment is added to the belief as `unknown` (`BeliefState.add_shadow`; the discovery branch now does the same -- its fragments used to be invisible to `get_unknown_shadows()`). `refresh_object_aabbs()` prints any detection that still has no boxel, so a dropped detection can never again go unnoticed. Seed 999 holding: 3 plans, success -- the plan-2 sense registered the target at 54 px and plan 3 was move + pick.

Review follow-up (same day): after a registration the blocker census (`compute_shadow_blockers`) is re-run over every fragment, since a newly visible body may stand between the camera and an existing fragment and would otherwise be classified as *content* by the next sense; a re-detected body's first in-fragment discovery does not count as an F9 rediscovery; bodies seen below the table surface are logged and not registered; the discovery branch's rediscovery cleanup also removes superseded fragments from the belief (`BeliefState.remove_shadow`); and `_build_init` emits `obj_at_boxel_KIF(o, F)` for every registered OBJECT boxel `o` and every fragment `F`, so an object with a known pose is known to be in no fragment and `sense(t, F)` is no longer groundable for a localized target -- the belief collapses on localization instead of merely being outrun by the cheaper direct pick.

### `compute_shadow_blockers()`

Classifies the **same shared sense grid** as the sense (F5; it used to be a single 5x5 mid-height slice that could not see short bodies in front of a fragment's low region) against **one rendered observation** (#P1 step 3 -- `perception.first_surface_interceptors` on TinyRenderer depth + segmentation, exactly like `sense_shadow_from_render`; the census and the sense now share the observation channel as well as the grid geometry) to determine the objects in the camera-to-shadow corridor. Blocker selection is **tolerance-aligned** with the sense classifier: an object is listed only if removing it is needed to bring every slice's blocked fraction under the shared 5% marginal tolerance (`perception.SENSE_MARGINAL_BLOCKED_FRACTION`) -- exactly the condition under which the sense would return `still_blocked` because of it. Any-hit listing would pin a shadow blocked over single grazing rays the sense itself tolerates (`blocks_view_at` is keyed to the blocker's current boxel), forcing pointless relocate-again plans. An empty blocker list is therefore a legitimate state: the shadow is effectively view-clear and directly sensable. The parent-relationship fallback (creating occluder added when rays hit nothing) is now gated on face-adjacency -- it exists for shared-face grazes and must not re-pin a relocated creator. The resulting `shadow_occluder_map` feeds `blocks_view_at` facts to the planner.

---

## World Eye (textual snapshots)

`world_eye.py` (2026-09-18) writes `eye.log` (human-readable blocks) and `eye.jsonl` (one JSON record per snapshot) into the run directory, GUI and headless alike. A snapshot is taken at every decision and observation point of the sense-plan-act loop -- the initial observation, every replan (with the planner's init facts and the chosen plan), before every executed action, every sense observation (with the camera view and detections), and the final state -- and records, for every object, the true simulator pose, the believed registry boxel and their distance, the visible pixel count, every shadow fragment with its belief status and blockers, the free-cell list, the belief, and a downsampled ASCII rendering of the segmentation mask (objects by letter, `#` robot, `.` table). Ground truth is read for logging only; nothing feeds the planner. One compact `[eye #k]` line per snapshot also goes to the run log. Query a run with `tools/eye.py <run> --list | --index k | --plan n | --step s | --wall t | --tag text | --diff a b | --audit`. Every rendered snapshot also records, per object, which body the camera sees at the object's centre instead of the object (`hidden_by`, the sense's own first-surface test on one point). `--audit` derives the judgements a reader would otherwise script: plans that put one object down twice, placements that cut another body's visible pixels or put the placed body in front of it, who hides whom per observation, and per object whether it was ever a blocker of an unknown fragment, ever in a plan, ever moved (a body that never blocked anything gave the planner no reason to relocate it). The F17 telemetry stream remains the per-step physics record; the eye is the per-decision state record. `tools/prune_runs.py` implements the retention policy (keep two runs per week older than two weeks; runs named in PAPER_AUDIT.txt are protected; dry-run unless `--apply`).

---

## Goal Verification

A run is only reported as a success when the physics confirms it -- symbolic belief alone is not trusted (audit S-18, #40):

| Goal | Verifier | Check |
|------|----------|-------|
| `holding` | `_verify_holding()` | The dispatcher's held body is the target AND both finger pads press it with >= 0.5 N summed normal force (#P1: a live friction pinch, no constraint). |
| `stack` / `find-and-tray-stack` | `_verify_goal_physics()` | Walks the goal AST: `_verify_cube_on()` (cube bottom matches support top within 5 mm and is within its XY footprint) and `_verify_on_table()`. |

---

## CLI Reference

The argument parser lives in `run_logger.py` (`parse_pipeline_args`).

| Flag | Choices / Type | Default | Description |
|------|----------------|---------|-------------|
| `--no-gui` | flag | off | Run headless. |
| `--no-boxel-viz` | flag | off | Keep the GUI but skip drawing boxel overlays. |
| `--show-free` | flag | off | Include free-space boxels in the overlay. |
| `--log-level` | `smart`/`normal`/`quiet`/`verbose` | `smart` | Console verbosity (the log file always captures DEBUG). |
| `--scene` | `default`/`mixed`/`scalability`/`stack`/`random-pairs` | `default` | Scene preset. |
| `--goal` | `holding`/`stack`/`find-and-tray-stack` | `holding` | Goal mode. |
| `--n-occluders` | int | `3` | Occluder count (scalability / random-pairs). |
| `--n-targets` | int | `4` | Target count (scalability). |
| `--n-hidden` | int | `0` | Targets guaranteed hidden at spawn (audit #29). |
| `--n-extra-distractors` | int | `0` | Extra visible distractors in random-pairs. |
| `--n-objects` | int | `3` | Cube count for the stack scene. |
| `--stack-height` | int | `2` | Tower height for `--goal stack`. |
| `--seed` | int | `0` | Random seed for procedural scenes. |
| `--allow-unwinnable` | flag | off | Inspection mode: downgrade the find-and-tray-stack role-split rejection to a warning and run anyway (never in evals). `--seed-retry` and the F5 winnability gate were removed 2026-08-23. |
| `--baseline` | `semantic`/`uniform` | `semantic` | Free-space discretization. |
| `--uniform-cell-size` | float | `0.05` | Uniform-grid cell edge length (with `--baseline uniform`). |
| `--min-boxel-size` | float | `None` | Minimum semantic octree leaf size (audit #77); unset uses the auto-cell floor. |
| `--unit-costs` | flag | off | Override domain action costs with uniform cost 1. |
| `--max-plan-time` | float | `1800.0` | Per-call PDDLStream time budget in seconds. |

Some flags auto-promote the scene (e.g. `--n-hidden > 0` with `--goal holding` promotes `default` to `scalability`; `--goal stack` promotes to the `stack` scene).

---

## Concrete Scenario Walkthrough

A typical `--goal holding` run on the default scene (3 occluders, 4 targets):

### Perception

The rendered observation detects the visible objects (`perception.detect_objects_from_render`); one target is hidden behind an occluder and shows zero segmentation pixels. `generate_boxels()` produces object and shadow boxels from the AABB estimates; free-space generation and merging yield the free-space cells; the `BoxelRegistry` is assembled.

### Scenario

The hidden target is selected as the search objective. `compute_shadow_blockers()` finds that `shadow_001` is blocked by `red_object`.

### Plan #1

The planner produces: move to `red_object`, pick it up, move to a free-space boxel, place it there, sense the now-clear `shadow_001`, move to the target, pick it up.

### Execution

The move/pick/place actions relocate the occluder. The `sense` action moves the arm clear, fires the shared sense ray grid, and -- if a ray hits the target -- returns `found_target`. The remaining move/pick actions retrieve the target. `_verify_holding()` confirms success.

### Alternative: Target Not in the First Shadow

If sensing returns `clear_but_empty`, the belief state marks `shadow_001` known-empty, the registry is re-boxelized, and Plan #2 is generated -- it moves a different occluder and senses a different shadow. Each replan searches strictly fewer shadows, converging in at most N cycles.

---

## Logging and Reporting

`run_logger.py` provides:

- **`RunLogger`** -- tees stdout to both the console and a timestamped log file (`logs/run_<timestamp>/run_<timestamp>.log`), with a DEBUG-level file handler and a console handler at the selected verbosity. For `--log-level smart`, the console stream is wrapped in `SmartConsoleFilter` (`smart_filter.py`), which collapses PyBullet/PDDLStream boilerplate into a readable narrative while passing through anything unrecognized.
- **`report_run_outcome()`** -- classifies the run (success, `planner_failed`, `no_plan_binding_death` (#P1 F7: action skeletons existed but stream binding never delivered values -- see [Planning System](Planning_System)), `pick_giveup` (#P1 F2), `no_plan_while_holding` (2026-08-21), `drop_failed`, `physics_mismatch`, `all_searched`, `timeout`, ...), prints planning-time statistics, and writes **`timing_summary.json`** -- the metrics artefact consumed by the [Evaluation Framework](Evaluation_Framework). It records the run config, success flag, plan count, sense-action count, per-call planning times, boxel counts and volumes per replan, and init-state fact counts.

Each run directory contains the full log, `boxel_data.json`, the exported PDDL problem, and `timing_summary.json`.

---

**See Also:**
- [Planning System](Planning_System) -- How plans are constructed and how replanning works.
- [Robot Control and Streams](Robot_Control_and_Streams) -- The IK, motion planning, and actuation functions called during execution.
- [Scene Environment](Scene_Environment) -- The PyBullet environment that execution operates within.
- [PDDL Domain Reference](PDDL_Domain_Reference) -- The PDDL actions that map to these execution handlers.
- [Evaluation Framework](Evaluation_Framework) -- How `timing_summary.json` is aggregated across runs.
- [Design Decisions](Design_Decisions) -- Why actions contain hidden sub-actions; friction-based grasping (#P1).

---

[Back to Home](Home)
