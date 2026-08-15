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

1. `env.get_camera_observation()` produces object + shadow boxels.
2. `env.generate_free_space()` produces free-space boxels (octree or uniform grid).
3. For the semantic baseline, `merge_free_space_cells()` merges adjacent free cells; the uniform baseline skips this.
4. `env.annotate_free_space_surface()` tags table-contacting free boxels.

### Phase 3: Registry Creation

A `BoxelRegistry` is built from all boxels (objects, shadows, merged free space), saved to `boxel_data.json`, and archived as a run artefact. In GUI mode the `BoxelVisualizer` draws the registry.

### Phase 4: Hidden-Object Scenario

The goal is constructed based on `--goal` (see **Goal Modes** below). `oracle_detect_objects()` identifies hidden targets; `compute_shadow_blockers()` builds the `shadow_occluder_map`.

### Phase 5: Planning Loop

The outer loop manages replanning:

```python
belief = BeliefState(shadows, target_name)
planner = PDDLStreamPlanner(...)
current_config = planner.home_config

while not loop_done() and plan_count < max_replans:
    if registry.dirty:
        reboxelize_free_space(...)
    env.sync_to_plan_client(held_body_id=held_body_id)
    plan = planner.plan(...)
    dispatch_actions(plan)        # may break early on sensing / failure
```

Each iteration: re-boxelizes a dirty registry, mirrors the scene into the plan client, calls `planner.plan()`, and dispatches the plan action-by-action. If `planner.plan()` returns `None` while the robot is holding something, an audit-#58 safety net releases the object and retries.

**Max-replans budget** (depends on goal):

| Goal | Formula |
|------|---------|
| `holding` | `4 * len(shadows) + 1` |
| `stack` | `2 * stack_height + 3` |
| `find-and-tray-stack` | `4 * len(shadows) + 2 * len(stack_targets) + 3` |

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

Replays `trajectory.waypoints[1:]` with `move_robot_smooth(steps=30)`. If the robot's actual `current_config` has diverged from the trajectory's start waypoint by more than 0.01 rad, the move is re-planned at runtime via `plan_motion()` (audit #60). After the trajectory, `current_config` is read back from the actual joint state.

### sense

Dispatched to `handle_sense_action()` in `execution.py`. See **Sensing** below.

### pick

`execute_pick()` runs a choreographed sequence: move to an approach pose, lower to a contact height (the cube's top minus a 5 mm grasp margin), close the gripper toward a target 3 mm **inside** the object surface so the finger motors keep pressing at the 40 N budget, and verify the grip: both finger pads must be in contact with the object, otherwise the gripper reopens and the handler returns `None` for a replan (#P1, 2026-08-15 -- the former `p.createConstraint(JOINT_FIXED)` weld is removed; pad friction alone carries the object). A post-action lift follows the verified grasp. The held body ID and final config are returned; IK failure likewise returns `None`.

### place

`execute_place()` moves to an approach pose, lowers to the release height, opens the gripper through the finger motors (no teleport, no constraint -- #P1), runs the drop-verification gate, and applies a post-action lift. The audit-#85 15 mm pre-release lift was removed with the weld: the friction grasp holds the cube flat between both pads (pick tilt <= ~1.6 deg observed), so the tilted-corner wedge that motivated it is gone. On success it calls `registry.update_after_place()`, recomputes shadow blockers, and records the relocation in the belief state.

### stack

`execute_stack()` is like `place` but the contact height is the support object's live AABB top plus the held object's half-height, and the XY target is the support's center. On success the `on` relation is recorded only after `_verify_cube_on()` confirms it physically (audit #40).

### Post-Action Lift and Drop Verification

- **`_apply_post_action_lift()`** raises the end-effector ~0.10 m after pick, place, and stack. It is a workaround for motion-planning fragility and is invisible to the planner (audit #36).
- **`_release_and_verify_drop()`** is a 4-signal gate (audit #80, up to 3 attempts) confirming a release succeeded: (i) both fingers physically reached max open (>= 0.038 m -- the #P1 analog of the old constraint-gone probe), (ii) the cube's bottom is within 2 cm of the expected support height, (iii) lateral drift is under 1 mm across 20 settle steps, and (iv) there are zero contacts between the released object and any robot link.

---

## Sensing

### `sense_shadow_raycasting()`

Sensing fires a **7x7 ray grid at 3 Z levels (147 rays total)** from the camera into a shadow volume:

| Z Level | Height |
|---------|--------|
| Low | `shadow_z_min + 0.04` m |
| Mid | `shadow_z_min + 0.33 * height` |
| High | `shadow_z_min + 0.67 * height` |

The outcome is one of four:

| Outcome | Condition | Effect |
|---------|-----------|--------|
| `found_target` | Any ray hits the target's body ID | Mark the shadow `'found'`; proceed to retrieve the target. |
| `still_blocked` | Rays hit an occluder or the robot, none hit the target | Increment a blocked counter; replan. After 3 strikes the shadow is marked empty (audit #21). |
| `contains_nontarget` | A non-target body is detected in the shadow | Register the discovered body as a new occluder/shadow; mark this shadow empty; replan. |
| `clear_but_empty` | The shadow is clear but contains nothing | Mark the shadow `'not_here'`; replan. |

### `handle_sense_action()`

Dispatches on the outcome: updates `BeliefState`, removes emptied shadows from the registry, registers any newly discovered objects, refreshes object AABBs, and triggers re-boxelization. It returns an `ActionResult` whose `continue_` flag tells the dispatcher whether to keep executing the current plan or break to replan.

### `compute_shadow_blockers()`

Uses a coarser **5x5 ray grid** (25 rays, single Z level) per shadow to determine **all** objects in the camera-to-shadow corridor. The resulting `shadow_occluder_map` feeds `blocks_view_at` facts to the planner. A parent-relationship fallback adds the shadow's creating occluder when no rays hit anything.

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
| `--seed-retry` | flag | off | Allow the placement-retry layer to re-roll an explicit seed deterministically. |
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

`oracle_detect_objects()` finds the visible objects; one target is hidden behind an occluder. `generate_boxels()` produces object and shadow boxels; free-space generation and merging yield the free-space cells; the `BoxelRegistry` is assembled.

### Scenario

The hidden target is selected as the search objective. `compute_shadow_blockers()` finds that `shadow_001` is blocked by `red_object`.

### Plan #1

The planner produces: move to `red_object`, pick it up, move to a free-space boxel, place it there, sense the now-clear `shadow_001`, move to the target, pick it up.

### Execution

The move/pick/place actions relocate the occluder. The `sense` action moves the arm clear, fires the 147-ray grid, and -- if a ray hits the target -- returns `found_target`. The remaining move/pick actions retrieve the target. `_verify_holding()` confirms success.

### Alternative: Target Not in the First Shadow

If sensing returns `clear_but_empty`, the belief state marks `shadow_001` known-empty, the registry is re-boxelized, and Plan #2 is generated -- it moves a different occluder and senses a different shadow. Each replan searches strictly fewer shadows, converging in at most N cycles.

---

## Logging and Reporting

`run_logger.py` provides:

- **`RunLogger`** -- tees stdout to both the console and a timestamped log file (`logs/run_<timestamp>/run_<timestamp>.log`), with a DEBUG-level file handler and a console handler at the selected verbosity. For `--log-level smart`, the console stream is wrapped in `SmartConsoleFilter` (`smart_filter.py`), which collapses PyBullet/PDDLStream boilerplate into a readable narrative while passing through anything unrecognized.
- **`report_run_outcome()`** -- classifies the run (success, `planner_failed`, `drop_failed`, `physics_mismatch`, `replan_limit`, ...), prints planning-time statistics, and writes **`timing_summary.json`** -- the metrics artefact consumed by the [Evaluation Framework](Evaluation_Framework). It records the run config, success flag, plan count, sense-action count, per-call planning times, boxel counts and volumes per replan, and init-state fact counts.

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
