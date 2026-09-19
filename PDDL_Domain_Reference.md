[Back to Home](Home)

# PDDL Domain Reference

## Overview

This page is the formal reference for the PDDL domain (`pddl/domain_pddlstream.pddl`) and stream definitions (`pddl/stream.pddl`) that drive the Semantic Boxels planner. The domain models the robot's capabilities -- sensing, moving, picking, placing, and stacking -- using derived predicates for automatic visibility reasoning, Know-If fluents for partial observability, and action costs to bias the search.

---

## Domain Declaration

```
(define (domain boxel-tamp)
  (:requirements :strips :equality :derived-predicates
                 :conditional-effects :action-costs)
  ...
)
```

| Requirement | Purpose |
|-------------|---------|
| `:strips` | Standard PDDL action semantics. |
| `:equality` | Allows `(= ?x ?y)` tests. |
| `:derived-predicates` | Enables computed predicates (`blocks_view`, `view_blocked`, `view_clear`). |
| `:conditional-effects` | Used by `pick`'s `(when ...)` clause to un-stack objects. |
| `:action-costs` | Enables the `(total-cost)` function and per-action cost increments. |

The domain is **untyped** -- object types are encoded as predicates (`(Boxel ?x)`, `(Obj ?x)`, etc.) rather than PDDL types, a PDDLStream convention that simplifies stream integration.

---

## Predicates

### Type Predicates

| Predicate | Arity | Explanation |
|-----------|-------|-------------|
| `(Boxel ?x)` | 1 | `?x` is a boxel. |
| `(Obj ?x)` | 1 | `?x` is a manipulable object. |
| `(Config ?x)` | 1 | `?x` is a robot joint configuration. |
| `(Trajectory ?x)` | 1 | `?x` is a collision-free trajectory. |
| `(Grasp ?x)` | 1 | `?x` is a grasp pose. |

### Boxel Classification Predicates (Static)

| Predicate | Arity | Explanation |
|-----------|-------|-------------|
| `(is_shadow ?b)` | 1 | `?b` is a shadow region. |
| `(is_object ?b)` | 1 | `?b` is a physical object's bounding box. |
| `(is_free_space ?b)` | 1 | `?b` is known empty space. Removed from `?b` by `place`. |
| `(on_surface ?b)` | 1 | `?b` rests on a support surface -- a `place` precondition. |
| `(is_tray ?o)` | 1 | `?o` is the tray entity (audit #49). Emitted into init; not referenced by an action precondition. |
| `(boxel_fits ?o ?b)` | 2 | Object `?o` fits inside boxel `?b`. **Precomputed in init** (see below). |
| `(blocks_view_at ?obj ?b ?region)` | 3 | Geometric fact: when `?obj` is at `?b`, it blocks the camera's view to shadow `?region`. Keyed to the object's own boxel, like `obj_at_boxel` (F7 root cause, 2026-09-19: both used to switch to the consumed free cell of a relocated occluder, a boxel the registry no longer held). |
| `(placement_hides ?o ?b)` | 2 | F31 (2026-09-19): placing `?o` at free cell `?b` would put its box in front of at least half the camera rays to another registered object (a 3 x 3 x 3 lattice over that body). `place` requires its absence; `place_hiding` (cost 3) requires it. Belief geometry: registry boxes and the camera pose. |
| `(marginally_blocked ?region)` | 1 | F12 (2026-09-19): a blocked fragment whose worst sense slice is at most half blocked by known bodies (the census's `blocked_fraction`). Emitted for diagnosis; the cost-3 `sense_partial` that consumed it was withdrawn the same day (see PAPER_AUDIT F12 / F32). |

### Visibility Predicates (Derived)

| Predicate | Arity | Explanation |
|-----------|-------|-------------|
| `(blocks_view ?obj ?region)` | 2 | `?obj` is currently at a position blocking view to `?region`. |
| `(view_blocked ?region)` | 1 | Some object blocks view to `?region`. |
| `(view_clear ?region)` | 1 | `?region` is a shadow with no blocking objects. |

### World State Predicates (Fluent)

| Predicate | Arity | Explanation |
|-----------|-------|-------------|
| `(obj_at_boxel ?o ?b)` | 2 | Object `?o` is physically at boxel `?b`. |
| `(obj_at_boxel_KIF ?o ?b)` | 2 | We KNOW whether `?o` is at `?b` (Know-If fluent). |
| `(at_config ?q)` | 1 | The robot is at configuration `?q`. |
| `(handempty)` | 0 | The gripper is empty. |
| `(holding ?o)` | 1 | The robot is holding `?o`. |
| `(obj_pose_known ?o)` | 1 | The pose of `?o` is known -- the search goal predicate. |
| `(on ?o1 ?o2)` | 2 | `?o1` is stacked on `?o2`. |
| `(on_table ?o)` | 1 | `?o` rests directly on the table. |
| `(clear ?o)` | 1 | Nothing is stacked on `?o`. |

### Stream-Certified Predicates

| Predicate | Arity | Certified By |
|-----------|-------|--------------|
| `(valid_grasp ?o ?g)` | 2 | `sample-grasp` |
| `(motion ?q1 ?q2 ?t)` | 3 | `plan-motion` |
| `(kin_solution ?o ?b ?g ?q)` | 4 | `compute-kin` |
| `(config_for_boxel ?q ?b)` | 2 | `compute-kin`, `compute-stack-kin` |
| `(stack_kin ?o ?on_obj ?g ?q)` | 4 | `compute-stack-kin` |

### Function

`(total-cost)` -- the numeric objective minimized by the planner, incremented by each action.

---

## Derived Predicates

The visibility chain automatically computes which shadows are observable from `obj_at_boxel` positions:

```mermaid
flowchart LR
    A["obj_at_boxel(obj, b)"] --> B["blocks_view(obj, region)"]
    B --> C["view_blocked(region)"]
    C --> D["NOT view_blocked"]
    D --> E["view_clear(region)"]
```

```pddl
(:derived (blocks_view ?obj ?region)
  (exists (?b) (and (obj_at_boxel ?obj ?b)
                    (blocks_view_at ?obj ?b ?region))))

(:derived (view_blocked ?region)
  (exists (?obj) (blocks_view ?obj ?region)))

(:derived (view_clear ?region)
  (and (Boxel ?region) (is_shadow ?region)
       (not (view_blocked ?region))))
```

**Key insight:** when a pick-and-place plan relocates an occluder, the occluder's `obj_at_boxel` changes. The derived predicates re-evaluate automatically: `blocks_view` becomes false, `view_blocked` becomes false, `view_clear` becomes true, and `sense` becomes applicable -- with no explicit visibility bookkeeping in the action effects.

---

## Actions

Every action increments `(total-cost)`. Costs are `1` for `sense`, `move`, `pick`, `place`, `2` for `place_hiding` (F31, the same placement where it would hide a known body from the camera) and `3` for `stack` -- a placement of any kind stays cheaper than stacking, so the planner exhausts placements before it stacks as a workaround (the second review of 2026-09-19 found the previous 2/3 order let a held occluder be stacked on a 3 cm cube rather than placed where it would hide a body). These are preferences under the default weighted search, not guarantees. The `--unit-costs` flag overrides all costs with `1` and therefore disables both preferences. The default search is PDDLStream's `ff-astar2` (weighted A*, `f = g + 2h`), so costs order plans only where the heuristic does not dominate; `--planner ff-astar1` is the unweighted alternative (audit F30). Plans are executed exactly as returned: nothing edits a plan between the planner and the executor.

### sense

Observe a shadow region to check for the target.

| Component | Value |
|-----------|-------|
| **Parameters** | `?o` (target), `?region` (shadow boxel) |
| **Preconditions** | `(Obj ?o)`, `(Boxel ?region)`, `(handempty)`, `(view_clear ?region)`, `(not (obj_at_boxel_KIF ?o ?region))`, `(boxel_fits ?o ?region)` |
| **Effects** | `(obj_at_boxel_KIF ?o ?region)`, `(obj_at_boxel ?o ?region)` [optimistic], `(obj_pose_known ?o)`, cost +1 |

`sense` is **optimistic** -- it assumes the target will be found. When execution reveals the target is absent, the loop replans -- see [Design Decisions](Design_Decisions). The `(handempty)` precondition (2026-08-21) forces **place-before-sense**: a held object sits with the arm in the fixed camera's ray cone, so sensing with a full gripper was physically self-defeating (measured 100% self-blockage sensing the held occluder's own shadow); note that action costs could not have enforced this ordering, since both orderings contain the same actions and therefore cost the same. The hideability fact `(boxel_fits ?o ?region)` (audit #62) is back on `sense` since 2026-09-19 (F6); what it means is the pipeline's `--sense-gate` choice: `off` (the default until the A/B settles it) emits it for every (object, fragment) pair, so any view-clear fragment is sensable, exactly as after commit a0e536b; `strict` emits it only where a target-class box can rest fully occluded inside the fragment (`streams.test_target_can_hide_in_shadow`, candidates every 1 cm, the class lower bound of 3 cm). Same domain, same code, one flag.

### move

Move the arm from one configuration to another along a trajectory.

| Component | Value |
|-----------|-------|
| **Parameters** | `?q1` (start), `?q2` (goal), `?b` (destination boxel), `?t` (trajectory) |
| **Preconditions** | `(Config ?q1)`, `(Config ?q2)`, `(Boxel ?b)`, `(Trajectory ?t)`, `(at_config ?q1)`, `(config_for_boxel ?q2 ?b)`, `(motion ?q1 ?q2 ?t)` |
| **Effects** | `(at_config ?q2)`, `(not (at_config ?q1))`, cost +1 |

### pick

Pick up an object from a boxel.

| Component | Value |
|-----------|-------|
| **Parameters** | `?o` (object), `?b` (boxel), `?g` (grasp), `?q` (config) |
| **Preconditions** | `(Obj ?o)`, `(Boxel ?b)`, `(Grasp ?g)`, `(Config ?q)`, `(handempty)`, `(at_config ?q)`, `(clear ?o)`, `(obj_at_boxel_KIF ?o ?b)`, `(obj_at_boxel ?o ?b)`, `(kin_solution ?o ?b ?g ?q)` |
| **Effects** | `(holding ?o)`, `(not (handempty))`, `(not (obj_at_boxel ?o ?b))`, `(not (on_table ?o))`, plus a conditional `(when (on ?o ?x) (and (not (on ?o ?x)) (clear ?x)))` to un-stack, cost +1 |

The `(clear ?o)` precondition (audit #39) blocks picking an object with something stacked on it. Both `obj_at_boxel_KIF` and `obj_at_boxel` are required: the robot must KNOW the object is there AND it must actually BE there.

### place

Place a held object in a free-space boxel.

| Component | Value |
|-----------|-------|
| **Parameters** | `?o` (object), `?b` (destination boxel), `?g` (grasp), `?q` (config) |
| **Preconditions** | `(Obj ?o)`, `(Boxel ?b)`, `(Grasp ?g)`, `(Config ?q)`, `(holding ?o)`, `(at_config ?q)`, `(is_free_space ?b)`, `(on_surface ?b)`, `(boxel_fits ?o ?b)`, `(kin_solution ?o ?b ?g ?q)`, `(not (placement_hides ?o ?b))` |
| **Effects** | `(handempty)`, `(obj_at_boxel ?o ?b)`, `(obj_at_boxel_KIF ?o ?b)`, `(on_table ?o)`, `(not (holding ?o))`, `(not (is_free_space ?b))`, cost +1 |

`(is_free_space ?b)`, `(on_surface ?b)`, and `(boxel_fits ?o ?b)` ensure placement only into table-resting empty regions large enough for the object. `(not (placement_hides ?o ?b))` (F31, 2026-09-19) keeps the placement from standing between the camera and a body the robot already knows: the `blocks_view_at` facts protect only the sense corridors to shadow fragments, and a hidden known body cannot be re-posed or re-detected. **`place_hiding`** is the same action with `(placement_hides ?o ?b)` in place of its negation and cost `+2` (FastDownward's action costs are static, so the penalty is a second action rather than a conditional increase); the executor runs it exactly as `place`. It keeps a plan available on a crowded table: the hard form alone turned a binding death into no plan at all on seed 13.

### stack

Stack a held object on top of another object.

| Component | Value |
|-----------|-------|
| **Parameters** | `?o` (held object), `?on_obj` (support object), `?g` (grasp), `?q` (config) |
| **Preconditions** | `(Obj ?o)`, `(Obj ?on_obj)`, `(Grasp ?g)`, `(Config ?q)`, `(holding ?o)`, `(at_config ?q)`, `(clear ?on_obj)`, `(stack_kin ?o ?on_obj ?g ?q)` |
| **Effects** | `(handempty)`, `(on ?o ?on_obj)`, `(clear ?o)`, `(obj_at_boxel ?o ?o)`, `(obj_at_boxel_KIF ?o ?o)`, `(not (holding ?o))`, `(not (clear ?on_obj))`, cost +3 |

`stack` is used by the `stack` and `find-and-tray-stack` goals. Its `compute-stack-kin` IK stream resolves the contact pose from the support object's geometry rather than a boxel.

---

## Streams

**File:** `pddl/stream.pddl`. Four streams are declared.

### sample-grasp

| Field | Value |
|-------|-------|
| **Inputs** | `?o` |
| **Domain** | `(Obj ?o)` |
| **Outputs** | `?g` |
| **Certified** | `(Grasp ?g)`, `(valid_grasp ?o ?g)` |

### plan-motion

| Field | Value |
|-------|-------|
| **Inputs** | `?q1`, `?q2` |
| **Domain** | `(Config ?q1)`, `(Config ?q2)` |
| **Outputs** | `?t` |
| **Certified** | `(Trajectory ?t)`, `(motion ?q1 ?q2 ?t)` |

### compute-kin

| Field | Value |
|-------|-------|
| **Inputs** | `?o`, `?b`, `?g` |
| **Domain** | `(Obj ?o)`, `(Boxel ?b)`, `(valid_grasp ?o ?g)` |
| **Outputs** | `?q` |
| **Certified** | `(Config ?q)`, `(kin_solution ?o ?b ?g ?q)`, `(config_for_boxel ?q ?b)` |

### compute-stack-kin

| Field | Value |
|-------|-------|
| **Inputs** | `?o`, `?on_obj`, `?g` |
| **Domain** | `(Obj ?o)`, `(Obj ?on_obj)`, `(valid_grasp ?o ?g)` |
| **Outputs** | `?q` |
| **Certified** | `(Config ?q)`, `(stack_kin ?o ?on_obj ?g ?q)`, `(config_for_boxel ?q ?on_obj)` |

> **`boxel_fits` is not a stream.** Valid `(boxel_fits ?o ?b)` facts are precomputed in `PDDLStreamPlanner._build_init()` (via `test_boxel_fits()` and `test_target_can_hide_in_shadow()`). An earlier test-stream version was abandoned because PDDLStream's adaptive search re-evaluated it combinatorially. See [Planning System](Planning_System).

---

## PDDL / Python Alignment

| ID | PDDL Action | Python Handler | Status | Notes |
|----|-------------|----------------|--------|-------|
| PF-1 | `sense` | `handle_sense_action()` | Mismatch (accepted) | PDDL is optimistic (assumes found). Python is tri/quad-state (`found` / `clear_but_empty` / `still_blocked` / `contains_nontarget`) with reactive replanning. |
| PF-2 | `pick` | `execute_pick()` | Mismatch (documented) | Python runs a multi-step sequence (open, approach, contact, close, attach, lift) with hidden IK solves. |
| PF-3 | `place` | `execute_place()` | Mismatch (documented) | Python runs approach, lower, pre-release lift, open, detach, drop-verify, post-action lift. |
| PF-4 | `move` | move handler | Consistent | Python replays trajectory waypoints; may re-plan at runtime if the actual config drifted. |
| PF-5 | `compute-kin` / `compute-stack-kin` | `compute_kin_solution()` / `compute_stack_kin_solution()` | Hidden side-channel | `ignored_body_ids` / `held_body_ids` ride on the `RobotConfig` object, invisible to the PDDL declaration but read by `plan_motion()`. |
| PF-6 | `stack` | `execute_stack()` | Mismatch (documented) | Same hidden-sub-action pattern as `place`; success is gated on a physics check before the `on` relation is trusted. |

---

**See Also:**
- [Planning System](Planning_System) -- How the domain and streams are loaded and used during problem construction.
- [Robot Control and Streams](Robot_Control_and_Streams) -- The Python implementations of the four streams.
- [Execution Pipeline](Execution_Pipeline) -- The Python action handlers that execute these PDDL actions.
- [Design Decisions](Design_Decisions) -- Rationale for optimistic sensing, hidden sub-actions, action costs, and other deviations.

---

[Back to Home](Home)
