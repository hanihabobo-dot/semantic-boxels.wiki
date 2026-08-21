[Back to Home](Home)

# Design Decisions

## Overview

This page documents the key architectural decisions in the Semantic Boxels system, their rationale, and where they deviate from the original thesis proposal. Each decision is grounded in practical constraints (PDDLStream limitations, simulation fidelity, development time) and in established patterns from the TAMP literature.

The canonical record of accepted simplifications is `THESIS_NOTES.md` (21 numbered sections); proposal alignment gaps are tracked as **PA-\*** items. Section references below (e.g. *§5*) point to `THESIS_NOTES.md`.

---

## Semantic Boxels vs. Uniform Voxels

**Decision:** Discretize the workspace into task-relevant semantic regions (boxels) rather than a uniform voxel grid.

A uniform grid treats all space equally -- every cell is the same size and carries no semantic meaning. Semantic boxels are different: **object boxels** tightly bound detected objects, **shadow boxels** cover exactly the camera-occluded regions, and **free-space boxels** are merged into large convex regions. This produces a compact representation (tens of boxels) instead of thousands of uniform voxels, and each boxel carries meaning the planner can use directly.

**Quantified, not just asserted.** A uniform-voxelization baseline (`uniform_grid.py`, `--baseline uniform`) was implemented specifically to measure this trade-off. The [Evaluation Framework](Evaluation_Framework) sweeps both representations side by side; audit #77's anytime-compactness sweep studies how far the semantic boxels can be refined within a fixed time budget where a uniform grid cannot scale.

**Trade-off:** the boxel decomposition is view-dependent (shadows depend on the camera) and assumes axis-aligned bounding boxes -- non-convex occlusion patterns are over-approximated.

---

## Optimistic Sensing with Reactive Replanning

**Decision:** The PDDL `sense` action optimistically assumes the target will be found. When execution reveals otherwise, the system replans with updated belief.

**Proposal deviation (PA-5, §5).** The proposal defines `sense` with conditional effects branching on a `found` / `not_found` observation outcome, which would let a single plan contain a multi-step search.

**Why the deviation:**

1. **PDDLStream + FastDownward cannot do contingent planning.** Branching on observation results requires a contingent planner (POND, CLG), outside PDDLStream's architecture.
2. **Optimistic planning with replanning on failure is a standard TAMP pattern** under partial observability (Garrett et al., 2020; Kaelbling & Lozano-Perez, 2013).
3. **Convergence is guaranteed.** For N shadow candidates the reactive approach converges in at most N replan cycles; the known-empty set grows monotonically, so each replan searches strictly fewer candidates.

**Status:** accepted deviation, PA-5 closed -- documented in the thesis as a design choice.

---

## Pick-and-Place over Push

**Decision:** Occluder relocation uses pick-and-place rather than push.

An earlier implementation modelled push as teleportation, which caused the symbolic state to diverge from the physical state, relied on a camera-geometry direction heuristic, and settled non-deterministically. Pick-and-place is deterministic: the robot physically grasps the object, the planner computes a free-space destination, and the placement is verified by physics. The trade-off is that objects must be graspable from above and fit the gripper.

---

## Fixed Camera for Sensing

**Decision:** Sensing uses the fixed overhead scene camera rather than a robot-mounted sensor.

**Proposal deviation (PA-4, §3).** The proposal's `sense` action computes a robot configuration that positions a sensor (`stream_find_sensing_config`).

The fixed overhead camera at `[0.1, -0.8, 0.7]` sees every shadow region once the blocking occluder is removed -- sufficient for the tabletop scenario. A robot-mounted sensor would add a sensing-motion planner and the risk of the arm occluding its own view. **Status:** accepted simplification.

---

## Know-If Fluent Simplification

**Decision:** Use a single `obj_at_boxel_KIF` predicate instead of the proposal's two-predicate design.

**Proposal deviation (PA-3, §6).** The proposal defines two predicates -- `K(p)` ("known here") and `K(¬p)` ("known not here") -- with the absence of both meaning "unknown".

The implementation uses one `obj_at_boxel_KIF` predicate: **present** means "known" (the ground-truth `obj_at_boxel` says whether positively or negatively), **absent** means "unknown".

| `obj_at_boxel_KIF` | `obj_at_boxel` | Meaning |
|--------------------|----------------|---------|
| Absent | Absent | Unknown |
| Present | Absent | Known NOT here |
| Present | Present | Known HERE |

This is a valid Know-If simplification (Bonet & Geffner style). **Status:** accepted deviation.

---

## Friction-Based Grasping (supersedes Constraint-Based Grasping, 2026-08-20)

**Decision (#P1, ICAPS paper prep):** The grasp is a real friction pinch. `close_gripper` drives both fingers toward a target 3 mm inside the object surface at a 40 N motor budget; PyBullet motor targets persist across simulation steps, so the squeeze stays active through transport. Finger-pad `lateralFriction` is set to 1.2 at robot load. A grasp only counts after **grip verification**: both pads in contact with the object, else reopen and replan. Release is motor-driven position control back to 0.04 m per finger (the audit-#81 `resetJointState` teleport is gone; without a weld pinning the object between the pads, opening is not a friction fight).

**History.** The thesis-era system used `p.createConstraint(JOINT_FIXED)` -- a weld that bypassed contact physics, held objects regardless of size or weight, and never slipped (the audits called it "a telekinetic attachment"). Supervisors accepted it for the thesis as a rearrangement-focused simplification; the ICAPS paper requires the workaround removed (PAPER_AUDIT #P1). The switch required resizing scalability-scene occluders to fit the 0.08 m gripper (tall narrow blocks, 0.05-0.06 m wide, 0.10-0.15 m tall -- see [Scene Environment](Scene_Environment)).

**Trade-off.** Grasps can now genuinely miss (lateral arrival error beyond the ~10 mm descent clearance), toppled tall blocks can become ungraspable for the current single top-down grasp sampler, and failed attempts physically disturb the scene. These are honest failures: grip verification aborts into a replan (with an object-boxel refresh so the replan sees the disturbed scene), and FK-verified IK on both the planning and execution side (>10 mm Cartesian error rejected) prevents reach-edge solutions from bulldozing the scene.

---

## Hidden Sub-Actions in Execution

**Decision:** The Python handlers for `pick`, `place`, `stack`, and `sense` contain sub-actions (approach/retreat moves, IK solves, gripper operations, post-action lifts) that the PDDL planner does not see.

**What is hidden:** `sense` moves the arm clear of the camera; `pick`/`place`/`stack` run multi-step choreographies with hidden IK solves, a gripper close with grip verification / a motor-driven open, a drop-verification gate, and a ~0.10 m post-action lift.

**The post-action lift (§19).** A hardcoded ~0.10 m end-effector lift after `place` and `stack` is a workaround for motion-planning fragility -- the supervisor framing is "not cheating, a workaround for the shaky motion planning." It is invisible to the planner because the lifted configuration is carried forward as the next `current_config`. It is the only hardcoded lift that remains: the audit-#85 15 mm pre-release lift was removed with the weld (#P1), and PAPER_AUDIT #P1 explicitly exempts the post-action lift.

**Why this is acceptable.** Decomposing pick/place/stack into PDDL sub-actions would multiply stream evaluations and complicate the domain. Modelling pick/place as atomic actions with hidden execution detail is a common TAMP simplification. The PDDL/Python mismatches are catalogued as **PF-1 ... PF-6** in [PDDL Domain Reference](PDDL_Domain_Reference).

---

## Action Costs Bias the Search

**Decision:** The domain uses `:action-costs` with `stack = 2` and all other actions `= 1` (§17).

Without a cost bias the planner would sometimes "stack as rescue" -- stacking an occluder on another object when it cannot find a free-space destination. The higher `stack` cost makes the planner exhaust `place` destinations first. The `--unit-costs` flag overrides this with uniform costs for experiments that need to isolate the effect.

---

## Oracle Perception (superseded 2026-08-21, #P1 step 2)

**Original decision (thesis):** Object detection uses PyBullet ground truth, not a learned detector (§1). `oracle_detect_objects()` casts rays at object AABB corners against ground-truth bodies -- no sensor noise, no perception model -- to isolate the planning contribution from perception error.

**Superseded for the paper:** detection is now sim-grade real perception — `get_camera_observation()` renders RGB + depth + instance segmentation (`ER_TINY_RENDERER`, both GUI and DIRECT) and `perception.detect_objects_from_render()` estimates per-object AABBs/poses from the segmented depth pixels; planner-facing boxels are built from those estimates. The oracle survives as **harness ground truth only** (Phase-1/Phase-4 eval splits, F5 pre-flight target box, diagnostics). See [Scene Environment](Scene_Environment).

---

## Top-Down Grasps Only

**Decision:** The grasp sampler emits only top-down grasps (PA-6, §4).

`sample_grasp()` currently yields a single top-down grasp per object (gripper pointing straight down, one Z offset). No lateral or angled grasps are generated. The supervisors accepted this for the thesis scope; it restricts the system to objects reachable from above.

---

## TAMPURA as a Reference Point

**Decision:** Position the system against **TAMPURA** (Curtis et al., 2024) as a literature comparison rather than a re-implemented baseline (§21).

TAMPURA's *Partial Observability* task is the closest analogue to the find-and-tray-stack scenario. The comparison is drawn from the paper's published numbers, not a live run. The architectural contrast is *when geometry sampling is paid*: TAMPURA front-loads it in an offline Learn-Model phase, whereas this system samples geometry online during every PDDLStream call. Both use FastDownward internally and both plan single-threaded. See `TAMPURA_PLAN.md` and the [Evaluation Framework](Evaluation_Framework).

---

## Codebase Policy

`CODEBASE_AUDIT.txt` records several standing policies relevant to anyone modifying the code:

- **Commented-out code is preserved intentionally** -- as inline documentation, quick-enable toggles, and re-implementation reference. It is never deleted without explicit approval; obsolete code is moved to `archive/`.
- **Documented dead code is preserved** -- unused methods (point-cloud / depth-buffer helpers, neighbor computation) are tracked but not scheduled for deletion; they impose no runtime cost and may be needed for future perception or evaluation work.
- **The wiki is updated after every change** to architecture, data structures, algorithms, the PDDL domain, the execution pipeline, or design decisions.

---

**See Also:**
- [Known Issues and Roadmap](Known_Issues_and_Roadmap) -- Open issues, proposal alignment status, and future work.
- [PDDL Domain Reference](PDDL_Domain_Reference) -- The formal model shaped by these decisions.
- [Execution Pipeline](Execution_Pipeline) -- Where the hidden sub-actions are implemented.
- [Planning System](Planning_System) -- How optimistic sensing and replanning work in practice.
- [Evaluation Framework](Evaluation_Framework) -- The uniform baseline and TAMPURA comparison.

---

[Back to Home](Home)
