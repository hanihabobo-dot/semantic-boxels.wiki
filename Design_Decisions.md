[Back to Home](Home)

# Design Decisions

## Overview

This page documents the key design decisions in the Semantic Boxels system, their rationale, and where they deviate from the original thesis proposal. Each decision is grounded in practical constraints (PDDLStream limitations, simulation fidelity, development time) and in established patterns from the TAMP literature. It describes the code at commit `cdc63b1` (2026-11-27, branch `main`).

Accepted simplifications of the thesis are recorded in `THESIS_NOTES.md` (21 numbered sections; the repository carried it as `notes/THESIS_NOTES.md` until 25 November 2026 and keeps it in its history only); proposal alignment gaps are tracked as **PA-\*** items on [Known Issues and Roadmap](Known_Issues_and_Roadmap). Section references below (for example *§5*) point to `THESIS_NOTES.md`. Where a section there describes a state the code does not have (the constraint weld in §2, oracle detection in §1) or quotes other values (the action costs in §17), the code is authoritative and this page gives the code's values. The decisions of the paper work (the model tweaks, the TAMPURA bridge and its gates) are recorded in `docs/PAPER_AUDIT.txt`.

---

## Semantic Boxels vs. Uniform Voxels

**Decision:** Discretize the workspace into task-relevant semantic regions (boxels) rather than a uniform voxel grid.

A uniform grid treats all space equally: every cell is the same size and carries no semantic meaning. Semantic boxels are different: **object boxels** bound the objects the camera detects, **shadow boxels** cover the regions behind an object that the camera cannot see, and **free-space boxels** are merged into large axis-aligned regions. This produces a compact representation (tens of boxels) and each boxel carries meaning the planner can use directly.

**Quantified, not just asserted.** A uniform-voxelization baseline (`world/uniform_grid.py`, `--baseline uniform`) exists to measure this trade-off. The [Evaluation Framework](Evaluation_Framework) sweeps both representations side by side with the same planner, scenes and seeds. In the 2026-05 `scalability-vs-time` sweep the semantic partition had about an order of magnitude fewer boxels and PDDL init facts than the uniform grid (26 boxels against 1,341 cells on the stack scene at height 2; about 560 init facts against 3,300 on find-and-tray-stack). The same matrix sweeps the semantic leaf floor (`--min-boxel-size`) at the default and at 5 cm. The uniform cell cannot follow it: a cell smaller than the largest object makes `boxel_fits` ungroundable, so the uniform cell is clamped to the largest object's extent plus 1 cm. On the tested scenes the finer semantic floor did not improve success, because the cell merge collapses same-label leaves into the same boxels at either floor, so the partition after the merge barely changes.

**Trade-off:** the boxel decomposition is view-dependent (shadows depend on the camera) and assumes axis-aligned bounding boxes. The shadow model is 2.5-D (rays resolve onto the table and the height is an overestimate), so non-convex occlusion patterns are over-approximated. The free-space merge is convex-only: cells merge only across exactly aligned faces (§7).

---

## Optimistic Sensing with Reactive Replanning

**Decision:** The PDDL `sense` action optimistically assumes the target will be found. When execution reveals otherwise, the system replans with the updated belief.

**Proposal deviation (PA-5, §5).** The proposal defines `sense` with conditional effects branching on a `found` / `not_found` observation outcome, which would let a single plan contain a multi-step search.

**Why the deviation:**

1. **PDDLStream + FastDownward cannot do contingent planning.** Branching on observation results requires a contingent planner (POND, CLG), outside PDDLStream's architecture.
2. **Optimistic planning with replanning on failure is a standard TAMP pattern** under partial observability (Garrett et al., 2020; Kaelbling & Lozano-Perez, 2013).
3. **The search is bounded.** A `sense` that observes its region empty removes it from the unknown set, so in a static scene with N unknown regions the target is found, or the regions are exhausted, after at most N such senses. The loop has no replan cap. It ends when the goal holds, when the planner returns no plan, or when a bound fires: three-strike counters limit blocked senses, failed picks, transit losses, failed stacks, rediscoveries and observes, and a wall-clock budget (the harness's per-cell timeout, `--max-plan-time` per planner call) bounds the rest.

**One render serves every region.** A `sense` (`handle_sense_action` in `acting/execution.py`) classifies its region against one rendered observation: found target, clear but empty, contains a non-target body, or still blocked. A found target is registered from that render and the plan goes on (`_sense_found_target`). When the region holds bodies of which none renders enough pixels to be detected, they are first localized from the few pixels they have, as class-sized boxes (`_localize_slivers`); if none can be, the region keeps its fragment and takes a strike on a counter of its own (`_sense_unlocalizable`). A region seen empty, or holding a localized body, is removed (`_sense_cleared`), the bodies in it are registered with their own fragments (`_register_discovered_bodies`), and free space is re-boxelized. A blocked region takes a strike and shrinks to the part that stays hidden (`_sense_still_blocked`). After every outcome but a find, the same render also checks every other region, clearing those whose grid endpoints it sees in full, and every outcome registers any body in view, so one sense can clear several regions.

**Give-ups are not observations.** After three blocked senses of one region the belief parks it as `unresolved`: the planner stops offering it, exactly as for an observed-empty region, but the belief keeps the two apart and the run report counts them separately. An episode that ends with only parked regions left and no target is a failure; a give-up followed by finding the target elsewhere is a success.

**A rediscovery keeps what is still hidden (M7, on by default).** A sense that finds a registered body again must not delete belief without an observation. With `--m7 on`, the body's old fragments that the render did not clear stay unknown and attach to its new boxel, and the shadow recast of every body a sense registers is carved against every object box but its own and every existing fragment. At the third rediscovery (the give-up) the sensed region is not removed: it is suspended for `M7_SUSPEND_S` = 120 s of wall-clock time (`acting/execution.py`) and then offered again. When only suspended regions are left, the episode ends at once with `exit_reason` `rediscovery_giveup` (`target_lost` when the target was seen and then lost) and a FAILED line that names the regions and the bodies. The reason is the ledger's belief-provenance check: dropping the fragments without a render wrote the belief with no observation behind it, and six counted episodes failed that check. `--m7 off` keeps the unrendered drop.

**The record counts every planner round.** A run record's `plan_count` is `len(plan_times)`: every round that called the planner. A round that ends the search before a planner call (`all_searched`, `rediscovery_giveup`, and `target_lost`, their relabel) is not a planner round and is not counted, and the last round of a `no_plan_while_holding` episode, which did call the planner, is counted with its planning time in the total. A count of loop rounds would put an `all_searched` or `target_lost` episode one round too high, and dropping the failed disposal round would leave its planning time out. Records written under the loop-round counting differ in exactly these ways, so plan counts and planning times are compared within one counting only.

**Status:** accepted deviation, PA-5 closed. It is documented in the thesis as a design choice.

---

## Pick-and-Place over Push

**Decision:** Occluder relocation uses pick-and-place rather than push.

Pick-and-place makes the destination an explicit action parameter. `place` takes a free-space boxel (certified by `boxel_fits` and a reachable placement), so the planner decides where an occluder goes. A push action whose target is fixed in the action model would put the "somewhere" into the domain, and with it part of the solution, which the domain is meant to leave to the planner. The robot physically grasps the object, the planner computes a free-space destination, and the placement is verified by touch and by a camera check after the lift. The trade-off is that objects must be graspable from above and fit the gripper.

---

## Fixed Camera for Sensing

**Decision:** Sensing uses a fixed scene camera rather than a robot-mounted sensor.

**Proposal deviation (PA-4, §3).** The proposal's `sense` action computes a robot configuration that positions a sensor (`stream_find_sensing_config`); no such stream exists.

On our scenes the camera sits at `[0.1, -0.8, 0.7]` looking at `[0.1, 0.0, 0.5]` (`world/boxel_env.py`) and sees every shadow region once the occluder that blocks it is removed and the arm is out of the way, which is sufficient for the tabletop scenario. A robot-mounted sensor would add a sensing-motion planner and the risk of the arm occluding its own view. The fixed camera has that second risk too, and the pipeline handles it in the domain:

- `sense` requires an empty hand. A held object and the arm stand in the camera's cone. A cost cannot force place-before-sense, because (pick, sense, place) and (pick, place, sense) have the same action multiset and so the same cost under any assignment; only a precondition can.
- With M8 on, `sense` also takes a configuration from a static set that keeps the arm out of the eye's view of the region (see Pose-Aware Picks and Observation below).
- By default the wrist camera appears only in `observe`, which re-poses registered objects. It never classifies a shadow region. (With `--look` the look action renders from the wrist camera and also classifies the region it looks into.)

**The arm camera is a switch.** `--eye fixed` is the default. `--eye arm` (`sensing/arm_eye.py`) makes the robot's own camera the only feed of perception, shadows and planner: the first image is taken at the arm's start configuration (`q_home`), every later image where the arm stands, and the fixed camera feeds nothing to the robot. It needs a look action (`--look boxel` or `--look centred`, next section). The mechanics are on [Look and Arm Camera](Look_and_Arm_Camera).

**Status:** accepted simplification.

---

## One Look Action instead of Sense and Observe

**Decision:** `--look boxel` (or `--look centred`) replaces `sense` and `observe` with one `look` action; the default is `--look off`, which keeps both. The TAMPURA bridge's driver, and so `run tampura`, has other defaults: `--look boxel`, `--eye arm` and `--interior-regions on`.

The look is a single action that carries `sense`'s knowledge effects and `observe`'s pose effects: a look at an object's own boxel does `observe`'s job, so the look domains keep no `observe`. `--look centred` is the reference look that uses no boxel model (the camera straight over the object the look is about, `observe`'s rule); `--look boxel` chooses the viewpoint from a lattice of camera poses inside a free-space boxel (`sensing/look_views.py`) and is the attempt to improve on the reference by using boxels. Both need `--m8 on`, and each loads its own generated domain (`planning/look_domain.py`, `sensing/look_action.py`). See [Look and Arm Camera](Look_and_Arm_Camera).

---

## Hollow Objects and the Reach Aim

**Decision:** An object whose class declares a cavity gets one more hiding region, the space under it (`--interior-regions on`, default `off`), and a pick out of a shadow region is aimed at the region's reachable part. The TAMPURA bridge's driver has `--interior-regions on` by default.

The shadow model casts regions behind objects, never under them, so a target lying under an upside-down cup is in none of them. With the switch on, a class that declares a cavity (`HOLLOW_CAVITY` in `tampura_bridge/task_spec.py`, measured once from the collision mesh) gives each of its objects a region `interior_of_<object>` at table height, unknown until the object is moved and the space is looked at (`world/interior_regions.py`). Scenes of our own declare no cavity and get no such region. The switch is off by default in `test_full_pipeline.py`, because no scene of our own declares a cavity; the bridge driver has it on, and on find_dice the declared cavity is a model addition. See [Look and Arm Camera](Look_and_Arm_Camera).

The reach aim is always on. When the reach gate refuses a shadow region's centre (`REACH_LIMIT_M` 0.80 m), `region_reach_aim` in `planning/streams.py` aims the pick at the centroid of the region's reachable part (a 9 x 9 lattice over the footprint, inset by half the object's footprint); where the centre is reachable no code path differs. Without it a region straddling the reach limit can never be searched.

---

## Know-If Fluent Simplification

**Decision:** Use a single `obj_at_boxel_KIF` predicate instead of the proposal's two-predicate design.

**Proposal deviation (PA-3, §6).** The proposal defines two predicates, `K(p)` ("known here") and `K(¬p)` ("known not here"), with the absence of both meaning "unknown".

The implementation uses one `obj_at_boxel_KIF` predicate: **present** means the value is known (`obj_at_boxel` then carries it, present for yes and absent for no), **absent** means unknown.

| `obj_at_boxel_KIF` | `obj_at_boxel` | Meaning |
|--------------------|----------------|---------|
| Absent | Absent | Unknown |
| Present | Absent | Known NOT here |
| Present | Present | Known HERE |

This is a valid Know-If simplification (Bonet & Geffner style). **Status:** accepted deviation. A second literal follows the same pattern for poses: with M8, the init facts contain `obj_pose_known` only for an object whose pose uncertainty is within the pick's commit margin.

---

## Friction-Based Grasping

**Decision:** The grasp is a real friction pinch. There is no weld, no constraint and no teleport of the held object.

- **Pads.** `lateralFriction` is 1.2 on both finger pads, set when the robot loads; objects carry 1.0, so the contact coefficient is 1.2. The Panda's fingers spawn closed, so the scene resets them to 0.04 m.
- **Approach.** The pre-grasp opening is the pinch half-width plus the pose radius plus 8 mm, capped at the 0.04 m finger limit (without `--pick-aperture-from-pose` the pose radius term drops out). A horizontal re-aim at the approach altitude is followed by a strictly vertical descent, so the fingertips do not clip the block's edge.
- **Close.** `close_gripper_until_contact` advances the fingers 0.5 mm per simulation step under a 60 N motor budget until both pads touch. The finger position at contact is the object's measured half-width along the pinch axis. The motors then hold a target `--grip-squeeze-mm` (default 0.5 mm) inside it. PyBullet motor targets persist across simulation steps, so the squeeze stays active through transport.
- **Verification.** A grasp counts only after grip verification: both pads in contact with the object, and a measured half-width between 5 mm and the estimated pinch half-extent plus 8 mm (fingertips standing on top of the block read near zero). A miss opens the gripper and re-runs the pick once against the live pose, unless M10 saw a pad touch the target; a second miss is a failed pick. Both pads are checked again after the post-pick lift and at the entry of every place and stack.
- **Release.** Motor-driven position control back to 0.04 m per finger (200 N budget over 160 steps). The release is verified by touch (fingers open to at least 0.038 m, no robot-link contact with the released body) and then by a render after the lift: the released object's top within 2 cm of its expected height, upright, and at rest between two renders.
- **IK.** Planning and execution both accept an IK solution only when a forward-kinematics check puts the end effector within 10 mm and 10 degrees of the target, so reach-edge solutions cannot bulldoze the scene.
- **Scenes.** Occluders in the scalability and random-pairs scenes are tall narrow blocks (0.05 to 0.06 m wide, 0.10 to 0.15 m tall) that fit the 0.08 m gripper opening; see [Scene Environment](Scene_Environment).

**Why 0.5 mm.** The squeeze is a position overdrive: the hold target sits inside the object, so the pads press with up to the motor budget. At a 3 mm squeeze the overdrive pushes the pads into a 5 g die until it is expelled on the move home (1 of 96 trials held); at 0.5 mm 93 of 96 held. The squeeze is a pipeline-wide parameter, not a setting for one environment.

**Force hold.** The position overdrive depends on where inside the close's contact tolerance the fingers stopped, and its force collapses to 0 N when the body shifts a few hundredths of a millimetre. After the 60-step position hold, the default `force_hold` slip fix therefore sets the finger target 4 mm inside the measured width with a motor budget of 10 N per finger, so each pad presses with that budget whatever the body's width does, and couples the two finger joints with a `JOINT_GEAR` constraint (PyBullet ignores the URDF's `<mimic>` tag, and force-limited fingers otherwise drift off centre). 10 N is one pipeline-wide value, not a setting for one environment: 5 N loses the 0.5 kg cube, 20 N sits at the solver's edge. It runs with 200 contact-solver iterations (`solver_iters`), because at PyBullet's 50 a firm grip on a 5 g die does not converge and expels it.

**Why not a weld.** A weld (`p.createConstraint(JOINT_FIXED)`) bypasses contact physics: it holds objects regardless of size or weight and never slips. The paper work allows no workaround except the hardcoded post-action lift (below), so the pad friction carries the object. The finger gear couples the robot's own two finger joints and never touches the carried body.

**Trade-off.** Grasps can genuinely miss (a lateral arrival error beyond the pre-grasp clearance), a block that falls over can present a footprint wider than the pinch limit on both axes and then has no grasp, and a failed attempt physically disturbs the scene. These are honest failures: grip verification aborts into a replan, the replan sees the disturbed scene through refreshed object boxels, and the IK gates keep reach-edge solutions from bulldozing it.

---

## Pose-Aware Picks and Observation (M8 to M10)

**Decision:** A pick commits to an object's pose only when the belief can guarantee that pose within what the gripper tolerates. When it cannot, the planner plans the observation that can. Three model tweaks implement this, each behind its own switch, all on by default:

| Switch | What it adds |
|--------|--------------|
| `--m8` | The pose gate and the observation actions. `pick` requires `(obj_pose_known ?o)`; `place`, `place_hiding` and `stack` give it (a commanded pose). `sense` takes a configuration `?q` from the region's `sense_view` set. An `observe(?o ?q)` action renders the wrist camera at a look configuration and re-poses the registered objects it shows completely; it registers nothing new and touches no shadow or free-space boxel. |
| `--pick-aperture-from-pose` | M8's aperture rule: the pre-grasp opening is the pinch half-width plus the pose radius plus 8 mm, capped at the finger limit. |
| `--m9` | Object-fitted grasps: a minimum-area rectangle fitted to the object's top face gives its yaw and extents, and grasps are sampled at that yaw instead of from the axis-aligned box. |
| `--m10` | A failed pick that touched the target (pad contacts are polled through the align and the descent) skips the in-action retry, and every touched registered body gets an unknown pose. |

Two further flags belong to the same family: `--sense-over-region` (default on) and `--grip-squeeze-mm` (default 0.5).

**The pose belief.** Every object boxel carries a `pose_radius`: one pixel of detection noise along the grasp axes, plus the camera's yaw noise times the larger half-extent, plus a completion term, taken from the complete detection that set the pose. A commanded placement leaves `PLACE_POSE_TOL` (3.6 mm); an inferred or disturbed pose is infinite. `obj_pose_known` is emitted into the init facts when the radius is within the commit margin: the smallest pose error a top-down pinch tolerates over the grasp families the sampler would offer, which is the smaller of the clearance left around the pinch in the open gripper (less 2 mm) and half the object's half-extent across the pinch. The calibrations (yaw noise 9.475 degrees for the fixed eye, 0.202 degrees for the wrist camera, 3.609 mm placement tolerance) are 95th percentiles measured on our scenes' objects, on a die-class body on an empty table and on synthetic renders, never on a TAMPURA layout (`sensing/pose_belief.py`).

**Static facts instead of streams.** The sense configurations and the look configurations are computed once per plan call as static init facts in the plan twin, by the executor's own render rule (`sensing/observe_views.py`). A configuration is a sense view when the robot hides at most 5 % of every sense slice of the region in the twin's render from the fixed eye. A look configuration puts the wrist camera straight down 0.20 or 0.30 m above the object's top, at two wrist yaws, and must show the whole believed box with 8 pixels to spare and nothing in front of it. A test stream would make the search wait on bindings that fail; with static facts FastDownward sees the full set at once. `boxel_fits` is a static fact for the same reason.

**Sense over the region.** With `--sense-over-region` on, the target's pick configuration over a region is also a sense view whenever the arm there keeps out of the eye's view of it (the same render rule), so a plan can place, move over the region, sense and pick without an extra move. A region the arm would block gets no such fact. Without it, a sense uses a view spot only: the current configuration, home, or one of three retract points on an arc 0.30 m from the base.

**The observe bound.** An observe that sees its object but not completely within the margin is a strike and removes that look configuration for the object; three strikes, or no configuration left, park the object (no look facts). An observe that does not see the object takes the lost path, with no strike.

**A generated domain.** With M8 off the planner reads `pddl/domain_pddlstream.pddl` byte for byte. With M8 on it reads `pddl/domain_pddlstream_m8.pddl`, which `tools/gen_bridge_domain.py` generates from the live domain plus the delta declared in `planning/m8_domain.py` (each edit applied at an anchor that must occur exactly once). `main()` refuses a known domain file that disagrees with the switch (`check_domain_matches_switches` in `test_full_pipeline.py`), and the bridge's domain gate regenerates the file and compares hashes.

**Why switches.** A switch keeps the pipeline without a tweak one flag away, so each tweak can be measured against the pipeline without it on the same seeds, and the tweaks stay small and declared. Each is expressible in the thesis's partially observable deterministic model: a pick commits on a pose only within what the gripper tolerates, so when the belief cannot guarantee it the planner must plan the observation that can (a Know-If literal set by observation). The tweaks are recorded in `docs/PAPER_AUDIT.txt` under "THE MODEL TWEAKS, THE CLAIM LEDGER AND THE WORDING".

---

## Hidden Sub-Actions in Execution

**Decision:** The Python handlers for `move`, `pick`, `place`, `stack`, `sense` and `observe` (`do_move`, `do_pick`, `do_place` and `do_stack` in `test_full_pipeline.py`, `handle_sense_action` and `handle_observe_action` in `acting/execution.py`) contain sub-actions (re-observations, approach and retreat moves, IK solves, gripper operations, post-action lifts) that the PDDL planner does not see.

**What is hidden:**

- `pick`: a second render before the descent that re-aims the grasp on the fresh estimate, the pre-grasp opening, the horizontal re-aim and vertical descent with their hidden IK solves, the tactile close with grip verification (and one resample), a 0.10 m post-pick lift and a second pad-contact check.
- `place` and `stack`: IK solves and the descent to the release height, the motor-driven open, the tactile drop check, a 0.10 m post-action lift and the observed drop check.
- `move`: the trajectory is re-solved at execution time from the arm's actual pose whenever that pose differs from the planned start by more than 1e-2 rad, with the planned goal configuration unchanged.
- `sense` and `observe`: one render each. Neither moves the arm; reaching a sense or look configuration is a planned `move`.

**The post-action lift (§19).** A hardcoded 0.10 m end-effector lift after `pick`, `place` and `stack` is a workaround for motion-planning fragility. The supervisor framing is that it is not cheating: the fragility belongs to the sampling-based motion planner, not to the TAMP integration. It is invisible to the planner because the lifted configuration is carried forward as the next `current_config`. It is the only hardcoded lift, and the paper work explicitly exempts it from the no-workaround rule.

**Why this is acceptable.** Decomposing pick/place/stack into PDDL sub-actions would multiply stream evaluations and complicate the domain. Modelling pick/place as atomic actions with hidden execution detail is a common TAMP simplification. The PDDL/Python mismatches are catalogued as **PF-1 ... PF-6** in [PDDL Domain Reference](PDDL_Domain_Reference).

---

## Action Costs Bias the Search

**Decision:** The domain uses `:action-costs`: `move`, `pick`, `place` and `sense` cost 1, `place_hiding` costs 2 and `stack` costs 3 (§17 gives the rationale; its numbers differ from the domain's).

Without a cost bias the planner would sometimes "stack as rescue": stacking an occluder on another object when it cannot find a free-space destination. The higher `stack` cost makes the planner exhaust `place` destinations first. `place_hiding` is the same placement where it would hide a body the robot already knows from the camera (`placement_hides`). It costs twice a plain `place`, so a plan stays available on a crowded table while every non-hiding placement is cheaper, and `stack` stays dearer than any placement. Under the default weighted search (`--planner ff-astar2`) the costs are preferences, not guarantees. The `--unit-costs` flag overrides them with uniform costs, and with them the hiding penalty and the place-before-stack preference, for experiments that need to isolate the effect.

---

## Perception from Rendered Images

**Decision:** Detection is sim-grade real perception: pixels in, estimates out. `get_camera_observation()` renders RGB, depth and instance segmentation (`ER_TINY_RENDERER` in both GUI and DIRECT mode, so a GUI run and a headless run perceive identical pixels), and `perception.detect_objects_from_render()` turns each object's segmented depth pixels into an AABB and pose estimate. The registry, the planner's facts and the executor's aim come from these estimates, not from simulator poses. See [Scene Environment](Scene_Environment).

- An object counts as detected when its segmentation id covers at least 6 pixels; below that it stays unknown to the planner. Two completion priors cover surfaces a fixed camera cannot see (a bottom within 2 cm of a support extends down to it; the face away from the camera is completed to a near-square footprint). Both only grow the box, so estimates stay conservative for "could something hide here" reasoning.
- The segmentation id is the identity map between pixels and names: the accepted stand-in for a recognition model. No learned detector is used, because the contribution is the representation and its integration with the planner, not the perception pipeline (§1).
- The planner's collision world is the belief too. The plan twin (a separate DIRECT PyBullet client, which also keeps the GUI interactive during long planner calls) poses each task body at the centre of its registry boxel; a body with no boxel is parked far below the table, because the planner cannot avoid what the robot does not know is there. The robot's joints come from proprioception and the static bodies (plane, table, tray) from their known poses.
- One step uses simulator geometry on our own scenes: shadow construction casts the rays that project a shadow onto the table into the simulated world. The bridge casts them against the belief-posed plan twin.

**The oracle is harness ground truth only.** `oracle_detect_objects()` casts rays at object AABB corners against ground-truth bodies. It runs for the harness's checks: the post-settle hidden-target check, the hidden/visible split that picks the target in Phase 4, and the find-and-tray-stack pre-flight that needs at least one visible and one hidden target. On the bridge it raises. The world eye, the telemetry recorder and the evaluation verifiers read true poses for logging and scoring only; none of them feeds the registry, the belief or the planner.

---

## Top-Down Grasps Only

**Decision:** The grasp sampler emits only top-down grasps (PA-6, §4). The gripper points straight down; no lateral or angled grasps are generated.

`sample_grasp()` reads the object's estimated box and offers one grasp for every pinch axis whose extent fits and every approach altitude that clears the box top. Yaw 0 pinches along world y and yaw pi/2 along world x (a near-square footprint gets one yaw, a rectangle both, the shorter span first); with M9 and a valid fitted yaw the grasps use the object's own yaw and its quarter turn. The approach altitudes are 0.10 and 0.06 m above the object centre, and an altitude is offered only when it clears the box top by at least 1 cm. A pinch wider than `GRASP_MAX_SPAN` (0.076 m: the 0.08 m opening less 2 mm of clearance per side) is not offered, so a box that grew past it on both axes gets no grasp and the planner routes around it or reports no plan. The limit restricts the system to objects reachable from above and narrower than the gripper opening.

---

## TAMPURA as a Reference Point

**Decision:** Position the system against **TAMPURA** (Curtis et al., 2024) in the literature as well as on its own task (§21).

TAMPURA's *Partial Observability* task (`find_dice`) is the closest analogue of the `holding` goal: find a hidden object and pick it up. The find-and-tray-stack goal adds trays and stacking and is harder. The thesis compares against the paper's published per-step planning time (57 ± 38 s on that task, including simulated controller execution) and against a local re-run of TAMPURA's `find_dice` (20 seeds, 2026-05-26: 11 successes, 166 ± 85 s per successful episode). Both comparisons are architectural rather than like-for-like: TAMPURA hides the die by co-location under a cup, and our scenes hide targets in lateral shadows.

The architectural contrast is the planning machinery, not when geometry is sampled: both systems sample geometry online. TAMPURA rebuilds a probabilistic sparse MDP from the current belief at every control step and solves it with LAO\*. This system runs deterministic classical planning with replanning, and PDDLStream interleaves stream sampling inside the search. Both plan single-threaded. The planners share a lineage, not a search engine: the released TAMPURA code uses SymK, a FastDownward-derived top-k planner, while PDDLStream runs FastDownward's heuristic search (§21.3). The like-for-like comparison is the bridge below; see also the [Evaluation Framework](Evaluation_Framework).

---

## The TAMPURA Bridge

**Decision:** The like-for-like comparison runs our whole pipeline (main loop, PDDLStream planner, streams, render-based perception, physical execution) inside TAMPURA's executing PyBullet world, on TAMPURA's `find_dice` task and its twenty seeds, through TAMPURA's own rollout (`tampura_bridge/`). The bridge is a harness around the pipeline, not a second pipeline:

- `BoxelBridgePolicy` returns one action per episode, `boxel_episode`, appended at run time to TAMPURA's action schemas (no preconditions, identity effects). Its `execute_fn` sets up physics, builds our env over their world (`env_adapter.py`) and calls `main()`. Their rollout, `env.step`, belief update and reward run untouched.
- `scoring.py` is the only writer of TAMPURA's belief inputs. After `main()` returns it builds the terminal observation from physical readback alone: the body both finger pads press with at least 0.5 N, and the seven arm joint angles. TAMPURA's reward then reads holding and at-home on its own belief, and the at-home test is TAMPURA's (`np.allclose` on the joint readback, tolerance 1e-4).
- `task_spec.py` holds everything the bridge tells the pipeline about TAMPURA's task, and nothing else: the target category, class sizes, masses and frictions, the camera, the workspace window and the home configuration. Each value comes from the URDF, a mesh, a constant in their source, a cited dataset or a probe on an empty table, never from a layout, a seed or an outcome.
- The main pipeline takes the bridge's needs as parameters whose defaults reproduce the pipeline on our own scenes: a robot model resolved by name, an adopted executing client, a goal configuration, a cargo-aware re-solve of every move made while holding, and a pick contact floor.

**The honesty contract.** A bridge in which bridge code chose what to move, where to put it or when the goal counted as reached would measure the bridge, not the planner. The contract rules that out:

1. No welds, constraints or teleports of task objects or of the robot, and no ground-truth reads (true poses, body-id matching beyond the declared identity map, TAMPURA's belief or world internals) feeding planning, perception, belief update or scoring.
2. The planner is PDDLStream with FastDownward as in the main pipeline: no planner swap, no domain swap outside a declared and generated delta, no plan post-processing, no hardcoded action sequence, no scripted decision logic, no robot motion outside a planned action.
3. Model tweaks are allowed only when small and expressible in the thesis's model, and each is recorded with before, after and claim-effect lines.
4. Seed for seed: TAMPURA's seeds 0 to 19, their scene files untouched, their success criterion, honest failures counted. No seed- or scene-specific code, and their tree is never edited.
5. Anything that cannot satisfy these is flagged and aborted, never worked around.

**Gates.** `tools/bridge_gates.py` and `tampura_bridge/gate_hooks.py` turn the contract into runnable checks (G1 to G21) that run before every bridge commit and before any quoted number:

- *Static scans* over the campaign import graph. Any call that writes world or robot state (G1) or reads ground truth (G2) must match an entry of the reviewed allowlist `tools/bridge_gates_allowlist.txt` (file, function, source line, class, reason); every hit needs an entry and every entry a hit, so a code change reopens review. Scene literals stay in `task_spec.py` (G7), and no pddlstream import appears outside the planner and the streams (G11).
- *Per-run checks.* Their two source trees are hashed before and after every run (G13), and before their rollout `g13_runtime.py` checks that our only registration is the `boxel_episode` schema, that the rollout is their own `Policy.rollout` and that none of their classes is monkeypatched (on the TAMPURA arm the rollout is reached through one reviewed wrapper, below); the planner, the domain and the goal are pinned at every plan call (G10); the loaded scene file must equal a pinned seed-to-scene map (G19).
- *Runtime hooks* wrap PyBullet's state-writing functions, motor commands, `stepSimulation`, body queries and camera renders. A violation raises and increments a counter that the ledger records (G21); any count above 0 fails the episode, because the main pipeline's diagnostics swallow broad exceptions.
- *Ledger checks* on the run's `ledger.jsonl`: executed steps against planned ones (G3), place destination (G4), belief provenance (G5), sense fidelity (G15) and the clock (G18).

**The eye.** The camera is a fixed external camera placed at the view TAMPURA's wrist camera has at its home configuration, rendered through our own path, so "hidden at the start" means what it means in TAMPURA's scene generator. It is a declared extra sensor: it observes after every action without moving the arm, whereas TAMPURA's camera observes on `look`.

**The shadow table.** The shadow caster takes TAMPURA's shortened table (the region their place sampler draws from, `shadow_table_ranges()` in `env_adapter.py`), not the narrower window that bounds free space and placement. Their generator puts cups, and the die under one, outside that window, and a shadow clipped to the window came out empty or reversed, so those hiding places were missing from the model.

**Physics.** TAMPURA's world has no gravity and never steps physics, and its arm carries the die by resetting the die's pose to the gripper. The bridge sets gravity, timestep, class masses and pad friction before the first physics step, in a fixed order, and our arm holds the die by pad friction.

**Campaign.** `tools/_bridge_campaign.py` runs both arms serially, interleaved per seed, in two repetitions, headless, under one 900 s wall cap per episode, on an exclusive node of a Slurm cluster (`tools/cluster/`). GUI runs are for watching only and are never scored; a GUI run goes on past a scene-file mismatch, a headless run stops. Success is TAMPURA's reward from each arm's rollout history; for our arm the episode's ledger gates must also pass. The TAMPURA arm's record also carries the physical test (below).

**One success test on both arms.** TAMPURA's reward reads its abstract belief, its go-home step reports home even when the motion plan failed, and its executor carries the die kinematically, so its reward is not our physical test. The poses and joints of its final world exist only inside its process after the rollout. The TAMPURA arm therefore runs its rollout through one reviewed wrapper (`TampuraPolicyTimed.rollout` in `timed_policy.py`): their rollout through `super()`, then one read of their final world (`final_world.py`, written to `final_world.json`), then their result returned unchanged. `g13_runtime.py` compares the wrapper's code (the syntax tree, comments and docstring aside) with `REVIEWED_ARM_T_ROLLOUT` and fails the run on any other statement or a second method. The read only reads: the target body is held in their grasp record, both finger pads lie within 5 mm of it (`PAD_GAP_MAX_M` in `final_world.py`), and the seven arm joints equal their home configuration under the tolerances of their own `np.allclose` test (rtol and atol 1e-4). `tools/gen_scene_eval.py` scores the TAMPURA arm by this test; an episode whose final world could not be read counts as a failure of that arm, and their reward stays in the row as `t_reward_success`. `tools/_bridge_report.py` builds the paired per-seed table with exact tests and Wilson intervals, and `tools/episode_metrics.py` compares the time and action metrics of single runs from their own records. The bridge plan, its critiques and the ground-truth maps of TAMPURA and of our code are kept in `archive/tampura_bridge_plan_2026-10-25/` (a local record, not in the repository; see [Architecture Overview](Architecture_Overview#records-outside-the-repository)).

---

## The Console Owns the Terminal

**Decision:** With `--log-level smart` (the default), `console/console_ui.py` takes over the terminal at the file-descriptor level and shows a curated narration of the run. Everything else the process writes goes to a file.

The console is split by job. `console/console_ui.py` holds the install, the event API the pipeline calls and `class Console(ConsoleScreen, ConsoleNarration)`; `console/console_phrases.py` holds the words (how a step, a plan and a place are phrased, and which pipeline lines the console listens to); `console/console_screen.py` holds `ConsoleScreen`, the drawing (glyphs, colours, the live animated block, the banner); `console/console_narration.py` holds `ConsoleNarration`, what is said for each ledger row and narration line.

A pipeline run prints from Python and from C. PyBullet's `b3Printf` and `b3Warning` lines and FastDownward's output are written by C code straight to descriptors 1 and 2, where a filter on `sys.stdout` cannot see them; TAMPURA's logger and PDDLStream's iteration dumps come from Python. At start-up, before PyBullet is imported, the console duplicates the terminal's descriptor and points descriptors 1 and 2 at a debug file. No line the process prints reaches the terminal directly; the console's own lines go out through the duplicate and are mirrored into the debug file as `[console]` lines. Nothing is lost: every line the process writes is in the debug file or the run log. The debug file starts in `~/.cache/semantic_boxels/` and moves to `<run_dir>/console_debug.log` when the `RunLogger` creates the run directory.

- **What it shows.** A banner, then the robot narrating in the first person: what it sees, what it thinks about before each plan and what the plan intends, one line per step with how it went, notable observations under the step, warnings, and a closing verdict with one stats line. While the robot is busy, an animated colour sprite of the action (`console/console_art.py`, generated by `tools/sprite_tool.py` from `tools/sprites/*.txt`) is drawn beside a status line. A terminal of at least 48 columns and 12 rows gets the sprite, a narrower one gets a one-line status, and a captured console (a file) gets plain text without colour or animation.
- **Events in, nothing out.** The pipeline reaches the console through `console/run_logger.py`: the ledger's plan, step, step_end, sense_result and observe_result rows, the stdout tee's narration lines and the numbers of `report_run_outcome`. The entry points add a few direct calls: the run header, the bridge's start-up note, warning and gate table, and the exit. The console reads nothing from the pipeline's state and feeds no decision. Every public entry swallows its own errors, and a failure while installing rolls everything back and leaves the raw terminal.
- **Raw levels.** `normal`, `quiet` and `verbose` install nothing. Anything that parses the pipeline's output uses a raw level (`evaluation/eval_runner.py` runs `quiet`, the A/B harness runs `normal`), because the smart console moves the raw stream into the debug file.
- **Exit.** Both entry points (`test_full_pipeline.py` and the bridge driver) end with `console_ui.finish(code)`, which flushes, runs the exit handlers and ends the process with `os._exit`, because PyBullet's GUI teardown segfaults at interpreter exit. The codes: 0 success, 1 a failed episode or a pre-flight rejection, 2 a bad command line, 130 Ctrl-C and 70 a crash. An exception out of `main()` is a crash, not a failed episode, so `test_full_pipeline.py` ends it with exit code 70 after its clean-up and shows the traceback as before; `evaluation/eval_runner.py` files it as `crash_exit70` and does not bank it with an episode verdict.
- **Colour and sound.** Styles use the fixed 256-colour palette wherever the terminal has it, because some terminal themes hide entries of the 16 ANSI colours; sprites carry ASCII stand-ins for terminals without UTF-8. Sound is opt-in (`SB_AUDIO`, `SB_VOICE`): `console/console_audio.py` synthesizes retro sci-fi loops and effects, Windows plays them through `tools/console_speaker.ps1`, and a failure only means silence.

**Ctrl-C is lethal while the console is installed.** The console sets SIGINT to its default action, so Ctrl-C ends the process at the kernel level instead of raising `KeyboardInterrupt`. A GUI run whose window was closed leaves PyBullet's C client busy-waiting at full CPU. No Python code runs again, so a Python signal handler would never fire and the process would outlive its terminal. Under WSL the key never reaches the Windows side either: `wsl.exe` holds the console in raw mode and forwards Ctrl-C to the Linux process as SIGINT. The console is the one place that can make Ctrl-C reliable. The cost is that an interrupt prints no tidy ending and runs no clean-up (the files are line buffered, so nothing already written is lost). Like a SIGTERM or a segfault, it can leave the cursor hidden and keyboard echo off when it lands in the middle of an animated step, until the terminal is reset; the launcher shows the cursor again after its run.

---

## The Launcher Polls the Run

**Decision:** `run.ps1` starts the pipeline as a child process and polls it, instead of making one blocking call into WSL.

`run` (the bridge episode on TAMPURA's `find_dice`, seed 0, in the GUI) and `boxels` (our own random-pairs holding scene) are pointer scripts in `~/.local/bin` that call `run.ps1` in the repository root. `run wumpus` starts the 3-D Wumpus world through the same launcher (see [Wumpus World](Wumpus_World)). `run help` lists the flags (`-Seed` (one seed or a list), `-Headless`, `-Gen`, `-Draw`, `-Off`, `-Squeeze`, `-Screenshots`, `-Music`, `-Args` and others) and `-DryRun` prints the command instead of running it.

Closing the GUI window or pressing Ctrl-C must end the run for good, but a closed window leaves PyBullet's client busy-waiting in C and the process outlives its terminal. A blocking call cannot notice that. The launcher therefore polls the child every 0.7 s and, for a GUI run, watches the PyBullet window on the Windows side (WSLg shows it as an `msrdc.exe` window titled "Bullet Physics..."). Once the window has been seen and then is gone, and the run does not end within 3 s, the launcher ends that run with `tools/run_procs.sh kill-mine`. If the launcher itself is stopped, its run gets 3 s and is then ended too. Ctrl-C needs no help from the launcher, because the console makes SIGINT lethal. The cursor is shown again whatever happened.

Two pipeline runs never go at once, because PDDLStream's `temp/` directory is shared between runs and two runs race on it. Every run holds the pipeline lock (`/root/sb_pipeline.lock`, taken with `flock`), so a run waits while another episode holds it and says what does (`run ps` lists the holders). The launcher refuses to start while a run it started itself is alive, and prints the table that `run ps` shows: pid, age, CPU, a flag and what the process is. The flag `window closed` means the process's `console_debug.log` carries Xlib's "X connection ... broken" line; `quiet` means nothing was written to its run directory for 12 minutes, which a long plan search also looks like, so it is only a hint. `run kill` ends the pipeline processes that `run` started (their environment carries `SB_RUN`; TERM, then KILL) and leaves every other process alone.

---

## Slip Fixes Behind Named Switches

**Decision:** Each candidate fix for a body slipping out of the pads between the pick and the goal is a switch registered by name (`acting/slip_fixes.py`), asked at the one point where its behaviour differs, and named in `--slip-fixes`.

A fix registers itself where it lives, so two fixes never edit the same line of a shared file, and `configure` refuses a name nobody registered, so a typo cannot run a base episode under a fix's label. Every arm of an evaluation is a switch set (`base` is none), the effective set is recorded in the run record, the ledger and the bridge episode, and `force_hold` refuses to run without `solver_iters`, so a forgotten switch cannot waste an arm. The four fixes of the chosen set are on by default (PAPER_AUDIT BF#62); `carry_hold_check` and `carry_trapezoid` are off by default. The fixes act on the executor, the contact physics and the belief's bookkeeping: none edits a plan between the planner and the executor, and none is specific to one environment.

---

## Codebase Policy

Three conventions of the code matter to anyone modifying it:

- **Commented-out code stays in place** as inline documentation and quick-enable toggles, for example the arm retract before a sense in `handle_sense_action`. Pure-narration comments stay too.
- **Unused functions are few.** The ones in the code are named by a test or a gate allowlist row (`build_tray_stack_goal` in `test_full_pipeline.py`, `BoxelTestEnv._spawn_object`) or stand beside the code that does their job (`free_space.split_free_boxel`, `ShadowCalculator._is_downstream`, both described on [Spatial Reasoning](Spatial_Reasoning)).
- **Debug data is disposable.** Run directories are compacted after one day and deleted after fourteen (`tools/prune_runs.ps1`); a directory holding a git-tracked file is evidence and is never touched. Simulator screenshots (the world eye's `eye_<k>_camera.png` and `eye_<k>_gui.png`) are off unless a run passes `--save-screenshots on`, and `BOXEL_EYE_IMAGES=0` vetoes them even then, as the cluster job scripts do; `eye.log` and `eye.jsonl` are written either way. The screenshots that are saved are deleted after seven days (`tools/prune_screenshots.ps1`).

---

**See Also:**
- [Known Issues and Roadmap](Known_Issues_and_Roadmap): Open issues, proposal alignment status, and future work.
- [PDDL Domain Reference](PDDL_Domain_Reference): The formal model shaped by these decisions.
- [Execution Pipeline](Execution_Pipeline): Where the hidden sub-actions and the console are implemented.
- [Planning System](Planning_System): How optimistic sensing and replanning work in practice.
- [Robot Control and Streams](Robot_Control_and_Streams): Grasp sampling, IK and the gripper.
- [Scene Environment](Scene_Environment): The camera, the scenes and rendered perception.
- [Evaluation Framework](Evaluation_Framework): The uniform baseline and the TAMPURA comparison.

---

[Back to Home](Home)
