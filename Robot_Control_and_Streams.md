[Back to Home](Home)

# Robot Control and Streams

## Overview

This page documents the low-level robot control utilities and the PDDLStream stream generators that bridge symbolic planning with physical geometry. The robot control layer (`robot_utils.py`) provides Franka Panda constants, inverse kinematics, collision checking, and motor actuation. The stream layer (`streams.py`) wraps these into lazy generators that PDDLStream calls during planning to produce grasps, IK solutions, and collision-free trajectories.

---

## Franka Panda Constants

**Module:** `robot_utils.py`

All Panda-specific values are defined once in `robot_utils.py` and imported by all consumers.

| Constant | Value | Explanation |
|----------|-------|-------------|
| `ARM_JOINT_INDICES` | `[0, 1, 2, 3, 4, 5, 6]` | The 7 revolute joints of the Panda arm. |
| `FINGER_JOINTS` | `[9, 10]` | The two parallel-jaw gripper finger joints. |
| `END_EFFECTOR_LINK` | `11` | PyBullet link index for the Panda's grasp target. |
| `JOINT_LIMITS_LOW` | `[-2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973]` | Lower joint limits (radians). |
| `JOINT_LIMITS_HIGH` | `[2.8973, 1.7628, 2.8973, -0.0698, 2.8973, 3.7525, 2.8973]` | Upper joint limits (radians). |
| `JOINT_RANGES` | `HIGH - LOW` | Per-joint range, for IK null-space parameters. |
| `REST_POSES` | `[0, -0.785, 0, -2.356, 0, 1.571, 0.785]` | Home configuration: arm folded clear of the workspace. |

`_PANDA_IGNORED_SELF_PAIRS` lists adjacent link pairs that always touch (excluded from self-collision detection), and `_PANDA_GRIPPER_LINKS` lists the gripper link indices.

---

## Inverse Kinematics

### `solve_ik()` (`robot_utils.py`)

The execution-side IK solver, used for approach, contact, lift, and retreat waypoints during pick, place, and stack.

```python
solve_ik(robot_id, target_pos, target_orn=None, physics_client=0, seed=None) -> Optional[list]
```

**Algorithm:**

1. Save the robot's current arm joint state.
2. Reset arm joints to `seed` (or `REST_POSES` if `seed is None`) for a consistent IK seed.
3. Call `p.calculateInverseKinematics()` with null-space parameters (`lowerLimits`, `upperLimits`, `jointRanges`, `restPoses`), `maxNumIterations=100`, `residualThreshold=1e-4`.
4. Validate the result against joint limits with a 0.1 rad tolerance margin; clip.
5. **FK-verify with refinement** (#P1, extended by F4 2026-08-20): set the candidate joints, read the end-effector pose with `computeForwardKinematics=True`, and accept only solutions within **10 mm** of the Cartesian target. If the candidate misses the gate, re-invoke the solver seeded from its own output (up to 2 refinement rounds) before rejecting -- PyBullet's iterative IK routinely stalls 15-25 mm short near the workspace boundary (the level-4 stack approach), and restarts recover convergence when the pose is actually reachable.
6. Restore the original joint state; return the 7-element joint list, or `None` on failure.

The default orientation is gripper-straight-down (`p.getQuaternionFromEuler([0, π, 0])`). The call is wrapped in a `RenderingLock`. The stream-side `_pybullet_ik()` (`streams.py`) applies the identical gate-plus-refinement so planning certifies at execution standard.

### Multi-Seed IK in Streams

`compute_kin_solution()` calls IK with **8 seeds** (`IK_NUM_SEEDS = 8`) to explore different IK local minima. Seed 0 is `REST_POSES`; seeds 1-7 are `REST_POSES` plus the hand-tuned perturbation vectors in `_IK_SEED_OFFSETS` (clipped to joint limits). Each seed can produce a different joint solution for the same end-effector target, giving the planner more options to find a collision-free configuration. Duplicate solutions (rounded to 3 decimal places) are discarded.

---

## Collision Checking

### `is_config_collision_free()` (`robot_utils.py`)

Checks whether a given arm configuration collides with the environment.

```python
is_config_collision_free(
    robot_id, joint_positions, physics_client=0,
    ignored_bodies=None, allow_gripper_collisions=False,
    log_collisions=True, held_body_ids=None, held_body_ee_offset=None,
) -> bool
```

**Algorithm:**

1. Save the robot's joint state; set arm joints to the query configuration.
2. Optionally reposition held bodies to `ee_pos - held_body_ee_offset` in the **world frame** (the inverse of `compute_kin`'s `target = centre + grasp.position`), keeping each body's own orientation (#P1 F10, 2026-08-22 -- previously the cargo was teleported to the raw EE pose: checked ~10 cm above its true carried height with the flange quaternion, which made a 13 cm block hanging under the hand invisible to RRT validation, the run 20-17-18 swept-through-green mechanism).
3. Call `p.performCollisionDetection()` and `p.getContactPoints(bodyA=robot_id)`.
4. Filter out: known self-contact pairs (`_PANDA_IGNORED_SELF_PAIRS`), base-link/ground contacts, contacts with `ignored_bodies`, and -- if `allow_gripper_collisions=True` -- gripper-link contacts.

> **The gripper exemption is blanket, and that is a known cost** (#P2(b), 2026-09-20). It exists because at a grasp the fingers must legitimately sit in clutter, but it exempts them against *every* body rather than only the one being grasped, so a finger sweeping a neighbour is certified collision-free by construction. The proposed replacement is an ignored-body exemption (exempt finger contacts with the grasp target and its support, check them strictly against everything else); it will reject approaches that currently succeed, so it needs its own A/B before it ships.
>
> It is **not**, however, what breaks tall stacks. A height-4 run traced frame by frame shows the tower dying at the fourth-level placement: the gripper-held cube, still descending at about 0.7 m/s, reached the top of the three-cube stack, which went from upright to flat in roughly 0.28 s with all three cubes tilting in lockstep. The monitor's own first two events record it as the two upper cubes leaving their supports by 51 mm. So the long-standing "the arm rams the tower" account is right in substance, with the refinement that what rams it is the object being carried rather than a link, which is why the arm's own collision checking never saw it: the executed descent is a straight drop to the release height at transit speed, and the cargo's swept volume during that drop is not what `plan_motion` certified. The actionable fix is a contact-terminated placement, approaching the support slowly and stopping on contact the way the grasp already does, rather than arriving at speed. See `PAPER_AUDIT.txt` under #P2(b), including the correction notice: a first version of that analysis blamed the fingers and was wrong.
5. Also check held bodies against the environment.
6. Restore the joint state; return `True` if no disallowed contacts remain.

### `is_path_collision_free()` (`robot_utils.py`)

Samples configurations along the linear interpolation between two configs and runs `is_config_collision_free()` on each. Returns `True` only if every sample passes. With `strict_gripper_interior=True` (2026-08-21, set by `plan_motion` for pick/place paths), the gripper-collision exemption applies only to samples in the first/last 20% of the path: the endpoints may sit in clutter, but the transit interior checks the fingers strictly -- the blanket relaxation used to certify open-finger sweeps straight through tall occluders (the field side-push knock-downs).

**The sample count can be a resolution rather than a constant** (F18, 2026-09-20), and this is off by default. When `max_step_rad` is non-zero, `n_checks` becomes a floor and the count is raised until consecutive samples are at most that far apart in every joint, capped at `PATH_CHECK_MAX_SAMPLES` = 128; `BoxelStreams.path_check_step` is `0.0`, so the shipped behaviour is the fixed count, and `--path-check-step 0.0286` (`PATH_CHECK_MAX_STEP_RAD` = `0.2 / 7`, the resolution an RRT edge already gets) turns the finer check on. The finer check is the sounder test and the default is the measured one: across 43 runs per configuration on two goal types, the fixed count produced 5 bystander disturbances and none above 50 mm, while the resolution check produced 12 including five shoves of 106 to 187 mm, at identical success and planning time. Why a stricter test yields worse physical outcomes is not established; the direct-path rejection rate only moves from 5.0% to 7.5%, which looks too small to explain it through extra RRT detours. That open question is recorded in `PAPER_AUDIT.txt` under F18. That figure is exactly the resolution an RRT edge already had (`RRT_STEP_SIZE` over `RRT_EDGE_CHECKS - 1` gaps), so RRT edges are unchanged at 8 samples and only the arbitrarily long edges gain any. Those long edges are the ones that matter: the tier-2 direct path and the smoother's replacement edges are what actually gets executed. Before the change, the seed-343879192 transit `Moving to tray (2 waypoints)` was a single edge covering 63.4 cm of end-effector travel certified from 8 samples, i.e. 9.1 cm apart, while the carried object is 3.3 cm wide -- so a bystander standing between two samples was never tested, and the cargo swept it flat on a path the planner had certified. The telemetry settles the mechanism: the toppled body's own contact list names the cargo, never an arm link. `BoxelStreams.path_check_step` holds the value and the CLI `--path-check-step` overrides it (`0` restores the old fixed count for an A/B).

**The smoother is held to the direct check's rule** (F18, same day). `_smooth_path` used to certify a shortcut with `allow_gripper_collisions` alone and never `strict_gripper_interior`, so it was a second and more permissive gate on the same geometry: the tier-2 check could reject the straight line and the smoother could hand it straight back. That is what the seed-343879192 transit did, and the log says so in two lines, `direct path blocked -- running RRT-Connect` followed by `RRT path 12 wps -> smoothed 2 wps`, a 2-waypoint path being exactly the rejected edge. A shortcut is now certified under the same rule the direct path had to pass. One residual is left and logged rather than fixed: the tree is grown with the relaxed rule applied per edge, and "the first and last 20% of the path" means nothing inside a 0.2 rad step, so an unsmoothed RRT path's interior waypoints remain certified more permissively than a direct path would be. Rejecting those would strand the planner at pick and place poses where the fingers genuinely sit in clutter, so `plan_motion` logs `[F18] n of m executed segment(s) pass only with the gripper relaxed` for the trajectory it returns.

---

## Motion Planning

### `plan_motion()` (`streams.py`)

The PDDLStream stream generator for collision-free trajectories. It uses a three-tier strategy:

```mermaid
flowchart TD
    A["Receive q1, q2"] --> B{"Robot present?"}
    B -->|No| C["Yield linear trajectory (no checks)"]
    B -->|Yes| D{"Direct path collision-free?"}
    D -->|Yes| E["Yield linear trajectory"]
    D -->|No| F["Run RRT-Connect"]
    F --> G{"Path found?"}
    G -->|Yes| H["Smooth path; yield trajectory"]
    G -->|No| I["Yield nothing (stream failure)"]
```

**Tier 1 -- No-robot fallback:** if there is no robot, yield a linear trajectory directly.

**Tier 2 -- Direct path:** check the straight line `q1 -> q2` with `is_path_collision_free()`, at 8 samples for a short hop and proportionally more for a long one (see the resolution note above). If clear, yield a linear trajectory. A direct path rejected here falls through to RRT, which routes around or over the obstacle.

**Tier 3 -- RRT-Connect** (Kuffner & LaValle, 2000), followed by shortcut smoothing:

| Parameter | Value | Explanation |
|-----------|-------|-------------|
| `RRT_MAX_ITERATIONS` | 2000 | Maximum tree-expansion iterations. |
| `RRT_STEP_SIZE` | 0.2 rad | Maximum joint-space step per extension. |
| `RRT_GOAL_BIAS` | 0.05 | Probability of biasing toward the other tree. |
| `RRT_EDGE_CHECKS` | 8 | Collision samples per edge, now a floor: an edge longer than `RRT_STEP_SIZE` gets proportionally more (F18). |
| `RRT_CONNECT_ATTEMPTS` | 50 | Maximum connect-phase extensions. |
| `SMOOTH_ATTEMPTS` | 75 | Random shortcut-smoothing attempts. |

**Collision exclusions:** `plan_motion()` unions both endpoints' `ignored_body_ids` and adds `support_body_ids`. When either endpoint carries explicit `held_body_ids` (set for stacking), those identify the truly-held object; otherwise the intersection of the endpoints' ignored sets is used as a fallback (audit #58).

---

## Grasp Sampling

### `sample_grasp()` (`streams.py`)

The PDDLStream stream generator for grasp poses.

```python
BoxelStreams.sample_grasp(obj_id) -> Generator[Grasp]
```

Yields top-down grasps at two approach clearances above the boxel center (`_GRASP_Z_OFFSETS = [0.10, 0.06]`, shuffled per call); the orientation points the gripper straight down (`euler_to_quat(0, π, 0)`). The grasp position is `[0, 0, z_offset]` relative to the boxel center. The 0.06 m option was added by #P1 F4: the level-4 stack approach at +0.10 sits at the Panda's reach margin where the 10 mm FK gate rejected every seed deterministically; the lower clearance keeps the wrist out of the camera-to-shadow ray cone (the reverted 2 cm experiment is documented above the constant) while giving the sampler a reachable alternative.

**Altitude gate (2026-08-21):** a z-offset below the object's registry-boxel half-height + 1 cm is never offered — it would park the grasp frame *inside* the block, and the approach swing then clips it with the open fingers (the kin stream cannot catch this because the pick target is `ignored_body`). Observed on seed 0: the 0.06 m offset bound for a 12.6 cm occluder put the grasp point 8 mm below its top and the move knocked the block over. The gate uses **belief geometry** (the perception-estimated boxel); the F4 reach-margin stack case (3-4 cm cubes) still passes, and a pre-sense object without a boxel keeps every offset.

**Pick giveup (#P1 F2):** `BoxelStreams.ungraspable_objects` is a persistent set (one `BoxelStreams` per `PDDLStreamPlanner`, which lives for the episode). After the dispatcher's 3-strike pick counter trips for an object, it is added here and `sample_grasp` yields nothing for it -- the planner can no longer ground a `pick` and either routes around the object or honestly reports no plan (classified `pick_giveup`). Mirrors the audit-#21 sense giveup.

**Limitation:** only top-down grasps are generated -- no lateral, angled, or yaw-varied grasps, so a toppled block whose short axis no longer aligns with the fixed pinch axis stays ungraspable until the #P1 step-(4) shape-aware sampler. See [Known Issues and Roadmap](Known_Issues_and_Roadmap), PA-6.

---

## Kinematic Solutions

### `compute_kin_solution()` (`streams.py`)

The PDDLStream stream generator for IK solutions to grasp an object **at a boxel** (used by `pick` and `place`).

```python
BoxelStreams.compute_kin_solution(obj_id, boxel_id, grasp) -> Generator[RobotConfig]
```

It looks up the boxel center, computes the end-effector target `boxel.center + grasp.position`, and runs the 8-seed IK loop. Each successful solution becomes a `RobotConfig` carrying `ignored_body_ids = {grasped object's body ID}` and `grasp_ee_offset = grasp.position`. No collision checking happens here -- `plan_motion()` does it lazily, reading `ignored_body_ids` to exclude the grasped object.

**Pre-IK reach gate (2026-08-21, #P3(c) mitigation):** targets more than `REACH_LIMIT_M` = **0.80 m** horizontally from the Panda's base are rejected before the IK loop. Free-space placement candidates span the whole table, and each unreachable one used to burn all 8 IK seeds (full refinement each) per adaptive-search escalation round -- a seed-0 plan spent 17 minutes certifying because of candidates up to 1.02 m out. 0.80 m sits above every IK solution ever certified in this setup (the F4 reach-margin stack case is at 0.61 m), so the gate changes wall-clock only, never the reachable plan space.

**Placement-candidate gate (same day):** the pre-IK gate alone still let FastDownward *commit* a plan to an unreachable placement and lose the whole search round (~40-60 s post-F3) when the binding failed -- a GUI field run burned a 99 s round on a free boxel at 0.802 m. `_build_init()` therefore filters free boxels beyond the same `REACH_LIMIT_M` out of the `(boxel_fits obj free)` PLACE candidates entirely (shadow fits stay un-gated: hideability is not a reach property). Side effect: the grounded search shrinks -- holding seed 0 plan #1 dropped from ~31 s to ~2 s. See [Planning System](Planning_System).

### `compute_stack_kin_solution()` (`streams.py`)

The PDDLStream stream generator for IK solutions to **stack one object on another** (used by `stack`).

```python
BoxelStreams.compute_stack_kin_solution(obj_id, on_obj_id, grasp) -> Generator[RobotConfig]
```

It derives the end-effector target from the support object's **registry boxel** top (the perception estimate, kept fresh by `refresh_object_aabbs`) plus the held object's half-height (#P1 step 2d, 2026-08-21 — the previous live-`getAABB` preference leaked a pre-discovery support's true position into the kin target). The held half-height comes from the held object's registry boxel, or the `NOMINAL_HIDDEN_EXTENTS` 4 cm class prior for a pre-sense hidden target; a support with no boxel yields nothing (pose never observed). The resulting `RobotConfig` carries `ignored_body_ids = {held, support}` (lazy-collision pattern) and `held_body_ids = {held}` separately, so `plan_motion()` does not misclassify the support cube as attached to the end-effector (audit #58).

### `test_boxel_fits()` and `test_target_can_hide_in_shadow()`

`test_boxel_fits()` returns `True` when a destination boxel's AABB half-extents are at least as large as the object's on all three axes. `test_target_can_hide_in_shadow()` adds a stability check and a raycast test that a candidate placement inside a shadow is actually occluded from the camera. Both are called by `_build_init()` to precompute `(boxel_fits ?o ?b)` facts -- they are **not** wired as PDDLStream streams. Object sizes come from registry boxels (perception estimates); a pre-sense hidden object without a boxel uses the `NOMINAL_HIDDEN_EXTENTS` 4 cm class prior (#P1 step 2d -- the previous `p.getAABB` fallback leaked the hidden instance's true size into planner facts). See [Planning System](Planning_System).

---

## RenderingLock

**Module:** `robot_utils.py` -- **Class:** `RenderingLock`

A reference-counted context manager that disables PyBullet rendering during planning to prevent visual flicker. The first `acquire` (count 0 -> 1) calls `configureDebugVisualizer(COV_ENABLE_RENDERING, 0)`; the last `release` (count 1 -> 0) re-enables it. Nested locks just adjust the counter. It wraps `solve_ik()`, the collision checkers, and IK inside the streams, so rendering toggles exactly once per planning phase regardless of nesting.

---

## Actuation

### `move_robot_smooth()` (`robot_utils.py`)

Moves the robot arm to a target configuration using position control with physics simulation.

```python
move_robot_smooth(robot_id, target_joints, gui=False, steps=60,
                  settle=False, velocity_bounded=True)
```

It linearly interpolates from the current joint state to `target_joints`, driving all 7 arm joints with `p.setJointMotorControl2(POSITION_CONTROL, force=240)` and stepping the simulation. If `gui=True`, a short sleep is added for visual smoothness.

**`steps` is a floor, not a schedule** (#P1 F14, 2026-08-22). Callers pass a nominal count (default `60`; the execution dispatcher passes `steps=30` for trajectory waypoints), and the function stretches the interpolation until no joint is commanded faster than its datasheet velocity — `JOINT_VELOCITY_LIMITS` (2.175 rad/s for joints 1-4, 2.610 for the wrist) against the default 1/240 s timestep — clamped at `MAX_INTERP_STEPS = 1200`. Short hops keep exactly the caller's count, so contact descents and every other call site are unchanged; stretched hops are disclosed at DEBUG with an `[F14]` tag.

This bound exists because a *fixed* step count per waypoint pair is independent of how far that pair reaches. `_smooth_path` splices several `RRT_STEP_SIZE`-bounded (0.2 rad) tree edges into one straight edge, certified by `is_path_collision_free`, which checks 8 samples for collisions and never bounds the edge's joint-space length. A transit that smoothed "8 wps -> 3 wps" handed the executor a 1.15 rad hop, which `steps=30` ran at 9.2 rad/s — 4.2x joint 2's limit. `POSITION_CONTROL` has no `maxVelocity` set anywhere in this path, so the arm swung hard enough to break a friction grasp and throw the carried block off the table. Ordinary linear moves hit the same class on their first hop (17.7 rad/s measured), which is why the bound lives in the executor rather than in the smoother.

An **endpoint convergence hold** (#P1, 2026-08-20) follows the stream: the final target is held under position control until all joints are within 2 mrad or a 120-step cap expires. Streamed interpolation could undershoot the final pose by 10-20 mm of EE travel at awkward postures -- harmless for transit under the weld, but fatal for a friction grasp that needs lateral centering inside the ~10 mm descent clearance.

### `open_gripper()` / `close_gripper()` (`robot_utils.py`)

Control the parallel-jaw gripper.

| Function | Mechanism | Notes |
|----------|-----------|-------|
| `open_gripper()` | 160 steps of `POSITION_CONTROL` toward 0.04 m per finger (force 200); prints a stall warning if either finger ends short of 0.038 m | Motor-driven release (#P1, 2026-08-20). The audit-#81 teleport existed because the weld pinned the object between the pads and the motors lost that fight; with the weld gone the pads withdraw normal to the contact faces and plain position control reaches max. |
| `close_gripper(robot_id, gui=False, target_finger_pos=0.01, force=60)` | 60 steps of `POSITION_CONTROL` toward `target_finger_pos` per finger | #P1: now the load path. `execute_pick` passes `cube_half_width - 3 mm`; the pads stop at the surface and keep pressing at up to 60 N (raised from 40 N on 2026-08-21 after field transit slips; still inside the real Panda's 70 N continuous envelope). Motor targets persist across simulation steps, so the squeeze stays active through transport, and pad friction (`lateralFriction` 1.2, set at robot load) carries the object. |

The Panda's maximum finger opening is 0.08 m (0.04 m per finger). The fingers **spawn closed** (`panda.urdf` prismatic joints have `lower=0.0` and `loadURDF` zeroes every joint), so `_setup_scene` resets them to 0.04 on both clients right after robot load (#P1 F1, 2026-08-20) -- without this, the episode's first descent ground the closed fingertips into the object top and grip verification passed on a phantom hold. Since #P1 the grip is a genuine friction pinch verified by contact **and aperture**: both pads must touch *and* each finger must sit within ~6 mm of the object's half-width (F1 -- link identity alone cannot distinguish a pinch from fingertips standing on the object top), else `execute_pick` reopens and replans. `solve_ik()` additionally FK-verifies every solution and rejects poses more than 10 mm from the Cartesian target (with F4's self-seeded refinement), as does the stream-side `_pybullet_ik()` -- see [Design Decisions](Design_Decisions).

---

**See Also:**
- [Planning System](Planning_System) -- How streams are connected to the PDDLStream planner.
- [Execution Pipeline](Execution_Pipeline) -- How `solve_ik()`, `move_robot_smooth()`, and the gripper functions are used during action execution.
- [Core Data Structures](Core_Data_Structures) -- `RobotConfig`, `Trajectory`, `Grasp`.
- [PDDL Domain Reference](PDDL_Domain_Reference) -- The PDDL stream declarations these generators implement.
- [Design Decisions](Design_Decisions) -- Friction-based grasping (#P1) and its history.

---

[Back to Home](Home)
