[Back to Home](Home)

# Robot Control and Streams

## Overview

This page documents the low-level robot control utilities and the PDDLStream stream generators that bridge symbolic planning with physical geometry. The robot control layer (`acting/robot_utils.py`) provides Franka Panda constants and a robot model resolved by name, inverse kinematics, collision checking, motor actuation (including the tactile gripper close), and the wrist-camera mount. The stream layer (`planning/streams.py`) wraps these into lazy generators that PDDLStream calls during planning to produce grasps, IK solutions, and collision-free trajectories.

Four streams exist, declared in `pddl/stream.pddl`: `sample-grasp`, `compute-kin`, `compute-stack-kin`, and `plan-motion`. The `boxel_fits` facts and the look facts are static init facts computed in `_build_init`, not streams: `_facts_boxel_fits` builds the first, and the look-fact builders build the second (`_look_facts` for `--look boxel`, the default, and `_look_facts_centred` for `--look centred`). `_facts_m8` builds M8's observation-configuration facts only in a run without a look, which the command line cannot start (`--look` has no `off`). The streams run against the plan client, a DIRECT-mode PyBullet world that mirrors the scene (see "The Planning World" under Motion Planning); the executor calls the `robot_utils` functions on the executing client.

M8, M9 and M10 name the model tweaks described in [Planning System](Planning_System); `--m8`, `--m9` and `--m10` switch them, `--pick-aperture-from-pose` switches M8's aperture rule, and all four default to `on`.

Four pick fixes act on the fitted pose of a body and reach this page's sampler, kin stream and `execute_pick`: A (`--grasp-width-outline`: the pinch is sized on the body outline, `top` sizes it on the top 16.25 mm that the pads can touch), B (`--grasp-fit-first`), C (`--grasp-aim-fitted`: the reach check and the pick aim at the fitted centre) and D (`--fitted-size-uncapped`). With `--m9 on`, A defaults to `top` and C to `on`; B and D default to `off`. With `--m9 off`, A and C default to `off` as well, and asking for A, B or C is refused (B also needs `--m8 on`); D needs neither switch.

---

## Franka Panda Constants

**Module:** `acting/robot_utils.py`

Panda-specific values are defined once in `acting/robot_utils.py` and imported by all consumers. The joint and link indices describe pybullet_data's `franka_panda/panda.urdf`, the robot of our scenes. Runtime code does not index the Panda with them: it reads the robot model below, which resolves the indices by name.

| Constant | Value | Explanation |
|----------|-------|-------------|
| `ARM_JOINT_INDICES` | `[0, 1, 2, 3, 4, 5, 6]` | The 7 revolute joints of the Panda arm in pybullet_data's URDF. |
| `FINGER_JOINTS` | `[9, 10]` | The two parallel-jaw gripper finger joints in that URDF. |
| `END_EFFECTOR_LINK` | `11` | PyBullet link index of `panda_grasptarget` in that URDF. |
| `JOINT_LIMITS_LOW` | `[-2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973]` | Lower joint limits (radians). |
| `JOINT_LIMITS_HIGH` | `[2.8973, 1.7628, 2.8973, -0.0698, 2.8973, 3.7525, 2.8973]` | Upper joint limits (radians). |
| `JOINT_RANGES` | `HIGH - LOW` | Per-joint range, for IK null-space parameters. |
| `REST_POSES` | `[0, -0.785, 0, -2.356, 0, 1.571, 0.785]` | Rest pose: arm folded clear of the workspace. The default IK seed. It is `q_home` with `--eye fixed` and for a caller that names neither an eye nor home joints; with `--eye arm` (the default) `q_home` is the arm camera's start configuration (`arm_eye.TABLE_START_JOINTS` on our table). |
| `JOINT_VELOCITY_LIMITS` | `[2.175, 2.175, 2.175, 2.175, 2.610, 2.610, 2.610]` | Datasheet joint velocity limits (rad/s). They bound the interpolation schedule of `move_robot_smooth`. |
| `SIM_TIMESTEP` | `1/240` s | PyBullet's default fixed timestep, which converts a joint-space distance into a step count. |
| `SOLVER_ITERATIONS` | `200` | Contact-solver iterations per step on the executing world when the `solver_iters` slip fix is on (PyBullet's default is 50). Applied by `boxel_env` to our own world (again after every `reset`) and by the bridge's `d9_setup` to TAMPURA's. |
| `FORCE_HOLD_REACH`, `FORCE_HOLD_BUDGET_N` | `0.004` m, `10.0` N | The force hold of the `force_hold` slip fix: the finger target sits 4 mm inside the measured width, with 10 N of motor force per finger. |
| `FINGER_GEAR_RATIO`, `FINGER_GEAR_ERP`, `FINGER_GEAR_MAX_FORCE` | `-1.0`, `0.1`, `50.0` N | The `JOINT_GEAR` constraint that couples the two finger joints under `force_hold`. |

`_PANDA_IGNORED_SELF_PAIRS` lists the adjacent link pairs of that URDF that always touch (excluded from self-collision detection), and `_PANDA_GRIPPER_LINKS` lists its gripper link indices (6 to 11). Both feed `PANDA_PYBULLET_DATA` below.

### Robot Model by Name

`resolve_robot_model(robot_id, physics_client)` finds the arm joints (`panda_joint1` to `panda_joint7`), the finger joints (`panda_finger_joint1`, `panda_finger_joint2`), the end-effector link (`panda_grasptarget`), the wrist link (`panda_link7`), and the hand link (`panda_hand`) by name and returns a frozen `RobotModel`:

| Field | Meaning |
|-------|---------|
| `arm_joints` | The 7 arm joint indices, in arm order. |
| `finger_joints` | The two finger joint indices. |
| `ee_link` | The `panda_grasptarget` link index. |
| `gripper_links` | The wrist link and every link below it. |
| `ignored_self_pairs` | Every parent-child link pair plus every pair of the hand's child links. |
| `finger_limits` | Each finger joint's (lower, upper) limit from the joint info. |

The environment installs the model with `use_robot_model()` when it loads or adopts the robot, and every index consumer reads `robot_model()` at call time: the collision checks, both IK solvers, the actuation functions, the executor, the observation-configuration code, and the world eye. `arm_observers` (`test_full_pipeline.py`) hands the same indices to telemetry. `arm_joint_positions(robot_id)` reads the seven arm angles in arm order. When the environment adopts an existing world, it requires the executing robot and its plan-client twin to resolve to the same model.

pybullet_data's Panda resolves to `PANDA_PYBULLET_DATA` (arm joints 0 to 6, fingers 9 and 10, end effector 11, gripper links 6 to 11, and the ignored pairs of `_PANDA_IGNORED_SELF_PAIRS` plus the pair (8, 11) of the hand and `panda_grasptarget`, which has no collision shape); the environment asserts this when it loads that robot. TAMPURA's find_dice Panda carries a tool tip, a camera frame, and an extra hand link, so the same names resolve to fingers 12 and 13, end effector 14, and gripper links 6 to 14.

### Wrist Camera

`acting/robot_utils.py` declares the wrist camera as a rigid mount on `panda_hand`, as TAMPURA's Panda carries it (its `camera_frame` joint): `WRIST_CAMERA_XYZ` and `WRIST_CAMERA_RPY` give the hand-to-camera transform, and the intrinsics are 640 x 480 pixels, a vertical field of view of 2 atan(240 / 525) (about 49.1 degrees), near 0.02 m, far 5.0 m. Our Panda has no such link, so both robots use this one declared mount. `wrist_camera_pose(robot_id, physics_client)` is the hand's forward kinematics times the mount (proprioception, never a simulator object read), and `wrist_camera_matrices(camera_pose)` returns the view and projection matrices with the optical axis along +z and image up along -y (a world-z up vector is degenerate for a straight-down camera). `observe_views.wrist_observation` uses them for the look's render in the executing world (and for the `observe` action of a run without a look), `observe_views.wrist_render` for the plan twin's test renders of the look's viewpoints (`LookViews`), and `ObserveViews.look_configs` for its frame test; see [Look and Arm Camera](Look_and_Arm_Camera) and [Execution Pipeline](Execution_Pipeline).

**Aimed poses.** `observe_views.look_at_pose(position, target, yaw)` builds the camera pose at `position` with its optical axis through `target`, rolled so that the image's x axis follows the world direction `(cos yaw, sin yaw, 0)` made perpendicular to the axis; straight over the target it is the straight-down look pose. `observe_views.look_candidates(standoffs, offsets, yaws, azimuths)` lists the poses a look tries as `(standoff, offset, azimuth, yaw)`, standoffs outermost: an offset of 0 is straight over the box centre, a larger offset places the camera that far horizontally from the centre, toward the robot base (`azimuth` 0) or to either side (`azimuth` +/- pi/2), aimed at the centre. `ObserveViews.look_configs` runs IK for the hand at each pose (`solve_ik` with the hand pose from the declared mount), checks the configuration for collisions in the plan twin, then requires the whole box inside the image with `LOOK_IMAGE_MARGIN_PX` = 8 px to spare and no lattice point hidden by another body or by the fingers; `last_look_notes` records the verdict of every pose (`removed`, `no_ik`, `collision`, `frame`, `blocked`, `ok`). The default tuples, `LOOK_STANDOFFS` = (0.20, 0.30) m over the top of the box, `LOOK_OFFSETS` = (0.0,) and `LOOK_WRIST_YAWS` = (0, pi / 2), give the straight-down looks. The look configurations are static init facts from the plan twin, not streams; `stream.pddl` is unchanged by the look domains. With `--eye arm` (the default; it needs `--look boxel` or `--look centred`) the same wrist pose, the hand's forward kinematics times the declared mount, is the pose of the overview camera too (`arm_eye.start_camera`): every image of the run is the arm camera's, where the arm stands. With `--eye fixed` the table's fixed camera is the run's only camera and the wrist camera renders nothing. The look action, its view selection and the arm camera as the robot's eye are described in [Look and Arm Camera](Look_and_Arm_Camera).

---

## Inverse Kinematics

### `solve_ik()` (`acting/robot_utils.py`)

The execution-side IK solver. The executor uses it for the contact and lift waypoints of pick, place, and stack and for the pick's horizontal re-aim; `compute_kin_solution` uses it to check that a certified approach has a reachable contact pose; `ObserveViews` uses it for the wrist look and retract configurations.

```python
solve_ik(robot_id, target_pos, target_orn=None, physics_client=0, seed=None)
```

**Algorithm:**

1. Save the robot's current arm joint state.
2. Reset the arm joints to `seed` (or `REST_POSES` if `seed is None`) for a consistent IK seed. With a seed the solution stays in the IK branch the seed lives in: the executor seeds its contact solves with the planner's configuration, so the lowering never snaps to a different branch.
3. Call `p.calculateInverseKinematics()` with the null-space parameters (`lowerLimits`, `upperLimits`, `jointRanges`, and `restPoses` set to the seed), `maxNumIterations=100`, `residualThreshold=1e-4`.
4. Reject a result more than 0.1 rad beyond a joint limit; clip the rest to the limits.
5. **FK-verify with refinement:** set the candidate joints, read the end-effector pose with `computeForwardKinematics=True`, and accept only a solution within **10 mm** of the Cartesian target and within `IK_ORN_TOL_DEG` = **10 degrees** of the requested orientation (a yawed grasp that is right in position but not in rotation would pass planning and fail the physical descent). If the candidate misses the gate, re-invoke the solver seeded from its own output (up to 2 refinement rounds) before rejecting: PyBullet's iterative IK routinely stalls 15 to 25 mm short near the workspace boundary, and restarts recover convergence when the pose is reachable.
6. Restore the original joint state; return a 7-element array of joint angles, or `None` on failure.

The default orientation is gripper-straight-down (`p.getQuaternionFromEuler([0, pi, 0])`); a yawed grasp passes `[0, pi, yaw]`. The call is wrapped in a `RenderingLock`. The stream-side `_pybullet_ik()` (`planning/streams.py`) applies the identical position gate, orientation gate, and refinement, so planning certifies at execution standard.

### Multi-Seed IK in Streams

`compute_kin_solution()` and `compute_stack_kin_solution()` call IK with **8 seeds** (`IK_NUM_SEEDS = 8`) to explore different IK local minima. Each seed is `REST_POSES` plus a row of `_IK_SEED_OFFSETS`, clipped to the joint limits: row 0 is zero, rows 1 and 2 push every joint by +0.4 and -0.4 rad, and rows 3 to 7 are hand-tuned perturbation vectors (no entry beyond 0.8 rad). Each seed can produce a different joint solution for the same end-effector target, giving the planner more options to find a collision-free configuration. Duplicate solutions (rounded to 3 decimal places) are discarded.

---

## Collision Checking

### `is_config_collision_free()` (`acting/robot_utils.py`)

Checks whether a given arm configuration collides with the environment.

```python
is_config_collision_free(
    robot_id, joint_positions, physics_client=0,
    ignored_bodies=None, allow_gripper_collisions=False,
    log_collisions=True, held_body_ids=None, held_body_ee_offset=None,
) -> bool
```

**Algorithm:**

1. Save the robot's joint state; set the arm joints to the query configuration.
2. Optionally reposition held bodies to `ee_pos - held_body_ee_offset` in the **world frame** (the inverse of `compute_kin`'s `target = centre + grasp.position`), keeping each body's own orientation: the top-down friction grasp carries the body essentially upright, while the flange quaternion would tip the tested box onto its side. Without an offset the body is placed at the end-effector position.
3. Call `p.performCollisionDetection()` and `p.getContactPoints(bodyA=robot_id)`.
4. Filter out: the robot model's `ignored_self_pairs`, contacts of the base link (-1), contacts with `ignored_bodies`, and, if `allow_gripper_collisions=True`, contacts of the gripper links.
5. Also check each held body's contacts against the environment (contacts with the robot and with `ignored_bodies` are skipped).
6. Restore the joint state and the held bodies' poses; return `True` if no disallowed contacts remain.

> **The gripper exemption is blanket, and that has a cost.** `allow_gripper_collisions` exists because at a grasp the fingers must legitimately sit in clutter, but it exempts the gripper links against *every* body rather than only the one being grasped and its support, so a finger sweeping a neighbour is certified collision-free by construction. A stricter rule, exempting finger contacts only with the grasp target and its support and checking them strictly against everything else, is not implemented: it would reject approaches the blanket rule accepts, so it needs its own A/B.
>
> The exemption is not what breaks tall stacks. A height-4 trace shows the tower dying at the fourth-level placement: the gripper-held cube, still descending at about 0.7 m/s, reaches the top of the three-cube stack, which goes from upright to flat in roughly 0.28 s with all three cubes tilting in lockstep. What rams the tower is the object being carried rather than a link, which is why the arm's own collision checking never sees it: the executed descent is a straight drop to the release height at transit speed, and the cargo's swept volume during that drop is not what `plan_motion` certified. A contact-terminated placement, approaching the support slowly and stopping on contact the way the grasp does, is the open remedy.
### `is_path_collision_free()` (`acting/robot_utils.py`)

```python
is_path_collision_free(
    robot_id, q_start, q_end, physics_client=0, n_checks=8,
    ignored_bodies=None, allow_gripper_collisions=False,
    held_body_ids=None, held_body_ee_offset=None,
    strict_gripper_interior=False,
    max_step_rad=PATH_CHECK_MAX_STEP_RAD, max_samples=PATH_CHECK_MAX_SAMPLES,
) -> bool
```

Samples configurations along the linear interpolation between two configs, endpoints included, and runs `is_config_collision_free()` on each. Returns `True` only if every sample passes.

With `strict_gripper_interior=True` (set by `plan_motion` for pick and place paths), the gripper-collision exemption applies only to samples in the first and last 20% of the path: the endpoints may sit in clutter, but the transit interior checks the fingers strictly, so an open-finger sweep through a tall occluder is rejected.

**The sample count can be a resolution rather than a constant.** When `max_step_rad` is positive, `n_checks` becomes a floor and the count is raised until consecutive samples are at most that far apart in every joint, capped at `max_samples` (`PATH_CHECK_MAX_SAMPLES` = 128). The coarse `n_checks` spread is tested first, so a plainly blocked edge rejects within the first 8 evaluations. The function's own default is the finer resolution `PATH_CHECK_MAX_STEP_RAD` = `0.2 / 7` rad (about 0.0286, exactly what an RRT edge already gets: `RRT_STEP_SIZE` over `RRT_EDGE_CHECKS - 1` gaps), but `BoxelStreams` passes its `path_check_step`, which is `0.0`, so every planner check takes the fixed 8 samples whatever the edge's length. `--path-check-step 0.0286` turns the finer check on, and `0` selects the fixed count explicitly.

Eight samples cannot certify an arbitrarily long edge. A direct-path edge covering 63 cm of end-effector travel, sampled 8 times, has samples 9.1 cm apart, wider than a 3.3 cm cargo, so a bystander standing between two samples is never tested. RRT edges are unaffected (each is capped at 0.2 rad and already sits at 8 samples); the edges that gain samples are the direct path and the smoother's replacement edges, which are what actually gets executed. In the traced case the toppled bystander's own contact list named the carried cargo, never an arm link.

The finer check is the sounder test on paper, and the default is the measured one: across 43 runs per configuration on two goal types, the fixed count produced 5 bystander events and none above 50 mm, while the resolution check produced 12, including five shoves of 106 to 187 mm, at identical success and planning time. The mechanism by which a stricter test yields worse physical outcomes is not established; the direct-path rejection rate moves only from 5.0% to 7.5%.

**The smoother is held to the direct check's rule.** `_smooth_path` certifies a shortcut under exactly the rule the direct path had to pass, `strict_gripper_interior` included. A shortcut that fails the direct check's own rule is not a shortcut: a smoother that certified with the gripper relaxed could hand back the very straight line the direct check rejects (an RRT path of 12 waypoints smoothed to 2 waypoints is exactly that line).

One residual is counted but not rejected. The RRT tree is grown with the relaxed rule applied per edge, and "the first and last 20% of the path" means nothing inside a 0.2 rad step, so an unsmoothed RRT path's interior waypoints are certified more permissively than a direct path would be. Rejecting them would strand the planner at pick and place poses where the fingers genuinely sit in clutter. With `--path-check-diag`, when a pick or place move ends in an RRT path of more than two waypoints, `plan_motion` counts the interior segments of that path that pass only with the gripper relaxed (deciding relaxation by where a segment sits along the whole path, not within itself) and, when the count is not zero, logs `n of m interior segment(s) of the executed path pass only with the gripper relaxed`. The count is off by default because it costs a strict check per interior segment of every trajectory the stream yields, and most yielded trajectories are never executed.

### `detect_execution_collisions()` (`acting/robot_utils.py`)

```python
detect_execution_collisions(robot_id, physics_client=0, held_body_id=None,
                            support_body_ids=frozenset(), label="",
                            body_names=None) -> list
```

The execution-time counterpart: it checks the live simulation state, with no joint save and restore and no body repositioning, because the held object rides in the friction pinch where physics put it. It collects robot-link contacts (self-contacts outside the model's ignored pairs, and contacts with bodies other than the supports and the held body; the base link is skipped) and held-body contacts with anything except the robot and the supports, prints each as `*** COLLISION [label]: ... ***`, logs a warning, and returns the list. `do_move` and `do_pick` (`test_full_pipeline.py`) call it after every move and pick. It reports; it does not stop the action. What drives a replan after a physical disturbance is the world-integrity check, which reconciles one render against the belief (see [Execution Pipeline](Execution_Pipeline)).

---

## Motion Planning

### `plan_motion()` (`planning/streams.py`)

The PDDLStream stream generator for collision-free trajectories. It validates both endpoints, then tries two strategies in order:

```mermaid
flowchart TD
    A["Receive q1, q2"] --> B{"Both endpoints collision-free?"}
    B -->|No| C["Yield nothing (stream failure)"]
    B -->|Yes| D{"Direct path collision-free?"}
    D -->|Yes| E["Yield 10-waypoint linear trajectory"]
    D -->|No| F["Run RRT-Connect"]
    F --> G{"Path found?"}
    G -->|Yes| H["Smooth path; yield trajectory"]
    G -->|No| I["Yield nothing (stream failure)"]
```

A `BoxelStreams` without a robot id raises a `ValueError` at construction. The no-robot branch at the top of `plan_motion` (a linear trajectory without checks) is a guard the pipeline does not reach.

**Endpoint check:** both `q1` and `q2` must pass `is_config_collision_free()`, with the gripper exemption on for pick and place moves. A config in collision logs a warning and the stream yields nothing.

**Tier 1, direct path:** check the straight line `q1 -> q2` with `is_path_collision_free()` (`strict_gripper_interior` on for pick and place moves, `n_checks = RRT_EDGE_CHECKS`, `max_step_rad = path_check_step`; see the resolution note above). If clear, yield a 10-waypoint linear trajectory. A direct path rejected here falls through to RRT, which routes around or over the obstacle.

**Tier 2, RRT-Connect** (Kuffner & LaValle, 2000), followed by shortcut smoothing:

| Parameter | Value | Explanation |
|-----------|-------|-------------|
| `RRT_MAX_ITERATIONS` | 2000 | Maximum tree-expansion iterations. |
| `RRT_STEP_SIZE` | 0.2 rad | Maximum per-joint step per extension. |
| `RRT_GOAL_BIAS` | 0.05 | Probability of aiming at the other tree's root instead of a random configuration. |
| `RRT_EDGE_CHECKS` | 8 | Collision samples per edge (the floor of the count when the finer path check is on). |
| `RRT_CONNECT_ATTEMPTS` | 50 | Maximum extensions in one connect phase. |
| `SMOOTH_ATTEMPTS` | 75 | Random shortcut-smoothing attempts. |

Smoothing picks two non-adjacent waypoints per attempt and replaces the segment between them with a direct edge if that edge passes the direct check's rule.

**Collision exclusions:** `plan_motion()` unions both endpoints' `ignored_body_ids`. When either endpoint carries any (a pick, place, or stack configuration), the move is a pick/place move: it also ignores `support_body_ids` (the Panda is mounted on the table, so its lower links overlap the table geometry) and relaxes the gripper rule at the endpoints. When either endpoint carries explicit `held_body_ids` (set for stacking), those identify the truly held object; otherwise the intersection of the endpoints' ignored sets is used as a fallback. The held body's offset from the end effector comes from whichever endpoint carries a `grasp_ee_offset`.

### The Planning World

`BoxelStreams` is built over the plan client, a DIRECT-mode PyBullet world that mirrors the scene, so planning never moves the visible arm. Before every plan `plan_or_stop` calls `env.sync_to_plan_client(held_body_id, registry)`, which:

- copies every joint state of the robot, fingers included, from the executing robot (proprioception);
- poses the plane, the table, and the tray at their true poses (static bodies known at design time);
- poses every other body at the centre of its registry boxel, the perception estimate, upright. A body whose belief holds a fitted yaw and a square footprint stands turned about the vertical by that yaw (`believed_orientation`, switched by `BoxelTestEnv.PLAN_TWIN_YAW`: `True` on our own table, `False` in the TAMPURA bridge), so the motion check meets its corners where the belief puts them. Under `--grid-scope cells` the body in the plan client is a box of the object's depth points (`_depth_twin`) instead of its true model, and it stands upright;
- parks a body with no boxel at (5, 5, -5), because the planner cannot avoid what the robot does not know is there (a motion that hits it is a physical failure the world-integrity check reports);
- places the held body at the end effector.

The same sync runs inside a plan whenever the world-integrity check after an action (`_integrity_after`, `test_full_pipeline.py`) changes the belief or registers a body, so the next motion re-solve already avoids it. `execute_place` and `execute_stack` mirror the released body into the plan client at the release observation's centre, or at the intended destination when the camera does not see it. At execution time `do_move` calls `plan_motion` again from the arm's read-back configuration when it differs from the trajectory's first waypoint by more than 0.01 rad (Euclidean norm over the joints), and always while holding with the held-cargo option (see the last section), so the executed path starts where the arm is.

---

## Grasp Sampling

### `sample_grasp()` (`planning/streams.py`)

The PDDLStream stream generator for grasp poses.

```python
BoxelStreams.sample_grasp(obj_id) -> Iterator[Tuple[Grasp]]   # yields (grasp,)
```

It offers top-down grasps over the object's **estimated box**: the registry boxel, which is perception's estimate. An object without a boxel (a pre-sense target) takes the `NOMINAL_HIDDEN_EXTENTS` class prior, a 4 cm cube. A grasp is a pair of a wrist yaw and an approach clearance:

- **Yaw and span.** The orientation is `p.getQuaternionFromEuler([0, pi, yaw])`, the gripper pointing straight down. The yaw selects the pinch axis (`robot_utils.pinch_axis`: world y at yaw 0, world x at yaw pi/2), and the pinch span is the box's extent along it. A span above `GRASP_MAX_SPAN` = 0.076 m is not offered (the Panda opens 0.04 m per finger, with 2 mm of descent clearance per side). A near-square footprint (extents within `GRASP_SQUARE_TOL` = 5 mm) gets one yaw, 0, pinching its longer side; a rectangular footprint gets both yaws, the shorter span first because it leaves more descent clearance.
- **Fitted yaw (M9).** With M9 on (`--m9`, default on) and a boxel that carries a valid fitted yaw and fused extents, the candidates come from `pose_belief.fitted_grasp_candidates` instead: at the object's yaw the pads pinch across it (span = its second extent), a quarter turn later along it (span = its first), each yaw reduced to the smallest wrist rotation of its class, and a near-square body gets one. Each span is the wider of the fitted rectangle and the registry box along the pads, because the top face the rectangle is fitted to can be narrower than the body where the pads close (the base of an upturned cup). With pick fix A on (`--grasp-width-outline`, default `top` with `--m9 on`) and a body outline held for the object (`pose_belief.body_hull`), each span is instead twice the outline's largest distance from the fitted centre along the pads (the pads close about the aim point, so each must clear the farther side), and the box is not read; `top` takes the outline of the pixels in the top 16.25 mm of the body only, the band the pads can touch. Without a valid fitted yaw the AABB candidates above apply.
- **Wrist twin (`grasp_wrist_home`).** With the slip fix on (a default, see **Slip fixes** in [Execution Pipeline](Execution_Pipeline)) and a believed box for the object, each candidate `(yaw, span)` becomes `(yaw or yaw + pi, span)`, whichever puts joint 7 nearer its home value (`_prefer_wrist_home`, `pose_belief.wrist_home_twin`). The twin is the same pinch with the pads swapped, so spans, count and order stay as they were. Joint 7 of a top-down hand follows from the yaw and the target's bearing from the robot base, `bearing - yaw + 5 pi / 4` (`pose_belief.wrist_joint7_top_down`), clipped at the joint limit where the IK would clip it; the twin is taken only when it is nearer home by more than twice `WRIST_HOME_TIE_BAND` (5 degrees). The home value is read from the planner's home configuration. Without it the plain yaw puts the wrist half a turn from home, and the carry home unwinds it while the pads hold the body. An object without a believed box keeps its yaws.
- **Clearance.** Each surviving yaw is offered at `_GRASP_Z_OFFSETS = [0.10, 0.06]` m above the boxel centre, in that order; the grasp position is `[0, 0, z_offset]` relative to the boxel centre. 0.10 m is the validated clearance. 0.06 m is the lower alternative for targets at the Panda's reach margin (the fourth level of a stack), where IK at +0.10 converges no closer than about 18 mm and the 10 mm FK gate rejects every seed. A 2 cm clearance would park the wrist in the camera-to-shadow ray cone, so the arm itself would block the view of the region it is about to sense; 0.06 m stays out of it.
- **Altitude gate.** An offset below the box's half-height + 1 cm is never offered: it would park the grasp frame *inside* the block, and the approach swing then clips it with the open fingers (the kin stream cannot catch this, because the pick target is an ignored body). The gate uses belief geometry (the estimated box); an object without a boxel keeps every offset.

An object therefore gets at most two yaws times two clearances. If none fits, the stream logs the box and the pinch limit and yields nothing.

**Pick giveup:** `BoxelStreams.ungraspable_objects` is a persistent set (one `BoxelStreams` per `PDDLStreamPlanner`, which lives for the episode). After the dispatcher's 3-strike counter trips for an object (three failed picks, or three losses in transit), it is added here and `sample_grasp` yields nothing for it: the planner cannot ground a `pick` for it and either routes around the object or reports no plan (exit reason `pick_giveup` when a goal-critical object was withdrawn). The giveup is not absorbing: `plan_or_stop` checks the withdrawn objects before it calls the planner, and from the fourth plan after the giveup the object leaves the set again, its pick and transit strikes cleared, so the grasp stream offers it for another three attempts. This comeback happens at most twice per object, so a truly ungraspable object still ends in a bounded giveup.

**Limitation:** only top-down grasps are generated, with no side or angled approaches. Without a fitted yaw, a box that grew because the object yawed on the table can exceed the span on both axes and get no grasp at all; the pick-giveup path covers that case. See [Known Issues and Roadmap](Known_Issues_and_Roadmap).

---

## Kinematic Solutions

### `compute_kin_solution()` (`planning/streams.py`)

The PDDLStream stream generator for IK solutions to grasp an object **at a boxel** (used by `pick` and `place`).

```python
BoxelStreams.compute_kin_solution(obj_id, boxel_id, grasp) -> Iterator[Tuple[RobotConfig]]   # yields (config,)
```

It certifies `(Config ?q)`, `(kin_solution ?o ?b ?g ?q)`, and `(config_for_boxel ?q ?b)`. It looks up the boxel and computes the end-effector target `place_centre(obj, boxel) + grasp.position`, then runs the 8-seed IK loop. `place_centre` is the boxel's centre, except that a free cell lower than the object is raised to the object's resting centre on the cell's floor (a free cell fits an object by its base, see `test_boxel_fits`), so the centre of a low cell does not drive a tall body into the table. Two cases change the boxel or the aim first. Under `--grid-scope cells`, when the object stands in the named cell (`occupied_by`), the pick is computed from the object's own record exactly as a pick at an object's boxel is elsewhere; the certified facts keep the cell's name. With pick fix C on (`--grasp-aim-fitted`, default `on` with `--m9 on`), a pick at the object's own boxel is aimed at the fitted centre (`pose_belief.pick_aim_xy`), the point `execute_pick` aims at, instead of the box centre. Each successful solution becomes a `RobotConfig` named `q_kin_<obj>_<n>`, carrying `ignored_body_ids = {grasped object's body ID}` and `grasp_ee_offset = grasp.position`. No collision checking happens here: `plan_motion()` does it lazily, reading `ignored_body_ids` to exclude the grasped object. The stream yields nothing, at once, for the goal configuration's pseudo-boxel `home` (`HOME_PSEUDO_BOXEL`, which holds no object and admits no placement), for the view pseudo-boxels of the observation and look configurations (`view_boxel_ids`, counted in `view_kin_skips`), and for a boxel missing from the registry (which is logged loudly, because the init facts named a region that does not exist).

**Reach gate:** before the IK loop, `ee_reachable(target)` turns away any end-effector target outside the reach envelope (except a shadow region's, which can be re-aimed, see below): farther than `reach_limit_m` (default `REACH_LIMIT_M` = **0.80 m**) horizontally from the Panda's base, or farther than `reach_sphere_r_m` (default `REACH_SPHERE_R_M` = **0.815 m**) from the point above the base's xy at world height `REACH_SPHERE_CENTER_Z_WORLD` = 0.066 m. The reach shrinks with height, which is why a flat limit alone is not enough: the top-down IK envelope, measured on an empty table with the real 8-seed FK-gated IK, is a sphere of radius about 0.823 m about that point (horizontal reach 0.765 m at 4.5 cm above the table, 0.680 m at 20 cm, 0.604 m at 30 cm), and the gate sits 8 mm inside the measured boundary. Free-space placement candidates span the whole table, and each unreachable one would otherwise burn all 8 seeds, each with a full refinement, in every adaptive-search round. `set_reach(limit_m, sphere_center_z_world, sphere_r_m)` replaces the envelope for another robot mounting.

**Region reach aim.** A shadow region is where a hidden object may lie, and its centre is one hypothesis of where the pick goes. When the centre fails `ee_reachable` and the boxel is a shadow, `region_reach_aim(obj_id, boxel, grasp)` looks for a reachable part: it tiles the region's xy footprint with a `REGION_AIM_GRID` x `REGION_AIM_GRID` lattice (9 x 9), inset by half the object's footprint where the region is wider than the object (an object without a boxel uses half of `NOMINAL_HIDDEN_EXTENTS_MIN`, the class lower bound), tests every lattice point with `ee_reachable` at the pick height (the boxel centre's z plus the grasp offset), and returns the centroid of the reachable points, or the reachable point nearest to it if rounding puts the centroid outside the envelope. It returns `None` when no lattice point is reachable and for every boxel that is not a shadow, so place destinations (free space) and known objects keep the refusal. `compute_kin_solution` then aims the IK at that xy, counts the call in `region_aim_shifts`, and prints the aim once per object, region and aim. A reachable centre never takes this branch.

**Placement-candidate gate:** `_facts_boxel_fits` (called by `_build_init()`) applies the same envelope to the `(boxel_fits obj free)` PLACE candidates. A free boxel is offered for an object only if its centre lies within `reach_limit_m` horizontally of the base and the end-effector target the kin stream would aim at (`place_centre` plus the lowest offset in `_GRASP_Z_OFFSETS` that clears the object's half-height + 1 cm) passes `ee_reachable`. Without the gate, the symbolic search could commit a plan to an unreachable placement and lose the whole search round when the binding fails; with it, unreachable placements never enter the search space. Shadow fits stay un-gated: hideability is not a reach property. Under `--grid-scope cells` (the full grid, and voxbox with `--grid-merge on`) the same reach test applies per anchor, a free cell of the table layer or, with `--grid-merge on`, a merged free boxel that stands on the table, and the fit is decided by `uniform_grid.place_cells`: the object's box put down on that anchor must stay inside the lattice and meet only seen cells, and each table cell under it is emitted as a `(place_covers ?o ?b ?c)` fact. See [Planning System](Planning_System).

**Contact-pose check:** the executor does not lower to the certified approach pose; it solves a contact pose below it with `solve_ik` seeded from the approach configuration. For every distinct approach configuration the IK seeds produce, `compute_kin_solution` runs the same solve and does not certify a configuration whose contact pose has no IK (counted in `contact_ik_rejects`), so the planner never commits to a pick or place that the arm then aborts with the object already in hand. `contact_target(obj_id, boxel, grasp, aim_xy=None)` is the executor's rule: the boxel's centre (or `aim_xy`, when the kin stream aimed at a region's reachable part; with pick fix C on, a pick at the object's own boxel aims at the fitted centre) plus the grasp's xy offset, at `z = max(top - CONTACT_TOP_CLEARANCE, surface + contact_floor)`. At a pick (the object's own boxel) the top is the registry box's top; at a place, or a pick out of a region, it is the destination's surface plus the object's height (a pre-sense target without a box takes the class prior). The surface is the destination boxel's `surface_z`, else the object's, else `surface_z_default`. `CONTACT_TOP_CLEARANCE` is 5 mm. `contact_floor` is 13.25 mm as a class default, and `build_planner` (`planning/planner_setup.py`) sets it from `execution.pick_contact_floor`, the same floor the executor uses: the scene's own floor when it declares one (find_dice: 13.2 mm), else the run's `--pick-floor-mm`, which defaults to 13.25 mm, the fingertips' reach below the grasp point (11.25 mm) plus 2 mm (`--pick-floor-mm 35` sets a 35 mm floor). `build_planner` also sets `surface_z_default`, the table height, from the scene.

`over_region_facts()` in `planning/pddlstream_planner.py` also calls `sample_grasp` and `compute_kin_solution` directly when `_facts_m8` builds the init of a run without a look (M8 on and `--sense-over-region` on, both default on): for a target and a shadow region it takes the first grasp and the first configuration the streams would yield for the pick over that region, and when the eye's view of the region stays clear with the arm there, emits them as static facts so a plan can move there, sense, and pick without moving again. `--look` takes `boxel` (the default), `centred` or `on`, never `off`, and `_facts_m8` skips its observation configurations in a look run, so a command-line run does not reach this fold. The look's own viewpoints (`LookViews`, the default `--look boxel`) take `ee_reachable` as their reach test and `solve_ik` for the hand, and are likewise static facts. See [Planning System](Planning_System) and [Look and Arm Camera](Look_and_Arm_Camera).

### `compute_stack_kin_solution()` (`planning/streams.py`)

The PDDLStream stream generator for IK solutions to **stack one object on another** (used by `stack`).

```python
BoxelStreams.compute_stack_kin_solution(obj_id, on_obj_id, grasp) -> Iterator[Tuple[RobotConfig]]   # yields (config,)
```

It certifies `(Config ?q)`, `(stack_kin ?o ?on_obj ?g ?q)`, and `(config_for_boxel ?q ?on_obj)`, so the preceding move can deliver the arm to the support's object boxel. It derives the end-effector target from the support object's **registry boxel** top (the perception estimate, kept fresh by `refresh_object_aabbs`) plus the held object's half-height: `ee_target.xy = support centre xy + grasp.position[:2]`, `ee_target.z = support top z + held half-height + grasp.position[2]`. The held half-height comes from the held object's registry boxel, or from the `NOMINAL_HIDDEN_EXTENTS` class prior for a pre-sense hidden target; a support with no boxel yields nothing (its pose was never observed). The same reach gate applies. The resulting `RobotConfig` carries `ignored_body_ids = {held, support}` (the lazy-collision pattern: at planning time the support may symbolically be elsewhere while the plan client still shows it at its estimated pose) and `held_body_ids = {held}` separately, so `plan_motion()` does not misclassify the support as attached to the end effector. Stacking has no contact-pose check; `execute_stack` solves its own contact pose against the support's estimated box, retrying once from `REST_POSES` if the seeded solve fails, and it accepts that retry only when no joint lies more than 0.9 rad from the arm's current state (a jump to another IK branch would sweep the cargo over the stack unchecked), otherwise it aborts into a replan.

### `test_boxel_fits()` and `test_target_can_hide_in_shadow()`

`test_boxel_fits(obj_id, boxel_id)` returns `True` when a destination boxel's extents are at least as large as the object's. For a free-space destination only the two table axes count, the cell's base: the partition cuts free cells in height, and a tall object put down on a low cell stands in the free cells above it. For any other destination (a shadow fragment) all three axes count. Under `--grid-scope cells` the answer for a free cell is `uniform_grid.place_cells`: the object's box put down on that cell stays inside the lattice and meets only seen cells, and the object may be larger than the cell. Object sizes come from registry boxels (perception estimates); a pre-sense hidden object without a boxel uses the `NOMINAL_HIDDEN_EXTENTS` class prior (4 cm, the class upper bound, so anything that fits the largest possible target fits the real one).

`test_target_can_hide_in_shadow(obj_id, shadow_id, camera_pos=None, n_grid=None)` asks whether a target could rest fully occluded inside a shadow fragment. Stage 1 is the extent test, sized with `NOMINAL_HIDDEN_EXTENTS_MIN` (3 cm, the class lower bound) for an object without a boxel. Stage 2, when `camera_pos` is given, requires the fragment to sit on the table (a lifted fragment cannot hold a resting cube) and casts rays from the camera to the 8 corners of the target's box at candidate resting positions sampled every `HIDE_GRID_SPACING` = 1 cm (at most `HIDE_GRID_MAX_PER_AXIS` = 12 per axis); it returns `True` if some placement has all 8 corners occluded.

Neither is wired as a PDDLStream stream. `_facts_boxel_fits` calls `test_boxel_fits` for the free-space PLACE candidates (after the reach gate). For shadow fragments, `--sense-gate off` (the default) emits `(boxel_fits ?o ?shadow)` for every object and fragment without a test, and `--sense-gate strict` emits it only where `test_target_can_hide_in_shadow` passes; in a look run (the default `--look boxel`) no shadow fit is emitted at all. See [Planning System](Planning_System).

---

## RenderingLock

**Module:** `acting/robot_utils.py` | **Class:** `RenderingLock`

A reference-counted context manager that disables PyBullet rendering around IK and collision-check calls to prevent visual flicker. The first `acquire` (count 0 -> 1) calls `configureDebugVisualizer(COV_ENABLE_RENDERING, 0)`; the last `release` (count 1 -> 0) re-enables it. Nested locks just adjust the counter. It wraps `solve_ik()`, `is_config_collision_free()`, `is_path_collision_free()`, and the IK inside the streams. Planning runs on the DIRECT plan client, where the toggle has no visible effect and no outer planning lock exists; the lock matters for the `solve_ik` calls the executor makes on the visible client.

---

## Actuation

The actuation functions below call PyBullet without a client id, so they act on the default client 0, which is the executing client: our world connects it before the plan client, and the TAMPURA bridge adopts TAMPURA's client 0. Every stepping loop in `acting/robot_utils.py` also calls `telemetry.tick()`, a no-op unless the world telemetry recorder is armed. The three gripper functions below report their command to the recorder through `telemetry.gripper_command()`: an open (`placing=True` when it is the release of a place or a stack, which the recorder's drop count must not count) or a close. `detect_execution_collisions()` and the executor's held-object checks (the both-pads assert at place and stack entry, the re-verify after the pick's lift, the carry hold check after a move made while holding, which is the slip fix `carry_hold_check` and off by default; the last two read the pads through `held_pad_contacts` in `acting/execution_hand.py`) also add to the run's counts (`world_counts`); the counts are recorded in the run summary and nothing reads them during the run.

### `move_robot_smooth()` (`acting/robot_utils.py`)

Moves the robot arm to a target configuration using position control with physics simulation.

```python
move_robot_smooth(robot_id, target_joints, gui=False, steps=60,
                  settle=False, velocity_bounded=True, on_step=None)
```

It linearly interpolates from the current joint state of the robot model's arm joints to `target_joints`, driving all 7 arm joints with `p.setJointMotorControl2(POSITION_CONTROL, force=240)` and stepping the simulation. If `gui=True`, a 1/120 s sleep per step is added for visual smoothness. `on_step` is an optional read-only callable run after every simulation step of the stream and the hold; `execute_pick` uses it to poll which bodies the finger pads touch when M10 is on.

**`steps` is a floor, not a schedule.** Callers pass a nominal count (default `60`; the execution dispatcher passes `steps=30` for trajectory waypoints), and the function stretches the interpolation until no joint is commanded faster than its datasheet velocity (`JOINT_VELOCITY_LIMITS`) against `SIM_TIMESTEP`, clamped at `MAX_INTERP_STEPS` = 1200 (5 s of simulated motion). Short hops, the contact descents among them, keep exactly the caller's count; stretched hops are logged at DEBUG. `velocity_bounded=False` selects the fixed schedule (diagnostic use only, since it can throw the cargo), with one exception: the `carry_trapezoid` slip fix (off by default) streams a move made while holding as one acceleration-bounded schedule, one `move_robot_smooth` call per commanded step with `steps=1`, `settle=False` and `velocity_bounded=False`, then a settled call at the last waypoint (`_stream_carry_trapezoid` in `test_full_pipeline.py`; see **Slip fixes** in [Execution Pipeline](Execution_Pipeline)).

The bound exists because a fixed step count per waypoint pair is independent of how far that pair reaches. The shortcut smoother splices several `RRT_STEP_SIZE`-bounded (0.2 rad) tree edges into one straight edge, so a transit that smooths from 8 to 3 waypoints can hand the executor a 1.15 rad hop, which `steps=30` would run at 9.2 rad/s, 4.2 times joint 2's limit. `POSITION_CONTROL` has no `maxVelocity` set anywhere in this path, so the arm would swing hard enough to break a friction grasp and throw the carried block off the table. Ordinary linear moves hit the same class on their first hop (17.7 rad/s measured), which is why the bound lives in the executor rather than in the smoother.

**Endpoint convergence hold.** With `settle=True` the final target is held under position control until all joints are within 2 mrad or a 120-step cap expires. Streamed interpolation can undershoot the final pose by 10 to 20 mm of end-effector travel at awkward postures: harmless for transit, but a friction grasp needs lateral centering inside the roughly 10 mm descent clearance. The hold is opt-in at precision endpoints: the contact descents of pick, place, and stack, the pick's re-aim, and the last waypoint of a planned move. Intermediate trajectory waypoints stream with `settle=False`, because settling every waypoint degrades the motion into a converge-stop-converge stutter.

### `hold_at_config()` (`acting/robot_utils.py`)

```python
hold_at_config(robot_id, target_joints, step_cap, rtol=1e-4, atol=1e-4, gui=False) -> (passed, steps)
```

Holds position control toward `target_joints` (the same gains and force as `move_robot_smooth`) until the 7-joint readback passes `np.allclose(readback, target, rtol, atol)` or `step_cap` steps have run. The caller owns the test; the hold only gives the arm the time to meet it. The pipeline uses it for a move to a declared goal configuration (see the last section).

### `open_gripper()` / `close_gripper()` / `close_gripper_until_contact()` (`acting/robot_utils.py`)

Control the parallel-jaw gripper.

| Function | Mechanism | Notes |
|----------|-----------|-------|
| `open_gripper(robot_id, gui=False, placing=False)` | 160 steps of `POSITION_CONTROL` toward 0.04 m per finger (force 200); prints a stall warning if either finger ends short of 0.038 m | Motor-driven release: no teleport and no constraint. The pads withdraw normal to the faces they press on, so breaking contact is not a friction fight and plain position control reaches the maximum opening. `_release_and_verify_drop` reads the same finger joint states and fails the release if the fingers did not open. |
| `close_gripper(robot_id, gui=False, target_finger_pos=0.01, force=60)` | 60 steps of `POSITION_CONTROL` toward `target_finger_pos` per finger | Sets a finger position. `execute_pick` uses it for the pre-grasp aperture (below). Motor targets persist across simulation steps. |
| `close_gripper_until_contact(robot_id, gui=False, force=60.0, squeeze=None, ignore_body_ids=frozenset(), step=0.0005, max_steps=240)` | Advances the finger target `step` (0.5 mm) per simulation step under `force` until both pads touch something, then holds a squeeze target inside the measured width | The load path of `execute_pick`. Returns the measured half-width in metres (the finger position at contact), or `None` when the fingers closed to near zero without both pads touching. |

**Closing on contact.** A pad touches when a finger link has a contact point of at most 0.5 mm distance with a body other than the robot itself and `ignore_body_ids` (the table and the ground, which the pads may brush at the descent floor). The finger position at that moment is the object's half-width along the pinch axis, read from the robot's own proprioception rather than from the simulator's geometry. The motors then hold a target `squeeze` inside that width for 60 steps: the pads stop at the surface, the unreachable target keeps them pressing at up to 60 N (inside the real Panda's 70 N continuous envelope), and that normal force times the pad friction (`lateralFriction` 1.2, set at robot load) is the grip. Motor targets persist across simulation steps, so the squeeze stays active through transport.

**Force hold (`force_hold`, a default).** After the 60-step position hold, the motors take a target `FORCE_HOLD_REACH` (4 mm) inside the measured width at `FORCE_HOLD_BUDGET_N` (10 N) per finger, and the pads press with that budget whatever the body's width does; the target persists through the lift and the carry until `open_gripper` commands 0.04 m. The two finger joints are coupled by a `JOINT_GEAR` constraint (ratio -1, `erp` 0.1, at most 50 N), created on the executing client at robot load in our world (`boxel_env._setup_scene`, again after a `reset`) and in the bridge's `d9_setup`, because PyBullet ignores the URDF's `<mimic>` tag. `force_hold` raises an error unless `solver_iters` is on as well (`robot_utils.force_hold_requires_solver_iters`; a check-only environment variable, `SLIP_FORCE_HOLD_NO_ITERS_CHECK=1`, turns the error into a logged warning): a 10 N hold at 50 solver iterations expels a 5 g die. The measured half-width the function returns is still the touch's.

`squeeze` defaults to `GRIP_SQUEEZE` = **0.0005 m** (0.5 mm). `main()` sets it every run from `--grip-squeeze-mm` (default 0.5; 3 selects the larger squeeze, and other values in millimetres are accepted for watching only and are not measured). The squeeze is an overdrive of the position controller, and a large one overdrives a light body: in a probe over 96 workspace cells, a 5 g die stayed held to the home pose in 93 cells at 0.5 mm against 1 cell at 3 mm, where the overdrive pushes the pads into the die until it is expelled on the move home.

**How `execute_pick` uses them.** The pick aims at the registry estimate of the object (re-observed once before the descent), never at the simulator's pose. With `--eye arm` (the default) the re-observation is an arm-camera image, and the estimate is re-posed from it only when the fresh detection lies wholly in that image (`arm_eye.in_frame`); a detection the frame cuts leaves the believed box as it is. A re-observation that is missing, has too few pixels, or whose top is more than 1 cm from the known top also leaves the registry estimate as it is. Likewise `_observe_release` (`acting/execution_render.py`) after a place or stack judges the released object only when both of its detections lie wholly in their images, and otherwise accepts the release on the tactile checks:

1. The fingers are narrowed to the **pre-grasp aperture** with `close_gripper`, before the align and the descent, so the narrower sweep keeps the pads from clipping neighbours: `min(finger limit, pinch half-extent + 0.008 m)`. The pinch half-extent is the estimated box's half-extent along the pinch axis the grasp's yaw selects (with a fitted pose, the wider of the fitted rectangle and the registry box along the pads; with pick fix A and a body outline held, the outline's largest distance from the fitted centre along the pads). With the aperture rule on (`--pick-aperture-from-pose`, default on) and a pose belief, the opening widens by the pose uncertainty: `min(finger limit, pinch half-extent + pose_radius + 0.008 m)`, and it is fully open while the pose is unknown (`pose_radius` infinite).
2. A horizontal re-aim at the approach altitude, then a strictly vertical descent to the contact height (the estimate's top minus 5 mm, floored at the table plus the pick contact floor, 13.25 mm by default), both with `settle=True`. With a fitted pose the descent aims at the fitted rectangle's centre; with pick fix C on, at the fitted centre of the fresh detection when it is complete, else at the held fitted centre shifted by the re-observation (`_aim_fitted_xy`). The IK solves are seeded from the planner's configuration, so they stay in its branch; a contact IK failure aborts into a replan.
3. **Arrival check** (`--pick-arrival-check`, default `on`, `acting/execution.py` `PICK_ARRIVAL_CHECK`): after the descent the hand's own position, the forward kinematics of the arm's joint readback, is compared with the grip pose it was sent to, side and height together. If it is farther than half the larger horizontal side of the estimated box plus `PICK_ARRIVAL_MARGIN_M` (10 mm), the fingers do not close: the gripper opens and the pick takes the failure path of the grip checks below. No object pose is read.
4. `close_gripper_until_contact(force=60.0, ignore_body_ids={table, ground})` closes by touch.
5. **Grip verification:** both pads must touch the object, and the measured half-width must lie between 5 mm and the estimate's pinch half-extent + 8 mm (fingertips standing on the object top read about 0.000 to 0.005 m; a wider reading means the pads closed on something else or across the wrong axis). On our own table, where the robot's own segmentation labels the images, the held body is the body both pads closed on (`held_body_from_pads`), which can differ from the body bound to the planned name. On a failure the gripper opens and, unless it was already a retry (or M10 is on and the pads touched the object), the arm returns to the re-aim pose and the whole pick runs once more, starting with a fresh observation; the arrival check fails the same way. After the 10 cm lift, both pads are re-verified; a loss there opens the gripper and fails the pick without a retry.
6. The result is a `PickResult(held_body_id, config, touched)`. On a failure the first two are `None`. With M10 on, `touched` names the registered bodies the finger pads touched during the align, descent, and close, and the dispatcher marks their poses unknown.

The fingers **spawn closed** (`panda.urdf`'s prismatic joints have `lower=0.0` and `loadURDF` zeroes every joint), so `_setup_scene` resets them to 0.04 m on both clients right after robot load (an adopted world gets the opening from the bridge's `d9_setup`); without it the episode's first descent would grind the closed fingertips into the object top and grip verification would pass on a phantom hold. The Panda's maximum finger opening is 0.08 m (0.04 m per finger).

---

## The Same Controllers on Another Panda

The TAMPURA bridge (`tampura_bridge/`) runs the whole pipeline as one TAMPURA action, `boxel_episode`, inside TAMPURA's executing world. The policy returns that action at the first step and a no-op afterwards; its `execute_fn` (`tampura_bridge/policy.py`) sets up the world, runs `main()` over an environment that adopts TAMPURA's physics client (`TampuraWorldEnv`), and builds the terminal observation from physical readback. The robot in that world is TAMPURA's Panda, driven by the functions on this page and not by TAMPURA's controllers. What differs from our own scenes is supplied by the caller, and every default reproduces the pipeline on our scenes:

- **Robot model.** `execute_fn` resolves the model by name and installs it with `use_robot_model()`, so the controllers address TAMPURA's fingers (12 and 13) and end effector (14) by name.
- **Physics set-up.** Before any physics step, `d9_setup` sets gravity, the 1/240 s timestep, every task body's class mass, inertia, and friction, our pad friction (`lateralFriction` 1.2), and the finger opening (0.04 m) on the executing client. With `solver_iters` on it also sets `SOLVER_ITERATIONS` there, and with `force_hold` on it creates the finger gear constraint (before any step, in the `setup` phase). `execute_fn` configures the run's `--slip-fixes` just before it calls `d9_setup`, because the set-up runs before `main()`.
- **Home configuration.** `set_home_joints()` gives `q_home` TAMPURA's default arm joints instead of `REST_POSES`, and the goal gains `(at_config q_home)`. With `--eye arm` (the default) the arm camera's first image is taken at this same configuration. A move to `q_home` ends with `hold_at_config()` for at most 52 steps (`HOME_HOLD_STEP_CAP` in `tampura_bridge/task_spec.py`), and then TAMPURA's at-home test (`np.allclose`, `rtol = atol = 1e-4`) judges the joint readback. A miss makes a fresh `q_readback_<k>` configuration that the planner corrects from; two consecutive planned moves to `q_home` that miss end the episode (`home_not_reached`).
- **Held cargo.** With `held_cargo_resolve`, every move made while holding is re-planned from the readback with the held body as cargo: `held_cargo_config()` (`acting/execution.py`) carries the body's plan-client id as `held_body_ids` and `ignored_body_ids`, and the end-effector-to-body offset the pick established (the plan's grasp xy, and a height from the held body's estimated box and the pick's contact rule), so `plan_motion` sweeps the cargo.
- **Declared task inputs.** The pick contact floor is 13.2 mm above the table (`task_spec.PICK_CONTACT_FLOOR`: their fingertip collision geometry reaches 11.2 mm below `panda_grasptarget`, plus 2 mm of clearance; our table's default, `--pick-floor-mm`, is 13.25 mm); `streams.contact_floor` follows it. The reach envelope keeps the defaults (`env.reach_envelope` is `None`).
- **World-model switches.** `TampuraWorldEnv` keeps the plan twins upright (`PLAN_TWIN_YAW = False`) and does not use our own segmentation (`OWN_SEGMENTATION = False`), which our own table does (see "The Planning World").
- **Gate hooks.** In a bridge run, `gate_hooks.py` wraps `solve_ik` and `move_robot_smooth`: arm motion, and IK on the executing robot, are accepted only inside a dispatched action, an IK solve must leave the arm bit-identical and take no physics step, and the collision checks must leave every task body's pose unchanged.

---

**See Also:**
- [Planning System](Planning_System): How streams are connected to the PDDLStream planner, `_build_init`, and the observation-configuration facts.
- [Execution Pipeline](Execution_Pipeline): How `solve_ik()`, `move_robot_smooth()`, and the gripper functions are used during action execution.
- [Core Data Structures](Core_Data_Structures): `RobotConfig`, `Trajectory`, `Grasp`.
- [PDDL Domain Reference](PDDL_Domain_Reference): The PDDL stream declarations these generators implement.
- [Look and Arm Camera](Look_and_Arm_Camera): The look action, its view selection and the arm camera built on the wrist mount declared here.
- [Scene Environment](Scene_Environment): The plan client mirror and the robot load.
- [Design Decisions](Design_Decisions): Friction-based grasping and the top-down grasp restriction.
- [Known Issues and Roadmap](Known_Issues_and_Roadmap): The top-down limitation.

---

[Back to Home](Home)
