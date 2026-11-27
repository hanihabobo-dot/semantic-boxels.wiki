[Back to Home](Home)

# Look and Arm Camera

## Overview

This page covers three optional features of the pipeline and one pipeline-wide reach rule. All four are described here in one place because they share their tests and several code paths.

| Feature | Switch | Default |
|---------|--------|---------|
| The look action: one wrist-camera look replaces the `sense` and `observe` actions. | `--look off\|on\|boxel\|centred` | `off`: **the look is not used**; the pipeline plans with `sense` and `observe`. |
| The arm camera as the robot's eye: every image the robot works from is taken by the camera on its hand. | `--eye fixed\|arm` | `fixed`: **the arm camera is not used as the eye**; the fixed scene camera serves. |
| Interior regions: a hiding region under an object whose class declares a cavity. | `--interior-regions off\|on` | `off`: **no interior region is made**. |
| Region reach aim: a pick out of a hiding region aims at the region's reachable part when its centre is out of reach. | none | Always on. |

The defaults in this table are those of `test_full_pipeline.py`; the TAMPURA bridge driver defaults to `boxel`, `arm` and `on`. In a `test_full_pipeline.py` run with none of the three switches given, the look, eye and interior modules change nothing; the region reach aim in `planning/streams.py` applies in every run. `--eye arm` requires a look (`--look boxel` or `--look centred`), and a look requires the M8 model tweak (`--m8 on`, its default); see [Planning System](Planning_System) for M8.

| File | Role | Main functions or classes |
|------|------|---------------------------|
| `sensing/arm_eye.py` | The switch's rule, the start of an arm-camera run, the camera geometry of the mode, and the part of the table the first image does not show. | `check_mode`, `parse_joints`, `place_arm`, `use_start_view`, `follow_arm`, `following`, `start_camera`, `project`, `box_in_frame`, `in_frame`, `unseen_boxels` |
| `planning/look_domain.py` | Generates the two look domains from the live domain and holds a small reader for PDDL text. | `generate`, `domain_file`, `mode_of`, `PREDICATES`, `LOOK_SECTION`, `LOOK_SECTION_CENTRED`, `action_specs` |
| `pddl/domain_pddlstream_look.pddl` | The generated domain of `--look boxel`. | the `look` action with parameters `(?o ?h ?v ?q)` |
| `pddl/domain_pddlstream_look_centred.pddl` | The generated domain of `--look centred`. | the `look` action with parameters `(?o ?h ?q)` |
| `sensing/look_views.py` | Chooses viewpoints for the boxel look and computes what each view reveals and what hides it. | `LookViews`, `LookGoal`, `Cert`, `Reveal`, `camera_pose`, `region_goal`, `object_goal` |
| `sensing/look_action.py` | The executor side of `look`: checks the precondition, renders once, writes the effects. | `handle_look_action`, `check_preconditions`, `LookResult`, `LOOK_SPEC`, `CENTRED_SPEC` |
| `sensing/observe_views.py` | The wrist-camera configurations (M8). The centred look takes its configurations from here. | `ObserveViews.look_configs`, `look_candidates`, `look_at_pose`, `look_cell_side` |
| `pipeline_args.py` | The command line: the flags `--look`, `--eye`, `--eye-start-joints` and `--interior-regions`. | `parse_pipeline_args` |
| `test_full_pipeline.py` | The episode: reads the switches, plans, and runs the `look` branch of the loop. | `modes_from_args`, `check_domain_matches_switches`, `plan_or_stop`, `do_look` |
| `world/world_setup.py` | The world stages: the arm's start configuration, the first image, the unseen regions and the interior regions of the first observation. | `build_world`, `first_observation`, `build_registry` |
| `planning/planner_setup.py` | The planner stages: the planner's camera and the look's viewpoints. | `build_planner`, `arm_observe_views` |
| `planning/pddlstream_planner.py` | Emits the look facts in the init state. | `_look_for`, `_look_facts`, `_look_facts_centred` |
| `planning/streams.py` | `region_reach_aim` and its use in the kin stream. | `BoxelStreams.region_reach_aim`, `contact_target` |
| `acting/execution.py` | Registration of new detections, the refresh of object boxes, and the interior-region bookkeeping. | `register_new_detections`, `refresh_object_aabbs` |
| `acting/execution_render.py` | Arm-camera judgement of what an image may say about a body. | `frame_judgement` |
| `world/interior_regions.py` | Interior regions: declaration, casting, status rule, the note of a target sighted under a standing cover. | `configure`, `cast_for`, `cast_first_observation`, `standing_cover_of`, `standing_cover`, `note_seen_under`, `holds_detection` |
| `world/shadow_calculator.py` | An optional cap on fragment side. | `max_fragment_side`, `_cap_fragments` |
| `tools/eye_render_audit.py` | Checks that every render of an `--eye arm` episode is the wrist camera at its forward kinematics. | `wrist_rule` |
| `tools/gen_bridge_domain.py` | Writes the generated domains. | `--look`, `--look-centred`, `--check` |
| `tampura_bridge/policy.py`, `tampura_bridge/run_bridge_on_finddice.py`, `tampura_bridge/env_adapter.py` | Pass the switches into the TAMPURA bridge and declare the cavities of the cup classes. | see In the TAMPURA Bridge |

---

## The Arm Camera as the Robot's Eye

**Off by default in `test_full_pipeline.py`.** With `--eye fixed` (the default there; the bridge driver defaults to `arm`) the robot's overview camera is the fixed scene camera of [Scene Environment](Scene_Environment), and `sensing/arm_eye.py` is never called. Everything in this section applies to `--eye arm` only.

With `--eye arm` the overview camera of the pipeline is the camera on the Panda's hand. The first image is taken with the arm at its start configuration, and every later image is taken where the arm stands. The fixed camera feeds nothing to the robot.

### The switch

| Flag | Values | Default | Meaning |
|------|--------|---------|---------|
| `--eye` | `fixed`, `arm` | `fixed` | Which camera is the overview camera. Defined in `pipeline_args.py` and in `tampura_bridge/run_bridge_on_finddice.py`, where the default is `arm`. |
| `--eye-start-joints` | seven joint angles in radians, comma separated | empty | The start configuration of `--eye arm`; it also becomes `q_home`. Defined in `pipeline_args.py` only. |
| `-Eye` (`run.ps1`) | `fixed`, `arm` | empty | `run boxels -Look boxel -Eye arm` passes `--eye arm`, `-Eye fixed` passes nothing there, and `run boxels` refuses `-Eye arm` without a look. `run tampura` uses the arm camera without any option (the driver's default); `-Eye fixed` passes `--eye fixed`. |

`arm_eye.check_mode(eye, look_mode)` is the rule: `--eye` must be `fixed` or `arm`, and `arm` needs `--look boxel` or `--look centred`, because `sense` is the fixed camera's action and without a look nothing in the domain could put the arm camera anywhere. `modes_from_args` in `test_full_pipeline.py` calls it while it reads the switches, before the scene is built.

Refused combinations: `--eye arm` without `--look boxel` or `--look centred` (`check_mode`, and the launcher); any look with `--m8 off` (`modes_from_args` and `look_domain.domain_file` raise); `--eye-start-joints` that is not seven comma-separated numbers (`parse_joints`) or that differs from the caller's home joints; a start configuration whose pose touches a task body (`place_arm`). `--eye-start-joints` is read only under `--eye arm`.

### The start configuration

The start configuration is `q_home`: the arm starts there and returns there. `modes_from_args` takes it from the first of these that is set:

1. `--eye-start-joints` (parsed by `arm_eye.parse_joints`, which requires one angle per arm joint).
2. The caller's `home_joints` (the find_dice bridge passes TAMPURA's `DEFAULT_ARM_POS`).
3. `arm_eye.TAMPURA_HOME_JOINTS`, a literal copy of TAMPURA's home joints, used on our own tabletop scenes.

If both `--eye-start-joints` and the caller's `home_joints` are given and differ, `modes_from_args` raises. In a world of our own, `arm_eye.place_arm` resets the arm to the start configuration in the executing client and in the plan twin, holds it there with position control (force `ARM_HOLD_FORCE` = 240), and raises `ValueError` if the pose touches a task body. In an adopted world (the TAMPURA bridge) `place_arm` moves nothing: the arm already stands at its home.

### How the eye pose follows the arm

The camera pose is the hand's forward kinematics times the declared wrist mount (`robot_utils.wrist_camera_pose`; proprioception, never a simulator object read). The camera has an image of 640 x 480 pixels, a vertical field of view of `2 atan(240/525)` (about 49.1 degrees), near plane 0.02 m and far plane 5.0 m (`robot_utils.WRIST_CAMERA_*`).

| Function | What it does |
|----------|--------------|
| `start_camera(robot_id, client)` | The env's observation-camera attributes (`camera_position`, `camera_target`, `camera_up`, `fov`, `image_width`, `image_height`, `near_plane`, `far_plane`) for the arm camera at the arm's current joints. |
| `use_start_view(env)` | Sets those attributes on the env and the shadow calculator's own copy of the camera position. |
| `follow_arm(env)` | Replaces the env instance's `_view_and_projection_matrices` with a version that calls `use_start_view` first. Every env render (`detect_objects`, `get_camera_observation`, `refresh_debug_camera_views`, and every caller that renders with the env's matrices) therefore takes the arm camera where the arm stands. Marks the env. |
| `following(env)` | True on an env `follow_arm` marked. Code that holds the env but not the episode state (`acting/execution.py`, `acting/execution_render.py`) reads the switch through this name; the episode's own stages read the episode state's `eye`. |

The order in `build_world` (`world/world_setup.py`) is: `place_arm`, the 50-step settle, `use_start_view` (the first image's camera), `follow_arm`.

### What each mode feeds

| Item | `--eye fixed` (default) | `--eye arm` |
|------|-------------------------|-------------|
| First image and every `detect_objects` render | Fixed scene camera. | Arm camera where the arm stands. |
| Shadow casting from the first scan | The fixed camera's position. | The arm camera at the start configuration. A body registered later casts from the camera of the image that saw it (`arm_eye.view_pose` of that render's view matrix). |
| Part of the table the image does not show | Nothing (the fixed camera sees the table). | Hidden regions `unseen_NNN` (below). |
| Blocker census (`compute_shadow_blockers`) | Runs at start, after a place, and after a registration or an integrity event. | Not run, anywhere (`map_blockers_and_bodies`, `do_place`, `world_integrity_check` and `register_new_detections` each skip it). A look mode reads none of the census map; the look facts name what hides a view per configuration. |
| Planner's `camera_pos` | The env's camera position. | `None`. The camera-dependent init facts (`placement_hides`, the placement view blocks) are not emitted, and the sense gate's hide test (`test_target_can_hide_in_shadow`) falls back to its box test. |
| Checks after an action (release check, refresh, re-aim, lost check, registration) | Judged on the fixed camera's image as in [Execution Pipeline](Execution_Pipeline). | Judged only on what the image holds wholly (next subsection). |
| `sense` and `observe` | Available unless a look is on. | Not available (a look is required). |

With `--look` and `--eye fixed` the census runs and `camera_pos` is kept, but the init state omits `is_shadow`, `blocks_view_at`, the placement view blocks and the `(boxel_fits ?o ?shadow)` facts, which belong to `sense` (the `look_on` tests in `pddlstream_planner._facts_registry`, `_facts_view_blocking` and `_facts_boxel_fits`, which `_build_init` calls).

### Judging only what an image holds wholly

With the arm camera a body may stand partly or wholly outside the image. `execution_render.frame_judgement(view, bd, det)` decides what a check after an action may say about a registered body `bd`, given the render's view matrix and the body's detection `det`:

| Verdict | Condition | Effect |
|---------|-----------|--------|
| `presence` | The detection lies wholly in the frame (`arm_eye.in_frame`, 8 px margin). | Judged as with the fixed camera, wherever its believed box is: re-pose, disturbed, toppled, off its support. |
| `absence` | No detection, or one the frame cuts, and the believed box lies wholly in the frame. | Judged as a body with no detection: the lost check on its believed region decides. |
| `keep` | Neither. | The body keeps its belief and its support relation; nothing is re-posed from a cut detection. |

The same rule applies in the release check after a place (an object whose two detections are not wholly in their images is accepted on the tactile checks), in the re-aim before a pick, in `refresh_object_aabbs`, in the retirement of a lost object's shadow fragments (a fragment the image does not hold wholly is kept), and in `register_new_detections` (a body seen by an `eye` image is registered only when its detection lies wholly in the frame; the wrist render of a look registers without this check).

`arm_eye.box_in_frame` tests all eight corners of a box against the image with a margin of `FRAME_MARGIN_PX` = 8 px and a depth beyond the near plane; `in_frame` applies it to the pose recovered from a render's view matrix (`view_pose`).

### The part of the table the first image does not show

With `--eye arm`, `first_observation` (`world/world_setup.py`) adds hidden-region boxels for the part of the table the first image does not show, before free space is generated, so free space at the table top is made only where the image showed the table (`arm_eye.unseen_boxels`).

- The window is the safe table window (`_SAFE_TABLE_X_RANGE`, `_SAFE_TABLE_Y_RANGE`), tiled from its corner into fine cells of side at most `UNSEEN_FINE_SIDE_M` = 0.05 m (`unseen_fine_cells`).
- A cell counts as seen only when its whole box, from the table top to the height of `streams.NOMINAL_HIDDEN_EXTENTS[2]` (the class prior of a hidden target) above it, lies in the image with the 8 px margin. A cell the image edge cuts counts as unseen.
- `merge_cells` joins unseen cells into runs along y and stacks equal runs of consecutive rows along x, so every box holds unseen cells only and no two boxes overlap.
- `minus_known` subtracts every OBJECT box and SHADOW fragment of the first scan (`box_minus`; pieces with a side under `UNSEEN_MIN_SIDE_M` = 1 mm are dropped), so each table point lies in at most one hidden region.
- The boxels are named `unseen_000`, `unseen_001`, ... in a fixed order, have type SHADOW, `on_surface = 'table'`, and no parent body. They are not cut to the size of a look.

Bodies inside the image hide what is behind them; that part is done by the shadow code.

### The render audit

`tools/eye_render_audit.py` runs one headless tabletop episode with `--look boxel --eye arm` (scene `random-pairs`, goal `holding`, 2 occluders, as `run boxels` builds it) and hooks `pybullet.getCameraImage`. It records every render and tests whether its view and projection matrices are the wrist camera's at the forward kinematics of that client's robot (the wrist clause of gate G20 of the bridge's gates, with the same tolerance). It writes `renders.tsv` and `summary.json`, prints every render that is not the wrist camera at its pose, and exits 1 if there is one, 2 if every render passed but the episode raised, 0 otherwise.

---

## The Look Action

**Off by default in `test_full_pipeline.py`.** With `--look off` (the default there; the bridge driver defaults to `boxel`) the planner reads the live domain, or M8's generated domain, and plans with `sense` and `observe` as described in [Planning System](Planning_System) and [PDDL Domain Reference](PDDL_Domain_Reference). `--look boxel` or `--look centred` replaces both actions by one action, `look`: with the arm standing at a configuration `?q` (reached by a `move`), the wrist camera renders once and the outcome is written into the belief.

### The switch

| Flag | Values | Default | Meaning |
|------|--------|---------|---------|
| `--look` | `off`, `on`, `boxel`, `centred` | `off` | `on` is the same as `boxel`. Defined in `pipeline_args.py` and `tampura_bridge/run_bridge_on_finddice.py`, where the default is `boxel`. |
| `-Look` (`run.ps1`) | `off`, `boxel`, `centred`, `on` | empty | `run boxels -Look boxel` passes `--look boxel`. `run tampura` looks from a boxel without any option (the driver's default); `-Look off`, together with `-Eye fixed`, selects sense and observe. |

`look_domain.mode_of` maps a flag value to `off`, `boxel` or `centred`. A look needs `--m8 on`: `modes_from_args` raises `ValueError` otherwise, because the look builds on M8's pose-gated pick (`obj_pose_known`). `check_domain_matches_switches` also raises if the loaded domain file does not match `--look`.

### The generated domains

`look_domain.generate(live_text, mode)` builds the look domain from M8's generated domain (`m8_domain.generate`):

- the `:predicates` block is replaced by a tight one (a predicate stays only if an action, a derived predicate or a stream uses it);
- the visibility derivations and the `sense` action are replaced by the look section;
- the `observe` action is removed (a look at an object's own boxel does its job);
- `move`, `pick`, `place`, `place_hiding` and `stack`, and the action costs, are the live text with M8's edits.

`tools/gen_bridge_domain.py --look` writes `pddl/domain_pddlstream_look.pddl`, `--look-centred` writes `pddl/domain_pddlstream_look_centred.pddl`, and `--check` (with `--look` or `--look-centred` for that file, alone for the M8 domain) exits 1 if the file is missing or stale. `look_domain.domain_file` refuses to return a file that differs from `generate(live)`. Gate G10 of `tools/bridge_gates.py` regenerates both files and compares, and compares the SHA of the domain a run loaded.

### The boxel look: `--look boxel`

The domain declares, besides the M8 predicates, the look predicates:

| Predicate | Meaning |
|-----------|---------|
| `(look_for ?o ?h)` | Static. A look may hypothesise `?o` at `?h`. |
| `(reveals ?q ?r)` | Static. The view from `?q` covers region or object `?r`. |
| `(blocks_look_at ?x ?b ?q ?r)` | Static. Body `?x`, standing at `?b`, hides part of that view. |
| `(look_blocked ?q ?r)` | Derived: some `?x` with `(obj_at_boxel ?x ?b)` and `(blocks_look_at ?x ?b ?q ?r)`. |
| `(look_clear ?q ?r)` | Derived: `(reveals ?q ?r)` and not `(look_blocked ?q ?r)`. |

```
(:action look
  :parameters (?o ?h ?v ?q)
  :precondition (and (look_for ?o ?h) (Config ?q) (Boxel ?v) (handempty)
                     (at_config ?q) (config_for_boxel ?q ?v) (look_clear ?q ?h))
  :effect (and (obj_at_boxel ?o ?h) (obj_pose_known ?o)
               (forall (?r) (when (look_clear ?q ?r) (obj_at_boxel_KIF ?o ?r)))
               (forall (?p) (when (and (Obj ?p) (look_clear ?q ?p)) (obj_pose_known ?p)))
               (increase (total-cost) 1)))
```

| Part | Requires or achieves |
|------|----------------------|
| `look_for ?o ?h` | The plan's own init names the hypothesis. |
| `handempty`, `at_config ?q` | The hand is empty and the arm is at `?q`. |
| `config_for_boxel ?q ?v` | The camera at `?q` lies inside the free-space boxel `?v`. |
| `look_clear ?q ?h` | The view from `?q` covers `?h` and no believed body hides it. |
| Effect `obj_at_boxel ?o ?h`, `obj_pose_known ?o` | Optimistic, as `sense`: the effect assumes `?o` is found at `?h`. When the render shows otherwise, the executor ends the plan and the loop replans. |
| Conditional `obj_at_boxel_KIF ?o ?r` | Every region `?r` the view covers clearly is known not to hold `?o` (in the optimistic outcome the single target is at `?h`). |
| Conditional `obj_pose_known ?p` | Every object the view shows completely has a known pose. |

A look at an object's own boxel (`?h = ?o`) is the pose look: the look establishes only `obj_pose_known`. The action costs 1.

### The object-centred look: `--look centred`

The reference look that uses no boxel model: the camera is aimed at the centre of what it looks at (`?h`), with all of `?h` in view and unblocked in the plan twin. The predicates are `look_for ?o ?h` and `look_config ?q ?h` (the M8 fact for a wrist view of an object: the camera at `?q` is aimed at `?h`'s centre and sees all of it).

```
(:action look
  :parameters (?o ?h ?q)
  :precondition (and (look_for ?o ?h) (Config ?q) (handempty) (at_config ?q)
                     (look_config ?q ?h))
  :effect (and (obj_at_boxel ?o ?h) (obj_at_boxel_KIF ?o ?h) (obj_pose_known ?o)
               (increase (total-cost) 1)))
```

It requires an empty hand, the arm at `?q`, and `look_config ?q ?h`; it achieves `?o` at `?h`, knowledge of whether `?o` is at `?h`, and a known pose of `?o`, optimistically as the boxel look. It says nothing about any other region or body, about where in free space the camera may stand, or about which body would hide the view. There is no viewpoint boxel `?v`, no `reveals` and no `blocks_look_at`.

### Planner side

`pddlstream_planner._build_init` calls `_look_facts` (boxel) or `_look_facts_centred` (centred) when a look is on, in place of the sense and observe facts. Both start from `_look_for`:

- A hidden target (one with no OBJECT boxel) gets `(look_for target region)` for every SHADOW region not already known empty. With `--sense-gate off` (the default) every such pair is offered; with `strict` only pairs where `test_target_can_hide_in_shadow` passes.
- A registered, unheld body whose pose is not known (`pose_known` false, not parked, not ungraspable, with a defined commit margin) gets `(look_for b b)`: its pose look.

The init also omits `is_shadow`, `is_object` and `is_tray` (the look domain declares none of them) and raises `ValueError` if it emits a predicate the look domain does not declare.

**Boxel look (`LookViews.facts` in `sensing/look_views.py`).** `arm_observe_views` in `planning/planner_setup.py` builds `LookViews` from the M8 plan-twin helper (`ObserveViews`), with the planner's reach test `streams.ee_reachable`. For each goal (a region, or an object grown in x and y by its pose radius, capped at `LOOK_OBJECT_GROW_MAX_M` = 0.04 m) it certifies camera poses inside free-space boxels in two stages with no randomness:

1. Stage 1, analytic. Candidate positions on a 2 x 2 lattice in x and y (`LOOK_LATTICE_FRACTIONS` = 0.25, 0.75) inside the boxel, inset by `LOOK_INSET_M` = 0.015 m, at two heights within a band of `LOOK_BAND_CLEARANCE_M` = 0.12 m over the highest believed body near the position up to `LOOK_BAND_TOP_M` = 0.45 m over the table, plus the point over the goal projected into the boxel. Per position, orientations at tilts `LOOK_TILTS` = 0, 20 and 35 degrees from straight down and wrist yaws `LOOK_YAWS` = 0 and 90 degrees, and (with `LOOK_AT_CENTRE`) a pose aimed at the goal's centre. Candidates the arm cannot reach are dropped. Each is scored by projecting the goal's ray endpoints into the camera and testing the believed boxes.
2. Stage 2, the executor's rule. The best `LOOK_TRIES` = 3 candidates in score order get IK, a collision check and one wrist render in the plan twin; the first whose render shows the goal passes. That render names every region and object the view covers.

Per goal the boxels are tried in order of distance to the goal, at most `LOOK_BOXELS_RANKED` = 4, until `LOOK_BOXELS_PER_GOAL` = 2 of them give a clear view; once one does, a further viewpoint is kept only if its view is clear too. The configuration the arm stands in is also certified, so a look from where it stands needs no move. A configuration is named `look_<goal>_<boxel>_<digest of joints>`. A view reveals a goal when, in the goal's worst slice, the endpoints outside the frame or behind a surface that is no registered body (the robot, a support) are at most `SENSE_MARGINAL_BLOCKED_FRACTION` of a region's sense slice, or none of an object's lattice (which also needs the 8 px margin). A registered body in front of the goal does not withdraw the reveal: it becomes a `blocks_look_at` fact, and `look_clear` holds only once no such body stands there. A body standing in or at a region is seen at the endpoints inside its believed box (grown by `LOOK_CONTENT_TOL_M` = 5 mm) and hides the ones behind it. The facts emitted per certified `q` in boxel `v` are `(Config q)`, `(config_for_boxel q v)`, `(reveals q r)` and `(blocks_look_at x b q r)`, where `x` is a registered body that currently hides part of the view (`b` its own boxel; only as many bodies as must move to bring the view within tolerance) or would if placed at an on-surface free cell `b` within reach.

A view whose executed image did not give an object's pose is withdrawn for that object (`LookViews.refute`), as the centred look removes its own configuration.

**Centred look (`ObserveViews.look_configs`).** For a registered body, the configurations are the M8 ones: the camera straight over the box centre at 0.20 or 0.30 m over its top, at wrist yaw 0 or 90 degrees, with IK, no collision, the whole box in the image with 8 px to spare and no lattice point hidden by another body. For a region, `_look_facts_centred` also tries the camera at standoffs 0.20, 0.30, 0.40 and 0.50 m, at horizontal offsets 0, 0.15, 0.25 and 0.35 m from the centre (toward the robot base or to either side), aimed at the centre, and keeps the first `CENTRED_REGION_MAX_CONFIGS` = 4 passing poses in that order. For a goal with no passing pose the log says why each pose tried failed (`explain_notes`).

### Executor side

`handle_look_action` in `sensing/look_action.py` does what the PDDL names and nothing else. `LOOK_SPEC` (boxel) and `CENTRED_SPEC` (centred) are the contract between the action and the code; `tests/test_look_correspondence.py` compares them with the PDDL atom for atom.

1. **Preconditions** (`check_preconditions`; a failure returns `look_stale_precondition` and writes nothing): the hand is empty; `?h` is in the registry and `?o` is a task body; the arm readback is within `AT_CONFIG_TOL_RAD` = 0.05 rad of `?q` on every joint; for the boxel look, the camera lies inside `?v` inflated by `LOOK_BOXEL_TOL_M` = 0.01 m. `look_clear` is judged by the render, and `look_config` (centred) is not checked by the executor.
2. **One render.** `observe_views.wrist_observation` renders once with the wrist camera and detects every task body.
3. **Named regions.** The regions and objects the render may write are those of the plan's own `(reveals ?q r)` facts for this `?q` (the centred look: `?h` alone). Each named region is judged for the mission target by `sense_shadow_from_render`, plus one rule: a body standing in or at the region is seen where it stands and hides what is behind it, so a region not shown beyond the sense tolerance is `still_blocked`. Outcomes: found (the target is registered at its wrist detection and the region marked found), seen empty (the fragment leaves the registry and is marked not found), `contains_nontarget` (removed only if what stands in it can be registered, else `unlocalizable` and blocked), or `still_blocked`.
4. **Named objects.** A named object the render shows completely is re-posed (`pose_belief.record_detection`, the A rule: the box keeps its size and moves to the detection).
5. **Monitor rule M-1.** `register_new_detections` registers any body the render shows that has no boxel.
6. **Strikes.** A named region still blocked (or `unlocalizable`) takes a strike; at `STRIKE_PARK` = 3 it is parked as unresolved. An interior region whose cover still stands over it takes no strike unless it is the planned `?h`.
7. **Continue or replan.** The plan goes on when `?o` is believed at `?h` and its pose is known. Otherwise `LookResult.reason` is `look_not_found`, `look_pose_incomplete` or `look_blocked`, and the loop replans.

Loop rules in `do_look` (`test_full_pipeline.py`, the `look` step of the plan's execution). Every look writes the ledger rows `look_reveals` and `look_result`. A stale precondition ends the plan (step status `stale_precondition`). A look that does not continue ends the plan (status `look_outcome`): after `look_pose_incomplete` the view is withdrawn (the boxel look) or its configuration removed (the centred look), and three such looks park the object until its box moves; a centred look that left `?h` blocked removes its configuration. A look that continues but registered a body the belief did not hold also ends the plan (status `look_outcome`); one that registered nothing goes on with the plan (status `ok`). Each plan that ends here is followed by a replan.

### Not covered

- The look does not write what `sense` and `observe` wrote beyond the named regions: other fragments a render clears, bodies the plan did not name, the partial shrink of a blocked fragment, the free-space partition. These stay with the loop's other rules (strikes, the integrity monitor, M-1).
- The look judges a region with the sense grid, whose lowest layer lies `SENSE_LOW_SLICE_OFFSET` = 0.02 m above the region's base (half the region's height for a region under 4 cm). A target lower than that (the find_dice die is 17.8 mm tall) stands under every grid point and hides none, so the look itself can judge its region empty; the body is registered only if M-1 registers it from the render's detections. The test `tests/test_look_small_target.py` pins this outcome for a target of the die's height, marks the right outcome (found in its region) as a strict expected failure, and checks that a 35 mm target is found. `sensing/look_action.py` does not use the interior-region detection rule below.
- `ShadowCalculator.max_fragment_side` (cut every fragment longer than the cap into cells) exists, and `observe_views.look_cell_side()` computes the side one look holds (0.85 of the image's short side at the lowest standoff, less the margins). No code outside the tests sets the cap: it is `None` in every run, and regions are not cut to a look's size.
- The look is not available together with a held object: `handempty` is a precondition.

---

## Interior Regions

**Off by default in `test_full_pipeline.py`, on in the bridge driver.** A hiding region is normally the space behind an object as the camera sees it ([Spatial Reasoning](Spatial_Reasoning)); an OBJECT boxel is solid, so the space its box takes is no hiding place. With `--interior-regions on`, an object whose class is declared to have a cavity that holds a target class owns one more hiding region, of kind `interior`: the space under it. With `--interior-regions off` (the default of `test_full_pipeline.py`) `interior_regions.ENABLED` is `False` and the module does nothing. `main()` sets the switch from the flag at the start of every run (`interior_regions.configure`), which also clears the run's log notes. The flag exists in `pipeline_args.py` and in `tampura_bridge/run_bridge_on_finddice.py`; `run.ps1` has no parameter for it.

### Declaration

`ObjectInfo.cavity` (`world/boxel_types.py`) is the declared inner footprint and height of the object's class, `None` for a solid body. None of our own scenes declares a cavity, so with the switch on they get no interior region. On find_dice, `tampura_bridge/env_adapter.py` sets it for the five cup classes from `task_spec.HOLLOW_CAVITY`:

| Class | Cavity x, y, z (m) |
|-------|--------------------|
| `a_cups_ud` | 0.040, 0.040, 0.0537 |
| `b_cups_ud` | 0.045, 0.044, 0.0558 |
| `c_cups_ud` | 0.050, 0.048, 0.0591 |
| `d_cups_ud` | 0.054, 0.054, 0.0606 |
| `e_cups_ud` | 0.056, 0.057, 0.0624 |

### The region

`cast_for` casts the region of one registered object and adds it to the registry. It casts nothing when the switch is off, the class declares no cavity, no target class fits in the cavity (`holds`: the target's height is at most the cavity's, and its footprint fits at either quarter turn), or the object is not resting on the table (its bottom is more than 0.01 m above it).

- Bounds (`region_bounds`): the cavity's footprint centred on the object's estimated box, from the table top to the cavity's height (never above the box's top).
- The region is a SHADOW boxel with `region_kind = 'interior'`, id `interior_of_<object>` (a suffix `__NN` when the carve leaves several parts, `__rK` on a name clash), `created_by_boxel_id` the object, `on_surface = 'table'`.
- It is carved against every OBJECT box except its cover's and every existing SHADOW fragment, so a point belongs to at most one hiding region; carve remainders under 1 cm wide are not kept.
- It is wired as a lateral fragment: registry, belief (`unknown`), the planner's facts, the sense and its grid, the kin stream. The cover's `interior_boxel_ids` lists it (not `shadow_boxel_ids`, which the rediscovery cleanup and the lost-object retirement walk). A region cast after the first observation gets the cover as its entry in `shadow_occluder_map`; at the first observation the blocker census fills the entry as for any fragment (with `--eye arm`, no census runs and there is none). It is a fixed region of space: when the cover is moved the region stays where it was. It is searched by moving the cover away and looking.
- No domain, planner or sense change is needed.

`cast_for` runs at three places: the first observation (`cast_first_observation`, in `build_registry` before the shadow list is taken), `register_new_detections`, and the sense's discovery of a body (`_register_discovered_bodies`; both with `first_observation=False`).

### Status rule

At the first observation every such region is unknown. At a later registration of a hollow body, the region is unknown unless its whole footprint lies in free-space boxels (a 5 x 5 lattice tested at 5 mm over the table; `observed_before`), which were observed empty before the body came to stand there; then none is cast and the ledger row `interior_region` records `cast=False`.

### Seen under a cover

A detection of the target inside the box of a cover that still stands over its interior region is no pose the robot can use: no wrist look sees it and no grasp reaches it. It is not registered as an object, and that is all that happens: `interior_regions.note_seen_under` writes the sighting once per target and region to the log and the ledger (row `seen_under`). It changes nothing the planner is given: every unknown region stays on offer, the belief is not changed, and the target is registered by the first observation that shows it with the cover away. At the first observation `_take_out_covered_targets` removes such a target from the registry before the regions are cast, and notes it in the same way.

### With the sense

When the cover is away and a sense render shows the target inside the interior region, the grid's lowest slice (2 cm above the table) lies above a target shorter than that, so the grid alone would read the region empty. `holds_detection` (the detection's box centre inside the region, with 5 mm tolerance) makes the sense report the target as found (`found_by: detection` in the eye's record, and the sweep does not remove such a region as empty).

### With the look

With a look, `standing_cover_of(registry, region)` returns an interior region's cover while it still stands over the region (the region's centre inside the cover's footprint). The cover hides the region and is never its content: `look_views` counts it as a movable blocker (`blocks_look_at`), and `look_action` counts it among the occluders, so a look waits until a plan has moved the cover away. A still-blocked interior region whose cover stands takes no strike unless it is the planned `?h`. The look judges the region with the sense grid and does not use `holds_detection` (see Not covered).

---

## Region Reach Aim

**Always on.** A pick of a hidden object out of a SHADOW region normally aims at the region's centre, and the kin stream (`compute_kin_solution`) rejects a target outside the reach envelope (`ee_reachable`) before IK. A region that straddles the reach limit can have a reachable part though its centre is out of reach. `BoxelStreams.region_reach_aim(obj_id, boxel, grasp)` is called only after the centre failed `ee_reachable`; where the centre is reachable nothing changes.

- It returns `None` unless the boxel is a SHADOW region.
- It tiles the region's footprint with a `REGION_AIM_GRID` = 9 lattice per axis, inset by half the object's footprint where the region is wider than the object (for an object without a boxel, half the class lower bound `NOMINAL_HIDDEN_EXTENTS_MIN`), and keeps the lattice points at which the grasp's end-effector target (the lattice point plus the grasp offset in x and y, at the region centre's height plus the grasp offset in z) is reachable.
- The aim is the centroid of those points (the reachable part of a box at one height is convex); if rounding makes the centroid unreachable, the nearest reachable lattice point is taken. With no reachable point it returns `None` and the kin stream rejects the target.
- `compute_kin_solution` then uses the aim for the target position and passes it to `contact_target(..., aim_xy=aim)`, so the contact pose the IK check tests is the same. It counts `region_aim_shifts` and logs a line once per (object, region, aim).
- Place destinations (FREE_SPACE) and known objects (OBJECT) are never re-aimed: the executor places at the cell's centre and picks at the object's own box.

---

## In the TAMPURA Bridge

| Item | What the code does |
|------|--------------------|
| `tampura_bridge/run_bridge_on_finddice.py` | Takes `--look` (`off`, `on`, `boxel`, `centred`; default `boxel`), `--eye` (`fixed`, `arm`; default `arm`) and `--interior-regions` (`off`, `on`; default `on`), so with no option it runs another mode than `test_full_pipeline.py`, whose defaults are `off`, `fixed` and `off`. All three are always recorded in the episode's switches, at their defaults too; a record written before this rule has no `look` or `eye` key where they were off and fixed. It has no `--eye-start-joints`. |
| `tampura_bridge/policy.py` | Chooses the domain file: `look_domain.domain_file` when a look is on, else `m8_domain.domain_file`. With `eye = arm` it declares no fixed eye to the gate hooks: the camera view and projection are empty tuples, so gate G20 lets through only the wrist cameras at their forward-kinematics pose (an absent value would leave every render unchecked). |
| `tampura_bridge/env_adapter.py` | Sets `cavity` on the five cup classes from `task_spec.HOLLOW_CAVITY` (used only with `--interior-regions on`). |
| `tampura_bridge/tests/test_arm_eye_home.py` | Checks `arm_eye.TAMPURA_HOME_JOINTS` against TAMPURA's `DEFAULT_ARM_POS`. |
| `tools/gen_bridge_domain.py` | `--look` and `--look-centred` write the look domains; `--check` tests that each file is current. |
| `tools/bridge_gates.py` | G10 regenerates both look domains and compares; a run's `domain` ledger row whose switches record a look is compared with the SHA of that mode's regenerated look domain. G3 accepts the step status `look_outcome`. G5 accepts the belief channel `planned_look_render` only for a region named in that step's `look_reveals` row. G15L requires each look step to have its `look_reveals` and `look_result` rows. |

In an adopted world the arm already stands at TAMPURA's home, so `--eye arm` starts there and `arm_eye.place_arm` moves nothing. The planner's home configuration `q_home` is then the start configuration of the run.

---

## Tests

| Test file | What it checks |
|-----------|----------------|
| `tests/test_arm_eye.py` | The geometry of `sensing/arm_eye.py`: the camera pose, the frame test, unseen fine cells, merging, box difference. |
| `tests/test_eye_switch.py` | The flag and its rule, the start configuration, the first image pixel for pixel, the unseen regions, `main()` driven up to the first plan-twin sync, the launcher; with `--eye fixed` none of it runs. |
| `tests/test_eye_follow.py` | After the first image every env render is the wrist camera at the arm's pose; `frame_judgement` cases and the checks that use it; a body registered later casts from the camera that saw it; `view_pose` and `in_frame`; the render audit's rule and hook. |
| `tests/test_eye_wiring.py` | Source-level checks: the follow is installed once under `--eye arm`, the planner gets no camera, no census runs, the bridge driver takes `--eye` and passes and records its value always, the gate's empty matrices, the launcher. |
| `tests/test_eye_images.py` | The eye images (`eye_<k>_camera.png`, `eye_<k>_gui.png`) are written only with `--save-screenshots on` (default `off`), and `BOXEL_EYE_IMAGES=0` in the environment vetoes them even then (`world_eye.images_wanted`). |
| `tests/test_look_domain.py` | The generated boxel look domain is current and tight, and PDDLStream plans with it. |
| `tests/test_look_centred.py` | The centred domain, `CENTRED_SPEC` against the PDDL, the planner's centred init, the handler on a synthetic scene, and `ObserveViews.look_configs` with standoffs, offsets and `max_configs`. |
| `tests/test_look_correspondence.py` | `LOOK_SPEC` against the PDDL atom for atom; the init emits only declared predicates; the handler's before and after state against the spec. |
| `tests/test_look_views.py` | Viewpoints and static look facts on a DIRECT world with the Panda. |
| `tests/test_look_cells.py` | `max_fragment_side` and `look_cell_side`: the cap is `None` unless set. |
| `tests/test_look_caster_view.py`, `tests/test_look_caster_executor.py` | A region touching its caster is judged through the caster, in the plan twin and in the executor, with the same result. |
| `tests/test_look_pose_goal.py`, `tests/test_look_pose_target.py` | `test_look_pose_goal.py`: an object's look goal (its box grown by the pose radius), refuted and forgotten views, configuration names. `test_look_pose_target.py`: a pose look judges its named regions for the mission target. |
| `tests/test_look_interior_cover.py` | A standing cover hides an interior region from a look and is never its content. |
| `tests/test_look_q5.py` | The loop rule: a look that registered a body ends the plan; one that registered nothing goes on. |
| `tests/test_look_small_target.py` | A target of the die's height is judged empty by the look (pinned), the right outcome is a strict expected failure, a 35 mm target is found. |
| `tests/test_interior_regions.py` | The region, its status rule, the carve, and the target sighted under a standing cover, at registry level. |
| `tests/test_region_reach_aim.py` | The aim on a DIRECT world: a reachable centre is unchanged, places and known objects are never re-aimed. |

---

**See Also:**
- [Planning System](Planning_System): The M8 model tweak, the init state and the planner these features extend.
- [PDDL Domain Reference](PDDL_Domain_Reference): The live domain and the actions `look` replaces.
- [Scene Environment](Scene_Environment): The fixed camera and the wrist camera.
- [Execution Pipeline](Execution_Pipeline): How actions are dispatched and how checks run after them.
- [Spatial Reasoning](Spatial_Reasoning): Shadow fragments, the sense grid and the blocker census.
- [Robot Control and Streams](Robot_Control_and_Streams): The kin stream that calls `region_reach_aim`.

---

*This page describes the code as committed.*

[Back to Home](Home)
