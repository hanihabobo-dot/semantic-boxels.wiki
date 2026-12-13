[Back to Home](Home)

# Look and Arm Camera

## Overview

This page covers three switches of the pipeline and one pipeline-wide reach rule: the look action, the camera that takes every image, interior regions, and the region reach aim. They are described here in one place because they share their tests and several code paths.

| Feature | Switch | Default |
|---------|--------|---------|
| The look action: one camera look replaces the `sense` and `observe` actions. | `--look boxel\|centred\|on` | `boxel` (`on` is the same). There is no `off` value: a run without a look cannot be started. |
| The camera: `arm` takes every image with the camera on the robot's hand; `fixed` (the thesis camera setup) takes every image with the table's fixed camera and renders nothing from the hand. | `--eye arm\|fixed` | `arm` |
| Interior regions: a hiding region under an object whose class declares a cavity. | `--interior-regions off\|on` | `on` |
| Region reach aim: a pick out of a hiding region aims at the region's reachable part when its centre is out of reach. | none | Always on. |

`test_full_pipeline.py` (through `pipeline_args.py`) and the TAMPURA bridge driver have the same defaults: `--look boxel`, `--eye arm`, `--interior-regions on`. The bridge driver takes `--eye arm` only. The region reach aim in `planning/streams.py` applies in every run. `--eye arm` requires a look (`--look boxel` or `--look centred`); `--eye fixed` requires `--look boxel`; a look requires the M8 model tweak (`--m8 on`, its default). See [Planning System](Planning_System) for M8.

The look also comes in variants of its generated domain, each behind its own switch: `--pick-blockers on` (a pick needs no body in the hand's way down), `--lw1 literals|fluents` (the boxel look planned with the knowledge model of LW1, Bonet and Geffner, written by hand as PDDL) and `--grid-scope cells` (the full grid of cells). They are listed under The generated domains below.

| File | Role | Main functions or classes |
|------|------|---------------------------|
| `sensing/arm_eye.py` | The switch's rule, the two camera modes, the start of an arm-camera run, the camera geometry, the frame tests, and the part of the table the first image does not show. | `check_mode`, `parse_joints`, `place_arm`, `use_start_view`, `use_fixed_view`, `configure_fixed_only`, `fixed_only`, `follow_arm`, `following`, `start_camera`, `project`, `box_in_frame`, `view_pose`, `in_frame`, `unseen_pieces`, `unseen_boxels`, `SeenRule` |
| `sensing/start_tilt.py` | The start configuration for a given tilt of the arm camera (`--eye-start-tilt`). | `tilt_joints`, `apply` |
| `planning/look_domain.py` | Generates the look domains from the live domain and holds a small reader for PDDL text. | `generate`, `domain_file`, `mode_of`, `PREDICATES`, `LOOK_SECTION`, `LOOK_SECTION_CENTRED`, `action_specs` |
| `pddl/domain_pddlstream_look.pddl` | The generated domain of `--look boxel`. | the `look` action with parameters `(?o ?h ?v ?q)` |
| `pddl/domain_pddlstream_look_centred.pddl` | The generated domain of `--look centred`. | the `look` action with parameters `(?o ?h ?q)` |
| `pddl/domain_pddlstream_look_pickblock.pddl`, `planning/pick_domain.py`, `planning/pick_blockers.py` | The boxel look's domain with the pick-blocker delta (`--pick-blockers on`), and the plan-twin test that emits its facts. | `pick_domain.apply`, `pick_blockers.add_facts` |
| `pddl/domain_pddlstream_look_cells.pddl`, `planning/cells_domain.py` | The boxel look's domain with the delta of the grid of cells (`--grid-scope cells`). | `cells_domain.apply` |
| `pddl/domain_pddlstream_look_lw1_literals.pddl`, `pddl/domain_pddlstream_look_lw1_fluents.pddl`, `planning/lw1_domain.py` | The two forms of the boxel look with LW1's planning model (`--lw1`). | `generate_lw1`, `lw1_domain_file` |
| `sensing/look_views.py` | Chooses viewpoints for the boxel look and computes what each view reveals and what hides it. | `LookViews`, `LookGoal`, `Cert`, `Reveal`, `camera_pose`, `region_goal`, `group_goal`, `cell_groups`, `object_goal` |
| `sensing/look_action.py` | The executor side of `look`: checks the precondition, renders once, writes the effects, and clears the regions the plan did not name that the render shows completely. | `handle_look_action`, `check_preconditions`, `sweep_unnamed`, `LookResult`, `LOOK_SPEC`, `CENTRED_SPEC` |
| `sensing/observe_views.py` | The wrist-camera configurations (M8) and the look's renders. The centred look takes its configurations from here. | `ObserveViews.look_configs`, `look_candidates`, `look_at_pose`, `wrist_observation`, `fixed_observation` |
| `pipeline_args.py` | The command line: the flags `--look`, `--lw1`, `--eye`, `--eye-start-joints`, `--eye-start-tilt`, `--hide-from`, `--pick-blockers`, `--interior-regions` and `--seen-rule`. | `parse_pipeline_args` |
| `test_full_pipeline.py` | The episode: reads the switches, plans, and runs the `look` branch of the loop. | `modes_from_args`, `check_domain_matches_switches`, `plan_or_stop`, `do_look` |
| `world/world_setup.py` | The world stages: the arm's start configuration, the first image, the unseen regions and the interior regions of the first observation. | `build_world`, `first_observation`, `build_registry` |
| `planning/planner_setup.py` | The planner stages: the planner's camera and the look's viewpoints. | `build_planner`, `arm_observe_views` |
| `planning/pddlstream_planner.py` | Emits the look facts in the init state. | `_look_for`, `_look_facts`, `_look_facts_centred` |
| `planning/streams.py` | `region_reach_aim` and its use in the kin stream. | `BoxelStreams.region_reach_aim`, `contact_target` |
| `acting/execution.py` | Registration of new detections, the refresh of object boxes, and the interior-region bookkeeping. | `register_new_detections`, `refresh_object_aabbs` |
| `acting/execution_render.py` | Arm-camera judgement of what an image may say about a body. | `frame_judgement` |
| `world/interior_regions.py` | Interior regions: declaration, casting, status rule, the note of a target sighted under a standing cover. | `configure`, `cast_for`, `cast_first_observation`, `standing_cover_of`, `standing_cover`, `note_seen_under`, `holds_detection` |
| `world/shadow_calculator.py` | The hidden-region rules of the first image's shadows: split only where the caster hides part of a box, merge under a side limit. | `max_fragment_side`, `split_min_side`, `behind_pieces` |
| `tools/eye_render_audit.py` | Checks that every render of an `--eye arm` episode is the wrist camera at its forward kinematics. | `wrist_rule` |
| `tools/gen_bridge_domain.py` | Writes the generated domains. | `--look`, `--look-centred`, `--pick-blockers`, `--cells`, `--lw1`, `--check` |
| `tampura_bridge/policy.py`, `tampura_bridge/run_bridge_on_finddice.py`, `tampura_bridge/env_adapter.py` | Pass the switches into the TAMPURA bridge and declare the cavities of the cup classes. | see In the TAMPURA Bridge |

---

## The Arm Camera as the Robot's Eye

**On by default.** With `--eye arm` (the default) the robot's overview camera is the camera on the Panda's hand. With `--eye fixed` (the thesis camera setup, our own table only) it is the table's fixed scene camera of [Scene Environment](Scene_Environment), and the hand camera renders nothing. Everything in this section describes `--eye arm`, except where a table names `--eye fixed` in a column of its own.

With `--eye arm` the overview camera of the pipeline is the camera on the Panda's hand. The first image is taken with the arm at its start configuration, and every later image is taken where the arm stands. The fixed camera feeds nothing to the robot.

### The switch

| Flag | Values | Default | Meaning |
|------|--------|---------|---------|
| `--eye` | `arm`, `fixed` | `arm` | Which camera is the overview camera. Defined in `pipeline_args.py`; `tampura_bridge/run_bridge_on_finddice.py` takes `arm` only. |
| `--eye-start-joints` | seven joint angles in radians, comma separated | empty | The start configuration of `--eye arm`; it also becomes `q_home`. Defined in `pipeline_args.py` only. |
| `--eye-start-tilt` | degrees below the horizon, -10 to 90 | none | The start configuration of `--eye arm` on our own table as a tilt of the camera (`sensing/start_tilt.py`). Excludes `--eye-start-joints`. Defined in `pipeline_args.py` only. |
| `--hide-from` | `fixed`, `arm` | `fixed` | The eye point the `scalability` and `random-pairs` scenes hide their hidden targets from (`world/hide_from.py`): with `arm`, the arm camera at the start configuration, so that a run with the arm camera starts with the target out of sight. |
| `--seen-rule` | `off`, `on` | `off` | The seen rule of the first image (below). |
| `-Eye` (`run.ps1`) | `arm`, `fixed` | `arm` for `run boxels` | `run boxels` passes `--eye arm`, or `--eye fixed` with `-Eye fixed`. `run tampura` uses the arm camera without any option (the driver's default) and refuses `-Eye fixed`. `-Tilt N` passes `--eye-start-tilt N` (`run boxels` with the arm camera only). `run boxels` also passes `--hide-from arm` (with `-Eye fixed`: `--hide-from fixed`) and `--interior-regions on`. |

`arm_eye.check_mode(eye, look_mode)` is the rule: `--eye` must be `fixed` or `arm`, and `arm` needs `--look boxel` or `--look centred`, because `sense` is the fixed camera's action and without a look nothing in the domain could put the arm camera anywhere. `modes_from_args` in `test_full_pipeline.py` calls it while it reads the switches, before the scene is built.

Refused combinations: `--eye arm` without `--look boxel` or `--look centred` (`check_mode`); any look with `--m8 off` (`modes_from_args` and `look_domain.domain_file` raise); `--eye-start-joints` that is not seven comma-separated numbers (`parse_joints`) or that differs from the caller's home joints; `--eye-start-tilt` without `--eye arm` or together with `--eye-start-joints` (`start_tilt.apply`); a start configuration whose pose touches a task body (`place_arm`). `--eye fixed` is refused with any of `--look centred`, `--lw1`, `--seen-rule on`, `--grid-look group`, `--grasp-fit-first on`, `--hide-from arm`, `--eye-start-joints` and `--eye-start-tilt` (`modes_from_args`: they are written for the hand camera and would do nothing, or wait for an image that never comes). A caller that hands `main()` arguments with no `eye` attribute (the command-line parsers always set one) gets neither camera mode: the table's fixed camera as the base environment has it, with the blocker census and the planner's camera position kept (`st.setup.eye` reads `fixed`, `arm_eye.fixed_only()` is false).

### The start configuration

The start configuration is `q_home`: the arm starts there and returns there. `modes_from_args` takes it from the first of these that is set:

1. `--eye-start-joints` (parsed by `arm_eye.parse_joints`, which requires one angle per arm joint). `--eye-start-tilt` is turned into joints before this step (`start_tilt.apply` writes them into `--eye-start-joints`): TAMPURA's home joints with the base turn set so that the camera faces along +x, the wrist bend set so that the optical axis is the given angle below the horizon, and the hand turn set so that the horizon is level.
2. The caller's `home_joints` (the find_dice bridge passes TAMPURA's `DEFAULT_ARM_POS`).
3. `arm_eye.TABLE_START_JOINTS`, a literal: the start of our own table, a level first view 30 degrees below the horizon (`TABLE_START_TILT_DEG` = 30). `arm_eye.TAMPURA_HOME_JOINTS` is a literal copy of TAMPURA's home joints, the base `start_tilt` bends.

If both `--eye-start-joints` and the caller's `home_joints` are given and differ, `modes_from_args` raises. In a world of our own, `arm_eye.place_arm` resets the arm to the start configuration in the executing client and in the plan twin, holds it there with position control (force `ARM_HOLD_FORCE` = 240), and raises `ValueError` if the pose touches a task body. In an adopted world (the TAMPURA bridge) `place_arm` moves nothing: the arm already stands at its home.

With `--eye fixed` none of the start-view options applies. `q_home` is the caller's home joints, else `robot_utils.REST_POSES` (the tabletop's rest pose), and `build_world` puts the arm there with `place_arm` before the settle, so the fixed camera's first image is taken with the arm where the plan says it is.

### How the eye pose follows the arm

The camera pose is the hand's forward kinematics times the declared wrist mount (`robot_utils.wrist_camera_pose`; proprioception, never a simulator object read). The camera has an image of 640 x 480 pixels, a vertical field of view of `2 atan(240/525)` (about 49.1 degrees), near plane 0.02 m and far plane 5.0 m (`robot_utils.WRIST_CAMERA_*`).

| Function | What it does |
|----------|--------------|
| `start_camera(robot_id, client)` | The env's observation-camera attributes (`camera_position`, `camera_target`, `camera_up`, `fov`, `image_width`, `image_height`, `near_plane`, `far_plane`) for the arm camera at the arm's current joints. |
| `use_start_view(env)` | Sets those attributes on the env and the shadow calculator's own copy of the camera position. |
| `follow_arm(env)` | Replaces the env instance's `_view_and_projection_matrices` with a version that calls `use_start_view` first. Every env render (`detect_objects`, `get_camera_observation`, `refresh_debug_camera_views`, and every caller that renders with the env's matrices) therefore takes the arm camera where the arm stands. Marks the env. |
| `following(env)` | True on an env `follow_arm` marked. Code that holds the env but not the episode state (`acting/execution.py`, `acting/execution_render.py`) reads the switch through this name; the episode's own stages read the episode state's `eye`. |

The order in `build_world` (`world/world_setup.py`) is: `place_arm`, the 50-step settle, `use_start_view` (the first image's camera), `follow_arm`. It then sets the shadow calculator's hidden-region rules: `split_min_side` is the smallest boxel side of the run (`arm_eye.min_boxel_side`: the grid's cell, or the octree's floor) and `max_fragment_side` is `arm_eye.HIDDEN_MAX_SIDE_M` = 0.40 m.

On our own table every image, from either camera, goes through the method's own segmentation (`world/own_eye.py`, `sensing/own_segmentation.py`): the render asks PyBullet for no id mask, and the label image comes from clusters of the colour and depth image, named from the known object models and from the robot's own model; a cluster no model is given to is labelled `UNIDENTIFIED` and blocks sight like any surface. The TAMPURA bridge's env opts out (`OWN_SEGMENTATION = False` in `tampura_bridge/env_adapter.py`).

### What each mode feeds

| Item | `--eye arm` (default) | `--eye fixed` |
|------|-----------------------|---------------|
| First image and every `detect_objects` render | Arm camera where the arm stands. | The table's fixed scene camera. |
| The look's render | The wrist camera at the planned configuration (`observe_views.wrist_observation`), recorded under the camera name `wrist`. | The fixed camera's image (`observe_views.fixed_observation`), recorded under the name `eye`; nothing renders from the hand. |
| Shadow casting from the first scan | The arm camera at the start configuration. A body registered later casts from the camera of the image that saw it (`arm_eye.view_pose` of that render's view matrix). | The fixed camera's position. |
| Part of the table the image does not show | Hidden regions `unseen_NNN`, with the seen rule if `--seen-rule on` (below). | Hidden regions `unseen_NNN` of the fixed camera's first image, without the seen rule. |
| Blocker census (`compute_shadow_blockers`) | Not run, anywhere (`map_blockers_and_bodies`, `do_place`, `world_integrity_check` and `register_new_detections` each skip it). The look facts name what hides a view per configuration. | Not run either (the same four places test `arm_eye.fixed_only()`). |
| Planner's `camera_pos` | `None`. | `None` (`planner_setup.build_planner`). |
| Viewpoints of the boxel look | Camera poses certified inside free-space boxels (The Look Action). | The planner's home configuration, and for a goal home does not show, the retract configurations that are free of collision (`LookViews._fixed_certs`); each is one render of the fixed camera in the plan twin, and its viewpoint boxel is the configuration's view pseudo-boxel (`observe_views.view_boxel`). A region is seen only once the block in front of it stands somewhere else. |
| Pose of a registered body | Known when the commit margin holds (`pose_belief.pose_known`); a pose look from the hand camera brings it down. | Known when a grasp family fits the believed extents (`pose_belief.EYE_ONLY`): no camera could bring the radius down, so the body is picked from the fixed camera's estimate and a failed pick counts as a failed pick. |
| Checks after an action (release check, refresh, re-aim, lost check, registration) | Judged only on what the image holds wholly (the subsection below). | Judged on the fixed camera's image as in [Execution Pipeline](Execution_Pipeline). |
| `sense` and `observe` | Not available (a look is required). | Not available (a look is required). |

The frame tests of `arm_eye` use the hand camera's image size, so `--eye fixed` needs a fixed camera image of 640 x 480 (`use_fixed_view` refuses another size) and takes the fixed camera's field of view from the env. `planner.camera_pos` is `None` in both modes, so the camera-dependent init facts (`placement_hides`, the placement view blocks) are not emitted. A look is always on, so the init state also omits `is_shadow`, `is_object`, `is_tray`, `blocks_view_at` and the `(boxel_fits ?o ?shadow)` facts, which belong to `sense` (the `look_on` tests in `pddlstream_planner._facts_registry`, `_facts_view_blocking`, `_facts_targets_and_tray` and `_facts_boxel_fits`, which `_build_init` calls).

### Judging only what an image holds wholly

With the arm camera a body may stand partly or wholly outside the image (this section applies to `--eye arm`: `arm_eye.following(env)` is true only on an env that `follow_arm` marked, so with `--eye fixed` the checks judge as in [Execution Pipeline](Execution_Pipeline)). `execution_render.frame_judgement(view, bd, det)` decides what a check after an action may say about a registered body `bd`, given the render's view matrix and the body's detection `det`:

| Verdict | Condition | Effect |
|---------|-----------|--------|
| `presence` | The detection lies wholly in the frame (`arm_eye.in_frame`, 8 px margin). | Judged as with the fixed camera, wherever its believed box is: re-pose, disturbed, toppled, off its support. |
| `absence` | No detection, or one the frame cuts, and the believed box lies wholly in the frame. | Judged as a body with no detection: the lost check on its believed region decides. |
| `keep` | Neither. | The body keeps its belief and its support relation; nothing is re-posed from a cut detection. |

The same rule applies in the release check after a place (the released object is judged only when both of its detections lie wholly in their images; otherwise the release is accepted on the tactile checks), in the re-aim before a pick, in `refresh_object_aabbs`, in the retirement of a lost object's shadow fragments (a fragment the image does not hold wholly is kept), and in `register_new_detections` (a body seen by an `eye` image is registered only when its detection lies wholly in the frame; the wrist render of a look registers without this check).

`arm_eye.box_in_frame` tests all eight corners of a box against the image with a margin of `FRAME_MARGIN_PX` = 8 px and a depth beyond the near plane; `in_frame` applies it to the pose recovered from a render's view matrix (`view_pose`).

### The part of the table the first image does not show

With `--eye arm` or `--eye fixed`, `first_observation` (`world/world_setup.py`) adds hidden-region boxels for the part of the table the first image does not show, before free space is generated, so free space at the table top is made only where the image showed the table (`arm_eye.unseen_boxels`). With `--grid-scope cells` (the full grid of cells, with or without `--grid-merge on`) this step does not run: the unknown cells come from the first image's rays (`uniform_grid.ray_unknown_cells`: every cell is sampled strictly inside, `CELL_INSET` in from its x and y faces, and a cell is unknown when a point of it lies outside the image or a surface of the depth image stands before it; `--grid-hidden-rule any|5pct|51pct` sets how much of a cell must be hidden, the share taken over all the cell's points), plus every cell that shares volume with the cavity of a seen hollow body, whatever the rays said there (`uniform_grid.with_cavity_cells`: the find_dice cups; no block of our own table declares a cavity), and there are no shadow fragments, no unseen regions and no seen rule.

- The window is the safe table window (`_SAFE_TABLE_X_RANGE` = (-0.1, 0.70) m and `_SAFE_TABLE_Y_RANGE` = (-0.40, 0.40) m on our table, the task's window in the bridge), from the table top to `arm_eye.unseen_height(env)` above it: the smallest boxel side of the run (`min_boxel_side`), because `UNSEEN_TOP` is `'minimum'`.
- `unseen_pieces` cuts the window into octree pieces (`free_space.split_mixed`): a node whose whole box lies in the image with the 8 px margin (`box_in_frame`) is seen and dropped; a node with no volume in the image is unseen and kept whole, its x and y sides over `HIDDEN_MAX_SIDE_M` = 0.40 m halved where the minimum allows; any other node is halved on every side whose halves stay at least the minimum boxel side long. A partly seen node that cannot be halved is kept whole, uncut, unless the seen rule counts it as seen.
- The seen rule (`--seen-rule on`, our own table with the arm camera only; refused with `--baseline uniform`, and a scene must declare its least object side, `SceneConfig.least_extent`, else the rule does nothing): a voxel the minimum keeps whole while the image shows part of it counts as seen, and is taken out whole (from the hidden regions and from the first free space), when no whole cube of that least side fits in its part out of sight, out of the frame or behind a block (`SeenRule`, `free_space.seen_when_no_room`). It is applied to the first image's unseen regions and to the shadows cast in the first scan.
- `merge_boxes` joins the pieces with the table's own merger (`world/cell_merger.py`) with no x or y side over `HIDDEN_MAX_SIDE_M`; `minus_known` subtracts every OBJECT box and SHADOW fragment of the first scan (`box_minus`; pieces with a side under `UNSEEN_MIN_SIDE_M` = 1 mm are dropped), so each table point lies in at most one hidden region; the pieces are merged again.
- The boxels are named `unseen_000`, `unseen_001`, ... in a fixed order, have type SHADOW, `on_surface = 'table'`, and no parent body. A piece the minimum keeps whole may be longer than `HIDDEN_MAX_SIDE_M`; the run's console lists such pieces.

Bodies inside the image hide what is behind them; that part is done by the shadow code, which follows the same rules (`split_min_side`, `max_fragment_side`: a shadow box is split only where its caster hides part of it, never below the minimum boxel side, and merged under the side limit).

### The render audit

`tools/eye_render_audit.py` runs one headless tabletop episode with `--look boxel --eye arm` (scene `random-pairs`, goal `holding`, `--n-occluders 1-4`, as `run boxels` builds it) and hooks `pybullet.getCameraImage`. It records every render, in the executing client, in the plan twin and in the own segmentation's robot-model client (its self filter renders the robot alone with the image's matrices), and tests whether its view and projection matrices are the wrist camera's at the forward kinematics of that client's robot (the wrist clause of gate G20 of the bridge's gates, with the same tolerance). A render in any other client has no robot and fails. It writes `renders.tsv` and `summary.json`, prints every render that is not the wrist camera at its pose, and exits 1 if there is one, 2 if every render passed but the episode raised, 0 otherwise.

---

## The Look Action

**On by default.** Every run has a look. `--look boxel` (the default) or `--look centred` replaces `sense` and `observe` by one action, `look`: with the arm standing at a configuration `?q` (reached by a `move`), the camera renders once and the outcome is written into the belief. The `sense` and `observe` actions of the live domain ([PDDL Domain Reference](PDDL_Domain_Reference), [Planning System](Planning_System)) are planned only by a caller that hands `main()` arguments without a `look` attribute; the command-line parsers have no value for that.

### The switch

| Flag | Values | Default | Meaning |
|------|--------|---------|---------|
| `--look` | `boxel`, `centred`, `on` | `boxel` | `on` is the same as `boxel`. Defined in `pipeline_args.py` and `tampura_bridge/run_bridge_on_finddice.py`, with the same choices and default. |
| `--lw1` | `off`, `literals`, `fluents` | `off` | Plans the boxel look with LW1's planning model (below). Needs `--look boxel` and `--pick-blockers off`. Defined in `pipeline_args.py` and in the bridge driver. |
| `--pick-blockers` | `off`, `on` | `off` | A pick is blocked while a body stands in the hand's way down (below). Needs `--look boxel`. Defined in `pipeline_args.py` and in the bridge driver. |
| `-Look` (`run.ps1`) | `boxel`, `centred`, `on` | empty | `run boxels` passes `--look boxel` unless `-Look` names the other look. `run tampura` looks from a boxel without any option (the driver's default). |

`look_domain.mode_of` maps a flag value to `boxel` or `centred` (and to `off` for the absent value of a caller's arguments). A look needs `--m8 on`: `modes_from_args` raises `ValueError` otherwise, because the look builds on M8's pose-gated pick (`obj_pose_known`). `check_domain_matches_switches` also raises if the loaded domain file does not match `--look`, `--lw1`, `--pick-blockers` and `--grid-scope`.

### The generated domains

`look_domain.generate(live_text, mode)` builds the look domain from M8's generated domain (`m8_domain.generate`):

- the `:predicates` block is replaced by a tight one (a predicate stays only if an action, a derived predicate or a stream uses it);
- the visibility derivations and the `sense` action are replaced by the look section;
- the `observe` action is removed (a look at an object's own boxel does its job);
- `move`, `pick`, `place`, `place_hiding` and `stack`, and the action costs, are the live text with M8's edits.

`tools/gen_bridge_domain.py --look` writes `pddl/domain_pddlstream_look.pddl`, `--look-centred` writes `pddl/domain_pddlstream_look_centred.pddl`, and `--check` (with `--look` or `--look-centred` for that file, alone for the M8 domain) exits 1 if the file is missing or stale. `look_domain.domain_file` refuses to return a file that differs from `generate(live)`. Gate G10 of `tools/bridge_gates.py` regenerates the two look files, the pick-blocker file and the two LW1 files and compares, and compares the SHA of the domain a run loaded.

Variants of the boxel look's domain, each a text delta on the boxel look's generated text, loaded only by a run with its switch:

| Switch | File | Generator | What the delta adds |
|--------|------|-----------|---------------------|
| `--pick-blockers on` | `pddl/domain_pddlstream_look_pickblock.pddl` | `gen_bridge_domain.py --look --pick-blockers` | The static fact `(blocks_pick ?x ?bx ?o ?b)`, the derived `(pick_blocked ?o ?b)` and the condition `(not (pick_blocked ?o ?b))` on `pick`. The facts come from a collision test of the hand's way down in the plan twin, before every plan (`planning/pick_blockers.py`). |
| `--grid-scope cells` | `pddl/domain_pddlstream_look_cells.pddl` | `gen_bridge_domain.py --look --cells` | The full grid of cells (a block covers several cells): `place_covers`, the derived `cell_taken` and `place_blocked`, a `pick` that also deletes `(obj_at_boxel ?o ?o)`, no `(Boxel ?b)` on `move`, and no stack onto itself. In this domain every `Boxel` is a grid cell (`planning/cells_domain.py`), besides the view pseudo-boxels of the look's configurations, which the planner counts as no place. Needs `--pick-blockers off`. |
| `--lw1 literals`, `--lw1 fluents` | `pddl/domain_pddlstream_look_lw1_literals.pddl`, `pddl/domain_pddlstream_look_lw1_fluents.pddl` | `gen_bridge_domain.py --lw1 FORM` | The boxel look with the knowledge model of LW1 (Bonet and Geffner, AAAI 2014), written by hand as PDDL; no LW1 code runs. A second look action `look_none` (the target is seen in none of its candidate regions) and two deduction steps that the executor dispatches and does nothing for. `literals` uses the knowledge literals `K_at` and `Kn_at`; `fluents` keeps the two fluents of the boxel look. Needs `--look boxel` and `--pick-blockers off`; refused with `--eye fixed` (`planning/lw1_domain.py`). |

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

- A hidden target (one with no OBJECT boxel) gets `(look_for target region)` for every SHADOW region not already known empty. With `--sense-gate off` (the default) every such pair is offered; with `strict` only pairs where `test_target_can_hide_in_shadow` passes (its box test, since `camera_pos` is `None`).
- A registered, unheld body whose pose is not known (`pose_known` false, not parked, not ungraspable, and `pose_belief.look_eligible`: a grasp family fits its believed extents, or it awaits a fitted pose, pick fix B) gets `(look_for b b)`: its pose look.

The init also omits `is_shadow`, `is_object` and `is_tray` (the look domain declares none of them) and raises `ValueError` if it emits a predicate the look domain does not declare.

**Boxel look (`LookViews.facts` in `sensing/look_views.py`).** `arm_observe_views` in `planning/planner_setup.py` builds `LookViews` from the M8 plan-twin helper (`ObserveViews`), with the planner's reach test `streams.ee_reachable`. For each goal (a region, or an object grown in x and y by its pose radius, capped at `LOOK_OBJECT_GROW_MAX_M` = 0.04 m, without the points that lie inside another registered body's believed box) it certifies camera poses inside free-space boxels in two stages with no randomness. The viewpoint boxels are the FREE_SPACE boxels that reach at least `LOOK_BAND_CLEARANCE_M` over the table and start no higher than `LOOK_BAND_TOP_M` over it. With `--grid-scope cells` (the full grid and voxbox) the camera spots above the grid's height limit are searched too (`LookViews._camera_space`: the space from the grid's top up to `SPOT_SPACE_TOP_M` = 0.5 m over the table, in cells of the grid's size over its x and y window, merged into one box by voxbox's rule with `--grid-merge on`; named `spot_...`, never in the registry or in a fact), and every certified view names its configuration's view pseudo-boxel (`observe_views.view_boxel`) as its viewpoint boxel, as the fixed camera's views do, with a `(Boxel v)` fact of its own. With `--eye fixed` this search is replaced by the fixed camera's views (The Arm Camera as the Robot's Eye, above).

1. Stage 1, analytic. Candidate positions on a 2 x 2 lattice in x and y (`LOOK_LATTICE_FRACTIONS` = 0.25, 0.75) inside the boxel, inset by `LOOK_INSET_M` = 0.015 m, at two heights within a band of `LOOK_BAND_CLEARANCE_M` = 0.12 m over the highest believed body near the position (`LOOK_BAND_NEAR_M` = 0.10 m) up to `LOOK_BAND_TOP_M` = 0.45 m over the table, plus the point over the goal projected into the boxel, at the standoff that frames the goal's larger side (0.18 to 0.40 m over its top, clipped to the band). Per position, orientations at tilts `LOOK_TILTS` = 0, 20 and 35 degrees from straight down and wrist yaws `LOOK_YAWS` = 0 and 90 degrees, and (with `LOOK_AT_CENTRE`) a pose aimed at the goal's centre. Candidates the arm cannot reach are dropped. Each is scored by projecting the goal's ray endpoints into the camera and testing the believed boxes.
2. Stage 2, the executor's rule. The best `LOOK_TRIES` = 3 candidates in score order get IK, a collision check and one wrist render in the plan twin; the first whose render shows the goal, with the camera within `LOOK_BOXEL_TOL_M` / 2 of the boxel, passes. That render names every region and object the view covers.

Per goal the boxels are tried in order of horizontal distance to the goal (then larger volume first), at most `LOOK_BOXELS_RANKED` = 4, until `LOOK_BOXELS_PER_GOAL` = 2 of them give a clear view; once one does, a further viewpoint is kept only if its view is clear too. The configuration the arm stands in is also certified (when its camera lies in a free-space boxel and the view reveals a goal), so a look from where it stands needs no move. A configuration is named `look_<goal>_<boxel>_<digest of joints>`. A view reveals a goal when, in the goal's worst slice, the endpoints outside the frame or behind a surface that is no registered body (the robot, a support) are at most the region's tolerance of a region's sense slice, or none of an object's lattice (which also needs the 8 px margin). The region's tolerance is `SENSE_MARGINAL_BLOCKED_FRACTION` = 0.05; with `--grid-scope cells` it is the hidden-cell rule's share (none with `--grid-hidden-rule any`, 0.05 with `5pct`, 0.51 with `51pct`). A registered body in front of the goal does not withdraw the reveal: it becomes a `blocks_look_at` fact, and `look_clear` holds only once no such body stands there. A body standing in or at a region is seen at the endpoints inside its believed box (grown by `LOOK_CONTENT_TOL_M` = 5 mm) and hides the ones behind it; the cover standing over an interior region is never its content, and on the full grid no body is a cell's content. The facts emitted per certified `q` in boxel `v` are `(Config q)`, `(config_for_boxel q v)`, `(reveals q r)` and `(blocks_look_at x b q r)`, where `x` is a registered body that currently hides part of the view (`b` its own boxel; only as many bodies as must move to bring the view within tolerance) or would if placed at an on-surface free cell `b` within reach. On the full grid `blocks_look_at` also names the one cell the plan picks `x` from.

A view whose executed image did not give an object's pose is withdrawn for that object (`LookViews.refute`), as the centred look removes its own configuration. A boxel look that left `?h` still blocked withdraws its view for `?h` in the same way (`do_look`).

**The group look (`--grid-look group`, full grid only).** With `--grid-scope cells`, every unknown cell is a goal of its own and a view aimed at one small cell holds few of its neighbours whole. With `--grid-look group` the unknown cells that share a face are grouped before the goals one by one (`look_views.cell_groups`: no group wider than `LOOK_GROUP_MAX_SIDE_M` = 0.20 m in x or y), each group is a goal of its own (`group_goal`; configurations named `look_grp_<first cell>_<boxel>_<digest>`), the camera aims at the group's centre, and a view counts only when it reveals every cell of the group. A cell that some such view reveals clear gets no one-cell view; every other cell keeps the one-cell aim. The domain and the executor are those of every run. It is refused without `--grid-scope cells` and with `--grid-merge on`.

**Centred look (`ObserveViews.look_configs`).** For a registered body, the configurations are the M8 ones: the camera straight over the box centre at 0.20 or 0.30 m over its top, at wrist yaw 0 or 90 degrees, with IK, no collision, the whole box in the image with 8 px to spare and no lattice point hidden by another body. For a region, `_look_facts_centred` also tries the camera at standoffs 0.20, 0.30, 0.40 and 0.50 m, at horizontal offsets 0, 0.15, 0.25 and 0.35 m from the centre (toward the robot base or to either side), aimed at the centre, and keeps the first `CENTRED_REGION_MAX_CONFIGS` = 4 passing poses in that order. For a goal with no passing pose the log says why each pose tried failed (`explain_notes`).

### Executor side

`handle_look_action` in `sensing/look_action.py` does what the PDDL names and nothing else. `LOOK_SPEC` (boxel) and `CENTRED_SPEC` (centred) are the contract between the action and the code; `tests/test_look_correspondence.py` compares them with the PDDL atom for atom.

1. **Preconditions** (`check_preconditions`; a failure returns `look_stale_precondition` and writes nothing): the hand is empty; `?h` is in the registry and `?o` is a task body; the arm readback is within `AT_CONFIG_TOL_RAD` = 0.05 rad of `?q` on every joint; for the boxel look with the hand camera, the camera lies inside `?v` inflated by `LOOK_BOXEL_TOL_M` = 0.01 m (with `--eye fixed` the camera stands in no boxel and this check is skipped, and so it is with `--grid-scope cells` for a `?v` that is a view pseudo-boxel, `view__...`). `look_clear` is judged by the render, and `look_config` (centred) is not checked by the executor.
2. **One render.** `observe_views.wrist_observation` renders once with the wrist camera and detects every task body; with `--eye fixed`, `observe_views.fixed_observation` takes the fixed camera's image instead.
3. **Named regions.** The regions and objects the render may write are those of the plan's own `(reveals ?q r)` facts for this `?q` (the centred look, and every look with `--eye fixed`: `?h` alone). With `--grid-merge on`, `?h` stands for its cells. Each named region is judged for the mission target (`_judged_body`: the mission target, whatever the look's `?o`) by `sense_shadow_from_render`, counted again with the look's own rule (`_judge`, `_hidden`): every endpoint outside the image counts as hidden, and so does every endpoint behind an occluder, the robot or an unidentified surface; a body standing in or at the region is seen where it stands (inside its believed box grown by `LOOK_CONTENT_TOL_M`) and hides what is behind it; a region hidden beyond the tolerance (0.05, or the hidden-cell rule's share on the full grid, where any surface before a point hides it, no body is content and the share is over all the region's endpoints, not its worst slice: `uniform_grid.SHARE_PER_SLICE` = False) is `still_blocked`. Outcomes: found (the target is registered at its detection and the region marked found), seen empty (the fragment leaves the registry and is marked not found; the registry is marked dirty, so the loop's next reboxelize cuts free cells into the space), `contains_nontarget` (removed only if what stands in it can be registered, else `unlocalizable` and blocked), or `still_blocked` (the region is cut to the box of its unseen points, `LookResult.shrunk`, except a whole cell of the full grid).
4. **Named objects.** A named object the render shows completely is re-posed (`pose_belief.record_detection`, the A rule: the box keeps its size, or the detection's if larger, and moves to the detection).
5. **The sweep (`sweep_unnamed`).** Every hidden region and grid cell the plan did not name is judged on the same render with the same count. One the render shows completely and without the target leaves the world model as a named one does (`LookResult.swept`; a body in it only when that body can be registered); one shown only in part stays as it is, whole and unknown, with no strike; a region the target's detection overlaps or touches is left to M-1 and the next plan. Its belief rows carry the channel `look_sweep_render`.
6. **Monitor rule M-1.** `register_new_detections` registers any body the render shows that has no boxel.
7. **Strikes.** A named region still blocked (or `unlocalizable`) takes a strike; at `STRIKE_PARK` = 3 it is parked as unresolved. An interior region whose cover still stands over it takes no strike unless it is the planned `?h`.
8. **Continue or replan.** The plan goes on when `?o` is believed at `?h` and its pose is known. Otherwise `LookResult.reason` is `look_not_found`, `look_pose_incomplete` or `look_blocked`, and the loop replans.

With `--lw1`, both looks of both forms run through this handler. `look_none` is the same look with the other assumed outcome (the target is seen in none of its candidate regions in clear view); whether its plan goes on is decided by `acting/lw1_steps.judge`, and `sensing/lw1_look_spec.py` holds its contract with the PDDL.

Loop rules in `do_look` (`test_full_pipeline.py`, the `look` step of the plan's execution). Every look writes the ledger rows `look_reveals` and `look_result`. A stale precondition ends the plan (step status `stale_precondition`). A look that does not continue ends the plan (status `look_outcome`): after `look_pose_incomplete` the view is withdrawn (the boxel look) or its configuration removed (the centred look), and three such looks park the object until its box moves; a centred look that left `?h` blocked removes its configuration, and a boxel look that left `?h` still blocked withdraws its view for `?h`. A look that continues but registered a body the belief did not hold also ends the plan (status `look_outcome`); one that registered nothing goes on with the plan (status `ok`). Each plan that ends here is followed by a replan.

### Not covered

- The look does not write what `sense` and `observe` wrote beyond the named regions and the sweep: bodies the plan did not name, the free-space partition and the lost verdict. These stay with the loop's other rules (the integrity monitor, M-1, the next reboxelize).
- The look judges a region with the sense grid, whose lowest layer lies `SENSE_LOW_SLICE_OFFSET` = 0.02 m above the region's base (half the region's height for a region under 4 cm). A target lower than that (the find_dice die is 17.8 mm tall) stands under every grid point and hides none, so the look itself can judge its region empty; the body is registered only if M-1 registers it from the render's detections. The test `tests/test_look_small_target.py` pins this outcome for a target of the die's height, marks the right outcome (found in its region) as a strict expected failure, and checks that a 35 mm target is found. `sensing/look_action.py` does not use the interior-region detection rule below.
- `observe_views.look_cell_side()` computes the side one look holds (0.85 of the image's short side at the lowest standoff, less the margins), but no code outside the tests calls it: regions are not cut to a look's size. The shadow calculator's `max_fragment_side` is set to 0.40 m (`arm_eye.HIDDEN_MAX_SIDE_M`) by `build_world`, a limit on how far a merge may reach, not a cut to what one look holds.
- The look is not available together with a held object: `handempty` is a precondition.

---

## Interior Regions

**On by default.** A hiding region is normally the space behind an object as the camera sees it ([Spatial Reasoning](Spatial_Reasoning)); an OBJECT boxel is solid, so the space its box takes is no hiding place. With `--interior-regions on` (the default), an object whose class is declared to have a cavity that holds a target class owns one more hiding region, of kind `interior`: the space under it. With `--interior-regions off`, `interior_regions.ENABLED` is `False` and the module does nothing. `main()` sets the switch from the flag at the start of every run (`interior_regions.configure`), which also clears the run's log notes. The flag exists in `pipeline_args.py` and in `tampura_bridge/run_bridge_on_finddice.py`; `run.ps1` has no parameter for it, and `run boxels` passes `--interior-regions on`.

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
- It is wired as a lateral fragment: registry, belief (`unknown`), the planner's facts, the sense and its grid, the kin stream. The cover's `interior_boxel_ids` lists it (not `shadow_boxel_ids`, which the rediscovery cleanup and the lost-object retirement walk). A region cast after the first observation gets the cover as its entry in `shadow_occluder_map`; at the first observation there is none, since no blocker census runs in a look run. It is a fixed region of space: when the cover is moved the region stays where it was. It is searched by moving the cover away and looking.
- No domain, planner or sense change is needed.

`cast_for` runs at three places: the first observation (`cast_first_observation`, in `build_registry` before the shadow list is taken), `register_new_detections`, and the sense's discovery of a body (`_register_discovered_bodies`; both with `first_observation=False`).

### Status rule

At the first observation every such region is unknown. At a later registration of a hollow body, the region is unknown unless its whole footprint lies in free-space boxels (a 5 x 5 lattice tested at 5 mm over the table; `observed_before`), which were observed empty before the body came to stand there; then none is cast and the ledger row `interior_region` records `cast=False`.

### Seen under a cover

A detection of the target inside the box of a cover that still stands over its interior region is no pose the robot can use: no wrist look sees it and no grasp reaches it. It is not registered as an object, and that is all that happens: `interior_regions.note_seen_under` writes the sighting once per target and region to the log and the ledger (row `seen_under`). It changes nothing the planner is given: every unknown region stays on offer, the belief is not changed, and the target is registered by the first observation that shows it with the cover away. At the first observation `_take_out_covered_targets` removes such a target from the registry before the regions are cast, and notes it in the same way.

### With the sense

In the sense path (`handle_sense_action`, reached only by a caller that names no look), when the cover is away and a sense render shows the target inside the interior region, the grid's lowest slice (2 cm above the table) lies above a target shorter than that, so the grid alone would read the region empty. `holds_detection` (the detection's box centre inside the region, with 5 mm tolerance) makes the sense report the target as found (`found_by: detection` in the eye's record, and the sweep does not remove such a region as empty).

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
| `tampura_bridge/run_bridge_on_finddice.py` | Takes `--look` (`on`, `boxel`, `centred`; default `boxel`), `--eye` (`arm` only; default `arm`), `--interior-regions` (`off`, `on`; default `on`), `--lw1` (`off`, `literals`, `fluents`; default `off`) and `--pick-blockers` (`off`, `on`; unset it is `off`, by the pipeline's own rule `pipeline_args._check_pick_blockers`), the same defaults as `test_full_pipeline.py`. All of them are always recorded in the episode's switches, at their defaults too, and the policy turns every switch into a pipeline argument (`--key value`). It also takes the flags of the full grid and voxbox with the pipeline's defaults: `--baseline` (`semantic`, `uniform`), `--grid-scope` (`free`, `cells`), `--grid-merge` (`off`, `on`), `--grid-cell-cm`, `--grid-hidden-rule` (`any`, `5pct`, `51pct`) and `--grid-xy` (`w`, `tampura`); the first three are always recorded, `--grid-cell-cm` only when given, the last two only when not at their defaults, and the pipeline's `main()` refuses the pairs it does not take. It has no `--eye-start-joints`, `--eye-start-tilt`, `--hide-from` or `--seen-rule`. |
| `tampura_bridge/policy.py` | Chooses the domain file: the generated file of the `--lw1` form when one is named (`lw1_domain.lw1_domain_file`), else `look_domain.domain_file` (with the pick-blocker flag, and the cells delta with `--grid-scope cells`) when a look is on, else `m8_domain.domain_file`. With `--grid-scope cells` the ledger's `episode` row names `grid_scope` `cells`, and `main()` gets the `--baseline` value. With `eye = arm` it declares no fixed eye to the gate hooks: the camera view and projection are empty tuples, so gate G20 lets through only the wrist cameras at their forward-kinematics pose (an absent value would leave every render unchecked). |
| `tampura_bridge/env_adapter.py` | Sets `cavity` on the five cup classes from `task_spec.HOLLOW_CAVITY` (used by the interior regions with `--interior-regions on`, and with `--grid-scope cells` by the full grid's cavity cells, `uniform_grid.with_cavity_cells`), and opts out of the own segmentation (`OWN_SEGMENTATION = False`). |
| `tampura_bridge/tests/test_arm_eye_home.py` | Checks `arm_eye.TAMPURA_HOME_JOINTS` against TAMPURA's `DEFAULT_ARM_POS`. |
| `tools/gen_bridge_domain.py` | `--look` and `--look-centred` write the look domains; `--pick-blockers`, `--cells` and `--lw1 FORM` write the variants; `--check` tests that each file is current. |
| `tools/bridge_gates.py` | G10 regenerates the two look domains, the pick-blocker domain and the two LW1 domains and compares; a run's `domain` ledger row (G10r) is compared with the SHA of the file its switches require (the `--lw1` form, else the look mode with its pick-blocker flag, and the cells delta when the run's `episode` row names `grid_scope` `cells`). G3 accepts the step status `look_outcome`. G5 accepts the belief channel `planned_look_render` only for a region named in that step's `look_reveals` row, and the channel `look_sweep_render` for the regions a look's sweep clears. G15L requires each look step (`look` and `look_none`) to have its `look_reveals` and `look_result` rows. |

In an adopted world the arm already stands at TAMPURA's home, so `--eye arm` starts there and `arm_eye.place_arm` moves nothing. The planner's home configuration `q_home` is then the start configuration of the run.

---

## Tests

| Test file | What it checks |
|-----------|----------------|
| `tests/test_arm_eye.py` | The geometry of `sensing/arm_eye.py`: the camera pose, the frame test, the unseen pieces (octree split, never under the minimum boxel size, merge under 40 cm), box difference. |
| `tests/test_eye_switch.py` | The flag and its rule, the start configuration, the first image pixel for pixel, the unseen regions, `main()` driven up to the first plan-twin sync, the launcher. |
| `tests/test_fixed_view.py` | `--eye fixed`: the refusals, every image of the set-up rendered with the fixed camera's view matrix, the arm at the rest pose, the plan-time views (`LookViews._fixed_certs`), the look's image and camera name, the launcher. |
| `tests/test_start_tilt.py` | `--eye-start-tilt`: the start configuration for a tilt, aimed along +x with a level horizon (DIRECT clients only). |
| `tests/test_seen_rule.py` | The seen rule (`--seen-rule on`) on the first picture: a voxel counts as seen when no whole cube of the scene's smallest object fits in its part out of sight. |
| `tests/test_eye_follow.py` | After the first image every env render is the wrist camera at the arm's pose; `frame_judgement` cases and the checks that use it; a body registered later casts from the camera that saw it; `view_pose` and `in_frame`; the render audit's rule and hook. |
| `tests/test_eye_wiring.py` | Source-level checks: the follow is installed once under `--eye arm`, the planner gets no camera, no census runs, the bridge driver takes `--eye` and passes and records its value always, the gate's empty matrices, the launcher. |
| `tests/test_eye_images.py` | The eye images (`eye_<k>_camera.png`, `eye_<k>_gui.png`) are written only with `--save-screenshots on` (default `off`), and `BOXEL_EYE_IMAGES=0` in the environment vetoes them even then (`world_eye.images_wanted`). |
| `tests/test_look_domain.py` | The generated boxel look domain is current and tight, and PDDLStream plans with it. |
| `tests/test_look_centred.py` | The centred domain, `CENTRED_SPEC` against the PDDL, the planner's centred init, the handler on a synthetic scene, and `ObserveViews.look_configs` with standoffs, offsets and `max_configs`. |
| `tests/test_look_correspondence.py` | `LOOK_SPEC` against the PDDL atom for atom; the init emits only declared predicates; the handler's before and after state against the spec. |
| `tests/test_look_views.py` | Viewpoints and static look facts on a DIRECT world with the Panda. |
| `tests/test_look_cells.py` | `look_cell_side` (the side one look holds) and the shadow calculator's `max_fragment_side` as a cut: with no cap the fragments are returned as they are, a side over the cap is cut into equal cells that tile it. |
| `tests/test_look_groups.py` | The group look (`--grid-look group`): the groups of unknown cells, no group wider than 20 cm, a view counts only when it reveals every cell of the group, the default is the one-cell look. |
| `tests/test_look_fix1.py` | `look_views.without_other_bodies` (an object's widened look goal drops the points inside another body's box) and `look_action._hidden` (a still-blocked region is cut to the look's own unseen box). |
| `tests/test_free_fit_and_look_free.py` | A free cell fits a body when its base fits; a region a look clears leaves the model and the registry is marked dirty. |
| `tests/test_camera_spots.py` | The camera spots above the height limit of the full grid and voxbox: cells of the grid's size above the limit, one merged box with `--grid-merge on`, the band picks them and the registry gets none, a view names its configuration's stand-in, and the hand camera's look takes a stand-in in a grid run only. |
| `tests/test_voxel_info.py` | `--grid-scope cells`: labels from voxel information only; the look judges with the same hidden rule (`look_action._hidden`, `look_views`). |
| `tests/test_look_words.py` | The look's step as a sentence on the console. |
| `tests/test_lw1_look_spec.py` | `LW1_LOOK_SPECS` against the generated LW1 domains, atom for atom, for `look` and `look_none` of both forms. |
| `tests/test_eye_panes.py` | Under the GUI, the debug camera panes end on the robot's image. |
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
