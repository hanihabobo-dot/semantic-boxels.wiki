[Back to Home](Home)

# Execution Pipeline

## Overview

This page documents the end-to-end pipeline. The main entry point `test_full_pipeline.py` orchestrates six phases: environment setup, perception, registry creation, scenario construction, the planning and replanning loop, and reporting. `main()` is a sequence of stage functions, each taking the episode state `st` first (`EpisodeState` in `episode_state.py`, with the groups `st.opts`, `st.setup`, `st.counts`, `st.hand`, `st.arm`, `st.strikes`, `st.round` and `st.ending`). The set-up stages live in `world/world_setup.py` (`build_world`, `first_observation`, `build_registry`, with `partition_extent`) and `planning/planner_setup.py` (`build_planner`, `export_initial_problem`, `arm_observe_views`); `planning/episode_goals.py` holds `goal_satisfied` and `build_stack_goal`. `acting/execution.py` provides the physical action primitives (pick, place, stack, sense, observe; the look's handler is in `sensing/look_action.py`) and the perception bookkeeping that runs between actions, with `acting/execution_hand.py` (what the hand touches and what its joints read back) and `acting/execution_render.py` (what one render says about one body). `console/run_logger.py` provides the run logger with its event ledger and the run reporting, and `pipeline_args.py` the CLI parser. `console/console_ui.py` draws the curated terminal output of the default `--log-level smart` (its words are in `console/console_phrases.py`, its drawing in `console/console_screen.py` and its narration in `console/console_narration.py`), and `world/world_eye.py` records the state of the world and of the belief at every decision point.

A run starts from `python3 test_full_pipeline.py ...` (see **CLI Reference**) or from the one-word launcher `run` (see **Launcher**).

---

## Pipeline Phases

`main()` proceeds through six phases. Before the first one, `announce_run` echoes the run configuration and `main()` sets the per-run switches from the parsed CLI namespace `args`, in this order:

- the model switches `pose_belief.SWITCHES`: M8, M9, M10 and the pick aperture rule (described under **observe** and **pick** below);
- the pick close's squeeze, `robot_utils.GRIP_SQUEEZE` (from `--grip-squeeze-mm`);
- whether the world eye saves images, `world_eye.SAVE_IMAGES` (from `--save-screenshots`);
- `modes_from_args`: the look mode (`--look`) and the camera (`--eye`), checked before anything runs: `--eye arm` needs `--look boxel` or `--look centred` (`arm_eye.check_mode`), and a look needs `--m8 on`; a violation raises. It also chooses the domain file when the caller gave none, reads whether sense-over-region facts are offered to the planner (from `--sense-over-region`) and builds the search options (from `--search-effort-weight` and `--search-initial-complexity`);
- the die-slip fixes that are on, `slip_fixes.configure(args.slip_fixes)`: an unknown name is refused here, before anything runs (see **Slip fixes** below);
- whether interior regions are on, `interior_regions.configure(args.interior_regions)` (see [Look and Arm Camera](Look_and_Arm_Camera));
- M7, `execution.M7` (from `--m7`, on by default; see **M7: rediscovery and suspension** below).

With M8 on, the planner loads the generated domain `pddl/domain_pddlstream_m8.pddl` (the live domain plus M8's declared delta); with M8 off it loads `pddl/domain_pddlstream.pddl`. With `--look boxel` or `--look centred` it loads the matching look domain, `pddl/domain_pddlstream_look.pddl` or `pddl/domain_pddlstream_look_centred.pddl` (M8's domain plus the look action's delta, see [Look and Arm Camera](Look_and_Arm_Camera)). `check_domain_matches_switches` refuses a domain file that does not match the switches and prints the line `model tweaks: {...}; domain <file>`, and `console_ui.header()` prints the mission on the curated console at the start of the run.

### Phase 1: Environment Setup

1. `main()` instantiates `BoxelTestEnv(gui=..., scene_config=...)` with the selected scene preset (see [Scene Environment](Scene_Environment)). A caller may pass an environment of its own. `build_world(st, env)` (`world/world_setup.py`) does the rest of this phase.
2. Compute `auto_cell` = the largest object extent + 0.01 m (the tray excluded; `partition_extent` in `world/world_setup.py`) and resolve the effective minimum boxel size for the chosen baseline (see [Spatial Reasoning](Spatial_Reasoning)). The semantic octree's leaf floor is `auto_cell`, or the explicit `--min-boxel-size`; the uniform grid uses the larger of `--uniform-cell-size` and `auto_cell`. The value is recorded as `effective_min_boxel_size` in the run config. An occluder counts with its own size; a target counts with the scene's declared size bound (`SceneConfig.target_extent`) when the scene declares one, so a hidden target's true size never sets the partition, and with its own size otherwise.
3. Run **50 physics settling steps**, then `env.update_object_positions()`. With `--eye arm` the arm is first placed at its start configuration (`--eye-start-joints`, else the caller's home joints, else `arm_eye.TAMPURA_HOME_JOINTS`; it becomes `q_home`), and after the settle the overview camera is the arm camera at that configuration (see [Look and Arm Camera](Look_and_Arm_Camera)).
4. When the scene config asks for hidden targets (`--n-hidden`, or the hidden count a `random-pairs` scene draws), the oracle checks the guarantee once after the settle. A shortfall (physics drift after spawn) prints a warning and the run continues.

### Phase 2: Boxel Calculation

`first_observation(st, env)` runs this phase.

1. `env.get_camera_observation()` renders RGB, depth and instance segmentation from the fixed camera (TinyRenderer, GUI and headless alike), estimates per-object AABBs with `perception.detect_objects_from_render`, and produces object and shadow boxels from the estimates. With `--eye arm` the render is the arm camera's, and the part of the safe table window the first image does not show joins the known boxels as hidden regions (`arm_eye.unseen_boxels`), so free space is made only where the image showed the table.
2. `env.generate_free_space()` produces free-space boxels (octree or uniform grid).
3. For the semantic baseline, `merge_free_space_cells()` merges adjacent free cells; the uniform baseline skips this.
4. `env.annotate_free_space_surface()` tags table-contacting free boxels.

An object is detected when its segmentation id covers at least `DETECTION_MIN_PIXELS` (6) pixels. Its depth pixels are unprojected to a world-frame point cloud, and the cloud's AABB is completed by two priors for the surfaces a fixed camera never sees: the bottom is extended down to the highest support under the footprint (another detection whose top is at or below the bottom, else the table; a cloud wholly below the table is left alone, as a body that fell off), and the shorter horizontal side is extended to match the longer one, on the side away from the camera (the tray is exempt). The estimate also carries the yaw and extents of a minimum-area rectangle fitted to the top face (when at least 30 top-face pixels exist); the M9 grasps use it.

### Phase 3: Registry Creation

`build_registry(st, env, overlay_bodies)` builds a `BoxelRegistry` from all boxels (objects, shadows, merged free space). With any model switch on, `record_initial_detections()` (`acting/execution_render.py`) sets each registered object's pose radius from the first render. With `--interior-regions on`, every registered object whose class declares a cavity that holds a target class gets its interior region as an unknown hiding region, and a target the first render shows inside a standing cover's box leaves the registry again, with a note in the log and the ledger (see [Look and Arm Camera](Look_and_Arm_Camera)). The registry is saved to `boxel_data.json` and archived as a run artefact, and the lists of shadow and object boxels are taken. In GUI mode (overlays enabled) the `BoxelVisualizer` draws the registry.

### Phase 4: Hidden-Object Scenario

`choose_target_and_goal(st, env)` constructs the goal based on `--goal` (see **Goal Modes** below). The camera-ray oracle (`oracle_detect_objects()`: a body is visible when a ray from the camera to any of the eight corners of its AABB reaches it) decides which targets are hidden. It is the harness's ground truth: it settles which targets count as hidden when the goal is formed and what the log lines say, and the planner never reads it. `map_blockers_and_bodies(st, env)` then runs the blocker census, `compute_shadow_blockers()`, which records for each shadow fragment the objects that hide it (`shadow_occluder_map`), and builds the lookup tables that let the dispatcher and the streams turn plan symbols into simulator bodies: boxel id to object name and body id, object name and boxel id to the plan client's body id, the support bodies (plane and table) on each client, and body id to name. With `--eye arm` no census is run, since a look mode reads none of the map (the planner's facts name what hides a view per configuration).

For a `holding` goal the target is a random hidden target (`random.choice`, seeded by `--seed`); when no target is hidden, a random visible target is chosen and picked directly. The "ORACLE: Actually hidden in ..." line names a shadow fragment that contains the hidden target's centre, preferring one the shared sense grid would hit (`perception.grid_would_hit`). When no fragment contains the target, the line says so: a sense cannot reach it, and discovery comes from re-detection once its occluders are cleared.

### Pre-flight (before `main()`; no seed retry, no winnability gate)

The `__main__` block parses the CLI, seeds `random` and `numpy.random` from `--seed`, builds the scene config (find-and-tray-stack switches the tray on), and echoes the effective flags into `run_config`. Before the real (possibly GUI) run starts, a headless DIRECT probe then constructs the exact scene and vets it. It checks two things only:

1. **Scene constructibility**: placement exhaustion ("Could not place ...") and the reach asserts (a spawned body outside the arm's reach disk).
2. **The find-and-tray-stack role split** (at least one visible and at least one hidden target). This is goal formation, not winnability: the goal builder needs one of each to construct the tower goal at all.

There is no seed retry. The seed on the command line is the seed that runs, and `--scene random-pairs` without `--seed` draws a fresh seed and prints it. A rejection prints `[pre-flight] seed N rejected: ...` and aborts before any GUI opens, so eval sweeps need pre-vetted seed corpora (or count such cells as scene failures). `--allow-unwinnable` downgrades the pre-flight's role-split rejection to a warning; the goal builder in `main()` still needs one visible and one hidden target and raises when a role is empty.

The pre-flight does not judge whether a hidden target can be found. A target that sits outside every sense-hittable fragment can still be found by clearing its occluders and looking, since each sense observation registers every body in view (see `handle_sense_action()` below). `perception.grid_would_hit()` is a diagnostic: it picks which fragment the Phase 4 oracle line names.

### Phase 5: Planning Loop

After the phases above, `main()` runs these stages in order:

1. `arm_observers(st, env)` starts the world telemetry recorder (or, with it off, the drop and collision counts observer; see **World counts**).
2. `build_planner(st, env, slip_fixes, args)` (`planning/planner_setup.py`) initialises the belief (every shadow fragment `unknown`), the planner and the world eye. The planning context is passed to each `plan()` call (known-empty shadows, moved occluders, the current configuration, the held object), so replanning starts from the latest world state; the loop also keeps the stream layer's set of ungraspable objects and, with M8, the observe bookkeeping current. `build_planner` sets the search options on the planner (`--sense-gate`, `--corridor-test`, `--search-sample-ratio`, `--search-effort-weight`, `--search-initial-complexity`, `--path-check-step`, `--path-check-diag`); `--planner`, `--unit-costs` and `--max-plan-time` go with every `plan()` call. With `--eye arm` the planner gets no camera position, since no camera stands still in that mode. The ledger's `domain` row records the domain and stream files and the switches.
3. `main()` poses the plan twin from the belief (`env.sync_to_plan_client`) and returns here when `stop_before_planning` is set.
4. `export_initial_problem(st)` exports the initial problem once, from the same `_build_init` the plans use, and archives it in the run directory as `problem_initial.pddl`. It runs before the observe and look views exist, so the file holds none of their facts.
5. `arm_observe_views(st, env)` creates the observe and look views the planner reads from here on (with M8 on).
6. `start_loop(st)` creates the loop's counters, strikes and held-object state, and `initial_home_readback(st)` checks the start configuration against `q_home` when a goal configuration is declared.

The outer loop manages replanning:

```python
while not _loop_done(st):
    if plan_or_stop(st, env, execution):   # plans; True ends the episode
        break
    ...                                    # interior-region restriction: release and replan
    if no_plan_ends_episode(st):           # classifies a missing plan
        break
    if execute_plan(st, env):              # dispatches the plan step by step
        break
```

Each round of `plan_or_stop` first brings the belief up to date: it counts the plan and resets the per-plan disturbance cap, offers again every region whose M7 suspension is over (`belief.release_suspended`, see **M7: rediscovery and suspension**), collects the fragments to withhold from the planner, paroles withdrawn objects (see the bounds below) and, with M8, resets the observe strikes of every object re-registered or re-posed since its last strike. Fragments parked `unresolved` (the regions suspended by M7 among them) are withheld exactly like known-empty ones, while the belief keeps them distinct. For a holding goal the round then checks whether anything is left to search (below). Last it re-boxelizes a dirty registry, mirrors the scene into the plan client (posed from the belief, see **World-Integrity Monitor**), calls `planner.plan()` (the result goes to the run ledger) and takes a world-eye snapshot. `execute_plan` then dispatches the plan action by action (see **Action Handlers**).

The check for a holding goal comes before the planner is called. When no fragment is unknown, the target has no registry boxel and some regions are suspended by M7, it ends the episode with `rediscovery_giveup` without calling the planner. When no fragment is unknown and nothing is suspended, and the target has no registry boxel, it ends the episode with `all_searched`; when the target is registered (a sense observation saw it in plain view), the loop plans a direct pick.

If `planner.plan()` returns `None` while the robot is holding something, `plan_or_stop` plans a minimal **disposal** instead: goal `(handempty)`, a reasoned `place` that respects the placement-blocking facts. If even the disposal is unplannable, the episode ends with `no_plan_while_holding`. The held object is never dropped blindly. For any other missing plan, `no_plan_ends_episode` sets the exit reason (`pick_giveup`, `no_plan_binding_death` or `planner_failed`, see below).

**Termination.** The loop is bounded by the give-ups below and by the eval runner's wall-clock timeout. A holding goal ends when the dispatcher holds the target body (not when the belief says "found"); a stack goal ends when `goal_satisfied()` (`planning/episode_goals.py`) evaluates the goal AST as true against the symbolic `on_relations`. Otherwise the loop ends with one of these reasons:

- `all_searched`: no fragment is unknown and the holding target is not registered. The FAILED line separates fragments observed empty from fragments given up. If the target was seen, then lost, and never resurfaced, the reason is `target_lost`.
- `rediscovery_giveup`: the only regions left are suspended by M7 (see **M7: rediscovery and suspension**). The FAILED line names them and the bodies behind each suspension. A target that was seen, then lost, ends as `target_lost` here too.
- `pick_giveup`: a goal object was withdrawn from the grasp stream after three failed picks (or three transit losses) and no plan remains.
- `stack_giveup`: a (object, support) pair failed three physical stack attempts.
- `knocked_off_table`: the monitor saw a goal-critical object below the table surface.
- `planner_failed`: the planner returned no plan. `no_plan_binding_death` marks a no-plan where action skeletons existed but stream binding never delivered values (see [Planning System](Planning_System)); `no_plan_while_holding` marks a missing mission plan and disposal plan.
- `timeout`: the eval runner kills the cell at its wall-clock `--timeout` and records this reason; a failed run that reaches the report with no other reason gets the same label.

**Bounds on repeated failures.** Each counter below is kept by the loop or by the handler it calls:

| Counter | Counted per | Trips at | Effect |
|---------|-------------|----------|--------|
| Failed picks | object | 3 | The object is withdrawn from the grasp stream (`sample_grasp` offers nothing). It re-enters on parole after four replans, at most twice; a later successful pick clears the counter. |
| Transit losses (empty hand at place or stack entry) | object | 3 | The same giveup as failed picks. A delivered place or stack clears the counter. |
| Senses that stay blocked (and looks that leave a named fragment blocked or unlocalizable) | shadow fragment | 3 | The fragment is parked `unresolved`. |
| Senses that find content the render cannot localize | shadow fragment | 3 | The fragment is parked `unresolved`, with its own counter. |
| Rediscoveries of a registered object inside a fragment | object | 3 | From then on the object's shadows are not re-created. With M7 on, the sensed fragment is also suspended for 120 s (see **M7: rediscovery and suspension**). |
| Physical stack failures | (object, support) | 3 | The episode ends with `stack_giveup`. |
| Observes that do not show the object completely (and looks that end `look_pose_incomplete`) | object | 3 | The object is parked: no more look configurations are offered. |
| Disturbances of one body within one plan | body | 3 | Further disturbances stop forcing a replan in that plan. |
| Consecutive planned moves to `q_home` that fail the at-home test | run | 2 | The episode ends with `home_not_reached` (only with a declared goal configuration). |

### M7: rediscovery and suspension

M7 governs what a sense does when it finds a body the registry already holds, a rediscovery. It is on by default (`--m7 on`, `execution.M7`).

- **On.** The body's fragments that are still hidden are kept instead of being dropped unrendered: the full-registry sweep of the same render has already removed the fragments it saw empty and shrunk the blocked ones, and what remains of the body's fragments goes to its new boxel as unknown. The fragments cast for the body are carved against every other object box and every existing fragment, so no space is held twice. Each discovery writes a `sense_discovery` row to the ledger.
- **Off** (`--m7 off`). The body's old fragments are dropped without a render, and the new ones are carved against the object boxes alone.
- **The give-up and its suspension.** A rediscovery of the same registered body counts a strike; at the third, the body's shadows are not re-created (see the counters above). With M7 on, the rays of that sense met the body and did not see what lies behind it, and no new fragment covers the space again, so the sensed fragment is not removed as empty. It is parked `unresolved` as a suspension of `execution.M7_SUSPEND_S` = 120 s of wall time and withheld from the planner. At the head of the first planning round after that time, `belief.release_suspended` sets the region back to `unknown` and the planner is offered it again; a further rediscovery suspends it again. A suspension also ends, without a release, when the region leaves the belief or another sense observes it empty.
- **Only suspended regions left.** When nothing else is unknown, the episode ends as `rediscovery_giveup`, with no planner call.

The suspension is recorded as `m7_suspension` ledger rows (start and end), and `timing_summary.json` carries `m7_suspend_s` and `m7_suspensions` (per suspension: the region, the bodies and their counts, start, planned end and end in seconds from the ledger's opening, and how it ended: `released`, the region's later status (`forgotten` when it left the belief), `resuspended` or `open_at_end`). With M7 off both keys are absent.

### Phase 6: Results and Cleanup

`judge_success(st, env)` verifies the goal by physics, not just symbolic belief (see **Goal Verification**); a symbolic success the physics rejects ends as `physics_mismatch`. `report_episode(st, execution)` has the world eye take a final snapshot and calls `report_run_outcome()`, which prints the summary (including a `World counts` line, see **World counts**) and writes `timing_summary.json`. `close_episode(st, env)` holds a GUI window for `gui_hold_s` seconds (4 by default) and closes the environment. The entry point then disables telemetry (the recorder or the counts observer) and the world eye, closes the logger and ends through `console_ui.finish(code)` with exit code 0 on success and 1 otherwise. An exception out of `main()` is a crash, not a failed episode: after the same clean-up it is shown through `sys.excepthook` (the console's `Crashed:` line and the traceback on stderr) and the process ends with exit code 70. Ctrl-C and `SystemExit` are not caught. With the curated console installed the process ends with `os._exit` after the flush, because PyBullet's GUI teardown segfaults at interpreter exit.

### Calling `main()` from other code

`main()` reads its options from the module-level `args`; a caller that imports the module sets `test_full_pipeline.args = parse_pipeline_args([...])` first. The TAMPURA bridge (`tampura_bridge/policy.py`) runs whole episodes this way inside TAMPURA's executing world. Beyond the CLI, `main()` takes:

| Parameter | Effect |
|-----------|--------|
| `env` | An environment built by the caller. `None` builds `BoxelTestEnv(gui, scene_config)`. |
| `target_name` | The target symbol. `None` keeps Phase 4's choice. |
| `oracle_phases` | `False` skips the post-settle hidden check and Phase 4's oracle; the target's boxel then comes from perception alone (needs `goal_kind='holding'` and a `target_name`). |
| `domain_file` | The PDDL domain. `None` follows the M8 switch. |
| `after_settle` | A read-only callable, run once between the Phase 1 settle and the first render. |
| `stop_before_planning` | Return right after the first plan-twin sync. |
| `gui_hold_s` | The GUI window hold after the episode (default 4.0). |
| `home_joints`, `goal_at_home`, `home_hold_step_cap` | A declared home configuration `q_home`. With `goal_at_home` the goal becomes `(and (holding T) (at_config q_home))`; every move to `q_home` is judged by an at-home test on the joint readback (`np.allclose`, rtol = atol = 1e-4), optionally after a final hold of at most `home_hold_step_cap` steps, and the loop ends on that goal test. |
| `held_cargo_resolve` | Every move made while holding is re-solved from the readback with the held body as cargo. |
| `draw_boxel_overlays` | Whether the GUI draws the registry's boxels (the default scenes draw them; the bridge's driver passes `True` only for `-Draw boxels`). Without the GUI nothing is drawn. |
| `overlay_bodies` | `True` (the default) draws the overlay with its translucent phantom bodies; `False` draws debug lines and labels alone (`BoxelVisualizer(phantoms=False)`), so the overlay creates no body in the world. The bridge always passes `False`: a body created on the executing client violates G14. |

---

## Goal Modes

The `--goal` flag selects one of three goal modes.

| Goal | Description | Goal AST |
|------|-------------|----------|
| `holding` | Hold the target: a hidden target is found by sensing; when no target is hidden, a random visible target is picked directly. | `('holding', target)` |
| `stack` | Build a randomized tower of `--stack-height` cubes from a `stack` scene. | `('and', ('on', t1, t2), ..., ('on_table', tN))` |
| `find-and-tray-stack` | Sense for a hidden target, then build a 2-cube tower on a tray: a visible cube on the tray, the hidden cube on the visible cube. | `('and', ('on', visible, tray), ('on', hidden, visible))` |

`find-and-tray-stack` switches the tray entity on in the scene automatically. The `stack` and `find-and-tray-stack` goals exercise the `stack` PDDL action and the `compute-stack-kin` stream.

---

## Action Handlers

`execute_plan` first refuses, with an error before any step runs, a plan that contains a heuristic configuration (one the streams emitted without a valid robot). It then hands the actions one by one to `dispatch_step`, which opens a dispatcher context for the step (`dispatch_begin`), takes a world-eye snapshot, labels the telemetry stream and calls the handler stage of the action. Every exit from the step closes the context with a status (`dispatch_end`). `ok` lets the loop run the next step. Any other status is a logged early end that breaks the plan for a replan: `sense_outcome`, `integrity_replan`, `motion_resolve_failed`, `pick_failure`, `place_failure`, `stack_failure`, `empty_hand`, `stale_precondition`, `home_not_reached`, `observe_ok`, `observe_incomplete` (every observe ends its step with its status, see **observe**) and `look_outcome` (see **look**). A step left without a label is recorded as `unlabelled`, which `tools/bridge_gates.py ledger` fails. The context is also what the bridge's runtime hooks read: motion commanded while no context is open is refused there.

The dispatcher handles `move` (`do_move`), `sense` (`do_sense`), `observe` (`do_observe`), `look` (`do_look`), `pick` (`do_pick`), `place` and `place_hiding` (`do_place`; `place_hiding` is executed exactly as `place`: a placement that would hide a known body from the camera) and `stack` (`do_stack`). Each `do_<action>` returns true when the step ends the plan.

### move

`do_move` replays `trajectory.waypoints[1:]` with `move_robot_smooth(steps=30)`. The step count is a minimum, not a fixed schedule: the executor stretches any waypoint pair that would drive a joint past its datasheet velocity (see [Robot Control and Streams](Robot_Control_and_Streams)), and only the last waypoint settles (the `carry_trapezoid` slip fix streams a move made while holding as one acceleration-bounded schedule instead, see **Slip fixes**). If the robot's actual `current_config` has diverged from the trajectory's start waypoint by more than 0.01 rad (joint-space norm), the move is re-solved at runtime with `plan_motion()` from the actual pose; the re-solve keeps the planned goal configuration and is recorded in the ledger. When no motion exists the step ends `motion_resolve_failed`. After the trajectory, `current_config` is read back from the actual joint state, `detect_execution_collisions()` prints any contact the live simulation shows between the arm (or the held body) and another body, and the world-integrity monitor runs. With the `carry_hold_check` slip fix on, a move made while holding also checks the hold at its end (see **Slip fixes**).

### sense

`do_sense` counts the sense, calls `handle_sense_action()` in `acting/execution.py`, writes a `sense_result` ledger row and, when the handler's result does not continue the plan, ends the step `sense_outcome`. See **Sensing** below.

**Where the arm senses from (M8).** The fixed camera sees a region only when the arm stays out of the way. With M8 on, `sense` takes the sensing configuration `?q` as its third parameter and requires `(at_config ?q)` and `(sense_view ?q ?region)`. The `sense_view` facts are static init facts computed in the plan twin (`observe_views.ObserveViews`): for each region, in a fixed order, the current configuration, `q_home` and three retracted configurations on an arc near the robot base (0.30 m from it, at bearings -60, 0 and +60 degrees, 0.40 to 0.45 m above the table), the retracted ones only for a region that neither of the first two clears; a candidate passes when the robot hides at most 5 % of every sense slice of the region in the twin's eye render, and a region with no passing candidate falls back to the current configuration. Each configuration is a pseudo-boxel named `view__<configuration>` that the preceding `move` goes to. With `--sense-over-region on` the planner also gets static facts (`over_region_facts`) that let a plan move to the target's first pick configuration over the region, sense from there when the arm does not block the eye's view, and pick without moving.

### observe

With M8 on, the planner may schedule `observe(?o ?q)`: one wrist-camera render (640 x 480, the camera rigidly mounted on the hand) from a look configuration `?q` that sets `(obj_pose_known ?o)`. Each registered object carries a `pose_radius`, how uncertain its believed centre is. `pick` requires `obj_pose_known`, which holds while the radius is within the object's commit margin; `sense` and `observe` establish it, and so do `place`, `place_hiding` and `stack` (optimistically, as a commanded pose). Look configurations are computed in the plan twin for objects whose pose is not known: the wrist camera looks straight down over the believed centre at 0.20 m or 0.30 m above the object's top, with the wrist yawed 0 or pi/2, and a configuration passes when IK succeeds, the arm is collision-free, the whole believed box is in the wrist render with a margin and no point of it is hidden by another body or by the robot.

`do_observe` calls `handle_observe_action()`, which renders from the look configuration and re-poses every registered object the render shows completely (all points of its box lattice in view, none hidden); it registers nothing new and touches no shadow or free boxel. The status is `observe_ok` when the observed object was seen completely and its pose radius is within the margin, and `observe_incomplete` otherwise. An object that the wrist did not see at all, whose believed region renders empty, is reported lost and its boxel is removed as after a sense (`retire_lost_objects`), without a strike. An incomplete observe removes that look configuration for the object and counts a strike; the third strike, or no look configuration left, parks the object. The strikes of an object reset when it is re-registered or re-posed by more than 1 mm, and an `observe_ok` clears them. Every observe ends its step with its status, `observe_ok` or `observe_incomplete`, and the loop replans from the re-posed belief; the `observe_result` ledger row records the status, the loss flag and the look configuration.

### look

With `--look boxel` or `--look centred`, the planner schedules `look` in place of `sense` and `observe`: one wrist-camera render from a viewpoint configuration. `do_look` calls `handle_look_action()` (`sensing/look_action.py`), which checks what the PDDL precondition names, renders once and writes what the action's effects name, and nothing else, except that a named region left blocked or `unlocalizable` takes a strike (the third parks that fragment `unresolved`; an interior region whose cover still stands over it takes none unless it is the planned `?h`); the object strike below belongs to the loop. The ledger gets a `look_reveals` and a `look_result` row. Depth, the viewpoints and the two domains are on [Look and Arm Camera](Look_and_Arm_Camera).

- A stale precondition (the hand is not empty, `?h` is not in the registry, `?o` is not a task body, the arm readback is more than 0.05 rad from the look configuration on some joint, or, for the boxel look, the viewpoint boxel is missing or the camera lies outside it inflated by 0.01 m) writes nothing and ends the step `stale_precondition`.
- A look continues the plan when `?o` is believed at `?h` and its pose is known; otherwise its reason is `look_not_found`, `look_pose_incomplete` or `look_blocked`, and it ends the step `look_outcome` for a replan. After `look_pose_incomplete` the object takes a strike, and the view is withdrawn for it (the boxel look) or the configuration removed (the centred look); the third strike parks the object, as for observe. A centred look that left its region blocked (`look_blocked`) removes that configuration.
- A look that continues but whose image registered a body the belief did not hold also ends the step `look_outcome`, and the plan is made again.
- Otherwise the plan goes on, and the step ends `ok`.

`look` is not an action that moves the arm, so it does not clear the at-home state, like `sense` and `observe`.

### pick

`do_pick` calls `execute_pick()`, which runs a choreographed sequence over the object's estimated box; the simulator pose is never read for control. `do_pick` resolves the pick from the registry boxel (centre and box) and refuses a pick whose object has no boxel.

1. **Pose gate (M8).** The pick's `(obj_pose_known ?o)` must still hold in the belief; otherwise the step ends `stale_precondition` and the replan observes first.
2. **Re-observation.** Before the descent the scene is observed once more (`env.detect_objects` with the arm parked at the approach altitude). The box is re-posed on the fresh detection when it is consistent with the known size (at least the detection minimum of pixels, top within 1 cm), and a shift above 2 mm is logged as a pick re-aim. An occluded or inconsistent detection keeps the registry box; with `--eye arm` a detection that does not lie wholly in the arm camera's image is inconsistent in this sense.
3. **Aperture.** The grasp's yaw names the pinch axis (`robot_utils.pinch_axis`: world y at yaw 0, world x at yaw pi/2). The pre-grasp aperture is the estimate's half-extent along it plus 8 mm; with the pick aperture rule on, it also adds the object's pose radius (fully open while the pose is unknown), capped at the 0.04 m finger limit. With M9 and a valid fitted yaw, the pinch is sized on the yawed rectangle along the pads' closing direction (or on the AABB's side, if that is wider), and the descent aims at the rectangle's centre.
4. **Descent.** In two stages: a horizontal re-aim at the approach altitude (the arm's current height, at least 5 cm above the contact height), then a strictly vertical descent to the contact height: the estimate's top minus a 5 mm grasp margin, floored at the table plus the 35 mm finger-tip depth (a scene may declare its own floor).
5. **Tactile close** (`robot_utils.close_gripper_until_contact`). The fingers advance 0.5 mm per simulation step under the 60 N budget until both pad links report a contact with a body other than the robot, the table and the ground. The finger position at that moment is the object's measured half-width, and the motors hold `GRIP_SQUEEZE` inside it (0.5 mm by default, set by `--grip-squeeze-mm`) for 60 steps. With the `force_hold` slip fix on (the default), the motors then take a target 4 mm inside the measured width at 10 N per finger, which keeps the pads pressing through transport whatever the body's width does. Pad friction alone carries the object; there is no weld. The one constraint in the world is the gear that couples the two finger joints under `force_hold`.
6. **Verification.** Both pads must be on the object, and the measured half-width must lie between 5 mm and the estimate's pinch half-extent + 8 mm (fingertips standing on the object top read about 0; wider means the pads closed on something else or across the wrong axis). A verification failure triggers a **one-shot resample**: the arm retreats to the approach altitude and re-runs the pick once, re-observing first. With M10 on there is no retry when the pads touched the target. After the post-action lift, pad contact is verified again.
7. **Failure.** A failed pick reports no held body, and after a failed grip the gripper reopens. The dispatcher then refreshes every OBJECT boxel from a fresh observation (removing objects whose believed region renders empty), and with M10 on it marks the pose of every registered body the pads touched as unknown. The dispatcher keeps a per-object **3-strike counter** over failed picks: the third strike marks the object ungraspable at the stream layer (see [Robot Control and Streams](Robot_Control_and_Streams)).

A verified pick clears the object's symbolic stack relation, as the PDDL pick's conditional effect does, and sets `belief.target_found_in` when the picked object is the target. The dispatcher refuses a pick while the gripper already holds something.

The grasp sampler (`streams.sample_grasp`) offers, over the estimated box, the top-down grasps whose pinch span fits the 0.076 m opening: yaw 0 for a square footprint (sides within 5 mm), both yaws (shorter span first) for a rectangular one, each at the 0.10 and 0.06 m approach altitudes that clear the box top by at least 1 cm. With M9 and a valid fitted yaw, the candidates are the fitted rectangle's own yaws and spans. Both IK solvers also require the forward-kinematics orientation within 10 degrees of the request.

### place

`do_place` calls `execute_place()`, which first asserts that the held object is actually between both finger pads. A transport slip or a phantom hold raises `EmptyHandError`, which gets its **own** dispatcher path: open the gripper, clear the held state, mark the object's pose unknown, refresh the object boxels and replan (status `empty_hand`). Transit losses have their own per-object 3-strike counter feeding the same giveup as pick failures; a delivered place or stack clears it.

The place then lowers to the release height, opens the gripper through the finger motors (no teleport, no constraint), runs the tactile half of the drop verification, applies the post-action lift, runs the observed half, and mirrors the placed body into the motion planner's world at the release observation's centre (or the intended destination when unobserved). The release height comes from the held object's **registry box** (rigid size, passed by the dispatcher as `held_aabb`) and the pick's own contact rule (`_grasp_ee_to_obj_z`: the EE-to-object offset the pick established), never from the simulator's pose or AABB of the held body. A release whose fingers opened but whose verification failed clears the held state, marks the pose unknown and refreshes the object boxels; an IK failure keeps the grip and replans.

On success the dispatcher calls `registry.update_after_place()`, carving the consumed free cell around the placed object's render estimate (when the arm hides the object in that render, its known-size box is posed at the destination cell). It then recomputes the shadow blockers and records the relocation in the belief state.

### stack

`do_stack` calls `execute_stack()`, which is like `place` (including the `EmptyHandError` entry assert) but the destination is the support's **registry box** (`support_aabb`: centre and top, re-posed by every observation and by the post-stack refresh, so a settled tower is still followed), and the held object's height is its own registry box; the kin stream and the executor therefore aim at the same belief. If the contact IK fails from the plan-config seed (which can be stale in a multi-step stack), it retries once from `REST_POSES` before aborting; the retry is accepted only if it stays within 0.9 rad of the arm's current pose on every joint, since a different IK branch would mean an unplanned, collision-unchecked sweep with the cube in hand. The `on` relation is written from the robot's own verdict: `execute_stack` returns a configuration only when its release observation passed. The ground-truth `_verify_cube_on()` check is **scoring only**: a disagreement is logged as `PHYSICAL_FAILURE (scoring)` and persisted, and the world-integrity monitor's `off_support` check plus the end-of-run physics check keep the outcome honest.

### Post-Action Lift and Drop Verification

- **`_apply_post_action_lift()`** raises the end-effector 0.10 m after pick, place and stack. It is a workaround for motion-planning fragility and is invisible to the planner.
- **`_release_and_verify_drop()`** is the **tactile** half of the drop verification (up to 3 attempts, with longer settling on each retry): (i) both fingers physically reached max open (>= 0.038 m) and (ii) there are zero contacts between the released body and any robot link. A snagged object moves with the arm, which is contact, and the retries are for that. The simulator-read quantities (bottom height, tilt) are print-only `gt-diag` fields.
- **`_observe_release()`** (`acting/execution_render.py`) is the **observed** half, run after the post-action lift with the hand out of the way: two renders 20 steps apart. The released object's estimated top must be within 2 cm of the support top plus its rigid height (skipped for the tray, a container), its footprint within the rigid size + 1.5 cm and its top not above the expected top + 1.5 cm (upright), and its centre must have moved at most 3 mm (still). An object the render does not show is accepted on the tactile checks and the log says `unobserved` (with `--eye arm`, so is an object whose detection in either render does not lie wholly in the image); the next observation (monitor or sense) corrects the belief.

### Slip fixes

`acting/slip_fixes.py` is the switch registry of the die-slip campaign (PAPER_AUDIT BF#59), which looked for the causes of a body slipping out of the pads between the pick and the goal. A fix registers its name where it lives (`slip_fixes.register(name, one line)` at that module's import) and asks `slip_fixes.on(name)` at the one point where its behaviour differs. `--slip-fixes` (`pipeline_args.parse_pipeline_args`, passed through the bridge driver like the M8 to M10 switches) names the fixes that are on; `configure` refuses a name nobody registered, so a typo in an arm's spec cannot run a base episode under a fix's label. The four defaults, `DEFAULT_ON`, are the set BF#62 chose; `none` is the campaign's base arm. The effective set is recorded: the run record and the bridge episode's `switches` carry `slip_fixes`, the ledger's `domain` row holds it among the switches, and the curated console's header names it.

| Fix | Default | Where | Effect |
|-----|---------|-------|--------|
| `solver_iters` | on | `boxel_env`, `tampura_bridge/policy.py` `d9_setup` | `robot_utils.SOLVER_ITERATIONS` (200) contact-solver iterations per step on the executing world, instead of PyBullet's 50; applied again after every `reset`. The plan client never steps and keeps the default. |
| `force_hold` | on | `robot_utils.close_gripper_until_contact`, finger gear in `boxel_env._setup_scene` and `d9_setup` | A force-limited hold after the tactile close (10 N per finger, a target 4 mm inside the measured width) and a `JOINT_GEAR` constraint coupling the finger joints. Needs `solver_iters`. |
| `pose_radius_keep` | on | `pose_belief.record_detection` | A later complete detection of a body the belief already bounds keeps the smaller of its own radius and the earlier radius plus the centre shift, and the wrist's yaw stays over a consistent eye yaw. |
| `grasp_wrist_home` | on | `streams.sample_grasp` | Of each grasp yaw and its pad-swapped twin, the one whose wrist joint is nearer home. |
| `carry_hold_check` | off | `execution.carry_hold_begin`, `carry_hold_end`; the move handler | After every move made while holding, both pads must touch the held body. |
| `carry_trapezoid` | off | `test_full_pipeline.stream_move_waypoints` | One acceleration-bounded schedule for a move made while holding. |

**`pose_radius_keep`.** Without it a detection sets the radius by the formula and the fused yaw is the latest one. A cup observed by the wrist (radius 0.39 mm) was then re-posed by the fixed camera's refresh at the next move, 1.66 mm away, and given the eye's own 5.49 mm, outside the commit margin, so the pick refused and the next plan observed again. With the fix the radius is `min(r_new, r_ref + centre shift)`, where the reference is the measured detection that set the current bound (so repeated refreshes do not add their shifts), valid only while the belief is still the one the rule last wrote; a body the robot moved shows a large shift and the new radius wins. The eye's fused yaw does not replace a consistent wrist yaw (shift within the two radii, yaw within the two cameras' noise). A first registration is left as the formula sets it.

**`grasp_wrist_home`.** A top-down hand at yaw 0 is half a turn from the Panda's home wrist, and the carry home unwinds joint 7 by 168 to 199 degrees while the pads hold the body, which turns a body that sits a few degrees off its face out of the pinch. The pad-swapped grasp (yaw + pi) is the same pinch of any box. `pose_belief.wrist_joint7_top_down` predicts joint 7 from the yaw and the target's bearing from the base without IK, and `wrist_home_twin` takes the twin when it is nearer home by more than twice a 5 degree tie band. See [Robot Control and Streams](Robot_Control_and_Streams).

**`carry_hold_check`.** Nothing reads the pads after the pick unless this fix is on: a body lost on the swing home leaves the held state set and the goal check is the first to notice. With it, `carry_hold_begin` reads the finger and wrist joints at the start of a move made while holding, and `carry_hold_end` (after the home hold and the at-home test) reads the pads with `held_pad_contacts` (`acting/execution_hand.py`), the tactile rule the post-lift re-verify shares: both pad links in contact with the held body, no force floor. It prints one `carry_hold_check` line per carry (finger readback at start and end, the width growth, the wrist travel, the pads at the end, the hold in force, held or lost). The width growth is a logged metric, never a trigger. A loss opens the gripper and takes the dispatcher's empty-hand path as at the place entry: a transit strike (three end in giveup), the held state cleared, the pose unknown, the lost-region refresh, step status `empty_hand`, a replan. In the recorded losses the body ended outside the eye's image, so the check makes the ending honest, not the carry safer.

**`carry_trapezoid`.** Without it every waypoint pair of a move restarts `move_robot_smooth`'s ramp from the lagging readback, so the commanded velocity collapses at every junction and the hand takes accelerations of 60 to 97 m/s^2 for a step or two. With it, a move made while holding is one schedule over the whole waypoint list (`carry_trapezoid_schedule`): collinear pairs (cosine above 0.9999) merge into one segment, each segment is a trapezoid in its path parameter bounded by the datasheet velocity limits and `CARRY_TRAP_ACCEL_LIMITS`, the arm rests at every direction change, and the settle at the last waypoint is unchanged. The path is the planned polyline, every waypoint in order; only the executor's streaming differs. Descents and lifts keep `move_robot_smooth`. The fix is meant to run with `grasp_wrist_home`, not alone.

`tools/slip_eval.py` runs an arm per switch set (see [Evaluation Framework](Evaluation_Framework)).

---

## Sensing

### `sense_shadow_from_render()`

Sensing classifies a shadow fragment against **one rendered observation** of the fixed camera (TinyRenderer depth plus instance segmentation, identical pixels in GUI and headless mode); no simulator body is queried. The classification grid is the **shared sense ray grid** (`perception.sense_ray_slices()`), whose size depends on the fragment's footprint: 12 mm endpoint spacing on the dense slice plus two coarse 7x7 slices. Each endpoint is tested by `perception.first_surface_interceptors()`: the endpoint is projected to its pixel and the view-axis depths are compared. A rendered surface strictly in front (by more than 3 mm, `SENSE_RENDER_DEPTH_TOL`) means the camera cannot see that endpoint, and the segmentation mask names the interceptor (the sim-grade identity map standing in for a recognition model). Endpoints outside the image frame are never claimed observed; they count as blocked. Against a ray-cast classification over the 20 A/B evaluation seeds, the render classification produced no fragment-level outcome differences and no found-chain differences; the residual per-endpoint disagreements are boundary grazes in both directions. One render per sense action serves the main classification, the sweep over the other fragments, the discovery estimates and the closing AABB refresh, a single observation instant.

| Z Slice | Height | Density |
|---------|--------|---------|
| Dense low | `shadow_z_min + min(0.02, height/2)` m | Adaptive, <= 12 mm endpoint spacing (capped at 64/axis, cap logged) |
| Mid | `shadow_z_min + 0.33 * height` | 7x7 |
| High | `shadow_z_min + 0.67 * height` | 7x7 |

Slice heights are clamped inside the fragment's Z range and near-duplicate slices are merged, so a thin elevated sliver fragment gets one real slice instead of three vacuous ones above its top. The dense low slice sits 2 cm above the fragment base: an endpoint there lies *inside* any target of 3 cm or more whose footprint contains it, and the 12 mm spacing guarantees such an endpoint exists for any cube centred inside the fragment, so a target resting on the fragment base cannot be missed. `perception.grid_would_hit()` answers the same question in pure geometry from the identical endpoint list.

The outcome is one of four:

| Outcome | Condition | Effect |
|---------|-----------|--------|
| `found_target` | The target's rendered surface intercepts some grid endpoint (segmentation id). | Mark the shadow `found`; register the target's OBJECT boxel from the same render's estimate (a target below `DETECTION_MIN_PIXELS` stays unregistered this round, is logged, and the next observation localizes it); the plan continues to retrieve the target, except after a find inside an interior region (see below). |
| `still_blocked` | More than 5 % of **some slice's** rays end on one of the fragment's listed blockers (its `shadow_occluder_map` entry), on the robot or outside the image, and none hit the target. The fractions are per slice, so the dense low slice cannot dilute a genuinely blocked upper region below the tolerance; the reported fraction is the worst slice's. | **Partial-reveal shrink**: the fragment is shrunk to the blocked rays' padded bounding box **in all three axes**. Each blocked endpoint is padded by half *its own slice's* X/Y spacing and by the actual Z gap to the neighbouring slice or fragment boundary, so unsampled volume is never claimed observed. The clear rays observed the rest of the region empty, so the belief, the planner grounding and the GUI wireframe track only what is still hidden. Then increment a blocked counter and replan. After 3 strikes the shadow is **parked `unresolved`**, not marked empty: parking withholds it from the planner, the belief does not assert an absence nobody observed, and the run outcome discloses it. The `blocks_view_at` facts are keyed to the occluder's *current* boxel, so a relocation updates what the planner believes blocks the view. A pick giveup that could make a blocker permanent is itself non-absorbing (parole after 4 replans, at most 2). |
| `contains_nontarget` | Not blocked, and some endpoint's first surface is a body other than the target, the listed blockers, the robot and the static supports (plane, table, tray): a body the census did not list is content of the fragment. | Register the discovered body as a new occluder with its own shadow fragments, **from the same render's AABB estimate** (a body below the detection minimum stays unregistered this round). When no discovery clears the whole-frame `DETECTION_MIN_PIXELS` gate, the same unprojection is re-run at `min_pixels=1`, restricted to the intercepting bodies, and the estimate is grown to the `NOMINAL_HIDDEN_EXTENTS` class box centred on that cloud (the estimate keeps the sliver's own pixel step, which a first registration's pose radius reads): the endpoints they intercepted prove the bodies have pixels, and those pixels carry depth. Only a genuinely zero-pixel body burns a strike, on its own counter separate from `still_blocked`; after 3 such strikes the fragment is **parked `unresolved`, never marked empty**, because the observation is evidence of occupancy. Otherwise mark this shadow empty and replan. **Rediscovery counter**: discovering an object that already has a registry OBJECT boxel (a spawn occluder or an earlier discovery) counts a strike; after 3 strikes for the same object its shadows are not re-created from then on. The OBJECT boxel still refreshes for census and collision, and a loud error discloses that the belief may be incomplete. First discoveries never count, and neither does the first in-fragment discovery of a body that entered the registry through a whole-workspace observation. With M7 on, a rediscovery keeps the body's still-hidden fragments, and the third strike suspends the sensed fragment for 120 s instead of marking it empty (see **M7: rediscovery and suspension**). |
| `clear_but_empty` | The shadow is clear but contains nothing. | Mark the shadow `not_here`; replan. **Full-registry sweep**: `sweep_all_fragments()` classifies **every** registry shadow fragment against this one render, not just the caster's siblings, and it also runs on the `still_blocked` and unlocalizable paths, since a sense that could not settle its own fragment still rendered the whole table. A fragment is deleted only on `clear_but_empty`, that is, when every grid endpoint of it was seen. `still_blocked` fragments get the same partial-reveal shrink, `contains_nontarget` fragments are left for a planned sense that can do the discovery bookkeeping, and a `found_target` on another fragment is reported loudly but not acted on. |

### `handle_sense_action()`

A sense whose fragment is no longer in the registry ends at once (`sense_missing_shadow`). Otherwise the handler takes one render for the whole action (`env.detect_objects()`), classifies the named fragment with `sense_shadow_from_render()`, writes the sense's world-eye snapshot and runs the part for the outcome. The parts update `BeliefState`, remove the fragments the render shows empty, register what the render discovered, refresh the object boxes and retire lost objects; the cleared path also re-boxelizes the free space. The handler returns an `ActionResult`: `continue_` is true only for a `found_target` made by the grid, so the plan goes on to the pick; every other outcome, a find inside an interior region included, breaks the plan for a replan. Its `reason` is one of `sense_found_target`, `sense_clear_but_empty`, `sense_contains_nontarget`, `sense_still_blocked`, `sense_missing_shadow` or `sense_contains_unlocalizable`, and goes to the ledger. The parts, in the order the handler tests them:

- `_sense_found_target`: marks the fragment found and registers the target's OBJECT boxel from the render's estimate.
- `_localize_slivers`, for a `contains_nontarget` whose discovered bodies are all below `DETECTION_MIN_PIXELS`: the min-pixels-1 unprojection with the class box described under `contains_nontarget`.
- `_sense_unlocalizable`, when no discovered body can be localized even so: the strike on its own counter and the parking (reason `sense_contains_unlocalizable`).
- `_sense_cleared`, for `clear_but_empty` and `contains_nontarget`: marks the fragment empty (with M7 and a give-up, suspends it instead), runs `sweep_all_fragments()`, and for `contains_nontarget` calls `_register_discovered_bodies` (the new occluders with their shadow fragments, the rediscovery counter and M7's rule), then registers new detections, refreshes the object AABBs, retires lost objects and re-boxelizes the free space.
- `_sense_still_blocked`: the partial-reveal shrink, the blocked counter and its parking, and the sweep over the other fragments.

With `--interior-regions on`, a sense of an interior region that grids as `clear_but_empty` while this render's detection puts the target inside the region is `found_target`: the grid's lowest slice sits 2 cm above the table, above a target shorter than that. The loop then replans and picks the target from its own box, and the full-registry sweep never removes such a region as empty (see [Look and Arm Camera](Look_and_Arm_Camera)).

**The sense observes the whole workspace.** Every outcome part ends with `register_new_detections()`: any body the sense render detected that has **no registry boxel** becomes an OBJECT boxel at the render estimate. This is the belief update a sense observation calls for (target found, region known empty, or a new occluder revealed), applied to the full observation instead of only the named fragment.

- A re-detected **search target** is directly pickable: the planner's generic OBJECT-boxel facts satisfy `pick`, `belief.target_found_in` stays unset until the pick sets it, and the loop's all-searched exit consults the registry before declaring the target lost.
- A re-detected **non-target** joins `occluders`, casts its fragments against the current solids **and** the existing fragments (the cross-shadow carve the initial observation applies), and every new fragment is added to the belief as `unknown` (`BeliefState.add_shadow`).
- A body seen below the table surface (knocked off) is logged and not registered.
- `refresh_object_aabbs()` prints any detection that still has no boxel.
- After a registration the blocker census (`compute_shadow_blockers`) is re-run over every fragment, since a newly visible body may stand between the camera and an existing fragment and would otherwise be classified as *content* by the next sense.
- With `--m7 off`, the rediscovery cleanup of `_register_discovered_bodies` also removes the superseded fragments from the belief (`BeliefState.remove_shadow`); with M7 on nothing is dropped unrendered and no fragment is forgotten this way.
- `_build_init` (its `_facts_registry` part) emits `obj_at_boxel_KIF(o, F)` for every registered OBJECT boxel `o` and every fragment `F`, so an object with a known pose is known to be in no fragment and `sense(t, F)` cannot be grounded for a localized target: the belief collapses on localization instead of being outrun by the cheaper direct pick.

### `compute_shadow_blockers()`

Classifies the **same shared sense grid** as the sense against **one rendered observation** (`perception.first_surface_interceptors` on TinyRenderer depth and segmentation, exactly like `sense_shadow_from_render`, so the census and the sense share the observation channel as well as the grid geometry) to determine the objects in the camera-to-shadow corridor. Blocker selection is **tolerance-aligned** with the sense classifier: an object is listed only if removing it is needed to bring every slice's blocked fraction under the shared 5 % marginal tolerance (`perception.SENSE_MARGINAL_BLOCKED_FRACTION`), which is exactly the condition under which the sense would return `still_blocked` because of it. Any-hit listing would pin a shadow blocked over single grazing rays the sense itself tolerates (`blocks_view_at` is keyed to the blocker's current boxel), forcing pointless relocate-again plans. An empty blocker list is therefore a legitimate state: the shadow is effectively view-clear and directly sensable. The parent-relationship fallback (the creating occluder is added when the tolerance pass lists no blocker) is gated on face adjacency (the creator's box within 1 cm of the fragment), since it exists for shared-face grazes and must not re-pin a relocated creator. The resulting `shadow_occluder_map` feeds the `blocks_view_at` facts to the planner.

---

## World Eye (textual snapshots)

`world/world_eye.py` writes `eye.log` (human-readable blocks) and `eye.jsonl` (one JSON record per snapshot) into the run directory, GUI and headless alike. A snapshot is taken at every decision and observation point of the sense-plan-act loop: the initial observation, every replan (with the planner's init facts and the chosen plan), before every executed action, every sense observation (with the camera view and detections), after every place and stack, and the final state. It records, for every object, the true simulator pose, the believed registry boxel and their distance, the visible pixel count, and which body the camera sees at the object's centre instead of the object (`hidden_by`, the sense's own first-surface test on one point). It also records every shadow fragment with its belief status and blockers, the free cells, the belief, and a downsampled ASCII rendering of the segmentation mask (objects by letter, `#` robot, `.` table). Ground truth is read for logging only; nothing feeds the planner. One compact `[eye #k]` line per snapshot also goes to the run log.

The camera image `eye_<k>_camera.png` and, under the GUI, the user's viewpoint `eye_<k>_gui.png` exist for local debugging. They are written only with `--save-screenshots on`, and never when the environment variable `BOXEL_EYE_IMAGES` is `0`.

Query a run with `tools/eye.py <run> --list | --index k | --plan n | --step s | --wall t | --tag text | --diff a b | --audit`. `--audit` derives the judgements a reader would otherwise script: plans that put one object down twice, placements that cut another body's visible pixels or put the placed body in front of it, who hides whom per observation, and per object whether it was ever a blocker of an unknown fragment, ever in a plan, ever moved (a body that never blocked anything gave the planner no reason to relocate it). The telemetry stream (`telemetry.log` and `telemetry.jsonl`, on by default for headless runs unless `--no-telemetry`) is the per-step physics record; the eye is the per-decision state record.

**Retention.** `tools/prune_runs.ps1` implements the retention policy for run data: a run directory whose newest file is older than one day has its text files (`.log`, `.jsonl`, `.pkl`, `.pddl`, `.sas`, `.txt`) gzipped in place, and one older than 14 days is deleted. A directory that holds a git-tracked file counts as evidence and is never touched. `tools/prune_screenshots.ps1` deletes the eye images after seven days. Both are dry runs unless given `-Apply`, and a daily scheduled task applies each.

---

## World-Integrity Monitor

`execution.world_integrity_check` runs after every executed move, pick, place and stack (`test_full_pipeline._integrity_after`). One render (`env.detect_objects`, the sense action's own channel; the simulator is never read) reconciles every registered OBJECT boxel with what the camera shows. The held body is excluded and the tray is fixed. The verdicts:

| Verdict | Condition | Effect |
|---------|-----------|--------|
| `knocked_off_table` | The detection lies wholly below the table surface (its top more than 2 cm under it). | The object's boxel is removed (`retire_lost_objects`). |
| `lost` | No detection, and the believed region renders empty on every sense slice. | The object's boxel is removed (`retire_lost_objects`). |
| `disturbed` | The detection re-poses the boxel (rigid-size fusion) and its centre moves more than 15 mm horizontally. | The boxel keeps the new pose; without a complete detection its pose becomes unknown. |
| `toppled` | The raw detection is more than 3 cm shorter and more than 3 cm wider than the rigid box. | The box is re-initialised from the detection and its pose becomes unknown. |
| `off_support` | Believed stacked, but the bottom is not within 2 cm of the support's top (a tray support is exempt). | The on-relation is dropped so the planner re-stacks. |

When a body's boxel is removed, its shadow fragments go only where the same render observes them empty; the others are kept as unknown regions without a caster. The render's detections also go through `register_new_detections` (a body partly behind the arm in that render is left for a clearer one), so a body uncovered by a knocked-away occluder enters the belief at once; a registration counts as a belief change.

**With `--eye arm`** the render is the arm camera where the arm stands, and `frame_judgement` (`acting/execution_render.py`) decides what each body may be judged for. A body whose detection lies wholly in the frame is judged as above, wherever its believed box is. A body with no detection, or one the frame cuts, whose believed box lies wholly in the frame is judged as a body with no detection: the lost check on its believed region decides, and nothing is re-posed from the cut detection. Every other body keeps its belief, its support relation included. A new body is registered from such an image only when its detection lies wholly in the frame; a fragment the image does not hold wholly is not observed empty by it and is kept; a post-place or post-stack detection the frame cuts is treated as no detection (the commanded placement); and no blocker census is run.

**Reactions.** A goal-critical object that fell off the table ends the episode (`exit_reason knocked_off_table`). A lost goal object keeps the loop alive, since it may resurface through re-detection; if it never does, the run ends as `target_lost` rather than as an exhausted search. Any other belief change with an empty hand breaks the plan for a replan, at most three times per disturbed body per plan (the suppression is printed). While holding, the plan continues and the release observation and the next replan absorb the change. The held object gets no location fact while held. After events the census is re-run and the motion planner's world is re-synced from the belief.

`refresh_object_aabbs` keeps a body whose box lattice has any point behind the robot in the render at its last estimate (a partial cloud's centre is off by centimetres), and a refresh that moves a body marks free space dirty. Telemetry's ground-truth `DISTURBED` / `TOPPLE` / `OFF_SUPPORT` events are the validation labels for these verdicts in the run log. `timing_summary.json` carries `integrity_events`, their kinds, `stack_fail_counts`, `blocked_giveup_shadows` and `pick_giveup_objects`, and a SUCCESS with integrity events prints "not a clean success".

The motion planner's collision world (`env.sync_to_plan_client(registry=)`) is posed from the belief at every replan: the robot's joints, the static plane, table and tray at their true poses, the held body at the end effector, every other body at its registry centre upright, and bodies the belief does not hold parked out of the workspace. The planner cannot avoid what the robot does not know is there.

---

## Goal Verification

A run is only reported as a success when the physics confirms it; symbolic belief alone is not trusted.

| Goal | Verifier | Check |
|------|----------|-------|
| `holding` | `_verify_holding()` | The dispatcher's held body is the target AND both finger pads press it with >= 0.5 N summed normal force (a live friction pinch, no constraint). |
| `stack` / `find-and-tray-stack` | `_verify_goal_physics()` | Walks the goal AST: `_verify_cube_on()` (cube bottom matches the support top within 5 mm and is within its XY footprint; for the tray, the bottom lies within the tray's height range) and `_verify_on_table()` (bottom within 5 mm of the table surface). |

A symbolic success the physics rejects is `physics_mismatch` for every goal kind. These verifiers score; they do not feed the robot.

---

## CLI Reference

The argument parser lives in `pipeline_args.py` (`parse_pipeline_args`).

| Flag | Choices / Type | Default | Description |
|------|----------------|---------|-------------|
| `--no-gui` | flag | off | Run headless. |
| `--no-boxel-viz` | flag | off | Keep the GUI but skip drawing boxel overlays. |
| `--show-free` | flag | off | Include free-space boxels in the overlay. |
| `--log-level` | `smart`/`normal`/`quiet`/`verbose` | `smart` | Console presentation. `smart` shows the curated console (see **Logging and Reporting**) and sends the raw stdout and stderr of the whole process to `<run_dir>/console_debug.log`. `normal`, `quiet` and `verbose` leave stdout raw and set the console logging level to INFO, WARNING and DEBUG (`verbose` also asks PDDLStream for verbose output). The log file always captures DEBUG. |
| `--scene` | `default`/`mixed`/`scalability`/`stack`/`random-pairs` | `default` | Scene preset. |
| `--goal` | `holding`/`stack`/`find-and-tray-stack` | `holding` | Goal mode. |
| `--n-occluders` | int | `3` | Occluder count (scalability / random-pairs). |
| `--n-targets` | int | `4` | Target count (scalability). |
| `--n-hidden` | int | `0` | Targets guaranteed hidden at spawn (scalability scene with `--goal holding` or `find-and-tray-stack`; needs `--n-occluders` >= 1; capped at `--n-targets`). |
| `--n-extra-distractors` | int | `0` | Extra visible distractors in random-pairs. |
| `--n-objects` | int | `3` | Cube count for the stack scene (at least `--stack-height` cubes are spawned). |
| `--stack-height` | int | `2` | Tower height for `--goal stack`. |
| `--seed` | int | `0` | Random seed for scene placement. It also seeds Python's `random` and `numpy.random` (target choice, PDDL init order, IK sampling, RRT choices); FastDownward's own tie-breaking is not seeded. `--scene random-pairs` without `--seed` draws and prints a fresh seed. |
| `--allow-unwinnable` | flag | off | Inspection mode: downgrade the pre-flight's find-and-tray-stack role-split rejection (fewer than one visible or one hidden target) to a warning and run anyway. Scene-construction failures still abort, and `main()` still raises when a role is empty. Never in evals. |
| `--baseline` | `semantic`/`uniform` | `semantic` | Free-space discretization. |
| `--uniform-cell-size` | float | `0.05` | Uniform-grid cell edge length in metres (with `--baseline uniform`); raised to the auto cell when smaller than the largest object. |
| `--min-boxel-size` | float | `None` | Minimum semantic octree leaf size; unset uses the auto-cell floor. |
| `--unit-costs` | flag | off | Override domain action costs with uniform cost 1. |
| `--max-plan-time` | float | `1800.0` | Per-call PDDLStream time budget in seconds. |
| `--planner` | `ff-astar2`/`ff-astar1`/`ff-astar`/`ff-wastar1`/`ff-wastar2`/`dijkstra` | `ff-astar2` | The FastDownward search PDDLStream runs for every action-plan search. `ff-astar2` is PDDLStream's own (eager weighted A* with the FF heuristic doubled); `ff-astar1` uses weight 1 (avoids place-then-pick detours, slower on some seeds); `ff-astar` is plain A* with FF and no preferred operators; `dijkstra` is blind, cost-optimal and slow. |
| `--sense-gate` | `off`/`strict` | `off` | What `boxel_fits` means for `sense`. `off`: every view-clear fragment is sensable. `strict`: only fragments in which a target-class box can rest fully occluded. |
| `--corridor-test` | `cell+object`/`object` | `cell+object` | How placement-blocking corridor facts are tested. `cell+object`: the free cell's own AABB at the census margin plus per-object virtual boxes at the looser margin. `object`: virtual boxes only, the volume the census will see after the place. |
| `--search-sample-ratio` | float | `None` | The sampling-to-search budget ratio of PDDLStream's adaptive loop. Unset uses the pipeline's 0.25 (`SEARCH_SAMPLE_RATIO`); the library's own default is 1.0. |
| `--path-check-step` | float | `None` | Resolution of every motion-plan collision check, in radians of the largest-moving joint between consecutive samples. Unset checks a fixed 8 samples per edge; 0.0286 gives the finer check an RRT edge already gets. |
| `--path-check-diag` | flag | off | Report, for every trajectory the motion stream yields, how many interior segments pass only with the gripper relaxed. |
| `--m8` | `off`/`on` | `on` | Pose-gated pick, view-clear sense configurations and the wrist-camera `observe` action (loads the generated domain). |
| `--m9` | `off`/`on` | `on` | Object-fitted grasps (yaw and extents of the top-face rectangle) instead of the AABB grasp candidates. |
| `--m10` | `off`/`on` | `on` | A failed pick that touched the target makes its pose unknown (no in-action retry). |
| `--pick-aperture-from-pose` | `off`/`on` | `on` | Open the pads to the pinch half-width plus the pose radius plus 8 mm (capped at the finger limit). |
| `--sense-over-region` | `off`/`on` | `on` | Offer facts that let a plan sense from the target's pick configuration over the region when the arm there does not block the eye's view, then pick from there. Off: every sense returns to a static sensing configuration first. |
| `--look` | `off`/`on`/`boxel`/`centred` | `off` | Replace the `sense` and `observe` actions by one `look` action: `boxel` (from a free-space boxel; `on` is the same) or `centred` (the object-centred look). Needs `--m8 on`. See [Look and Arm Camera](Look_and_Arm_Camera). |
| `--eye` | `fixed`/`arm` | `fixed` | `arm`: the overview camera is the arm camera at the start configuration; needs `--look boxel` or `--look centred`. `fixed`: the fixed overview camera. |
| `--eye-start-joints` | comma-separated radians | (empty) | With `--eye arm`: the start configuration, one angle per arm joint, which becomes `q_home`. Empty: the caller's home joints, else `arm_eye.TAMPURA_HOME_JOINTS`. |
| `--interior-regions` | `off`/`on` | `off` | The space under an object whose class declares a cavity is a hiding region, searched by moving the object away (on). |
| `--m7` | `off`/`on` | `on` | A sense that finds a registered body again keeps the body's still-hidden fragments and carves the new ones against every fragment (on), or drops them unrendered (off). See **M7: rediscovery and suspension**. |
| `--search-effort-weight` | number or `off` | `1` | PDDLStream's `solve(effort_weight=...)`: a number weighs a stream result's effort against action cost in the optimistic search, so the search prefers results already refined. `off` leaves PDDLStream's own default, no weighting. |
| `--search-initial-complexity` | int | `3` | PDDLStream's `solve(initial_complexity=...)`: the stream complexity level the adaptive loop starts at. A pick needs a grasp, a kinematic solution and a motion, three stream levels. `0` is PDDLStream's own default. |
| `--slip-fixes` | names | (empty) | The die-slip campaign's switches (**Slip fixes** below). Empty: the four defaults. `none`: every fix off. `a,b` (or `a+b`): exactly those. `default,c`: the four and `c`. An unknown name is refused before anything runs. |
| `--grip-squeeze-mm` | float | `0.5` | How far inside the measured width the pick's close holds the pads, in mm. |
| `--save-screenshots` | `off`/`on` | `off` | Save the world eye's camera image (and, under the GUI, the GUI image) at every snapshot. Debugging only. |
| `--gui-page` | `off`/`on` | `off` | Under the GUI: open our window without PyBullet's own panels and serve a page for a browser beside it (the address is printed; `run boxels` opens it). Display only; nothing happens with `--no-gui`. |
| `--telemetry` / `--no-telemetry` | flag | headless on, GUI off | Force the world telemetry recorder on or off. The drop and collision counts stay (see `--world-counts`). |
| `--world-counts` | `auto`/`on`/`off` | `auto` | Count drops and collisions for the run's record (**World counts**). `auto`: every headless run, also under `--no-telemetry`; not under the GUI. `on`: also under the GUI. `off`: only when the recorder itself runs; the record then says `not detected`. |
| `--telemetry-period` | float | `0.05` | Telemetry frame cadence in simulated seconds. |
| `--telemetry-heartbeat` | float | `0.5` | Cadence in simulated seconds of the compact where-is-everything dump in the main run log. |

Some flags auto-promote the scene:

- `--goal holding` on the `default` scene becomes `scalability` when `--n-hidden > 0`, `--n-occluders` or `--n-targets` is given.
- `--goal stack` on the `default` scene becomes the `stack` scene.
- `--scene random-pairs` takes `--goal holding` or `find-and-tray-stack`, needs `--n-occluders` >= 1, rejects an explicit `--n-hidden` or `--n-targets` (the hidden count is drawn from `[1, --n-occluders]` per seed), and raises `--n-extra-distractors` to 1 for find-and-tray-stack.

### Launcher

`run.ps1` (repository root, PowerShell) starts a run in one word; pointer scripts on the PATH make `run` and `boxels` work from any directory.

| Command | Starts |
|---------|--------|
| `run boxels` (or `boxels`) | `test_full_pipeline.py` on a `random-pairs` holding scene in the GUI, with the same console and planner, and in a window run the browser page beside the simulator (below). Options: `-Seed` (0), `-Scene` (`random-pairs`), `-Goal` (`holding`), `-Occluders` (2), `-Headless`, `-NoPage`, `-LoosePage`. |
| `run tampura` (or `run`) | The bridge episode on TAMPURA's find_dice in the GUI (`tampura_bridge/run_bridge_on_finddice.py`). Options: `-Seed`, `-Headless`, `-Gen`, `-Draw`. |
| `run wumpus` | The 3-D Wumpus world (`wumpus/run_wumpus.py`, see [Wumpus World](Wumpus_World)) with its explore controller, in the GUI. Options: `-Seed`, `-Size` (5), `-Headless`. |
| `run ps`, `run kill` | List the pipeline processes alive in WSL and what holds or waits for the pipeline lock, or end the runs `run` started (it names the other pipeline processes and leaves them alone). |
| `run help` | Print the options; `-DryRun` prints the command instead of running it. |

`-Seed` takes one seed or a list (`7`, `118,102` or `[118, 102, 103]`, as typed), run one after another; a closed GUI window goes on with the next seed, Ctrl-C stops the list, and a closing table gives one line per seed (the episode record's outcome, the wall time and the run folder). `-Gen` runs a scene from TAMPURA's own generator (`tampura_bridge/gen_scenes/find_dice/`, seeds 100 to 339; see [Evaluation Framework](Evaluation_Framework)): the run starts in a scratch directory that holds only that scene, which their loader then picks, the generator's manifest pins the scene for gate G19, and the directory is removed when the run ends. `-Draw boxels` makes the GUI also draw the registry's boxels as debug lines and labels, changing as the registry changes; it adds no body to the world and nothing to a camera image. `-Draw cameras` opens a window of its own (`tools/camera_view.ps1`) with what each of the robot's cameras, the fixed eye and the wrist, saw at its latest render (image, depth and segmentation), and the GUI also draws each camera's view volume; the world is not touched. Several kinds are given as a list (`-Draw boxels,cameras`). `-Draw` belongs to `run tampura` only and is ignored with `-Headless`; `run boxels` has its own display (the overlay in its window and the page beside it) and `run wumpus` paints what the robot knows. `-Headless` also lets the run go on past a G19 scene mismatch. The launcher resolves the checkout it lives in, so a second checkout's own `run.ps1` runs that checkout's code and saves under it.

Further options for both targets: `-Off` (M8, M9, M10 and the aperture rule off), `-Look off|boxel|centred|on` (passes `--look`, see [Look and Arm Camera](Look_and_Arm_Camera)), `-Eye fixed|arm` (`-Eye arm` passes `--eye arm`; for `run boxels` it needs `-Look boxel` or `-Look centred`. `run tampura` takes the driver's defaults, the look from a boxel and the arm camera: `-Look off -Eye fixed` selects sense and observe with the fixed camera, interior regions still on; `-Eye fixed` alone keeps the look; `-Look off` without `-Eye fixed` is refused; `-Off` is accepted only with `-Look off -Eye fixed`, because the look needs M8), `-Squeeze <mm>`, `-Screenshots`, `-Music`, `-Sfx`, `-Voice` (see **The curated console**) and `-Args '<more pipeline flags>'`. Every run takes a lock (`flock` on a file in WSL), because the PDDLStream temp directory is shared: a run waits while another pipeline episode holds the lock and says who holds it, and the launcher refuses to start only while a run it started itself is still alive. Closing the GUI window or pressing Ctrl-C ends the run for good: a closed window leaves PyBullet's client busy-waiting in C at full CPU, so the launcher polls the run as a child process, watches its window, and ends what is left with `tools/run_procs.sh`.

**The page beside the window (`run boxels`).** A window run of `run boxels` asks the pipeline for `--gui-page on` (see [The Page Beside the Window](Scene_Environment#the-page-beside-the-window)). The launcher measures the primary screen at its start and asks for a simulator window that fills the right two thirds (`SB_GUI_WINDOW`), opens the run's page in a browser window (Microsoft Edge without its address bar where Edge is found, else the default browser), and starts `tools/page_dock.ps1`, which puts the simulator's window into its part once and holds the page against it, so that the two move together. Where the screen is too small or cannot be measured there is no split: the window opens at 1280 x 720 and the page is held beside it. `-LoosePage` leaves the page as a window of its own, without the split and the holder; `-NoPage` runs PyBullet's own window with its panels and three camera panes, and no page. Both are ignored, with a message, for another target and for `-Headless`. The holder writes `logs/page_dock.log` (a file `page_dock.<pid>.log` beside it while another program holds that one; such files are removed after 14 days without a write), and when it could not hold the page the launcher says so after the run, with the holder's exit code and reason (5: more than one simulator window; 6: none found; 7: no browser window of its own showed the page).

**Linux without Windows (`run.sh`).** The same launcher in bash, for a plain Linux machine (it also works inside WSL): the same words and commands, with flags in Linux spelling or in `run.ps1`'s (`--seed 7` and `-Seed 7` both work), and the checkout found from the script's own place. `SB_PYTHON`, `SB_TAMPURA` (for `run tampura`) and `SB_LOCK` name the interpreter, the TAMPURA workspace and the pipeline lock file, each with a default. It needs `flock` (util-linux), and `xwininfo` to notice a closed GUI window. It does not ask for the page: `./run.sh boxels --gui-page on` passes the flag to the pipeline, which prints the page's address to be opened by hand. The separate camera window of `-Draw cameras` and the console's sounds are played by Windows and are absent on a machine without it.

---

## Concrete Scenario Walkthrough

A `--goal holding` run on a `random-pairs` scene with two occluders (`--scene random-pairs --seed 0 --n-occluders 2`): `red_object` and `green_object` stand in front of the camera, and the target `orange_object` hides behind `green_object`.

### Perception

The rendered observation detects the visible objects (`perception.detect_objects_from_render`); the hidden target shows zero segmentation pixels and is not detected. `generate_boxels()` produces object and shadow boxels from the AABB estimates, so each occluder casts its shadow fragments; free-space generation and merging yield the free-space cells; the `BoxelRegistry` is assembled. Every estimate rests on the highest support under its footprint, so a half-hidden occluder is still a box standing on its support and casts its shadow.

### Scenario

The hidden target is selected as the search objective. `compute_shadow_blockers()` finds that `shadow_of_red_object` is blocked by `red_object` and `shadow_of_green_object` by `green_object`.

### Plan #1

The planner produces, for example: move to `red_object`, pick it up, move to a free-space boxel, place it there, move to the sensing configuration `view__q_home`, sense the cleared `shadow_of_red_object`, move to the target, pick it up. The last two actions are optimistic: the plan assumes the sense finds the target.

### Execution

The move, pick and place actions relocate the occluder. The `sense` action fires the shared sense ray grid against one render and, if an endpoint's first surface is the target, returns `found_target`; the remaining move and pick actions retrieve the target. `_verify_holding()` confirms success.

### Alternative: Target Not in the First Shadow

If sensing returns `clear_but_empty` (here `shadow_of_red_object` holds nothing), the belief marks the shadow known-empty, the registry is re-boxelized, and Plan #2 is generated. It relocates a different occluder (`green_object`), moves to a sensing configuration such as `view__sense_retract_0`, senses `shadow_of_green_object` and finds the target there. A sense that finds the region empty removes that fragment from the unknown set, together with every other fragment the same render shows empty; a discovery adds the discovered object's own fragments to the belief as unknown.

---

## Logging and Reporting

`console/run_logger.py` provides:

- **`RunLogger`**: tees stdout to both the console and a timestamped log file (`logs/run_<timestamp>/run_<timestamp>.log`), with a DEBUG-level file handler and a console handler at the selected verbosity. It also opens the run ledger. For `--log-level smart` it attaches the curated console (below); the other levels leave stdout raw.
- **`report_run_outcome()`**: classifies the run, prints the summary and the planning-time statistics, writes **`timing_summary.json`**, and hands its numbers to the console's closing block.

The classification is the run's `exit_reason`, null on success:

| `exit_reason` | Meaning |
|---------------|---------|
| `all_searched` | No fragment is unknown and the holding target was never registered. |
| `target_lost` | The target was seen, then lost from view, and never re-detected. |
| `pick_giveup` | A goal object was withdrawn from the grasp stream after 3 failed picks. |
| `stack_giveup` | One (object, support) pair failed 3 physical stack attempts. |
| `planner_failed` | The planner returned no plan. |
| `no_plan_binding_death` | No plan although action skeletons existed: stream binding never delivered values (see [Planning System](Planning_System)). |
| `rediscovery_giveup` | The only regions left are suspended by M7 (see **M7: rediscovery and suspension**). |
| `no_plan_while_holding` | Neither the mission nor a disposal place is plannable with an object in hand. |
| `knocked_off_table` | A goal-critical object fell off the table. |
| `physics_mismatch` | The symbolic goal held, but the physics check disagreed. |
| `home_not_reached` | Two consecutive planned moves to `q_home` failed the at-home test (only with a declared goal configuration). |
| `timeout` | The eval runner killed the cell at its per-cell wall-clock budget; a failed run that reaches the report with no other reason gets the same label. |

`timing_summary.json` is the metrics artefact consumed by the [Evaluation Framework](Evaluation_Framework). It records the run config (with `effective_min_boxel_size`; the switches `look`, `eye` and `gui_page` are always in it, at their defaults too, and `gui_page` reads `on` only when the page was asked for and there was a window), the success flag and `exit_reason`, the plan count (the rounds that called the planner, `len(plan_times)`: a round that ends before any `plan()` call is not counted) and sense-action count, an `m8` block (observe count, parked objects, per-plan view-fact statistics, and with a look mode the look count and the per-plan look-fact statistics) when M8 is on, `m7_suspend_s` and `m7_suspensions` when M7 is on (see **M7: rediscovery and suspension**), the total and per-call planning times, the physical failures per action and at the goal, the integrity events with their count and kinds, `stack_fail_counts`, `blocked_giveup_shadows`, `pick_giveup_objects`, the boxel counts per replan, the end-of-run boxel counts and volumes by type, the init-state fact total with its per-predicate breakdown, and the world counts (next section).

Programmatic callers choose a raw level. `evaluation/eval_runner.py` runs each cell with `--log-level quiet --no-telemetry` (the per-step recorder stays out of the measured wall-clock; the world counts stay on) and reads `timing_summary.json`. A cell that does not produce a summary of its own gets a stub row with `success` false and one of these `exit_reason` values: `timeout` (killed at `--timeout`), `crash_exit<N>` (a process exit code other than 0 or 1, for example 70 for an exception out of `main()`; the row keeps the last 20 lines of the cell's stderr as `stderr_tail`, and a summary the crashed run wrote is not banked), `preflight_rejected` (the pre-flight refused the scene, with the message in `preflight_message`), `no_summary` (the run ended without a `timing_summary.json`), or `summary_mismatch` (the only new summary belongs to another cell, so it is not banked). A harness that reads `SUCCESS!`, `Plans executed` and the planning times from the process pipe uses `--log-level normal`, because the smart level keeps those lines in the run's files.

### World counts

Every episode record carries the drops and collisions the simulator saw, and whether the success was clean. `world/world_counts.py` builds the fields and keeps the robot's own tallies; `console/telemetry.py` counts the events. A drop is a carried body that left both finger pads, or on which the gripper opened, outside the release of a place. A collision is a body the gripper did not hold that moved by more than 3 mm after the arm, a body in its grip or a knocked body touched it, plus the monitor's `knocked_off_table` bodies. The observer is write-only: nothing in the pipeline reads the counts before the summary is written.

| Field | Content |
|-------|---------|
| `drops`, `collisions` | The counts, or `null` when nothing could see the events (a `0` is never written then). |
| `drop_detector`, `collision_detector` | How each count was detected, `cannot happen`, or `not detected`. |
| `clean_success` | `true` for a success with no drop and no collision, `false` for a failure, `null` for a success with an unknown count. |
| `drops_noticed`, `drops_noticed_by` | The losses of the held body the robot noticed itself, in total and by the check that noticed them: `entry` (the assert at the place and stack entry), `lift` (the re-verify after the post-pick lift), `carry` (`carry_hold_check`). |
| `collisions_reported` | The moves after which the executor's own contact report named a contact. |
| `drop_events`, `collision_events`, `counts_cost_s` | The counted events, and the wall time the observer's checks took in the run. |

`--world-counts` (default `auto`) sets when the observer runs. In a headless run without the telemetry recorder (every eval passes `--no-telemetry`) it runs in a counts mode that writes no frames, heartbeats or stream files, only `world_counts.json` in the run directory; with the recorder on it keeps the same counts. A run nothing watches records `null`, not `0`.

### The run directory

| File | Content |
|------|---------|
| `run_<timestamp>.log` | The full log: the stdout tee plus DEBUG logging. |
| `console_debug.log` | Smart level only: the raw stdout and stderr of the whole process (PyBullet's messages, TAMPURA's logger, PDDLStream's iteration and summary dumps, FastDownward), plus every console line mirrored as `[console] ...`. |
| `ledger.jsonl` | The run ledger (below). |
| `boxel_data.json` | The initial boxel registry. |
| `problem_debug.pddl`, `problem_initial.pddl` | The exported initial PDDL problem: the export is written as `problem_debug.pddl` and copied as `problem_initial.pddl`. |
| `eye.log`, `eye.jsonl` | World-eye snapshots; the PNG images only with `--save-screenshots on`. |
| `telemetry.log`, `telemetry.jsonl` | World telemetry (on by default for headless runs). |
| `world_counts.json` | The observer's drop and collision counts (see **World counts**). |
| `timing_summary.json` | The metrics artefact. |

**The ledger** is an append-only event stream, one JSON object per line, opened by `RunLogger`. It holds the domain and stream files the planner loaded (with SHA-256 hashes) and the switches in force; every `plan()` result (mission or disposal); every dispatched step and how it ended (`step`, `step_end`; rows written in between carry the plan and step number); the runtime motion re-solve before a move (`move_resolve`); the commanded destination of a place (`place_target`); the sense, observe and look results (`look_reveals`, `look_result`); each M7 suspension's start and end (`m7_suspension`) and each discovery by a sense (`sense_discovery`); the at-home test; and one provenance row per belief change of a shadow fragment (`belief`, naming the observation channel behind it). Writing an event never feeds a decision, and a write that fails is counted, printed and recorded when the ledger closes. `tools/bridge_gates.py ledger <run_dir>` checks a ledger, and `tools/episode_metrics.py` reads a run's ledger, eye records and timing summary to tabulate its time and action metrics (planning time, steps by kind, time per kind).

### The curated console

At `--log-level smart` the terminal shows a narration written by `console/console_ui.py` instead of the raw stream. `console/console_ui.py` holds `class Console(ConsoleScreen, ConsoleNarration)`: the words are in `console/console_phrases.py`, the drawing (`ConsoleScreen`) in `console/console_screen.py` and the narration (`ConsoleNarration`) in `console/console_narration.py`. `console_ui.install_early()` runs at the top of each entry point (`test_full_pipeline.py` and the bridge driver), before PyBullet is imported: it duplicates the terminal's file descriptor for its own output, points file descriptors 1 and 2 at a debug file so that C-level prints (PyBullet, FastDownward) cannot reach the terminal, and prints the banner. `RunLogger` then attaches the console, which moves the debug file to `<run_dir>/console_debug.log`; until a run directory exists (a start that stops at an argparse error or a pre-flight rejection), the debug file lives in `~/.cache/semantic_boxels/`. The pipeline's own `print` output keeps flowing into the run log through the logger's stdout tee; the console reads that stream and the ledger rows to decide what to show, and nothing in it feeds a decision.

What the terminal shows, in the order of a run:

1. A banner, then `Starting up` with the start-up notes, and `ready` with the elapsed time once the run directory exists.
2. `Mission: ...` with the run id, the scene and the switches.
3. What the robot sees and is after: `I see N objects on the table and K spaces hidden behind them.` and `I am after <target>. ...`, with the oracle's note about where the target hides.
4. For each planner call, a `Thinking` line (its context: what is in the hand and how many spaces are still unchecked) completed in place with the number of steps and the planning time, followed by one sentence of intent such as `I will look closer at x, pick it up, set it down on a free spot, ...`. A disposal plan reads `Thinking... where to put x down`.
5. One line per step in the first person (`Moving in for a look at`, `Picking up`, `Setting x down on a free spot`, `Looking into the space behind x for y`, `Going home`), completed in place with the step's time and its outcome (`done`, `found it`, `nothing there, replanning`, `failed: <reason>, replanning`). Notable observations appear as indented lines under the step, for example `I have a firm grip on x: its half-width is 33.1 mm, I expected 35.0 mm`; an M7 suspension reads `I keep finding the same thing in <region> (...), so I set that space aside for 120 s`, and its end `<region> is back on my list: its time aside is over`.
6. Warnings: the pipeline's `ERROR`, `WARNING`, `NOTE:` and `PHYSICAL_FAILURE` lines, and the pre-flight and seed notes, appear verbatim as warning lines.
7. The end: a rule, then `Done.` with what is held, or `Failed.` with the reason and the exit reason, one line of statistics (where the target was found, spaces searched, plans, steps done and failed, planning time, total time) and the run directory.

Internal names are phrased as places: a free-space boxel is `a free spot`, `shadow_of_x` is `the space behind x`, an interior region `interior_of_x` is `the space under x`, a view configuration is `a look at x` or `a step back`, and `q_home` is `home`; object names appear as they are.

While the robot starts up, plans or executes a step, a small colour animation of the action (one sprite per action from `console/console_art.py`, generated by `tools/sprite_tool.py` from `tools/sprites/*.txt`) is drawn beside a status line. The full view needs a terminal of at least 48 columns and 12 rows; a narrower terminal gets a one-line status; a captured console (a file, not a terminal) gets plain text without colour or animation. A locale without UTF-8 gets ASCII stand-ins for the glyphs.

Sound is opt-in. `SB_AUDIO=on` plays synthesized retro music and effects through Windows (`console/console_audio.py`, `tools/console_speaker.ps1`), `SB_AUDIO=sfx` the effects only, and `SB_VOICE=on` adds a spoken narration; the launcher sets them with `-Music`, `-Sfx` and `-Voice`. The pieces are `act` and `think` (loops), `startup`, `found`, `warn`, `fail`, `success`, `failure`, and `death` and `gold` for the Wumpus world.

A task other than the boxel and TAMPURA runs can phrase the narration itself: `console_ui.set_task(task)` registers an object whose optional methods (`describe_step`, `intention`, `think_lines`, `step_end`, `sprite_for`, `speech`, `summary_done`, `summary_failed`, `summary_stats`, `on_ledger_event`) are asked first; a method that is missing, returns `None` or raises leaves the default words. The Wumpus world registers one (`wumpus/console_words.py`), which also adds sprites (`drive`, `look_down`, `grab`, `breeze`, `stench`, `glitter`, `fall`, `wumpus`).

While the console is installed, SIGINT is set to its default action (terminate), so Ctrl-C ends the process at once even when PyBullet's client is stuck in C code.

---

**See Also:**
- [Planning System](Planning_System): How plans are constructed and how replanning works.
- [Robot Control and Streams](Robot_Control_and_Streams): The IK, motion planning, and actuation functions called during execution.
- [Scene Environment](Scene_Environment): The PyBullet environment that execution operates within.
- [PDDL Domain Reference](PDDL_Domain_Reference): The PDDL actions that map to these execution handlers.
- [Core Data Structures](Core_Data_Structures): The `BeliefState` and `BoxelRegistry` types the handlers update.
- [Evaluation Framework](Evaluation_Framework): How `timing_summary.json` is aggregated across runs.
- [Design Decisions](Design_Decisions): Why actions contain hidden sub-actions; friction-based grasping.

---

[Back to Home](Home)
