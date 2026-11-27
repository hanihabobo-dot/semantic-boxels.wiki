[Back to Home](Home)

# Architecture Overview

## Overview

This page gives a bird's-eye view of the Semantic Boxels system. It shows the module dependency hierarchy, the end-to-end data flow from camera observation through planning to execution, and a summary of every active module and the main tools in the repository: the pipeline itself (with its optional look action and arm camera), the run observers and the curated console, the evaluation tools, the TAMPURA bridge that runs the pipeline inside TAMPURA's `find_dice` environment, and the 3-D Wumpus world. For detailed documentation of individual modules, follow the links to the respective pages.

---

## Module Dependency Diagram

The following diagrams show the import relationships between the active Python modules, grouped by layer. Arrows point from the importing module to the imported module. Dotted arrows are imports made inside a function, or relations that are not imports (a subprocess, a file read). Imports that exist only for type hints are left out.

### Pipeline modules

```mermaid
graph TD
    subgraph core["Core types"]
        boxel_types["world/boxel_types.py"]
        boxel_data["world/boxel_data.py"]
    end
    subgraph spatial["Perception & spatial reasoning"]
        boxel_env["world/boxel_env.py"]
        world_scenes["world/world_scenes.py"]
        world_placement["world/world_placement.py"]
        perception["sensing/perception.py"]
        shadow_calculator["world/shadow_calculator.py"]
        free_space["world/free_space.py"]
        cell_merger["world/cell_merger.py"]
        uniform_grid["world/uniform_grid.py"]
        reboxelize["world/reboxelize.py"]
        visualization["console/visualization.py"]
        arm_eye["sensing/arm_eye.py"]
        interior_regions["world/interior_regions.py"]
    end
    subgraph planning["Planning"]
        pddlstream_planner["planning/pddlstream_planner.py"]
        streams["planning/streams.py"]
        robot_utils["acting/robot_utils.py"]
        pose_belief["sensing/pose_belief.py"]
        observe_views["sensing/observe_views.py"]
        m8_domain["planning/m8_domain.py"]
        slip_fixes["acting/slip_fixes.py"]
        look_domain["planning/look_domain.py"]
        look_views["sensing/look_views.py"]
    end
    subgraph exec["Execution & orchestration"]
        test_full_pipeline["test_full_pipeline.py"]
        episode_state["episode_state.py"]
        world_setup["world/world_setup.py"]
        planner_setup["planning/planner_setup.py"]
        episode_goals["planning/episode_goals.py"]
        execution["acting/execution.py"]
        execution_hand["acting/execution_hand.py"]
        execution_render["acting/execution_render.py"]
        look_action["sensing/look_action.py"]
        belief["sensing/belief.py"]
    end
    subgraph observers["Observers & console"]
        run_logger["console/run_logger.py"]
        pipeline_args["pipeline_args.py"]
        console_ui["console/console_ui.py"]
        console_phrases["console/console_phrases.py"]
        console_screen["console/console_screen.py"]
        console_narration["console/console_narration.py"]
        console_art["console/console_art.py"]
        console_audio["console/console_audio.py"]
        telemetry["console/telemetry.py"]
        world_counts["world/world_counts.py"]
        world_eye["world/world_eye.py"]
        gui_page["console/gui_page.py"]
        page_boxels["console/page_boxels.py"]
    end
    subgraph eval["Evaluation (offline)"]
        eval_runner["evaluation/eval_runner.py"]
        eval_plotter["evaluation/eval_plotter.py"]
        collect_eval_corpus["evaluation/collect_eval_corpus.py"]
    end

    boxel_env --> boxel_types
    boxel_env --> boxel_data
    boxel_env --> perception
    boxel_env --> robot_utils
    boxel_env --> shadow_calculator
    boxel_env --> free_space
    boxel_env --> uniform_grid
    boxel_env --> visualization
    boxel_env --> telemetry
    boxel_env --> world_scenes
    boxel_env --> world_placement
    world_placement --> world_scenes
    boxel_data --> run_logger
    shadow_calculator --> boxel_data
    free_space --> boxel_data
    free_space --> boxel_types
    free_space --> visualization
    cell_merger --> boxel_data
    uniform_grid --> boxel_data
    reboxelize --> boxel_data
    reboxelize --> cell_merger
    visualization --> boxel_data
    streams --> boxel_data
    streams --> robot_utils
    streams --> pose_belief
    observe_views --> perception
    observe_views --> robot_utils
    observe_views --> streams
    observe_views -.-> visualization
    pddlstream_planner --> boxel_data
    pddlstream_planner --> streams
    pddlstream_planner --> robot_utils
    pddlstream_planner --> perception
    pddlstream_planner --> pose_belief
    pddlstream_planner --> observe_views
    robot_utils --> telemetry
    execution --> boxel_data
    execution --> perception
    execution --> pose_belief
    execution --> reboxelize
    execution --> streams
    execution --> robot_utils
    execution --> run_logger
    execution --> telemetry
    execution --> world_eye
    execution -.-> observe_views
    execution --> arm_eye
    execution --> interior_regions
    execution --> execution_hand
    execution --> execution_render
    execution_hand --> robot_utils
    execution_render --> boxel_data
    execution_render --> perception
    execution_render --> pose_belief
    execution_render --> arm_eye
    arm_eye --> boxel_data
    arm_eye --> robot_utils
    interior_regions --> boxel_data
    interior_regions --> run_logger
    look_domain --> m8_domain
    pddlstream_planner -.-> look_domain
    look_views --> boxel_data
    look_views --> perception
    look_views --> robot_utils
    look_views --> streams
    look_views --> observe_views
    look_views --> interior_regions
    look_action --> boxel_data
    look_action --> perception
    look_action --> robot_utils
    look_action --> pose_belief
    look_action --> run_logger
    look_action --> observe_views
    look_action --> look_views
    look_action --> interior_regions
    look_action --> execution
    world_eye --> boxel_data
    world_eye --> perception
    world_eye --> robot_utils
    world_eye --> telemetry
    belief --> run_logger
    execution --> world_counts
    robot_utils --> world_counts
    run_logger --> world_counts
    test_full_pipeline --> world_counts
    eval_runner --> world_counts
    run_logger --> console_ui
    run_logger --> pipeline_args
    console_ui --> console_phrases
    console_ui --> console_screen
    console_ui --> console_narration
    console_narration --> console_phrases
    console_narration --> console_screen
    console_screen --> console_phrases
    console_screen -.-> console_art
    console_screen -.-> console_audio
    test_full_pipeline --> episode_state
    test_full_pipeline --> world_setup
    test_full_pipeline --> planner_setup
    test_full_pipeline --> episode_goals
    world_setup --> boxel_data
    world_setup --> cell_merger
    world_setup --> streams
    world_setup --> execution
    world_setup --> visualization
    world_setup --> arm_eye
    world_setup --> interior_regions
    planner_setup --> pddlstream_planner
    planner_setup --> belief
    planner_setup --> execution
    planner_setup --> observe_views
    planner_setup --> look_views
    planner_setup --> m8_domain
    planner_setup --> pose_belief
    planner_setup --> run_logger
    planner_setup --> world_eye
    planner_setup --> interior_regions
    test_full_pipeline --> boxel_env
    test_full_pipeline --> pddlstream_planner
    test_full_pipeline --> execution
    test_full_pipeline --> belief
    test_full_pipeline --> reboxelize
    test_full_pipeline --> observe_views
    test_full_pipeline --> pose_belief
    test_full_pipeline --> m8_domain
    test_full_pipeline --> world_eye
    test_full_pipeline --> telemetry
    test_full_pipeline --> run_logger
    test_full_pipeline --> console_ui
    test_full_pipeline --> slip_fixes
    test_full_pipeline --> look_domain
    test_full_pipeline --> look_views
    test_full_pipeline --> look_action
    test_full_pipeline --> arm_eye
    test_full_pipeline --> interior_regions
    boxel_env --> slip_fixes
    execution --> slip_fixes
    streams --> slip_fixes
    robot_utils --> slip_fixes
    pose_belief --> slip_fixes
    boxel_env --> gui_page
    world_setup --> gui_page
    world_setup --> page_boxels
    test_full_pipeline -.-> gui_page
    page_boxels --> boxel_data
    page_boxels --> visualization
    collect_eval_corpus --> boxel_env
    eval_runner -. subprocess .-> test_full_pipeline
    eval_plotter -. reads CSV .-> eval_runner
```

`world/boxel_data.py` is the central hub: the geometry producers, the streams, the planner, the executor and the world eye all import it, and `BoxelData` is the only boxel representation. The producers (`FreeSpaceGenerator`, `CellMerger`, `ShadowCalculator`) emit it directly. `world/boxel_data.py` imports `ledger_belief` from `console/run_logger.py`, so a registry change that removes a shadow writes a belief row to the run ledger. `sensing/perception.py`, `console/telemetry.py`, `world/world_counts.py` and `planning/m8_domain.py` import no repository module. `test_full_pipeline.py` also imports `boxel_data`, `cell_merger`, `perception`, `robot_utils`, `streams` and `visualization` directly; those edges are left out of the diagram.

`test_full_pipeline.py` holds `main()` and the stage functions it calls in turn; the state they share is the `EpisodeState` of `episode_state.py`, and the set-up stages of the world and the planner are in `world/world_setup.py` and `planning/planner_setup.py`. `world/world_scenes.py`, `episode_state.py`, `planning/episode_goals.py` and `pipeline_args.py` import no repository module. `acting/execution.py` imports `acting/execution_hand.py` and `acting/execution_render.py`, which hold its helpers for the robot's hand and for judging one render. `console/console_ui.py` builds `Console` from `ConsoleScreen` (`console/console_screen.py`) and `ConsoleNarration` (`console/console_narration.py`), which share the words of `console/console_phrases.py`.

The look mode adds five modules on top of this graph (see [Look and Arm Camera](Look_and_Arm_Camera) for what they do). `planning/look_domain.py` imports only `planning/m8_domain.py` and is read by `test_full_pipeline.py`, by the planner (inside a function) and by the bridge policy. `sensing/look_views.py` and `sensing/look_action.py` build on `sensing/observe_views.py`; `sensing/look_action.py` imports `acting/execution.py` and calls its sense and registration helpers. `sensing/arm_eye.py` and `world/interior_regions.py` sit beside the geometry modules: `acting/execution.py`, `test_full_pipeline.py` and the set-up stages import them; the two modules themselves import no look module.

The evaluation tools are offline: `evaluation/eval_runner.py` spawns `test_full_pipeline.py` as a subprocess per cell (it does not import it), and `evaluation/eval_plotter.py` consumes the resulting CSV.

### TAMPURA bridge

```mermaid
graph TD
    subgraph bridge["tampura_bridge/"]
        run_bridge["run_bridge_on_finddice.py"]
        policy["policy.py"]
        env_adapter["env_adapter.py"]
        task_spec["task_spec.py"]
        scoring["scoring.py"]
        gate_hooks["gate_hooks.py"]
        g13_runtime["g13_runtime.py"]
        timed_policy["timed_policy.py"]
        camera_overlay["camera_overlay.py"]
        gui_panes["gui_panes.py"]
        final_world["final_world.py"]
    end
    subgraph pipe["Pipeline modules"]
        test_full_pipeline["test_full_pipeline.py"]
        boxel_env["world/boxel_env.py"]
        boxel_types["world/boxel_types.py"]
        run_logger["console/run_logger.py"]
        console_ui["console/console_ui.py"]
        m8_domain["planning/m8_domain.py"]
        robot_utils["acting/robot_utils.py"]
        telemetry["console/telemetry.py"]
        world_counts["world/world_counts.py"]
        world_eye["world/world_eye.py"]
        slip_fixes["acting/slip_fixes.py"]
        look_domain["planning/look_domain.py"]
        arm_eye["sensing/arm_eye.py"]
    end
    subgraph drv["tools/"]
        bridge_gates["bridge_gates.py"]
        eye_render_audit["eye_render_audit.py"]
        bridge_campaign["_bridge_campaign.py"]
        bridge_report["_bridge_report.py"]
        run_tampura_timed["run_tampura_timed.py"]
    end

    run_bridge --> console_ui
    run_bridge --> policy
    run_bridge --> gui_panes
    run_bridge --> g13_runtime
    run_bridge --> world_counts
    run_bridge --> slip_fixes
    run_bridge -. loads by path .-> bridge_gates
    policy --> test_full_pipeline
    policy --> m8_domain
    policy --> look_domain
    policy --> slip_fixes
    policy --> run_logger
    policy --> robot_utils
    policy --> telemetry
    policy --> world_eye
    policy --> env_adapter
    policy --> gate_hooks
    policy --> scoring
    policy --> task_spec
    policy --> camera_overlay
    camera_overlay --> run_logger
    camera_overlay -.-> console_ui
    env_adapter --> boxel_env
    env_adapter --> boxel_types
    env_adapter --> gate_hooks
    env_adapter --> task_spec
    scoring --> robot_utils
    scoring --> gate_hooks
    gate_hooks --> run_logger
    g13_runtime -.-> env_adapter
    timed_policy --> g13_runtime
    timed_policy --> final_world
    run_tampura_timed --> timed_policy
    eye_render_audit --> arm_eye
    eye_render_audit --> robot_utils
    eye_render_audit --> gate_hooks
    eye_render_audit -.-> test_full_pipeline
    bridge_campaign -. spawns .-> run_bridge
    bridge_campaign -. spawns .-> run_tampura_timed
    bridge_report -. reads campaign files .-> bridge_campaign
```

The bridge sits on top of the pipeline. `policy.py` runs `test_full_pipeline.main()` inside TAMPURA's rollout, `env_adapter.py` subclasses `BoxelTestEnv`, and `run_bridge_on_finddice.py` is the driver of arm O (the boxel pipeline run through the bridge). `timed_policy.py` belongs to arm T (TAMPURA as shipped, timed) and calls `final_world.py` once after TAMPURA's rollout. `camera_overlay.py` is the observer behind `-Draw cameras`. With `--look` the policy loads the look domain through `planning/look_domain.py`; with `--eye arm` it declares no fixed camera to the gate hooks, so the camera gate lets through only the wrist camera at its forward-kinematics pose. `tools/eye_render_audit.py` runs one tabletop episode with `--look boxel --eye arm` and checks every render against the same rule. `gate_hooks.py` also reaches `robot_utils`, `streams`, `pddlstream_planner`, `telemetry`, `world_eye`, `boxel_env` and `boxel_data` through imports inside functions, to wrap them at runtime.

### Wumpus world imports

```mermaid
graph TD
    subgraph wumpus["wumpus/"]
        run_wumpus["run_wumpus.py"]
        world["world.py"]
        env["env.py"]
        incidents["incidents.py"]
        knowledge["knowledge.py"]
        explore["explore.py"]
        lw1_driver["lw1_driver.py"]
        lw1_exec["lw1_exec.py"]
        lw1_problem["lw1_problem.py"]
        trace["trace.py"]
        replay["replay.py"]
        narrate["narrate.py"]
        console_words["console_words.py"]
        narrate_demo["narrate_demo.py"]
        paint_render["paint_render.py"]
    end
    subgraph pipe["Pipeline modules"]
        boxel_data["world/boxel_data.py"]
        perception["sensing/perception.py"]
        robot_utils["acting/robot_utils.py"]
        run_logger["console/run_logger.py"]
        console_ui["console/console_ui.py"]
    end

    env --> world
    env --> incidents
    env --> boxel_data
    env --> perception
    env --> robot_utils
    env -.-> knowledge
    run_wumpus --> world
    run_wumpus --> console_ui
    run_wumpus -.-> env
    run_wumpus -.-> incidents
    run_wumpus -.-> narrate
    run_wumpus -.-> explore
    run_wumpus -.-> lw1_driver
    run_wumpus -.-> paint_render
    run_wumpus -.-> run_logger
    lw1_driver --> lw1_exec
    lw1_driver --> lw1_problem
    lw1_driver --> incidents
    lw1_driver --> trace
    lw1_driver --> world
    lw1_driver -.-> narrate
    lw1_driver -.-> env
    lw1_problem --> world
    replay --> lw1_exec
    replay --> incidents
    replay --> trace
    replay --> world
    replay -.-> env
    paint_render --> env
    paint_render --> knowledge
    narrate --> console_ui
    narrate --> run_logger
    narrate -.-> console_words
    console_words --> console_ui
    narrate_demo --> narrate
    narrate_demo --> console_ui
    narrate_demo --> world
    narrate_demo -.-> run_logger
```

`wumpus/` is a package of its own beside the pipeline: `env.py` builds the world in PyBullet and imports `boxel_data`, `perception` and `robot_utils`, and `run_wumpus.py` runs one episode with a controller (`explore.py` or `lw1_driver.py`). `narrate.py` writes the controller's events to the run ledger and so to the curated console, whose words for this world come from `console_words.py`. `lw1_driver.py`, `lw1_exec.py`, `lw1_problem.py`, `trace.py` and `replay.py` connect the LW1 planner to the robot. The pipeline modules import nothing from `wumpus/`. [Wumpus World](Wumpus_World) describes the package.

---

## Data Flow

The system processes data through a pipeline with a replanning feedback loop. Each stage transforms the world state into progressively more abstract representations until the planner can reason symbolically. M8, M9 and M10 name the model tweaks listed under [Model tweaks and switches](#model-tweaks-and-switches) in the Module Summary.

```mermaid
flowchart TD
    A["1. PyBullet Scene Setup"] --> B["2. Camera Observation<br/>(RGB, depth, segmentation)"]
    B --> C["3. Object Detection<br/>(from the render)"]
    C --> D["4. Object Boxels (AABBs)"]
    D --> E["5. Shadow Calculation (raycasting)"]
    E --> F["6. Shadow Boxels"]
    D --> G["7. Free-Space Discretization<br/>(octree OR uniform grid)"]
    F --> G
    G --> H["8. Cell Merging (semantic only)"]
    H --> I["9. BoxelRegistry (typed, with IDs)"]
    I --> J["10. PDDLStream Problem Construction"]
    J --> K["11. Planning (FastDownward + streams)"]
    K --> L["12. Action Execution"]
    L --> M{"13. Outcome?"}
    M -->|"found_target"| N["14. Pick / Stack Target, Goal Test"]
    M -->|"clear_but_empty,<br/>contains_nontarget, still_blocked"| O["15. Update Belief + Re-boxelize"]
    M -->|"integrity check sees<br/>the world changed"| O
    O --> J
```

### Stage Descriptions

| Stage | Module | Output |
|-------|--------|--------|
| 1. Scene Setup | `world/boxel_env.py` (scenes from `world/world_scenes.py`, placement from `world/world_placement.py`), `world_setup.build_world` | PyBullet world with table, Franka Panda, occluders, targets and an optional tray, mirrored into a second `DIRECT` client for planning |
| 2. Camera Observation | `world/boxel_env.py` (`detect_objects`) | RGB + depth + instance segmentation of the fixed camera, rendered with `ER_TINY_RENDERER` in GUI and `DIRECT` mode alike. With `--eye arm` the overview camera is the arm camera at the arm's start configuration (`sensing/arm_eye.py`), and every later image is taken where the arm stands |
| 3. Object Detection | `sensing/perception.py` (`detect_objects_from_render`) | Per-object AABB and pose **estimates** from the segmented depth clouds, with a top-face rectangle fit for yaw and extents. The body-id oracle (`BoxelTestEnv.oracle_detect_objects` in `world/boxel_env.py`) is harness ground truth only |
| 4. Object Boxels | `world/boxel_env.py` (`generate_boxels`) | AABB `BoxelData` per **detected** object, from the estimates. An object that was not detected gets no boxel |
| 5. Shadow Calculation | `world/shadow_calculator.py` | Shadow AABBs per occluder, split around obstacles |
| 6. Shadow Boxels | `world/shadow_calculator.py` | `BoxelData` list with `boxel_type=SHADOW`. With `--interior-regions on`, an object whose class declares a cavity also owns one `interior` region under it (`world/interior_regions.py`) |
| 7. Free-Space Discretization | `world/free_space.py` or `world/uniform_grid.py` | FREE_SPACE `BoxelData` (octree leaves or grid cells) |
| 8. Cell Merging | `world/cell_merger.py` | Merged convex free-space `BoxelData` (semantic baseline only) |
| 9. BoxelRegistry | `world/boxel_data.py` (built by `world_setup.build_registry`) | `BoxelRegistry` with typed IDs and relationships, saved as `boxel_data.json`. With the model tweaks on, `record_initial_detections` (in `acting/execution_render.py`) sets the pose radius of the first registrations |
| 10. Problem Construction | `planning/pddlstream_planner.py` (`_build_init` with its `_facts_<part>` builders, and `sensing/observe_views.py` with M8) | PDDL init facts, goal, stream map. With M8 the sense and look configurations are static init facts computed in the plan twin. With `--look` the domain is the generated look domain and the look facts (`sensing/look_views.py` for the boxel look) are static init facts as well |
| 11. Planning | `planning/pddlstream_planner.py` + `planning/streams.py` | Action sequence (move, sense, observe, pick, place, place_hiding, stack; with `--look`, `look` in place of sense and observe) |
| 12. Execution | `test_full_pipeline.py` (`execute_plan`, `dispatch_step` and one `do_<action>` per action) + `acting/execution.py` | Physical robot actions in PyBullet. After each move, pick, place and stack, `world_integrity_check` reads one fresh observation |
| 13. Outcome | `acting/execution.py` (`sense_shadow_from_render`, `handle_sense_action`, `handle_observe_action`) | A sense is classified against one render of the fixed camera as `found_target`, `clear_but_empty`, `contains_nontarget` or `still_blocked`. An observe re-poses a registered object from the wrist camera. A look (`handle_look_action` in `sensing/look_action.py`) renders once with the wrist camera and writes only what the action's effects name |
| 14. Goal Test | `test_full_pipeline.py` (`_loop_done`, then `judge_success`) and `planning/episode_goals.py` (`goal_satisfied`) | The loop ends when the target body is held (holding goals; with a home configuration in the goal, the arm must also be home) or every `on` clause of the tower holds (stack goals). `_verify_holding` and `_verify_goal_physics` then check the result against the simulator |
| 15. Replanning | `test_full_pipeline.py` + `sensing/belief.py` + `world/reboxelize.py` + `acting/execution.py` | Updated `BeliefState`, newly detected bodies registered, re-boxelized registry, a replanned action sequence |

---

## Module Summary

### Core Types

| Module | Key Definitions | Documented In |
|--------|-----------------|---------------|
| `world/boxel_types.py` | `ObjectInfo` (with the class's declared `cavity`, `None` for a solid body), `OctreeNode`, `CameraObservation` | [Core Data Structures](Core_Data_Structures) |
| `world/boxel_data.py` | `BoxelData`, `BoxelRegistry`, `BoxelType`: the sole boxel representation, with JSON serialization. `BoxelData` also carries the pose belief of M8 and M9 (`pose_radius`, `yaw`, fitted extents), kept in memory only. `region_kind` (`lateral` or `interior`) and an object's `interior_boxel_ids` are written to JSON only when they differ from the defaults | [Core Data Structures](Core_Data_Structures) |

### Perception and Spatial Reasoning

| Module | Key Class / Function | Purpose | Documented In |
|--------|---------------------|---------|---------------|
| `world/boxel_env.py` | `BoxelTestEnv` | PyBullet environment: scene setup, dual physics clients, the fixed camera, render-based detection, boxel generation, oracle detection for harness checks. It derives from `WorldPlacement` and takes the scene types of `world/world_scenes.py`. With `adopt_client` it wraps an existing physics world instead of building one (the bridge's entry) | [Scene Environment](Scene_Environment) |
| `world/world_scenes.py` | `SceneConfig`, `ObjectSpec`, `ObjectShape`, `OBJECT_COLORS`, the scene builders (`default_scene`, `mixed_shapes_scene`, `stack_scene`, `scalability_scene`, `random_pairs_scene`) | What a scene holds (occluders and targets as `ObjectSpec` entries, their positions or the seed that draws them, the placement switches) and the five preset scenes. It imports no pybullet | [Scene Environment](Scene_Environment) |
| `world/world_placement.py` | `WorldPlacement` | The placement methods of the environment, as a mixin class: `_random_xy_positions` (rejection sampling inside the placement window), `_assert_xys_in_reach` (the reach check after a spawn) and `_hidden_xy_positions` (positions behind occluders, out of the camera's sight) | [Scene Environment](Scene_Environment) |
| `sensing/perception.py` | `detect_objects_from_render`, `ObjectDetection`, `unproject_depth_pixels`, `min_area_rect`, `sense_ray_slices`, `first_surface_interceptors`, `segment_aabb_hit_mask`, `grid_would_hit`, `SENSE_MARGINAL_BLOCKED_FRACTION` | Pure numpy, no pybullet: callers render and pass arrays. Render-based object detection (depth unprojection, per-object point clouds, growth-only AABB completion, top-face rectangle fit). The sense ray grid shared by the sense classifier, the blocker census and the placement-blocking facts, with its marginal-blocked tolerance. `grid_would_hit` is a pure-geometry findability predicate, diagnostic only | [Scene Environment](Scene_Environment) |
| `world/shadow_calculator.py` | `ShadowCalculator` | Shadow region computation via back-corner raycasting. One shadow AABB per occluder, split into two slabs where its lateral overhang overlaps an obstacle, and cut around other obstacles. `max_fragment_side` (default `None`) cuts fragments longer than that in x or y into equal cells; no production code sets it, so a run keeps the fragments uncut | [Spatial Reasoning](Spatial_Reasoning) |
| `world/free_space.py` | `FreeSpaceGenerator`, `split_free_boxel` | Octree-based free-space discretization (semantic baseline) | [Spatial Reasoning](Spatial_Reasoning) |
| `world/cell_merger.py` | `CellMerger`, `merge_free_space_cells` | Greedy merging of adjacent free-space cells into larger convex regions | [Spatial Reasoning](Spatial_Reasoning) |
| `world/uniform_grid.py` | `UniformGridGenerator` | Static uniform 3D grid of free-space cells (uniform baseline) | [Spatial Reasoning](Spatial_Reasoning) |
| `world/reboxelize.py` | `reboxelize_free_space` | Re-runs free-space generation and diffs against the registry between replans | [Spatial Reasoning](Spatial_Reasoning) |
| `console/visualization.py` | `BoxelVisualizer`, `conceal_overlay_for_observation`, `restore_overlay_after_observation` | PyBullet debug drawing for boxels (on by default in GUI mode, off with `--no-boxel-viz`; `BoxelVisualizer(phantoms=False)` draws lines and labels only, with no body in the world). The overlay is hidden for the duration of each observation render, so it never enters an observation | [Scene Environment](Scene_Environment) |
| `console/gui_page.py`, `console/page_boxels.py` | `start`, `Page`; `boxel_for_page`, `ground_for_page`, `show_on_page` | The browser page beside our own window (`--gui-page on`): the console, the camera's three pictures and the registry's boxels, display only | [Scene Environment](Scene_Environment#the-page-beside-the-window) |
| `sensing/arm_eye.py` | `check_mode`, `place_arm`, `use_start_view`, `follow_arm`, `start_camera`, `unseen_regions`, `unseen_boxels`, `TAMPURA_HOME_JOINTS` | The `--eye arm` mode: the overview camera is the arm camera, from the first image on. The camera pose is the hand's forward kinematics times the declared mount; `unseen_boxels` adds the part of the table the first image does not show as hidden-region boxels. `--eye arm` needs a look | [Look and Arm Camera](Look_and_Arm_Camera) |
| `world/interior_regions.py` | `configure`, `cast_for`, `cast_first_observation`, `note_seen_under`, `ENABLED` | The hiding region under a cover (`--interior-regions on`): an object whose class declares a cavity that holds the target class owns one more `SHADOW` boxel of kind `interior`, wired like a lateral fragment and searched by moving the cover away and looking. Records a target seen under a cover without registering it | [Look and Arm Camera](Look_and_Arm_Camera) |

### Planning

| Module | Key Class / Function | Purpose | Documented In |
|--------|---------------------|---------|---------------|
| `planning/pddlstream_planner.py` | `PDDLStreamPlanner`, `over_region_facts` | PDDLStream integration: `_build_init` (init facts, put together by builders named `_facts_<part>`: `_facts_registry`, `_facts_view_blocking`, `_facts_placement_hides`, `_facts_targets_and_tray`, `_facts_boxel_fits`, `_facts_config_and_home`, `_facts_m8`, `_facts_hand` and `_facts_stacking`), the stream map, and `plan()` over PDDLStream's adaptive algorithm with a FastDownward search (`--planner`, default `ff-astar2`). With a look mode on it also builds the look facts (`_look_facts` for the boxel look, `_look_facts_centred` for the centred look) as static init facts | [Planning System](Planning_System) |
| `planning/streams.py` | `BoxelStreams`, `RobotConfig`, `Trajectory`, `Grasp` | PDDLStream stream generators: grasp sampling, IK, motion planning. With M9 on and a valid fitted yaw, `sample_grasp` offers grasps at the object's yaw. `region_reach_aim` returns the reachable part of a hiding region (the centroid of the reachable points of a grid over its footprint) when the region's centre is out of reach, and `contact_target` aims there for a pick planned out of a region | [Robot Control and Streams](Robot_Control_and_Streams) |
| `acting/robot_utils.py` | `RobotModel`, `RenderingLock`, `solve_ik`, `is_config_collision_free`, `move_robot_smooth`, `close_gripper_until_contact` | Franka Panda constants, the robot model resolved by joint and link names, IK, collision checking, gripper control with the pick squeeze (`GRIP_SQUEEZE`) and the force hold of the `force_hold` slip fix, the solver-iteration constant of `solver_iters`, the wrist-camera pose | [Robot Control and Streams](Robot_Control_and_Streams) |
| `sensing/pose_belief.py` | `SWITCHES`, `pose_radius`, `commit_margin`, `pose_known`, `record_detection` | The pose belief of M8 and M9: how uncertain an object's believed centre is (`pose_radius`) against how much error a top-down pinch tolerates (`commit_margin`). Holds the per-run switches of the model tweaks. Pure numpy | [Planning System](Planning_System) |
| `sensing/observe_views.py` | `ObserveViews`, `wrist_render`, `wrist_observation` | M8's observation configurations: sense configurations that keep the arm out of the eye's view of a region, and look configurations for the wrist camera (`look_configs`, `look_candidates`, `look_at_pose`; the object-centred look has its own stand-off and offset sets). Each candidate is judged by the executor's own render test in the plan twin, and `explain_notes` says why a candidate was dropped | [Planning System](Planning_System) |
| `planning/m8_domain.py` | `generate`, `domain_file`, `sha` | M8's declared domain delta and the generator that applies it to `pddl/domain_pddlstream.pddl` | [PDDL Domain Reference](PDDL_Domain_Reference) |
| `planning/look_domain.py` | `mode_of`, `generate`, `domain_file`, `GENERATED_FILES` | The look-mode domain: M8's generated domain with the `observe` action removed and the `sense` action and its visibility derivations replaced by the `look` action (`pddl/domain_pddlstream_look.pddl`, the boxel look) or by the object-centred `look` (`pddl/domain_pddlstream_look_centred.pddl`). Written by `tools/gen_bridge_domain.py --look` or `--look-centred`; `domain_file` refuses a missing or stale file | [Look and Arm Camera](Look_and_Arm_Camera) |
| `sensing/look_views.py` | `LookViews`, `LookGoal`, `region_goal`, `object_goal` | Where the camera goes for a boxel look: wrist-camera poses inside a free-space viewpoint boxel, chosen analytically and then by the executor's render test in the plan twin, and the static facts of each certified configuration (what it reveals, what blocks it) | [Look and Arm Camera](Look_and_Arm_Camera) |
| `acting/slip_fixes.py` | `register`, `configure`, `on`, `spec`, `resolve`, `DEFAULT_ON` | The switch registry of the die-slip fixes (`--slip-fixes`): a fix registers its name where it lives and asks `on(name)` where its behaviour differs. Four fixes are on by default (`solver_iters`, `force_hold`, `pose_radius_keep`, `grasp_wrist_home`), two are off (`carry_hold_check`, `carry_trapezoid`) | [Execution Pipeline](Execution_Pipeline) |

#### Model tweaks and switches

`main()` reads the switches of the model tweaks once per run from the command line: M8, M9, M10 and the aperture rule go into `pose_belief.SWITCHES`, the squeeze into `robot_utils.GRIP_SQUEEZE`, M7 into `execution.M7`, the interior-regions switch into `interior_regions.ENABLED`, and the over-region switch onto the planner. With M8 on, the planner commits to a pick only when an object's `pose_radius` is within its `commit_margin` (the `obj_pose_known` fact); otherwise it plans an `observe` first.

| Switch | Default | What it does |
|--------|---------|--------------|
| `--m8` (M8) | on | Pose-gated pick, view-clear sense configurations and a wrist-camera `observe` action. Loads the generated domain `pddl/domain_pddlstream_m8.pddl` |
| `--m9` (M9) | on | Object-fitted grasps: yaw and extents from the top-face rectangle instead of the AABB candidates |
| `--m10` (M10) | on | A failed pick that touched the target makes its pose unknown; there is no in-action retry |
| `--pick-aperture-from-pose` | on | The pads open to the pinch half-width plus the pose radius plus 8 mm, capped at the finger limit |
| `--sense-over-region` | on | With M8, the arm senses a region from the target's pick configuration over it when the arm there keeps out of the eye's view, then picks from there. Off returns the arm to a static view configuration before every sense |
| `--grip-squeeze-mm` | 0.5 | How far inside the measured width the pick's close holds the pads, in mm |
| `--slip-fixes` | the four defaults | The die-slip fixes that are on (`acting/slip_fixes.py`): empty for the defaults, `none` for none, or a comma list |
| `--m7` (M7) | on | A sense that finds a registered body again keeps its still-hidden fragments and carves the new ones against every fragment, instead of dropping them unrendered. A body found again in the same region repeatedly suspends that region for `execution.M7_SUSPEND_S` (120 s) instead of marking it empty (`belief.suspend`) |
| `--look` | off | `boxel` (`on` is the same) or `centred`: one `look` action replaces `sense` and `observe`, with the generated look domain of `planning/look_domain.py`. Needs `--m8 on`. See [Look and Arm Camera](Look_and_Arm_Camera) |
| `--eye` | `fixed` | `arm`: every image comes from the arm camera (`sensing/arm_eye.py`); needs `--look boxel` or `--look centred`. `--eye-start-joints` gives the start configuration, which becomes `q_home` (default: the caller's home, else `arm_eye.TAMPURA_HOME_JOINTS`) |
| `--interior-regions` | off | The space under an object whose class declares a cavity is a hiding region (`world/interior_regions.py`) |

### Execution and Orchestration

| Module | Key Class / Function | Purpose | Documented In |
|--------|---------------------|---------|---------------|
| `test_full_pipeline.py` | `main`, the stage functions (`announce_run`, `modes_from_args`, `check_domain_matches_switches`, `choose_target_and_goal`, `map_blockers_and_bodies`, `arm_observers`, `start_loop`, `initial_home_readback`, `plan_or_stop`, `no_plan_ends_episode`, `execute_plan`, `dispatch_step`, `do_move`, `do_sense`, `do_observe`, `do_look`, `do_pick`, `do_place`, `do_stack`, `judge_success`, `report_episode`, `close_episode`), `build_tray_stack_goal`, `stream_move_waypoints`, `carry_trapezoid_schedule`, physics verifiers | Main entry point: end-to-end pipeline. `main()` makes the `EpisodeState` `st` and calls the stages in the order the episode runs them: the run's header and switches, the world (`world/world_setup.py`), the target and goal, the map of blockers and bodies, the telemetry observer, the planner (`planning/planner_setup.py`), the loop's starting counts and the home readback, then the loop of `plan_or_stop`, `no_plan_ends_episode` and `execute_plan` (which hands each step to `dispatch_step` and the `do_<action>` function of that action), and last the verdict, the report and the close. Installs the console at its top and ends through `console_ui.finish` | [Execution Pipeline](Execution_Pipeline) |
| `episode_state.py` | `EpisodeState`, `EpisodeOptions` | The state of one episode, shared by `main()` and its stage functions: the parameters of `main()` that no stage rebinds in `st.opts`, what the set-up stages build in `st.setup`, and what the loop carries from round to round in `st.counts`, `st.hand`, `st.arm`, `st.strikes`, `st.round` and `st.ending`. A stage binds its results as fields of `st` | [Execution Pipeline](Execution_Pipeline) |
| `world/world_setup.py` | `partition_extent`, `build_world`, `first_observation`, `build_registry` | The world stages of an episode: the size that sets the partition's cell, the settled world, the first observation and the boxel registry | [Execution Pipeline](Execution_Pipeline) |
| `planning/planner_setup.py` | `build_planner`, `export_initial_problem`, `arm_observe_views` | The planner stages of an episode: the belief and the planner with the run's switches, the export of the initial problem, and the views an observe or a look may use | [Execution Pipeline](Execution_Pipeline) |
| `planning/episode_goals.py` | `goal_satisfied`, `build_stack_goal` | The goal test the loop asks after every round, and the builder of a stack goal | [Execution Pipeline](Execution_Pipeline) |
| `acting/execution.py` | `execute_pick`, `execute_place`, `execute_stack`, `handle_sense_action`, `handle_observe_action`, `sense_shadow_from_render`, `compute_shadow_blockers`, `world_integrity_check`, `register_new_detections`, `refresh_object_aabbs`, `retire_lost_objects`, `carry_hold_begin`, `carry_hold_end`, `M7`, `M7_SUSPEND_S` | Physical action primitives translating PDDL actions to PyBullet motion (`execute_pick` applies M10 and the aperture rule), plus the perception and bookkeeping helpers that run between actions. `handle_sense_action` classifies a sense against one render and hands the outcome to its own function: `_sense_found_target`; `_sense_cleared` for an empty region or one with a non-target, whose bodies `_register_discovered_bodies` registers; `_sense_unlocalizable` for a non-target no pixel of the render localizes, after `_localize_slivers` has tried the few pixels there are; and `_sense_still_blocked` | [Execution Pipeline](Execution_Pipeline) |
| `acting/execution_hand.py` | `held_pad_contacts`, `audit_robot_held_state` | The robot's own hand: which bodies touch it and what its joints read back | [Execution Pipeline](Execution_Pipeline) |
| `acting/execution_render.py` | `frame_judgement`, `record_initial_detections` | What one render says about one body: whether its detection is complete, what a check may judge it for, and whether a release is seen; `record_initial_detections` sets the pose belief of the first registrations from such a render. With `--eye arm`, `frame_judgement` judges a body only when the image holds it wholly | [Execution Pipeline](Execution_Pipeline) |
| `sensing/look_action.py` | `handle_look_action`, `LOOK_SPEC`, `CENTRED_SPEC`, `LookResult` | The Python of the `look` action. It checks the precondition atoms the PDDL names, renders once with the wrist camera and writes exactly the effects the PDDL names; `LOOK_SPEC` and `CENTRED_SPEC` are that contract, which `tests/test_look_correspondence.py` compares with the PDDL. Blocked looks at one region are counted, and a region is parked after `STRIKE_PARK` (3) | [Look and Arm Camera](Look_and_Arm_Camera) |
| `sensing/belief.py` | `BeliefState` | Pure-Python epistemic state: per-shadow status (`unknown`, `not_here`, `found`, `unresolved`), moved occluders, and the suspensions of M7's give-up rule (`suspend`, `release_suspended`, `get_suspended_shadows`): a region parked as `unresolved` for a time and then returned to `unknown`. Belief changes of a shadow go to the run ledger | [Core Data Structures](Core_Data_Structures) |
| `console/run_logger.py` | `RunLogger`, `report_run_outcome`, `ledger_event`, `suspension_rows` | Timestamped run directory and log, the run ledger (`ledger.jsonl`) and run reporting (`timing_summary.json`, with the look count and per-plan look facts when a look mode is on, and every M7 suspension). At the `smart` level `RunLogger` attaches the curated console, and `ledger_event` and `report_run_outcome` feed it | [Execution Pipeline](Execution_Pipeline) |
| `pipeline_args.py` | `parse_pipeline_args` | The pipeline's command line: every flag, in the order it is added, and the rules applied after parsing, in this order: a holding goal on the default scene that names an object count (`--n-hidden`, `--n-occluders`, `--n-targets`) runs the `scalability` scene, the checks of `--n-hidden`, the rules of the `random-pairs` scene, and a stack goal on the default scene runs the `stack` scene | [Execution Pipeline](Execution_Pipeline) |

### Observers and Console

The observers read state and write files or terminal lines. None of them feeds the registry, the belief or the planner.

| Module | Key Class / Function | Purpose | Documented In |
|--------|---------------------|---------|---------------|
| `console/telemetry.py` | `WorldTelemetry`, `enable`, `disable` | Frame-level world telemetry: every body's pose, velocity, tilt and contacts, the arm's joints and end-effector speed, written to `telemetry.log` and `telemetry.jsonl` in the run directory. Heartbeats and physical events (fling, grip loss, topple, off-table, joint jump) go to the run log. On for headless runs, off under the GUI (`--telemetry` and `--no-telemetry` override). Its counts mode (`counts_only`) records no frames and keeps only the run's drop and collision counts; the recorder keeps the same counts, and both modes write them to `world_counts.json` | [Execution Pipeline](Execution_Pipeline) |
| `world/world_counts.py` | `episode_fields`, `from_run_dir`, `from_bridge_episode`, `wanted`, `notice_drop`, `report_collision` | The drop and collision fields of every episode record: `drops`, `collisions`, `drop_detector`, `collision_detector` and `clean_success` (success with no drop and no collision). A count that nothing could take reads `not detected`, never 0. The simulator's counts come from the telemetry observer; the robot's own notices (`drops_noticed`, `collisions_reported`) are counted in `acting/execution.py` and `acting/robot_utils.py` and only recorded. `--world-counts auto` (the default) gets the counts in every headless run, from the recorder when it is on and from the counts mode when it is off; under the GUI only `on` arms them, and `off` leaves the counts mode out. It imports no simulator and no repository module, so the runner, the bridge driver and the harnesses share it | [Execution Pipeline](Execution_Pipeline) |
| `world/world_eye.py` | `WorldEye`, `enable`, `snapshot` | Textual snapshots of the world, the belief and the camera view at the initial observation, after every plan, before every action, at every sense and at the end: `eye.log` to read, `eye.jsonl` for `tools/eye.py`. The camera and GUI images are saved only with `--save-screenshots on`, and `BOXEL_EYE_IMAGES=0` vetoes them | [Execution Pipeline](Execution_Pipeline) |
| `console/console_ui.py` | `install_early`, `attach`, `on_ledger_event`, `finish`, `set_task`, `Console` | The curated console of the `smart` log level (the default): the entry points and the `Console` class, which is built from `ConsoleScreen` (the drawing) and `ConsoleNarration` (the words it chooses). The robot narrates its episode in the first person: a banner, what it sees, what it intends before each plan, one line per step with its outcome, notable observations, warnings and a closing verdict. While it is busy, an animated colour sprite is drawn beside a status line. At start-up it points file descriptors 1 and 2 at a debug file (`<run_dir>/console_debug.log` once the run directory exists), so PyBullet, PDDLStream and FastDownward output reaches files only. Events come from `console/run_logger.py`: ledger rows, the stdout tee and the run outcome. Layouts: the animated block from 48 columns and 12 rows, a one-line status in a narrower terminal, plain text when output is captured. While installed it leaves SIGINT at its default action, so Ctrl-C ends the process at once, even when it is stuck in C code. `set_task` lets another task phrase the narration (the Wumpus world, `wumpus/console_words.py`): its methods (`describe_step`, `intention`, `sprite_for`, `think_lines`, `step_end`, `summary_done`, `summary_failed`, `summary_stats`, `speech`) may answer with the words for that place, and a missing method or a `None` answer leaves the default words; boxels and tampura set none. It names an interior region as "the space under" its cover and narrates an M7 suspension and its end. The raw levels (`normal`, `quiet`, `verbose`) leave the terminal untouched | [Execution Pipeline](Execution_Pipeline) |
| `console/console_art.py` | `SPRITES`, `PALETTE`, `ASCII_MAP` | Data only: 21 sprites (startup, think, move, carry, home, look, retract, pick, place, hide, stack, sense, observe, and eight for the Wumpus world: breeze, drive, fall, glitter, grab, look_down, stench, wumpus), the colour palette and ASCII stand-ins for locales without UTF-8. Generated by `tools/sprite_tool.py` from `tools/sprites/*.txt` | [Execution Pipeline](Execution_Pipeline) |
| `console/console_audio.py` | `Audio`, `wanted` | Opt-in sound for the console: synthesized retro sci-fi music that follows what the robot does, and a few effects (including `death` and `gold` for the Wumpus world). The WAV files are played through Windows by `tools/console_speaker.ps1`. Off unless `SB_AUDIO` is `on`, `music` or `sfx`; `SB_VOICE=on` adds Windows' voice for the narration | [Execution Pipeline](Execution_Pipeline) |
| `console/console_phrases.py` | `describe_step`, `intention` | The console's words: how a name, a step, a plan and a pipeline line become a sentence. The phrases, the rules that say which lines of the pipeline's narration the console listens to, and the status texts of a step's end. It draws nothing and holds no state | [Execution Pipeline](Execution_Pipeline) |
| `console/console_screen.py` | `ConsoleScreen` | The console's screen: the sizes and timings of the animated block, the glyph and colour tables, and the methods that write to the terminal (the committed lines, the live activity with its animated block, the banner) | [Execution Pipeline](Execution_Pipeline) |
| `console/console_narration.py` | `ConsoleNarration` | What the robot says for a ledger row and for a line of the pipeline's narration: the line kinds (`warn`, `note`, `statement`), the header, the handlers of the ledger's events and `narration`, which reads each pipeline line against the rules of `console/console_phrases.py` | [Execution Pipeline](Execution_Pipeline) |

### Evaluation (offline tools)

| Module | Key Function | Purpose | Documented In |
|--------|--------------|---------|---------------|
| `evaluation/eval_runner.py` | `iterate_matrix`, `cell_to_argv`, `aggregate`, `run_cell`, `run_cell_counted` | Batch evaluation: matrix sweeps over scenes, goals, seeds and baselines, one `test_full_pipeline.py` subprocess per cell. A cell takes only the summary of a run directory that did not exist before its launch, and a summary whose `run_config` belongs to another cell is not banked. A cell the pre-flight rejects is recorded as `preflight_rejected`. A cell whose process exits with an error (an exception in `main()` exits 70) is a crash row that keeps the last `STDERR_TAIL_LINES` (20) lines of stderr as `stderr_tail`, and a summary written before the crash is not banked. Every row carries the fields of `world/world_counts.py` | [Evaluation Framework](Evaluation_Framework) |
| `evaluation/eval_plotter.py` | plot functions, `write_summary_table` | Reads `aggregated.csv`, writes figures and summary tables | [Evaluation Framework](Evaluation_Framework) |
| `evaluation/collect_eval_corpus.py` | `_probe_worker` | Builds the pre-vetted seed corpus `evaluation/eval_corpus.json` | [Evaluation Framework](Evaluation_Framework) |
| `tools/episode_metrics.py` | CLI utility | Time and action metrics of pipeline runs side by side, read from each run's own records, including the time regions spend suspended by M7 | Source docstring |
| `tools/calibrate_debug_camera.py` | CLI utility | Recomputes the GUI debug-camera constants in `world/boxel_env.py` | [Scene Environment](Scene_Environment) |

### TAMPURA Bridge

`tampura_bridge/` runs this pipeline inside TAMPURA's `find_dice` environment, seed for seed, so the two systems are compared on the same task. Arm O is the boxel pipeline run through the bridge; arm T is TAMPURA as shipped, run through a timed subclass of its own policy. The bridge adds no decision logic: the policy returns one action per episode, `boxel_episode`, whose `execute_fn` runs `test_full_pipeline.main()` inside TAMPURA's executing world, and TAMPURA's rollout, belief update and reward run untouched. The honesty gates check that no run writes task-body or robot state outside the executor's dispatched actions, that no query reads a task body the belief does not hold, that the domain and stream files are the declared ones, and that TAMPURA's own code is unmodified, apart from one declared change to the `__init__.py` of `tampura_environments`. The plan, the gates and the numbered decision and fix records are in `docs/PAPER_AUDIT.txt` and `archive/tampura_bridge_plan_2026-10-25/`.

| Module | Key Definitions | Purpose |
|--------|-----------------|---------|
| `tampura_bridge/run_bridge_on_finddice.py` | `main` | Arm O's driver. Seeds the RNGs like TAMPURA's `run_planner.py`, builds TAMPURA's environment, checks the loaded scene file against the pinned seed-to-scene map, registers the `boxel_episode` schema and runs TAMPURA's rollout with the bridge policy. Writes `bridge_episode.json` with an outcome that combines TAMPURA's reward, any error and the ledger gates, and two overview pictures of the final scene (`overview_final.png`, `overview_final_top.png`, with the target ringed; only when the eye images are wanted). Takes `--slip-fixes`, `--draw` (`boxels`: the GUI also draws the boxels, lines only; `cameras`: the camera pictures of `camera_overlay.py`), `--world-counts` and `--corridor-test` beside the model switches. The record also carries the fields of `world/world_counts.py`. Installs the console at its top and ends through `console_ui.finish` |
| `tampura_bridge/policy.py` | `make_execute_fn`, `register_schema`, `bridge_policy_class` | The policy and the `boxel_episode` schema. The episode sets up the run logger and ledger, applies the declared physics set-up, runs the env adapter and `main()`, and builds the terminal observation from physical readback |
| `tampura_bridge/env_adapter.py` | `TampuraWorldEnv` | A `BoxelTestEnv` subclass over TAMPURA's executing world through the adopt-client path. Registers TAMPURA's bodies from its identity map and builds the plan twin in a fresh `DIRECT` client. Its object table carries no pose, and oracle calls raise |
| `tampura_bridge/task_spec.py` | constants | The declared task knowledge for `find_dice`: target category, hollow categories and cavities, class sizes, masses and frictions, the camera, the workspace window, the home configuration |
| `tampura_bridge/scoring.py` | `held_body`, `build_observation` | The terminal observation from physical readback: the body both finger pads hold, and the arm joints |
| `tampura_bridge/gate_hooks.py` | `install`, `GateConfig`, `GateViolation` | Runtime gate hooks. They wrap the pybullet calls that write world state or read ground truth, the camera, the motor commands and the planner call. A violation increments a counter, writes a ledger row and raises |
| `tampura_bridge/g13_runtime.py` | `check_arm_o`, `check_arm_t` | Per-run checks before TAMPURA's rollout: which schemas are registered, that no monkeypatch touches TAMPURA's classes, that loaded modules come from its checkout |
| `tampura_bridge/timed_policy.py` | `TampuraPolicyTimed` | Arm T's policy: TAMPURA's own, with `get_action` timed into a side log and one read of its final world after the rollout (`final_world.py`). `g13_runtime.py` accepts that one rollout body and no other |
| `tampura_bridge/final_world.py` | `record_after_rollout`, `read_world`, `FILE`, `PAD_GAP_MAX_M` | The standard success test read from arm T's live world once per episode, after its rollout: the target body attached, both finger pads within 5 mm of it, the arm joints at home. Written to `final_world.json` with the raw gaps and joint readings. A failed read never raises: it is recorded in the file, and `tools/gen_scene_eval.py` then keeps the episode as a non-success. Evaluation only: nothing it reads reaches TAMPURA's policy, belief or history |
| `tampura_bridge/camera_overlay.py` | `CameraObserver` | The observer behind `run tampura -Draw cameras`. It watches `pybullet.getCameraImage` and writes, per camera (`eye`, `wrist`), a picture (rgb, with depth and segmentation below) and a caption into a folder, which `tools/camera_view.ps1` shows in its own window; it also draws each camera's view volume as GUI debug lines. It renders nothing, asks the simulator nothing and adds no body, so the run is the same with and without it. It installs after the gate hooks and is removed before them, and an error in the observer turns it off with one warning and never reaches the run |
| `tampura_bridge/gui_panes.py` | `show`, `hide` | Switches PyBullet's panel with the three camera panes on in TAMPURA's window of a GUI run, and off before the driver renders its final overview | [Scene Environment](Scene_Environment#gui-panes-in-each-mode) |
| `tampura_bridge/tests/` | pytest cases | The gate hooks, the scoring controls, the ledger reader, the checks of TAMPURA's code, the adopted episode, the shadow table range, the final-world read, the rollout pin and the `-Draw` options |
| `tools/bridge_gates.py` | `static`, `domain`, `ledger`, `tree`, `tdriver`, `all` | The gates that run outside the pipeline process: import-graph and source-scan checks (with the reviewed `tools/bridge_gates_allowlist.txt`), the domain and stream hash check (it regenerates the M8 and look domains and compares them with the files, and a run that loaded a look domain must have loaded the regenerated one), the run-ledger reader (which checks, besides the writes of sense and observe steps, that the regions a look names are the ones its `look_reveals` row logged, and the channel of a belief change, including the end of an M7 suspension), the check of TAMPURA's trees, and the check that arm T's driver matches `run_planner.py`. `BRIDGE_SCENE_MANIFEST` adds the generated scenes' seeds to the scene map |
| `tools/_bridge_campaign.py`, `tools/_bridge_report.py` | CLI utilities | The campaign harness (both arms, seeds 0 to 19, two repetitions, serial and interleaved per seed, one wall-clock cap per episode) and its report (paired table, McNemar and Fisher tests, Wilson intervals, anytime figure) |
| `tools/run_tampura_timed.py`, `tools/tampura_sweep_cluster.py` | CLI utilities | Arm T's driver (TAMPURA's `run_planner.py` plus one import) and a headless multi-seed sweep of TAMPURA |
| `tools/gen_find_dice_scenes.py`, `tools/gen_scene_eval.py` | CLI utilities | Scenes from TAMPURA's own generator (`tampura_bridge/gen_scenes/find_dice/`: 240 scene files, seeds 100 to 339, with `manifest.json`) and the evaluation of both arms on them (`--o-args` passes pipeline flags such as `--look boxel --eye arm` or `--interior-regions on` to arm O). Success on both arms is the pipeline's own test: the target held between both finger pads, the arm at home; arm T's is read from `final_world.json`. An arm T episode whose final world could not be read stays in the denominator as a non-success and counts toward the stop rule. Every row carries the fields of `world/world_counts.py` and the memory readings of `tools/memwatch.py` |
| `tools/slip_eval.py`, `tools/slip_check.sh` | CLI utilities | The die-slip fixes' evaluation (arm O alone, one arm per switch set; an arm name may carry a driver flag after `@`, `--scenes` runs each episode on its own generated scene, `--rotate` rotates the arm order by seed) and the checks of one checkout |
| `tools/fd_defaults_table.py` | CLI utility | The table of the `find_dice` check of the candidate default switch sets, from the job folders of `tools/cluster/fd_defaults.sbatch`: success and no-plan counts, losses per carry (Fisher's exact test, Clopper-Pearson intervals), paired McNemar tests, planning and wall time. Standard library only; the shipped scenes and the generated scenes are never pooled |
| `tools/cu_eval.py`, `tools/cluster/cu_t.py` | CLI utility, driver | TAMPURA on its own `class_uncertain` task, one process per episode: `cu_t.py` runs TAMPURA's `run_planner.py` as it is, in TAMPURA's own virtual environment, plus one read of its world after the rollout; `cu_eval.py` builds the scratch directory, runs the episodes of one job (`--seeds`, `--reps`, `--cap`) and counts the rows (`--report`) |
| `tools/memwatch.py` | Library | Memory readings and limits for the evaluation harnesses: `/proc` readers and the per-episode `mem` fields (MemAvailable at start, end and minimum, peak resident set, children high-water mark, leftover processes), with a low-memory stop. Standard library only |
| `tools/p6_slots.py`, `tools/p6_report.py`, `tools/p6_smoke_check.py`, `tools/p6_merge_scenes.py`, `tools/cluster/p6_run.py` | CLI utilities | The tabletop benchmark of the current code against the thesis commit: the seed slots (`p6_slots.py`), one slot run through each arm's own runner (`evaluation/eval_runner.py`, or `eval_runner.py` at the root of a commit from before the folder layout) (`p6_run.py`), the verdict of the smoke cells (`p6_smoke_check.py`), the report over the job folders (`p6_report.py`) and the merge of freshly generated `find_dice` scenes into the scene folder and its manifest (`p6_merge_scenes.py`) |
| `tools/p6_view.py`, `tools/p6_view.ps1` | CLI utility, PowerShell wrapper | Prints the commands for watching the arms of a comparison in the GUI; it opens no window and starts no episode |
| `tools/draw_equiv_run.py`, `tools/draw_equiv_compare.py` | CLI utilities | The check that `-Draw` changes nothing the run does or sees: a bridge run with every camera image hashed, and the record-for-record comparison of two such runs |
| `tools/gen_bridge_domain.py` | CLI utility | Writes `pddl/domain_pddlstream_m8.pddl` from the live domain and M8's delta; with `--look` it writes `pddl/domain_pddlstream_look.pddl`, with `--look-centred` `pddl/domain_pddlstream_look_centred.pddl` (`--check` reports a stale file) |
| `tools/eye_render_audit.py` | CLI utility | Runs one tabletop episode with `--look boxel --eye arm`, records every `getCameraImage` call (client, callers, whether the matrices are the wrist camera at its forward-kinematics pose) to `renders.tsv` and `summary.json`, and exits 1 when a render is not |
| `tools/cluster/` | Slurm scripts | Jobs for a Slurm cluster: setup of both arms, the bridge run, the campaign, acceptance runs, the slip and generated-scene evaluations, the timing check of the final-world read (`bf70_timing.sbatch`), the default-switch check on `find_dice` (`fd_defaults.sbatch`), TAMPURA on `class_uncertain` (`cu_eval.sbatch`) and the tabletop benchmark with its scene generation (`p6_tabletop.sbatch`, `p6_gen_scenes.sbatch`). `rusage_run.py` runs one command and records its wall time, CPU time, peak memory and file reads. `push_snapshot.ps1` uploads one commit as an immutable `git archive` snapshot; `prune_work.sh` keeps the cluster data under a size cap |

### Wumpus World

`wumpus/` holds a 3-D Wumpus world: a PyBullet grid of cells with pits, wumpuses and a gold bar, a mobile Panda with a head camera, a controller that explores it and the episode runner. The world's hidden state is read only by the harness; a controller gets an env without `truth()`. [Wumpus World](Wumpus_World) describes the package in full.

| Module | Key Definitions | Purpose |
|--------|-----------------|---------|
| `wumpus/world.py` | `WumpusWorld`, `cell_name`, `cell_ij`, `parse_hidden_file` | The world as data: size, start, wumpuses, pits, gold and the percept rule (`stench`, `breeze`, `glitter`). Cells are named `p<i>-<j>`. `from_hidden` reads LW1's hidden-state literals, `random` is a seeded generator with LW1's counts by board size |
| `wumpus/env.py` | `WumpusEnv` | The PyBullet scene and the robot: a holonomic chassis driven kinematically in 2.5 cm steps, the Panda on top, a head camera looking straight down. `perceive`, `move`, `grab` and `show_knowledge`; it also records drops and collisions |
| `wumpus/incidents.py` | `fields`, `record`, `line` | The drop and collision fields of a Wumpus episode record (the fields of `world/world_counts.py`), detected inside `WumpusEnv` without changing an action, a pose or a simulation step |
| `wumpus/knowledge.py` | `entry`, `normalize`, `tile_state`, `label` | What a controller knows about each cell (`yes`, `no`, `maybe` for wumpus, pit and gold, and `visited`), in one controller-neutral form, and how the GUI paints it |
| `wumpus/explore.py` | `run_explore` | The explore test controller: propositional knowledge from `perceive()` alone, goes to the nearest unvisited safe cell, grabs on glitter, stops when no safe unvisited cell is left |
| `wumpus/lw1_driver.py`, `wumpus/lw1_exec.py`, `wumpus/lw1_problem.py` | `run_lw1`, `execute`, `write_problem` | LW1 (Bonet and Geffner) drives the robot. Each action LW1 executes is run by the robot (drive, camera, perception, grasp) and its observation goes back to LW1; the problem is written from the registry and LW1 never reads the hidden state |
| `wumpus/trace.py`, `wumpus/replay.py` | `first_divergence`, `replay` | Traces of an episode in LW1's terms, and the replay of an LW1 execution on the robot with the observations compared step by step |
| `wumpus/narrate.py`, `wumpus/console_words.py`, `wumpus/narrate_demo.py` | `begin`, `plan`, `percept`, `WumpusTask` | What a controller tells the run ledger and the curated console, the words, drawings and sounds of this world, and a console demo without PyBullet |
| `wumpus/paint_render.py` | `PaintedEnv` | Off-screen pictures of the knowledge painter, for runs without a window |
| `wumpus/run_wumpus.py` | `main` | One episode: `--size`, `--seed`, `--controller explore\|lw1`, `--source hidden\|random`, `--vis`, `--save-dir`. Writes `episode.json` with every step, the outcome and the fields of `wumpus/incidents.py` |

### Launcher and Run Tools

| File | Purpose |
|------|---------|
| `run.ps1` | One-word launcher in PowerShell, starting the run in WSL. `run tampura` runs the bridge episode on `find_dice` in the GUI (seed 0); `run boxels` runs the pipeline's own `random-pairs` holding scene with the same console and planner; `run wumpus` runs the 3-D Wumpus world with the explore controller (`-Size`, default 5). Options include `-Seed` (one seed or a list, run in sequence), `-Headless`, `-Gen` (a scene from TAMPURA's generator), `-Draw` (`boxels`, `cameras` or both, for `run tampura`; `cameras` opens the window of `tools/camera_view.ps1`), `-Scene`, `-Goal`, `-Occluders`, `-Off` (M8 to M10 and the aperture rule off; for `run tampura` only with `-Look off -Eye fixed`), `-Look` (`off`, `boxel`, `centred` or `on`: the look action; `run tampura` looks from a boxel with the arm camera unless told `-Look off -Eye fixed`), `-Eye` (`fixed` or `arm`: every image from the arm camera; `run boxels` needs a `-Look` for `arm`, `run tampura` uses it by default), `-Squeeze`, `-Screenshots`, `-Music`, `-Sfx`, `-Voice`, `-NoPage`, `-LoosePage` (the page of `run boxels`), `-Args` and `-DryRun`. `run ps` lists the pipeline processes and the jobs holding the pipeline lock, and `run kill` ends the ones `run` started. Every run takes that lock (a `flock` in WSL) and waits while another episode holds it, because two runs race on PDDLStream's `temp/` directory; it refuses to start while a run that `run` started is still going. It runs the pipeline as a child process and ends it when the GUI window is closed; Ctrl-C ends it at once through the console's SIGINT handling. Two pointer scripts in `~/.local/bin` (`run`, `boxels`) call it from any directory |
| `run.sh` | The same launcher in bash for Linux without Windows, with `SB_PYTHON`, `SB_TAMPURA` and `SB_LOCK` for its paths; it does not open the page or the camera window |
| `tools/page_dock.ps1`, `tools/page_dock.cs` | Started by `run boxels`: puts the simulator's window into its part of the screen and holds the browser page against it |
| `tools/run_procs.sh` | `list`, `busy`, `ps`, `kill` and `kill-mine` for pipeline processes (the pipeline, the bridge driver, arm T's runner, the Wumpus runner and the draw-equivalence harness), behind `run ps`, the launcher's refusal and `run kill`. A process whose GUI window was closed spins in PyBullet's client at full CPU; `list` flags it as `window closed` |
| `tools/watch.ps1`, `tools/watch_carry.ps1` | Watch a `find_dice` seed (or the pipeline's own scene with `-Ours`) in the GUI (`-Off`, the model tweaks off, only with `-Ours`; `-ReturnHome` turns the over-region fold off, which on `find_dice` changes nothing under the look; `-Before` also drops the search settings, for A/B watching), and watch a pinched body carried home with the hold detector's verdict beside its true position |
| `tools/camera_view.ps1` | The window of `run tampura -Draw cameras`: it reads the folder that `tampura_bridge/camera_overlay.py` writes and shows what each of our cameras saw at its latest render (rgb, depth, segmentation), live. It only reads, runs at low priority and closes 20 s after the run has ended |
| `tools/console_speaker.ps1` | The Windows side of the console's sound: loops the music, plays the effects and speaks on request |
| `tools/sprite_tool.py`, `tools/sprites/` | The sprite sources (21 text files, one per sprite) and the tool that validates a sprite and assembles `console/console_art.py` |
| `tools/boxels.ico`, `tools/boxels_icon.png` | The launcher's desktop icon |
| `tools/readable/` | Checks that a change to the code keeps what a run does: a checker that a function put in another file or cut into parts keeps its tokens (`move_check.py`), stored reference outputs of functions on fixed inputs (`pin_outputs.py`), a recorder and replayer of whole headless episodes with the tapes they replay (`record_episode.py`, `scripted_tapes.py`), a replay of a recorded run through the console (`console_replay.py`) and the runner of paired evaluation sets (`paired_sets.py`); the recorder's bridge episodes name the sense-and-observe mode on their command, the paired sets name the paper's setup; see its `README.md` |
| `tools/eye.py` | Queries a run's `eye.jsonl` by snapshot index, plan, simulation step, time or tag, and re-renders the snapshot with its ASCII camera view and the planner's init facts |
| `tools/prune_runs.ps1`, `tools/prune_runs.py`, `tools/prune_screenshots.ps1` | Retention. Run directories are compacted after a day and deleted after two weeks, and simulation screenshots are deleted after a week; both run daily as scheduled tasks. A run directory that holds a git-tracked file is never touched. `prune_runs.py` keeps the newest runs per week |
| `tools/_run_in_wsl.sh` | Runs a Python script inside the WSL virtual environment from PowerShell |

### PDDL Files

| File | Purpose | Documented In |
|------|---------|---------------|
| `pddl/domain_pddlstream.pddl` | TAMP domain: `sense`, `move`, `pick`, `place`, `place_hiding`, `stack` actions; derived visibility predicates; action costs (`place_hiding` 2, `stack` 3, the others 1) | [PDDL Domain Reference](PDDL_Domain_Reference) |
| `pddl/domain_pddlstream_m8.pddl` | Generated by `tools/gen_bridge_domain.py` from the file above plus M8's delta: `sense` takes a view configuration, `pick`, `place`, `place_hiding` and `stack` require `obj_pose_known`, plus an `observe` action. Do not edit | [PDDL Domain Reference](PDDL_Domain_Reference) |
| `pddl/domain_pddlstream_look.pddl`, `pddl/domain_pddlstream_look_centred.pddl` | Generated by `tools/gen_bridge_domain.py --look` and `--look-centred` (`planning/look_domain.py`) from the M8 domain: the `look` action replaces `sense` and `observe` (the boxel look adds the derived predicates `look_clear` and `look_blocked`; the centred look takes `look(?o ?h ?q)`). Do not edit | [PDDL Domain Reference](PDDL_Domain_Reference) |
| `pddl/stream.pddl` | Stream declarations: `sample-grasp`, `plan-motion`, `compute-kin`, `compute-stack-kin`. Every run reads this file | [PDDL Domain Reference](PDDL_Domain_Reference) |
| `problem_debug.pddl` | Not in the repository: generated at run time. Debug export of the static init state, written to the run directory (the temp directory without a run logger) and copied there as `problem_initial.pddl`. The default path of `export_problem_pddl`, `pddl/problem_debug.pddl`, is git-ignored | [Planning System](Planning_System) |

### Data and Documentation Files

| File | Purpose |
|------|---------|
| `boxel_data.json` | Generated boxel registry, written to the working directory at each run (git-ignored). A copy goes into the run directory |
| `evaluation/eval_corpus.json` | Pre-vetted random-seed corpus for evaluation (192 seeds) |
| `evaluation/eval_corpus_2026-05-15.json` | The corpus of 2026-05-15 (202 seeds) |
| `requirements.txt` | Python dependencies (numpy, pybullet). PDDLStream is a separate checkout, `../pddlstream_lib` |
| `docs/PAPER_AUDIT.txt` | The live audit: open workstreams, the project primer, policy, and the bridge plan with its numbered decision and fix records |
| `evaluation/EVAL_SUMMARY.md` | Narrative and plot catalogue of the `sweep_anytime` evaluation |
| `README.md` | Quick start and command-line flags |
| `.gitattributes` | Keeps `*.sh` and `*.sbatch` at LF in every checkout, because they run under WSL bash and on the cluster |
| `report/` | The LaTeX sources of the internal report "Semantic Boxels Since the Thesis": `long.tex` (the full report, with `chapters/` and `resources/`), `short.tex` (the short version, with its figures from `figures/short_figures.py` and `figures/short/`), the built `long.pdf` and `short.pdf`, and `versions/` with the PDFs of earlier issues. It is built with lualatex through `report/.latexmkrc` and takes its fonts, its base bibliography and some graphics from a `thesis/` folder beside it, which the repository no longer contains, so a fresh checkout cannot rebuild the PDFs |

### Run Directory

Every run writes a directory `logs/run_<timestamp>/` (git-ignored). Bridge runs write their run directory under `ours/` in TAMPURA's save directory, next to `bridge_episode.json`. A Wumpus episode writes `episode.json` into its `--save-dir`.

| File | Written by | Content |
|------|-----------|---------|
| `run_<timestamp>.log` | `console/run_logger.py` | The full log: the stdout tee and logging at DEBUG level |
| `console_debug.log` | `console/console_ui.py` | At the `smart` level, the raw stdout and stderr of the whole process |
| `ledger.jsonl` | `console/run_logger.py` | The run ledger, an append-only event stream: every `plan()` result, every dispatched step and how it ended, sense and observe results, the commanded place target, and one provenance row per belief change of a shadow fragment. `tools/bridge_gates.py` reads the file; the console is handed each row as it is written |
| `timing_summary.json` | `report_run_outcome` | Outcome, exit reason, plan counts and times, boxel and init-fact counts, integrity events |
| `boxel_data.json`, `problem_debug.pddl`, `problem_initial.pddl` | `world/boxel_data.py`, `planning/pddlstream_planner.py`; `RunLogger.save_artefact` copies | The initial registry and the static init state of the first problem |
| `telemetry.log`, `telemetry.jsonl` | `console/telemetry.py` | The frame-level world telemetry |
| `world_counts.json` | `console/telemetry.py` | The run's drop and collision events, rewritten at every counted event so that a run ended at its wall-clock cap keeps its counts. Written by the recorder and by the counts mode; in counts mode it is the only telemetry file |
| `eye.log`, `eye.jsonl` | `world/world_eye.py` | The world-eye snapshots (with `eye_<k>_camera.png` and `eye_<k>_gui.png` only under `--save-screenshots on`) |

### Records outside the repository

The `archive/` directory (closed audits, the evidence of the bridge plan and of its numbered records, the first bridge) is kept locally and is git-ignored; it is not part of the repository. Where this wiki names a path under `archive/`, the file is one of those local records; a `run tampura` also writes its run folders under `archive/` on the machine it runs on. The commits up to 22 November 2026 still carry them.

---

## File Structure

The wiki pages (**this documentation**) live in a **separate** wiki Git repository, cloned adjacent to the code repo as `../pybullet.wiki/`, not inside the code repository. PDDLStream is a sibling checkout, `../pddlstream_lib/`. The pipeline runs in WSL; the PowerShell scripts start it from Windows.

```
semantic-boxels/                    # The code repository
├── test_full_pipeline.py           # Main entry point: main() and its stage functions
├── pipeline_args.py                # The command line and its post-parse rules
├── episode_state.py                # EpisodeState, EpisodeOptions
├── run.ps1                         # One-word launcher on Windows: run tampura / boxels / wumpus (starts the run in WSL)
├── run.sh                          # The same launcher in bash, for Linux without Windows
├── requirements.txt
├── README.md
├── world/                          # The scene, the boxels and the world records
│   ├── boxel_types.py              # ObjectInfo, OctreeNode, CameraObservation
│   ├── boxel_data.py               # BoxelData, BoxelRegistry, BoxelType
│   ├── boxel_env.py                # PyBullet environment, camera, dual clients
│   ├── world_scenes.py             # SceneConfig, ObjectSpec, ObjectShape, the preset scenes
│   ├── world_placement.py          # WorldPlacement: object placement on the table (mixin of BoxelTestEnv)
│   ├── world_setup.py              # World stages: partition extent, world, first observation, registry
│   ├── shadow_calculator.py        # Shadow region computation (raycasting)
│   ├── free_space.py               # Octree free-space discretization
│   ├── cell_merger.py              # Greedy cell merging
│   ├── uniform_grid.py             # Uniform-grid baseline
│   ├── reboxelize.py               # Between-replan free-space refresh
│   ├── interior_regions.py         # --interior-regions: the hiding region under a cover
│   ├── world_counts.py             # Drop and collision fields of every episode record
│   └── world_eye.py                # World/belief/camera snapshots (observer)
├── sensing/                        # Perception, the cameras and the belief
│   ├── perception.py               # Render-based detection, sense ray grid (pure numpy)
│   ├── belief.py                   # BeliefState
│   ├── pose_belief.py              # Pose belief of M8/M9, the model-tweak switches
│   ├── observe_views.py            # M8 observation configurations, wrist-camera render
│   ├── look_views.py               # Look configurations and the facts of a boxel look
│   ├── look_action.py              # The Python of the look action and its contract with the PDDL
│   └── arm_eye.py                  # --eye arm: the arm camera as the overview camera
├── planning/                       # The planner, the streams and the generated domains
│   ├── pddlstream_planner.py       # PDDLStream planner integration
│   ├── streams.py                  # PDDLStream streams; RobotConfig, Trajectory, Grasp
│   ├── planner_setup.py            # Planner stages: belief and planner, initial problem export, observe views
│   ├── episode_goals.py            # goal_satisfied, build_stack_goal
│   ├── m8_domain.py                # M8's domain delta and its generator
│   └── look_domain.py              # The look-mode domains (boxel look, object-centred look) and their generator
├── acting/                         # Execution on the robot
│   ├── execution.py                # Action primitives, sensing, world-integrity monitor
│   ├── execution_hand.py           # The robot's hand: contacts and joint readback
│   ├── execution_render.py         # What one render says about one body
│   ├── robot_utils.py              # Panda model, IK, collision, gripper, RenderingLock
│   └── slip_fixes.py               # Switch registry of the die-slip fixes (--slip-fixes)
├── console/                        # Everything that shows or records a run
│   ├── console_ui.py               # Curated terminal UI (smart log level)
│   ├── console_phrases.py          # The console's words
│   ├── console_screen.py           # ConsoleScreen: drawing to the terminal
│   ├── console_narration.py        # ConsoleNarration: what the robot says
│   ├── console_art.py              # Console sprites (generated, 21)
│   ├── console_audio.py            # Console sound (opt-in)
│   ├── gui_page.py                 # --gui-page on: the browser page beside our own window
│   ├── page_boxels.py              # What that page is handed for its view of the boxels
│   ├── visualization.py            # PyBullet debug drawing
│   ├── run_logger.py               # Run directory, run ledger, run reporting
│   └── telemetry.py                # Frame-level world telemetry (observer), counts mode
├── evaluation/                     # Offline evaluation tools and their data
│   ├── eval_runner.py              # Evaluation matrix sweep runner
│   ├── eval_plotter.py             # Evaluation figure / summary-table generator
│   ├── collect_eval_corpus.py      # Pre-vetted seed corpus collector
│   ├── eval_corpus.json            # Pre-vetted seed corpus (192 seeds)
│   ├── eval_corpus_2026-05-15.json # The corpus of 2026-05-15 (202 seeds)
│   └── EVAL_SUMMARY.md             # Narrative of the sweep_anytime evaluation
├── docs/                           # PAPER_AUDIT.txt (live audit), a proposal note and the proposal template
├── pddl/
│   ├── domain_pddlstream.pddl      # TAMP domain
│   ├── domain_pddlstream_m8.pddl   # Generated: the domain plus M8's delta
│   ├── domain_pddlstream_look.pddl          # Generated: the boxel look domain
│   ├── domain_pddlstream_look_centred.pddl  # Generated: the object-centred look domain
│   └── stream.pddl                 # Stream declarations (4 streams)
├── tampura_bridge/                 # The pipeline inside TAMPURA's find_dice
│   ├── run_bridge_on_finddice.py   # Arm O driver
│   ├── policy.py                   # boxel_episode schema and policy
│   ├── env_adapter.py              # BoxelTestEnv over TAMPURA's executing world
│   ├── task_spec.py                # Declared task knowledge
│   ├── scoring.py                  # Terminal observation from readback
│   ├── gate_hooks.py               # Runtime gate hooks
│   ├── g13_runtime.py              # Per-run checks of TAMPURA's code
│   ├── gen_scenes/find_dice/       # Scenes from TAMPURA's generator (240 files, seeds 100 to 339) and manifest.json
│   ├── timed_policy.py             # Arm T's timed policy
│   ├── final_world.py              # Arm T's final world read for the standard success test
│   ├── camera_overlay.py           # -Draw cameras: pictures of what each camera saw
│   ├── gui_panes.py                # Our camera panes in TAMPURA's window in live runs
│   └── tests/                      # pytest cases for the gates and the adopted episode
├── wumpus/                         # The 3-D Wumpus world (see Wumpus World)
│   ├── __init__.py
│   ├── world.py                    # Hidden state and percept rule
│   ├── env.py                      # PyBullet env: mobile Panda, head camera
│   ├── incidents.py                # Drops and collisions of an episode
│   ├── knowledge.py                # What a controller knows per cell, and its painting
│   ├── explore.py                  # Explore test controller
│   ├── lw1_driver.py               # LW1 drives the robot
│   ├── lw1_exec.py                 # LW1 actions executed by the robot
│   ├── lw1_problem.py              # LW1 problem written from the registry
│   ├── trace.py                    # Episode traces in LW1 terms
│   ├── replay.py                   # Replay of an LW1 execution on the robot
│   ├── narrate.py                  # What a controller tells the ledger and console
│   ├── console_words.py            # Console words, drawings and sounds of this world
│   ├── narrate_demo.py             # Console demo without PyBullet
│   ├── paint_render.py             # Off-screen pictures of the knowledge painter
│   └── run_wumpus.py               # One episode (--controller explore | lw1)
├── tests/                          # pytest cases: pose belief and writers, M8 observe, M9 grasp, the slip fixes, the launchers, the draw tools,
│                                   #   the kin stream's contact pose, sense over a region, eye images, world counts, the Wumpus world,
│                                   #   the camera overlay, the look action and its views, the arm camera, interior regions,
│                                   #   the evaluation tools, ...
├── tools/
│   ├── bridge_gates.py             # The bridge's gates (static, domain, ledger, tree, T driver)
│   ├── bridge_gates_allowlist.txt  # Reviewed allowlist for the static gates
│   ├── _bridge_campaign.py         # Campaign harness (both arms, seeds 0 to 19)
│   ├── _bridge_report.py           # Campaign report
│   ├── run_tampura_timed.py        # Arm T driver
│   ├── tampura_sweep_cluster.py    # Headless multi-seed sweep of TAMPURA
│   ├── gen_bridge_domain.py        # Writes pddl/domain_pddlstream_m8.pddl (--look, --look-centred: the look domains)
│   ├── eye_render_audit.py         # Checks that every render of an --eye arm episode is the wrist camera
│   ├── cluster/                    # Slurm scripts, snapshot upload, cluster data cap, rusage_run.py, cu_t.py, p6_run.py
│   ├── slip_eval.py, slip_check.sh # Die-slip fixes: evaluation and per-checkout checks
│   ├── fd_defaults_table.py        # Table of the find_dice check of the candidate defaults
│   ├── cu_eval.py                  # TAMPURA on its class_uncertain task (arm T)
│   ├── memwatch.py                 # Memory readings and limits for the harnesses
│   ├── p6_slots.py, p6_report.py, p6_smoke_check.py, p6_merge_scenes.py   # Tabletop benchmark: slots, report, smoke, scene merge
│   ├── p6_view.py, p6_view.ps1     # Prints the GUI commands for watching a comparison
│   ├── camera_view.ps1             # Window of run tampura -Draw cameras
│   ├── page_dock.ps1, page_dock.cs # Holds the browser page against the simulator's window (run boxels)
│   ├── gen_find_dice_scenes.py     # Scenes from TAMPURA's generator
│   ├── gen_scene_eval.py           # Both arms on those scenes
│   ├── draw_equiv_run.py, draw_equiv_compare.py   # Check that -Draw changes nothing
│   ├── episode_metrics.py          # Time and action metrics of runs
│   ├── eye.py                      # Query a run's eye.jsonl snapshots
│   ├── calibrate_debug_camera.py   # Recomputes the GUI debug-camera constants
│   ├── watch.ps1, watch_carry.ps1  # Watch a run, or a carry, in the GUI
│   ├── run_procs.sh                # List / end pipeline processes (run ps, run kill)
│   ├── console_speaker.ps1         # Windows side of the console's sound
│   ├── sprite_tool.py, sprites/    # Console sprite sources (21) and assembler
│   ├── boxels.ico, boxels_icon.png # Desktop icon of the launcher
│   ├── _run_in_wsl.sh              # Runs a Python command in the WSL virtual environment
│   ├── readable/                   # Move checker, episode recorders, pinned outputs
│   ├── prune_runs.ps1, prune_runs.py, prune_screenshots.ps1   # Run-data retention
│   └── ...                         # Probes, smoke tests, figure renderers
├── report/                         # Internal report sources (long.tex, short.tex, chapters/, figures/, versions/)
├── logs/                           # Auto-generated per-run directories (git-ignored)
│   └── run_<timestamp>/
└── eval_results/                   # Evaluation sweep outputs
    └── sweep_<timestamp>_<matrix>/
```

---

## Design Patterns

### 1. Pipeline Architecture

The system follows a strict pipeline: perception produces boxels, boxels are registered and classified, the registry feeds the planner, and the planner produces actions for execution. Each stage has a well-defined input/output contract, allowing modules to be developed and tested independently.

### 2. Streams as Geometry Bridges

PDDLStream's stream abstraction bridges symbolic planning and geometric reasoning. Four streams (`sample-grasp`, `plan-motion`, `compute-kin`, `compute-stack-kin`) lazily generate geometric solutions (grasp poses, IK configurations, collision-free trajectories) on demand during symbolic search. **Placement fitness** `(boxel_fits ?o ?b)` is **not** a stream: valid pairs are precomputed once per problem in `_build_init()` (see [PDDL Domain Reference](PDDL_Domain_Reference)). The M8 observation configurations, the over-region sense facts and the look facts are static init facts in the same way, so FastDownward sees them at once and no stream binding has to stand by.

### 3. Optimistic Planning with Reactive Replanning

The planner assumes sensing will find the target (optimistic). When execution reveals otherwise, the belief state is updated, newly seen bodies are registered, the free-space partition is re-boxelized if the registry is dirty, and the planner is called again. Regions observed empty, and regions parked after repeated failed senses, enter the next problem as already known, so the planner does not sense them again. The loop ends when the goal holds, when no region is left to search, when a bounded give-up rule fires (repeated blocked senses, failed picks, objects lost in transit, failed stacks), when the planner returns no plan, or when the caller's wall-clock budget runs out. See [Design Decisions](Design_Decisions) for the full justification.

### 4. Derived Predicates for Automatic Visibility

Rather than manually tracking which shadows are visible after each object relocation, the PDDL domain uses derived predicates (`blocks_view`, `view_blocked`, `view_clear`) that are automatically recomputed from `obj_at_boxel` positions. Moving an occluder automatically clears the view, so no explicit visibility bookkeeping is needed.

### 5. Dual PyBullet Clients

`BoxelTestEnv` maintains two PyBullet connections: the GUI/`DIRECT` client for execution and rendering, and a separate `DIRECT` `plan_client_id` mirror for planning-time collision checks. This keeps the GUI window interactive during long `planner.plan()` calls. Before every plan, `sync_to_plan_client(registry=...)` poses the plan client from the belief: the robot from its joint states, the plane, table and tray from their fixed poses, every other body at the centre of its registry boxel, and a body without a boxel (a hidden target) parked below the table.

### 6. Planning on the Belief, Not on the Simulator

Hidden objects never enter the planner's world. Detection comes from the rendered observation, `generate_boxels` builds boxels only for detected objects, a sense is classified against one render of the fixed camera, the world-integrity check decides from perception only, and the plan client is posed from the registry. The simulator's true poses are read only outside the perception and planning path: by the harness (scene set-up, the hidden/visible split that picks the target, goal verification), by the write-only observers, and by the execution servo while an action runs.

### 7. Write-Only Observers

The run ledger, the world telemetry, the world eye and the curated console record state and write files or terminal lines. None of them returns a value to the pipeline, and none feeds the registry, the belief or the planner.

### 8. Declared Domain Deltas

The domain the planner reads is either the live file `pddl/domain_pddlstream.pddl`, byte for byte (M8 off), or a generated file that is the live text plus a declared delta (`planning/m8_domain.py`, written by `tools/gen_bridge_domain.py`); with `--look` it is the look domain, the same text with the look delta applied on top of M8's (`planning/look_domain.py`, `tools/gen_bridge_domain.py --look` or `--look-centred`). `m8_domain.domain_file` and `look_domain.domain_file` refuse a missing or stale generated file, and the run ledger records the hashes of the domain and stream files that were loaded.

### 9. One Pipeline in Two Worlds

`BoxelTestEnv(adopt_client=...)` wraps an existing physics world without resetting it; a subclass registers the bodies and the plan twin is built beside it. The bridge uses this to run `main()` inside TAMPURA's executing world, with TAMPURA's rollout, belief update and reward untouched and runtime gate hooks that raise when a wrapped call writes task-body or robot state outside the executor, or reads a body the belief does not hold.

---

**See Also:**
- [Core Data Structures](Core_Data_Structures): The types that flow through this architecture.
- [Execution Pipeline](Execution_Pipeline): A concrete walkthrough of the full pipeline.
- [Evaluation Framework](Evaluation_Framework): The offline tooling layered on top of the pipeline.
- [Design Decisions](Design_Decisions): Why the architecture is shaped this way.

---

[Back to Home](Home)
