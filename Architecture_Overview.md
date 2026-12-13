[Back to Home](Home)

# Architecture Overview

## Overview

This page gives a bird's-eye view of the Semantic Boxels system as of 2026-12-13 (branch `main`, commit `58bd2d7`). It shows the module dependency hierarchy, the end-to-end data flow from camera observation through planning to execution, and a summary of every active module and the main tools in the repository: the pipeline itself (with its look action and arm camera, which are on by default, and the method's own segmentation of the camera image), the free-space discretizations it can run (the octree with cell merging, the full grid of cells, and the grid of cells merged into boxels), the run observers and the curated console, the evaluation tools, the TAMPURA bridge that runs the pipeline inside TAMPURA's `find_dice` environment, the glue that runs TAMPURA's planner on our own table, the 3-D Wumpus world (a grid of cells and a continuous board) and the Doors world. For detailed documentation of individual modules, follow the links to the respective pages.

---

## Module Dependency Diagram

The following diagrams show the import relationships between the active Python modules, grouped by layer. Arrows point from the importing module to the imported module. Dotted arrows are imports made inside a function (or in the block that runs only when a file is started as a script), or relations that are not imports (a subprocess, a file read). Imports that exist only for type hints are left out.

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
        mustmove_scenes["world/mustmove_scenes.py"]
        hide_from["world/hide_from.py"]
        perception["sensing/perception.py"]
        shadow_calculator["world/shadow_calculator.py"]
        free_space["world/free_space.py"]
        cell_merger["world/cell_merger.py"]
        uniform_grid["world/uniform_grid.py"]
        voxbox["world/voxbox.py"]
        reboxelize["world/reboxelize.py"]
        visualization["console/visualization.py"]
        arm_eye["sensing/arm_eye.py"]
        interior_regions["world/interior_regions.py"]
        own_eye["world/own_eye.py"]
        own_segmentation["sensing/own_segmentation.py"]
        start_tilt["sensing/start_tilt.py"]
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
        cells_domain["planning/cells_domain.py"]
        pick_domain["planning/pick_domain.py"]
        pick_blockers["planning/pick_blockers.py"]
        ff_seam["planning/ff_seam.py"]
        lw1_domain["planning/lw1_domain.py"]
        lw1_init["planning/lw1_init.py"]
        lw1_look_spec["sensing/lw1_look_spec.py"]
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
        lw1_steps["acting/lw1_steps.py"]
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
        shadow_report["console/shadow_report.py"]
        truth_tripwire["console/truth_tripwire.py"]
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
    boxel_env -.-> streams
    boxel_env --> hide_from
    boxel_env --> own_eye
    world_scenes -.-> mustmove_scenes
    world_placement --> hide_from
    mustmove_scenes --> world_scenes
    hide_from --> robot_utils
    hide_from -.-> arm_eye
    hide_from --> world_scenes
    shadow_calculator --> cell_merger
    shadow_calculator --> free_space
    uniform_grid --> perception
    voxbox --> boxel_data
    voxbox --> uniform_grid
    reboxelize --> uniform_grid
    visualization --> uniform_grid
    arm_eye --> cell_merger
    arm_eye --> free_space
    arm_eye --> shadow_calculator
    own_eye -.-> robot_utils
    own_eye --> own_segmentation
    own_segmentation --> perception
    start_tilt --> robot_utils
    start_tilt -.-> arm_eye
    pddlstream_planner -.-> ff_seam
    pddlstream_planner -.-> pick_blockers
    pddlstream_planner --> uniform_grid
    pddlstream_planner --> voxbox
    streams --> uniform_grid
    pose_belief -.-> perception
    observe_views -.-> own_eye
    look_domain --> cells_domain
    look_domain --> pick_domain
    look_views --> arm_eye
    look_views --> uniform_grid
    look_views --> voxbox
    pick_blockers --> robot_utils
    pick_blockers --> look_views
    pick_blockers --> pose_belief
    pick_blockers --> boxel_data
    lw1_domain --> look_domain
    lw1_init --> run_logger
    lw1_init --> streams
    lw1_init --> boxel_data
    lw1_look_spec --> look_action
    lw1_steps --> run_logger
    lw1_steps --> lw1_domain
    test_full_pipeline --> lw1_steps
    test_full_pipeline --> truth_tripwire
    test_full_pipeline --> lw1_domain
    test_full_pipeline --> lw1_init
    test_full_pipeline -.-> pick_blockers
    test_full_pipeline -.-> own_segmentation
    test_full_pipeline -.-> start_tilt
    test_full_pipeline -.-> own_eye
    test_full_pipeline --> voxbox
    world_setup -.-> own_eye
    world_setup --> uniform_grid
    planner_setup --> arm_eye
    execution --> own_eye
    execution --> uniform_grid
    execution_render --> own_eye
    look_action --> arm_eye
    look_action --> own_eye
    look_action --> uniform_grid
    look_action --> voxbox
    run_logger -.-> truth_tripwire
    run_logger -.-> own_segmentation
    run_logger -.-> voxbox
    pipeline_args -.-> world_scenes
    world_eye --> own_eye
    page_boxels -.-> run_logger
    page_boxels -.-> shadow_report
    truth_tripwire -.-> boxel_types
    eval_runner -. subprocess .-> test_full_pipeline
    eval_plotter -. reads CSV .-> eval_runner
```

`world/boxel_data.py` is the central hub: the geometry producers, the streams, the planner, the executor and the world eye all import it, and `BoxelData` is the only boxel representation. The producers (`FreeSpaceGenerator`, `CellMerger`, `ShadowCalculator`, `UniformGridGenerator`) emit it directly. `world/boxel_data.py` imports `ledger_belief` from `console/run_logger.py`, so a registry change that removes a shadow writes a belief row to the run ledger. `sensing/perception.py`, `console/telemetry.py`, `world/world_counts.py` and `planning/m8_domain.py` import no repository module. `test_full_pipeline.py` also imports `boxel_data`, `cell_merger`, `perception`, `robot_utils`, `streams`, `visualization` and `uniform_grid` directly; those edges are left out of the diagram. Dotted edges from `test_full_pipeline.py` are imports made inside a function or, for `gui_page`, `start_tilt` and `world_placement`, in the block that runs only when the file is started as a script.

`test_full_pipeline.py` holds `main()` and the stage functions it calls in turn; the state they share is the `EpisodeState` of `episode_state.py`, and the set-up stages of the world and the planner are in `world/world_setup.py` and `planning/planner_setup.py`. `episode_state.py` and `planning/episode_goals.py` import no repository module; `world/world_scenes.py` and `pipeline_args.py` import one each, inside a function (`world/mustmove_scenes.py` for the challenging scene family, `world/world_scenes.py` for the block-count range). `acting/execution.py` imports `acting/execution_hand.py` and `acting/execution_render.py`, which hold its helpers for the robot's hand and for judging one render. `console/console_ui.py` builds `Console` from `ConsoleScreen` (`console/console_screen.py`) and `ConsoleNarration` (`console/console_narration.py`), which share the words of `console/console_phrases.py`.

Three free-space discretizations are in the code. `world/free_space.py` and `world/cell_merger.py` are the octree and the merge of the default `--baseline semantic`. `world/uniform_grid.py` is the grid of cells of `--baseline uniform`; with `--grid-scope cells` it is the full grid, whose cells are the only regions the planner knows. `world/voxbox.py` merges the full grid's cells into boxels right before every plan call (`--grid-merge on`; this is the boxel arm "voxbox"). `planning/pddlstream_planner.py`, `planning/streams.py`, `acting/execution.py`, `sensing/look_views.py`, `sensing/look_action.py`, `world/reboxelize.py`, `console/visualization.py` and the world set-up import `uniform_grid` for the grid's settings and cell records, and `sensing/look_action.py`, `sensing/look_views.py` and the planner import `voxbox` (`console/run_logger.py` inside a function, for the merge times). `sensing/arm_eye.py` imports `world/free_space.py`, `world/cell_merger.py` and `world/shadow_calculator.py` for the part of the table the first image does not show.

The look action and the arm camera, which are on by default, add these modules on top of the graph (see [Look and Arm Camera](Look_and_Arm_Camera) for what they do). `planning/look_domain.py` imports `planning/m8_domain.py`, `planning/cells_domain.py` and `planning/pick_domain.py` (the three generators of the domain files, none imports another) and is read by `test_full_pipeline.py`, by the planner (inside a function), by `planning/lw1_domain.py` and by the bridge policy. `sensing/look_views.py` and `sensing/look_action.py` build on `sensing/observe_views.py`; `sensing/look_action.py` imports `acting/execution.py` and calls its sense and registration helpers. `sensing/arm_eye.py` and `world/interior_regions.py` sit beside the geometry modules: `acting/execution.py`, `test_full_pipeline.py` and the set-up stages import them; the two modules themselves import no look module. `planning/pick_blockers.py` (the blocked-pick facts of `--pick-blockers on`) imports `sensing/look_views.py` and is called by the planner inside a function. `sensing/start_tilt.py` computes the arm camera's start configuration for `--eye-start-tilt`, and `world/hide_from.py` the eye point the scenes hide their targets from (`--hide-from`).

The method's own segmentation of the camera image is three modules. `sensing/own_segmentation.py` cuts a depth image into clusters and names them from the known object models; it imports only `sensing/perception.py`. `world/own_eye.py` wraps it as the label image that the two renders of the executing world (`BoxelTestEnv.detect_objects` in `world/boxel_env.py` and `wrist_observation` in `sensing/observe_views.py`) return in place of the simulator's id mask. `acting/execution.py`, `acting/execution_render.py` and `sensing/look_action.py` read its `UNIDENTIFIED` label (something the method sees and cannot name), `world/world_eye.py` renders its snapshots without an id mask the same way, and `test_full_pipeline.py` asks it which object models it cannot tell apart. An environment opts out with `OWN_SEGMENTATION = False` (the bridge's `tampura_bridge/env_adapter.py` does) and then reads the simulator's instance mask. `console/truth_tripwire.py` counts or forbids reads of the simulator's true state (`--truth-tripwire`); `console/run_logger.py` imports it and `sensing/own_segmentation.py` inside functions to write their counts into the run record.

The arm "Boxels + LW1's planning model" (`--lw1`) adds `planning/lw1_domain.py` (the generator of its two domain texts), `planning/lw1_init.py` (its init translation and closure: `test_full_pipeline.py` hands the planner an `Lw1Knowledge`, whose `translate` runs at the end of `_build_init`), `sensing/lw1_look_spec.py` (what the Python does for each atom of its looks) and `acting/lw1_steps.py` (its plan steps that are not motions). `planning/ff_seam.py` is the seam that lets FF v2.3 serve as the classical planner inside PDDLStream (`--task-search`); it imports no repository module and the planner loads it inside a function.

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
        bridge_page["bridge_page.py"]
        final_world["final_world.py"]
    end
    subgraph pipe["Pipeline modules"]
        test_full_pipeline["test_full_pipeline.py"]
        boxel_env["world/boxel_env.py"]
        boxel_types["world/boxel_types.py"]
        uniform_grid["world/uniform_grid.py"]
        run_logger["console/run_logger.py"]
        console_ui["console/console_ui.py"]
        m8_domain["planning/m8_domain.py"]
        robot_utils["acting/robot_utils.py"]
        telemetry["console/telemetry.py"]
        world_counts["world/world_counts.py"]
        world_eye["world/world_eye.py"]
        slip_fixes["acting/slip_fixes.py"]
        look_domain["planning/look_domain.py"]
        lw1_domain["planning/lw1_domain.py"]
        arm_eye["sensing/arm_eye.py"]
        pipeline_args["pipeline_args.py"]
        gui_page["console/gui_page.py"]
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
    run_bridge --> pipeline_args
    run_bridge --> bridge_page
    run_bridge -.-> world_eye
    run_bridge -. loads by path .-> bridge_gates
    bridge_page -.-> console_ui
    bridge_page -.-> gui_page
    policy --> test_full_pipeline
    policy --> m8_domain
    policy --> look_domain
    policy --> lw1_domain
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
    env_adapter --> uniform_grid
    env_adapter --> bridge_page
    env_adapter --> gate_hooks
    env_adapter --> task_spec
    scoring --> robot_utils
    scoring --> gate_hooks
    gate_hooks --> run_logger
    g13_runtime -.-> env_adapter
    g13_runtime -.-> boxel_env
    timed_policy --> g13_runtime
    timed_policy --> final_world
    run_tampura_timed -.-> timed_policy
    eye_render_audit --> arm_eye
    eye_render_audit --> robot_utils
    eye_render_audit --> gate_hooks
    eye_render_audit -.-> test_full_pipeline
    eye_render_audit -.-> boxel_env
    eye_render_audit -.-> run_logger
    eye_render_audit -.-> telemetry
    eye_render_audit -.-> world_eye
    bridge_campaign -. spawns .-> run_bridge
    bridge_campaign -. spawns .-> run_tampura_timed
    bridge_campaign --> world_counts
    bridge_report -. reads campaign files .-> bridge_campaign
```

The bridge sits on top of the pipeline. `policy.py` runs `test_full_pipeline.main()` inside TAMPURA's rollout, `env_adapter.py` subclasses `BoxelTestEnv`, and `run_bridge_on_finddice.py` is the driver of arm O (the boxel pipeline run through the bridge). `timed_policy.py` belongs to arm T (TAMPURA as shipped, timed) and calls `final_world.py` once after TAMPURA's rollout. `camera_overlay.py` is the observer behind `-Draw cameras`, and `bridge_page.py` starts the page beside TAMPURA's window (`--gui-page on`, which `run tampura` passes in a window run) and hands it to `env_adapter.py`. The driver's defaults are the paper's setup: the look from a boxel (`--look boxel`, `centred` is the other look), interior regions on, and the arm camera, which is the bridge's only camera (`--eye` takes `arm` alone). The policy loads the look domain through `planning/look_domain.py` (or the LW1 forms through `planning/lw1_domain.py` with `--lw1`) and declares no fixed camera to the gate hooks, so the camera gate lets through only the wrist camera at its forward-kinematics pose. `tools/eye_render_audit.py` runs one tabletop episode with `--look boxel --eye arm` and checks every render against the same rule. The bridge's environment opts out of the own segmentation (`OWN_SEGMENTATION = False` in `env_adapter.py`), so its images are labelled by the simulator's instance mask. `gate_hooks.py` also reaches `robot_utils`, `streams`, `pddlstream_planner`, `telemetry`, `world_eye`, `boxel_env` and `boxel_data` through imports inside functions, to wrap them at runtime.

`tampura_on_sb/` is the other direction: TAMPURA's planner and its `find_dice` task model run on the scene `run boxels` builds, and TAMPURA's tree is never edited. It sits outside the pipeline's import graph: only `sb_scene.py` reads the pipeline, and it imports `world/boxel_env.py`, `world/world_scenes.py`, `world/hide_from.py` and `sensing/arm_eye.py` inside functions, to build our scene in a throwaway `DIRECT` client and read it. `sb_env.py` (`find_dice_sb`, TAMPURA's `FindDiceEnv` with the scene, the robot and the camera swapped), `sb_robot.py`, `box_models.py`, `run_planner.py`, `score.py`, `batch.py`, `analysis.py` and `memguard.py` are described under [TAMPURA on our table](#tampura-on-our-table) below.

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
        lw1_count["lw1_count.py"]
        sb_domain["sb_domain.py"]
        sb_driver["sb_driver.py"]
        sb_problem["sb_problem.py"]
        plane["plane.py"]
        plane_boxels["plane_boxels.py"]
        plane_classic["plane_classic.py"]
        plane_classic_arms["plane_classic_arms.py"]
        plane_spots["plane_spots.py"]
        plane_lw1["plane_lw1.py"]
        plane_view["plane_view.py"]
        plane_console["plane_console.py"]
        plane_eval["plane_eval.py"]
        run_plane["run_plane.py"]
    end
    subgraph pipe["Pipeline modules"]
        boxel_data["world/boxel_data.py"]
        perception["sensing/perception.py"]
        robot_utils["acting/robot_utils.py"]
        run_logger["console/run_logger.py"]
        console_ui["console/console_ui.py"]
        world_counts["world/world_counts.py"]
        m8_domain["planning/m8_domain.py"]
        pddlstream_planner["planning/pddlstream_planner.py"]
        belief["sensing/belief.py"]
    end

    env --> world
    env --> incidents
    env --> boxel_data
    env --> perception
    env --> robot_utils
    env -.-> knowledge
    incidents --> world_counts
    run_wumpus --> world
    run_wumpus --> console_ui
    run_wumpus -.-> env
    run_wumpus -.-> incidents
    run_wumpus -.-> narrate
    run_wumpus -.-> explore
    run_wumpus -.-> lw1_driver
    run_wumpus -.-> paint_render
    run_wumpus -.-> run_logger
    run_wumpus -.-> run_plane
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
    sb_domain --> m8_domain
    sb_driver --> sb_domain
    sb_driver --> sb_problem
    sb_driver -.-> pddlstream_planner
    sb_driver -.-> belief
    plane --> world
    plane_boxels --> plane
    plane_classic --> plane
    plane_spots --> plane
    plane_view --> plane
    plane_classic_arms --> plane_classic
    plane_classic_arms --> lw1_count
    plane_classic_arms --> sb_domain
    plane_classic_arms --> sb_driver
    plane_classic_arms --> sb_problem
    plane_lw1 --> plane_boxels
    plane_lw1 --> lw1_exec
    plane_lw1 -.-> lw1_driver
    plane_console --> console_ui
    plane_console --> run_logger
    plane_console --> console_words
    plane_console --> narrate
    plane_console --> plane_classic
    plane_console -.-> plane_classic_arms
    plane_console -.-> sb_driver
    plane_eval --> plane
    plane_eval --> plane_boxels
    plane_eval -.-> plane_classic
    plane_eval -.-> plane_classic_arms
    plane_eval -.-> plane_lw1
    plane_eval -.-> plane_spots
    plane_eval -.-> sb_driver
    run_plane --> plane
    run_plane -.-> console_ui
    run_plane -.-> run_logger
    run_plane -.-> plane_boxels
    run_plane -.-> plane_classic
    run_plane -.-> plane_classic_arms
    run_plane -.-> plane_console
    run_plane -.-> plane_lw1
    run_plane -.-> plane_view
    run_plane -.-> sb_driver
```

`wumpus/` is a package of its own beside the pipeline: `env.py` builds the grid world in PyBullet and imports `boxel_data`, `perception` and `robot_utils`, and `run_wumpus.py` runs one episode with a controller (`--controller explore`, with `explore.py`, or `--controller lw1`, with `lw1_driver.py`). `narrate.py` writes the controller's events to the run ledger and so to the curated console, whose words for this world come from `console_words.py`. `lw1_driver.py`, `lw1_exec.py`, `lw1_problem.py`, `trace.py` and `replay.py` connect the LW1 planner to the robot. `sb_domain.py`, `sb_problem.py` and `sb_driver.py` are our determinise-and-replan loop on the grid: the pipeline's M8 domain or that text plus a declared delta (`pddl/domain_wumpus_k0c.pddl`, `pddl/domain_wumpus_k1.pddl`, `pddl/domain_wumpus_k1d.pddl`), the init writer for a grid of cells, and the loop, which uses the pipeline's `BeliefState` and calls PDDLStream's `solve` with the keywords that `PDDLStreamPlanner.plan` uses (it imports `planning/pddlstream_planner.py` inside a function, for the library path).

The continuous boards are in the same package. `plane.py` holds the diagonal board as data (rules, one episode, and the `FogMap` of what the robot has sensed; no PyBullet), `plane_view.py` draws it in PyBullet, `plane_boxels.py` makes its boxels and `plane_spots.py` is the variant with a smell box around a free robot; `plane_classic.py` is the classic Wumpus world (one wumpus, one pit, one gold) made continuous. `plane_classic_arms.py` and `plane_lw1.py` run the planner arms on these boards (`ours`, with the same domain and init writer as the grid, and the LW1 arms), `lw1_count.py` tells LW1 how many wumpuses there are, `plane_console.py` is the curated console of these runs, `plane_eval.py` runs counted headless episodes (`--arm ours|oursg|lw1|lw1a|lw1p`) and `run_plane.py` is the launcher, to which `run_wumpus.py` hands the command line when it holds `--continuous`. The pipeline modules import nothing from `wumpus/`. [Wumpus World](Wumpus_World) describes the package.

`doors/` is a further package: LW1's Doors benchmark without physics. `world.py` reads the world from LW1's files and `gridenv.py` is the env a controller may call; `sb_doors.py` is our arm on it (it uses the pipeline's `BeliefState` and the same planner call as the Wumpus loop, importing both inside functions), `run_doors.py` runs it over LW1's hidden states and records the fields of `world/world_counts.py`, and `show_doors.py`, `view.py` and `console_words.py` are the console and 3-D watching tools.

---

## Data Flow

The system processes data through a pipeline with a replanning feedback loop. Each stage transforms the world state into progressively more abstract representations until the planner can reason symbolically. M8, M9 and M10 name the model tweaks listed under [Model tweaks and switches](#model-tweaks-and-switches) in the Module Summary.

```mermaid
flowchart TD
    A["1. PyBullet Scene Setup"] --> B["2. Camera Observation<br/>(RGB, depth; labels from the<br/>method's own segmentation)"]
    B --> C["3. Object Detection<br/>(from the render)"]
    C --> D["4. Object Boxels (AABBs)"]
    D --> E["5. Hidden Regions<br/>(shadow raycasting; unseen table;<br/>or unknown cells by the image's rays)"]
    E --> F["6. Hidden-Region Boxels"]
    D --> G["7. Free-Space Discretization<br/>(octree OR grid of cells)"]
    F --> G
    G --> H["8. Cell Merging<br/>(octree: at every free-space generation;<br/>voxbox: before every plan)"]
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
| 1. Scene Setup | `world/boxel_env.py` (scenes from `world/world_scenes.py`, placement from `world/world_placement.py`), `world_setup.build_world` | PyBullet world with table, Franka Panda, occluders, targets and an optional tray, mirrored into a second `DIRECT` client for planning. With `--eye arm` (the default) the arm stands at its start configuration before the world settles (`arm_eye.place_arm`) |
| 2. Camera Observation | `world/boxel_env.py` (`detect_objects`), `world/own_eye.py` | RGB + depth of the run's camera, rendered with `ER_TINY_RENDERER` in GUI and `DIRECT` mode alike and with no id mask: the label image comes from the method's own segmentation of the depth image (`sensing/own_segmentation.py`; an environment that opts out, as the bridge's does, reads the simulator's instance mask). The run's camera is the arm camera at the arm's start configuration (`--eye arm`, the default; `sensing/arm_eye.py`), and every later image is taken where the arm stands; with `--eye fixed` it is the table's fixed overview camera alone |
| 3. Object Detection | `sensing/perception.py` (`detect_objects_from_render`) | Per-object AABB and pose **estimates** from the segmented depth clouds, with a top-face rectangle fit for yaw and extents. The body-id oracle (`BoxelTestEnv.oracle_detect_objects` in `world/boxel_env.py`) is harness ground truth only |
| 4. Object Boxels | `world/boxel_env.py` (`generate_boxels`) | AABB `BoxelData` per **detected** object, from the estimates. An object that was not detected gets no boxel |
| 5. Hidden Regions | `world/shadow_calculator.py`; `sensing/arm_eye.py` (`unseen_boxels`); `world/uniform_grid.py` (`ray_unknown_cells`) | Octree baseline and grid scopes `free` and `all`: shadow AABBs per occluder, split around obstacles and, with the arm or fixed camera, no finer than the minimum boxel size and merged to at most `HIDDEN_MAX_SIDE_M` (40 cm) in x and y. The part of the table the first image does not show is added as hidden regions. Full grid (`--grid-scope cells`): no shadow is cast; a cell is unknown when the image's rays do not reach it, and every cell that shares volume with the declared cavity of a seen hollow body (the `find_dice` cups) is unknown, with that body as its occluder (`with_cavity_cells`) |
| 6. Hidden-Region Boxels | `world/shadow_calculator.py`; `world/uniform_grid.py` | `BoxelData` list with `boxel_type=SHADOW` (for the full grid, one per unknown cell). With `--interior-regions on` (the default), an object whose class declares a cavity also owns one `interior` region under it (`world/interior_regions.py`) |
| 7. Free-Space Discretization | `world/free_space.py` or `world/uniform_grid.py` | FREE_SPACE `BoxelData` (octree leaves or grid cells; the full grid also labels the cells that hold objects and ends at a fixed height above the table, `GRID_TOP_M`) |
| 8. Cell Merging | `world/cell_merger.py`; `world/voxbox.py` | Octree baseline: merged convex free-space `BoxelData`, once per free-space generation. Grid: no merge, except `--grid-merge on` (voxbox), which merges the grid's cells of one type into boxes right before every plan call and times each merge (outside the planning time) |
| 9. BoxelRegistry | `world/boxel_data.py` (built by `world_setup.build_registry`) | `BoxelRegistry` with typed IDs and relationships, saved as `boxel_data.json`. With the model tweaks on, `record_initial_detections` (in `acting/execution_render.py`) sets the pose radius of the first registrations |
| 10. Problem Construction | `planning/pddlstream_planner.py` (`_build_init` with its `_facts_<part>` builders, and `sensing/observe_views.py` with M8) | PDDL init facts, goal, stream map. The domain is the generated look domain (`--look boxel`, the default; `--look centred` is the other look), and the look configurations are static init facts computed in the plan twin: by `sensing/look_views.py` for the boxel look and by `sensing/observe_views.py` for the centred look. M8's own view facts (`_facts_m8`) are built only for the M8 domain, which runs without a look. With `--grid-scope cells` the domain carries the delta of the grid of cells (`planning/cells_domain.py`) and the planner is told every cell, or with `--grid-merge on` every boxel (`world/voxbox.py`); with `--pick-blockers on` it adds the facts of `planning/pick_blockers.py`; with `--lw1` the init is translated by `planning/lw1_init.py` |
| 11. Planning | `planning/pddlstream_planner.py` + `planning/streams.py` | Action sequence (move, look, pick, place, place_hiding, stack; `look` takes the place of the M8 domain's `sense` and `observe`; with `--lw1` also `look_none` and two deduction steps that are planned and not executed). The search is FastDownward's (`--planner`, default `ff-astar2`), or FF v2.3 through `planning/ff_seam.py` with `--task-search` |
| 12. Execution | `test_full_pipeline.py` (`execute_plan`, `dispatch_step` and one `do_<action>` per action) + `acting/execution.py` | Physical robot actions in PyBullet. After each move, pick, place and stack, `world_integrity_check` reads one fresh observation |
| 13. Outcome | `sensing/look_action.py` (`handle_look_action`); `acting/execution.py` (`sense_shadow_from_render`, `handle_sense_action`, `handle_observe_action`) | A look renders once with the run's camera (the wrist camera with `--eye arm`, the fixed camera with `--eye fixed`) and writes only what the action's effects name: each region it judges is classified against that render as `found_target`, `clear_but_empty`, `contains_nontarget` or `still_blocked`, and the regions the plan did not name are judged on the same render. A sense classifies a region the same way against one render of the fixed camera, and an observe re-poses a registered object from the wrist camera; they are the actions of the M8 domain, and a command line cannot start a run without a look |
| 14. Goal Test | `test_full_pipeline.py` (`_loop_done`, then `judge_success`) and `planning/episode_goals.py` (`goal_satisfied`) | The loop ends when the target body is held (holding goals; with a home configuration in the goal, the arm must also be home) or every `on` clause of the tower holds (stack goals). `_verify_holding` and `_verify_goal_physics` then check the result against the simulator |
| 15. Replanning | `test_full_pipeline.py` + `sensing/belief.py` + `world/reboxelize.py` + `acting/execution.py` | Updated `BeliefState`, newly detected bodies registered, re-boxelized registry, a replanned action sequence |

---

## Module Summary

### Core Types

| Module | Key Definitions | Documented In |
|--------|-----------------|---------------|
| `world/boxel_types.py` | `ObjectInfo` (with the class's declared `cavity`, `None` for a solid body), `OctreeNode`, `CameraObservation` | [Core Data Structures](Core_Data_Structures) |
| `world/boxel_data.py` | `BoxelData`, `BoxelRegistry`, `BoxelType`: the sole boxel representation, with JSON serialization. `BoxelData` also carries the pose belief of M8 and M9 (`pose_radius`, `yaw`, fitted extents), kept in memory only. `region_kind` (`lateral` or `interior`), an object's `interior_boxel_ids` and a cell's `occupied_by` (the blocks that stand in it) are written to JSON only when they differ from the defaults. `BoxelType` is `OBJECT`, `SHADOW`, `FREE_SPACE` and `OCCUPIED`; `OCCUPIED` (a seen cell with a block in it) exists only with `--grid-scope cells`. `watch` and `note_change` are the hook through which the page beside the window hears of registry changes | [Core Data Structures](Core_Data_Structures) |

### Perception and Spatial Reasoning

| Module | Key Class / Function | Purpose | Documented In |
|--------|---------------------|---------|---------------|
| `world/boxel_env.py` | `BoxelTestEnv` | PyBullet environment: scene setup, dual physics clients, the observation camera (the fixed camera, or the arm camera once `sensing/arm_eye.py` has taken it over), render-based detection (its label image from `world/own_eye.py`), boxel generation, free-space dispatch to the octree or the grid (`set_uniform_cell_size`; the grid's x and y window is `grid_window` cut at the arm's flat reach, and with `--grid-scope cells` the grid ends `GRID_TOP_M`, 16 cm, above the table, the other grids at 50 cm), oracle detection for harness checks. It derives from `WorldPlacement` and takes the scene types of `world/world_scenes.py`. With `adopt_client` it wraps an existing physics world instead of building one (the bridge's entry) | [Scene Environment](Scene_Environment) |
| `world/world_scenes.py` | `SceneConfig`, `ObjectSpec`, `ObjectShape`, `OBJECT_COLORS`, the scene builders (`default_scene`, `mixed_shapes_scene`, `stack_scene`, `scalability_scene`, `random_pairs_scene`) | What a scene holds (occluders and targets as `ObjectSpec` entries, their positions or the seed that draws them, the placement switches, and `hide_from`, the eye point the hidden targets are hidden from) and the five preset scenes. Drawn blocks and targets have whole-centimetre sides, and the environment variable `SB_SCENE_SCALE` scales every drawn size and spacing. `parse_occluder_range` and `occluder_count` read `--n-occluders` as a count or a range `LO-HI` (`random-pairs` draws its block count per instance, 1-4 by default). It imports no pybullet | [Scene Environment](Scene_Environment) |
| `world/world_placement.py` | `WorldPlacement` | The placement methods of the environment, as a mixin class: `_random_xy_positions` (rejection sampling inside the placement window), `_assert_xys_in_reach` (the reach check after a spawn) and `_hidden_xy_positions` (positions behind occluders, out of the sight of the eye point `hide_from` names). The environment variables `SB_OBJECT_SPACING`, `SB_EDGE_MARGIN` and `SB_BLOCK_LAYOUT` set the spacing, the edge margin and the layout of the blocks (`uniform`, `damage`, `middle`, or `mustmove_arm` and `mustmove_fixed`, the proven instances of `world/mustmove_scenes.py`) | [Scene Environment](Scene_Environment) |
| `sensing/perception.py` | `detect_objects_from_render`, `ObjectDetection`, `unproject_depth_pixels`, `min_area_rect`, `sense_ray_slices`, `first_surface_interceptors`, `segment_aabb_hit_mask`, `grid_would_hit`, `SENSE_MARGINAL_BLOCKED_FRACTION` | Pure numpy, no pybullet: callers render and pass arrays. Render-based object detection (depth unprojection, per-object point clouds, growth-only AABB completion, top-face rectangle fit; with `--grid-scope cells`, `VOXEL_INFO`, a box is the plain min and max of the depth points and the detection keeps its points for the cells they lie in). The sense ray grid shared by the sense classifier, the blocker census and the placement-blocking facts, with its marginal-blocked tolerance. `grid_would_hit` is a pure-geometry findability predicate, diagnostic only | [Scene Environment](Scene_Environment) |
| `world/shadow_calculator.py` | `ShadowCalculator` | Shadow region computation via back-corner raycasting. One shadow AABB per occluder, split into two slabs where its lateral overhang overlaps an obstacle, and cut around other obstacles. `split_min_side` and `max_fragment_side` (both default `None`: the fragments stay as the rays make them) are set by `world/world_setup.py` with the arm camera or the fixed camera alone: a shadow box is then split only where its caster hides part of it, never into a piece under the minimum boxel size, and the pieces merge with no x or y side over `arm_eye.HIDDEN_MAX_SIDE_M` (40 cm). `seen_rule` holds the first picture's seen rule while that picture's shadows are cast (`--seen-rule on`). `behind_planes` and `behind_pieces` are the geometry the arm camera's unseen-space code shares | [Spatial Reasoning](Spatial_Reasoning) |
| `world/free_space.py` | `FreeSpaceGenerator`, `split_free_boxel`, `split_mixed`, `clip_box`, `seen_when_no_room` | Octree-based free-space discretization (`--baseline semantic`, the default). `split_mixed` halves a box only where it is mixed and never below a minimum side, `clip_box` cuts a box by half-spaces, and `seen_when_no_room` with `room_to_hide` is the test of the seen rule; the arm camera's unseen-space code (`sensing/arm_eye.py`) uses all three | [Spatial Reasoning](Spatial_Reasoning) |
| `world/cell_merger.py` | `CellMerger`, `merge_free_space_cells` | Greedy merging of adjacent free-space cells into larger convex regions; `merge_free_space_cells` takes an optional `max_side` that caps the merged x and y sides (the hidden regions use it) | [Spatial Reasoning](Spatial_Reasoning) |
| `world/uniform_grid.py` | `UniformGridGenerator`, `configure`, `configure_cell`, `configure_hidden_rule`, `configure_xy`, `label_cells`, `ray_unknown_cells`, `with_cavity_cells`, `cell_records` | Static uniform 3D grid of cells (`--baseline uniform`). Scope `free` (the default) cuts only free space into cells, `all` puts the lattice over the whole workspace, and `cells` (`--grid-scope cells`) is the full grid: the planner knows the cells and nothing else, each free, occupied or unknown, each naming the blocks that stand in it (an unknown cell names no hollow body). The full grid ends at the environment's fixed height `GRID_TOP_M`. `--grid-cell-cm` sets the cell size, `--grid-hidden-rule` (`any`, `5pct`, `51pct`) when a cell counts as unknown (a share is taken over all the points of the cell, sampled strictly inside it, `SHARE_PER_SLICE = False`), `--grid-xy` the x and y region the grid is cut from, and the unknown cells come from the image's rays (`ray_unknown_cells`) plus the cavity cells of the seen hollow bodies (`with_cavity_cells`) | [Spatial Reasoning](Spatial_Reasoning) |
| `world/voxbox.py` | `configure`, `cell_type`, `grow`, `regions`, `boxels`, `MERGE_TIMES` | `--grid-merge on` (with `--grid-scope cells`): right before every plan call the full grid's cells are merged again from scratch into boxels. Cells of one type (free; occupied, by the same blocks; unknown, with the same blocks in it, the same blocks hiding it and the same known-empty flag) merge while the merged region stays a box, grown in lattice order along x, then y, then z, with no split step and no size limit. `regions` hands the planner and the executor the boxels in place of the cells; the cells stay the truth that every label and look works on. Each merge's seconds go into `MERGE_TIMES`, which the run summary reports beside the planning time (`total_merge_time_s`, `per_call_merge_time_s`) | [Spatial Reasoning](Spatial_Reasoning) |
| `world/reboxelize.py` | `reboxelize_free_space` | Re-runs free-space generation and diffs against the registry between replans | [Spatial Reasoning](Spatial_Reasoning) |
| `console/visualization.py` | `BoxelVisualizer`, `conceal_overlay_for_observation`, `restore_overlay_after_observation` | PyBullet debug drawing for boxels (on by default in GUI mode, off with `--no-boxel-viz`; `BoxelVisualizer(phantoms=False)` draws lines and labels only, with no body in the world). The overlay is hidden for the duration of each observation render, so it never enters an observation | [Scene Environment](Scene_Environment) |
| `console/gui_page.py`, `console/page_boxels.py` | `start`, `Page`; `boxel_for_page`, `ground_for_page`, `show_on_page` | The browser page beside our own window (`--gui-page on`): the console, the camera's three pictures (the third is the label image the method reads) and the registry's boxels, display only | [Scene Environment](Scene_Environment#the-page-beside-the-window) |
| `console/shadow_report.py` | `ShadowReport`, `difference`, `words` | Every change of the shadow boxels, told: when (the plan and the step under way), after which action, and how much (boxels new, cleared and made smaller per caster, with the volume before and after). One line per change goes to the run log (logger `shadows`, never to the curated console) and the page shows the last ones. `page_boxels.show_on_page` makes it; a run without the page has none | [Scene Environment](Scene_Environment#the-page-beside-the-window) |
| `sensing/arm_eye.py` | `check_mode`, `place_arm`, `use_start_view`, `follow_arm`, `start_camera`, `unseen_regions`, `unseen_boxels`, `configure_fixed_only`, `SeenRule`, `TAMPURA_HOME_JOINTS`, `TABLE_START_JOINTS` | The `--eye arm` mode (the default): the overview camera is the arm camera, from the first image on. The camera pose is the hand's forward kinematics times the declared mount; `unseen_boxels` adds the part of the table the first image does not show as hidden-region boxels, split no finer than the minimum boxel size and merged to at most 40 cm in x and y. The start configuration is `TABLE_START_JOINTS` on our table (a view 30 degrees below the horizon, `--eye-start-tilt` changes the angle through `sensing/start_tilt.py`) and `TAMPURA_HOME_JOINTS` on `find_dice`. `--eye fixed` (`configure_fixed_only`) makes the table's fixed camera the run's only camera. `SeenRule` is the seen rule of `--seen-rule on` | [Look and Arm Camera](Look_and_Arm_Camera) |
| `world/interior_regions.py` | `configure`, `cast_for`, `cast_first_observation`, `note_seen_under`, `ENABLED` | The hiding region under a cover (`--interior-regions`, on by default; a scene whose classes declare no cavity gets no such region): an object whose class declares a cavity that holds the target class owns one more `SHADOW` boxel of kind `interior`, wired like a lateral fragment and searched by moving the cover away and looking. Records a target seen under a cover without registering it | [Look and Arm Camera](Look_and_Arm_Camera) |
| `sensing/own_segmentation.py` | `segment`, `associate`, `twins`, `Cluster`, `DEPTH_NOISE` | The method's own segmentation of a camera image (numpy, scipy and Open3D, no pybullet). Every pixel is back-projected with the known intrinsics and the camera pose from forward kinematics; the table is the largest near-horizontal plane near the known table height; the robot's pixels come from a self filter given by the caller; the rest is cut into clusters of neighbouring points (a colour edge splits touching objects); `associate` names each cluster from the known object models (colour, then the belief's boxes and the model height; the held object by the grip). `--depth-noise kinect` adds Kinect v1 axial noise to the depth | [Scene Environment](Scene_Environment) |
| `world/own_eye.py` | `OwnEye`, `perceive`, `uses_own`, `render_flags`, `UNIDENTIFIED` | The executing camera's label image from the own segmentation, in place of the simulator's id mask: the two renders of the executing world ask PyBullet for no mask and hand their image to `OwnEye.label`. The robot's pixels come from a self filter (the robot's model alone in a `DIRECT` client of the eye's own, set to the arm's joint readings). What the method sees and cannot name is labelled `UNIDENTIFIED`. An environment opts out with `OWN_SEGMENTATION = False` (the bridge's) | [Scene Environment](Scene_Environment) |
| `console/truth_tripwire.py` | `arm`, `disarm`, `summary`, `LABELS`, `OPEN`, `TruthReadError` | `--truth-tripwire count` counts, and `strict` forbids, every read of the simulator's true state of the executing world (never the plan twin) by the code that makes it: a declared place is counted under its label, a read from anywhere else ends a `strict` run with an error that names the file and line. The counts go into the run record as `truth_reads` | [Execution Pipeline](Execution_Pipeline) |
| `sensing/start_tilt.py` | `tilt_joints`, `apply` | `--eye-start-tilt DEG`: the arm camera's start configuration for a tilt below the horizon on our table, from TAMPURA's home joints with the wrist bent, the base turned to face +x and the hand turned to level the horizon; it takes the place of `--eye-start-joints` | [Look and Arm Camera](Look_and_Arm_Camera) |
| `world/hide_from.py` | `viewpoint`, `arm_start_pose`, `redraw_blocks`, `seen_xy_positions` | `--hide-from fixed\|arm`: the eye point the scene hides its hidden targets from, the fixed overview camera (the default) or the arm camera at its start configuration, so that a run with the arm camera starts with the target out of sight | [Scene Environment](Scene_Environment) |
| `world/mustmove_scenes.py` | `mustmove_scene`, `LAYOUTS` | The challenging scene family (`SB_BLOCK_LAYOUT=mustmove_arm` for the arm camera, `mustmove_fixed` for the fixed camera): `random-pairs` builds the proven instance its seed names from `world/mustmove_instances.json`, every instance with a block that must be moved before the cube can be seen | [Scene Environment](Scene_Environment) |

### Planning

| Module | Key Class / Function | Purpose | Documented In |
|--------|---------------------|---------|---------------|
| `planning/pddlstream_planner.py` | `PDDLStreamPlanner`, `over_region_facts` | PDDLStream integration: `_build_init` (init facts, put together by builders named `_facts_<part>`: `_facts_registry`, `_facts_view_blocking`, `_facts_placement_hides`, `_facts_targets_and_tray`, `_facts_boxel_fits`, `_facts_config_and_home`, `_facts_m8`, `_facts_hand` and `_facts_stacking`), the stream map, and `plan()` over PDDLStream's adaptive algorithm with a FastDownward search (`--planner`, default `ff-astar2`). With a look mode on (the default) it also builds the look facts (`_look_facts` for the boxel look, `_look_facts_centred` for the centred look) as static init facts, and checks that the facts name only predicates the look domain declares. `--search-effort-weight` (default 1) and `--search-initial-complexity` (default 3) become `solve()` keywords through `search_options_from`. `--pick-blockers on` adds the facts of `planning/pick_blockers.py`, `--lw1` the translation of `planning/lw1_init.py` at the end of `_build_init`, and with `--grid-scope cells` the planner is told every cell (`--grid-merge on`: every boxel of `world/voxbox.py`). `--task-search` (not `off`) binds the two names of PDDLStream's search that go to FastDownward to the stand-ins of `planning/ff_seam.py` (`_bind_task_search`) | [Planning System](Planning_System) |
| `planning/streams.py` | `BoxelStreams`, `RobotConfig`, `Trajectory`, `Grasp` | PDDLStream stream generators: grasp sampling, IK, motion planning. With M9 on and a valid fitted yaw, `sample_grasp` offers grasps at the object's yaw. `region_reach_aim` returns the reachable part of a hiding region (the centroid of the reachable points of a grid over its footprint) when the region's centre is out of reach, and `contact_target` aims there for a pick planned out of a region. With `--grid-scope cells` the placement test (`boxel_fits`) asks `uniform_grid.place_cells` for the cells a block would cover | [Robot Control and Streams](Robot_Control_and_Streams) |
| `acting/robot_utils.py` | `RobotModel`, `RenderingLock`, `solve_ik`, `is_config_collision_free`, `move_robot_smooth`, `close_gripper_until_contact` | Franka Panda constants, the robot model resolved by joint and link names, IK, collision checking, gripper control with the pick squeeze (`GRIP_SQUEEZE`) and the force hold of the `force_hold` slip fix, the solver-iteration constant of `solver_iters`, the wrist-camera pose | [Robot Control and Streams](Robot_Control_and_Streams) |
| `sensing/pose_belief.py` | `SWITCHES`, `pose_radius`, `commit_margin`, `pose_known`, `record_detection` | The pose belief of M8 and M9: how uncertain an object's believed centre is (`pose_radius`) against how much error a top-down pinch tolerates (`commit_margin`). Holds the per-run switches of the model tweaks and, in `PICK_FIXES`, the four pick fixes: A sizes the pinch on the body outline (`--grasp-width-outline`, `top` by default with M9 on), B holds a pick back until one complete wrist view (`--grasp-fit-first`, off), C aims the reach check, the descent and the pick at the fitted centre (`--grasp-aim-fitted`, on with M9 on) and D stores the fused rectangle uncut at the grip limit (`--fitted-size-uncapped`, off). `EYE_ONLY` marks `--eye fixed`. Pure numpy | [Planning System](Planning_System) |
| `sensing/observe_views.py` | `ObserveViews`, `wrist_render`, `wrist_observation`, `fixed_observation` | M8's observation configurations: sense configurations that keep the arm out of the eye's view of a region, and look configurations for the wrist camera (`look_configs`, `look_candidates`, `look_at_pose`; the object-centred look has its own stand-off and offset sets). Each candidate is judged by the executor's own render test in the plan twin, and `explain_notes` says why a candidate was dropped | [Planning System](Planning_System) |
| `planning/m8_domain.py` | `generate`, `domain_file`, `sha` | M8's declared domain delta and the generator that applies it to `pddl/domain_pddlstream.pddl` | [PDDL Domain Reference](PDDL_Domain_Reference) |
| `planning/look_domain.py` | `mode_of`, `generate`, `domain_file`, `GENERATED_FILES` | The look-mode domain: M8's generated domain with the `observe` action removed and the `sense` action and its visibility derivations replaced by the `look` action (`pddl/domain_pddlstream_look.pddl`, the boxel look) or by the object-centred `look` (`pddl/domain_pddlstream_look_centred.pddl`). Written by `tools/gen_bridge_domain.py --look` or `--look-centred`; `domain_file` refuses a missing or stale file. Two more texts are the boxel look's plus a delta and are loaded only by a run that asks: `PICKBLOCK_FILE` (`--pick-blockers on`, delta of `planning/pick_domain.py`) and `CELLS_FILE` (`--grid-scope cells`, delta of `planning/cells_domain.py`); no text carries both deltas | [Look and Arm Camera](Look_and_Arm_Camera) |
| `planning/cells_domain.py` | `apply`, `GENERATED_FILE` | The delta of the boxel look's domain for the full grid (`--baseline uniform --grid-scope cells`), written to `pddl/domain_pddlstream_look_cells.pddl`: the planner knows the cells of the grid and nothing else, a block has no place of its own and stands at one cell in the plan (its handle cell where it was seen, its anchor after the plan has put it down) while the registry names it in every cell it covers; a block may cover several cells at every `--grid-cell-cm` | [PDDL Domain Reference](PDDL_Domain_Reference) |
| `planning/pick_domain.py`, `planning/pick_blockers.py` | `apply`, `GENERATED_FILE`; `add_facts` | `--pick-blockers on` (boxel look only; off by default): before every plan the robot's hand is put in the plan twin on the way of every pick the plan could make and the physics engine says which other body it comes nearer to than the pose uncertainty; the facts `blocks_pick` and the derived `pick_blocked` make `pick` require that no body blocks the way, so a plan that needs the pick moves the blocker first (`pddl/domain_pddlstream_look_pickblock.pddl`) | [PDDL Domain Reference](PDDL_Domain_Reference) |
| `planning/lw1_domain.py`, `planning/lw1_init.py`, `sensing/lw1_look_spec.py`, `acting/lw1_steps.py` | `lw1_form_of`, `LW1_FILES`, `generate_lw1`; `Lw1Knowledge`, `translate_and_close`; `LW1_LOOK_SPECS`; `do_look_none`, `deduction_step`, `judge` | `--lw1 literals\|fluents`: the boxel look planned with LW1's planning model (Bonet and Geffner), written by hand as PDDL (`pddl/domain_pddlstream_look_lw1_literals.pddl`, `pddl/domain_pddlstream_look_lw1_fluents.pddl`); no LW1 code runs. The look gets a sibling `look_none`, and LW1's two inference rules are plan steps that are dispatched, counted and closed `ok` without any motion or belief change. `lw1_init` translates the planner's init facts and closes the first state by LW1's rules; `lw1_look_spec` is the Python contract of the two looks, as `LOOK_SPEC` is for the plain look. Needs `--look boxel` and `--pick-blockers off`; `off` (the default) leaves the pipeline as it is | [PDDL Domain Reference](PDDL_Domain_Reference) |
| `planning/ff_seam.py` | `write_ff_task`, `read_ff_output`, `check_plan`, `stand_ins_to_bind` | `--task-search ff\|ff-30s\|fd-unit\|ff+fd`: FF v2.3 as the classical planner inside PDDLStream. It writes the grounded task PDDLStream hands to its classical planner as a ground PDDL file pair, reads FF's answer from its text and exit code, and checks FF's plan against the grounded task. `off` (the default) is FastDownward | [Planning System](Planning_System) |
| `sensing/look_views.py` | `LookViews`, `LookGoal`, `region_goal`, `group_goal`, `object_goal`, `cell_groups`, `configure_grid_look` | Where the camera goes for a boxel look: wrist-camera poses inside a free-space viewpoint boxel, chosen analytically and then by the executor's render test in the plan twin, and the static facts of each certified configuration (what it reveals, what blocks it). With the full grid, `--grid-look cell` (the default) aims each look at one unknown cell, and `group` at a group of unknown cells that share faces (at most 20 cm in x and y), keeping a view only when it shows every cell of the group. With `--grid-scope cells` the camera is also placed in the space above the grid's height limit, up to 50 cm over the table (`_camera_space`, camera spots named `spot_`, merged into boxes with `--grid-merge on`; no fact, no place), and every view of the grid of cells names its configuration's stand-in viewpoint boxel (`observe_views.view_boxel`) | [Look and Arm Camera](Look_and_Arm_Camera) |
| `acting/slip_fixes.py` | `register`, `configure`, `on`, `spec`, `resolve`, `DEFAULT_ON` | The switch registry of the die-slip fixes (`--slip-fixes`): a fix registers its name where it lives and asks `on(name)` where its behaviour differs. Four fixes are on by default (`solver_iters`, `force_hold`, `pose_radius_keep`, `grasp_wrist_home`), two are off (`carry_hold_check`, `carry_trapezoid`) | [Execution Pipeline](Execution_Pipeline) |

#### Model tweaks and switches

`main()` reads the switches once per run from the command line, so that a previous `main()` in the same process carries nothing over: M8, M9, M10 and the aperture rule go into `pose_belief.SWITCHES`, the pick fixes into `pose_belief.PICK_FIXES`, the squeeze into `robot_utils.GRIP_SQUEEZE`, M7 into `execution.M7`, the pick floor and the arrival check into `execution.PICK_FLOOR` and `execution.PICK_ARRIVAL_CHECK`, the interior-regions switch into `interior_regions.ENABLED`, the grid switches into `uniform_grid` and `voxbox`, the seen rule into `arm_eye.SEEN_WHEN_NO_ROOM` and the depth noise into `sensing/own_segmentation.py`; the over-region switch is read onto the planner's setup. With M8 on, the planner commits to a pick only when an object's `pose_radius` is within its `commit_margin` (the `obj_pose_known` fact); otherwise a look at the object comes first. Combinations that cannot run are refused before the world is built, in three places: `pipeline_args.py` refuses `--lw1` with `--pick-blockers on`, `--pick-blockers on` without the boxel look and a pick fix without its model tweak (a command-line error, exit 2); `main()` refuses a grid switch without what it needs (for example `--grid-cell-cm` without `--grid-scope cells`) and `--seen-rule on` with `--baseline uniform`; and `modes_from_args` refuses `--look` without `--m8 on`, `--lw1` without `--look boxel`, and `--eye fixed` with `--look centred`, `--lw1` or any of the arm camera's switches (an error out of `main()`, exit 70).

| Switch | Default | What it does |
|--------|---------|--------------|
| `--m8` (M8) | on | The pose belief: a pick is gated on the object's pose being known (`obj_pose_known`). The look domains are generated from the M8 domain `pddl/domain_pddlstream_m8.pddl` (`planning/m8_domain.py`), so every look needs `--m8 on`, and a command line with `--m8 off` is refused. The M8 domain itself, with its `sense` and wrist-camera `observe` actions and its view-clear sense configurations, is loaded only by a caller of `main()` that asks for no look |
| `--m9` (M9) | on | Object-fitted grasps: yaw and extents from the top-face rectangle instead of the AABB candidates |
| `--m10` (M10) | on | A failed pick that touched the target makes its pose unknown; there is no in-action retry |
| `--pick-aperture-from-pose` | on | The pads open to the pinch half-width plus the pose radius plus 8 mm, capped at the finger limit |
| `--grasp-width-outline`, `--grasp-fit-first`, `--grasp-aim-fitted`, `--fitted-size-uncapped` | `top` with M9 on (else off), off, on with M9 on (else off), off | The four pick fixes A to D of `pose_belief.PICK_FIXES` (see the `sensing/pose_belief.py` row). A, B and C are refused without the model tweaks they act on |
| `--pick-arrival-check` | on | A pick whose hand ends, by the arm's own joint readings, farther from its grip pose after the descent than half the object's estimated width plus `execution.PICK_ARRIVAL_MARGIN_M` fails before the fingers close |
| `--pick-floor-mm` | 13.25 | The lowest height of the grasp point above the table: the fingertips' reach below the grasp point (11.25 mm) plus 2 mm. A scene that declares its own floor keeps it (`find_dice`: 13.2) |
| `--sense-over-region` | on | In the M8 domain's `sense` path only (a run with a look, so every command-line run, builds none of these facts): the arm senses a region from the target's pick configuration over it when the arm there keeps out of the eye's view, then picks from there. Off returns the arm to a static view configuration before every sense |
| `--grip-squeeze-mm` | 0.5 | How far inside the measured width the pick's close holds the pads, in mm |
| `--slip-fixes` | the four defaults | The die-slip fixes that are on (`acting/slip_fixes.py`): empty for the defaults, `none` for none, or a comma list |
| `--m7` (M7) | on | In the M8 domain's `sense` path only (`handle_sense_action`; a look does not run this code): a sense that finds a registered body again keeps its still-hidden fragments and carves the new ones against every fragment, instead of dropping them unrendered. A body found again in the same region repeatedly suspends that region for `execution.M7_SUSPEND_S` (120 s) instead of marking it empty (`belief.suspend`) |
| `--look` | `boxel` | `boxel` (`on` is the same) or `centred`: one `look` action replaces `sense` and `observe`, with the generated look domain of `planning/look_domain.py`. There is no `off`: a command line always has a look. Needs `--m8 on`. See [Look and Arm Camera](Look_and_Arm_Camera) |
| `--eye` | `arm` | `arm`: every image comes from the arm camera (`sensing/arm_eye.py`); `fixed`: the table's fixed overview camera is the only camera and the hand camera renders nothing (`--look boxel`, `--lw1 off` and none of the arm camera's switches). `--eye-start-joints` or `--eye-start-tilt` gives the arm camera's start configuration, which becomes `q_home` (default: the caller's home, else `arm_eye.TABLE_START_JOINTS`, 30 degrees below the horizon) |
| `--hide-from` | `fixed` | The eye point a scene hides its hidden targets from: `fixed`, the overview camera, or `arm`, the arm camera at its start configuration (`world/hide_from.py`); `run boxels` passes `arm` with the arm camera |
| `--interior-regions` | on | The space under an object whose class declares a cavity is a hiding region (`world/interior_regions.py`) |
| `--pick-blockers` | off | `on` (boxel look only): a body in the hand's way down to a pick blocks that pick until a plan moves it (`planning/pick_blockers.py`, `planning/pick_domain.py`) |
| `--lw1` | `off` | `literals` or `fluents`: the boxel look planned with LW1's planning model (`planning/lw1_domain.py`); needs `--look boxel` and `--pick-blockers off` |
| `--task-search` | `off` | `ff`, `ff-30s`, `fd-unit` or `ff+fd`: what runs the optimistic search; `off` is FastDownward (`--planner`, default `ff-astar2`), `ff` is FF v2.3 through `planning/ff_seam.py` |
| `--seen-rule` | off | At the first picture, a partly seen voxel that the minimum boxel size keeps whole counts as seen when no whole cube of the scene's smallest object fits in its part out of sight. The octree baseline only |
| `--depth-noise` | `off` | `kinect`: Kinect v1 axial noise on the executing camera's depth, seeded by the scene seed |
| `--truth-tripwire` | `off` | `count` or `strict`: counts, or forbids, reads of the simulator's true state (`console/truth_tripwire.py`) |

The free-space discretization is set by `--baseline` and, for the grid, `--grid-scope` and the switches that need it:

| Switch | Default | What it does |
|--------|---------|--------------|
| `--baseline` | `semantic` | `semantic` is the octree and cell merger (`world/free_space.py`, `world/cell_merger.py`); `uniform` is the static grid of `world/uniform_grid.py`, whose cell is `--uniform-cell-size` (0.05 m) or the automatic size (the biggest object's largest side plus 1 cm, rounded up to a whole centimetre), whichever is larger |
| `--grid-scope` | `free` | With `--baseline uniform`: `free` cuts only free space into cells, `all` puts the lattice over the whole workspace, `cells` is the full grid: the planner knows the cells and nothing else, each free, occupied or unknown, up to a fixed height above the table (`GRID_TOP_M`: 16 cm on our table, 8.1 cm on `find_dice`; the other scopes reach 50 cm). `cells` needs `--look boxel`, `--lw1 off` and `--pick-blockers off` |
| `--grid-cell-cm` | unset | With `--grid-scope cells`: the cell size in cm, exactly (a block may then be bigger than a cell). Unset: the automatic size, the biggest object's largest side plus 1 cm, rounded up to a whole centimetre |
| `--grid-hidden-rule` | `any` | With `--grid-scope cells`: when a cell is unknown, by the rays of the image. Each cell is sampled in slices of points strictly inside it, and a point is hidden when it lies outside the image or behind a surface of the depth image. `any`: one hidden point makes the cell unknown; `5pct`: more than 5 % of all the cell's points are hidden; `51pct`: more than 51 %. The first image labels the cells by this rule (`uniform_grid.ray_unknown_cells`) and every look judges a cell by the same share |
| `--grid-xy` | `w` | With `--grid-scope cells`: the x and y region the grid is cut from, before the cut at the arm's flat reach. `w`: the table window (on `find_dice` the bridge's window W); `tampura` (the `find_dice` bridge only, refused on our table): TAMPURA's visibility region, x from 0.37 m to their table's far edge minus 5 cm and y the table's whole width; a place stays inside the window W |
| `--grid-look` | `cell` | With `--grid-scope cells`: `cell` aims each look at one unknown cell, `group` at a group of unknown cells (not with `--grid-merge on`) |
| `--grid-merge` | `off` | With `--grid-scope cells`: `on` is voxbox, the full grid's cells merged into boxels right before every plan call (`world/voxbox.py`). Everything else runs as in the full grid |
| `--min-boxel-size` | unset | The smallest free-space octree leaf of `--baseline semantic`, in metres; unset keeps it at the automatic size |

### Execution and Orchestration

| Module | Key Class / Function | Purpose | Documented In |
|--------|---------------------|---------|---------------|
| `test_full_pipeline.py` | `main`, the stage functions (`announce_run`, `modes_from_args`, `check_domain_matches_switches`, `choose_target_and_goal`, `map_blockers_and_bodies`, `arm_observers`, `start_loop`, `initial_home_readback`, `plan_or_stop`, `no_plan_ends_episode`, `execute_plan`, `dispatch_step`, `do_move`, `do_sense`, `do_observe`, `do_look`, `do_pick`, `do_place`, `do_stack`, `judge_success`, `report_episode`, `close_episode`, `dead_end_reboxelize`), `build_tray_stack_goal`, `stream_move_waypoints`, `carry_trapezoid_schedule`, physics verifiers | Main entry point: end-to-end pipeline. `main()` makes the `EpisodeState` `st` and calls the stages in the order the episode runs them: the run's header and switches, the world (`world/world_setup.py`), the target and goal, the map of blockers and bodies, the telemetry observer, the planner (`planning/planner_setup.py`), the loop's starting counts and the home readback, then the loop of `plan_or_stop`, `dead_end_reboxelize` (the last resort of a run with `--pick-blockers on` and no plan: the free space is cut again with a shuffled merge, at most twice an episode, never under the grid), `no_plan_ends_episode` and `execute_plan` (which hands each step to `dispatch_step` and the `do_<action>` function of that action; with `--lw1` also the two deduction steps and `look_none`), and last the verdict, the report and the close. Installs the console at its top and ends through `console_ui.finish` | [Execution Pipeline](Execution_Pipeline) |
| `episode_state.py` | `EpisodeState`, `EpisodeOptions` | The state of one episode, shared by `main()` and its stage functions: the parameters of `main()` that no stage rebinds in `st.opts`, what the set-up stages build in `st.setup`, and what the loop carries from round to round in `st.counts`, `st.hand`, `st.arm`, `st.strikes`, `st.round` and `st.ending`. A stage binds its results as fields of `st` | [Execution Pipeline](Execution_Pipeline) |
| `world/world_setup.py` | `partition_extent`, `build_world`, `first_observation`, `build_registry` | The world stages of an episode: the size that sets the partition's cell, the settled world, the first observation and the boxel registry | [Execution Pipeline](Execution_Pipeline) |
| `planning/planner_setup.py` | `build_planner`, `export_initial_problem`, `arm_observe_views` | The planner stages of an episode: the belief and the planner with the run's switches, the export of the initial problem, and the views an observe or a look may use | [Execution Pipeline](Execution_Pipeline) |
| `planning/episode_goals.py` | `goal_satisfied`, `build_stack_goal` | The goal test the loop asks after every round, and the builder of a stack goal | [Execution Pipeline](Execution_Pipeline) |
| `acting/execution.py` | `execute_pick`, `execute_place`, `execute_stack`, `handle_sense_action`, `handle_observe_action`, `sense_shadow_from_render`, `compute_shadow_blockers`, `world_integrity_check`, `register_new_detections`, `refresh_object_aabbs`, `retire_lost_objects`, `carry_hold_begin`, `carry_hold_end`, `M7`, `M7_SUSPEND_S` | Physical action primitives translating PDDL actions to PyBullet motion (`execute_pick` applies M10, the aperture rule, the pick floor `PICK_FLOOR` and the arrival check `PICK_ARRIVAL_CHECK`), plus the perception and bookkeeping helpers that run between actions. `handle_sense_action` classifies a sense against one render and hands the outcome to its own function: `_sense_found_target`; `_sense_cleared` for an empty region or one with a non-target, whose bodies `_register_discovered_bodies` registers; `_sense_unlocalizable` for a non-target no pixel of the render localizes, after `_localize_slivers` has tried the few pixels there are; and `_sense_still_blocked` | [Execution Pipeline](Execution_Pipeline) |
| `acting/execution_hand.py` | `held_pad_contacts`, `audit_robot_held_state` | The robot's own hand: which bodies touch it and what its joints read back | [Execution Pipeline](Execution_Pipeline) |
| `acting/execution_render.py` | `frame_judgement`, `record_initial_detections` | What one render says about one body: whether its detection is complete, what a check may judge it for, and whether a release is seen; `record_initial_detections` sets the pose belief of the first registrations from such a render. With `--eye arm`, `frame_judgement` judges a body only when the image holds it wholly | [Execution Pipeline](Execution_Pipeline) |
| `sensing/look_action.py` | `handle_look_action`, `LOOK_SPEC`, `CENTRED_SPEC`, `LookResult` | The Python of the `look` action. It checks the precondition atoms the PDDL names, renders once with the run's camera (the wrist camera, or with `--eye fixed` the fixed camera) and writes exactly the effects the PDDL names; the regions the plan did not name are judged on the same render (`sweep_unnamed`: one shown whole and without the target leaves the world model, one shown in part stays), and with `--grid-merge on` the plan names boxels and the look judges their cells; `LOOK_SPEC` and `CENTRED_SPEC` are that contract, which `tests/test_look_correspondence.py` compares with the PDDL. Blocked looks at one region are counted, and a region is parked after `STRIKE_PARK` (3) | [Look and Arm Camera](Look_and_Arm_Camera) |
| `sensing/belief.py` | `BeliefState` | Pure-Python epistemic state: per-shadow status (`unknown`, `not_here`, `found`, `unresolved`), moved occluders, and the suspensions of M7's give-up rule (`suspend`, `release_suspended`, `get_suspended_shadows`): a region parked as `unresolved` for a time and then returned to `unknown`. Belief changes of a shadow go to the run ledger | [Core Data Structures](Core_Data_Structures) |
| `console/run_logger.py` | `RunLogger`, `report_run_outcome`, `ledger_event`, `suspension_rows` | Timestamped run directory and log, the run ledger (`ledger.jsonl`) and run reporting (`timing_summary.json`, with the look count and per-plan look facts when a look mode is on, every M7 suspension, the own-segmentation counts (`own_segmentation`), the simulator-truth reads by label (`truth_reads`, from `console/truth_tripwire.py`) and voxbox's merge times (`total_merge_time_s`, `per_call_merge_time_s`; 0 and empty without `--grid-merge on`)). At the `smart` level `RunLogger` attaches the curated console, and `ledger_event` and `report_run_outcome` feed it | [Execution Pipeline](Execution_Pipeline) |
| `pipeline_args.py` | `parse_pipeline_args` | The pipeline's command line: every flag, in the order it is added, and the rules applied after parsing, in this order: a holding goal on the default scene that names an object count (`--n-hidden`, `--n-occluders`, `--n-targets`) runs the `scalability` scene, `--n-occluders` read as a count or a range (`1-4` on `random-pairs`), the checks of `--n-hidden`, the rules of the `random-pairs` scene, the instance's block count drawn from the range, a stack goal on the default scene runs the `stack` scene, the default of `--pick-blockers` and its refusals, the checks of the grasp fixes, and the checks of `--lw1` (refused with `--pick-blockers on`). The discretization flags (`--baseline`, `--grid-scope`, `--grid-cell-cm`, `--grid-hidden-rule`, `--grid-xy`, `--grid-look`, `--grid-merge`) and the camera flags (`--look`, `--eye`, `--hide-from`, `--eye-start-tilt`) are parsed here; `main()` and `modes_from_args` in `test_full_pipeline.py` check their combinations, as listed in [Model tweaks and switches](#model-tweaks-and-switches) | [Execution Pipeline](Execution_Pipeline) |

### Observers and Console

The observers read state and write files or terminal lines. None of them feeds the registry, the belief or the planner.

| Module | Key Class / Function | Purpose | Documented In |
|--------|---------------------|---------|---------------|
| `console/telemetry.py` | `WorldTelemetry`, `enable`, `disable` | Frame-level world telemetry: every body's pose, velocity, tilt and contacts, the arm's joints and end-effector speed, written to `telemetry.log` and `telemetry.jsonl` in the run directory. Heartbeats and physical events (fling, grip loss, topple, off-table, joint jump) go to the run log. On for headless runs, off under the GUI (`--telemetry` and `--no-telemetry` override). Its counts mode (`counts_only`) records no frames and keeps only the run's drop and collision counts; the recorder keeps the same counts, and both modes write them to `world_counts.json` | [Execution Pipeline](Execution_Pipeline) |
| `world/world_counts.py` | `episode_fields`, `from_run_dir`, `from_bridge_episode`, `partial_fields`, `with_partial`, `partial_line`, `wanted`, `notice_drop`, `report_collision` | The drop and collision fields of every episode record: `drops`, `collisions`, `drop_detector`, `collision_detector` and `clean_success` (success with no drop and no collision), and the partial-success fields: `partial_success` (the goal achieved with at least one drop or collision), `partial_success_why` (the events in plain words) and `partial_only_empty_hand_hit` (a partial success whose only events are the empty arm running into a body). A success is clean or partial, never both, when both counts are known. A count that nothing could take reads `not detected`, never 0. The simulator's counts come from the telemetry observer; the robot's own notices (`drops_noticed`, `collisions_reported`) are counted in `acting/execution.py` and `acting/robot_utils.py` and only recorded. `--world-counts auto` (the default) and `on` get the counts in every run, headless and under the GUI: from the recorder when it is on and from the counts mode when it is off; `off` leaves the counts mode out, so a run then has counts only when its recorder is on. It imports no simulator and no repository module, so the runner, the bridge driver and the harnesses share it | [Execution Pipeline](Execution_Pipeline) |
| `world/world_eye.py` | `WorldEye`, `enable`, `snapshot` | Textual snapshots of the world, the belief and the camera view at the initial observation, after every plan, before every action, after every place and stack and at the end (and at every sense of the M8 domain): `eye.log` to read, `eye.jsonl` for `tools/eye.py`. The true poses, and the simulator's segmentation mask where the environment opts out of the own segmentation, are read for logging only; nothing in the module feeds the registry, the belief or the planner. The camera and GUI images are saved only with `--save-screenshots on`, and `BOXEL_EYE_IMAGES=0` vetoes them | [Execution Pipeline](Execution_Pipeline) |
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
| `tools/episode_metrics.py` | CLI utility | Time and action metrics of pipeline runs side by side, read from each run's own records, including the time regions spend suspended by M7; for a run with `--lw1` it adds the metrics of `tools/lw1_metrics.py` | Source docstring |
| `tools/lw1_metrics.py` | `metrics` | The metrics of a run with `--lw1`: the deduction steps in its plans, the closure's counts per plan call (the ledger's `lw1_init` rows), the picks that rest on a "known at" a deduction step of the same plan wrote, and the outcomes of `look_none` | Source docstring |
| `tools/segfix_quality.py` | CLI utility | The own segmentation against the simulator's id mask on rendered scenes of the holding task: per body found, split, merged or missed, spurious clusters, and the centre error and overlap of the boxes the pipeline estimates from each image | Source docstring |
| `tools/render_boxelization_schematic.py`, `tools/render_boxelization_3d.py` | CLI utilities | The six-panel figure of the discretization of `--baseline semantic` (object boxels, shadow boxels, octree free space and cell merger), in 2-D and in 3-D: the scene, the object boxels, the occlusion subdivision, and the three free-space stages (whole workspace, recursive split, greedy merge) | Source docstring |
| `tools/calibrate_debug_camera.py` | CLI utility | Recomputes the GUI debug-camera constants in `world/boxel_env.py` | [Scene Environment](Scene_Environment) |

### TAMPURA Bridge

`tampura_bridge/` runs this pipeline inside TAMPURA's `find_dice` environment, seed for seed, so the two systems are compared on the same task. Arm O is the boxel pipeline run through the bridge; arm T is TAMPURA as shipped, run through a timed subclass of its own policy. The bridge adds no decision logic: the policy returns one action per episode, `boxel_episode`, whose `execute_fn` runs `test_full_pipeline.main()` inside TAMPURA's executing world, and TAMPURA's rollout, belief update and reward run untouched. The honesty gates check that no run writes task-body or robot state outside the executor's dispatched actions, that no query reads a task body the belief does not hold, that the domain and stream files are the declared ones, and that TAMPURA's trees are unmodified, apart from the three declared files that gate G13 accepts with exactly their declared content (`DECLARED_THEIR_CHANGES` in `tools/bridge_gates.py`): the `__init__.py` of `tampura_environments`, and two lines in `tampura/structs.py` and `tampura/solvers/policy_search.py` that split a belief set's probability evenly when its counts sum to 0.
| Module | Key Definitions | Purpose |
|--------|-----------------|---------|
| `tampura_bridge/run_bridge_on_finddice.py` | `main` | Arm O's driver. Seeds the RNGs like TAMPURA's `run_planner.py`, builds TAMPURA's environment, checks the loaded scene file against the pinned seed-to-scene map, registers the `boxel_episode` schema and runs TAMPURA's rollout with the bridge policy. Writes `bridge_episode.json` with an outcome that combines TAMPURA's reward, any error and the ledger gates, and two overview pictures of the final scene (`overview_final.png`, `overview_final_top.png`, with the target ringed; only when the eye images are wanted). Beside the model switches (`--m7`, `--m8` to `--m10`, `--pick-aperture-from-pose`, `--sense-over-region`, `--interior-regions` on by default) it takes `--look` (default `boxel`; `on`, `boxel` or `centred`), `--lw1`, `--task-search`, `--eye` (only `arm`), `--pick-blockers` and the grasp fixes (`--grasp-width-outline`, `--grasp-aim-fitted`, `--grasp-fit-first`, `--fitted-size-uncapped`), which the pipeline's own rules resolve as in `pipeline_args.py`, and `--grip-squeeze-mm`, `--search-effort-weight`, `--search-initial-complexity`, `--slip-fixes`, `--save-screenshots`, `--world-counts`, `--corridor-test`, `--max-plan-time`, `--allow-g19-mismatch`, `--draw` (`boxels`: the GUI also draws the boxels, lines only; `cameras`: the camera pictures of `camera_overlay.py`) and `--gui-page` (`on`: the page of `bridge_page.py`; display only). The discretization flags are the pipeline's own: `--baseline` (`semantic`, the default, or `uniform`), `--grid-scope` (`free`, the default, or `cells`), `--grid-merge`, `--grid-cell-cm`, `--grid-hidden-rule` and `--grid-xy`, passed through to `main()`, which refuses the pairs it does not take; with `--grid-scope cells` the episode loads the look domain with the cells delta. The record also carries the fields of `world/world_counts.py`. Installs the console at its top and ends through `console_ui.finish` |
| `tampura_bridge/policy.py` | `make_execute_fn`, `register_schema`, `bridge_policy_class` | The policy and the `boxel_episode` schema. The episode sets up the run logger and ledger, applies the declared physics set-up, runs the env adapter and `main()`, and builds the terminal observation from physical readback |
| `tampura_bridge/env_adapter.py` | `TampuraWorldEnv` | A `BoxelTestEnv` subclass over TAMPURA's executing world through the adopt-client path. Registers TAMPURA's bodies from its identity map and builds the plan twin in a fresh `DIRECT` client. Its object table carries no pose, and oracle calls raise. It keeps the plan twins upright (`PLAN_TWIN_YAW = False`) and does not use the own segmentation (`OWN_SEGMENTATION = False`), so on `find_dice` the images are segmented by the simulator's mask; the run's record names that mode (`oracle (env opts out)`). For the full grid and voxbox it sets the grid's height (`GRID_TOP_M`, 8.1 cm from `task_spec`) and the x and y region (`grid_window`: the window W, or with `--grid-xy tampura` TAMPURA's visibility region from `visibility_ranges`). It hands the page started by `--gui-page on` the renders the run makes anyway |
| `tampura_bridge/bridge_page.py` | `page_for`, `window` | The page beside TAMPURA's window in a window run with `--gui-page on` (`--vis 1`): the console, the three pictures of the robot's camera and the boxels in a browser, as in a window run of the boxel pipeline (`console/gui_page.py`). Display only: it renders nothing, steps nothing and is no switch of the episode. The driver names it in `bridge_episode.json` beside the switches. The window stays without PyBullet's own panels, and the page shows the pictures |
| `tampura_bridge/patches/tampura_environments__init__.py` | file | The declared import fix, one of the three declared changes to TAMPURA's checkouts: a copy of the `__init__.py` of `tampura_environments` that guards the import of the subpackage `toy_discrete`, which the pinned TAMPURA commit star-imports but does not ship. `scripts/setup.sh --tampura` copies it over TAMPURA's file; the other two declared files, in TAMPURA's belief counts, are declared by hash only and no script of the repository applies them |
| `tampura_bridge/task_spec.py` | constants | The declared task knowledge for `find_dice`: target category, hollow categories and cavities, class sizes, masses and frictions, the camera, the workspace window, the height of the full grid (`GRID_TOP_M`, 8.1 cm, above the tallest class, 7.19 cm), the bounds of TAMPURA's visibility region (`VISIBILITY_X_LOW`, `VISIBILITY_X_FAR_MARGIN`), the home configuration |
| `tampura_bridge/scoring.py` | `held_body`, `build_observation` | The terminal observation from physical readback: the body both finger pads hold, and the arm joints |
| `tampura_bridge/gate_hooks.py` | `install`, `GateConfig`, `GateViolation` | Runtime gate hooks. They wrap the pybullet calls that write world state or read ground truth, the camera, the motor commands and the planner call. A violation increments a counter, writes a ledger row and raises |
| `tampura_bridge/g13_runtime.py` | `check_arm_o`, `check_arm_t` | Per-run checks before TAMPURA's rollout: which schemas are registered, that no monkeypatch touches TAMPURA's classes, that loaded modules come from its checkout |
| `tampura_bridge/timed_policy.py` | `TampuraPolicyTimed` | Arm T's policy: TAMPURA's own, with `get_action` timed into a side log and one read of its final world after the rollout (`final_world.py`). `g13_runtime.py` accepts that one rollout body and no other |
| `tampura_bridge/final_world.py` | `record_after_rollout`, `read_world`, `FILE`, `PAD_GAP_MAX_M` | The standard success test read from arm T's live world once per episode, after its rollout: the target body attached, both finger pads within 5 mm of it, the arm joints at home. Written to `final_world.json` with the raw gaps and joint readings. A failed read never raises: it is recorded in the file, and `tools/gen_scene_eval.py` then keeps the episode as a non-success. Evaluation only: nothing it reads reaches TAMPURA's policy, belief or history |
| `tampura_bridge/camera_overlay.py` | `CameraObserver` | The observer behind `run tampura -Draw cameras`. It watches `pybullet.getCameraImage` and writes a picture (rgb, with depth and segmentation below) and a caption into a folder, which `tools/camera_view.ps1` shows in its own window; it also draws the camera's view volume as GUI debug lines. The bridge's only camera is the arm camera, whose pictures carry the name `wrist`; the observer's second name, `eye`, is for a render with the task's fixed-eye matrices, which a run with `--eye arm` does not make. It renders nothing, asks the simulator nothing and adds no body, so the run is the same with and without it. It installs after the gate hooks and is removed before them, and an error in the observer turns it off with one warning and never reaches the run |
| `tampura_bridge/gui_panes.py` | `show`, `hide` | Switches PyBullet's panel with the three camera panes on in TAMPURA's window of a GUI run, and off before the driver renders its final overview | [Scene Environment](Scene_Environment#gui-panes-in-each-mode) |
| `tampura_bridge/tests/` | pytest cases | The gate hooks, the scoring controls, the ledger reader, the checks of TAMPURA's code, the adopted episode, the shadow table range, the final-world read, the rollout pin and the `-Draw` options |
| `tools/bridge_gates.py` | `static`, `domain`, `ledger`, `tree`, `tdriver`, `all` | The gates that run outside the pipeline process: import-graph and source-scan checks (with the reviewed `tools/bridge_gates_allowlist.txt`), the domain and stream hash check (it regenerates the M8 and look domains and compares them with the files, and a run that loaded a look domain must have loaded the regenerated one, with the cells delta when its `episode` row names `grid_scope` `cells`), the run-ledger reader (which checks, besides the writes of sense and observe steps, that the regions a look names are the ones its `look_reveals` row logged, and the channel of a belief change, including the end of an M7 suspension), the check of TAMPURA's trees, and the check that arm T's driver matches `run_planner.py`. `BRIDGE_SCENE_MANIFEST` adds the generated scenes' seeds to the scene map |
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
| `tools/gen_bridge_domain.py` | CLI utility | Writes `pddl/domain_pddlstream_m8.pddl` from the live domain and M8's delta; with `--look` it writes `pddl/domain_pddlstream_look.pddl`, with `--look-centred` `pddl/domain_pddlstream_look_centred.pddl`, with `--look --pick-blockers` the look domain with the pick-blocker delta (`look_domain.PICKBLOCK_FILE`), with `--look --cells` the one of the grid of cells (`look_domain.CELLS_FILE`) and with `--lw1 literals` or `--lw1 fluents` the domain of that form of LW1's planning model (`lw1_domain.LW1_FILES`; refused together with `--pick-blockers`). `--check` reports a missing or stale file |
| `tools/eye_render_audit.py` | CLI utility | Runs one tabletop episode with `--look boxel --eye arm`, records every `getCameraImage` call (client, callers, whether the matrices are the wrist camera at its forward-kinematics pose) to `renders.tsv` and `summary.json`, and exits 1 when a render is not |
| `tools/cluster/` | Slurm scripts | Jobs for a Slurm cluster: setup of both arms, the bridge run, the campaign, acceptance runs, the slip and generated-scene evaluations, the timing check of the final-world read (`bf70_timing.sbatch`), the default-switch check on `find_dice` (`fd_defaults.sbatch`), TAMPURA on `class_uncertain` (`cu_eval.sbatch`) and the tabletop benchmark with its scene generation (`p6_tabletop.sbatch`, `p6_gen_scenes.sbatch`). `rusage_run.py` runs one command and records its wall time, CPU time, peak memory and file reads. `push_snapshot.ps1` uploads one commit as an immutable `git archive` snapshot; `prune_work.sh` keeps the cluster data under a size cap |

### TAMPURA on our Table

`tampura_on_sb/` runs TAMPURA's planner, its `find_dice` task model and `find_dice.yml` on the scene `run boxels` builds, so that the pipeline and the TAMPURA planner meet on the same table and the same seeds. The glue is data and a driver; TAMPURA's own tree is never edited and is imported from its own installed packages. Of the package, only `sb_scene.py` imports modules of this repository (`BoxelTestEnv`, `arm_eye`, `world_scenes`, `hide_from`), and only inside functions. Each deviation from `find_dice` as shipped is a named switch of `sb_env.py`; `--sb-setup c2` fixes all six at once, and a switch that contradicts the named set-up is refused.

| Module | Key Definitions | Purpose |
|--------|-----------------|---------|
| `tampura_on_sb/sb_scene.py` | `SHIFT`, `shifted` | The scene source: builds the `run boxels` scene of a seed in a throwaway `DIRECT` client as the pipeline has it at its first image (the arm at its start joints, 50 settle steps, the arm camera's view), reads the object names, centres, orientations, extents, colours, roles, the hidden set and the cameras, and disconnects. The scene is moved rigidly into TAMPURA's frame (`SHIFT`: +0.4 m in x, the table top to z = 0), because TAMPURA's belief grid is built from absolute numbers |
| `tampura_on_sb/box_models.py` | `GRASP_LIBRARIES`, `TILTS_DEG` | Our boxes as `find_dice` wants its objects: a mesh body whose folder holds a library of saved grasps in TAMPURA's JSON format, made with TAMPURA's own top-grasp generator. `top`: four grasps from above; `tilted`: those four and each turned about its pinch axis by the angles of `TILTS_DEG` (28 per box) |
| `tampura_on_sb/sb_robot.py` | `CAMERA_MODES` | TAMPURA's Panda (its URDF and `PandaRobot`) at our base pose, with one of three camera modes: `fixed` (every image from our env's fixed camera), `hand` (TAMPURA's own hand camera for every image, as `find_dice` runs) or `hand_looks` (our fixed camera at the home configuration, TAMPURA's hand camera at every other) |
| `tampura_on_sb/sb_env.py` | `SbFindDiceEnv` (task `find_dice_sb`), `CHOICES`, `DEFAULTS`, `SETUPS`, `resolve_setup` | `FindDiceEnv` with exactly the seam swapped: the scene data from `sb_scene`, the robot of `sb_robot`, the world of our table and boxes, and the record of the scene and grid. Every effect and execute function, the belief and the policy stay TAMPURA's. The six switches (default first): `sb_camera` (`fixed`, `hand`, `hand_looks`), `sb_hide_from` (`fixed`, `arm`), `sb_start` (`home`, `ours`: TAMPURA's arm starts at our arm's start joints), `sb_floor` (`table`, `clip`: the part of our table top inside TAMPURA's own table outline), `sb_goal` (`shipped`, `held`: the reward of `holding_die` alone) and `sb_grasps` (`top`, `tilted`). `sb_start ours` needs `sb_hide_from arm`. The set-up `c2` is `hand`, `arm`, `ours`, `clip`, `held`, `tilted` |
| `tampura_on_sb/run_planner.py` | | TAMPURA's driver, copied, plus the glue's flags (`--sb-seed`, `--sb-occluders`, `--sb-target`, `--sb-cache`, `--sb-setup` and one flag for each switch), a timer around `policy.get_action` and the episode record `tampura_on_sb_episode.json` (status, the switches, TAMPURA's reward, `world_held`, the actions, the looks, the planning and loop times). `--sb-target` names the object the pipeline drew for the seed |
| `tampura_on_sb/score.py` | | TAMPURA's reward and the world test (the target held at the end), and the times up to the first reward |
| `tampura_on_sb/batch.py`, `tampura_on_sb/analysis.py` | `main` | The harness and its tables: the arms of `--arms` per seed (default `S,T`: the pipeline as `run boxels` runs it, with the default discretization, and TAMPURA's planner; `U`, `G`, `C` and `V` are the pipeline on the uniform free-space grid, on the grid over the whole workspace, on the full grid of cells and as voxbox), `S` first because its console names the target, each episode under the pipeline lock; one result per seed and arm, the first attempt, so a crash, a hang or an episode over the cap counts as a failure of that arm; an interrupted episode gets its own row. A rerun skips every episode `results.jsonl` already holds. `--setup c2\|none` (default `c2`) |
| `tampura_on_sb/memguard.py` | | The harness's memory guard: `/proc` readers, the stop and flag decisions and one episode's `mem` record. Standard library only |
| `tampura_on_sb/watch.ps1`, `tampura_on_sb/README.md` | | One episode in a window for one seed, taking the pipeline lock, and the package's description |

### Wumpus World

`wumpus/` holds a 3-D Wumpus world: a PyBullet grid of cells with pits, wumpuses and a gold bar, a mobile Panda with a head camera, controllers (an explorer, LW1 and the pipeline's own arm) and the episode runner; the same files also hold a continuous version of the board without cells (`plane*.py`, `run_plane.py`). The world's hidden state is read only by the harness; a controller gets an env without `truth()`. [Wumpus World](Wumpus_World) describes the package in full.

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
| `wumpus/sb_domain.py`, `wumpus/sb_problem.py`, `wumpus/sb_driver.py` | `domain_text`, `InitWriter`, `run_sb` | The pipeline's own arm in the grid world: the determinise-and-replan loop with the belief class of the pipeline (`BeliefState`) and the planner call of `PDDLStreamPlanner.plan` (`run_sb(env, max_steps, narrate, arm, seed, source)`). The domain is the M8 domain (`pddl/domain_pddlstream_m8.pddl`, arm `k0`) or that text plus a declared delta, generated by anchored edits like the M8 file (`k0c`, `k1`, `k1d`: `pddl/domain_wumpus_k0c.pddl`, `domain_wumpus_k1.pddl`, `domain_wumpus_k1d.pddl`; `domain_text` refuses a stale file). The init writer declares the cells, their configurations, the motions between them and the sense views as static facts, so no stream is declared. The controller reaches the world only through `cells()`, `adjacent()`, `robot_cell()`, `perceive()`, `move()`, `grab()`, the registry and `show_knowledge()` |
| `wumpus/lw1_count.py`, `wumpus/lw1_told_one.pddl`, `wumpus/lw1_told_one_ac3.pddl` | | How LW1 is told the number of wumpuses: a counter ("at most k of these are true", a totalizer over the items) given as the sensing models of an action `count` that the robot executes once at the start, in the one form LW1's unit resolution takes. The two PDDL files are LW1's Wumpus domains for its two inference options (unit resolution and AC3) with one change: the wumpus is one multi-valued variable over the cells, so LW1 is told there is exactly one, and a percept covers the robot's box of neighbouring cells (`near`) while moves stay on `adj` |
| `wumpus/plane.py`, `wumpus/plane_view.py` | `PlaneWorld` | The continuous diagonal Wumpus as data (an n x n board of real coordinates, the rules, one episode, what the robot has sensed; no PyBullet and no planner) and its 3-D view in PyBullet, which draws the robot's knowledge only |
| `wumpus/plane_boxels.py`, `wumpus/plane_spots.py`, `wumpus/plane_lw1.py` | | The boxels of the continuous diagonal Wumpus (a box in which the percept model is the same at every inner point, made from what the problem declares and never from the hidden state) and the robot driven boxel by boxel; the free robot with a smell box around it; LW1 planning over those boxels with its own diagonal domain |
| `wumpus/plane_classic.py`, `wumpus/plane_classic_arms.py` | | The classic Wumpus world made continuous (no cells; wumpus, pit and gold are boxes as big as the robot, the robot senses only where it stands) and the planner arms on it: `ours` (the determinise-and-replan loop with the K1 domain, with the grid's init writer), `oursg` (the same planner on a fixed grid) and the LW1 forms, all over the same places and limits |
| `wumpus/plane_console.py`, `wumpus/plane_eval.py` | | The curated console of the continuous world (output only: it listens to the env, the planner call and the places offered) and the headless episodes of the planner arms (`--arm ours`, `oursg`, `lw1`, `lw1a` or `lw1p` on the classic world, the default; `ours` and `lw1` on the diagonal one): `one`, `run` (one process per episode, rows appended to `results.jsonl`, finished rows skipped) and `table` |
| `wumpus/run_wumpus.py` | `main` | One episode: `--size`, `--seed`, `--controller explore\|lw1`, `--source hidden\|random`, `--hidden-file`, `--vis`, `--save-dir`, `--max-steps`. Writes `episode.json` with every step, the outcome and the fields of `wumpus/incidents.py`. With `--continuous` the command line goes to `wumpus/run_plane.py` |
| `wumpus/run_plane.py` | `main` | The continuous Wumpus, watched or planned: `--world classic\|diagonal`, `--controller hand\|ours\|oursg\|lw1\|lw1a\|lw1p` (`hand`: keys, `--walk` or `--demo`; `ours`: the pipeline's planner over the boxels, K1 in the classic world and K1d in the diagonal one; `lw1`: LW1 over the same boxels; `lw1a`: LW1 alone on the fixed grid; `lw1p`: LW1 alone as published), `--merge on\|off` (merge the quiet unit squares into larger boxels), `--stench-rule edge\|radius`, `--state`, `--show-truth` (for the viewer only) and `--frames` for off-screen pictures |

### Doors

`doors/` holds the Doors world of LW1's benchmarks, without physics: an N x N grid (N odd) in which every even column has exactly one open cell, the door, and the robot senses one bit about the column to its right after each arrival. The world is read from LW1's own problem and hidden-state files.

| Module | Key Definitions | Purpose |
|--------|-----------------|---------|
| `doors/world.py` | `DoorsWorld`, `cell_name`, `cell_cr` | The world as data, read from LW1's `p.pddl` and hidden-state file: cells `p<col>-<row>`, the start, the goal, the open columns and the door of each even column |
| `doors/gridenv.py` | `DoorsEnv` | What a controller may call: `cells()`, `adjacent()`, `robot_cell()`, `goal_cell()`, `open_columns()` (the columns without a door, part of the problem), `perceive()` (one bit about the column to the right) and `move(cell)`. A move into a closed cell is refused and still counted as an action. No `truth()` reaches a controller |
| `doors/sb_doors.py` | `run_sb_doors`, `solve` | The pipeline's arm on Doors: one `BeliefState` per door column, optimistic planning (a door cell is passable unless the belief has ruled it out) with one PDDLStream call per plan, the move and then the arrival's percept, and a new plan when the belief rules out a cell the plan enters or a move is refused |
| `doors/run_doors.py`, `doors/sb_batch.sh` | `main` | The arm on LW1's hidden states, one process per call and resumable (`--size`, `--ids`, `--out`): one row per state in `results.jsonl` with the outcome, the actions, the planner calls, the planning time and the peak memory |
| `doors/show_doors.py`, `doors/view.py`, `doors/console_words.py` | `DoorsView`, `DoorsTask` | Watching one state: the curated console of the pipeline with the grid under every percept (`--view smart\|grid`), the 3-D picture in a window or off screen (`--vis 1`, `--paint-frames DIR`; display only) and the words of the console for this world. `--system sb\|lw1` |

### Launcher and Run Tools

| File | Purpose |
|------|---------|
| `run.ps1` | One-word launcher in PowerShell, starting the run in WSL. `run tampura` runs the bridge episode on `find_dice` in the GUI; `run boxels` (also the word `run` alone) runs the pipeline's own `random-pairs` holding scene with the same console and planner, with the look from a boxel, the arm camera, interior regions on and the targets hidden from the arm camera's start view (`--look boxel --eye arm --interior-regions on --hide-from arm`); `run wumpus` runs the 3-D Wumpus world with the explore controller (`-Size`, default 5); `run doors` runs LW1's Doors benchmark, our arm step by step in the console and a 3-D window (`-Size` 5 to 19; without `-Seed` a hidden state from 1 to 10 is drawn; `-Args '--system lw1'` shows LW1 on the same state). Options include `-Seed` (one seed or a list, run in sequence; without it every target draws a seed at random and prints it: 0 to 999, or with `-Gen` one of the generated scenes, 100 to 339), `-Headless`, `-Gen` (a scene from TAMPURA's generator), `-Draw` (`boxels`, `cameras` or both, for `run tampura`, `none` for nothing; `cameras` opens the window of `tools/camera_view.ps1`), `-Scene`, `-Goal`, `-Occluders` (a count or a range such as `1-4`; empty: `random-pairs` draws a count from 1 to 4 per instance), `-Look` (`boxel`, `centred` or `on`: the look action; a run always has a look), `-Eye` (`arm`, or `fixed` for `run boxels`: the table's fixed camera as the only camera, with the targets hidden from it and `--hide-from fixed`; `run tampura` takes the arm camera only), `-Layout` (for `run boxels`: the block layout `uniform`, `damage`, `middle`, `mustmove_arm` or `mustmove_fixed`; the last two are the families of `world/mustmove_scenes.py`), `-Tilt` (the arm camera's start view in degrees below the horizon, -10 to 90, 30 without it), `-Squeeze`, `-Screenshots`, `-Music`, `-Sfx`, `-Voice`, `-NoPage`, `-LoosePage` (the page beside the window of `run boxels` and `run tampura`), `-Args` (more pipeline flags as one quoted string) and `-DryRun`. `run ps` lists the pipeline processes and the jobs holding the pipeline lock, `run kill` ends the ones `run` started and `run help` prints the usage. Every run takes that lock (a `flock` in WSL) and waits while another episode holds it, because two runs race on PDDLStream's `temp/` directory; it refuses to start while a run that `run` started is still going. It runs the pipeline as a child process and ends it when the GUI window is closed; Ctrl-C ends it at once through the console's SIGINT handling. Two pointer scripts in `~/.local/bin` (`run`, `boxels`) call it from any directory |
| `run.sh` | The same launcher in bash for Linux without Windows (`./run.sh boxels`, `tampura`, `wumpus`, `doors`, `ps`, `kill`, `help`), with `SB_PYTHON`, `SB_TAMPURA` and `SB_LOCK` for its paths. Its flags are case-blind and take one or two dashes, so `run.ps1`'s spellings of the flags the two share work too (`-Seed`, `-Headless`, `-Gen`, `-Scene`, `-Goal`, `-Occluders`, `-Look`, `-Eye`, `-Size`, `-Squeeze`, `-Screenshots`, `-Draw`, `-Music`, `-Sfx`, `-Voice`, `-Args`, `-DryRun`). It has no `-Tilt`, `-Layout`, `-NoPage` or `-LoosePage`: the tilt is the pipeline's own `--eye-start-tilt` and the layout the environment variable `SB_BLOCK_LAYOUT`. A flag it does not know goes to the pipeline as it is. It does not open the page or the camera window (`--gui-page on` makes the run print the page's address) |
| `scripts/setup.sh` | One-step setup, idempotent: the Python environment (`.venv`, from `pyproject.toml` and `uv.lock` through `uv`) and PDDLStream with FastDownward at a pinned revision; with `--tampura` also TAMPURA and its `find_dice` environment, and the declared copy of `tampura_environments/__init__.py` from `tampura_bridge/patches/`. `SB_DEPS_DIR`, `SB_TAMPURA` and `UV_PROJECT_ENVIRONMENT` set where things go |
| `tools/page_dock.ps1`, `tools/page_dock.cs` | Started by a window run of `run boxels` or `run tampura`: holds the browser page against the simulator's window and, for `run boxels`, puts that window into its part of the screen |
| `tools/run_procs.sh` | `list`, `busy`, `ps`, `kill` and `kill-mine` for pipeline processes (the pipeline, the bridge driver, arm T's runner, the Wumpus runner, the Doors viewer and the draw-equivalence harness), behind `run ps`, the launcher's refusal and `run kill`. A process whose GUI window was closed spins in PyBullet's client at full CPU; `list` flags it as `window closed` |
| `tools/watch.ps1`, `tools/watch_carry.ps1` | Watch a `find_dice` seed (or the pipeline's own scene with `-Ours`) in the GUI (`-Squeeze` and `-LightGrip` set the pick squeeze, `-Screenshots` saves the eye images; `-ReturnHome` turns the over-region fold off, which on `find_dice` changes nothing under the look; `-Before` also drops the search settings, for A/B watching), and watch a pinched body carried home with the hold detector's verdict beside its true position |
| `tools/camera_view.ps1` | The window of `run tampura -Draw cameras`: it reads the folder that `tampura_bridge/camera_overlay.py` writes and shows what the arm camera saw at its latest render (rgb, depth, segmentation), live. It only reads, runs at low priority and closes 20 s after the run has ended |
| `tools/console_speaker.ps1` | The Windows side of the console's sound: loops the music, plays the effects and speaks on request |
| `tools/sprite_tool.py`, `tools/sprites/` | The sprite sources (21 text files, one per sprite) and the tool that validates a sprite and assembles `console/console_art.py` |
| `tools/boxels.ico`, `tools/boxels_icon.png` | The launcher's desktop icon |
| `tools/readable/` | Checks that a change to the code keeps what a run does: a checker that a function put in another file or cut into parts keeps its tokens (`move_check.py`), stored reference outputs of functions on fixed inputs (`pin_outputs.py`), a recorder and replayer of whole headless episodes with the tapes they replay (`record_episode.py`, `scripted_tapes.py`), a replay of a recorded run through the console (`console_replay.py`) and the runner of paired evaluation sets (`paired_sets.py`); the recorder's episodes name the look and the arm camera on their command (`--look boxel --eye arm`), and the paired sets name the paper's setup; see its `README.md` |
| `tools/eye.py` | Queries a run's `eye.jsonl` by snapshot index, plan, simulation step, time or tag, and re-renders the snapshot with its ASCII camera view and the planner's init facts |
| `tools/prune_runs.ps1`, `tools/prune_runs.py`, `tools/prune_screenshots.ps1` | Retention. With `-Apply` (a dry run without it), run directories are compacted after a day and deleted after two weeks, and simulation screenshots are deleted after a week; each script is written to be run by a daily scheduled task, which the repository does not set up. A run directory that holds a git-tracked file is never touched. `prune_runs.py` keeps the newest runs per week |
| `tools/_run_in_wsl.sh` | Runs a Python script inside the WSL virtual environment from PowerShell |

### PDDL Files

| File | Purpose | Documented In |
|------|---------|---------------|
| `pddl/domain_pddlstream.pddl` | TAMP domain: `sense`, `move`, `pick`, `place`, `place_hiding`, `stack` actions; derived visibility predicates; action costs (`place_hiding` 2, `stack` 3, the others 1). The domain a run loads is chosen from the switches by `look_domain.domain_file` (the boxel look by default) | [PDDL Domain Reference](PDDL_Domain_Reference) |
| `pddl/domain_pddlstream_m8.pddl` | Generated by `tools/gen_bridge_domain.py` from the file above plus M8's delta: `sense` takes a view configuration, `pick`, `place`, `place_hiding` and `stack` require `obj_pose_known`, plus an `observe` action. Do not edit | [PDDL Domain Reference](PDDL_Domain_Reference) |
| `pddl/domain_pddlstream_look.pddl`, `pddl/domain_pddlstream_look_centred.pddl` | Generated by `tools/gen_bridge_domain.py --look` and `--look-centred` (`planning/look_domain.py`) from the M8 domain: the `look` action replaces `sense` and `observe` (the boxel look adds the derived predicates `look_clear` and `look_blocked`; the centred look takes `look(?o ?h ?q)`). Do not edit | [PDDL Domain Reference](PDDL_Domain_Reference) |
| `pddl/domain_pddlstream_look_pickblock.pddl`, `pddl/domain_pddlstream_look_cells.pddl` | Generated by `tools/gen_bridge_domain.py --look --pick-blockers` and `--look --cells` from the boxel look domain: the first adds the derived predicate `pick_blocked` (`--pick-blockers on`, `planning/pick_domain.py`, `planning/pick_blockers.py`), the second the delta of the grid of cells, with the derived predicates `cell_taken` and `place_blocked` (`--grid-scope cells`, `planning/cells_domain.py`). Do not edit | [PDDL Domain Reference](PDDL_Domain_Reference) |
| `pddl/domain_pddlstream_look_lw1_literals.pddl`, `pddl/domain_pddlstream_look_lw1_fluents.pddl` | Generated by `tools/gen_bridge_domain.py --lw1 literals` and `--lw1 fluents` (`planning/lw1_domain.py`): LW1's planning model on the boxel look, with the actions `look`, `look_none` and two deduction actions (`deduce_at_by_elimination`, `deduce_not_elsewhere`) beside `move`, `pick`, `place`, `place_hiding` and `stack`. Do not edit | [PDDL Domain Reference](PDDL_Domain_Reference) |
| `pddl/domain_wumpus_k0c.pddl`, `pddl/domain_wumpus_k1.pddl`, `pddl/domain_wumpus_k1d.pddl` | The domains of the pipeline's arms in the grid Wumpus world: the M8 domain plus a declared delta (`wumpus/sb_domain.py`). `k1` and `k1d` add the derived predicates `cleared_pit`, `cleared_wumpus` and `safe` | [PDDL Domain Reference](PDDL_Domain_Reference) |
| `pddl/stream.pddl` | Stream declarations: `sample-grasp`, `plan-motion`, `compute-kin`, `compute-stack-kin`. Every run reads this file | [PDDL Domain Reference](PDDL_Domain_Reference) |
| `problem_debug.pddl` | Not in the repository: generated at run time. Debug export of the static init state, written to the run directory (the temp directory without a run logger) and copied there as `problem_initial.pddl`. The default path of `export_problem_pddl`, `pddl/problem_debug.pddl`, is git-ignored | [Planning System](Planning_System) |

### Data and Documentation Files

| File | Purpose |
|------|---------|
| `boxel_data.json` | Generated boxel registry, written to the working directory at each run (git-ignored). A copy goes into the run directory |
| `evaluation/eval_corpus.json` | Pre-vetted random-seed corpus for evaluation (192 seeds) |
| `evaluation/eval_corpus_2026-05-15.json` | The corpus of 2026-05-15 (202 seeds) |
| `pyproject.toml`, `uv.lock` | The Python dependencies (numpy below 2, pybullet, matplotlib, pillow, scipy and Open3D for the own segmentation; pytest in the `dev` group; TAMPURA, imageio and torch in the `tampura` group) for Python 3.11, installed by `uv` through `scripts/setup.sh`. PDDLStream is a separate checkout that `scripts/setup.sh` makes and links as `pddlstream_lib` |
| `evaluation/EVAL_SUMMARY.md` | Narrative and plot catalogue of the `sweep_anytime` evaluation |
| `eval_results/` | The result folders of the evaluation sweeps (`sweep_<timestamp>_<scene>` with their `aggregated.csv`, summaries and figures) |
| `world/mustmove_instances.json` | The instance lists of the block layouts `mustmove_arm` and `mustmove_fixed` (`world/mustmove_scenes.py`) |
| `README.md` | Quick start and command-line flags |
| `.gitattributes` | Keeps `*.sh` and `*.sbatch` at LF in every checkout, because they run under WSL bash and on the cluster |

### Run Directory

Every run writes a directory `logs/run_<timestamp>/` (git-ignored). Bridge runs write their run directory under `ours/` in TAMPURA's save directory, next to `bridge_episode.json`. A Wumpus episode writes `episode.json` into its `--save-dir`.

| File | Written by | Content |
|------|-----------|---------|
| `run_<timestamp>.log` | `console/run_logger.py` | The full log: the stdout tee and logging at DEBUG level |
| `console_debug.log` | `console/console_ui.py` | At the `smart` level, the raw stdout and stderr of the whole process |
| `ledger.jsonl` | `console/run_logger.py` | The run ledger, an append-only event stream: every `plan()` result, every dispatched step and how it ended, look results (with the regions each look revealed), the `lw1_init` and `lw1_look_none` rows of a run with `--lw1`, sense and observe results of runs that have them, the commanded place target, and one provenance row per belief change of a shadow fragment. `tools/bridge_gates.py` reads the file; the console is handed each row as it is written |
| `timing_summary.json` | `report_run_outcome` | Outcome, exit reason, plan counts and times, boxel and init-fact counts, integrity events, the look count and per-plan look facts, the M7 suspensions, `own_segmentation` (the mode of the images, `own` or `oracle (env opts out)`, the depth noise and the segmentation counts), `truth_reads` (the simulator-truth reads by label, `{'mode': 'off'}` when the tripwire did not run) and voxbox's merge times beside the planning times (`total_merge_time_s`, `per_call_merge_time_s`) |
| `boxel_data.json`, `problem_debug.pddl`, `problem_initial.pddl` | `world/boxel_data.py`, `planning/pddlstream_planner.py`; `RunLogger.save_artefact` copies | The initial registry and the static init state of the first problem |
| `telemetry.log`, `telemetry.jsonl` | `console/telemetry.py` | The frame-level world telemetry |
| `world_counts.json` | `console/telemetry.py` | The run's drop and collision events, rewritten at every counted event so that a run ended at its wall-clock cap keeps its counts. Written by the recorder and by the counts mode; in counts mode it is the only telemetry file |
| `eye.log`, `eye.jsonl` | `world/world_eye.py` | The world-eye snapshots (with `eye_<k>_camera.png` and `eye_<k>_gui.png` only under `--save-screenshots on`) |

### Records outside the repository

Some files that this wiki names are local records that the repository does not contain: the evidence of earlier measurements and the run folders of the launcher (`run tampura`, `run wumpus` and `run doors` write theirs into a git-ignored folder of the checkout). They are kept on the machine that made them and are not part of a fresh checkout.

LW1 is not part of the repository either. The LW1 arms (`wumpus/lw1_driver.py`, `wumpus/plane_lw1.py`, `wumpus/plane_classic_arms.py`, `doors/show_doors.py --system lw1`) start its binaries, and Doors and the classic continuous Wumpus read its benchmark files (the problems and hidden states); both are looked for under `/root/lw1-work`, a path written in those modules, and `scripts/setup.sh` does not fetch them. The cell Wumpus with the explore controller and a random world, and the diagonal continuous board, need none of it.

---

## File Structure

The wiki pages (**this documentation**) live in a **separate** wiki Git repository, cloned adjacent to the code repo as `../pybullet.wiki/`, not inside the code repository. PDDLStream is a separate checkout that `scripts/setup.sh` makes and links as `pddlstream_lib/` inside the code repository (a sibling `../pddlstream_lib/` is used when that link is absent, and `PDDLSTREAM_PATH` overrides both). The pipeline runs on Linux: on a plain Linux machine through `run.sh`, or in WSL, where the PowerShell scripts start it from Windows.

```
semantic-boxels/                    # The code repository
├── test_full_pipeline.py           # Main entry point: main() and its stage functions
├── pipeline_args.py                # The command line and its post-parse rules
├── episode_state.py                # EpisodeState, EpisodeOptions
├── run.ps1                         # One-word launcher on Windows: run tampura / boxels / wumpus / doors (starts the run in WSL)
├── run.sh                          # The same launcher in bash, for Linux without Windows
├── pyproject.toml, uv.lock         # Python dependencies (uv)
├── scripts/
│   └── setup.sh                    # One-step setup: environment, PDDLStream, with --tampura also TAMPURA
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
│   ├── uniform_grid.py             # The full grid of cells (--baseline uniform), also the cells under voxbox
│   ├── voxbox.py                   # --grid-merge on: the cells merged into boxels before every plan
│   ├── reboxelize.py               # Between-replan free-space refresh
│   ├── interior_regions.py         # --interior-regions: the hiding region under a cover
│   ├── hide_from.py                # --hide-from: which camera the targets hide from
│   ├── mustmove_scenes.py          # The block layouts mustmove_arm and mustmove_fixed
│   ├── mustmove_instances.json     # Their instance lists
│   ├── own_eye.py                  # The label image of the own segmentation
│   ├── world_counts.py             # Drop and collision fields of every episode record
│   └── world_eye.py                # World/belief/camera snapshots (observer)
├── sensing/                        # Perception, the cameras and the belief
│   ├── perception.py               # Render-based detection, sense ray grid (pure numpy)
│   ├── own_segmentation.py         # The robot's own segmentation: clusters, table plane, association by model
│   ├── belief.py                   # BeliefState
│   ├── pose_belief.py              # Pose belief of M8/M9, the model-tweak switches
│   ├── observe_views.py            # M8 observation configurations, wrist-camera render
│   ├── look_views.py               # Look configurations and the facts of a boxel look
│   ├── look_action.py              # The Python of the look action and its contract with the PDDL
│   ├── lw1_look_spec.py            # The look contract of the --lw1 forms
│   ├── start_tilt.py               # --eye-start-tilt: the arm camera's start view
│   └── arm_eye.py                  # --eye arm: the arm camera as the overview camera
├── planning/                       # The planner, the streams and the generated domains
│   ├── pddlstream_planner.py       # PDDLStream planner integration
│   ├── streams.py                  # PDDLStream streams; RobotConfig, Trajectory, Grasp
│   ├── planner_setup.py            # Planner stages: belief and planner, initial problem export, observe views
│   ├── episode_goals.py            # goal_satisfied, build_stack_goal
│   ├── m8_domain.py                # M8's domain delta and its generator
│   ├── look_domain.py              # The look-mode domains (boxel look, object-centred look) and their generator
│   ├── cells_domain.py             # The domain delta of the grid of cells (--grid-scope cells)
│   ├── pick_domain.py              # The pick-blocker domain delta (--pick-blockers on)
│   ├── pick_blockers.py            # The pick-blocker facts
│   ├── lw1_domain.py               # The LW1 forms of the look domain (--lw1)
│   ├── lw1_init.py                 # The knowledge closure of the --lw1 init
│   └── ff_seam.py                  # --task-search: FF as the classical planner inside PDDLStream
├── acting/                         # Execution on the robot
│   ├── execution.py                # Action primitives, sensing, world-integrity monitor
│   ├── execution_hand.py           # The robot's hand: contacts and joint readback
│   ├── execution_render.py         # What one render says about one body
│   ├── lw1_steps.py                # The two deduction steps and look_none of --lw1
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
│   ├── shadow_report.py            # The lines of the run log about the shadows' changes
│   ├── truth_tripwire.py           # --truth-tripwire: counts the reads of simulator truth by label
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
├── docs/                           # Project notes
├── pddl/
│   ├── domain_pddlstream.pddl      # TAMP domain
│   ├── domain_pddlstream_m8.pddl   # Generated: the domain plus M8's delta
│   ├── domain_pddlstream_look.pddl          # Generated: the boxel look domain
│   ├── domain_pddlstream_look_centred.pddl  # Generated: the object-centred look domain
│   ├── domain_pddlstream_look_pickblock.pddl  # Generated: the boxel look with the pick-blocker delta
│   ├── domain_pddlstream_look_cells.pddl    # Generated: the boxel look with the delta of the grid of cells
│   ├── domain_pddlstream_look_lw1_literals.pddl  # Generated: LW1's planning model, knowledge literals
│   ├── domain_pddlstream_look_lw1_fluents.pddl   # Generated: LW1's planning model, two fluents
│   ├── domain_wumpus_k0c.pddl, domain_wumpus_k1.pddl, domain_wumpus_k1d.pddl  # Generated: the arms of the grid Wumpus world
│   └── stream.pddl                 # Stream declarations (4 streams)
├── tampura_bridge/                 # The pipeline inside TAMPURA's find_dice
│   ├── run_bridge_on_finddice.py   # Arm O driver
│   ├── bridge_page.py              # --gui-page on: the page beside TAMPURA's window
│   ├── patches/                    # The declared copy of tampura_environments/__init__.py
│   ├── policy.py                   # boxel_episode schema and policy
│   ├── env_adapter.py              # BoxelTestEnv over TAMPURA's executing world
│   ├── task_spec.py                # Declared task knowledge
│   ├── scoring.py                  # Terminal observation from readback
│   ├── gate_hooks.py               # Runtime gate hooks
│   ├── g13_runtime.py              # Per-run checks of TAMPURA's code
│   ├── gen_scenes/find_dice/       # Scenes from TAMPURA's generator (240 files, seeds 100 to 339) and manifest.json
│   ├── timed_policy.py             # Arm T's timed policy
│   ├── final_world.py              # Arm T's final world read for the standard success test
│   ├── camera_overlay.py           # -Draw cameras: pictures of what the arm camera saw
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
│   ├── sb_domain.py, sb_problem.py, sb_driver.py   # The pipeline's own arm in the grid world
│   ├── lw1_count.py                # How LW1 is told the number of wumpuses
│   ├── lw1_told_one.pddl, lw1_told_one_ac3.pddl    # LW1's Wumpus domains with the count told
│   ├── plane.py, plane_view.py     # The continuous diagonal Wumpus: world data and 3-D view
│   ├── plane_boxels.py, plane_spots.py, plane_lw1.py   # Its boxels, the free robot, LW1 over the boxels
│   ├── plane_classic.py, plane_classic_arms.py     # The classic Wumpus made continuous, and the planner arms on it
│   ├── plane_console.py, plane_eval.py             # Its console, and headless episodes of the arms
│   ├── run_plane.py                # The continuous Wumpus, watched or planned (run_wumpus.py --continuous)
│   └── run_wumpus.py               # One episode (--controller explore | lw1)
├── doors/                          # LW1's Doors world without physics, and our arm on it
│   ├── world.py, gridenv.py        # The world from LW1's files, and what a controller may call
│   ├── sb_doors.py                 # The pipeline's arm on Doors
│   ├── run_doors.py, sb_batch.sh   # Episodes on LW1's hidden states
│   └── show_doors.py, view.py, console_words.py    # Watching one state: console and 3-D view
├── tampura_on_sb/                  # TAMPURA's planner on our table (see TAMPURA on our Table)
│   ├── sb_scene.py, box_models.py, sb_robot.py, sb_env.py   # Our scene, boxes and robot as find_dice_sb
│   ├── run_planner.py, score.py    # TAMPURA's driver with a timer, and the record
│   └── batch.py, analysis.py, memguard.py, watch.ps1        # The harness, its tables and the memory guard
├── tests/                          # pytest cases: pose belief and writers, M8 observe, M9 grasp, the slip fixes, the launchers, the draw tools,
│                                   #   the kin stream's contact pose, sense over a region, eye images, world counts, the Wumpus world,
│                                   #   the camera overlay, the look action and its views, the arm camera, interior regions,
│                                   #   the evaluation tools, the own segmentation, the grid of cells and voxbox, the LW1 forms,
│                                   #   the TAMPURA-on-our-table harness, ...
├── tools/
│   ├── bridge_gates.py             # The bridge's gates (static, domain, ledger, tree, T driver)
│   ├── bridge_gates_allowlist.txt  # Reviewed allowlist for the static gates
│   ├── _bridge_campaign.py         # Campaign harness (both arms, seeds 0 to 19)
│   ├── _bridge_report.py           # Campaign report
│   ├── run_tampura_timed.py        # Arm T driver
│   ├── tampura_sweep_cluster.py    # Headless multi-seed sweep of TAMPURA
│   ├── gen_bridge_domain.py        # Writes pddl/domain_pddlstream_m8.pddl (--look, --look-centred, --look --pick-blockers, --look --cells, --lw1: the other generated domains)
│   ├── eye_render_audit.py         # Checks that every render of an --eye arm episode is the wrist camera
│   ├── lw1_metrics.py              # Metrics of a run with --lw1
│   ├── segfix_quality.py           # The own segmentation against the simulator's id mask
│   ├── render_boxelization_schematic.py, render_boxelization_3d.py   # The six-panel discretization figure, 2-D and 3-D
│   ├── cluster/                    # Slurm scripts, snapshot upload, cluster data cap, rusage_run.py, cu_t.py, p6_run.py
│   ├── slip_eval.py, slip_check.sh # Die-slip fixes: evaluation and per-checkout checks
│   ├── fd_defaults_table.py        # Table of the find_dice check of the candidate defaults
│   ├── cu_eval.py                  # TAMPURA on its class_uncertain task (arm T)
│   ├── memwatch.py                 # Memory readings and limits for the harnesses
│   ├── p6_slots.py, p6_report.py, p6_smoke_check.py, p6_merge_scenes.py   # Tabletop benchmark: slots, report, smoke, scene merge
│   ├── p6_view.py, p6_view.ps1     # Prints the GUI commands for watching a comparison
│   ├── camera_view.ps1             # Window of run tampura -Draw cameras
│   ├── page_dock.ps1, page_dock.cs # Holds the browser page against the simulator's window (a window run of run boxels or run tampura)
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

PDDLStream's stream abstraction bridges symbolic planning and geometric reasoning. Four streams (`sample-grasp`, `plan-motion`, `compute-kin`, `compute-stack-kin`) lazily generate geometric solutions (grasp poses, IK configurations, collision-free trajectories) on demand during symbolic search. **Placement fitness** `(boxel_fits ?o ?b)` is **not** a stream: valid pairs are precomputed once per problem in `_build_init()` (see [PDDL Domain Reference](PDDL_Domain_Reference)). The look facts are static init facts in the same way, so FastDownward sees them at once and no stream binding has to stand by (in the M8 domain, without a look, the observation configurations and the over-region sense facts are too); so are the facts of the grid of cells (`planning/cells_domain.py`), the pick-blocker facts (`planning/pick_blockers.py`) and the knowledge closure of `--lw1` (`planning/lw1_init.py`). The search itself runs in FastDownward unless `--task-search` puts FF in its place (`planning/ff_seam.py`).

### 3. Optimistic Planning with Reactive Replanning

The planner assumes the next look will find the target (optimistic). When execution reveals otherwise, the belief state is updated, newly seen bodies are registered, the free-space partition is re-boxelized if the registry is dirty (with `--grid-merge on` the cells are merged again before every plan), and the planner is called again. Regions observed empty, and regions parked after repeated blocked looks, enter the next problem as already known, so the planner does not search them again. A run with `--pick-blockers on` that gets no plan cuts the free space again with a shuffled merge before it gives up (`dead_end_reboxelize`). The loop ends when the goal holds, when no region is left to search, when a bounded give-up rule fires (repeated blocked senses, failed picks, objects lost in transit, failed stacks), when the planner returns no plan, or when the caller's wall-clock budget runs out. See [Design Decisions](Design_Decisions) for the full justification.

### 4. Derived Predicates for Automatic Visibility

Rather than manually tracking which shadows are visible after each object relocation, the boxel look domain uses derived predicates (`look_blocked`, `look_clear`) that are recomputed from the `obj_at_boxel` positions and the static `blocks_look_at` facts: moving a body that hides a view clears that view, so no explicit visibility bookkeeping is needed. The live and M8 domains do the same for `sense` with `blocks_view`, `view_blocked` and `view_clear`; the centred look domain has no derived predicate.

### 5. Dual PyBullet Clients

`BoxelTestEnv` maintains two PyBullet connections: the GUI/`DIRECT` client for execution and rendering, and a separate `DIRECT` `plan_client_id` mirror for planning-time collision checks. This keeps the GUI window interactive during long `planner.plan()` calls. Before every plan, `sync_to_plan_client(registry=...)` poses the plan client from the belief: the robot from its joint states, the plane, table and tray from their fixed poses, every other body at the centre of its registry boxel, and a body without a boxel (a hidden target) parked below the table.

### 6. Planning on the Belief, Not on the Simulator

Hidden objects never enter the planner's world. Detection comes from the rendered observation, segmented by the robot's own segmentation (`sensing/own_segmentation.py`: clusters of the depth image, the table plane, association by model), not by the simulator's id mask; only an environment that opts out of it, the bridge on `find_dice`, keeps the simulator's mask. `generate_boxels` builds boxels only for detected objects, a look is judged on one render of the run's camera, the world-integrity check decides from perception only, and the plan client is posed from the registry. The simulator's true poses are read only outside the perception and planning path: by the harness (scene set-up, the hidden/visible split that picks the target, goal verification), by the write-only observers, and by the execution servo while an action runs. `--truth-tripwire count` counts every read of the executing world's true state by label into the run record (`truth_reads`), and `strict` ends the run when code that is not declared simulator side reads it (`console/truth_tripwire.py`).

### 7. Write-Only Observers

The run ledger, the world telemetry, the world eye, the shadow report, the truth tripwire and the curated console record state and write files or terminal lines. None of them returns a value to the pipeline, and none feeds the registry, the belief or the planner.

### 8. Declared Domain Deltas

The domain the planner reads is either the live file `pddl/domain_pddlstream.pddl`, byte for byte (M8 off), or a generated file that is the live text plus a declared delta (`planning/m8_domain.py`, written by `tools/gen_bridge_domain.py`). With the look, which every command line has, it is a look domain: the same text with the look delta applied on top of M8's (`planning/look_domain.py`, `tools/gen_bridge_domain.py --look` or `--look-centred`), with further declared deltas for the pick blockers (`--look --pick-blockers`), for the grid of cells (`--look --cells`) and for LW1's planning model (`--lw1 literals` or `--lw1 fluents`, `planning/lw1_domain.py`). `m8_domain.domain_file`, `look_domain.domain_file` and `lw1_domain.lw1_domain_file` refuse a missing or stale generated file, and the run ledger records the hashes of the domain and stream files that were loaded. The Wumpus arms follow the same pattern (`wumpus/sb_domain.py`).

### 9. One Pipeline in Two Worlds

`BoxelTestEnv(adopt_client=...)` wraps an existing physics world without resetting it; a subclass registers the bodies and the plan twin is built beside it. The bridge uses this to run `main()` inside TAMPURA's executing world, with TAMPURA's rollout, belief update and reward untouched and runtime gate hooks that raise when a wrapped call writes task-body or robot state outside the executor, or reads a body the belief does not hold. The other direction is `tampura_on_sb/`: TAMPURA's planner and task model run on the scene that `run boxels` builds, each deviation from `find_dice` a named switch of the glue, with TAMPURA's own tree untouched.

---

**See Also:**
- [Core Data Structures](Core_Data_Structures): The types that flow through this architecture.
- [Execution Pipeline](Execution_Pipeline): A concrete walkthrough of the full pipeline.
- [Evaluation Framework](Evaluation_Framework): The offline tooling layered on top of the pipeline.
- [Design Decisions](Design_Decisions): Why the architecture is shaped this way.

---

[Back to Home](Home)
