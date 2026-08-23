[Back to Home](Home)

# Architecture Overview

## Overview

This page provides a bird's-eye view of the Semantic Boxels system architecture. It shows the module dependency hierarchy, the end-to-end data flow from camera observation through planning to execution, and a summary of every active module in the codebase. For detailed documentation of individual modules, follow the links to the respective pages.

---

## Module Dependency Diagram

The following diagram shows the import relationships between active Python modules, grouped by layer. Arrows point from the importing module to the imported module.

```mermaid
graph TD
    subgraph core["Core types"]
        boxel_types["boxel_types.py"]
        boxel_data["boxel_data.py"]
    end
    subgraph spatial["Perception & spatial reasoning"]
        boxel_env["boxel_env.py"]
        shadow_calculator["shadow_calculator.py"]
        free_space["free_space.py"]
        cell_merger["cell_merger.py"]
        uniform_grid["uniform_grid.py"]
        reboxelize["reboxelize.py"]
        visualization["visualization.py"]
    end
    subgraph planning["Planning"]
        pddlstream_planner["pddlstream_planner.py"]
        streams["streams.py"]
        robot_utils["robot_utils.py"]
    end
    subgraph exec["Execution & orchestration"]
        test_full_pipeline["test_full_pipeline.py"]
        execution["execution.py"]
        belief["belief.py"]
        run_logger["run_logger.py"]
        smart_filter["smart_filter.py"]
    end
    subgraph eval["Evaluation (offline)"]
        eval_runner["eval_runner.py"]
        eval_plotter["eval_plotter.py"]
        collect_eval_corpus["collect_eval_corpus.py"]
    end

    boxel_env --> boxel_types
    boxel_env --> boxel_data
    boxel_env --> shadow_calculator
    boxel_env --> free_space
    boxel_env --> uniform_grid
    boxel_env --> visualization
    shadow_calculator --> boxel_data
    free_space --> boxel_data
    cell_merger --> boxel_data
    uniform_grid --> boxel_data
    reboxelize --> boxel_data
    reboxelize --> cell_merger
    visualization --> boxel_data
    streams --> boxel_data
    streams --> robot_utils
    pddlstream_planner --> streams
    pddlstream_planner --> robot_utils
    execution --> reboxelize
    execution --> streams
    execution --> robot_utils
    run_logger --> smart_filter
    test_full_pipeline --> boxel_env
    test_full_pipeline --> pddlstream_planner
    test_full_pipeline --> execution
    test_full_pipeline --> belief
    test_full_pipeline --> run_logger
    collect_eval_corpus --> boxel_env
    eval_runner -. subprocess .-> test_full_pipeline
    eval_plotter -. reads CSV .-> eval_runner
```

`boxel_data.py` is the central hub -- it is imported by nearly every module and is the **sole boxel representation** since audit #35 removed the older `Boxel` class. The evaluation tools are offline: `eval_runner.py` spawns `test_full_pipeline.py` as a subprocess per cell (it does not import it), and `eval_plotter.py` consumes the resulting CSV.

---

## Data Flow

The system processes data through a linear pipeline with a replanning feedback loop. Each stage transforms the world state into progressively more abstract representations until the planner can reason symbolically.

```mermaid
flowchart TD
    A["1. PyBullet Scene Setup"] --> B["2. Camera Observation"]
    B --> C["3. Oracle Object Detection"]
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
    L --> M{"13. Sensing Outcome?"}
    M -->|"found_target"| N["14. Pick / Stack Target -- Done"]
    M -->|"clear_but_empty"| O["15. Update Belief + Re-boxelize"]
    M -->|"still_blocked"| O
    O --> J
```

### Stage Descriptions

| Stage | Module | Output |
|-------|--------|--------|
| 1. Scene Setup | `boxel_env.py` | PyBullet world with table, robot, occluders, targets |
| 2. Camera Observation | `boxel_env.py` | RGB + depth + instance segmentation rendered with `ER_TINY_RENDERER` (GUI **and** DIRECT — #P1 step 2) |
| 3. Object Detection | `perception.py` (`detect_objects_from_render`) | Per-object AABB/pose **estimates** from segmented depth clouds; the body-id oracle (`oracle_detect_objects`) remains harness ground truth only |
| 4. Object Boxels | `boxel_env.py` (`generate_boxels`) | AABB `BoxelData` per **detected** object, from the estimates |
| 5. Shadow Calculation | `shadow_calculator.py` | Shadow AABBs per occluder, split around obstacles |
| 6. Shadow Boxels | `shadow_calculator.py` | `BoxelData` list with `boxel_type=SHADOW` |
| 7. Free-Space Discretization | `free_space.py` or `uniform_grid.py` | FREE_SPACE `BoxelData` (octree leaves or grid cells) |
| 8. Cell Merging | `cell_merger.py` | Merged convex free-space `BoxelData` (semantic baseline only) |
| 9. BoxelRegistry | `boxel_data.py` | `BoxelRegistry` with typed IDs and relationships |
| 10. Problem Construction | `pddlstream_planner.py` | PDDL init facts, goal, stream map |
| 11. Planning | `pddlstream_planner.py` + `streams.py` | Action sequence (move, sense, pick, place, stack) |
| 12. Execution | `test_full_pipeline.py` + `execution.py` | Physical robot actions in PyBullet |
| 13-15. Replanning | `test_full_pipeline.py` + `belief.py` + `reboxelize.py` | Updated `BeliefState`, re-boxelized registry, new plan |

---

## Module Summary

### Core Types

| Module | Key Definitions | Documented In |
|--------|-----------------|---------------|
| `boxel_types.py` | `ObjectInfo`, `OctreeNode`, `CameraObservation` | [Core Data Structures](Core_Data_Structures) |
| `boxel_data.py` | `BoxelData`, `BoxelRegistry`, `BoxelType` -- the sole boxel representation, with JSON serialization | [Core Data Structures](Core_Data_Structures) |

### Perception and Spatial Reasoning

| Module | Key Class / Function | Purpose | Documented In |
|--------|---------------------|---------|---------------|
| `boxel_env.py` | `BoxelTestEnv`, `SceneConfig`, `ObjectSpec`, `ObjectShape` | PyBullet environment: scene setup, dual physics clients, camera, oracle detection, boxel generation | [Scene Environment](Scene_Environment) |
| `shadow_calculator.py` | `ShadowCalculator` | Shadow region computation via back-corner raycasting, two-slab carving, and obstacle splitting | [Spatial Reasoning](Spatial_Reasoning) |
| `free_space.py` | `FreeSpaceGenerator`, `split_free_boxel` | Octree-based free-space discretization (semantic baseline) | [Spatial Reasoning](Spatial_Reasoning) |
| `cell_merger.py` | `CellMerger`, `merge_free_space_cells` | Greedy merging of adjacent free-space cells into larger convex regions | [Spatial Reasoning](Spatial_Reasoning) |
| `uniform_grid.py` | `UniformGridGenerator` | Static uniform 3D grid of free-space cells (uniform baseline) | [Spatial Reasoning](Spatial_Reasoning) |
| `reboxelize.py` | `reboxelize_free_space` | Re-runs free-space generation and diffs against the registry between replans | [Spatial Reasoning](Spatial_Reasoning) |
| `visualization.py` | `BoxelVisualizer` | PyBullet debug drawing for boxels (enabled by default in GUI mode) | [Scene Environment](Scene_Environment) |

### Planning

| Module | Key Class / Function | Purpose | Documented In |
|--------|---------------------|---------|---------------|
| `pddlstream_planner.py` | `PDDLStreamPlanner` | PDDLStream integration: init construction, stream map, plan invocation | [Planning System](Planning_System) |
| `streams.py` | `BoxelStreams`, `RobotConfig`, `Trajectory`, `Grasp` | PDDLStream stream generators: grasp sampling, IK, motion planning | [Robot Control and Streams](Robot_Control_and_Streams) |
| `robot_utils.py` | `RenderingLock`, `solve_ik`, `is_config_collision_free`, `move_robot_smooth` | Franka Panda constants, IK, collision checking, gripper control | [Robot Control and Streams](Robot_Control_and_Streams) |

### Execution and Orchestration

| Module | Key Class / Function | Purpose | Documented In |
|--------|---------------------|---------|---------------|
| `test_full_pipeline.py` | `main`, goal builders, physics verifiers | End-to-end pipeline: phases, planning loop, action dispatch, replanning | [Execution Pipeline](Execution_Pipeline) |
| `execution.py` | `execute_pick`, `execute_place`, `execute_stack`, `handle_sense_action`, `sense_shadow_raycasting`, `compute_shadow_blockers` | Physical action primitives translating PDDL actions to PyBullet motion | [Execution Pipeline](Execution_Pipeline) |
| `perception.py` | `sense_ray_slices`, `grid_would_hit`, `segment_aabb_hit_mask`, `SENSE_MARGINAL_BLOCKED_FRACTION`, `detect_objects_from_render`, `unproject_depth_pixels`, `ObjectDetection` | The #P1 perception module. Shared sense-grid geometry (F5): single source of the sense ray endpoints, the pure-geometry findability predicate (`grid_would_hit` — diagnostic only since the F5 scene-admission guardrail was removed 2026-08-23), and the marginal-blocked tolerance used by the sense classifier, the blocker census AND the placement-blocking facts. Plus (step 2, 2026-08-21) render-based object detection: depth unprojection, per-segmentation-id point clouds, growth-only AABB completion (support snap + square footprint). Pure numpy, no pybullet — callers render and pass arrays. | [Scene Environment](Scene_Environment) |
| `belief.py` | `BeliefState` | Pure-Python epistemic state: per-shadow status, moved occluders | [Core Data Structures](Core_Data_Structures) |
| `run_logger.py` | `RunLogger`, `parse_pipeline_args`, `report_run_outcome` | Timestamped logging, CLI parser, run reporting, `timing_summary.json` | [Execution Pipeline](Execution_Pipeline) |
| `smart_filter.py` | `SmartConsoleFilter` | Console stream filter for the `smart` log level | [Execution Pipeline](Execution_Pipeline) |

### Evaluation (offline tools)

| Module | Key Function | Purpose | Documented In |
|--------|--------------|---------|---------------|
| `eval_runner.py` | `iterate_matrix`, `cell_to_argv`, `aggregate` | Batch evaluation: matrix sweeps over scenes/goals/seeds/baselines | [Evaluation Framework](Evaluation_Framework) |
| `eval_plotter.py` | plot functions, `write_summary_table` | Reads `aggregated.csv`, writes figures and summary tables | [Evaluation Framework](Evaluation_Framework) |
| `collect_eval_corpus.py` | `_probe_worker` | Builds the pre-vetted seed corpus `eval_corpus.json` | [Evaluation Framework](Evaluation_Framework) |
| `tools/calibrate_debug_camera.py` | CLI utility | Recomputes the GUI debug-camera constants in `boxel_env.py` | [Scene Environment](Scene_Environment) |

### PDDL Files

| File | Purpose | Documented In |
|------|---------|---------------|
| `pddl/domain_pddlstream.pddl` | TAMP domain: `sense`, `move`, `pick`, `place`, `stack` actions; derived visibility predicates; action costs | [PDDL Domain Reference](PDDL_Domain_Reference) |
| `pddl/stream.pddl` | Stream declarations: `sample-grasp`, `plan-motion`, `compute-kin`, `compute-stack-kin` | [PDDL Domain Reference](PDDL_Domain_Reference) |
| `pddl/problem_debug.pddl` | Debug export of the static init state (generated at runtime) | [Planning System](Planning_System) |

### Data and Documentation Files

| File | Purpose |
|------|---------|
| `boxel_data.json` | Generated boxel registry (output of each run) |
| `eval_corpus.json` | Pre-vetted random-seed corpus for evaluation (audit #77; 202 seeds) |
| `requirements.txt` | Python dependencies (numpy, pybullet) |
| `CODEBASE_AUDIT.txt` | Canonical open-issue tracker, policy, and changelog |
| `THESIS_NOTES.md` | Accepted simplifications and proposal deviations for the thesis |
| `TAMPURA_PLAN.md` | TAMPURA comparison plan and baseline context |
| `AUDIT_50_SWEEP.md` | Read-only investigation deliverable for audit #50 (planner performance) |
| `SEMANTIC_AUDIT_2026-04-28.md` | Discovery-only cross-file audit (findings S-01 through S-21) |
| `faq.html`, `boxel_viewer.html` | Static HTML (FAQ / browser-based 3D viewer); not imported by the pipeline |
| `boxel-viewer.ps1` | PowerShell launcher that serves the repo and opens the viewer |

### Archive

The `archive/` directory currently contains a single file:

| File | What It Is |
|------|------------|
| `CODEBASE_AUDIT_DEFERRED.txt` | Deferred / out-of-scope audit items and a supervisor discussion transcript |

Earlier superseded implementations and the separate resolved-audit file have been removed; resolved-issue history now lives in the `CODEBASE_AUDIT.txt` changelog.

---

## File Structure

The wiki pages (**this documentation**) live in a **separate** wiki Git repository, cloned adjacent to the code repo as `../pybullet.wiki/` -- not under `Semantic_Boxels/wiki/`.

```
Semantic_Boxels/                # Main code repository
├── boxel_types.py              # ObjectInfo, OctreeNode, CameraObservation
├── boxel_data.py               # BoxelData, BoxelRegistry, BoxelType
├── boxel_env.py                # PyBullet environment, scenes, camera, dual clients
├── shadow_calculator.py        # Shadow region computation (raycasting)
├── free_space.py               # Octree free-space discretization
├── cell_merger.py              # Greedy cell merging
├── uniform_grid.py             # Uniform-grid baseline
├── reboxelize.py               # Between-replan free-space refresh
├── visualization.py            # PyBullet debug drawing
├── streams.py                  # PDDLStream streams; RobotConfig, Trajectory, Grasp
├── robot_utils.py              # Panda constants, IK, collision, gripper, RenderingLock
├── pddlstream_planner.py       # PDDLStream planner integration
├── belief.py                   # BeliefState
├── execution.py                # Action primitives + sensing
├── run_logger.py               # Logging, CLI parser, run reporting
├── smart_filter.py             # Smart console filter
├── test_full_pipeline.py       # Main entry point: planning + execution loop
├── eval_runner.py              # Evaluation matrix sweep runner
├── eval_plotter.py             # Evaluation figure / summary-table generator
├── collect_eval_corpus.py      # Pre-vetted seed corpus collector
├── boxel_data.json             # Generated output
├── eval_corpus.json            # Pre-vetted seed corpus
├── requirements.txt
├── README.md
├── CODEBASE_AUDIT.txt          # Open issues, policy, changelog
├── THESIS_NOTES.md             # Accepted simplifications
├── TAMPURA_PLAN.md             # TAMPURA comparison plan
├── pddl/
│   ├── domain_pddlstream.pddl  # TAMP domain
│   ├── stream.pddl             # Stream declarations (4 streams)
│   └── problem_debug.pddl      # Debug problem export (generated)
├── tools/
│   └── calibrate_debug_camera.py
├── logs/                       # Auto-generated per-run logs
│   └── run_<timestamp>/
├── eval_results/               # Evaluation sweep outputs
│   └── sweep_<timestamp>_<matrix>/
└── archive/
    └── CODEBASE_AUDIT_DEFERRED.txt
```

---

## Design Patterns

### 1. Pipeline Architecture

The system follows a strict pipeline: perception produces boxels, boxels are registered and classified, the registry feeds the planner, and the planner produces actions for execution. Each stage has a well-defined input/output contract, allowing modules to be developed and tested independently.

### 2. Streams as Geometry Bridges

PDDLStream's stream abstraction bridges symbolic planning and geometric reasoning. Four streams (`sample-grasp`, `plan-motion`, `compute-kin`, `compute-stack-kin`) lazily generate geometric solutions (grasp poses, IK configurations, collision-free trajectories) on demand during symbolic search. **Placement fitness** `(boxel_fits ?o ?b)` is **not** a stream: valid pairs are precomputed once per problem in `_build_init()` (see [PDDL Domain Reference](PDDL_Domain_Reference)).

### 3. Optimistic Planning with Reactive Replanning

The planner assumes sensing will find the target (optimistic). When execution reveals otherwise, the belief state is updated, the free-space partition is re-boxelized if the registry is dirty, and a new plan is generated with strictly fewer candidates. See [Design Decisions](Design_Decisions) for the full justification.

### 4. Derived Predicates for Automatic Visibility

Rather than manually tracking which shadows are visible after each object relocation, the PDDL domain uses derived predicates (`blocks_view`, `view_blocked`, `view_clear`) that are automatically recomputed from `obj_at_boxel` positions. Moving an occluder automatically clears the view -- no explicit visibility bookkeeping needed.

### 5. Dual PyBullet Clients

`BoxelTestEnv` maintains two PyBullet connections: the GUI/`DIRECT` client for execution and rendering, and a separate `DIRECT` `plan_client_id` mirror for planning-time collision checks (audit #46). This keeps the GUI window interactive during long `planner.plan()` calls.

---

**See Also:**
- [Core Data Structures](Core_Data_Structures) -- The types that flow through this architecture.
- [Execution Pipeline](Execution_Pipeline) -- A concrete walkthrough of the full pipeline.
- [Evaluation Framework](Evaluation_Framework) -- The offline tooling layered on top of the pipeline.
- [Design Decisions](Design_Decisions) -- Why the architecture is shaped this way.

---

[Back to Home](Home)
