# Semantic Boxels -- Task and Motion Planning under Partial Observability

**Project:** Master's Thesis Implementation  
**Domain:** Task and Motion Planning (TAMP) with Partial Observability  
**Simulator:** PyBullet (Franka Emika Panda)  
**Planner:** PDDLStream + FastDownward  
**Language:** Python 3

---

## Abstract

This repository implements a system for **Semantic Boxels** -- task-relevant 3D regions used for belief representation in Task and Motion Planning. The system addresses the hidden-object search problem: a robot must find and retrieve a target object that may be hidden behind occluders on a tabletop, using only partial information from a fixed overhead camera.

The workspace is discretized into three types of semantic boxels:

- **Object Boxels** -- axis-aligned bounding boxes around detected objects.
- **Shadow Boxels** -- occluded regions cast by objects from the camera's viewpoint, where hidden targets may reside.
- **Free Space Boxels** -- convex regions representing known empty space where objects can be placed.

A PDDLStream planner reasons over these boxels to generate plans that relocate occluders (via pick-and-place), sense shadow regions (via camera raycasting), and retrieve discovered targets. When sensing reveals that a shadow is empty, the system replans with updated belief state until the target is found.

The architecture combines symbolic planning (PDDL with derived predicates and Know-If fluents) with geometric reasoning (inverse kinematics, RRT-Connect motion planning, collision checking) through PDDLStream's stream abstraction. The semantic decomposition is evaluated against a **uniform-voxelization baseline** and contextualized against the **TAMPURA** TAMP-under-uncertainty system.

---

## Table of Contents

### Foundations

1. [Architecture Overview](Architecture_Overview) -- High-level system map, module dependencies, and data flow.
2. [Design Decisions](Design_Decisions) -- Rationale for key architectural choices and deviations from the thesis proposal.

### Module Documentation

3. [Scene Environment](Scene_Environment) -- PyBullet simulation setup, camera model, object creation, and scene presets.
4. [Spatial Reasoning](Spatial_Reasoning) -- Shadow calculation, free-space octree, cell merging, the uniform-grid baseline, and re-boxelization.
5. [Planning System](Planning_System) -- PDDLStream planner integration, problem construction, and replanning architecture.
6. [Robot Control and Streams](Robot_Control_and_Streams) -- Inverse kinematics, motion planning, grasp sampling, and actuation.
7. [Execution Pipeline](Execution_Pipeline) -- End-to-end pipeline walkthrough, action handlers, goal modes, and a concrete scenario.

### Reference

8. [Core Data Structures](Core_Data_Structures) -- All types, dataclasses, and enums with attribute tables.
9. [PDDL Domain Reference](PDDL_Domain_Reference) -- Predicates, derived predicates, actions, streams, and PDDL/Python alignment.
10. [Evaluation Framework](Evaluation_Framework) -- The `eval_runner` matrix sweeps, `eval_plotter` figures, the pre-vetted seed corpus, and baselines.
11. [Known Issues and Roadmap](Known_Issues_and_Roadmap) -- Audit status, open issues, proposal alignment, and future work.

---

## How to Navigate This Wiki

- Every page contains a **[Back to Home](Home)** link at the top and bottom for easy return navigation.
- Inline links connect related concepts across pages (e.g., a data structure on the [Core Data Structures](Core_Data_Structures) page links to the module that uses it in [Planning System](Planning_System)).
- The **See Also** section at the bottom of each page lists the most closely related pages.
- File paths reference the repository root (e.g., `boxel_env.py`, `pddl/domain_pddlstream.pddl`).
- These pages live in a **separate** wiki Git repository, cloned adjacent to the code repo as `../pybullet.wiki/`.

---

## Quick Start

### Dependencies

```bash
pip install pybullet numpy matplotlib
```

`numpy` and `pybullet` are required by the pipeline; `matplotlib` is required by the [evaluation plotter](Evaluation_Framework) (without it the plotter falls back to printing text tables).

PDDLStream (which bundles FastDownward) must be cloned separately and placed on `PYTHONPATH`. FastDownward runs on Linux, so the pipeline is run under Linux or WSL:

```bash
git clone https://github.com/caelan/pddlstream.git ../pddlstream_lib
```

### Running the Full Pipeline

The main entry point is `test_full_pipeline.py`:

```bash
python3 -u test_full_pipeline.py
python3 -u test_full_pipeline.py --no-gui --log-level verbose --scene scalability --n-occluders 4
```

Each run auto-creates a timestamped directory under `logs/run_<timestamp>/` containing the full log, the boxel registry JSON, the exported PDDL problem, and a `timing_summary.json` metrics artefact.

### Common CLI Options

| Flag | Description |
|------|-------------|
| `--no-gui` | Run headless (no PyBullet GUI window) |
| `--log-level smart\|normal\|quiet\|verbose` | Console verbosity (default: `smart`) |
| `--scene default\|mixed\|scalability\|stack\|random-pairs` | Scene preset (default: `default`) |
| `--goal holding\|stack\|find-and-tray-stack` | Goal mode (default: `holding`) |
| `--baseline semantic\|uniform` | Free-space discretization: semantic octree+merge, or uniform grid |
| `--seed N` | Random seed for procedural scenes |
| `--max-plan-time S` | Per-call PDDLStream time budget in seconds (default: `1800`) |

The full flag set (scene sizing, stacking, baseline tuning) is documented in [Scene Environment](Scene_Environment) and [Execution Pipeline](Execution_Pipeline).

### Running the Evaluation Sweep

```bash
python3 eval_runner.py --matrix smoke          # 1-cell sanity check
python3 eval_runner.py --matrix scalability    # 180-cell scalability sweep
python3 eval_plotter.py eval_results/sweep_<timestamp>_<matrix>/aggregated.csv
```

See [Evaluation Framework](Evaluation_Framework) for the matrix presets, output schema, and figures.

---

## Technology Stack

| Component | Technology | Purpose |
|-----------|-----------|---------|
| Physics Simulation | PyBullet | Rigid-body dynamics, collision detection, raycasting |
| Robot | Franka Emika Panda (7-DOF) | Manipulation in the simulated environment |
| Task Planner | PDDLStream + FastDownward | Integrated task and motion planning |
| Spatial Reasoning | Custom (Python + NumPy) | Shadow calculation, octree subdivision, cell merging |
| Motion Planning | RRT-Connect | Collision-free joint-space trajectories |
| Inverse Kinematics | PyBullet IK (null-space) | End-effector positioning with joint-limit constraints |
| Logging | RunLogger (custom) | Timestamped output capture and artefact archiving |
| Evaluation | `eval_runner` / `eval_plotter` (custom) | Matrix sweeps, metrics aggregation, figures |

---

*This wiki documents the Semantic Boxels codebase as of May 2026. For the current list of open issues and their resolution status, see [Known Issues and Roadmap](Known_Issues_and_Roadmap).*
