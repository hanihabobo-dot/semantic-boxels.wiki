# Semantic Boxels: Task and Motion Planning under Partial Observability

**Project:** Master's Thesis Implementation  
**Domain:** Task and Motion Planning (TAMP) with Partial Observability  
**Simulator:** PyBullet (Franka Emika Panda)  
**Planner:** PDDLStream + FastDownward  
**Language:** Python 3

---

## Abstract

This repository implements a system for **Semantic Boxels**: task-relevant 3D regions used for belief representation in Task and Motion Planning. The system addresses the hidden-object search problem: a robot must find and retrieve a target object that may be hidden behind occluders on a tabletop, using partial information from rendered camera images (depth and segmentation from a fixed camera in front of the table, looking slightly down at it, and, for close looks at an object's pose, from a camera on the robot's wrist).

The workspace is discretized into three types of semantic boxels:

- **Object Boxels**: axis-aligned bounding boxes around detected objects.
- **Shadow Boxels**: occluded regions cast by objects from the camera's viewpoint, where hidden targets may reside.
- **Free Space Boxels**: convex regions representing known empty space where objects can be placed.

A PDDLStream planner reasons over these boxels to generate plans that relocate occluders (via pick-and-place), sense shadow regions, and retrieve discovered targets. A sense action classifies a shadow region against the fixed camera's rendered depth and segmentation image: the target is found, the region is empty, it holds another object, or the view remains blocked. When sensing reveals that a shadow is empty, the system replans with the updated belief state until the target is found. With the model tweaks on (the default), object poses are estimates with an explicit uncertainty radius: the planner commits to a pick only when that radius is within what a top-down pinch tolerates, and otherwise plans an observation with the wrist camera first. Grasps are friction-based: the fingers close until both pads touch the object, and nothing is welded to the hand. By default (--eye fixed, --look off) the overview, the shadow casts and the sense come from the fixed camera and the close looks from the wrist camera (the TAMPURA bridge starts with other defaults: `--look boxel`, `--eye arm`, `--interior-regions on`). Two switches change the camera set-up: --look boxel or --look centred replaces the sense and observe actions by one look action taken with the wrist camera, and --eye arm (which needs a look) takes every image, the first one included, from the arm camera, so the fixed camera feeds nothing to the robot. See [Look and Arm Camera](Look_and_Arm_Camera).

The architecture combines symbolic planning (PDDL with derived predicates and Know-If fluents) with geometric reasoning (inverse kinematics, RRT-Connect motion planning, collision checking) through PDDLStream's stream abstraction. The semantic decomposition is evaluated against a **uniform-voxelization baseline** and compared with the **TAMPURA** TAMP-under-uncertainty system (Curtis et al., 2024). For the TAMPURA comparison, a bridge (`tampura_bridge/`) runs this pipeline inside TAMPURA's own `find_dice` environment, seed for seed. TAMPURA's rollout, belief update and reward run untouched. Static gates check the campaign's code for welds, teleports and ground-truth reads, runtime hooks count violations during the episode, and an episode with a violation counts as a failure.

---

## Table of Contents

### Foundations

1. [Architecture Overview](Architecture_Overview): High-level system map, module dependencies, data flow, the module summary (pipeline, console, evaluation tools, TAMPURA bridge, launcher), and the file structure of the repository.
2. [Design Decisions](Design_Decisions): Rationale for key architectural choices and deviations from the thesis proposal, including the pose-aware picks, the TAMPURA bridge, the console and the launcher.

### Module Documentation

3. [Scene Environment](Scene_Environment): PyBullet simulation setup, camera models (the fixed scene camera and the wrist camera), object creation, scene presets, the TAMPURA find_dice scenes, and object detection from rendered images.
4. [Spatial Reasoning](Spatial_Reasoning): Shadow calculation, free-space octree, cell merging, the uniform-grid baseline, re-boxelization, and the pose belief on object boxels.
5. [Planning System](Planning_System): PDDLStream planner integration, problem construction, the pose-gated pick and observation (M8 to M10), and replanning architecture.
6. [Robot Control and Streams](Robot_Control_and_Streams): Inverse kinematics, motion planning, grasp sampling, actuation, and the wrist camera.
7. [Look and Arm Camera](Look_and_Arm_Camera): The arm camera as the robot's eye (the --eye switch, sensing/arm_eye.py), the look action that replaces sense and observe (sensing/look_action.py, planning/look_domain.py, sensing/look_views.py), and the hiding regions inside objects with a cavity (world/interior_regions.py).
8. [Execution Pipeline](Execution_Pipeline): End-to-end pipeline walkthrough, action handlers, goal modes, the CLI reference and launcher, logging with the curated console, and a concrete scenario.
9. [Wumpus World](Wumpus_World): The 3-D Wumpus world (wumpus/): a PyBullet grid world with pits, a wumpus and a gold bar, a mobile Panda with a head camera, the explore test controller, the LW1 path, and the `run wumpus` launcher mode.

### Reference

10. [Core Data Structures](Core_Data_Structures): All types, dataclasses, and enums with attribute tables, and the run records (ledger rows, world-eye records).
11. [PDDL Domain Reference](PDDL_Domain_Reference): Predicates, derived predicates, actions, the M8 domain, streams, and PDDL/Python alignment.
12. [Evaluation Framework](Evaluation_Framework): The `eval_runner` matrix sweeps, `eval_plotter` figures, the pre-vetted seed corpus, baselines, A/B evaluation between code states, the TAMPURA bridge campaigns, and run data retention.
13. [Known Issues and Roadmap](Known_Issues_and_Roadmap): Open and resolved audit items, deferred items, proposal alignment, and the roadmap to submission.

---

## How to Navigate This Wiki

- Every page contains a **[Back to Home](Home)** link at the top and bottom for easy return navigation.
- Inline links connect related concepts across pages (for example, `SceneConfig` on the [Core Data Structures](Core_Data_Structures) page links to the factory functions that build it in [Scene Environment](Scene_Environment)).
- The **See Also** section at the bottom of each page lists the most closely related pages.
- File paths reference the repository root (e.g., `world/boxel_env.py`, `pddl/domain_pddlstream.pddl`).
- These pages live in a **separate** wiki Git repository, cloned adjacent to the code repo as `../pybullet.wiki/`.

---

## Quick Start

### Dependencies

```bash
pip install pybullet numpy matplotlib
```

`numpy` and `pybullet` are required by the pipeline; `matplotlib` is required by the [evaluation plotter](Evaluation_Framework) (without it the plotter falls back to printing text tables). Pillow is optional: the eye images (`--save-screenshots on`; without it none are written) use it.

PDDLStream (which bundles FastDownward) must be cloned separately. The pipeline adds the sibling directory `../pddlstream_lib` (relative to the repository) to `sys.path`; the `PDDLSTREAM_PATH` environment variable names another location. FastDownward runs on Linux, so the pipeline is run under Linux or WSL:

```bash
git clone https://github.com/caelan/pddlstream.git ../pddlstream_lib
```

Under WSL, the recipe in the docstring of `test_full_pipeline.py` exports `DISPLAY=:0` and `LIBGL_ALWAYS_SOFTWARE=1` before it starts the GUI run.

### Running the Full Pipeline

The main entry point is `test_full_pipeline.py`:

```bash
python3 -u test_full_pipeline.py
python3 -u test_full_pipeline.py --no-gui --log-level verbose --scene scalability --n-occluders 4
```

By default the terminal shows the curated console (see [The Console](#the-console)). Each run creates a timestamped directory `logs/run_<timestamp>/` with the full log, the run ledger, the boxel registry JSON, the exported PDDL problem, and a `timing_summary.json` metrics artefact (see [The Run Directory](#the-run-directory)).

The process exits with code 0 when the episode succeeds and 1 when it fails; an exception that ends the run exits with 70. A headless pre-flight builds the scene before any window opens; a seed whose scene cannot be built is rejected with an error, and seeds are never re-rolled. `python3 test_full_pipeline.py --help` lists every flag (the parser, `parse_pipeline_args`, is in `pipeline_args.py`).

### Common CLI Options

| Flag | Description |
|------|-------------|
| `--no-gui` | Run headless (no PyBullet GUI window) |
| `--log-level smart\|normal\|quiet\|verbose` | Console mode (default: `smart`, the curated console; the other levels print the raw output of the process, with logging at INFO, WARNING and DEBUG level) |
| `--scene default\|mixed\|scalability\|stack\|random-pairs` | Scene preset (default: `default`) |
| `--goal holding\|stack\|find-and-tray-stack` | Goal mode (default: `holding`) |
| `--baseline semantic\|uniform` | Free-space discretization: semantic octree+merge, or uniform grid |
| `--seed N` | Random seed for procedural scenes (the `random-pairs` scene draws a fresh seed when none is given) |
| `--max-plan-time S` | Per-call PDDLStream time budget in seconds (default: `1800`) |
| `--m8`, `--m9`, `--m10`, `--pick-aperture-from-pose`, `--sense-over-region` `off\|on` | The model tweaks described below (each defaults to `on`) |
| `--m7 off\|on` | M7, described below (default: `on`) |
| `--look off\|on\|boxel\|centred` | Replace the sense and observe actions by one look action: `boxel` (the look from a free-space boxel; `on` means the same) or `centred` (the camera straight over the object the look is about); needs `--m8 on` (default: `off`) |
| `--eye fixed\|arm` | `arm`: every image, the first one included, comes from the arm camera at the start configuration; needs `--look boxel` or `--look centred` (default: `fixed`) |
| `--eye-start-joints a1,...,a7` | With `--eye arm`: the start configuration, one angle in radians per arm joint (default: empty, which takes the caller's home joints, else `arm_eye.TAMPURA_HOME_JOINTS`) |
| `--interior-regions off\|on` | The space under an object whose class declares a cavity is a hiding region, searched by moving the object away (default: `off`) |
| `--grip-squeeze-mm F` | How far inside the measured width the pick's close holds the pads, in millimetres (default: `0.5`) |
| `--save-screenshots off\|on` | Save the eye images in the run directory (default: `off`) |
| `--gui-page off\|on` | Under the GUI: our window without PyBullet's panels and a browser page beside it (default: `off`; `run boxels` turns it on) |
| `--world-counts auto\|on\|off` | Count drops and collisions for the run's record (default: `auto`: on in every headless run, off under the GUI) |

The model tweaks are switches on the pose-aware parts of the pipeline. `--m8` turns on the pose-gated pick, sense configurations that keep the arm out of the camera's view, and the wrist-camera `observe` action; it loads the generated domain `pddl/domain_pddlstream_m8.pddl`. `--m9` fits grasps to the object's yaw and extents instead of using the AABB grasp candidates. `--m10` makes a failed pick that touched the target set its pose to unknown instead of retrying inside the action. `--pick-aperture-from-pose` opens the pads to the pinch half-width plus the pose uncertainty plus 8 mm (capped at the finger limit). `--sense-over-region` senses from the target's pick configuration over the region when the arm there does not block the camera's view, then picks from there. `--m7` (M7) lets a sense that finds a registered body again keep that body's still-hidden fragments and carve the new ones against every fragment, instead of dropping them unrendered; a sense that finds a body which has been rediscovered repeatedly (the F9 give-up) suspends its region for 120 s (execution.M7_SUSPEND_S) instead of marking it empty, and a run that ends with only suspended regions left reports that in its failure line. With a switch `off`, the pipeline runs without that tweak. See [Planning System](Planning_System) and [PDDL Domain Reference](PDDL_Domain_Reference) for the planner and the domain behind them. The look action, the arm camera and the interior regions are described in [Look and Arm Camera](Look_and_Arm_Camera).

The full flag set (scene sizing, stacking, baseline tuning) is in the CLI reference of [Execution Pipeline](Execution_Pipeline); the scene presets are described in [Scene Environment](Scene_Environment).

### The Console

The default `--log-level smart` shows a curated console (`console/console_ui.py`: the words are in `console/console_phrases.py`, the drawing in `console/console_screen.py` and the narration in `console/console_narration.py`) instead of the raw output of the process. A banner opens the run, then the robot speaks in the first person: what it is starting, what it sees, what it thinks about before each plan and what the plan intends, one line per step with how the step went, the notable observations under the step, warnings, and a closing verdict with one line of statistics. While the robot is busy, an animated colour pictogram of the action (the sprites in `console/console_art.py`, generated by `tools/sprite_tool.py` from `tools/sprites/`) is drawn beside a status line once the activity has lasted 0.3 s, and erased when the activity ends. A terminal of at least 48 columns and 12 rows gets this full view, a smaller terminal gets a one-line status, and a captured console (a file or a pipe) gets plain text without colour or animation. `NO_COLOR` and `FORCE_COLOR` switch the colour off or on, and `SB_CONSOLE_ASCII=1` (or a locale without UTF-8) swaps the glyphs for ASCII stand-ins. A step into the space under an object is told as moving to or picking from "the space under" it, and an M7 suspension and its end are told as a region set aside for the suspension time and back on the robot's list.

Everything else the process writes goes to files: the narration to the run log, and the raw stdout and stderr of the whole process (PyBullet's messages, PDDLStream's iteration dumps, FastDownward) to `<run_dir>/console_debug.log`. A start that fails before the run directory exists keeps that file in `~/.cache/semantic_boxels/` and names it. The entry points install the console at the top of the module, before PyBullet is imported; `console/run_logger.py` attaches it to the run and feeds it the ledger events, every line the pipeline prints (most of which show nothing) and the run outcome; what each of these becomes on the screen is decided in `console/console_narration.py` with the phrases and line patterns of `console/console_phrases.py`. A task other than boxels and tampura, the Wumpus world ([Wumpus World](Wumpus_World)), plugs its own words, drawings and sound effects into the console through console_ui.set_task; without one the words above stay. The console presents what the pipeline reports and feeds no decision. While it is installed, Ctrl-C ends the process at once. The levels `normal`, `quiet` and `verbose` print the raw output of the process, with logging at INFO, WARNING and DEBUG level; the log file captures everything at every level.

Sound is opt-in: `SB_AUDIO=on` plays quiet synthesized retro sci-fi music that follows the run together with a few effects, `SB_AUDIO=music` or `SB_AUDIO=sfx` plays one of the two, and `SB_VOICE=on` lets Windows' voice read the narration. WSL's interop starts Windows PowerShell for the playback (`console/console_audio.py`, `tools/console_speaker.ps1`).

### The Run Directory

Each run writes into `logs/run_<timestamp>/`:

| File | Content |
|------|---------|
| `run_<timestamp>.log` | The full log: the narration and the logging output at DEBUG level and above |
| `console_debug.log` | The raw stdout and stderr of the whole process, plus every console line mirrored as `[console] ...` (`smart` level only) |
| `ledger.jsonl` | The run ledger, an append-only event stream: every plan, every dispatched step and how it ended, and the provenance of every change in a shadow region's belief |
| `boxel_data.json` | The initial boxel registry |
| `problem_initial.pddl` | The exported initial PDDL problem |
| `timing_summary.json` | The metrics artefact: outcome, exit reason, plan count, planning times, boxel counts, and the drop and collision counts of world/world_counts.py (drops, collisions, how each was detected, clean_success; see [Evaluation Framework](Evaluation_Framework)), and with M7 on m7_suspend_s and m7_suspensions (every suspension's region, bodies, start, planned end and end in seconds from the ledger's opening, and how it ended) |
| `eye.log`, `eye.jsonl` | Textual snapshots of world, belief and camera view at every decision and observation point; `tools/eye.py` queries them by plan, step or time |
| `telemetry.log`, `telemetry.jsonl` | Frame-level poses, velocities, contacts and physical events; on by default for headless runs, off under the GUI (`--telemetry`, `--no-telemetry`) |
| `eye_<k>_camera.png`, `eye_<k>_gui.png` | The eye images; saved only with `--save-screenshots on` (`BOXEL_EYE_IMAGES=0` vetoes them even then) |

A bridge episode adds `bridge_episode.json` and `g13_runtime.json` in its save directory and keeps this run directory under `ours/`. `tools/episode_metrics.py` puts the time and action metrics of several runs side by side.

Two scripts prune run data. `tools/prune_runs.ps1` compresses a run directory's `.log`, `.jsonl`, `.pkl`, `.pddl`, `.sas` and `.txt` files after one day and deletes the directory after 14 days (a directory that holds a git-tracked file is never touched), and `tools/prune_screenshots.ps1` deletes eye and capture images after 7 days. Both are dry runs unless called with `-Apply`; on the author's machine a daily scheduled task calls each with `-Apply`.

### The One-Word Launcher

On Windows, `run.ps1` at the repository root starts a run in WSL with one word. Run it from the repository root as `.\run.ps1`; the examples below write `run` for that command (`run tampura -Seed 7` is `.\run.ps1 tampura -Seed 7`). The script takes the checkout from its own place; the interpreter (`$PY`) and the TAMPURA checkout `/root/tampura-work` that `run tampura` uses are the author's and need editing on another machine. On Linux, `run.sh` is the same launcher in bash (see [Execution Pipeline](Execution_Pipeline#launcher)); `SB_PYTHON`, `SB_TAMPURA` and `SB_LOCK` set its paths. A window run of `run boxels` splits the screen between the simulator (right two thirds) and a browser page (left third); `-LoosePage` and `-NoPage` change that.

```powershell
run                         # TAMPURA's find_dice through the bridge, seed 0, in the GUI
run tampura -Seed 7         # another seed
run tampura -Seed [118, 102, 103] -Gen   # several seeds one after another, each on a scene from TAMPURA's own generator (seeds 100 to 339)
run tampura -Draw boxels    # the GUI also draws the boxels (lines and labels only: nothing is added to the world or to a camera image)
run tampura -Draw cameras     # its own window with what each of our cameras saw at its latest render (`-Draw boxels,cameras` does both)
run tampura -Headless       # no GUI, the console only: a diagnostic run, never scored
run boxels                  # our own random-pairs holding scene, seed 0, in the GUI
run boxels -Seed 3 -Headless
run boxels -Scene stack -Goal stack -Occluders 0
run boxels -Look boxel         # one look action from a free-space boxel instead of sense and observe
run boxels -Look centred       # the object-centred look instead
run boxels -Look boxel -Eye arm    # every image from the arm camera (run tampura does this by itself)
run boxels -Args '--n-extra-distractors 1'    # more pipeline flags, as one quoted string
run wumpus -Seed 3 -Size 10   # the 3-D Wumpus world on a 10 x 10 grid (default 5), explore controller, in the GUI
run ps                      # the pipeline processes alive in WSL
run kill                    # ends every one of them
run help                    # the full list; -DryRun prints the command instead of running it
```

A list of seeds runs one seed after another and ends with one line per seed; closing a GUI window goes on with the next seed and Ctrl-C stops the list. Further switches: `-Off` runs without the model tweaks (M8 to M10 and the aperture rule), `-Look off|boxel|centred|on` passes `--look` and `-Eye fixed|arm` passes `--eye` (`run boxels` refuses `-Eye arm` without a look; `run tampura` starts the look from a boxel with the arm camera by itself, `-Look off -Eye fixed` selects sense and observe with the fixed camera, with the interior regions still on, `-Look off` without `-Eye fixed` is refused, and `-Off` is accepted only together with `-Look off -Eye fixed`; a refusal exits with code 2; see [Look and Arm Camera](Look_and_Arm_Camera)), `-Squeeze <mm>` sets the pick squeeze, `-Screenshots` saves the eye images, `-Music` and `-Sfx` turn on the console's sound, and `-Voice` lets Windows' voice read the narration. `-Size N` is the grid size of `run wumpus` (default 5; see [Wumpus World](Wumpus_World)), whose seeds take the same list form. `-Draw cameras` (for `run tampura` in the GUI) opens `tools/camera_view.ps1` in a window of its own, flush right on the primary screen: the eye and the wrist camera, each as its image, its depth and its segmentation, captioned with the render count and the plan, step and action it belongs to, while the GUI also draws each camera's view volume. The run only reads what each render returns and writes the pictures to a `cameras/` folder in its save directory; the window closes 20 s after the run ends. `run boxels` and `run wumpus` have their own displays and ignore `-Draw`, as does `-Headless`. A `run tampura` episode writes its files to `archive/tampura_bridge_plan_2026-10-25/bf/gui_runs/<watch|headless>_s<seed>_<stamp>`; a `run boxels` run writes `logs/run_<timestamp>/`; a `run wumpus` run writes `episode.json` to a folder of its own.

Every run starts under `flock` on one pipeline lock file in WSL, because two episodes at once race on PDDLStream's temp directory: a run waits while another episode holds the lock and says which one. The launcher refuses to start while another run that `run` itself started is alive. `run ps` lists the pipeline processes, marks those started by `run` and a run whose window was closed, and names what holds or waits for the lock; `run kill` ends only the runs `run` started (they carry `SB_RUN` in their environment) and names the other processes it leaves alone. Closing the GUI window or pressing Ctrl-C ends the run for good. A closed PyBullet window leaves its client busy-waiting at full CPU and the process alive after its terminal is gone, so the launcher polls the run as a child process, watches the window and, when it disappears, ends the run with the help of `tools/run_procs.sh` (which also does the listing and the killing behind `run ps` and `run kill`, and recognises `run_wumpus.py` among the pipeline processes). The launcher's desktop icon is `tools/boxels.ico`.

### Running on TAMPURA's find_dice (the Bridge)

`tampura_bridge/run_bridge_on_finddice.py` runs the pipeline inside TAMPURA's `find_dice` environment, one seed per run. It needs TAMPURA's `tampura` and `tampura_environments` checkouts on `PYTHONPATH` (`tools/bridge_gates.py` pins each of them to one commit) and runs from TAMPURA's `tampura_environments` directory, in a virtual environment with TAMPURA's dependencies (`tools/setup_local_arm_o.sh` builds it):

```bash
PYTHONHASHSEED=0 PYTHONPATH=<repo>:<pddlstream_lib>:<tampura>:<tampura_environments> \
  python <repo>/tampura_bridge/run_bridge_on_finddice.py --global-seed 0 --vis 0
```

The driver also takes `--slip-fixes` (the die-slip fixes of `acting/slip_fixes.py`: four on by default, `none` for the base arm) and `--draw` (`boxels`, `cameras`, or both as a comma list). It passes the pipeline's `--look` (`off`, `on`, `boxel`, `centred`; default `boxel`), `--eye` (`fixed`, `arm`; default `arm`), `--interior-regions` (default `on`) and `--m7` (default `on`) on (the earlier mode is `--look off --eye fixed --interior-regions off`), and records them with the other switches (`look` and `eye` always, at their defaults too). With `--eye arm` the arm starts at the home joints of TAMPURA's environment (`DEFAULT_ARM_POS`), the start configuration of the first image; see [Look and Arm Camera](Look_and_Arm_Camera). It seeds the global random generators as TAMPURA's own `run_planner.py` does, builds TAMPURA's environment, checks that the loaded scene is the one pinned for the seed, registers a single action schema (`boxel_episode`) whose execution runs our whole episode inside TAMPURA's executing world, and runs TAMPURA's rollout with `BoxelBridgePolicy`. The terminal observation is built from physical readback alone (`tampura_bridge/scoring.py`: what the finger pads hold, the arm joints), and TAMPURA's own reward reads it. The driver combines that reward, the error state and the ledger gates into one outcome field; its exit code is 0 exactly when the outcome is success. The episode record also carries the drop and collision counts of `world/world_counts.py`.

The bridge's honesty contract (no welds, teleports or ground-truth reads, no plan post-processing, TAMPURA's seeds and scene files untouched) is enforced by the static gates in `tools/bridge_gates.py` and the runtime hooks in `tampura_bridge/gate_hooks.py` and `tampura_bridge/g13_runtime.py`. `tools/_bridge_campaign.py` runs the comparison: TAMPURA's own policy, timed by `tools/run_tampura_timed.py`, and our pipeline through the bridge on TAMPURA's seeds 0 to 19, serial and interleaved per seed, each episode under one 900 s wall cap and into a folder that starts empty (a folder that already holds an earlier run is renamed to `<name>.stale<k>`). TAMPURA's record also carries the standard success test, read from the physical readings of its final world (`tampura_bridge/final_world.py`). `tools/_bridge_report.py` turns a campaign directory into the paired per-seed table, an exact test on the discordant seeds, and the time statistics. `tools/gen_scene_eval.py` runs both arms on scenes made by TAMPURA's own generator; `--o-args` hands extra pipeline flags to our arm as one quoted string (for example `'--look boxel --eye arm --interior-regions on'`) and records them in `metadata.json`. Slurm job scripts for the cluster runs are in `tools/cluster/`. The plan and the decision records are in `docs/PAPER_AUDIT.txt` (the restart plan for running our pipeline on TAMPURA's find_dice, with its dated entries) and in `archive/tampura_bridge_plan_2026-10-25/` (a local record, not in the repository; see [Architecture Overview](Architecture_Overview#records-outside-the-repository)).

### Running the Evaluation Sweep

```bash
python3 evaluation/eval_runner.py --matrix smoke          # 1-cell sanity check
python3 evaluation/eval_runner.py --matrix scalability    # 180-cell scalability sweep
python3 evaluation/eval_plotter.py eval_results/sweep_<timestamp>_<matrix>/aggregated.csv
```

See [Evaluation Framework](Evaluation_Framework) for the matrix presets, output schema, and figures. The runner starts the pipeline once per cell, headless, with `--log-level quiet`, takes the summary only from the run directory that cell created (a cell whose scene the pre-flight rejects never takes another cell's summary), every row carries `drops`, `collisions` and `clean_success`, and a cell whose process exits with a code other than 0 or 1 (an exception in `main()` exits with 70) is a crash row (`exit_reason` `crash_exit<code>`) that keeps the last 20 lines of stderr in `stderr_tail`. The seed-for-seed comparison of the code at two git states is described under A/B Evaluation Between Code States in [Evaluation Framework](Evaluation_Framework).

---

## Technology Stack

| Component | Technology | Purpose |
|-----------|-----------|---------|
| Physics Simulation | PyBullet | Rigid-body dynamics, collision detection, raycasting, camera rendering |
| Robot | Franka Emika Panda (7-DOF) | Manipulation in the simulated environment |
| Task Planner | PDDLStream + FastDownward | Integrated task and motion planning |
| Spatial Reasoning | Custom (Python + NumPy) | Shadow calculation, octree subdivision, cell merging |
| Motion Planning | RRT-Connect | Collision-free joint-space trajectories |
| Inverse Kinematics | PyBullet IK (null-space) | End-effector positioning with joint-limit constraints |
| Logging and Console | `RunLogger`, `console_ui` (custom) | Timestamped output capture, the run ledger, artefact archiving, the curated terminal console |
| Evaluation | `eval_runner` / `eval_plotter` (custom) | Matrix sweeps, metrics aggregation, figures |
| TAMPURA Bridge | `tampura_bridge/`, `tools/bridge_gates.py` | The pipeline inside TAMPURA's `find_dice` environment, with static and runtime gates |
| Launcher | `run.ps1` (PowerShell, WSL) | One-word start of a run or of a list of seeds, process listing and clean-up |
| Die-slip fixes | `acting/slip_fixes.py`, `tools/slip_eval.py` | The switch registry of the fixes that keep a carried body in the pads, and their evaluation |

---

*This wiki documents the Semantic Boxels codebase as of 2026-11-27 (branch `main`, commit `cdc63b1`). For the current list of open issues and their resolution status, see [Known Issues and Roadmap](Known_Issues_and_Roadmap); the audit record in the repository is `docs/PAPER_AUDIT.txt`.*
