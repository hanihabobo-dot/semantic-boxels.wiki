# Semantic Boxels: Task and Motion Planning under Partial Observability

**Project:** Master's Thesis Implementation  
**Domain:** Task and Motion Planning (TAMP) with Partial Observability  
**Simulator:** PyBullet (Franka Emika Panda)  
**Planner:** PDDLStream + FastDownward  
**Language:** Python 3.11

---

## Abstract

This repository implements a system for **Semantic Boxels**: task-relevant 3D regions used for belief representation in Task and Motion Planning. The system addresses the hidden-object search problem: a robot must find and retrieve a target object that may be hidden behind occluders on a tabletop, using partial information from rendered camera images (depth and colour from a camera on the robot's hand, or, in the thesis camera setup, from a fixed overview camera that looks slightly down at the table). The pipeline segments these images itself: it fits the table plane, cuts the rest of the depth image into clusters and names each cluster from the known object models (`sensing/own_segmentation.py`, `world/own_eye.py`), so on our own scenes the object labels do not come from the simulator's id mask.

The workspace is discretized into three types of semantic boxels (the default, `--baseline semantic`):

- **Object Boxels**: axis-aligned bounding boxes around detected objects.
- **Shadow Boxels**: the hidden regions, where targets may reside: the space occluded by an object from the camera's viewpoint, and the part of the table that the first image does not show (`unseen_000`, `unseen_001`, ...), with either camera setting.
- **Free Space Boxels**: convex regions representing known empty space where objects can be placed.

Two more discretizations are in the code behind flags, and the statements below say which one they are about. The **full grid of cells** (`--baseline uniform --grid-scope cells --grid-cell-cm N`) is the uniform-grid baseline of the paper: the planner knows the cells of one lattice and nothing else, each cell free, occupied or unknown, and a seen block is named in the cells that hold its depth points. This lattice ends at a fixed height above the table (16 cm on our table, 8.1 cm on `find_dice`), and the camera's look poses may also lie above it. **Voxbox** (the same grid plus `--grid-merge on`) is the boxel method that the paper calls semantic discretization: the cells keep every label, and right before every plan call neighbouring cells of one type are merged into boxes that the planner and the executor read as their places (`world/voxbox.py`). With `--grid-scope free` or `all` the grid is the thesis' uniform baseline (free space only) or the same grid over the whole workspace with one unknown region per cell. The rule for when a cell counts as unknown is `--grid-hidden-rule` (`any` by default, `5pct`, `51pct`).

A PDDLStream planner reasons over these boxels to generate plans that relocate occluders (via pick-and-place), look into hidden regions, and retrieve discovered targets. The one sensing action is `look` (`--look boxel`, the default): the arm moves to a configuration whose camera lies inside a free-space boxel, and the camera renders once. The look names one hypothesis, the target in one hidden region, and the plan assumes it holds; the render then decides for every region the view covers whether the target is found, the region is seen empty, or the view is still blocked, and a region seen empty leaves the belief. When the render disagrees with the plan, the executor ends the plan and the system replans with the updated belief state until the target is found. `--look centred` is the reference look that uses no boxel model: the camera aims straight at the centre of the object or region it looks at. A look at an object's own boxel re-estimates its pose. With the model tweaks on (the default), object poses are estimates with an explicit uncertainty radius: the planner commits to a pick only when that radius is within what a top-down pinch tolerates, and otherwise plans a look at the object first. Grasps are friction-based: the fingers close until both pads touch the object, and nothing is welded to the hand.

Every run loads a look domain (`--look` has no `off`). The M8 domain `pddl/domain_pddlstream_m8.pddl` (the base domain `pddl/domain_pddlstream.pddl` with the M8 changes) holds the `sense` and `observe` actions; the look domains in `pddl/` are generated from it and replace them. One switch, `--eye`, sets the camera. `--eye arm` (the default) takes every image, the first one included, from the arm camera, at the arm's start configuration for the first image, and the fixed camera feeds nothing to the robot. `--eye fixed` is the thesis camera setup: the table's fixed overview camera is the only camera, every look is its image, so a hidden region is seen only once the block in front of it stands somewhere else, the hand camera renders nothing, and a pick does not wait for a closer view. With either setting the part of the table the first image does not show is a hidden region (not on the grid of cells, where the image's rays label every cell). See [Look and Arm Camera](Look_and_Arm_Camera). The TAMPURA bridge runs `--look boxel --eye arm --interior-regions on`, the same defaults.

The architecture combines symbolic planning (PDDL with derived predicates and Know-If fluents) with geometric reasoning (inverse kinematics, RRT-Connect motion planning, collision checking) through PDDLStream's stream abstraction. Voxbox, the boxel method of the paper, is evaluated against the **full grid of cells** (the uniform baseline above) on our own table. The comparison with the **TAMPURA** TAMP-under-uncertainty system (Curtis et al., 2024) runs in two directions. A bridge (`tampura_bridge/`) runs this pipeline inside TAMPURA's own `find_dice` environment, seed for seed; it runs the default discretization (`--baseline semantic`) unless its discretization flags, the pipeline's own, ask for the full grid of cells or voxbox. TAMPURA's rollout, belief update and reward run untouched. Static gates check the campaign's code for welds, teleports and ground-truth reads, runtime hooks count violations during the episode, and an episode with a violation counts as a failure. The other direction is `tampura_on_sb/`: TAMPURA's planner and its `find_dice` task model run on the scene that `run boxels` builds; its batch harness runs our pipeline on the same seeds with the default discretization, the uniform grids, the full grid of cells or voxbox (arms `S`, `U`, `G`, `C`, `V`). Two more tasks run through the same launcher and curated console: the 3-D Wumpus world (`wumpus/`, see [Wumpus World](Wumpus_World)) and the Doors benchmark of LW1 (Bonet and Geffner, AAAI 2014; `doors/`), where our arm's determinise-and-replan loop and LW1 itself play the same hidden states.

---

## Table of Contents

### Foundations

1. [Architecture Overview](Architecture_Overview): High-level system map, module dependencies, data flow, the module summary (pipeline, console, evaluation tools, TAMPURA bridge, TAMPURA planner on our table, Wumpus and Doors, launcher), and the file structure of the repository.
2. [Design Decisions](Design_Decisions): Rationale for key architectural choices and deviations from the thesis proposal, including the pose-aware picks, the look action and the arm camera, the TAMPURA bridge, the console and the launcher.

### Module Documentation

3. [Scene Environment](Scene_Environment): PyBullet simulation setup, camera models (the fixed scene camera and the wrist camera), object creation, scene presets and block layouts, the hidden-target placement (`--hide-from`), the TAMPURA find_dice scenes, and object detection from rendered images, with the pipeline's own segmentation.
4. [Spatial Reasoning](Spatial_Reasoning): Shadow calculation, free-space octree, cell merging, the grids of cells (the full grid and voxbox, `world/uniform_grid.py`, `world/voxbox.py`), re-boxelization, and the pose belief on object boxels.
5. [Planning System](Planning_System): PDDLStream planner integration, problem construction, the generated look domains, the pose-gated pick (M8 to M10), the optional pick-blocker, cells and LW1 domains, and replanning architecture.
6. [Robot Control and Streams](Robot_Control_and_Streams): Inverse kinematics, motion planning, grasp sampling, actuation, and the wrist camera.
7. [Look and Arm Camera](Look_and_Arm_Camera): The arm camera as the robot's eye (the --eye switch with its two settings, sensing/arm_eye.py), the look action that replaces sense and observe (sensing/look_action.py, planning/look_domain.py, sensing/look_views.py), and the hiding regions inside objects with a cavity (world/interior_regions.py).
8. [Execution Pipeline](Execution_Pipeline): End-to-end pipeline walkthrough, action handlers, goal modes, the CLI reference and launcher, logging with the curated console, and a concrete scenario.
9. [Wumpus World](Wumpus_World): The 3-D Wumpus world (wumpus/): a PyBullet grid world with pits, a wumpus and a gold bar, a mobile Panda with a head camera, the explore test controller, the LW1 path, and the `run wumpus` launcher mode.

### Reference

10. [Core Data Structures](Core_Data_Structures): All types, dataclasses, and enums with attribute tables, and the run records (ledger rows, world-eye records).
11. [PDDL Domain Reference](PDDL_Domain_Reference): Predicates, derived predicates, actions, the M8 domain and the look domains generated from it, streams, and PDDL/Python alignment.
12. [Evaluation Framework](Evaluation_Framework): The `eval_runner` matrix sweeps, `eval_plotter` figures, the pre-vetted seed corpus, baselines, A/B evaluation between code states, the TAMPURA bridge campaigns, the batch harness of `tampura_on_sb/`, and run data retention.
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

FastDownward, which PDDLStream bundles, runs on Linux, so the pipeline is run under Linux or WSL. One script sets up everything; it needs [uv](https://docs.astral.sh/uv/getting-started/installation/), git, cmake, make and a C++ compiler (for TAMPURA also autoconf, automake and libtool):

```bash
./scripts/setup.sh              # Python environment and PDDLStream (with FastDownward)
./scripts/setup.sh --tampura    # also TAMPURA and its find_dice environment
```

The script is idempotent. It creates `.venv` from `uv.lock` (Python 3.11 with every package pinned: `numpy` 1.x, `pybullet`, `matplotlib`, `pillow`, `scipy` and `open3d` for the pipeline's own segmentation, `pytest`), clones PDDLStream at a pinned commit into `~/.local/share/semantic-boxels/` (`$XDG_DATA_HOME` is respected), builds its FastDownward and links it to `pddlstream_lib` in the repository. With `--tampura` it also clones TAMPURA and `tampura_environments` at the pinned commits into `tampura-work` in that folder, applies the declared import fix (`tampura_bridge/patches/`; the gates declare one more change, a two-line crash fix in TAMPURA's belief counts, `DECLARED_THEIR_CHANGES` in `tools/bridge_gates.py`, which the script does not apply) and installs TAMPURA into the environment (this builds its SymK planner; torch is the CPU-only build). `SB_DEPS_DIR`, `SB_TAMPURA` and `UV_PROJECT_ENVIRONMENT` move the checkouts, the TAMPURA workspace and the environment elsewhere.

The pipeline looks for PDDLStream at `pddlstream_lib` in the repository, then at the sibling directory `../pddlstream_lib`; the `PDDLSTREAM_PATH` environment variable names another location. `matplotlib` is needed by the [evaluation plotter](Evaluation_Framework) (without it the plotter falls back to printing text tables), and Pillow writes the eye images (`--save-screenshots on`; without it none are written). The unit tests run with `uv run pytest`. For the GUI under WSL, export `DISPLAY=:0` and `LIBGL_ALWAYS_SOFTWARE=1` first.

### Running the Full Pipeline

The main entry point is `test_full_pipeline.py`:

```bash
uv run python -u test_full_pipeline.py
uv run python -u test_full_pipeline.py --no-gui --scene random-pairs --seed 0 --goal holding --n-occluders 2
```

By default the terminal shows the curated console (see [The Console](#the-console)). Each run creates a timestamped directory `logs/run_<timestamp>/` with the full log, the run ledger, the boxel registry JSON, the exported PDDL problem, and a `timing_summary.json` metrics artefact (see [The Run Directory](#the-run-directory)).

The process exits with code 0 when the episode succeeds and 1 when it fails; an exception that ends the run exits with 70, a command line that the parser refuses with 2, and Ctrl-C with 130. A combination of switches that `main()` refuses exits with 1 (the grid switches, for example `--grid-scope cells` without `--baseline uniform`) or, where the refusal is raised as an error (`--m8 off`, `--lw1` without `--look boxel`, `--eye fixed` with one of the arm camera's switches), with 70. A headless pre-flight builds the scene before any window opens; a seed whose scene cannot be built is rejected with an error, and seeds are never re-rolled. `python3 test_full_pipeline.py --help` lists every flag (the parser, `parse_pipeline_args`, is in `pipeline_args.py`).

### Common CLI Options

| Flag | Description |
|------|-------------|
| `--no-gui` | Run headless (no PyBullet GUI window) |
| `--setup-only` | Build the scene and the boxels, draw them, and stop before any planning; with the GUI the window stays open for 30 minutes |
| `--log-level smart\|normal\|quiet\|verbose` | Console mode (default: `smart`, the curated console; the other levels print the raw output of the process, with logging at INFO, WARNING and DEBUG level) |
| `--scene default\|mixed\|scalability\|stack\|random-pairs` | Scene preset (default: `default`) |
| `--goal holding\|stack\|find-and-tray-stack` | Goal mode (default: `holding`) |
| `--n-occluders N\|LO-HI` | Blocks that can hide a target: a count, or for `random-pairs` a range drawn per seed, both ends included (default: `1-4` for `random-pairs`, else `3`) |
| `--seed N` | Random seed for procedural scenes (the `random-pairs` scene draws a fresh seed when none is given and prints it) |
| `--hide-from fixed\|arm` | The eye point the scene hides its hidden targets from (`scalability` and `random-pairs`): `fixed`, the fixed overview camera, or `arm`, the arm camera at its start configuration (default: `fixed`) |
| `--baseline semantic\|uniform` | Free-space discretization: semantic octree+merge, or the static uniform grid (default: `semantic`) |
| `--grid-scope free\|all\|cells` | With `--baseline uniform`: `free` (free space only, the default), `all` (the whole workspace), or `cells`, the grid of cells only (the paper's full grid; needs `--look boxel` and loads its own generated domain) |
| `--grid-cell-cm F` | With `--grid-scope cells`: the cell size in cm, exactly, from 0.5 to 80 (default: the biggest object plus 1 cm, rounded up to a whole centimetre) |
| `--grid-hidden-rule any\|5pct\|51pct` | With `--grid-scope cells`: when a cell is unknown, judged by the camera's rays through points strictly inside the cell: with `any` (the default) when at least one tested point lies behind what the image shows, with `5pct` or `51pct` only when more than 5 % or 51 % of all its tested points do |
| `--grid-xy w\|tampura` | With `--grid-scope cells`: the x and y region the grid is cut from, before the cut at the arm's reach: `w`, the table window (default), or `tampura`, TAMPURA's visibility region (the `find_dice` bridge only) |
| `--grid-merge off\|on` | With `--grid-scope cells`: `on` is voxbox, the cells merged into boxels right before every plan call (default: `off`) |
| `--grid-look cell\|group` | With `--grid-scope cells`: aim each look at one unknown cell (default), or at a group of unknown cells that share faces; not with `--grid-merge on` |
| `--max-plan-time S` | Per-call PDDLStream time budget in seconds (default: `1800`) |
| `--m8`, `--m9`, `--m10`, `--pick-aperture-from-pose`, `--sense-over-region` `off\|on` | The model tweaks described below (each defaults to `on`) |
| `--m7 off\|on` | M7, described below (default: `on`) |
| `--look on\|boxel\|centred` | The look action: `boxel` (the look from a free-space boxel; `on` means the same) or `centred` (the camera straight over the object the look is about); needs `--m8 on` (default: `boxel`) |
| `--eye arm\|fixed` | `arm`: every image, the first one included, comes from the arm camera at the start configuration; `fixed`: the table's fixed camera is the only camera (the thesis camera setup; needs `--look boxel`, takes none of the arm camera's switches) (default: `arm`) |
| `--eye-start-joints a1,...,a7` | With `--eye arm`: the start configuration, one angle in radians per arm joint (default: empty, which takes the caller's home joints, else `arm_eye.TABLE_START_JOINTS`, 30 degrees below the horizon) |
| `--eye-start-tilt DEG` | With `--eye arm` on our table: the start view's tilt in degrees below the horizon, from -10 to 90; it takes the place of `--eye-start-joints` |
| `--interior-regions off\|on` | The space under an object whose class declares a cavity is a hiding region, searched by moving the object away (default: `on`) |
| `--pick-blockers off\|on` | Before every plan, test whether the hand's way down to a pick meets another body, and let such a body block the pick until a plan moves it; needs `--look boxel` (default: `off`) |
| `--lw1 off\|literals\|fluents` | Plan the boxel look with LW1's planning model, written by hand as PDDL (needs `--look boxel` and `--pick-blockers off`; default: `off`) |
| `--grip-squeeze-mm F` | How far inside the measured width the pick's close holds the pads, in millimetres (default: `0.5`) |
| `--save-screenshots off\|on` | Save the eye images in the run directory (default: `off`) |
| `--gui-page off\|on` | Under the GUI: our window without PyBullet's panels and a browser page beside it (default: `off`; a window run of `run boxels` or `run tampura` turns it on) |
| `--world-counts auto\|on\|off` | Count drops and collisions for the run's record (default: `auto`: on in every run, headless or under the GUI) |

The model tweaks are switches on the pose-aware parts of the pipeline. `--m8` turns on the pose-gated pick: the planner commits to a pick only when the object's pose radius is within the pinch margin, otherwise it plans a look at the object first. M8's domain (`pddl/domain_pddlstream_m8.pddl`, with its `sense` configurations that keep the arm out of the camera's view and its wrist-camera `observe` action) is the base the look domains are generated from, and a look run needs `--m8 on`, so `--m8 off` is refused. `--m9` fits grasps to the object's yaw and extents instead of using the AABB grasp candidates. `--m10` makes a failed pick that touched the target set its pose to unknown instead of retrying inside the action. `--pick-aperture-from-pose` opens the pads to the pinch half-width plus the pose uncertainty plus 8 mm (capped at the finger limit). `--sense-over-region` and `--m7` belong to the `sense` action: the first plans a sense from the target's pick configuration over the region, the second keeps a rediscovered body's still-hidden fragments and, when a sense finds the same registered body in a region for the third time, suspends that region for 120 s (`execution.M7_SUSPEND_S`) instead of marking it empty. The look action does not call either path, so a run with the look (every run) is not changed by them; the flags stay so that commands that name them parse. With a switch `off`, the pipeline runs without that tweak, where the tweak applies. See [Planning System](Planning_System) and [PDDL Domain Reference](PDDL_Domain_Reference) for the planner and the domain behind them. The look action, the arm camera and the interior regions are described in [Look and Arm Camera](Look_and_Arm_Camera).

The full flag set (scene sizing, stacking, the pick fixes `--grasp-width-outline`, `--grasp-fit-first`, `--grasp-aim-fitted` and `--fitted-size-uncapped`, `--pick-arrival-check`, `--pick-floor-mm`, `--seen-rule`, `--depth-noise`, `--truth-tripwire`, `--slip-fixes`, `--planner` and `--task-search`, baseline tuning) is in the CLI reference of [Execution Pipeline](Execution_Pipeline); the scene presets are described in [Scene Environment](Scene_Environment).

### The Console

The default `--log-level smart` shows a curated console (`console/console_ui.py`: the words are in `console/console_phrases.py`, the drawing in `console/console_screen.py` and the narration in `console/console_narration.py`) instead of the raw output of the process. A banner opens the run, then the robot speaks in the first person: what it is starting, what it sees, what it thinks about before each plan and what the plan intends, one line per step with how the step went, the notable observations under the step, warnings, and a closing verdict with one line of statistics. While the robot is busy, an animated colour pictogram of the action (the sprites in `console/console_art.py`, generated by `tools/sprite_tool.py` from `tools/sprites/`) is drawn beside a status line once the activity has lasted 0.3 s, and erased when the activity ends. A terminal of at least 48 columns and 12 rows gets this full view, a smaller terminal gets a one-line status, and a captured console (a file or a pipe) gets plain text without colour or animation. `NO_COLOR` and `FORCE_COLOR` switch the colour off or on, and `SB_CONSOLE_ASCII=1` (or a locale without UTF-8) swaps the glyphs for ASCII stand-ins. A step into the space under an object is told as moving to or picking from "the space under" it. With the page beside the window (`--gui-page on`, see [The One-Word Launcher](#the-one-word-launcher)) every change of the hidden regions is also written to the run log as one line (`console/shadow_report.py`; never to the curated console).

Everything else the process writes goes to files: the narration to the run log, and the raw stdout and stderr of the whole process (PyBullet's messages, PDDLStream's iteration dumps, FastDownward) to `<run_dir>/console_debug.log`. A start that fails before the run directory exists keeps that file in `~/.cache/semantic_boxels/` and names it. The entry points install the console at the top of the module, before PyBullet is imported; `console/run_logger.py` attaches it to the run and feeds it the ledger events, every line the pipeline prints (most of which show nothing) and the run outcome; what each of these becomes on the screen is decided in `console/console_narration.py` with the phrases and line patterns of `console/console_phrases.py`. A task other than boxels and tampura, the Wumpus world ([Wumpus World](Wumpus_World)) and Doors (`doors/console_words.py`), plugs its own words, drawings and sound effects into the console through console_ui.set_task; without one the words above stay. The console presents what the pipeline reports and feeds no decision. While it is installed, Ctrl-C ends the process at once. The levels `normal`, `quiet` and `verbose` print the raw output of the process, with logging at INFO, WARNING and DEBUG level; the log file captures everything at every level.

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
| `timing_summary.json` | The metrics artefact: outcome, exit reason, plan count, planning times, voxbox's merge times (`total_merge_time_s`, `per_call_merge_time_s`, not part of the planning time; 0 and empty without `--grid-merge on`), boxel counts, and the drop and collision counts of world/world_counts.py (drops, collisions, how each was detected, clean_success, partial_success with its reasons; see [Evaluation Framework](Evaluation_Framework)), the counts of the own segmentation (`own_segmentation`) and, with `--truth-tripwire`, the reads of simulator truth by label (`truth_reads`), and with M7 on m7_suspend_s and m7_suspensions (every suspension's region, bodies, start, planned end and end in seconds from the ledger's opening, and how it ended) |
| `eye.log`, `eye.jsonl` | Textual snapshots of world, belief and camera view at every decision and observation point; `tools/eye.py` queries them by plan, step or time |
| `telemetry.log`, `telemetry.jsonl` | Frame-level poses, velocities, contacts and physical events; on by default for headless runs, off under the GUI (`--telemetry`, `--no-telemetry`) |
| `eye_<k>_camera.png`, `eye_<k>_gui.png` | The eye images; saved only with `--save-screenshots on` (`BOXEL_EYE_IMAGES=0` vetoes them even then) |

A bridge episode adds `bridge_episode.json` and `g13_runtime.json` in its save directory and keeps this run directory under `ours/`. `tools/episode_metrics.py` puts the time and action metrics of several runs side by side.

Two scripts prune run data. `tools/prune_runs.ps1` compresses a run directory's `.log`, `.jsonl`, `.pkl`, `.pddl`, `.sas` and `.txt` files after one day and deletes the directory after 14 days (a directory that holds a git-tracked file is never touched), and `tools/prune_screenshots.ps1` deletes eye and capture images after 7 days. Both are dry runs unless called with `-Apply`.

### The One-Word Launcher

On Windows, `run.ps1` at the repository root starts a run in WSL with one word. Run it from the repository root as `.\run.ps1`; the examples below write `run` for that command (`run tampura -Seed 7` is `.\run.ps1 tampura -Seed 7`). The word is `boxels` (our own scene, the default when none is given), `tampura`, `wumpus` or `doors`. The script takes the checkout from its own place; the interpreter (`$PY`) and the TAMPURA workspace that `run tampura` uses are set at the top of the script and in its `tampura` command, are the author's, and need editing on another machine. On Linux, `run.sh` is the same launcher in bash (see [Execution Pipeline](Execution_Pipeline#launcher)); it takes the same words and most of the flags, in Linux spelling or in `run.ps1`'s (`--seed 7` and `-Seed 7` both work); `-Tilt`, `-Layout`, `-NoPage` and `-LoosePage` are `run.ps1`'s only. `run.sh` hands a flag it does not know to the pipeline as it is, so there the tilt is the pipeline's own `--eye-start-tilt 20`, the layout is the environment variable `SB_BLOCK_LAYOUT`, and the page is asked for with `--gui-page on` (the run prints the page's address). `SB_PYTHON`, `SB_TAMPURA` and `SB_LOCK` set its paths. A window run of `run boxels` splits the screen between the simulator (right two thirds) and a browser page (left third); `-LoosePage` and `-NoPage` change that.

```powershell
run                         # the same as run boxels
run boxels                  # our own random-pairs holding scene in the GUI, a seed drawn at random and printed
run boxels -Seed 3 -Headless
run boxels -Scene stack -Goal stack -Occluders 0
run boxels -Look centred    # the object-centred look instead of the look from a boxel
run boxels -Eye fixed       # the thesis camera setup: the table's fixed camera is the only camera
run boxels -Tilt 20         # the arm camera's start view 20 degrees below the horizon (-10 to 90; without it 30)
run boxels -Layout mustmove_arm -Seed 9001   # a named block layout of our table
run boxels -Args '--n-extra-distractors 1'    # more pipeline flags, as one quoted string
run tampura                 # TAMPURA's find_dice through the bridge, in the GUI, a seed drawn at random and printed
run tampura -Seed 7         # that seed
run tampura -Seed [118, 102, 103] -Gen   # several seeds one after another, each on a scene from TAMPURA's own generator (seeds 100 to 339)
run tampura -Draw boxels    # the GUI also draws the boxels (lines and labels only: nothing is added to the world or to a camera image)
run tampura -Draw cameras     # its own window with what the arm camera saw at its latest render (`-Draw boxels,cameras` does both)
run tampura -Headless       # no GUI, the console only: a diagnostic run, never scored
run wumpus -Seed 3 -Size 10   # the 3-D Wumpus world on a 10 x 10 grid (default 5), explore controller, in the GUI
run doors -Size 13 -Seed 1  # the Doors benchmark of LW1, hidden state 1 at 13 x 13, our arm in the console and a 3-D window
run ps                      # the pipeline processes alive in WSL
run kill                    # ends the runs that run started (the others are named and left alone)
run help                    # the full list; -DryRun prints the command instead of running it
```

Every form of `run boxels` runs `test_full_pipeline.py` with the paper's setup: `--look boxel --eye arm --interior-regions on --hide-from arm`, so that the targets are hidden from the arm camera's start view and the robot has to search, on `--scene random-pairs --goal holding --n-occluders 1-4` unless the switches below change them. `-Eye fixed` (for `run boxels` only) gives `--eye fixed --hide-from fixed` instead; `-Look boxel|centred|on` passes `--look`; `-Scene`, `-Goal`, `-Occluders` (a count or a range `LO-HI`) change the scene; `-Tilt` passes `--eye-start-tilt` and needs the arm camera; `-Layout uniform|damage|middle|mustmove_arm|mustmove_fixed` sets `SB_BLOCK_LAYOUT` (`world/world_placement.py`), where the two `mustmove` layouts are fixed instances, one row of `world/mustmove_instances.json` per seed, each with a block that has to be moved before the cube can be seen and, by the geometric checks the row records (`proof`), no free 20 cm cell in reach (seeds 9001 to 9060 with the arm camera, 9101 to 9160 with `-Eye fixed`; `world/mustmove_scenes.py`). `run tampura` passes `--look` and `--eye` only when they are named, and the bridge driver's own defaults are the same setup; `-Eye fixed` is refused there. A refusal exits with code 1 or 2. A list of seeds runs one seed after another and ends with one line per seed; closing a GUI window goes on with the next seed and Ctrl-C stops the list. Further switches: `-Squeeze <mm>` sets the pick squeeze, `-Screenshots` saves the eye images, `-Music` and `-Sfx` turn on the console's sound, and `-Voice` lets Windows' voice read the narration. `-Size N` is the grid size of `run wumpus` (default 5; see [Wumpus World](Wumpus_World)) and of `run doors` (odd, 5 to 19), where `-Seed` is LW1's hidden state (without `-Seed` one from 1 to 10 is drawn); `-Args '--system lw1'` runs LW1 itself on the same state (its path replayed in the window), `-Args '--show-truth'` marks the real doors in the window, and `-Args '--view grid'` prints the plain grid. `run doors` reads LW1's benchmark files and, for `--system lw1`, runs LW1's binary; both are outside this repository.

A window run of `run boxels` or `run tampura` asks the run for the page beside the simulator's window (`--gui-page on`): our own window without PyBullet's panels and a browser page that shows the console's lines, the three pictures of the robot's camera (image, depth, segmentation) and the boxels. `-NoPage` leaves it out. For `run boxels` the screen is measured at the start and split between the page and the simulator; `-LoosePage` gives the page a window of its own. For `run tampura` the page is held beside the window their environment opens. `-Draw cameras` (for `run tampura` in the GUI) opens `tools/camera_view.ps1` in a window of its own, flush right on the primary screen: what the arm camera saw at its latest render (the bridge's only camera; the window calls it `wrist`), as its image, its depth and its segmentation, captioned with the render count and the plan, step and action it belongs to, while the GUI also draws the camera's view volume. The run only reads what each render returns and writes the pictures to a `cameras/` folder in its save directory; the window closes 20 s after the run ends. `run boxels`, `run wumpus` and `run doors` have their own displays and ignore `-Draw`, as does `-Headless`. A `run tampura` episode writes its files to a `gui_runs/<watch|headless>_s<seed>_<stamp>` folder under the repository's local `archive/` directory (git-ignored); a `run boxels` run writes `logs/run_<timestamp>/`; `run wumpus` and `run doors` write to folders of their own.

Every run starts under `flock` on one pipeline lock file in WSL, because two episodes at once race on PDDLStream's temp directory: a run waits while another episode holds the lock and says which one. The launcher refuses to start while another run that `run` itself started is alive. `run ps` lists the pipeline processes, marks those started by `run` and a run whose window was closed, and names what holds or waits for the lock; `run kill` ends only the runs `run` started (they carry `SB_RUN` in their environment) and names the other processes it leaves alone. Closing the GUI window or pressing Ctrl-C ends the run for good. A closed PyBullet window leaves its client busy-waiting at full CPU and the process alive after its terminal is gone, so the launcher polls the run as a child process, watches the window and, when it disappears, ends the run with the help of `tools/run_procs.sh` (which also does the listing and the killing behind `run ps` and `run kill`, and recognises `run_wumpus.py`, `show_doors.py` and `run_planner.py` among the pipeline processes). The launcher's desktop icon is `tools/boxels.ico`.

### Running on TAMPURA's find_dice (the Bridge)

`tampura_bridge/run_bridge_on_finddice.py` runs the pipeline inside TAMPURA's `find_dice` environment, one seed per run. It needs TAMPURA's `tampura` and `tampura_environments` checkouts on `PYTHONPATH` (`tools/bridge_gates.py` pins each of them to one commit) and runs from TAMPURA's `tampura_environments` directory, in the environment that `./scripts/setup.sh --tampura` builds, with TAMPURA's dependencies:

```bash
PYTHONHASHSEED=0 PYTHONPATH=<repo>:<pddlstream_lib>:<tampura>:<tampura_environments> \
  python <repo>/tampura_bridge/run_bridge_on_finddice.py --global-seed 0 --vis 0
```

The driver also takes `--slip-fixes` (the die-slip fixes of `acting/slip_fixes.py`: four on by default, `none` for the base arm), `--draw` (`boxels`, `cameras`, or both as a comma list), `--gui-page on` (the page beside the window, with `--vis 1`) and `--allow-g19-mismatch`. It passes the pipeline's `--look` (`on`, `boxel`, `centred`; default `boxel`), `--eye` (`arm`, the only value; default `arm`), `--interior-regions` (default `on`) and `--m7` (default `on`) on, together with the model tweaks, the pick fixes, `--pick-blockers`, `--lw1`, `--task-search`, `--grip-squeeze-mm`, `--corridor-test` and the search settings, and records them with the other switches (`look` and `eye` always, at their defaults too). It also passes the discretization flags `--baseline` (`semantic` or `uniform`), `--grid-scope` (`free` or `cells`), `--grid-merge`, `--grid-cell-cm`, `--grid-hidden-rule` and `--grid-xy` on, so the full grid of cells (`--baseline uniform --grid-scope cells`) and voxbox (plus `--grid-merge on`) run on `find_dice` too; there the grid ends 8.1 cm above the table, and `--grid-xy tampura` cuts it from TAMPURA's visibility region instead of the bridge's workspace window (a place stays inside that window). The arm starts at the home joints of TAMPURA's environment (`DEFAULT_ARM_POS`), the start configuration of the first image; the images are the simulator's own (their environment opts out of the pipeline's own segmentation, `tampura_bridge/env_adapter.py`). See [Look and Arm Camera](Look_and_Arm_Camera). It seeds the global random generators as TAMPURA's own `run_planner.py` does, builds TAMPURA's environment, checks that the loaded scene is the one pinned for the seed (a headless run stops on a mismatch unless `--allow-g19-mismatch 1` is given; a GUI run goes on and is never scored), registers a single action schema (`boxel_episode`) whose execution runs our whole episode inside TAMPURA's executing world, and runs TAMPURA's rollout with `BoxelBridgePolicy`. The terminal observation is built from physical readback alone (`tampura_bridge/scoring.py`: what the finger pads hold, the arm joints), and TAMPURA's own reward reads it. The driver combines that reward, the error state and the ledger gates into one outcome field; its exit code is 0 exactly when the outcome is success. The episode record also carries the drop and collision counts of `world/world_counts.py`.

The bridge's honesty contract (no welds, teleports or ground-truth reads, no plan post-processing, TAMPURA's seeds and scene files untouched) is enforced by the static gates in `tools/bridge_gates.py` and the runtime hooks in `tampura_bridge/gate_hooks.py` and `tampura_bridge/g13_runtime.py`. `tools/_bridge_campaign.py` runs the comparison: TAMPURA's own policy, timed by `tools/run_tampura_timed.py`, and our pipeline through the bridge on TAMPURA's seeds 0 to 19, serial and interleaved per seed, each episode under one 900 s wall cap and into a folder that starts empty (a folder that already holds an earlier run is renamed to `<name>.stale<k>`). TAMPURA's record also carries the standard success test, read from the physical readings of its final world (`tampura_bridge/final_world.py`). `tools/_bridge_report.py` turns a campaign directory into the paired per-seed table, an exact test on the discordant seeds, and the time statistics. `tools/gen_scene_eval.py` runs both arms on scenes made by TAMPURA's own generator; `--o-args` hands extra pipeline flags to our arm as one quoted string (for example `'--look boxel --eye arm --interior-regions on'`) and records them in `metadata.json`. Slurm job scripts for the cluster runs are in `tools/cluster/`. `tampura_on_sb/` runs the other direction: TAMPURA's planner, its `find_dice` task model and `find_dice.yml` on the scene that `run boxels` builds, read into TAMPURA's frame, with their Panda; its glue is six switches (`--sb-camera`, `--sb-hide-from`, `--sb-start`, `--sb-floor`, `--sb-goal`, `--sb-grasps`, which `--sb-setup c2` sets together), `tampura_on_sb/batch.py` runs the arms named by `--arms` on every seed, one episode at a time under the pipeline lock and with a memory guard: by default `S,T`, our pipeline as `run boxels` runs it and then TAMPURA's planner; the other arms of our pipeline are `U` (the uniform free-space grid), `G` (that grid over the whole workspace), `C` (the full grid of cells) and `V` (voxbox), and `S` always runs first, `tampura_on_sb/analysis.py` writes the summary tables, and `tampura_on_sb/watch.ps1` watches one episode in a window (see `tampura_on_sb/README.md`). The plan and the decision records are in `docs/PAPER_AUDIT.txt` (the restart plan for running our pipeline on TAMPURA's find_dice, with its dated entries).

### Running the Evaluation Sweep

```bash
uv run python evaluation/eval_runner.py --matrix smoke          # 1-cell sanity check
uv run python evaluation/eval_runner.py --matrix scalability    # 180-cell scalability sweep
uv run python evaluation/eval_plotter.py eval_results/sweep_<timestamp>_<matrix>/aggregated.csv
```

See [Evaluation Framework](Evaluation_Framework) for the matrix presets, output schema, and figures. The runner starts the pipeline once per cell, headless, with `--log-level quiet` and a timeout of 300 s per cell (`--timeout`), takes the summary only from the run directory that cell created (a cell whose scene the pre-flight rejects never takes another cell's summary), every row carries `drops`, `collisions` and `clean_success`, and a cell whose process exits with a code other than 0 or 1 (an exception in `main()` exits with 70) is a crash row (`exit_reason` `crash_exit<code>`) that keeps the last 20 lines of stderr in `stderr_tail`. The matrices' `baseline` axis is `semantic` or `uniform`; any other pipeline flag, such as a grid scope or a cell size, goes to every cell through the repeatable `--extra-arg`. The seed-for-seed comparison of the code at two git states is described under A/B Evaluation Between Code States in [Evaluation Framework](Evaluation_Framework).

---

## Technology Stack

| Component | Technology | Purpose |
|-----------|-----------|---------|
| Physics Simulation | PyBullet | Rigid-body dynamics, collision detection, raycasting, camera rendering |
| Robot | Franka Emika Panda (7-DOF) | Manipulation in the simulated environment |
| Task Planner | PDDLStream + FastDownward | Integrated task and motion planning |
| Spatial Reasoning | Custom (Python + NumPy) | Shadow calculation, octree subdivision, cell merging, the grids of cells and voxbox |
| Perception | Custom (NumPy, SciPy, Open3D) | The pipeline's own segmentation of depth and colour images: table plane, clusters, names from the object models |
| Motion Planning | RRT-Connect | Collision-free joint-space trajectories |
| Inverse Kinematics | PyBullet IK (null-space) | End-effector positioning with joint-limit constraints |
| Logging and Console | `RunLogger`, `console_ui` (custom) | Timestamped output capture, the run ledger, artefact archiving, the curated terminal console |
| Evaluation | `eval_runner` / `eval_plotter` (custom) | Matrix sweeps, metrics aggregation, figures |
| TAMPURA Bridge | `tampura_bridge/`, `tools/bridge_gates.py` | The pipeline inside TAMPURA's `find_dice` environment, with static and runtime gates |
| Launcher | `run.ps1` (PowerShell, WSL), `run.sh` (bash) | One-word start of a run or of a list of seeds, process listing and clean-up |
| TAMPURA planner on our table | `tampura_on_sb/` | TAMPURA's planner and task model on the scene of `run boxels`, with a batch harness and its tables |
| Die-slip fixes | `acting/slip_fixes.py`, `tools/slip_eval.py` | The switch registry of the fixes that keep a carried body in the pads, and their evaluation |

---

*This wiki documents the Semantic Boxels codebase as of 2026-12-13 (branch `main`, commit `58bd2d7`). For the current list of open issues and their resolution status, see [Known Issues and Roadmap](Known_Issues_and_Roadmap); the audit record in the repository is `docs/PAPER_AUDIT.txt`.*
