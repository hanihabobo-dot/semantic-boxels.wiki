[Back to Home](Home)

# Evaluation Framework

## Overview

The evaluation framework is the offline tooling that produces the quantitative results of the thesis and of the paper built on it. It is the evaluation framework that Section 5 of the thesis proposal requires: metrics, baselines and a batch runner. It runs the [pipeline](Execution_Pipeline) across a matrix of scene configurations, aggregates the per-run metrics, and renders figures and summary tables. Three further tools compare code states, compare the system with TAMPURA on TAMPURA's own task, and read the metrics of a single run.

All of the tools are standalone: the pipeline imports none of them.

| Tool | Role |
|------|------|
| `eval_runner.py` | Runs a **matrix sweep**: spawns the pipeline once per cell and aggregates the metrics. |
| `eval_plotter.py` | Reads the aggregated CSV and writes figures and summary tables. |
| `collect_eval_corpus.py` | Builds `eval_corpus.json`, a pre-vetted set of random seeds for fair cross-baseline comparison. |
| `tools/_eval_ab.py` | The harness of the `/eval` skill: the same seeds on the current code and on earlier git states, one resumable JSON per arm. |
| `tools/_bridge_campaign.py`, `tools/_bridge_report.py` | The paired campaign of TAMPURA and this system on TAMPURA's `find_dice` task, and its report. |
| `tools/episode_metrics.py` | The time and action metrics of one run directory, several runs side by side. |

---

## The Metrics Artefact

Every pipeline run writes a `timing_summary.json` into its `logs/run_<timestamp>/` directory (produced by `report_run_outcome()`, see [Execution Pipeline](Execution_Pipeline)). It is the single source of evaluation data for the sweeps. Its fields include:

- `run_config`: the effective configuration of the run. It holds the scene, the numbers of occluders, targets and hidden targets the scene builder actually spawned, `seed`, `goal`, `baseline`, `min_boxel_size` (requested) and `effective_min_boxel_size` (used), `planner`, the model switches `m8`, `m9`, `m10`, `pick_aperture_from_pose` and `sense_over_region`, `grip_squeeze_mm` and `log_level`.
- `success`, `exit_reason`, `plan_count`, `n_sense_actions`.
- `total_planning_time_s`, `per_call_planning_time_s` (one entry per `plan()` call).
- `physical_failures_per_action`, `physical_failures_at_goal`.
- `integrity_events`, `n_integrity_events`, `integrity_event_kinds`: the verdicts of the world-integrity monitor. A success with such events is reported as not clean.
- `stack_fail_counts`, `blocked_giveup_shadows`, `pick_giveup_objects`: the give-up bookkeeping.
- `m8`: the number of observe actions, the parked regions and per-plan view statistics (present when M8 is on).
- `n_object_boxels`, `n_shadow_boxels`, `n_free_space_boxels` (end of run), and `boxel_counts_per_replan`.
- `boxel_volumes_object` / `_shadow` / `_free_space`.
- `n_init_state_facts`, `n_facts_by_predicate` (from the last `plan()` call).

`exit_reason` names why a failed episode ended: `all_searched`, `planner_failed`, `no_plan_binding_death`, `no_plan_while_holding`, `pick_giveup`, `stack_giveup`, `home_not_reached`, `knocked_off_table`, `target_lost` or `physics_mismatch`, or `timeout` when the loop ended without a give-up. The runner records `timeout` for a cell it kills at its limit, `crash_exit<N>` for an exit status other than 0 or 1, and `no_summary` when it finds no summary. [Execution Pipeline](Execution_Pipeline) describes how `report_run_outcome()` classifies a run.

`eval_runner.py` collects these artefacts; `eval_plotter.py` consumes their aggregation. The model tweaks M8 to M10 (`--m8`, `--m9`, `--m10`, `--pick-aperture-from-pose`) and the sense over the region (`--sense-over-region`) are switches that default to on, and the pick squeeze defaults to 0.5 mm (`--grip-squeeze-mm`). A sweep therefore runs with them on; `--extra-arg=--m8 --extra-arg=off` (and so on) sweeps without one.

### The Run Directory

`logs/run_<timestamp>/` holds everything a run writes. Which files exist depends on the console level and on the switches.

| File | Content | Written |
|------|---------|---------|
| `run_<timestamp>.log` | The full log (DEBUG and above) with the run's stdout. | Every run. |
| `timing_summary.json` | The metrics artefact above. | Every run that reaches its closing report. |
| `ledger.jsonl` | The append-only event stream, one JSON object per line (`t` on the monotonic clock, `wall`, `kind`, and the plan and step number while a step is open): every `plan()` result, every dispatched step and how it ended, the runtime motion re-solve before a move, the commanded place target, the sense and observe results, and one provenance row per belief change of a shadow fragment. | Every run. |
| `eye.log`, `eye.jsonl` | The world eye: one snapshot per decision and observation point with the true and the believed poses, the camera view as text and the planner's facts. `tools/eye.py` selects a snapshot by index, plan, simulation step, wall time or tag. | Every run that gets as far as building the planner. |
| `telemetry.log`, `telemetry.jsonl` | Frame-level poses, velocities, contacts and physical events. | Headless runs by default, GUI runs with `--telemetry`, never in sweeps (`--no-telemetry`). |
| `console_debug.log` | The raw stdout and stderr of the whole process. | Only at `--log-level smart`, the default. |
| `eye_<k>_camera.png`, `eye_<k>_gui.png` | The robot's camera at each eye snapshot and, in a GUI run, the GUI view. | Only with `--save-screenshots on`, and never when the environment variable `BOXEL_EYE_IMAGES` is `0`. |
| `boxel_data.json`, `problem_debug.pddl`, `problem_initial.pddl` | The initial boxel registry, and the initial PDDL problem as the planner exports it (`problem_debug.pddl`) with a copy of it (`problem_initial.pddl`). | `boxel_data.json` in every run, the two problem files in every run that reaches planning. |

The default console level shows the curated console and writes the raw stream to `console_debug.log`, so a harness that parses a run's output selects a raw level: the sweep runner uses `quiet`, the A/B harness `normal`. The images are debugging aids. The cluster job scripts and the campaign harness export `BOXEL_EYE_IMAGES=0`, which vetoes the images whatever the run asks for. A bridge episode writes the same files to `<save-dir>/ours/run_<timestamp>/` with an empty `run_config`; `bridge_episode.json` in the save directory records the switches, TAMPURA's rewards and time deltas, the gate results and the outcome field.

`tools/episode_metrics.py RUN [RUN ...] [--json OUT.json]` reads these records and prints the time and action metrics of one or several runs side by side, with the change of the last run against the first: wall time (ledger open to close), the bridge's loop time, the number of `plan()` calls with the planning time of the first call and the mean of the rest, the time spent building the M8 init facts, execution time, the counts and times of moves, picks, places, senses and observes, the returns to a view configuration before a sense, and the outcome. Everything comes from the run's own records; nothing is recomputed from the simulator.

---

## Matrix Sweeps (`eval_runner.py`)

A **matrix** defines a set of evaluation **cells**. Each cell is a single pipeline configuration: a combination of scene, goal, scene size, seed, baseline, and (optionally) a boxel-size axis. `eval_runner.py` iterates the cells one at a time, runs each one, and aggregates the results. A preset given as one dict is expanded as a cartesian product; a preset given as a list is the union of its sub-matrices.

### Matrix Presets

Selected with `--matrix`:

| Matrix | Cells | Shape |
|--------|-------|-------|
| `smoke` | 1 | 1 occluder, 1 target, 1 seed, semantic, holding: a runner sanity check. |
| `scalability` | 180 | `n_occluders` 1-6 x `n_targets` 1-3 x 5 seeds x {semantic, uniform}, `scalability` scene, holding goal. The hidden count is the smaller of targets and occluders. |
| `default` | 60 | 3 (scene, goal) pairs, (default, holding), (stack, stack) and (default, find-and-tray-stack), x 10 seeds x {semantic, uniform}. The stack cells build a tower of 3 cubes. |
| `random-pairs` | 70 | A random-pairs sub-tier (60 cells: `n_occluders` 2-4 x 5 seeds x {holding, find-and-tray-stack} x 2 baselines) plus a stack sub-tier (10 cells: 5 seeds x 2 baselines, tower of 3). |
| `scalability-vs-time` | 810 | The anytime sweep over the first 30 corpus seeds. Random-pairs with {holding, find-and-tray-stack} and stack with the stack goal, each at difficulty 2-4 (`n_occluders`, or the tower height on stack). Semantic runs at the default floor and at 0.05 m, uniform once. |
| `scalability-vs-resolution` | 540 | The coarse end of the resolution axis, semantic only, 30 corpus seeds: floors of 0.135 and 0.18 m on random-pairs, 0.09 and 0.12 m on stack (1.5 and 2 times the default floor). |
| `resolution-mbs01` | 270 | Semantic with a 0.10 m floor, 30 corpus seeds. |
| `resolution-fine` | 540 | Semantic with floors of 0.01 m and 0.001 m, 30 corpus seeds. A floor of 0.001 m subdivides every mixed octree node to a depth of about 10, so a cell takes minutes to hours and many hit the timeout; those stay in the sweep as `timeout` rows. |
| `canonical-full` | 2160 | The union of `scalability-vs-time`, `scalability-vs-resolution`, `resolution-mbs01` and `resolution-fine`: one pass into a fresh output directory yields the single `aggregated.csv` from which the plotter regenerates every figure. |

The four corpus presets and `canonical-full` take their seeds from the first 30 entries of `eval_corpus.json`; `--seeds` replaces them. The time budget is not a matrix axis: run these presets once with `--timeout 1800` and read shorter budgets off `wall_clock_s`. `EVAL_SUMMARY.md` narrates the full run of `scalability-vs-time` over 100 corpus seeds (2700 cells, 2026-05-20).

### Running a Sweep

For each cell, `eval_runner.py`:

1. Builds an argv via `cell_to_argv()`: always `--no-gui`, `--scene`, `--seed`, `--goal`, `--baseline`, `--log-level quiet` and `--no-telemetry` (the telemetry recorder samples the simulator at every step, and the sweep measures wall-clock). Then come the knobs the scene consumes: `--n-occluders`, `--n-targets` and `--n-hidden` for `scalability`; `--n-occluders` for `random-pairs`; `--stack-height`, which takes the `n_occluders` axis, for `stack`. A cell that carries a boxel size adds `--min-boxel-size`, `--unit-costs` is added when set, and every `--extra-arg` follows.
2. Runs `python test_full_pipeline.py <argv>` as a **subprocess** (`subprocess.run` with a timeout) in the current directory, so the runner is started from the repository root. A subprocess is used, not an import, so each cell gets a clean PyBullet state and a failing cell cannot poison the next.
3. Takes the newest `logs/run_*/timing_summary.json` written no earlier than one second before the launch, copies it into the cell directory and adds `wall_clock_s`, the subprocess wall time with interpreter start-up included. A cell that times out, exits with a status other than 0 or 1, or leaves no summary gets a stub instead: its own cell fields, `success=False`, `wall_clock_s` and an `exit_reason` of `timeout`, `crash_exit<N>` or `no_summary`.

Cells run strictly one after another. Start no GUI or other pipeline run while a sweep is running: two pipeline processes share pddlstream's temp directory and distort the wall-clock budgets.

Before the first cell the runner checks that its interpreter imports `numpy` and `pybullet`, and exits with status 2 if it does not; `scripts/_run_in_wsl.sh` runs a command in the project's WSL environment. The exit status is 0 when every cell succeeded and 1 otherwise. `--skip-existing` reuses a cell's existing `timing_summary.json`, stubs included (crash-resume).

**Seeds are strictly pinned.** A cell runs the seed it names or fails. Before the real run, `test_full_pipeline.py` builds the scene in a headless client; a seed whose scene cannot be built, or whose find-and-tray-stack scene lacks at least one visible and one hidden target, is rejected with a `[pre-flight] seed N rejected` line on stderr and the process exits with status 1 before it creates a run directory. The pre-flight judges constructibility and the tray-stack role split only; it does not judge whether a scene is winnable. A cell that exits before it creates a run directory has no summary of its own, so sweep seed lists must be **pre-vetted** (see the corpus below), or such cells counted explicitly as scene failures. Anything else silently shrinks an arm's effective N. `--allow-unwinnable` downgrades the tray-stack role-split rejection to a warning for inspection; it is never used in a sweep.

### Output Layout

A sweep writes to `eval_results/sweep_<timestamp>_<matrix>/`:

```
sweep_<timestamp>_<matrix>/
├── matrix.json              # the preset name and full cell list
├── cells/
│   └── <cell_tag>/
│       ├── timing_summary.json   # per-cell metrics (or the stub)
│       ├── stdout.log            # subprocess stdout+stderr
│       └── run_dir.txt           # path to the logs/run_<ts>/ directory
├── aggregated.csv           # flattened metrics, one row per cell
└── aggregated.jsonl         # same, including list-valued fields
```

The cell tag is `randpairs_occ<n>_seed<s>_<goal>_uc<0|1>_<baseline>` for the random-pairs scene and `occ<n>_tgt<t>_hid<h>_seed<s>_<goal>_uc<0|1>_<baseline>` for the others, with `_mbs<size>` appended when the cell sets a boxel size. A timed-out cell has no `stdout.log`, and only a cell with a summary has a `run_dir.txt`. The cell directory keeps its own copy of the summary: the run directory it points to is removed by the retention policy after 14 days (see Run Data Retention).

### Aggregated Output Schema

`aggregated.csv` has a stable set of primary columns:

`scene`, `n_occluders`, `n_targets`, `n_hidden`, `seed`, `goal`, `unit_costs`, `baseline`, `uniform_cell_size`, `success`, `exit_reason`, `plan_count`, `total_planning_time_s`, `wall_clock_s`

followed by every other field found in the cell summaries, sorted by name: the `run_config` entries (each becomes a column), the boxel counts, the init-fact counts, and the integrity and give-up fields. The list-valued and dict-valued fields (`per_call_planning_time_s`, `physical_failures_per_action`, `physical_failures_at_goal`, `n_facts_by_predicate`, `boxel_volumes_*`, `boxel_counts_per_replan`) are dropped from the CSV but kept in `aggregated.jsonl`, where each line is a full per-cell record. A stub row carries only the cell fields, `success`, `exit_reason` and `wall_clock_s`.

### CLI Flags

| Flag | Default | Description |
|------|---------|-------------|
| `--matrix` | `scalability` | Matrix preset (see table above). |
| `--output` | `eval_results/sweep_<ts>_<matrix>` | Sweep output directory. |
| `--seeds` | preset | Override the seed list (e.g. `0:5`, which is the half-open range 0 to 4, `0,2,4`, `7`). |
| `--timeout` | `300.0` | Per-cell wall-clock timeout in seconds. |
| `--skip-existing` | off | Reuse existing cell results (crash-resume). |
| `--max-failures` | `-1` | Stop the sweep once more than N cells have not succeeded; failed episodes count as well as crashes and timeouts (`-1` = never). |
| `--dry-run` | off | Print the cell list and exit. |
| `--extra-arg` | `[]` | Repeatable pass-through argv for the pipeline. A value that starts with `--` is given in the `=` form: `--extra-arg=--m8 --extra-arg=off`. |

---

## Figures (`eval_plotter.py`)

`eval_plotter.py` reads a sweep's `aggregated.csv` (and the `aggregated.jsonl` beside it for the list-valued fields) and writes PNG figures plus summary tables into the same directory. Every row carries a **variant**: `uniform` for the uniform baseline, `semantic` for the semantic baseline at its default floor, and `semantic+mbs<size>` for a semantic cell with an explicit `--min-boxel-size` (for example `semantic+mbs0.05`). Figures that compare arms draw one series per variant. The plotter detects the matrix shape and takes one of two paths.

### Default-Matrix Path (grouped bars)

For the `default` preset (one `n_occluders` value, several `(scene, goal)` pairs), it emits grouped-bar figures per `(scene, goal)`: `success_rate_per_scene_goal`, `planning_time_per_scene_goal` (mean planning time of the successful runs, logarithmic axis) and `plan_count_per_scene_goal`. Each bar carries an error cap of one sample standard deviation.

### Line-Plot Path (scalability / random-pairs)

For sweeps that vary `n_occluders`, it emits figures against scene size. Scene size is `n_occluders`, or the tower height for the stack goal; the plotter reads the height from the run config because the matrix reuses the `n_occluders` axis for it. A random-pairs sweep (the scene `random-pairs`, optionally with `stack`) draws one series per variant and writes one set of figures per goal with the suffix `__<goal>`. For the `scalability` preset the series is `n_targets`, and when both baselines are present the uniform rows are added as a second set of series (dashed in the line figures). Representative figures:

| Figure | Shows |
|--------|-------|
| `planning_time_vs_n_occluders` | Mean total planning time of the successful runs against scene size (grouped bars). |
| `success_rate_vs_n_occluders` | Success rate against scene size (grouped bars). |
| `boxel_count_breakdown` | Mean object, shadow and free-space boxel counts per variant and scene size (stacked bars). |
| `init_state_facts_vs_n_occluders` | Mean PDDL init-state fact count against scene size, failed runs included. |
| `boxel_volume_histogram` | Distribution of boxel volumes by type, one panel per variant, logarithmic axes. |
| `boxel_evolution_per_replan` | Boxel counts by type across replans, one panel per variant. |
| `per_call_planning_time` | Mean planning time of the k-th `plan()` call, one line per variant. |
| `wallclock_vs_planning` | Wall-clock against planning time per cell, with the line y = x. |

### Sweep-Level Figures

These are written once per sweep:

- `failure_modes`: a stacked bar per (goal, variant) counting successes and the `exit_reason` of every failure. `physics_mismatch`, `drop_failed` and `all_searched` are folded into `planner_failed`.
- `plan_count_distribution`: a histogram of the replan count per (goal, variant).
- `tampura_wallclock_comparison`: see Baselines.
- `solved_vs_time` and `solved_vs_time_linear`: the cumulative share of cells solved within a wall-clock budget, one panel per goal and one line per (baseline, boxel floor). The denominator is every cell of the group, so the right-hand plateau equals the group's success rate. The curves extend to 1800 s.
- `boxel_count_vs_resolution`: mean total and free-space boxel counts against the free-space leaf size, one bar per resolution arm and goal (the uniform baseline and the stack goal are left out).

The solved-versus-time pair and `boxel_count_vs_resolution` are written only when some cell sets `min_boxel_size`. The default-matrix path writes every figure of this list except `boxel_count_vs_resolution`.

### Summary Tables

`write_summary_table()` writes `summary_table.md` plus `summary_table_aggregate.csv` and `summary_table_per_occluders.csv`: cell count, success count, success rate, mean planning time and mean plan count (successful runs), mean init facts and mean total boxels (all runs), grouped by (goal, variant) and by (goal, variant, difficulty). Difficulty is `n_occluders`, or the tower height on stack.

### Statistics and Fallbacks

- **Error bars** use the sample standard deviation (`statistics.stdev`, N-1 denominator). The grouped-bar figures of the default path carry error caps. The success-rate and planning-time figures against scene size are grouped bars without error bars, because the spread across problem instances is not run-to-run noise; a bar built from five samples or fewer is labelled with its `n`. The line figures render ±1 std as shaded bands clipped at zero.
- A stub row (timeout, crash, no summary) counts as a failure in the success rates and the failure-mode breakdown and carries no planning time.
- If **matplotlib is not installed**, every plot function falls back to printing a text table, and the summary tables are still written, so the plotter produces useful output on a bare checkout.

### CLI Flags

| Flag | Description |
|------|-------------|
| `csv_path` | Positional: the `aggregated.csv` to plot. |
| `--baseline-csv` | Optional: overlay a second CSV as the baseline series. Without it the plotter splits the `baseline` column itself. |
| `--drop-coarse-resolution` | Drop the rows with `min_boxel_size` above 0.05 m from the headline figures. |
| `--headline-only` | Keep only the variants `semantic`, `semantic+mbs0.05` and `uniform` in the per-goal figures. `--drop-coarse-resolution` leaves the finer arms of `canonical-full` in place; this flag removes them too. |

The resolution figure and the summary tables always use every row. `tools/regen_failure_modes_sem_uni.py` redraws the failure-mode figure for the semantic and uniform baselines only, once with the give-up reasons folded and once with them broken out.

---

## The Pre-Vetted Seed Corpus (`collect_eval_corpus.py`)

The corpus presets need every cell to be a *constructable* scene, and the semantic and uniform baselines must run on **identical** problem distributions for the comparison to be valid. `collect_eval_corpus.py` produces `eval_corpus.json`, a pre-vetted list of seeds satisfying both requirements and shared by every comparison that uses it.

For each candidate seed it probes **9 scene configurations**: random-pairs with 2, 3 and 4 occluders for the holding goal, the same three with one extra distractor and the tray for find-and-tray-stack, and stack with 3, 4 and 5 cubes. A seed is **accepted** only if all 9 probes successfully construct their scene; any failure rejects the seed. Each probe builds its scene in a headless `BoxelTestEnv`, and the probes run in parallel via a `ProcessPoolExecutor`.

The committed `eval_corpus.json` has `schema_version: 1` and 192 accepted seeds from 300 candidates (seeds 0 to 299, 2700 probes, 108 seeds rejected). The corpus presets use its first 30 seeds. `eval_corpus_2026-05-15.json` is the list probed on 2026-05-15 (202 accepted seeds from 600 candidates), kept for reference. `eval_runner.py` reads `eval_corpus.json` when it starts, for every preset, so the file must be present, and running `collect_eval_corpus.py` without `--output` replaces the list that every corpus preset uses. The script exits with status 1 when fewer than `--n-corpus` seeds pass.

| Flag | Default | Description |
|------|---------|-------------|
| `--n-corpus` | `100` | Soft progress target (all passing seeds are kept). |
| `--start-seed` | `0` | First candidate seed. |
| `--max-candidates` | `500` | Maximum candidates to probe. |
| `--workers` | `min(4, cpus-1)` | Parallel probe workers. |
| `--output` | `eval_corpus.json` | Output file. |

---

## Baselines

The evaluation compares the **semantic** discretization against the uniform voxel grid, varies the resolution of the semantic free space, and compares the system with TAMPURA.

### Uniform-Voxelization Baseline

Selected with `--baseline uniform`, this replaces the adaptive octree with a static uniform grid (`uniform_grid.py`) and skips cell merging: only the label of each cell changes between replans, and the lattice stays fixed. It is the direct, like-for-like comparison: same pipeline, same planner, only the free-space representation differs. The cell edge is `--uniform-cell-size` (default 0.05 m), raised to the scene's auto cell, the largest object axis plus 1 cm with trays excluded, when that is larger, because a cell smaller than the largest object leaves `boxel_fits` ungroundable. The semantic baseline's smallest leaf is the same auto cell unless `--min-boxel-size` is given, so by default both arms share one smallest boxel size. The runner sweeps both baselines side by side so every figure can show the semantic-vs-uniform contrast. See [Spatial Reasoning](Spatial_Reasoning).

### Free-Space Resolution

`--min-boxel-size F` sets the semantic octree's smallest leaf in metres. Unset, the floor is the auto cell (about 9 cm on random-pairs scenes and 6 cm on stack scenes). An explicit value is used as given and may lie below the auto cell. Object and shadow boxels are unaffected. A run records the requested value (`min_boxel_size`) and the one it used (`effective_min_boxel_size`). The resolution presets sweep the floor from 0.001 m to twice the auto cell; the uniform baseline has one feasible resolution per scene and is not swept.

### TAMPURA

**TAMPURA** (Curtis et al., 2024, *arXiv:2403.10454*) is a TAMP-under-uncertainty system. Both systems sample geometry online. TAMPURA rebuilds a probabilistic sparse model from the current belief at every control step (`from_scratch: true` in `find_dice.yml`) and computes a risk-aware policy on it; its released code plans with SymK, a Fast Downward derived top-k planner. This system runs deterministic classical search inside PDDLStream, with stream sampling interleaved, and replans when a sense contradicts the optimistic plan. The difference in cost is a difference in planning machinery, not a split between an offline and an online phase.

`eval_runner.py` has no TAMPURA arm: `--baseline` accepts only `semantic` and `uniform`. TAMPURA enters the evaluation in two ways.

- **A reference bar in the sweep figures.** `tampura_wallclock_comparison` plots two bars: the mean and standard deviation of `wall_clock_s` over the successful `holding` cells of the semantic baseline at its default floor, and TAMPURA's loop time on `find_dice` from a local re-run of 2026-05-26 (`archive/tampura_bridge_plan_2026-10-25/tampura_sweep_2026-05-26.json`): 166.0 ± 85.0 s over the 11 of 20 episodes that succeeded. The TAMPURA constants are written into the plotter. `holding` is the `find_dice` analogue: find a hidden object and pick it up. TAMPURA's published figure of 57 ± 38 s (Partial Observability, N = 20) is a per-step time that includes simulated controller execution, so it is not plotted beside a per-episode time.
- **The bridge campaign.** Both systems run on `find_dice`, seed for seed, under one success criterion. The next sections describe it.

---

## A/B Evaluation Between Code States (`/eval`)

The project skill `/eval` (`.claude/skills/eval/SKILL.md`) compares the pipeline at the current commit with one or more earlier git states, seed for seed. Arm 0 is always the current HEAD. The skill proposes the other arms: the start of the working session, the code before the paper preparation began (the parent of the commit that created `PAPER_AUDIT.txt`), experiment branches named in the audit, or any ref the user names. The pre-paper baseline crosses the switch from oracle detection and weld grasps to perception and friction grasps and a change of spawn spacing, so the same seed is a different scene there and its numbers measure total drift, not a like-for-like regression.

- **Method.** The arms run one after another by checking out each ref in the main checkout (no git worktrees). Before a checkout the skill requires that no tracked code file is dirty and that no other pipeline process is running, records the branch, and returns to it afterwards, including after a failure.
- **Harness.** `tools/_eval_ab.py` is untracked on purpose: a tracked harness would be deleted by `git checkout <old-sha>` in the middle of an evaluation. The skill carries the source and regenerates the file when it is missing. Per episode it runs `test_full_pipeline.py --no-gui --scene <scene> --seed <seed> --goal <goal> --log-level normal`, parses the raw console stream (success, plans executed, cumulative planning time, senses, failure reason) and writes one JSON per arm into `eval_results/ab_eval/` after every episode. A killed arm resumes where it stopped; `--tag` is the resume key. Flags: `--tag`, `--seeds` (`0-19`, `100-119` or `0,5,9`), `--scene`, `--goal`, `--pipeline-args` (extra pipeline flags, empty on current code), `--timeout` (1200 s per episode) and `--out-dir`. The defaults are 20 seeds (0-19), the `random-pairs` scene and the `holding` goal, the search-heavy goal where planning changes show.
- **Flag and parse drift.** An old ref may not accept the current flags, so the skill checks the ref's argument parser and trims `--pipeline-args`. After the first episode of each arm it confirms that the plan count and the planning time parsed, and adapts the patterns when the ref's console format differs.
- **Report.** Success x/N, mean and median planning time, mean plans per episode and timeouts, a seed-for-seed diff that names the seeds that flipped in either direction with their failure reasons, and a ranked list of follow-up suggestions. Every evaluation uses a new tag or output directory, so no result file is overwritten.

Reading the result: at 20 seeds a difference of two or three seeds is noise (six configurations of the same quality spread from 11 to 17 successes of 20 in the six-arm sense-gate A/B of 2026-08-22). Trajectories are tie-break sensitive, and time comparisons need arms run back to back on an otherwise idle machine. Fresh seeds, for example 100-119, are used when the change under test was itself tuned on seeds 0-19.

On the cluster, `tools/cluster/acceptance_dist.sbatch` runs a reference snapshot and a candidate snapshot on the holding scene (seeds 0-19 and 100-119, three repetitions, interleaved per seed, exclusive node) with the same harness and checks that both snapshots hold the same harness file. `tools/acceptance_plan_counts.py` then tests the plan counts: with R and C the reference's and the candidate's three counts on a seed, the statistic is the sum over seeds of mean(C) minus mean(R); it is recomputed under 20000 random three-to-three splits of each seed's six counts, and the clause passes when p is at least 0.05. `tools/b3_acceptance_report.py` counts the outcome flips of an A/B against the flips of an A/A of the same code.

---

## TAMPURA Bridge Campaigns

The bridge runs this pipeline inside TAMPURA's own world, so the two systems are scored on one task, with TAMPURA's seeds, scene files, rollout, belief update and success criterion. The honesty rules of the comparison: no welds, no teleports of task objects or of the robot, no ground-truth reads that feed a decision, the planner exactly as in the main pipeline, TAMPURA's source untouched. The pre-registered protocol is the evaluation-protocol section ("EVAL PROTOCOL") of the bridge plan in `PAPER_AUDIT.txt`; the plan, its review rounds and the evidence of each decision are in `archive/tampura_bridge_plan_2026-10-25/`.

### The Task and the Two Arms

`find_dice`: a Franka Panda must find a die hidden inside one of 1 to 5 upside-down cups on a table and hold it with the arm back at its home configuration; TAMPURA's rollout lasts 20 steps. TAMPURA ships three scene layouts, and a global seed picks one.

- **Arm T is TAMPURA unchanged.** `tools/run_tampura_timed.py` is TAMPURA's `run_planner.py` with one added import. It registers `tampura_policy_timed` (`tampura_bridge/timed_policy.py`), a subclass of `TampuraPolicy` that times `get_action` and inherits `rollout`. It runs in TAMPURA's own virtual environment.
- **Arm O is this pipeline.** `tampura_bridge/run_bridge_on_finddice.py` builds `FindDiceEnv` the way TAMPURA's driver does and runs TAMPURA's rollout with `BoxelBridgePolicy` (`tampura_bridge/policy.py`). The policy returns one action per episode, the schema `boxel_episode`, whose `execute_fn` runs the whole episode (`main()` of `test_full_pipeline.py`: render, boxelize, plan with PDDLStream, act, sense) inside TAMPURA's executing world, and TAMPURA's no-op afterwards. TAMPURA's `env.step`, belief update and reward run untouched. The terminal observation is built from physical readback alone (`tampura_bridge/scoring.py`): the body both finger pads hold with at least 0.5 N and no constraint on it, and the readings of the seven arm joints. TAMPURA's reward then reads `holding` and `at-home` on its own belief. The task knowledge the bridge declares (class sizes, masses, the home configuration) is in `tampura_bridge/task_spec.py`.

### Protocol

`tools/_bridge_campaign.py` (standard library only) drives both arms. Its defaults are seeds 0-19, two repetitions and one wall cap of 900 s per episode that the harness owns: the process group is killed at the cap. Episodes run serially, repetition 1 complete before repetition 2 starts, and within a repetition seed by seed, T and then O. Before every episode the harness looks for any other pipeline process (`test_full_pipeline`, `run_planner`, `run_bridge_on_finddice`, `run_tampura_timed`, `tampura_sweep`, `_bridge_campaign`) and stops when it finds one. By default both arms run with `PYTHONHASHSEED=0` and `BOXEL_EYE_IMAGES=0`. Arm O's per-call planning budget (`--max-plan-time`) equals the cap.

- **Success** is `rewards[-1] == 1.0` of TAMPURA's `RolloutHistory`. Arm T's history is read in TAMPURA's own environment with nothing of ours on the path. For arm O the driver writes one `outcome` field that combines `rewards[-1]`, the error if there is one, and the per-episode gates; success is never `rewards[-1]` alone.
- **Statuses** are `success`, `failure`, `gate_failed`, `crashed` and `killed`. A killed or crashed episode is a failure whose times are the cap, flagged as censored. A gate-failed episode keeps its times and the name of its gate; it is never excluded and never re-run.
- **Stop rules.** A violation of a per-run gate (the tree gate G13 or the scene-map gate G19) stops the campaign, and so do three gate-failed episodes of one arm with the same gate. A stopped campaign exits with status 2 and records the reason. An episode whose wall clock exceeds 1.5 times the cap (a stalled host) is re-run once and flagged.
- **Scene map.** TAMPURA picks the scene file with `random.choice` over a directory listing, and the laptop and the cluster list the folder in different orders. The loaded scene of every seed must equal the pinned map (`SCENE_MAP` in `tools/bridge_gates.py`, the cluster's). A GUI run, or a headless diagnostic run with `--allow-g19-mismatch 1`, continues past a mismatch, is flagged and is never scored. Seeds outside the campaign's twenty (the generated scenes, below) are pinned by a manifest that the environment variable `BRIDGE_SCENE_MANIFEST` names; it never re-pins one of the campaign's seeds.
- **Resumable.** `campaign.jsonl` gets one record per episode as it lands. `campaign.json` holds the metadata: the SHA-256 of the harness, the snapshot commit, TAMPURA's two commits, a hash of each environment's package list, the `find_dice.yml` text, the hash of `task_spec.py`, the pick-squeeze defaults, host, CPU, kernel, Slurm job and the protocol constants.
- **Smoke mode** (`--mode smoke`) runs one TAMPURA step and stops arm O before planning. It tests the plumbing only.
- **Disk.** `--drop-t-history` deletes arm T's `RolloutHistory` pickle (12 to 16 MB per episode) once its rewards, times and actions are in the episode's record; the record notes the deletion and its size.

### Honesty Gates

`tools/bridge_gates.py` (standard library only) checks that an episode stayed within the rules. It exits 0 when every gate passes.

| Command | Checks |
|---------|--------|
| `static` | Over the campaign's import graph: every PyBullet call that writes world or robot state and every ground-truth read must be on the reviewed allowlist `tools/bridge_gates_allowlist.txt`; no scene literal (cup, die and category names, problem files); `pddlstream` imported only by `pddlstream_planner.py` and `streams.py`; and a naming lint over the bridge and campaign files. |
| `domain` | The hashes of the live domain and stream files, and that the generated domain `pddl/domain_pddlstream_m8.pddl`, which an M8 run loads, equals the live domain plus M8's declared delta as `tools/gen_bridge_domain.py` writes it. The stream file is always the live one. |
| `ledger RUN_DIR` | From a run ledger: the executed steps are the planned steps in order with every early end labelled, each commanded place target is the planned boxel's centre, every shadow belief change names its observation channel, every sense step has its classified outcome, the run loaded the domain its switches require, the driver's clock and seed hygiene, the scene map, and the counters of the runtime hooks (all zero). |
| `tree` (`--save F`, `--compare F`) | TAMPURA's two source trees are unmodified before and after a run: hashes of the tracked files, git status, the package list. |
| `tdriver` | The arm T driver equals TAMPURA's `run_planner.py` plus one import. |
| `all` | Every gate that needs no run. |

The runtime half is `tampura_bridge/gate_hooks.py`: wrappers on the PyBullet functions that write state, on motor commands, on `stepSimulation`, on pose and contact queries of task bodies, on camera calls, on `PDDLStreamPlanner.plan` and on `solve()`. A violation raises and increments a counter; the counters reach the ledger when the episode ends, and any count above zero fails the episode. `tampura_bridge/g13_runtime.py` checks once per run, before the rollout, that exactly the expected classes are registered and that TAMPURA's `rollout` and classes are unpatched.

### Report

`python tools/_bridge_report.py CAMPAIGN_DIR [--out-dir DIR] [--no-figures]` reads `campaign.jsonl` and `campaign.json`:

- the paired per-seed table of repetition 1 (seed, scene, both outcomes, both times);
- McNemar's exact test on the discordant seeds as the primary test, Fisher's exact test (two-sided) as the secondary one, and Wilson 95 % intervals on every rate; per-layout rates are given without tests;
- repetition 2 as the stability check, with the per-seed flips; it is never pooled with repetition 1;
- the times as mean, population standard deviation, median and n, over all episodes (censored ones flagged) and over the successes: t1 loop time (`time_deltas[-1]`; arm T's covers kinematic execution, arm O's stepped physics), t2 process wall time, t3 time to the first reward of 1.0, t4 macro actions (arm O's raw dispatched count beside it), t5 planning time (arm T: the summed `get_action` spans; arm O: the summed `plan()` calls, with its set-up share as its own column);
- the agreement of arm T with the as-shipped reference block (`archive/tampura_bridge_plan_2026-10-25/bf/BF9_b1g/`) under the pre-registered rule: the two blocks may differ per seed only on seeds that also flipped between the 2026-05-26 laptop block and that reference block;
- the figures `anytime_<campaign>.png` (cumulative success fraction against elapsed loop time up to the cap) and `looptime_<campaign>.png` (loop time per seed), named after the campaign directory so that no existing plot is overwritten, the per-arm files `T/rep<k>.json` and `O/rep<k>.json`, and the report itself as `report_<campaign>.json` and `report_<campaign>.txt`.

### Cluster Scripts

Campaigns run on the chair's Slurm cluster (partition `rleap_cpu`, exclusive nodes for the campaign jobs, jobs submitted from its login node; the slip and generated-scene jobs share a node). Our code travels as an immutable snapshot, and the scripts in `tools/cluster/` do the rest:

| Script | Purpose |
|--------|---------|
| `push_snapshot.ps1` | `git archive` of one commit (tracked files only), uploaded and unpacked read-only as `sb_<sha>` under the work directory `/work/rleap1/<user>/p4` (the job scripts take `$P4_WORK` as an override, for a local dry run). It makes room under the data cap first and prints the `sbatch` lines. |
| `setup_arm_t.sbatch`, `setup_arm_o.sbatch` | Build the two environments: TAMPURA at the pinned commits, and arm O's own virtual environment holding the same package set. |
| `b1g_tampura_as_shipped.sbatch` | TAMPURA as shipped, seeds 0-19, once, through `tools/tampura_sweep_cluster.py`: the reference block of arm T. |
| `bridge_run.sbatch` | Arm O alone on chosen seeds, `full` or `smoke`; the tree gate runs before and after, the static gates on the snapshot. |
| `b8_campaign.sbatch` | The campaign: `sb_<sha> full\|smoke REPS SEEDS`. It runs `bridge_gates.py all --save` before the first episode, the harness, then the tree comparison and the static gates, then the cluster pruner. `RESUME=<campaign dir>` continues a cut campaign. |
| `b1j_aa.sbatch`, `b3_ab.sbatch`, `b3_rerun.sbatch`, `b3_diag.sbatch`, `acceptance_dist.sbatch` | A/A and A/B runs of the pipeline on the holding scene that accept or reject a change under the bridge: the A/A and the A/B run seeds 0-19 and 100-119, the A/A gives the noise floor, the A/B compares a candidate snapshot with a reference, the re-run script repeats each seed that differed, the diagnostic script finds the snapshot that first changes a reproduced difference, and `acceptance_dist.sbatch` runs the three-repetition test described above. |
| `b1j_tests.sbatch` | Tests of arm O's virtual environment: the import sets, identical scene layouts under both environments, a `RolloutHistory` pickled in one environment loading in the other, and a smoke run of the holding scene whose ledger the reader checks. |
| `b2_deliverable.sbatch` | Seeds 0 and 1 through the bridge with `--stop-before-planning 1`, the tree gate before and after, each run's ledger read by `bridge_gates.py`, and the static gates on the snapshot. |
| `slip_eval.sbatch` | The die-slip evaluation (`tools/slip_eval.py`): arm O alone on `find_dice`, serial, from a snapshot, on a shared node (8 CPUs, 24 GB), one job per group of arms. The base arm runs in every job as the within-job control. No screenshots. |
| `slip_t.sbatch` | TAMPURA as shipped on the same seeds and repetitions through `tools/_bridge_campaign.py --arms T --drop-t-history`, on a shared node like the slip jobs, with the per-run gates before the first episode and the tree check after the last. |
| `gen_eval.sbatch` | The generated-scene evaluation (`tools/gen_scene_eval.py`): both arms, interleaved per scene, on a shared node, one job per group of scenes; the per-run gates before the first episode and the tree check after the last. With `P4_LOCAL=1` the job's folder lives on the node's own disk and becomes one tarball at the end, and an I/O probe times a file open and a 4 kB write with fsync on the shared volume and on the local disk every 20 s (`io_probe.tsv`). |
| `prune_work.sh`, `prune_work.ps1` | The cluster's data retention (below). |

### Die-Slip Evaluation (`tools/slip_eval.py`)

`tools/slip_eval.py` evaluates the die-slip fixes of PAPER_AUDIT BF#59 (the switches of `slip_fixes.py`, described in [Execution Pipeline](Execution_Pipeline)) on TAMPURA's `find_dice`, arm O alone, headless and serial, from a code snapshot. An arm is a set of fixes: `base` switches none on, `a+b` the fixes `a` and `b` together; every seed runs under every arm. The seeds are the outer loop of a repetition, so one seed's arms run back to back under the same machine conditions. The replicated seeds (`--rep-seeds`) run `--reps` times, every other seed once: repetition 0 covers every seed and the later ones the replicated seeds, so a cut job still holds a complete first pass. Each episode is the bridge driver with `--allow-g19-mismatch 1` on the laptop; on the cluster the pinned scene map matches.

Options: `--snapshot`, `--out`, `--arms` (default `base`), `--seeds` (default `0-19`), `--reps`, `--rep-seeds`, `--cap` (default 600 s), `--python`, `--cwd`, and `--summary` to print the tables of an `--out` again. `results.jsonl` holds one row per episode: arm, seed, repetition, return code, wall time, the bridge's outcome, `tools/episode_metrics.py`'s metrics, and the carries and losses counted from the run's logs (a carry is a verified pick of the die; a loss is a die lost after its lift, in a carry under `carry_hold_check`, or at the goal check). `summary.txt` gives, per arm, the counts and the loss rate per carry, the medians over the seeds every arm ran to the ledger's close, each arm against `base` on the seeds both closed, and the replication's disagreement (the variance of one scene under the same settings). A rerun skips the episodes `results.jsonl` already holds.

`tools/slip_check.sh CHECKOUT [SEED] [FIXES]` runs the checks of one checkout under WSL: the unit tests, the bridge tests, the static gates and one headless `find_dice` episode, each under the pipeline lock that serialises runs (two episodes at once corrupt PDDLStream's `temp/`). `tools/slip_worktree.ps1 -Name N` makes a sibling worktree and branch `slip/N` for one fix; `tools/track_worktree.ps1` does the same for a development track (below).

### Generated-Scene Evaluation (`tools/gen_scene_eval.py`)

Both arms on find_dice scenes made by TAMPURA's own generator (see **Generated Scenes** in [Scene Environment](Scene_Environment); PAPER_AUDIT BF#63). Every episode runs in a fresh directory that holds its one scene, so the episode loads it whatever the seed draws, with their code and tree untouched; the episode's global seed is the scene's seed. Per repetition the scenes are the outer loop and the arms run back to back on each scene, T then O, so both arms meet the same machine. Arm T is `tools/_bridge_campaign.py`'s `episode_t` (their planner as shipped, success `rewards[-1] == 1.0`); arm O is `tools/slip_eval.py`'s `run_episode` with the four default fixes (success is the bridge's outcome `success`). Both run under one wall cap.

An episode counts if it loaded its own scene and ended with an outcome: success, failure, or the cap (a timeout is a failure of that arm). One that crashed, failed a gate or loaded another scene runs once more with the same scene, seed and repetition; if that does not count either, the scene's repetition leaves the paired comparison for both arms and is listed. Every run that is not a counted success keeps its last two camera views and a `meta.json` under `OUT/failures/<arm>_s<seed>_r<rep>_a<attempt>/` (arm T's from its `RolloutHistory`, arm O's two fixed overview cameras over the table, `overview_final.png` and `overview_final_top.png`, written by the bridge driver after the rollout with the target ringed where the world eye's last record puts it, and its last eye images); `--shots all` keeps the views of successes too, `none` takes none. `--report OUT [OUT ...]` prints the tables of finished result directories.

### Draw-Equivalence Check (`tools/draw_equiv_run.py`, `tools/draw_equiv_compare.py`)

`run tampura -Draw boxels` must change nothing the run does or sees. `tools/draw_equiv_run.py` runs the bridge driver in its own process exactly as `run tampura` does, with every `getCameraImage` result hashed on the way through (the wrappers read what the simulator returns and return it unchanged), and writes `render_hashes.jsonl`, `run_info.json` and, at the end, `probe_final.json` (the global RNG states, the bodies of every client, the debug lines and texts added). `tools/draw_equiv_compare.py RUN_A RUN_B --drawing none|a|b` compares two such runs record for record and exits 0 when no line is `DIFF` or `FAIL`. PDDLStream decides with wall clocks, so the planner can return another plan on identical inputs; the comparison therefore locates the first differing ledger row and classifies it: a planner row with everything before it identical is noise (`planner`), anything else (a step, a sense result, an executing-client render) is `world` and a `DIFF`. The streams that do not depend on the plan are still judged whole. The lines are `floor`, `inputs`, `diverge`, `plans`, `steps`, `ledger`, `eye`, `episode`, `renders`, `gl panes` (reported, never judged), `gates` and `final`. `tools/run_procs.sh` lists the harness as `check harness`.

---

## Run Data Retention

Debug data is kept for a bounded time. Every script is a dry run unless called with `-Apply` (`--apply` for the shell script).

| Script | Scope | Rule |
|--------|-------|------|
| `tools/prune_runs.ps1` | Run directories (`run_<stamp>`, `watch_s<k>_<stamp>`, `bridge_<time>`, `s<k>_headless_<stamp>`) under `logs/`, `archive/`, `eval_results/` and `runs/` of the repository and of its sibling `Semantic_Boxels_*` eval snapshots, and TAMPURA's own `runs/` directory in WSL. | Compacted once the newest file is older than 1 day (`.log`, `.jsonl`, `.pkl`, `.pddl`, `.sas` and `.txt` files gzipped in place with their times kept; `.json`, `.yml` and images stay), deleted once older than 14 days. A directory that holds any git-tracked file is evidence and is never touched. |
| `tools/prune_screenshots.ps1` | The eye images (`eye_<k>_camera.png`, `eye_<k>_gui.png`) and capture or screenshot images under `logs/`, `eval_results/` and `runs/`. | Deleted after 7 days (`-Days`). Tracked images, `archive/` and the thesis graphics are never touched. |
| `tools/cluster/prune_work.sh` (run by `prune_work.ps1`) | Our data on the cluster: `inbox/`, the snapshots, `results/` and `logs/`. | The archive of an unpacked snapshot goes at once; a results directory older than 2 days becomes one tarball, and job logs older than 2 days are gzipped; a snapshot that no queued or running job references goes after 14 days, and anything older than 90 days goes. While the counted data exceed 1 GiB, the oldest unreferenced snapshot and then the oldest results tarball are dropped. The environments (virtual environments, TAMPURA's tree, `pddlstream_lib`) are reported and not counted. |

Scheduled tasks on the development machine run `prune_screenshots.ps1` daily at 12:15, `prune_runs.ps1` daily at 12:20 and the cluster pruner on Mondays at 12:25. The cluster pruner also runs at the end of every campaign job and, with a reserve of twice the archive's size, before every snapshot upload.

---

## Typical Workflow

```bash
# 1. (once) build the pre-vetted seed corpus (writes eval_corpus.json; pass --output to keep the committed list)
python3 collect_eval_corpus.py

# 2. run a sweep (from the repository root)
python3 eval_runner.py --matrix scalability

# 3. render figures and tables
python3 eval_plotter.py eval_results/sweep_<timestamp>_scalability/aggregated.csv
```

The full thesis sweep is one pass of `canonical-full` into a fresh directory:

```bash
python3 eval_runner.py --matrix canonical-full --timeout 1800 --output eval_results/sweep_<name>
python3 eval_plotter.py eval_results/sweep_<name>/aggregated.csv --headline-only
```

Comparing code states and running the TAMPURA campaign:

```bash
# one arm of an A/B (the /eval skill drives the checkouts)
python tools/_eval_ab.py --tag <what>_<shortsha> --seeds 0-19

# the campaign: snapshot from the laptop, then on the cluster login node
# ($W is the work directory on the cluster, /work/rleap1/<user>/p4 by default)
pwsh tools/cluster/push_snapshot.ps1
sbatch $W/sb_<sha>/tools/cluster/b8_campaign.sbatch sb_<sha> smoke 1 0,1
sbatch $W/sb_<sha>/tools/cluster/b8_campaign.sbatch sb_<sha> full 2 0-19
python tools/_bridge_report.py <campaign directory>
```

---

**See Also:**
- [Execution Pipeline](Execution_Pipeline): The pipeline run that each evaluation cell invokes, and the `timing_summary.json` artefact.
- [Spatial Reasoning](Spatial_Reasoning): The semantic and uniform free-space representations under comparison.
- [Scene Environment](Scene_Environment): The scene presets (`random-pairs`, `stack`, `scalability`) that the matrices sweep.
- [Known Issues and Roadmap](Known_Issues_and_Roadmap): Audit status, open issues, proposal alignment and future work.
- [Design Decisions](Design_Decisions): The baseline rationale and the TAMPURA comparison.

---

[Back to Home](Home)
