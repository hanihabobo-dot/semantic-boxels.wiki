[Back to Home](Home)

# Evaluation Framework

## Overview

The evaluation framework is the offline tooling that produces the quantitative results of the thesis and of the paper built on it. It is the evaluation framework that Section 5 of the thesis proposal requires: metrics, baselines and a batch runner. It runs the [pipeline](Execution_Pipeline) across a matrix of scene configurations, aggregates the per-run metrics, and renders figures and summary tables. Further tools compare code states, compare the system with TAMPURA on TAMPURA's own tasks, measure memory and read the metrics of a single run.

All of the tools are standalone: the pipeline imports none of them.

| Tool | Role |
|------|------|
| `evaluation/eval_runner.py` | Runs a **matrix sweep**: spawns the pipeline once per cell and aggregates the metrics. |
| `evaluation/eval_plotter.py` | Reads the aggregated CSV and writes figures and summary tables. |
| `evaluation/collect_eval_corpus.py` | Builds `evaluation/eval_corpus.json`, a pre-vetted set of random seeds for fair cross-baseline comparison. |
| `tools/_eval_ab.py` | The A/B harness that the cluster scripts and acceptance tools below call: the same seeds on the current code and on an earlier git state, one JSON per arm. The repository does not track it (see A/B Evaluation Between Code States). |
| `tools/_bridge_campaign.py`, `tools/_bridge_report.py` | The paired campaign of TAMPURA and this system on TAMPURA's `find_dice` task, and its report. |
| `tools/episode_metrics.py` | The time and action metrics of one run directory, several runs side by side. |
| `world/world_counts.py` | The drop and collision fields that every episode record carries. |
| `tools/slip_eval.py`, `tools/gen_scene_eval.py` | Arm O alone on `find_dice` with sets of fixes; both arms on generated `find_dice` scenes. |
| `tools/cu_eval.py` | TAMPURA on its `class_uncertain` task. |
| `tools/fd_defaults_table.py` | The table of the candidate-defaults check on `find_dice`. |
| `tools/memwatch.py` | The memory measurement and the low-memory stop of the harnesses. |
| `tools/eye_render_audit.py` | The completeness test of the arm camera: one tabletop episode with every render recorded and judged. |
| `tools/p6_report.py`, `tools/p6_slots.py`, `tools/cluster/p6_run.py`, `tools/p6_merge_scenes.py`, `tools/p6_smoke_check.py`, `tools/p6_view.py` | The tabletop benchmark of two code states, its seed slots, runner, report, smoke verdict and visual-check commands, and the merge of freshly generated `find_dice` scenes. |

---

## The Metrics Artefact

Every pipeline run writes a `timing_summary.json` into its `logs/run_<timestamp>/` directory (produced by `report_run_outcome()` of `console/run_logger.py`, which `report_episode()` calls; see [Execution Pipeline](Execution_Pipeline)). It is the single source of evaluation data for the sweeps. Its fields include:

- `run_config`: the effective configuration of the run. It holds the scene, the numbers of occluders, targets and hidden targets the scene builder actually spawned, `seed`, `goal`, `baseline`, `min_boxel_size` (requested) and `effective_min_boxel_size` (used), `planner`, the model switches `m7`, `m8`, `m9`, `m10`, `pick_aperture_from_pose` and `sense_over_region`, `grip_squeeze_mm` and `log_level`, and `look` and `eye` when the run uses the look action or the arm camera (see [Look and Arm Camera](Look_and_Arm_Camera)).
- `success`, `exit_reason`, `plan_count`, `n_sense_actions`. `plan_count` is the number of planning rounds, the number of entries of `per_call_planning_time_s`: a round that ends the episode before it calls the planner (`all_searched`, `rediscovery_giveup`, and `target_lost`, which relabels either) is not counted, and the planning time of a `no_plan_while_holding` round is.
- `total_planning_time_s`, `per_call_planning_time_s` (one entry per `plan()` call).
- `physical_failures_per_action`, `physical_failures_at_goal`.
- `integrity_events`, `n_integrity_events`, `integrity_event_kinds`: the verdicts of the world-integrity monitor. A success with such events is reported as not clean.
- `stack_fail_counts`, `blocked_giveup_shadows`, `pick_giveup_objects`: the give-up bookkeeping.
- `m8`: the number of observe actions, the parked regions and per-plan view statistics (present when M8 is on).
- `m7_suspend_s`, `m7_suspensions`: the length of the suspension that follows a sense in which a body reaches its third rediscovery (120 s of wall time) and one row per suspension, with its region, bodies, `start_s`, `until_s`, `end_s` (seconds from the ledger's opening) and `ended_by` (present when M7 is on; `tools/episode_metrics.py` also reads them from the ledger's `m7_suspension` rows, so a run killed at its cap has them).
- `n_object_boxels`, `n_shadow_boxels`, `n_free_space_boxels` (end of run), and `boxel_counts_per_replan`.
- `boxel_volumes_object` / `_shadow` / `_free_space`.
- `n_init_state_facts`, `n_facts_by_predicate` (from the last `plan()` call).
- `drops`, `collisions`, `drop_detector`, `collision_detector`, `clean_success`, and the details `drop_events`, `collision_events`, `drops_noticed` (with `drops_noticed_by`, the count per check), `collisions_reported` and `counts_cost_s` (see World Counts below).

`exit_reason` names why a failed episode ended: `all_searched`, `planner_failed`, `no_plan_binding_death`, `no_plan_while_holding`, `pick_giveup`, `stack_giveup`, `home_not_reached`, `knocked_off_table`, `target_lost`, `rediscovery_giveup` (the only regions left are suspended) or `physics_mismatch`, or `timeout` when the loop ended without a give-up. The runner records `timeout` for a cell it kills at its limit, `crash_exit<N>` for an exit status other than 0 or 1 (an exception out of `main()` of `test_full_pipeline.py` ends the process with status 70 after its clean-up, so it is `crash_exit70`, also when `timing_summary.json` had already been written, and that summary is not banked), `preflight_rejected` for a cell whose seed the pre-flight rejected (the stub keeps the rejection line as `preflight_message`), `summary_mismatch` for a new run whose summary belongs to another cell, and `no_summary` when it finds no summary.

### World Counts

Every episode record of every arm carries the drops and the collisions of the episode (`world/world_counts.py`), so a success can be told apart from a clean success:

| Field | Meaning |
|-------|---------|
| `drops` | How often a held object left the gripper outside the release of a place, or `None` when nothing could see it. |
| `collisions` | The objects knocked: a body the arm or its load touched and that moved more than 3 mm in an action, counted once per (action, body), or `None`. |
| `drop_detector`, `collision_detector` | How each count was taken, `cannot happen` (a kinematic carry), or `not detected`. A 0 is never written where nothing could see the event. |
| `clean_success` | Success with no drop and no collision: `False` for a failure, `None` for a success whose counts are unknown. |
| `drop_events`, `collision_events` | What was counted (list-valued, kept in `aggregated.jsonl`). |
| `drops_noticed`, `collisions_reported` | What the robot itself saw: the losses its own checks found (the place and stack entry check, the check after the lift, the carry check) and the moves after which the executor's contact report named a contact. |
| `counts_cost_s` | The wall time the counting took in the episode. |

The counts are ground truth read by the world telemetry observer (`console/telemetry.py`) and nothing in the pipeline decides on them. A body counts as carried once both finger pads hold it and it touches nothing but the robot for `CARRIED_CHECKS` (3) checks; it is dropped when it has no finger contact for `DROP_CHECKS` (3) checks, or when the gripper is opened on it outside a place. Checks are `EVENT_STRIDE` simulator steps apart. A body that rides on a held body would count as knocked, which no task meets (every pick requires a clear object and the tray is fixed).

A headless run that turns the recorder off (every sweep and every bridge episode does) arms the observer's **counts mode** instead: the two counts and no frames, heartbeats or stream files. `--world-counts auto|on|off` (default `auto`: every headless run, not under the GUI) selects it. `world_counts.json` in the run directory is rewritten at every counted event and at the close, so a run killed at its wall-clock cap keeps its counts; a stub row of a cell that timed out or crashed takes the counts from there. A row that has no counts (a cell that ran no episode, a summary of another cell, a record from before the counts) says `not detected` and leaves the counts empty. [Execution Pipeline](Execution_Pipeline) describes how `report_run_outcome()` classifies a run.

`evaluation/eval_runner.py` collects these artefacts; `evaluation/eval_plotter.py` consumes their aggregation. The model tweaks M7 to M10 (`--m7`, `--m8`, `--m9`, `--m10`, `--pick-aperture-from-pose`) and the sense over the region (`--sense-over-region`) are switches that default to on, and the pick squeeze defaults to 0.5 mm (`--grip-squeeze-mm`). A sweep therefore runs with them on; `--extra-arg=--m8 --extra-arg=off` (and so on) sweeps without one. `--look` (default `off`), `--eye` (default `fixed`) and `--interior-regions` (default `off`) select the look action, the arm camera and the interior regions; a sweep runs without them unless `--extra-arg` passes them (see [Look and Arm Camera](Look_and_Arm_Camera)).

### The Run Directory

`logs/run_<timestamp>/` holds everything a run writes. Which files exist depends on the console level and on the switches.

| File | Content | Written |
|------|---------|---------|
| `run_<timestamp>.log` | The full log (DEBUG and above) with the run's stdout. | Every run. |
| `timing_summary.json` | The metrics artefact above. | Every run that reaches its closing report. |
| `ledger.jsonl` | The append-only event stream, one JSON object per line (`t` on the monotonic clock, `wall`, `kind`, and the plan and step number while a step is open): every `plan()` result, every dispatched step and how it ended, the runtime motion re-solve before a move, the commanded place target, the sense and observe results, and one provenance row per belief change of a shadow fragment. | Every run. |
| `eye.log`, `eye.jsonl` | The world eye: one snapshot per decision and observation point with the true and the believed poses, the camera view as text and the planner's facts. `tools/eye.py` selects a snapshot by index, plan, simulation step, wall time or tag. | Every run that gets as far as building the planner. |
| `telemetry.log`, `telemetry.jsonl` | Frame-level poses, velocities, contacts and physical events. | Headless runs by default, GUI runs with `--telemetry`, never in sweeps (`--no-telemetry`). |
| `world_counts.json` | The drops and collisions counted so far, rewritten at every counted event and at the close (World Counts). | Every headless run, also with the recorder off (`--world-counts auto`); not under the GUI unless `--world-counts on`. |
| `console_debug.log` | The raw stdout and stderr of the whole process. | Only at `--log-level smart`, the default. |
| `eye_<k>_camera.png`, `eye_<k>_gui.png` | The robot's camera at each eye snapshot and, in a GUI run, the GUI view. | Only with `--save-screenshots on`, and never when the environment variable `BOXEL_EYE_IMAGES` is `0`. |
| `boxel_data.json`, `problem_debug.pddl`, `problem_initial.pddl` | The initial boxel registry, and the initial PDDL problem as the planner exports it (`problem_debug.pddl`) with a copy of it (`problem_initial.pddl`). | `boxel_data.json` in every run, the two problem files in every run that reaches planning. |

The default console level shows the curated console and writes the raw stream to `console_debug.log`, so a harness that parses a run's output selects a raw level: the sweep runner uses `quiet`, the A/B harness `normal`. The images are debugging aids. The cluster job scripts and the campaign harness export `BOXEL_EYE_IMAGES=0`, which vetoes the images whatever the run asks for. A bridge episode writes the same files to `<save-dir>/ours/run_<timestamp>/` with an empty `run_config`; `bridge_episode.json` in the save directory records the switches, TAMPURA's rewards and time deltas, the gate results and the outcome field.

`tools/episode_metrics.py RUN [RUN ...] [--json OUT.json]` reads these records and prints the time and action metrics of one or several runs side by side, with the change of the last run against the first: wall time (ledger open to close), the bridge's loop time, the number of `plan()` calls with the planning time of the first call and the mean of the rest, the time spent building the M8 init facts, execution time, the counts and times of moves, picks, places, senses and observes, the returns to a view configuration before a sense, the M7 suspensions (`m7_suspend_s` and one row per suspension with its region, bodies, plan, start and end in seconds from the ledger's opening, and what ended it, `open_at_end` when none did) when the run has them, and the outcome. Everything comes from the run's own records; nothing is recomputed from the simulator.

---

## Matrix Sweeps (`evaluation/eval_runner.py`)

A **matrix** defines a set of evaluation **cells**. Each cell is a single pipeline configuration: a combination of scene, goal, scene size, seed, baseline, and (optionally) a boxel-size axis. `evaluation/eval_runner.py` iterates the cells one at a time, runs each one, and aggregates the results. A preset given as one dict is expanded as a cartesian product; a preset given as a list is the union of its sub-matrices.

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

The four corpus presets and `canonical-full` take their seeds from the first 30 entries of `evaluation/eval_corpus.json`; `--seeds` replaces them. The time budget is not a matrix axis: run these presets once with `--timeout 1800` and read shorter budgets off `wall_clock_s`. `evaluation/EVAL_SUMMARY.md` narrates the full run of `scalability-vs-time` over 100 corpus seeds (2700 cells, 2026-05-20).

### Running a Sweep

For each cell, `evaluation/eval_runner.py`:

1. Builds an argv via `cell_to_argv()`: always `--no-gui`, `--scene`, `--seed`, `--goal`, `--baseline`, `--log-level quiet` and `--no-telemetry` (the telemetry recorder samples the simulator at every step, and the sweep measures wall-clock). Then come the knobs the scene consumes: `--n-occluders`, `--n-targets` and `--n-hidden` for `scalability`; `--n-occluders` for `random-pairs`; `--stack-height`, which takes the `n_occluders` axis, for `stack`. A cell that carries a boxel size adds `--min-boxel-size`, `--unit-costs` is added when set, and every `--extra-arg` follows.
2. Runs `python test_full_pipeline.py <argv>` as a **subprocess** (`subprocess.run` with a timeout) in the current directory, so the runner is started from the repository root. A subprocess is used, not an import, so each cell gets a clean PyBullet state and a failing cell cannot poison the next.
3. Files the result, in this order. A cell killed at its timeout is a `timeout` stub. Then the exit status is read, before any summary: a status other than 0 or 1 is a `crash_exit<N>` stub that also carries `stderr_tail`, the last 20 lines of the subprocess's stderr (`STDERR_TAIL_LINES`), which end in the traceback; the whole output stays in the cell's `stdout.log`. Otherwise the summary is the newest `timing_summary.json` in a `logs/run_*` directory that did not exist before the launch. With none, the stub is `preflight_rejected` when stderr holds the pre-flight's rejection line, else `no_summary`. A summary whose `run_config` differs from the cell in scene, seed, goal, baseline, unit costs or boxel size is a `summary_mismatch` stub and is not banked. A summary that passes is copied into the cell directory with `wall_clock_s` added, the subprocess wall time with interpreter start-up included. A stub holds the cell fields, `success=False`, `wall_clock_s` and its `exit_reason`, and every row then gets the count fields of World Counts.

Cells run strictly one after another. Start no GUI or other pipeline run while a sweep is running: two pipeline processes share pddlstream's temp directory and distort the wall-clock budgets.

Before the first cell the runner checks that its interpreter imports `numpy` and `pybullet`, and exits with status 2 if it does not; `tools/_run_in_wsl.sh` runs a command in the project's WSL environment. The exit status is 0 when every cell succeeded and 1 otherwise. `--skip-existing` reuses a cell's existing `timing_summary.json`, stubs included (crash-resume); a stored summary that belongs to another cell (its own pre-flight rejection is in the cell's `stdout.log`, or another cell names the same run directory) is run again.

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

`scene`, `n_occluders`, `n_targets`, `n_hidden`, `seed`, `goal`, `unit_costs`, `baseline`, `uniform_cell_size`, `success`, `exit_reason`, `clean_success`, `drops`, `collisions`, `plan_count`, `total_planning_time_s`, `wall_clock_s`

followed by every other field found in the cell summaries, sorted by name: the `run_config` entries (each becomes a column), the boxel counts, the init-fact counts, and the integrity and give-up fields. The list-valued and dict-valued fields (`per_call_planning_time_s`, `physical_failures_per_action`, `physical_failures_at_goal`, `n_facts_by_predicate`, `boxel_volumes_*`, `boxel_counts_per_replan`, `drop_events`, `collision_events`, `drops_noticed_by`, `stderr_tail`) are dropped from the CSV but kept in `aggregated.jsonl`, where each line is a full per-cell record. A stub row carries the cell fields, `success`, `exit_reason`, `wall_clock_s` and the count fields of World Counts, and a rejected or mismatched cell adds `preflight_message` or `summary_mismatch`.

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

## Figures (`evaluation/eval_plotter.py`)

`evaluation/eval_plotter.py` reads a sweep's `aggregated.csv` (and the `aggregated.jsonl` beside it for the list-valued fields) and writes PNG figures plus summary tables into the same directory. Every row carries a **variant**: `uniform` for the uniform baseline, `semantic` for the semantic baseline at its default floor, and `semantic+mbs<size>` for a semantic cell with an explicit `--min-boxel-size` (for example `semantic+mbs0.05`). Figures that compare arms draw one series per variant. The plotter detects the matrix shape and takes one of two paths.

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

- `failure_modes`: a stacked bar per (goal, variant) counting successes and the `exit_reason` of every failure. `physics_mismatch`, `drop_failed` and `all_searched` are folded into `planner_failed`. The pipeline's exit reasons (above) do not include `drop_failed`: no code sets it, and the plotter keeps the name only for records of older sweeps.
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
| `--headline-only` | Keep only the variants `semantic`, `semantic+mbs0.05` and `uniform` in the figures: every figure of the line-plot path, and the grouped bars of the default-matrix path, whose sweep-level figures keep every row. `--drop-coarse-resolution` leaves the finer arms of `canonical-full` in place; this flag removes them too. |

The resolution figure and the summary tables always use every row. `tools/regen_failure_modes_sem_uni.py` redraws the failure-mode figure for the semantic and uniform baselines only, once with the give-up reasons folded and once with them broken out.

---

## The Pre-Vetted Seed Corpus (`evaluation/collect_eval_corpus.py`)

The corpus presets need every cell to be a *constructable* scene, and the semantic and uniform baselines must run on **identical** problem distributions for the comparison to be valid. `evaluation/collect_eval_corpus.py` produces `evaluation/eval_corpus.json`, a pre-vetted list of seeds satisfying both requirements and shared by every comparison that uses it.

For each candidate seed it probes **9 scene configurations**: random-pairs with 2, 3 and 4 occluders for the holding goal, the same three with one extra distractor and the tray for find-and-tray-stack, and stack with 3, 4 and 5 cubes. A seed is **accepted** only if all 9 probes successfully construct their scene; any failure rejects the seed. Each probe builds its scene in a headless `BoxelTestEnv`, and the probes run in parallel via a `ProcessPoolExecutor`.

The committed `evaluation/eval_corpus.json` has `schema_version: 1` and 192 accepted seeds from 300 candidates (seeds 0 to 299, 2700 probes, 108 seeds rejected). The corpus presets use its first 30 seeds. `evaluation/eval_corpus_2026-05-15.json` is the list probed on 2026-05-15 (202 accepted seeds from 600 candidates), kept for reference. `evaluation/eval_runner.py` reads `evaluation/eval_corpus.json` when it starts, for every preset, so the file must be present, and running `evaluation/collect_eval_corpus.py` with `--output evaluation/eval_corpus.json` replaces the list that every corpus preset uses. The script exits with status 1 when fewer than `--n-corpus` seeds pass.

| Flag | Default | Description |
|------|---------|-------------|
| `--n-corpus` | `100` | Soft progress target (all passing seeds are kept). |
| `--start-seed` | `0` | First candidate seed. |
| `--max-candidates` | `500` | Maximum candidates to probe. |
| `--workers` | `min(4, cpus-1)` | Parallel probe workers. |
| `--output` | `eval_corpus.json` | Output file, relative to the current directory. The runner reads `evaluation/eval_corpus.json`, so from the repository root the default writes a second file that no preset reads; pass `--output evaluation/eval_corpus.json` to replace the committed list. |

---

## Baselines

The evaluation compares the **semantic** discretization against the uniform voxel grid, varies the resolution of the semantic free space, and compares the system with TAMPURA.

### Uniform-Voxelization Baseline

Selected with `--baseline uniform`, this replaces the adaptive octree with a static uniform grid (`world/uniform_grid.py`) and skips cell merging: only the label of each cell changes between replans, and the lattice stays fixed. It is the direct, like-for-like comparison: same pipeline, same planner, only the free-space representation differs. The cell edge is `--uniform-cell-size` (default 0.05 m), raised to the scene's auto cell, the largest object axis plus 1 cm with trays excluded, when that is larger, because a cell smaller than the largest object leaves `boxel_fits` ungroundable. The semantic baseline's smallest leaf is the same auto cell unless `--min-boxel-size` is given, so by default both arms share one smallest boxel size. The runner sweeps both baselines side by side so every figure can show the semantic-vs-uniform contrast. See [Spatial Reasoning](Spatial_Reasoning).

### Free-Space Resolution

`--min-boxel-size F` sets the semantic octree's smallest leaf in metres. Unset, the floor is the auto cell (about 9 cm on random-pairs scenes and 6 cm on stack scenes). An explicit value is used as given and may lie below the auto cell. Object and shadow boxels are unaffected. A run records the requested value (`min_boxel_size`) and the one it used (`effective_min_boxel_size`). The resolution presets sweep the floor from 0.001 m to twice the auto cell; the uniform baseline has one feasible resolution per scene and is not swept.

### TAMPURA

**TAMPURA** (Curtis et al., 2024, *arXiv:2403.10454*) is a TAMP-under-uncertainty system. Both systems sample geometry online. TAMPURA rebuilds a probabilistic sparse model from the current belief at every control step (`from_scratch: true` in `find_dice.yml`) and computes a risk-aware policy on it; its released code plans with SymK, a Fast Downward derived top-k planner. This system runs deterministic classical search inside PDDLStream, with stream sampling interleaved, and replans when a sense contradicts the optimistic plan. The difference in cost is a difference in planning machinery, not a split between an offline and an online phase.

`evaluation/eval_runner.py` has no TAMPURA arm: `--baseline` accepts only `semantic` and `uniform`. TAMPURA enters the evaluation in two ways.

- **A reference bar in the sweep figures.** `tampura_wallclock_comparison` plots two bars: the mean and standard deviation of `wall_clock_s` over the successful `holding` cells of the semantic baseline at its default floor, and TAMPURA's loop time on `find_dice` from a local re-run of 2026-05-26 (`archive/tampura_bridge_plan_2026-10-25/tampura_sweep_2026-05-26.json`, a local record, not in the repository; see [Architecture Overview](Architecture_Overview#records-outside-the-repository)): 166.0 ± 85.0 s over the 11 of 20 episodes that succeeded. The TAMPURA constants are written into the plotter. `holding` is the `find_dice` analogue: find a hidden object and pick it up. TAMPURA's published figure of 57 ± 38 s (Partial Observability, N = 20) is a per-step time that includes simulated controller execution, so it is not plotted beside a per-episode time.
- **The bridge campaign.** Both systems run on `find_dice`, seed for seed, under one success criterion. The next sections describe it.

---

## A/B Evaluation Between Code States

The A/B evaluation compares the pipeline at two code states, seed for seed. On the cluster an arm is the snapshot of one commit (see Cluster Scripts), so the arms differ only in code.

- **Harness.** The cluster scripts `b1j_aa.sbatch`, `b3_ab.sbatch`, `b3_rerun.sbatch`, `b3_diag.sbatch` and `acceptance_dist.sbatch` run `tools/_eval_ab.py` once per arm with `--tag`, `--seeds`, `--scene random-pairs`, `--goal holding` and `--out-dir`. The repository does not track that file, on purpose: a tracked harness would be removed by checking out an earlier commit in the middle of an evaluation. The repository's history up to 22 November 2026 (not the current tree) holds, in `archive/eval_harness/`, two byte copies under names that nothing imports or runs, `_eval_ab.036a2634.py.txt` (the version of the cluster A/B runs) and `_eval_ab.56d211c4.py.txt` (the later version, which adds `--log-level normal` to the pipeline command with the same parse rules), with a `README.md` that gives each file's SHA-256 prefix. These scripts need a copy of one of them as `tools/_eval_ab.py`. `tools/acceptance_plan_counts.py` and `tools/b3_acceptance_report.py` read its result JSON: a `results` list with one record per run, holding `seed`, `success` and `plans_executed`. Those runs use the `random-pairs` scene and the `holding` goal, the search-heavy goal where planning changes show.
- **Report.** `tools/b3_acceptance_report.py` and `tools/acceptance_plan_counts.py` (below) count the outcome flips and test the plan counts of two arms.

Reading the result: at 20 seeds a difference of two or three seeds is noise (six configurations of the same quality spread from 11 to 17 successes of 20 in the six-arm sense-gate A/B of 2026-08-22). Trajectories are tie-break sensitive, and time comparisons need arms run back to back on an otherwise idle machine. Fresh seeds, for example 100-119, are used when the change under test was itself tuned on seeds 0-19.

On the cluster, `tools/cluster/acceptance_dist.sbatch` runs a reference snapshot and a candidate snapshot on the holding scene (seeds 0-19 and 100-119, three repetitions, interleaved per seed, exclusive node) with the same harness and checks that both snapshots hold the same harness file. `tools/acceptance_plan_counts.py` then tests the plan counts: with R and C the reference's and the candidate's three counts on a seed, the statistic is the sum over seeds of mean(C) minus mean(R); it is recomputed under 20000 random three-to-three splits of each seed's six counts, and the clause passes when p is at least 0.05. `tools/b3_acceptance_report.py` counts the outcome flips of an A/B against the flips of an A/A of the same code.

---

## TAMPURA Bridge Campaigns

The bridge runs this pipeline inside TAMPURA's own world, so the two systems are scored on one task, with TAMPURA's seeds, scene files, rollout, belief update and success criterion. The honesty rules of the comparison: no welds, no teleports of task objects or of the robot, no ground-truth reads that feed a decision, the planner exactly as in the main pipeline, TAMPURA's source untouched. The pre-registered protocol is the evaluation-protocol section ("EVAL PROTOCOL") of the bridge plan in `docs/PAPER_AUDIT.txt`; the plan, its review rounds and the evidence of each decision are in `archive/tampura_bridge_plan_2026-10-25/`.

### The Task and the Two Arms

`find_dice`: a Franka Panda must find a die hidden inside one of 1 to 5 upside-down cups on a table and hold it with the arm back at its home configuration; TAMPURA's rollout lasts 20 steps. TAMPURA ships three scene layouts, and a global seed picks one.

- **Arm T is TAMPURA unchanged.** `tools/run_tampura_timed.py` is TAMPURA's `run_planner.py` with one added import. It registers `tampura_policy_timed` (`tampura_bridge/timed_policy.py`), a subclass of `TampuraPolicy` that times `get_action` and writes the span to `get_action_spans.jsonl` in the run's save directory. It reaches TAMPURA's `Policy.rollout` unchanged through `super()` and, after the rollout has returned and their history is saved, makes one read of their final world (`tampura_bridge/final_world.py`, below). It runs in TAMPURA's own virtual environment.
- **Arm O is this pipeline.** `tampura_bridge/run_bridge_on_finddice.py` builds `FindDiceEnv` the way TAMPURA's driver does and runs TAMPURA's rollout with `BoxelBridgePolicy` (`tampura_bridge/policy.py`). The policy returns one action per episode, the schema `boxel_episode`, whose `execute_fn` runs the whole episode (`main()` of `test_full_pipeline.py`, a sequence of stage functions on one `EpisodeState`: set-up, render and boxelize, then the loop of `plan_or_stop` with PDDLStream and `execute_plan` with its `do_<action>` handlers, sense among them, then `judge_success`, `report_episode` and `close_episode`) inside TAMPURA's executing world, and TAMPURA's no-op afterwards. TAMPURA's `env.step`, belief update and reward run untouched. The terminal observation is built from physical readback alone (`tampura_bridge/scoring.py`): the body both finger pads hold with at least 0.5 N and no constraint on it, and the readings of the seven arm joints. TAMPURA's reward then reads `holding` and `at-home` on its own belief. The task knowledge the bridge declares (class sizes, masses, the home configuration) is in `tampura_bridge/task_spec.py`.

### Protocol

`tools/_bridge_campaign.py` (standard library only) drives both arms. Its defaults are seeds 0-19, two repetitions and one wall cap of 900 s per episode that the harness owns: the process group is killed at the cap. Episodes run serially, repetition 1 complete before repetition 2 starts, and within a repetition seed by seed, T and then O. Before every episode the harness looks for any other pipeline process (`test_full_pipeline`, `run_planner`, `run_bridge_on_finddice`, `run_tampura_timed`, `tampura_sweep`, `_bridge_campaign`) and stops when it finds one. By default both arms run with `PYTHONHASHSEED=0` and `BOXEL_EYE_IMAGES=0`. Arm O's per-call planning budget (`--max-plan-time`) equals the cap.

- **Success** is `rewards[-1] == 1.0` of TAMPURA's `RolloutHistory`. Arm T's history is read in TAMPURA's own environment with nothing of ours on the path. For arm O the driver writes one `outcome` field that combines `rewards[-1]`, the error if there is one, and the per-episode gates; success is never `rewards[-1]` alone.
- **Statuses** are `success`, `failure`, `gate_failed`, `crashed` and `killed`. A killed or crashed episode is a failure whose times are the cap, flagged as censored. A gate-failed episode keeps its times and the name of its gate; it is never excluded and never re-run.
- **Stop rules.** A violation of a per-run gate (the tree gate G13 or the scene-map gate G19) stops the campaign, and so do three gate-failed episodes of one arm with the same gate. A stopped campaign exits with status 2 and records the reason. An episode whose wall clock exceeds 1.5 times the cap (a stalled host) is re-run once and flagged.
- **Scene map.** TAMPURA picks the scene file with `random.choice` over a directory listing, and the laptop and the cluster list the folder in different orders. The loaded scene of every seed must equal the pinned map (`SCENE_MAP` in `tools/bridge_gates.py`, the cluster's). A GUI run, or a headless diagnostic run with `--allow-g19-mismatch 1`, continues past a mismatch, is flagged and is never scored. Seeds outside the campaign's twenty (the generated scenes, below) are pinned by a manifest that the environment variable `BRIDGE_SCENE_MANIFEST` names; it never re-pins one of the campaign's seeds.
- **Resumable.** `campaign.jsonl` gets one record per episode as it lands. `campaign.json` holds the metadata: the SHA-256 of the harness, the snapshot commit, TAMPURA's two commits, a hash of each environment's package list, the `find_dice.yml` text, the hash of `task_spec.py`, the pick-squeeze defaults, host, CPU, kernel, Slurm job and the protocol constants.
- **Fresh episode folders.** An episode folder that already holds an earlier run (an episode cut by a kill and run again on resume, or a relaunch into the same `--out`) is renamed to the first free `<name>.stale<k>` before the episode starts, so the new run starts empty and reads nothing of the old one; the record names the new path (`stale_dir_moved_to`). The old folder is renamed, never deleted.
- **World counts.** Every episode record carries the fields of World Counts above: arm T's carry is kinematic (`drops` 0, `cannot happen`; its execution reports no collision, so `collisions` is `not detected`), arm O's come from the driver's episode record, or from the run's counts file when the episode was killed at the cap.
- **Smoke mode** (`--mode smoke`) runs one TAMPURA step and stops arm O before planning. It tests the plumbing only.
- **Disk.** `--drop-t-history` deletes arm T's `RolloutHistory` pickle (12 to 16 MB per episode) once its rewards, times and actions are in the episode's record; the record notes the deletion and its size.

### Honesty Gates

`tools/bridge_gates.py` (standard library only) checks that an episode stayed within the rules. It exits 0 when every gate passes. `python tools/gen_bridge_domain.py` writes M8's generated domain (`--check` exits 1 when it is missing or stale); `--look` and `--look-centred` do the same for the boxel look's and the object-centred look's domains.

| Command | Checks |
|---------|--------|
| `static` | Over the campaign's import graph: every PyBullet call that writes world or robot state and every ground-truth read must be on the reviewed allowlist `tools/bridge_gates_allowlist.txt`; no scene literal (cup, die and category names, problem files); `pddlstream` imported only by `planning/pddlstream_planner.py` and `planning/streams.py`; and a naming lint over the bridge and campaign files. The allowlist lists each reviewed call with its file, function, line and reason, among them the two `resetJointState` calls of `sensing/arm_eye.py` that put the arm at its start configuration for `--eye arm` (its own world and the plan twin). |
| `domain` | The hashes of the live domain and stream files, and that the generated domain `pddl/domain_pddlstream_m8.pddl`, which an M8 run loads, equals the live domain plus M8's declared delta as `tools/gen_bridge_domain.py` writes it. The same for the two look domains (`pddl/domain_pddlstream_look.pddl` and `pddl/domain_pddlstream_look_centred.pddl`): each must equal the live domain plus M8's delta plus the look delta, as `look_domain.generate` writes it. The stream file is always the live one. |
| `ledger RUN_DIR [--m7 on\|off]` | From a run ledger: the executed steps are the planned steps in order with every early end labelled, each commanded place target is the planned boxel's centre, every shadow belief change names its observation channel, every sense step has its classified outcome (G15) and every look step its `look_reveals` and `look_result` rows (G15L), the run loaded the domain its switches require (for a run with a look, the look domain of its mode), the driver's clock and seed hygiene, the scene map, and the counters of the runtime hooks (all zero). The channels are `planned_sense_render`, `sweep_render`, `lost_caster_render`, `strike_park`, `observed_before_placement`, `planned_look_render` (a look's named regions only) and `suspension_over` (a region back to unknown after an F9 suspension, only while a suspension is open); `rediscovery_render` has no writer in the code and fails the gate if a row names it. With M7 on, the gate also reads each `contains_nontarget` sense through its `sense_discovery` rows: a sensed region removed at an F9 give-up, removed with nothing recast and nothing parked, or neither removed nor parked fails. |
| `allowlist-draft` | Prints the allowlist lines for the hits of the static scan, as a draft for review. |
| `tree` (`--save F`, `--compare F`) | TAMPURA's two source trees are unmodified before and after a run: hashes of the tracked files, git status, the package list. |
| `tdriver` | The arm T driver equals TAMPURA's `run_planner.py` plus one import. |
| `all` | Every gate that needs no run. |

The runtime half is `tampura_bridge/gate_hooks.py`: wrappers on the PyBullet functions that write state, on motor commands, on `stepSimulation`, on pose and contact queries of task bodies, on camera calls (G20: a render uses the declared matrices or, in a client whose robot is registered, the wrist camera's matrices at that robot's current forward kinematics), on `PDDLStreamPlanner.plan` and on `solve()`. A violation raises and increments a counter; the counters reach the ledger when the episode ends, and any count above zero fails the episode. `tampura_bridge/g13_runtime.py` checks once per run, before the rollout, that exactly the expected classes are registered and that TAMPURA's `rollout` and classes are unpatched. For arm O the policy class defines `__init__` and `get_action` only and its `rollout` is TAMPURA's `Policy.rollout`. For arm T `TampuraPolicy.rollout` must be `Policy.rollout`, the policy class defines `__init__`, `get_action` and `rollout`, and its `rollout` is compared as code (the syntax tree, comments and docstring aside) with the one reviewed body `REVIEWED_ARM_T_ROLLOUT`: TAMPURA's rollout through `super()`, one call of `final_world.record_after_rollout`, and the result returned unchanged. Any other body fails the run. The result is recorded in `g13_runtime.json`.

### The Standard Success Test (`tampura_bridge/final_world.py`)

TAMPURA's executor carries the held body kinematically, so the standard test of the generated-scene evaluation reads, for arm T, the same physical facts in a geometric form from its live world after the rollout: the target category's body is in TAMPURA's grasp (`attached`), both finger pads are within `PAD_GAP_MAX_M` (5 mm) of it (`getClosestPoints` within `SEARCH_DISTANCE_M`, 0.05 m), and the seven arm joints equal the home configuration under TAMPURA's own at-home test (`np.allclose` with rtol and atol 1e-4), read from the joints and not from the belief. `final_world.json` holds the raw gaps and joint readings beside the verdict (`pads_on_target`, `standard_success`), so a threshold can be re-judged from the records. A failed read never raises: the file carries `ok: false` and the harness does not count the episode. Nothing it reads reaches TAMPURA's policy, belief or history. `tools/_bridge_campaign.py` adds `final_world`, `standard_read` and `standard_success` to arm T's record beside TAMPURA's reward.

### Report

`python tools/_bridge_report.py CAMPAIGN_DIR [--out-dir DIR] [--no-figures]` reads `campaign.jsonl` and `campaign.json`:

- the paired per-seed table of repetition 1 (seed, scene, both outcomes, both times);
- McNemar's exact test on the discordant seeds as the primary test, Fisher's exact test (two-sided) as the secondary one, and Wilson 95 % intervals on every rate; per-layout rates are given without tests;
- repetition 2 as the stability check, with the per-seed flips; it is never pooled with repetition 1;
- the times as mean, population standard deviation, median and n, over all episodes (censored ones flagged) and over the successes: t1 loop time (`time_deltas[-1]`; arm T's covers kinematic execution, arm O's stepped physics), t2 process wall time, t3 time to the first reward of 1.0, t4 macro actions (arm O's raw dispatched count beside it), t5 planning time (arm T: the summed `get_action` spans; arm O: the summed `plan()` calls, with its set-up share as its own column);
- the agreement of arm T with the as-shipped reference block (`archive/tampura_bridge_plan_2026-10-25/bf/BF9_b1g/`) under the pre-registered rule: the two blocks may differ per seed only on seeds that also flipped between the 2026-05-26 laptop block and that reference block;
- the figures `anytime_<campaign>.png` (cumulative success fraction against elapsed loop time up to the cap) and `looptime_<campaign>.png` (loop time per seed), named after the campaign directory so that no existing plot is overwritten, the per-arm files `T/rep<k>.json` and `O/rep<k>.json`, and the report itself as `report_<campaign>.json` and `report_<campaign>.txt`.

### Cluster Scripts

Campaigns run on a Slurm cluster (a CPU partition, exclusive nodes for the campaign jobs, jobs submitted from its login node; the slip and generated-scene jobs share a node). Our code travels as an immutable snapshot, and the scripts in `tools/cluster/` do the rest:

| Script | Purpose |
|--------|---------|
| `push_snapshot.ps1` | `git archive` of one commit (tracked files only), uploaded and unpacked read-only as `sb_<sha>` under the project's work directory on the cluster. The cluster's work folder, ssh host and partition are read from the git-ignored `tools/cluster/cluster.local.json` (`cluster.local.example.json` shows the form); the job scripts name no partition, node or folder, which come from the `sbatch` line and `P4_WORK` (a local folder for a dry run). It makes room under the data cap first and prints the `sbatch` lines. |
| `setup_arm_t.sbatch`, `setup_arm_o.sbatch` | Build the two environments: TAMPURA at the pinned commits, and arm O's own virtual environment holding the same package set. |
| `b1g_tampura_as_shipped.sbatch` | TAMPURA as shipped, seeds 0-19, once, through `tools/tampura_sweep_cluster.py`: the reference block of arm T. |
| `bridge_run.sbatch` | Arm O alone on chosen seeds, `full` or `smoke`; the tree gate runs before and after, the static gates on the snapshot. |
| `b8_campaign.sbatch` | The campaign: `sb_<sha> full\|smoke REPS SEEDS`. It runs `bridge_gates.py all --save` before the first episode, the harness, then the tree comparison and the static gates, then the cluster pruner. `RESUME=<campaign dir>` continues a cut campaign. |
| `b1j_aa.sbatch`, `b3_ab.sbatch`, `b3_rerun.sbatch`, `b3_diag.sbatch`, `acceptance_dist.sbatch` | A/A and A/B runs of the pipeline on the holding scene that accept or reject a change under the bridge: the A/A and the A/B run seeds 0-19 and 100-119, the A/A gives the noise floor, the A/B compares a candidate snapshot with a reference, the re-run script repeats each seed that differed, the diagnostic script finds the snapshot that first changes a reproduced difference, and `acceptance_dist.sbatch` runs the three-repetition test described above. |
| `b1j_tests.sbatch` | Tests of arm O's virtual environment: the import sets, identical scene layouts under both environments, a `RolloutHistory` pickled in one environment loading in the other, and a smoke run of the holding scene whose ledger the reader checks. |
| `b2_deliverable.sbatch` | Seeds 0 and 1 through the bridge with `--stop-before-planning 1`, the tree gate before and after, each run's ledger read by `bridge_gates.py`, and the static gates on the snapshot. |
| `slip_eval.sbatch` | The die-slip evaluation (`tools/slip_eval.py`): arm O alone on `find_dice`, serial, from a snapshot, on a shared node (8 CPUs, 24 GB), one job per group of arms. The base arm runs in every job as the within-job control. No screenshots. |
| `slip_t.sbatch` | TAMPURA as shipped on the same seeds and repetitions through `tools/_bridge_campaign.py --arms T --drop-t-history`, on a shared node like the slip jobs, with the per-run gates before the first episode and the tree check after the last. |
| `gen_eval.sbatch` | The generated-scene evaluation (`tools/gen_scene_eval.py`): both arms, interleaved per scene, on a shared node, one job per group of scenes; the per-run gates before the first episode and the tree check after the last. An optional second snapshot adds arm O2 (the job runs T, O and O2 back to back on each scene and runs the gates on that tree too). Without a second snapshot, `P4_ARMS` (for example `O`) picks the arms; `P4_O_ARGS` passes pipeline flags to arm O (for example `--interior-regions on --look boxel --eye arm`, the arm camera) and `P4_SHOTS` sets `--shots` (default `failures`). The job prints the memory at its start and after its end, and the harness's exit status 4 (low memory) is reported. With `P4_LOCAL=1` the job's folder lives on the node's own disk and becomes one tarball at the end, and an I/O probe times a file open and a 4 kB write with fsync on the shared volume and on the local disk every 20 s (`io_probe.tsv`). |
| `fd_defaults.sbatch` | The candidate-defaults check on `find_dice` (`tools/slip_eval.py`, ours against ours, no TAMPURA arm) on the shipped scenes (set S: as the slip evaluation runs them, cap 600 s) or the generated scenes (set G: every episode in a fresh folder that holds only its scene, cap 900 s). Arguments: snapshot, scene set, arms, seeds, repetitions, output. The frame is that of `gen_eval.sbatch`: gates before, tree check after, `P4_LOCAL=1`, the I/O probe. Read with `tools/fd_defaults_table.py`. |
| `cu_eval.sbatch` | TAMPURA's `class_uncertain` task (`tools/cu_eval.py`, below): one job per group of seeds on its own node, 8 CPUs and 24 GB, one process per episode from a scratch directory on the node's disk; TAMPURA's tree is read, never written, and the files an episode reads are hashed before the first and after the last episode (a difference prints `TREE CHANGED`). Arguments: snapshot, seeds, repetitions (default 3), output. `CU_CAP` (default 3600 s), `CU_HASHSEED` and `CU_DRY=1` set the cap, the hash seed and a dry run. `CU_ARMS` (`T,S` by default, or `T` or `S` alone) adds arm `S`: after arm T, on the same seeds (one range `A-B`), the job runs `tasks_probe/run_sb.sh` and `tasks_probe/run_cr.sh` of the snapshot, files the repository does not contain; without them arm `S` is reported as not run. |
| `bf70_timing.sbatch` | Whether the final-world read after TAMPURA's rollout costs arm T wall time: eight arm T episodes on one generated scene on one node, one warm-up per snapshot (discarded) and three pairs of the snapshot with the read against one without it, the order alternating. Each episode runs under `tools/cluster/rusage_run.py`. |
| `rusage_run.py` | Runs one command and records what it cost: return code, wall time, CPU time, peak resident memory, blocks read and page faults from the kernel's accounting of the child, the load average and available memory at start and end, and a timeout that ends the command's own process group. Usage: `rusage_run.py OUT.json TIMEOUT_S CONSOLE_FILE -- COMMAND ...`. |
| `cu_t.py` | The arm T driver of the `class_uncertain` task (below). |
| `p6_gen_scenes.sbatch` | Fresh `find_dice` scenes (the seeds given, for example 140-339) from TAMPURA's own generator, unmodified (`tools/gen_find_dice_scenes.py`): scene s is the first scene the generator accepts after seeding both random generators with s; nothing is filtered and a seed with no scene is listed, never replaced. Result: one small tarball. |
| `p6_tabletop.sbatch`, `p6_run.py` | The tabletop benchmark (below). |
| `prune_work.sh`, `prune_work.ps1` | The cluster's data retention (below). |

### Die-Slip Evaluation (`tools/slip_eval.py`)

`tools/slip_eval.py` evaluates the die-slip fixes of PAPER_AUDIT BF#59 (the switches of `acting/slip_fixes.py`, described in [Execution Pipeline](Execution_Pipeline)) on TAMPURA's `find_dice`, arm O alone, headless and serial, from a code snapshot. An arm is a set of fixes: `base` switches none on, `a+b` the fixes `a` and `b` together; every seed runs under every arm. The seeds are the outer loop of a repetition, so one seed's arms run back to back under the same machine conditions. The replicated seeds (`--rep-seeds`) run `--reps` times, every other seed once: repetition 0 covers every seed and the later ones the replicated seeds, so a cut job still holds a complete first pass. Each episode is the bridge driver with `--allow-g19-mismatch 1` on the laptop; on the cluster the pinned scene map matches.

An arm can carry a driver flag after an `@`: `a+b@corridor_object` runs the fixes `a` and `b` with the driver flag that the table `ARM_FLAGS` names for `corridor_object` (`--corridor-test object`; under the look, which the driver starts by default, the corridor test does not run, so this arm changes nothing there). The table is fixed, an unknown flag name or one the snapshot's driver does not have fails before any episode, and an arm stays a name in the record.

Options: `--snapshot`, `--out`, `--arms` (default `base`), `--seeds` (default `0-19`), `--reps`, `--rep-seeds`, `--cap` (default 600 s), `--python`, `--cwd`, `--scenes FOLDER`, `--rotate` and `--summary` to print the tables of an `--out` again. `--scenes` takes a folder with a `manifest.json` of generated scenes (see Generated-Scene Evaluation): every episode runs in a fresh folder that holds only its seed's scene, the row says which scene the episode loaded (`scene`, `scene_seen`, `scene_ok`), and `BRIDGE_SCENE_MANIFEST` must name that manifest. `--rotate` starts each seed's arms one arm further for every seed and repetition, so no arm is always first on a seed. The rows also carry the failed gates, the crash error, the switches the driver ran with and the world-counts fields (the pipeline's goal check is the success test). `results.jsonl` holds one row per episode: arm, seed, repetition, return code, wall time, the bridge's outcome, `tools/episode_metrics.py`'s metrics, and the carries and losses counted from the run's logs (a carry is a verified pick of the die; a loss is a die lost after its lift, in a carry under `carry_hold_check`, or at the goal check). `summary.txt` gives, per arm, the counts and the loss rate per carry, the medians over the seeds every arm ran to the ledger's close, each arm against `base` on the seeds both closed, and the replication's disagreement (the variance of one scene under the same settings). A rerun skips the episodes `results.jsonl` already holds.

`tools/slip_check.sh CHECKOUT [SEED] [FIXES]` runs the checks of one checkout under WSL: the unit tests, the bridge tests, the static gates and one headless `find_dice` episode, each under the pipeline lock that serialises runs (two episodes at once corrupt PDDLStream's `temp/`).

### Generated-Scene Evaluation (`tools/gen_scene_eval.py`)

Both arms on find_dice scenes made by TAMPURA's own generator (see **Generated Scenes** in [Scene Environment](Scene_Environment); PAPER_AUDIT BF#63). Every episode runs in a fresh directory that holds its one scene, so the episode loads it whatever the seed draws, with their code and tree untouched; the episode's global seed is the scene's seed. Per repetition the scenes are the outer loop and the arms run back to back on each scene, T then O, so both arms meet the same machine. Arm T is `tools/_bridge_campaign.py`'s `episode_t` (their planner as shipped, success `rewards[-1] == 1.0`); arm O is `tools/slip_eval.py`'s `run_episode` with the four default fixes (success is the bridge's outcome `success`). Both run under one wall cap.

**Success is the standard test on both arms.** Arm O: the bridge's outcome `success` and the pipeline's own goal check both say success (the die between both pads at 0.5 N, the arm at home). Arm T: the physical facts of its final world, read after the rollout (`tampura_bridge/final_world.py`, see The Standard Success Test: the target attached, both pads within 5 mm of it, the arm at home). TAMPURA's own reward stays in the record and in the row's `t_reward_success`. `--t-headline standard|reward` (default `standard`, `--report` only) picks which of the two is arm T's headline in the report; the report prints both per counted arm T episode and counts both, and opens with the caveat that arm T's test is geometric and arm O's physical.

**One attempt per (arm, scene, repetition), and its row is the result.** A crash (TAMPURA's exception, ours, no outcome), a hang to the cap, and an outcome whose final world could not be read are failures of that arm and count (`counts` true, `success` false, the cause in `why`). Only a fault that is not a failure of the arm does not count: the episode loaded another scene, only the scene gates (G19, G19h) failed on arm O, a gate failed on arm T, the history reader could not read arm T's pickle (an error of the reader), or an arm T episode was cut by the job or runner (a started episode whose start marker has no row; for arm O a cut is a counted failure). Such a fault is listed, never run again, and the report says it is not full. No episode runs a second time: a cell with a row is skipped on resume, a cell without one runs as its first attempt, and a later duplicate row is listed and never counted.

**Action cap.** TAMPURA's rollout lasts 20 steps. Arm O is held to that horizon on a proxy: `t_equiv`, the episode's picks, places, senses and observes plus one go-home on a success (`CAP_ACTIONS` = 20). Looks are not among these counts, so for an arm O run with the look, the driver's default, the cap does not limit the search actions. Episodes run uncapped and the cap is a cut-off on each episode's own count: `success` is the uncapped result, `capped_success` is success with `t_equiv` at most 20 (arm T keeps its own 20 steps). The report prints the capped view as the headline and the uncapped view beside it.

**Arms.** `--arms` takes `T,O` (default), `T,O,O2` or `O2`. Arm O2 is arm O's episode from a second snapshot (`--snapshot-o2`) on the same scenes with the same switches, environment and cap; the runner checks that both snapshots hold the same manifest and scene files byte for byte, and the report adds the pairs O2 against O and O2 against T.

**Stop rules.** Three episodes of one arm under the same gate stop the job: a gate is any name in a record's `gate_failures` (for arm O whichever gate the ledger reader failed), or `FINAL_WORLD` for an unread world of arm T. The job writes the stop to `metadata.json`, prints `STOPPED` and exits with status 2. A start marker is written before every episode (`started/`) and removed when its row is written.

**Memory.** Every episode runs in a process of its own and the harness measures around it with `tools/memwatch.py` (below): `MemAvailable` at the start, at every 2 s poll and at the end, the biggest resident set of one process and the highest sum over its processes, and new `/dev/shm` names and pipeline processes left behind (reported, never ended). The row carries them as `mem` (kB) and the flag `peak_over_6gb`. `MemAvailable` under 4 GB at any reading stops the job after that episode's row (the `STOPPED_LOW_MEMORY` line, `STOPPED_LOW_MEMORY.txt`, status 4); `--min-avail-gb` and `--peak-report-gb` change the two limits, 0 only records.

**World counts.** Every row carries `drops`, `collisions`, their detectors and `clean_success` (World Counts above), under the row's own success test. The report lists the episodes with a drop or a collision per arm and prints clean success beside success.

Options: `--report DIR [DIR ...]`, `--snapshot`, `--out`, `--seeds`, `--reps` (default 2), `--cap` (default 600 s; the cluster job passes 900 s), `--python-o` (arm O's interpreter), `--venv-t`, `--tampura-work`, `--shots`, `--arms`, `--snapshot-o2`, `--o-args`, `--min-avail-gb`, `--peak-report-gb`, `--t-headline`. `--o-args` is one quoted string of extra pipeline flags for arm O and O2, for example the camera (`'--interior-regions on --look boxel --eye arm'`); it is recorded in `metadata.json`. An empty string gives the driver's defaults (the look from a boxel, the arm camera, interior regions on); sense and observe with the fixed camera and interior regions is `'--interior-regions on --look off --eye fixed'`. Arm T never takes it, so a run with `--o-args` compares an arm O with another camera against TAMPURA on the same scenes.

Every run that is not a counted success keeps its last two camera views and a `meta.json` under `OUT/failures/<arm>_s<seed>_r<rep>_a<attempt>/` (arm T's from its `RolloutHistory`, arm O's two fixed overview cameras over the table, `overview_final.png` and `overview_final_top.png`, written by the bridge driver after the rollout with the target ringed where the world eye's last record puts it, and its last eye images); `--shots all` keeps the views of successes too, `none` takes none. `--report OUT [OUT ...]` prints the tables of finished result directories. PAPER_AUDIT BF#63 records two runs of this evaluation on 40 generated scenes (seeds 100 to 139, 900 s cap): arm O solved 57 of 80 counted episodes in both runs, arm T 46 of 76 in the second run (those runs scored arm T by TAMPURA's own reward and re-ran an uncounted episode once). Arm O's view in both runs was the fixed camera at the pose of TAMPURA's home wrist camera (the `--eye fixed` setting, the driver's default when these runs were made; it is `arm` now); the arm camera (`sensing/arm_eye.py`, `--eye arm`) is a separate setting that these runs did not use (see [Look and Arm Camera](Look_and_Arm_Camera)).

### Draw-Equivalence Check (`tools/draw_equiv_run.py`, `tools/draw_equiv_compare.py`)

`run tampura -Draw boxels` must change nothing the run does or sees. `tools/draw_equiv_run.py` runs the bridge driver in its own process exactly as `run tampura` does, with every `getCameraImage` result hashed on the way through (the wrappers read what the simulator returns and return it unchanged), and writes `render_hashes.jsonl`, `run_info.json` and, at the end, `probe_final.json` (the global RNG states, the bodies of every client, the debug lines and texts added). `tools/draw_equiv_compare.py RUN_A RUN_B --drawing none|a|b` compares two such runs record for record and exits 0 when no line is `DIFF` or `FAIL`. PDDLStream decides with wall clocks, so the planner can return another plan on identical inputs; the comparison therefore locates the first differing ledger row and classifies it: a planner row with everything before it identical is noise (`planner`), anything else (a step, a sense result, an executing-client render) is `world` and a `DIFF`. The streams that do not depend on the plan are still judged whole. The global RNG states are judged apart (line `rng`), and only when both runs' planners ran the same RRT-Connect searches, read from each run's log (the query and how the search ended): the searches draw from the global numpy and `random` generators, so a planner that went round a blocked path by search in one run and by a direct move in the other leaves another state behind. When the searches differ and the states differ, the line is `info` and not judged. The lines are `floor`, `inputs`, `diverge`, `plans`, `steps`, `ledger`, `eye`, `episode`, `renders`, `gl panes` (reported, never judged), `gates`, `bodies` (the executing client's body counts), `final` (the bodies of every client and the exit code), `rng` and `drew` (the run named by `--drawing` has more debug lines and labels than the other, or with `none` neither has a label). `tools/run_procs.sh` lists the harness as `check harness`.

### Arm-Camera Render Audit (`tools/eye_render_audit.py`)

With `--eye arm` every image the robot sees must come from the wrist camera at the arm's own pose ([Look and Arm Camera](Look_and_Arm_Camera)). `tools/eye_render_audit.py --out DIR [--seed N] [-- PIPELINE_FLAGS]` tests that on one tabletop episode. It runs `main()` of `test_full_pipeline.py` headless in a direct world with `--look boxel --eye arm` on the scene that `run boxels` builds (`--scene random-pairs --goal holding --n-occluders 2`, seed `--seed`, default 0); further pipeline flags after `--` are appended as they are. A hook on `pybullet.getCameraImage` records every render: its client, the frames above the call, the eye position and whether the view and projection matrices are the wrist camera's at the forward kinematics of that client's robot at that moment, compared with the tolerance of gate G20 (`GateConfig.camera_tol`, 1e-6). The robots are the env's own in `env.client_id` and the plan twin's in `env.plan_client_id`; a render in any other client has no robot and fails.

It writes `renders.tsv` (one row per render: index, client, side, `wrist_at_fk`, eye position, callers) and `summary.json` (the arguments, the number of renders and of renders that are not the wrist camera, both counted by side and by caller, and the episode's return value or error) into `DIR`, prints every render that is not the wrist camera at its pose, and exits 1 when there is one, 2 when every render passed but the episode raised, and 0 otherwise. It is not a unit test: an episode takes 10 to 40 s, and like every pipeline run it must not overlap another one (see Running a Sweep).

### Candidate-Defaults Table (`tools/fd_defaults_table.py`)

`python tools/fd_defaults_table.py JOB_DIR [JOB_DIR ...] [--out FILE]` (standard library only) turns the job folders of `fd_defaults.sbatch` (`results.jsonl` and `metadata.json` of `tools/slip_eval.py`) into the table of the candidate-defaults check, with the comparisons declared before the jobs and no others. A job whose metadata names a scenes folder is set G (generated scenes), any other is set S (shipped scenes); the sets are never pooled and jobs of different snapshots are refused. The arms are `def` (`solver_iters+force_hold+pose_radius_keep+grasp_wrist_home`, the four default fixes), `deftrap` (`def` plus `carry_trapezoid`, a slip fix that `test_full_pipeline.py` registers, off by default), `trap` (`carry_trapezoid` alone) and `deftrap_co` (`deftrap@corridor_object`, that is `deftrap` with the driver flag `--corridor-test object`); `--def`, `--deftrap`, `--trap` and `--co` give the arm names of a job that used other ones.

Counting: success is the bridge's status and the pipeline's goal check together; an episode at the cap is a failure of its arm; `no plan` is the exit reason `planner_failed`; an episode with no outcome that the cap did not end (a crash), or on set G one that loaded another scene than its own, is void for every arm and listed; a seed and repetition that some arm has no row for (a cut job) is left out for every arm and listed. Comparisons: (a) `deftrap` and `trap` against `def` on losses per carry (Fisher's exact test, two-sided, Clopper-Pearson 95 % per arm), and on successes and episodes at the cap by seed and repetition (exact McNemar), on set G also by scene on the first repetition alone; (b) `deftrap_co` against `deftrap` on successes and no-plan endings (exact McNemar) and on planning time per plan call and wall time as paired medians over the pairs both arms ran to the ledger's close; and the execution time of `deftrap` over `def` as the median of the ratios over such pairs.

### TAMPURA on `class_uncertain` (`tools/cu_eval.py`)

`class_uncertain` is a second task of TAMPURA's released environments. `tools/cu_eval.py` runs TAMPURA's own `run_planner.py` on it (arm T) through `tools/cluster/cu_t.py`, in TAMPURA's virtual environment, from a scratch directory of its own that holds only two links into TAMPURA's tree (`env_configs` and the task's problems). TAMPURA's tree is never written, and the scratch directory is removed by its exact path when the episode ends. Each episode is one process; the episode's own files stay in `OUT/T/seed<N>_rep<R>/`.

`cu_t.py` executes `run_planner.py` unchanged (`runpy`, with TAMPURA's argument parser, seeding, environment and rollout) and adds one planner name, `tampura_policy_cu_read`: `TampuraPolicy` subclassed so that `get_action` is timed (`get_action_spans.jsonl`) and `rollout` calls TAMPURA's unchanged, then reads their executing world once, after the rollout has returned and their history is saved. The read is a world-state test, `world_test` of a `cu_rand.py` in the folder that `--world-test-dir` names (every true fruit rests in the bowl, no break reported; `tools/cu_eval.py` passes `<snapshot>/tasks_probe`, and `cu_t.py` stops before the run when the file is missing); the handle of their executing world is taken before the rollout starts, because their environment sets its state to `None` after a failed drop. The result goes to `cu_final_world.json`; a rollout that raises is recorded there too and raised again (a failure of the arm). `cu_t_runtime.json` records where TAMPURA's two packages were imported from and what the subclass overrides.

The repository does not contain `tasks_probe/cu_rand.py`. `tools/cu_eval.py` checks for it, with `cu_t.py`, TAMPURA's `run_planner.py`, `env_configs/class_uncertain.yml` and the interpreter of `--venv-t`, before the first episode and exits with status 2 and nothing run when one is missing; `--dry-run` and `--report` do not need it.

```
python tools/cu_eval.py --snapshot SB --out OUT --seeds 0-4 --reps 3 --venv-t TW/.venv --tampura-work TW
python tools/cu_eval.py --report OUT [OUT ...]
```

| Option | Default | Meaning |
|--------|---------|---------|
| `--seeds`, `--reps` | none, 1 | Seeds (`0-4,7`) and repetitions. Repetitions are the outer loop, so a cut job holds whole repetitions first. A row that exists is not run again, so a second call of the same folder resumes. |
| `--cap` | `3600` | Wall cap per episode, seconds. |
| `--scratch` | `/tmp` | Where the episodes get their working directories. |
| `--hashseed` | `episode` | `PYTHONHASHSEED`: `episode` gives each episode its own recorded value (1000 x seed + repetition + 1), a number sets it for all, `unset` leaves it out. Under one hash seed TAMPURA's run can repeat itself to the action. |
| `--dry-run`, `--smoke` | off | Print the episodes and commands; or cut TAMPURA's run to two steps with a small sample (a check of the mechanics, never a result; its rows go to `rows_T_smoke.jsonl`). |
| `--min-avail-gb`, `--peak-report-gb` | 4, 6 | The memory limits (Memory Measurement below). |
| `--t-headline` | `standard` | `--report` only: the world-state test at the end, or TAMPURA's own reward, as the headline; both are printed and counted either way. |

A row of `OUT/rows_T.jsonl` holds the task, seed, repetition, steps, actions, rewards, the step of the first reward, the discounted return (gamma 0.98), `world_success_end` (the world-state test), `success_first_goal` (TAMPURA's reward), the no-op count, the `broken` reports, crash and timeout flags, return code, wall time, the summed `get_action` time, the read time, `counts` (false when the episode gave no world test for a cause that is not the arm's, with the cause in `why`), `mem` and `peak_over_6gb`. A timeout and a crash inside their rollout are failures of the arm and count. The five world-count fields say `cannot happen (kinematic carry)` for drops and `not detected (their execution reports no collision)` for collisions, with `clean_success` unknown: no step of their run is watched. `--report` prints the counts of both criteria, the episodes on which they differ, timeouts, crashes, `broken` reports, the episodes that did not count and the wall times.

### Memory Measurement (`tools/memwatch.py`)

Standard library only, shared by `tools/gen_scene_eval.py`, `tools/cu_eval.py` and `tools/cluster/p6_run.py`; its `/proc` readers take their root as an argument so that the parsers run on any host. Around every episode the harness records, in kB: `MemAvailable` at the start and at the end and its lowest reading (at the start, every 2 s poll and the end), the biggest resident set of one process of the episode (exact when the harness's children high-water mark rose during the episode, else the largest one seen at a poll), the highest sum of resident sets over the processes below the harness (an upper bound), the harness's own resident set at the end (flat across episodes means nothing accumulates), processes of the pipeline programs left behind and new names in `/dev/shm` (both reported, never ended or deleted). The row carries them as `mem` and the flag `peak_over_6gb`.

The stop rule: `MemAvailable` under the limit (4 GB, `--min-avail-gb`) at any reading of an episode stops the batch after that episode's row, and nothing starts under it; a peak over 6 GB (`--peak-report-gb`) is flagged and reported. A limit of 0 only records. A stop writes `STOPPED_LOW_MEMORY.txt`, prints the `STOPPED_LOW_MEMORY` line and the harness exits with status 4. Nothing in the module ends a process or drops a cache.

### Tabletop Benchmark of Two Code States (`tools/p6_*`)

The benchmark runs the matrix scenes (random-pairs with the holding and find-and-tray-stack goals at 2, 3 and 4 occluders, stack at heights 2, 3 and 4; semantic baseline, auto cell size, unit costs off, one episode per cell) for two code states, A (the current code) and B (the code of the thesis), each through its own runner (`evaluation/eval_runner.py`, or `eval_runner.py` at the root of a commit from before the folder layout, such as the thesis code).

- `tools/p6_slots.py` fixes the seed slots. Slot i (0 to 29) is one seed index: arm B runs the seed `S_B[i]` of the thesis list (the first 30 seeds of `evaluation/eval_corpus_2026-05-15.json`) on every cell; arm A runs `S_A[i]` (the first 30 seeds of `evaluation/eval_corpus.json`) on random-pairs and `S_B[i]` on stack, so that stack cells line up with the thesis sweep. A slot has 9 cells per arm; a job takes two slots (15 jobs) and the arm order alternates by slot parity.
- `tools/cluster/p6_run.py --arm A|B --slot N --out DIR [--timeout 1800] [--set slot|smoke|all] [--only-tags ...] [--dry-run] [--min-avail-gb] [--peak-report-gb] [--fresh-stream-stats]` runs one slot through the arm's own runner, from the arm's code directory. The cells are injected into the runner's `MATRIX_PRESETS` as the preset `p6-slot` and no `--extra-arg` is passed (an argument that overrides a cell's knob turns the cell into a `summary_mismatch` stub). The runner's `run_cell` is wrapped at run time for the memory record (`mem_cells.jsonl`), so the arm's files stay unedited. `--fresh-stream-stats` removes PDDLStream's `statistics/` folder in the arm's code directory before every cell, so no cell starts from the stream times of the cells before it.
- `tools/cluster/p6_tabletop.sbatch` runs one job: two slots, both arms, one pipeline at a time. Each arm's snapshot is copied to the node's disk and its files are checked against the hashes of the read-only snapshot before the first cell and after the last (a failed check marks the job void); an I/O probe times a file open on the shared volume and a 4 kB write with fsync on it and on the local disk every 20 s (`io_probe.tsv`); the job's result is one tarball. Modes: a job number, `smoke` (three cells through B then A, then `tools/p6_smoke_check.py`), or `redo` with a list file (the final pass for cells that did not count).
- `tools/p6_smoke_check.py SMOKE_FOLDER` is the smoke's verdict. It stops (exit 3) when arm B's first-replan boxel counts of the three cells (holding 2/2/13, tray-stack 4/5/16, stack 3/3/16 as object/shadow/free-space) differ from the thesis sweep's rows, or a smoke cell produced no pipeline summary; it pauses (exit 4) when the median wall-time ratio of B's cells to the sweep's exceeds 3.0; otherwise it passes (exit 0).
- `python tools/p6_report.py --results DIR [DIR ...] --out OUT [--sweep AGG.jsonl] [--stack-identical FILE] [--cb113 AGG.jsonl] [--sacct FILE] [--cap S] [--preflight out|failure]` reads the unpacked job tarballs (standard library only) and writes `report.txt`, `redo_list.txt`, `targets_occK.json` and the aggregated sweeps `sweep_A/` and `sweep_B/` into `--out`. One result per cell: its first real attempt; a later attempt is listed as a rerun and never counts. A run that ends in success, a pipeline failure or a runner timeout at the cap counts as such; a crash, `no_summary` and `summary_mismatch` are failures of that arm, with the number of crashed runs named beside every rate. A pre-flight rejection is a scene-level event: by default (`--preflight out`) those cells leave the numerators and denominators and are named beside every rate, `failure` counts them as failures. Tests: A against B pooled over find-and-tray-stack and stack (Newcombe interval of the difference and Fisher's exact test, unpaired), exact McNemar on stack's identical-layout cells, and exact McNemar of B on the cluster against B in the thesis sweep on cells paired by seed. Holding is a descriptive line only, never pooled or tested, because B grasps by a weld and A by finger pads. A stall rule reads the I/O probe: two consecutive probe rows with the file open at 1 s or more are a stall, the cells overlapping one are listed and the pooled line is printed again without them. The report also prints the memory block (each job's `MaxRSS` against its `--mem` when `--sacct` is given) and the drops-and-collisions block (clean success beside success; an arm whose summaries carry no such field is `not measured`, never 0); neither changes a count.
- `tools/p6_merge_scenes.py GENERATED_DIR [--scenes-dir DIR] [--dry-run]` merges freshly generated `find_dice` scenes (from `p6_gen_scenes.sbatch`) into `tampura_bridge/gen_scenes/find_dice/` and its manifest, where G19 pins every scene by SHA-256. That directory holds the 240 scenes of seeds 100 to 339 (`find_dice_gen_s<seed>.json`, 42, 45, 44, 53 and 56 scenes with 1 to 5 cups) and `manifest.json`: `what`, the generator (its path in TAMPURA's tree, SHA-256 and commit), `scenes` (seed to file name), `details` (per seed the categories, cup count, generation time, file name, SHA-256 and TAMPURA's name for the scene) and `made` (when each seed range was generated). Nothing is filtered or replaced: a seed that already has a scene is never touched, and a new file for such a seed, or a name or hash that does not match the generated manifest, stops the merge.
- `tools/p6_view.py --wave 1|2 [--arm ...]` prints the commands for the visual check of a comparison evaluation. It opens no window, makes no WSL call and starts no episode: for each tabletop cell it prints the argv that the arm's own runner builds, then the same flags as a `run.ps1 boxels` line with the window on and the curated console (`--wave 1`, arms `A` and `B`); `--wave 2` prints the commands for `find_dice` scenes 113 and 102 (arms `A`, `Aprime` and `T`). `tools/p6_view.ps1` is the same with PowerShell parameters.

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
# 1. (only to rebuild the committed seed corpus; the repository already has it)
python3 evaluation/collect_eval_corpus.py --output evaluation/eval_corpus.json

# 2. run a sweep (from the repository root)
python3 evaluation/eval_runner.py --matrix scalability

# 3. render figures and tables
python3 evaluation/eval_plotter.py eval_results/sweep_<timestamp>_scalability/aggregated.csv
```

The full thesis sweep is one pass of `canonical-full` into a fresh directory:

```bash
python3 evaluation/eval_runner.py --matrix canonical-full --timeout 1800 --output eval_results/sweep_<name>
python3 evaluation/eval_plotter.py eval_results/sweep_<name>/aggregated.csv --headline-only
```

Running the TAMPURA campaign:

```bash
# the campaign: snapshot from the laptop, then on the cluster login node
# ($W is the project's work directory on the cluster)
pwsh tools/cluster/push_snapshot.ps1
# S holds the options the job scripts do not name themselves
S="--partition=<partition> --output=$W/logs/%x_%j.txt --export=ALL,P4_WORK=$W"
sbatch $S $W/sb_<sha>/tools/cluster/b8_campaign.sbatch sb_<sha> smoke 1 0,1
sbatch $S $W/sb_<sha>/tools/cluster/b8_campaign.sbatch sb_<sha> full 2 0-19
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
