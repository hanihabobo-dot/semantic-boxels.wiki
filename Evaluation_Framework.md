[Back to Home](Home)

# Evaluation Framework

## Overview

The evaluation framework is the offline tooling used to produce the quantitative results for the thesis. It runs the [pipeline](Execution_Pipeline) across a matrix of scene configurations, aggregates the per-run metrics, and renders figures and summary tables. It addresses proposal alignment gap **PA-1** (the evaluation framework that the proposal's Section 5 requires), tracked in the audit as resolved issues #9 and #10.

The framework has three tools, all standalone (none is imported by the pipeline):

| Tool | Role |
|------|------|
| `eval_runner.py` | Runs a **matrix sweep**: spawns the pipeline once per cell and aggregates the metrics. |
| `eval_plotter.py` | Reads the aggregated CSV and writes figures and summary tables. |
| `collect_eval_corpus.py` | Builds `eval_corpus.json`, a pre-vetted set of random seeds for fair cross-baseline comparison. |

---

## The Metrics Artefact

Every pipeline run writes a `timing_summary.json` into its `logs/run_<timestamp>/` directory (produced by `report_run_outcome()` -- see [Execution Pipeline](Execution_Pipeline)). It is the single source of evaluation data. Its fields include:

- `run_config` -- the full CLI configuration of the run.
- `success`, `exit_reason`, `plan_count`, `n_sense_actions`.
- `total_planning_time_s`, `per_call_planning_time_s` (one entry per `plan()` call).
- `physical_failures_per_action`, `physical_failures_at_goal`.
- `n_object_boxels`, `n_shadow_boxels`, `n_free_space_boxels`, and `boxel_counts_per_replan`.
- `boxel_volumes_object` / `_shadow` / `_free_space`.
- `n_init_state_facts`, `n_facts_by_predicate`.

`eval_runner.py` collects these artefacts; `eval_plotter.py` consumes their aggregation.

---

## Matrix Sweeps (`eval_runner.py`)

A **matrix** defines a set of evaluation **cells**. Each cell is a single pipeline configuration -- a combination of scene, goal, scene size, seed, baseline, and (optionally) boxel-size axes. `eval_runner.py` iterates the cells, runs each one, and aggregates the results.

### Matrix Presets

Selected with `--matrix`:

| Matrix | Cells | Shape |
|--------|-------|-------|
| `smoke` | 1 | 1 occluder, 1 target, 1 seed, semantic, holding -- a runner sanity check. |
| `scalability` | 180 | `n_occluders` 1-6 x `n_targets` 1-3 x 5 seeds x {semantic, uniform}, scalability scene, holding goal. |
| `default` | 60 | 3 (scene, goal) pairs -- (default, holding), (stack, stack), (default, find-and-tray-stack) -- x 10 seeds x {semantic, uniform}. |
| `random-pairs` | 70 | A random-pairs sub-tier (60 cells: `n_occluders` 2-4 x 5 seeds x {holding, find-and-tray-stack} x 2 baselines) plus a stack sub-tier (10 cells). |
| `scalability-vs-time` | 2700 | The audit #77 anytime sweep: 100 pre-vetted corpus seeds x goals x `n_occluders` 2-4 x baselines, with the semantic baseline run at two `min_boxel_size` resolutions. |

### Running a Sweep

For each cell, `eval_runner.py`:

1. Builds an argv via `cell_to_argv()` -- always `--no-gui` and `--log-level quiet`, plus scene-specific flags.
2. Runs `python test_full_pipeline.py <argv>` as a **subprocess** (`subprocess.run` with a timeout). A subprocess is used, not an import, so each cell gets a clean PyBullet state.
3. Copies the run's `timing_summary.json` into the cell directory (or writes a `success=False` stub on timeout/crash).

`--skip-existing` reuses a cell's existing `timing_summary.json` (crash-resume). **Seed retry was removed 2026-08-23 (user directive)**: there is no re-roll layer any more -- a cell whose seed draws an unbuildable or structurally unwinnable scene (F5 sensable-guarantee pre-flight) fails outright with a loud `[pre-flight] seed N rejected` line. Sweep seed corpora must therefore be **pre-vetted** (run the pre-flight over the candidate list and keep N passing seeds) or such cells counted explicitly as scene failures; anything else silently shrinks the arm's effective N.

### Output Layout

A sweep writes to `eval_results/sweep_<timestamp>_<matrix>/`:

```
sweep_<timestamp>_<matrix>/
├── matrix.json              # the preset name and full cell list
├── cells/
│   └── <cell_tag>/
│       ├── timing_summary.json   # per-cell metrics
│       ├── stdout.log            # subprocess stdout+stderr
│       └── run_dir.txt           # path to the logs/run_<ts>/ directory
├── aggregated.csv           # flattened metrics, one row per cell
└── aggregated.jsonl         # same, including list-valued fields
```

### Aggregated Output Schema

`aggregated.csv` has a stable set of primary columns:

`scene`, `n_occluders`, `n_targets`, `n_hidden`, `seed`, `goal`, `unit_costs`, `baseline`, `uniform_cell_size`, `success`, `exit_reason`, `plan_count`, `total_planning_time_s`, `wall_clock_s`

followed by any additional scalar columns found in the cell summaries (e.g. boxel counts, init-fact counts). List-valued fields (`per_call_planning_time_s`, `boxel_counts_per_replan`, `boxel_volumes_*`, `n_facts_by_predicate`, ...) are dropped from the CSV but kept in `aggregated.jsonl`, where each line is a full per-cell record.

### CLI Flags

| Flag | Default | Description |
|------|---------|-------------|
| `--matrix` | `scalability` | Matrix preset (see table above). |
| `--output` | `eval_results/sweep_<ts>_<matrix>` | Sweep output directory. |
| `--seeds` | preset | Override the seed list (e.g. `0:5`, `0,2,4`, `7`). |
| `--timeout` | `300.0` | Per-cell wall-clock timeout in seconds. |
| `--skip-existing` | off | Reuse existing cell results (crash-resume). |
| `--max-failures` | `-1` | Abort after N crash/timeout cells (`-1` = never). |
| `--dry-run` | off | Print the cell list and exit. |
| `--extra-arg` | `[]` | Repeatable pass-through argv for the pipeline. |

---

## Figures (`eval_plotter.py`)

`eval_plotter.py` reads a sweep's `aggregated.csv` and produces PNG figures plus summary tables in the same directory. It detects the matrix shape and takes one of two paths.

### Default-Matrix Path (grouped bars)

For the `default` preset (one `n_occluders` value, several `(scene, goal)` pairs), it emits grouped-bar figures: success rate, mean planning time, and mean plan count per `(scene, goal)`.

### Line-Plot Path (scalability / random-pairs)

For sweeps that vary `n_occluders`, it emits line plots versus scene size -- one set per goal for random-pairs. When the CSV contains both `semantic` and `uniform` rows, the plotter auto-splits them into two series. Representative figures:

| Figure | Shows |
|--------|-------|
| `planning_time_vs_n_occluders` | Mean total planning time vs scene size. |
| `success_rate_vs_n_occluders` | Success rate vs scene size. |
| `plan_count_vs_n_occluders` | Mean replan count vs scene size. |
| `boxel_count_breakdown` | Object / shadow / free-space boxel counts, semantic vs uniform. |
| `init_state_facts_vs_n_occluders` | Mean PDDL init-state fact count vs scene size. |
| `boxel_volume_histogram` | Distribution of boxel volumes by type. |
| `sense_action_count_vs_n_occluders` | Mean number of sense actions per run. |
| `per_call_planning_time` | Per-call planning time vs replan index. |
| `wallclock_vs_planning` | Wall-clock vs planning time scatter. |
| `boxel_evolution_per_replan` | Boxel count evolution across replans. |

Three sweep-level figures are always produced: a replan-count distribution, a failure-mode breakdown by `exit_reason`, and a TAMPURA wall-clock comparison (see Baselines).

### Summary Tables

`write_summary_table()` writes `summary_table.md` plus `summary_table_aggregate.csv` and `summary_table_per_occluders.csv` -- success rate, mean planning time, mean plan count, mean init facts, and mean total boxels, grouped by `(goal, baseline)` and by occluder count.

### Statistics and Fallbacks

- **Error bars** use the sample standard deviation (`statistics.stdev`, N-1 denominator; audit #86). Line plots render them as ±1 std shaded bands; bar plots use error caps.
- If **matplotlib is not installed**, every plot function falls back to printing a text table -- the runner still produces useful output on a bare checkout.

### CLI Flags

| Flag | Description |
|------|-------------|
| `csv_path` | Positional: the `aggregated.csv` to plot. |
| `--baseline-csv` | Optional: overlay a second CSV as the baseline series (otherwise auto-split by the `baseline` column). |

---

## The Pre-Vetted Seed Corpus (`collect_eval_corpus.py`)

The `scalability-vs-time` sweep needs every cell to be a *constructable* scene, and the semantic and uniform baselines must run on **identical** problem distributions for the comparison to be valid. `collect_eval_corpus.py` produces `eval_corpus.json` -- a pre-vetted list of seeds satisfying both requirements.

For each candidate seed it probes **9 scene configurations** (random-pairs and stack scenes across the `n_occluders` / goal combinations the sweep will use). A seed is **accepted** only if all 9 probes successfully construct their scene; any failure rejects the seed. Probes run in parallel via a `ProcessPoolExecutor`.

The committed `eval_corpus.json` has `schema_version: 1`, `audit_issue: 77`, and 202 accepted seeds (from 600 candidates probed). The `scalability-vs-time` matrix uses the first 100.

| Flag | Default | Description |
|------|---------|-------------|
| `--n-corpus` | `100` | Soft progress target (all passing seeds are kept). |
| `--start-seed` | `0` | First candidate seed. |
| `--max-candidates` | `500` | Maximum candidates to probe. |
| `--workers` | `min(4, cpus-1)` | Parallel probe workers. |
| `--output` | `eval_corpus.json` | Output file. |

---

## Baselines

The evaluation compares the **semantic** discretization against two reference points.

### Uniform-Voxelization Baseline

Selected with `--baseline uniform`, this replaces the adaptive octree with a static uniform grid (`uniform_grid.py`) and skips cell merging. It is the direct, like-for-like comparison: same pipeline, same planner, only the free-space representation differs. The runner sweeps both baselines side by side so every figure can show the semantic-vs-uniform contrast. See [Spatial Reasoning](Spatial_Reasoning).

### TAMPURA (Literature Comparison)

**TAMPURA** (Curtis et al., 2024, *arXiv:2403.10454*) is a state-of-the-art TAMP-under-uncertainty system. There is **no live TAMPURA baseline** wired into the runner -- `--baseline` has only `semantic` and `uniform` options. Instead, the TAMPURA comparison figure uses **hardcoded constants** from the paper's Table II (Partial Observability condition: mean 57.0 s, std 38.0 s, N = 20 trials), contrasted against the semantic pipeline's wall-clock times on the `find-and-tray-stack` goal.

The architectural distinction is *when geometry sampling is paid*: TAMPURA front-loads it in an offline Learn-Model phase, while this system samples geometry online during every PDDLStream call. Both use FastDownward internally and both plan single-threaded. See `TAMPURA_PLAN.md` and `THESIS_NOTES.md` §21 for the full comparison context, and [Design Decisions](Design_Decisions).

---

## Typical Workflow

```bash
# 1. (once) build the pre-vetted seed corpus
python3 collect_eval_corpus.py

# 2. run a sweep
python3 eval_runner.py --matrix scalability

# 3. render figures and tables
python3 eval_plotter.py eval_results/sweep_<timestamp>_scalability/aggregated.csv
```

---

**See Also:**
- [Execution Pipeline](Execution_Pipeline) -- The pipeline run that each evaluation cell invokes, and the `timing_summary.json` artefact.
- [Spatial Reasoning](Spatial_Reasoning) -- The semantic and uniform free-space representations under comparison.
- [Known Issues and Roadmap](Known_Issues_and_Roadmap) -- Audit #77 (the anytime-compactness sweep) and the PA-1 resolution.
- [Design Decisions](Design_Decisions) -- The TAMPURA comparison and baseline rationale.

---

[Back to Home](Home)
