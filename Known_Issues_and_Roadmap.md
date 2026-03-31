[Back to Home](Home)

# Known Issues and Roadmap

## Overview

This page tracks the **current open audit issues (#1–#13)**, proposal alignment gaps (PA-*), and future work. The **canonical** detail, line numbers, and history are in **`CODEBASE_AUDIT.txt`** at the repository root (main code repo). This wiki is a navigable summary with links; it was last aligned with the audit numbering **2026-03-24** and policy updates through **2026-03-31** (e.g. static `boxel_fits`).

**Resolved / deferred detail:** see `archive/CODEBASE_AUDIT_RESOLVED.txt` and `archive/CODEBASE_AUDIT_DEFERRED.txt` in the main repository.

---

## Recently addressed (not open)

| Topic | Notes |
|-------|--------|
| **Place fitness (old #102)** | **`(boxel_fits ?o ?b)`** is a **place** precondition. True pairs are **precomputed in `PDDLStreamPlanner._build_init()`** via `BoxelStreams.test_boxel_fits()` (AABB extent comparison). **Not** a PDDLStream test stream — adaptive search had re-invoked a stream combinatorially and dominated runtime. See audit **CODEBASE POLICY — BOXEL_FITS**. |
| **Shadow blockers (old #78)** | `compute_shadow_blockers()` + `shadow_occluder_map`; **old #73** (*refresh map after place / symbolic alignment*) is **DONE** in the audit — do not treat #73 as an open deferrable item. |
| **Scene variation (old #55)** | `SceneConfig`, presets, CLI (`--scene`, `--n-occluders`, `--n-targets`, `--seed`); see [Scene Environment](Scene_Environment). Wired for manual runs; **systematic evaluation** is **#9–#12**. |

---

## Issue number mapping (2026-03-24 restructure)

Open issues are **#1–#13**. Legacy mapping from the audit:

| New | Old source |
|-----|------------|
| #1 | old #106 |
| #2 | old #103 |
| #3 | old #93a (sense) |
| #4 | old #104 |
| #5 | old #107 |
| #6 | old #105 |
| #7 | old #93b (pick) |
| #8 | old #93c (place) |
| #9 | old #76a (metrics runner) |
| #10 | old #76b (uniform baseline) |
| #11 | old #76c (fixed regions baseline) |
| #12 | old #76d (scalability) |
| #13 | old #81 (recursive discovery) |

**Meta:** Old **#95** (systemic PDDL / physics drift) was **dissolved**; its channels are covered by **#3, #4, #7, #8** plus resolved items in the archive.

---

## Open issues by priority (canonical #1–#13)

Each item is summarized as **one commit** in the audit; efforts and dependencies match `CODEBASE_AUDIT.txt` **SUMMARY**.

### TIER 0 — Actionable now (no dependencies)

| ID | Title | Effort | Notes |
|----|--------|--------|--------|
| **#1** | Execution sub-moves collision-blind | ~1–2 days | `execute_pick` / `execute_place` use `move_robot_smooth` without collision checks; **#1** is the pragmatic fix before full **#7/#8** decomposition. |
| **#2** | Boxel merge condition incomplete | ~2–3 days | `cell_merger.py` — convex + identical blocking + observability; blocks **#4**, **#6**. |
| **#3** | Sense: hidden move, no `at_config` in PDDL | ~1–2 days | Arm moves home before raycast; symbolic drift vs **#7** chaining. |

### TIER 1 — Depends on tier 0 / design

| ID | Title | Effort | Depends |
|----|--------|--------|---------|
| **#4** | Post-action re-boxelization (stale partition) | ~3–5 days | **#2** |
| **#5** | Placement may re-block cleared view corridor | ~2–3 days (after design) | — (benefits from **#2**, **#4**) |
| **#6** | Multi-boxel free-space placement | ~1 week | **#2** |

### TIER 2 — PDDL redesign (optional for thesis)

| ID | Title | Effort |
|----|--------|--------|
| **#7** | Pick: PDDL vs Python scope mismatch | ~1 week |
| **#8** | Place: PDDL vs Python scope mismatch | ~1 week |

**#3 / #7 / #8** replace the old umbrella **#93** (“hidden sub-actions”). **#1** mitigates collisions without full **#7/#8**.

### TIER 3 — Thesis evaluation (parallel to code fixes)

| ID | Title | Effort | Depends |
|----|--------|--------|---------|
| **#9** | Metric collection + experiment runner | ~3–5 days | — |
| **#10** | Baseline: uniform voxelization | ~3–5 days | **#9** |
| **#11** | Baseline: fixed semantic regions | ~3–5 days | **#9** |
| **#12** | Scalability analysis | ~2–3 days | **#9** |
| **#13** | Recursive object discovery in free space | ~2–3 days | — |

**Total:** 13 open issues; audit estimates **~7–10 weeks** sequential, less with parallelism.

---

## Resolved issues (historical snapshot)

Tier-1 / tier-2 fixes completed **2026-03-14** and earlier are listed in the audit archive (e.g. **#60** RenderingLock, **#78** full shadow blockers, **#79** arm home before sense, **#82** IK failure → replan, **#86** joint state sync, **#80** removal of fake IK). **Earlier** resolved items (#1 oracle, #2 raycasting, RRT motion, stream wiring, etc.) are also **archived** — see **`archive/CODEBASE_AUDIT_RESOLVED.txt`**.

---

## Accepted / background (not the #1–#13 open list)

| Topic | Status |
|-------|--------|
| Old **#44** | Stale shadow AABBs after move — accepted; raycasting by body ID mitigates until **#4**. |
| Dead code **#87–#94** | Preserved per policy; not scheduled for deletion. |

Deferrable narrative and meeting notes live in **`archive/CODEBASE_AUDIT_DEFERRED.txt`**.

---

## Proposal alignment gaps (PA-*)

| ID | Gap | Proposal | Status | Open / wiki |
|----|-----|-----------|--------|----------------|
| **PA-1** | Evaluation framework: metrics, baselines, batch runner | §5 | **MISSING — critical** | **#9–#12** |
| **PA-2** | Recursive object discovery | §4.2 | Missing / optional | **#13** |
| **PA-3** | KIF: single predicate vs K(p) / K(¬p) | §4.4.1 | Documented deviation | [Design Decisions](Design_Decisions) |
| **PA-4** | Fixed camera vs robot-mounted sensing | §4.4.2 | Accepted simplification | [Design Decisions](Design_Decisions) |
| **PA-5** | Conditional sensing branches in PDDL | §4.4.2 | Accepted (reactive replan) | [Design Decisions](Design_Decisions) |
| **PA-6** | Only top-down grasps | — | Known limitation | [Robot Control and Streams](Robot_Control_and_Streams) |

---

## Future work (from audit)

### Evaluation (**#9–#12**, PA-1)

- Batch runner over seeds and `scalability_scene()` / other presets.
- Success rate, planning time, action counts, replans → CSV/JSON.
- Baselines: uniform voxels (**#10**), fixed regions (**#11**), scalability matrix (**#12**).

### Re-boxelization and geometry (**#2, #4**)

- Correct merge (**#2**), then full re-partition after place (**#4**); observation history must survive.
- **Static init** (`boxel_fits`, `is_free_space`, …) is valid only for one **`plan()`** snapshot; if merge/split ever updates the registry between replans, **rebuild `_build_init()`** (see audit **STATIC GEOMETRY IN INIT**).

### Placement quality (**#5**, **#6**)

- **#5:** destination must not re-block the view corridor (design: stream vs init facts).
- **#6:** place across multiple adjacent free cells when one cell is too small.

### Execution fidelity (**#1**, **#3**, **#7**, **#8**)

- **#1:** collision-aware approach/lift/retreat.
- **#3:** explicit `at_config` / move-before-sense in PDDL or dedicated action.
- **#7 / #8:** decompose pick/place in PDDL (optional).

### Recursive discovery (**#13**, PA-2)

- Octree re-pass when new objects appear in cells; or thesis “future work” for fixed-camera tabletop.

### FOR LATER (audit list)

- Incremental boxel update after place (optimization beyond naive **#4**).
- Friction grasping / object scale (**#59**, **#77** class — see deferred archive).
- Push-as-alternative; pick-observe-replace; POMDP baseline after **#9–#12**.

---

## Action decomposition vs collision-aware sub-moves

- **Legacy #93** maps to **#3** (sense), **#7** (pick), **#8** (place).
- **#1** addresses collision blind spots **without** expanding the PDDL domain.
- Full **#7/#8** decomposition increases stream load and domain complexity.

---

**See also**

- [Design Decisions](Design_Decisions) — deviations PA-3–PA-6, grasping, KIF.
- [Planning System](Planning_System) — replanning, `_build_init`, streams.
- [PDDL Domain Reference](PDDL_Domain_Reference) — predicates including **`boxel_fits`**.
- [Scene Environment](Scene_Environment) — scene presets and CLI.
- [Spatial Reasoning](Spatial_Reasoning) — shadows, merge, **#13**.

---

[Back to Home](Home)
