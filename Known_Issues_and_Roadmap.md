[Back to Home](Home)

# Known Issues and Roadmap

## Overview

This page summarizes the **current open audit issues**, recently resolved work, deferred items, and proposal alignment status. The **canonical** record -- with line numbers, history, and policy -- is `CODEBASE_AUDIT.txt` at the repository root. Deferred and out-of-scope detail lives in `archive/CODEBASE_AUDIT_DEFERRED.txt`. This wiki page is a navigable summary; the audit file always wins on detail.

> **Issue numbering.** Audit issues are numbered by **discovery order, not priority**, and currently run up to **#86**. An earlier wiki revision pinned the open list to "#1-#13" -- that was a transient 2026-03 restructure and has been superseded. Treat issue numbers as stable identifiers for *specific* items, not as a contiguous open list.

---

## Open Issues

As of the latest audit, **only three issues are open**, and **TIER 0 (correctness / simulation integrity) is empty**.

| ID | Tier | Title | Summary |
|----|------|-------|---------|
| **#77** | TIER 1 | Anytime compactness sweep | Measure success rate vs wall-clock time budget with progressively smaller semantic free-space boxels -- the headline figure for the compactness argument. The infrastructure (pre-vetted seed corpus, `--min-boxel-size` knob, the `scalability-vs-time` matrix preset) is in place; the remaining work is the plotting helper and the eval-chapter write-up. |
| **#78** | TIER 2 | Sense should credit every shadow the ray bundle crosses | A `sense` action currently updates belief only for the queried shadow, discarding ray intersections with other shadow AABBs along the bundle's path. Crediting every crossed shadow would reduce the per-run sense-action count. |
| **#63** | TIER 3 | README + wiki final documentation sweep | A final page-by-page diff of the wiki and README against the code, gated on the remaining code issues (#77, #78). Intended as the last commit before thesis submission. |

This page and its sibling wiki pages were brought up to date as part of the ongoing #63 effort.

---

## Recently Resolved

The audit has resolved a large amount of work since the previous wiki revision. Highlights:

| Area | Resolved Work |
|------|---------------|
| **Evaluation framework** | The `eval_runner` / `eval_plotter` / `collect_eval_corpus` tooling, the uniform-voxelization baseline, the eval-chapter figures, and the pre-vetted seed corpus -- resolving proposal gap **PA-1**. See [Evaluation Framework](Evaluation_Framework). |
| **Codebase refactor** | The `Boxel` class was removed in favour of a single `BoxelData` representation (audit #35); `belief.py`, `execution.py`, and `reboxelize.py` were extracted from `test_full_pipeline.py` (audit #26). |
| **Planning / execution** | Dual PyBullet clients so the GUI stays interactive during planning (#46); grasp preserved across replans (#58); `boxel_fits` gates the `sense` action (#62); the `stack` action and `find-and-tray-stack` goal. |
| **Release robustness** | A run of fixes hardening object release and stacking: the 4-signal drop-verification gate (#80), `resetJointState`-based gripper release (#81), stuck-on-release diagnostics (#82), object-AABB refresh on state-clear (#83), stack landing diagnostics (#84), the pre-release lift (#85). **Superseded in part by #P1 (2026-08-20):** the constraint weld, the #81 teleport release, and the #85 pre-release lift are gone -- grasping is friction-based with grip verification, release is motor-driven, and the #80 gate's signal (i) is now "fingers reached max open". |
| **Geometry** | Two-slab shadow carving to remove lateral overhang (#72); OBJECT-boxel AABB refresh on every sense (#71); `rayTestBatch` thread fix (#69). |

The full resolved history is in the `CODEBASE_AUDIT.txt` changelog (there is no longer a separate resolved-audit archive file).

---

## Deferred and Out-of-Scope

These items are recorded in `archive/CODEBASE_AUDIT_DEFERRED.txt` -- acknowledged but not scheduled for the thesis:

| ID | Topic | Disposition |
|----|-------|-------------|
| #2 | Full convex-merge condition (identical visibility, observability, ordering) | Convex face-merge only is accepted. |
| #14 | Dense visibility lattice for the oracle detector | Works but roughly triples planning time; kept on a branch for analysis. |
| #42 | Logged execution collisions do not trigger a replan | **Superseded 2026-09-19 (#P2):** a world-integrity check now runs after every executed move, pick, place and stack, and what it sees drives the loop. The signal is not the collision log but one render reconciled against the belief: a goal-critical object that left the workspace ends the episode honestly, any other unexpected change with an empty hand breaks the plan for a replan, and a success that disturbed a bystander is reported as not clean. The 2026-09-20 F18 root cause closed the other half, explaining why those collisions happened at all: a long direct-path edge was certified from 8 evenly spaced samples, so the carried object could sweep a bystander between two of them. |
| #47 | Re-grounding planner view-blocker atoms after repeated blocked sensing | **Fixed 2026-08-20 (#P1 F2):** `blocks_view_at` is now keyed to the occluder's current boxel, so `blocks_view` re-derives after relocations; the 3-strike giveup remains only as a bound for physically unclearable shadows. |
| #50 | Planner performance investigation | Read-only profiling deliverable (`AUDIT_50_SWEEP.md`); deferred. |
| #51 | Stale shadow blocker from the parent-relationship fallback | Largely superseded 2026-08-20: the load-bearing staleness was the self-keyed `blocks_view_at` binding, fixed by #P1 F2; the parent-relationship fallback itself remains. |
| #56 | Dead computation (point cloud, depth buffer, neighbor computation) | Preserved per codebase policy. |
| #57 | Registry as the single owner of cube geometry | Architectural cleanup; no correctness bug. |
| #59 | Scaled-up find-and-stack with a size-compatibility predicate | Very low priority. |
| #61 | Smart console filter UX polish | Cosmetic. |
| #65 | Rename "boxel" terminology | Cosmetic; revisit post-thesis. |

---

## Proposal Alignment

The proposal's requirements map onto the implementation as follows. **PA-\*** labels are stable references.

| ID | Gap | Proposal | Status |
|----|-----|----------|--------|
| **PA-1** | Evaluation framework: metrics, baselines, batch runner | §5 | **Resolved** -- see [Evaluation Framework](Evaluation_Framework). |
| **PA-2** | Recursive object discovery in free space | §4.2 | **Deferred** as future work; for the fixed-overhead-camera tabletop scenario all objects are visible upfront (`THESIS_NOTES.md` §20). |
| **PA-3** | Single `obj_at_boxel_KIF` predicate vs `K(p)` / `K(¬p)` | §4.4.1 | **Accepted deviation** -- see [Design Decisions](Design_Decisions). |
| **PA-4** | Fixed camera vs robot-mounted sensing | §4.4.2 | **Accepted simplification** -- see [Design Decisions](Design_Decisions). |
| **PA-5** | Conditional sensing branches in PDDL | §4.4.2 | **Accepted deviation** (optimistic sensing + reactive replan). |
| **PA-6** | Only top-down grasps | -- | **Accepted limitation** for the thesis scope. |

The PDDL/Python action mismatches (**PF-1 ... PF-6**) are catalogued in [PDDL Domain Reference](PDDL_Domain_Reference).

---

## Roadmap to Submission

The remaining path, per the audit:

1. **#77** -- complete the anytime-compactness sweep: the plotting helper and the eval-chapter write-up.
2. **#78** -- (TIER 2) extend `sense` to credit every shadow its ray bundle crosses.
3. **#63** -- the final README + wiki documentation sweep, the last commit before submission.

The **TAMPURA** empirical comparison is not scheduled -- it remains a literature comparison (see [Design Decisions](Design_Decisions) and [Evaluation Framework](Evaluation_Framework)) unless time permits after writing.

---

**See Also:**
- [Design Decisions](Design_Decisions) -- Deviations PA-3..PA-6, grasping, KIF, action costs.
- [Evaluation Framework](Evaluation_Framework) -- The PA-1 resolution and the #77 anytime sweep.
- [Planning System](Planning_System) -- Replanning, `_build_init`, streams.
- [PDDL Domain Reference](PDDL_Domain_Reference) -- The formal domain and the PF-\* alignment notes.
- [Architecture Overview](Architecture_Overview) -- Module map and the `archive/` directory.

---

[Back to Home](Home)
