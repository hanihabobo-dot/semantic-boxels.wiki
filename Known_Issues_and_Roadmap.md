[Back to Home](Home)

# Known Issues and Roadmap

## Overview

This page summarizes the **open work**, resolved work, deferred items, and proposal alignment status as of 2026-10-30. The **canonical** record, with line numbers, history, and policy, is `PAPER_AUDIT.txt` at the repository root: the live audit of the ICAPS 2027 paper campaign. Created on 2026-08-15, it succeeds the code audit and the thesis audit, and it holds the project primer, the binding policy, the workstreams, the field findings, the TAMPURA bridge plan, and one dated record for every decision, fix, and measurement. The file is large, so search it instead of reading it whole: `[OPEN` finds open entries (a workstream header reads `[OPEN T0]`), `#P4` the bridge plan, `BF#` the records.

The archived audits live in `archive/`: `CODEBASE_AUDIT_FINAL.txt` (the code audit, cited as CB#N), `CODEBASE_AUDIT_DEFERRED.txt` (deferred and out-of-scope items, and the full bodies of several resolved ones), `THESIS_AUDIT_FINAL.md` and `THESIS_AUDIT_ARCHIVE.md` (the thesis audit, cited as TH#N). The evidence behind the TAMPURA comparison (plan versions, review reports, probe outputs, run records) is under `archive/tampura_bridge_plan_2026-10-25/`. This wiki page is a navigable summary; the audit file always wins on detail.

> **Issue numbering.** Workstreams are `#P1` to `#P10`. Inside them, field findings are `F1` to `F32`, bridge work packages `B0` to `B9`, review-gate fixes `GF1` to `GF10`, and every bridge decision, fix, and measurement is a numbered record `BF#1` to `BF#55`. Issues of the archived code audit keep their number as `CB#N` (up to `CB#125`), those of the thesis audit as `TH#N`. Numbers follow **discovery order, not priority**: read the tier instead (`T0` is the most urgent). A header line without a marker is open; `[DONE]`, `[REJECTED]`, and `[ABORTED]` close it, and `[REMARK]` records a decision that is not a task. Header markers can lag the dated notes in an entry's body: #P1 to #P3 read open although their deliverables landed, B2 reads open after its nine review-gate fixes landed, and the SUMMARY block near the end of the file was last updated on 2026-09-18. The dated notes and the `BF#` records are the current state.

---

## Open Issues

The open work is the bridge campaign, the acceptance of the model changes on the thesis scenes, the canonical re-run that follows them, and the findings listed below. The paper's numbers depend on #P4 and on that re-run (CB#113).

### Workstreams

| ID | Tier | Title | Status |
|----|------|-------|--------|
| **#P4** | T0 | Run our pipeline inside TAMPURA's environment | In progress; see [The bridge](#the-bridge-p4) below. |
| **CB#113** | gate | Canonical full-sweep re-run | `--matrix canonical-full` (2160 cells), launched 2026-09-20 on commit `430a214`. It is re-run once the model changes listed under the bridge are accepted on the thesis scenes; every number measured before them, including the 810-cell thesis sweep `sweep_full_2026-05-28`, is labelled as produced without them. The audit marks it as gating all paper numbers. |
| **#P1** | T0 | Weld-free grasp, render-based perception, real pose sampler | Landed in four steps between 2026-08-20 and 2026-09-19. The header stays open in the audit for the last step, the canonical re-baseline. |
| **#P2** | T0 | Stacking-accuracy drop and honest failure | The world-integrity monitor, the honest endings, and the persisted failure classification landed on 2026-09-19. The root cause of the collapse with stack height is answered (2026-09-20): the carried object, not an arm link, strikes the tower at the placement descent, which runs at transit speed. Height 4 fails in at least three ways. The remedy, a slow contact-terminated descent, is open. |
| **#P3** | T1 | Objects spawn and are placed within reach | Landed on 2026-09-19: every evaluation scene spawns in reach, and a measured height-aware reach envelope gates grasps, stacks, and placements. The re-measurement is part of the canonical re-run. |
| **#P5** | T2 | TAMPURA's controllers | The audit proposes to adopt their grasp library as the pose sampler while keeping our physical execution, our contact verification, and one motion planner. For the comparison, B9 (our perception and planner on their execution layer) is the arm O route chosen on 2026-10-29; it is parked (2026-10-30) behind the physical die carry and one success test shared by both arms. |
| **#P7** | T1 | Related work, 2024 to 2026 | Open: a systematic sweep with an annotated list of what each approach does and how it differs. |
| **#P8** | T1 | Comparable results from other approaches | Open: other recent approaches on the same environment, reusing published encodings and harnesses where they cover the task; a comparison their encodings do not cover is dropped. |
| **#P9** | stretch | Full POD planning with LW1 and PDDLStream | Post-deadline research; for the paper at most a positioning paragraph. |

#P6 (a real-robot experiment, not needed for ICAPS) and #P10 (division of labour and framing) are recorded decisions, not tasks.

### The bridge (#P4)

The comparison runs TAMPURA's own `find_dice` task seed for seed over its seeds 0-19 and three scene layouts. **Arm T** is TAMPURA as shipped (their code pinned to two commits, with one declared import fix). **Arm O** is our pipeline inside their world: `tampura_bridge/policy.py` returns one action per episode, `boxel_episode`, whose execute function runs the main pipeline against their executing PyBullet client while their rollout, belief, and reward run untouched. Arm T scored 11 of 20 on the laptop (2026-05-26), 13 of 20 on the cluster (2026-10-27), and 14 of 20 in each repetition of the first campaign (2026-10-30).

Six honesty rules (no welds, teleports, or ground-truth reads; the same planner with no plan editing; small declared model tweaks only; their seeds, scenes, and tree untouched; anything that breaks a rule is aborted, not worked around; adaptations get neutral names) are enforced by 21 gates: static checks and a ledger reader (`tools/bridge_gates.py`, which reads each episode's `ledger.jsonl`) and runtime hooks (`tampura_bridge/gate_hooks.py`, `tampura_bridge/g13_runtime.py`). The first bridge, kept in `archive/tampura_bridge_v1/`, is the reason for the contract: it scored 20 of 20 because bridge code, not the planner, made the decisions. The protocol is pre-registered: headless runs, a 900 s wall cap per episode, two repetitions, serial episodes on one exclusive node of the chair's cluster, McNemar's exact test on the discordant seeds, Fisher's test, Wilson intervals.

| Package | Status |
|---------|--------|
| **B0** gates and run ledger | Done 2026-10-26. |
| **B1** reconnaissance | Done 2026-10-27: their robot, meshes, physics, eye, and reach; TAMPURA as shipped on the cluster; the arm O environment. |
| **B3** main-pipeline parameterisation | Done 2026-10-27, accepted on the diagnostic evidence. The acceptances of M7 to M10 and B5 use a pre-registered distributional plan-count test. |
| **B2** harness | Done 2026-10-28, after the review-gate fixes GF1 to GF9. G2's leak test ran its pre-planning half on seed 0; seed 1 awaits a cluster run, and the planning half is part of B7's go criterion. |
| **B4** sense configurations | Implemented as M8 on 2026-10-29; acceptance on the thesis scenes is open. |
| **B5** interior regions of hollow classes (M2), and keeping unobserved fragments on rediscovery (M7) | Open. |
| **B6** task-spec constants (pick floor, workspace window, home hold) | Open; the pick floor and the window are provisional. |
| **B7** watched full episodes under the process-only go criterion | Open. |
| **B8** the campaign | The harness is done (`tools/_bridge_campaign.py`, `tools/_bridge_report.py`, `tools/cluster/b8_campaign.sbatch`). Two full campaigns ran on 2026-10-30, one on a snapshot without the contact-IK and pinch-span rules and one on a snapshot with them. Arm O crashed in every episode of both on a harness bug (the debug problem file was written into the read-only snapshot; fixed), so no arm O result exists; both campaigns are to be re-run. |
| **B9** our planner on their execution layer | Parked. |

The declared model tweaks of the bridge work are **M3** (the goal gains an at-home conjunct, as in TAMPURA's reward; `main()` takes it as a parameter and only the bridge sets it), **M7** (a sense that rediscovers a registered body keeps every superseded fragment that does not render empty), **M8** (a pick needs a believed pose within the grasp's tolerance; a sense takes an arm configuration that keeps out of the camera's view of the region; a wrist-camera `observe` action refines a pose), **M9** (grasps fitted to the object's yaw and top-face rectangle), and **M10** (a failed pick that touched the target makes its pose unknown, with no in-action retry); **M2** (interior regions of hollow classes) belongs to B5. M3 is implemented and off by default; M8 to M10 are implemented and on by default; M7 and M2 are not implemented.

Open decisions and parked requests:

- **Shared success test.** The finger-rule scope of one success test applied to both arms (Q18) is open. The campaign scores arm T by its reward on its belief and arm O by its outcome field (their reward, crashes, and the ledger gates).
- **Acceptance on the thesis scenes.** M8 to M10, the pick-aperture rule, the 0.5 mm squeeze, the contact-IK certification (the kin stream certifies an approach only when the executor's contact pose below it has IK), the pinch-span rule, and the sense over the region (`--sense-over-region`) are pipeline-wide and on by default. No A/B on the thesis scenes is recorded for any of them. The audit pre-registers the plan-count test as the acceptance for M8 to M10, the aperture rule, and the squeeze.
- **Time cuts.** The sense over the region removes the four returns home before a sense on seed 10 and enlarges the optimistic planning problem (headless wall time on the laptop 57.0 s off, 73.8 s on; planning 34.4 s against 52.8 s). Each further cut is evaluated fix by fix on TAMPURA's `find_dice` on the cluster (`tools/time_cut_eval.py`, `tools/cluster/time_cut_eval.sbatch`); that evaluation has no result yet.
- **Scene map.** TAMPURA picks a scene with a random choice over the listing of its problems directory, so the order of that listing decides which scene a seed loads, and the laptop and the cluster list it differently. The campaign pins the cluster's map. A GUI run goes on past a mismatch and is flagged; a headless run stops (`--allow-g19-mismatch 1` for diagnostic runs).
- **Parked requests.** Our debug camera panes in their GUI (display only), and an attempt to delete the `sense` action and keep only `observe`.

### Open findings

| ID | Area | Summary |
|----|------|---------|
| **F8** | Execution | Post-lift grip slip: a pick verifies, the object lifts, then pad force drops to 0 N in transit, and the one in-pick regrasp slips again. A candidate mechanism is the cargo sweeping a bystander on an edge the motion check could not certify (see the first limitation below); what remains is the genuine pick-reliability data point. |
| **F12** | Planning | `view_clear` is derived by stratified negation over `blocks_view`, so any census-listed blocker (more than 5 % of some slice) makes a shadow unsensable in planning, while an executed sense makes progress on a partly blocked fragment. The domain has no soft form: a trial of one (sense on marginally blocked fragments at a higher cost) produced twelve plans on seed 13 that each sensed without progress. A usable form needs a progress criterion only the census can compute. |
| **F13** | Init facts | Duplicate `obj_at_boxel` atoms for a visible target that also has its own object boxel. Harmless (PDDLStream dedupes them); the diagnostic counts are inflated. |
| **F25** | Shadows | Phantom lateral spread: a back-corner ray that misses the table hits the ground plane, and the far slab inherits x extents the true frustum never reaches. Extra fragments and sense work, no correctness loss. Fix: intersect the ray with the table plane analytically. |
| **F27** | Shadows | The side lobes of off-axis occluders are never claimed (a 5 cm cube at (0.50, 0.00) occludes 253 cm³ and its fragment claims 224); a target there is found only by re-detection after the occluder moves. In the other direction, 54 to 69 % of every fragment's volume is camera-visible, a cost to state whenever a shadow boxel is called "the occluded space". |
| **F30** | Planning quality | Plans can carry redundant relocations (put an object down, pick it up again, put it down elsewhere). Cause: PDDLStream's default `ff-astar2` is weighted A* (f = g + 2h). `--planner ff-astar1` gives the shorter plan, but seed 13 then plans in 103 s instead of 12 s and seed 999 hits the 900 s cap. Plans execute exactly as the planner returns them; the open directions sit inside the planner (an anytime improvement window, a search portfolio). |
| **F31** | Planning | The `placement_hides` facts (a placement that would hide a known body from the camera costs 2 instead of 1) are marked done in the audit and have no isolating A/B. The only pair on disk differs in the binding-death fix as well (15 and 16 of 20 without both changes, 15 and 17 of 20 with them, on seeds 0-19 and 100-119): no measurable success loss, benefit unmeasured. |
| **F32** | Planning | Crowded-table dead end: on seeds 13 and 119 every on-surface cell lies inside a protected corridor, so the planner reports an honest no-plan. `--corridor-test object` solves both, at a higher mean planning time (19.0 and 15.6 s against 4.0 and 6.8 s over seeds 0-19 and 100-119); a cached per-cell virtual box would give the same plans at the default's speed. |
| **BF#47** | Bridge | In one headless seed-10 run a released cup shifted 12.7 mm between the pre-release and post-release renders (drop verification failed), and after the move home the integrity check found it disturbed by 32.3 mm and the die out of the hand. Two causes are not separated: the swing home brushed the cup (the plan twin's motion check reads the believed pose and ignores the body's pose radius) and jolted the die out, or the 0.5 mm squeeze let the die slip. Fix candidates: inflate twin bodies by their pose radius; re-observe after a failed drop verification before moving past the body. |
| **BF#38** | Tests | `test_adopted_goal_at_home_episode` and `test_gated_goal_at_home_episode` fail intermittently on a thesis scene (a block pick misses with no pad contact three times, then no plan), in 1 of 4 full-suite runs on 2026-10-30. The failure also occurs with the 3 mm squeeze, so the squeeze flag is not the cause. Not analysed. |

### Standing limitations

Gaps the audit tracks and discloses, with no fix scheduled:

- **Motion-check resolution.** `is_path_collision_free` samples a fixed 8 configurations per edge by default (`BoxelStreams.path_check_step = 0`). That cannot certify a long edge: a 63 cm end-effector sweep puts consecutive samples 9 cm apart against a 3.3 cm cargo, so a bystander between two samples goes untested. `--path-check-step 0.0286` raises the resolution to what an RRT edge gets. It is sounder on paper, but over 43 runs per arm on two goal types it produced 12 bystander events (five shoves of 106 to 187 mm) against 5 at equal success and planning time, so it is off; the mechanism is not established. The shortcut smoother certifies under exactly the direct check's rule. The interior of an unsmoothed RRT path is certified with the relaxed gripper rule, and `--path-check-diag` counts those segments.
- **Cargo offset while holding.** The planner checks a move made while holding with the cargo at the grasp's approach offset (6 or 10 cm below the end effector), while the real cargo hangs 2 to 3 cm below it, so planned moves while holding are certified with the cargo 4 to 8 cm too low. The bridge re-solves such moves with the held body as cargo; the thesis scenes do not. A fix in the planner's model is a main-pipeline change with its own A/B.
- **Rediscovery cleanup.** When a sense rediscovers a registered body, its old shadow fragments leave the registry and the belief without a render of their grids (the ledger counts each removal as `superseded_unrendered`), the area is treated as free space, and the recast shadow is carved against object boxels only, so its fragments can overlap existing ones. M7 is decided to be on everywhere and is not implemented.
- **Give-ups are not observations.** The dispatcher gives an item up after three failed attempts: blocked senses of a shadow, failed picks of an object, transit losses, rediscoveries of one body, failed stacks. A given-up shadow is parked: the belief records it as unresolved and the run outcome discloses it, but the planner receives it as known empty, with the same Know-If literal as an observed-empty one. An episode that ends with only given-up regions left and no target is a failure, a give-up followed by finding the target elsewhere is a success, and the run report distinguishes the two. As a belief update the bound is unsound; it exists to end shadows that cannot be cleared. Withholding a parked fragment from the sense preconditions, so that it is unsensable instead of known empty, is a candidate main-pipeline change and is not built.
- **Standing premise.** Free space counts as observed space: the workspace is imaged in full at the start and the world changes only through actions that a render follows. A body displaced into free space while the arm hides it from the camera would break the premise. Lateral shadows (a placed object casts no shadow of its own) rest on it alike.
- **Toppled cubes.** The integrity monitor reports a box on its side (a detection far lower and wider than its rigid box), but a cube's topple is not visible in an axis-aligned box.
- **Identity.** Detections and contact queries are keyed by body ids that the segmentation mask supplies (the simulator-grade identity assumption).
- **Evaluation noise and run order.** FastDownward's tie-breaking is not seeded and PDDLStream's budgets are wall-clock, so identical code flips one or two seeds in twenty and changes plan counts: the same planning code scored 14 and 15 of 20, and an 80-episode A/A run flipped three outcomes (31 and 30 of 40) and differed in 16 of 35 plan counts. A difference of 2 to 3 seeds at n = 20 is noise. PDDLStream writes `temp/` in the working directory, so two pipeline runs in one directory race, and runs are serial.
- **Older numbers.** Numbers measured before the grasp and perception work of 2026-08-20 to 2026-09-19 come from a pipeline with a constraint weld and ground-truth detection. `EVAL_SUMMARY.md` documents the May 2026 `sweep_anytime` dataset (2700 planned cells). The canonical re-run provides the numbers that stand.

### Tooling

- **Ghost runs.** A GUI run whose PyBullet window is closed never ends by itself: the client busy-waits in C at full CPU, no Python code (so no Ctrl-C handler) runs again, and the process outlives its terminal. The `run` launcher (`run.ps1`, with `tools/run_procs.sh`) watches the window on the Windows side and ends the run once it closes, refuses to start while another pipeline run is alive, and offers `run ps` (a flag marks "window closed" or "quiet") and `run kill`. While the console is installed, SIGINT keeps its default action, so Ctrl-C ends a run that is stuck in C. A run started another way (`tools/watch.ps1`, a direct command) gets no window watch. Both launchers hard-code the repository path, the interpreter, and the TAMPURA checkout of one machine. Status on 2026-10-30: the launch and `run ps` were exercised on real headless episodes and the busy refusal against a running GUI session; the window watch, `run kill`, and Ctrl-C were exercised on stand-in processes only. A real GUI run whose window is closed has not been seen under the launcher.
- **Console views.** The animated block needs a terminal of at least 48 columns and 12 rows; a narrower terminal gets a one-line status, and a captured console (a file) plain text. On Ctrl-C the process ends at the kernel level, so the console prints no closing line of its own (the launcher prints "run: interrupted"). A SIGTERM or a segfault in the middle of an activity leaves the cursor hidden and the keyboard echo off until `reset`. `smart_filter.py`, a line filter that no code imports, is unused and kept.
- **Early stops.** A start that stops before its run directory exists keeps the raw output in `~/.cache/semantic_boxels/console_debug_*.log` and names the file.

---

## Recently Resolved

Highlights, with the audit's record numbers in the last column. The full resolved history of the code audit is the changelog of `archive/CODEBASE_AUDIT_FINAL.txt`; the bodies of the issues it resolved last are in `archive/CODEBASE_AUDIT_DEFERRED.txt`. Resolved entries of the live audit carry `[DONE]`.

| Area | Resolved Work | Record |
|------|---------------|--------|
| **Evaluation framework** | The `eval_runner` / `eval_plotter` / `collect_eval_corpus` tooling, the uniform-voxelization baseline, the eval-chapter figures, the anytime compactness sweep (the `--min-boxel-size` knob and the `scalability-vs-time` preset), the resolution sweeps, and a pre-vetted seed corpus resolve proposal gap **PA-1**. The matrix has nine presets, up to `canonical-full`. `eval_corpus.json` holds the 2026-09-20 probe (192 of 300 candidate seeds build); the 2026-05-15 probe is kept as `eval_corpus_2026-05-15.json`. A seed whose scene cannot be built is rejected loudly by the pre-flight, and seeds are never re-rolled. See [Evaluation Framework](Evaluation_Framework). | CB#9, #10, #73, #77, #98; corpus 2026-09-20 |
| **Codebase structure** | One `BoxelData` type represents every boxel. `belief.py`, `execution.py`, and `reboxelize.py` are separate modules, and so are `perception.py`, `pose_belief.py`, `observe_views.py`, `m8_domain.py`, `world_eye.py`, `telemetry.py`, and `console_ui.py`. The robot is resolved by name (`RobotModel` in `robot_utils.py`), and the environment can adopt an existing physics client. | CB#35, #26; B3 |
| **Planning and execution** | Two PyBullet clients: the executing client (the GUI when one is shown) and a separate DIRECT plan client, posed from the belief, which plans. A replan while holding keeps the grasp, and when no mission plan exists with the object in hand the planner places it (a planned disposal). The `sense` action requires `boxel_fits`, and `--sense-gate` decides what that fact means. `stack`, the `find-and-tray-stack` goal, and `place_hiding` exist (a placement that hides a known body costs 2, a plain place 1, a stack 3). Motion is time-stretched to the joints' velocity limits, so a smoothed transit does not throw its cargo. | CB#46, #58, #62, #30, #49; F6, F14, F31 |
| **Grasp and release** | Grasping is friction-based. A pick descends in two stages (a horizontal re-aim at the approach altitude, then a vertical lower), re-observes the target before the descent, aims at the registry estimate, and closes by touch: the fingers advance 0.5 mm per step under 60 N until both pads report contact, the finger position then is the measured half-width, and the motors hold 0.5 mm inside it (`GRIP_SQUEEZE`). Release runs through the finger motors (`open_gripper`). A pick is verified by pad contact before and after the lift; a release by touch (fingers at maximum opening, no contact between the object and any robot link) and then by an observation after the post-action lift. Place and stack heights come from registry boxes, and ground-truth poses are not read for control. Place and stack check at their start that both pads still hold the body (an empty hand clears the held state and replans). A release that does not free the body reports which robot link holds it, and print-only ground-truth landing diagnostics sit beside the robot's own verdict. | #P1 steps 1 to 4; F1, F24; CB#82, #84 |
| **Perception** | Detection is render-based: a depth and segmentation render (a detection needs 6 pixels) yields per-object clouds and box estimates (`perception.py`) with a support snap and a square-footprint completion. Sense and census classify one shared ray grid against that render. `sweep_all_fragments` credits every shadow fragment a sense render covers: fragments whose grid is seen empty are removed, blocked ones shrink to the blocked remainder. The sense render and the integrity monitor's render register a visible body that has no boxel, with its own shadows, and an object whose believed region renders empty is retired. Boxels are re-posed from fresh renders with rigid-size tracking. The body-id oracle (`oracle_detect_objects`) serves harness-side ground-truth checks only, and the stream layer takes object sizes from registry estimates. | #P1 steps 2 and 3; F15, F16, F19 to F23, F26; CB#78 in substance |
| **Pose belief and observation (M8 to M10)** | Each object boxel carries a pose radius. A pick commits only when the radius is within what a top-down pinch tolerates (`obj_pose_known`); otherwise the planner inserts an `observe` action that images the object with the wrist camera from a look configuration. The fixed eye senses a region from a configuration that keeps the arm out of its view, or from the target's pick configuration over the region (`--sense-over-region`). Grasps follow the fitted yaw of the top-face rectangle (the pinch is sized on the wider of the rectangle and the registry box), and a failed pick that touched the target makes its pose unknown. The switches `--m8`, `--m9`, `--m10`, and `--pick-aperture-from-pose` default to on; their acceptance on the thesis scenes is open. | BF#29 to #31, #33, #34, #46, #52 |
| **Honest endings** | A world-integrity monitor reconciles one render against the belief after every executed move, pick, place, and stack (`world_integrity_check`): knocked off the table, lost, disturbed (more than 15 mm), toppled, off its support (more than 2 cm). A goal-critical loss ends the episode honestly (`knocked_off_table`, `target_lost`); any other change with an empty hand breaks the plan for a replan, with a cap of three per body and plan. The exit reasons also cover `stack_giveup`, `pick_giveup`, `physics_mismatch`, and `no_plan_binding_death`. `timing_summary.json` persists the integrity events and the failure classifications, and a success with events prints as not clean. | #P2 (a), (c), (d); F17, F18, F28, F29 |
| **Reach** | Every evaluation scene spawns inside the reach window (`constrain_to_reach`), and the scalability scene is sized for the gripper (occluders 0.05 to 0.06 m wide and 0.10 to 0.15 m tall, targets 0.03 to 0.04 m wide, finger-pad friction 1.2). A measured top-down IK envelope, a sphere of radius 0.815 m centred at world z 0.066 m plus the flat limit `REACH_LIMIT_M` (0.80 m), gates grasps, stack kinematics, and placement candidates (`ee_reachable`), so unreachable cells never enter the search. | #P3 (a), (c); #P1 step 1 |
| **Planner correctness** | Every registered object is located at its own boxel, so a pick of an object relocated in an earlier plan binds (the silent binding death), and PDDLStream's sampling budget per search iteration is a quarter of the search time (`SEARCH_SAMPLE_RATIO`). `blocks_view_at` is keyed to the occluder's current boxel, so a moved occluder re-blocks. The shadow carve is a plain AABB difference with a strict 1 mm overlap rule, and half-hidden occluders cast shadows. A holding goal ends when the target is held, not when it is found. | F2, F7, F20 to F23, F29 |
| **Geometry** | A shadow is one AABB per occluder; the two-slab carve (a near slab clipped to the occluder's lateral range, a far slab keeping the hit-point range) applies only where the lateral overhang overlaps another shadow or object. Only an object resting on the support surface casts a shadow, and the shadow direction is taken in the horizontal plane, so a tall occluder close to the camera casts a valid shadow. Object boxels refresh from a fresh render on every sense and after every executed action, and `rayTestBatch` runs with `numThreads=0` at every call site. | CB#69, #71, #72, #102, #103; F3 |
| **Grip loss in transport** | The pick holds the object 0.5 mm inside its measured width (`--grip-squeeze-mm`, default 0.5). A pre-registered probe on TAMPURA's Panda (96 trials per payload class, one factor at a time) held the die in 93 trials, the cup classes in 94 to 96, the 40 mm cube class in 95, and a block class in 96, against 1 for the die and 77 to 96 for the cups at 3 mm; pad force dips during the carry and recovers by home. The value is a pipeline-wide parameter whose acceptance on the holding and stack scenes is not run. `tools/watch_carry.ps1` compares the hold detector with the true distance of the body live in the GUI. | GF10; BF#38, #44, #48 |
| **Bridge infrastructure** | `tampura_bridge/` (the policy, the environment adapter, scoring, the task spec, the gate hooks, the G13 runtime checks), `tools/bridge_gates.py` (G1 to G21 with the run-ledger reader), the main pipeline's parameters for foreign environments, the cluster scripts in `tools/cluster/` (snapshot push, set-up, campaign, retention), and the campaign driver and report. | B0 to B4; BF#2 to #25, #39 to #41, #43 |
| **Run data and tooling** | A run writes `ledger.jsonl`, `eye.log` and `eye.jsonl`, `telemetry.jsonl` (headless by default), `timing_summary.json`, and (with the curated console) `console_debug.log` into `logs/run_<stamp>/`. `tools/prune_runs.ps1` compacts run directories after one day and deletes them after 14 days (tracked evidence is never touched); `tools/prune_screenshots.ps1` deletes sim screenshots after 7 days; eye images are saved only with `--save-screenshots on`; on the cluster, `tools/cluster/prune_work.sh` keeps the working set under 1 GiB of allocated bytes; `tools/episode_metrics.py` computes time and action metrics from a run directory's own records. | BF#17, #49, #50, #55 |
| **Console and launcher** | `--log-level smart` (the default) is a curated console (`console_ui.py`): the run narrated in the first person, an animated sprite per activity (`console_art.py`), and the raw stdout and stderr of the whole process in `<run_dir>/console_debug.log`. `run.ps1` is the one-word launcher (`run`, `run boxels`) with `run ps` and `run kill`. | CB#61; 2026-10-30 |

### Settled choices that keep a switch

| Switch | Default | Measured reason |
|--------|---------|-----------------|
| `--sense-gate` (`off` or `strict`) | `off` | `strict` matches the default on seeds 0-19 (15 of 20 each) and loses four seeds net on seeds 100-119 (13 against 17); its median planning-time gain is small once the binding-death fix is in. Kept for the paper's ablation. |
| `--corridor-test` (`cell+object` or `object`) | `cell+object` | `object` gives the same success (15 and 17 of 20) at a higher mean planning time (19.0 and 15.6 s against 4.0 and 6.8 s). |
| `--path-check-step` | 0 (a fixed 8 samples) | See the first limitation above. |
| `--search-sample-ratio` | 0.25 | Equal success (31 against 30 of 40) with a lower worst case for the standby busy-wait; 1.0 gives the library behaviour. |
| `--planner` | `ff-astar2` | `ff-astar1` gives shorter plans, but seed 13 plans in 103 s instead of 12 s and seed 999 hits the 900 s cap. |
| `--grip-squeeze-mm` | 0.5 | See the grip-loss row above. |
| `--m8`, `--m9`, `--m10`, `--pick-aperture-from-pose` | `on` | `off` gives the pipeline without the model change, the baseline arm of every A/B. |

---

## Deferred and Out-of-Scope

These items are recorded in `archive/CODEBASE_AUDIT_DEFERRED.txt` and in the FOR LATER list of `archive/CODEBASE_AUDIT_FINAL.txt`: acknowledged but not scheduled for the paper, except where the disposition says the code has taken the item over.

| ID | Topic | Disposition |
|----|-------|-------------|
| #2 | Full convex-merge condition (identical visibility, observability, ordering) | Convex face-merge only is accepted. |
| #14 | Dense 64-ray visibility lattice | Works, but roughly triples planning time; kept on branch `audit-14-dense-lattice-attempt` for analysis. It concerns only the body-id oracle that the harness and tools use; the planner's visibility comes from the render. |
| #42 | Logged execution collisions do not trigger a replan | Superseded on 2026-09-19 by the world-integrity monitor: after every executed move, pick, place, and stack one render is reconciled against the belief. A goal-critical object that left the workspace ends the episode (`knocked_off_table`), a goal object whose region renders empty and never resurfaces ends as `target_lost`, any other unexpected change with an empty hand breaks the plan for a replan, and a success that disturbed a bystander is reported as not clean. The logged collision list drives nothing. Why the collisions happen is the first standing limitation above. |
| #47 | Re-grounding planner view-blocker atoms after repeated blocked sensing | Closed on 2026-08-20: `blocks_view_at` is keyed to the occluder's own boxel, so `blocks_view` re-derives after relocations. The three-strike give-up bounds physically unclearable shadows. |
| #50 | Planner performance investigation | Read-only profiling deliverable (`AUDIT_50_SWEEP.md`, kept in git history; branch `audit-50-perf-sweep`); deferred. |
| #51 | Stale shadow blocker from the parent-relationship fallback | Largely superseded on 2026-08-20: the staleness that mattered is the self-keyed `blocks_view_at` binding, closed with #47. The fallback itself is in the code, gated on face adjacency; a fix for it is kept on branch `audit-51-shadow-blocker-fix`. |
| #55 | Trajectory clipping in stack actions (residual of the stack-kinematics fix) | A stack motion is planned with the support at its planning-time pose, so a destination on the arm's route could clip at execution. Branch `audit-55-pose-aware-stack` threads destination poses through the stack kinematics; it works and costs roughly seven times the planning time, so it is not merged. |
| #56 | Dead computation (point-cloud helper, neighbor ids) | Preserved per codebase policy. The depth-buffer conversion is in use. |
| #57 | Registry as the single owner of cube geometry | The stream layer reads no object size from the simulator: sizes come from registry estimates, and unseen targets use the class prior `NOMINAL_HIDDEN_EXTENTS`. The proposed `object_geometry` dictionary is not built. |
| #59 | Scaled-up find-and-stack with a size-compatibility predicate | Very low priority. The domain has no size-compatibility check, so any cube can be planned onto any other; the stack scene uses identical cubes. |
| #61 | Smart console filter UX polish | Closed on 2026-10-30 by the curated console. |
| #65 | Rename "boxel" terminology | Cosmetic; not scheduled. |
| #97 | A scene where a finer free-space partition should help | Deferred. The null result on the existing scenes (the resolution axis is flat above the automatic cell size) is disclosed in `EVAL_SUMMARY.md`. |

Branches kept for analysis: `audit-14-dense-lattice-attempt`, `audit-51-shadow-blocker-fix`, `audit-55-pose-aware-stack`, `audit-64-tampura-binary-grid` (a TAMPURA-style binary-grid baseline), and `p1-sensable-gate` (the strict sense gate and its necessary-only variant).

---

## Proposal Alignment

The proposal's requirements map onto the implementation as follows. **PA-\*** labels are stable references.

| ID | Gap | Proposal | Status |
|----|-----|----------|--------|
| **PA-1** | Evaluation framework: metrics, baselines, batch runner | §5 | **Resolved**; see [Evaluation Framework](Evaluation_Framework). |
| **PA-2** | Recursive object discovery in free space | §4.2 | **Deferred** as future work. Free-space partitioning runs on the detected objects and never searches a partition for undetected ones. Bodies behind an occluder are found by the sense action, and any body an observation shows without a boxel is registered with its own shadows (`register_new_detections`). Background: `THESIS_NOTES.md` §20, kept in git history with the rest of `notes/`. |
| **PA-3** | Single `obj_at_boxel_KIF` predicate vs `K(p)` / `K(¬p)` | §4.4.1 | **Accepted deviation**; see [Design Decisions](Design_Decisions). |
| **PA-4** | Fixed camera vs robot-mounted sensing | §4.4.2 | **Accepted simplification**; see [Design Decisions](Design_Decisions). Hidden regions are sensed from the fixed overhead camera. With M8 (default on) a `sense` carries an arm configuration that keeps the arm out of the camera's view of the region, and `observe` images registered objects from the wrist camera to refine their pose; search stays with the fixed camera. |
| **PA-5** | Conditional sensing branches in PDDL | §4.4.2 | **Accepted deviation** (optimistic sensing and reactive replan). |
| **PA-6** | Only top-down grasps | n/a | **Accepted limitation**. Grasps are top-down pinches whose yaw follows the fitted top-face rectangle (M9); there are no side or angled grasps. |

The PDDL/Python action mismatches (**PF-1 ... PF-6**) are catalogued in [PDDL Domain Reference](PDDL_Domain_Reference).

---

## Roadmap to Submission

The paper is due on **2026-12-04**. The audit fixes the latest start of the B8 campaign at **2026-11-24**, ten days before the deadline, and orders the remaining path as follows:

1. **Campaign re-run.** Re-run both B8 campaigns on a snapshot that carries the harness fix, serial and interleaved per seed under the machine rule, started by 2026-11-24 at the latest, and report whatever they show. B5 to B7 are marked open; if B7's process-only go criterion cannot be met in time, the paper states that a seed-for-seed run was attempted, names the blocking record, and keeps the indirect comparison only under corrected wording.
2. **Shared success test.** Settle the finger rule for their kinematic arm and build the one success test for both arms, the step the audit orders after the physical die carry.
3. **Time cuts.** Cut the time of arm O and measure each cut on at least twenty seeds on the cluster (`tools/time_cut_eval.py`).
4. **Acceptance.** Run the pre-registered plan-count test on the thesis scenes for M8 to M10, the aperture rule, and the 0.5 mm squeeze, re-run our own scenes to see whether the sense over the region hurts the task, and implement M7 and the interior regions of hollow classes with their own tests.
5. **Canonical re-run.** Re-run CB#113 on the accepted pipeline. Every paper figure regenerates from it; the thesis-PDF figure refresh of the code audit is superseded.
6. **Findings.** Fix what is fixable among the open findings and disclose the rest with numbers, the contact-terminated placement descent first.
7. **Literature and comparison.** Run the 2024 to 2026 literature sweep (#P7) and the comparison runs it justifies (#P8), and decide whether to adopt TAMPURA's grasp library (#P5).

After the deadline, or only if time remains: full POD planning with LW1 (#P9), the real-robot experiment (#P6), deleting `sense` in favour of `observe`, and the planned move of the root modules into a `src/` package, which is gated on a quiet tree.

The TAMPURA comparison is a measured comparison, not a literature one: both systems run on the same environment, seeds, machine, and wall cap. The success criterion is arm T's reward on its belief and arm O's outcome field; the one success test for both arms waits on the open finger-rule question.

---

**See Also:**
- [Design Decisions](Design_Decisions): Deviations PA-3 to PA-6, grasping, Know-If, action costs.
- [Evaluation Framework](Evaluation_Framework): The PA-1 resolution, the matrix presets, and the seed corpus.
- [Planning System](Planning_System): Replanning, `_build_init`, streams.
- [PDDL Domain Reference](PDDL_Domain_Reference): The formal domain and the PF-\* alignment notes.
- [Execution Pipeline](Execution_Pipeline): End-to-end walkthrough and action handlers.
- [Robot Control and Streams](Robot_Control_and_Streams): Motion checks, grasp sampling, the reach envelope.
- [Architecture Overview](Architecture_Overview): Module map and the `archive/` directory.

---

[Back to Home](Home)
