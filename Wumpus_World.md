[Back to Home](Home)

# Wumpus World

## Overview

The `wumpus/` package is a 3-D Wumpus world for Semantic Boxels: a grid of cells with hidden pits, wumpuses and a bar of gold, a PyBullet scene that realises it, a mobile Franka Panda with a head camera that has to find the gold and pick it up, and controllers that drive the robot. The robot never reads the world's hidden state. It learns what a cell holds from physical markers that its camera sees, so the same perception code that detects objects in the [Scene Environment](Scene_Environment) turns a camera image into breeze, stench and glitter.

Beside the grid world the package holds the continuous Wumpus worlds: boards of real coordinates on which the robot is not bound to cells: it drives to any point and smells only where it stands (see **The Continuous Wumpus**). They have no Panda and no camera; they are data, a small PyBullet view and the planner arms that run on them.

Two controllers share the grid env through `run_wumpus.py`:

| Controller | Where | What it is |
|------------|-------|------------|
| `explore` | `wumpus/explore.py` | A small propositional controller written for this env. It keeps sets of cells known free of pits and of wumpuses, walks to the nearest unvisited safe cell, and grabs on glitter. It is a test controller for the env, not a result. |
| `lw1` | `wumpus/lw1_driver.py` | LW1 (Bonet and Geffner, AAAI 2014, the planner the driver's docstring names) runs as an external process, and every action it executes is carried out by the robot. LW1 calls the classical planner FF (v2.3) for its action selection. Both binaries are built outside this repository (see **The LW1 Path**). |

A third controller, our planner (`wumpus/sb_driver.py`), takes the same env interface: the determinise-and-replan loop with a PDDL domain of the pipeline and the percept rules added (see **Our Planner on the Wumpus World**). `run_wumpus.py` does not offer it as a `--controller`; the continuous worlds' runs use it.

The package uses the shared pieces of the rest of the system: `perception.detect_objects_from_render` for percept detection, `robot_utils` for the Panda model, inverse kinematics and the grip constants, `boxel_data.BoxelRegistry` for the cell boxels, and `console_ui` and `run_logger` for the console (`console_ui.Console` is made of `ConsoleScreen` in `console/console_screen.py`, `ConsoleNarration` in `console/console_narration.py` and the words of `console/console_phrases.py`). The two controllers `explore` and `lw1` use none of the boxel planning pipeline of [Execution Pipeline](Execution_Pipeline). Only `sb_driver.py` calls the PDDLStream solver of [Planning System](Planning_System) (`solve`, as `planning/pddlstream_planner.py` imports it, with that module's search options) with a domain generated from the pipeline's M8 domain (see [PDDL Domain Reference](PDDL_Domain_Reference)) and the pipeline's `BeliefState` from `sensing/belief.py`.

| File | Role |
|------|------|
| `wumpus/world.py` | `WumpusWorld`: size, start, wumpuses, pits, gold, the percept rule; the LW1 hidden-block parser and the seeded random generator. |
| `wumpus/env.py` | `WumpusEnv`: the PyBullet scene, the mobile Panda, `perceive`, `move`, `grab`, the painter hooks and the drop and collision detectors. |
| `wumpus/knowledge.py` | The controller-neutral per-cell knowledge form, its tile states, labels and counts. Pure functions. |
| `wumpus/explore.py` | `run_explore`: the explore controller. |
| `wumpus/incidents.py` | The incident fields of an episode record (drops, collisions, their detectors, clean success and the three partial-success fields) and their wording. Pure functions. |
| `wumpus/trace.py` | Traces of an episode in LW1's terms and `first_divergence`. |
| `wumpus/replay.py` | `replay`, `batch`: an LW1 execution replayed on the robot, and its command line. |
| `wumpus/narrate.py` | The event API a controller calls for the console and the run ledger; `NarratedEnv`. |
| `wumpus/console_words.py` | `WumpusTask`: the words, sprites and sounds of a Wumpus run on the console. |
| `wumpus/narrate_demo.py` | `StandInEnv` and a demo explorer: the console without PyBullet. |
| `wumpus/paint_render.py` | `PaintedEnv`: off-screen pictures of the painter. |
| `wumpus/lw1_problem.py` | Writes and compares the LW1 problem file from the cell registry. |
| `wumpus/lw1_exec.py` | `execute`: one LW1 action on the robot; the protocol answer lines. |
| `wumpus/lw1_driver.py` | `run_lw1`: the LW1 controller, and the command line for batches of LW1's own instances. |
| `wumpus/lw1_count.py` | `counter`, `sensing_lines`, `variable_lines`: the clauses that tell LW1 "at most k of these items are true", used by the LW1 model `count` of the continuous classic arms. |
| `wumpus/lw1_told_one.pddl`, `wumpus/lw1_told_one_ac3.pddl` | Two copies of LW1's classic Wumpus domain (`d2` and `d3`) with the wumpus as one multi-valued variable and a `near` relation for the percepts. No module opens them. |
| `wumpus/sb_domain.py` | The PDDL domains of our planner on the Wumpus world (`k0`, `k0c`, `k1`, `k1d`) and their generator. |
| `wumpus/sb_problem.py` | `InitWriter`: the init facts of those domains for a set of places. |
| `wumpus/sb_driver.py` | `run_sb`: our planner as a controller; `solve_plan`, `knowledge_dict`. |
| `wumpus/plane.py` | `PlaneWorld`, `FogMap`, `Episode`: the continuous diagonal board as data (no PyBullet). |
| `wumpus/plane_boxels.py` | `Partition`, `PlaneBoxelEnv`: the diagonal board cut into candidate, smell and quiet boxels, and the robot driven boxel by boxel. |
| `wumpus/plane_spots.py` | `Spots`, `PlaneSpotEnv`: the diagonal board for a free robot with a smell box. |
| `wumpus/plane_lw1.py` | `run_lw1`: LW1 over the boxels or spots of the diagonal board. |
| `wumpus/plane_view.py` | `PlaneView`: the PyBullet view of what the robot has sensed or knows. |
| `wumpus/plane_classic.py` | The continuous classic Wumpus: `ClassicWorld`, `ClassicEpisode`, `Knowledge`, `ClassicEnv`, `places_now`, the walled worlds. |
| `wumpus/plane_classic_arms.py` | The planner arms on the classic Wumpus: `run_ours`, `run_lw1`, `run_lw1_alone`. |
| `wumpus/plane_console.py` | `Story`, `PlaneTask`: the curated console of a classic run. |
| `wumpus/plane_eval.py` | Headless episodes of the arms, one process per episode, and their table. |
| `wumpus/run_plane.py` | The command line behind `run_wumpus.py --continuous`. |
| `wumpus/run_wumpus.py` | The episode runner of the grid world and its command line; with `--continuous` it hands the whole command line to `run_plane.py`. |
| `pddl/domain_wumpus_k0c.pddl`, `pddl/domain_wumpus_k1.pddl`, `pddl/domain_wumpus_k1d.pddl` | The generated domains of `sb_domain.py`. |
| `tools/sprites/` | The eight console sprites of the Wumpus run (`breeze`, `drive`, `fall`, `glitter`, `grab`, `look_down`, `stench`, `wumpus`). |
| `run.ps1`, `run.sh` | The `run wumpus` launcher target, on Windows and on Linux. |

---

## The World Model (`world.py`)

`WumpusWorld(n, wumpuses, pits, gold, start='p1-1')` holds one instance. Cells are named as LW1 names them: `p<i>-<j>` with `i` and `j` in 1 to N. The neighbours of a cell are the four cells next to it that lie inside the grid (`neighbors`); there are no diagonals. The constructor raises `ValueError` for a cell outside the grid, for the gold in the start cell, for a wumpus or a pit in the start cell, and for two things in one cell. A cell can hold at most one of wumpus, pit and gold, and the start cell holds nothing.

### Percept rule

| Method | True when |
|--------|-----------|
| `stench(cell)` | a neighbour of `cell` holds a wumpus |
| `breeze(cell)` | a neighbour of `cell` holds a pit |
| `glitter(cell)` | `cell` holds the gold |

A hazard cell does not give its own percept: the robot learns about a pit or a wumpus from the neighbouring cells, and it dies by driving into it. `to_dict()` returns `{'n', 'start', 'wumpuses', 'pits', 'gold'}` with sorted lists; every episode record carries it as `instance`.

### Sources of worlds

| Constructor | Behavior |
|-------------|----------|
| `WumpusWorld.from_hidden(n, text)` | One LW1 hidden block, for example `(:hidden (wumpus-at p2-3) (pit-at p7-3) (gold-at p9-3))`. It reads the `wumpus-at`, `pit-at` and `gold-at` literals and requires exactly one `gold-at`. |
| `WumpusWorld.random(n, seed, n_wumpus=None, n_pits=None)` | A seeded world (`random.Random(seed)`). Wumpuses and pits are drawn from the cells outside `{p1-1, p1-2, p2-1, p2-2}`, so the start and its three nearest cells are free of hazards; the gold is drawn from every remaining cell except the start. |
| `parse_hidden_file(path)` | The `(:hidden ...)` blocks of a file of LW1 instances, in order (parenthesis matching). Seed `k` means block `k` (zero based) in `run_wumpus.py --source hidden` and `replay.py --hidden-file`. |

`default_counts(n)` gives LW1's counts by board size, as in LW1's own hidden states: 5x5 one wumpus and one pit, 7x7 and 10x10 two and two, 15x15 four and four, 20x20 eight and eight, 25x25 sixteen and sixteen. A size between two of these takes the larger one's counts (`n <= 5`: 1, `<= 10`: 2, `<= 15`: 4, `<= 20`: 8, else 16).

---

## The PyBullet Env (`env.py`)

`WumpusEnv(world, gui=False, cell_size=1.0, save_dir=None, real_time=None, paint=False, detect=True)` builds the scene on its own PyBullet client (`GUI` or `DIRECT`) with gravity, the shared solver iteration count (`robot_utils.SOLVER_ITERATIONS`) and `franka_panda/panda.urdf` from `pybullet_data`. `real_time` defaults to `gui`: with it, every simulation step sleeps 1/240 s. `save_dir` is stored; the runner writes the episode record there.

### Geometry

Cell `p<i>-<j>` spans x in `[(i-1)s, i*s]` and y in `[(j-1)s, j*s]` with the floor at z = 0 (`s` is `cell_size`); x grows with `i` and y with `j`. The outer wall is a 0.3 m high ring of fixed boxes just outside the grid.

| Element | Construction |
|---------|--------------|
| Floor | One grey tile per cell (checkerboard `(0.62, 0.62, 0.62)` and `(0.45, 0.45, 0.47)`), top at z = 0. |
| Pit | No tile. A shaft of four walls and a dark bottom lies below the floor, `SHAFT_DEPTH = 1.5` m deep. |
| Wumpus | A fixed red box, 0.4 x 0.4 x 0.6 m, with two white eyes, standing in the cell. |
| Gold | A bar (0.10 x 0.025 x 0.025 m, mass 0.05 kg) on a brown pedestal (0.14 m square, 0.10 m high). |
| Cell boxels | One `BoxelType.SHADOW` boxel per cell (`_build_registry`), 1.5 m high, with x and y neighbour ids. `perceive` turns a perceived cell's boxel into free space. |

### Percept markers

Percepts are physical markers placed in a fixed quadrant of the cell, as offsets from the cell centre in units of the cell size:

| Percept | Marker | Offset | Drawn in a cell when |
|---------|--------|--------|----------------------|
| `breeze` | light blue tile, 0.12 m square, 4 mm thick | (-0.38, +0.38) | `world.breeze(cell)` |
| `stench` | green tile, same size | (+0.38, +0.38) | `world.stench(cell)` |
| `glitter` | the gold bar itself, on its pedestal | (+0.38, -0.38) | the cell holds the gold |

The markers are bodies the camera sees; the percept the controller receives is computed from the camera image, never from `world`.

### The robot

The chassis is a box (0.56 x 0.56 x 0.40 m, 0.02 m floor clearance) with the Panda mounted on its top at the chassis centre and a mast on its west edge whose boom carries the head camera 1.78 m over the floor (`CAM_Z`), straight above the chassis centre and looking straight down. The chassis is a visual-only body with no collision shape. The base is holonomic and driven kinematically: the chassis pose and the arm's fixed base are reset together in 2.5 cm steps (`DRIVE_STEP`), one physics step after each; it never turns (yaw 0). The arm is folded toward the south (`STOW_Q`) whenever it is not grasping, clear of the markers' lines of sight.

### `perceive()`

`perceive()` renders the head camera (192 x 192 pixels, `ER_TINY_RENDERER`) and returns a dict with `ok`, `why`, `cell`, `stench`, `breeze`, `glitter`, `pixels` and `wall_s`.

| Property | Value |
|----------|-------|
| Footprint | The camera sees only its own cell: the half-width of the footprint at the floor is `FOOTPRINT_FRACTION * s = 0.48 s` (`footprint_half`), so the field of view is `2 atan(0.48 s / 1.78)`, about 30 degrees for `s = 1`. |
| Detection | Marker bodies are found in the segmentation mask and handed to `perception.detect_objects_from_render` with `min_pixels=MIN_PIXELS` (40) and no footprint completion. |
| Refusals | `ok` is `False` with a reason when the robot is dead, outside the grid, when a marker has fewer than 40 pixels (ambiguous), when it touches the image border (cut), or when a detection lies outside the robot's own cell (locality). |

A refused perceive returns no percept values, so a controller cannot read a wrong `False` from it.

### `move(cell)`

`move` accepts only a neighbouring cell (otherwise `ok` is `False`, `why` names the cells). It drives to the cell centre in 2.5 cm steps and reports `ok`, `why`, `arrived`, `dead`, `pose`, `sim_steps` and `wall_s`.

| Target | Result |
|--------|--------|
| A safe cell | `arrived` when the position error is at most 0.02 m and the yaw at most 2 degrees (`ARRIVE_POS_TOL`, `ARRIVE_YAW_TOL_DEG`). |
| A cell with a wumpus | The robot stops in front of the wumpus box (the wumpus half 0.2 m plus the chassis half 0.28 m), the chassis turns red, `dead = 'wumpus'`. |
| A pit cell | The robot drives onto the cell and falls to the shaft bottom (the fall is integrated at 1/240 s steps under 9.81 m/s^2), `dead = 'pit'`. |

After a death every later `move`, `perceive` and `grab` returns `ok = False` with `why` `dead (<cause>)`.

### `grab()`

When the bar is already held, `grab` returns `ok` with `why` `already holding` and does nothing else. Otherwise it first perceives; it needs a perceived glitter in the robot's own cell (`no gold seen in this cell` otherwise). The detected bar gives the grasp: the pinch yaw closes the fingers across the bar's narrow side, the approach is straight down, and `robot_utils.solve_ik` is tried from the reach-down seeds `GRASP_SEEDS` for a pre-grasp 0.15 m above the bar's top, a grasp 12 mm below the top, and a lift. The fingers open, the arm goes to the pre-grasp and the grasp pose, and the fingers close in 0.5 mm steps (force 60) until both pads touch something other than the pedestal and the floor tiles; the squeeze is then `robot_utils.GRIP_SQUEEZE`. The arm lifts; the bar counts as lifted when both finger pads touch it and its centre is more than 5 cm above the pedestal's top (z above 0.15 m). The arm then goes to `STOW_Q`, and the grab succeeds (`held = True`) only if the bar is still in the grip after the stow. Failure reasons: `cannot perceive: <why>`, `no IK for the grasp`, `the fingers closed on nothing`, and `the bar is not held (contacts ..., bar z ...)`.

### Ground truth

`truth(cell)` returns the world's content and percepts for a cell. It exists for checks and for the runner's record. A controller gets the env through a wrapper without it (`LoggedEnv`, `_Recorded`), and `tests/test_wumpus_lw1_harness.py` runs `lw1_exec.execute` on an env without it.

---

## Knowledge and Exploration

### The knowledge form (`knowledge.py`)

Every controller (`explore`, `lw1` and our planner's `sb_driver`) reports what it knows in one form, which the painter and the console's thinking block read:

```python
knowledge = {cell: {'wumpus': V, 'pit': V, 'gold': V, 'visited': bool}}
```

`V` is `'yes'` (known present), `'no'` (known absent) or `'maybe'`. A cell left out means nothing is known about it, and a key left out means `'maybe'`. The form `{cell: 'safe' | 'unknown' | 'danger'}` is accepted as well (`entry` maps it: `safe` is no wumpus and no pit, `unknown` is nothing known, `danger` is a hazard that is not said to be a wumpus or a pit, shown with a bare `!` in the label). `normalize(knowledge, cells)` completes every cell and raises `ValueError` for a cell that is not in the world.

`tile_state(entry)` maps a cell to one of five states, which `env.show_knowledge` paints:

| State | Meaning | Colour (RGBA) |
|-------|---------|---------------|
| `danger` | a wumpus or a pit known present | red `(0.85, 0.20, 0.20)` |
| `visited` | both hazards known absent and the robot stood there | green `(0.30, 0.75, 0.30)` |
| `safe` | both hazards known absent, not yet visited | light green `(0.62, 0.88, 0.55)` |
| `possible` | one hazard ruled out, the other not | amber `(0.96, 0.68, 0.20)` |
| `unknown` | neither hazard known | blue-grey `(0.55, 0.65, 0.92)` |

None of the colours equals either of the floor's greys. `label(cell, entry)` is the cell name followed by `W?`, `P?`, `G?` for each content that is `'maybe'` and `W!`, `P!`, `G!` for each that is `'yes'`; contents known absent give nothing, so the gold shows in the label only. `counts(knowledge, cells)` gives `visited`, `safe` (visited cells included), `maybe_pit`, `maybe_wumpus` and `gold_known` for the console.

`WumpusEnv.show_knowledge(knowledge)` paints the tiles and, in the GUI, adds the labels as debug text at `label_anchor(cell)` (near the cell's front-left corner, `LABEL_OFF = (-0.42, -0.37)`), white over a pit's dark shaft and black on a tile. A pit has no tile, so a thin frame (`PIT_RIM`, 0.06 of a cell wide, 2 mm thick) round its opening takes the colour. The frames are visual-only bodies made after all others and only in the GUI or with `paint=True`. Tiles are no percept: `perceive` reads the segmentation by body id, and the tests check that a rim changes none of the pixels the robot sees. Without the GUI and without `paint`, `show_knowledge` does nothing.

### The explore controller (`explore.py`)

`run_explore(env, max_steps=500, log=print, narrate=None)` needs an env with `cells()`, `adjacent()`, `robot_cell()`, `perceive()`, `move()` and `grab()`, and never reads `truth()`. Its knowledge comes from `perceive()` alone:

- a perceived cell is visited, and a visited cell is known free of both hazards;
- a visited cell without breeze makes its neighbours pit-free; without stench, wumpus-free;
- a cell is safe when it is visited or proven free of both.

The loop perceives at the start. On glitter it grabs (success if `held`, otherwise an `error`). Otherwise it searches breadth first, over visited or safe cells only, for the nearest unvisited cell it knows to be safe, moves along the path one cell at a time and perceives at the goal. `max_steps` counts perceive, move and grab calls and is checked before each move. It returns `{'outcome', 'reason'}`:

| Outcome | Reason |
|---------|--------|
| `success` | the gold is held |
| `death` | `pit` or `wumpus` |
| `stuck` | no safe unvisited cell is left |
| `step_limit` | `<max_steps> steps` |
| `error` | a failed perceive, move or grab, with the env's reason |

With `narrate` set the controller tells it what it knows before it plans (`thinking`) and the plan it made (`plan`); nothing it receives is read back. After every perceive it calls `env.show_knowledge` with its sets in the knowledge form, with the gold marked `'yes'` where it saw glitter.

---

## Incidents and Traces

### Drops and collisions (`incidents.py`, `env.py`)

Every episode record carries `drops`, `collisions`, `drop_detector`, `collision_detector`, `clean_success`, the three partial-success fields (below) and the list `incidents`. `WumpusEnv` detects and records the events and changes nothing: no detector alters an action, a pose or a simulation step (`tests/test_wumpus_incidents.py` plays the same episodes with the detectors on and off). `detect=False` leaves the counters `None`, and the record then says `not detected`, never a zero.

| Event | Counted when |
|-------|--------------|
| Drop | The bar was held by the grab's own test (both finger pads on it, the bar's centre more than 5 cm above the pedestal's top) and later fails that test: after the stow inside `grab`, or at the end of a later `move` or `grab`. A grasp whose lift fails never held the bar: it is a failed grab, not a drop. |
| Collision, arm | The arm touches a body (contact points within `CONTACT_M` = 0.5 mm, read after every simulation step). Touching the bar is meant during a grab and while the bar is held. |
| Collision, chassis | The chassis box enters the box of a fixed body or of the bar (box against box after every base step; the chassis has no collision shape). A held bar rides along and is left out. |
| Collision, bar | The bar, never held, has moved more than 3 mm (`DISTURB_M`) since the last check in an action other than a grab that touched it (its small shifts in such a grasp belong to the grasp), or lies more than 5 cm (`OFF_PEDESTAL_M`) below its rest height (counted once); checked at the end of every move and grab. |

Each event counts once per action and body, and what was touching at the start of an action is not new. Deaths stay deaths: the outcome records them, and they count as neither drop nor collision. An entry of `incidents` has `kind`, `how`, `body`, `body_cell`, `action`, `robot_cell` and `sim_step`.

`incidents.fields(success, drops, collisions)` builds the five fields and the three partial-success fields; `clean_success` is `False` for a failure, `None` when no detector ran, and otherwise `drops == 0 and collisions == 0`.

Partial success is the goal achieved with at least one drop or collision. `world.world_counts.partial_fields` builds it (it is the one place that does, for every task's records):

| Field | Meaning |
|-------|---------|
| `partial_success` | `True` for a success with at least one drop or collision, `False` for a failure or a success with both counts 0, `None` for a success whose counts were not detected and that has no counted event. |
| `partial_success_why` | The distinct words of the incidents, in the order they come: `held object dropped` for a drop, `arm hit an object` for an arm touch, `robot base hit an object` for a chassis entering a box (a word of this env only: the chassis moves here), `object knocked` for a bar moved or fallen without ever being held. The words `held object hit another object` cannot appear here, because the env reads the arm's contacts and the chassis box and not the held bar's contacts. |
| `partial_only_empty_hand_hit` | `None` unless the episode is a partial success. For a partial success: `False` with a drop or a base hit, otherwise `None` (not known), because an incident does not say whether the bar was in the hand when the arm touched a body. |

`record(env, success)` adds `incidents` and derives the words from them. `with_partial(rec)` derives the partial fields of an older record that lacks them, and `count_line(rows, label)` gives the batch count line ("partial success N of M" and which episodes). `line(rec)` formats `drops N, collisions N, clean success yes|no|not known, partial success yes (<words>)|no|not known` for console and report lines. The module imports no PyBullet.

### Traces (`trace.py`)

A trace is a list of steps `{'action': [name, cell, ...], 'obs': {'stench', 'breeze', 'glitter'} or None}`: the actions in execution order and the observation each `start` or `move` returned.

| Function | Behavior |
|----------|----------|
| `step(action, obs=None)` | One step; the action is a sequence or `'move p1-1 p1-2'`, lower-cased. |
| `percept_obs(world, cell)` | The observation the percept rule gives at a cell. For checks only. |
| `with_rule_obs(world, actions)` | A trace of actions with the percept rule's observations filled in (`start` and `move` sense at their last cell, `grab` senses nothing). |
| `first_divergence(a, b)` | `None` when the traces agree step for step (actions, observations, length); otherwise `{'k', 'field', 'a', 'b'}` for the first difference. A step whose `obs` is `None` on either side compares actions only. |
| `load(path)` | A trace from a JSON file (a list of steps, or `{'trace': [...]}`) or a text file with one action per line (`#` starts a comment). |

Two comparisons use it. The replay compares LW1's own execution with the robot's (`first_divergence(lw1_trace, robot_trace)` is `None` when the robot's observation equals LW1's sensed literals at every step). The batch run of the driver compares the trace of LW1 driving the robot with the trace of LW1 alone (`--expect`).

### Replay (`replay.py`)

`replay(env, expected)` executes the trace's actions on the robot through `lw1_exec.execute`, one after the other. It returns `status` (`ok`, `dead` or `fail`), `why`, one record per executed action, `mismatches` (the steps whose observation differs from the trace's), `divergence`, `robot_trace` and `wall_s`. It stops at the first death or failure; a differing observation does not stop it. `passed(result)` holds when the status is `ok` and the divergence is `None`.

`batch(size, blocks, traces, out_dir, bench, vis)` replays, for each of LW1's hidden blocks, the trace LW1 alone produced for that block on a world built from the block (`p<NN>-1f/broken-hidden/h<kkk>.pddl` under the LW1 benchmark directory `bench`). A block with no trace, or an empty trace (LW1 made no move), fails without a replay and gets a short row (`block`, `passed`, `why`). It writes one `gw2_p<NN>_h<kkk>.json` per replayed block and a `gw2_p<NN>_summary.json` with every block's row; the row of every replayed block carries the incident fields of `incidents.record` (partial-success fields included), with a pass as the success, and the printed summary ends with the `count_line` of the blocks.

```
python wumpus/replay.py --size 5 --hidden "(:hidden (wumpus-at p3-3) ...)" --trace t.json --out replay.json [--rule-obs] [--vis 1]
python wumpus/replay.py --size 5 --batch-traces traces.json --blocks 1-10 --out-dir DIR
```

| Flag | Default | Meaning |
|------|---------|---------|
| `--size` | `5` | Board size. |
| `--seed` | `0` | Random world seed, or the block index for `--hidden-file`. |
| `--hidden` | none | One LW1 hidden block. |
| `--hidden-file` | none | A file of LW1 instances; `--seed` picks the block. Without `--hidden` and `--hidden-file`, a random world of `--seed` is used. |
| `--trace` | none | JSON trace or a text file of actions; required unless `--batch-traces`. |
| `--rule-obs` | off | Fill the trace's observations from the percept rule. |
| `--out` | none | Write the record as JSON. |
| `--vis` | `0` | `1` opens the GUI. |
| `--batch-traces`, `--blocks`, `--out-dir` | none, `1`, none | The batch form: a traces JSON keyed `h<kkk>.txt`, blocks as `1-10` or `1,4`, and the output directory (required). |

The exit code is 0 when everything passed, otherwise 1.

---

## Narration and Console Output

A Wumpus run on the curated console (`--log-level smart`, the default) is told in the robot's own first-person voice, with a drawing beside each action line. Three modules do this, and none of them feeds a decision.

### `narrate.py`

`narrate.py` is the event API a controller calls. Every event function writes its ledger rows through `run_logger` (the table names them), so the ledger and the console see the same events; without an open `RunLogger` (a unit test, a script) every call is a no-op, and without the curated console the rows are still written.

| Function | Ledger row | Meaning |
|----------|-----------|---------|
| `begin(size, seed, controller, source, start, wumpuses, pits, pace, gui)` | `wumpus_mission` | The run starts. Registers `console_words.WumpusTask` with `console_ui.set_task`. `pace` defaults to 1.0 s with the GUI and 0.0 without. |
| `thinking(plan_no, visited, safe, maybe_pit, maybe_wumpus, gold_known, cells)` | `wumpus_think` | The robot starts thinking and says what it knows. |
| `plan(actions, plan_time_s, plan_no, goal)` | `plan` | A plan as `(name, arg)` pairs in our names (`move`, `perceive`, `grab`); `None` means no plan was found. |
| `action_begin(action, *args)` / `action_end(ok, why, dead, wall_s)` | `step`, `wumpus_action_result`, `step_end` | An action starts and ends (`ok`, `action_failed` or `dead`). |
| `percept(cell, stench, breeze, glitter)` | `wumpus_percept` | What was perceived, called before the perceive action ends. |
| `outcome(outcome, reason, cell, visited, held)` | `wumpus_result` | The run ends; closes the console's story with its verdict. |
| `episode_files(where, seed, outcome, actions)` | `wumpus_files` | The closing line with where the episode files are. |
| `paced_s()`, `pace_s()` | | Seconds the presentation pace has held the run, and the pace itself. |

`NarratedEnv(env)` wraps anything with `move`, `perceive` and `grab` and makes the action and percept calls for it; every other attribute passes through. A controller that only talks to the env then calls `thinking` and `plan` and nothing else. The runner puts it outermost, so an action's rows (and its drawing) open before the logging wrapper's record and close after it.

### `console_words.py`

`WumpusTask(pace)` phrases the rows for `console_ui`. The robot announces `Moving to <cell>`, `Looking around <cell>` and `Grabbing the gold`; a plan becomes one sentence (`plan_sentence`: consecutive moves are one phrase, plans longer than eight phrases are cut after seven); a perceive tells `I smell the wumpus`, `I feel a breeze`, `Something glitters here` or `All quiet: no breeze, no stench, no glitter`; the thinking block says how many cells have been visited and are known safe and how many may still hold a pit or the wumpus. The verdict is `I am holding the gold`, or the death, stuck, step-limit or error sentence; `speech` rewrites `p3-4` as `cell 3 4` for the voice.

| Action | Drawing | Sound |
|--------|---------|-------|
| `move` | `drive` | |
| `perceive` | `look_down`, then `stench`, `breeze` or `glitter` for what was found | `warn` for breeze and stench, `found` for glitter |
| `grab` | `grab` | `gold` when the gold is held |
| a move into a pit | `fall` | `death` |
| a move into the wumpus | `wumpus` | `death` |

The thinking and start-up drawings are the shared `think` and `startup` ones. The sprites are the eight text files `breeze`, `drive`, `fall`, `glitter`, `grab`, `look_down`, `stench` and `wumpus` in `tools/sprites/`, in the format of `tools/sprite_tool.py` (a key, a width, a frame period in milliseconds, a ping-pong flag, a note, and frames of five glyph rows and five colour rows each); `sprite_tool.py assemble` turns the directory into the `console_art` module.

**Pace.** The env is fast (a move takes about 0.02 s headless and 0.2 s in the GUI) and the console (`ConsoleScreen`) draws an activity only when it lasts 0.3 s (`SHOW_AFTER_S` in `console/console_screen.py`), so without a pause no drawing would be seen. `pace` is the least time an action's drawing stays on screen. It is a presentation pause on a terminal that can animate, never in a captured console, and it is counted in `WumpusTask.paced` so that wall times can be corrected (`narrate.paced_s()`; the record's `wall.paced_s`).

### `narrate_demo.py`

`narrate_demo.py` plays an episode on the console without PyBullet. `StandInEnv` has the env's calls and result dicts, answered from the world's own percept rules, and a small explorer (the logic of `explore.py` with the narrate calls) plays it. It is how the words, drawings and pace are looked at without a simulator, and the fixture of `tests/test_wumpus_narrate.py`.

```
python wumpus/narrate_demo.py --size 5 --seed 3 [--pace 0.5] [--emulate] [--die pit|wumpus]
```

| Flag | Default | Meaning |
|------|---------|---------|
| `--size`, `--seed` | `5`, `0` | The random world. |
| `--pace` | `0.0` | The presentation pace in seconds. |
| `--emulate` | off | Sleep about as long as the real env's actions take (move 0.02 s, perceive 0.12 s, grab 1.3 s). |
| `--die` | none | After the first look, walk straight to a pit or the wumpus, to show the death words and drawings. |
| `--log-level`, `--log-dir` | `smart`, `logs` | As in the runner. |

---

## The Painter

The painter shows the robot's knowledge on the floor: `show_knowledge` colours the tiles and (in the GUI) writes the labels, as described under **The knowledge form**. `run wumpus` shows it in the GUI. To look at it without a window, `--paint-frames DIR` builds a `PaintedEnv` (`paint_render.py`), a `WumpusEnv` with `paint=True` that paints the tiles with the same call in `DIRECT` mode and writes a picture after every knowledge update.

| Part | Behavior |
|------|----------|
| View | The board from the GUI camera's viewpoint (`camera`): aimed at the grid centre, distance `1.5 N s + 2`, yaw 0, pitch -60, rendered with the tiny renderer at 1600 x 1200 pixels through a lens of our own (`FOV` 50 degrees vertical). The GUI's own lens and window size are not known off screen, so the GUI frames the board differently, by a zoom. |
| Labels | Each cell's label is drawn at the GUI's anchor on a light box with a thin outline, in the largest font (17 down to 11 px) whose box fits 72 % of a cell's width there. |
| Frame | A title (the controller, size and seed, then actions so far, the robot's cell and the counts) in a white strip over the top of the picture; the colour legend and a line that explains the labels in a 110 px band under the board. |
| Files | `DIR/frame_NNN.png` for each knowledge update and `DIR/frames.json`: the actions so far, the robot's cell, the counts, each cell's tile state and label, and `render_s`. |
| Folder | `DIR` must be new or hold no `frame_*.png` or `frames.json`; a `PaintedEnv` raises `ValueError` otherwise, so a folder never mixes two episodes. |

The pictures are made between the controller's calls and nothing in them is read back, and the tiles are no percept, so an episode makes the same moves as without `--paint-frames`. Its times are not the same: the wall times and LW1's plan times (a belief painted while LW1 plans) include the rendering. `render_s` (per frame, in `frames.json`, and in the episode record under `paint_frames`) is the time spent painting, rendering and saving. `n_actions` counts the controller's perceive, move and grab calls once each; the perceive inside a `grab` is not counted separately. The font is DejaVu Sans from a fixed system path, with PIL's default font as the fallback.

---

## The LW1 Path

LW1 is an existing planner that tracks what it knows as K-literals and plans with sensing; the package does not contain it. The path has three parts: the problem LW1 is given (`lw1_problem.py`), the mapping of LW1's actions onto the robot (`lw1_exec.py`), and the driver that runs LW1 as a subprocess and answers it (`lw1_driver.py`). LW1 chooses actions; the robot executes them and reports what its camera saw; LW1's sensed literals come from that report and LW1 never reads a hidden state.

### The problem file (`lw1_problem.py`)

`write_problem(registry, start, hidden=(), name=None, domain='wumpus')` writes an LW1 problem from the env's cell registry alone:

- objects: the cell boxels in LW1's order (`p1-1`, `p1-2`, ...), typed `pos`;
- `(adj p q)` for each pair of neighbouring boxels in both directions, in the order of LW1's own listing (for cell `p<i>-<j>`: the pair with `p<i>-<j+1>`, then the pair with `p<i+1>-<j>`), from the boxels' x and y neighbour ids;
- init: `(need-start)`, `(not (wumpus-at s))`, `(not (pit-at s))`, `(at s)` and `(alive)` for the start cell `s`;
- goal: `(got-the-treasure)`;
- a `(:hidden ...)` block when given.

Nothing here reads the world's hidden state. `parse(text)` reads a problem file into `{'name', 'domain', 'objects', 'init', 'goal', 'hidden'}` and `compare(ours, theirs, hidden=False)` lists the differences between two problem files fact for fact (order and case ignored); the tests use it to check the written problem against the form of LW1's own listing, built in the test.

### Actions on the robot (`lw1_exec.py`)

LW1's domain has three actions: `start ?j` (sense at the start cell), `move ?i ?j` (drive from `i` to the adjacent cell `j`, then sense at `j`) and `grab ?i`. `parse_action` reads `(move p1-1 p1-2)`, `move p1-1 p1-2`, FF's `MOVE P1-1 P1-2` and LW1's ground name `move_p1-1_p1-2`.

`execute(env, action)` runs one action and returns `action`, `status`, `why`, `cell`, `obs`, `dead`, `held` and `raw` (the env's own results):

| Action | What the robot does |
|--------|---------------------|
| `start c` | `perceive` at `c`. |
| `move a b` | `env.move(b)`, then `perceive`; the robot must be at `a`, and must stand in `b` afterwards. |
| `grab c` | `env.grab()`; it counts only if the bar is verified held. |

`obs` (stench, breeze, glitter as booleans, `start` and `move` only) comes from the camera and perception, never from the world's hidden state. `status` is `ok`, `dead` (a move into a pit or a wumpus cell: the world's verdict) or `fail`: the robot is not where LW1 believes it is, a drive stopped short, perception was ambiguous, or the grab did not verify. A `fail` ends the episode as an error. `protocol_lines(result)` turns a result into the driver's answer to LW1: `OBS <var> <cell> <0|1>` lines and `END`, or `DEAD pit|wumpus`, or `FAIL <why>`.

### The driver (`lw1_driver.py`)

`run_lw1(env, max_steps=500, log=print, lw1=LW1_EXT, ff=FF_DIR, bench=BENCH, domain='d2', max_time=10800, runs_dir=RUNS, options=OPTIONS, decoy=DECOY, narrate=None)` runs one episode. The env it takes is the interface without `truth()`: `world_size`, `cells`, `registry`, `robot_cell`, `move`, `perceive`, `grab`, `show_knowledge`.

LW1 is a patched build with the option `lw1:external-observations`: each original action it executes is written to a pipe as an `EXEC` line instead of being simulated against the hidden state, and the sensed literals are read back from a second pipe. The patched LW1 build and FF are not part of this repository; the paths of the LW1 binary (`LW1_EXT`), of FF v2.3 (`FF_DIR`), of LW1's benchmark directory (`BENCH`) and of the run folders (`RUNS`) are constants at the top of `lw1_driver.py`, and `AVAILABLE` is true when the LW1 binary exists and is executable. The runner refuses `--controller lw1` otherwise.

Steps of `run_lw1`:

1. Create a run folder `<runs_dir>/<NN>x<NN>_<timestamp>_<pid>` and write `problem.pddl` from the registry (`write_problem`, start = the robot's cell). If the benchmark directory has LW1's own `p.pddl` for the size, `compare` records the difference as `problem_diff`.
2. Write `hidden.pddl` with a decoy block: the gold in the start cell, which none of LW1's instances has, and no hazards. A leak of the hidden state into LW1's choices would show as a divergence from LW1 alone.
3. Make two named pipes in the run folder and start LW1 as a subprocess with `--max-time`, `--planner-path`, `--tmpfile-path`, `--options=lw1:strict,lw1:external-observations,solver:print:sensed-literals`, the domain `<bench>/p<NN>-1f/<domain>.pddl`, the problem and the hidden file; the pipes are named in the environment variables `LW1_EXEC_FIFO` and `LW1_OBS_FIFO`. Named pipes make this path Linux only.
4. Serve LW1 until it ends, reading its stdout and the exec pipe with `select`. A wall time over `max_time + 300` s kills the subprocess.

The protocol, one line each:

| Direction | Line | Meaning |
|-----------|------|---------|
| LW1 to driver | `PLAN a1;a2;...` | After each planner call; recorded and narrated, no answer. |
| LW1 to driver | `EXEC <action>` | An original action (`start`, `move`, `grab`); the robot executes it and the driver answers. |
| LW1 to driver | `BELIEF <state>` | LW1's K-literals after inference; painted. |
| driver to LW1 | `OBS <var> <cell> <0|1> ... END`, `DEAD <why>` or `FAIL <why>` | The answer to an `EXEC`. |

LW1's stdout is read as well: a line `calling ff (n=k, ...)` opens a thinking block on the console, and the final `stats:` line is parsed into the record (`parse_stdout`). The driver's `knowledge(belief, cells, visited)` turns the K-literals (`K_wumpus-at_<cell>`, `K_not_pit-at_<cell>`, and so on) into the knowledge form of `knowledge.py`: `K x-at` is `'yes'`, `K not x-at` is `'no'`, neither is `'maybe'`; `show_knowledge` paints it and the thinking block shows its counts. `our_calls(actions)` maps LW1's actions to the env calls the console numbers (`start p` is a perceive, `move p q` a move and a perceive, `grab p` a grab).

`classify(steps, exit_code, parsed)` decides the outcome. A dead step gives `death`; any other failed step gives `error`; an exit code 0, a plan size of at least 0, no `unable to solve problem` line and a last action that is a verified grab give `success`; LW1 reporting no solution or a time or limit stop gives `stuck`, and so does a kill for wall time over `max_time + 300` s; the step limit (`max_steps`) gives `step_limit`; everything else is an `error` with LW1's own message. The return value holds `outcome`, `reason`, `trace`, `steps`, `plans` and an `lw1` dict (exit code, stats, run folder, command, `problem_diff`, wall time).

### Batch runs of LW1's own instances

`python wumpus/lw1_driver.py --size 5 --blocks 1-10 --out-dir DIR [--expect traces.json]` runs the robot on LW1's own hidden blocks (`broken-hidden/h<kkk>.pddl` of the benchmark directory), one episode per block, with the observations compared against the percept rule after the run (`percepts_wrong` lists the steps whose observation differs from `trace.percept_obs`) and, with `--expect`, the comparison with LW1's trace alone (`first_divergence`). It writes `p<NN>_h<kkk>.json` per block (the incident and partial-success fields of `incidents.record` are in the row) and `p<NN>_summary.json`, prints a closing line with the successes, the clean successes and the `count_line` of partial successes, and exits 0 only when every episode is a success.

| Flag | Default | Meaning |
|------|---------|---------|
| `--size` | `5` | Board size. |
| `--blocks` | `1` | Blocks as `1-10` or `1,4`. |
| `--domain` | `d2` | LW1's domain file. |
| `--out-dir` | required | Output directory. |
| `--expect` | none | Traces JSON for this size and domain. |
| `--max-steps` | `500` | Action limit. |
| `--max-time` | `10800` | LW1's own time limit in seconds. |
| `--vis` | `0` | `1` opens the GUI. |

---

## Our Planner on the Wumpus World

`wumpus/sb_driver.py` runs our determinise-and-replan loop on a Wumpus env. It belongs to our planner, not to LW1: the domain is the pipeline's M8 domain of [PDDL Domain Reference](PDDL_Domain_Reference) with the percept rules of the Wumpus world added, the solver call is the one of [Planning System](Planning_System), and the belief is the pipeline's `BeliefState` (per region unknown, `not_here` or found, about the gold only). No PDDLStream stream is declared: the motions and the pick configurations are static init facts. The grid runner `run_wumpus.py` has no flag for it; the continuous runs of **The Continuous Wumpus** use it.

### The domains (`sb_domain.py`)

`sb_domain.ARMS` are four domains, `k0`, `k0c`, `k1` and `k1d` (the code calls them arms; they differ in the domain text and in the init facts that text reads; the `arm` argument of `run_sb` and `InitWriter` selects one). `k0` is the pipeline's generated M8 domain `pddl/domain_pddlstream_m8.pddl`, byte for byte, read through `m8_domain.domain_file(True)`, which refuses a stale file. It is the sense-and-observe domain the look domains are generated from; a `run boxels` run loads a look domain, not this file. The other three are that text plus a declared change, made by anchored edits (every anchor must occur once); the generated files `pddl/domain_wumpus_k0c.pddl`, `pddl/domain_wumpus_k1.pddl` and `pddl/domain_wumpus_k1d.pddl` are committed, and `domain_text` refuses a committed file that differs from what the generator makes.

| Domain | Change to the M8 domain |
|--------|-------------------------|
| `k0` | None. `move` has no precondition on the destination, so a move into an unknown boxel is allowed. |
| `k0c` | `move` also needs `(is_free_space ?b)`: only a boxel whose emptiness was observed may be entered. |
| `k1` | The percept rules: a static `adj`, per perceived place `no_breeze` and `no_stench`, and three derived predicates in the style of `blocks_view`: `cleared_pit(b)` (b was perceived, or a neighbour showed no breeze), `cleared_wumpus(b)` (b was perceived, or a neighbour showed no stench) and `safe(b)` (both). `move` needs `(safe ?b)`. |
| `k1d` | `k1` plus `declared_no_pit` and `declared_no_wumpus`: the places where the problem rules out a pit or a wumpus (on the diagonal board every place for pits, and every place that is no candidate for the wumpus). Each clears its place in the derived rules. There is no rule for "exactly one wumpus per pair". |

`python wumpus/sb_domain.py write` regenerates the three files and `python wumpus/sb_domain.py check` exits 1 when a committed file is stale.

### The init (`sb_problem.py`)

`InitWriter(cells, adj_pairs, arm, near_pairs=None)` writes the facts the domain reads, for a set of places. Per place: `Boxel`, a configuration `q_<place>` with `config_for_boxel` and `sense_view` (a place is sensed only from its own configuration), `boxel_fits` and `kin_solution` for the gold, and `is_shadow` or `is_free_space` from the registry's boxel type. Per ordered adjacent pair: a trajectory and the `motion` fact. For the target: `Obj gold`, `Grasp g0`, `valid_grasp`, `clear`, `on_table`, and `obj_at_boxel_KIF gold <place>` for every place known empty of the gold. For the robot: `at_config` and `handempty`. For `k1` and `k1d`: `adj` and the `no_breeze` and `no_stench` facts of the perceived places; for `k1d` the declared facts. With `near_pairs` (the continuous worlds) the `adj` facts come from them (a reading in `c` tells about `b`) and the motions from `adj_pairs`; on the grid both are the cell adjacency. No world, hazard or ground truth enters the module.

### The driver (`sb_driver.py`)

`run_sb(env, max_steps=500, log=print, narrate=None, arm='k0', seed=0, source='hidden', max_time=600, plan_max_time=60, observer=None, declared=None, near=None)` (`observer`, if given, is told of every planner input and output and never feeds a decision):

1. The env is wrapped so that only `cells`, `adjacent`, `robot_cell`, `perceive`, `move`, `grab`, `registry` and `show_knowledge` can be reached; any other attribute raises. `declared` goes with `k1d` and with no other arm.
2. Each round writes the init (the facts shuffled with a private generator seeded from arm, source, size and seed, so that a grid run and a robot run of the same instance make the same plans) and calls the planner once (`solve_plan`: PDDLStream's `adaptive` algorithm with planner `ff-astar2`).
3. The plan is optimistic: it assumes the gold is in the place that is sensed. It is executed action by action: `move` calls `env.move`, `sense` calls `env.perceive` and tells the belief whether the gold is there (a refuted optimistic outcome stops the plan and the loop replans), `pick` calls `env.grab`.
4. Nothing edits a plan between the planner and the executor.

The result is `{'outcome', 'reason', 'sb'}` with outcome `success`, `death`, `stuck` (no unknown place left, no plan, or the episode time limit), `step_limit` or `error`; `sb` holds the plans, the trace and the percept and belief logs. `knowledge_dict` turns the percepts into the knowledge form of `knowledge.py` for the painter: perceived places are `no` for both hazards, `k1` adds the neighbours of a perceived place that felt no breeze or no stench, `k1d` adds the declared places, and a hazard is never `yes`, because no domain ever concludes that one is present. The display is output only.

---

## The Continuous Wumpus

In the continuous worlds the robot is not bound to cells, and there is no Panda. The robot is a body that moves in straight lines to any real point of the board and may stop anywhere, and what it senses is a function of where it stands. Lengths are in cells (the diagonal board) or in box sides (the classic board). Two worlds exist, and `run_wumpus.py --continuous` starts both:

| World | Module | What it is |
|-------|--------|------------|
| Diagonal | `plane.py` | LW1's diagonal Wumpus benchmark on a plane: pairs of candidate squares beside the diagonal, one wumpus per pair, no pits. |
| Classic | `plane_classic.py` | The classic Wumpus on a plane: one wumpus, one pit and one gold as boxes at real positions, no cells. |

None of these modules reads the hidden world in a place where the robot or a planner could see it. The robot's side is the `FogMap` (diagonal) or the `Knowledge` (classic), which are filled from percepts only.

### The diagonal board (`plane.py`)

`PlaneWorld(n, state, stench_rule='edge', body_radius=0.2, stench_radius=1.0)` is an `n` x `n` board (n at least 3) of unit squares `p<i>-<j>`, 1-based; cell `p<i>-<j>` is the square x in `[i-1, i]`, y in `[j-1, j]`. The robot starts at the centre of `p1-1` and the gold lies at the centre of `p<n>-<n>`. There are `n-2` pairs beside the diagonal, pair k being `{p<k+1>-<k+2>, p<k+2>-<k+1>}`, and exactly one wumpus per pair, no pits. State `s` (1 to 2^(n-2)) is the s-th hidden block of LW1's `p<NN>d` benchmark: the bits of `s-1` choose the side per pair, pair 1 the highest bit, 0 for the first square and 1 for the second.

| Rule | Behavior |
|------|----------|
| Stench, `edge` (default) | A point smells when it lies in a (closed) unit square that shares an edge with a wumpus square: LW1's rule carried to the plane. |
| Stench, `radius` | A point smells when it is within `stench_radius` of a wumpus square. |
| Stench, `box` | A point smells when a wumpus square reaches into the square box of half side `stench_radius` around the robot. |
| Death | The body is a disc of radius `body_radius`; touching a wumpus square kills. |
| Gold | The robot sees the gold when it lies in the sensing window; it can grab it when its centre is inside the gold's square. |
| Window | The area the robot senses around itself: a square of half side `sense_half` (1.0 cell by default) or a circle of that radius; 0 senses only the ground under the robot. |

The robot never sees a wumpus square, it only smells. `Episode(world, window, sense_half, step, tile, on_step)` is one robot on one world: `move_to(x, y)` drives in straight steps of `step` cells (0.025 by default; it must not exceed the body radius, so a step cannot carry the body past a corner between two checks) and senses after every step, the first step at which the body touches a wumpus square ends the episode there; `move_by` is the key drive, stopped at the board's edge; `grab` succeeds when the gold is in reach. `on_step(episode, percept)` is called after every percept.

`FogMap` is what the robot has sensed, on a display raster of tiles (`display_tile(n)`: five tiles per cell up to 8x8, three up to 13x13, then one; the aim is at most 40 tiles a side). A tile counts as seen only when a window covered it in full (kept on a finer raster, so that two windows that each cover half of a tile reveal it together). `smell` keeps per tile the latest reading taken while the robot's centre stood on it. The raster is a drawing detail and not a model of the boxels a planner uses.

### Boxels and places of the diagonal board

Two modules make a planner's places from what the problem declares (the board's size, the two candidate squares of every pair, "every other square holds no wumpus") and never from the hidden state.

**`plane_boxels.py`** works with the stench rule `edge` only (`PlaneBoxelEnv` raises otherwise). `Partition(n, merge=True)` cuts the board into boxels of three kinds: `candidate` (one of a pair's two squares), `smell` (another unit square with a non-empty smell signature, the candidate squares that share an edge with it) and `quiet` (a rectangle of unit squares with an empty signature, merged greedily in row-major order into maximal rectangles). A unit boxel keeps its cell's name; a merged one is named `f<i>-<j>x<i2>-<j2>` after its two corner cells. With `merge=False` every unit square is its own boxel. `declared()` gives the facts the problem rules out: no pit anywhere and no wumpus in a boxel that is no candidate. `PlaneBoxelEnv(episode, partition)` gives a controller the interface of the grid env (`cells`, `adjacent`, `robot_cell`, `perceive`, `move`, `grab`, `registry`): a move from boxel A to the adjacent boxel B drives to the point 0.5 cell inside A in front of the middle of the shared segment, straight through that middle to the point 0.5 cell inside B, which becomes the robot's stand point in B. Every point of that path keeps 0.5 cell or more from everything outside A and B. A perceive returns the stench of the episode's latest percept and a glitter when the gold seen in the window lies in the robot's boxel; the registry reports a boxel as `shadow` until it was perceived in, then `free_space`.

**`plane_spots.py`** is for a free robot with a smell box of half side `half` (the rule `box`; `PlaneSpotEnv` checks that the world has the same). `Spots(n, half, body)` makes places: `candidate` (a pair's square), `sense` (a box of ground in which the smell box reaches the same set of candidate squares at every point, found by cutting the ground along the lines where a candidate enters or leaves the smell box and merging neighbours with equal reach; ground that reaches no candidate is no place), `start` and `gold`. A move between two places on declared-free ground is the shortest path of straight lines round the candidate squares (a visibility graph); into or out of a candidate square it is a straight line from or to a place that sees its centre. A move is one planner action whatever its length. `near` lists the pairs `(place, candidate)` where a reading in the place tells about the candidate.

**`plane_lw1.py`** runs LW1 over either: `run_lw1(env, part, max_steps=500, max_time=120, decoy_side=0)` writes LW1's diagonal domain with the places as constants and one variable per pair naming the pair's two candidates, writes the problem (the `adj` facts, `need-start`, the start, the gold's place, and `(not (wumpus-at b))` for every place that is no candidate; over the places of `plane_spots.py` the sensing models read a static `near` in place of `adj`, and the problem adds the `near` facts of `Spots.near`, while the moves stay on `adj`), and starts the patched LW1 with a decoy hidden block (the wumpus in the first or second square of every pair, whatever the state). The pipe loop is that of **The driver** under **The LW1 Path**, and the outcome rules are `lw1_driver.classify`. A wall time over `max_time + 60` s kills LW1 and gives `stuck`.

### The classic world (`plane_classic.py`)

`ClassicWorld(n, wumpus, pit, gold, half=1.0)` is a board of real coordinates with one wumpus, one pit and one gold (as in every state of LW1's classic benchmark), each a square box of side `SIDE` = 1 standing still at a real position. A world may hold lists of wumpuses and pits instead; no two hazard boxes overlap. The robot is a box of the same size, starts at (0.5, 0.5), and drives straight to any point. It senses only where it stands (`ClassicEpisode` is made with a window of half side 0): around the wumpus lies a square stench box reaching `half` past the wumpus box's edge and around the pit a breeze box the same way, and the robot smells or feels when its centre is inside one. It never sees the wumpus or the pit. In the box metric `d(a, b) = max(|ax-bx|, |ay-by|)`:

| Event | Rule |
|-------|------|
| Stench at p | `d(p, wumpus) <= reach` with `reach = half + hazard/2`. The same for the breeze and the pit. |
| Death at p | `d(p, hazard) < contact` with `contact = (SIDE + hazard)/2`: the robot's box overlaps the wumpus box or the pit box. |
| Grab at p | `d(p, gold) < SIDE`: the robot's box overlaps the gold's. This is the only way to find the gold (`--gold touch`). |

A world is refused when its start is not safe, when a box is not on the board, or when two hazard boxes overlap. Three module switches, set before a world is built, change the setup: `HAZARD` (the side of the wumpus and pit boxes, `--hazard-side`; default `SIDE`), `BREEZE` (the pit gives a breeze or says nothing, `--breeze on|off`) and `WALLS` (rectangles no box may overlap, known to the robot).

Worlds come from `ClassicWorld.from_lw1_state(n, k, half)`, which reads hidden state `k` of LW1's `p<NN>-1f` benchmark (its wumpus, pit and gold cells) and carries it to the plane: the cells are `CELL` = 2 wide (the board is `CELL * n` a side) and each box sits at its cell's centre plus a seeded real offset of up to `(CELL - SIDE)/2`, so it never leaves its cell; from `ClassicWorld.random(n, seed, half)`; or from `maze_world(name)`, a walled world of `MAZES`: `sketch` (a corridor 4 wide and 5 high, the wumpus in the middle, the gold at the top right, the pit in a closed pocket that is never felt), `wall10` (a row of real wall across a board of 10 with one gap 4 wide, the wumpus in the gap) and `corner10` (an L of real wall round the gold corner of a board of 10 with one gap 4 wide). The benchmark directory is the constant `BENCH` at the top of the module.

`ClassicEnv(episode, gold='touch')` is the robot as a controller drives it: `perceive` returns `ok`, `x`, `y`, `stench`, `breeze` (`None` when `BREEZE` is off), `gold` (`None` under `touch`) and `gold_in_reach`; `move_to(x, y)` returns `ok`, `dead` (`wumpus` or `pit`) and `why`; `grab`. `Blind(env)` hands an arm only `pose`, `perceive`, `move_to` and `grab`, so nothing of the hidden world can be reached through it. A drive whose straight line meets a wall is refused before it starts.

### What the classic robot knows (`Knowledge`)

`Knowledge(n, half, rule)` holds the readings (each a real point with its stench and breeze bits) and where the gold was seen, and decides which ground is safe to stand on. It is told the board, the walls and that the start is safe. The rule is one of:

| Rule | A point q is clear of a hazard when |
|------|-------------------------------------|
| `one-step` | A quiet reading (no stench for the wumpus, no breeze for the pit) lies within `keep = reach - contact` of q, or the robot stood on q. With boxes of 1 and the stench 1 past the edge, `keep` is 0.5. |
| `cover` | No count is told: a hazard centre is allowed only outside every quiet reading's reach box and outside the robot's own past boxes, and q is clear when no allowed centre is within `contact` of q. |
| `exact` | One wumpus and one pit are told: as `cover`, and the centre also lies in every positive reading's reach box. |
| `none` | Every point counts as safe (LW1 alone keeps its readings in a `Knowledge` of this rule). |

`safe(q)` and `safe_line(a, b)` (every point of a straight drive; exact for `one-step`, sampled every 0.05 for `cover` and `exact`) apply the rule, the board and the walls. `frontier(near, cap=16)` offers real points worth a reading: eight rim points around every reading (a seeded real angle and distance per reading, nothing on a lattice) and, behind them, gap points (centres of pieces of ground that no reading covers yet), each safe by the rule and not within `space` of a reading or of each other (`space` is `SIDE`, or 0.75 `keep` when that is smaller: 0.375 for boxes of 1 and the stench 1 past the edge). `places_now(know, here)` makes the places a planner may name: `visited` (a reading was taken there) and `frontier`, and the drives between places no farther apart than `keep + 0.05`. In gold mode `box`, which `ClassicEnv` still takes and the runner and the eval refuse, a third kind `gold` exists once the gold was seen and is safe to stand on, joined to places up to 1.3 away. `feasible(bit)` gives where the one hazard's centre can still be. `predict(world, rule)` is a walk without a planner that reads, goes to the nearest offered point and reads again until the gold can be grabbed or nothing is offered; it also audits a rule: a point it calls safe must never kill.

### The arms (`plane_classic_arms.py`)

Every arm gets the env behind `Blind` and the same episode limits: `MAX_READINGS` = 2000 readings and 1800 s. `ours` and `lw1` also share the maker of places (`places_now`) and its cap: `CAP` = 16 frontier places per planner call, then all of them before the arm is called stuck. One planner call of `ours` and `oursg`, and one LW1 run of `lw1`, may take 300 s (`PLAN_MAX_TIME`); `lw1a` and `lw1p` are one LW1 process for the whole episode, under the episode's limit. What differs besides is the planner and what it may conclude. The outcome is `success`, `death`, `stuck`, `step_limit`, `time_limit` or `error`.

| Arm | What it is |
|-----|------------|
| `ours` | Our determinise-and-replan loop (`run_ours`) with the `k1` domain. The init is written by `sb_problem.InitWriter`: a visited place is free space, a frontier place a shadow to sense, `adj c b` says that a reading at `c` tells about a robot standing at `b` (within `keep` of `c`), and the motions are the straight drives that are safe by the one-step rule. The planner's derived `safe` decides where it may go. The optimistic outcome of a sense is "the gold is here", and a reading that refutes it ends the plan. |
| `oursg` | The same loop on a fixed grid (`grid=True`): every point of LW1 alone's grid is a place in every planner call, with no cap and no filter, and `k1`'s `safe` decides which of them the robot may enter. Drives run between grid neighbours in four directions and are not checked against the hazards. Points whose robot box meets a wall, and drives through a wall, are left out. |
| `lw1` | Places made like those of `ours` plus LW1 (`run_lw1`): a fresh, fully ground LW1 problem at every replan, one multi-valued variable per hazard, told exactly one wumpus and one pit (model `position`, whose offered points are those of the rule `exact`); drives are offered unchecked and LW1 itself decides from its belief which it may make. `run_lw1` also has a model `count` for a world with several wumpuses (`model='count'`, `told=N`): the same pieces of ground as yes/no values, LW1 told "at most N wumpuses" through the counter clauses of `lw1_count.py` (the pits are not counted), and every rim point offered (rule `none`). The runner and `plane_eval.py` do not pass it: their runs have the model `position`. LW1's inference is `up` (unit resolution, its default) or `ac3` (`lw1:inference:ac3` with groups LW1 makes itself), chosen by `--lw1-inference`. |
| `lw1a` | LW1 alone (`run_lw1_alone`, model `points`): no places of ours, one LW1 process per episode on LW1's classic Wumpus written ground for fixed points `alone_pitch` apart (0.5 for boxes of 1 and the stench 1 past the edge), with the smell reach and the death squares exact on the squares between the points, a yes/no variable per square for the wumpus and for the pit, no count, and told only that the start is safe. The places and the reach are ours, not those of the published files. |
| `lw1p` | LW1 alone as published (model `published`): its own `d2.pddl` and `p.pddl` of `p<NN>-1f` unchanged, the places the `n` x `n` unit cells. Its model (a stench means a wumpus in one of the four next cells) is the grid's and not this world's. It needs cells of width 1 and refuses a world whose `CELL` is not 1. `CELL` is 2 in the code, so `lw1p` refuses every run (outcome `error` in the runner, a `crash` row in the eval) until the constant is set to 1. |

LW1 runs as the patched binary with external observations, as in **The LW1 Path**; the binaries and the benchmark are not part of the repository.

### The view and the console

`plane_view.PlaneView(n, tile, body_radius, gui, truth, window_frame)` draws the robot's knowledge in PyBullet (no physics, nothing is stepped) and nothing else: the fog map's tiles (fog, seen before, in the window now, stench sensed), the robot as a cylinder, the gold once it was seen, a death mark, and the walls. For the classic world `show_knowledge(know)` draws the knowledge boxels as 3-D boxes that do not overlap: blue for ground known safe by the one-step test (within `keep` of a reading without stench and of one without breeze), yellow for where the wumpus' centre can still be, cyan for the pit's, each once that smell was sensed; `--boxels readings` draws one flat frame per reading instead; the boxels change smoothly over `--morph` seconds in the GUI. The hidden world reaches the view only as `truth`, passed with `--show-truth`: the wumpus squares, the pit squares and the gold inside magenta frames, a colour used for nothing else, and in the classic world the stench box round each wumpus as an orange frame. Without `truth` no wumpus body exists in the scene. Keys in the GUI: the arrows or W A S D drive, G or the space bar grabs, Q ends; PyBullet's own shortcuts are off. Without a window, `--frames DIR` saves PNG frames through the software renderer (as **The Painter** does for the grid world).

`plane_console.Story` and `PlaneTask` give a classic run with a planner the curated console of the grid world. `Story` listens: it wraps for the time of the run the planner call, the LW1 run and the places maker, hands the arm an env whose drives, readings and grab are told, and writes ledger rows; every wrapper calls the original with the same arguments and returns its answer unchanged, so nothing feeds a decision. `PlaneTask` (a `WumpusTask`) phrases the rows: before each plan the robot says how many readings it has, how much safe ground (in cells) a quiet reading clears, where the wumpus' and the pit's centres can still be, and how many new points are offered; the verdict adds the readings taken and the cells driven. The eval (`plane_eval.py`) never installs the story, so counted episodes run without it.

### The continuous runner (`run_plane.py`)

`python wumpus/run_wumpus.py --continuous [flags]` (and `run wumpus -Args '--continuous ...'`) prints plain lines, one per event (the start, every way point, every change of what is sensed, the grab, the death) and, with `--save-dir`, writes `episode.json`. Without a window (`--vis 0`) and without `--frames`, PyBullet is not started. With a planner and `--log-level smart` (the default) a classic run uses the curated console.

| Flag | Default | Meaning |
|------|---------|---------|
| `--size` | `5` | Board size: the diagonal board's side, or the LW1 board size of the classic state (the classic board is `CELL` times as wide). |
| `--state`, `--seed` | none, `0` | The hidden state, 1 to 2^(size-2) for the diagonal board and LW1's state `k` for the classic one; without `--state`, `--seed` picks it and seed 0 means state 1. |
| `--world` | `classic` | `classic` or `diagonal`. `diagonal` is the default with `--walk` or `--demo`. |
| `--controller` | `hand` | `hand` (keys, `--walk` or `--demo`), `ours`, `oursg`, `lw1`, `lw1a`, `lw1p`: the arms of the classic world. On the diagonal world see below. |
| `--sense-radius` | `1.0` | Diagonal: the window's half side or radius. Classic: how far the stench (breeze) box reaches past the hazard box; with `--maze`, the maze's own. |
| `--window` | `square` | `square` or `circle` (diagonal). |
| `--stench-rule`, `--stench-radius`, `--body-radius` | `edge`, `1.0`, `0.2` | Diagonal rules; `--stench-rule` offers `edge` and `radius`. |
| `--hazard-side`, `--breeze`, `--maze`, `--corner`, `--gold` | none, `on`, none, off, `touch` | Classic switches: the side of the wumpus and pit boxes; a pit with or without breeze; a walled world of `MAZES`; the start corner case (wumpus diagonally next to the start, gold behind it, pit in the far corner); how the gold is found (only `touch` is accepted). `--maze` is refused with `lw1a` and `lw1p`, whose problem has no walls. |
| `--lw1-inference` | `up` | `up` or `ac3`, for `--controller lw1` on the classic world. |
| `--merge` | `on` | Diagonal planner runs: merge the quiet squares into larger boxels, or keep every unit square. |
| `--boxels`, `--morph` | `knowledge`, `0.35` | Classic GUI: what is drawn, and the seconds the boxels take to change. |
| `--show-truth` | off | Draw the truth for the viewer: the wumpus squares, the pit squares and the gold in magenta frames, and the classic world's stench boxes in orange frames. |
| `--walk`, `--demo` | none | A scripted walk (`"x,y x,y ... grab"`, in cells) on the diagonal board; the demo is the walk for state 1 of the 5x5 board. |
| `--frames` (`--paint-frames`), `--frame-every` | none, `20` | PNG frames into a directory (the diagonal world refuses one that holds frames already), and also one every this many drive steps (0: events only). |
| `--step`, `--tile`, `--speed`, `--hold` | `0.025`, automatic, `1.5`, `10` | The drive step in cells, the display raster, cells per second in the GUI, and seconds the GUI stays open at the end. |
| `--vis`, `--save-dir`, `--log-level`, `--log-dir` | `0`, none, `smart`, `logs` | As in the grid runner. |

With `--world diagonal` a planner walks the boxels of `plane_boxels.py` (`Partition(size, merge)` and `PlaneBoxelEnv`; the stench rule must be `edge`, any other ends the run as an `error`), and the view outlines them. `--controller ours` is `sb_driver.run_sb` with the `k1d` domain and the partition's declared facts; `--controller lw1` is `plane_lw1.run_lw1` over the same boxels. The runner has no diagonal form of `oursg`, `lw1a` and `lw1p`: there they run as `lw1`. A planner run takes no `--walk` and no `--demo`.

The exit code is 0 when the gold is held (the classic world) or the outcome is a success, 130 on Ctrl-C, 2 for a refused start and 1 otherwise. The record of a classic run holds the instance, the controller, the outcome, the arm's result and the events; the record of a diagonal run adds the switches, the walk, the trace and the fog counts.

### Episodes for the evaluation (`plane_eval.py`)

`plane_eval.py` runs counted episodes headless, one process per episode:

```
python wumpus/plane_eval.py one   --arm ours --size 5 --state 1
python wumpus/plane_eval.py run   --arm lw1 --size 5 --states 1-8 --out-dir DIR [--budget-s 150]
python wumpus/plane_eval.py table --out-dir DIR [DIR ...]
```

`one` prints the episode's row as one line `ROW <json>`. `run` starts every state as a process of its own, appends its row to `DIR/results.jsonl` and skips the rows already there (a state that was tried stays as it ended; a crash or a timeout is a row with outcome `crash`); with `--budget-s` it stops when the budget is used up and exits 76 while states are pending. `table` gives one Markdown line per size, arm and setup: the states, how many were solved, died, found no plan or ran out of time, and the means over the solved ones of the driven length, the actions, the planner calls and the planning time. `--arm` is `ours`, `oursg`, `lw1`, `lw1a` or `lw1p` for `--places classic` (the default) and `ours` (with the `k1d` domain) or `lw1` for the two diagonal kinds of places, where another arm raises and `run` records a `crash`: `free` (the diagonal board with a free robot and a smell box) and `cells` (the diagonal board walked boxel by boxel with the stench rule `edge`, `--merge on|off`). `--half` is the smell box's half side for `free` and how far the stench box reaches past the wumpus box for `classic`; `--gold` and `--lw1-inference` are as in the runner.

---

## Running It

### The runner (`run_wumpus.py`)

```
python wumpus/run_wumpus.py --size 5 --seed 3 --vis 0
```

The runner builds a world, a `WumpusEnv` (a `PaintedEnv` with `--paint-frames`), wraps it in `LoggedEnv` (every call recorded with the ground truth beside it, no `truth()` for the controller) and `NarratedEnv`, and runs the controller. If the env's `dead` field holds a cause (`wumpus` or `pit`) while the controller reported something else, the outcome becomes `death` with that cause as its reason. It prints the instance, a per-action line and the outcome line, and writes `episode.json` into `--save-dir`.

| Flag | Default | Meaning |
|------|---------|---------|
| `--size` | `5` | Board size N (N x N cells). |
| `--seed` | `0` | The seed of the random world, or the block index with `--source hidden`. |
| `--source` | `random` | `random`: `WumpusWorld.random`; `hidden`: block `seed` of `--hidden-file`. |
| `--hidden-file` | none | A file of LW1 instances. Required with `--source hidden`. |
| `--controller` | `explore` | `explore` or `lw1`. |
| `--vis` | `0` | `1` opens the PyBullet GUI. |
| `--save-dir` | none | Directory for `episode.json`. |
| `--max-steps` | `500` | Action limit of the controller. |
| `--hold` | none | Seconds the GUI stays open at the end (10 when none is given). |
| `--quiet` | off | No per-action line (the curated console already suppresses it). |
| `--log-level` | `smart` | `smart` is the curated console, with the raw output of the whole process going to `<run_dir>/console_debug.log`; `normal`, `quiet` and `verbose` leave stdout untouched. |
| `--log-dir` | `logs` | Where the run directory goes. |
| `--pace` | none | Seconds each action, thought and percept stays on the console at least (1.0 with the GUI and 0 without when none is given). |
| `--paint-frames` | none | Off-screen pictures of the painter into a new directory (see **The Painter**). |

Exit codes: 0 for a success, 1 for any other outcome, 2 for a refused start (`--source hidden` without a file, or a block number past the end of the file) and 3 for `--controller lw1` without an LW1 build.

With `--continuous` anywhere on the command line, `run_wumpus.py` does not read the flags above: it removes `--continuous` and hands the rest of the command line to `run_plane.py` (see **The Continuous Wumpus**), which has its own flags. The check applies when the file is started as a script and comes before the console and the grid world's modules are imported.

`episode.json` holds the instance, `size`, `seed`, `source`, `controller`, every step (action, argument, the cells before and after, the env's result, the ground truth for the cell the robot stands in, and the pose), the `outcome` and its reason, `n_actions`, `sim_steps`, the `wall` times (`build_s`, `run_s`, `action_s`, `pace_s`, `paced_s`), `run_dir`, the incident fields (the five and the three partial-success fields) and `incidents`, and `paint_frames` when painting. The outcome line at the end of a run ends with `incidents.line`.

### The launcher

`run.ps1` (Windows; it starts the run in WSL) and its twin `run.sh` (Linux, bash) are the launchers of the repository root. The `wumpus` target of both starts `run_wumpus.py` with the GUI, takes the pipeline lock like the other targets and saves the episode in a stamped folder of its own (`wumpus_watch_n<Size>_s<seed>_<stamp>` or `wumpus_headless_...`):

```
run wumpus -Seed 3                  the GUI, a 5x5 world, seed 3
run wumpus -Seed 3 -Size 10         a 10x10 world
run wumpus -Seed 3 -Headless        no window (--vis 0)
run wumpus -Seed [3, 4]             a list runs one after the other
run wumpus -Seed 3 -Args '--controller lw1'   more runner flags, as one quoted string
run wumpus -Seed 3 -DryRun          print the command instead of running it
run wumpus -Seed 3 -Args '--continuous'                          the continuous classic Wumpus, state 3, driven by the keys
run wumpus -Seed 3 -Headless -Args '--continuous --controller ours'    a planner, no window
```

`./run.sh wumpus --seed 3 --size 10 --headless --args '--controller lw1'` is the same on Linux (flags in either case, with one or two dashes; `--dry-run` prints the command). Without a seed both launchers draw one from 0 to 999 and print it; a `--continuous` run should name its state with `-Seed`.

`-Size` defaults to 5. For `--continuous`, `-Seed` is the hidden state (seed 0 means state 1) and `-Size` the LW1 board size. `-Draw` is ignored for `wumpus` with a note, because the Wumpus run paints what the robot knows itself. Closing the GUI window or pressing Ctrl-C ends the run, as for the other targets.

---

## Tests

All tests are under `tests/`. The ones that build an env use headless (`DIRECT`) PyBullet clients; the narration, knowledge, incident-field and LW1-driver tests need no simulator.

| File | What it checks |
|------|----------------|
| `test_wumpus_env.py` | The hidden-block parser and its rejections, the hidden-file blocks, the random world's rules and LW1's counts, the percept rule, cells, adjacency and registry, the locality gate, that `perceive` equals the ground truth in every cell and that the registry types follow perception, drive accuracy, the pit and wumpus deaths, and the grab on five seeds. |
| `test_wumpus_incident_fields.py` | The incident fields with the partial-success ones, pure: a clean success, an unclean one, a failure never clean, `not detected` instead of a zero, `record` on an env with and without detectors, and `line` with its partial-success part. |
| `test_partial_success.py` | The partial-success fields of every task's records; its Wumpus tests check that the fields of `incidents.fields` carry them, that the words come from the incidents, that `partial_only_empty_hand_hit` is `False` or not known, and that an older record gets the fields derived and the count line. |
| `test_wumpus_incidents.py` | The detectors in the env: they change no action, pose or simulation step; the runner records a clean success; a drive with the bar held, a bar leaving the grip, a bar lost in the stow, an arm touching a body, a chassis entering a fixed box and a bar knocked off its pedestal are each counted, and a record without detectors says `not detected`. |
| `test_wumpus_knowledge.py` | The knowledge form: `entry`, `normalize`, `tile_state`, `label`, `counts`, that the colours differ from the floor's greys and from each other, and that the explore controller feeds the painter (and marks the gold where it saw glitter). |
| `test_wumpus_narrate.py` | The words and the ledger rows over `StandInEnv`: the plan a row announces is the plan that runs, every action is closed, a perceive's percept comes before its end, the narration is never read back, calls without a logger are no-ops, the runner's wiring with a fake env, a missing hidden file, the curated console of a success and of a death in a subprocess, and that the Wumpus sounds render cleanly. |
| `test_wumpus_paint.py` | A headless env paints nothing; `paint=True` colours the tiles as the GUI does; the GUI labels are what the painter writes; `PaintedEnv` writes a picture, counts a grab once, refuses a folder with another run's frames and starts with an empty record; a known pit shows its colour on its rim; the rim changes nothing the robot sees; every label sits on a light box. |
| `test_wumpus_lw1_harness.py` | `parse_action`, `protocol_lines`, `first_divergence`, `trace.load`, the problem written from the registry equal to the form of LW1's own listing (built in the test), the replay on the robot (oracle path, a wrong observation caught, death and wrong start), and that `execute` reads no truth. |
| `test_wumpus_lw1_driver.py` | The driver with a fake LW1 (a script that speaks the protocol over the two pipes) and a fake env: success through the pipes, death ending LW1, LW1 failing before any action, and the pure helpers. Linux only (named pipes); the real LW1 on the robot is not part of the tests. |
| `test_run_wumpus_launcher.py` | `run.ps1`'s `wumpus` target through `-DryRun` (the command names this checkout, the size, the seed and the folder; a seed list gives one command per seed; `-Draw` is dropped with a note; the help text) and that `tools/run_procs.sh` lists and ends a Wumpus run. |
| `test_run_sh_launcher.py` | `run.sh` through `--dry-run`; its Wumpus test checks the command of the `wumpus` target (the size, the seed, `--vis 0` and the stamped folder). Needs bash. |
| `test_wumpus_plane.py` | The diagonal board: the states in LW1's order, refusals of bad worlds, the display tile, the edge and radius stench rules, death by touching a wumpus square, gold reach and grab, straight moves that stay on the board, the fog map (nothing sensed that the robot did not sense, circle window inside the square one, sense radius 0), the scripted walks (state 1 reaches the gold, state 2 dies), the launcher's walk, demo, refusals and frames, that `run_wumpus.py` hands over with `--continuous` and leaves the grid line alone, and that the view draws only what the fog holds. |
| `test_wumpus_plane_boxels.py` | The partition covers the board once, merged or not; adjacency to a candidate is the signature; every move keeps half a cell from everything outside its two boxels; `PlaneBoxelEnv` walks to the gold, dies in a wumpus square and refuses a far boxel; the LW1 texts parse and the unmerged problem equals LW1's own. |
| `test_wumpus_plane_classic.py` | The classic world in the box metric, an unsafe start refused, sensing and death, glitter on touch, the one-step, cover and exact rules (sound along a real run), places made from the readings, the rim and gap points, the exact drive test at a concave corner, the walk without a planner, that an arm cannot reach the world through its env, LW1's drive blocking and its told count, LW1 alone's points, and worlds with several wumpuses and pits. |
| `test_wumpus_plane_grid.py` | The arm `oursg`: its places are LW1 alone's points, the finer pitch for a small box, points and drives in walls left out, neighbour drives covered by the robot's boxes, and LW1's two inference options. |
| `test_wumpus_plane_whole.py` | The whole-number setup: sizes, the eight cells round the wumpus that smell, death only when the boxes overlap, an LW1 state placed on cells of `CELL`, the walled sketch world (only the one-wumpus rule reaches the gold), hazards pinned to a line staying possible, and the exact squares of LW1 alone's points. |

---

*This page describes the code as of 2026-12-13 (branch `main`, commit `58bd2d7`).*

[Back to Home](Home)