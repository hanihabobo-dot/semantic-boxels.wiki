[Back to Home](Home)

# Wumpus World

## Overview

The `wumpus/` package is a 3-D Wumpus world for Semantic Boxels: a grid of cells with hidden pits, wumpuses and a bar of gold, a PyBullet scene that realises it, a mobile Franka Panda with a head camera that has to find the gold and pick it up, and two controllers that drive the robot. The robot never reads the world's hidden state. It learns what a cell holds from physical markers that its camera sees, so the same perception code that detects objects in the [Scene Environment](Scene_Environment) turns a camera image into breeze, stench and glitter.

Two controllers share the env:

| Controller | Where | What it is |
|------------|-------|------------|
| `explore` | `wumpus/explore.py` | A small propositional controller written for this env. It keeps sets of cells known free of pits and of wumpuses, walks to the nearest unvisited safe cell, and grabs on glitter. It is a test controller for the env, not a result. |
| `lw1` | `wumpus/lw1_driver.py` | LW1 (Bonet and Geffner, AAAI 2014, the planner the driver's docstring names) runs as an external process, and every action it executes is carried out by the robot. LW1 calls the classical planner FF (v2.3) for its action selection. Both binaries are built outside this repository (see **The LW1 Path**). |

The package uses the shared pieces of the rest of the system and adds none of the boxel planning pipeline: `perception.detect_objects_from_render` for percept detection, `robot_utils` for the Panda model, inverse kinematics and the grip constants, `boxel_data.BoxelRegistry` for the cell boxels, and `console_ui` and `run_logger` for the console (`console_ui.Console` is made of `ConsoleScreen` in `console/console_screen.py`, `ConsoleNarration` in `console/console_narration.py` and the words of `console/console_phrases.py`). The pipeline of [Execution Pipeline](Execution_Pipeline) and the planner of [Planning System](Planning_System) are not involved.

| File | Role |
|------|------|
| `wumpus/world.py` | `WumpusWorld`: size, start, wumpuses, pits, gold, the percept rule; the LW1 hidden-block parser and the seeded random generator. |
| `wumpus/env.py` | `WumpusEnv`: the PyBullet scene, the mobile Panda, `perceive`, `move`, `grab`, the painter hooks and the drop and collision detectors. |
| `wumpus/knowledge.py` | The controller-neutral per-cell knowledge form, its tile states, labels and counts. Pure functions. |
| `wumpus/explore.py` | `run_explore`: the explore controller. |
| `wumpus/incidents.py` | The five incident fields of an episode record and their wording. Pure functions. |
| `wumpus/trace.py` | Traces of an episode in LW1's terms and `first_divergence`. |
| `wumpus/replay.py` | `replay`, `batch`: an LW1 execution replayed on the robot, and its command line. |
| `wumpus/narrate.py` | The event API a controller calls for the console and the run ledger; `NarratedEnv`. |
| `wumpus/console_words.py` | `WumpusTask`: the words, sprites and sounds of a Wumpus run on the console. |
| `wumpus/narrate_demo.py` | `StandInEnv` and a demo explorer: the console without PyBullet. |
| `wumpus/paint_render.py` | `PaintedEnv`: off-screen pictures of the painter. |
| `wumpus/lw1_problem.py` | Writes and compares the LW1 problem file from the cell registry. |
| `wumpus/lw1_exec.py` | `execute`: one LW1 action on the robot; the protocol answer lines. |
| `wumpus/lw1_driver.py` | `run_lw1`: the LW1 controller, and the command line for batches of LW1's own instances. |
| `wumpus/run_wumpus.py` | The episode runner and its command line. |
| `tools/sprites/` | The eight console sprites of the Wumpus run (`breeze`, `drive`, `fall`, `glitter`, `grab`, `look_down`, `stench`, `wumpus`). |
| `run.ps1` | The `run wumpus` launcher target. |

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

`grab` first perceives; it needs a perceived glitter in the robot's own cell (`no gold seen in this cell` otherwise). The detected bar gives the grasp: the pinch yaw closes the fingers across the bar's narrow side, the approach is straight down, and `robot_utils.solve_ik` is tried from the reach-down seeds `GRASP_SEEDS` for a pre-grasp 0.15 m above the bar's top, a grasp 12 mm below the top, and a lift. The fingers open, the arm goes to the pre-grasp and the grasp pose, and the fingers close in 0.5 mm steps (force 60) until both pads touch something other than the pedestal and the floor tiles; the squeeze is then `robot_utils.GRIP_SQUEEZE`. The arm lifts; the bar counts as lifted when both finger pads touch it and its centre is more than 5 cm above the pedestal's top (z above 0.15 m). The arm then goes to `STOW_Q`, and the grab succeeds (`held = True`) only if the bar is still in the grip after the stow. Failure reasons: `cannot perceive: <why>`, `no IK for the grasp`, `the fingers closed on nothing`, and `the bar is not held (contacts ..., bar z ...)`.

### Ground truth

`truth(cell)` returns the world's content and percepts for a cell. It exists for checks and for the runner's record. A controller gets the env through a wrapper without it (`LoggedEnv`, `_Recorded`), and `tests/test_wumpus_lw1_harness.py` runs `lw1_exec.execute` on an env without it.

---

## Knowledge and Exploration

### The knowledge form (`knowledge.py`)

Every controller reports what it knows in one form, which the painter and the console's thinking block read:

```python
knowledge = {cell: {'wumpus': V, 'pit': V, 'gold': V, 'visited': bool}}
```

`V` is `'yes'` (known present), `'no'` (known absent) or `'maybe'`. A cell left out means nothing is known about it, and a key left out means `'maybe'`. The form `{cell: 'safe' | 'unknown' | 'danger'}` is accepted as well (`entry` maps it). `normalize(knowledge, cells)` completes every cell and raises `ValueError` for a cell that is not in the world.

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

The loop perceives at the start. On glitter it grabs (success if `held`, otherwise an `error`). Otherwise it searches breadth first, over visited or safe cells only, for the nearest unvisited cell it knows to be safe, moves along the path one cell at a time and perceives at the goal. `max_steps` counts perceive, move and grab calls. It returns `{'outcome', 'reason'}`:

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

Every episode record carries `drops`, `collisions`, `drop_detector`, `collision_detector`, `clean_success` and the list `incidents`. `WumpusEnv` detects and records the events and changes nothing: no detector alters an action, a pose or a simulation step (`tests/test_wumpus_incidents.py` plays the same episodes with the detectors on and off). `detect=False` leaves the counters `None`, and the record then says `not detected`, never a zero.

| Event | Counted when |
|-------|--------------|
| Drop | The bar was held by the grab's own test (both finger pads on it, the bar's centre more than 5 cm above the pedestal's top) and later fails that test: after the stow inside `grab`, or at the end of a later `move` or `grab`. A grasp whose lift fails never held the bar: it is a failed grab, not a drop. |
| Collision, arm | The arm touches a body (contact points within `CONTACT_M` = 0.5 mm, read after every simulation step). Touching the bar is meant during a grab and while the bar is held. |
| Collision, chassis | The chassis box enters the box of a fixed body or of the bar (box against box after every base step; the chassis has no collision shape). A held bar rides along and is left out. |
| Collision, bar | The bar, never held, has moved more than 3 mm (`DISTURB_M`) since the last check, or lies more than 5 cm (`OFF_PEDESTAL_M`) below its rest height; checked at the end of every move and grab. |

Each event counts once per action and body, and what was touching at the start of an action is not new. Deaths stay deaths: the outcome records them, and they count as neither drop nor collision. An entry of `incidents` has `kind`, `how`, `body`, `body_cell`, `action`, `robot_cell` and `sim_step`.

`incidents.fields(success, drops, collisions)` builds the five fields; `clean_success` is `False` for a failure, `None` when no detector ran, and otherwise `drops == 0 and collisions == 0`. `record(env, success)` adds `incidents`. `line(rec)` formats `drops N, collisions N, clean success yes|no|not known` for console and report lines. The module imports no PyBullet.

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

`batch(size, blocks, traces, out_dir, bench, vis)` replays, for each of LW1's hidden blocks, the trace LW1 alone produced for that block on a world built from the block (`p<NN>-1f/broken-hidden/h<kkk>.pddl` under the LW1 benchmark directory `bench`). A block with no trace, or an empty trace (LW1 made no move), fails without a replay and gets a short row (`block`, `passed`, `why`). It writes one `gw2_p<NN>_h<kkk>.json` per replayed block and a `gw2_p<NN>_summary.json` with every block's row; the row of every replayed block carries the incident fields of `incidents.record`, with a pass as the success.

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

`narrate.py` is the event API a controller calls. Every function writes one `run_logger` ledger row, so the ledger and the console see the same events; without an open `RunLogger` (a unit test, a script) every call is a no-op, and without the curated console the rows are still written.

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
| Frame | A title (the controller, size and seed, then actions so far, the robot's cell and the counts), the colour legend and a line that explains the labels, in a 110 px band under the board. |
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

`python wumpus/lw1_driver.py --size 5 --blocks 1-10 --out-dir DIR [--expect traces.json]` runs the robot on LW1's own hidden blocks (`broken-hidden/h<kkk>.pddl` of the benchmark directory), one episode per block, with the observations compared against the percept rule after the run (`percepts_wrong` lists the steps whose observation differs from `trace.percept_obs`) and, with `--expect`, the comparison with LW1's trace alone (`first_divergence`). It writes `p<NN>_h<kkk>.json` per block and `p<NN>_summary.json`, and exits 0 only when every episode is a success.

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

## Running It

### The runner (`run_wumpus.py`)

```
python wumpus/run_wumpus.py --size 5 --seed 3 --vis 0
```

The runner builds a world, a `WumpusEnv` (a `PaintedEnv` with `--paint-frames`), wraps it in `LoggedEnv` (every call recorded with the ground truth beside it, no `truth()` for the controller) and `NarratedEnv`, and runs the controller. If the world's `dead` flag is set while the controller reported something else, the outcome becomes `death`. It prints the instance, a per-action line and the outcome line, and writes `episode.json` into `--save-dir`.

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

`episode.json` holds the instance, `size`, `seed`, `source`, `controller`, every step (action, argument, the cells before and after, the env's result, the ground truth for the cell the robot stands in, and the pose), the `outcome` and its reason, `n_actions`, `sim_steps`, the `wall` times (`build_s`, `run_s`, `action_s`, `pace_s`, `paced_s`), `run_dir`, the five incident fields and `incidents`, and `paint_frames` when painting.

### The launcher

`run.ps1` is the launcher of the repository root. Its `wumpus` target starts `run_wumpus.py` in WSL with the GUI, takes the pipeline lock like the other targets and saves the episode in a stamped folder of its own (`wumpus_watch_n<Size>_s<seed>_<stamp>` or `wumpus_headless_...`):

```
run wumpus -Seed 3                  the GUI, a 5x5 world, seed 3
run wumpus -Seed 3 -Size 10         a 10x10 world
run wumpus -Seed 3 -Headless        no window (--vis 0)
run wumpus -Seed [3, 4]             a list runs one after the other
run wumpus -Seed 3 -Args '--controller lw1'   more runner flags, as one quoted string
run wumpus -Seed 3 -DryRun          print the command instead of running it
```

`-Size` defaults to 5. `-Draw` is ignored for `wumpus` with a note, because the Wumpus run paints what the robot knows itself. Closing the GUI window or pressing Ctrl-C ends the run, as for the other targets.

---

## Tests

All tests are under `tests/`. The ones that build an env use headless (`DIRECT`) PyBullet clients; the narration, knowledge, incident-field and LW1-driver tests need no simulator.

| File | What it checks |
|------|----------------|
| `test_wumpus_env.py` | The hidden-block parser and its rejections, the hidden-file blocks, the random world's rules and LW1's counts, the percept rule, cells, adjacency and registry, the locality gate, that `perceive` equals the ground truth in every cell and that the registry types follow perception, drive accuracy, the pit and wumpus deaths, and the grab on five seeds. |
| `test_wumpus_incident_fields.py` | The five incident fields, pure: a clean success, an unclean one, a failure never clean, `not detected` instead of a zero, `record` on an env with and without detectors, and `line`. |
| `test_wumpus_incidents.py` | The detectors in the env: they change no action, pose or simulation step; the runner records a clean success; a drive with the bar held, a bar leaving the grip, a bar lost in the stow, an arm touching a body, a chassis entering a fixed box and a bar knocked off its pedestal are each counted, and a record without detectors says `not detected`. |
| `test_wumpus_knowledge.py` | The knowledge form: `entry`, `normalize`, `tile_state`, `label`, `counts`, that the colours differ from the floor's greys and from each other, and that the explore controller feeds the painter (and marks the gold where it saw glitter). |
| `test_wumpus_narrate.py` | The words and the ledger rows over `StandInEnv`: the plan a row announces is the plan that runs, every action is closed, a perceive's percept comes before its end, the narration is never read back, calls without a logger are no-ops, the runner's wiring with a fake env, a missing hidden file, the curated console of a success and of a death in a subprocess, and that the Wumpus sounds render cleanly. |
| `test_wumpus_paint.py` | A headless env paints nothing; `paint=True` colours the tiles as the GUI does; the GUI labels are what the painter writes; `PaintedEnv` writes a picture, counts a grab once, refuses a folder with another run's frames and starts with an empty record; a known pit shows its colour on its rim; the rim changes nothing the robot sees; every label sits on a light box. |
| `test_wumpus_lw1_harness.py` | `parse_action`, `protocol_lines`, `first_divergence`, `trace.load`, the problem written from the registry equal to the form of LW1's own listing (built in the test), the replay on the robot (oracle path, a wrong observation caught, death and wrong start), and that `execute` reads no truth. |
| `test_wumpus_lw1_driver.py` | The driver with a fake LW1 (a script that speaks the protocol over the two pipes) and a fake env: success through the pipes, death ending LW1, LW1 failing before any action, and the pure helpers. Linux only (named pipes); the real LW1 on the robot is not part of the tests. |
| `test_run_wumpus_launcher.py` | `run.ps1`'s `wumpus` target through `-DryRun` (the command names this checkout, the size, the seed and the folder; a seed list gives one command per seed; `-Draw` is dropped with a note; the help text) and that `tools/run_procs.sh` lists and ends a Wumpus run. |

---

*This page describes the code as committed (commit `cdc63b1`).*

[Back to Home](Home)