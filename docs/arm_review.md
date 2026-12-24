# How many relocations do 20 items need on the xArm7?

> **Superseded by [two_moves_review.md](two_moves_review.md).** Two relocations are enough. The two-move searches below used a filter that discarded valid plans, so their failures say nothing. The three-move layout and its executions stand. The commands below are the old ones: `sim.swap` now needs `--flat` or `--no-flat`, and an old seed may now give another layout.

**Two or three.** For 20 identical cylinders on the 6 × 6 shelf, a layout that serves every item within **3** relocations was found, loaded and executed in simulation. No layout manages with **1**. Whether 2 is enough is open.

This replaces two statements in [xarm_review.md](xarm_review.md): at most **15** items, not 19, can all leave without a relocation, and its recommended target of one move at 20 items cannot be met.

All statements use the RIMOR planner's rules: level side grasps at 16 yaws and 2 heights, a fixed yaw while carrying, 5 mm to items, and no reaching over items. Limits hold on the search grid and are not formal proofs.

![Relocations per item and the hardest request](figures/three_moves.png)

## Results

| Question | Answer | Kind of evidence |
|---|---|---|
| Most items with no relocation | 15 | Exact search on the grid. Same on a finer grid and with the arm's full joint range |
| 20 items, worst case 1 relocation | Impossible at 5 mm clearance | Exact search on the grid. Same on a finer grid and with the full joint range |
| 20 items, worst case 2 relocations | Open | No layout found: the best leaves one item needing 3. The exact search did not finish |
| 20 items, worst case 3 relocations | **Achieved**, mean 1.1 | Executed in simulation |

- **The limits use generous rules.** The empty hand needs no way in or out. A moved item only has to be gripped and lifted, and is then treated as gone. An item may use the full width of the opening.
- **Two moves was searched, not settled.** The exact search stopped undecided after 811 rounds. Its approach rule was also stricter than the arm, so even a finished run would not have been a proof. Seven more local searches of 25 minutes, with approaches at grasp height added, each stalled with one or two items left.
- **The 5 mm rule matters.** With 0 mm clearance and these generous rules, a one-move layout appears. It has not been checked for a real approach.

## The model

- **Arm sweep.** At each hand position the arm has one spare degree of freedom. The tables hold every arm configuration on a 7.5 mm × 5° grid, for all 32 grasps, checked against shelf, floor and the arm itself. Each entry lists the cells it blocks.
- **It settles the open cases.** Of the 10 items left undecided in the 19-item layout, 2 can leave and 8 cannot. The finer grid and smaller clearances give the same split.
- **It agrees with the simulator per item.** Every item extracted earlier is reachable in the tables, and every item proved blocked is not. For planning, the first tables were stricter than the arm: the empty hand had to approach 25 mm above the grasp height at a fixed yaw. That rejects some single grasps that did work, so the limits above do not use this rule.
- **Layout search.** A constraint solver proposes layouts. Every failing item returns a smallest set of items that already causes the failure, and no later layout may contain that set.

## What was executed

![The hardest request, item (4,3)](figures/replay_r4c3.png)

- **Requests.** Each of the 20 items was requested from the stocked shelf: 8 need no relocation, 4 need one, 6 need two and 2 need three. Runs are continuous, with no reset between relocations and delivery.
- **Replayed without a planner** from the saved joint paths in a fresh simulator: 20 of 20. No other item moved, and nothing pressed into the shelf by more than 0.5 mm. Each target stayed within 5° of upright until all of it was outside.
- **How the paths were chosen.** Planning tried routes in simulation and kept the first that passed. About a dozen trials were discarded, nearly all because the held item clipped the side limit of the opening on its final swing.
- **Loading.** Every item was placed into the shelf in order, starting from empty, by the unloading path in reverse. This checks the paths one by one. It is not a continuous run: the arm is set to each start pose with the item in hand.

**Placement error decides whether saved paths still work,** because items slip in the fingers while being loaded.

| Shelf at the start | Largest item offset | Requests served by the saved paths |
|---|---|---|
| Exact cell centres | 0 mm | 20 of 20 |
| Loaded upright from in front of the shelf | 10 mm | 15 of 20 |
| The same, with the slip measured and corrected over five loadings | 1 mm | 20 of 20 |

- The correction uses exact positions from the simulator. A real system would need to measure them, or plan each request from observed positions.
- Loading from the source's own handoff pose, with the hand pointing down, is worse. Items slide up to 18 mm, and one is pressed 1.7 mm into something on the way.

## Independent review

One fresh reviewer tried to break the draft. Its own reachability code agreed with the tables on 150 of 150 random layouts, and 200 of 200 sampled cuts were confirmed. Changes made:

- **Limits.** The draft's search was stricter than runs already executed: 7 working grasps were rejected. It was rerun with the generous rules above. The answers at 5 mm did not change.
- **0 mm.** The draft said one move is impossible even without clearance. That depended on the strict rule and is withdrawn.
- **Contact.** One of the two three-move requests pressed the item 4.6 mm into the shelf floor on its final swing. Contact now fails a run. A clean path was found and all requests were replayed.
- **Loading** is described as path checks, not as a continuous run, and discarded trials are disclosed.

## Weaknesses

- **Grid limits.** The impossibility results come from discrete arm positions. A route narrower than the grid step could be missed. The finer grid makes this unlikely, not impossible.
- **Identical cylinders only.** Mixed inventories were not searched. Thinner items may need fewer moves.
- **Rules.** Reaching over items, tilted grasps, more yaws, turning an item while carrying it, or moving the target itself first could lower the count.
- **Cells only.** The three-move plans aim at cell centres. Relocated items end up to 13 mm away from them.
- **Final turn.** The source's handoff pose holds the item level right at the shelf edge. After leaving upright, the item can swing back over the shelf on the way to that pose, by up to 263 mm.
- **Loading** starts with each item already in the hand. How it gets there is not modelled.
- **Slip** in the simulator may differ from the real gripper. No real-arm data.

## Recommended next decision

**Move to a mixed inventory, and carry the gap between two and three openly.**

- More local search is unlikely to settle two moves: the runs stall within minutes at one unserved item. A proof needs a stronger exact method.
- Every limit here is for identical cylinders, while the goal is a fixed inventory of real items. Whether the layout carries over matters more than one move.
- **Cheapest decisive test:** place one of the three mixed sets in the three-move layout and execute all 20 requests. If the worst case stays at 3, assign items to cells next. If it rises, item size has to enter the layout search.

## Reproduce

Needs the pinned RIMOR planner source, MuJoCo 3.16.0, NumPy 2.2.6, OR-Tools and a C++ compiler. The layouts are in [results](../results).

```
python checks/test_arm.py
python -m sim.arm --out tab5 --margin 0.005 && python -m sim.front --tables tab5
python -m sim.onemove --tables tab5 --moves 0 --relaxed --out out/zero.json
python -m sim.onemove --tables tab5 --moves 1 --items 20 --relaxed --out out/one.json
python -m sim.onemove --tables tab5 --moves 2 --items 20 --real --out out/two.json    # did not finish
python -m sim.arm --out tab5/flat --margin 0.005 --flat    # adds approaches at grasp height
python -m sim.swap --tables tab5 --margin 0.005 --moves 2 --climb 2 --seed 21 --out out/two.json    # finds nothing
python -m sim.arm --out tab8 --margin 0.008
python -m sim.swap --tables tab8 --moves 3 --seed 1 --out out/three.json    # finds another three-move layout
python -m sim.witness --layout results/three_moves_20.json --tables tab8 --margin 0.008 --moves 3 --unload --tag up/ --out out/witness.jsonl
python -m sim.replay --layout results/three_moves_20.json --traces out/witness_traces --tag up/ --out out/replay.jsonl
python -m sim.replay --layout results/three_moves_20.json --traces out/witness_traces --tag up/ --load --front --passes 5 --out out/load.jsonl
python -m sim.replay --layout results/three_moves_20.json --traces out/witness_traces --tag up/ --placed out/load.jsonl --out out/replay_loaded.jsonl
```

For the finer grid set `ARM_MM=5 ARM_NPHI=120` for both `sim.arm` and `sim.onemove`. For the full joint range add `--hardware` to `sim.arm`, and for no clearance use `--margin 0`.
