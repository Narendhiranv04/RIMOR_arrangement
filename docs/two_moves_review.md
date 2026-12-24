# 20 identical items need at most two relocations on the xArm7, mixed sets at most three

**Two moves is enough, and on the search grid it is the best possible.** A 20-item layout was found, loaded and executed in simulation in which every item leaves after at most **2** relocations. Nine items need none, four need one and seven need two (mean 0.9). The earlier layout needed three.

An exhaustive search shows that no 20-item layout does better on a 7.5 mm × 5° grid of arm positions with 5 mm clearance. That is a limit of the grid. It is not a proof for continuous motion.

For three mixed sets of 20 cylinders and boxes, layouts with a worst case of **3** were found, loaded and executed.

![Relocations per item and the hardest request](figures/two_moves.png)

## What is established, and how

| Statement | Evidence | Status |
|---|---|---|
| All 20 items leave within 2 relocations | Executed, then replayed without a planner in a fresh simulator: 20 of 20 | Verified in simulation |
| The layout can be loaded | All 20 loading paths executed in order | Verified, with each item starting in the hand |
| No 20-item layout manages with 1 | Exhaustive search over all layouts | Grid limit |
| At most 15 / 18 / 21 items leave within 0 / 1 / 2 relocations | Exhaustive search under strict and generous rules. The reviewer's own solver confirms the first two | Grid limit |
| 21 items within 2 | Two layouts pass on the grid at 5 mm, none at 8 mm. Execution of one stopped at two items without a plan | Unresolved |
| Three mixed sets leave within 3 | Executed, replayed 20 of 20 and loaded, for each set | Verified in simulation |
| Mixed sets within 2 | No layout found, no limit computed | Unresolved |
| A 20-item layout with 1 relocation for continuous motion | Not excluded: at 0 mm clearance the grid allows it | Unresolved |

## Each item

The saved paths were replayed from 10 random stockings per column. Offsets were drawn from the errors that loading left behind. *Before* uses the first path that worked. *Chosen* uses the path that served most of 4 separate practice stockings. For item (0,4) no choice was made within the time limit, so it keeps its first path.

| Item (row, column) | Relocations | Loaded once: before | chosen | Corrected: before | chosen |
|---|---|---|---|---|---|
| (0, 2) | 0 | 7 | 10 | 10 | 10 |
| (0, 3) | 0 | 0 | 10 | 9 | 10 |
| (0, 4) | 0 | 10 | 10 | 10 | 10 |
| (1, 0) | 0 | 10 | 10 | 10 | 10 |
| (1, 1) | 1 | 3 | 10 | 9 | 10 |
| (1, 2) | 2 | 1 | 10 | 10 | 10 |
| (1, 3) | 2 | 9 | 9 | 10 | 10 |
| (1, 4) | 0 | 10 | 10 | 10 | 10 |
| (2, 0) | 0 | 3 | 3 | 5 | 8 |
| (2, 1) | 2 | 9 | 9 | 10 | 10 |
| (2, 3) | 2 | 7 | 7 | 10 | 10 |
| (3, 3) | 1 | 7 | 10 | 10 | 10 |
| (3, 4) | 0 | 4 | 10 | 10 | 10 |
| (4, 0) | 0 | 10 | 10 | 10 | 10 |
| (4, 1) | 2 | 10 | 10 | 10 | 10 |
| (4, 3) | 2 | 7 | 9 | 10 | 10 |
| (4, 5) | 0 | 9 | 9 | 10 | 10 |
| (5, 0) | 1 | 9 | 9 | 10 | 10 |
| (5, 4) | 2 | 2 | 10 | 9 | 10 |
| (5, 5) | 1 | 0 | 9 | 2 | 10 |

Every count is out of 10. From exact cell centres, and from both executed loadings, the chosen paths serve 20 of 20.

## Placement error

| Shelf at the start | Before | Chosen paths |
|---|---|---|
| Loaded once, offsets up to 10.6 mm | 64% | **92%** (88 to 95) |
| Loaded with the slip corrected over five passes, up to 2.8 mm | 92% | **99%** (97 to 100) |
| Complete stockings with all 20 served, loaded once | 0 of 10 | 2 of 10 |
| Complete stockings with all 20 served, corrected | 0 of 10 | 8 of 10 |

- **Whether planning again helps is open.** On the three-move layout, replanning from the true positions first served 76%, against 74% for the saved paths. Ten of its 24 failures came from a bug described below. When those ten were run again all were served, which gives 86%. The other 90 requests were not run again with the same version, so the gain is not established.
- **Practice and test errors come from the same 20 observed offsets,** with different random draws. Offsets spread evenly over a disc, which were never used for choosing, give the same picture:

| Largest offset | 2 mm | 4 mm | 6 mm | 8 mm | 10 mm |
|---|---|---|---|---|---|
| Before | 98% | 93% | 88% | 86% | 72% |
| Chosen paths | 100% | 99% | 98% | 97% | 87% |

Each entry is 5 stockings of 20 requests.

- **Stricter checks are not all met.** With no contact at all allowed, 19 of 20 requests pass. Only 7 of 20 leave the shelf without part of the item swinging back over the edge on the way to the handoff pose, and 6 of 20 pass every strict check together. Choosing paths made this swing slightly more common.

## One success and one failure

![Item (5,4): two items are moved aside, then it leaves](figures/replay_r5c4.png)

**Success, item (5,4).** The items at (4,5) and (5,5) are moved to the front row, and the target leaves upright.

![Item (2,0): the arm knocks over two items on its way in](figures/replay_r2c0_failed.png)

**Failure, item (2,0).** With shifted neighbours, the arm comes in from the side and knocks two items over. This item has the weakest path: 3 of 10 after one loading, 8 of 10 with correction.

## Mixed inventories: at most three

Three fixed sets of 20 items were used, each a mix of cylinders and boxes 60 to 180 mm tall. **Each has a layout that serves every item within 3 relocations in simulation.** Whether 2 is enough is open: neither a limit nor a two-move layout is known.

| Inventory | Items needing 0 / 1 / 2 / 3 | Mean | Replayed | Loaded | From the shelf loaded once |
|---|---|---|---|---|---|
| mixed0 | 8 / 5 / 4 / 3 | 1.10 | 20 of 20 | 20 of 20 | 13 of 20 |
| mixed1 | 7 / 5 / 4 / 4 | 1.25 | 20 of 20 | 20 of 20 | 10 of 20 |
| mixed2 | 9 / 4 / 4 / 3 | 1.05 | 20 of 20 | 20 of 20 | 14 of 20 |

![A three-move request in mixed2](figures/replay_mixed2_r5c4.png)

**The cells of the uniform two-move layout do not carry over; choosing cells and places together does.** The comparison was fixed before searching: 100,000 evaluations for each of 5 seeds, on a model with six item classes. Entries are the best layout's items not served within 3 moves, and its mean.

| Method | mixed0 | mixed1 | mixed2 | Seeds serving every item |
|---|---|---|---|---|
| Cells of the two-move layout, best of 200 random assignments | 2, 1.30 | 2, 1.40 | 2, 1.40 | none of 600 |
| Same cells, assignment optimised | 2, 1.30 | 2, 1.30 | 2, 1.30 | none of 15 |
| Cells and assignment together | **0, 0.95** | **0, 0.95** | **0, 1.00** | 10 of 15 |
| Simple aisles, widest items first, then the same search | **0, 0.95** | 0, 1.05 | 0, 1.05 | 11 of 15 |

- **The cells set what is possible, the assignment decides whether it is reached.** Six of the other 52 uniform layouts can serve every item within 3 after reassignment, for all three sets. In a check on nine cell sets, the optimised mixed set did exactly as well as 20 thin, tall items on the same cells in 26 of 27 cases.
- **A simple start is enough to reach 3.** Random starts served every item in 5 of 6 runs, uniform starts in 5 of 9, and aisles in 11 of 15. The lowest means in the third row all come from uniform starts. The executed layouts come from random starts and aisles.
- **Nothing is set down in the back row** in this model. That may hide two-move plans.
- **The class model is optimistic about execution and pessimistic about layouts.** The best layout of each set, served completely in the model, at first served only 18, 18 and 19 of 20 in simulation. Rounding every item up to its class also hides good layouts: none of the 53 uniform layouts keeps two moves in it.
- **The executed layouts were found by trying several.** Counting the best one from the comparison, 4, 6 and 5 layouts were executed for the three sets, and dropped at the first miss. One mixed0 layout served 20 of 20 but then failed the replay with 0.51 mm of contact against a limit of 0.5. The executor's own limit was tightened to 0.4 mm, and that layout was given up. One request in mixed2 needed the item carried further out before the final swing. These are existence results, not success rates.
- **A first class model was wrong.** It predicted two moves for all three sets, but checked item heights only at the cell. Its best layout for mixed0 served 14 of 20. It was replaced and everything was run again with the same seeds.
- **Saved paths are fragile here.** After one loading, 10 to 14 of 20 requests still work. Path choice was not applied to mixed sets, and the five-pass correction did not work reliably for them.
- **Seeds mixed100 to mixed119 are reserved** for a later test of how well this carries over. They have not been generated or looked at.

## What was wrong before

The supplied patch was checked against the old code first. Both of its bugs were reproduced, and its fixes are in. The audit found more:

| Problem | Effect |
|---|---|
| An interrupted parking search was remembered as "impossible" (patch) | Could lose valid two-move plans |
| The item count drifted when a removed item had no empty cell to return to (patch) | Could return a layout of the wrong size |
| A blocking item was only considered if it could leave the shelf, although it only has to reach another cell | On the corridor model it missed 1,471 of 2,606 two-move plans. Exclusions learned with it are discarded |
| The check that connects carrying to leaving was skipped without a message when its files were missing | The earlier three-move search ran without it. That layout's executions are unaffected |
| Rounding dropped one column of the front strip | Lists of routes were rebuilt. No limit changed |
| When a direct delivery failed in execution, no plan with relocations was tried | Ten replanning requests were given up too early |
| The dense replay found items tilting more than 10° before they were out | Paths are now rejected for this |

## The search

- **Routes first.** For every item and destination, all smallest sets of cells that must be empty were listed: 260 ways out and 12,556 between cells. Checking a layout then takes about 1 µs instead of 10 ms.
- **Then every layout.** Removing an item never makes another request harder, so layouts are grown one item at a time and dropped as soon as one item fails. Of 7.3 billion 20-item layouts, 1,144 pass at two moves. The search visited 17.9 million partial layouts in about 5 minutes.
- **Why the pruning is trusted.** The lists agree with the original tables on 6,000 random queries. The original scorer agrees on all 1,144 layouts and 400 random ones. On small cases the search matches brute force 720 times out of 720. The reviewer's solver, written separately, finds the same 83 layouts at 18 items with one move, none at 19 or 20, and none at 16 with no moves. An earlier separate check also matched at two moves, but its output was not saved.
- **At 8 mm clearance** 53 layouts remain at 20 items and none at 21. The executed layout is one of these, and none of them has a lower mean than its 0.9.
- **A lower mean exists on paper.** At 5 mm one layout reaches a mean of 0.7. In simulation it served 19 of 20 items, so it is not claimed.

| Rules | Strict: used for planning | Generous: used for limits |
|---|---|---|
| Empty hand | Needs a way in and out | Ignored |
| Moved item | Travels from cell to cell | The same |
| Leaving | Must join a free path in front of the shelf | Any position in front |
| Most items at 0 / 1 / 2 relocations | 15 / 18 / 21 | 15 / 18 / 21 |

Both use level side grasps, 16 yaws, 2 heights, a fixed yaw while carrying, no reaching over items, the planner's joint limits of 3.1 rad, items set down only at cell centres, and loading as a plain sequence of insertions. Clearance matters: at 0 mm the generous rules allow a 20-item layout with one move.

## Weaknesses

- **Grid.** The grid step is wider than the clearance: a point can lie 5.3 mm from the nearest grid position against 5 mm of clearance. A continuous path can therefore exist where the grid shows none.
- **Discarded trials.** Planning tried paths in simulation and kept those that passed: 16 failed trials for the requests and 6 for loading. These are existence results, not success rates.
- **True positions.** Correction and path choice use exact positions from the simulator. A real system would have to measure them.
- **Loading** starts with each item in the hand, and checks one item at a time.
- **Samples.** Contact is checked at every simulation step and distances less often. Neither certifies the motion in between.
- **Unexplained outliers.** In 12 of the 1,800 replays an item is thrown more than a metre. These look like simulator instabilities and are counted as failures.
- **Simulation only.** Friction, slip and the real gripper are not validated.

## Independent review

One fresh reviewer recomputed the main results with its own code and tried to break them. **Every headline result held.** Its search gives the same relocation count for all 20 items, its solver confirms the limits at zero and one move, and five of the hardest requests, two of them mixed, passed its own replay monitor. It did not recheck the 21-item limit. Corrections made:

- **Replanning.** The draft said replanning helps by 12 points. That rests on rerunning ten failures only, and is withdrawn.
- **Path choice.** The draft did not say that no path could be chosen for item (0,4). Counted as unserved, the results would be 87% and 94% instead of 92% and 99%.
- **Mixed sets.** The draft said that cells matter more than the assignment. The reviewer found six other cell sets that work after reassignment.
- **Records.** Limits at 0 mm clearance were quoted without a saved record and are removed. Counts of trials and layouts are corrected.

## Not run

- The 21-item limit with the arm's full joint range. It was checked earlier only for zero and one move.
- Sensitivity to the ceiling the arm must stay under.
- Replanning on the two-move layout, and a full rerun of the replanning comparison.
- Path choice for mixed sets, and the reserved seeds.
- An execution of the two 21-item layouts to the end.

## Recommended next decision

**Make the mixed layouts robust before trying to lower their count.** The uniform result shows how: path choice on practice stockings raised success from 64% to 92%.

- **Cheapest decisive test:** apply the same path choice to the three mixed layouts and test on new stockings. If success stays below about 90%, robustness has to enter the layout search.
- **Then** run the frozen method on the reserved seeds, to see how often three moves is enough.
- **Lower priority:** one move for 20 identical items. It needs a much finer grid to exclude, and a layout that relies on less than 5 mm of clearance would be fragile anyway.

## Attempts and compute

| Part | Attempts | CPU hours, about |
|---|---|---|
| Route lists and exhaustive searches | 3 table sets, 15 / 18 / 21 items checked with strict and generous rules | 7 |
| Two-move layouts in simulation | 4 layouts: two served 20 of 20, one 19, one with 21 items stopped at two without a plan | 6 |
| Placement error, two moves | Up to 6 plans for each request, 1,800 test replays | 6 |
| Three-move control | 800 replays with placement error, 104 replanned requests | 6 |
| Mixed inventories | 9 layouts from the comparison, 12 further ones, about 650 failed trials | 17 |
| Checks, review, interrupted runs | | 4 |

About 46 of the 48 hours allowed, estimated from job times. At most 8 threads and 8 GB were used.

## Reproduce

Needs the pinned RIMOR planner source, MuJoCo 3.16.0, NumPy 2.2.6 and a C++ compiler. OR-Tools is needed only for the older searches.

```
python checks/test_exact.py && python checks/test_pruning.py && python checks/test_search_limits.py
python -m sim.arm --out tab5 --margin 0.005 && python -m sim.arm --out tab5/flat --margin 0.005 --flat && python -m sim.front --tables tab5
python -m sim.routes --tables tab5 --out out/strict.json && python -m sim.routes --tables tab5 --relaxed --out out/generous.json
python -m sim.exact --routes out/generous.json --moves 1 --items 20 --out out/one.json        # none
python -m sim.exact --routes out/strict.json --moves 2 --items 20 --keep 2000 --out out/two.json    # 1,144
python -m sim.arm --out tab8 --margin 0.008 && python -m sim.arm --out tab8/flat --margin 0.008 --flat && python -m sim.front --tables tab8
python -m sim.witness --layout results/two_moves_20.json --tables tab8 --margin 0.008 --moves 2 --unload --tag e/ --out out/witness.jsonl
python -m sim.replay --layout results/two_moves_20.json --traces out/witness_traces --tag e/ --load --front --out out/load1.jsonl
python -m sim.replay --layout results/two_moves_20.json --traces out/witness_traces --tag e/ --load --front --passes 5 --out out/load5.jsonl
python -m sim.robust draw --layout results/two_moves_20.json --loads out/load1.jsonl --n 4 --seed 11 --out out/train.json
python -m sim.robust draw --layout results/two_moves_20.json --loads out/load1.jsonl out/load5.jsonl --n 10 --seed 1 --out out/test.json
python -m sim.robust choose --layout results/two_moves_20.json --draws out/train.json --tables tab8 --margin 0.008 --moves 2 --tries 6 --limit 200 --traces out/witness_traces --keep e/ --tag c/ --out out/chosen.jsonl
python -m sim.robust frozen --layout results/two_moves_20.json --draws out/test.json --traces out/chosen_traces --tag c/ --out out/after.jsonl
python -m sim.robust report --layout results/two_moves_20.json --rows out/after.jsonl --out out/after.json
```

Mixed inventories. The search settings are in the table above. `L.json` is one layout from `s.json`:

```
python -m sim.mixed build   --out tabc_a --front tab8 && python -m sim.mixed harden --tables tabc_a --out tabc_b
python -m sim.mixed compile --tables tabc_b --out out/routes.json
python -m sim.mixed search  --routes out/routes.json --inventory mixed0 --arm joint --seeds 0 5 --evals 100000 --base results/two_moves_20.json --known out/two8.json --out out/s.json
python -m sim.mixed witness --layout results/three_moves_mixed0.json --tables tabc_b --routes out/routes.json --inventory mixed0 --moves 3 --limit 300 --unload --tag m0/ --out out/m0.jsonl
python -m sim.replay --layout results/three_moves_mixed0.json --traces out/witness_traces --tag m0/ --inventory mixed0 --out out/m0_replay.jsonl
```

`two8.json` holds the 53 layouts found by `sim.exact` with route lists at 8 mm. For mixed2, item (4,0) also needs `--exit 0.11`.

An interrupted `sim.exact` run resumes when the same command is given again. `sim.robust` skips rows it already has.
