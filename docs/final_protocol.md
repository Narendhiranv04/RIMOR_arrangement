# Protocol of the final phase

Each part is fixed by the commit that adds it, before its data are generated or looked at.

## Part A. Mixed inventories: fixed cell patterns, or a new search for every inventory?

**Question.** Development suggested that the choice of cells hardly depends on the inventory: one or two patterns per K, with the items assigned to them exactly, reach the proven capacity of almost every development inventory. Does this hold for inventories that nobody has looked at, and is it better or faster than searching?

**Development data (spent):** mixed0 to mixed2, mixed104 to mixed119, hard0 to hard11. The patterns in `sim/patterns.json` were chosen on them. `hard` lists have 60% of the items drawn from the large box types and half of the heights below 115 mm (`sim/scenes.py`).

**Fresh data:** 24 inventories, mixed120 to mixed131 (ordinary) and hard100 to hard111 (difficult), each an ordered list of 25 items. Size `n` means the first `n`, so sizes are nested.

**Route lists:** `fine5`, hash `a052cd373da2bb56`, `MIXED_BINS=5`, 5 mm clearance. All capacities are capacities on these lists: the arm's motions on the 7.5 mm grid.

**Step 1.** The exact capacity of each inventory for K = 0, 1, 2, 3: an arrangement at `n` and a proof at `n + 1` (`sim.joint --stairs`), at most 1800 s of CPU per undecided size. Anything open is reported as an interval.

**Step 2.** Methods, each at the capacity and then with one item less until it finds an arrangement within K, at most four less ("short by" = items below the capacity, 5 if none):

| Method | How |
|---|---|
| default (proposed) | ten sets of cells from the stored patterns, exact assignment for at most 0.2 s each; after that stages and joint in turn |
| library | stored patterns only, cells dropped if there are fewer items, exact assignment for at most 2 s each |
| warm | hill climbing over cells and assignment from the same patterns, widest items first |
| stages | annealing over cells with envelope items, then over the assignment (the method of the last phase) |
| joint | annealing over both together |

Each method gets 5 s of CPU per inventory, K and size on one core, and starts again with other draws until the time is used up. Three seeds. Draws depend on inventory, size, K and seed. `sim.compete --seconds 5 --evals 30000`.

**Primary comparison:** default against stages, CPU time until an arrangement at the proven capacity is found, 5 s if none, averaged over K and seeds within an inventory. The unit is the inventory (24). Exact two-sided sign test with ties dropped, level 0.05, and the mean difference with a 95% bootstrap interval over inventories. Default is called better only if the test is significant and its mean is not worse on the difficult half alone.
**Secondary, no claims of significance:** all methods by K; items short; ordinary and difficult apart; the share of cases the patterns alone settle.

**Development (15 inventories, mostly difficult):** mean time to the capacity for K = 0, 1, 2, 3: default 0.00, 0.22, 0.02, 0.91 s; library 0.67, 1.26, 0.02, 0.72; warm 0.00, 0.01, 0.33, 2.90; stages 0.04, 0.48, 0.47, 1.56; joint 0.01, 0.09, 0.31, 3.97. An earlier pilot with one run of 30,000 layouts per method made the patterns look much better (168 of 180 against 108 for stages). With equal CPU time and restarts most of that lead is gone. So a gain, if there is one, is one of seconds.

**If default is not better,** the simpler conclusion is reported: search with restarts is enough.

**Known in advance and not a test:** the envelope limits (15, 19, 20, 22 items for K = 0 to 3) hold for every inventory on these lists. Capacities can only be equal to them or lower. The patterns' cells come from the envelope's optima. Choosing them cost CPU time once (reported with the results).
