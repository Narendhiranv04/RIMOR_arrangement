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

## Part B. Where to spend geometry: a new shelf every time

Fixed on 29 December, before any shelf below was built.

**Question.** The method asks the box tables only what a proposed layout needs, takes every item that fails, and keeps the smallest set of cells that explains each failure. Does this close the capacity sooner than simpler ways of asking?

**Domain.** The arm's motions on the 7.5 mm grid at another shelf (`sim/moved.py`). Intervals are statements about this grid, for all methods alike. No simulation. This is one arm: it tests the method on other shelves, not on another robot.

**Shelves.** 24, drawn by `sim.moved --draw 0` to `--draw 23`: up to 40 mm nearer or 20 mm farther, up to 40 mm lower or higher, ceiling up to 25 mm lower, 4 to 7 mm clearance. K = 0 on all, K = 1 on the first eight.

**Runs.** Each method starts at 18 items (K = 0) or 21 (K = 1), proves "none", goes one item down and stops at the first layout found. 120 s of CPU at K = 0, 1800 s at K = 1. The order of the methods is random for each shelf. After each step the time and the number of questions to the geometry are written down, so the same runs give the comparison at equal time and at equal questions. Building the tables (about 110 s per shelf) is the same for all and is left out.

| Method | How it asks | K |
|---|---|---|
| conflicts (proposed) | all items of the proposed layout that fail | 0, 1 |
| one | only the failing item farthest back | 0, 1 |
| random | failures of random layouts, the search is asked in between | 0, 1 |
| frequent | the failing item whose cell has the most conflicts | 0 |
| robin | every question from cell to cell in turn | 0 |
| static | all smallest blocks first, then the search, as with route lists | 0 |

**Primary comparison:** conflicts against `one`, CPU time until the capacity is closed at K = 1, 1800 s if it is not. Unit: the shelf (8). Exact two-sided sign test and the ratio of geometric means with a 95% bootstrap interval over shelves. With eight shelves only 8 of 8 gives p < 0.05, so the test is weak and the ratio matters more. The proposed rule is kept if its geometric mean is at least 1.2 times shorter; otherwise the simplest method within that factor is recommended.
**Secondary:** the same at K = 0 (24 shelves); share of intervals closed and mean width at fixed times and fixed numbers of questions; capacities of the shelves.
**Finer boxes everywhere** cannot be run to the end. Its cost for the certified model is estimated from the number of open boxes and the measured time per part, and labelled as an estimate.

**Pilot** (three known shelves, K = 0): conflicts 10 s, one 13, random 14, robin 13, frequent 15, static not finished after 120 s. K = 1 on one shelf with 1200 s: conflicts closed at 1187 s, one and random had only excluded 20 items, frequent and static nothing. So a gain of 10 to 50% is expected, not one of an order of magnitude.

## Part C. Execution of 20 mixed items with two relocations

Fixed on 29 December, before any of these inventories was planned.

**Inventories.** mixed120 to mixed125 and hard100 to hard105: the first six of each half of part A, chosen before their results were known to matter here. Part A has shown that the lists contain arrangements of 20 items at K = 2 for all of them.

**Planning.** `sim.realise` with 5 mm clearance: arrangements with the fewest relocations in total first, 300 s of CPU per request, 5400 s per inventory, exits 60, 45 and 30 mm in front of the shelf, the open hand 1 mm clear of the item it comes for. An arrangement counts only if all 20 requests are planned, executed, and executed a second time from the cell centres, and all 20 loading steps work. Every attempt is written down.

**The shelf as the arm stocks it.** For each arrangement found: the arm loads all 20 items one after the other (`sim.settled`), each handed over upright in the hand in front of the shelf. All requests start from copies of the one state that results. First the stored paths are used. Requests that miss are planned again from the settled positions, at most three plans, 300 s each, same K. Nothing is reset within a request.

**Reported, each in its own column:** list model; planned and executed from exact positions; stored paths from the stocked shelf; with planning again; complete shelves (20 of 20); the strict score (no contact, drift at most 4 mm, no way back over the front). Main number: inventories with a complete arrangement from exact positions, of 12. Second: share of requests served from the stocked shelf, mean over inventories with a 95% bootstrap interval over inventories.

**Pilot** (development, stored arrangements): mixed104 11 of 20 with stored paths, 19 with planning again; mixed0 13 and 17. Expected cost: about 25 min of CPU per inventory, 5 h in all.

**None of this says anything about a real robot.** Friction, masses, sensing and hand-over are nominal.
