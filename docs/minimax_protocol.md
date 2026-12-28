# Protocol: capacity of mixed inventories, and what an arrangement method reaches of it

Written before inventories mixed104 to mixed119 were generated or looked at. Methods, sizes, budgets and seeds below are fixed by the commit that adds this file. Development used mixed0, mixed1, mixed2, identical items, and made-up class mixes (`mix-S-F-seed`).

**Route lists:** items of three widths and five height ranges (`MIXED_BINS=5`), 5 mm margin, set-down in all 36 cells, file hash `a052cd373da2bb56`. Chosen on development data because the earlier two height ranges lose capacity (13, 17, 19, 21 items for K = 0 to 3 against 15, 19, 20, 22 for all three development inventories). The cell sets of the envelope for all 15 classes are already known. So the lower limits hold for the new inventories before they are generated; what is open is whether each inventory reaches them.

## What is fixed when N changes

An inventory is an ordered list of 25 items. Size `n` means its first `n` items. So sizes are nested, `K*(I_n)` cannot fall with `n` (S2 in [minimax_formulation.md](minimax_formulation.md)), and "the most items that can be served within K" is well defined for each inventory.

## Questions

1. **Gap.** For each of the 16 inventories and K = 0, 1, 2, 3: is the capacity settled exactly (an arrangement at `n`, a proof that `n + 1` is impossible)? Limit: 1800 s of CPU time per undecided size. An unsettled case is reported as an interval.
2. **Tightness.** Does the capacity of the inventory equal the capacity of the envelope of its classes? Expected from development: yes in all cases. A single counterexample is reported as such.
3. **Methods.** At the capacity found in 1, how many items short does each method end? A method is given `n = capacity`, then one item less, until it finds an arrangement within K, at most four items less. Budget: 30 000 arrangements scored per size, the same scorer for all, three seeds. `aisles` and `greedy` have no seeds.

## Methods

random, aisles, greedy, climb (the optimiser of the earlier phases), cells (envelope, then items in random order), assign (random cells), joint (annealing over cells and assignment together), stages (cells with envelope items, then assignment: the upper half of the proposed method). They are defined in `sim/compete.py`.

## Comparisons

- **Primary:** stages against climb, items short of the capacity, averaged over K and seeds within an inventory. The unit is the inventory (16). Exact two-sided sign test, ties dropped, at 0.05, and the mean difference with a 95% bootstrap interval over inventories.
- **Secondary, no claim of significance:** stages against joint (does splitting the choice cost anything or help), stages against cells and against assign (what each choice is worth alone), CPU time to an arrangement.

Expected from three development inventories (mean over K): stages 0.17 items short, joint 0.28, climb 0.86, random 3.4, greedy and aisles 4 to 5, cells alone 4.9, assignment alone 5.0. Most of what stages loses is at K = 0.

## What this does not test

Whether arrangements work in simulation. Layouts for execution are chosen separately, and every attempt is reported. The capacities hold for the route lists, a restricted set of motions on a grid.

## Descriptive study of the mix

Made-up lists of 25 items with a share of 0, 50 or 100% short items and 0, 50, 80, 92 or 100% fat ones, one draw each, K = 0, 1, 2, the envelope built from the classes that occur. Question: from which mix on is the envelope no longer reached?

## Added on 28 December, after the results were seen

1. The first start of the test run lacked the setting for five height ranges. It gave wrong classes and lower capacities for mixed104 and was stopped. The run was repeated with the frozen setting, and the program now refuses such lists.
2. The seeds of the method comparison did not depend on the inventory. Since the first step of `stages` does not see the inventory either, its three searches were the same in all 16. The comparison was repeated with draws of their own for every inventory, size and K (`conf_comp2`). Both runs are in `results/minimax.json` (`methods_as_frozen`, `methods`). The primary result is the same: 16 of 16.
3. `climb` has the moves and the rule of the earlier optimiser, but one random start and 30 000 evaluations instead of good starts and 100 000. It should have been described as plain hill climbing.
4. The limits were known before the test. The test asks only whether the inventories reach them.
