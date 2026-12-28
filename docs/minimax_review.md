# How many items for how many relocations: exact capacities and arrangements that reach them

**The trade-off is settled on the arm's grid, for identical and for mixed items.** At most 15, 18, 21, 22 and 24 identical cylinders fit so that every one can be fetched within 0, 1, 2, 3 and 4 relocations. Mixed inventories reach 15, 19, 20 and 22 for 0 to 3. That includes all 16 inventories of a test fixed beforehand. **Executed in simulation:** 18 cylinders within 1 relocation, 22 within 3, and mixed sets of 20 within 2, where three were needed before.

These are limits for a restricted set of motions, not for the arm. See [What holds how far](#what-holds-how-far).

![Capacity by relocation limit, and what each method reaches of it](figures/minimax.png)

Definitions and proofs: [minimax_formulation.md](minimax_formulation.md). The step from arm motion to lists of cells: [minimax_mapping.md](minimax_mapping.md). The fixed test: [minimax_protocol.md](minimax_protocol.md). Data: [results/minimax.json](../results/minimax.json).

## Two questions, one answer

Fewest relocations for N items, `K*(N)`, and most items for K relocations, `N*(K)`, are the same staircase read from two sides. Taking an item away never makes the others harder to fetch or the shelf harder to load (S1), so `K*(N) ≤ K` exactly when `N ≤ N*(K)`. For mixed items this needs nested inventories: N items are the first N of a fixed list.

## Method

1. **Lists.** All arm configurations on a grid are turned once into lists of cells that must be empty for each move. A retrieval question then takes about a microsecond.
2. **Cells.** All sets of N cells are decided by conflicts. When some item cannot be fetched within K, the occupied cells are reduced to a smallest set that still blocks it. No arrangement contains that set. Disjoint conflicts bound the number of items that still fit, and the search branches on one of them. A conflict comes only from a finished search on the lists, never from a time limit or a planner that found nothing.
3. **Items.** Every item is first replaced by an *envelope item*: it blocks as little as the narrowest class and may move like any class. What is impossible for envelope items is impossible for every inventory of these classes. The cell sets that remain are listed once and then hold for all inventories.
4. **Assignment.** The real items are placed on these cell sets, by annealing or, if that fails, by exact search with shared conflicts.
5. **Execution.** `sim.realise` goes through the optimal arrangements until every request and every loading step works in simulation and each stored request also works in a second, separate execution.

## Identical cylinders

36 mm wide, 150 mm high, 5 mm clearance. One thread. "None" is a finished proof.

| K | Most items | Arrangements of that size | One item more | CPU s for the proof | Executed |
|---|---|---|---|---|---|
| 0 | **15** | 1 | none at 16 | 0.2 | not reached: the arrangement fails at one item |
| 1 | **18** | 70 | none at 19 | 4 | **18**, all 18 requests |
| 2 | **21** | 2 | none at 22 | 11 | 20 (earlier phase). At 21 both arrangements fail at two items |
| 3 | **22** | 883 (finer grid) | none at 23 | 310 | **22**, all 22 requests |
| 4 | **24** | at least 1 | none at 25 | 2,054 | not tried |

So `K*` is 0 up to 15 items, 1 for 16 to 18, 2 for 19 to 21, 3 for 22 and 4 for 23 and 24.

- **Settled before, faster now.** The earlier exhaustive search needed 8 threads for 117, 84 and 38 s at 20, 21 and 22 items with K = 2. The new one takes 56, 23 and 11 s on one: 17 to 30 times less. K = 3 and 4 were out of reach: the plain search finished 12 of 560 parts in 480 s.
- **Same result three ways.** With 8 mm clearance: 14, 17, 20, 22. With generous rules for gripping and leaving: 15, 18, 21, and 22 or 23 (23 was not settled). With a grid 1.5 times finer in space and 1.7 times in joint 7: 15, 18, 21, 22 again, and the same arrangements up to K = 2.
- **Mean.** Among the best arrangements we take the one with the fewest relocations in total: 0.39 per request for the executed 18, 1.14 for 22.

## Mixed items

Items of three widths and five height ranges, 63 to 178 mm high, cylinders and boxes. Development: mixed0 to mixed2. Test: mixed104 to mixed119, not generated before the protocol was committed.

| K | Limit for any mix | 16 test inventories | 3 development inventories |
|---|---|---|---|
| 0 | 15 | 15 in all | 15 in all |
| 1 | 19 | 19 in all | 19 in all |
| 2 | 20 | 20 in all | 20 in all |
| 3 | 22 | 22 in all | 22 in all |

- **All 64 cases are settled with no gap**, in 6 CPU seconds for the 16 inventories together, after 870 s for the envelope, once.
- **An item mix costs no capacity if it is placed well.** Every inventory reaches the limit of the envelope. That needs both choices, as the methods below show.
- **It ends when almost all items are fat.** With made-up mixes the limit was reached with up to 80% fat items in most cases. With 92% fat ones capacity falls to 14 (K = 0) and 17 (K = 1), with only fat ones to 14, 16 and 19. All items short: 13, 17 and 19 or 20. One of 45 such cases stayed open (16 to 20).
- **Correction to earlier results.** Mixed sets of 20 were reported to need up to three relocations. That came from rounding heights to two classes. With five, two are enough, and it was executed for mixed0, mixed1 and mixed2.

## Methods

The same 30,000 arrangements scored by the same test, three seeds, at the proven capacity of each inventory. If a method fails there it tries one item less, at most four less.

| Method | Reached the capacity, K = 0, 1, 2, 3 (of 48) | Items short, mean | CPU s |
|---|---|---|---|
| **Cells first with envelope items, then items** | 15, 48, 48, 48 | **0.18** | 9 |
| Cells and items together | 30, 26, 45, 32 | 0.33 | 99 |
| Optimiser of the earlier phases | 19, 3, 20, 9 | 0.87 | 140 |
| Random arrangements | 0, 0, 0, 0 | 3.50 | 680 |
| Greedy, widest first (one run each, of 16) | 0, 0, 0, 0 | 4.31 | 2 |
| Cells only, items at random | 0, 0, 1, 0 | 4.84 | 33 |
| Items only, cells at random | 0, 0, 0, 0 | 5.00 or more | 1,130 |
| Two aisles (one run each, of 16) | 0, 0, 0, 0 | 5.00 or more | 0 |

- **Primary comparison, fixed beforehand:** cells first against the earlier optimiser, 0.69 items (95% interval 0.63 to 0.75), better in 16 of 16 inventories, p = 0.00003.
- **Splitting the choice helps.** It beats searching both together by 0.15 items (0.06 to 0.25; 12 inventories to 2) with a tenth of the time. Neither half alone is worth much.
- **At K = 0 it is worse than searching together** (0.73 against 0.38 items short): only 4 cell sets of 15 exist, and annealing often misses them. The full method lists them and has no such gap.
- **Random restarts of plain annealing also find most optima.** What the exact part adds is the proof that they are optima, and the list of all of them for execution.
- The 16 inventories come from one generator and all have the same capacities. They are one kind of shelf, not 16 kinds.

## What each part of the search is worth

CPU seconds for the proof that one more item is impossible, one part changed at a time.

| | K = 1, 19 items | K = 2, 22 items | K = 3, 24 items |
|---|---|---|---|
| **As used** | 3.8 | 11 | 112 |
| No memory of conflicts | 2.0 | 197 | more than 600 |
| 200 conflicts instead of 4,000 | 0.6 | 11 | 167 |
| 20,000 conflicts | 12 | 24 | – |
| No bound from disjoint conflicts | 12 | 43 | – |
| Conflicts not handed down | 1.6 | 9.7 | – |
| Smallest of four conflicts | 4.1 | 11 | – |
| Cell by cell, no conflicts | 1.6 | 145 | – |
| … plans reused as certificates | 1.1 | 117 | – |
| … and conflicts learned | 9.4 | 189 | – |

– : not run. One thread; the time limit was 600 s.

- **Remembering conflicts** is what makes K ≥ 2 possible. At K ≤ 1 it costs more than it saves.
- **Packing disjoint conflicts** saves a factor of 3 to 4.
- **Handing conflicts down to child nodes** did not pay at K = 1 and 2. We kept it because it was fixed before this table was made.
- **Lists instead of tables** save about four orders of magnitude per question.

## Execution in simulation

Every arrangement tried is counted. A layout is given up at its first request without a working plan.

| Items | K | Arrangements tried | Result | Second execution | Loading |
|---|---|---|---|---|---|
| 14 and 15 cylinders | 0 | 2 of 5, and the only one | none works | | |
| 17 cylinders, 8 mm | 1 | 23 of 136 | none works | | |
| 18 cylinders, 5 mm | 1 | 19 of 70 | **works** | 18 of 18 | 18 of 18 |
| 21 cylinders | 2 | both | 19 of 21 requests in each | | |
| 22 cylinders, 8 mm | 3 | 2 of 8 | none works; 20 of 22 requests | | |
| 22 cylinders, 5 mm | 3 | 2 of 280 | **works** | 22 of 22 | 22 of 22 |
| mixed0, 20 items | 2 | 2 | **works** | 20 of 20 | 20 of 20 |
| mixed1, 20 items | 2 | 4 | **works** | 20 of 20 | 20 of 20 |
| mixed2, 20 items | 2 | 1 | **works** | PENDING | PENDING |

Arrangements not tried were passed over because an item had only plans that had failed before. That is experience with one planner, not a proof. Six cases (mixed104 with 20 items, mixed sets with 22, and fewer cylinders for K = 0) are PENDING.

- **The back rows are the weak spot.** Failures are almost all in the two back rows, where the lists are least reliable: single ways there are realised in 5 of 18 cases, further forward in 19 of 22.
- **Requests start from exact positions.** From the positions where the arm's own loading leaves the items, up to 12 mm off, the stored paths serve 14 of 22 requests and, for the first plan at 18 items, 6 of 18. Planning for that is the subject of the earlier phases and was not repeated here.
- **One result was withdrawn.** A first plan for 18 items passed the check while planning, then one stored path failed in the second execution. Since then both must pass. The arrangement shown is another one, the 19th tried.

## What holds how far

| Statement | Valid for |
|---|---|
| Capacities, "none at N + 1", arrangements lists | exact for the lists; the lists are complete for the tables |
| The same on a finer grid | checked for identical items, K = 0 to 3 |
| "Impossible" for the arm on any path | only from a weaker model: 20 or more cylinders need at least 1 relocation (earlier phase), 26 or more at least 2, 30 or more at least 3 |
| Arrangement works | executed twice in simulation from exact positions, never on a robot |

So for the arm itself the optimum at 20 cylinders lies between 1 and 2, and at 22 between 1 and 3. The gap is not in the search but in the model of what the arm cannot do. A second planner found a path in 2 of 24 cases that the lists call blocked.

## Is it new?

**Not new:** relocation graphs and minimum constraint removal, learning from minimal conflicts, bounds from disjoint conflicts, relaxation and assignment as in Benders decomposition, reachability compiled into lists. Fewest relocations in the worst case over arrangements is known without an arm: Gue (2006) for storage density against retrieval depth, and Geft, Bekris and Yu (2025) for a grid with one open side. There the optimum for this shelf and K = 0 is 24 items; the arm reaches 15.

**We found no earlier work with** exact capacities for a real arm's reach, relocations inside the shelf, and mixed items, or the observation that the choice splits into an envelope problem and an assignment without loss. Gue (2006) was read as an abstract only.

**Ready for a paper?** Not yet. It is one shelf, one arm, one item generator and one simulator, limits on a grid, and no robot. The algorithmic part is a good combination of known ideas, and the envelope result is the most interesting piece. It needs other shelves and arms to be more than an observation.

## Limits of this study

- **Compute:** COMPUTE of 48 CPU hours.
- **Worker limit exceeded.** For about an hour (14:25 to 15:26) four to five workers ran instead of the agreed three, so with the other project up to eight instead of six.
- **A bug found by the tests:** with two relocations left, plans that need only one were skipped, which could give a false "impossible". Fixed; all limits for K ≥ 2 were computed again and did not change.
- **A run thrown away:** the first test run was started with the wrong number of height classes and gave lower capacities. The program now refuses such lists. No method or setting changed.
- **Stopped:** a finer version of the weaker model for continuous motion, and K = 3 with generous rules at 23 items.
- Items are set down at cell centres only, nothing leaves the shelf but the target, and friction and pose errors play no part.

## Next experiment

**Close the gap between grid and arm for the conflicts that carry the proof.** The proof at 19 cylinders and K = 1 rests on a finite list of conflicts. Give each to a planner without a grid. If it finds a path, add that way to the lists and prove again; if not, try to certify it. The result is either a higher capacity or a limit that holds for the arm. That decides whether the staircase is a property of the arm or of the grid.

## Commands

```
python -m sim.arm --out tab5 --margin 0.005 && python -m sim.arm --out tab5/flat --margin 0.005 --flat && python -m sim.front --tables tab5
python -m sim.routes --tables tab5 --out strict5.json                                                       # --relaxed: generous rules
python -m sim.bound --routes strict5.json --moves 0 1 2 3 4 --top 25 --out cap.json                         # capacities and all best arrangements
python -m sim.bound --routes strict5.json --moves 2 --items 22 --ablate --threads 1 --out ablation2.json
ARM_MM=5 ARM_NPHI=120 python -m sim.routes --tables fine5 --out fine.json                                   # tables built with the same two settings
GRID_MM=2.5 python -m sim.outer --out outer.json                                                            # weaker model, limits for every motion
python -m sim.audit edges|yes|no|certified ...

export MIXED_BINS=5
python -m sim.mixed build --out m_a --front tab5 --margin 0.005 && python -m sim.mixed harden --tables m_a --out m_b --margin 0.005
python -m sim.mixed compile --tables m_b --margin 0.005 --dests all --out mixed.json
python -m sim.joint --routes mixed.json --inventory mixed104,mixed105 --stairs 0 1 2 3 --sets sets.json --out stairs.json
python -m sim.compete --routes mixed.json --stairs stairs.json --seeds 3 --evals 30000 --out methods.json
python -m sim.realise --routes mixed.json --cells sets.json --inventory mixed0 --moves 2 --items 20 --tables m_b --out r/mixed0
python -m sim.replay --layout r/mixed0/layout.json --traces r/mixed0/witness_traces --tag L001/ --inventory mixed0 --out r/mixed0/replay.jsonl       # tag: in layout.json
python -m sim.summary --identical cap.json --mixed stairs.json --methods methods.json --runs r/mixed0 --out results/minimax.json --figure docs/figures/minimax.png
python checks/test_bound.py
```
