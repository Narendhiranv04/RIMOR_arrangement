# Serving every item of a shelf the arm has really stocked

**Complete-shelf success went from 0 of 200 to 168 of 200 held-out stockings, with the layouts and the relocation limits unchanged.** The gain comes from planning the stored paths on shelves the arm has stocked, planning again on the shelves that defeat them, and correcting how items are handed over. Joint path choice, the method proposed for this phase, added nothing: independent choice serves exactly as many complete shelves in all four inventories.

A shelf counts only if all 20 items were set down successfully and each of the 20 requests, started from the same recorded state, succeeds within the limit K. K is 2 for the uniform set and 3 for the mixed sets. No request was left out and no limit was raised.

![Complete shelves by method](figures/loaded_shelves.png)

## Main result

50 new stockings per inventory. The number, the seeds and the policies were fixed before any of them was run.

| Inventory | K | First paths | Independent choice | Joint choice | Requests, first → stored | Relocations per 20 requests |
|---|---|---|---|---|---|---|
| Uniform | 2 | 0 | 46 (81 to 98%) | **46** | 68.1 → 99.5% | 18 → 19 |
| mixed0 | 3 | 0 | 40 (66 to 90%) | **40** | 64.9 → 98.9% | 22 → 20 |
| mixed1 | 3 | 0 | 43 (73 to 94%) | **43** | 67.9 → 99.1% | 25 → 25 |
| mixed2 | 3 | 0 | 39 (64 to 89%) | **39** | 58.4 → 98.1% | 21 → 22 |

- **Primary contrast, joint against independent: 0 points in every inventory.** The planned target of +20 points is not met by joint choice. With 50 shelves and no disagreement, a true difference of up to about 8 points either way is not excluded.
- **Against the archived first paths** the gain is 78 to 92 points, with exact paired lower bounds of at least 62 points.
- First paths already pass 58 to 68% of single requests. With 20 requests per shelf that still means no complete shelf at all.

## Why joint choice cannot help here

Let `A[s,t,p]` be 1 if path `p` serves target `t` on practice shelf `s`. The assignment asks for one path per target that maximises the shelves on which every target is served. This is a sample-average chance constraint, a standard problem. It is solved exactly by combining targets one at a time and keeping only the largest sets of shelves that are still possible (`sim/choice.py`, checked against brute force on 400 random cases).

Independent choice loses at most the sum of the targets' misses, and joint choice cannot beat the worst single target. So the gain on the practice shelves is at most

> (sum over targets of the best path's misses) − (the largest of them).

It is zero when at most one target lacks a perfect path. After repair that is nearly the case: the bound is 0, 1, 0 and 1 of 32 practice shelves for the four inventories. The two methods then differ in at most one path per inventory, always a tie that joint choice breaks in favour of fewer relocations. **Better candidates made the choice easy; a better choice could not make up for poor candidates.** Before repair, joint choice was no better either.

## What each part contributes

20 of the 50 stockings, the same ones for every row.

@@PARTS@@

![Failures per item](figures/loaded_failures.png)

- **Planning on a stocked shelf.** Loading leaves items 3 to 6 mm (median) from their cells, up to 16 mm, and mostly in the same direction each time. An item also slides a few millimetres along the fingers when it is gripped. The planned 3 cm of travel past the opening is used up, and the item tips before it is out: tipping is the first cause of failure in every inventory. Paths planned at the mean practice pose, with the slide and a longer way out, fix most of this. The planner also assumed that boxes stand square to the shelf, which they do not after loading.
- **Repair.** For each target without a perfect path, new paths are planned from the exact states of the shelves that defeat the best one, and scored on all practice shelves.
- **Hand-over.** Boxes are now handed over with flat sides against the fingers. One mixed0 item uses another loading path, and one uniform item is handed over 4 mm further out. Failed loadings went from 4 of 80 to 0 of 200. With the archived loading, the same stored paths complete 14, 1, 6 and 3 of 20 shelves. Those paths were planned for the corrected loading, so this comparison favours the correction.
- **More practice shelves** (32 instead of 16) made no clear difference.

## Does planning at request time do better? No

Every request on 6 test shelves per inventory was planned again from the true poses in the simulator. This information is privileged: a real system would have to measure it. The planner also tried its plans in simulation before keeping one, with nominal friction and a limit of 200 CPU seconds per attempt.

| | Uniform | mixed0 | mixed1 | mixed2 | All |
|---|---|---|---|---|---|
| Stored paths | 4 | 6 | 6 | 4 | **20 of 24** |
| Planned again | 2 | 4 | 3 | 1 | 10 of 24 |
| Planned again, stored path if none was found | 4 | 4 | 5 | 4 | 17 of 24 |

Planning again takes 14 to 22 CPU seconds per request (median), up to 541, and found no plan in 17 of 480. A stored path costs nothing at request time and has been tried on 32 shelves. A fresh plan has been tried once.

A selector that picks among stored paths from the observed poses was not built. With perfect hindsight, the libraries could serve 31, 32, 32 and 31 of 32 practice shelves, against 31, 28, 32 and 30 for the fixed choice. Only mixed0 leaves room for it.

## Strongest objection: the disturbances are assumed

Each stocking varies how items sit in the hand (about 2.5 mm along the fingers, 0.5 mm across, 2 degrees) and friction (±20%). **These sizes were chosen, not measured on hardware.** With all of them doubled, the same frozen paths complete far fewer shelves:

| | Uniform | mixed0 | mixed1 | mixed2 |
|---|---|---|---|---|
| Assumed sizes | 46 of 50 | 40 of 50 | 43 of 50 | 39 of 50 |
| Doubled | 4 of 15 | 1 of 15 | 3 of 15 | 4 of 15 |

All 60 of those stockings loaded, and 86 to 93% of single requests still pass. The headline therefore holds for this population only. Measuring the real hand-over error comes before any claim about a robot.

## Other limits

- **Stricter checks fail.** No shelf passes all 20 requests with no part of an item swinging back over the front edge. Without any contact allowed, only mixed2 has complete shelves (18 of 50). The historical score allows 0.5 mm of contact. No other item drifts more than 4 mm on any complete shelf.
- **What still fails.** One or two items cause most lost shelves: (1,1) in mixed0 (6 of 10) and (3,3) with (4,3) in mixed2 (7 of 11). In mixed2, item (3,3) lands 4 to 7 mm to one side on those shelves. That is spread, not a constant offset, so no fixed correction removes it.
- **Layouts were not searched again.** The paths and the loading left 8 to 22 points to gain, and judging one more layout costs about 5 CPU hours of practice. Whether another layout is less sensitive is open. The four layouts and their relocation counts are those of the earlier phases.
- **Practice and test share the simulator,** the item models and the kind of disturbance. Only the random draws differ.
- **Baselines used fewer practice shelves.** The policies without repair were chosen on 16 shelves, the final ones on 32. The repaired policies chosen on 16 are in the table, for a like-for-like comparison.
- **Mixed baselines used 4 candidates per recipe,** the uniform ones up to 6.
- **What a stronger claim needs.** To find a true difference of 5% against 1% of shelves between two methods takes about 280 paired stockings; 3% against 1% takes about 750. To show at least 95% complete shelves with 95% confidence takes 59 stockings without any failure.

## The older stress tests

@@HIST@@

**Why item (2,0) hit its neighbours.** @@EARLY@@

## Two replays

@@FILMS@@

## Closest earlier work

Joint choice under sampled uncertainty is sample average approximation for joint chance constraints ([2022](https://arxiv.org/pdf/2205.03370), [2019](https://arxiv.org/pdf/1903.10621), [2022](https://arxiv.org/pdf/2210.11889)). Planning for motion uncertainty from sampled outcomes goes back to the [Stochastic Motion Roadmap](https://calmr.berkeley.edu/papers/rss-Alterovitz2007_RSS.pdf); choosing actions by simulating them under uncertainty is used for [grasping in clutter](https://arxiv.org/pdf/1711.09604). Shelf layouts that ease retrieval were studied as [optimal shelf arrangement](https://arxiv.org/abs/2206.08607). Planning again on the scenarios that break the current solution resembles scenario and counterexample-guided methods. **No algorithm here is claimed as new.** A short search found no work that scores complete shelves stocked by the same arm, which is not proof that none exists.

## Validation

- **The supplied patch was not available.** The file with the stated SHA-256 was not found, only the assignment. The intended repairs were written directly: targets must be in the layout and the original item must be the one delivered, relocations are counted in the replay and checked against K, missing or duplicate rows stop a report, and older commands accept mixed layouts. The scorer `checks/corridor.py` and the planner source are unchanged.
- **Full state.** Every request starts from the recorded simulator state, identified by its hash. A reused simulator gives bit-identical results to a new one for a box, a cylinder and a request with two relocations.
- **Fail-closed.** Every table above has all of its rows. Two scoring gaps found during practice stopped the run instead of shrinking the sample.

@@REVIEW@@

## Compute

@@CPU@@

## Reproduce

`S.json` names the layout, inventory, K, tables and first paths. `T` holds the archived loading paths. The same commands apply to each inventory; the shelf and row folders are new for each loading.

```
python checks/test_trials.py && python checks/test_quick.py
python -m sim.shelves --layout L.json --inventory mixed0 --traces T --tag mixed0/ --split practice --square --swap swap.json --n 32 --out shelves/mixed0
python -m sim.trials make   --setup S.json --recipes nominal,loaded --shelves shelves/mixed0 --n 16 --out lib/mixed0
python -m sim.trials score  --setup S.json --lib lib/mixed0 --shelves shelves/mixed0 --n 16 --out rows/mixed0.jsonl
python -m sim.trials repair --setup S.json --lib lib/mixed0 --shelves shelves/mixed0 --n 16 --rounds 2 --out rows/mixed0.jsonl
python -m sim.trials score  --setup S.json --lib lib/mixed0 --shelves shelves/mixed0 --n 32 --together --out rows/mixed0.jsonl
python -m sim.trials repair --setup S.json --lib lib/mixed0 --shelves shelves/mixed0 --n 32 --first 5 --rounds 2 --out rows/mixed0.jsonl
python -m sim.trials freeze --setup S.json --lib lib/mixed0 --shelves shelves/mixed0 --n 32 --rows rows/mixed0.jsonl --recipes all --out policy.json
python -m sim.shelves --layout L.json --inventory mixed0 --traces T --tag mixed0/ --split test --square --swap swap.json --n 50 --out shelves/mixed0
python -m sim.trials test   --setup S.json --shelves shelves/mixed0 --split test --n 50 --policies policy.json --out rows/test.jsonl
python -m sim.trials report --setup S.json --shelves shelves/mixed0 --split test --n 50 --policies policy.json --rows rows/test.jsonl --out r/mixed0.json
python -m sim.reliability   --reports r/*.json --contrasts contrasts.json --shown shown.json --out checks/loaded_shelves.json --to docs/figures
```

The uniform set uses `--shift shift.json` with `{"4,3": -0.004}` instead of `--square --swap`; mixed1 and mixed2 use `--square` alone. `swap.json` is `{"2,3": "lib/mixed0/r2c3/a0.npz"}`. An interrupted command continues when given again.

## Where the gain came from

**Better motion choices, in the sense of better candidate paths,** are the largest part: with the corrected loading, they alone take complete shelves from 0 to 39–46 of 50. **Placement correction** is needed as well, clearly so for the mixed sets. **Better layouts** played no part, because none was changed. **Additional online computation** did not help.
