# Serving every item of a shelf that the arm stocked, in simulation

**On 50 held-out stockings each, complete-shelf success went from none to 46, 40, 43 and 39 for the four inventories, with the layouts and the relocation limits unchanged.** This holds for the assumed hand-over errors only: with those doubled, 12 of 60 stockings are served completely. The gain comes from better candidate paths (a longer way out, an allowance for slip, stocked shelves as the start, and planning again on the shelves that defeat a path) and from correcting how items are handed over. Joint path choice, the method proposed for this phase, is no better than independent choice with the final paths.

A shelf counts only if all 20 items were set down successfully and each of the 20 requests, started from the same recorded state, succeeds within the limit K. K is 2 for the uniform set and 3 for the mixed sets. No request was left out and no limit was raised.

![Complete shelves by method](figures/loaded_shelves.png)

## Main result

50 new stockings per inventory. The number and the seeds were fixed before any of them was run, and each inventory's policy before its own test shelves were loaded. The four inventories share the same 50 draws of the disturbances, so they are not independent and their counts are not pooled.

| Inventory | K | First paths | Independent choice | Joint choice | Requests, first → stored | Relocations per 20 requests |
|---|---|---|---|---|---|---|
| Uniform | 2 | 0 | 46 (81 to 98%) | **46** | 68.1 → 99.5% | 18 → 19 |
| mixed0 | 3 | 0 | 40 (66 to 90%) | **40** | 64.9 → 98.9% | 22 → 20 |
| mixed1 | 3 | 0 | 43 (73 to 94%) | **43** | 67.9 → 99.1% | 25 → 25 |
| mixed2 | 3 | 0 | 39 (64 to 89%) | **39** | 58.4 → 98.1% | 21 → 22 |

- **Primary contrast, joint against independent: 0 points in every inventory.** The planned target of +20 points is not met by joint choice. For the uniform set both choose the same paths. For the others, 50 shelves without any disagreement do not exclude a true difference of about 8 points either way.
- **Against the archived first paths** the gain is 78 to 92 points. The exact paired 95% intervals start at 71, 56, 63 and 54 points.
- First paths already pass 58 to 68% of single requests. With 20 requests per shelf that still means no complete shelf at all.

## Why joint choice brings so little

Let `A[s,t,p]` be 1 if path `p` serves target `t` on practice shelf `s`. The assignment asks for one path per target that maximises the shelves on which every target is served. This is a sample-average chance constraint, a standard problem. It is solved exactly by combining targets one at a time and keeping only the largest sets of shelves that are still possible (`sim/choice.py`, checked against brute force on 400 random cases).

Independent choice loses at most the sum of the targets' misses, and joint choice cannot beat the worst single target. So the gain on the practice shelves is at most

> (sum over targets of the best path's misses) − (the largest of them).

It is zero when at most one target lacks a perfect path. After repair that is nearly the case: the bound is 0, 1, 0 and 2 of 32 practice shelves, and the exact joint optimum gains none of it. The two methods differ in at most one path per inventory, always a tie that joint choice breaks in favour of fewer relocations.

The bound covers the practice shelves only. Three checks look beyond them:

- **Final paths, test shelves:** the same number of complete shelves in all four inventories.
- **Policies chosen on 16 practice shelves, test shelves:** joint against independent gives 35 and 35, 39 and 39, 39 and 42, and **38 and 26** of 50. The last one, mixed2, is a gain of 24 points (exact paired interval 4 to 40). It comes from one item: for (1,3), eleven paths tied at 14 of 16 on practice, independent choice took the first by name, and joint choice took another of them. On the test shelves those two paths serve 36 and 48 of 50. With 32 practice shelves the tie is gone and so is the gain. The comparison was extended from 20 to 50 shelves after the review pointed out that it was missing.
- **Repeated splits of the 32 practice shelves,** choosing on 4, 8 or 16 and judging on the rest, 2,000 times: joint choice is between 0 and 2.5 points worse on average, never better. The splits overlap, and part of the paths were made on these shelves.

So joint choice can help or hurt when practice data are few, and this study shows no systematic gain. More practice shelves are the simpler remedy.

## What each part contributes

20 of the 50 stockings, the same ones for every row.

| Complete shelves of 20, corrected loading | Uniform | mixed0 | mixed1 | mixed2 |
|---|---|---|---|---|
| First paths | 0 | 0 | 0 | 0 |
| One path per item, planned at the mean stocked pose, no choice | 15 | 1 | 12 | 3 |
| Choice among paths planned at cell centres | 12 | 0 | 0 | 0 |
| Choice among both kinds | 11 | 7 | 11 | 10 |
| + repair, 16 practice shelves, independent / joint | 13 / 13 | 16 / 16 | 17 / 16 | 12 / 16 |
| + 32 practice shelves and further repair, independent / joint | **18 / 18** | **17 / 17** | **17 / 17** | **16 / 16** |
| *The final paths with the archived loading, joint* | *14* | *1* | *6* | *3* |

Differences of a few shelves between neighbouring rows are within chance.

![Failures per item](figures/loaded_failures.png)

- **What planning must allow for.** Loading leaves items 3 to 6 mm (median) from their cells, up to 16 mm, and mostly in the same direction each time. An item also slides a few millimetres along the fingers when it is gripped. The planned 3 cm of travel past the opening is used up, and the item tips before it is out. For the uniform set the parts were tested one by one: planning at the mean stocked pose alone completes 0 of 20 shelves, the longer way out with an allowance for the slide 12, and both together 15. Tipping is the main failure of the first paths for the uniform set and mixed1; in mixed0 and mixed2 pushing another item is as common or more so. The planner also assumed that boxes stand square to the shelf, which they do not after loading.
- **Most items did not need this.** 13 to 16 of the 20 final paths were planned at exact cell centres and only chosen on stocked shelves. The other 4 to 7, planned on stocked shelves, serve the items for which no such path works: without them no mixed shelf was complete in the test.
- **Repair.** For each target without a perfect path, new paths are planned from the exact states of the shelves that defeat the best one, and scored on all practice shelves.
- **Hand-over.** Boxes are now handed over with flat sides against the fingers. One mixed0 item uses another loading path, and one uniform item is handed over 4 mm further out. Failed loadings went from 4 of 80 to 0 of 200. With the archived loading, the same stored paths complete 14, 1, 6 and 3 of 20 shelves. The mixed paths were planned and chosen for the corrected loading, and the uniform ones chosen for it, so this comparison favours the correction.
- **More practice.** Going from 16 to 32 practice shelves, with two further rounds of repair, took independent choice from 35 to 46 (uniform), 39 to 40 (mixed0), 42 to 43 (mixed1) and 26 to 39 (mixed2) of 50 test shelves. The gain is clear for the uniform set and mixed2. More shelves and more repair were not separated.

## Does planning at request time do better? No

Every request on 6 test shelves per inventory was planned again from the true poses in the simulator. This information is privileged: a real system would have to measure it. The planner also tried its plans in simulation before keeping one, with nominal friction. The limit is 200 CPU seconds per attempt and three attempts with different grips.

| | Uniform | mixed0 | mixed1 | mixed2 | All |
|---|---|---|---|---|---|
| Stored paths | 4 | 6 | 6 | 4 | **20 of 24** |
| Planned again | 2 | 4 | 3 | 1 | 10 of 24 |
| Planned again, stored path if none was found | 4 | 4 | 5 | 4 | 17 of 24 |

Planning again takes 14 to 22 CPU seconds per request (median), up to 541, and found no plan in 17 of 480. A stored path costs nothing at request time and has been tried on 32 shelves. A fresh plan has been tried once.

A selector that picks among stored paths from the observed poses was not built. With perfect hindsight, the libraries could serve 31, 32, 32 and 31 of 32 practice shelves, against 31, 28, 32 and 30 for the fixed choice. Only mixed0 leaves room for it.

## Strongest objection: the disturbances are assumed

Each stocking varies how items sit in the hand (about 2.5 mm along the fingers, 0.5 mm across, 2 degrees) and friction (±20%). **These sizes were chosen, not measured on hardware.** Every item also starts already in the hand just outside the opening, so picking it up is not part of the test. With all of them doubled, the same frozen paths complete far fewer shelves:

| | Uniform | mixed0 | mixed1 | mixed2 |
|---|---|---|---|---|
| Assumed sizes | 46 of 50 | 40 of 50 | 43 of 50 | 39 of 50 |
| Doubled | 4 of 15 | 1 of 15 | 3 of 15 | 4 of 15 |

All 60 of those stockings loaded, and 86 to 93% of single requests still pass. The headline therefore holds for this population only. Measuring the real hand-over error comes before any claim about a robot.

## Other limits

- **Stricter checks fail.** No shelf passes all 20 requests with no part of an item swinging back over the front edge. Without any contact allowed, only mixed2 has complete shelves (18 of 50). The historical score allows 0.5 mm of contact. No other item drifts more than 4 mm on any complete shelf.
- **What still fails.** One or two items cause most lost shelves: (1,1) in mixed0 (6 of 10) and (3,3) with (4,3) in mixed2 (7 of 11). In mixed2, item (3,3) lands 4 to 7 mm too deep or too shallow on those shelves. That is spread, not a constant offset, so no fixed correction removes it.
- **Layouts were not searched again.** The paths and the loading left 8 to 22 points to gain, and judging one more layout costs about 5 CPU hours of practice. Whether another layout is less sensitive is open. The four layouts and their relocation counts are those of the earlier phases.
- **Practice results were optimistic:** 121 of 128 stockings complete there, against 78 to 92% on the test shelves. Decisions about the method were made on practice seeds; the seeds set aside for development were not used.
- **The relocation limits are inherited.** One relocation is excluded for 20 identical items on the search grid only. Whether the mixed sets need three is open.
- **Clearance.** On the first two test shelves of each inventory (160 requests, all served), the arm and the carried item came no closer than 1.2 mm to another item, and usually about 10 mm. In 13 requests they touched the shelf, by at most 0.3 mm. These are samples along the motion, not a certificate.
- **Practice and test share the simulator,** the item models and the kind of disturbance. Only the random draws differ.
- **Baselines used fewer practice shelves.** The policies without repair were chosen on 16 shelves, the final ones on 32. The repaired policies chosen on 16 are in the table, for a like-for-like comparison.
- **Mixed baselines used 4 candidates per recipe,** the uniform ones up to 6.
- **What a stronger claim needs.** To find a true difference of 5% against 1% of shelves between two methods takes about 307 paired stockings; 3% against 1% takes about 843 (corrected on 26 December 2026: the first version, 280 and 750, treated the number of disagreeing shelves as fixed). To show at least 95% complete shelves with 95% confidence takes 59 stockings without any failure.

## The older stress tests

Before this phase, stockings were imitated: each item's offset was drawn independently from errors seen once, or evenly from a disc. Stockings executed by the arm are kinder, probably because neighbours shift in similar directions. The same method was applied to 16 resampled practice shelves and judged on others (uniform set, no loading correction):

| Complete shelves | First paths | Choice among cell-centre paths | Independent | Joint |
|---|---|---|---|---|
| 30 new resampled shelves, offsets up to 10.6 mm | 0 | 5 | 21 | 21 |
| The 20 test shelves of the earlier phase | 1 | 10 (earlier phase) | 17 | 17 |
| Disc of 2 / 4 / 6 / 8 / 10 mm, 5 shelves each | 2 / 1 / 0 / 0 / 0 | | | 5 / 5 / 4 / 4 / 0 |

The earlier phase reported 0 instead of 1 for the first paths. The start state is now built slightly differently, and one borderline request changed.

**Why item (2,0) hit its neighbours.** Its 21 failures in 40 earlier replays were run again with the first contact recorded, and every outcome was reproduced. In 11 the hand pushes the target itself into a neighbour while reaching or closing, because the target stands off-centre between the fingers. In 4 a finger touches a neighbour on the way in. In 5 the first contact comes later, while the item is carried, and 1 has no contact with a neighbour. Repaired paths serve this item on all 30 new resampled shelves, against 9 for the first path, and on all 50 stocked ones.

## Two replays

![mixed2, item (5,4): three items are moved, then it leaves](figures/loaded_success.png)

**Success, mixed2 item (5,4), first test shelf.** Three items are moved, which is the limit, and the target is handed over.

![mixed2, item (3,3): the item falls while it is gripped](figures/loaded_failure.png)

**Failure, mixed2 item (3,3), sixth test shelf.** One item is moved correctly. The target stands 6 mm off along the approach, slips out of the fingers, falls over and stays behind.

## Closest earlier work

Joint choice under sampled uncertainty is sample average approximation for joint chance constraints ([2022](https://arxiv.org/pdf/2205.03370), [2019](https://arxiv.org/pdf/1903.10621), [2022](https://arxiv.org/pdf/2210.11889)). Planning for motion uncertainty from sampled outcomes goes back to the [Stochastic Motion Roadmap](https://calmr.berkeley.edu/papers/rss-Alterovitz2007_RSS.pdf); choosing actions by simulating them under uncertainty is used for [grasping in clutter](https://arxiv.org/pdf/1711.09604). Shelf layouts that ease retrieval were studied as [optimal shelf arrangement](https://arxiv.org/abs/2206.08607). Planning again on the scenarios that break the current solution resembles scenario and counterexample-guided methods. **No algorithm here is claimed as new.** A short search found no work that scores complete shelves stocked by the same arm, which is not proof that none exists.

## Validation

- **The supplied patch was not available.** The file with the stated SHA-256 was not found, only the assignment. The intended repairs were written directly: targets must be in the layout and the original item must be the one delivered, relocations are counted in the replay and checked against K, missing or duplicate rows stop a report, and older commands accept mixed layouts. The scorer `checks/corridor.py` and the planner source are unchanged.
- **Full state.** Every request starts from the recorded simulator state, identified by its hash. A reused simulator gives bit-identical results to a new one for a box, a cylinder and a request with two relocations.
- **Identity of results.** A row names the setup (layout, items, K, replay code), the start state, the target and the path. The robot model and the loading code are not part of that identity.
- **Fail-closed.** Every table above has all of its rows. Two scoring gaps found during practice stopped the run instead of shrinking the sample.
- **Independent review.** One fresh, read-only reviewer (Opus 5.6, set to Medium) recomputed the counts for the main result, the archived loading, the doubled disturbances and replanning with its own scorer, and found the same numbers and no leak from test to practice. It also found a wrong interval bound, a wrong bound for mixed2, a false statement about tipping, a missing contrary result for joint choice and missing limits. These are corrected above, and the choice step now also rejects rows of another setup or over the limit. The parts written after the review (ablation of the uniform set, older stress tests, clearance, first contacts) were not reviewed.

## Compute

About 66 of the 72 CPU hours allowed: 42 for 30,000 replays, 15 for planning, 4.5 for loading, and about 4 estimated for probes, stopped runs and checks. Elapsed time was about 12 of 18 hours. The limit of 6 workers was broken twice: 7 ran briefly during early probes, and two job queues overlapped for about 7 minutes with some 12 workers, because the first had not stopped as intended. The start script now refuses this.

Planning cost about 1.4 to 3 CPU hours per inventory for 170 to 300 candidates.

## Reproduce

`S.json` names the layout, inventory, K, tables and first paths. `T` holds the archived loading paths. The same commands apply to each inventory; the shelf and row folders are new for each loading. The uniform candidates were planned on shelves with the archived loading, and scored again after the correction.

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
python -m sim.trials splits --setup S.json --lib lib/mixed0 --shelves shelves/mixed0 --n 32 --rows rows/mixed0.jsonl --out splits.json
python -m sim.reliability   --reports r/*.json --contrasts results/loaded_contrasts.json --shown results/loaded_shown.json --out results/loaded_shelves.json --to docs/figures
```

The uniform set uses `--shift shift.json` with `{"4,3": -0.004}` instead of `--square --swap`; mixed1 and mixed2 use `--square` alone. `swap.json` is `{"2,3": "T/mixed0_r2c3.npz"}`, the archived first path of that request, followed backwards. An interrupted command continues when given again. `--recipes swap` makes the single-change paths of the uniform set, `--scale 2` doubles the disturbances, `online` plans at request time, `clear` measures clearance, `film` draws a replay, and `sim.shelves --draws` builds the resampled shelves. The first-contact diagnosis of item (2,0) was a one-off script.

## Where the gain came from

**Better motion choices, in the sense of better candidate paths,** are the largest part: with the corrected loading, they take complete shelves from 0 to between 39 and 46 of 50. **Placement correction** is needed as well, clearly so for the mixed sets. **Better layouts** played no part, because none was changed. **Additional online computation** did not help.
