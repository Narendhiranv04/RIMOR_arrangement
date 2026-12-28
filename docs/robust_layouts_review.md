# Does the arrangement itself make requests more reliable?

**No gain was found.** In a test frozen beforehand, optimised arrangements completed 32 of 192 new stockings and the existing arrangements with the same motion repair 33 (difference −0.5 points, 95% interval −6 to +5). After more practice and one correction, added later, it was 41 against 61. The relocation limit K = 3 held in every counted request. What did help was cheap: opening the fingers 6 mm wider, with nothing planned again, took the earlier method from 14 to 29 of 96.

A stocking is complete if each of its 20 items can be fetched, each time from the same stocked state, with at most K = 3 relocations. All results are simulated, with assumed pose errors twice as large as in the last phase. They are not predictions for a robot.

![Complete stockings, and loss against practice](figures/robust_layouts.png)

## Main result

Four new inventories of 20 items (mixed100 to mixed103), each with its own test stockings, 48 per arm. Arms, weights, seeds and sample sizes were [frozen](robust_layouts_protocol.md) before any layout or path for these inventories existed. Each arm had 6000 CPU seconds per inventory (used: 6006 to 6844, the most by B in mixed100). **B starts ahead:** its layout, loading paths and one tested path per item come from the common first step, which is charged to nobody. C pays for its search, new loading paths and failed layouts, and reached its first 12 practice stockings after 850 to 2,260 s, B after 250 to 280 s. The protocol says so; it is the price of a new layout, but it favours B.

| Complete stockings | mixed100 | mixed101 | mixed102 | mixed103 | All |
|---|---|---|---|---|---|
| **B** existing layout, targeted repair | 6 | 4 | 6 | 17 | **33 of 192** |
| **C** optimised layout, same repair | 1 | 2 | 22 | 7 | **32 of 192** |
| R less optimised layout, same K, same repair | 0 | 10 | 22 | 1 | 33 of 192 |
| *First 24 stockings only:* A earlier method | 1 | 1 | 4 | 8 | 14 of 96 |
| W paths of A, fingers opened wider | 3 | 4 | 9 | 13 | 29 of 96 |
| B on the same 24 | 4 | 2 | 4 | 7 | 17 of 96 |

- **Primary comparison, C against B:** −0.5 points (−6 to +5). They disagree on 43 stockings, 21 for C and 22 for B (sign test p = 1.0). Without one inventory at a time it is +3, +1, −12 and +6 points.
- **Large differences cancel out:** +33 points in mixed102, −21 in mixed103. Each arm was trained once per inventory, so a difference between two layouts and luck in finding paths cannot be told apart here.
- **C hardly changed what it optimised.** The starting layouts come from a search already. All 20 requests together need 20, 22, 20 and 20 relocations in B, and 20 in each layout of C. The weighted score fell from 38, 41, 36 and 38 to 34 each, but over the paths finally stored the relocations are 91 against 90. So this tests whether optimising further below K pays on top of a good search. It does not test whether fewer relocations help.
- **R is the real contrast in relocations** (95 needed, against 82 in B and 80 in C). Complete stockings are the same: 33 in B and R, −33 to +33 points by inventory. Requests are not: B serves 7.0 points more than R (3.2 to 10.9) and C 5.1 more (1.0 to 9.4). For B most of that is stocking: R failed to stock 21 times, B 8 times. On stockings where both loaded, B is 1 point ahead.
- **More relocations, more losses.** Stored paths with 0, 1, 2 and 3 relocations lose 14, 16, 21 and 25% of requests, failed stockings included. Two or three against none or one: +8.3 points (7.2 to 9.5 over stockings, 4.9 to 11.9 if items are resampled). This was the second question fixed beforehand. It is an association, and nearly flat in mixed102 (18, 19, 21 and 23%).
- **Widening alone beat planned repair as it was run:** W against A +16 points (+7 to +24), B against W −13 points (−23 to −2). See the fault below.
- **Requests served:** B 3,259, C 3,188 and R 2,991 of 3,840.

| Lost requests of 3,840 | B | C |
|---|---|---|
| Stocking failed (8 and 10 stockings) | 160 | 200 |
| Delivered item fell or left the opening wrongly | 164 | 234 |
| Contact or a neighbour pushed, delivery | 109 | 58 |
| Contact or a neighbour pushed, relocation | 106 | 123 |
| Relocated item not upright in an empty cell | 42 | 37 |

## Why: found after the results were seen

**1. Many items have no good path, and practice was short.** Half or more of the loss comes from paths that had already missed in practice: nothing better was found for them.

| Summed loss of items (paths) | B frozen | C frozen | B added | C added |
|---|---|---|---|---|
| Path without a miss in practice | 4.1 (57) | 2.8 (48) | 1.3 (36) | 1.0 (39) |
| Path with a miss in practice | 5.1 (23) | 7.1 (32) | 5.2 (44) | 7.2 (41) |

Paths without a miss are not safe either. On 9 or 10 practice stockings they lose 12.0% of new ones, on 11 or 12 7.4%, on 19 or 20 4.1%, on 23 or 24 1.7%. The rule 1/(n + 2), which a uniform prior gives, says 8.8, 7.2, 4.6 and 3.9%. It is a rough guide only: the groups contain different arms, and the first 12 practice stockings, the same for all arms, were mild by chance (items land 4.1 to 4.5 mm off on average, 5.0 to 6.2 mm in the test). By that rule 20 items with 12 perfect practice stockings each promise 23% complete stockings, with 24 46%, and 90% needs some 190.

**2. A fault in the frozen arms.** B, C and R were meant to open the fingers wider. The unchanged starting path was tried first and kept as soon as it had no miss. So 5 to 13 of 20 stored paths in B and R were never widened, 1 to 4 in C and none in W. That handicaps B more than C and may be why W beat B.

**3. With both corrected, C falls behind.** B and C kept their layouts and candidate paths. Starting paths took part only in the wider form, and the candidates were scored on the first 24 practice stockings, at 0.1 to 0.7 further CPU hours per arm. The predictions were committed before any outcome.

| Complete stockings of 48 | mixed100 | mixed101 | mixed102 | mixed103 | All |
|---|---|---|---|---|---|
| B | 6 → 11 | 4 → 4 | 6 → 18 | 17 → 28 | 33 → **61** |
| C | 1 → 5 | 2 → 5 | 22 → 22 | 7 → 9 | 32 → **41** |

- **C against B: −10 points** (−18 to −3; 20 for C, 40 for B). Almost all of it comes from mixed103; without that inventory it is −0.7 points. So this is no proof that optimised layouts are worse in general. It removes the one large win of C: in mixed102, +33 points became +8.
- **Predictions.** Both arms gained and B gained more, as predicted. The mean size of the difference per inventory hardly fell, from 17 to 16 points. Practice and widening were changed together, so neither can be credited alone. In mixed103 practice was equal from the start.
- **B against W** is now 35 against 29 on the first 24 stockings each (+6 points, −2 to +15), after 600 to 2,470 s more for B. Whether planned repair adds anything to widening stays open.
- **Practice was not fully equal.** Four items in B and sixteen in C were still chosen on 11 or 12 stockings when the cap was reached (mixed100 and mixed101).

**4. A few new cells were bad.** In the corrected comparison the 37 items that C moved lose 4.3 points more than in B (−0.2 to +9.3 over items), and the 43 that stayed 1.2 more. Four items make up the whole average: (0,1) in mixed101 (+48 points) and (2,4), (5,2) and (0,4) in mixed103 (+42, +38, +29). Without them it is 0.1, and more moved items got better (17) than worse (14). C had only one or two candidate paths for the three in mixed103, so these cells may be bad or poorly searched. A general cost of moving is not shown.

**What this means for the method.** The relocation count says something about which requests fail, but it does not see a cell such as (0,1) or (0,4), which needs no relocation and still loses many requests. An objective that includes the loss per item class and cell, estimated from practice, is the obvious next step. It was not built or tested.

## One pair

![mixed103, stocking 1415: served in B](figures/robust_pair_kept.png)

**Layout kept (B), mixed103, stocking 1415.** The box stands at (1,2). Three items are moved, the limit, and it is handed over. All 20 requests succeed.

![mixed103, stocking 1415: lost in C](figures/robust_pair_moved.png)

**Layout optimised (C), same stocking and item.** The box now stands at (2,4) and also needs three moves. It tips at the opening and falls. The other 19 requests succeed. This item is lost in 2% of stockings in B and 44% in C.

The hardest item of B is a box at (2,2) in mixed100: 25 of 45 loaded stockings fail, 16 of them because it falls over at the opening.

## Pose errors against friction

B and C as frozen, first 8 test stockings per inventory (32 per cell), the same draws scaled. This is a sensitivity study, not a forecast.

| Complete of 32 (requests of 640) | Friction spread ±20% | doubled |
|---|---|---|
| Pose errors as assumed | B 14 (595), C 13 (587) | B 16 (614), C 14 (603) |
| Pose errors doubled | B 3 (539), C 7 (531) | B 5 (529), C 7 (546) |

Doubling the pose errors costs far more than doubling the friction spread. At the assumed errors these inventories reach 14 of 32, against 78 to 92% in the last phase: those four had more computing and 32 practice stockings; whether that is the reason was not tested.

## How the arrangement is optimised

A layout decides which items must be moved for each request, and so how many error-prone pick-and-place actions stand between a request and its item. K limits only the worst request. Below K, layouts still differ in how many requests need 1, 2 or 3 relocations.

1. **Score.** Expected failures: 0, 1, 4 or 6 for an item that needs 0, 1, 2 or 3 relocations, summed. The weights were set by judgement after development runs, in which 0.7, 2.1, 7.2 and 5.0% of such requests were lost. They were fixed before the test inventories were used. It is a proxy, not a probability.
2. **Loading direction.** Items land with an error mainly along the direction they are pushed in. The direction is therefore part of the arrangement: the relocation model gets one approach direction per item, and grips close to it are preferred, because the hand then opens along the error.
3. **Search.** Simulated annealing swaps items or moves one to a vacant cell. A layout that needs more than K relocations for any item is never accepted. Leaving a cell where the planner has already served the item costs 0.25.
4. **Check before paying.** Requests for moved items are planned first. If one has no path, that class of item is excluded from that cell and the search runs again. Then come the loading sequence, practice stockings and repair, exactly as in arm B, on the same budget.

**The bound survives by construction.** The model gives an upper bound: every request has a relocation order of at most K moves in it. A stored path counts as served only if the replay itself makes at most K relocations. Neither step shows that fewer is impossible.

**What geometry could and could not do.** Relocation counts are associated with where requests fail, before any simulation. A clearance reserve was tried first and predicted little (3.4% against 2.6% of requests lost, for items below and above it). Neither replaces planning: the search liked deep cells that the relocation model calls reachable and the motion planner could not serve.

## What was wrong or doubtful before

- **Replay-cache identity.** Old results were filed by layout, state, target and path, with friction rounded to 4 digits in the state file. All 38 earlier results (main tables, loading controls, stress tests, historical shelves) were counted again from the rows and are identical. In 29,973 rows no key has two outcomes, and none of 669 stored states occurs with two frictions. So the gap did not affect a published number. New rows also name exact friction, disturbance policy, scoring rules and simulator version.
- **Friction rounding changes single replays.** With exact friction, 7 of 45 old failures pass and 0 of 300 old passes fail. With the rounded friction, repeated replays are bit-identical, so rounding is the whole cause. The old headline counts are kept as published; they are for the rounded values and lean slightly low.
- **Sample sizes.** The earlier power figures treated the number of disagreeing shelves as fixed. The unconditional sizes are 61, 168, 498, 307 and 843 shelves. No observed count or p-value changes. The patch named in the assignment was not among the files supplied; the correction was written and tested independently.
- **The scorer** `checks/corridor.py` is unchanged.

## Why a few items cause most lost shelves

- **Failures follow relocations.** With the old layouts and normal errors 0.4, 1.7, 1.0 and 2.6% of requests are lost for paths with 0, 1, 2 and 3 relocations; with doubled errors 5, 15, 11 and 15%. In development, items with two or more relocations cause 31 of 42 losses. This is association: such items also stand deeper.
- **Items fail together** when they share a relocated item. That comes from the assignment of items to cells, not from one path.
- **Landing errors have one main direction,** the loading direction. Failures of boxes usually begin with a finger striking the box on the way in.
- **The cheapest repair is not planning.** Opening the fingers 6 mm wider on each side, with the same paths, turns 34 of 45 old failures into passes and keeps 158 of 160 passes. At doubled errors 76 of 116 failures pass, against 8 of 116 when only friction is exact, and 154 of 160 passes stay. These cases were chosen because they had failed, so the shares are not success rates. W has this opening on every path; B, C and R were meant to, but see the fault above.

## Leaving once, without coming back

"One-way" asks that no part of an item crosses back over the front edge once it has left. It is a separate criterion here; the historical score is unchanged.

- **Cause.** The payload turns with the hand while it is handed over close to the opening, so its rear corner swings back in, by up to 73, 363, 46 and 45 mm (uniform, mixed0, mixed1, mixed2). Nothing is touched during that swing in the shelves examined.
- **Controlled change.** The same grips and paths up to the exit, with a new end that turns the payload only outside, on identical states (six old shelves per inventory, 120 requests each):

| | Uniform | mixed0 | mixed1 | mixed2 |
|---|---|---|---|---|
| One-way requests, before → after | 55 → 92 | 41 → 83 | 78 → 100 | 58 → 74 |
| Items one-way on all six shelves | 8 → 14 | 6 → 13 | 12 → 15 | 8 → 10 |
| Complete shelves, historical score | 5 → 2 | 5 → 5 | 6 → 5 | 4 → 4 |
| Complete one-way shelves | 0 → 0 | 0 → 0 | 0 → 0 | 0 → 0 |

- **It remains unsolved.** The new ends help single requests and cost some complete shelves for the uniform set. A straight run out to full clearance was reachable for only 1 to 3 items per inventory. This change is not part of any arm.

## Closest earlier work

- [Optimal shelf arrangement](https://arxiv.org/abs/2206.08607) and its [journal version](https://autolab.berkeley.edu/assets/publications/media/Optimal_Arrangement_and_Rearrangement_of_Objects_on_Shelves_to_Minimize_Robot_Retrieval_Cost.pdf) arrange objects to lower expected retrieval cost.
- [Robust out-of-order retrieval](https://arxiv.org/html/2601.19144v1) bounds relocations in dense grids when the order of requests may deviate.
- [Stochastic container relocation](https://arxiv.org/pdf/1703.04769v2.pdf) and [CVaR pre-marshalling](https://arxiv.org/pdf/2405.17576) place containers under uncertain retrieval orders.
- Gripping under pose uncertainty by choosing the approach direction goes back to [Goldberg](https://goldberg.berkeley.edu/Orienting-Polygonal-Parts-without-Sensors-Algorithmica-1993.pdf) and [push-grasps](https://goldberg.berkeley.edu/pubs/Kehoe-TASE-2014-CBG-v21.pdf).

These works do not measure whether a worst-case relocation layout, stocked by the same arm, survives placement errors. The search for related work was short, so this is not proof that nobody has. Annealing, repair on failing samples and excluding cells after failed planning are known techniques.

## Limits

- **Four inventories, one training run each.** The intervals speak about these four with these trained paths. Whether the sign changes with other inventories is open. A test of the arrangement alone needs several training runs per layout.
- **The added study used the same test stockings** as the frozen test, after its result was known. Its choices used practice stockings only.
- **A gain of up to about 5 points is not excluded** by the frozen test. A gain of 10, set beforehand as worth having, is outside its interval for these runs.
- **B had a head start,** as described above, and C had little room: its score could fall by 2 to 7 units of about 38.
- **One optimiser was tested.** Its weights came from development data. Another objective may work.
- **Equal CPU time is not exactly equal work.** The server has fast and slow cores and workers were not pinned. In the frozen runs B made 516 to 1,036 practice replays and C 468 to 855.
- **The disturbances are assumed,** as in every phase. Items start in the hand; picking them up is not part of the test.
- **No complete one-way stocking exists** in any arm. Of 3,840 requests 1,289 (B) and 1,347 (C) are one-way.
- **"No path found" is never a proof.** Seven of the fifteen starting layouts tried, and several layouts of C, were given up because one planner found no path in its time. K = 3 is not shown to be the least possible.

## Readiness for a paper

Not ready as a paper on robust arrangement optimisation: the central claim failed its own test. What can be defended now:

1. A worst-case relocation layout that is stocked by the same arm and scored by complete stockings, with a frozen paired protocol. The whole shelf is a much harder test than single requests: 85% of requests served is 17% complete stockings.
2. Evidence that perfect practice on a dozen stockings says little about a shelf of 20 items, with a rough rule for how much practice a target needs.
3. A negative result with its limits: refining layouts below K, from a good start, with relocation counts as the objective, gave no measurable gain on four unseen inventories.

It still lacks measured hand-over errors, a robot, repeated training runs, and an arrangement method that wins.

## Validation

- **Recounts.** A separate script counted every frozen and added cell from the raw rows and shelf records and agrees on all of them, with no conflicting rows.
- **Bounds.** A request counts only if its replay made at most three relocations.
- **Independent review.** One fresh, read-only reviewer (Claude Opus 5.6, set to Medium; the host confirms the setting, not the model that ran) recounted all rows with its own code and found the same counts, no missing or conflicting row and no leak from test to practice. It rejected several explanations of the first draft: that fewer relocations had been tested, that practice alone limits every arm, that moving items costs more in general, and that unequal practice explains mixed102. It also found the head start of B, the budget overrun and the uneven practice seeds unmentioned. These were checked against the data and are corrected above; nothing had to be simulated again. The corrected text was not reviewed again.
- **Tests.** The complete suite passes on the final code (15 scripts, none skipped) on the server. Three of them need MuJoCo or SciPy.
- **Missing patch.** See above: the supplied files did not contain the patch named in the assignment.

## Compute

91.9 of the 96 CPU hours allowed: 1.4 audit, 1.5 exits, 18.4 development, 6.7 starting layouts, 27.4 arms, 22.4 frozen tests, 6.0 sensitivity, 8.0 added study. The combined limit of six workers over both projects was kept by a governor that samples every 3 seconds; it logged brief peaks of seven busy processes before pausing one. On 27 December a memory watchdog on the shared host stopped a development run once; it was resumed. For about five hours the other project used three of the six.

## Reproduce

`S.json` names a layout, inventory, K, tables and paths of the earlier phases. For each inventory, with its first test seed (1100, 1200, 1300, 1400):

```
python -m sim.mixed search --routes ROUTES --inventory mixed100 --arm joint --seeds 0 5 --evals 100000 --base E1 --known E2 --out base/mixed100.s.json      # for R: --enough 3
python -m sim.arrange --base S.json --arm 0 --search base/mixed100.s.json --budget 9000 --workers 3 --out base/mixed100
python -m sim.arrange --base base/mixed100/S.json --known base/mixed100/A.json --arm C --budget 6000 --workers 3 --out arms/mixed100_C                      # A, B, C; R from its own base
python -m sim.confirm run --inventory mixed100 --arms arms/mixed100_{B,C,R} --first 1100 --n 48 --pose 2 --rub 1 --to test --workers 3                       # A: --n 24, adds W
python -m sim.confirm run --inventory mixed100 --arms arms/mixed100_{B,C} --first 1100 --n 8 --pose 1 --rub 2 --to test --workers 3                          # and 1/1, 2/2
python -m sim.confirm report --to test --out confirm.json
python -m sim.longer --arm arms/mixed100_B --budget 2400 --out longer/mixed100_B                                                                            # added; then confirm run into test2
python -m sim.after --arms arms --test test --longer longer --test2 test2 --out results/robust_layouts.json --figure docs/figures/robust_layouts.png
```

Numbers: [results/robust_layouts.json](../results/robust_layouts.json).
