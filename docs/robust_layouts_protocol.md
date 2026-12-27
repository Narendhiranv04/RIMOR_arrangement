# Protocol: does the arrangement itself make requests more reliable?

Frozen on 27 December 2026 with commit f6b733b, together with the code; only this paragraph was added after it. The first run started after that commit. No layout, path or stocking of the inventories below was made or looked at before that commit.

## Question

A shelf of 20 mixed items is stocked with errors. A stocking is **complete** if every one of the 20 items can be fetched from it with at most K = 3 relocations, each request starting from the same stocked state. Does optimising the arrangement raise the share of complete stockings beyond what better motions reach with the same computing time?

## Arms

Step 0 is common to all arms and charged to none: the starting layout of the earlier phases (`sim.mixed search`, five seeds, fewest relocations in total; the first by score that can be stocked and served), its loading paths, and one path per item. After that every arm has **6000 CPU seconds** for everything it does: search, failed layouts, loading paths, practice stockings, planning and replays.

| Arm | Layout and loading | Motions |
|---|---|---|
| A | as they are | the last phase's planner, repair and independent choice of one path per item |
| W | as they are | the paths of A with the fingers opened 6 mm wider on each side. Nothing is planned or chosen again |
| B | as they are | fingers opened wider, grips from near the loading direction where possible, repair on failing practice stockings |
| C | cells by annealing on expected failures, then loading directions and order | as B |
| R | another starting layout: it also keeps to K = 3, but its search stopped at the first such layout (median of five seeds by expected failures) | as B |

- Expected failures: a weight of 0, 1, 4 or 6 for an item that needs 0, 1, 2 or 3 relocations, summed over items. The weights come from development data and are fixed here.
- C searches cells near the starting layout: 0.25 of the same unit for every item that leaves its cell, because the planner has served it there and may not elsewhere. Moved items are planned first. If the planner finds no path, that class of item is excluded from that cell and the search runs again. After 40 % of the budget C keeps the old cells and changes loading directions only. "No path found" is experience with one planner, never a proof.
- Practice stockings use twice the assumed pose errors, seeds 40 to 75, in stages of 12, 24 and 36.
- B may use the paths of step 0 for all items, C only for items that keep their cells. That favours B.
- An arm that new loading directions alone distinguish from B (D in the code) was tried in development only: 15 of 24 complete against 15 of 24.

## Test

- Inventories: **mixed100, mixed101, mixed102, mixed103** in this order. If no layout of step 0 can be stocked and served for one of them, that is reported and the next number takes its place.
- Every inventory has its own test seeds, from 1100, 1200, 1300 and 1400 on, so all stockings are independent. Within an inventory the arms see the same draws, by item: how item k sat in the hand, and the friction.
- Main condition: pose errors doubled, friction spread as assumed. At normal errors the better motions already fail too rarely to compare anything. Doubled errors are an assumption, not a measurement, and no rate below is a prediction for hardware.
- 48 stockings per inventory for B, C and R, 24 for A and W (the first 24 of the same seeds).
- A stocking that fails and an item without a path count as failures. A missing row stops the report. A run that is cut off goes on from its saved state; nothing is repeated because of its result.

## Comparisons

1. **Primary: C against B**, complete stockings, main condition. Estimate: the mean over the four inventories of the paired difference, all weighted equally. Interval: 10 000 resamples of stockings within each inventory. Test: exact two-sided sign test on the stockings where the arms disagree, all inventories together, at 0.05. The interval speaks about these four inventories. Results are shown per inventory, and with each inventory left out.
2. **Mechanism.** In arms B, C and R together, are requests whose stored path makes 2 or 3 relocations lost more often than those whose path makes 0 or 1? (For an item without a path, the number the model gives.) Estimate: the difference of the two loss shares, averaged over the four inventories. Interval: 10 000 resamples of stockings within each inventory. Items are few and layouts differ in more than this number, so the numbers for 0, 1, 2 and 3 are shown for every inventory as well.
3. Secondary: B against R and C against R (what fewer relocations are worth at the same K), and on the first 24 stockings B against W and W against A. Reported with intervals, without a claim of significance across them.
4. Also reported: requests served, the worst item, stocking failures, relocations, requests that never come back inside after leaving (one-way), reasons of failures, and CPU time.

A gain of 0.10 in complete stockings is taken as worth having. With 192 stockings the test finds 0.14 (28 % against 14 % of stockings won by one arm only) with a chance of 0.83, and 0.10 (25 % against 15 %) with 0.55. So a gain near 0.10 may stay unproven, and "not significant" will not be read as "no effect".

What we expect, written down before any result: the search of step 0 is already good. On four development inventories the best layout found lowers the expected failures by 0 to 8 units from 34 to 41. If loss rates follow the relocation counts as in development, C gains 0 to 7 points over B, less than this test can show reliably.

## Sensitivity study

B and C on the first 8 test stockings per inventory with pose errors x1 or x2 and friction spread x1 or x2, crossed. The same draws are scaled. It is descriptive.

## Stopping

All runs above are made once. No arm, weight, seed or sample size changes after a confirmatory result has been seen. If the budget runs short, the sensitivity study is cut first, then arm A. Anything added later is labelled as added later.

## Added on 28 December, after all results above were seen

**This is not part of the frozen test.** The primary comparison ended at 32 (C) against 33 (B) of 192, with differences between −0.21 and +0.33 per inventory. Most arms had scored their paths on 9 to 12 practice stockings when the budget ended. Paths without a miss on 12 of them lost 7.5% of the test stockings, on 24 of them 2.8%, close to 1/(n + 2). In mixed102, where C won most, C had chosen on 12 to 23 stockings and B on 9 to 19.

**A fault in the frozen arms, found after the results.** B, C and R were meant to open the fingers 6 mm wider. The starting paths came in both forms, but the unchanged form was tried first and kept as soon as it had no miss in practice. So 5 to 13 of the 20 stored paths in B and R were never widened, against 1 to 4 in C and none in W. This weakens B more than C, and may be why W, which only widens, completed more stockings than B (29 against 17 of 96).

**Hypotheses:** (1) the number of practice stockings per path limits both arms, and part of the differences between inventories comes from unequal practice, not from the layouts; (2) B as it was meant is at least as good as W.

**Test:** the layouts, loading paths and candidate paths of B and C stay as they are, nothing is planned. The unchanged starting paths are left out where the widened one exists. In all four inventories every item's candidates are scored on the first 24 practice stockings, with the same rule for giving up beaten candidates and the same choice. At most 2400 CPU seconds more per arm. The chosen paths are replayed on the same 48 test stockings. The choice uses practice stockings only.

**Predictions, written before any outcome:** both arms gain complete stockings, B more than C, so that C is not ahead of B; and the mean size of the difference per inventory, 0.17 now, gets smaller. If it does not get smaller, the swings belong to the layouts or to the candidate paths. The two changes (practice and widening) are not separated here. The primary result above stays as it is, whatever comes out.

A first version of this study without the change to the starting paths was started and stopped after about two minutes, when the fault was found. None of its outcomes was looked at.
