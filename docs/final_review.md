# Fewest relocations in the worst case: what is settled now

29 and 30 December 2026. The question: a given set of items, a shelf of 6 × 6 cells, one arm that reaches in from the front. Which arrangement keeps the largest number of other items that must be moved, over all wanted items, as small as possible?

*Added on 31 December 2026: these limits ask the hand to stop exactly at the centre of the item it takes, which this page does not say clearly enough. For 20 items with 1 relocation [the next review](certified_review.md#what-the-limit-hangs-on) proves the same for a stop up to 0.5 mm beside the centre; at 2 mm that proof does not work any more. The other limits on this page, such as 15 for no relocation and 18 inside the shelf, are still for the exact stop. The next review also has simpler proofs and more limits.*

![Capacities by strength of evidence](figures/final_capacity.png)

## Answers

**20 identical cylinders: 2.** No arrangement works with 1, however the items are carried: with closed fingers, turned, lifted, inside the shelf or outside. The proof uses only that the hand must get in to pick an item up and get out after setting it down, level and with open fingers ([rule I](cover.md#rules-of-motion)). It holds at the planner's original clearances, 5 mm to items and 3 mm to the shelf, for items exactly at cell centres. One arrangement serves all 20 with at most 2 in simulation, planned with 6 and 5 mm.

**How many identical cylinders fit for a given K.** Two ways to relocate: the item stays inside the shelf, or it may also be taken out, turned in front of the shelf and put back from another side.

| K | Inside only: proved limit | works in simulation | Turning outside: proved limit | works in simulation |
|---|---|---|---|---|
| 0 | **15** | **15** | **15** | **15** |
| 1 | **18** | **18** | **19** | **19** |
| 2 | open (lists: 20) | 20 | open (lists: 22) | 20 (21 and 22 tried, none works) |
| 3 | open (lists: 22) | not tried | open (lists: 24) | not tried |

The table and the figure are for 6 mm to items and 5 mm to the shelf, with items carried as the planner does it (rule II). "Lists" are finite lists of motions on a grid. At the original 5 and 3 mm, K = 0 is 15 or 16, and K = 1 is 18 or 19 inside only and exactly 19 with turning. **Only the 19 is independent of how items are carried.** For K = 0, rule I gives "at most 16" at both clearances: one arrangement of 16 stays undecided, and nobody has tried to execute it with closed fingers. The 15 for K = 0 and the 18 for K = 1 inside only hold for items carried as the planner does it.

**Turning outside buys one more item.** Taking an item out and putting it back from another side is not a new idea; its exact worth here is. With 1 relocation and 6 and 5 mm, no arrangement of 19 works if items stay inside the shelf. With the turn outside, one does. This step is thin: the proof for 19 needs items exactly at the cell centres, since the hand would fit 2 mm beside one of them, and fingers that stay open during the carry.

![Arrangement of 19 cylinders that needs at most 1, with turning](figures/final_one_move.png)

**20 mixed items: 2 were enough for every one of 24 new inventories**, half of them made difficult on purpose. This is exact for the lists: with 1, at most 19 fit (inside only). For continuous motion only the upper value is backed by simulation: 12 of 12 inventories that were tried have an executed arrangement.

**In practice** a shelf that the arm stocked itself serves fewer requests than one with ideal positions, and hardly any request passes the strict tests. See [execution](#execution).

**Not ready for a paper yet:** one arm, one simulator, no robot.

## How far each statement reaches

| Statement | Lists of motions | Continuous motion, items carried as planned (rule II) | Continuous motion, items carried in any way (rule I) | Simulation from exact positions | Shelf stocked by the arm |
|---|---|---|---|---|---|
| 16 cylinders, K = 0: impossible | proved, 5/3 and 6/5 mm | proved, 6/5 mm; open at 5/3 mm | open; 17 proved, 5/3 and 6/5 mm | | |
| 15 cylinders, K = 0 | yes | | | 15 of 15, 6/5 mm | |
| 19 cylinders, K = 1, inside only: impossible | proved, 5/3 and 6/5 mm | proved, 6/5 mm; open at 5/3 mm | does not apply | | |
| 18 cylinders, K = 1, inside only | yes | | | 18 of 18, 6/5 mm | |
| **20 cylinders, K = 1: impossible** | proved, 6/5 mm | proved, 5/3 and 6/5 mm | **proved, 5/3 and 6/5 mm** | | |
| 19 cylinders, K = 1, turning allowed | yes | | | 19 of 19, 6/5 mm | 18 of 19 |
| 20 cylinders, K = 2 | yes | | | 20 of 20, 6/5 mm | 19 of 20 |
| 20 mixed items, K = 2 (24 new inventories) | 24 of 24 | | | 12 of 12 tried | 228 of 240 requests |

"6/5 mm" means 6 mm to items and 5 mm to the shelf. For executed arrangements it is what the plans keep at their checked points; in the execution itself contact of up to 0.5 mm is accepted. An arrangement planned at 6/5 mm also fits 5/3 mm, and a proof at 5/3 mm also holds at 6/5 mm. "Proved" means checked by computer in ordinary double precision with 0.05 mm of allowance, not formally verified.

**Where proof and simulation do not meet exactly.** The proofs put every item exactly at a cell centre, also after a relocation. The simulated arm sets items down 3 to 12 mm off and plans the next move from there. So "20 cylinders need 2" joins a limit for exact positions with an arrangement that was executed with real errors. A shelf with items off their centres on purpose is not covered.

## The method

One default method for both questions.

    capacity(K, N):                                       is there an arrangement of N items within K?
      conflicts := {}
      repeat
        X := N cells that contain no known conflict       exact search; none left: STOP, impossible
        for loading, and for the items t in X, back row first, until one fails:
          does t leave within K relocations?              every move asks: from a to b with cells O occupied?
             yes, if the arm's grid has a way             fast
             no,  if the certified boxes leave no way     boxes are halved only where a way is still open
          if t fails: drop items from X while it still fails; store what is left as a conflict
        nothing failed: STOP, X is a candidate
      a candidate is planned, executed twice and loaded in simulation before it counts
      a candidate that stays open is looked at: which motion does it hang on?

    arrange(items, K):                                    mixed items
      try the stored sets of cells for K with an exact assignment, 0.2 s each
      then search with restarts until time runs out

The certified boxes cover every position of the hand and every angle of joint 7, with all four arm postures and the limits of all seven joints. A box is shut only if every state in it is too close to something. The proofs are in [cover.md](cover.md).

**Why it scales.** A "no" is not about one arrangement. It is cut down to the few cells that cause it, and then rules out every arrangement with those cells. For 20 cylinders and K = 1 there are 7.3 billion sets of cells; 5,126 conflicts rule out all of them at 5/3 mm under rule I.

**What the open candidates taught us.** The last undecided case, 19 items at K = 1, hung on one motion, and looking at it gave both results for K = 1:
- *Inside only.* The hand fits beside its neighbours 2 mm off the cell centre, but not at it. Moves start and end at centres, so asking for exact ends closed the proof in 15 minutes. The same change settled 20 items at the original clearances, which had stayed open before.
- *With turning.* The next candidate stayed open because its items can really be taken out, turned and put back. So we built that manoeuvre, and it works (`sim/turned.py`). Its turn keeps the hand level. A free arm motion instead tips the hand, and the item slides up to 18 mm in it.

**An example of a conflict** (rule I, 5/3 mm). The wanted item is at row 5, column 2, with the items (4,2), (3,3) and (4,1) in front.

![One conflict](figures/final_conflict.png)

## Checks of the impossibility proofs

| Proof | Clearances | Rule | Logic: tree and conflicts (`sim.proof`) | Ways through the boxes (`sim.recheck`) | CPU time of the search |
|---|---|---|---|---|---|
| **20 items, K = 1** | 5/3 mm | I, any carry | accepted, 1,294,685 nodes | 20,970 blocks × 64 grasps, none open | 0.6 h, 21 items included, with stored tables |
| 20 items, K = 1 | 5/3 mm | II, turning allowed | accepted, 1,291,173 nodes | 19,727 blocks × 32 grasps, none open | 0.6 h, with stored tables |
| 20 items, K = 1 | 6/5 mm | II, turning allowed | accepted, 1,125,649 nodes | 18,360 × 32, none open | 0.7 h, with stored tables |
| 19 items, K = 1 | 6/5 mm | II, inside only | accepted, 1,970,757 nodes | 29,338 × 32, none open | 2.6 h, 20 items included |
| 17 items, K = 0 | 5/3 mm | I, any carry | accepted, 60,900 nodes | 661 × 64, none open | 1.0 h, 18 items and tables included |
| 16 items, K = 0 | 6/5 mm | II | accepted, 78,302 nodes | 840 × 32, none open | 0.9 h |

- **Logic.** Plain Python that shares no code with the search.
- **Ways through the boxes.** NumPy and SciPy: with the boxes that a block shuts, does any way remain? The hits of the hand on items are computed again. Statements about single boxes from halving are taken from the search.
- **Single boxes** were tested against the planner's own collision checks at random arm states (`checks/test_fine.py`), none contradicts a box:

| Clearances and rule | Allowed states at random places | Allowed states inside boxes that the search shut |
|---|---|---|
| 6/5 mm, II | 547,161 | 2,646,071 |
| 5/3 mm, II | 107,596 | 877,857 |
| 5/3 mm, I | 269,157 | 1,733,294 |

The tests of boxes are samples. The bounds behind them are written out; a reviewer derived them again and found no violation in 298,875 states of their own.

The main numbers of this page are in [results/final.json](../results/final.json), with checksums of the proof files. The large proof files are not in the repository; the commands below make them again.

[results/proof_16_cylinders.json.gz](../results/proof_16_cylinders.json.gz) can be checked in seconds with `python -m sim.proof check`.

**How stable is the answer?**
- *Finer grid:* with 3.75 mm and 3° instead of 7.5 mm and 5°, 16 items at K = 0 and 19 at K = 1 stay impossible inside the shelf.
- *More grasps:* the same with 32 yaws instead of 16 and 3 heights instead of 2.
- *Another run of the same question:* the public command found a second proof for 20 items at 5/3 mm under rule II from nothing, with 22,716 other blocks.
- *Original clearances:* 17 items at K = 0 and 20 at K = 1 are impossible, turning included. 16 at K = 0 and 19 at K = 1 inside only stay undecided. Some passages between items are exactly 5.000 mm wide there, and no finite division of space can shut them ([why](cover.md#why-the-original-clearances-leave-some-sizes-open)).
- *K = 2:* a proof is out of reach for now. The search finds about 8 conflicts per round and needs 3 minutes for a round; a proof would need thousands of conflicts.

## Does the method pay?

**Geometry on demand, 24 new shelves** (part B of [the protocol](final_protocol.md), fixed before the shelves were built). All tables are on the same grid.

| Which failures of a proposed arrangement become conflicts | 0 relocations, 24 shelves: mean CPU time | 1 relocation, 8 shelves: closed within 1800 s | geometric mean |
|---|---|---|---|
| all failing items (proposed) | **9.8 s** | 8 of 8 | **1038 s** |
| **only the one farthest back (default now)** | 12.6 s | 8 of 8 | 1211 s |
| random arrangements instead of proposed ones | 14.0 s | 1 of 8 | 1756 s |
| every question in turn | 14.2 s | – | – |
| the cell with most conflicts | 14.7 s | – | – |
| all lists first, then the search | none closed in 120 s | – | – |

![Undecided sizes against effort](figures/final_allocate.png)

**Asking on demand pays; the finer rule hardly does.** Working out all lists first never finished in 120 s, asking on demand took 10 to 15 s. Taking all failing items was faster than taking one on all 24 and all 8 shelves (p = 0.008 for the 8). The factor at K = 1 is 1.17 (1.11 to 1.22), and the protocol had asked for 1.2 there. (At K = 0, a secondary measure, it is 1.28.) So by the rule fixed beforehand the simpler version is the default. The proofs on this page were found with the other one.

Halving all boxes instead of only those on open ways would take about 44 CPU hours for the wider rule, against 0.9 for the proof at 16 items. This is an estimate, not a run.

**The capacities hardly depend on the shelf:** 15 items at K = 0 on 23 of 24 shelves and 16 on one; 18 at K = 1 on six of eight and 19 on two. These are statements about the 7.5 mm grid.

**Mixed items, 24 new inventories** (part A). Mean CPU time to an arrangement at the proven capacity, 5 s if none:

| Method | All | Ordinary | Difficult | Reached |
|---|---|---|---|---|
| **default: stored cells, then search** | **0.16 s** | 0.07 | 0.24 | 282 of 285 |
| cells first, then items (last phase) | 0.43 | 0.21 | 0.65 | 278 |
| stored cells only | 0.51 | 0.08 | 0.94 | 265 |
| hill climbing from stored cells | 0.65 | 0.43 | 0.88 | 272 |
| cells and items together | 0.81 | 0.55 | 1.06 | 266 |

The default was faster than the last phase's method on all 24 (p = 1 × 10⁻⁷), by 0.28 s on average (0.16 to 0.42). Fixed cells are not enough alone: they fail on some difficult inventories. In practice a third of a second does not matter, so the finding is about structure: one or two sets of cells per K serve almost every inventory.

Capacities were settled for 95 of 96 cases. All 12 ordinary inventories reach the common limit of 15, 19, 20 and 22 items for K = 0 to 3. The difficult ones reach 14 or 15, 17 to 19, 20 and 22, with one left at 21 or 22.

## Execution

![Arrangement for 20 cylinders](figures/final_two_moves.png)

**12 new mixed inventories, 20 items, K = 2** (part C). All 12 have an arrangement that serves every item with at most 2 relocations from exact positions, each path executed twice. Ordinary inventories needed 1 to 6 tries, difficult ones 2 to 29. From the shelf as the arm stocked it, 95% of requests succeed (92.5 to 97.1%, over inventories), and all 20 on 4 of the 12 shelves.

| Inventory | Arrangements tried | Works from exact positions | Stocked by the arm: stored paths | with planning again | strict |
|---|---|---|---|---|---|
| ordinary 120 | 2 | yes | 17 of 20 | 20 of 20 | 7 of 20 |
| ordinary 121 | 6 | yes | 17 of 20 | 20 of 20 | 8 of 20 |
| ordinary 122 | 1 | yes | 15 of 20 | 19 of 20 | 9 of 20 |
| ordinary 123 | 3 | yes | 17 of 20 | 20 of 20 | 6 of 20 |
| ordinary 124 | 3 | yes | 16 of 20 | 18 of 20 | 7 of 20 |
| ordinary 125 | 4 | yes | 15 of 20 | 19 of 20 | 9 of 20 |
| difficult 100 | 23 | yes | 12 of 20 | 18 of 20 | 3 of 20 |
| difficult 101 | 29 | yes | 16 of 20 | 19 of 20 | 7 of 20 |
| difficult 102 | 8 | yes | 16 of 20 | 18 of 20 | 7 of 20 |
| difficult 103 | 2 | yes | 11 of 20 | 18 of 20 | 7 of 20 |
| difficult 104 | 3 | yes | 13 of 20 | 20 of 20 | 7 of 20 |
| difficult 105 | 13 | yes | 17 of 20 | 19 of 20 | 10 of 20 |
| **all 12** | 97 | **12 of 12** | 182 of 240 | **228 of 240** | 87 of 240 |

**19 cylinders, K = 1, with turning.** One request, filmed: the item is taken out, turned outside, put back, and the wanted item leaves. All 19 work from exact positions and 9 of them pass the strict tests. From the stocked shelf 17 stored paths work, 18 requests with planning again, and 8 pass the strict tests.

![A served request with turning](figures/final_success.png)

**Requests start from a shelf the arm stocked itself.** Items end up to 19 mm off their cells there, 8 to 13 mm at most on all shelves but one. Paths planned for exact positions then miss some requests. Planning again from the settled positions repairs most of them. This assumes that a robot can measure these positions, and that items are handed to it upright for loading.

**The strict tests** ask for no contact at all, drift of at most 4 mm, and an item that never swings back over the front. Few requests pass them, mostly because the last move to the hand-over pose swings the item back over the front edge.

**A failed request** (difficult 103, item at row 2, column 1, from the stocked shelf). The relocated item from (1,1) falls over when it is set down. The wanted item still comes out, but the request counts as failed.

![A failed request](figures/final_failure.png)

**Arrangements that failed:**
- *15 cylinders, K = 0.* The planner did not check the open hand against the item it was coming for. The left finger ran 5 mm into it and pushed it over. With that check and a longer straight exit the same number of items works, 30 of 30 checks.
- *21 cylinders, K = 2 (19 of 21 served).* One request works if the relocated items stand exactly at their cells; the arm sets them down 3 to 8 mm off. The other has no checked path even then.
- *22 cylinders, K = 2, with turning.* All 4 arrangements tried fail at the item (4,3): no level turn was found for the item that has to move.
- *21 cylinders, K = 2, with turning.* 13 of 2,739 listed arrangements were tried in 2.9 hours, none works. This is not a proof.

## What failed or was wrong

- **"A few geometric decisions control the answer": no.** Two proofs of the same statement share only 462 of about 5,000 conflicts. A proof needs thousands of small facts, and different ones will do.
- **An earlier claim is withdrawn.** The limits "for any motion" of the last phases assumed that the hand keeps its yaw longer than the planner requires. They are replaced by the ones above.
- **A rule of the planner was missing from our rules.** The planner counts the fingers as open during the carry, and keeps the arm under a low ceiling of its own. The first draft of this page did not say so, and a [reviewer](#independent-review) found a carry with closed fingers that contradicts one of its proofs. With closed fingers and the real ceiling, the carry alone no longer excludes 17 items at K = 0. Rule I came out of this: it needs no assumption about the carry, and the limit of 1 for at most 19 cylinders stands.
- **The original clearances resist in part.** We widened the clearances after seeing that. The wider ones are a new, slightly harder question. Later the exact ends settled 20 items at the original ones as well, but not 16 at K = 0 or 19 at K = 1 inside only.
- **Advantage of stored cells:** a pilot with equal numbers of layouts showed a large lead. With equal CPU time most of it vanished.

## Established, candidate, open

**Established** for this arm and shelf, for items at cell centres and a level hand that needs open fingers to pick up and set down: 20 cylinders need 2 relocations in the worst case, at 5/3 and 6/5 mm. With 1, at most 19 fit, and 19 work. With none, at most 16 fit, and 15 work. If items are carried as the planner does it, with 6 and 5 mm, the limit with none is 15, and the limit with 1 inside the shelf is 18.

**Candidate contribution:** smallest worst-case relocations for a given arm, with a lower limit for continuous motion that does not depend on how items are carried, and an executed arrangement that reaches it. The parts are known: implicit hitting sets, conservative boxes, monotone conflicts. We found no earlier work that combines them this way ([related work](related.md)).

**Strongest other explanation.** The numbers may mostly reflect the width of the open hand and the "no reaching over items" rule, not deep structure. Rule I even supports this: the open hand's way in and out alone gives the limit of 19 for K = 1. 15 items at K = 0 on 23 of 24 changed shelves fits that. A simple rule for the hand might then predict them without this machinery. The simplest such rules fail, though: counting whole free columns gives 24, 18 or 14 items for K = 0, depending on how many the hand needs ([corridor model](corridor_review.md#the-comparison-that-mattered)), not 15. A finer rule we have not tested.

**Missing for a paper:** a second arm, a real shelf, limits for K = 2 and more, and a limit for continuous motion with mixed items.

## Next decision

**A second arm, or the turning manoeuvre for mixed items?** I recommend the second arm. It decides whether these numbers are about shelves or about this hand.

## Changes and limits of this run

**After the protocol was fixed**
- *Rule I* was made after the review, not planned. Its proofs answer an objection, they are not a frozen test.
- *A proof that was wrong.* The first proof for 20 items under rule I came from a program error: a comment had switched off the part that allows a relocation over the outside. The plain checker accepted it, because it takes the blocks as given. `sim.recheck` refused it: 15,892 blocks were open. The error was made after all proofs under rule II and does not touch them, nor K = 0. After the fix the search was run again from the start, and `checks/test_rules.py` now tests this part.
- *A run that failed.* 16 items at K = 0 under rule I with 9 halvings ran out of memory after 1.6 hours. With 6 halvings it ended with a candidate.
- *Memory.* The planner for mixed items can need more than 30 GB. A limit of 25 GB, later 42 GB, stopped or froze runs for hard101, hard102 and mixed121. They were started again from the beginning with the same settings. Since then the process restarts itself between arrangements and keeps what it learned.
- *Unknown stop.* On 29 December at 21:08 a stop signal of unknown origin ended several of our runs. The unfinished inventories were started again from the beginning.
- *A test that failed.* The second box audit first reported 8 contradictions in 634,284 states. In all 8 the held item stood partly beyond the side of the opening, which the rules forbid and the test did not check. With the check added the same samples pass, and so do 1,261,872 new ones.

**Shared machine.** The limit was three threads. It was exceeded three times by mistake: twice for one to two minutes with a fourth thread, once for about 8 minutes, when two jobs shared a core.

**Computing time:** 87 of 96 CPU hours.

## Independent review

One fresh agent (Claude Opus 5.6, set to Medium; read-only, with no part in the work) tried to break the claims. It ran about 16 CPU minutes of its own checks.

| Objection | Outcome |
|---|---|
| The proofs count the fingers as open during the carry, and the rules did not say so. A carry with closed fingers contradicts a block of the proof for 16 items | Right. Rules corrected; that proof now stands under rule II only. New proof for 20 items at K = 1 that does not depend on the carry (rule I) |
| The planner's low ceiling was missing from the rules too | Right. Stated; rule I uses the real ceiling |
| "Proved" at 5/3 mm was ahead of its checks | Right at that time. Both checks have since finished |
| Items stand off their centres in simulation, the proofs need exact centres | Right. Stated next to the claims |
| Execution accepts contact up to 0.5 mm | Right. Stated |
| The second check takes single boxes from the search | Right. Wording changed |
| "The wanted item is not moved first" was missing from the rules | Right. Stated. On the lists for 6/5 mm the answer for 20 items stays the same without it |
| Work on container relocation with unknown order was missing | Added to [related work](related.md) |

It could not break the bounds, the search, the proof checker or the statistics. The corrections, rule I included, were checked by the author and by the programs above, not by a second review.

## Commands

```
python -m sim.proof check results/proof_16_cylinders.json.gz
python checks/test_cover.py
python -m sim.moved --margin 0.005 --clear 0.003 --out grid/base                                 # the arm's grid for these clearances
python -m sim.certify --moves 1 --items 21 20 --hand empty --all --grid grid/base --folder boxes --out r/x5   # rule I: search, proof file, check
python -m sim.certify --moves 1 --items 21 20 --turn --all --grid grid/base --folder boxes --out r/x5t        # rule II with turning
python checks/test_rules.py --folder boxes                                                                    # do the answers follow the rules?
python -m sim.recheck r/x5_1_20.json.gz --hand empty --folder boxes --depth 6 --margin 0.005 --clear 0.003    # the ways through the boxes again, with other code
python checks/test_fine.py 3.75 128 2 --folder boxes --depth 6 --cuts 800 --margin 0.005 --clear 0.003 --hand empty
CLEARANCES=0.006,0.005 python -m sim.realise --routes strict6.json --cells cells.json --moves 2 --items 20 --tables tab6 --margin 0.006 --exit 0.06 0.045 0.03 --clean --out r/20
CLEARANCES=0.006,0.005 python -m sim.settled --run r/20 --moves 2 --tables tab6 --margin 0.006 --out r/20/settled
python -m sim.allocate --shelves shelf/s0 --moves 0 1 --top 18 21 --seconds 120 1800 --out runs.json
```

Everything but the first two needs the simulator export, which is not in the repository.
