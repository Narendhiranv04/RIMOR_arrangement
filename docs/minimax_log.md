# Research log, 28 December 2026

| Question | Test | Outcome |
|---|---|---|
| Can the limit for K ≥ 3 be proved at all? | Search cell by cell with plans reused and conflicts learned | No: 12 of 560 parts in 480 s |
| Does branching on conflicts do it? | Conflicts, disjoint conflicts as a bound, memory of conflicts | Yes: K = 3 in minutes, K = 4 at 25 items in 34 min |
| Is the search right? | Brute force on small random models | Found a real bug (plans shorter than the limit were skipped). Fixed, limits computed again, unchanged |
| Do limits for cylinders carry over to mixed items? | Envelope item | Yes, one computation for all inventories |
| Why did mixed sets need three relocations? | Lists for single heights | Rounding heights to two classes cost up to two items. Five classes |
| Does a finer grid change the answer? | 5 mm and 3° instead of 7.5 mm and 5° | No |
| Are the lists right? | Edges, 40 forced ways in simulation, 24 blocks with another planner | Edges fine. 16 of 40 ways fail, mostly in the back rows. 2 of 24 blocks are wrong |
| Can limits be made valid for every motion? | Weaker planar model | Only weakly, and with a mistake: see the correction in the review |
| Do mixed inventories reach the limit? | Frozen test, 16 new inventories, K = 0 to 3 | Yes, 64 of 64 |
| Does choosing cells first help? | Same number of arrangements scored | Yes against hill climbing (16 of 16), a little against annealing on both (13 to 3) |
| From which mix on is the limit missed? | 15 made-up mixes | From 80 to 92% fat items on |
| Do optimal arrangements work? | One after the other in simulation | 14, 18, 22 cylinders for K = 0, 1, 3; five mixed cases. Not 15, not 21 |

Tried and dropped: K = 5 (too slow), listing all ways between two cells in the weaker model (too many), mirror symmetry (only 47% of ways have a mirror image, because the arm is not symmetric), capacity by nested subproblems (slower than conflicts).

# 29 and 30 December 2026

| Question | Test | Outcome |
|---|---|---|
| Can geometry be asked only where the search needs it? | Certified boxes, halved where a way is still open | Yes. Halving all of them would cost about 50 times as much (estimate) |
| Do the limits hold for continuous motion? | Proof files, plain checker, blocks computed again by other code | Yes at 6 and 5 mm: 16 at K = 0, 19 at K = 1. At 5 and 3 mm for 20 at K = 1, not for 16 and 19 |
| Why did 19 at K = 1 stay open? | Looked at the one motion the candidate needs | Start and end were allowed 2 mm off the cell centre. Exact ends closed it |
| Is there an arrangement that turning outside makes possible? | Built the manoeuvre | Yes, 19 at K = 1 works. A free turn lets the item slide 18 mm, a level one 12 mm |
| Does turning give more at K = 2? | 21 and 22 items, 17 arrangements | Not found |
| Which failures should become conflicts? | 24 new shelves, frozen test | All failing items: 1.17 times faster than one. Below the 1.2 asked for, so the simpler rule is the default |
| Are sets of cells reusable over inventories? | 24 new inventories, frozen test | Yes, one or two per K. 0.16 s against 0.43 s |
| Do mixed arrangements work in simulation? | 12 new inventories | 12 of 12 from exact positions, 228 of 240 requests from the stocked shelf |

A review of this phase then found that the proofs count the fingers as open during the carry.

| Question | Test | Outcome |
|---|---|---|
| Does that matter? | Fingers closed on the item, real ceiling | Yes: 17 at K = 0 is then no longer excluded by the carry |
| Do the limits need the carry at all? | Only the open hand's way in and out counts, at two heights, real ceiling | No: 17 at K = 0 and 20 at K = 1 stay impossible at 5 and 3 mm |
| Is that proof right? | Blocks computed again by other code | The first one was not: a program error. Found by the recheck, fixed, run again |

Tried and dropped: a proof for K = 2 (about 20 rounds an hour), 5 and 3 mm with 12 halvings for 16 items (exact fits stay open), free turns outside (the hand tips).

31 December 2026, [certified limits](certified_review.md):

| Question | Test | Outcome |
|---|---|---|
| Does a limit need to know where items can be parked? | Relocated items vanish once the hand reaches them | No. 20 items at K = 1 stay impossible, with a quarter of the geometric facts, and limits for K = 2, 3, 4 come for a few CPU minutes each |
| Can the limits be reached? | Joint paths checked as continuous motion, exact positions | 15, 19, 22 and 24 items for K = 0 to 3, against limits of 16, 19, 23 and 26 |
| Is the hand the bottleneck? | Hand alone in the plane, from both sides; then parts of the arm added | No: 24 and 25 items for the hand alone |
| Does the opening of the fingers matter? | 4, 6, 8 mm | Not for the limits. For single motions, yes |
| Another arm? | Panda with the same hand, grid only | 14 and 20 (removal) instead of 15 and 19 |
| What does the proof hang on? | Hand may stop beside the centre, in a square around it | On a stop within 0.5 mm at 5 and 3 mm, 1 mm at 6 and 5 mm. For K = 1 at 5 and 3 mm one arrangement of 20 passes the test with stops up to 2 mm: 19 items on the arm's grid, the last one only in a finer search. The elbow at the front edge of the board decides, not the hand |
| Why do stocked shelves fail strict tests? | Item kept in front of the shelf on its way to the handoff | 68 to 123 of 160 strict requests on new stockings, still no perfect shelf |

Tried and dropped: clearance 0 (out of memory at 45 GB), items up to 1.8 mm off their centres (21 items stay open), proving 23 items at K = 2.
