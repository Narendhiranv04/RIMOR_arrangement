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
