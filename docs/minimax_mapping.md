# From arm motion to lists of cells: definition and accuracy

How the arrangement search asks "can this item move while those cells are occupied", what that answer is worth, and what it costs.

## Definition

**Hand pose.** The hand stays level. A pose is a yaw `ψ` (16 values, 22.5° apart), a grasp height `g` (middle or near the top) and a position `(x, y)` on a 7.5 mm grid (68 × 95 nodes, cell centres are nodes; an earlier version of this page said 60 × 95, all stored tables have 68). Carrying height is grasp height plus the lift.

**Arm configuration.** A pose fixes six numbers and the arm has seven joints. Joint 7 is stepped by 5° (72 values). The other six then have at most eight closed-form solutions (elbow, shoulder, wrist signs). A **node** is `(x, y, q7, branch)` for one `(ψ, g)`. It is kept if it is inside the joint limits and clear of the shelf and of the arm itself (meshes, distance queries of the simulator).

**Masks.** For each node the table stores one 36-bit word: the cells whose item would come closer than the margin (5 or 8 mm) to links 1 to 6. A second word per hand position stores the same for link 7 and the gripper, a third for the carried item. Items are columns of full height. For mixed items there are three words, one per width class.

**Edges.** Two nodes are joined if their positions differ by at most one grid step per axis, their joint-7 index by at most one, and no joint differs by more than 0.35 rad. Yaw and height do not change inside the shelf.

**A move.** With cells `O` occupied, item `t` can leave if, for one `(ψ, g)`, one node at its cell
1. is joined to the front strip by nodes whose link, hand and item masks avoid `O` (item in hand, raised), and
2. is joined to the front strip by nodes that avoid `O` and `t` for the open, empty hand (raised, or at grasp height), and
3. ends in front regions from which the planner's own joint-space search has found a way to the ready pose and to the handoff.

A relocation to cell `c` needs the same with a carry route from `t` to `c`, a clear hand retreat at `c`, and `c` empty.

**Ways.** The answer never turns from no to yes when an item is added. It is therefore described completely by its smallest sets of cells that must be empty. These **ways** are listed by dualisation: take a smallest set of occupied cells that spoils all known ways, ask the table, widen the route that is found until no more cells can be filled, repeat until every such set blocks the move. The search for arrangements uses the lists alone.

**What changes after a relocation.** Only the occupied set. The lists do not. So one list serves every layout, every target and every step of a plan.

## What is exact and what is not

| Part | Status | Direction |
|---|---|---|
| Inverse kinematics at a node | exact, all eight branches | |
| Distance arm–item, arm–shelf, arm–arm at a node | exact for the simulator's meshes | |
| Ways for a given table | complete, each one minimal | |
| Items as full-height columns | conservative | no reaching over an item |
| 16 yaws, two heights, yaw fixed inside the shelf, level hand | restriction | may miss motions |
| Items set down at cell centres only | restriction | may miss arrangements |
| Joint limit 3.1 rad on all joints, as in the source planner | conservative | the arm allows more on some joints |
| Joint step of at most 0.35 rad per edge | conservative | |
| Front regions joined by random search | conservative | a region without a path found counts as closed |
| Item classes: rounded up in width | conservative | |
| Height classes: a way must be clear for three heights of the class | conservative at these heights, assumed between | both |
| Margin tested at nodes only | optimistic between nodes | an edge may come closer than the margin |
| Heights between grasp and carry level | optimistic | checked in planning only |
| One pose of a front region stands for the region | optimistic | checked in planning only |
| Hand to its own item on the way in: 1 mm | as in the source planner | |

So a "yes" is a candidate for planning and execution, and a "no" is a statement about this restricted set of motions. Neither is a statement about all motions.

## Checks

**1. Between grid nodes** (`sim.audit edges`). 1,280 random edges of the 5 mm tables, each tested at a quarter, half and three quarters. None came within 5 mm of an item that neither end is close to. With a finer scale 4 of 600 edges came closest at 5.0 to 5.2 mm. Every intermediate pose had a solution on the same branch. The steps are short against the margin, so invalid edges are not a practical problem.

**2. Is a "yes" right?** (`sim.audit yes`). 40 random ways, each executed in the hardest shelf that allows it: every cell that the way does not need is full, so no other way is left.

| Target in | Executed | Not |
|---|---|---|
| Rows 0 to 3 (front) | 19 | 3 |
| Rows 4 and 5 (back) | 5 | 13 |

So 16 of 40 ways are not realised. For 10 the finer check found no valid path (lift, carry or approach between table heights, or margins at 2.5 mm steps); 6 had a path that failed when executed, by slip or contact. This is the largest weakness of the mapping, and it is in the back rows. In real arrangements most items have several ways, and other relocations can be tried, so whole arrangements fare better than single ways.

**3. Is a "no" right?** (`sim.audit no`). 24 random smallest blocking sets, tried with another planner: numeric inverse kinematics from many starts, no grid. It delivered the item in 2 of the 24. One of the two paths is also found on a finer grid, the other is not. So a "no" is wrong for some shelves, and a limit from the lists is a limit for this grid and these rules, not for the arm. (No path found in the other 22 proves nothing either.)

**4. Does the grid matter for the answer?** Tables with 5 mm instead of 7.5 mm steps and 3° instead of 5° for joint 7: 13,218 ways instead of 12,816, 272 instead of 260 out of the shelf. The capacities stay the same for K = 0, 1, 2, 3 (15, 18, 21, 22), and for K = 0, 1, 2 the lists of optimal arrangements are identical (1, 70 and 2). Refining everything was not worth its cost (2.5 CPU hours, against 0.5).

**5. Does the height range of an item class matter?** Yes, a lot. A mixed item is tested at the lowest, middle and highest height of its class. With two height classes the most items that any mix can reach is 13, 17, 19 and 21 for K = 0 to 3. With five narrower ones it is 15, 19, 20 and 22. The earlier result that mixed sets of 20 need three relocations came from this rounding. Here refinement pays, and it is what the mixed results use.

**6. Which "no" also holds for continuous motion?** `sim.outer` keeps only the plane outline of hand and item and, at the grasp, links 6 and 7, with all grid errors subtracted. It certifies only 1 of 150 smallest blocking sets. *Correction, 29 December:* it also assumes that the hand keeps its yaw until the item is almost outside, which the planner does not require. So what it forbids is not forbidden for every motion. It is replaced by the boxes in [cover.md](cover.md).

**What this means for the arrangement search.** Limits from the lists are stable against the grid, so they describe the restricted motions well. They are not limits for the arm. Arrangements from the lists must be executed, and some fail, mostly through items in the back rows. That is why `sim.realise` goes through the optimal arrangements until one works.

## Cost

| | Identical items, 5 mm | Mixed items, 15 classes, 5 mm |
|---|---|---|
| Arm tables | 240 MB, and 230 MB at grasp height | 384 tables |
| Building them | about 1 CPU h | 2.3 CPU h |
| Lists | 12,816 ways, 0.15 MB | 8 MB |
| Compiling them | 0.5 CPU h, 1.7 million table queries | 4.7 CPU h |
| One question | about 10 ms on the tables | about 1 µs on the lists |
| Executing one request with planning | about 15 s | 15 to 60 s |

The preprocessing is done once for the arm, shelf, margin and item classes. A search for K = 3 asks for 10⁸ to 10⁹ states: on the tables that would take weeks to months.
