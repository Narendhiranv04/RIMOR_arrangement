# From arm motion to lists of cells: definition and accuracy

How the arrangement search asks "can this item move while those cells are occupied", what that answer is worth, and what it costs.

## Definition

**Hand pose.** The hand stays level. A pose is a yaw `ψ` (16 values, 22.5° apart), a grasp height `g` (middle or near the top) and a position `(x, y)` on a 7.5 mm grid (60 × 95 nodes, cell centres are nodes). Carrying height is grasp height plus the lift.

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

