# Protocol: does the arrangement itself make requests more reliable?

DRAFT until the line "Frozen" below carries a commit. Nothing in the confirmatory part has been run or looked at before that commit.

## Question

A shelf of 20 items is stocked with errors. A stocking is **complete** if every one of the 20 items can be fetched from it, each request starting from the same stocked state, with at most K = 3 relocations. Does optimising the arrangement (which item stands in which cell, in which order and from which direction it is loaded) raise the share of complete stockings beyond what better motions alone reach with the same computing time?

## Arms

All start from the same layout, loading paths and first paths of an inventory (step 0, the same cost for all). Each has the same budget of CPU time for everything it does, failed attempts included.

| Arm | Layout and loading | Motions |
|---|---|---|
| A | as they are | the last phase's planner, repair and independent choice |
| W | as they are | the policy of A with the fingers opened 6 mm wider on each side, no further planning |
| B | as they are | fingers opened wider, grips near the loading direction where possible, repair on failing practice shelves |
| D | same cells, new loading directions and order | as B |
| C | cells, loading directions and order may change | as B |

C against B is the main comparison. D separates the loading direction from the cells. W tells how much of B needs planning at all.
