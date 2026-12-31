# Protocol: one model for both sides of "20 cylinders need 2"

Fixed on 31 December 2026, before the comparisons below were run. Changes made later are listed at the end with their reason.

## Question

A layout `A` puts `N` identical cylinders on a 6 × 6 shelf, each at the centre of its own cell. Every request starts from a copy of `A`. The cost of a request is the number of moves of other items before the wanted one is out. `K*(N)` is the smallest worst cost over loadable layouts.

1. Is `K*(20) = 2` for **one** stated model, with the lower and the upper limit both in it?
2. How much of the capacity does the open hand alone explain, without the arm?

## The removal relaxation

`P(t, S)`: the empty open hand may reach the item at `t` from the front while all other items of `S` stand. "Not decided" counts as yes.

    D(t, S, 0) = P(t, S)
    D(t, S, k) = P(t, S)  or  some x in S, x ≠ t, with P(x, S) and D(t, S − x, k − 1)

An item that the hand reaches disappears at cost 1. Nothing is assumed about how it is carried, where it is put or how the hand leaves it.

## Assumptions of each statement

| | Lower limit from `D` (new) | Lower limit under rule I (last phase) | Lists of motions | Kinematic witness (new) | Simulation |
|---|---|---|---|---|---|
| Items at the start | exactly at cell centres | same | same | same | cell centres, or as the arm stocked them |
| Where a relocated item ends | anywhere, also outside the shelf | exactly at a free cell centre | cell centre | exactly at a free cell centre | where it comes to rest |
| Untouched items | stand still | same | same | same | may move up to 4 mm |
| Way to an item | from `x ≤ 0.21` m to the cell centre: one of 16 directions, level, one of 2 heights or 25 mm above | same | same, on a grid | the same, checked between samples | as planned, executed |
| Way out after setting down | not used | same as the way in | same | the same, checked | executed |
| Carry | not used | not used | planner's rule | planner's rule, checked | executed |
| Opening of the fingers | item + 6 mm on each side on the way in | same | same | same | commanded |
| Clearances | 5 mm to items, 3 mm to the shelf (primary); 6 / 5 mm separate | same | same | at least 5 / 3 mm | contact up to 0.5 mm accepted |
| Items as obstacles | upright cylinders as tall as the space (nothing passes over) | same | same | same | real height |
| Joints | planner's limits (docs/cover.md) | same | same | same | same |
| Ceiling | the shelf's own | same | the planner's low one | the planner's low one, which is stricter | same |
| Wanted item moved first | allowed (R1) | not allowed | not allowed | does not happen | does not happen |
| Numbers | double precision with 0.05 mm allowance | same | exact on the lists | double precision | simulation |

**What must be included in what.** A lower limit transfers to a motion only if the motion is in its model. So a witness counts for the upper side only if all of its ways to an item satisfy the third column block above. Rule I with destinations is inside `D`: every plan under rule I is a plan of `D`. Rule II is not inside rule I, nor the other way round. `D` contains the ways in of both, if the hand is open to at least the stated width on the way in.

**What could break `D`.** Pushing an untouched item aside; taking two items at once; tilting the hand; passing over an item; coming with fingers less open; a layout off the cell centres; a hand that stops farther beside the centre of the item it takes than the proof allows.

## Steps and gates

| Step | Test | Gate |
|---|---|---|
| A | Audit of the 20-item proof of the last phase | any failed check stops the use of that proof |
| B | `D` at N = 20, K = 1, 5/3 mm: search, proof file without destinations, plain check, second check of all ways | closes: this is the lower limit used for question 1. Does not close: name the layout, decide whether the boxes or the relaxation are too loose |
| C | Witness for 20 items, K = 2, in the same model: positions exact, loading and all requests, clearance between samples checked | complete: question 1 is answered "yes" for the model. Else: interval |
| D | Hand only: the arm's links and joints are left out, everything else stays. K = 0 and 1 around the known sizes | excludes 20 at K = 1: holds for every arm with this hand. Does not: which cells differ |
| E | One factor at a time: opening of the fingers 4, 6 (nominal) and 8 mm on each side | bounds and lists for each; execution only if cost allows |
| F | A second arm, Franka Panda, with the same hand and shelf; its base is placed by one rule fixed beforehand: the same reach centre as the xArm7. Grid and execution only, no continuous limit | runs only if B to D are finished within budget |
| G | Recount of the 12 stocked shelves; one simple change of the exit, tried on old cases, then tested on fresh stockings | frozen before the fresh stockings |

For `D` at larger K, N is raised only while a run is expected to take less than 3 CPU hours.

Limits: 48 CPU hours in all, three threads, no GPU. A stopped search is reported as stopped. A layout that survives the boxes is a candidate, not a witness.

## Part G, frozen on 31 December 2026 before any new stocking

Development, three spent stockings (mixed120, hard104, hard103). All requests are judged by the strict tests: contact, drift of untouched items, and the item never coming back over the front edge once it is out. The common failure is the last one: the free arm motion to the handoff swings the item back over the shelf edge.

- **A:** a stored path that is not strict is planned again, up to three times.
- **B:** the same, and on the way to the handoff the held item must stay 15 mm, or if that finds nothing 8 mm, in front of the shelf. Nothing else differs (added later: with two distances to try, one plan of B may test up to 12 ways out, one of A up to 8). `sim.settled --strict --outside 0.015 0.008`.

Test: eight new stockings, mixed132 to mixed135 and hard112 to hard115, 20 items, K = 2, arrangement search and stocking as in the last phase (`sim.realise`). A and B start from the same stocked state. Reported in this order: shelves with all 20 requests strict; shelves with all 20 requests served; strict requests per shelf, A against B, with the shelf as the unit. An inventory that finds no arrangement or is not stocked completely stays in the count as such. No further change after the first result.

## Changes after the freeze

| Change | Reason |
|---|---|
| Hand alone: first numbers withdrawn, all runs repeated | Two equal corners in the outline gave an undefined distance. The outline now keeps each corner once |
| Hand alone on a finer grid, 0.625 mm, for 4 and 8 mm of opening | With 1.25 mm the two models did not meet |
| Rule text counts in the hash of a proof; `sim.recheck` takes the conditions from the proof and refuses others; stored boxes carry their conditions | Our own test showed that a proof could be checked against the wrong clearances. No result changed |
| Clearance 0 / 0 mm at 22 items: stopped, no answer | Out of memory at 45 GB after 1.6 CPU hours |
| Witnesses for 15, 21, 22 and 24 items added | The limits from removal reached further than expected, so the other side was tried as well |
| Kinematic check extended: the way between handoff and shelf when loading, the solid base under the board, tolerances and joint limits enforced, fingers closed on the item, fingers opening and closing. Paths that failed were planned again | The reviewer found the first gap: 2.77 mm to the ceiling where 3 mm is asked |
| How exactly the hand has to stop at the item: new runs with stops up to 0.25, 0.5 and 1 mm beside the centre, and more halvings for these states | The reviewer showed that the limit depends on it. The limits quoted in the report are those for 0.5 mm |
| "Wanted item moved first" is allowed for `D` | The table said otherwise. R1 covers it |
| Panda: base at the xArm7's shoulder height (0.387 m), own joint limits | "Same reach centre" as written above. It was not executed: grid only |
