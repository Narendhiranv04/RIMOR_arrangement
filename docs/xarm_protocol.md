# xArm7 check of the corridor result: protocol

Written before any run. Changes are appended at the end with a reason.

**Question.** Do K\* = 0 at 20 items and K\* = 1 at 25 survive the RIMOR xArm7 geometry for the two-aisle layouts? If not, which constraint breaks them, and what is the simplest model that predicts it?

## Fixed setup

- The pinned RIMOR planner source, unmodified and hash-checked. MuJoCo 3.16.0, NumPy 2.2.6. Nominal base and `q_ref`.
- 6 × 6 cells, 75 mm pitch, support 0.55 m, clear height 0.60 m, no side walls. Upright items, 16 level azimuths, two grasp heights.
- Margins and virtual rules as in the source: 3 mm to structure, 5 mm to items, 6 mm carry gap, no reaching over items (each item is a vertical column), arm ceiling at the tallest item + 0.10 m.

## Extraction (new; the source only moves items between cells)

1. Reach the item: a level route at grasp height ending in a straight approach of at least 70 mm. If that fails, the source's own hover move.
2. Lift 25 mm and carry upright at a fixed yaw, as the source does, on a route that leaves through the front.
3. From the front strip or outside, a joint-space move with the item attached, to the handoff.

- **Front plane:** x = 0.155 m, checked against the compiled model. The whole item must end at least 5 mm outside it.
- **Aperture:** while any part of the item is behind the plane, all of it must stay within |y| <= 0.365 m, the shelf's inner half width. The hand and arm may use the open sides; the item may not leave there.
- **Handoff:** an arm pose outside the shelf, still holding the item (see the changes at the end).
- **Deviation:** the source keeps the carried item within 0.244 m of the centre line. This study allows the whole aperture and also reports a narrower limit equal to the grid width.

## Outcome classes

| Class | Meaning |
|---|---|
| VERIFIED | Full plan found and executed in MuJoCo: item held, outside, nothing else moved more than 4 mm |
| GEOM_BLOCKED | No route for the hand and item outline at any of the 16 azimuths, on a grid test that errs towards "possible". A proof within the stated rules, not for other grasps or rules |
| REACH_BLOCKED | The outline alone has a route, but every such route needs the wrist further from the shoulder than the arm is long. Also a proof |
| WRIST_BLOCKED | (added later) Hand and reach allow a route, but at every such grasp links 6 and 7 come within 5 mm of an item column, or 3 mm of the shelf, at every joint-7 angle. A proof |
| NO_PLAN | Geometry allows a route but no plan was found. The furthest failure is recorded: IK, structure, arm against item, or free-move search. Never read as infeasible |
| EXEC_FAIL | A plan was found but execution did not verify |

## Runs

1. Empty shelf: 36 cells, reference cylinder (radius 18 mm, height 150 mm), all 32 grasps.
2. Two-aisle layouts with 20, 24 and 25 reference cylinders, every item as the target.
3. The same layouts with three fixed mixed inventories, drawn from the RIMOR size ranges with public seeds 0, 1 and 2.
4. At 25 items: the proposed relocation of the item at cell 31 to cell 4, return to `q_ref`, then each target that needed it.

At most 8 worker processes at low priority. Other jobs on the host take precedence.

## Predictions

- Every cell is extractable on the empty shelf.
- Most items behind the front row fail in the inner columns. The hand is about 144 mm across its linkage and 104 mm behind it, against 114 mm between 18 mm items across a one-column aisle, and it cannot turn inside one.
- The outer columns do better than the corridor model suggests, because the hand can work from the open sides.

**What would overturn the concern:** inner-column items in rows 2 to 5 verified in the 20-item layout.

## Changes before any recorded run

- **Handoff pose.** At `q_ref` the held item points into the shelf and its end stays behind the front plane. The handoff is now a hand-down pose at x = 0.065 m, y = 0, z = 0.75 m, turned 90 degrees so the item lies along the front. Found on an empty-shelf smoke test.
- **Creep.** A held item creeps along the fingers at about 1 mm/s in MuJoCo, up to about 15 mm per extraction. Physics is unchanged. The planned aperture clearance is 15 mm instead of 3 mm, and creep is recorded. "Held" allows up to 20 mm.
- **Back wall and reach.** The outline test now includes the shelf's back wall; without it, grasps from behind the shelf passed. A reach test separates "too far for the arm" from "IK did not converge". A second IK tier (90 starts, half of them mirrored) is tried before NO_PLAN is recorded, because the default starts are not symmetric. Found on a 20-target smoke test. (Checked later: the arm's joints mirror but its link bodies do not, so left and right outer columns can really differ.)
- **Lower bound.** For blocked items, the fewest items that must be deleted before any yaw has a route within the arm's length is also reported. Moving an item cannot help more than deleting it, so this bounds that target's relocations from below under the stated rules.

## Changes after the layout runs

- **Grid allowance.** A brute-force test showed the start cell was treated differently in two routines. The review that followed found the wall and aperture limits had no allowance for grid error, so "proved" was too strong. Every limit is now relaxed by 2.8 mm in the proof tests, and all planar verdicts are recomputed. Simulated plans are unaffected.
- **Hand-only entry.** Added for the item at (5, 1), to decide whether the proposed relocation can start at all.
- **Capacity bound.** Added `sim/capacity.py`, because one failing layout does not show that every 20-item layout fails. It bounds how many items can leave directly over all layouts, using only the planar test.

## Changes after the layout verdicts

- **Unmodified-planner check.** The study's planner uses the planar test as a gate, so its failures cannot confirm that test. The source planner, untouched, is asked to move each item of the 20-item layouts to the empty front row.
- **Other layouts.** One two-column aisle (`wide20`), and the layouts found by the capacity bound (`planar22`, `closed21`, `open19`), to test whether the failure belongs to the two-aisle layout or to the arm.
- **Real hand outline.** These layouts are routed with the outline of the real hand meshes at the source's 5 mm item margin, because the source's simplified carry outline alone would block them. The first version of this run kept the 6 mm gate by mistake and never tried inner items with 5.4 mm of room. It was fixed and rerun; the counts did not change but the reasons did.
- **Wrist test.** Link 7 is fixed to the hand and link 6 turns with joint 7 alone, so one angle sweep covers every arm configuration at a hand pose. Added after the rerun showed links 5 and 6 hitting the opposite column. Checked against 33 IK solutions.

## Changes after the independent review

- **Finger opening.** The capacity program used the hand with fingers closed on the item. The source checks every pose with the fingers pre-opened. The program now does the same; the closed case is kept for comparison.
- **Grid.** The capacity program and the 19- and 21-item layouts use a 1 mm grid (`GRID_MM=1`), which cuts the proof allowance from 2.8 to 1.1 mm.
- **Untried targets.** The planner needs the full margin, while a proof of "blocked" gives the grid allowance away. Eight undecided two-aisle targets fell between the two and were never tried. They were rerun on the 1 mm grid.
- **Real hand, two aisles.** The lower limits are also computed with the real open hand at 5 mm and the wrist test.

## Changes for the whole-arm phase

- **Question.** The smallest worst-case count for 20 identical cylinders. Go/no-go test: do the arm tables settle most of the 10 undecided items of the 19-item layout? They settled all 10.
- **Limits** use generous rules, so that no working plan is excluded: no way in or out for the empty hand, and moved items only gripped and lifted. Added after the review found the first search stricter than earlier executions.
- **Witness.** Relocations are real: the item is set down in an empty cell and the hand gets out. Items stay where the previous step left them. A delivered item is carried upright until all of it is outside, then moved to the handoff pose.
- **Contact.** A run fails if the arm or a carried item presses more than 0.5 mm into the shelf or another item. Added after the review. All runs verified in the earlier phase also meet it.
- **Loading** is checked by executing the unloading paths in reverse, one item at a time, with the item starting in the hand.

## Changes for the two-move phase

- **Search repair.** An interrupted parking search is no longer remembered as impossible, the item count is kept, and a blocking item only has to reach another cell, not leave the shelf. Earlier two-move searches and the exclusions learned from them are discarded.
- **Exhaustive search.** Route lists replace the search over cuts. Limits are reported for the grid only, under strict and generous rules.
- **Tables carry their origin.** Each folder records the model, clearance and joint limits it was built with. A mismatch, or a missing front file, now stops the run.
- **Tilt.** A path is rejected if the target tilts more than 10 degrees before all of it is outside.
- **Loading paths** are chosen by executing them, like the request paths.
- **Placement error.** Saved paths are tested on shelves whose offsets are drawn from those seen after loading. Whole shelves, not requests, are the independent unit. Paths may be chosen on practice shelves with one seed and are judged on shelves with another.
- **Failed deliveries.** If a direct delivery fails when executed, plans with relocations are tried next. The executor used to give up. It also accepts at most 0.4 mm of contact now, because the replay allows 0.5 mm and measures slightly differently.
- **Mixed inventories.** Item classes: three widths and two heights, rounded up. Four ways to choose a layout are compared with the same number of evaluations, fixed before searching. Seeds mixed100 to mixed119 are reserved and have not been generated.
