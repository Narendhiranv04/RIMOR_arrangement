# Corridor study: result and decision (2026-12-22)

**In the corridor model the answer is exact: K\* = 0 at 20 items and K\* = 1 at 25.** A two-aisle layout attains both, so no optimizer is needed at these sizes. This is not evidence about the xArm. Requiring a two-column lane is enough to make 20 items need at least one relocation.

## Result

Model `front-extraction-v1`: 6 × 6 cells, items interchangeable, arm and payload volume omitted.

| Items | [L, U] | Mean moves | Targets served | Aisle baseline | Solver time | Baseline time |
|---|---|---|---|---|---|---|
| 20 | [0, 0] | 0 | 20/20 | same | 2.9 s | < 1 ms |
| 25 | [1, 1] | 0.08 (minimum possible) | 25/25 | same | 2.9 s | 3 ms |

- **Aisle layout.** Columns 1 and 4 are empty and the other four are filled. The 25th item goes at the back of an aisle.
- **Hardest request (n = 25).** Cells 30 and 32, the back-row neighbours of the item in the aisle (item 21, cell 31). One move, item 21 to cell 4, frees either. The other 23 leave directly.
- **Loading.** The order is in each JSON file and replays in the scorer. Loading excludes nothing in this model: each column's front item always has a clear straight lane, so every layout is loadable.

## Why the lower bound holds

Direct access depends only on the first occupied row of each column. Enumerating all 7^6 = 117,649 such profiles gives at most 24 directly reachable items, so 25 items need at least one relocation. The same table shows at least two items blocked at n = 25, which fixes the minimum mean at 2/25. A separate row-by-row count of all layouts also gives 24, attained by exactly one layout. The reviewer's own code agrees.

3 × 3 exhaustive check: all 2,304 distances match the oracle. K\* is 0 for 1–6 items and 2 for 7 items. 8 and 9 items have no solution, by exhaustion.

## The comparison that mattered

One ablation changed only how many adjacent columns a lane needs. It is an invented rule and the supplied scorer does not cover it.

| Lane width | Zero-move capacity | K\* at 20 items |
|---|---|---|
| 1 column (scored task) | 24 | 0 |
| 2 columns, may overhang the shelf side | 18 | 1 |
| 2 columns, inside the shelf | 14 | between 1 and 3 |
| 3 columns, either variant | 14 | at least 1, no upper bound found |

For 20 mm radius items at 75 mm pitch, one empty column leaves 110 mm between neighbours, or 100 mm after the 5 mm object margins. Two leave 185 mm, or 175 mm. Which row applies depends on the swept width of the gripper, wrist and payload, which has not been measured.

## Critical review

One fresh reviewer, read-only, launched to inherit this session's model with effort set to High. It reported claude-opus-5-6 and could not see its effort. It broke no claim. Corrected once:

- Tests now require the solver to match the exact 3 × 3 optimum. Before, a miss could pass.
- Ablation outputs have their own model label, and their witnesses are replayed.
- The two-column, inside-the-shelf case is now bounded above by 3, using the reviewer's layout. My search had found nothing within its limit.

## Weaknesses

1. **Most damaging: lane width.** The model assumes one clear column is enough at any depth, including the sideways turn at the item's row.
2. **n = 20 barely tests the method.** It sits four items below the zero-move capacity.
3. **Inventory plays no role.** Items are interchangeable here, so sizes, heights and grasps, the core of the real question, are untested.
4. **The solver's L is only ever 0 or 1.** It becomes loose once K\* exceeds 1. The profile bound also relies on the lane rule and does not transfer to arm motion.
5. **The aisle is not always optimal.** On 4 × 4, two aisles hold 8 items with zero moves and the optimum is 9.

## Recommendation

Use the aisle for this case. Drop SAT, placement cuts and shared all-target search for now, because nothing here needs them. Before building any optimizer, measure whether the xArm can use a one-column aisle:

- Take the 20-item aisle layout and test direct extraction of the deepest items beside an aisle, with the real gripper, wrist and payload geometry.
- **If they all extract,** zero is easy at 20 and the study needs a harder fixed inventory or a new question.
- **If a failure is shown to be geometric,** this layout does not give zero at 20 and layout optimization may earn its cost. An IK or planner timeout would not show that, and one failed layout would not prove K\* >= 1.

## Reproduce

    python checks/corridor.py
    python checks/test_solver.py                                             # 21 s
    python solver/front_extraction.py solve --items 20 --out runs/toy20.json
    python checks/corridor.py runs/toy20.json --items 20
    python solver/front_extraction.py solve --items 25 --out runs/toy25.json
    python checks/corridor.py runs/toy25.json --items 25
    python solver/front_extraction.py ablate --items 20                      # 77 s

The solve commands regenerate both witness files deterministically under `runs/`, which is not tracked. Local CPU only.
