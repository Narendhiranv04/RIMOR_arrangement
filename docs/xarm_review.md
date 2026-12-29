# Does the corridor result survive the xArm7?

*Later result: with the whole arm modelled, at most 15 items, not 19, can all leave directly, and one move at 20 items is impossible. See [arm_review.md](arm_review.md).*

*Correction, 30 December 2026: the limit of 19 below assumed that the hand keeps its yaw until it is farther outside than the planner requires. It is therefore not a limit for every allowed motion. "20 items need at least one move" still holds: a newer proof covers continuous motion and excludes 18 or more at these clearances. See [final_review.md](final_review.md).*

**No.** In the corridor model, the two-aisle layouts need 0 moves at 20 and 24 items and 1 at 25. With the arm's geometry they need at least 3, 3 and 4. A free lane one cell wide is too narrow for the hand, and a lane two cells wide is too narrow for the wrist.

**No 20-item layout of identical cylinders reaches zero moves** under the planner's 5 mm clearance rule. At most 19 can all leave directly, against 24 in the corridor model. How many moves 20 items do need is open: at least one, with no upper limit established.

All statements assume the RIMOR planner's rules: level side grasps at 16 yaws and 2 heights, a fixed yaw while carrying, 5 mm to items, fingers pre-opened, and no reaching over items. Protocol and definitions: [xarm_protocol.md](xarm_protocol.md).

## Results

**Empty shelf.** All 36 cells were extracted in simulation. Usable grasps fall from 22–24 of 32 in the front row to 10–11 in the back row.

**Two-aisle layouts.** Four inventories: one of identical cylinders and three mixed sets.

| Items | Corridor model, moves needed | Come out directly | Proved blocked by the hand | Proved out of reach | No plan found, not proved | Moves needed, at least |
|---|---|---|---|---|---|---|
| 20 | 0 | 5 | 8–9 | 4 | 2–3 | **3** |
| 24 | 0 | 6–7 | 10–12 | 4 | 2–3 | **3** |
| 25 | 1 | 6–7 | 11–13 | 4 | 2–3 | **4** |

- Of 276 targets, 74 were extracted, 121 are blocked by the hand, 48 are out of reach and 33 are undecided.
- The lower limits are the same in all four inventories, with the source's simplified hand outline and with the real hand.

![Outcome by cell](figures/access_map.png)

**The move proposed at 25 items**, (5,1) to (0,4), was not found by the source planner in any inventory. The hand alone has no route to (5,1). With the item placed at (0,4) without the arm, (5,0) is still out of reach and (5,2) is still blocked.

**Other layouts, identical cylinders, real hand.**

| Layout | Come out directly | Proved blocked | Undecided |
|---|---|---|---|
| 20 items, one two-column aisle | 7 | 8 wrist, 2 reach | 3 |
| 22 items, model optimum without the wrist | 8 | 8 wrist | 6 |
| 21 items, model optimum if fingers were closed | 10 | 5 hand | 6 |
| 19 items, model optimum with fingers open | 9 | 0 | 10 |

The one-aisle layout has a lower limit of 1 move, against 3 for two aisles. The three mixed sets in it also give 7 of 20, with limits of 1 to 2.

![Other layouts](figures/other_layouts.png)

## Why theory and simulation disagree

![Hand and wrist, to scale](figures/hand_clearance.png)

| Cause | What it does | Evidence |
|---|---|---|
| Hand length | An inner item must be gripped from the aisle. The hand reaches 151 mm back from the item's centre, and a one-column aisle leaves 132 mm up to the next item. Going straight in, the hand overlaps the items ahead | Proof |
| Wrist | In a two-column aisle the hand fits sideways with about 5 mm to spare, but link 6 then overlaps the opposite column at every joint-7 angle | Proof |
| Arm length | Outer columns in rows 4 and 5 can only be gripped from the side, which puts the wrist too far away | Proof |
| Grasp and IK | (3,0) and (3,5): IK converges, but every solution found touches the shelf's floor board or the slab under it | Undecided |
| Arm against items | (2,5): links 3 or 4 meet an item or the shelf on the way out. In the 19-item layout, links 4 to 7 are the recorded obstacle for most undecided items | Undecided |
| Item clearance | The item alone fits down the aisles. It never blocks these layouts | Computed |

- The corridor model also errs the other way: it ignores the open sides, which the hand uses for outer columns.
- **Independent check.** The unmodified source planner was asked to move each of the 80 items in the 20-item layouts to the empty front row. It moved none of the 49 proved blocked and 16 of the 20 extracted. The other 4 are all (2,0). A replay of two of them failed on the approach, mostly on the floor board.

## How many items can need no moves at all?

Exact integer program over all layouts, on a 1 mm grid. Each value is an upper limit, because links 1 to 5 are ignored.

| Model | Most items that can all leave directly |
|---|---|
| Corridor model | 24 |
| Real hand and arm length | 22 |
| **Real hand, arm length and wrist, 5 mm (the source's rule)** | **19** |
| Same with 3 mm or 0 mm clearance | 21 |
| Same at 5 mm, thinnest RIMOR item | 21 |
| Source's simplified carry outline and arm length | 17 (18 for the thinnest item) |

- The step from 21 to 19 depends on the 5 mm margin. The planner accepts poses up to 2 mm off target, so a plan it accepts could come slightly closer than 5 mm. Below 3 mm of clearance, only 22 or more items are ruled out.
- From below, only 10 are supported: the 10 extracted from the 21-item layout would still come out if the others were absent.

## Which model to use

- **The corridor model is not enough.** It reports zero moves where at least three are needed.
- **A full 7-joint map was not needed** for anything proved here. At a fixed yaw the hand and item only slide, so their configuration space is a 2-D map, one per yaw. Arm length and a one-angle wrist sweep complete the test. No extraction contradicts it.
- **It is still incomplete.** Links 1 to 5 are missing, and about half of the best layout stays undecided. At a fixed hand pose the arm has one spare degree of freedom, with several IK branches. Adding that sweep is the simplest complete model.

## Independent review

One fresh reviewer tried to break the draft and recomputed parts of it. The lower limits, the wrist sweep and the integer program held. Changes made:

- The draft used closed fingers in the capacity program and called 20 items "still open". The source checks open fingers. Corrected and recomputed: 19.
- Hand length, not width, is the main cause in one-column aisles.
- Eight undecided targets had never been tried on the arm. Retried on a 1 mm grid: two are blocked, three failed on the arm, and three, all (2,5) in mixed set 0, still have no route that keeps the full margin.
- The lower limits were recomputed with the real hand for all four inventories.

## Weaknesses

- Blocked verdicts depend on the rules above. Reaching over items, tilted grasps and more yaws are not covered.
- Lower limits count items that must be cleared, not whether the arm can clear them.
- Capacity limits cover identical cylinders only, not mixed sets.
- 6 of 178 executed plans failed the aperture check, 5 of them on the empty shelf. Another grasp then succeeded for the same target each time.
- A held item creeps up to 15 mm along the fingers in simulation. This was allowed for, not removed.
- Simulation only. No real-arm data.

## Recommended next decision

**Make one move at 20 items the target, and first add the arm's spare degree of freedom to the 2-D maps.**

- Zero moves is ruled out for identical cylinders, so the useful question is whether one move is achievable.
- The reviewer suggested searching for a one-move layout with the present model straight away. That model's own best layouts have now left 6 of 21 and 10 of 19 items undecided on the arm, so a third search would probably end the same way.
- **Cheapest decisive test:** run the sweep on the 10 undecided items of the 19-item layout. If it settles most of them, use it to search for a one-move layout at 20. If not, simulate candidates from the present model instead.

**Your call:** whether 5 mm is a hard rule. At 3 mm, zero moves at 20 items is not ruled out.

## Reproduce

Needs the pinned RIMOR planner source (`RIMOR_TEACHER_SNAPSHOT`), MuJoCo 3.16.0, NumPy 2.2.6 and SciPy. `sim.run` uses 8 processes unless `--workers` says otherwise.

```
python checks/test_sim_geometry.py
python -m sim.run empty    --out out/empty.jsonl
python -m sim.run layouts  --out out/layouts.jsonl
python -m sim.run relocate --out out/relocate.jsonl
python -m sim.run source   --out out/source.jsonl
python -m sim.run wide     --out out/wide.jsonl
python -m sim.run geometry --out out/geometry.jsonl
python -m sim.run realhand --out out/realhand.jsonl
GRID_MM=1 python -m sim.run wide --only open19   --out out/fine.jsonl
GRID_MM=1 python -m sim.run wide --only closed21 --out out/fine.jsonl
GRID_MM=1 python -m sim.run layouts --only mixed0/n20/i15 --out out/retry_1.jsonl    # and the other retried targets
GRID_MM=1 python -m sim.capacity --out out/capacity.json    # the 22-, 21- and 19-item layouts tested come from this program
python -m sim.figures --runs out --to docs/figures --render
```
