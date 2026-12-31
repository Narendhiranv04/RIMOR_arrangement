# What limits the number of items: proofs from access alone

31 December 2026. A shelf of 6 × 6 cells, open in front, one arm. Each request starts from the same arrangement. How many other items must be moved, at most, to get any one item out, and which arrangement keeps that number smallest?

![Proved limits and what was reached](figures/certified_capacity.png)

## Answers

**20 identical cylinders need exactly 2 relocations, in one model on both sides, if the hand stops within 0.5 mm of the centre of each item it takes.**
- *At least 2.* No arrangement of 20 works with 1. This holds for every way of carrying a relocated item and every place it is put, inside the shelf or on a table beside it.
- *At most 2.* One arrangement can be loaded and serves all 20 requests with at most 2. Every joint path is checked as a continuous motion. Every way to an item keeps the same rules and clearances as in the proof; while an item is carried, the closed fingers come as near as 4 mm to others.

**The proof needs only one question: which items can the hand get to?** Let a relocated item vanish as soon as the hand reaches it. If a request still fails, no plan can serve it. This is the [removal relaxation](removal.md). Everybody can check the logic of these proofs with the files in `results/`; the geometric facts need the arm's model, which is private. It settles 20 items with 5,420 geometric facts instead of 20,970, and it gives the first limits for 2, 3 and 4 relocations.

**How many identical cylinders fit, by the number of relocations allowed**

| K | Proved: at most | Reached, every path checked as continuous motion | So the capacity is | Executed in simulation with contact |
|---|---|---|---|---|
| 0 | 16 | 15 | 15 or 16 | 15 |
| 1 | **19** | **19** | **19** | 19 |
| 2 | 23 | 22 | 22 or 23 | 20 (21 and 22 failed: the item slips in the hand while it is turned outside) |
| 3 | 26 | 24 | 24 to 26 | not tried |
| 4 | 28 | 24 (from K = 3) | 24 to 28 | not tried |

Both columns in the middle are for 5 mm to items and 3 mm to the shelf. From 19 items on, except in the arrangement of 20, relocated items may be taken out, turned in front of the shelf and put back. At 6 and 5 mm the proved limits for K = 1 to 4 are 19, 23, 26 and 28 as well. All of them hold for a hand that stops up to 0.5 mm beside the centre of the item, at 6 and 5 mm up to 1 mm. Beyond that they are not proved, and for K = 1 at 5 and 3 mm the proof fails at 2 mm. [More](#what-the-limit-hangs-on)

**The arm, not the open hand, sets the capacity.** The hand alone, sliding level in one direction, would allow 24 items with no relocation and 25 with one. The whole arm allows at most 16 and 19. The part right behind the hand, flange and wrist, takes away at least 5 and 3 of these. The proved limits are the same with the fingers open 4, 6 or 8 mm on each side. This comparison is for a hand that stops exactly at the centre.

**On a shelf that the arm stocked itself** no shelf is perfect. Of 39 requests whose stored path failed on eight new shelves, 30 worked after planning again. One change of the exit, aimed at the most common fault, raised the requests that pass every strict test from 68 to 123 of 160, better on every shelf. Not one shelf passes them all. [More](#on-stocked-shelves)

**Is it a paper?** the theory and the measurements are a solid core for RA-L, but not enough as they stand. The limits ask for a hand that stops within 0.5 mm, there is one arm with a proof, and there is no real robot. [What is new](#what-is-new-and-what-is-not)

## The theorem and what it assumes

> Items are 20 upright cylinders of 36 mm diameter, each exactly at the centre of its own cell on the 6 × 6 shelf (75 mm pitch). The xArm7 with this gripper takes hold of an item only after a way in with the hand level, in one of 16 directions, at one of two heights or 25 mm above, with the fingers open 6 mm on each side, 5 mm from other items and 3 mm from the shelf, **and the middle of the grasp ends at most 0.5 mm beside the centre of the item, in x and in y**. Items not yet taken stand still. Then every arrangement has an item that needs at least 2 relocations, and some arrangement needs no more than 2 for any item.

| Assumption | Lower limit | Kinematic witness |
|---|---|---|
| Untouched items | at the cell centres, not moved | same |
| Relocated items | anywhere, any carry | set down exactly at a free cell centre |
| Way to an item | as in the theorem, continuous | the same, checked along whole joint paths |
| Stop at the item | up to 0.5 mm beside its centre | at the centre, off by at most 0.1 mm |
| Way of the hand after setting down | not used | same rule as the way in |
| Clearances | 5 mm to items, 3 mm to the shelf | the same, also for the held item |
| Contact between links | not used (allowed) | excluded |
| Planner's joint limits, real ceiling | yes | yes; the arm stays under the planner's lower ceiling |
| Physics | none | none |
| Numbers | double precision, 0.05 mm allowance, not formally verified | double precision |

**One small mismatch.** The lower limit speaks about an exactly level hand. The joint paths deviate by at most 0.03° in tilt and direction and 0.1 mm in height. The clearances of the proof have 0.05 mm of allowance; for stops up to 0.25 mm the proof also holds with half a millimetre less ([below](#what-the-limit-hangs-on)), and the witness stops within 0.1 mm. That covers the hand: these deviations move no point of it by more than about 0.4 mm. **It does not cover links 3 to 5**, and the elbow, link 3, is the part that decides. So a bound for the links is still missing.

**Two more differences.** While an item is carried, the closed fingers come as near as 4 mm to other items, not 5. The lower limit does not look at the carry, so it holds for this too. And the fingers open and close at the item with at least 7 mm to other items, checked at nine openings.

### What the limit hangs on

**How exactly the hand stops at the item.** The first version of the proof needed the exact centre, and a reviewer had to point it out. With 6 mm of play on each side a real hand can stop 2 mm beside the centre. So the question was asked again for stops anywhere in a square around the centre:

| Stop beside the centre, at most, in x and in y | Proved at most, 5 and 3 mm, K = 0 / 1 / 2 / 3 / 4 | Proved at most, 6 and 5 mm, K = 1 / 2 / 3 / 4 |
|---|---|---|
| 0 | 16 / 19 / 23 / 26 / 28 | 19 / 23 / 26 / 28 |
| 0.5 mm | **16 / 19 / 23 / 26 / 28** | as for 1 mm |
| 1 mm | K = 1: 20 | **19 / 23 / 26 / 28** |
| about 1.9 mm, half a box | K = 1: not below 22 | K = 1: 20 |

- **Within 0.5 mm nothing changes.** This took no new idea, only a closer look at the places where the hand stops: 20 instead of 6 halvings there. For 20 items it took 6 minutes on top of the stored boxes of the exact case.
- **At 1 mm one motion decides.** At least one arrangement of 20 survives, and in it only the way to the item in the last row, fifth column, after its right neighbour has left. What is in the way is not the hand. It is **link 3, the elbow, at the front edge of the shelf board**. With the hand exactly at the centre it passes the edge at 1.5 mm, at 0.5 mm beside it at 2.2 mm, at 1 mm at 2.9 mm. From about 1.04 mm in x and in y on it has the 3 mm that the rules ask for. So at 1 mm the motion is still impossible in all states that were looked at, by 0.06 mm. The boxes cannot settle that. A reviewer found the same numbers with own code, for all grasps and over the whole square.
- **At 2 mm the method no longer gives 19, for K = 1 at 5 and 3 mm.** Two searches together show that this arrangement then passes the removal test: for 19 items one on the arm's grid, with nine stops up to 2 mm beside the centre; for the deciding item, which fails on that grid, a finer one with a stop 1.5 mm beside the centre in x and in y. Both are finite grids. The first alone still gives 19 as its largest number. Whether the arm could really serve these 20 with 1, with carrying and putting down, is open. Other K and 6 and 5 mm were not tried.
- The same proofs cover items that stand off their cell centres, up to 0.5 mm at 5.5 and 3 mm and up to 1 mm at 7 and 5 mm ([R5](removal.md#statements)), if the hand stops exactly at the item where it really stands. The two tolerances share one budget: they do not add.

**How much the clearances matter.** With 4.5 mm to items and 2.5 mm to the shelf, 20 items stay impossible with 1 relocation for stops up to 0.25 mm beside the centre (5,387 facts, asked again as well). At 0.5 mm the same arrangement stays undecided: the elbow has 2.2 mm there, less than 2.5, but the boxes cannot exclude it. So for stops up to 0.25 mm the result does not sit on the edge of 5 and 3 mm, but it needs a real distance to the shelf: with the hand exactly at the centre the elbow has only 1.5 mm, so for a rule of 1.5 mm or less this one obstacle is gone.

**What else would break the lower limit:** pushing an untouched item aside, taking two at once, tilting the hand, passing over an item, or a hand less open.

**Three separate conclusions**

| | Finite lists of motions, 6/5 mm | Continuous motion under the rules, 5/3 mm | Simulation with contact |
|---|---|---|---|
| What was asked | all arrangements, exactly | all arrangements for the limit, one for the witness | single arrangements |
| 20 items | 2 | 2 | an arrangement with 2 executed, 20 of 20; it cannot show that 1 is impossible |
| Largest number with 1 | 19, turning outside allowed | 19 | 19 executed, planned at 6/5 mm |

## Hand, wrist, links

Everything in this section and the next is for a hand that stops exactly at the centre. No tolerance was proved for it.

| What is modelled | K = 0 | K = 1 |
|---|---|---|
| Open hand alone, sides of the shelf open | **24** exactly | **25** exactly, with a side table |
| Open hand alone, with walls at both sides | 18 exactly | 22 exactly, with a side table |
| Hand and flange (link 7) | 20 exactly | 23 exactly, with a side table |
| Hand, flange and wrist (links 6 and 7) | ≤ 19 | ≤ 22 |
| and reach and joint limits | ≤ 17 | ≤ 21 |
| and links 3 to 5 against the shelf | ≤ 16 | ≤ 20 |
| Whole arm | ≤ 16 | ≤ 19 |

- **"Exactly"** means that a model with squares that are shut only if every point is shut, and one with squares that are open only if every point is open, give the same number. It holds for continuous motion in the plane.
- **"≤"** are limits, not capacities. A difference between two of them is not a cost. What follows safely: from 24 to at most 19 is a loss of at least 5 at K = 0, from 25 to at most 22 one of at least 3 at K = 1. The rest of the arm costs at most 4 at K = 0 and at most 3 at K = 1.
- Parts were added in one order only. Another order could share the losses differently.
- **What carries over to other arms.** Any arm that brings *this hand* in level, in one of the 16 directions, open 6 mm, to the exact centre, cannot do better than 24 and 25. That is no help for 20 items: the hand alone would allow all of them with no relocation. So "20 need 2" is a statement about this arm, not about this gripper.
- **Shelf and arm act together.** With side walls the hand alone drops from 24 to 18, because outer columns are then no longer reached from the side.

For comparison: unit loads that slide on a grid without an arm reach 24 of 36 with 1 action ([Geft et al.](related.md)).

## Opening of the fingers

The commanded opening was varied, the fingers stayed the same. Settings were fixed beforehand.

| Opening on each side | Hand alone, K = 0 | Whole arm, proved at most, K = 0 / 1 | On the arm's grid, K = 0 / 1 (removal; inside the shelf) | The 20 items at K = 2: same joint paths, checked with this opening |
|---|---|---|---|---|
| 4 mm | 24 | 16 / 19 | 15 / 19; 15 / 18 | 20 of 20 loading steps, 20 of 20 requests |
| 6 mm (nominal) | 24 | 16 / 19 | 15 / 19; 15 / 18 | 20 of 20 loading steps, 20 of 20 requests |
| 8 mm | 20 to 24 | 16 / 19 | 15 / 19; 15 / 18 | 19 of 20 loading steps, 14 of 20 requests. The wider fingers come too near to items; twice the free motion outside comes too near to the shelf |

The opening changes single motions, but not the proved limits or the largest numbers on the grid. The true capacity at K = 0 stays open, 15 or 16. At 8 mm the 24-item arrangement of the hand alone no longer works: the four items in the back corners stay. Solution time hardly changed: 1.5 CPU hours for K = 1 at 4 and at 8 mm, nearly all for geometry. Other openings were not executed in simulation.

## A second arm

A Franka Panda with the same gripper, shelf, clearances and grid. Its shoulder stands where the xArm7 has its own.

| On the grid | Panda K = 0 / 1 | xArm7 K = 0 / 1 |
|---|---|---|
| Removal | 14 / 20 | 15 / 19 |
| Relocation inside the shelf | 14 / 18 | 15 / 18 |

**An illustration, not a ranking.** These are finite grids, without a limit for continuous motion and without execution. The Panda uses its own joint limits, the xArm7 the planner's narrower ones. The differences are one item, in both directions. What it shows: the capacity depends on the arm, and the loss against the hand alone (24 and 25) appears with a second arm as well. The bounds of the xArm7 were not used. The Panda's closed-form solution agrees with MuJoCo at 20,000 random postures.

## Checks

| What | How | Result |
|---|---|---|
| Logic of every proof | `sim.proof`, plain Python, no code shared with the search | all accepted |
| Ways through the boxes, 5/3 and 6/5 mm, stops of the hand, ablations, openings | `sim.recheck`: asks every block again over 64 grasps with other code | 32 decisive proofs, no way found |
| Single boxes | `sim.single`: 635 boxes proved again by intervals from the source geometry, near ends, joint limits and grazing contacts | 624 confirmed, 11 undecided, none contradicted |
| Hand alone | `checks/hand_blocks.py`: other squares, polygons instead of distances, other labelling | 6 proofs, passed |
| Public proof of 16 items, without its search tree | `checks/exclude.py` and the integer program solver HiGHS | at most 15, both |
| Corrupted proofs | `checks/test_refuses.py`: trees, blocks, clearances, hand, opening, foreign boxes, forgotten way outside | all refused, except 3 of 99 changed trees, which were still valid proofs |
| Removal relaxation against its definition | `checks/test_removal.py`, brute force on small cases | agree |
| Witnesses | `sim.kinematic check`; a reviewer sampled all 242 paths densely with own code | see below |

**Proof of the last phase:** the stored checksum matches. The file holds 5,129 conflicts, the search tree uses 5,126 of them. Both numbers were right, for different things.

**Trusted by both checkers:** the arm and gripper geometry of the simulator model, the split into boxes, and for a small part the depth of halved boxes. The undecided 11 boxes lie at the front edge of the shelf.

**Executed against listed, 20 items.** The simulated run used 0, 1 and 2 relocations for 8, 5 and 7 items; the lists need them for 9, 6 and 5. It used one more than needed for (3,3), (4,3) and (5,1). The maximum is 2 in both. Loading goes in the reverse of the order front row first, left to right; all 20 steps were executed.

**Independent review.** A fresh Opus 5.6 reviewer (Medium as requested; the host shows the model, not the effort) tried to break the claims with own code. No number fell. It found:
- the proof needs the exact stop at the centre, which the text did not say: now part of the theorem;
- the loading path between handoff and shelf was not checked and came to 2.77 mm of the ceiling: now checked, 11 of 242 paths planned again, all pass;
- wrong words about closed fingers, about "every arm", about the wrist and the Panda: changed.

**Second and third check by the same reviewer.** The second went through the corrections and sampled all 242 joint paths of the six witnesses densely: all hold. It showed that a first run "within 0.5 mm" had in truth allowed 1.9 mm; that led to the runs in the table above. The third looked at those runs. Own inverse kinematics and distances, for 324,000 statements about stops picked at random, 150,000 of them with a posture of the arm and 9,900 searched closely: no counterexample, the nearest 0.43 mm short. That is sampling, not proof. The same for the elbow at the shelf edge. No fact from one stop size had slipped into another. Wrong were several sentences: that the limits fail at 2 mm for every K, that one search had shown it, and that the ablations share the 0.5 mm. They are corrected.

**Tests.** On the final code: 19 cheap tests and checks, the test of the removal relaxation, the refusals (now also for a wrong stop) and all public proofs pass. New boxes for stops of 0.5 and 1 mm: 724,000 states that the planner accepts, none in a box called shut; 35,500 facts about items drawn, 16,000 of them with states to test, none contradicted. Three witnesses checked again (19, 20 and 24 items). Executed again in simulation with contact: 20 of 20 requests with at most 2 relocations, 19 of 19 with at most 1, and one stocked shelf (mixed132) with the same 20 served and 15 strict as before. By the strict tests of the stocked shelves, 6 of those 20 and 9 of those 19 requests would pass: they were planned before the exit change. **Cost.** About 38 of 48 CPU hours, all runs, failed ones and reviews included; at most three processes on one core each; largest memory 30 GB; no GPU.

## On stocked shelves

**Last phase, counted again:** 12 stockings, 240 requests, arrangement of 20 mixed items, K = 2.

| | Requests | Complete shelves |
|---|---|---|
| Stored path works | 182 of 240 | 0 of 12 |
| Works, after a failed request was planned again | 228 of 240 | 4 of 12 |
| Works and passes the strict tests (contact, drift, never back over the front edge) | 87 of 240 | 0 of 12 |

- Planning again happened for the 58 requests whose stored path failed, not for all. The failure is seen in a simulated copy of the shelf, before the arm moves. A robot would need that copy: the measured positions of all items. Nothing is reset after a failure.
- All 12 misses are requests for which no plan was found.
- Of 141 requests that work but are not strict, 92 only swing back over the front edge, 28 only touch something, 21 do both. None fails for drift.

**One change, then new stockings.** The common fault is the free motion to the handoff: it swings the held item back over the shelf edge. The change: on this way the item stays at least 15 mm in front of the shelf, or 8 mm if that finds nothing. It was tried on three old stockings, written into the [protocol](certified_protocol.md), and then tested on eight new ones. A and B start from the same stocked shelf.

| New stocking | Works, A | Works, B | Strict, A | Strict, B |
|---|---|---|---|---|
| mixed132 | 20 | 20 | 12 | 15 |
| mixed133 | 17 | 17 | 7 | 14 |
| mixed134 | 19 | 20 | 6 | 18 |
| mixed135 | 19 | 19 | 11 | 16 |
| hard112 | 18 | 19 | 6 | 14 |
| hard113 | 19 | 19 | 9 | 17 |
| hard114 | 18 | 18 | 10 | 14 |
| hard115 | 19 | 19 | 7 | 15 |
| **Sum of 160** | **149** | **151** | **68** | **123** |
| **Complete shelves of 8** | **1** | **2** | **0** | **0** |

A plans every request again whose stored path is not strict; B does the same with the change, and may try 12 ways out per plan instead of 8. In the end it made fewer plans, 152 against 255. B asks for something that the strict tests judge. So this repairs one known fault; it does not show general robustness. Better on 8 of 8 shelves (sign test, p = 0.008). In B, 14 requests still swing back, 22 touch something (3 mm wide passages; some do both), 9 find no plan. The arm loaded all 20 items on every shelf.

## What is new and what is not

**Known, and not ours:** letting removed obstacles vanish (assembly sequencing since 1997, delete relaxation in task planning); implicit hitting sets; "no path" from boxes; hardness of the shortest removal sequence. See [related.md](related.md).

**Ours, as far as we found** (we read abstracts and selected passages, not every paper in full):
1. A limit on the worst-case number of relocations over *all* arrangements, for a real arm and continuous motion.
2. The use of access alone for it: valid for any carry and any parking place, tight at K = 1, and within 1 and 2 items at K = 2 and 3.
3. The measured split into hand, wrist, links and shelf.

**What would erase it:** a paper with such a limit over arrangements, or a simple planar rule with the same numbers. The hand's outline alone is not such a rule: it is off by 8 and 6 items.

## Open

- **Hand that stops farther beside the centre.** The proofs end at 0.5 mm (5 and 3 mm) and 1 mm (6 and 5 mm). A real hand with this much play is not that exact without sensing.
- 16 items at K = 0, 23 at K = 2, 25 and 26 at K = 3: neither excluded nor reached. The smallest missing fact for 16 is one arrangement: with rows from the front `XX..XX / XX..XX / X....X / .....X / XX..X. / ..X..X`, its items survive the boxes.
- Clearances between 0 and 4.5 and 2.5 mm: not tried.
- 11 boxes near the front edge of the shelf, in the independent test of single boxes, stayed undecided. No allowed state was found in the one that was searched longest.
- Clearance 0 to items and shelf: stopped at a limit of 45 GB of address space, so there is no answer.
- Second arm: no continuous proof, no execution. No real robot.

## Commands

Without the simulator:

    python -m sim.proof check results/removal_1_20.json.gz            20 items, 1 relocation: logic of the proof. Also removal_2_24, removal_3_27, removal_4_29. Needs g++, builds the tree again
    python -m sim.proof check results/hand_0_25.json.gz               hand alone. Also hand_1_26
    python checks/hand_blocks.py results/hand_1_26.json.gz --outline results/hand_outline.json                  its geometry: this one is complete in public
    python -m sim.hand capacity --outline results/hand_outline.json --moves 0 1 --step 1.25 --top 25 [--inner]
    python checks/exclude.py results/proof_16_cylinders.json.gz --milp

With the simulator's model of the arm, which is private:

    python -m sim.moved --margin 0.005 --clear 0.003 --out grid/base
    python -m sim.certify --removal --moves 1 --items 22 21 20 --all --stop 0.5 --ends 20 --grid grid/base --folder boxes --out r/rm      up to 1.5 CPU hours and 24 GB; larger K are faster with the same boxes
    python -m sim.recheck r/rm_1_20.json.gz --hand empty --depth 6 --ends 20 --merged --folder boxes
    python -m sim.certify ... --skip 4                                 without the arm above the wrist (3, 1: see sim/certify.py); --gap 4: other opening; --off 1: items up to 1 mm off
    CLEARANCES=0.006,0.005 python -m sim.kinematic plan --run r/20 --moves 2 --tables tab6 --margin 0.006 --out k/20
    python -m sim.kinematic check --run r/20 --moves 2 --out k/20
    python -m sim.panda check --model panda.xml;  python -m sim.panda tables --model panda.xml --out grid/panda;  python -m sim.panda capacity --grid grid/panda
    python -m sim.settled ... --strict --outside 0.015 0.008           the exit change
    python -m sim.limits results/certified.json docs/figures/certified_capacity.png

All numbers, checksums, arrangements and relocations of the witnesses are in [results/certified.json](../results/certified.json). **Private and not in the repository:** the simulator export with the arm's geometry, the box tables, the joint paths, the full proof files (hashes are listed).
