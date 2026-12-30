# Which layouts are impossible for any motion: the bounds behind `sim/fine.py` and `sim/cover.py`

The route lists of the earlier phases answer a question about a grid of hand positions. This page says what is proved for continuous motion, under which rules, and how.

## Rules of motion

The statements hold for motions under stated rules, not for every motion the arm could make. There are two sets of rules.

**Rule I, "open hand in and out".** It says nothing about how an item is carried: with closed fingers, turned, lifted, inside the shelf or outside.

1. Items stand upright at cell centres. Before an item is moved, the empty hand comes to it from the front; after it is set down in a free cell, the empty hand leaves to the front. All other items stand meanwhile.
2. On these two ways the hand is level, in one of 16 directions and at one of two grasp heights, at that height or 25 mm above it. Direction and height stay the same between the cell centre and `x ≤ 0.21` m, 55 mm behind the front edge of the shelf and just in front of the first item. The middle of the grasp stays within the area of the boxes, `x ≤ 0.669` m and `|y| ≤ 0.354` m.
3. The fingers are open by the item's width plus 6 mm on each side, as the planner opens them.
4. Hand and links 3 to 7 keep `m` from all other items, and hand and links 3 to 6 keep `s` from the shelf with its real ceiling, 0.60 m above the board. An item counts as an upright cylinder of its radius that is as tall as the space above the board: nothing passes over an item.
5. The wanted item is not moved to another cell first. Relocations are moves of other items.
6. All seven joints stay within the planner's limits: ±177.6° for joints 1, 3, 5 and 7, -118° to 120° for joint 2, -11° to 177.6° for joint 4, -97° to 177.6° for joint 6. The real joints 1, 3, 5 and 7 turn further, joint 4 goes up to 225° and joint 6 to 180°. These wider ranges are not covered.

**Rule II, "carrying as planned".** The rule of the planner in the simulations. Points 1, 4, 5 and 6 as above, and for the way of the held item instead of the empty hand:

- The item is held level by one of 32 grasps (direction and height) and keeps it from its cell until its centre is at `x ≤ 0.21` m. It is carried 25 mm above the grasp height.
- A relocated item is carried from cell to cell with one grasp, its centre at `x ≥ 0.15` m (*inside only*), **or** it may also be taken out, turned freely outside and put back with any other grasp (*turning*).
- The fingers count as open during the carry as well: 6 mm on each side towards items, and fully open towards the shelf. The arm stays below 0.80 m, 0.25 m above the board. The item keeps `m` from other items and inside the opening. These are choices of the planner, not needs of the arm. With the fingers closed on the item and the real ceiling, more motions exist: 17 items at K = 0 are then no longer excluded by the carry alone. Rule I excludes them again, because the open hand cannot get in. It does not exclude 16.

An early version of this page left out the open fingers and the low ceiling. A reviewer found it with a motion that broke no written rule and still contradicted a proof.

Rule II with turning and rule I are not nested: rule I allows every carry, but looks at the open hand with its real width towards the shelf and at two heights.

Two pairs of clearances are used:

| Rule | items `m` | shelf `s` | |
|---|---|---|---|
| original | 5 mm | 3 mm | the planner's rule in all earlier phases |
| wider | 6 mm | 5 mm | closes the continuous question also for 16 items at K = 0 and 19 at K = 1 inside only |

A "no" under the original rule also holds under the wider one, but not the other way round.

Everything else that can stop a motion is left out: contact between links, links 1 and 2, joining the free motion outside, and under rule II the empty hand's way in and out. Leaving a condition out can only add motions. So "no motion" stays true with it, and "a motion exists" is never concluded from this model.

## Boxes

For a fixed grasp the state of the held item (rule II) or of the empty hand (rule I) is `(x, y, q7)`: position and the angle of joint 7. The arm then has four different postures of links 3 to 6 (elbow and swivel side). The space is cut into closed boxes of side `h`, `h`, `2π/n`. A box is **shut** if every state in it breaks point 4 (or the matching points of rule II) in every posture. Everything not shown to be shut is **open**.

**B1. If no chain of open boxes that share faces joins the cell to the goal, no motion exists.**
*Proof.* A motion is a continuous path in `(x, y, q7)`. Every box it touches holds an allowed state, so it is open. If the path passes from one box to another through an edge or corner, that point belongs to all boxes around it. All of them are open, and they are joined through faces. ∎
The goal is every box that touches `x ≤ 0.21`. The start and end are the boxes of the cell centre at any `q7`. Joint 7 is joined to a full ring, although no state beyond its end stop is allowed. This can only add motions.

**B1a. Exact ends.** By point 1 a move starts and ends exactly at a cell centre. So at both ends only those steps of joint 7 count that hold an allowed state with `(x, y)` fixed at the centre. This is asked with the same bounds for a box of width zero in `x` and `y`. It matters where a hand fits beside its neighbours 2 mm off the centre but not at it. At the wider clearances the proofs for 16 and 20 items were found without exact ends, the one for 19 items needs them. At the original clearances the proofs for 20 items were found with them.

**B2. How far a point moves inside a box.** Let `f = h/√2` and `τ = π/n` (half sizes). Compared with the box centre:
- a point of the hand, of link 7 or of the carried item moves at most `f`;
- a point of link 6 at distance `r` from the axis of joint 7 moves at most `f + 2r sin(τ/2)`. For the wrist `r` = 76 mm; call this value `w`.

So if such a point is nearer to an obstacle than `margin − bound` at the centre, the whole box breaks the rule.

**B3. Links 3 to 5.** The shoulder is fixed. The wrist lies within `w` of its centre position, at distance `D ± w` from the shoulder.
- `cos(q4 − c) = (D² − K)/H` with constants of the arm. The two ends of the interval bound the change `δ4` of joint 4.
- The direction from shoulder to wrist turns by at most `α = asin(w/D)`. In link 3's own frame it turns by at most `κ δ4`, where `κ = 0.35116 / (D − w)` bounds the speed of the wrist direction.
- The swivel angle `ψ` solves `cos ψ = −cot λ cot θ`, where `θ` is the angle between the axis of joint 6 and the wrist direction and `λ` is fixed by `q4`. `θ` changes by at most `α + τ` and `λ` by at most `(1 + κ) δ4`. The right side is monotone in each on the interval used, so its four corner values bound `ψ` to an interval `[a0, a1]`. If they all lie outside `[−1, 1]` on one side, this posture does not exist in the box.
- The plane from which `ψ` is measured turns by at most `β = asin(sin(α + τ)/sin θ)`.

Link 3 turns by at most the sum of these angles, because rotation angles add up at most. A point at distance `r` from the shoulder moves at most `r` times this sum. Links 4 and 5 are measured from the wrist, with `w` and the additional turn added.

*Slices.* Where two swivel solutions are about to meet, `[a0, a1]` is wide although the box is small. It is then cut into up to 48 equal slices. Every state of the box lies in one of them, so the posture is out if it is out in every slice, each with its own half width in place of the whole one.

*Joint limits.* Joint 4 is known up to `δ4`. The angle of joint 2 is the angle between link 3 and the vertical, known up to the turn of link 3. The angle of joint 6 lies between one axis of link 5 and one of link 6. They turn by at most the turn of link 4 and by `τ`. Joints 1, 3 and 5 are treated in the same way: each is the angle between a direction of one link and a direction of the next, seen along the joint axis. A posture whose interval lies outside the limits is out.

*Shelf.* If any point of the arm is certainly within `s` of the shelf, the posture is out. If all postures are out, the box is shut. Where an interval reaches a singular case, the box stays open.

**B3a. Boxes under items.** For given occupied cells `O` a box is shut if every posture is out or certainly within `m` of an item in `O`. An item is as tall as the shelf space, so the distance to it is the distance in the plane between its axis and the outline of the part of the link that is certainly above the board, less the radius. For each part of a box and each posture the set of cells that is certainly too close is stored. "Shut under `O`" is then: `O` meets every one of these sets. The sets hold for every `O`, so they are computed once.

A box that is not shut is halved along the side that moves the arm most, up to 12 times. It is shut if both halves are. The search stops at the first part whose centre is an allowed state of this model: no further halving can shut the box. Boxes are looked at only if they lie on a way that is still open, and next to boxes that turned out shut (`sure` in `sim/native/fine.cc`).

**B4. Several resolutions.** A box list at one resolution says "no" or "not decided". The final "no" for a grasp may come from any resolution, since each is valid on its own. Fine boxes are used only for grasps in which coarse boxes leave a way.

Rounding: all bounds have 0.05 mm added. The arithmetic is ordinary double precision, not interval arithmetic. The proof is therefore checked by computer up to this allowance, not formally verified.

**B6. Taking an item out and back.** Under rule II with turning the way from `a` to `b` is also open if some grasp leads from `a` to the outside and some grasp, perhaps another one, from `b` to the outside (a way in is a way out reversed). So a block `(a, b, S)` needs three things to be shut: no single grasp joins `a` and `b`, and either no grasp takes the item out of `a` or none brings it to `b`. Under rule I a block `(a, b, S)` needs less: no grasp brings the open hand in to `a`, or none takes it away from `b`. Nothing about the carry is used, so the conflicts hold for every carry.

## From geometry to layouts

A **block** `(a, b, S)` says: with the cells `S` occupied, an item cannot go from `a` to `b` (or out). Blocks are found only for questions that a layout asks, and each is cut down to a smallest set. A **conflict** `(t, S)` says that `t` cannot leave within `K` relocations when `S` is occupied. It follows from blocks alone: every move that no block forbids counts as possible. By S1 in [the formulation](minimax_formulation.md) a layout that contains `S` fails.

    conflicts := {}
    repeat
      X := a set of N cells that contains no known conflict          (branch and bound with disjoint conflicts)
      if there is none: stop, no layout of N items exists
      for unloading and each target in X: if it fails, cut X down to a smallest conflict and store it
      if nothing fails: stop, X is a candidate

By default a round stops at the first target that fails, back row first (`first=True` in `sim/cover.py`). The published proofs used all failing targets.

This is the implicit hitting set scheme. When it ends with "none", every set of `N` cells contains a stored conflict.

**B5.** If all blocks hold for every motion under the rules, "none" at `N` gives `N*(K) < N` for every motion under the rules, whatever grid was used to find the blocks. A candidate proves nothing: it must be planned.

## Why the original clearances leave some sizes open

With 5 mm and 3 mm the model closes 17 items at K = 0 and 20 at K = 1, but never 16 at K = 0, with 3, 6, 9 or 12 halvings, nor 19 at K = 1 inside only. The states that stay open show why:

- **Exact fits.** Cells are 75 mm apart. Some passages between standing items leave the carried item, or a finger, exactly 5.000 mm. The state is allowed, but only on a set without any width. Every box around it contains an allowed state, however small the box is.
- **The front edge.** Some states have a link 0 to 3 mm outside the clearance of the shelf's front edge, for a similar reason.

So no finite subdivision can shut these passages. They are not wide enough for a robot either: a passage without width cannot be driven. A rule that asks for 1 mm more to items and 2 mm more to the shelf removes them. This is a change of the question, not of its answer: results under the wider rule are reported as such, and arrangements are planned again under it.

## Proof files

`sim/proof.py` reads a file with blocks, conflicts and a finished search tree, and checks it in plain Python. It shares no code with the search. It accepts only if each conflict follows from the blocks and the tree covers all sets of `N` cells. Given complete route lists it also checks every block against them. For the continuous statement, each block is asked again of the box tables.
