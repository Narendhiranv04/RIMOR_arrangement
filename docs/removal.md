# Limits from access alone: the removal relaxation

A lower limit on relocations seems to need every place where an item could be put down and every way to carry it there. It does not. Asking only **which items the hand can get to** gives a limit that holds for every carry and every parking place, in the shelf or outside. On this shelf it is also the sharper tool: fewer questions, smaller proofs, and limits for two and more relocations that were out of reach before. Results are in [certified_review.md](certified_review.md).

## Setting

Items `I` stand in a layout; `S` is the set of occupied cells. A robot executes some motion that ends with the wanted item `t` outside. An item is **untouched** until the robot first takes hold of it.

**Access rule.** `P(x, S)` is true if there is a way in for the empty hand to the item at `x`, of an agreed kind, that keeps the agreed clearances from the items at `S − x` in their original places and from the shelf.

**Assumption A.** Whenever the robot takes hold of an item for the first time, it has come by a way in of the agreed kind, and the items untouched at that moment still stand in their original places.

Nothing else is assumed. The carry, the place where an item goes, the way back of the hand, the order, repeated moves of one item, and what the arm does outside are all free.

    D(t, S, 0) = P(t, S)
    D(t, S, k) = P(t, S)  or  some x in S − t with P(x, S) and D(t, S − x, k − 1)

## Statements

**R0.** `P(x, S)` stays true when items are taken out of `S`. *The same way in works.* ∎

**R1 (lower limit).** If a motion that satisfies A gets `t` out after taking hold of at most `k` different other items, then `D(t, S, k)`.
*Proof.* Let `x1, …, xj`, `j ≤ k`, be the other items in the order in which they are first held, up to the moment when `t` is first held. When `xi` is first held, every item except `x1 … x(i−1)` is untouched and in its place, so `P(xi, S − x1 − … − x(i−1))`. When `t` is first held, `P(t, S − x1 − … − xj)`. This is a chain for `D(t, S, j)`, and `D` does not get harder with a larger `k`. ∎

So the number of relocations is at least `min {k : D(t, S, k)}`. What the proof does **not** need, compared with [rule I](cover.md#rules-of-motion):
- a relocated item may end anywhere: off the cell centres, on a cell of another item that has left, or on a table beside the shelf;
- the hand's way out after setting an item down may be of any kind;
- the wanted item itself may be moved to another cell first.

What **breaks** it: pushing an untouched item aside or lifting it with another one; coming in tilted, over the items, or with the fingers less open than agreed; items that stand elsewhere at the start than assumed (but see R5); a hand that stops farther beside the centre of the item it takes than assumed (R5a).

**R2 (monotone).** `D(t, S, k)` stays true if other items are taken out of `S`. *Proof.* Drop them from the chain and use R0. ∎
So a set that fails can be cut down to a smallest one, and every layout above it fails. The search of [cover.md](cover.md#from-geometry-to-layouts) works unchanged.

**R3 (exact with a side table).** Suppose every item that the hand can get to can also be taken out, and may be put on a table outside at the price of one relocation. Then `min {k : D(t, S, k)}` **is** the least number of relocations.
*Proof.* R1 gives one side. The chain itself is a plan for the other. ∎
So the capacity `N_D(K)` under `D` is the capacity of this shelf *with* a side table, and the capacity without one is at most that. Where the two agree, parking space is worth nothing.

**R4 (what has to be asked).** To show that `t` fails at `K = 1` one needs, besides the block for `t`, for each `x` either "taking `x` away does not open `t`" or "`x` cannot be reached". No question names a destination. A rule with destinations asks up to 36 − n more for each `x`.

**R5 (items off their centres).** Let every item stand up to `δ` from its cell centre, in any direction. If no layout of `N` items passes with clearance `m − δ` to items at the exact centres, where a way in may end anywhere within `δ` of the centre of its item's cell, then none passes with clearance `m` for the displaced items.
*Proof.* A way in to the displaced item at `x` ends within `δ` of the centre of `x`. It keeps `m` from each displaced item, so at least `m − δ` from the same item at its centre. The shelf has not moved. So `P` for the displaced layout implies the weaker `P` for the exact one, and the same chain works. ∎

**R5a (how exactly the hand stops).** The access rule asks the hand to stop exactly at the centre of the item. If it may stop up to `δ` beside it, the same question with clearance `m` and ways that end within `δ` gives the limit. The limits depend on `δ`, since a hand or an elbow may have room a little beside the centre and none at it. `--stop δ` starts from a square of half width `δ` around the centre. These few states are halved more often than the rest (`--ends 20`): a way that exists only outside the square is undecided for coarse pieces of it. The [review](certified_review.md#what-the-limit-hangs-on) has the numbers: the limits stay up to 0.5 mm; at 2 mm the proof for `K = 1` at 5 and 3 mm fails. One such run at clearance `m` answers two questions: exact items and a hand that stops within `δ` at clearance `m`, and items off by up to `δ`, with a hand that stops exactly at the item where it stands, at clearance `m + δ`. For both errors at once their sum has to stay within `δ`. `--off δ` does the same more roughly, with whole boxes.

**R6 (structure and cost).** The sets of items that can be taken out one after the other are closed under union, so they form an antimatroid. A layout is loadable if the whole set is one of them, and `D` asks for its shortest path to `t`. For fixed `K` this takes at most about `n^K` questions about access. For free `K` it is NP-hard.
*Proof of hardness.* Take a set cover problem with elements `u` and sets `s`. The way to `t` is blocked by one item for every `u`; the item for `u` can be reached once some item `s` with `u ∈ s` is gone; the items `s` can always be reached. Then `D` needs the number of elements plus the smallest cover. ∎ (This uses access rules that need not come from a shelf.)

## Which access rule the proofs use

The rule is point 2, 3, 4 and 6 of rule I in [cover.md](cover.md#rules-of-motion), for the way in only:

- the hand is level, points in one of 16 directions and moves at one of two grasp heights or 25 mm above, all three fixed from `x ≤ 0.21` m to the stop at the item, which is the cell centre or at most `δ` beside it in `x` and in `y`; the grasp point stays within `x ≤ 0.669`, `|y| ≤ 0.354` m;
- the fingers are open by at least the item's width plus 6 mm on each side;
- hand and links 3 to 7 keep `m` from other items, hand and links 3 to 6 keep `s` from the shelf; nothing passes over an item;
- all seven joints stay within the planner's limits.

"No" comes from the certified boxes of [cover.md](cover.md#boxes), so it holds for continuous motion. "Not decided" counts as "yes". With `--stop δ` the start is the square of half width `δ`, exact for its size. With `--off δ` it is every whole box that touches the disc of radius `δ`, so in effect up to half a box, 1.9 mm.

## The hand alone

Leave the arm out: no links, no joints, no reach. Since a level hand with a fixed direction only slides, and items are as tall as the space, `P` becomes a question in the plane: can a rigid outline slide from the cell to the front among discs? `sim/hand.py` answers it from both sides. In the **outer** model a square of positions is shut only if every point in it is; in the **inner** model it is open only if every point in it is. Where both give the same capacity, the number is exact for continuous motion, up to double precision.

Each condition that is left out can only add ways. So what the hand alone excludes is excluded for every arm that brings this hand in level, in one fixed direction out of the 16, open by 6 mm on each side, to the exact centre of the item.

## Proof files

`sim/proof.py` knows the relaxation as `"removal": true`. It then refuses every block that names a destination and checks conflicts by the recursion above. `sim/recheck.py --merged` asks all blocks again: boxes that hang together and are shut by the same items are merged once per grasp, then the region around the start is grown.

    python -m sim.certify --removal --moves 1 --items 22 21 20 --grid grid/base --folder boxes --out r/rm      search, proof file, check
    python -m sim.recheck r/rm_1_20.json.gz --hand empty --depth 6 --margin 0.005 --clear 0.003 --folder boxes --merged
    python -m sim.certify --removal --off 1.8 --moves 1 --items 21 20 ...                                     items up to 1.8 mm off (R5)
    python -m sim.hand capacity --outline results/hand_outline.json --moves 0 --step 1.25 [--inner]             the hand alone; needs no simulator
    python checks/test_removal.py                                                                             the relaxation against its definition
