# Arrangement optimisation for a bounded number of relocations: formulation and proofs

Terms, assumptions and the statements that the search relies on. Results are in [minimax_review.md](minimax_review.md).

## Problem

Cells `C` (36, a 6 × 6 grid). Items `I = {1..N}`, each with a class (width, height). An **arrangement** is an injective map `A: I → C`. A **relocation** moves one item from its cell to an empty cell. `d(t, A)` is the fewest relocations of items other than `t` after which `t` can leave through the front. Every request starts from the same `A`.

    K*(I) = min over loadable A of  max over t in I of  d(t, A)
    N*(K) = most identical items for which some loadable A has d(t, A) ≤ K for all t

`A` is **loadable** if the items can leave one by one in some order without relocations; the reverse order stocks the shelf.

**Moves.** Whether an item of class `k` can go from cell `a` to `b` (or out) with other cells occupied depends on a list `W(k, a, b)` of minimal **ways**. A way is a set of cells that must hold nothing, or nothing wider than stated. The move is possible if one way in the list is respected. The lists come from the arm tables and are complete for them ([mapping](minimax_mapping.md)). Everything below is exact for given lists. It says nothing about continuous motion by itself.

## Assumptions

1. A move that is possible stays possible when other items are taken away or replaced by thinner ones. This holds by construction: a way is a condition on what must *not* be there.
2. Items are set down at cell centres only. The target is not moved before it leaves. Nothing leaves the shelf except the target.
3. Items of one class are interchangeable.

## Statements

**S1. Feasibility is closed under removal.** If `d(t, A) ≤ K`, then `d(t, A') ≤ K` for every `A'` obtained by removing items other than `t`.
*Proof.* Take a plan for `A` and drop all moves of removed items. By induction, after each kept move the occupied cells in the new run are the old ones minus the present positions of removed items: a kept item stands where it stood in the old run, so its destination is empty here too. Its way is respected by assumption 1. The same holds for the final delivery. The plan is not longer. ∎
Fewer items also leave more empty cells for parking, so the need to set items down inside the shelf does no harm here. Loadability is closed under removal by the same argument, with leaving instead of moving.

**S2. Capacity and relocation count are two views of one staircase.** For identical items, `K*(N) ≤ K` if and only if `N ≤ N*(K)`, and `K*(N)` does not fall as `N` grows.
*Proof.* If `N ≤ N*(K)`, remove items from an arrangement that attains `N*(K)`; S1 keeps the rest feasible. The converse is the definition. ∎
For different items, `N` alone does not fix the inventory. The statement holds along a **nested** sequence `I_1 ⊂ I_2 ⊂ …`: `K*(I_n)` does not fall with `n`. Comparing sizes across unrelated inventories is not covered.

**S3. Conflicts.** Let `t` fail within `K` when exactly the cells `S` are occupied (`t ∈ S`), decided by a finished search. Then no feasible arrangement of identical items contains `S`. Dropping cells from `S` while `t` still fails gives a smallest conflict, which rules out every arrangement above it. The same holds for a set that cannot be unloaded: by S1 every set above it cannot be unloaded either. A stopped search yields no conflict.

**S4. Disjoint conflicts bound the size.** A node of the search holds cells `s` that are in and open cells `c`. Let `p_1, …, p_m ⊆ c` be disjoint and each `s ∪ p_i` infeasible. Then a feasible set `X` with `s ⊆ X ⊆ s ∪ c` has at most `|s| + |c| − m` cells.
*Proof.* By S1, `X` cannot contain `s ∪ p_i`, so it lacks a cell of each `p_i`. These are different cells. ∎
If fewer than `N` cells remain, the node is closed. Otherwise some conflict `p = {v_1, …, v_r}` is branched on: child `i` contains `v_1..v_{i−1}` and lacks `v_i`. The children are disjoint and cover all `X` that do not contain `p`.

**S5. Certificates.** A plan found for `t` respects a union `E` of cells that must be empty, those where items are set down included. It still works after items are added outside `E`. So `t` is planned again only when an item is put into `E`.

**S6. Envelope.** Let the envelope item block only what the thinnest class blocks, and have the ways of all classes. If an inventory of `N` items has an arrangement within `K`, then the same cells filled with `N` envelope items are feasible within `K`. So if `N` exceeds the envelope's capacity, `K*(I) > K` for **every** inventory of `N` items from these classes.
*Proof.* The plan of the real arrangement works unchanged: each move has the same way available, and the obstacles are thinner or equal. ∎
The same holds for an item whose class is not decided yet. The search over assignments uses this: what fails with an undecided item fails for every class it may get.

**S7. Assignment.** All cell sets that are feasible for the envelope are listed by S4. An arrangement within `K` occupies one of them. For each, classes are given to cells one at a time, undecided items being envelope items. A partial assignment that fails is reduced to a smallest set of (cell, class or undecided) that still fails; it is shared between cell sets. If every cell set is exhausted, `K*(I) > K`.

## Algorithm

    offline   arm tables → minimal ways W                                    once per arm, shelf and margin
    judge     d(t, A) ≤ K by search over occupancies on W                    about 1 to 100 µs
    outer     cells:       conflicts, disjoint packing, branching (S3, S4)      proof of N*(K), or all sets of N cells
              envelope:    the same with envelope items (S6)                 a lower limit for every inventory of this size
              assignment:  classes on the listed sets (S7)                   a lower limit for one inventory, or an arrangement
    inner     local search over cells and assignment with the same judge     upper values

What is new here is the combination for this problem, not the parts. Learning from monotone predicates, disjoint conflicts as a bound (MaxSAT), nested or relaxed subproblems and minimal blocking sets are known.

## Status of each statement

| | On the route lists | For the arm on its grid | For continuous motion |
|---|---|---|---|
| An arrangement within K | exact | exact | needs a checked and executed plan |
| No arrangement within K | exact | exact | not implied; certified only where the planar hand and wrist model also forbids it |
