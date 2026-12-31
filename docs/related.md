# Nearest work, and what would make our contribution disappear

First read on 29 December 2026: abstracts, and the passages quoted here. "Not found" means not found in these searches.

| Work | Setting and assumptions | What it does | What it does not do |
|---|---|---|---|
| Chen et al., [Optimal Shelf Arrangement](https://arxiv.org/abs/2206.08607) (2022) | Shelf, given request frequencies and movement costs, objects taken out and pushed in lanes | Mixed-integer program for the expected cost; a density up to which nothing has to be removed | Worst case with K > 0; arm and gripper geometry; items set down again inside |
| Geft, Bekris, Yu, [Fully Packed and Ready to Go](https://arxiv.org/abs/2505.22497) (2025) and [Robust Out-of-Order Retrieval](https://arxiv.org/abs/2601.19144) (2026) | Unit loads that slide in a grid, no arm | For at most `a` actions per retrieval the density is at most `2a/(2a+1)`; layouts that approach it | Arm, hand and wrist. For 36 cells the bound allows 24 items at `a = 1` and 28 at `a = 2`; our arm is limited to 16 and 19 ([proved](certified_review.md)) and reaches 15 and 19; 18 without turning items outside |
| Container relocation without a known order, e.g. Zehendner, Feillet, Jaillet, [Online container relocation](https://doi.org/10.1016/j.ejor.2016.09.011) (2017) | Stacks, only the top one can be reached; the next container is revealed one at a time | Worst-case ratio of a relocation rule over a whole sequence, against knowing the order | Choosing the first layout for the hardest single request; blocking there is "what is on top", not an arm among items |
| Cheong et al., [Where to relocate?](https://arxiv.org/abs/2003.10863) (2020) and the rearrangement literature | A given arrangement, one target | Which items to move, and where to, inside the shelf | Choosing the arrangement beforehand |
| Hauser, [Minimum constraint removal](https://doi.org/10.1177/0278364913507795) (2014) | One motion, removable obstacles | Fewest obstacles to remove; NP-hard; optimal in the limit of sampling | Proofs of a lower limit; where the removed items go |
| Chandrasekaran et al., [Implicit hitting sets](https://arxiv.org/abs/1102.1472) (2011); MaxSAT; logic-based Benders | Any problem with an oracle that returns violated sets | The loop that we use | Geometry. The loop is theirs, not ours |
| Zhang, Kim, Manocha (2008), cell decomposition; Varava et al., [Free space of rigid objects](https://arxiv.org/abs/2002.02715) (2020) | One motion of a rigid body or arm with few joints | "No path" from boxes or slices with a safe margin | Use inside a search over layouts. The idea of our box test is theirs |
| Li and Dantam, [Learning proofs of infeasibility](https://roboticsproceedings.org/rss17/p064.html) (2021) and [Scaling](https://arxiv.org/abs/2406.04795); Thomas et al., [Incremental sampling](https://arxiv.org/abs/2501.11434) (2025) | One motion, up to 4 or 5 joints | A separating surface or a bitmap, built where needed | Reuse of one proof for many obstacle sets |
| Tosello et al., [Scheduling and motion planning with learned abstractions](https://arxiv.org/abs/2603.10651) (2026) | Fixed activities, many robots | A failed planner returns the objects it hit; the scheduler avoids them | Proof: a planner that runs out of time also produces a constraint, so the time limit is doubled and the abstraction reset when nothing is left |
| Thomason and Kress-Gazit, [Counterexample-guided repair](https://arxiv.org/abs/2105.06537) (2021) | Task and motion planning | Repairs symbolic actions from observed failures | Proof of a limit |

Added on 30 December after a reviewer named this literature; read: abstract and the passages on the worst case.

Added on 31 December 2026 for the removal relaxation and the proofs. Read: abstracts, and the readme of the last entry.

| Work | What it has | What it means for us |
|---|---|---|
| Goldwasser and Motwani, [Intractability of assembly sequencing: unit disks in the plane](https://cs.slu.edu/~goldwasser/publications/WADS1997_Abstract.html) (1997) and, with Latombe, [Complexity measures for assembly sequences](https://cs.slu.edu/~goldwasser/publications/IJCGA1999_Abstract.html) (1999) | Removing one given disk from a set of unit disks, others taken away first, as a scheduling problem; near-optimal sequences are hard as well | The question behind `D` for one item in one layout, and its hardness, are **known** in assembly planning. R6 is not new |
| Srinivasan and Gadh, [Selective disassembly by wave propagation](https://acnpsearch.tweb-dev.unibo.it/singlejournalindex/57077755) (1998) | Fewest removals to reach one part | Same question, for parts that leave for good |
| Garrett, Lozano-Pérez, Kaelbling, [FFRob](https://arxiv.org/abs/1608.01335) (2016) | Delete relaxation for task and motion planning: in the relaxed problem more and more becomes reachable | The idea "relocated items stop blocking" as an estimate inside a planner is **known**. There it guides a search; it is not a certified limit, and sampled motions decide what is reachable |
| Hauser, minimum constraint removal, above | Fewest obstacles to remove for one path | Removes without asking whether the obstacle itself can be reached |
| Tang and Yu, [Optimal clutter removal](https://arxiv.org/abs/1905.13530) (2019) | Order of taking everything away, by dynamic programming | Travel time, all items |
| Rath, Jindal, Thomas, [Kinematic actionable infeasibility detection](https://arxiv.org/abs/2609.32806) (September 2026) | Certified "no path" for arms with 4 and 5 joints, and which geometry causes it | Closest on "which obstacle is to blame". One scene at a time; not used in a search over scenes |
| [Prove-or-plan certificates](https://github.com/vichithanh/infeasibility) (code, 2026) | Feasible, infeasible or unknown with a certificate that a second program checks, one with directed rounding; a Panda with 2 to 5 free joints, also in shelves | Certified "no" for a shelf and an arm with independent checkers exists. Its rounding is stricter than ours. No layouts, no count of relocations |
| Fu et al., [Block rearrangement](https://arxiv.org/abs/2509.01022) (2025) | Searches for one buried block in dense grids | No arm; no worst case over items |

**What is left as ours after this,** in order of weight: (1) a limit on the *worst-case* number of relocations over *all* arrangements of an inventory for a real arm and shelf, for continuous motion; (2) the proof that access alone bounds it, for any carry and any parking place, wherever items are put down, and the use of that to rule out sets of cells; (3) the measured split of the limit into hand and arm. The ingredients of (2) are known one by one. We found no work with (1).

**What would erase it:** a paper that bounds worst-case relocations of an arm over layouts; or a simple planar rule, for example from the hand's outline alone, that gives the same capacities. We test the second ourselves (`sim/hand.py`).

**The same as written before the removal relaxation:** the smallest worst-case number of relocations for a given arm, with a limit that holds for continuous motion under stated rules. The parts are known: implicit hitting sets, conservative boxes, monotone conflicts. The combination uses each geometric "no" as a statement about a set of cells, cut down to a smallest set, so that a few thousand of them settle all layouts.

**The cheapest baselines that could erase it**
1. Complete route lists, then the search (our own earlier method). If lists on fine boxes are affordable, geometry on demand is only a speed-up.
2. The grid bound `2a/(2a+1)`. If it were close to what the arm reaches, no arm model would be needed. It is not close here.
3. One fixed set of cells per K with an assignment step. If that serves every inventory, no search over arrangements is needed online.
