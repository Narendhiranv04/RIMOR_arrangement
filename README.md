# RIMOR arrangement

Given a fixed inventory and one 6 × 6 shelf, choose a loadable arrangement that minimizes how many other pick-and-place actions are needed for the hardest single request. Each request starts from the same layout. The target must exit through the front opening. All 36 cells are available.

**Current milestone** — a small exact reference problem and one critical review. The corridor abstraction omits manipulator geometry. It has since been checked against the xArm7 in simulation and does not hold: see [docs/xarm_review.md](docs/xarm_review.md). With the whole arm modelled, 20 identical items need at most two relocations, and no layout on the search grid manages with one. Three mixed sets of 20 are served within three: see [docs/two_moves_review.md](docs/two_moves_review.md). Those layouts were then stocked by the arm in simulation: stored paths serve all 20 items on 39 to 46 of 50 stockings, against none before, for assumed hand-over errors: see [docs/loaded_shelves_review.md](docs/loaded_shelves_review.md). A test frozen beforehand on four new mixed sets, with doubled errors, then found no gain from optimising the arrangement further below that limit: 32 complete stockings of 192 against 33 with the existing layouts: see [docs/robust_layouts_review.md](docs/robust_layouts_review.md). The three-move layout before it is in [docs/arm_review.md](docs/arm_review.md). The toy result is in [docs/corridor_review.md](docs/corridor_review.md).

1. Read [plan.md](plan.md) for the task and scoring rules.
2. Run `python checks/corridor.py` with Python 3.10 or newer. No packages are needed.
3. For an agent session use [instruction_prompt.md](instruction_prompt.md). [AGENTS.md](AGENTS.md) contains the working agreement. [CLAUDE.md](CLAUDE.md) imports it for Claude Code.

The primary case is 20 items. The 25-item control exercises parking. The 3 × 3 oracle checks the full optimization on manageable instances. Report the best verified worst-case count and any gap to a proved lower bound. Do not infer robot capacity from these toy tasks.
