# RIMOR arrangement

Given a fixed inventory and one 6 × 6 shelf, choose a loadable arrangement that minimizes how many other pick-and-place actions are needed for the hardest single request. Each request starts from the same layout. The target must exit through the front opening. All 36 cells are available.

**Current milestone** — a small exact reference problem and one critical review. The corridor abstraction omits manipulator geometry. This repository currently provides a scorer and research brief. Robot results are outside this milestone.

1. Read [plan.md](plan.md) for the task and scoring rules.
2. Run `python checks/corridor.py` with Python 3.10 or newer. No packages are needed.
3. For an agent session use [instruction_prompt.md](instruction_prompt.md). [AGENTS.md](AGENTS.md) contains the working agreement. [CLAUDE.md](CLAUDE.md) imports it for Claude Code.

The primary case is 20 items. The 25-item control exercises parking. The 3 × 3 oracle checks the full optimization on manageable instances. Report the best verified worst-case count and any gap to a proved lower bound. Do not infer robot capacity from these toy tasks.
