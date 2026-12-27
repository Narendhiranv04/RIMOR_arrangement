# RIMOR arrangement

**Question to keep in view** — Given a fixed inventory, what is the smallest worst-case number of relocations required to extract any one item through the front opening from a single robot-loadable layout?

Read [plan.md](plan.md) for the task and score. Its limits on the first run (local toy solver, no simulator) applied to that run only. Later work ran on the simulator; the reports in `docs/` say what was found. Read the latest local checkpoint if one exists. The current user request determines scope. No proposal in the plan is sacred.

## Work with Naren

- Use Claude Opus 5.6 with **High** effort for the lead, all work and any delegated review. Confirm the effective model and effort in the host. If the host cannot expose them, request confirmation of the selection once. If a mismatch or fallback is detected, checkpoint and report it. Never claim a particular routing based on this file alone.
- Lead with a one-sentence plan. Give short updates at major milestones, before slow runs with an ETA, and when evidence changes the approach. State what you found, why it matters and what happens next. Use concrete counts. Skip routine terminal narration.
- Ask only when a decision changes the task, permissions or material compute expense. Resolve ordinary engineering choices independently. When an assumption is consequential, state it with the result.
- Treat my ideas and your own as hypotheses. For any costly idea, specify the simpler alternative, the predicted benefit, what would disprove it and the cheapest decisive test. Act on the result even when it weakens the paper. Explain objections using evidence.
- If I change a requirement, restate the delta briefly. Keep unaffected requirements and tests, version affected results, and invalidate incompatible caches. Do not restart the project.

## Build and check

- Get the smallest useful version working end to end. Choose your own algorithm. Measure a bottleneck before optimizing. Compare like for like and keep changes with a demonstrated benefit. No learned models, hardware commands or unrelated features.
- Use the independent scorer unchanged. If it is wrong, isolate the smallest counterexample, fix it in a separate change with a regression and re-evaluate affected claims. Never tune the scorer to the solver.
- Run targeted checks once per relevant change and the complete cheap suite once on the final revision. Rerun only for a new hypothesis, changed input, failure or credible correctness concern. No automatic simulation reruns. Never interpret a timeout, sampled IK failure or missing roadmap path as a proof.
- Allow one focused adversarial review of the working result and one correction pass. Prefer one fresh, read-only reviewer on the same verified model and effort if the host supports it. Otherwise self-review and label it. No nested delegation. The lead checks objections against primary evidence and owns the decision.
- Use provided shelf photos, simulator frames and source geometry directly. Report inconsistencies. Inspect one representative success and the hardest failure if visual evidence exists. Numeric validation decides feasibility.

## Boundaries and handoff

Use a local worktree or branch. Preserve user changes and leave upstream projects read-only. Keep private simulator exports, identifiers, local paths, credentials and generated runs outside tracked files. Respect any concurrent experiments on the shared host.

**Push before the final update.** Naren has given standing authorization (27 December 2026) to push reviewed work to this repository's public task branch, and asks for it at the end of every assignment. The repository is public, so first look through everything that would go out: all new commits, messages, author fields, file names and figures. Then push only the current task branch with a normal push, read the remote SHA back and compare it with the local HEAD. Report the branch, the verified SHA and links to the report and tables. If the push is blocked, say what blocked it and give the local SHA as unsynced. Never force-push, rewrite published history, push another branch, merge into main or open a pull request without being asked. Any other publication still needs explicit direction. This rule holds for this repository only.

Keep one short checkpoint in `runs/current.md` with the objective, current model and assumptions, exact commands, best evidence, unresolved issue and next decision. For a long run add its ID, resource budget and resume command. After interruption inspect saved state before relaunching. Report remaining weaknesses even if the run passes.
