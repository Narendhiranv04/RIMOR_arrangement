# One shelf, any target

**For a given inventory of n objects, choose one robot-loadable shelf layout that minimizes the relocations needed by its hardest request.** Use n = 20 as the main example. Every object is equally entitled to service. The inventory is fixed before layout selection. The maximum storage capacity for a chosen k is a different study.

## What success means

For layout A and target t, let d(t,A) be the shortest legal sequence of non-target transfers that makes final delivery possible. Count actions, including repeated moves of the same item. A genuinely unreachable target has infinite cost. A search can leave that cost unknown.

    K* = min over loadable A of max over t of d(t,A)

Produce a loading order and one independent plan for each target from the **same** stocked state. Different requests may reuse the same parking cell. No per-target redesign. Stocking and final delivery cost zero in this metric. The target moves only for its final extraction.

**Score.** First require valid stocking and every target served. Then minimize the worst witnessed count U. Break ties by mean witnessed relocations, then total compute including preprocessing. A successful plan bounds a minimum from above. Use L = 0 until there is a proof covering all eligible layouts at smaller budgets. Report the interval [L,U] for the same task and evidence model. If a target is unresolved, report coverage and no finite U for that layout. A verified U = 0 already settles the count for that inventory.

## Task contract

- Match the fixed-base RIMOR xArm7 geometry, 6 × 6 centers at 75 mm pitch, 0.55 m support, 0.60 m clear height, nominal base and reference joints. Use the original collision margins and virtual constraints. Preserve the real absence of side walls. No height or lateral sweep.
- Freeze the identities, dimensions, upright orientations and allowed side grasp modes before testing layouts. Recheck each item as a potential target. Never silently replace a difficult object. Start with the benchmark's 16 azimuths and two grasp levels.
- **Extract through the front opening.** All 36 cells are available. Row 0 is the front. No internal goal is reserved. Stock from outside through the front, one insertion per item. The requested object must pass through the aperture under control and finish fully outside. Neither reaching a front cell nor exiting around an open side counts. Every other item stays on the shelf between actions. No stacking, pushing, or external set-downs for blockers. Vacated cells can be reused.
- For the later robot study, define the front plane at x = 0.155 m in the nominal frame, verify it against the simulator and freeze a clearance tolerance before trials. Check the whole payload crosses inside the aperture, clears the plane toward the robot, and reaches a specified external handoff with a safe retreat. The original RIMOR teacher ends at an internal cell. Its verdict cannot verify extraction.
- In the future robot study, for composable actions require a checked return to the nominal ready configuration between transfers. Replay linked actions without resetting scene or arm state within a request. Check actual attachment, goal, release, retreat, contacts and unintended displacement. Label this stricter protocol separately from the original RIMOR X/Y evaluation.
- Stocking without rehandling and returning to ready are initial modeling choices. Keep them identical across comparisons. If a requirement changes, version the benchmark.

## First assignment

**Deliver a working result and one decision, even if the simplest method wins.** Start with the least expensive test that could settle the question. Use the rest of this document as a menu of ideas.

1. Work locally on the small, deterministic corridor abstraction below. Summarize its most consequential differences from xArm extraction. No private data or simulator setup is needed.
2. Build an independent layout solver and retrieval planner. Replay a 20-item layout. Use one 25-item stress case to exercise parking. Compare against a strong simple aisle construction. A tiny exact model, constructive method or search is fine. Solve the full outer selection problem on 3 × 3 as a correctness check.
3. Have one fresh reviewer try to break the strongest result with a small counterexample. Check the objection directly. Fix supported issues once and give the decision. If independent review is unavailable, do one labeled self-review instead.

**Stop after the small solver and critical review.** No robot simulation, external jobs, full roadmap, sweeps, hardware, new learning or publication. Aim for a first working result within one hour. Use ordinary local CPU only. Stop early when the evidence is decisive. If blocked, save the partial result and the smallest unresolved case. The alternative methods below are optional. Do not implement them all.

## A scorer the solver can challenge

Run with Python 3.10 or newer, no external packages.

    python checks/corridor.py
    python checks/corridor.py runs/toy20.json --items 20
    python checks/corridor.py runs/toy25.json --items 25

The first command tests the scorer. The other two consume outputs your solver must create. In this invented corridor task, cells are row-major, zero-based. The exterior is beyond row 0. All cells, including cell 2, are ordinary shelf positions. An item can reach the front along a clear straight lane, or turn once at its own row into a clear adjacent lane. A move needs a clear source and a clear destination after lifting. A shared front transit region permits crossing between lanes. A clear exit lane means full extraction in this abstraction. Stocking uses a clear entry lane in reverse. The arm and payload volumes are omitted.

A valid two-item example for the 6 × 6 toy is

    {"model":"front-extraction-v1","cells":[0,1],"load":[0,1],"plans":[[],[]]}

Item IDs index the cells array. Load lists each ID once. Each target's plan lists [actor ID, destination cell] pairs. Delivery is implicit. The scorer checks the sequence and recomputes U. Implement search independently of the scorer. No hard-coded answers. Compare fixed-layout distances with the oracle on all 2,304 legal 3 × 3 layout–target pairs, including impossible cases. For each fixed n from 1 through 9 on the tiny grid, compare the outer minimum with exhaustive enumeration of loadable layouts. A full shelf may have no solution. Distinguish a proof of this from a timeout.

Toy acceptance targets are U = 0 at 20 and U ≤ 1 at 25. A fixed five-item regression in the scorer needs two legal moves despite a one-blocker route. These facts cannot establish any xArm bound. A failure to meet a target is useful evidence if the smallest counterexample is preserved.

## Ideas that have to earn their cost

Use the aisle and independent per-target planning as a baseline. Keep the optimization method open. A Boolean assignment model with one cell per object, mutual exclusion and an explicit loading test is one option. A finite bounded planner with shared initial placement and separate target-specific actions is a strong comparator.

| Candidate | Specific question | Cheapest way to challenge it |
|---|---|---|
| Mandatory grasp blockers | Can we reject layouts safely before motion planning? | Look for a valid arm witness rejected by the filter. One counterexample withdraws that cut. |
| First-touch deletion | Does considering access to blockers tighten the count? | Compare with direct blocker counts on dependency chains and parking traps. Deletion is optimistic. |
| Shared all-target search | Do different requests reuse enough states? | Compare answer bits, state expansions, time and peak memory with separate searches. |
| Placement inequalities | Do failures exclude more layouts cheaply? | Compare whole-layout exclusions, minimal conflicts and subset cardinality constraints at equal budgets. |
| Labeled motion roadmap | Does repeated geometry justify precomputation? | Measure cold and reused costs against direct calls. Include payloads, storage and missed witnesses. |
| Reusing a plan | Can an existing trajectory serve a nearby layout? | Replay changed placements with every relevant collision bit verified. Check held-out substitutions. |

For the first run, do the baseline comparison and at most one further toy ablation if it can change the decision. Defer all arm-related rows. Before adding an ablation, state the claim, competing explanation, invariant, metric and removal criterion. Hold inventories, extraction rules, motion evidence, seeds and resources fixed. Keep negative results. If an aisle ties the best bound at lower cost, recommend the aisle for that case. Never use an extra-compute advantage as proof of a better algorithm.

## Optional mathematics

For fixed placement literals S, let P(S) pass necessary pick conditions and D(S) pass necessary delivery conditions. In the optimistic model an accessible object disappears. H stores target identities.

    H(0,S) = D(S)
    H(k,S) = D(S) union all H(k-1,S without j) for j in P(S)

For a candidate group C, let r be the largest size of a subset S of C with H(k,S) = S. Then at most r placements from C can coexist in any k-feasible layout **if** projecting a valid retrieval onto a subset preserves the necessary tests. Prove that premise first. Freeze the original virtual ceiling during projection, keep all potential grasps, and never infer impossibility from IK sampling. Use small overlapping groups before attempting all subsets at n = 20.

For executable transfers, W(0,A) holds directly deliverable targets. For each legal action moving j to obtain B, add the targets in W(k-1,B) except j to W(k,A), alongside W(0,A). Keep backpointers. This allows repeated moves while excluding premature motion of the requested item. It is exact only with complete transitions and a sufficient state description. Partial libraries provide witnesses. No arbitrary three-step cap.

## Return to the user

Write one concise local report in runs/review.md. Give the inventory and model, baseline versus best result, [L,U] with scope, loading evidence, target coverage, hardest request, total cost and one recommendation. Link the replay data and commands. Identify the most damaging counterexample or untested assumption. If zero is easy, say so. A proposed next study needs a new question or harder fixed inventory. Leave the original result intact.

## Primary anchors

- [Frozen shelf protocol](https://github.com/Narendhiranv04/v_height_RIMOR-/blob/25b0a23395d2622764c6368dfc227a2ddc171f67/configs/p1_p2_protocol.yaml) and [teacher audit](https://github.com/Narendhiranv04/v_height_RIMOR-/blob/25b0a23395d2622764c6368dfc227a2ddc171f67/docs/reports/P0_audit.md). These establish geometry, protocol differences and asset provenance.
- [Chen et al.](https://arxiv.org/abs/2206.08607) on shelf optimization, [Geft et al. §VI](https://arxiv.org/pdf/2505.22497) on storage depth, and [Wang et al. Fig. 5](https://arxiv.org/pdf/2110.02814) on labeled manipulation roadmaps. Challenge the contribution against these precedents.
- [SAT modulo monotonic theories](https://arxiv.org/pdf/1406.0043) for reachability explanations and [MCR heuristics](https://arxiv.org/pdf/2610.12609) for search ordering. Distinguish a heuristic solution from a lower bound.
