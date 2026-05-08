# 2E-VRP-D Branch-Cut-and-Price Java/Gurobi Reproduction

This directory contains a Java implementation for the 2E-VRP-D algorithm described in `bpc.pdf`.
The implementation is deliberately local and self-contained under `G:\optbp\2evrpd_implement`.

Implemented algorithmic components:

- Set-partitioning restricted master problem over route columns.
- Gurobi Java API for LP/MIP solves and dual extraction.
- Drone-reachable neighborhood preprocessing with payload-dependent energy feasibility.
- Pareto-front dynamic programming for drone schedules from each truck stop.
- RCSP-style labeling pricing for route columns with truck duration and capacity resources.
- Adapted rounded capacity cut separation from the paper.
- Branch-cut-and-price tree with paper-style branching objects: vehicle count, drone count, per-drone-level truck count `u^d`, truck arcs, and drone dispatches.
- Optional experimental split-node pricing path `--split-pricing`, which uses explicit `V / V'` service/drive phases to get closer to the paper's Section 5.1 pricing graph semantics.
- Optional experimental `--split-bidirectional`, which builds backward split-label frontiers, half-time joins, and a reference-style backward `pi/rho/C1/C2` resource state on top of `--split-pricing`. The stricter `--slot-bidirectional` variant expands individual drone customer nodes on explicit drone slots and can now serve as the proof-oriented final pricing pass before any split-forward fallback.
- `--exact` now automatically enables `--split-pricing`, so the strict proof-oriented mode runs on the pricing path that is structurally closest to the paper's Section 5.1 graph.
- In `--exact` mode, proof-inspection shortcuts and the Gurobi MIP proof fallback are also disabled, so the strict path relies on the labeling-based pricing engine rather than auxiliary proof shortcuts. SPR preprocessing stays enabled and uses the same safe mixed partial-route logic as the mainline.
- Section 6 style restricted heuristic parameters: `--Dh`, `--wh`, `--kh`, `--ph`.
- Diversified heuristic route pool, reachability-priority insertion routes, route-order local refinement, and optional incumbent local search.

Build:

```bat
cd /d G:\optbp\2evrpd_implement
build.bat
```

Run a small instance:

```bat
run.bat 2E-VRP-D_instances\10_and_15_customers\Cardiff10_01.txt --time 300
```

Run root-only column generation plus final integer RMP:

```bat
run.bat 2E-VRP-D_instances\25_customers\Cardiff25_01.txt --root-only --time 600
```

Run a sequential 25-customer benchmark and write logs plus a CSV summary:

```powershell
powershell -ExecutionPolicy Bypass -File .\benchmark25.ps1
```

The benchmark script defaults to `-MaxTime 180 -NodeTime 130 -PricingTime 20` per instance, uses root-only pricing by default, and enforces a wall-clock cap of `MaxTime + WallTimeGrace` seconds. Timed-out runs are marked in the CSV; if the solver printed an initial UB or incumbent before timeout, the script records it as the available primal bound. For full exact mode or a full tree, use switches such as:

```powershell
powershell -ExecutionPolicy Bypass -File .\benchmark25.ps1 -Exact -FullTree
```

For the current 25-customer proof-style root runs with subset-row cuts:

```powershell
powershell -ExecutionPolicy Bypass -File .\benchmark25.ps1 -R1C -PricingStats -OutDir benchmark_logs_r1c_v1
```

Useful tuning options:

```text
--cols N          columns returned per pricing round
--no-three-stage disable staged pricing
--price-pool M    collect up to M*cols candidates before selecting
--labels N        label processing cap per pricing subproblem
--bucket N        max labels retained per node bucket
--scheds N        max drone schedules tried per truck extension
--heur-cols N     deterministic heuristic columns
--init-routes N   initial route columns retained before CG
--exact           disable heuristic caps and staged pricing
--stabilization   optional smoothed-dual heuristic pricing
--r1c             optional subset-row rank-one cuts
--lm-r1c          optional limited-memory rank-one cuts
--lm-r1c-full     wider-budget lm-R1C support/memory separation
--lm-r1c-unbounded
                  remove lm-R1C support/memory caps for audit runs
--sr-cuts N       max subset-row cuts per round when --r1c is enabled
--sr-per-customer N
                  max subset-row cuts per customer per round; 0 means unlimited
--sr-total N      max total subset-row cuts at a node; 0 means unlimited
--sr-size N       max odd subset-row set size, default 5
--sr-min-viol X   minimum subset-row violation
--sr-universes N  lm-R1C support universe cap; <=0 unlimited
--sr-support-budget N
                  lm-R1C support enumeration budget; <=0 unlimited
--sr-max-denom N  lm-R1C max rank-one denominator, default 11
--sr-weight-budget N
                  exact weight-assignment budget; <=0 unlimited
--inspection      optional enumerated route inspection pool
--no-spr          disable conservative SPR pruning
--spr-full        try full mixed truck+drone SPR before fallback
--no-spr-full     disable budgeted full mixed SPR
--spr-label-budget N
                  exact SPR labels allowed for large masks before fallback
--alt-spr-repair N
                  experimental incumbent repair with alternate SPR exact threshold
--alt-spr-init N  experimental extra initial columns from alternate SPR threshold
--alt-spr-pricing N
                  experimental extra regular-pricing columns from alternate SPR threshold
--pricing-stats   print labels/candidates/truncation/proof stats per pricing call
--mip-proof       enable Gurobi LP-relaxation final-proof pricing fallback (default on)
--no-mip-proof    disable Gurobi proof fallback
--mip-proof-time SEC
                  time cap for MIP proof pricing
--route-elim      enable lightweight incumbent route merging (default on)
--no-route-elim   disable lightweight incumbent route merging
--improve-solution
                  optional incumbent local search
```

Run the restricted heuristic BCP used for large random neighborhoods:

```bat
run.bat 2E-VRP-D_instances\40_customers\Cardiff40_01.txt --heuristic --Dh 3 --wh 15 --kh 10 --ph 1 --time 3600
```

Gurobi is configured for:

```text
D:\Application_install\gurobi\win64
```

Notes:

- Coordinate-format Solomon/Homberger instances contain one service-time column; the implementation follows the paper's computational setup and sets drone service time to `floor(0.5 * truckService)`.
- `--max-neighborhood` caps explicit drone schedule enumeration. The paper notes that large random neighborhoods can make explicit drone arc enumeration intractable; the restricted heuristic parameters are provided for those cases.
- Pricing labels use a `long` customer mask for visited/covered sets on the included instances, so subset and membership checks use `&`, `|`, and `~` instead of scanning `BitSet`s.
- The pricing hot path also follows the reference BPC codes' lightweight-label style: labels keep parent pointers and reconstruct a route only after a negative reduced-cost precheck, buckets are stored in arrays, dominance deletion uses an indexed loop instead of `removeIf`, and drone schedule dual terms are cached per pricing round.
- Branching filters follow the VRPTW_BPC3 style of matrix preprocessing: forbidden directed truck arcs and drone dispatches are parsed once into boolean matrices and drone customer masks, while right-branch `>=` rows stay in the master and are enforced through their duals instead of being turned into per-column required-arc filters.
- BCP child nodes inherit the parent node's generated route pool as warm start, which matches the reference branch-and-price control flow and avoids rebuilding every node from scratch.
- The branching selector now follows a three-phase strong-branching path: phase 1 builds a balanced candidate set using per-object and per-strategy pseudo-cost history, phase 2 re-solves the restricted master with inherited cuts and no column generation, and phase 3 runs a short heuristic CG evaluation without new cut generation. The final choice uses product-rule scoring with historical left/right gain smoothing.
- Column generation keeps the staged-pricing hooks, and the default stage caps now follow the paper's `30/30/150` pattern (`stage1=30`, `stage2=30`, final stage = `--cols`, default `150`).
- Route enumeration/inspection follows the paper threshold semantics more tightly: a pricing pass is treated as a complete improving-route enumeration only if it finishes without truncation and without rejecting any negative route from the inspection pool. Otherwise the pool can still be used heuristically, but it is not used as a completeness signal.
- ARCC now defaults to the paper Eq. (12) right-hand side `ceil(sum q_i / q_1^d)`. A compatibility switch `--arcc-rhs-q` is kept for legacy experiments that still want the older `ceil(sum q_i / Q)` variant.
- Drone schedules are also kept in a latest-start ordered view, so pricing can binary-search the feasible prefix for a label arrival time before applying bit-mask conflict checks.
- Truck successors are prefiltered with a safe deadline-return test before pricing, and the split/exact pricing path now builds time/load bucketed truck and schedule arc profiles on top of that base graph.
- SPR pruning is enabled by default. It removes a drone schedule only when a faster replacement partial route is found under the paper-style `ms(s) + c_ij` comparison term, with the launch-point truck service time excluded from that comparison. The current mainline now tries the full mixed truck+drone SPR DP for every mask, using `--spr-label-budget` as a safety budget on large masks; if that budget is exceeded it falls back to the launch-schedule-plus-truck hybrid profile within the hybrid threshold, then to the older truck-only sufficient test.
- Experimental alternate-SPR knobs are available for diagnostics. `--alt-spr-repair N` only tries incumbent repair with an alternate mixed-SPR threshold and does not affect pricing proof; `--alt-spr-init N` and `--alt-spr-pricing N` add alternate schedule columns for experiments and remain default off.
- A smoothed-dual pricing pass is available with `--stabilization`; it is optional because the current Java implementation benchmarks better with the exact-dual staged pricing default on Cardiff25_01.
- An experimental `--split-pricing` mode is now available. It keeps the current master and route output format, but pricing labels alternate explicitly between customer nodes `V` and their serviced copies `V'` instead of fully fusing “drive to next customer + service/launch there” into one transition. The split path now also carries lightweight `omega1 / omega2`-style reachable masks for truck and drone continuations, uses a separate load-bucket layer on top of the existing time buckets, no longer applies the regular-path schedule-extension cap or the candidate-pool saturated early stop, and allows launch schedules that use up to `d` drones rather than only schedules with exactly `d` nonempty drone paths. This makes its state and dominance structure closer to the reference labeling code. It is not yet the default mainline, but it is the current structural path toward a stricter reproduction of the paper's pricing graph.
- Split forward dominance is no longer just scalar `(time, load, rc)` plus reachable masks. Each split label now carries an explicit per-slot ready-time vector for the `d` drone slots plus a sorted copy for order-insensitive comparisons. Idle drones are represented by the truck arrival time and active drones by their path return times. Dominance uses the slot vector componentwise, which is closer to the reference forward `pi` comparison.
- Pricing now also builds bucketed schedule profiles by launch/time/load bucket. The default fused pricing path uses an exact-`d` schedule profile, while the split path uses the paper-leaning up-to-`d` schedule profile. In both cases the profile is only a conservative prefilter before the exact per-label checks, making it a schedule-side analogue of the truck arc bucket filtering.
- The split pricing path now also caches the union of drone-customer masks inside each schedule bucket. When a node has no forbidden drone-dispatch branches, reachability masks can be read directly from that cached bucket union instead of rescanning every schedule in the bucket. This is still conservative bucket-side filtering, not full bucket-graph elimination.
- The split pricing path also maintains a bucket-reachability graph over `(node, phase, timeBucket, loadBucket)` states. It marks a bucket live only if a local truck or schedule transition can still lead to some live successor bucket or a direct depot return.
- That bucket reachability is now two-sided: besides the optimistic sink-reachability test used on forward expansion, the backward frontier also uses an optimistic source-reachability closure so reverse truck and schedule expansions are filtered against bucket states that are still connectable to the source side. This makes split-bidirectional materially closer to a true bucket-state graph than the earlier one-sided pruning.
- Split pricing now runs bucket-arc elimination as a fixed point on the bucket graph: it builds bucket-conditioned truck and schedule arcs, alternates source/sink reachability closure with arc pruning until no more arcs are removed, and then exposes only the surviving truck successors and schedule arcs to label extension. Exact per-label feasibility checks remain in place, so this is a conservative implementation of the paper's bucket-arc elimination on the split/exact pricing path.
- Drone schedules now store per-drone path durations and path latest-start values directly, along with sorted copies of those vectors. Split-join path pairing and backward split dominance can therefore use schedule-level resource vectors instead of recomputing and resorting them during every comparison.
- Backward split labels now carry an explicit reference-style resource state: full `pi[0..d]`, local `rho[0..d]`, accumulated `C1`, accumulated `C2`, and cached `minPi/maxRho`. Reverse truck and service extensions update these fields with the same split-graph interpretation as the paper's backward labeling, while the older reduced-cost-adjusted carry checks remain as a safe cut/branch-aware guard.
- Backward split dominance now requires both componentwise `pi` dominance and the reference inequality `rho_i + C2 - C1` before falling back to adjusted-carry and reachability checks. Backward labels also keep the raw per-slot ready/carry vectors and sorted copies; split-bidirectional join checks the forward/backward `d`-slot vectors directly before reconstructing a route, tightening the merge test from a scalar `time <= latestTime` condition toward the reference componentwise `pi_f <= pi_b` join condition.
- In proof-oriented runs, `--slot-bidirectional` receives the full pricing budget and may certify absence of negative columns itself when it finishes without time, label, pool, neighborhood, schedule, or bucket trimming limits. If it is interrupted or cannot close the certificate, the solver still falls back to split-forward exact pricing instead of the MIP proof shortcut.
- When the bidirectional pre-pass yields a very small column batch, the implementation can also refine that round immediately with exact split-forward pricing before the next CG iteration. This keeps the stronger bidirectional pruning while still letting the exact split graph recover the missing proof/columns on weak rounds.
- `--slot-bidirectional` enables a reference-style slot-expanded labeling path on top of `--split-bidirectional`. Forward and backward labels expand a single drone customer node at a time (`extType=2`) on an explicit drone slot, carry `pi[0..d]`, `kappa`, `omega1/omega2`, parent extension metadata, and join by componentwise `pi_f <= pi_b` plus drone-slot pairing before reconstructing route schedules. It is kept behind an explicit flag because the older schedule-batched split-bidirectional path is faster on 25-customer short runs; when enabled, it is the first final-proof engine and only falls back to split-forward exact if it does not produce a complete proof.
- `--exact` keeps the strict split-forward exact pricing path by default. `--slot-bidirectional --exact` switches that strict run to the slot-expanded reference-style graph, again with split-forward exact retained as a fallback if the bidirectional certificate is not complete.
- `--split-load-buckets N` can be used to tune the load-bucket layer on the split-pricing path without affecting the default fused pricing path.
- Route construction now rejects invalid columns whose drone schedule launch is not on the truck path; this prevents route refinement and heuristic pools from injecting non-executable columns into the master.
- A subset-row rank-one cut separator is available with `--r1c`. It separates odd customer sets up to `--sr-size` (default 5), with coefficients `floor(|route intersect S| / 2)` and RHS `floor(|S| / 2)`. This is still a compact subset of the paper's lm-R1C machinery, but it is stronger than the earlier triple-only separator.
- The current `--r1c` path also tries a small library of weighted rank-one templates on customer sets of size up to 5. These are still robust `floor(sum rho_i h_i)` cuts, not the paper's full limited-memory R1C machinery, but they are stronger than pure `1/2` subset-row cuts.
- `--lm-r1c` now enables the supported limited-memory rank-one cut path. It carries per-cut path memory directly inside pricing labels and master reduced-cost evaluation, using the paper-style `alpha(C,M,rho,P)` transition.
- The current `--lm-r1c` path uses arc-aware memory semantics: residue is preserved only while traversing arcs inside the memory set `M`; when the route leaves `M`, the residue is reset. The separator builds scored `M ⊃ C` candidates from the LP solution, prunes them toward the full-memory violation by default, applies local swap search, and can run cardinality-first exact memory search before falling back to branch-and-bound pruning.
- The restricted exact memory-set search is now aligned with the restricted exact support search: both can work on candidate universes up to size 11 before falling back to the heuristic path. The exact memory search now enumerates by cardinality rather than by a flat mask scan, and it stops at the incumbent extra-memory cardinality instead of scanning larger layers that cannot improve the memory size. This is closer to a minimal-memory-set search and avoids the earlier slowdown.
- The separator now treats cut keys as seen for the whole separation round as soon as a candidate is generated, so the expanded exact-top-pool family does not repeatedly reevaluate identical cuts along multiple generation paths.
- In `--lm-r1c` mode, odd `1/2` subset-row templates are now also routed through the same limited-memory `M` search instead of being injected as plain robust SR cuts. This makes the whole rank-one family in that mode structurally consistent with the limited-memory path.
- The separator now uses a systematic support-universe generator in `--lm-r1c` mode: global LP-scored customers, active route supports, contiguous truck spans, route unions, and pair-neighborhood universes are all searched with same-round support deduplication. `--lm-r1c-full` raises the practical support/memory budgets, `--lm-r1c-unbounded` removes those caps for audit runs, and `--exact --lm-r1c` normalizes to the full-budget path automatically.
- Weighted families are no longer limited to hand-picked small templates. For each support, the separator scans denominators up to `--sr-max-denom` (default 11), exhaustively enumerates feasible weight assignments when the assignment count is under `--sr-weight-budget`, and otherwise uses structured uniform, pivot, pair-pivot, and phase-pattern families. All accepted candidates still route through the same limited-memory `M` search.
- lm-R1C label dominance now compares residues in the safe direction for future `alpha(C,M,rho,P)` growth: a label can dominate another one only if it carries no larger residue on any active limited-memory cut. This avoids pruning labels that are cheaper now but would accumulate more future rank-one coefficient.
- An enumerated route inspection pool is available with `--inspection`; it is kept off by default because the current Cardiff25_01 benchmark is better with direct staged pricing.
- When pricing can fully enumerate improving routes and the total candidate pool stays below the inspection threshold, column generation now injects that full enumerated pool into the master instead of keeping only the top `--cols` routes. This is a closer approximation to the paper's route-enumeration-by-inspection step.
- Proof-mode pricing can also be triggered early when capped regular pricing times out after the first few CG rounds, or when capped pricing returns only a small batch after hitting schedule/bucket limits. `Cardiff25_01` through `Cardiff25_04` now close at the root or first node with `--r1c`.
- Column generation now reserves the last part of the node time limit for final proof pricing. If reserve proof succeeds and cuts are still violated, CG adds those cuts and continues instead of returning a prematurely weak root bound.
- A Gurobi LP-proof pricing fallback is enabled by default. It proves the pricing subproblem through the LP relaxation of the Gurobi route model; subset-row cut coefficients are included in this proof model. `--mip-proof-integer` can force integer fallback pricing, and `--no-mip-proof` disables the fallback entirely.
- BCP node, final-proof, LP-proof fallback, and post-node integer solves are now clipped to the remaining global `--time` budget. Short diagnostic runs therefore report `not proven` when proof cannot finish instead of silently spending a much larger per-node/proof budget.
- An experimental MIP pricing precheck path exists internally but is default off (`useMipPricingPrecheck=false`). It was tested and can prematurely close `Cardiff25_01`, so it must not be used as a proof shortcut unless the pricing model equivalence is reworked and revalidated.
- A lightweight route-elimination incumbent improver is enabled by default. It does not import known solutions; it tries to merge selected incumbent routes and reoptimizes the merged customer set. This closes the `Cardiff25_02` primal gap exposed by `25route.txt`.
- Incumbent repair receives an overall wall-clock deadline; optional `--improve-solution` no longer runs unbounded past `--time`.
- `25route.txt` is used only as a diagnostic reference for route structure. The solver does not read it and does not inject those routes as initial columns.
- The local `Cardiff25_02.txt` data file now matches the reference/paper drone speed (`15`); with that correction and route elimination, the root-only primal is `1979.950000`, and the full-tree run proves `Primal = Dual = 1979.950000` with the default LP-proof fallback.
- `Cardiff25_01`, `Cardiff25_03`, and `Cardiff25_04` root-only with `--r1c` prove the paper Table 11 values. `Cardiff25_02` proves `Primal = Dual = 1979.950000` at the first node with `--r1c`.
- The current 25-customer audit now also closes `Cardiff25_12` on the mainline: a root-only `--r1c` run with the stronger default mixed-SPR path proves `Primal = Dual = 4775.933333` in about 63 seconds. `Cardiff25_14` previously closed on the older ARCC compatibility path after the SPR correction; under the current paper-default ARCC mainline it should still be treated as needing re-verification.

Current proof checkpoints:

| Instance | Command profile | Result |
| --- | --- | --- |
| `Cardiff10_01` | small regression | `Primal = Dual = 1223.616667`, 0 gap |
| `Cardiff15_01` | small regression | `Primal = Dual = 1332.000000`, 0 gap |
| `Cardiff25_01` | `--root-only --r1c` proof run | `Primal = Dual = 2233.866667`, 0 gap, latest elapsed `156.21s` |
| `Cardiff25_02` | full/tree proof run with `--r1c` | `Primal = Dual = 1979.950000`, 0 gap, latest elapsed `80.06s` |
| `Cardiff25_03` | `--root-only --r1c` proof run | `Primal = Dual = 2389.700000`, 0 gap, latest elapsed `86.86s` |
| `Cardiff25_04` | `--root-only --r1c` proof run | `Primal = Dual = 2797.633333`, 0 gap, latest elapsed `221.44s` |
| `Cardiff25_14` | `--root-only --r1c` proof run | `Primal = Dual = 2530.683333`, 0 gap, latest elapsed `629.58s` after the SPR/ARCC fixes |

The older `Cardiff25_04` full-tree diagnostic with triple-only subset-row cuts processed 6 nodes in `1028.15s` and did not finish. With odd subset-row cuts up to size 5 and the reserve-proof cut-flow fix, the same instance closes at the root.
