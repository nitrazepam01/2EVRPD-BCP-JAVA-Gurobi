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
- Optional experimental `--split-bidirectional`, which builds backward split-label frontiers and a first prime-state join skeleton on top of `--split-pricing`. This is still incomplete and not intended as the main path yet.
- `--exact` now automatically enables `--split-pricing`, so the strict proof-oriented mode runs on the pricing path that is structurally closest to the paper's Section 5.1 graph.
- In `--exact` mode, proof-inspection shortcuts and the Gurobi MIP proof fallback are also disabled, so the strict path relies on the labeling-based pricing engine rather than auxiliary proof shortcuts.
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
--sr-cuts N       max subset-row cuts per round when --r1c is enabled
--sr-per-customer N
                  max subset-row cuts per customer per round; 0 means unlimited
--sr-total N      max total subset-row cuts at a node; 0 means unlimited
--sr-size N       max odd subset-row set size, default 5
--sr-min-viol X   minimum subset-row violation
--inspection      optional enumerated route inspection pool
--no-spr          disable conservative SPR pruning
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
- The branching selector now follows a three-phase strong-branching approximation: phase 1 builds a balanced candidate set with lightweight history reuse, phase 2 re-solves the restricted master with inherited cuts and no column generation, and phase 3 runs a short heuristic CG evaluation without new cut generation. The final choice uses a product-rule style score.
- Column generation keeps the staged-pricing hooks, and the default stage caps now follow the paper's `30/30/150` pattern (`stage1=30`, `stage2=30`, final stage = `--cols`, default `150`).
- ARCC now defaults to the paper Eq. (12) right-hand side `ceil(sum q_i / q_1^d)`. A compatibility switch `--arcc-rhs-q` is kept for legacy experiments that still want the older `ceil(sum q_i / Q)` variant.
- Drone schedules are also kept in a latest-start ordered view, so pricing can binary-search the feasible prefix for a label arrival time before applying bit-mask conflict checks.
- Truck successors are prefiltered with a safe deadline-return test before pricing, and `PricingSolver` now builds additional time/load bucketed forward/backward truck-arc profiles on top of that base graph. This is closer to the paper's bucket-arc elimination idea, but it is still not the full paper method.
- SPR pruning is enabled by default. It removes a drone schedule only when a faster replacement partial route is found under the paper-style `ms(s) + c_ij` comparison term, with the launch-point truck service time excluded from that comparison. The current mainline now uses exact mixed truck+drone SPR DP by default for masks up to 8 customers, a launch-schedule-plus-truck hybrid profile up to 12 customers, and only falls back to the older truck-only sufficient test beyond that.
- Experimental alternate-SPR knobs are available for diagnostics. `--alt-spr-repair N` only tries incumbent repair with an alternate mixed-SPR threshold and does not affect pricing proof; `--alt-spr-init N` and `--alt-spr-pricing N` add alternate schedule columns for experiments and remain default off.
- A smoothed-dual pricing pass is available with `--stabilization`; it is optional because the current Java implementation benchmarks better with the exact-dual staged pricing default on Cardiff25_01.
- An experimental `--split-pricing` mode is now available. It keeps the current master and route output format, but pricing labels alternate explicitly between customer nodes `V` and their serviced copies `V'` instead of fully fusing “drive to next customer + service/launch there” into one transition. The split path now also carries lightweight `omega1 / omega2`-style reachable masks for truck and drone continuations, uses a separate load-bucket layer on top of the existing time buckets, no longer applies the regular-path schedule-extension cap or the candidate-pool saturated early stop, and allows launch schedules that use up to `d` drones rather than only schedules with exactly `d` nonempty drone paths. This makes its state and dominance structure closer to the reference labeling code. It is not yet the default mainline, but it is the current structural path toward a stricter reproduction of the paper's pricing graph.
- Split forward dominance is no longer just scalar `(time, load, rc)` plus reachable masks. Each split label now also carries the sorted ready times of the `d` drone slots at the current node, with idle drones represented by the truck arrival time and active drones by the corresponding path return times. Dominance requires those ready-time vectors to be componentwise no worse, which is closer to the reference forward `pi` comparison.
- Pricing now also builds bucketed schedule profiles by launch/time/load bucket. The default fused pricing path uses an exact-`d` schedule profile, while the split path uses the paper-leaning up-to-`d` schedule profile. In both cases the profile is only a conservative prefilter before the exact per-label checks, making it a schedule-side analogue of the truck arc bucket filtering.
- The split pricing path now also caches the union of drone-customer masks inside each schedule bucket. When a node has no forbidden drone-dispatch branches, reachability masks can be read directly from that cached bucket union instead of rescanning every schedule in the bucket. This is still conservative bucket-side filtering, not full bucket-graph elimination.
- The split pricing path also maintains an optimistic bucket-reachability graph over `(node, phase, timeBucket, loadBucket)` states. It marks a bucket live only if an optimistic local truck or schedule transition can still lead to some live successor bucket or a direct depot return. This is the first real bucket-graph-style elimination layer in the implementation, but it is still conservative rather than the full paper procedure.
- That bucket reachability is now two-sided: besides the optimistic sink-reachability test used on forward expansion, the backward frontier also uses an optimistic source-reachability closure so reverse truck and schedule expansions are filtered against bucket states that are still connectable to the source side. This makes split-bidirectional materially closer to a true bucket-state graph than the earlier one-sided pruning.
- Split pricing now also materializes bucket-conditioned truck arc lists after the source/sink reachability closures are known. In other words, the split path no longer only asks “is this successor live?” at expansion time; it now prunes truck arcs directly out of the bucket graph when the corresponding target bucket state is already dead. This is a closer structural analogue of bucket-arc elimination than the earlier dynamic checks alone.
- The same bucket-graph materialization now also applies to schedule arcs: after the bucket-state closures are known, split pricing precomputes per-bucket live schedule lists for forward and backward service transitions. This means both truck and schedule arcs are now eliminated directly at the bucket-graph level instead of only being rechecked dynamically during every label expansion.
- Drone schedules now store per-drone path durations and path latest-start values directly, along with sorted copies of those vectors. Split-join path pairing and backward split dominance can therefore use schedule-level resource vectors instead of recomputing and resorting them during every comparison.
- Backward split dominance now also compares reduced-cost-adjusted local carries on the current join node: for `atPrime=false` labels it rewrites the local dwell term into one truck carry plus a full `d`-slot drone-carry vector, filling idle slots with the common offset and active slots with offset-plus-path-duration. This is a closer safe analogue of the reference backward `rho + C2 - C1` / `pi` comparison than the earlier raw `serviceCarry + futureReducedCost` check, while still staying inside the schedule-batched state.
- Backward split dominance also keeps the full `d`-slot ready-time vector for the current backward state, with idle slots filled by the current latest time and active slots filled by the stored path latest-starts. That gives the reverse frontier a reference-like `pi` comparison instead of only a scalar latest-time bound.
- Split-bidirectional join now also checks the forward and backward `d`-slot ready-time vectors directly before reconstructing a route. This tightens the merge test from a scalar `time <= latestTime` condition toward the reference componentwise `pi_f <= pi_b` join condition.
- In proof-oriented runs, `--split-bidirectional` now uses a forward split exact fallback instead of the MIP proof shortcut. The bidirectional pass can act as the faster pre-pass, but the final absence-of-negative-columns certificate is closed by the forward split graph when needed. This keeps the experimental bidirectional path from prematurely certifying a weaker bound.
- When the bidirectional pre-pass yields a very small column batch, the implementation can also refine that round immediately with exact split-forward pricing before the next CG iteration. This keeps the stronger bidirectional pruning while still letting the exact split graph recover the missing proof/columns on weak rounds.
- `--exact` keeps the strict split-forward exact pricing path. The more aggressive `split-bidirectional` stack is now treated as the regular pre-pass path, with exact split-forward follow-up/proof when needed, rather than as the canonical exact solver itself.
- `--split-load-buckets N` can be used to tune the load-bucket layer on the split-pricing path without affecting the default fused pricing path.
- Route construction now rejects invalid columns whose drone schedule launch is not on the truck path; this prevents route refinement and heuristic pools from injecting non-executable columns into the master.
- A subset-row rank-one cut separator is available with `--r1c`. It separates odd customer sets up to `--sr-size` (default 5), with coefficients `floor(|route intersect S| / 2)` and RHS `floor(|S| / 2)`. This is still a compact subset of the paper's lm-R1C machinery, but it is stronger than the earlier triple-only separator.
- The current `--r1c` path also tries a small library of weighted rank-one templates on customer sets of size up to 5. These are still robust `floor(sum rho_i h_i)` cuts, not the paper's full limited-memory R1C machinery, but they are stronger than pure `1/2` subset-row cuts.
- `--lm-r1c` now enables the supported limited-memory rank-one cut path. It remains a compact approximation of the paper's full `alpha(C,M,rho,P)` framework, but it now carries per-cut path memory directly inside pricing labels and master reduced-cost evaluation.
- The current `--lm-r1c` path uses arc-aware memory semantics: residue is preserved only while traversing arcs inside the memory set `M`; when the route leaves `M`, the residue is reset. The separator no longer relies only on trivial `M=C` or one-step supersets: it now builds scored `M ⊃ C` candidates from the LP solution, prunes them toward the full-memory violation by default, applies a small local swap search, and on small candidate universes runs a restricted exact search over the remaining extra-memory choices to get closer to a minimal memory set.
- The restricted exact memory-set search is now aligned with the restricted exact support search: both can work on candidate universes up to size 11 before falling back to the heuristic path. The exact memory search now enumerates by cardinality rather than by a flat mask scan, and it stops at the incumbent extra-memory cardinality instead of scanning larger layers that cannot improve the memory size. This is closer to a minimal-memory-set search and avoids the earlier slowdown.
- The separator now treats cut keys as seen for the whole separation round as soon as a candidate is generated, so the expanded exact-top-pool family does not repeatedly reevaluate identical cuts along multiple generation paths.
- In `--lm-r1c` mode, odd `1/2` subset-row templates are now also routed through the same limited-memory `M` search instead of being injected as plain robust SR cuts. This makes the whole rank-one family in that mode structurally consistent with the limited-memory path.
- The separator now also tries a very small larger-support family in `--lm-r1c` mode by taking a small top LP-scored customer pool and, when that pool is small enough, enumerating its support subsets exactly up to size 11. The pool now covers the top 11 LP-scored customers. It tests both odd `1/2` subset-row templates and a small set of weighted templates, including uniform templates plus single-pivot and double-pivot mixed templates across denominators 3 through 11, still routed through the same limited-memory `M` search. When the pool would be too large, it falls back to the earlier sliding-window heuristic. This is not full unrestricted support separation, but it pushes the implementation closer to the paper than the earlier strict size-5 cap.
- On the exact top-pool path, the smallest supports are no longer limited to hand-picked weighted templates only. Supports of size 4 now get a controlled exhaustive weighted-family scan for denominators 3 and 4, and support size 5 gets an exhaustive denominator-3 scan, all still routed through the same limited-memory `M` search. This is a more systematic step toward fuller lm-R1C separation.
- That systematic exact-family scan now also covers support size 5 for denominator 4 and support size 6 for denominator 3, still on the exact top-pool path and still routed through the same limited-memory `M` search. This extends the support-side separation beyond the earlier template-only coverage without destabilizing the proven 25-customer mainline.
- lm-R1C label dominance now compares residues in the safe direction for future `alpha(C,M,rho,P)` growth: a label can dominate another one only if it carries no larger residue on any active limited-memory cut. This avoids pruning labels that are cheaper now but would accumulate more future rank-one coefficient.
- An enumerated route inspection pool is available with `--inspection`; it is kept off by default because the current Cardiff25_01 benchmark is better with direct staged pricing.
- When pricing can fully enumerate improving routes and the total candidate pool stays below the inspection threshold, column generation now injects that full enumerated pool into the master instead of keeping only the top `--cols` routes. This is a closer approximation to the paper's route-enumeration-by-inspection step.
- Proof-mode pricing can also be triggered early when capped regular pricing times out after the first few CG rounds, or when capped pricing returns only a small batch after hitting schedule/bucket limits. `Cardiff25_01` through `Cardiff25_04` now close at the root or first node with `--r1c`.
- Column generation now reserves the last part of the node time limit for final proof pricing. If reserve proof succeeds and cuts are still violated, CG adds those cuts and continues instead of returning a prematurely weak root bound.
- A Gurobi LP-proof pricing fallback is enabled by default. It proves the pricing subproblem through the LP relaxation of the Gurobi route model; subset-row cut coefficients are included in this proof model. `--mip-proof-integer` can force integer fallback pricing, and `--no-mip-proof` disables the fallback entirely.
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
